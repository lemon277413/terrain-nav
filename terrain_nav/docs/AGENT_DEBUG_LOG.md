# Agent Debug Log

> 一条记录对应一个可区分的问题。保留失败尝试，不要只写最终成功方案。

---

## Issue: `obstacle` 场景冻结在起点

- 日期：2026-12-02
- 场景：`obstacle`
- 模块：`core/pipeline.py`、`core/control/path_follower.py`、`core/safety/state_machine.py`
- 严重程度：`阻断功能`
- 状态：`已关闭`（2026-12-02，三轮独立审查后 PASS）
- 首次发现的代码版本 / Git commit：`4a35017`（首次提交）；问题在 `67afe04` 之后仍复现

### 1. 预期行为

从 (0, 0) 出发，以不超过 1.0 m/s 的速度向目标 (4.0, 0.0) 前进并到达（`reached=True`）。

### 2. 实际行为

500 仿真步内机器人位姿几乎不变：`(0.0104, -0.0132, -0.030 rad)`；
`reached=False`，最终 FSM 状态为 `navigate`，全程未产生有效位移。

### 3. 最小复现

```powershell
$env:PATH = "D:\miniconda\envs\lesson0\Library\bin;D:\miniconda\envs\lesson0\Scripts;D:\miniconda\envs\lesson0;" + $env:PATH
Set-Location "D:\SUAT\无人机\越障"
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene obstacle --steps 500
```

### 4. 原始证据

- 完整错误或关键日志：最终输出
  `{'scene': 'obstacle', 'steps': 500, 'reached': False, 'final_pose': [0.010360814536268885, -0.01318195735357079, -0.02970099073079268], 'final_state': 'navigate', ...}`
- 关键变量 / 状态转移：**尚未记录**。未采集 FSM 转移原因、PathFollower veto reason、下发命令值。
- 相关文件、函数和行号：`core/pipeline.py` 的 `tick()` 与 EXPLORATION/NAVIGATE 分支；`core/control/path_follower.py` 的 `PathFollower.compute()`；`core/safety/state_machine.py` 的 `SafetyFSM.update()`。
- 运行条件：场景 `obstacle`，默认 seed，500 步（0.02 s/步 → 10 s 仿真时间）。

### 5. 根因假设

| 假设 | 支持证据 | 反证 / 未知 | 验证方法 | 结论 |
|---|---|---|---|---|
| H1 `PathFollower` 的某个否决条件持续触发（横向偏差 > 0.5 m / `free_run_ahead` 不足 / 已到终点） | 机器人完全不动，与"命令被否决"一致 | 未记录具体 veto reason | 在 `tick()` 中打印 `FollowResult.reason`、`cross_track`、`free_ahead`、`distance_to_goal` | 未验证 |
| H2 `NAVIGATE` 与 `REPLAN` 每帧振荡，从未下发非零命令 | 把 `cmd is None` 升级为重规划后位姿逐位不变 | 未统计状态切换次数 | 计数器统计各状态进入次数与迁移原因 | 未验证 |
| H3 规划产出的路径与机器人当前位姿不相容（起点不在路径上） | 同 H1 | 未打印 `plan.waypoints[0]` 与 `pose` 的距离 | 打印路径起点与当前位姿 | 未验证 |

### 6. 尝试记录

| 尝试 | 修改 / 实验 | 修改前预期 | 实际结果 | 新证据 | 是否回退 |
|---|---|---|---|---|---|
| 1 | 在 `tick()` 中把 `cmd is None` 的 NAVIGATE 分支升级为 `REPLAN` 并清空 plan | 打破"有计划但不下发命令"的停滞 | **无效**，最终位姿与修复前逐位相同 | 无（未加日志，因此**未获得**新证据） | 否 |

> 尝试 1 违反了"诊断优先"原则：未加观测就改行为，结果既未解决问题也未产生证据。

### 6b. 诊断进展（2026-12-02，只读诊断，未改源码）

工具：`terrain_nav/tools/diag_obstacle.py`（外部包装 `SafetyFSM.update` / `PathFollower.compute` / `_make_plan`，不改源码行为）。

**已确认事实：**

| 观测 | 结果 |
|---|---|
| FSM 迁移 | `boot→calibrate→stand→map_build→exploration`，各 1 次，之后**不再变化** |
| `PathFollower.compute` 调用次数 | **0**（执行流在探索分支就返回了） |
| `_make_plan` | 120 tick 共 **1056 次**调用，成功 **1** 次，失败 **1055** 次 |
| 下发命令数 | 0 |
| `astar` 返回值 | 对全部 8 个候选均返回 **None**，而两端格子均 finite、相距仅 15 格 |
| 自由区掩码（起点沿 +x） | `..............#.........................` —— **第 14 格（0.70 m）存在 1 个孤立阻断格** |
| `free` 但 `cost` 为 inf | **232 格** |

**结论（当时）：H3 部分成立。** 沿 +x 的走廊确实被切断，但当时把"单个孤立阻断格"归因为 clearance 层噪声，**后续证明归因错误**（见 §6c）：232 个 clearance 空洞中 220 个位于机器人侧方、由 `_fill` 补洞造成；真正切断走廊的是起点前方一段**从未被观测到的盲区**。

这解释了为何"把 `cmd is None` 升级为重规划"无效：问题发生在规划成功之前，跟踪器从未被调用。

> 教训：首次打印的"走廊"用时误把 y 轴当作 x 轴（`world_to_cell` 返回 `(row=x, col=y)`），因此看到的 "#" 位置与真实走廊无关。后续诊断脚本已修正为 row 轴。

### 6c. 最终根因（2026-12-02，三处独立缺陷，逐层解除）

用 `terrain_nav/tools/diag_clearance_hole.py` 与 `diag_live.py` 在真实运动场景中逐层定位：

| 层 | 观测证据 | 根因 |
|---|---|---|
| 1 | 沿 +x（row 轴）：`cost  ..............#.....` / `known ..............U.....`；机器人连通域 526 格、max_x=+0.68 m；点云实际覆盖 x=0.88–3.8 m | `_seed_under_robot()` 的切片边界只用 `seed_radius`（0.55 m），配置里的 `seed_length`（0.95 m）从未生效，x≈0.60–0.80 m 的前向盲带保持 unknown，把起点与已观测地面切断 |
| 2 | `retarget=(123,60) retarget_in_start_component=False`，A* 必失败 | `_make_plan()` 把未知目标改投到**全图**最近的 finite 格，可能落在另一个连通域 |
| 3 | `astar_to_retarget='fail'`、`astar_slow='ok'`、`full_time_s=0.096–0.242 s`（weight=2，预算 0.03 s） | Python dict 版 A* 在该代价场下装不进 30 ms 预算；`w4` 不稳定，`w8` 在两个样本内均成功 |

模拟修正：切片边界改用 `max(radius, length)` 后多种子 60 格，连通域 526 → 5146 格，max_x +0.68 → +5.38 m。

### 6d. 修复后首轮症状（如实记录）

只修第 1 层后，`obstacle` 从 0.01 m 前进到 0.66 m 再次冻结；`narrow` 从"曾通过"回归为冻结在起点（位姿逐位稳定）。`diag_live` 证明两次都是第 2/3 层缺陷：目标不可达 + 30 ms 超时。修复第 2、3 层后两场景均通过。

### 7. 修复与回归

- 最终确认根因：**三处，均已用诊断脚本证实**（§6c 表格）
- 最终修改（commit `e1fa368`、`c5c5a0d`，均在 `core/pipeline.py`）：
  1. `_seed_under_robot` 切片边界 `reach = max(seed_radius, seed_length)`；
  2. `_make_plan` 目标改投时限定在起点 **4-连通**分量内（4-连通是角规则连通的保守子集）；
  3. A* 查询权重 `PLAN_WEIGHT = 8.0`，并新增 `_plan_reduced_horizon` 作为超时兜底。
- 新增测试：6 项
  - `test_seed_reaches_seed_length_not_only_seed_radius`
  - `test_plan_retargets_within_reachable_component`
  - `test_plan_retargets_when_goal_is_finite_but_disconnected`
  - `test_plan_marks_partial_when_full_search_times_out`
  - `test_make_plan_passes_plan_weight`
  - `test_weight_8_keeps_domain_and_corner_rule`
- 独立审查：
  - 第一轮 **FAIL**（3 项阻断：finite-but-disconnected 未改投、fallback 可能选中起点、缺少回归测试）→ `7dcf59b` 修复并补测
  - 第二轮 **FAIL**（阻断：改投分支本身仍可能选中起点，产生 1 格路径后被丢弃）→ `e902372` 在改投候选集中同样排除起点邻域，并补 2 项"目标在后方"测试
  - 第三轮 **PASS**：三处阻断全部关闭，无新增正确性问题；场景结果与第二轮一致（obstacle 236 步、flat 235 步，均 reached）
- 单元测试结果：`pytest terrain_nav/tests -q` → **184 passed**（其中 8 项为本次新增的回归测试）
- 集成测试结果：无独立集成测试；以五场景端到端代替
- 相关场景结果：
  - `obstacle`：**reached=True**，236 步（4.72 s），修复前冻结
  - `narrow`：**reached=True**，297 步（5.94 s），修复前曾通过，中途因只修第 1 层而回归，修复第 3 层后恢复
  - `flat`：**reached=True**，235 步（4.70 s），无回归
- 未覆盖场景：`slope`（1.31 m 处停）、`stairs`（1.26 m、yaw 47° 处停）仍未到达；属于地形/姿态问题，**与本问题根因不同**，需另立 Issue
- 已知残留风险：
  - 前向 0.95 m 盲带被当作平地（`PipelineConfig` 注释已声明该假设）；近于此距离的真实台阶不可见。
  - `_make_plan` 的平滑失败会回退到未平滑路径，足迹校验并未否决 A* 结果（§4.2 语义仍未完全统一）。
  - `_plan_reduced_horizon` 在 weight=8 下通常不再触发，保留为超时兜底。
  - 目标位于可达分量正后方时，改投会选"离目标最近的可达格"，可能是侧向 2 格而非前进（会移动，但属于 §6.3 关注的侧向漂移）；目前场景目标均在前方，未触发。
  - `_make_plan` 每次调用都做一次连通域标注（numpy 实现，实测 p95 仍为 5.3 ms）；EXPLORATION 每 tick 最多 8 个候选时标注次数会上升，需在后续性能改动时复测。
  - 规划时延最大值 44.3 ms，仍高于 30 ms 设计目标（p50/p95 为 3.1/5.3 ms），不得宣称设计目标已达成。

### 8. 关闭条件

- [x] 原始问题可稳定复现（500 步内位姿不变，多次运行一致）
- [x] 根因有证据支持（§6c，三条独立证据）
- [x] 修复针对根因，而非仅绕过症状
- [x] 原始复现通过（`obstacle` reached=True）
- [x] 相关回归测试通过（`flat`、`narrow` reached=True；176 单测通过）
- [x] diff 已审查（三轮独立审查，第三轮 PASS）
- [x] 剩余风险已记录（§7）

---

## Issue: `slope` / `stairs` 未到达

- 日期：2026-12-02
- 场景：`slope`、`stairs`
- 模块：`core/mapping/traversability.py`、`core/planning/*`、运动策略（MuJoCo）
- 严重程度：`阻断功能`
- 状态：`待复现`
- 首次发现的代码版本 / Git commit：`c5c5a0d`

### 1. 预期行为

沿坡面/台阶通过至 (4.0, 0.0)，`reached=True`。

### 2. 实际行为

- `slope`：前进到 x=1.31 m（坡脚 start_x=1.5）后停住，`cmd=None`，FSM 停在 `navigate`。
- `stairs`：前进到 x=1.26 m、yaw=47°，FSM 停在 `replan`，`cmd=None`。
- 两者都能移动，**不是**起点冻结。

### 3. 最小复现

```powershell
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene slope  --steps 500
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene stairs --steps 500
```

### 4. 原始证据

- `slope`：`{'reached': False, 'final_pose': [1.306, 0.135, -0.046], 'final_state': 'navigate'}`
- `stairs`：`{'reached': False, 'final_pose': [1.254, 0.355, 0.812], 'final_state': 'replan'}`
- 关键变量 / 状态转移：未采集（需 `diag_live` 在两种场景下运行）

### 5. 根因假设（均未验证）

| 假设 | 支持证据 | 反证 / 未知 | 验证方法 | 结论 |
|---|---|---|---|---|
| H1 坡面/台阶前存在无法规划的地带（可通行判据把坡脚判 lethal，或 clearance 打洞） | 停在坡脚前 0.19 m | 未打印该处 `cost`/`free`/`lethal` | 用 `diag_clearance_hole` 打印坡脚处各层掩码 | 未验证 |
| H2 可规划但运动策略无法在坡面上执行（速度过低或姿态失稳） | `stairs` 出现 47° 偏航，疑似打滑/转向失败 | 未记录命令与实际机体速度 | 记录下发 vx/wz 与实测位姿变化 | 未验证 |
| H3 前向 0.95 m 盲带把坡脚/首级台阶当作平地，规划出不可执行路径 | 盲带假设已在 `PipelineConfig` 声明 | 未知真实失败点 | 打印盲带内 `h` 与真实几何差值 | 未验证 |

### 6. 尝试记录

| 尝试 | 修改 / 实验 | 修改前预期 | 实际结果 | 新证据 | 是否回退 |
|---|---|---|---|---|---|
| — | 无（仅只读诊断） | — | — | 见 §6b | — |

### 6b. 只读诊断进展（2026-12-02）

`diag_live --scene slope --steps 500`：

- 与 `obstacle` 不同，`PathFollower` 始终产生命令（`veto reasons: {'ok': 289}`，末段 `cmd=0.411`、`cross=0.011`），说明**规划并未失败**。
- 但 `distance_to_goal` 长时间停在 2.203 m 不变，同时持续下发 0.41 m/s —— **命令已抵达策略，机体没有前进**。
- 结论倾向 **H2：运动策略无法通过坡面**（或速度过低/打滑），不是地图或规划问题。
- 该判断仍属假设：尚未记录实际机体速度与姿态，也未排除"路径终点在坡前"。
`diag_live --scene stairs --steps 500`：

- 规划调用 207 次失败、196 次成功，末段全部为 `insufficient free run`，`free_ahead=0.3`。
- 失败的规划样本出现 **`start_finite=False`**：机器人所在格在规划代价场中已是 `inf`（爬上第一级台阶后，自身格被 step/drop 判据或 clearance 判为不可通行），任何 A* 都无法从该格出发。
- 与 slope 不同因：stairs 是"站在台阶上无法再规划"，slope 是"命令已下发但机体不动"。
- 该问题涉及 2D 代价场与三维台阶几何的语义冲突，属于架构层面，**本轮不修**（见 `AUTONOMOUS_LOOP.md` §4 Architecture Review 触发条件）。

### 7. 修复与回归

- 尚未开始。按 CLAUDE.md §6.2，禁止直接下调 lethal 阈值或放宽净空检查。
