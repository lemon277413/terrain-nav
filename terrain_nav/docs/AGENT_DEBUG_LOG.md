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

### 6a. 第一阻断点时间线（2026-12-02，`--trace 10/20`）

| tick | x | y | yaw | 观察 |
|---|---|---|---|---|
| 10 | 0.03 | 0.02 | +4° | follower 下发 **wz=+0.9**（满舵右转），而路径应直行 |
| 30 | 0.22 | 0.14 | +21° | 路径点为 `(0.23,0.12)→(1.48,1.38)`：**规划在绕开整段楼梯** |
| 60 | 0.59 | 0.45 | +38° | wz 反号 -0.67 试图纠偏 |
| 120 | 1.43 | 0.86 | +6° | 机器人已到楼梯右侧边缘（楼梯半宽 0.75） |
| 140 | 1.39 | 0.65 | +11° | 撞楼梯侧面，z 0.39→0.34，进入 `replan` |
| 160+ | 1.23 | 0.37 | +49° | 停在楼梯侧壁前，`insufficient free run`（0.3 m）↔ `replan` 循环 |

**楼梯场景几何问题（重要）**：`scenarios.py` 的楼梯是 6 级、每级 0.15 m，止于 x≈3.45 的 0.9 m 高台，**台后是地面，目标 (4.0, 0) 在台下**。因此"爬完楼梯到达目标"在几何上不成立；规划器选择绕行是正确的。机器人随后在楼梯拐角处切角、撞壁。

这不是单纯的阈值问题：要真正测"爬楼梯到目标"，需要让楼梯顶部延伸为平台并把目标放在平台上（场景修改，需单独确认，不得作为让测试通过的手段）。

### 6b. 只读诊断进展（2026-12-02）

`diag_live --scene slope --steps 500`：

- 与 `obstacle` 不同，`PathFollower` 始终产生命令（`veto reasons: {'ok': 289}`，末段 `cmd=0.411`、`cross=0.011`），说明**规划并未失败**。
- 但 `distance_to_goal` 长时间停在 2.203 m 不变，同时持续下发 0.41 m/s —— **命令已抵达策略，机体没有前进**。
- 结论倾向 **H2：运动策略无法通过坡面**（或速度过低/打滑），不是地图或规划问题。
- 该判断仍属假设：尚未记录实际机体速度与姿态，也未排除"路径终点在坡前"。
### 6c. 阻断格溯源（2026-12-02，`--explain-free-run`）

楼梯前的第一个阻断格：

```
rc=(69,71) cost=inf free=False lethal=True clearance=1.50 known=True
h=+0.016 slope=38.0 rise=0.057 drop=0.003 rough=0.035
slope3=38.0  slope5=35.1
```

- 不是净空、不是未知——是**坡面判据产生的 lethal**；
- `rise=0.057` 恰好低于 `step_soft_m=0.06`，所以 `step_dominated` 不成立，坡面项未被抑制；
- `slope_suppress_step_m=0.02` 是**声明但从未使用的死参数**；历史上把它接到条件里会误杀真实 30° 坡，已回退，因此不能简单改用它；
- **多尺度假设被证伪**：3×3 与 5×5 的坡度一致（38.0° vs 35.1°），说明融合后的地形表面本身就是约 35° 的连续坡，不是局部窗口伪影；
- 场景楼梯为 0.15 m 落差 / 0.30 m 踏面（平均 26.6°），高程融合 + 中值滤波把每级踏面抹成约 35° 的连续面，`step_rise_and_drop` 在该角点只测到 0.057 m。

**结论：这是高程表示能力问题，不是阈值问题。** 在现有 0.05 m 分辨率 + 中值滤波下，地图无法区分"可攀爬楼梯"与"真实 >35° 斜坡"；降低阈值会同时放行真实陡坡，属于安全回归。可选方向（均属架构级改动，需单独立项）：
1. 步态判据改用**未滤波原始高度**的相邻跳变；
2. 增加楼梯/结构检测（周期性台阶模式）；
3. 修正 stairs 场景几何（楼梯顶端接平台、目标置于其上），使"爬楼梯"在几何上成立。

**粗尺度门控的硬门禁（2026-12-02）**：用与生产等价的 7×7 最小二乘拟合（同一 5×5 中值滤波表面）实测：

```
阻断格: slope3=40.3  slope5=36.8  slope7=30.6   (阈值 28)
沿楼梯 y=0.5, x=1.4..3.4: slope7 = 19.4 .. 50.2，多格 >28
```

7×7 仍未降到 28° 以下，门控方案被自己的验收条件否决，**未修改任何代码**。

本轮不实施以上任何一项；`slope_suppress_step_m` 的死参数问题已清理（`50a97f4`）。

### 6d. 场景修正（2026-12-02，`a290a3e`）

按独立审查结论，先修正场景几何（不是导航修复）：楼梯顶部新增 1.9 m 平台，顶面与最后一级齐平（0.9 m），目标 (4.0, 0) 落在平台上。旧场景"楼梯止于 0.9 m 悬崖、目标在台下地面"在几何上不可达，无法用于验证爬楼。

修正后的观察（`run_sim --scene stairs --steps 500`）：机器人接近楼梯后爬到 x≈1.51、y=0.20，随后 z 从 0.36 掉到 0.16（机体失稳/跌落），最终停在 (-163°, x=1.32)，`reached=False`。

几何核验：世界箱体最后两级为 `(3.15, 0.45) size (0.15,0.75,0.45)`（x 3.0–3.3，顶面 0.9 m）与
`(4.25, 0.45) size (0.95,0.75,0.45)`（平台，x 3.3–5.2，顶面 0.9 m）；目标 (4.0, 0) 确在平台上。

跟踪（`--trace 20`）：

```
t=300 x=1.41 y=0.37 z=0.355 yaw=47  pitch=+11.5 v=+0.31 cmd=None replan
t=320 x=1.50 y=0.20 z=0.323 yaw=99  pitch=+1.8  v=+0.24 cmd=None replan
t=340 x=1.32 y=0.12 z=0.244 yaw=166 pitch=+17.3 v=-0.46 cmd=0.0  navigate
t=360 x=1.31 y=0.12 z=0.158 yaw=-161 pitch=+15.8 v=-0.02 cmd=0.0 navigate
```

即机器人在第一级踏面前发生俯仰/偏航失稳并跌落，**不是"到不了平台"，而是上不去第一级**。

### 6e. 阶梯高度能力扫描（2026-12-02）

方法：`diag_live --force-cmd V --hold-heading --start-x 1.2 --stair-rise R --stair-width W`，500 步，恒定前进速度并简单保持朝向，绕开地图/规划因素，只测运动策略。

| 阶高 R | 速度 | 宽 W | max_z | max_x | 结果 |
|---|---|---|---|---|---|
| 0.05 | 0.6 | 2.4 | 0.475 | 1.60 | 上到第 1 级后停住 |
| 0.05 | 0.8 | 2.4 | **0.650** | **3.38** | 逐级爬升约 5 级到达平台（顶高 0.3 + 站立 0.39 ≈ 0.69），随后顶部落下 |
| 0.05 | 0.8 | 1.5 | 0.581 | 3.17 | 同样逐级爬升，但横向漂移滑出 1.5 m 宽楼梯 |
| 0.10 | 0.6 | 2.4 | 0.417 | 3.84 | 未爬升（x 增大是绕行，非登高） |
| 0.10 | 0.8 | 2.4 | 0.419 | 1.76 | 第一级即失稳 |
| 0.15 | 0.6 | 2.4 | 0.430 | 1.45 | 第一级即失稳 |
| 0.15 | 0.8 | 2.4 | 0.436 | 1.77 | 第一级即失稳 |

**结论：该仿真策略的可攀爬阶高上限约 0.05 m；0.10 m 与 0.15 m 均在第一次踏面过渡时失稳。**
官方数据手册额定台阶为 0.16 m，实测仿真策略远低于额定值——这是策略能力缺口，不是导航栈问题。

横向漂移是 1.5 m 宽楼梯下的混杂因素（`--hold-heading` 只保持朝向，不限制横向滑移）；0.05 m 的爬升结论来自 2.4 m 宽楼梯，漂移不影响登高。

因此 stairs 现在有两层独立失败：
1. **表示层**：楼梯被混叠成 ~35° 坡（§6c），角点被判 lethal；
2. **运动策略层**：即使接近，0.15 m 踏面的过渡也会使机体失稳（与 slope 坡脚现象一致）。

在表示层与策略层任一未解决前，stairs 不应被当作"导航栈失败"。

`diag_live --scene stairs --steps 500`：

- 规划调用 207 次失败、196 次成功，末段全部为 `insufficient free run`，`free_ahead=0.3`。
- 失败的规划样本出现 **`start_finite=False`**：机器人所在格在规划代价场中已是 `inf`（爬上第一级台阶后，自身格被 step/drop 判据或 clearance 判为不可通行），任何 A* 都无法从该格出发。
- 与 slope 不同因：stairs 是"站在台阶上无法再规划"，slope 是"命令已下发但机体不动"。
- 该问题涉及 2D 代价场与三维台阶几何的语义冲突，属于架构层面，**本轮不修**（见 `AUTONOMOUS_LOOP.md` §4 Architecture Review 触发条件）。

### 7. 修复与回归

- 尚未开始。按 CLAUDE.md §6.2，禁止直接下调 lethal 阈值或放宽净空检查。

---

## Issue: 机器人静止超过 5 s 后支撑格过期，规划永久失败

- 日期：2026-12-02
- 场景：`stairs`、`slope`（任何停留超过 `fresh_max_s` 的情况）
- 模块：`core/pipeline.py`、`core/mapping/elevation.py`
- 严重程度：`阻断功能`
- 状态：`已修复待回归`
- 首次发现的代码版本 / Git commit：`9de1671`

### 1. 预期行为

机器人即使在原地停留，也始终能够从自身所在格重新规划。

### 2. 实际行为

`diag_live --explain-start`（stairs，300 步）：

```
cost=inf free=False lethal=False clearance=1.50
slope=8.8 rise=0.007 drop=0.010 rough=0.004
elev hits=44 age=5.12 s (fresh_max=5.0) var=0.0001 known=False
```

不是 lethal、不是净空——只是 **`known_mask` 的时效判定失败**。`_seed_under_robot` 只对 `hits < min_hits` 的格子写入，已观测/已种子的格子时间戳永不刷新，5 s 后 `age` 超限，`free=False` → `cost=inf` → `_make_plan` 在起点检查直接返回 None。

### 3. 根因（已证实）

- `elevation.known_mask`：`age < fresh_max_s` 是硬条件（`elevation.py:186`）；
- `pipeline._seed_under_robot`：`todo = inside & (hits < min_hits)`（`pipeline.py:166`）；
- 机器人停下后自身格不再被观测，也不满足 `hits < min_hits`，时间戳冻结 → 5 s 后过期。

注意：这是"无法重新起步"的根因，**不是** stairs 场景最初停下的原因（见 6a 时间线：先绕行撞壁，5 s 后才过期，过期把暂时失败变成永久失败）。

### 4. 修复（commit `a397e41`）

`pipeline.py` 新增显式的机器人局部支撑域：

- `_support_region(pose)`：与种子完全相同的几何（0.55 m 圆盘 + 0.95×0.30 m 前向矩形）；
- `_apply_support(map_cost, lethal, clearance_blocked, pose)`：每个 tick 把支撑域内**未知、非 lethal、且未被三维净空否决**的格子置为平地代价 `1.0`，并返回统一的可通行掩码 `free_final = isfinite(cost)`；
- `_seed_under_robot` 复用 `_support_region`，两处几何不会分叉；
- planner、frontier、`PathFollower` 全部使用同一个 `free_final`；`should_replan` 也收到同一份 `cost`。

语义边界：不修改 `last_update_ns`（保持"观测时间"契约）；净空与 lethal 始终优先于支撑假设；只在机器人局部、随位姿每 tick 重新声明的范围内生效；`map_version` 用 map-only 掩码计算，不随位姿漂移。

第一版实现（`a397e41`）只把支撑域加进了 planner 的 `cost`，没有加进 follower 消费的 `free`，导致死锁从"无法规划"转移到"无法下发命令"——由独立审查发现并在 `0b13652` 修正。此条保留为失败尝试记录。

### 5. 验证

- 新增测试：
  - `test_support_keeps_start_plannable_while_stationary`（断言 8 s 静止后仍**有命令**且 `vx>0.2`）
  - `test_support_does_not_open_distant_unknown`
  - `test_support_does_not_clear_lethal`
  - `test_support_does_not_reopen_clearance_blocked_cell`
  - `test_map_version_not_bumped_by_pose_only_support_shift`
- 全量单测：**189 passed**
- 场景回归：`flat` 235 步、`narrow` 297 步、`obstacle` 236 步，均 `reached=True`（obstacle 终点变化 4e-5 m，属于浮点级差异）
- `stairs`：不再出现 `start_finite=False`；但仍在楼梯侧壁前因 `insufficient free run` ↔ `replan` 循环停住（见 6a，属于另一个问题）
- `slope`：从 x=1.31 前进到 x=1.49（坡脚），FSM 保持 `navigate`、命令持续下发——**规划/命令链路已正常**；机体无法爬上坡脚，属于运动策略能力问题

### 6. 关闭条件

- [x] 原始问题可稳定复现（`age=5.12 > 5.0`，`cost=inf`）
- [x] 根因有证据支持
- [x] 修复针对根因
- [x] 新增回归测试
- [x] 三场景回归通过
- [x] 独立审查：`a397e41` 首轮 **FAIL**（支撑域只进了 `cost`、未进 follower 的 `free`；净空被覆盖；replanner 用旧代价）→ `0b13652` 第二轮 **PASS**
- [x] 剩余风险已记录：
  - 支撑域把前向 0.87–0.95 m 的可见环带也纳入"假定平地"；真实台阶若在该范围内且未被 lethal 判据捕获，仍可能被规划穿过。该假设与种子假设同源，已在本 Issue 中声明。
  - **新发现（非阻断，待跟进）**：支撑域边界始终构成 frontier，因此"零观测"时 FSM 会一直停在 EXPLORATION 并以 0.35 m/s 移动，`_build_attempts` 不增长，`max_build_attempts` 的 STOP_SAFE 兜底不可达。传感器真正失效时由 `Health` 判据接管，故当前不构成安全缺陷，但应另立 Issue 决定是否把 support-only 边界排除出 frontier 统计。

---

## Issue: 全局 map_version 触发近每帧重规划，30 ms 墙钟超时使 slope 行为依赖运行时序

- 日期：2026-12-02
- 场景：`slope`（机制也影响所有持续建图场景）
- 模块：`core/pipeline.py`、`core/planning/replanner.py`、`core/planning/astar.py`
- 严重程度：`规划链路阻断（已修复）`
- 状态：`规划链路已修复，场景仍未通过`

### 1. 现象

同一提交的标准 `run_sim --scene slope --steps 500` 曾稳定得到两种结果：

- x≈1.26 后长期 `REPLAN`、无命令；
- x≈1.49，保持 `NAVIGATE` 且持续向策略发送命令。

旧 `diag_live` 更会改变轨迹，因为规划失败后它额外执行慢速 A*、多组权重搜索和降级规划，不是无扰动观测。

### 2. 无额外搜索的被动诊断

新增 `run_sim --diagnostics-jsonl PATH`：

- 只记录生产路径已经执行的 A* 结果、重规划原因、FSM 转移、follower veto 和 tick 输出；
- JSONL 在仿真结束后一次性写入，运行中不做磁盘 I/O；
- 单测断言启用诊断时仍只有原本的完整搜索和降级搜索，不增加 A* 调用。

紧邻的启用/未启用诊断运行得到完全相同的最终位姿：

```
[1.4897141165095487, 0.057192868573923986, -0.03143857343550752]
```

### 3. 已确认事实

500 tick 被动 trace：

- 497 次规划调用；
- 491 次重规划，**全部**由 `map version X -> X+1` 触发；
- 完整 A*：488 成功、9 超时；
- 9 次降级搜索：4 成功、5 超时；
- 第 47–51 tick 连续 5 次完整搜索和降级搜索都在 3072 expansions 后超过 30 ms，输出 `no navigation command`；
- 完整 A* 延迟：p50 0.64 ms、p95 22.21 ms、max 34.87 ms。

因此第一阻断链已确认：

```
blocked mask 每帧变化
  -> map_version 每帧增加
  -> Replanner 每帧废弃当前计划
  -> A* 受 30 ms 墙钟预算约束
  -> 偶发完整搜索与降级搜索同时超时
  -> 本 tick 无计划、无命令
```

### 4. 根因（已证实）

`Replanner` 把任意全局 `map_version` 变化都当作当前计划失效；`pipeline`
先清空当前计划再运行 A*。持续建图时版本几乎每帧变化，因此规划频率被提升到
50 Hz；完整与降级 A* 同时超时时，系统已经没有旧计划可以继续跟踪。

### 5. 失败实验（已撤销）

第一版仅在机器人相对路径前视段被阻断或 1 s 周期到期时重规划。结果：

- 重规划 491 → 12，A* 无超时；
- `flat` 仍到达，但从 235 步退化到 265 步；
- `slope` 退化到 x≈1.26，并产生 86 次 `insufficient free run`。

原因：slope 中几乎所有计划都是随已知区域扩展的 `partial` 计划，1 s 内完全不刷新
会长期跟踪过时的局部终点。该方案证伪后已撤销，没有通过修改测试掩盖。

### 6. 最小修复

- `ReplanConfig.map_change_period_s=0.05`：按 PathFollower 文档中的 20 Hz
  控制节奏刷新地图计划，不再按 50 Hz 仿真 tick 刷新；
- 路径阻断检查从离机器人最近的路径点开始，已经走过的路径格不再被当作前方阻断；
- `ReplanDecision.keep_current` 区分安全刷新与必须废弃：地图/周期刷新先尝试生成
  replacement，成功才替换；A* 超时则保留当前安全计划。路径阻断、不可行和
  cross-track 仍立即废弃，不削弱停止或碰撞语义。

未修改 A* 30 ms 预算、启发式权重、地形阈值、可行性掩码或运动策略。

### 7. 修复后证据

500 tick slope 被动 trace：

- 重规划 171 次：160 次 `map update`，11 次 `path blocked ahead`（基线 491）；
- 完整 A* 159 成功、14 超时；降级 A* 10 成功、4 超时；
- 4 次完整+降级同时超时，但安全刷新失败时旧计划继续执行；全程仅 1 个
  NAVIGATE tick 无命令，该次由真实 `path blocked ahead` 后新规划又超时造成；
- `follower_veto` 0 次；最终 x≈1.85 m、body z≈0.51 m，已开始上坡但未到终点。

验证：196 项单元/集成测试通过；MuJoCo 相机几何 6/6；`flat` 235、
`narrow` 296、`obstacle` 237 步到达；`slope`、`stairs` 500 步未到达。
