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

## Issue: `slope` 原坡脚的局部坡度否决与坡内推进不足

- 状态：诊断复现，原场景仍未到达。生产基线 `04f015d`。
- 最小闭环复现：`python -m terrain_nav.sim.run_sim --scene slope --steps 500 --diagnostics-jsonl terrain_nav/runs/slope_speed_nav_unwrapped.jsonl`。两次闭环均停在 x=1.258 m，记录 401 次 `insufficient free run`。
- 首次否决位于 tick 97。前向射线在 0.30 m 处击中坡脚栅格 (70,59)，它在地图上已知、未被 3D 净空层拦截，唯一触发 lethal 的指标是坡度 32.45°。解析几何在同一栅格生成 29.42°，也能复现分类。绕过规划的运动能力测试表明，0.5 m/s 在坡内已有步态后也无法维持正向推进。
- 与历史 x≈1.85 m 轨迹首次分叉的搜索结果、速度扫描、地图判据和齐平闭环对照见 [能力报告 §4.5–4.6](SIM_POLICY_CAPABILITY_GAP.md#46-闭环速度与第一个否决点)。

### 全姿态工作树复测

- 原始 12° 坡从官方入口运行 500 步，最终位置 (3.582, 0.865) m，距离目标 0.961 m，未到达。在隔离对照中，将路线约束到坡中线可消除侧绕。原 ONNX 按实际路径限速执行时在坡脚停滞。较高速的实验命令可以越过坡脚，制动表现随起始状态变化。
- 独立足端支撑控制在相同物理场景从 x=0 连续爬坡，253.60 s 后停在 (3.8627, 0.0041) m。连续三秒保持四足承重，位置误差 ≤0.1374 m、航向误差 ≤0.4483°、速度 ≤0.00438 m/s。复跑两份原始日志逐字节相同。
- 隔离控制器读取仿真几何和接触力，使用独立求解的起始站姿。它没有接入正式导航。凭历史深度帧可回查全部 62 个坡面落点，按步采样其中 61 个最近一次直接观测已超过现有高程图的 5 s 新鲜度门限。当前数据仅支持隔离物理可行性结论。
- 命令、数据和 44.8 s 视频见 `terrain_nav/runs/codex_mujoco_attitude/CODEX_ACCEPTANCE.md`。本次 196 项单元和集成测试通过。

### 慢速爬坡轨迹的正式管线回放

- 场景为原始 12° 坡，使用已验证的连续爬坡轨迹重渲染深度。每约 0.40 s 调用原正式管线。输出仅记录，机器人位姿取自回放。
- 第一个导致进入 REPLAN 的跟踪器否决发生于仿真 127.485 s、机身 x=2.285 m。原因为 `insufficient free run`，正前方自由距离 0.25 m。
- x≥2.6 m 的 217 个采样均处于 REPLAN。其中 5 个无计划，212 个持有短于 1.0 m 的计划，最长 0.683 m。当前 `MIN_PLAN_LENGTH` 同时用于 MAP_BUILD 就绪和 REPLAN 恢复。晚段即使规划状态为 `ok`，短计划仍不会恢复出令。
- 此结果用于定位恢复条件与短计划的关系。尚需用原跟踪器和碰撞、制动判据核对这些短计划可否执行。

最终对照保留原跟踪及安全判据。280 个短计划中仅 6 个产生前向提议，6 个均无法通过足迹和制动距离复核。同一批数据把管线时钟缩到 1/5，第一处否决位置和坡内持续无命令现象未变。只改用支撑足估计地高后，x≥2.6 m 的相同 217 个采样有 165 次出令。第一处否决移至 x=3.630 m，当时距局部目标约 0.246 m，触发局部到达条件，距全局目标仍约 0.373 m。结果及指令见 `terrain_nav/runs/codex_mujoco_attitude/CODEX_ACCEPTANCE.md`。

在更快的 164 s 实测轨迹上复核，支撑足地高配合深度坡脚中间点消除了起步侧绕，近坡顶仍在 x≈3.64 m 首次否决。之后前向射线在 x≈3.922–3.937 m 命中未知高程格，通行性标为 lethal，3D 净空层未否决。真实坡顶 x≈3.941 m。隔离实时深度控制进一步在 127.32 s 到达并停驻，仍需验证正式链路如何选择和执行最后一段支撑内停驻。

终点转移分段发送已独立验证。原始场景从起点到实际 x=3.609 m 的支撑状态后，经过逐点验证和限速的停驻参考通过现有 MotionLink 发送，最终位置 (3.8669, 0.0037) m，连续三秒满足四足承重及误差、速度判据。七种停止时点和发送状态均实现保持，最大中断后位移 1.93 cm，含当前片段剩余 0.10 s。前段爬坡仍由隔离后端执行，正式管线如何到达这组支撑状态仍待闭环验证。

首个实时闭环使用正式导航、原 MotionLink 和隔离足端后端。原启动门限满足后才启用坡脚中间点。带参考限速的实跑 596 个正向片段均符合平面路程预算，在 x=3.605 m、前向自由距离 0.30 m 进入 REPLAN；原跟踪器最小非零速度的制动距离为 0.342 m。保持原停止语义，四足稳定，停止后最大位移 1.05 cm。独立摆动中止分支从同类拒绝时返回已承重落点，最大位移 1.25 cm。原目标尚未达到。

从原点实时闭环复跑后，已在 x=3.528 m 摆好停驻足位。在现有授权下开始终点转移，x=3.603 m 时因同一制动门限拒绝，零指令后漂移不超过 0.663 cm。同一站姿单独初始化后，隔离终点控制可达到目标容差。正式接入缺少适用于四足原地承重转移的运动授权，单独回放的 Docking 状态也不能验证三秒联合停驻条件。

另核查保持原制动门限的斜向路线。按实际平移方向加密搜索并保留原 3D 足迹，从拒绝姿态的重建地图找到 67 节点候选，末点 (3.853, -0.010) m、航向 0°，67 个节点均有独立静力支撑。实测末态初始化后的隔离控制完成转向和约 0.072 m 的首段斜移，末点 (3.628, -0.023) m，最高力矩 82.4%，仍需把实测动作与实时导航发出的转向及前进指令接上。正式管线与制动门限均未改变。

正式跟踪器将旧斜向轨迹的 61 个动作全部判为局部到达，单独把容差设为 0.15 m 的离线对照也仅得到 5 个相符指令。用实测转身后的 121 帧更新原 5 cm 高程图再规划，新的 29 个节点末点误差 0.1270 m，展开站姿搜索后均通过独立静力检查。首段转向和斜移通过 MotionLink。临近坡沿的连续转身仍缺可执行的换足衔接，仍未通过正式原始场景。

对 x=3.8655 m 的退后转身点做连续物理对照。独立初始化时通过的小角度动作在同一状态连续执行时不能稳定拼接。第一段漂到 x=3.9414 m 时已未保持四足，第二段在 x=3.9586 m 仅剩两足承重并中止。坡顶转身的下一项验证是动态支撑及终点接近方向的联合约束。

固定航向候选用原制动和足迹规则筛选，新增每段重算实测四足支撑的隔离物理对照。先调整后足再安排前足后，从记录姿态连续 9 段到 (3.84494, 0.00910) m，最小实测终点误差 0.15531 m。前足后移量与剩余机身可达距离近似等量；将转移段加长或改变末姿俯仰未解决。正式实时闭环和终点三秒停驻仍未通过。

坡沿停驻对照已复现。沿用最后的转移参考后，从实测闭环停止姿态初始化的隔离动作在终点圈内连续满足位置、速度、航向和接触要求 2.80 s；同起点按实测足位重建停驻参考为 0.72 s。保持阶段下坡回退分别为 1.08 cm 与 3.41 cm，沿用参考时峰值力矩达到限值的 99.8%，后足末帧载荷约 1.88 N 与 4.03 N。三秒停驻与正式导航仍未通过。下一项诊断区分力矩饱和、前足沿坡滑移与后足卸载的先后关系。数据和验收口径见 `terrain_nav/runs/codex_mujoco_attitude/CODEX_ACCEPTANCE.md`。

坡沿的前足位移先于力矩饱和。沿用最后转移参考时，前足达到 5 mm 位移在 0.515 s，越出目标圈在 2.80 s，首次超过 95% 力矩在 3.32 s。仅在隔离诊断副本中提高切向接触阻抗可把前足接触材料点沿坡速度约减半。保持原场景及制动、足迹规则，细化最后转移的参考点 (3.864, 0.004) m，连续复跑在隔离停驻阶段得到 3.78 s 的四足承重和联合容差窗口。至 4.30 s 时一只后足失载且位置误差回升至 0.15166 m，最后三秒脚本判据仍失败。正式导航闭环仍未通过。复现脚本与日志位置见 `terrain_nav/runs/codex_mujoco_attitude/CODEX_ACCEPTANCE.md`。

坡沿半段停留及末点细化在原场景隔离复跑中将联合停驻窗口延长至 4.135 s。最后三秒保持四足，但最大位置误差 0.150463 m，仍未通过。原 MotionLink 的斜移对照确认 5 段非零命令均在行程预算内，两次制动拒绝均发出 pending_stop 零指令，末态 x=3.74080 m、四足接触。否决发生在实测位置至参考末点的连线扫描，最小自由距离 0.30 m。只查起点时，命令方向和实际运动方向自由距离分别为 0.40 m 和 0.45 m。下一项证据需要把参考轨迹、跟踪误差和沿轨迹的制动边界一起核对。正式实时导航仍未通过。

坡沿三片段主动停稳对照已验证。保留制动、足迹和实测行程检查，原 MotionLink 发送 52 个非零片段，有一次制动否决后从四足停稳姿态重规划，最终 x=3.81966 m，距目标 0.1832 m。该末端实测有四足接触，但按原静力判据在实测姿态和参考姿态均 `static_balance`，两前足滑到 x=3.8195 和 3.8380 m。六个末态换足候选无法启动。更早在 x=3.804 m 的隔离分支能把左前足推进 5.60 cm，但机身后退 2.99 cm，右前足后滑 2.09 cm。原闭环地图加入 78 帧后，按同一支撑和偏差筛选求得的最近名义误差仍为 0.14691 m。正式导航仍待验证，下一项是连续执行中提前恢复前足支撑并实测净进度。

坡沿双前足恢复在隔离仿真验证。默认重心转移的两足换位使机身后退 10.46–12.33 cm。按靠前的静力可行姿态选取参考并将重心转移限速至 0.12 m/s 后，右前再左前的次序在两个较早姿态通过。由 x=3.60038 m 实测停姿初始化的后续连续运行，在 x=3.80387 m 开始换足，机身纵向净前移 3.04 mm，两前足前移 5.38 与 1.40 cm。原 MotionLink 前后共发送 62 个非零片段，最大实测行程 0.02165 m。仍因 0.30 m 对 0.342 m 的制动要求，在 x=3.82388 m 四足停下。另一隔离分支进入目标圈并连续满足 3.16 s，最后三秒最大误差 0.15322 m，验收仍失败。当前仍缺保留恢复后足位、在原制动条件下覆盖剩余路线并通过终点停驻的证据。

最新拒绝的 70.21° 斜移，从实测位置到几何坡沿的距离为 0.34429 m，参考末点只有 0.33518 m，低于 0.342 m 要求。原始坡沿 x=3.94121 m、高 0.55934 m，冻结观测的第一拒绝栅格中心 x=3.9375 m。重复前足或先后足再前足都未解决该晚段的完整停驻。复核两套旧局部停驻原始轨迹，17600 个冻结地图足迹采样零失败，两套完整分支最后三秒均达标；14 个中断分支最大停止后位移 0.01927 m。完整分支估计足底接触最小余量为 0.00928 m，需在实时授权中显式处理定位、测距及支撑估计误差。当前正式导航仍拒绝终点动作。相关实验与复现命令见 `terrain_nav/runs/codex_mujoco_attitude/CODEX_ACCEPTANCE.md`。

终点授权输入离线复查。较宽余量的四足停驻分支在 10 mm 平面、2° 航向偏差下，承重接触至坡沿的保守余量为 4.79 mm，未计坡沿估计误差。另一分支下界为 −7.09 mm。重放原前视相机历史和停驻的 42 帧，四足支撑区域始终没有 5 s 内的深度观测；开始停驻时距最近观测约 18–37 s，光轴投影证实支撑点位于近裁剪距离内或相机后方。隔离终点分支全程四足承重，但从实测最后落足起有最多 6.31 cm 的脚位移动。正式授权需要显式验证已承重接触的持续性和累计滑移，或补足可见性，不能将历史地形证据直接等同于实时观测。相关脚本和输出见仿真验收记录。

原相机历史坡沿复核得到左右条带的重复证据 x=3.9400 和 3.9375 m，真实坡沿 x=3.94121 m，仅作离线对照。计入 10 mm 平移和 2° 航向后，原右前足相对历史观测边界仅约 1.07 mm。降低终点参考速度未改变转移前首样本这个约束。保持 0.105 m/s 参考速度，右前落脚参考内收 5 mm 后，从前一迈步记录独立初始化完成整段隔离仿真，名义三秒位置误差 0.13805 m，七个中断分支最大位移 0.01377 m，历史边界对照的最小余量约 6.97 mm。当前正式导航终点授权保持不变，近场观测盲区和承重证据如何接入仍待验证。

右前落脚内收 5 mm 后，从原点、实时深度导航与原 MotionLink 连续复跑。已摆妥站姿，627 个非零片段的行程均未超预算。原制动在 x=3.60489 m 以 0.30 m 自由距离拒绝终点转移，四足停稳，最大漂移 6.77 mm。隔离分支迟发停止对照发现持续站立失稳：正常停止、TTL、保护停止、急停及无中断延长驻留的首次右后足卸载均为转移开始 11.465 s 后；保护停止分支随后两后足失载，隔离仿真中止。首次卸载前两个前足各后滑约 7.4 cm，机身仅下滑约 8.45 mm，力矩触及上限。按滑移后的实测足位，在目标圈前缘的 3.850–3.863 m 扫描所有本次候选姿态均遇到 `static_balance`，退到 x=3.845 m 才恢复候选。正式终点授权仍未接入，任何接入试验须涵盖此持续停驻风险。

持续承重预摆对照。保持机身参考 x≤3.56 m 后，两种顺序均不能把双后足摆到 x=3.52 m；x=3.50 m 仅右后先移完成，两前两后整体摆妥后，隔离终点最后三秒位置误差 0.14704 m，但失去四足支撑。x=3.47 m 保有四足，末三秒位置误差 0.15845 m。按实测落足、目标圈下坡侧边界和 54 组高度俯仰姿态采样，内收右前足长驻留试验与 3.50 m 后足试验分别在首次卸载前 4.185 s、3.555 s 已失去静态可行候选。另一隔离试验静态失效后直到记录结束未卸载，故该判据只能提示静态支撑储备不足。尚未验证同时满足原预摆限制与持续停驻的控制分支。脚本与原始记录见 `CODEX_ACCEPTANCE.md`。

## 对称楼梯第一轮仿真

- `stairs_symmetric` 在原上楼和顶平台之后加镜像下楼。第一轮用 6.4 cm 阶高、30 cm 踏面、1.5 m 宽、六级和 1.9 m 平台，以下楼出口后的 x=7.65 m 为目标。尺寸为当前仿真假设，比赛尺寸待确认。新增几何回归对两侧各级、平台和出口地面核对解析高度与 MuJoCo 射线高度。既有 `stairs` 的 6.4 cm 录像配置复跑末位姿与录像记录一致。
- 从相同五组起始姿态比较上楼。录像命令族通过 1/5，0.85 m/s 登梯、首阶减速、确认承重暂停均通过 0/5。原策略失败包括侧向出界、姿态超限和停滞；成功组也有立面接触。对照不支持把整个上楼阶段降速作为可靠修复。
- 从地面连续完整上楼下楼，整程始终用 1.20 m/s 意图的基线登梯后能下到地面，但越过了终点容差。进入下楼前切到 0.65 m/s 后，中心初始姿态完整通过一次。仿真 21.40 s，末三秒四足在地面，最大位置误差 0.10388 m，最大航向误差 4.00°，最大速度 0.0500 m/s 以下。平台初始化五组偏差单独复跑，下楼降速 5/5，原速度组 0/5；原速度组以末端越过容差为主。此处调用原厂策略并由实验脚本发指令，正式导航未接入。
- 从顶平台独立初始化的明确下一级目标，左右前足和三组横向偏差各跑探脚有／无对照，踏面高度准确时共 12/12 完成第一只前足承重。随后连续换两只前足均承重，尝试直接跨阶落后足时原静态查找无候选。探脚下探的仿真承重判断来自真实接触记录，落脚目标使用场景几何，尚未验证实时深度识别。

```powershell
$d = 'terrain_nav/runs/codex_mujoco_attitude'
foreach ($assistTrial in ('ascent','descent','descent_chain','descent_prestep','stock_roundtrip','stock_descent')) {
    python -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 $assistTrial "$d/stairs_symmetric_phase1_$assistTrial.json"
}
python -m pytest terrain_nav/tests -q -p no:cacheprovider
```

当前已复核 197 项单元和集成测试通过。诊断输出保存于 `terrain_nav/runs/codex_mujoco_attitude/`。

进一步的单级探脚对照中，保持原参考，独立把目标踏面的实物碰撞几何降低 6 或 10 mm 来模拟高程高估。探脚分支 300 个下探样本均触发按力反馈，但实际最低使足心比无探脚分支降低约 1.75 mm，四个分支均未建立目标足的踏面接触，机身留在支撑姿态。仅用向下力偏置的方案由此不能覆盖这两档观测误差。两前足下阶后，加入后足在上一级向前补步，两种前足次序均完成第一只后足补步，第二只仍无静态候选。下一项是用明确有界的足端位移搜索触地，并检验后足移重，当前无需据此从零训练整个运动策略。

```powershell
$d = 'terrain_nav/runs/codex_mujoco_attitude'
python -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 probe_drop "$d/stairs_symmetric_phase1_probe_drop.json"
```

## 首阶无立面撞击与有界下探

- 下探试验在三足实测支撑、目标踏面内部约束下，以 24 mm/s 下移探脚参考，最多 18 mm。检查关节范围、保留原力矩分配；检测到拟落踏面承重后停止加深，仍用最后 50 个积分样本验收四足承重和速度。6 mm 的踏面向下误差在 7.92 mm 指令位移时确认接触；10 mm 的三个横向初始位置均在 11.88 mm 时确认接触。28 mm 负例没有触地，返回 `probe_no_touchdown`。所有分支都未记录到立面接触。使用仿真接触读数、踏面几何和隔离控制器，未改变正式导航命令。
- 在 6.4 cm 对称楼梯下部，从独立的近首阶站姿执行前足抬高、越过立面、垂直落脚。两种前足先后次序都完成双前足承重，全程每 5 ms 检查未出现大于 1 N 的立面接触。加入四足移重、后足在地面补步和分别上踏面后，两种次序均实现四足登上完整首阶，仍无立面接触。直接进入第二级时，第一只前足没有静态可行的换足参考，尚未做到连续上楼。
- 下楼两只前足承重后，四足保持接触的机身前移可行。直接下后足、先补一只后足再移重，以及前足之前预摆后足，均未得出后足跨首个落差的可行参考。可以继续使用原厂策略的降速下楼作为对照，二者能力口径分开。

```powershell
$d = 'terrain_nav/runs/codex_mujoco_attitude'
python -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 probe_search "$d/stairs_probe_search_v1.json"
python -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 ascent_transfer "$d/stairs_ascent_transfer_v1.json"
python -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 ascent_multilevel "$d/stairs_ascent_multilevel_v1.json"
python -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 descent_interleave "$d/stairs_descent_interleave_v1.json"
python -m pytest terrain_nav/tests -q -p no:cacheprovider
```

197 项单元和集成测试通过。首阶与探脚是隔离仿真结论，正式导航尚未验收。

第二级接近对照在同一连续首阶轨迹之后，先尝试把前足在第一级踏面内向立面方向补步，再规划上第二级。最先补步也没有满足当前静力约束的参考，未发送动作。记录为 stairs_ascent_multilevel_approach_v1.json。

### 对称楼梯第二阶支撑与下楼后足几何诊断（2026-12-04）

- 复现时，直接上第二阶的 910 个候选都在保持落脚前四足位置的逆运动学检查中失败。第一阶踏面内向前补步的 1092 个候选中，1088 个同样无法维持现有足位，其余 4 个无法平衡。单独改变第二阶的前足落点深度，原姿态范围仍无解。
- 扩展下沉姿态搜索找到了 22 个满足端点静力约束的上楼候选。以最近目标姿态执行时，机身目标从约 0.482 m 降到 0.422 m，前七段与基线逐项一致。左前足在 41.175 s 接触第二阶，随后左后足在 41.465 s 失去预期踏面支撑，触发 `measured_support_lost`。这次摆腿期间出现执行器饱和，未记录到大于 1 N 的足端立面接触，也未达到第二阶稳定承重。
- 下楼两组起始顺序均复现左后足无法换到第一层下降踏面。第一组原搜索中，750 个姿态有 133 个无法维持原足位，28 个达不到原足位关节余量，454 个无法达到新足位，135 个存在模型穿透。135 个穿透候选同时出现同侧前后小腿重叠和后小腿穿入落差上方的平台末块。横向改变后足落点 50 mm 可避开前后小腿的重叠，当前姿态范围内仍有台阶穿透或逆运动学失败。各碰撞对按候选计数，同一姿态可以同时包含多个接触对。
- 上楼摆腿的力矩与实际支持切换可能分别限制稳定落脚。下楼需找到同时满足腿部净空和跨度的后足路径。端点静力筛查覆盖特定姿态和落点网格。

从仓库根目录运行下列诊断。输出文件通过独占创建写入，重复运行时可另选文件名。

```powershell
$d = 'terrain_nav/runs/codex_mujoco_attitude'
$env:PATH = 'D:\miniconda\envs\lesson0\Library\bin;' + $env:PATH
$py = 'D:/miniconda/envs/lesson0/python.exe'
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 ascent_multilevel "$d/ascent_multilevel_posture_v2.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 ascent_multilevel_approach "$d/ascent_multilevel_approach_posture_v2.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 descent_interleave "$d/descent_interleave_posture_v2.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/ascent_multilevel_posture_v2.json" "$d/ascent_multilevel_snapshot_v2.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/descent_interleave_posture_v2.json" "$d/descent_interleave_contacts_v3.json" --descent
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 ascent_multilevel_lower_shift "$d/stairs_ascent_lower_shift_v2.json"
```

#### 后续对照

- 在相同首阶实测状态下，按端点静态扭矩余量排序并继续做完整参考检查。第一个候选在移重参考中无法保持平衡，随后的候选通过并在真实接触仿真中让两只前足、左后足依次在第二阶稳定承重。第 13 段结束时四足踏面为 `[2,2,2,1]`，累计仿真时间 68.180 s。第 14 段右后足筛查 2184 个姿态无解，其中 1126 个产生穿透，均出现同侧前后小腿之间的穿透。此次对照验证了候选选择的效果，所选机身位置和承重分配也有变化。
- 右后足落点保持纵向位置，向外平移 25 mm 仍无参考，平移 50、75、100 mm 均得到参考。50 mm 扫描的穿透候选从 1126 个降至 11 个，全部来自台阶接触，未再出现前后小腿穿透。静力与参考检查结果须独立于运行中的稳定性验收。
- 下楼补做了机身俯仰 0°、±6° 和 ±12° 的独立端点筛查，均无可行参考。复核排除了浮点网格造成的重复采样。单独扩展高度的筛查每例有 1200 个姿态，基线为 750 个。
- 单元及集成测试共 197 项通过。端到端回归使用相同的 500 步上限，`flat` 于 235 步到达，`narrow` 于 289 步到达。

```powershell
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 ascent_multilevel_torque_margin "$d/stairs_ascent_torque_margin_v2.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/stairs_ascent_torque_margin_v2.json" "$d/ascent_rear_clearance_v2.json" --ascent-rear-scan
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/descent_interleave_posture_v2.json" "$d/descent_interleave_pitch_v2.json" --descent --pitch-scan
& $py -m pytest terrain_nav/tests -q -p no:cacheprovider
& $py -m terrain_nav.sim.run_sim --scene flat --steps 500 --diagnostics-jsonl "$d/stair_posture_regression_flat_v2.jsonl"
& $py -m terrain_nav.sim.run_sim --scene narrow --steps 500 --diagnostics-jsonl "$d/stair_posture_regression_narrow_v2.jsonl"
```

右后足向外 50 mm 的动态对照复用了相同的前 13 段，逐帧相符。第 14 段结束时仿真时间 73.920 s，四足均在第二阶承重，末尾稳定窗口满足 50 个连续采样帧。累计从独立近首阶站姿至此，没有检测到超过 1 N 的足端立面接触。第三阶仍在首个左前足换步前中止，2184 个姿态中有 381 个通过端点逆运动学和接触几何检查，随后未通过三足静力平衡。

下楼尝试在低一阶踏面上先让同侧前足前移约 28–109 mm。两个起始顺序的 6 个前足补步参考均成立。在参考的终点重测后足，所有组合都消除了同侧小腿模型重叠，但仍出现后小腿穿入高一阶踏面末块，无法生成完整后足参考。另试在同一实测状态先挪动另一只后足，三个候选落点都未产生补步参考。对俯仰 6°、12° 同时扩展下沉范围的对照也未找到可行参考。这些结果只适用于采样姿态和当前落点定义。完整上下楼的探脚策略和正式导航尚未验收。

```powershell
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 ascent_multilevel_rear_clearance "$d/stairs_ascent_rear_clearance_v2.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/descent_interleave_posture_v2.json" "$d/descent_interleave_forefoot_v3.json" --forefoot-scan
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/descent_interleave_posture_v2.json" "$d/descent_interleave_rear_stance_v3.json" --rear-stance-scan
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/descent_interleave_posture_v2.json" "$d/descent_interleave_pitch_height_v2.json" --descent --pitch-height-scan
```

下楼增加前足补步后的机身前移搜索，将 x 增量上限由 120 mm 扩展到 240 mm。在其中一个起始顺序，三个前足落点各有一个后足端点姿态满足静力筛查，机身位于原基座前方 140 mm。三个参考在后足下降段同一个采样点（第 84 点）仍发生穿透，因此未发送动作。另一个起始顺序仍无可行端点。第三阶上楼的单因素快照中，允许机身后移得到 76 个静力候选并找到完整参考。

```powershell
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/descent_interleave_posture_v2.json" "$d/descent_interleave_forefoot_forward_v2.json" --forefoot-forward-scan
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/stairs_ascent_rear_clearance_v2.json" "$d/ascent_third_balance_v2.json" --ascent-balance-scan
```

第三阶允许运动前向后移重的动态试验中，两只前足稳定踏上第三阶，左后足在第二阶向前补步。到 93.160 s 累计未观测到超过 1 N 的足端立面接触。右后足在第二阶补步的筛查中，359 个候选具备静力端点，但全部在重建当前站姿的首帧失败。用同一实测基座和同一组足位重放，零航向下最大足位误差 3.466 mm，使用实测航向 −0.02008 rad 后误差 0.027 mm，并通过当前四足静力检查。此对照在零滚转和零俯仰的姿态参考下只改变航向。

下楼在通过端点的组合上改变后足摆动路径，保留原落点并把下降开始前的足端悬空目标沿前向增加 30 mm。前足先向前补步到 x=5.665 m 或 5.705 m 时，第一个起始顺序可生成完整后足参考。第二个起始顺序的端点筛查仍无解。

```powershell
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 ascent_multilevel_backshift "$d/stairs_ascent_backshift_v2.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/stairs_ascent_backshift_v2.json" "$d/ascent_third_handoff_yaw_v3.json" --ascent-handoff-scan
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_posture_snapshot "$d/descent_interleave_posture_v2.json" "$d/descent_interleave_hover_v2.json" --descent-hover-scan
```

两次连续下楼仿真均完成前足向 x=5.665 m 的补步并稳定承重，未检测到大于 1 N 的足端立面接触。以实际补步后的足位重算，第一个起始顺序仍有可行静力端点，但后足下降第 86 个采样点发生穿透。第二个起始顺序仍未得到可行端点。后足未进入执行。静态参考的通过情况对实际补步结束姿态敏感。

```powershell
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 descent_interleave_hover "$d/stairs_descent_hover_v2.json"
```
