# terrain_nav 项目架构与技术栈（答辩版）

> 适用场景：2026 大湾区具身智能场景开发大赛·地形赛道答辩准备
> 代码基线：`1b8ac60` + 交接包 `competition_handoff_20261204`
> （`competition.py`、5 个比赛草模场景、`stairs_symmetric` 诊断场景；214 项测试）
> 阅读方式：第 0–3 节用于 5–8 分钟主讲；第 4–9 节用于回答技术追问；第 10 节是 Q&A 速查。
>
> **口径说明**：本文区分“已实现并接入运行时”“已设计/已单测但未接线”“规划中”。
> 没有实机验证的内容一律标注；不把仿真结论当成实机结论。

---

## 0. 一页速览

### 0.1 一句话

> **面向足式机器人的 2.5D 地形建图与实时局部规划系统：**
> 用深度相机在线构建高程地图和 3D 占据地图，评估坡度、台阶、落差、粗糙度和头顶净空，
> 在 30 ms 规划预算内生成地形代价A\*路径，跟踪并输出速度命令给运动控制器，
> 目标区稳定停驻。

### 0.2 比赛任务与分工边界

- 比赛：足式机器人在设障场地内沿指定路线自主通行，按自主移动、通过障碍、行进情况、到达终点评分。
- 本仓库负责：**地形建图 + 路径规划 + 速度命令下发 + 安全停止语义**。
- 队友/厂商套件负责：**步态、爬楼、运动控制**。
- 现场约束：**必须自主建图，无预置地图**；场地布局、路线形式、评分细则未下发（审计记录为 UNKNOWN）。
- 当前阶段：拿不到实机，全部在 MuJoCo 中开发；实机适配层 `adapters/dobot/` 为空。

### 0.3 技术栈（实际运行版本）

| 层 | 选型 | 版本/说明 |
|---|---|---|
| 语言 | Python | 3.10.19（Miniconda `lesson0`） |
| 数值计算 | NumPy | 2.2.6 |
| 科学计算 | SciPy | 1.15.3（`ndimage` 滤波/连通域、`cKDTree` ICP） |
| 物理仿真 | MuJoCo | 3.17.0（200 Hz 物理） |
| 策略推理 | ONNX Runtime | 1.23.2，CPUExecutionProvider |
| 机器人模型 | Dobot Rover X1 Explorer | 官方 `dobot_quad.xml`，12 执行器 |
| 运动策略 | `policy_1.onnx` | 764,353 B；SHA256 `23D0F713…DCD7ACCA`；输入 `[1,48]`，输出 `[1,12]` |
| 测试 | pytest | 214 项通过 |
| 工程 | Git（私有 `terrain-nav`）、PowerShell、conda | 无 ROS / Nav2 / DDS / Isaac Sim |

### 0.4 三个关键数字

- **214** 项单元测试通过（196 个 `def test_` + 参数化）。
- **50 Hz** 导航/策略闭环（0.02 s tick）；MuJoCo 物理 200 Hz。
- **30 ms** 单次规划墙钟预算（加权 A\*，w=8）。

### 0.5 当前状态（本次复跑）

| 场景 | 结果 | 说明 |
|---|---|---|
| flat | **到达**，235 步 | 基线回归 |
| narrow | **到达**，289 步 | 0.90 m 通道 |
| obstacle | **到达**，237 步 | 曾冻结，已修复 |
| slope | 未到达 | 12° 原坡；仿真策略能力 + 坡脚误判 |
| stairs | 未到达 | 0.15 m 阶高；策略越级能力 + E11 地图混叠 |

> 结论：导航链路在平地和通道场景端到端可用；两个困难场景的剩余瓶颈已定位到
> **运动策略能力**和**地图表示**，不是规划器“不会算”。
>
> 另：本分支新增 `stairs_symmetric` 诊断场景（上楼 + 顶平台 + 镜像下楼），
> 用于隔离仿真研究上下楼；其 6.4 cm/0.27–0.30 m 等尺寸是实验假设，**不是**比赛场景，
> 也未接入正式导航。
>
> 比赛草模（交接包 `competition_handoff_20261204`）：`competition_arch` 到达（177 步），
> `competition_arena` 平地冒烟到达（79 步）；`competition_stairs`（250 步，x=0.851，`replan`）
> 与 `competition_ramp`（250 步，x=1.355，仍在第一段上坡）未到达平台；`competition_wood`
> 的连续越障与整场路线尚未验收。当前专项是 **右脚先迈登台失稳 + 平台 90° 转向**。

---

## 1. 系统总览

### 1.1 设计原则

1. **core 纯算法**：`core/` 不依赖 MuJoCo、仿真适配器或实机 SDK，便于单测和替换。
2. **契约先行**：跨模块数据结构集中在 `core/types.py`，坐标系、单位、新鲜度语义写死。
3. **适配器隔离**：仿真依赖留在 `adapters/sim_mujoco/`；实机依赖留在 `adapters/dobot/`（待实现）。
4. **唯一运动出口**：只有 `MotionLink` 能向机器人发运动命令，避免第二个出口绕过安全语义。
5. **安全优先**：未知不可走；lethal/净空优先于支撑域；停止语义不因“让它继续走”而削弱。
6. **诊断可观测**：每次状态切换、重规划、follower 否决都可输出结构化事件。

### 1.2 分层架构图

```mermaid
flowchart TB
    subgraph ENTRY["入口 / 运行循环"]
        SIM["sim/run_sim.py<br/>MuJoCo 50 Hz 闭环"]
        REAL["adapters/dobot/<br/>实机适配（未实现）"]
    end

    subgraph ADAPTER["适配层"]
        MJ["adapters/sim_mujoco/<br/>模型 · 相机 · ONNX 策略 · 场景"]
    end

    subgraph CORE["core/ 纯算法（不依赖 MuJoCo）"]
        PER["perception<br/>depth / pose"]
        MAP["mapping<br/>occupancy / elevation / traversability"]
        PLAN["planning<br/>astar / footprint / simplify / smooth / speed / replanner"]
        CTRL["control<br/>path_follower / motion_link"]
        SAFE["mission & safety<br/>state_machine / dock"]
        PIPE["pipeline.py<br/>装配 + tick"]
    end

    SIM --> PIPE
    REAL -.-> PIPE
    MJ --> SIM
    PIPE --> PER
    PIPE --> MAP
    PIPE --> PLAN
    PIPE --> CTRL
    PIPE --> SAFE
    CTRL --> ML["MotionLink<br/>唯一运动出口"]
    ML --> ROBOT["机器人 / 策略"]
```

**看图要点**：

- `core/` 不出现 `import mujoco`；MuJoCo 只在 `adapters/sim_mujoco/` 和 `sim/` 中出现。
- `pipeline.py` 是装配点，不是算法层；它按顺序调用各模块。
- 实机路径是设计好的虚线：`adapters/dobot/` 目前只有空 `__init__.py`。

### 1.3 运行时数据流图

```mermaid
flowchart LR
    D["深度图 320×240<br/>z-depth"] --> BP["反投影<br/>optical→body"]
    POSE["位姿 x,y,yaw<br/>+ 姿态"] --> W["世界点云"]
    BP --> W

    W --> OCC["3D 占据<br/>log-odds + DDA"]
    W --> ELE["2.5D 高程<br/>Kalman + 5×5 中值"]

    OCC --> CLR["净空 clearance<br/>地面以上自由高度"]
    ELE --> TRV["可通行性<br/>坡度 / 台阶 / 落差 / 粗糙度"]

    CLR --> COST["代价 + lethal<br/>净空 < 0.60 m 阻断"]
    TRV --> COST

    COST --> SUP["支撑域<br/>统一可行性 isfinite(cost)"]
    SUP --> AST["加权 A* w=8<br/>30 ms / 150k"]
    AST --> SIMP["简化 + Bezier 平滑<br/>足迹校验"]
    SIMP --> SPEED["速度上限<br/>v_max·clip(2/cost, 0.2, 1)"]
    SPEED --> FOL["纯跟踪<br/>lookahead + cross-track"]
    FOL --> CMD["VelocityCommand<br/>vx, vy=0, wz"]
    CMD --> ML["MotionLink<br/>0.20 s 开环段 / 三级停止"]
    ML --> RB["机器人"]

    FSM["状态机<br/>MAP_BUILD / NAVIGATE / REPLAN / EXPLORATION"] -.-> AST
    FSM -.-> FOL
```

**看图要点**：

- **两个地图**：2.5D 高程管“地形形状”，3D 占据管“头顶净空”。单靠高程会把低矮结构当可走；
  单靠 3D 会把台阶当墙。
- **一次规划**：代价图 → A\* → 简化/平滑 → 速度上限 → 跟踪。
- **安全环**：lethal、净空、足迹、follower veto、MotionLink 停止，层层兜底。

---

## 2. 一次 tick 的完整链路

入口：`NavigationPipeline.tick(now_ns, pose_xyyaw, points_world, *, pose_confidence, sensor_age_s, dt, ground_z)`。

| 步骤 | 做什么 | 关键实现 |
|---|---|---|
| 1 | 计算传感器原点 | `[pose.x, pose.y, ground_z + 0.40]` |
| 2 | **种子补盲** | `_seed_under_robot`：脚下 0.55 m 圆盘 + 0.95×0.30 m 前向条带；相机看不到脚下，不补就永远无法起步 |
| 3 | **地图更新** | 3D 占据：log-odds + 批量 DDA；2.5D 高程：Kalman 融合 |
| 4 | **可通行性** | 坡度/台阶/落差/粗糙度 → `cost` + `lethal`；未知格不可走 |
| 5 | **净空** | `clearance_above`：地面以上自由高度；`< 0.60 m` 的格设为 `inf` |
| 6 | **统一可行性掩码** | `blocked_now = ~isfinite(map_cost)`；`_apply_support` 只在机器人局部打开未知格；lethal/净空优先 |
| 7 | **map_version** | 只有“地图中的阻断集合变化”才 bump；支撑域（随位姿变化）不 bump |
| 8 | **重规划决策** | `Replanner.should_replan`：无计划 / infeasible / 前视 30 格被阻断 / 周期 1 s / map 变化 0.05 s |
| 9 | **规划** | `_make_plan`：目标改投（4 连通分量）→ 加权 A\* → 简化 → 平滑 → 速度上限 |
| 10 | **状态机** | `MAP_BUILD / NAVIGATE / REPLAN / EXPLORATION / DEGRADED / STOP_SAFE / E_STOP` |
| 11 | **跟踪** | `PathFollower.compute`：pure pursuit + cross-track + free-run 安全检查 |
| 12 | **输出** | `VelocityCommand(vx, vy=0, wz, plan_id, map_version, ttl_ms=100)` |

**频率与网格**：

| 项 | 值 |
|---|---|
| 导航 tick | 0.02 s（50 Hz） |
| MuJoCo 物理 | 200 Hz（dt=0.005） |
| ONNX 策略 | 50 Hz（decimation=4） |
| 高程网格 | 0.05 m；`run_sim` 200×120 = 10×6 m |
| 占据网格 | 0.10 m；`run_sim` 160×120×24 = 16×12×2.4 m |
| 到达判定 | `run_sim` 用 2D 距离 < 0.25 m（不是稳定停驻） |

---

## 3. 核心数据契约

文件：`terrain_nav/core/types.py`，`CONTRACT_VERSION = 3`。

### 3.1 坐标与单位

- 遵循 REP-103 / REP-105。
- world / body：**x 前、y 左、z 上**。
- 相机光学系：**z 前、x 右、y 下**。
- 四元数：**wxyz，标量在前**。
- 单位：m、rad、s、ns（int）。
- 高程网格 `rc`：**row = x，col = y**（早期踩过把 y 当 x 的坑）。

### 3.2 关键契约

| 契约 | 作用 | 关键字段/说明 |
|---|---|---|
| `RawTelemetry` | 原始遥测，逐字保存 | `pos_body` 明确标注“参考系未文档化”，故意不放进 `PoseEstimate`，防止下游误当世界位姿 |
| `PoseEstimate` | 带 frame/置信度的位姿 | `parent_frame`、`child_frame`、`position`、`quat_wxyz`、`linear_velocity`（parent frame）、`angular_velocity`（child frame）、`confidence`、`valid` |
| `SensorFrame` | 一帧传感器数据 | `kind`、`encoding`、`depth_scale`、`K`、`T_body_sensor`（光学→机体，完整 4×4）、`min_range/max_range` |
| `PathPlan` | 规划结果 | `waypoints`、`headings`、`speed_limits`、`curvature`、`posture`、`goal_xy`、`status`（`ok/partial/infeasible`） |
| `VelocityCommand` | 速度命令 | `vx/vy/wz`、`plan_id`、`map_version`、`ttl_ms=100`；**TTL 只是应用层，机器人不认** |
| `CommandExecutionStatus` | 命令生命周期 | `pending → completed / rejected / timeout` |
| `TerrainMap`、`RouteSpec` | 地图/路线契约 | 已定义，但当前运行时不消费（见第 8 节） |

### 3.3 为什么契约先行

- 跨模块字段、单位、坐标系只写一次；改字段必须 bump `CONTRACT_VERSION`。
- `to_dict/from_dict` 带版本校验，避免旧格式悄悄混入。
- 适配器可替换：仿真和实机只要满足同一契约，上层算法不改。

---

## 4. 模块详解

> 每个模块按“职责 → 输入 → 输出 → 关键算法/参数 → 文件”讲。

### 4.1 感知

#### `core/perception/depth.py` — 深度反投影

- **输入**：深度图（`16UC1` 或 `32FC1`）、内参 `K`、`T_body_sensor`。
- **输出**：机体坐标系下的 3D 点云。
- **关键事实**：
  - 深度是 **z-depth（沿光轴）**，不是径向距离：`x=(u-cx)z/fx`、`y=(v-cy)z/fy`、`z=z`。
  - 无效像素直接丢弃，不做填充（填一个远点会“凿”出虚假自由空间）。
  - 光学→机体：`body x = optical z`、`body y = -optical x`、`body z = -optical y`。
  - 标定安装：`T_offset @ OPTICAL_TO_BODY_4`，不是裸单位阵。
- **文件**：`core/perception/depth.py`。

#### `core/perception/filter.py` — 点云滤波库

- 提供 `crop_range`、`remove_self`、`remove_below`、`voxel_downsample`、`limit_points`。
- **注意**：该模块只在单测中使用，生产链路没有调用它；现场不要误以为它在跑。

#### `core/perception/pose.py` — 位姿估计

- **现状**：实现的是 `MapICP`（2D 点对点 ICP）和 `PoseEstimator`（预测 + ICP 校正 + 质量门），
  不是独立的 `SdkPose` / `DeadReckoning` 类（这两个名字只出现在模块文档字符串里）。
- **质量门**：内点率 ≥ 0.60、RMS ≤ 0.10 m、单次平移跳变 ≤ 0.50 m、旋转跳变 ≤ 20°；
  不合格的校正**不应用**，只降低置信度，连续失败 3 次标 `valid=False`。
- **现状**：`PoseEstimator`/`MapICP` 只被单测引用，仿真直接用 MuJoCo 真值 `qpos`；
  实机位姿来源尚未接线（见第 8、9 节）。
- **文件**：`core/perception/pose.py`。

### 4.2 建图

#### `core/mapping/occupancy.py` — 3D 占据栅格

- **作用**：表达“某个体素是否被占据”，用于头顶净空和自遮挡判断。
- **模型**：
  - log-odds 贝叶斯更新：`p_hit=0.70`、`p_miss=0.40`、`p_min=0.12`、`p_max=0.97`。
  - 未观测体素按时间衰减：`lambda=0.01 s⁻¹`（e 折约 100 s）。
  - 每次更新后 clamp 到 `[l_min, l_max]`。
- **射线**：3D DDA；生产用向量化批量版本 `integrate_points`，一次推进所有射线；
  miss 更新到端点前，端点记 hit；无返回值不“凿”空间。
- **净空**：`clearance_above(ground, p_occ=0.6, max_height=1.5)`：
  从地面格向上找第一个占据体素，返回高度差；地面未知则 NaN。
- **分辨率**：0.10 m；`run_sim` 16×12×2.4 m。
- **文件**：`core/mapping/occupancy.py`。

#### `core/mapping/elevation.py` — 2.5D 高程图

- **作用**：表达“地面在哪里”，是坡度/台阶/粗糙度的来源。
- **融合**：
  - 每个 XY 格取点云中位高度 `z_med`；用 MAD 估计测量方差
    `var_meas = clip((1.4826·MAD)², 1e-4, 0.01)`。
  - Kalman：`K = var/(var+var_meas)`；`h ← (1-K)h + K·z_med`；
    `var ← (1-K)·var`（注意不是 `K·var`，文档计划里写错过）。
  - 时间门控：`|z_med - h_pred| ≥ 0.30 m` 时不融合，只留在占据图。
  - 新格预测高度用 `robot_ground_z`。
- **空洞填补**：距真实测量 ≤ 2 格的洞继承高度、hits、时间戳、方差，避免稀疏点云让 3×3 拟合全 NaN。
- **新鲜度**：`known = 已填 & age < 5 s & hits ≥ 2 & 有效方差 < 0.05`；方差随真实时间增长
  `var + 1e-4·age`，不是按帧衰减。
- **派生量**：
  - 坡度：先 5×5 中值滤波，再做 3×3 最小二乘平面拟合；至少 5 个有效邻居，否则 NaN。
  - 台阶：4 邻域高度差，取最大上升/下降。
  - 粗糙度：5×5 高通残差 RMS。
- **滚动窗口**：`recentre()` 已实现（按整格平移、清空新边界），但当前运行时**从未调用**。
- **文件**：`core/mapping/elevation.py`。

### 4.3 可通行性（`core/mapping/traversability.py`）

- **输入**：高程图派生量 + 当前时间。
- **输出**：`cost`（+inf 不可走）、`lethal`、`free`、`obstacle_distance`、坡度/台阶/落差/粗糙度。
- **阈值**：

| 指标 | soft | lethal |
|---|---|---|
| 坡度 | 15° | **28°** |
| 上升台阶 | 0.06 m | **0.16 m**（额定） |
| 下降落差 | 0.10 m | **0.16 m** |
| 粗糙度 | 0.02 m | 0.10 m 且坡度 > 10° |

- **step-dominated 抑制**：`rise > 0.06` 或 `drop > 0.10` 时，3×3 拟合的坡度无效
  （跨台阶会读出约 58°），用台阶指标替代坡度。这样 8–15 cm 的台阶不会被坡度项误杀。
- **迟滞**：lethal 需要连续 2 帧一致，单帧深度噪声不能把路切断。
- **代价**：
  `cost = 1 + 3·c_slope + 6·c_step + 5·c_drop + 2·c_rough + 2.5·c_obs`；
  `free = known & ~lethal`；`cost` 在 free 外为 `+inf`。
- **未知格不可走**：`free` 不含未知；探索是独立行为，不是代价项。

### 4.4 规划

#### `core/planning/astar.py` — 加权 A\*

- **图**：2D 代价栅格（0.05 m），8 邻域；正交 1.0、对角 √2。
- **启发式**：octile 距离；`f = g + w·h`。
- **生产权重**：`w=8`（`PLAN_WEIGHT`）。w=2 在 4 m 查询上需要 96–242 ms，超过 30 ms 预算。
- **预算**：`timeout_s=0.03`、`max_expansions=150000`；每 **512 次扩展**才检查一次时钟。
- **对角角落规则**：对角移动要求两个正交邻居都可行，防止从两个斜向障碍之间“挤过去”。
- **明确不做**：转弯代价（8 邻域无航向状态，转弯在平滑阶段处理）；不声称最优性（w=8 是次优）。
- **文件**：`core/planning/astar.py`。

#### `core/planning/footprint.py` — 足迹

- **规格**：0.75 m × 0.40 m，0.05 m 动态余量，0.10 m 栅格，72 个航向（5°）。
- **为什么用填充掩码**：稀疏周界采样会漏掉车身内部的细柱；填充 5 cm 掩码不会。
- **为什么矩形 + 软圆形**：圆形大到包住 0.75 m 车身（r=0.38 m）会让 0.90 m 通道不可通行；
  矩形是硬真值，圆形只做代价场软引导。
- **sweep**：沿线段和航向插值，步长 0.2 格 = 0.02 m；任何一格出界/未知/净空不足即失败。
- **文件**：`core/planning/footprint.py`。

#### `core/planning/simplify.py` — 路径简化

- 先去共线点（1° 容差），再 Douglas-Peucker（epsilon 1.6 格 = 0.08 m）。
- **安全规则**：每次捷径都要 `line_free` 检查；不通过就保留原段，绝不为了平滑而穿障碍。

#### `core/planning/smooth.py` — 拐角平滑

- 每个内角用二次 Bezier 圆角；半径默认 5 格（pipeline 用 4 格 = 0.20 m），采样 6 点。
- 整段用足迹 sweep 校验；失败就半径减半重试，最多 3 次；仍失败保留尖角。
- **尖角永远安全**；平滑只是舒适性。

#### `core/planning/speed_profile.py` — 速度剖面

- 公式完整：`v_curv`、`v_terrain`、`v_cap`、`v_safety`、`compose`、加速度限制。
- **生产实际只用** `v_safety`/`d_brake`：
  `d_brake(v) = v²/(2·1.2) + 0.30v + 0.30`。
- **注意**：`v_terrain`/`v_curvature`/`v_cap`/`compose`/`apply_accel_limits` 目前只在单测；
  pipeline 的速度上限是 `v_max·clip(2.0/max(cell_cost,1.0), 0.2, 1.0)`。
- **参数**：`v_ref=1.0`、`a_lat_max=0.6`、`a_dec=1.2`、`t_lat=0.30 s`（假设）、
  `d_margin=0.30 m`、`v_stop_threshold=0.12 m/s`（假设）。
- **文件**：`core/planning/speed_profile.py`。

#### `core/planning/replanner.py` — 何时重规划

触发顺序：

1. 没有计划；
2. `status == "infeasible"`（`partial` 是正常状态，不强制重规划）；
3. cross-track > 0.40 m；
4. 机器人所在路径索引往后 30 格（1.5 m）内有出界/不可行格 → **前方真阻断**，丢弃旧计划；
5. map_version 变了但没有路径几何 → 立即重规划；
6. map_version 变了且距上次计划 ≥ 0.05 s → `map update`，**保留旧计划直到新计划成功**；
7. 距上次计划 ≥ 1.0 s → `periodic`，同样 `keep_current`。

> “保留旧计划”是 `04f015d` 的修复：A\* 超时不应把安全计划扔掉。

### 4.5 控制

#### `core/control/path_follower.py` — 纯跟踪

- **输入**：`PathPlan`、位姿、统一可行性掩码 `free`、高程原点/分辨率。
- **pure pursuit**：
  - 参考速度 `v_ref = min(plan.speed_limits[seg], 1.0)`；
  - 前视距离 `ld = clip(0.55 + 0.60·v_ref, 0.50, 1.40)`；
  - 投影到路径，取弧长 `ld` 处为目标点；
  - `κ = 2·y_local/ld²`；`wz = clip(v_ref·κ + clip(0.80·y_local, ±0.20), ±0.90)`。
- **安全**：
  - 横向误差 > 0.50 m → `cross-track` abort；
  - 沿当前航向测连续自由距离（最多 4.0 m，步长 0.05 m）；
  - `v = min(v_ref, v_safety(free_run))`；
  - `v < 0.12 m/s` → 不发命令，原因 `insufficient free run`。
- **横向速度**：`vy` 恒为 0（未用全向能力）。
- **veto 原因**：`path too short`、`cross-track`、`insufficient free run`。

#### `core/control/motion_link.py` — 唯一运动出口

- **设计事实**：实机 `velocity_sequence` 是**开环、定长段**调用；机器人执行完整个段，不认 TTL。
  因此**段时长是唯一真实安全参数**：最坏额外行程 = `v · segment_s`。
- **参数**：`segment_s=0.20`、`rate_hz=5.0`、`gait="walk"`、`speed_ratio=60`、
  安全停 3 个零段、`zero_retries=2`（未读取）。
- **命令槽**：长度 1 的邮箱，最新命令覆盖旧命令，`dropped` 计数。
- **三级停止**：
  - `RUN`：正常发段；TTL 过期发零段；
  - `SAFE`：连续 3 个零段，然后 `balance_stand()`；
  - `EMERGENCY`：不发任何命令，等待人工确认。
- **注意**：`passive()` 会让机器人软倒，永远不是停止。
- **线程**：单 daemon 线程，5 Hz 调用 `step_once()`；单测验证所有调用来自同一线程。

### 4.6 任务与安全

#### `core/safety/state_machine.py` — 12 态状态机

- 状态：`BOOT / CALIBRATE / STAND / MAP_BUILD / NAVIGATE / DEGRADED / REPLAN /
  EXPLORATION / DOCK / DONE / STOP_SAFE / E_STOP`。
- 关键阈值：深度 0.20 s、位姿 0.20 s、IMU 0.05 s 过期；未知比例 > 0.40 降级、> 0.70 安全停；
  cross-track > 0.40 降级；rollover > 30°、电量 < 15%、SDK 故障 → E_STOP；
  `max_replan_failures=3`、`max_build_attempts=100`。
- `MAP_BUILD` 退出条件：有 ≥ 1.0 m 的可行路径、制动可行、足迹清晰、位姿有效且置信度 ≥ 0.5。
- **当前接线程度**：pipeline 只填了部分 `Health`（`pose_valid=True`、lidar/imu age=0），
  rollover/电量/SDK/未知比例等触发在运行时尚不可达（见第 8 节）。

#### `core/mission/dock.py` — 停驻

- 状态：`APPROACH → ALIGN → SETTLE → HOLD → DONE/ABORT`。
- 参数：接近 0.6 m、对齐 10°、settle 0.10 m/s、位置容差 0.10 m、保持 3 s、漂移 0.05 m。
- **当前接线程度**：已实现并单测，但 pipeline 构造后从未调用 `update`，`PipelineOutput.dock`
  从未赋值，运行时不可达。

### 4.7 装配（`core/pipeline.py`）

- 职责：按 tick 顺序调用感知/建图/规划/控制，管理计划、状态、命令 ID、诊断。
- 三个关键设计：
  1. **支撑域**：只打开机器人 0.55 m 圆盘 + 0.95×0.30 m 前向条带内的未知格；
     lethal/净空永远优先。
  2. **统一可行性掩码**：planner、frontier、follower 都用 `isfinite(cost)`，
     避免“frontier 候选可达但 A\* 不可达”的历史 bug。
  3. **map_version 限频**：只有地图“阻断集合”变化才 bump，支撑域不算；
     重规划按 0.05 s / 1.0 s 限频，A\* 超时保留旧计划。

### 4.8 适配与入口

#### `adapters/sim_mujoco/`

| 文件 | 职责 |
|---|---|
| `model.py` | 加载官方 `dobot_quad.xml` + STL；以 `MjSpec` 程序化添加前向深度相机（fovy 60°、下俯 15°、安装 `(0.38,0,0.10)`）；强制 200 Hz 物理 |
| `controller.py` | ONNX 策略推理：48 维观测 → 12 维动作；PD `kp=10/kd=1`；action_scale 0.25；50 Hz 策略 / 200 Hz 力矩 |
| `scenarios.py` | 参数化场景：flat / narrow / obstacle / slope / stairs / stairs_symmetric / goal + 5 个比赛草模；地形用 box 原语 |
| `competition.py` | 比赛草模几何：`CompetitionParams` 集中管理台阶/坡道/拱洞/围挡尺寸与布局 |
| `assets/` | 官方 XML、5 个 STL、`dobot.yaml`；`policy_1.onnx` 在 `policies/` |

#### `sim/run_sim.py`

- 50 Hz 闭环：渲染深度 → 反投影 → 光学→机体 → 世界 → `pipe.tick` → 命令 → `controller.step`。
- 成功判定：2D 距离 < 0.25 m（**不是**稳定停驻）。
- CLI：`--scene`、`--steps`、`--goal`、`--viewer`、`--diagnostics-jsonl`。
- 诊断 JSONL：每 tick 的位姿、状态、原因、地图版本、计划 ID/状态、命令。

#### `adapters/dobot/`

- 当前只有空 `__init__.py`；没有实机 SDK 调用。
- 已确认的高层 API：`velocity_sequence(vel_seq, gait, speed_ratio, stand_down_after)`，
  `gait ∈ {walk, flying_trot, rl}`；`set_obstacle_avoidance(enable)`；`set_target_state()`。
- 关键未知：是否有 50 Hz 流式速度接口；`velocity_sequence` 是否阻塞到段结束。

---

## 5. 技术栈与机器人/仿真参数

### 5.1 机器人

| 项 | 值 |
|---|---|
| 型号 | Dobot Rover X1 Explorer（四足，12 自由度） |
| 执行器 | 12 个力矩电机，顺序 FL/FR/RL/RR，每腿 abad/thigh/calf |
| 力矩上限 | 23 / 23 / 55 N·m |
| 默认站姿 | FL/FR `(0, 0.84, -1.30)`；RL/RR `(0, 0.75, -1.22)` |
| PD | `kp=10`、`kd=1` |
| 动作 | 12 维，clip ±100，scale 0.25，加到默认站姿 |
| 观测 | 48 维：线速度 3 + 角速度 3 + 重力 3 + 命令 3 + 关节位置 12 + 关节速度 12 + 上一动作 12 |
| 频率 | 物理 200 Hz；策略 50 Hz（decimation 4） |
| 策略文件 | `policy_1.onnx`，764,353 B，SHA256 `23D0F713…DCD7ACCA` |

### 5.2 相机

| 项 | 值 |
|---|---|
| 类型 | 仿真深度相机（`front_depth`） |
| 分辨率 | `run_sim` 320×240（`DepthCamera` 默认 640×480） |
| 视场 | fovy 60°，方形像素 |
| 内参 | 320×240 时 `fx=fy≈207.85`、`cx=160`、`cy=120` |
| 安装 | `(0.38, 0, 0.10)`，下俯 15° |
| 深度 | z-depth（沿光轴），`run_sim` 有效范围 0.25–5.0 m |
| 外参 | `CAMERA_T = R_pitch(15°) @ OPTICAL_TO_BODY_4` + 安装平移 |

### 5.3 场景（`scenarios.py`）

| 场景 | 几何 | 备注 |
|---|---|---|
| flat | 无额外地形 | 平地基线 |
| narrow | 通道净宽 0.90 m，长 4.0 m，墙厚 0.10 m、高 0.60 m | 通道 |
| obstacle | 6 个随机盒子，x∈[1.5,5.0]、y∈[-1.2,1.2]，半边长 0.10–0.30 m | 曾冻结 |
| slope | 12°，长 2.5 m，宽 1.4 m，4 cm 厚板 | 原始坡 |
| stairs | 6 级，rise 0.15 m，tread 0.30 m，宽 1.5 m；顶部 1.9 m 平台（高 0.9 m） | 原始楼梯 |
| stairs_symmetric | 与 `stairs` 同参数，另加镜像下楼；默认总长约 5.5 m | **诊断场景**：研究上下楼，不是原比赛场景 |
| competition_stairs | 4 级含平台，阶高约 75 mm，踏面 180 mm，净宽 900 mm；平台 1000×900 mm，顶高 300 mm | 比赛草模（尺寸暂定） |
| competition_ramp | 2.0×1.0 m 多折面坡道 + 顶平台；折点依次为 `(0,0)/(0.55,0.14)/(1.00,0.14)/(1.18,0.07)/(1.43,0.07)/(2.00,0.30)` | 比赛草模（尺寸暂定） |
| competition_arch | 拱洞净宽 0.90 m、最高净空 0.85 m、纵深 0.90 m | 比赛草模（尺寸暂定） |
| competition_wood | 楼梯 → 共享平台转向 → 复合坡道 | 比赛草模（组合） |
| competition_arena | 木质组合 + 拱洞 + 外围围挡/隔断 | 比赛草模（整场） |
| goal | 0.70×0.70×0.01 m 标记 | 目标区 |

- 目标默认 `(4.0, 0.0)`；场景几何是“参数化近似”，真实赛道未公布。

### 5.4 环境坑（现场/换机必看）

- 必须用 `D:\miniconda\envs\lesson0\python.exe`，不要用裸 `python`。
- 必须把 `...\Library\bin` 放到 `PATH` 最前，否则 NumPy 矩阵乘会崩解释器（`0xc06d007f`）。
- MuJoCo 不能打开非 ASCII 路径；资产已镜像到 `%PUBLIC%\terrain_nav_assets`。
- 没有 `requirements.txt`/`pyproject.toml`；参数都在 dataclass 默认值里。

---

## 6. 关键设计决策（答辩重点）

### 6.1 为什么两个地图？

- 2.5D 高程：表达地面起伏，适合坡度/台阶/粗糙度。
- 3D 占据：表达头顶/侧向障碍，适合净空。
- 只有高程：低矮横杆、悬空结构会被当成可走。
- 只有 3D：台阶会被当成“墙”，无法表达可跨越的高度。
- 两者在 `pipeline` 里合成为一个代价图，净空和 lethal 优先生效。

### 6.2 为什么统一可行性掩码？

- 历史 bug：frontier 用高程层 `free`，A\* 用净空过滤后的 `cost`，两者在地图边界不一致，
  导致“frontier 候选可达但 A\* 永远不可达”，机器人卡死。
- 现在 planner、frontier、follower 全部用 `isfinite(cost)`；支撑域只改未知格，不改 lethal/净空。

### 6.3 为什么支撑域/种子补盲？

- 前向相机看不到脚下，起点格永远不会被观测到。
- 机器人静止超过 5 s，支撑格会过期；不重新声明，规划器会认为“脚下不可走”，永远不动。
- 支撑域只打开机器人局部 0.55 m 圆盘 + 0.95×0.30 m 前向条带内的未知格；
  这是显式假设（假设该条带近似平地），写进了配置注释。

### 6.4 为什么重规划要“保留旧计划”？

- A\* 有 30 ms 墙钟；同一输入可能成功也可能超时。
- 地图更新/周期重规划失败时，如果直接丢掉旧计划，机器人会在安全路径上突然停车。
- 现在 `map update`/`periodic` 失败保留旧计划；只有“前方 30 格真被阻断”才丢弃。

### 6.5 为什么唯一运动出口 + 三级停止？

- 实机 SDK 是开环定长段，命令发出后机器人会执行完；TTL 不起作用。
- 段时长是唯一真实安全参数：最坏额外行程 = `v·0.20 s`。
- 多出口会绕过 `pending_stop`/`SAFE`/`EMERGENCY`，所以只有 `MotionLink` 能发运动命令。

### 6.6 为什么 step-dominated 抑制？

- 3×3 平面拟合跨过台阶会读出约 58° 的假坡度，导致所有台阶都被判 lethal。
- 当 `rise > 0.06` 或 `drop > 0.10` 时，用台阶指标替代坡度；
  这样 8–15 cm 的台阶保持可通行，而真实 28° 坡仍被坡度项拦截。
- 局限：0.15 m/0.30 m 楼梯在 5 cm 融合 + 5×5 中值下，单格 rise 只有 0.057 m，
  刚好低于 0.06 m，抑制不触发 → E11（见第 9 节）。

### 6.7 为什么 A\* 用 w=8？

- w=2 在 4 m 查询上需要 96–242 ms，超过 30 ms 实时预算。
- w=8 把搜索压到预算内；代价图和 lethal 仍然强制，只是不保证最优。
- 这是“实时性优先”的工程取舍，答辩时要主动说明，不要说“最优”。

### 6.8 为什么契约先行/适配器隔离？

- 仿真和实机共享同一套算法；差异只在适配层。
- 跨模块字段/单位/坐标系只写一次，改字段必须 bump `CONTRACT_VERSION`。
- 单元测试不依赖 MuJoCo，214 项可以在十几秒内跑完。

---

## 7. 验证与实测

### 7.1 测试分层

| 层级 | 内容 | 现状 |
|---|---|---|
| 单元测试 | 17 个文件、214 项；覆盖 A\*、足迹、高程、占据、跟踪、状态机、MotionLink 等 | 全部通过 |
| 集成测试 | `test_pipeline.py`：合成点云 → 规划 → 命令 | 通过；不含 MuJoCo |
| 冒烟测试 | `tools/smoke_mujoco.py`：相机几何 6 项 | 通过 |
| 端到端 | `sim/run_sim.py` 五场景 | 3/5 到达 |
| 指标 | 规划时延、速度跟踪、能力包线 | 见下 |

> **答辩口径**：单测通过 ≠ 端到端通过；场景结果单独列。

### 7.2 场景结果（本次复跑，500 步）

| 场景 | 结果 | 步数 | 末位/说明 |
|---|---|---|---|
| flat | 到达 | 235 | — |
| narrow | 到达 | 289 | — |
| obstacle | 到达 | 237 | — |
| slope | 未到达 | 500 | 末位 (3.58, 0.87)，末段 z≈0.40：在坡侧地面，属绕行/滑出，不是爬坡 |
| stairs | 未到达 | 500 | 末位 (1.82, 0.96, yaw -11.5°)：y 超出 0.75 m 半宽，同样是从侧面绕行 |

**比赛草模（交接包 `competition_handoff_20261204`，不是五场景回归）**

| 场景 | 结果 | 说明 |
|---|---|---|
| competition_arch | 到达，177 步 | 洞后目标 `(2.65, 0)` |
| competition_arena | 平地冒烟到达，79 步 | 整场路线未验收 |
| competition_stairs | 未到达，250 步 | 最终 `x=0.851 m`，状态 `replan` |
| competition_ramp | 未到达，250 步 | 最终 `x=1.355 m`，仍在第一段上坡 |
| competition_wood | 未验收 | 连续登台 → 平台转向 → 复合坡道 |

> **平台落脚 + 90° 转向（隔离仿真，2026-12-04）**：右脚先迈登台 28/28 段稳定
> （0 次 >1 N 立面接触）；20 次小步居中后四足边缘余量 0.241–0.266 m；
> 原厂策略完成 90° 转向 `passed=True`，终端航向误差 4.09°、四足承重。
> 这不等于 `competition_stairs` 正式导航到达；详见 `COMPETITION_PLATFORM_FIX.md`。
>
> **`competition_wood` 连续链路（隔离仿真）**：右脚登台 28/28 稳定；平台居中 40/40 次换足；
> 原厂 90° 转向通过；复合坡道 0.75/1.0 m/s 下行通过（0.45 m/s 停在坡中低谷）。
> 入口横移包线很窄（`start_y=0/+0.02` 通过，`±0.01/-0.02/+0.03` 失败），
> 居中目标安全带约 ±1 cm。**完整 20 次链路留出 18/20 通过**
> （2 个已验证入口 × 5 个转向速率 × 2 档速度；每次重新登台+居中+转向+下坡）。
> 详见 `COMPETITION_WOOD.md`。

> **阶段 A 双基线（40 次，5 s 上限，草模尺寸暂定）**：
> 上楼受控 0/8、导航 0/2；下楼受控 5/8、导航 1/2；
> 复合坡道上行 0/8、0/2；下行 4/8、0/2。
> 详见 `COMPETITION_TRAINING_BASELINE.md`；这些是隔离仿真/原厂策略结果，不是实机验收。

> `stairs_symmetric` 的上下楼实验（含 6.4 cm 阶高、0.27–0.30 m 踏面）在**隔离仿真**中
> 用原厂策略 + 实验脚本完成，不是 `run_sim` 五场景回归，正式导航尚未接入。
> 答辩时不要把隔离实验的“完成首阶/上下楼”讲成整机导航验收。

### 7.3 规划时延（`_make_plan` 墙钟）

| 场景 | p50 | p95 | max | n |
|---|---|---|---|---|
| obstacle | 3.1 ms | 5.3 ms | 44.3 ms | 236 |
| narrow | 2.5 ms | 4.9 ms | 17.7 ms | 297 |

- 30 ms 设计目标在 p95 成立；45 ms 的单次离群值**不**声称达标。

### 7.4 速度跟踪（仿真策略，直线）

| 命令 (m/s) | 实测 (m/s) | 比值 |
|---|---|---|
| 0.10 | 0.004 | ~0 |
| 0.15 | 0.004 | ~0 |
| 0.20 | 0.005 | ~0 |
| 0.25 | 0.006 | ~0 |
| 0.30 | 0.161 | 0.54 |
| 0.40 | 0.296 | 0.74 |
| 0.50 | 0.401 | 0.80 |
| 0.80 | 0.698 | 0.87 |

- **低于约 0.30 m/s 策略不走**；这是仿真策略的实测死区，不是普适物理常数。

### 7.5 能力包线（仿真策略）

- 生产栈：**6° 到达（490 步）、8° 到达（623 步）、10°/12° 不到**。
- 越级：约 **0.05 m**；0.10/0.15 m 第一级即失稳（只有前足承重，后足不跟进）。
- 数据手册的 16 cm / 30–35° 属于**厂商步态**（`gait="walk"`），不是 `policy_1.onnx`（`gait="rl"`）。
- 原始场景：12° / 0.15 m **超出仿真策略能力**。

---

## 8. 实现边界（答辩时避免过度声称）

| 能力 | 状态 | 说明 |
|---|---|---|
| 感知/建图/规划/跟踪 | **已接入** | `run_sim` 五场景闭环 |
| 状态机 | **已实现，部分接线** | 12 态齐全，但 pipeline 只填部分 Health；rollover/电量/SDK/未知比例等触发运行时不达 |
| DOCK/DONE | **已实现/单测，未接线** | pipeline 构造 `Docking` 但从不 `update`；`PipelineOutput.dock` 恒 None |
| MotionLink | **已实现/单测，未接实机** | 仿真不用 MotionLink；`adapters/dobot/` 为空；`pipeline.submit()` 未被入口调用 |
| 速度剖面 | **部分接入** | 生产只用 `v_safety`；`v_terrain` 已导入未调用 |
| 位姿估计 | **库/单测，未接入** | 仿真用 MuJoCo 真值；`PoseEstimator`/`MapICP` 只被单测引用 |
| 地图滚动 | **已实现，未调用** | `ElevationMap.recentre()` 存在但未接线；地图范围固定 |
| 足迹否决 | **已实现校验，未否决** | `_make_plan` 平滑失败会回退未平滑路径；不安全的 A\* 路径仍可能下发 |
| 规划确定性 | **不保证** | A\* 墙钟每 512 次检查；同一冻结输入可出现成功/超时两种分支 |
| `stairs_symmetric` 上下楼 | **隔离仿真** | 原厂策略 + 实验脚本；6.4 cm/0.27 m 等尺寸是实验假设；正式导航未接入 |
| 比赛草模场景 | **已接入** | `competition_stairs/ramp/arch/wood/arena` 由 `competition.py` 生成；尺寸为暂定 |
| competition_stairs / ramp | **未到达** | 250 步内未到平台；当前专项为右脚先迈登台失稳与平台 90° 转向 |
| competition_wood / arena 整场 | **未验收** | 连续越障、平台转向与完整航段尚未验收 |

**答辩建议**：把这些讲成“已设计/已单测，尚未接线”，不要讲成“已具备”。
评委追问时，给出第 9 节的限制和演进路线，反而显得工程判断清楚。

---

## 9. 已知限制与演进路线

### 9.1 E11：0.15 m 楼梯被混叠成约 35° 坡

- 几何：0.15 m rise / 0.30 m tread = 26.6° 平均，理论上在 0.16 m 台阶额定内。
- 实测：0.05 m 融合高程 + 5×5 中值滤波把每级立面抹到 2–3 格；
  阻挡格 `slope3=38.0°`、`slope5=35.1°`、`slope7=30.6°`，单格 `rise=0.057 m`
  （刚好低于 `step_soft=0.06`，step-dominated 抑制不触发）→ 判 lethal。
- 已排除：3×3/5×5 门控、7×7 粗尺度门控、下调 `step_soft`、结构检测（真实地图无格通过）。
- 结论：**表示层问题**，不是阈值 bug；需要原始深度/更高分辨率/结构先验的表示改动。

### 9.2 坡脚凸沿误判

- 12° 原坡坡脚有约 4 cm 凸沿；3×3 拟合读出 29–32°，被判 lethal。
- 解析几何（无噪声）也复现 29.42°；这不是深度噪声。
- 绕过 veto 后（齐平坡脚），策略仍在 x≈3.0 停住 → 运动策略持续推进能力不足。

### 9.3 其他工程限制

- **地图范围固定**：`run_sim` 10×6 m、默认 12×12 m；`recentre` 未接线；真实赛道长度未知。
- **足迹校验不否决**：平滑失败回退未平滑路径；审计显示 slope 94/94、stairs 97/97
  实际下发路径未通过完整 sweep（首败多为未知地表/低净空）。
- **A\* 墙钟依赖**：同一冻结输入，0.03 s 下 timeout（34.2 ms/2560 exp）与
  success（30.8 ms/2843 exp）都能复现；规划输出依赖运行时序。
- **实机适配为空**：位姿、外参、深度流、50 Hz 流式命令、停机语义均未上机验证。
- **DOCK 未接线**：停止判定仍是 `run_sim` 的 2D 半径，不是稳定停驻。

### 9.4 演进路线（按优先级）

1. **原始深度立面检测**：让 ≤0.16 m 的离散立面 + 平台不再被判 lethal；
   同时保住 30° 坡、>0.16 m 台阶、落差、未知的反例。
2. **滚动地图**：接线 `recentre` 或扩大范围，适配真实赛道长度。
3. **确定性规划预算**：用固定扩展预算替代纯墙钟，保证同输入同输出；墙钟只做保底。
4. **足迹否决语义**：计划下发前按当前地图重新 sweep；失败则截短到已验证前缀或拒绝。
5. **实机适配 + 现场标定**：`adapters/dobot/`、位姿/深度入口、命令接口、急停与停机。
6. **E11 表示方案**：0.025 m 高程 / 原始深度 riser 检测 / 结构先验，配 12 项反例测试。
7. **比赛草模专项**：右脚先迈登台失稳、平台 90° 转向、复合坡道双向、木质组合与整场航段；
   按 `COMPETITION_TRAINING_SPEC.md` 做 20 次留出验收（每方向 ≥18 次）。

---

## 10. 答辩口径 / Q&A 速查

### 10.1 30 秒版

> 我们做的是一套足式机器人的地形导航栈：深度相机进来，先建 2.5D 高程和 3D 占据两个地图，
> 把坡度、台阶、落差、粗糙度和头顶净空合成一张代价图；然后加权 A\* 在 30 ms 内规划，
> 足迹校验、平滑、纯跟踪输出速度命令，最后由 MotionLink 唯一出口做三级停止。
> 平地、窄道、障碍三个场景端到端到达；坡和楼梯的剩余瓶颈已经定位到运动策略能力和
> 地图表示，不是规划器。

### 10.2 3 分钟版提纲

1. **问题**：足式机器人要在未知地形上自主通行，建图、规划、速度命令是我们的边界。
2. **架构**：core 纯算法 + 适配器隔离；两个地图 + 统一可行性掩码 + 单一运动出口。
3. **关键决策**：为什么两个地图、为什么支撑域、为什么保留旧计划、为什么 A\* w=8。
4. **结果**：214 单测；flat/narrow/obstacle 到达；规划 p95 < 6 ms。
5. **边界**：slope/stairs 受限于仿真策略（约 8°/0.05 m）和 E11 混叠；实机适配未完成。
6. **下一步**：原始深度立面检测、滚动地图、确定性预算、实机适配与现场标定。

### 10.3 高频问题

| 问题 | 回答要点 |
|---|---|
| 为什么不用 ROS/Nav2？ | Nav2 假设 2D costmap + 稳定定位；我们需要 2.5D 高程 + 3D 净空 + 台阶语义。单进程 Python 便于确定性测试和 30 ms 预算；后续可用 ROS 2 薄封装。 |
| 为什么用 A\*，不用 D\* / RRT？ | 局部 2.5D 栅格约 2–3 万格，重规划只需毫秒级；增量搜索的簿记收益不大。RRT 不适合有明确代价场和足迹约束的场景。 |
| 为什么 0.05 m 高程？ | 台阶额定 0.16 m 的 1/3、足迹的 1/8；10×6 m 只要 200×120 格，能进 30 ms。代价是 5×5 中值会把 0.15 m 立面抹平（E11）。 |
| 如何保证安全？ | 未知不可走；lethal/净空优先；足迹 sweep；follower free-run + 制动距离；MotionLink 三级停止 + TTL + 段时长。注意：足迹否决和实机停止仍是待修项。 |
| 仿真到实机怎么迁移？ | 适配器边界：实机实现 `RobotMotionClient`、位姿/深度入口；配置分离 `sim.yaml`/`rover_x1.yaml`；现场先标定速度/外参/位姿，再闭环。 |
| slope/stairs 为什么没过？ | 仿真 RL 策略约 8° 爬坡、约 0.05 m 越级；原始场景 12°/0.15 m。另有 E11 地图混叠。导航层已修到 flat/narrow/obstacle 全过；换厂商步态或新策略才可能过。 |
| 创新点/工程亮点？ | 2.5D+3D 融合代价、统一可行性掩码、支撑域补盲、事务式重规划、单一运动出口、诊断优先的验证流程（冻结输入 A/B、接触时序、足迹审计）。 |
| 定位/SLAM 呢？ | 本系统不做完整 SLAM/回环；位姿由适配器提供（仿真真值、实机 SDK/IMU/ICP），建图是局部度量地图。实机位姿是最大风险之一。 |
| 单测 214 项说明什么？ | 说明模块契约和边界条件覆盖；不等于端到端通过。端到端看五场景表。 |
| 为什么不用端到端学习？ | 可解释、可安全约束、可调试；没有大规模地形数据；策略只负责底层运动。 |

### 10.4 答辩禁语/易错口径

- ❌ 不说“SLAM/回环”——本系统是局部度量建图 + 外部位姿，无回环优化。
- ❌ 不说“实机已验证”——`adapters/dobot/` 为空，MotionLink 只做过 FakeClient。
- ❌ 不说“214 单测 = 系统通过”——单测与端到端是两层。
- ❌ 不说“策略能爬 30–35°/16 cm”——那是厂商步态额定值，不是 `policy_1.onnx`。
- ❌ 不说“A\* 最优”——w=8 是加权、次优。
- ❌ 不说“地图是完整 3D”——主规划是 2.5D 高程代价图，3D 占据只用于净空。
- ❌ 不说“有反应式避障”——是地图代价 + 规划 + 足迹校验，不是局部反应控制器。

---

## 11. 附录

### 11.1 目录与职责

```
terrain_nav/
  core/
    types.py                 跨模块契约（CONTRACT_VERSION=3）
    perception/              depth / filter / pose
    mapping/                 occupancy / elevation / traversability
    planning/                astar / footprint / simplify / smooth / speed / replanner
    control/                 path_follower / motion_link
    mission/                 dock
    safety/                  state_machine
    pipeline.py              装配 + tick
  adapters/
    sim_mujoco/              model / controller / scenarios / competition / assets
    dobot/                   实机适配（空）
  sim/run_sim.py             端到端入口
  tests/                     17 个文件、214 项
  tools/                     诊断脚本（smoke / diag / probe / day_* / competition_baseline）
  docs/                      STATUS / errata / 能力报告 / COMPETITION_* / 本文
```

### 11.2 关键参数总表

| 层 | 参数 | 值 |
|---|---|---|
| 高程 | 分辨率 / 新鲜期 / 门控 / 最小命中 | 0.05 m / 5 s / 0.30 m / 2 |
| 高程 | gap fill / 中值 / 坡度拟合 / 粗糙度 | 2 格 / 5×5 / 3×3 / 5×5 |
| 可通行 | 坡度 soft/lethal | 15° / 28° |
| 可通行 | 台阶 soft/lethal | 0.06 m / 0.16 m |
| 可通行 | 落差 soft/lethal | 0.10 m / 0.16 m |
| 可通行 | 粗糙度 soft/lethal | 0.02 m / 0.10 m（坡度 >10°） |
| 可通行 | 迟滞 | 2 帧 |
| A\* | 权重 / 超时 / 扩展上限 / 检查间隔 | 8 / 0.03 s / 150k / 512 |
| 足迹 | 长×宽 / 余量 / 航向 / sweep | 0.75×0.40 m / 0.05 m / 72（5°）/ 0.02 m |
| 简化 | DP epsilon | 1.6 格 = 0.08 m |
| 平滑 | 半径 / 采样 | 4 格 = 0.20 m / 6 |
| 重规划 | 周期 / map 变化 / 前视 / cross-track | 1.0 s / 0.05 s / 30 格 / 0.40 m |
| 跟踪 | 前视 / 横偏增益 / abort / 自由距离 | 0.55+0.60v（0.50–1.40）/ 0.80（±0.20）/ 0.50 m / 4.0 m |
| 跟踪 | 停车阈值 | 0.12 m/s |
| MotionLink | 段长 / 频率 / gait / speed_ratio | 0.20 s / 5 Hz / walk / 60 |
| MotionLink | 安全停零段 / TTL | 3 / 100 ms（仅应用层） |
| Pipeline | 种子半径 / 长度 / 半宽 | 0.55 / 0.95 / 0.30 m |
| Pipeline | 净空阻断 / 探索速度上限 | 0.60 m / 0.35 m/s |

### 11.3 复现命令（PowerShell）

```powershell
$env:PATH = "D:\miniconda\envs\lesson0\Library\bin;D:\miniconda\envs\lesson0\Scripts;D:\miniconda\envs\lesson0;" + $env:PATH
Set-Location "D:\SUAT\无人机\越障-claude"   # 本工作树；主检出/其他 agent 用各自路径

# 单元测试（214 项）
& "D:\miniconda\envs\lesson0\python.exe" -m pytest terrain_nav/tests -q

# 相机冒烟（6 项）
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.tools.smoke_mujoco

# 五场景（统一 500 步）
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene flat     --steps 500
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene narrow   --steps 500
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene obstacle --steps 500
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene slope    --steps 500
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene stairs   --steps 500

# 带诊断 JSONL
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene slope --steps 500 --diagnostics-jsonl terrain_nav/runs/my_run.jsonl

# 比赛草模（尺寸为暂定；目标按 COMPETITION_TERRAIN.md）
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene competition_arch   --goal 2.65 0 --steps 220
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene competition_stairs --goal 2.04 0 --steps 250
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene competition_ramp   --goal 3.45 0 --steps 250
& "D:\miniconda\envs\lesson0\python.exe" -m pytest terrain_nav/tests/test_competition_terrain.py -q
```

### 11.4 术语表

| 术语 | 含义 |
|---|---|
| lethal | 不可通行格；由坡度/台阶/落差/粗糙度/净空决定，带 2 帧迟滞 |
| clearance | 地面以上自由高度；< 0.60 m 视为头顶障碍 |
| support domain | 机器人局部支撑域：0.55 m 圆盘 + 0.95×0.30 m 前向条带，用于补脚下盲区 |
| map_version | 地图阻断集合的版本号；只有阻断变化才 bump |
| replan | 重新规划；`keep_current` 表示失败时保留旧计划 |
| veto | follower 拒绝发命令；原因包括 path too short / cross-track / insufficient free run |
| step-dominated | 台阶指标主导的格；此时抑制坡度项，避免台阶被误判为陡坡 |
| E11 | 0.15 m/0.30 m 楼梯在 5 cm 融合高程 + 5×5 中值下混叠成约 35° 的已知表示限制 |

---

## 12. 一页结论

- **架构**：core 纯算法 + 适配器隔离；感知 → 两个地图 → 可通行性 → 规划 → 跟踪 → 单一运动出口。
- **技术栈**：Python + NumPy/SciPy + MuJoCo + ONNX Runtime + pytest；单进程、无 ROS。
- **优势**：契约清晰、模块可测、安全层次多、诊断可观测、仿真/实机可替换。
- **已验证**：214 单测；flat/narrow/obstacle 端到端到达；规划 p95 < 6 ms。
- **边界**：slope/stairs 受仿真策略能力（约 8°/0.05 m）与 E11 混叠限制；实机适配、位姿、外参、停机未验证。
- **下一步**：原始深度立面检测、滚动地图、确定性规划预算、足迹否决、实机适配与现场标定。
