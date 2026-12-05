# terrain_nav：四足越障地形导航（仿真）

面向足式机器人的 **2.5D 地形建图 + 实时局部规划 + 速度命令** 系统：深度图在线构建高程与 3D 占据地图，
评估坡度、台阶、落差、粗糙度和头顶净空，在 30 ms 预算内跑加权地形 A\*，跟踪并输出速度命令，
由任务/安全状态机管理停驻与停止语义。全部验证在 MuJoCo 3.17.0 中完成。

> **口径**（数据核对：2026-12-05）
> - **仅仿真、仅导航层。** `adapters/dobot/` 为空，没有实机结果；步态、爬楼与运动控制由厂商
>   `policy_1.onnx` 策略负责，本仓库负责建图、规划、速度命令和安全停止。
> - **两条路径，结果不同。** 完整 `NavigationPipeline`（flat/narrow/obstacle 到达，slope/stairs 未到达）
>   与隔离四阶段木桥链路（28/28、40/40、转向、下坡、20 次留出 18/20）；整场 `competition_course`
>   也走同一套隔离控制器 + 原厂策略。这些链路**不是 `NavigationPipeline` 的整场导航验收**。
> - 比赛场景尺寸是 `CompetitionParams` 暂定值；"通过"只指所列入口与速度条件下的仿真结果。

## 关键结果

### competition_wood：连续登台 → 平台居中 → 90° 转向 → 复合坡道

<table>
  <tr>
    <td><img src="terrain_nav/docs/images/competition_wood/01_platform_arrival.png" width="440" alt="登台完成：28/28 段落地稳定"></td>
    <td><img src="terrain_nav/docs/images/competition_wood/02_centered.png" width="440" alt="平台居中：40/40 次换足稳定"></td>
  </tr>
  <tr>
    <td><img src="terrain_nav/docs/images/competition_wood/03_turned.png" width="440" alt="90 度转向：航向误差 2.78 度"></td>
    <td><img src="terrain_nav/docs/images/competition_wood/04_descent_end.png" width="440" alt="复合坡道下行完成：出口停驻"></td>
  </tr>
</table>

单次连续运行（同一个 MuJoCo 模型实例，仿真时刻 t=146.8 / 376.4 / 383.8 / 389.6 s；
隔离控制器 + 原厂策略，不经过 `NavigationPipeline`）：

| 阶段 | 判定 | 结果 |
|---|---|---|
| 右脚先迈连续登台 | 28 段 `landing_stable`，无 >1 N 立面接触 | **28/28 通过** |
| 平台居中（10 轮） | 40 次换足稳定，四足边缘余量 | **40/40 通过**（余量 0.244–0.267 m） |
| 90° 转向（原厂策略） | 终端航向误差 < 5°，四足承重，速度 < 0.05 | **通过**（2.78°） |
| 复合坡道下行 | 到达 y≤−2.55、z<0.50、出口停驻 | **0.75 / 1.0 m/s 通过**；0.45 m/s 停在低谷 |
| 20 次完整链路留出 | 每次重新登台+居中+转向+下坡 | **18/20 通过**（门槛 ≥18/20） |

20 次由 **2 个已验证入口 × 5 个转向速率 × 2 档下坡速度** 组成，**不是 20 个入口姿态**；
入口横移包线仍窄（`y=0/+0.02` 通过，其余已测偏移失败）。详见
[COMPETITION_WOOD.md](terrain_nav/docs/COMPETITION_WOOD.md)。

### competition_course：整场（楼梯 → 平台 → 坡道 → 坡底右转 → 拱洞）

> 2026-12-05 按现场实测重建地图：场地 4.0×4.0 m，楼梯 3 级（抬升 80/85/80、踏面 140、净宽 1200），
> 平台 1.2×1.2（高 320），坡道宽 1200、水平总长 1489.65 mm，拱洞 940×900×780（圆拱）。
> 下表是**旧草模**下的结果；实测地图的控制参数待复跑，复跑后更新。

一条命令、一次初始化、一个 MuJoCo 模型连续跑完六个阶段（隔离控制器 + 原厂策略）：

| 阶段 | 判定 | 结果 |
|---|---|---|
| 右脚先迈登台（28 段） | 段段 `landing_stable` | **28/28** |
| 平台居中（10 轮） | 40 次换足稳定 | **40/40** |
| 90° 转向 | 终端航向误差 | **2.78°** |
| 复合坡道下行 | 出口停驻 | **通过** |
| 坡底右转 90° | 航向误差、四足承重、速度 | **1.07°** |
| 沿 −X 穿拱洞 | 洞内 ≥20 帧、无侧壁接触 | **124 帧，最大横向偏差 0.015 m** |

<table>
  <tr>
    <td><img src="terrain_nav/docs/images/competition_course/02_platform_arrival.png" width="440" alt="登台完成：28/28 段落地稳定"></td>
    <td><img src="terrain_nav/docs/images/competition_course/01_arch_exit.png" width="440" alt="沿 −X 穿拱洞完成：洞内 124 帧，最大横向偏差 0.015 m"></td>
  </tr>
</table>

```powershell
python -m terrain_nav.tools.day_course_full --summary terrain_nav/runs/course_full.json
```

验收字段为 `climb / center / turn / descent / flat_turn / arch` 各自的 `passed`。
拱洞在坡道出口之后，轴线平行于楼梯入场方向（X）；机器人下坡后右转 90°，沿 −X 穿洞到终点。

整场录像用同一工具加 `--video`（960×540 + 64 px 信息条、25 fps、2× 回放）：

```powershell
python -m terrain_nav.tools.day_course_full `
  --video terrain_nav/runs/course_full.mp4 `
  --summary terrain_nav/runs/course_full_video.json --speed-factor 2
```

本次 5,016 帧 / 200.6 s（仿真 401.3 s），约 57.3 MB，画面按六章切换并保存 6 张关键帧。
录像在 `terrain_nav/runs/`，不随仓库分发。

### 完整 NavigationPipeline（每场景 500 步）

| 场景 | 结果 | 说明 |
|---|---|---|
| flat | 到达 | 平地基线回归 |
| narrow | 到达 | 0.90 m 通道 |
| obstacle | 到达 | 曾冻结在起点，已修复 |
| slope | 未到达 | 12° 原坡；仿真策略持续爬坡能力不足 + 坡脚凸沿误判 |
| stairs | 未到达 | 0.15 m 阶高；策略越级能力（实测约 0.05 m）+ 地图 1.5D 混叠 |

比赛草模：`competition_arch` 到达；`competition_arena` 平地冒烟到达；
`competition_stairs` / `competition_ramp` 未到达（策略能力与地图表示问题，不是规划器）；
`competition_wood` 未作为 pipeline 场景验收。

## 技术栈

| 层 | 选型 | 版本 / 说明 |
|---|---|---|
| 语言 | Python | 3.10.19 |
| 数值计算 | NumPy | 2.2.6 |
| 科学计算 | SciPy | 1.15.3（`ndimage`、`cKDTree` ICP） |
| 物理仿真 | MuJoCo | 3.17.0 |
| 策略推理 | ONNX Runtime | 1.23.2，CPUExecutionProvider |
| 可视化/录像 | OpenCV + Pillow | 5.0.0.93 / 12.1.1 |
| 测试 | pytest | 9.2.0 |
| 工程 | Git、PowerShell、conda | 无 ROS / Nav2 / DDS / Isaac Sim |

`core/` 是纯算法层，不导入 MuJoCo；仿真依赖只出现在 `adapters/sim_mujoco/`。

| 机器人/仿真项 | 值 |
|---|---|
| 平台 | Dobot Rover X1 Explorer，官方 `dobot_quad.xml`，12 执行器 |
| 策略 | `policy_1.onnx`，输入 `[1,48]`、输出 `[1,12]` |
| 物理步长 | 200 Hz（`dt = 0.005 s`） |
| 策略频率 | 50 Hz（`CONTROL_DECIMATION = 4`） |
| PD 增益 | `KP=10`，`KD=1`，`action_scale=0.25` |
| 导航 tick | 50 Hz（0.02 s） |
| 深度相机 | `run_sim` 320×240，fovy 60°，安装 `(0.38, 0, 0.10)` |

## 仿真场景（13 个）

| 场景 | 类别 | 地形 / 用途 |
|---|---|---|
| `flat` / `narrow` / `obstacle` | 基础 | 平地、0.90 m 通道、6 个随机箱 |
| `slope` / `stairs` | 基础 | 12° × 2.5 m 斜坡；6×0.15 m 阶高、0.30 m 踏面 |
| `stairs_symmetric` | 诊断 | 对称楼梯，用于隔离控制试验 |
| `goal` | 基础 | 终点垫 |
| `competition_stairs` | 比赛草模 | 4 级、0.18 m 踏面、平台高 0.30 m |
| `competition_ramp` | 比赛草模 | 2.0 m 复合坡道（含低谷与低平台） |
| `competition_arch` | 比赛草模 | 拱洞与净空 |
| `competition_wood` | 比赛草模 | 楼梯 → 平台 → 坡道组合 |
| `competition_arena` | 比赛草模 | 拱洞 + 围挡整场 |
| `competition_course` | 整场 | 楼梯 → 平台 → 坡道 → 坡底右转 → 沿 −X 穿拱洞 |

## 系统架构

```mermaid
flowchart LR
    A["run_sim / tools / diagnostics"] --> B["core/pipeline.py"]
    B --> C["perception<br/>depth · pose"]
    C --> D["mapping<br/>occupancy · elevation"]
    D --> E["traversability<br/>cost · lethal · clearance"]
    E --> F["planning<br/>A* · footprint · simplify · smooth"]
    F --> G["control<br/>path_follower"]
    G --> H["motion_link<br/>唯一运动出口"]
    H --> I["adapters/sim_mujoco<br/>MuJoCo 200 Hz + ONNX 50 Hz"]
    I -.->|"关节/位姿/深度"| A
    J["mission / safety FSM"] --- B
```

| 层 | 路径 | 职责 |
|---|---|---|
| 数据契约 | `core/types.py` | `CONTRACT_VERSION=3`；坐标、单位、序列化 |
| 感知 | `core/perception/` | z-depth 反投影、光学→机体、`MapICP` 位姿与质量门 |
| 建图 | `core/mapping/` | 0.10 m 3D 占据（log-odds、DDA）、0.05 m 高程融合 |
| 可通行性 | `core/mapping/traversability.py` | 坡度/台阶/落差/粗糙度 → 代价与 lethal，2 帧迟滞 |
| 规划 | `core/planning/` | 加权 A\*（w=8，30 ms）、足迹校验、简化、平滑、重规划 |
| 控制 | `core/control/` | pure-pursuit 跟踪；`MotionLink` 唯一命令出口与三级停止 |
| 任务/安全 | `core/mission/`、`core/safety/` | 12 态 FSM、停驻、健康检查 |
| 适配/入口 | `adapters/sim_mujoco/`、`sim/run_sim.py` | 模型、相机、ONNX 策略、场景；50 Hz 闭环 |
| 诊断 | `diagnostics/competition/` | 四阶段木桥链路与 20 次留出（直接调适配层） |

## 复现

完整步骤、依赖版本与环境坑见 **[REPRODUCE.md](REPRODUCE.md)**；下面是最小命令集。

### 1. 环境与导航整场

```powershell
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
python -m pytest terrain_nav/tests -q          # 216 collected（2026-12-05）
python -m terrain_nav.tools.smoke_mujoco
python -m terrain_nav.sim.run_sim --scene flat --steps 500
python -m terrain_nav.sim.run_sim --scene competition_wood --viewer
```

三个环境坑：MuJoCo 打不开非 ASCII 路径（自动镜像到 `%PUBLIC%\terrain_nav_assets`）；
Windows conda 下 numpy 矩阵乘需把 `Library\bin` 放到 `PATH` 最前（否则 `0xc06d007f`）；
录像需要桌面 OpenGL 上下文。

### 2. competition_wood 四阶段链路

```powershell
$d = "terrain_nav/runs/competition_wood/repro"
python -m terrain_nav.diagnostics.competition.audit_competition_platform        "$d/climb" --scene competition_wood --start-y 0 --old-climb --rise-limit .02
python -m terrain_nav.diagnostics.competition.audit_competition_platform_center "$d/climb/platform_arrival.json" "$d/center.json" --rounds 10 --step-length .04 --backshift --feet 0 1 2 3 --landing-probe --front-x 2.76 --rear-x 2.59
python -m terrain_nav.diagnostics.competition.audit_competition_platform_turn   "$d/center_arrival.json" "$d/turn.json" --turn-rate .65 --turn-stop-error .02 --hold-feedback --save-final "$d/turn_arrival.json"
python -m terrain_nav.diagnostics.competition.audit_competition_wood_descent    "$d/turn_arrival.json" "$d/descent.json" --speed .75 --hold-ticks 100
```

验收：登台 28/28、居中 40/40、`turn.json` 与 `descent.json` 的 `passed=true`。

### 3. 20 次完整链路留出

```powershell
python -m terrain_nav.diagnostics.competition.run_holdout_20_full --shard 0 --shards 4
# 另开 3 个终端：--shard 1 / 2 / 3
```

产物在 `terrain_nav/runs/competition_wood/holdout_20_full_repro/`，每行一条 JSON；验收 ≥18/20。

### 4. 全程录像

```powershell
python -m terrain_nav.tools.day_record_wood_full --output terrain_nav/runs/wood_repro.mp4 --speed-factor 2
```

960×540 画面 + 64 px 信息条，25 fps，2× 回放，约 194.8 s；任一阶段失败则不出片。
输出路径必须不存在。录像（48.8 MB）不随仓库分发。

### 5. 整场（competition_course）

```powershell
python -m terrain_nav.tools.day_course_full --summary terrain_nav/runs/course_full.json
```

一次初始化连续执行登台 → 居中 → 转向 → 坡道下行 → 平地穿拱洞；`--summary` 输出各阶段判定
（`climb/center/turn/descent/arch`），任一阶段失败即以非零退出码结束。

## 已知限制

- 仅仿真；`adapters/dobot/` 为空，实机适配、位姿、外参、停机均未验证。
- slope/stairs 未到达：仿真策略可持续爬坡约 8°、越级约 0.05 m，低于场景的 12° / 0.15 m。
- 木桥链路入口包线窄：只有 `y=0/+0.02` 通过居中；20 次留出不是 20 个入口姿态。
- 整场 `competition_course` 目前只跑通 1 次（入口固定为楼梯入口）；拱洞在坡道出口后的位置、
  围挡延长与航段顺序都是草模假设，整场 20 次留出尚未做。
- 比赛几何为暂定值，实测几何导入后需重跑。
- `terrain_nav/runs/`、`reports/`、`*.npz`、`*.csv` 被 `.gitignore` 排除：仓库只含可复现代码，不含历史检查点与录像。
- pipeline 的 A\* 有 30 ms 墙钟预算，同输入在负载不同时可能走出不同路径；四阶段链路控制是确定性的。

## 文档索引

| 文档 | 内容 |
|---|---|
| [REPRODUCE.md](REPRODUCE.md) | 环境、四档复现、已知边界（本 README 的详细版） |
| [DEFENSE_ARCHITECTURE.md](terrain_nav/docs/DEFENSE_ARCHITECTURE.md) | 架构、契约、关键决策、答辩口径与 Q&A |
| [COMPETITION_WOOD.md](terrain_nav/docs/COMPETITION_WOOD.md) | 四阶段链路、入口包线、20 次留出、录像 |
| [COMPETITION_TERRAIN.md](terrain_nav/docs/COMPETITION_TERRAIN.md) | 比赛场景几何与参数 |
| [COMPETITION_TRAINING_SPEC.md](terrain_nav/docs/COMPETITION_TRAINING_SPEC.md) | 训练/验收 SPEC（每方向 ≥18/20） |
| [COMPETITION_TRAINING_BASELINE.md](terrain_nav/docs/COMPETITION_TRAINING_BASELINE.md) | 阶段 A 基线结果 |
| [COMPETITION_PLATFORM_FIX.md](terrain_nav/docs/COMPETITION_PLATFORM_FIX.md) | 平台落脚与 90° 转向复验 |
| [SIM_POLICY_CAPABILITY_GAP.md](terrain_nav/docs/SIM_POLICY_CAPABILITY_GAP.md) | 仿真策略能力实测（坡度、越级、速度死区） |
| [errata.md](terrain_nav/docs/errata.md) | 规划与地图实现的更正记录（含 E11 混叠） |
| [STATUS.md](terrain_nav/docs/STATUS.md) | 2026-12-02 状态快照（测试数为当时值） |
| [mujoco_policy_notes.md](terrain_nav/docs/mujoco_policy_notes.md) | 策略实测行为与模型设置 |
| [onnx_verification.md](terrain_nav/docs/onnx_verification.md) | ONNX 权重来源、大小与哈希 |

---

数据核对日期 2026-12-05；场景结果、测试数与依赖版本以该日工作树为准。
