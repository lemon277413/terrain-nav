# Project Engineering Audit — 四足机器人建图与路径规划项目

审计日期：2026-12-02
审计范围：`D:\SUAT\无人机\越障\terrain_nav\`
审计方式：只读。本次未修改任何源码、配置、依赖或项目结构（本报告文件除外）。

> **关于审计模板的说明**：模板按 ROS 项目设计（ROS 发行版、Nav2、Package、Topic、Launch、TF、QoS）。
> **本项目完全没有使用 ROS、Nav2 或任何 SLAM 框架**，是纯 Python + MuJoCo 的单进程实现。
> 下文凡涉及 ROS 专有概念的条目均标注 `NOT APPLICABLE`，并给出本项目中的等价物。
> 无法确认的信息标注 `UNKNOWN`，不补造。

---

## 1. 项目目标与比赛要求

### 1.1 最终目标
参加 **2026 年大湾区具身智能场景开发大赛·地形赛道**：四足机器人在设障场地内沿指定路线自主通行，按自主移动、通过障碍、行进情况、到达终点评分。

### 1.2 完整任务流程
```
起点 → 自主建图 → 逐段通过障碍（斜坡 / 台阶 / 障碍段 / 狭窄路段）
     → 行进至终点 → 在目标区稳定停驻
```

### 1.3 比赛环境与场景特点
- 障碍**种类**已知：斜坡、台阶、障碍段、狭窄路段。
- 摆放规则与地图**尚未下发**。
- 必须**现场自主建图**，不允许预建图。
- 终点需**稳定停驻**（有停驻质量要求）。

### 1.4 已确定的性能指标（来自设计文档 `docs/`）

| 指标 | 目标值 | 性质 |
|---|---|---|
| 四类地形成功率 | ≥ 90% | 设计目标，非实测 |
| 误急停 | ≤ 1 次 / 10 run | 设计目标 |
| 跟踪误差 | < 0.25 m | 设计目标 |
| 停驻误差/朝向 | < 0.15 m / < 10° | 设计目标 |
| 单次规划时延 | < 30 ms | 设计目标 |
| 端到端时延 | < 80 ms | 设计目标 |

> 以上全部为**设计目标**，当前仿真尚未全部达标（见 §5）。

### 1.5 仍存在的不确定性
- 场地尺寸、障碍物摆放顺序、评分细则：**未下发**。
- 「指定路线」的形式（锥桶/标线/坐标）：**UNKNOWN**。
- 是否允许外接笔记本、网线、外挂传感器：**UNKNOWN**。
- 目标区是否有视觉标记、停驻容差：**UNKNOWN**。

---

## 2. 技术栈与运行环境

| 项目 | 实际值 | 依据 |
|---|---|---|
| 操作系统 | Windows 11 Home China 10.0.26100 | 环境探测 |
| Python | 3.10.19，`D:\miniconda\envs\lesson0\python.exe` | `python -c "import sys; print(sys.version)"` |
| numpy / scipy | 2.2.6 / 1.15.3 | `pip list` |
| opencv / matplotlib | 5.0.0.93 / 3.10.8 | `pip list` |
| 仿真平台 | **MuJoCo 3.17.0** | `pip install mujoco` 输出 |
| 机器人模型 | 官方 `dobot_quad.xml` + 5 个 STL | `terrain_nav/adapters/sim_mujoco/assets/` |
| 运动策略 | 官方 `policy_1.onnx`（764,353 B，SHA256 已记录） | `docs/onnx_verification.md` |
| 推理运行时 | onnxruntime 1.23.2（CPU） | 实测加载成功 |
| ROS 发行版 | **NOT APPLICABLE**（未安装） | `Get-Command ros2` 为空 |
| Nav2 | **NOT APPLICABLE** | 同上 |
| SLAM 框架 | **NOT APPLICABLE** | 同上 |
| Isaac Sim | 5.1.0.0 已装在 `D:\isaacsim51`，**当前项目未使用** | 目录存在，代码无引用 |
| Git | **无仓库** | `Test-Path .git` → False |
| C++ / CUDA | 未使用 | 全项目纯 Python |

### 2.1 本项目的「等价物」
| ROS 概念 | 本项目对应物 |
|---|---|
| Package | Python 包 `terrain_nav.core.*` |
| Node | `sim/run_sim.py` 单进程主循环 |
| Topic | 进程内 dataclass 传递（`RobotState` / `SensorFrame` / `PathPlan`） |
| TF | `core/types.py` 中的坐标系约定 + `T_body_sensor` 外参 |
| QoS | **无等价物**，数据新鲜度由 `last_update_ns` + `fresh_max_s` 管理 |
| launch | `python -m terrain_nav.sim.run_sim --scene X` |

---

## 3. 项目架构与目录分析

### 3.1 目录职责

| 目录 | 职责 | 行数 |
|---|---|---|
| `core/` | 纯算法，零 ROS、仅依赖 numpy/scipy | ~2,530 |
| `core/types.py` | 数据契约（唯一真相） | 207 |
| `core/perception/` | 深度反投影、滤波、位姿（MapICP） | 345 |
| `core/mapping/` | 占据栅格、高程图、可通行性 | 689 |
| `core/planning/` | A*、足迹、简化、平滑、速度剖面、重规划 | 663 |
| `core/control/` | MotionLink（唯一发送者）、纯跟踪 | 381 |
| `core/mission/` | DOCK 状态机 | 125 |
| `core/safety/` | 安全状态机 | 181 |
| `core/pipeline.py` | **唯一装配点**（上帝对象） | 425 |
| `adapters/sim_mujoco/` | MuJoCo 模型、策略控制器、场景生成 | 422 |
| `sim/run_sim.py` | 端到端主循环 | 140 |
| `tests/` | 15 个测试文件 | 1,660 |
| `docs/` | STATUS / errata / ONNX 核实 / 策略实测 | 222 |

### 3.2 模块依赖图（简化）

```
sim/run_sim.py
   ├─ adapters/sim_mujoco/{scenarios, model, controller}
   └─ core/pipeline.py  ◄── 唯一的装配点，耦合最重
          ├─ core/mapping/{occupancy, elevation, traversability}
          ├─ core/planning/{astar, footprint, simplify, smooth, speed_profile, replanner}
          ├─ core/control/{path_follower, motion_link}
          ├─ core/mission/dock
          └─ core/safety/state_machine
   └─ core/perception/{depth, filter, pose}
```

### 3.3 配置文件
**当前没有任何 YAML/JSON 配置文件**。所有参数是 dataclass 默认值，硬编码在各模块内：
`ElevationParams`、`TraversabilityParams`、`SpeedParams`、`FollowerConfig`、`FootprintSpec`、`ICPConfig`、`Thresholds`、`MotionLinkConfig`、`DockConfig`、`PipelineConfig`。

> 这是与设计文档 v3 的重大偏离：文档要求 `configs/sim.yaml` 与 `configs/rover_x1.yaml`，**均不存在**。

### 3.4 自动生成 vs 手工维护
- 手工维护：`core/`、`adapters/`、`sim/`、`tests/`、`docs/` 全部。
- 第三方/下载资产：`adapters/sim_mujoco/assets/`（官方模型与网格）、`policies/policy_1.onnx`。
- 运行时镜像：`%PUBLIC%\terrain_nav_assets`（因 MuJoCo 不支持非 ASCII 路径而复制的副本）。

### 3.5 紧耦合点
1. `pipeline.py` 同时持有 elevation / occupancy / traversability / footprint / follower / replanner / fsm / docking，任何一层的接口变化都会波及它。
2. `traversability` 的 `cost` 与 `footprint/occupancy` 的 `clearance` 是两套独立的可行性判据，历史上已因此产生不一致（见 §6 问题 8）。

---

## 4. 完整运行链路（MuJoCo 实际链路）

```
[1] compile_scene(kind)
      输入：场景名       输出：(MjModel, MjData)      频率：一次
      ↓
[2] reset_for_policy(model, data)
      机器人置于 (0,0,0.37)，12 关节置于默认站姿
      ↓
[3] DepthCamera.render_depth(data)
      输入：MjData       输出：640×480 或 320×240 float32（**沿光轴的 z-depth，已实测确认**）
      频率：每次 tick        相机挂载于 link_trunk (0.38, 0, 0.10)，**下俯 15°**
      ↓
[4] backproject → optical_to_body(T) → body_to_world(pose, trunk_z)
      输出：世界系点云 (N,3)      实测：x∈[0.85, 5.35]，地面 z≈0.003
      ↓
[5] pipeline.tick(now, pose, points)
      ├─ _seed_under_robot   足下 + 前方 0.95 m 盲区显式清空（**假设，见 §9**）
      ├─ occupancy.integrate_points   向量化 3D DDA，log-odds 更新
      ├─ elevation.integrate_points   0.05 m 网格，信息加权融合
      ├─ traversability.compute       坡度/台阶/粗糙 → cost + lethal（2 帧滞后）
      ├─ _clearance_map + _apply_clearance_to_cost
      ├─ SafetyFSM.update             输出 State
      ├─ replanner.should_replan      → A* → simplify → smooth → speed profile
      └─ PathFollower.compute         输出 VelocityCommand（或否决）
      频率：20 Hz（run_sim 中每步 0.02 s）
      ↓
[6] PolicyController.set_command(vx, vy, wz)
      ├─ 48 维观测（lin_vel/ang_vel/gravity/cmd/qj/dqj/last_action）
      ├─ policy_1.onnx 推理 @ 50 Hz（decimation 4）
      └─ PD 力矩 @ 200 Hz → data.ctrl → mj_step
      ↓
[7] 位姿从 data.qpos 读取 → 回到 [3]
```

### 4.1 ROS 专有项核对
| 项 | 结论 |
|---|---|
| map / odom / base_link TF 链 | `NOT APPLICABLE`。坐标约定写在 `core/types.py` 顶部注释（REP-103/105） |
| TF 断链/冲突 | `NOT APPLICABLE` |
| Topic 发布者/订阅者匹配 | `NOT APPLICABLE` |
| 数据频率 | 深度 每次 tick；策略 50 Hz；物理 200 Hz |
| QoS | `NOT APPLICABLE` |
| Nav2 生命周期 | `NOT APPLICABLE` |

### 4.2 尚未实现的链路环节
- **实机链路完全未实现**：`adapters/dobot/` 只有空的 `__init__.py`。
- **地图保存/加载**：未实现。
- **DOCK 未接入 `pipeline.tick`**（`Docking` 已实例化但从未调用）。

---

## 5. 当前开发进度

| 模块 | 状态 | 已完成 | 未完成 | 验证方式 |
|---|---|---|---|---|
| `core/types.py` 契约 | 已实现且已验证 | 全部 dataclass + schema 往返 | — | `tests/` 间接覆盖 |
| `occupancy` 占据栅格 | 已实现且已验证 | log-odds、向量化 DDA、无效回波不雕刻 | — | 14 项单测 |
| `elevation` 高程图 | 已实现且已验证 | 融合、时间衰减、方差/新鲜度分离、小孔继承 | — | 15 项单测 |
| `traversability` | 已实现但未充分验证 | 阈值、2 帧滞后、坡度抑制 | 砾石/湿滑未验证 | 11 项单测 + 2 次回归 |
| `depth`/`filter` | 已实现且已验证 | 双编码、反投影、自车剔除 | — | 20 项单测 |
| `pose` / MapICP | 已实现但未充分验证 | ICP + 质量门 + 拒绝机制 | **无真实数据** | 12 项单测（合成数据） |
| `astar` | 已实现且已验证 | 加权 A*、对角穿角禁止、超时 | — | 9 项单测 |
| `footprint` | 已实现且已验证 | 72 航向掩码、扫掠、3D 净空 | 动态包络为假设值 | 13 项单测 |
| `simplify`/`smooth` | 已实现且已验证 | DP + 碰撞校验、Bezier 回退 | — | 14 项单测 |
| `speed_profile` | 已实现且已验证 | 全分量定义、低于阈值归零 | 阈值为假设 | 14 项单测 |
| `replanner` | 已实现且已验证 | 6 类触发条件 | — | 8 项单测 |
| `path_follower` | 已实现且已验证 | 纯跟踪、制动约束 | **veto 原因未分型**（§6-11） | 12 项单测 |
| `motion_link` | 已实现但未充分验证 | 单发送者、三级停止、pending_stop | **未接真实 SDK** | 12 项单测（FakeClient） |
| `state_machine` | 已实现且已验证 | MAP_BUILD 四条件、E_STOP 锁存 | — | 13 项单测 |
| `dock` | 已实现但未接入 | 五状态机 | 未接入 pipeline | 12 项单测 |
| `pipeline` | **存在已知问题** | 全链路装配 | 地形场景不稳定 | 4 项集成测试 |
| `adapters/sim_mujoco` | 已实现且已验证 | 模型、相机、策略、5 场景 | — | `smoke_mujoco.py` 6/6 |
| `adapters/dobot` | **尚未实现** | 空 | 全部 | — |
| ROS 2 薄壳 | **尚未实现** | — | 全部 | — |

### 5.1 仿真场景实测结果
| 场景 | 结果 |
|---|---|
| flat | ✅ reached（3.75 m, 4.74 s） |
| narrow | ✅ reached（3.76 m, 8.18 s） |
| slope | ✗ 移动但未到达 |
| stairs | ✗ 移动但未到达 |
| obstacle | ✗ 冻结在起点 |

---

## 6. 已知问题与失败案例

> 以下 10 条均为**本次开发中真实发生**的问题，附已证实/未证实标记。

### 6-1 环境：numpy 矩阵乘硬崩
- **表现**：任何 `np.dot` / `@` 触发 `Windows fatal exception: code 0xc06d007f`，解释器直接退出。
- **复现**：`python -c "import numpy as np; np.dot(np.ones((2,2)), np.ones((2,2)))"`
- **根因（已证实）**：直接调用 `python.exe` 时 `D:\miniconda\envs\lesson0\Library\bin` 不在 PATH，BLAS DLL 延迟加载失败。纯逐元素运算不受影响，极易误判为代码 bug。
- **修复**：调用前把 `Library\bin` 前置到 PATH。已验证。

### 6-2 ONNX 权重下载得到 0 字节
- **表现**：`Invoke-WebRequest` 退出码 0，文件长度 0。
- **根因（已证实）**：连接被中断仍返回成功。
- **修复**：改用 `curl.exe -L --retry`。已核对 SHA256 与 API 报告的 764,353 字节一致。

### 6-3 MuJoCo 无法打开非 ASCII 路径
- **表现**：`MjSpec.from_file` 抛 `ParseXML: Error opening file`。
- **根因（已证实）**：同样模型在 ASCII 路径下加载正常。
- **修复**：`assets` 镜像到 `%PUBLIC%\terrain_nav_assets`。

### 6-4 高程图丢失 8–16 cm 台阶
- **表现**：台阶在两套地图中「消失」。
- **根因（已证实）**：点分类存在 0.15–0.20 m 空档，且用「相邻地面高差」过滤高点。
- **修复**：所有点先进 OccupancyMap；ElevationMap 为派生；禁止按相邻高差过滤。
- **回归**：无。新增 5 档台阶参数化测试。

### 6-5 任何 ≥6 cm 台阶被判 lethal
- **表现**：台阶地形不可通行。
- **根因（已证实）**：3×3 平面拟合跨踢面算出 58–73° 假坡度。
- **第一次修复（失败并回退）**：把坡度抑制阈值从 0.06 降到 0.02 —— **导致真实 30° 坡也检测不出来**，测试立即发现，已回退。
- **最终修复**：坡度改为在**中值滤波后的高度场**上计算，按形状而非阈值区分坡唇与斜面。
- **回归**：30° 陡坡检测测试在第一次修复时失败，最终修复后恢复通过。

### 6-6 相机外参错误（连续 3 次）
- **表现**：地面点算到 z = 0.23 m，或整个点云散开到 z∈[−0.64, 1.67]。
- **根因（已证实）**：涉及三个坐标系（ROS 光学系 / MuJoCo 相机局部系 / 机体系），前两次分别漏乘、多乘了旋转项。
- **最终修复**：`R_pitch @ OPTICAL_TO_BODY`，实测地面回到 z≈0.003。
- **教训**：靠手工推导坐标系复合关系不可靠，应由已知几何点反解验证。

### 6-7 地形场景全部冻结（架构级）
- **表现**：slope/stairs/narrow/obstacle 全部停在起点。
- **根因（已证实）**：`pipeline.tick()` 只在 `state is NAVIGATE` 时下发指令，**EXPLORATION 状态从不产生运动** → 「地图不够→进不了 NAVIGATE→不移动→地图永远不够」死锁。
- **修复**：EXPLORATION 现在规划至 frontier 并以 ≤0.35 m/s 爬行。
- **外部依据**：`elevation_mapping_cupy` 以 `min_valid_distance: 0.5` 明确接受近处盲区，标准做法是「边走边建图」。

### 6-8 frontier 全部 A* 失败
- **表现**：`reason = no reachable frontier`。
- **根因（已证实）**：frontier 用 `result.free`（高程层），规划器用 clearance 过滤后的 `cost`，两套掩码在边界处不一致。
- **修复**：统一到 `np.isfinite(cost)`。

### 6-9 候选排序选中孤立岛
- **表现**：修复 6-8 后仍不动。
- **根因（已证实）**：按「离目标最近」排序，选中斜侧方的孤立候选。
- **修复**：改为按「离机器人最近」排序 → 四个场景开始移动。

### 6-10 侧向漂移 / 掉头
- **表现**：narrow 场景航向 −2.15 rad（掉头），slope 跑向 y=1.0。
- **根因（推测，未证实）**：纯「离机器人最近」排序会一路选侧方边界。
- **修复**：改为 `d_robot + 0.3 * d_goal` 加权 → narrow 跑通，slope/stairs 改善。

### 6-11 当前未解决
- **obstacle 场景冻结**。已尝试把 `cmd is None` 升级为重规划，**无效**——位姿与修复前逐位相同，说明每帧在 NAVIGATE↔REPLAN 间振荡。
- **未验证的推测**：跟踪器的三个否决口（横向偏差 > 0.5 m / 可用自由距离不足 / 已到终点）中某一个是持续触发，但**具体是哪一个尚未打印确认**。

---

## 7. 工程质量与测试体系

| 项 | 状态 |
|---|---|
| 单元测试 | ✅ 15 个文件，176 项，`pytest` 约 5 s |
| 集成测试 | ⚠️ 仅 `test_pipeline.py` 4 项，且基于合成点云 |
| 仿真自动化 | ⚠️ `run_sim` 可批量跑，但**无断言、无 CSV 输出、无 CI** |
| 重复运行的标准场景 | ✅ 5 个程序化场景，可用 `--scene` 选择 |
| 地图质量指标 | ❌ 未实现（设计文档有 RMSE/台阶误差，代码无计算） |
| 定位精度指标 | ❌ 未实现 |
| 路径质量指标 | ❌ 未实现 |
| 导航成功率统计 | ❌ 未实现（只有单次 `reached` 布尔值） |
| 代码格式 / 静态分析 | ❌ 无 black/ruff/mypy |
| 覆盖率 | ❌ 无 |
| Git 分支/提交/回滚 | ❌ **无 Git 仓库** |

### 7.1 可用命令
```powershell
# 必须先把 conda 的 Library\bin 前置到 PATH，否则 numpy BLAS 会硬崩
$env:PATH = "D:\miniconda\envs\lesson0\Library\bin;D:\miniconda\envs\lesson0\Scripts;D:\miniconda\envs\lesson0;" + $env:PATH

Set-Location "D:\SUAT\无人机\越障"
& "D:\miniconda\envs\lesson0\python.exe" -m pytest terrain_nav/tests -q
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.tools.smoke_mujoco
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene flat --steps 500
```

### 7.2 最缺乏的工程保障
**可回滚性**。当前无 Git，任何一次错误修改都无法回退——本次已发生过一次「修法破坏真实陡坡检测」需要手工回退。

---

## 8. 当前 AI Agent 工作机制

| 项 | 实际情况 |
|---|---|
| 工具 | Claude Code |
| 规则文件 | 项目内 **无** `AGENTS.md`/`CLAUDE.md`/`.claude/settings.json`；仅有用户级 `C:\Users\chenxutian\.claude\CLAUDE.md` |
| 全局规则要点 | 强制使用 `D:\miniconda\envs\lesson0\python.exe`；Tavily 优先 + 配额耗尽自动回退；优先使用 codebase-memory-mcp |
| Hooks | 未使用 |
| Subagents | 未使用（本次会话曾用 1 次 Plan agent） |
| MCP | 配置了 tavily / codebase-memory / arduino / chrome-devtools |
| 任务计划 | 曾进入 plan mode 并产出 v1→v3 设计文档 |
| 修改执行 | 直接 Write/Edit，**无 diff 审阅、无 git 暂存** |
| 判断成功 | 跑 `pytest`；仿真只靠肉眼读最终 dict |
| 自动重试 | 无机制，靠模型自身反复尝试 |
| 连续失败处理 | **无规则** |
| 危险权限 | 可直接覆盖文件、`pip install`、删除目录 |

### 8.1 本次会话暴露的实际缺陷
1. **同一局部问题连续试错 5 轮以上**（地形场景冻结），每次都直接改代码而非先做诊断。
2. **违反了自己定下的纪律**：曾承诺「先打印否决原因再改」，但随后仍直接改代码。
3. **一次改动导致回归**（6-5 第一次修复破坏 30° 坡检测），靠测试兜住才没扩散。
4. **未在失败 3 次后质疑架构**，直到用户主动提示才去检索外部做法。

---

## 9. 工程风险分析

### 9.1 按类别

| 类别 | 风险 |
|---|---|
| **仿真环境** | 相机外参手工推导易错（已出错 3 次）；MuJoCo 非 ASCII 路径；\(simulation\_dt\) 与官方配置不一致会静默改变控制频率 |
| **通信** | `NOT APPLICABLE`（进程内）；但实机 DDS 一旦接入，将引入全新的网络/时序风险，当前**零验证** |
| **算法** | `cost` 与 `clearance` 两套可行性判据；frontier 选择策略仍在调；`_seed_under_robot` 是未验证的几何假设 |
| **四足运动控制** | 策略在 ≤0.25 m/s 命令下**完全不走**（实测），而速度剖面的台阶/蹲行上限是 0.20 m/s —— 数值上会卡死 |
| **普通软件** | 无 Git、无配置外置、`pipeline.py` 上帝对象、无指标 |

### 9.2 最重要的 8 个风险
1. **无 Git**：任何错误修改不可回滚（已实际发生一次回归）。
2. **全部参数硬编码**：现场无法在 10 分钟内改阈值，与设计文档要求直接冲突。
3. **`pipeline.py` 上帝对象**（425 行，持有 8 个子系统）：任何一层接口变化都波及它，且它是唯一没有充分测试的装配层。
4. **两套可行性判据并存**（`free` vs `cost`）：已导致过一次 frontier 全失败。
5. **`_seed_under_robot` 盲区假设**：假设机器人前方 0.95 m 平坦，若该处有台阶会被直接踩下去。
6. **速度下限冲突**：策略最小可行速度 ~0.30 m/s，而剖面里台阶/蹲行上限 0.20 m/s。
7. **实机适配层为空**：`adapters/dobot/` 零代码，所有真机接口（gRPC/DDS/位姿语义）均为未验证假设。
8. **无量化验收**：只有 `reached` 布尔值，没有地图 RMSE、跟踪误差、重规划次数等指标。

### 9.3 最容易被 Agent 错误修改的位置
- `core/mapping/traversability.py` 的阈值（改一个数就可能让整类地形不可通行）。
- `adapters/sim_mujoco/model.py` 的相机四元数与 `camera_extrinsics`（已错 3 次）。
- `core/pipeline.py` 的 frontier/规划分支（历史 bug 集中区）。
- `core/planning/speed_profile.py` 的 `v_stop_threshold`（与策略最小速度耦合）。

### 9.4 不适合 Agent 自主决策的操作
- 修改任何 `lethal` 阈值（直接关系安全）。
- 修改相机外参（必须有几何验证）。
- `pip install` / 升级依赖。
- 删除或覆盖 `adapters/sim_mujoco/assets`。
- 修改 `MotionLink` 的停止语义。

---

## 10. 最终输出

### A. 项目整体架构概览
纯 Python 单进程导航栈，六层：契约（types）→ 感知（depth/filter/pose）→ 建图（occupancy/elevation/traversability）→ 规划（astar/footprint/simplify/smooth/speed/replanner）→ 控制（path_follower/motion_link）→ 任务（dock/state_machine），由 `pipeline.py` 装配；仿真侧为 MuJoCo 官方模型 + 官方 ONNX 策略，通过 `sim/run_sim.py` 驱动。

### B. 当前进度及未完成
- 完成：18 个算法模块 + MuJoCo 适配器，176 项测试全绿。
- 场景：flat ✅、narrow ✅、slope ✗、stairs ✗、obstacle ✗。
- 未完成：实机适配层（`adapters/dobot/` 空）、ROS 2 薄壳、地图持久化、DOCK 接入、量化指标、配置文件外置、Git。

### C. 最重要的风险
见 §9.2 的 8 条。

### D. 反复失败问题及修复记录
见 §6 的 11 条。其中 **6-6（外参，3 次）**、**6-7（架构死锁，5 轮）** 是最典型的两个：前者是纯推导错误，后者是「实现漏了状态的行为」——两者都不是参数问题。

### E. Agent 工作机制的优缺点
- 优点：测试驱动、失败会立即暴露回归；有设计文档作为对照；外部检索能纠正错误假设。
- 缺点：**缺乏「先诊断后修改」的强制流程**；无回滚；连续失败无升级机制；有把推测当结论的倾向。

### F. 最值得优先增加的 Agent 工程约束
1. **强制 Git**：每次改动前自动提交，任何修复失败可一键回退。
2. **失败 3 次必须停止改代码，转为输出诊断**（打印中间变量），并记录到问题台账。
3. **禁止一次改动同时修改阈值与逻辑**（本次 6-5 即因此产生回归）。
4. **坐标系/外参类改动必须先写验证脚本**，用已知几何点反解，通过后才改实现。
5. **任何 `lethal` 阈值改动必须附「会/不会影响哪些地形」的说明**，并跑对应回归。
6. **仿真结果必须落 CSV 指标**，不允许只看 `reached` 布尔值。

### G. 需人工补充的信息
- 比赛场地尺寸、障碍摆放规则、评分细则。
- 「指定路线」的具体形式。
- 目标区标记与停驻容差。
- 机器人 Sentinel 的 LiDAR 话题、相机外参、站立高度、能否边走边蹲。
- 是否允许外接设备。

### H. 关键文件索引（制定规则时必须阅读）
```
D:\SUAT\无人机\越障\terrain_nav\core\types.py              数据契约（唯一真相）
D:\SUAT\无人机\越障\terrain_nav\core\pipeline.py           装配层，历史 bug 集中区
D:\SUAT\无人机\越障\terrain_nav\core\mapping\traversability.py   lethal 阈值
D:\SUAT\无人机\越障\terrain_nav\core\mapping\elevation.py   融合与坡度
D:\SUAT\无人机\越障\terrain_nav\core\planning\speed_profile.py  速度与停机阈值
D:\SUAT\无人机\越障\terrain_nav\core\control\motion_link.py     唯一运动发送者
D:\SUAT\无人机\越障\terrain_nav\adapters\sim_mujoco\model.py    相机外参（已错 3 次）
D:\SUAT\无人机\越障\terrain_nav\sim\run_sim.py              端到端入口
D:\SUAT\无人机\越障\terrain_nav\docs\STATUS.md              当前真实状态
D:\SUAT\无人机\越障\terrain_nav\docs\errata.md              计划与实现的偏差记录
D:\SUAT\无人机\越障\terrain_nav\docs\mujoco_policy_notes.md 策略实测（最小速度 0.30）
D:\SUAT\无人机\越障\terrain_nav\docs\onnx_verification.md   权重核实
C:\Users\chenxutian\.claude\CLAUDE.md                       全局 Agent 规则
```

---

**报告结束。** 本次仅审计，未修改 `terrain_nav/` 下任何文件。
