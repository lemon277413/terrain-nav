# 交接文档 — terrain_nav（四足机器人地形建图与路径规划）

> **交给 Claude Code：直接从 [第 13 节夜间报告后的下一批](#13-夜间报告后的下一批) 开始。** 第 12 节保留为夜间执行记录，当前优先级以第 13 节为准。

> 交接时间：2026-12-02
> 仓库：`https://github.com/lemon277413/terrain-nav`（私有，`main`）
> 本地：`D:\SUAT\无人机\越障`
> 交接基线：`cebef20`（本文件为紧随其后的文档提交），工作区干净，已推送
> 单测：**189 passed**（`pytest terrain_nav/tests -q`）

---

## 1. 项目背景（必须先读）

- **比赛**：2026 年大湾区具身智能场景开发大赛 · 地形赛道。足式机器人（Dobot Rover X1 Explorer 旗舰教育版）沿指定路线通过斜坡/台阶/障碍段/狭窄路段，并稳定停在目标区。
- **分工**：本仓库负责**地形建图 + 路径规划 + 速度命令下发**；运动控制（步态/爬楼）由队友与官方运动套件负责。
- **当前阶段**：拿不到实机，全部在 MuJoCo 仿真中开发；现场再适配实机 SDK。
- **硬约束**：现场必须自主建图（无预置地图）；比赛场地布局未公布，仿真场景是参数化的近似。

详细项目规则见根目录 `CLAUDE.md`（**必须遵守**）与 `terrain_nav/docs/AUTONOMOUS_LOOP.md`（自主迭代流程、独立审查门禁）。

Codex 与 Claude Code 的派工、证据交付和验收分工见 [`CLAUDE.md` §2](CLAUDE.md#codex-与-claude-code-的委派流程)，其中也记录了 `slope` 的首个对照实验。

---

## 2. 环境（Windows，容易踩坑）

```powershell
$env:PATH = "D:\miniconda\envs\lesson0\Library\bin;D:\miniconda\envs\lesson0\Scripts;D:\miniconda\envs\lesson0;" + $env:PATH
Set-Location "D:\SUAT\无人机\越障"
```

- Python 固定用 `D:\miniconda\envs\lesson0\python.exe`（**不要**用裸 `python`）。
- **必须**把 `...\Library\bin` 放到 PATH 最前，否则 numpy 矩阵乘会直接崩解释器（`0xc06d007f`）。
- MuJoCo 不能打开非 ASCII 路径；资产已镜像到 `%PUBLIC%\terrain_nav_assets`，不要移除该逻辑。
- 不要用 PowerShell 的 `Get-Content/Set-Content` 改写含中文的 md（PS 5.1 会按 ANSI 读写，造成乱码）。用编辑器工具或显式 UTF-8。

---

## 3. 常用命令

```powershell
# 单测（189 项，约 7 s）
& "D:\miniconda\envs\lesson0\python.exe" -m pytest terrain_nav/tests -q

# 相机几何冒烟（6 项）
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.tools.smoke_mujoco

# 五类场景（统一 500 步）
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene flat     --steps 500
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene narrow   --steps 500
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene obstacle --steps 500
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene slope    --steps 500
& "D:\miniconda\envs\lesson0\python.exe" -m terrain_nav.sim.run_sim --scene stairs   --steps 500

# 只读诊断（不改行为）
python -m terrain_nav.tools.diag_live --scene stairs --steps 300 --explain-free-run --explain-start
python -m terrain_nav.tools.diag_clearance_hole --scene obstacle --steps 120
python -m terrain_nav.tools.probe_staircase --live
```

---

## 4. 代码结构（谁负责什么）

```
terrain_nav/
  core/types.py            跨模块数据契约（CONTRACT_VERSION=3）
  core/perception/depth.py 反投影 + 光学→机体坐标
  core/mapping/            occupancy（3D 占据）、elevation（高程）、traversability（代价/lethal）
  core/planning/           astar、footprint、simplify、smooth、speed_profile、replanner
  core/control/            motion_link（唯一命令出口）、path_follower
  core/safety/state_machine.py
  core/pipeline.py         系统装配点（tick 是主入口）
  adapters/sim_mujoco/     官方模型/相机/ONNX 策略/场景
  adapters/dobot/          实机适配（空，未实现）
  tests/                   189 项单测
  tools/                   诊断脚本（只读）
  docs/                    STATUS、errata、AGENT_DEBUG_LOG、专项计划
sim/run_sim.py             端到端运行脚本
```

---

## 5. 当前场景结果（实测，勿凭记忆引用）

| 场景 | 结果 | 关键事实 |
|---|---|---|
| flat | **到达**，235 步 | 无回归 |
| narrow | **到达**，297 步 | 修复后稳定 |
| obstacle | **到达**，236 步 | 曾冻结；根因三层，见 `AGENT_DEBUG_LOG.md` §6c |
| slope | 未到达 | 停在坡脚 x≈1.49；命令持续下发、机体不前进 → **运动策略能力问题** |
| stairs | 未到达 | 场景已修正（平台+目标在上面）；机器人上第一级即失稳跌落；另有建图混叠问题（E11） |

**仿真策略能力实测**（见 `docs/SIM_POLICY_CAPABILITY_GAP.md`）：
- 可爬阶高约 **0.05 m**，0.10/0.15 m 第一级即失稳；额定值是 0.16 m。
- 6°/9°/12° 坡脚全部失稳；数据手册的 30–35° 属于**厂商步态 `gait="walk"`**，不是仿真用的 RL 策略 `policy_1.onnx`。

---

## 6. 已修复的问题（不要回退）

1. **种子盲带**：`_seed_under_robot` 切片边界改为 `max(seed_radius, seed_length)`。
2. **目标改投**：`_make_plan` 只在起点 4-连通分量内改投，并标 `status="partial"`；排除起点邻域（避免 1 格路径）。
3. **A\* 预算**：`PLAN_WEIGHT=8`；`_plan_reduced_horizon` 兜底。
4. **静止后支撑格过期**：新增 `_support_region` + `_apply_support`——每 tick 重新声明机器人局部支撑域；规划器/frontier/follower 共用 `isfinite(cost)`；净空与 lethal 优先；`map_version` 用 map-only 掩码。
5. **场景修正**：stairs 顶部加 1.9 m 平台，目标 (4.0,0) 在平台上（x 3.3–5.2，顶面 0.9 m）。

每项都有对应回归测试；破坏它们会同时破坏已通过的场景。

---

## 7. 未解决问题（按优先级）

### P1 — stairs 建图混叠（E11，表示层）
- 0.15 m/0.30 m 楼梯在 0.05 m 融合高程 + 5×5 中值滤波下变成 ~35° 连续面；角点被判 lethal。
- 已证明**不可用**的方案：3×3/5×5 多尺度、7×7 粗尺度门控（实测角点 30.6° 仍 ≥28°）、`slope_suppress_step_m=0.02`（会误杀合法坡）。
- 台阶结构检测专项：合成数据可分，但**真实地图没有任何格通过规则**（riser/tread 比 0.24–1.62）——门禁失败，未实现。详见 `docs/STAIRCASE_DETECTOR_PLAN.md`。
- 下一步只能是表示层改动（原始深度剖面/更高分辨率/结构先验）并配 12 项测试，不能调阈值。

### P1 — 运动策略能力（仿真）
- 见 `SIM_POLICY_CAPABILITY_GAP.md`。仿真策略不能代表实机；现场需用厂商 `gait="walk"` 实测。
- 不要在规划器里靠"调速度/放宽 lethal"绕过。

### P2 — 实机适配 `adapters/dobot/`
- 未实现，**禁止凭猜测写 SDK 调用**（CLAUDE.md §4.1）。
- 已确认的高层 API：`velocity_sequence(vel_seq, gait, speed_ratio, stand_down_after)`，`gait ∈ {walk, flying_trot, rl}`；`set_obstacle_avoidance(enable)`；`set_target_state()`。
- 关键待验证：是否有 50 Hz 流式速度接口；否则需短时隙序列或低层 DDS。

### P3 — 工程化缺口
- 端到端指标 CSV/JSONL（设计目标见 `CLAUDE.md` §7.3/§7.4，尚未实现）。
- ROS 2 薄封装（未开始）。
- DOCK 接线、地图持久化、配置文件外置。
- 足迹校验不会否决不安全的 A\* 路径（平滑失败回退未平滑路径）。

---

## 8. 诊断经验（避免重复踩坑）

- **row=x, col=y**：高程网格的 `rc` 是 `(x, y)`。早期把 y 当 x 打印，得出过错误结论。
- **`_fill()` 返回 5 个值**：`(h, hits, last, var, ok)`；`_filled()` 会把无效格填 0.0，做剖面/统计时**必须**用 `ok` 掩码。
- **`known_mask` 有 5 s 时效**：静止不动时支撑格会过期——已用支撑域修复；不要再改回时间戳刷新。
- **净空与台阶冲突**：`clearance_above` 会把低矮结构当头顶障碍；支撑域**不能**覆盖净空判定。
- **A\* 是 Python dict 实现**：4 m 查询在 weight=2 时需要 ~100–240 ms；改权重会改变路径选择。
- **确定性**：同一代码/参数的场景运行逐位可复现；若结果漂移，先查代码状态是否一致。

---

## 9. 协作与流程（本仓库的既定规则）

1. 读 `CLAUDE.md` 与 `terrain_nav/docs/AUTONOMOUS_LOOP.md`。
2. 每次改动：先只读诊断 → 列出假设与验证方法 → 最小修改 → 独立 Reviewer Subagent 审查 → 单测 + 五场景回归 → 记录到 `docs/AGENT_DEBUG_LOG.md`（模板 `AGENT_DEBUG_LOG_TEMPLATE.md`）。
3. 高风险（地形阈值、相机外参、速度契约、MotionLink 停止语义、依赖升级）未经用户明确批准不得改语义。
4. 每次任务结束按 `CLAUDE.md` §10 的 9 项格式汇报；区分"曾经通过"与"本次通过"。
5. 禁止 `git reset --hard` / `git clean -fdx`；每个独立修复单独提交。

---

## 10. 交接检查清单

- [ ] 能跑通 `pytest`（189 passed）
- [ ] 能跑通 flat / narrow / obstacle（reached=True）
- [ ] 读过 `CLAUDE.md`、`AUTONOMOUS_LOOP.md`、`AGENT_DEBUG_LOG.md`
- [ ] 理解 E11 与 `SIM_POLICY_CAPABILITY_GAP.md` 的结论
- [ ] 不修改 `adapters/sim_mujoco/assets/` 与 `policies/policy_1.onnx`
- [ ] 改动前先 `git add -A && git commit -m "wip: ..."` 留存可回退点

## 11. Claude Code 执行队列 · slope / stairs

目标是让两个标准场景最终实现端到端到达并稳定停驻。以下是从当前工作树继续的派单；此处记录的是任务和验收条件。当前两个场景均未通过。Codex 负责审查证据、独立复跑关键用例和决定是否接受变更。

先查看工作树和 `CLAUDE.md`。已有未提交文件全部保留，执行员不得暂存、提交、推送、清理或安装依赖。所有实验只使用 MuJoCo。首批只新增诊断脚本和新日志，不改已经存在的代码。位姿投影、相机外参、地形判据、安全速度、运动策略输入输出与停机语义的行为变更均需单独授权。旧版本数字只作索引，核验数据来自实际运行。

### 可立即执行

1. **坡脚离线剖面。** 对原坡失败轨迹的 tick 96–100，从 `probe_attitude_replay.py` 旁路提取首个阻挡格附近的 5 cm 高程剖面及有效掩码。先在解析几何上验证分段平面拟合能区分约 4 cm 凸沿和连续 12° 坡；再在观测剖面验证。对照必须包含 30° 陡坡（有、无凸沿）、超限台阶、落差、未知格及取样相位偏移。报告分段坡度、坡脚跳变、支持点数、拟合残差和所有反例；保留既有坡度、rise、drop 和净空门槛。观测不充分或反例被放过时，拒绝该候选，保留原掩码。
2. **楼梯运动探针。** 复用 `PolicyController`、默认姿态与实际踏面碰撞盒，对比 0.05 m 正对照及 0.10/0.15 m 的首阶。记录各足对立面和踏面的受力接触、前后足是否都获得上阶支撑、机身最低高度、坡宽出界和随后的推进。直接策略实验只用于量化能力，固定初始条件和命令，从平面起步。若另加坡内/平台起步对照，先核查初始四足是否有合法支撑；不把从侧边绕行或短时抬高当作通过。
3. **楼梯接近前的观测门禁。** 利用 `probe_staircase.py` 和动态原始深度回放，验证运动中能否在第一阶进入盲区前建立跨多帧一致的结构候选。先复查信号最晚出现在 `x≈0.86 m`、失稳姿态约 `yaw=47°` 的记录。按实际时序报告候选的首次和最后时刻、视点独立性、有效踏面、历史过期、姿态扰动以及未见数据。保留单阶、落差、粗糙坡、30° 陡坡和阶梯化陡坡反例。无可靠结构证据时保持未知。
4. **可复现交付。** 每个假设先跑最小实验。保留原始输出、精确命令、实际覆盖和发现；区分通过、失败、未执行。首批优先输出第 1、2 项，接着第 3 项。连续两次无新证据时按项目熔断规则停止该方向，转移到另一条仍可验证的任务。

### 需满足前置条件后执行

5. **完整姿态闭环。** 等用户授权后，仅在 MuJoCo 入口用完整机身姿态变换点云，保留现有相机安装、射线起点近似与安全规则。先跑 `--geometry-check`，用相同条件分别回归 flat/narrow/obstacle/slope/stairs。齐平坡旁路已显示净空距离 0.65→0.95 m，原坡失败轨迹仍有 29.07° 局部坡度否决，楼梯释放一个问题格但末段前向距离仍为 0.45 m。验收不能把上述地图收益当作通过。
6. **处理剩余阻挡。** 坡脚分段候选只有通过反例门禁才进入生产方案审查。齐平坡后段需要安全速度内的有效步态与可恢复性，禁止调高制动上限；目标落脚平台属于单独的仿真几何对照。楼梯的原始深度模式先经过动态门禁，再协调队友或经确认可用的运动控制模式验证 0.15 m 阶高；保留 terrain lethal、step/drop 与净空权威性。两条线最终都要求不出侧界、真正经过地形、到达并稳定停驻；按改动风险回归其他场景。

首批执行边界：允许新增 `terrain_nav/tools/probe_ramp_profile.py`、`terrain_nav/tools/probe_stair_motion.py`、`terrain_nav/tools/probe_stair_raw_gate.py` 和 `terrain_nav/runs/claude_*` 下的新结果。报告至少给出源码路径、原始日志、实验矩阵、可复现命令和待授权或待验收项目。使用 `D:\miniconda\envs\lesson0\python.exe` 并将该环境的 `Library\bin` 放在 PATH 前。没有运行权限时，交回实现和精确运行命令，测试标为未执行。任何既有文件的修改都留待 Codex 审查后另行派单。

## 12. 夜间执行单 · slope / stairs

**直接交给 Claude Code 的提示：**

> 从仓库根目录读取 `HANDOFF.md` 第 12 节，按夜间顺序自主执行，最多 8 小时。先做 P0，然后每次只领一个 Part。按本节循环、权限和验收条件走，实际运行实验并随做随存证据。遇到待授权的生产变更先记账，直接转下一项独立诊断。最后交付早报。无需等 Codex 重置额度。不要开启另一个批次去写同一组文件。

### 启动时的事实、范围与预算

- 最终目标是**原始 `slope` 和 `stairs` 场景端到端通过并稳定停驻**。两者尚未达成。当前夜间批次交付可复现的诊断、经过反例验证的候选，以及次日可执行的修复决策。
- 现场是未提交工作树，已存在多份诊断工具与文档修改。上一大批 Claude CLI 返回过预算错误。现在 `terrain_nav/tools/probe_ramp_profile.py` 已在工作树里出现，**存在只证明有人写过，未有独立验收记录**。先读现有代码和产物，再决定补什么。优先复用 `stock_slope_toe_profiles.json`、`slope_speed_nav_unwrapped.jsonl`、`stairs_raw_dynamic_replay.json`；它们在本地 `terrain_nav/runs/`，未进 Git。
- **只在本地 MuJoCo 做诊断。** 夜间新写入限于 `terrain_nav/tools/overnight_*.py` 和本次独立目录 `terrain_nav/runs/claude_overnight_<run_id>/`。现存脚本先只读；必要修正放到新的诊断入口，不覆盖现有文件。保持 `core/`、仿真正式入口、外参、地形和净空判据、速度契约、策略权重、停止语义与依赖不变。禁止实机、提交、推送、暂存已有修改、清理工作树及安装依赖。本节没有批准正式入口的完整姿态变更。
- 上限 8 小时，按下面的时段做排程；它们是预算，不是最少耗时。使用正常工具权限。若模型或额度受限，按单个 Part 交付并留下可续跑检查点；出现错误则记录，不静等额度恢复。无新假设、额度用完、超时，或剩余项都需授权时，交接后结束。

### 每轮执行循环

1. **A · 定义。** 写出本轮一个主要假设、复现输入、对照、预先确定的通过标准和预计耗时。读取相关源码和日志，不把上轮结论当本轮结果。
2. **B · 执行。** 先跑最小样例，能区分假设后再扩展矩阵。一次只改变一个因素，并按相同边界采样。写入独立文件，保留原始结果和失败输出。
3. **C · 独立审查。** 诊断代码或判定口径变动后，按 `AUTONOMOUS_LOOP.md` 交给独立只读 Reviewer。重点检查坐标、接触与支撑定义、漏测/误报、时间窗、出侧界、是否改变了生产路径，要求 `PASS/FAIL` 及证据。Reviewer 不可用时记录为未审查，仅交付原始证据。
4. **D/E · 复跑与记账。** 复跑一个能推翻结论的关键用例。记录执行命令、版本、场景、参数、退出码、日志路径、指标与下一动作。状态只能是 `PASS`、`FAIL`、`BLOCKED`、`NOT_RUN`。两次没有新证据就熔断该假设，保存现场。可转向表中**独立**实验，不得越过失败门禁去实施其下游改动。

启动 PowerShell：

```powershell
Set-Location -LiteralPath 'D:\SUAT\无人机\越障'
$env:PATH = 'D:\miniconda\envs\lesson0\Library\bin;D:\miniconda\envs\lesson0\Scripts;D:\miniconda\envs\lesson0;' + $env:PATH
$env:PYTHONDONTWRITEBYTECODE = '1'
$terrainPy = 'D:\miniconda\envs\lesson0\python.exe'
$runId = Get-Date -Format yyyyMMdd_HHmmss
$night = Join-Path 'terrain_nav/runs' "claude_overnight_$runId"
New-Item -ItemType Directory -Path $night
git status --short --branch
git rev-parse --short HEAD
```

### 夜间顺序

| Part / 时间预算 | 实验与交付 | 验收与分流 |
|---|---|---|
| **P0 入场 · 20 min** | 保存 Git 起始状态、旧产物清单和运行环境，读 `CLAUDE.md` §3/§5/§7、`terrain_nav/docs/AUTONOMOUS_LOOP.md`，再读两份能力报告与本轮相关节。运行几何检查和全量 pytest，记录实际测试数。 | 先确定解释器、资产和既有脚本能否运行。环境失败先查固定环境和 DLL；不安装依赖。阵列或坐标错误出现时停止相应代码验证，可继续审核已有日志。 |
| **P1 原坡脚 · 90 min** | 审查并运行现有 `probe_ramp_profile`；复核实测 tick 97、左右相邻列、5 个亚格相位。新诊断加入保持未知掩码、连续 30° 坡、30° 加凸沿、17 cm 上阶/落差及缺测跨断点。必要时比较已知边界的参考拟合与盲拟合。 | 当前脚本的两个重点审查点：缺测是否仍被跨过去拟合，障碍反例是否只用了单一高度或单一相位。任何危险反例被接受，就拒绝候选。不把分段拟合当作放行授权。输出每个拒绝原因而非只交总分。 |
| **P2 楼梯运动 · 100 min** | 建独立接触探针。先复跑既有 0.05 m 正对照的起点、宽度、命令和步数，再各跑 0.10/0.15 m。比较两个预定平地起点（x=0 与 x=1.20 m）时，每个起点只变阶高，确认初始脚没有穿模。逐物理子步记录第一阶的立面和踏面承重、四足身份、侧界、姿态和净推进。 | 只计踏顶有效法向负载。先验证正对照确能让前后足都建立踏面承重并沿坡宽越过入口，才据此判断高阶失败。前足单次着地、先出侧界再前进、初始脚已在踏面都不算通过。若正对照仍不成立，先修正探针或对齐历史条件，不从负结果推导绝对能力上限。 |
| **P3 楼梯观测 · 90 min** | 复跑原始深度静态 4 视点与动态旁路；在动态样本中检查接近前能否形成跨**不同视点**一致的同一地形候选。按时间画出首次、最后、历史过期及近场盲区。加姿态扰动和分开的持出视角，保留真实陡坡、阶梯化坡、粗糙坡、单阶和落差。 | 当前动态参考仅 7→10/60，最后一次约在 x=0.86 m。新方案须在独立场景和视角的危险反例中零误通过，并解释第一阶不可见或历史过期。静态同一姿态的重复帧不算独立支持。若未通过，保留未知，不接入分类器。 |
| **P4 备用独立诊断 · 90 min** | Slope 用原有日志审核首次偏航/命令分叉是否与 A* 墙钟超时同 tick，并分别整理原坡入口、齐平坡净空、目标落脚平台。Stairs 将 P2 中最后一次可靠承重与 P3 中最后一次可靠观测对齐，确认下一处最小可证伪实验。若主项早收工，追加持出相位或重启复跑，而非调整阈值找通过。 | 已知投影收益、场景几何变化、步态失败分别计数。独立证据仍指向安全速度与能力冲突时，保留现场，写出控制策略验证所需条件。原坡坡脚位置、路径预算和目标平台不混成一个变量。 |
| **P5 收尾 · 60 min** | 跑关联单测和关键对照；尚有时间且条件一致时跑五场景 500 步基线。整理早报、Git 差异、独立审核意见、可复现实验与待授权项。 | 诊断 PASS 只证明证据有效；`run_sim` 的 `reached` 只表示进入目标半径。没有稳定停驻证据，不得报告最终验收通过。使用剩余预算完成交付，不无限重试。 |

上述预排约 7.5 小时，余量用于写报告与中断恢复。每个 Part 开始前检查实际剩余时间，优先保证 P1 和 P2 各留一套完整证据；不要为了满时长重复同一失败。

### 可直接运行的命令

始终选择新输出路径；如果同名结果已存在，改用另一个子文件名并保留原始结果。以下长任务按 Part 串行执行，以免 A* 墙钟预算受并发仿真影响。

```powershell
& $terrainPy -m terrain_nav.tools.probe_attitude_replay --geometry-check
& $terrainPy -m pytest terrain_nav/tests -q -p no:cacheprovider

# 先审读现有脚本再执行；旧的坡脚轨迹是 500 步失败记录
& $terrainPy -m terrain_nav.tools.probe_ramp_profile --trace terrain_nav/runs/slope_speed_nav_unwrapped.jsonl --steps 101 --output (Join-Path $night 'p1_ramp_profile.json')
& $terrainPy -m terrain_nav.tools.probe_attitude_replay --scene stock-slope --recorded-stock-trace terrain_nav/runs/slope_speed_nav_unwrapped.jsonl --steps 101 --stride 1 --query-stride 1 --profiles --output (Join-Path $night 'p1_toe_replay.json')

# 先读真实运行参数，运动命令不用于实机；P2 新探针保存到独立入口
& $terrainPy -m terrain_nav.tools.diag_live --scene stairs --steps 500 --force-cmd 0.8 --hold-heading --start-x 1.2 --stair-rise 0.05 --stair-width 2.4

& $terrainPy -m terrain_nav.tools.probe_staircase --raw-depth --raw-view-sweep --raw-direction-sweep --raw-paired-views --raw-view-count 4
& $terrainPy -m terrain_nav.tools.probe_attitude_replay --scene stairs --steps 300 --stride 5 --output (Join-Path $night 'p3_stairs_dynamic.json')

# 放到 P5；每个非零退出和 reached=false 都必须保留结果
foreach ($terrain in @('flat', 'narrow', 'obstacle', 'slope', 'stairs')) {
    & $terrainPy -m terrain_nav.sim.run_sim --scene $terrain --steps 500 --diagnostics-jsonl (Join-Path $night "p5_$terrain.jsonl")
    "$terrain exit=$LASTEXITCODE"
}
```

### 早报与复工点

在 `$night/REPORT.md` 先写两行结论：**slope 进展 / stairs 进展**。每个 Part 附 `STATUS · 命令 · 产物 · 结论 · Reviewer · 最小下一步`，附起始和结束 Git 状态及未经验证的缺口。报告分开列出：可直接保留的诊断成果、失败且不应重试的方案、需要用户批准的生产候选。若提前结束，留下下一条精确命令、应该复用的输出路径和停止原因。

**明早的生产决策门禁：** 完整姿态投影需用户授权后才进入 MuJoCo 正式闭环；坡脚分类候选必须保住陡坡、超限台阶、落差、未知和净空；楼梯检测须过动态反例门禁，且与运动策略的实际阶高验证分别交付。没有稳定停驻、到达和回归证据，不关闭原任务。

## 13. 夜间报告后的下一批

**启动提示**：读取 `HANDOFF.md` 第 13 节，按 D0 → D1 → D2 顺序执行。每个 Part 保存独立证据，先验收最小对照，再扩展。失败就按分流走，不能把诊断结果直接接入生产。D3 是等待授权后的门禁，今晚报告本身没有授权生产改动。无需重跑整晚的实验矩阵。

依据：[夜间原报告](terrain_nav/runs/claude_overnight_20261202_235513/REPORT.md)。HEAD 核对为 `04f015d`，保留当时已存在的未提交文件。只在项目内新增 `terrain_nav/tools/day_*.py` 或 `terrain_nav/runs/claude_followup_<run_id>/` 记录；如确需改夜间探针，把建议列作 diff 或复制到新诊断入口，保留原文件与原报告。继续使用第 12 节的 lesson0 环境、独立 Reviewer、熔断和 Git 边界。诊断分支不得向生产控制器发送它重新计算的命令。

### D0 · 先修正证据口径

1. 重新解析原始 JSON/JSONL，单独交付勘误，不覆盖夜间早报。动态楼梯 `p3_stairs_dynamic.json` 有 60 条记录，`view_count=1/2/3/4` 分别为 9/6/7/38；按 `step_ratio < tan(28°)`，`single` 通过 7 次，`union` 通过 10 次，最后一次在 tick 80、x≈0.863 m。单独统计 `rises>0`、单帧比例通过、多帧比例通过；`view_count>1` 只表示合并了多帧，不能证明同一候选在各视点一致。动态门禁仍未过。
2. 楼梯 `p2_matrix_v5.json` 给出了四足踏面接触和跨级窗口的独立指标。但 `overnight_stair_motion.py` 的 `front_and_rear_tread` 取自全程峰值，不能证明两者在跨级前已发生。D2 要用时间戳修正，旧结果只作复跑锚点。
3. 原坡 P1 继续为 `FAIL`。严格保留缺测后，真实相位变体还是 5/9，未达到原门槛 7/9。**本批不放宽 0.06 m 的拟合跳变候选门槛。** 先稳住复现输入，再决定是否值得重做坡脚模型。

### D1 · 主任务：分离规划的墙钟依赖与坡面行为

**已经核过的最小证据**：

- `p5_slope.jsonl` 与 `p4_slope_2500.jsonl` 在 tick 35 位姿相同，完整搜索都超时。前者降级搜索返回替换路径（plan 13，wz≈−0.868），后者降级也超时并保留旧路径（plan 12，wz≈−0.814）。
- `p5_slope.jsonl` 与 `p4_slope_1500.jsonl` 在 tick 40 位姿同样相同，前者双超时且无命令，后者完整搜索成功并继续发命令。两次都在运动轨迹明显分叉之前出现。由此可优先检验墙钟预算的因果作用，尚不能说“保留旧计划的修复引入了随机性”。

**执行顺序**：

1. 重放这几条日志的原始命令并验证位姿，采集 tick 35/40 的规划输入。记录起点、请求与选定目标、有效掩码/代价图哈希、搜索权重和顺序、旧计划有效性、重规划理由与足迹校验。缺少任一影响决策的输入就标记不可比较；同位姿不足以证明地图相同。先在日志里确认 tick 40 的旧计划是为何失效。
2. 对同一个被冻结的规划输入做本地离线 A/B，只置换搜索所见的计时条件，分别复现成功与超时分支。固定网格与扩展顺序，记录扩展次数、终点、是否降级、旧计划是否保留及输出路径；用同一组输入验证安全刷新双超时与前方真正阻断的区别。禁止放宽真实预算、伪造耗时或绕过净空/足迹。
3. 如果 A/B 能复现，增加一个只用于离线验收的固定工作量参考（如确定的扩展预算），显示相同输入、不同调度下是否得到相同路径指纹。保留实际耗时分布，单列完整耗时超过 30 ms 的样本；固定工作量只服务于确定性验收，不能以此替代生产墙钟和安全保护。
4. **验收**：至少一个冻结输入可通过计时条件复现两类真实分支，且与原日志的路径替换/保留/丢弃语义一致。固定工作量参考的同输入重复输出一致，超时、阻断与停止语义有反例。若无法复现，交付第一个不同的输入或状态；只允许一次有明确假设的追加采样。不要把再跑五遍整场当作主实验。

### D2 · 并行可准备、串行运行：楼梯的时序证据与能力门禁

1. **先对齐 P2 时间窗**。在独立诊断入口记录每只脚第一次顶面承重的物理时刻、第一次立面受力、前/后足先后、首次 x>1.8、首次出界和首次跌落发生顺序。对照既有 0.05 m 的两个起点，再验收 0.10/0.15 m。正例要求前后足均在跨级和出界前建立踏面承重，并且机体沿坡宽内越级；首次顶面触碰、跨级后才出现的后足负载不计。若正例不能成立，保留实测，不宣称得到了新的能力上限。
2. **把“识别为楼梯”与“当前策略允许通行”分开输出**。加 0.10 m / 0.20 m 与 0.15 m / 0.30 m 两类真楼梯，二者比例均为 0.5。原始深度正确识别楼梯不算感知误报；只有在缺乏运动证据却把它判为可走时，才算通行误通过。记录阶高估计及缺测；不从一个 0.05 m 正对照推导通用安全上限。
3. **动态关联门禁**：沿存档轨迹在接近前实验，给候选记录世界位置/朝向及参与视点与各视点证据，区分同一结构被重复观测和点云合并后单次检出。保留阶梯化陡坡、30° 坡、粗糙坡、单阶与落差。没有独立视角支持、近场不可见、阶高不确定或当前策略未验证时，结果保持未知或不可授权。每类反例明确报告分母，不能使用 any-strip 命中直接放行。

### D3 · 接回生产前

本次仅验收 D0–D2 的诊断结果。待有单独授权，再讨论两项独立改动：MuJoCo 入口的完整姿态投影，以及生产规划时间策略。任何候选都从固定输入、反例和相关单测开始，再用同一配置验证五场景，区分进入目标半径与稳定停驻。坡脚 5/9 和楼梯动态门禁失败仍保留。执行员交回 `REPORT.md`，列出每项状态、精确命令、日志、Reviewer 意见，以及需要用户批准的最小 diff；有新证据才安排下一轮。

## 14. 白天派单复核与剩余工作

白天报告为 `terrain_nav/runs/claude_followup_20261203_004607/REPORT.md`。D1 的冻结输入对照支持 A* 的墙钟限制能令轨迹分叉，属于诊断通过。D2 的 5 cm 楼梯仅证明首阶可跨越，后续仍可能跌落；10 cm 和 15 cm 的已测条件未跨越。原始两个场景到达与稳定停驻均未通过。报告中的 8°/5 cm 只作为已测成功点，不解释为策略的普适能力上限。隔离实验关闭墙钟预算或抬高速度的结果只用于证伪该次候选，不能作为可部署修改。

下一批优先检查足迹校验失败后的路径回退。逐案区分首个失败足迹是地表未知、有限但低净空还是出界，并区分失败位置在机器人起点、路径中部或局部终点。对照已通过地形，先证明简单的全路径拒绝是否会导致机器人无法探索；放行独立的可验证前缀需要同时满足足迹、地图与制动条件。故障候选和稳定停驻验收分别交付，未经授权不改生产行为。

Codex 已独立执行第一段分类审计（flat/slope/stairs 各 100 步，对每次返回的路径重新调用现有 footprint sweep，无行为替换）。flat 34/34 通过；slope 35 条中 34 条的首个失败为 footprint 包含未知地表；stairs 62 条中 37 条首败为未知、24 条为有限低净空，首个低净空例是 tick 60、格 (48,48)、净空 0.30 m。日志：`terrain_nav/runs/claude_followup_20261203_004607/codex_footprint_audit.json`。只统计返回路径，尚未逐条关联实际命令；诊断额外计算也可能影响后续 A* 墙钟分支。下一轮在冻结输入上查低净空是否是楼梯地表被占据层误认，并量化已知安全前缀，先比较纯离线决策，不改运行行为。

补充验收命令：`python -m terrain_nav.tools.day_command_footprint_audit --steps 100 --output terrain_nav/runs/claude_followup_20261203_004607/codex_emitted_footprint_audit.json`（复跑换新文件名）。记录实际输出的命令与相同 ID 的路径，地图掩码留到仿真结束后统一检查。flat 的 97 条前进命令所附路径均通过原 sweep；slope 94/94、stairs 97/97 的前进命令所附路径均未通过完整 sweep。离线由当前位姿接到最近路径段，逐点检查中心可行性与足迹，在用**命令速度**估算制动距离的条件下，slope 有 78/94、stairs 有 5/97 的前缀达到该距离。该统计不含实测速度、制动轨迹与转向执行误差，不能直接用于发命令。

楼梯 tick 60 的首个低净空足迹格是 (51,47)，对应 x=[2.1,2.2)、y=[0.7,0.8) m。MuJoCo 向下射线显示 y=0.74 m 一侧为 z=0.45 m 的第三阶，y=0.76 m 一侧为地面，足迹中心则在楼梯外侧。该栅格跨越真实侧边界；不能把它当作虚构头顶障碍直接清除。后续若评估在线截短，必须用实测速度和可走转向轨迹重做制动验证，同时保留首个失败格的未知、低净空及侧边几何语义。

实测速度与转向旁路已补跑：`python -m terrain_nav.tools.day_command_footprint_audit --steps 100 --stop-ticks 35 60 85 --output terrain_nav/runs/claude_followup_20261203_004607/codex_measured_stop_audit.json`。独立运行中，原 sweep 失败而按实测水平速度估算仍有足够前缀的比例为 slope 82/97、stairs 8/97，同批按命令速度分别为 82/97、5/97；与上次不同的轨迹不能逐条比较。三个快照复制 MuJoCo 状态与上一策略动作，保持发出的速度含转向 0.30 s，再给零速度，50 Hz 在冻结掩码检查足迹。三个 flat 和三个 slope 分支未触及掩码失败；stairs tick 35 在 0.28 s（发零命令前）已进入未知足迹。stairs tick 85 在末 0.5 s 内最大速度仍有 0.413 m/s，本窗口未验证稳定停驻。该旁路未使用 MotionLink，不能用来验收生产停机。结果支持先研究按场景区分可验证前缀和拒绝发令，不能用标称制动公式直接上线。

延迟 A/B 已追加到同一诊断工具。复跑时输出改为 `codex_stop_latency_ab.json`。9 个快照各复制同一状态、策略上一动作和地图，两组只改变原命令保持时间（0 与 0.30 s）。每 5 ms 记足迹，观察 2 s。stairs tick 35 的 0.30 s 组在 0.270 s 触及未知格，累计移动 0.581 m；立即置零组移动 0.245 m，未触及冻结掩码失败。stairs tick 85 也未触及掩码失败，但末半秒峰值速度由延迟组 0.413 m/s 降至立即组 0.016 m/s。三个 slope 快照两组都未触及掩码失败；tick 85 即使立即置零，末半秒峰值仍有 0.141 m/s。正向结论只覆盖这些快照与既有掩码，不等于通过停止验收。后续优先检查楼梯入阶前能否更早得到可信的行进方向和足迹空间，不能以立即给零速替代上楼能力或弱化制动要求。

发令前的 0.30 s 离线预测已比较三种模型：实测水平速度直线、实测水平速度加指令偏航率、全指令速度加指令偏航率。每 5 ms 检查实际回放与预测足迹，均使用冻结掩码。首轮 flat/slope/stairs 各 13 个快照，只有 stairs tick 35 触格。加密轮以 `--scenes stairs narrow obstacle --steps 65`，取 tick 21–55 的奇数（每场 18 个），楼梯实际触格 3 次（29/33/35）。直线漏 3 次；全指令模型漏 tick 29；实测速度加指令偏航率命中 3/3，并在 tick 27 有一次回放窗口内未发生的预警。两个对照场景均未触格或预警。输出为 `codex_turn_prediction_ab.json` 和 `codex_turn_prediction_holdout.json`。加密采样仍来自同一标准入口，不能视为独立地形/轨迹的验证。此模型只覆盖指令保持阶段，不能替代后续制动轨迹、有效停机及实机验收；未接入生产。

独立入口续测（`--scenes stairs slope --approach 0.12 8 --approach -0.12 -8 --steps 80 --stop-ticks 25 30 35 40 45 50 55 60 65 70 75`，输出 `codex_independent_approach_ab.json`）共 43 个发令快照。持令阶段实际触格一次，只有两种转向模型预警。完整 2 s 动力学回放中触格 4 次：楼梯 3 次，坡道 1 次。实测速度加指令转向、随后按标称减速度且固定航向的模型命中楼梯 3/3，另有 3 次预警，但漏掉坡道 tick 25。该坡道反例持令后速度由 0.592 增至 0.741 m/s，发零速后 yaw 还继续偏转，在 0.530 s 触及未知格；立即置零分支未触格。单独用实测速度的制动前缀判据命中 4/4，但对其他 39 个样本有 21 次预警，说明直接截短/拒绝的可用性也未过关。返回的零速与固定减速模型仅用于区分机制，均未接入生产。下轮优先针对这个已证伪假设测实际持令增速与发零后偏航范围，再用不同轨迹检验；不将当前模型作为制动通行门禁。

在足迹原因明确后，楼梯使用 5 cm 仅作闭环阳性对照，定位路径左右切换、实际制动上限、旋转指令和姿态失稳的先后。避免重试已熔断的折线路线或抬高导航速度。原始楼梯的 15 cm 承重越级仍需要可验证的运动执行方案。坡道分别处理入口几何/分类、中段净空和推进不足，保留原始 12° 场景作为最终验收。报告中的生产策略、投影和足迹候选均需按原权限边界另行决策。

齐平坡推进对照：从 `slope_speed_nav_flush_1000.jsonl` 重放全部命令，逐 tick 核对位姿误差 ≤1e-8，在 tick 499/650/900 克隆仿真和策略上一动作。各处锁定当前 vx，只比较原 wz 与 wz=0 的 4 s 运动。对照自身复跑逐样本一致。两条分支净前移依次为 +0.098/+0.098、−0.025/−0.023、−0.024/−0.021 m。已停下的两处未恢复，不能将本例归因于末段的小转向命令；这不是对所有转向策略或可爬性的证明。原始数据 `terrain_nav/runs/claude_followup_20261203_004607/codex_slope_fixed_vx_yaw_ab.json`。

制动模型持出验证：`python -m terrain_nav.tools.day_command_footprint_audit --scenes stairs slope flat --approach 0.20 -12 --approach -0.20 12 --steps 70 --stop-ticks 20 25 30 35 40 45 50 55 60 65 --output terrain_nav/runs/claude_followup_20261203_004607/codex_sampled_stop_holdout.json`。参数在新轨迹前设定，取 0/+0.26 m/s 持令增速、发零后 0.4 s 的 0/±0.10 rad 转向、固定 0.8 m/s² 减速度的六条代表轨迹，并检查采样足迹；这不是连续包络。旧日志也出现更大偏航（0.702 rad）及短时负减速度，因此不具备物理上界。新 60 个快照中共 8 次实际触格，更新后的模型捕获 7/8，其余 52 个快照预警 7 次。上一模型为 4/8、额外预警 3/52，制动前缀单判据为 6/8、额外预警 8/52。漏检为坡道偏置入口的 tick 20，1.070 s 时速度已约 0.041 m/s，足迹仍扫入单个未知格，立即置零分支未触格。保持离线失败结论。继续工作的优先级是对当前策略的横向与低速残余运动做可验证的制动设计，并另行处理坡面持续推进；不能把逐个补参数后的拟合当作生产安全证明。

楼梯主线重新对齐：`python -m terrain_nav.tools.day_stair_centerline_audit --rise 0.05 0.15 --steps 130 --last-x 2.075 --output ...` 与 `--rise 0.15 --steps 42 --last-x 4.025`。5 cm 诊断楼梯 tick 24 在 x=1.525/1.825 m 出现中心线已知 lethal 格、未触发净空阻断；tick 34 路径转向侧边，wz 从此前约 −0.10 增至 −0.75，目标仍在中心。tick 79 又出现相同类型阻挡，tick 81 已为 +0.90，说明并非只有目标重投才会触发转向。标准 15 cm 在第一个导航 tick 3 就选择侧向局部目标 (3.275,1.425)，指令 wz=+0.90；中心线 x=1.575/1.825 m 为已知 lethal，x≥1.975 m 多数未知且净空不通过。两个机制应分别处理：5 cm 先查地形拟合与路径走廊，15 cm 要同时处理早期可观测性与运动策略能力。标准 yaw-only 生产链仍原样。日志 `codex_stair_centerline_audit.json`、`codex_stair_full_centerline_audit.json`（同目录）。一次轨迹只证明时序，不能证明哪一个格单独导致路径改变；下一步冻结 tick 24/34 的原始深度，用可靠表示与通行门禁离线检验中心线和整足迹走廊。

冻结走廊对照已完成。复现入口 `python -m terrain_nav.tools.day_stair_frozen_corridor --rise 0.05 --output ...` 或 `--rise 0.15`。每档只采一条 95 tick 轨迹，在旁路重建同一批深度；另将原本有高程值的格换成精确几何高程，对比地形分类，保持观测可见性与占据净空。扫描沿 y=0、yaw=0 的名义足迹到 x=2.075 m，不是从当前横偏姿态接入的实际路径。7 个查询 tick 中，5 cm 的 yaw-only 在 24/34/79/81/90 均因中心线 lethal 截断，完整姿态在这些快照的整个名义扫描均未失败；原投影加精确高程也不再失败。15 cm 的完整姿态在 tick 24 仍在 x≈1.55 m 被中心格拦截；换精确高程后，虽消去中心线 lethal，x≈1.91 m 的足迹仍覆盖 5 个未知净空格。原始数据 `codex_stairs_frozen_corridor.json`、`codex_stairs15_frozen_corridor.json`。地图收益支持将完整机身投影作为 5 cm 阳性闭环的优先授权项；对 15 cm 不能从修复投影推断可通行，仍需可观测走廊和运动能力证据。
冻结地图选路复查：`day_stair_frozen_corridor --with-plans --rise 0.05` 及 `--rise 0.15` 分别复跑，结果 `codex_stairs_plan_rise_0.05.json`、`codex_stairs_plan_rise_0.15.json`。每个样本做全新离线规划，不继承旧计划；仅离线检查使用 2 s A* 单次预算，生产仍为 30 ms。5 cm 的观测地图用 yaw-only 返回路径 7/7、整条足迹通过 3/7；完整姿态返回路径 7/7、足迹通过 7/7。tick 79/81 路径首 0.8 m 的最大绝对横偏从 0.373/0.399 m 降为 0.075/0.075 m；两组终点始终在中心。15 cm 的完整姿态和精确高程对照均继续选侧向目标，每个分支的 7 条路径全部未通过足迹检查；保留了真实观测与净空的限制。测试支持受控的 MuJoCo 入口姿态验证，但两档均尚无闭环到达或停驻证据。
楼梯运动的分层对照：`python -m terrain_nav.tools.day_stair_staged_support --staged-x 1.15 1.25 1.35 1.50 --output ...`。默认足球中心前后距约 0.489 m，标准 0.30 m 踏面不能容纳默认四足站姿，因此只在诊断中将首阶向后延伸到 x=0.80 m，下一道立面仍在 x=1.80 m，后续几何不变。四个起点都先零速稳定 1 s，验证四足有顶面法向载荷且水平速度不超过 0.10 m/s，再用同策略 0.8 m/s 前进和朝向保持。每 5 ms 记录严格顶面内区接触。5 cm 平地起步首阶通过，已在台面上起步的下一阶对照 1/4 通过；15 cm 平地起步及台面起步 0/4 都未通过，四次台面起步均无下一阶后足负载。某些分支在出界或跌落之后才越过 X 判线，不计通过。复跑 JSON 哈希相同。结果 `codex_stair_staged_support_sweep.json` 和 `codex_stair_staged_support_repeat.json`，属于受控能力证据，不允许以延长踏面替代标准场景。原始 15 cm 的最小运动控制验收应要求从平地真实跨过首阶并随后在第二阶建立前后足支撑。
15 cm 足端失效分解：沿用 `day_stair_staged_support` 四个台面起点，新增逐物理子步的足球扫过阶缘指标，统计限于出界或跌落之前且整个足球在坡宽内。新增观测后的其余字段及原轨迹与上一轮逐样本相同。四组中所有后足的球心均未进入阶缘 ±32 mm 窗口；最接近的后左足球心 x=1.725 m，对应阶缘 x=1.800 m。后左足在阶缘之前的最高足底曾高于目标踏面，但没有把抬脚转换成落在上阶的前向行程；个别大高度也可能来自失稳，不能当作可控摆动。至少一只前足在每组都越过阶缘，但没有后足跟进。候选运动方案验收应同时检查前足上阶后的支撑转移、后足前向摆动与落地，不能只加抬腿高度。数据 `codex_stair_swing_clearance.json`。该证据仅限现有控制器和采样起点。
终点停驻验收探针：`python -m terrain_nav.tools.day_terminal_stop_audit <p5_flat.jsonl> <p5_narrow.jsonl> <p5_obstacle.jsonl> <p5_slope.jsonl> <p5_stairs.jsonl> --output ...`。逐帧核对 xy/yaw 和机身高度，再核对最终位姿；对历史 `reached` 样本从进入 0.25 m 半径时的状态发零速运行 8 s，末 3 s 同时核对位置误差 <0.15 m、朝向误差 <10°、水平速度 <0.05 m/s。flat/narrow/obstacle 三个历史轨迹的旁路停驻通过，末窗最大位置误差 0.007/0.093/0.044 m，最大速度均 <0.001 m/s。slope/stairs 的原轨迹未进入目标区，未做终点停驻。两次输出哈希一致，Dock/MotionLink 现有单测 24 项通过。原版 `run_sim` 仍在进入半径时退出，旁路没有经过 MotionLink，也没有重新验证完整地形穿越；生产停驻的正式门禁仍需要真实导航命令链。结果 `codex_terminal_stop_audit.json`、`codex_terminal_stop_repeat.json`。
6° 坡道到达与停驻分离复验：仅诊断改变坡度，保留原坡盒、生产导航与默认目标。重跑 490 tick 进入目标半径，最终采样 x=3.7653 m；入口期间查到坡顶受载足端，机身未从坡侧绕过，但入圈时仍未越过坡顶 x=3.9842 m。用 `day_terminal_stop_audit --slope-deg 6` 重放后直接发零，0.66 s 越过坡顶时速度 1.160 m/s、倾角 34.5°；4.96 s 时横向越出 0.70 m 半宽，末三秒位置/朝向/速度最大值为 1.109 m / 61.38° / 0.683 m/s，停驻失败。该回放未经过 MotionLink；坡顶与目标之间的支撑不连续仍需单独验证，不能把结果全归到停机接口。诊断位姿和高度逐步核对，重复输出哈希相同。12° 的夜间存档也逐帧核对，最远有坡面足端承重时机身 x=2.786 m，未进目标区。记录 `codex_slope6_terminal_trace.jsonl`、`codex_slope6_terminal_audit.json`、`codex_stock_slope_supported_trace.json`。
6° 坡顶落脚面 A/B：`python -m terrain_nav.tools.day_terminal_stop_audit <codex_slope6_terminal_trace.jsonl> --slope-deg 6 --slope-platform 1.3 --output ...`。从同一入圈状态转移 MuJoCo integration state、上一策略动作，控制组重建不带平台并与原模型的位姿/速度/姿态轨迹在 1e-8 内一致；试验组仅加与坡顶齐平的 1.3 m 落脚面。两组都从入圈起直接发零 8 s。带平台的末 3 s 峰值速度从 0.683 降到 0.00170 m/s，最大倾角 36.7° 降到 6.71°，但最终倒退到 x=3.544 m，没有登到落脚平台，末 3 s 位置误差 0.468 m、朝向误差 10.80°，仍未通过停驻。结果说明支撑几何影响失稳，且进入二维目标半径即发零仍可能过早。复跑哈希相同，日志 `codex_slope6_platform_terminal_ab.json`。不要把平台或提前停车混成原始坡道验收通过；需单独确认目标与落脚面规范，以及经正式命令链完成登顶、对齐和保持的策略。
6° 落脚触发对照：同一入圈状态、同一隔离平台，`day_terminal_stop_audit --slope-deg 6 --slope-platform 1.3 --compare-landing-stop` 保持最后一条记录命令（vx≈0.494、wz≈−0.032）最多 2 s。理想触发为机身已过顶且最近 0.4 s 四只脚均有平台顶面承重。机身在 1.20 s 过顶，实际最近承重足数最多 2；2 s 超时发零，末 3 s 速度降到 <0.003 m/s，但位置/朝向最大误差 0.254 m/14.32°，且每个采样点仍有足端在坡面承重。相同运行逐字节一致。对照明确区分了机身过顶、完成支撑转移和停稳。名义后足球心在机身后约 0.29 m，6° 的目标中心只在坡顶之后约 0.016 m；默认朝向和站姿下，目标容差带不足以容纳四足都位于坡顶后的站姿。该几何观察不是任意关节姿态下的不可达证明；生产应先确认真实目标到坡顶的余量和可接受落脚定义，再设计停驻。日志 `codex_slope6_landing_gate.json`。
目标区几何核验：`python -m terrain_nav.tools.day_landing_geometry_audit --output ...`。按 ±0.15 m 停驻误差与 ±10° 航向，扫默认四足足球及当前连续矩形足迹（含 0.05 m 边距）。这些是静态几何约束，不包含制动余量。若隔离坡顶补 1.30 m 水平平台，要求整个足迹落在平台上的目标中心 x 区间为 6° 的 [4.596,4.672] m 和原 12° 的 [4.553,4.629] m；x=4.0 在两者均不合格。沿足球中心发射 MuJoCo 射线，x=4.0 时前后足投影分别在平台和坡面，x=4.6 时四足投影都落在平台。原始楼梯平台为 x=[3.30,5.20]，其可行中心区间 [3.912,4.588] 包含 4.0，四个射线均落在 z=0.90 m 的平台上。坡道可据此提出独立的落脚区修订，楼梯无需因为入阶失败而迁移目标。两次成功输出逐字节一致，见 `codex_landing_geometry_v2.json`。未修改原始地形、目标和控制。
