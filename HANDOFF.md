# 交接文档 — terrain_nav（四足机器人地形建图与路径规划）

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
