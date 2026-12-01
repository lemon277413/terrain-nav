# Agent Debug Log

> 一条记录对应一个可区分的问题。保留失败尝试，不要只写最终成功方案。

---

## Issue: `obstacle` 场景冻结在起点

- 日期：2026-12-02
- 场景：`obstacle`
- 模块：`core/pipeline.py`、`core/control/path_follower.py`、`core/safety/state_machine.py`
- 严重程度：`阻断功能`
- 状态：`诊断中`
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

### 7. 修复与回归

- 最终确认根因：**尚未确认**
- 最终修改：无
- 新增测试：无
- 单元测试结果：不涉及（本轮未改代码）
- 集成测试结果：不涉及
- 相关场景结果：`obstacle` 未通过
- 未覆盖场景：`slope`、`stairs` 同样未到达，可能与本问题共享根因

### 8. 关闭条件

- [ ] 原始问题可稳定复现（**已部分满足**：500 步内位姿不变，可复现）
- [ ] 根因有证据支持
- [ ] 修复针对根因，而非仅绕过症状
- [ ] 原始复现通过
- [ ] 相关回归测试通过
- [ ] diff 已审查
- [ ] 剩余风险已记录
