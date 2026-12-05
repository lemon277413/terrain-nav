# 工作树说明 — Claude Code

本目录是独立 git 工作树，不是主检出。

| 项 | 值 |
|---|---|
| 分支 | `claude-code` |
| 起始快照 | `1b8ac60`（wip: snapshot of working tree before per-agent worktree split） |
| 归属 | Claude Code |
| 主检出 | `D:\SUAT\无人机\越障` → 归 **Codex**（`main`，此刻正在跑 MuJoCo 审计） |
| 另一工作树 | `D:\SUAT\无人机\越障-dsh` → 归 **DeepSeek Harness**（`dsh`） |

## 必须遵守的三条

1. **不要 cd 到主检出，也不要改写它的文件。** 三个 agent 各自在自己的工作树里跑；A\* 是墙钟预算（30 ms），并发 CPU 会让同一输入走出不同路径，跨工作树同时跑仿真会互相污染实验结果。
2. **不要 `git checkout main` / `git push` / `git branch -f`。** 只在本分支做本地提交，推送前问用户。
3. **文档里的绝对路径已过期。** `AGENTS.md`、`CLAUDE.md`、`HANDOFF.md` 里的 `Set-Location "D:\SUAT\无人机\越障"` 指向主检出；在本工作树执行时改用本目录 `D:\SUAT\无人机\越障-claude`。

## 环境（每个新 shell 都要设）

```powershell
Set-Location -LiteralPath 'D:\SUAT\无人机\越障-claude'
$env:PATH = "D:\miniconda\envs\lesson0\Library\bin;D:\miniconda\envs\lesson0\Scripts;D:\miniconda\envs\lesson0;" + $env:PATH
$env:PYTHONDONTWRITEBYTECODE = '1'
& "D:\miniconda\envs\lesson0\python.exe" -m pytest terrain_nav/tests -q -p no:cacheprovider
```

- 解释器固定用 `D:\miniconda\envs\lesson0\python.exe`，不要用裸 `python`；
  `...\Library\bin` 必须在 PATH 最前，否则 numpy 矩阵乘崩溃（`0xc06d007f`）。
- MuJoCo 打不开非 ASCII 路径；资产已镜像到 `%PUBLIC%\terrain_nav_assets`。**该镜像由三个工作树共用，不要删除或改写。**

## 数据边界

- `terrain_nav/runs/` 已从主检出**整份复刻**（2.4 GB / 703 文件，被 `.gitignore` 排除），HANDOFF 里引用的历史证据可直接按原相对路径读。
- 新实验一律写新文件名（`runs/<自己的 run_id>/`），**不要覆盖同名旧产物**。
- `四足狗培训资料/`（830 MB 官方手册/视频）未复刻；需要时按绝对路径读主检出下的同名目录。
- 本文件 `WORKTREE.md` 是未跟踪的导航说明，可以随时删除。

## 当前基线（2026-12-04 11:50 前核对）

- 未提交状态已全部进入本分支：全姿态投影候选（`sim/run_sim.py`）、`stairs_symmetric` 场景、20 个 `day_*` 诊断脚本、`AGENTS.md`、`DEFENSE_ARCHITECTURE.md`、`tests/test_symmetric_stairs.py`。
- `core/` 与 HEAD `04f015d` 一致，没有行为改动。
- 五个场景的已知结论：flat / narrow / obstacle 到达；slope / stairs 未到达，瓶颈是运动策略能力 + 地图表示（E11），不是规划器。
- 事实与口径以 `terrain_nav/docs/AGENT_DEBUG_LOG.md` 末尾和 `terrain_nav/runs/codex_mujoco_attitude/CODEX_ACCEPTANCE.md` 为准；`STATUS.md` / `HANDOFF.md` 的历史数字（189/196/197 项测试）需要重新实测再引用。
- 2026-12-04 16:20：已合入 `competition_handoff_20261204`（`competition.py`、5 个比赛草模、
  `competition_baseline` 检查点、`COMPETITION_*.md`）；全量测试 **214 项通过**。
- 2026-12-04 16:45：右脚先迈登台 **28/28 段稳定**（0 次 >1 N 立面接触）；
  平台居中 **20/20 次换足稳定**（边缘余量 0.241–0.266 m）；从居中站姿执行原厂 90° 转向
  **`passed=True`**（终端航向误差 4.09°，四足承重）。详见 `docs/COMPETITION_PLATFORM_FIX.md`。
- 2026-12-04 18:20：`competition_wood` 单次全链路跑通（登台 28/28、居中 40/40、
  90° 转向通过、0.75/1.0 m/s 下坡通过；0.45 m/s 停在坡中低谷）。
  入口横移扫描显示包线很窄：`start_y=0/+0.02` 通过，`±0.01/-0.02/+0.03` 失败。
  **完整 20 次链路留出 18/20 通过**（2 个已验证入口 ×5 个转向速率 ×2 档下坡速度；
  每次重新登台+居中+转向+下坡）。关键修复：居中脚本前右足目标由 `+0.16`
  改为 `-0.16`，旧到达站姿恢复 40/40 居中；修复后 20/20 的 `center_ok=true`，
  2 个失败均为 `y=+0.02`、下坡 1.0 m/s、转向 .70/.75 的横向漂移。
  若要求 20 个不同入口姿态，仍需新的到达姿态归一化控制器。详见
  `docs/COMPETITION_WOOD.md`。
- 2026-12-05 00:13：`competition_wood` 全程录像
  `runs/claude_followup_record_wood/wood_full.mp4`（4871 帧 / 194.8 s / 2× 回放；
  登台 28/28、居中 40/40、转向 2.78°、下坡通过）。录制工具
  `terrain_nav/tools/day_record_wood_full.py`；只给诊断函数加了可选
  `observe_frame` 钩子，CLI 结果已复跑确认不变。
- 2026-12-05 00:40：链路脚本提升为受版本管理的
  `terrain_nav/diagnostics/competition/`（11 个模块 + 20 次留出编排），
  与 `runs/codex_mujoco_attitude/` 旧副本仅差 import 前缀；新增
  `requirements.txt`、`REPRODUCE.md`、`tests/test_diagnostics_package.py`。
  全量测试 216 项通过。
- 2026-12-05 03:00：拱洞单项回归（`competition_arch` 177 步到达；入口扫描
  `y=±0.1/±0.2`、偏航 ±10° 共 6 种全部到达）。新增整场场景
  `competition_course`（四阶段链路 + 坡道出口后的拱洞跑道，南侧围挡延长到 `y=-5.00 m`）
  与 `terrain_nav/tools/day_course_full.py`：一次初始化连续跑通登台 28/28、居中 40/40、
  转向 2.78°、坡道下行、穿拱洞（121 帧、最大横向偏差 0.037 m、无侧壁接触），
  `passed=true`（`runs/claude_followup_goal/course_full_summary.json`）。
  全量测试 219 项通过。
- 2026-12-05 12:26：整场录像 `runs/claude_followup_goal/course_full.mp4`
  （4,946 帧 / 197.84 s / 2× 回放 / 960×604）。`day_course_full` 新增 `--video/--speed-factor`，
  五章切换并保存 5 张关键帧；`docs/images/competition_course/` 收入登台与穿洞两张。
- 2026-12-05 13:17：整场拱洞改为“坡底右转 90°、沿 −X 穿过”，轴线平行于入场方向。
  `course_arch_entrance=(1.70,-3.05)`，`_arch` 恢复为只支持 X 向（移除 yaw 分支）；
  下坡横向目标 2.80（避免右足蹭北墙端），新增 `turn_on_flat`（精调 6×、5° 兜底）。
  整场六阶段全部通过：登台 28/28、居中 40/40、平台转向 2.78°、下坡 final (2.780,−3.029)、
  坡底右转 1.07°（四足承重）、拱洞 124 帧 / 最大横向偏差 0.015 m / 无侧壁接触，终点 x=1.17。
  录像 `runs/claude_followup_goal/course_turn90.mp4`（5,016 帧 / 200.6 s / 2×），
  关键帧 6 张，`docs/images/competition_course/01_arch_exit.png` 已换新。全量测试 219 项通过。
