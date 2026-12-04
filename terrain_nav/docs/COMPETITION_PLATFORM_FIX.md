# 比赛平台落脚与 90° 转向复验（2026-12-04）

> 范围：`competition_stairs` 草模上的**隔离仿真**诊断。
> 不是正式导航验收，也不是实机结果。
> 场景尺寸来自 `CompetitionParams` 的暂定值；实测后需要重跑。

## 1. 结论

1. **右脚先迈的登台落脚已稳定**：`platform_rise20_v3/climb.json` 的 28 段全部
   `landing_stable=True`，全程 0 次 >1 N 的足端立面接触；最后一段右脚（foot 3）
   着台后的 50 个尾帧四足均承重，最大机身速度 0.000203 m/s。
2. **平台接管失稳的根因是站姿太靠近台沿，不是落脚本身**：登台后四足虽都在平台，
   但后足距西侧台沿只有 0.043–0.054 m；原厂策略接管后第一步把后足带到台沿外。
3. **把站姿整体前移后可稳定接管并完成 90° 转向**：
   - 20 次小步换足全部稳定，最终四足边缘余量 0.241 / 0.261 / 0.245 / 0.266 m；
   - 原厂策略从该站姿执行 90° 转向，`passed=True`、`abort=None`；
   - 末段 13 帧全部 `turn_hold`、四足在平台、最大速度 0.00325 m/s、
     最大偏航率 0.00703 rad/s、终端航向误差 4.09°、最小足端净空 0.1415 m、
     最大倾角 1.38°。

## 2. 证据文件

| 文件 | 内容 |
|---|---|
| `terrain_nav/runs/competition_baseline/platform_rise20_v3/climb.json` | 右脚先迈 28 段登台；本文件只读复核 |
| `terrain_nav/runs/competition_baseline/platform_rise20_v3/platform_arrival.json` | 登台后的完整 MuJoCo 积分状态 |
| `terrain_nav/runs/competition_baseline/platform_rise20_v3/centered_fwd205.json` | 20 次小步居中，全部稳定 |
| `terrain_nav/runs/competition_baseline/platform_rise20_v3/centered_fwd205_arrival.json` | 居中后的完整状态 |
| `terrain_nav/runs/competition_baseline/platform_rise20_v3/turn_fwd205.json` | 原厂策略 90° 转向，`passed=True` |

## 3. 方法与关键参数

### 3.1 登台落脚（已有修复，复核）

- `audit_competition_platform.py --rise-limit .02`：右脚第一次平台换足候选的抬升上限
  限制为 20 mm。
- 结果：28/28 段稳定，0 次立面接触；`platform_arrival.json` 的 `surfaces=[4,4,4,4]`，
  四足 top 接触，边缘余量 0.043–0.117 m。
- 这一步确认“右脚先迈的落脚失稳”已由 20 mm 抬升上限修复。

### 3.2 平台居中（本次新增）

新增诊断入口：

`terrain_nav/runs/codex_mujoco_attitude/audit_competition_platform_center.py`

- 从 `platform_arrival.json` 恢复状态；
- 每次只抬一只脚，使用 8 cm / 4 cm 小步；
- 使用**实测航向**（`preserve_measured_yaw=True`）避免零航向 IK 失败；
- 允许有界后移（`backshift=True`）以通过静力筛选；
- 对放不下的脚使用 6 mm 有界下探（`landing_probe=True`）确认承重；
- 目标：前足 x=2.05、后足 x=1.88（平台中心 x=2.04，东西边界 1.54–2.54）。

结果：20/20 次换足 `landing_stable=True`；最终机身 (1.999, 0.071, 0.542)，
四足边缘余量 0.241–0.266 m。

### 3.3 90° 转向（原厂策略）

从 `centered_fwd205_arrival.json` 直接运行原厂策略：

- 前进阶段目标 `x >= 2.04 - 0.16 = 1.88`，居中后已满足；
- 零命令保持 1.2 s；
- 以 `wz=-0.65 rad/s` 转向，直到航向误差 ≥ -0.10 rad；
- 零命令保持 1.4 s，检查末段 13 帧。

结果：`passed=True`；末段四足均在平台，速度 <0.0033 m/s，偏航率 <0.0071 rad/s，
航向 -85.98°，误差 4.09°，最小边缘余量 0.1415 m。

重复运行 `turn_fwd205_repeat.json` 与 `turn_fwd205.json` 的 SHA256 完全相同
（`59f7866db9c3de6511e58545b0b6b9c2d8616ba89a7f050e1bb6afa030023508`），
结果逐字节一致。

## 4. 复现命令

PowerShell，仓库根目录：

```powershell
$env:PATH = 'D:\miniconda\envs\lesson0\Library\bin;D:\miniconda\envs\lesson0\Scripts;D:\miniconda\envs\lesson0;' + $env:PATH
$py = 'D:/miniconda/envs/lesson0/python.exe'
$dir = 'terrain_nav/runs/competition_baseline/platform_rise20_v3'

# 1) 复核右脚登台（已有输出；重跑会新建目录）
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_competition_platform "$dir/rise20_recheck"

# 2) 平台居中（20 次换足）
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_competition_platform_center `
  "$dir/platform_arrival.json" "$dir/centered_fwd205.json" `
  --rounds 5 --step-length .04 --backshift --feet 0 1 2 3 --landing-probe `
  --front-x 2.05 --rear-x 1.88

# 3) 90° 转向
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_competition_platform_turn `
  "$dir/centered_fwd205_arrival.json" "$dir/turn_fwd205.json"

& $py -m pytest terrain_nav/tests -q -p no:cacheprovider
```

## 5. 限制与下一步

- 本次是**单次**隔离仿真，不是 20 次留出验收；`competition_stairs` 的正式导航仍未到达平台。
- 平台尺寸 1.00 × 0.90 m 是暂定值；实测后需要重跑居中与转向。
- 转向依赖原厂策略；当前只在 1.0 m 平台、居中站姿下验证。若实测平台更小或站姿不同，
  需要重新确认边缘余量。
- 下一步：按 `COMPETITION_TRAINING_SPEC.md` 做 20 次留出；接入 `competition_wood` 的
  连续登台 → 平台转向 → 复合坡道；最后做整场航段。
- 实机未验证；`adapters/dobot/` 仍为空。

## 6. 与交接文档的关系

- `COMPETITION_AGENT_HANDOFF.md` 的“当前平台问题”中：
  - 右脚登台修正：本次复核为 28/28 稳定；
  - 原厂接管后转向：本次证明**居中后**可以通过；未居中时仍会丢后足；
  - 平台居中对照：8 cm 两轮不足；需要 4–8 cm 多轮 + 实测航向 + 有界后移/下探。
- 本文只新增诊断脚本与结果，未修改 `core/`、正式仿真入口或资产。
