# competition_wood 连续登台 → 平台转向 → 复合坡道

> 2026-12-04，隔离 MuJoCo 仿真。
> 场景尺寸为 `CompetitionParams` 暂定值；不是实机结果，也不是正式导航验收。

## 1. 结论

`competition_wood` 的四阶段链路已跑通（单次、两个入口）：

| 阶段 | 结果 |
|---|---|
| 右脚先迈连续登台 | **28/28 段** `landing_stable=True`，0 次 >1 N 立面接触 |
| 平台居中 | **40/40 次换足**稳定；最终四足边缘余量 0.244–0.267 m |
| 原厂 90° 转向 | `passed=True`；终端航向误差 2.34–2.78°，四足承重 |
| 复合坡道下行 | 0.75 / 1.0 m/s 通过；0.45 m/s 停在坡中低谷，作为已知低速限制 |

完整链路（`start_y=0`）：

```
platform_arrival.json
  -> centered_wood3_arrival.json   (40 次换足)
  -> turn_wood4_arrival.json       (90° 转向, hold feedback)
  -> descent_wood_v0.75_hold100.json (pass)
  -> descent_wood_v1.0_hold100.json  (pass)
```

完整链路（`start_y=+0.02`）：

```
sweep_y_0.02/platform_arrival.json
  -> sweep_y_0.02/center_arrival.json
  -> sweep_y_0.02/turn_arrival.json
  -> sweep_y_0.02/descent.json (0.75 m/s, pass)
```

## 2. 入口横向包线（重要限制）

对登台起点做了横移扫描（只改 `start_y`）。旧配置（左后足 offset `+0.05`、
最终平台段零航向）的失败：

| `start_y` | 旧配置 |
|---|---|
| 0.00 / +0.02 | 28/28 通过 |
| +0.01 / -0.01 / +0.03 | 第 13 段失败 |
| -0.02 | 第 20 段失败 |

根因诊断：
- 第 13 段失败不是阈值问题，而是**前左小腿与后左小腿自碰撞**
  （`link_front_left_calf vs link_rear_left_calf`，898/1134 个候选）。
  把左后足目标从 `+0.05`（向外）改为 **`-0.03`（向内）** 后，第 13 段
  出现 376 个静力候选，穿透降到 144。
- 第 28 段（最后一只后脚上平台）失败是 `hold_current_support` 的 IK：
  零航向重建当前站姿不可行；把**最终平台段改为实测航向**后通过。

新配置（`--left-rear-offset -.03` + 最终平台段实测航向）已验证：

| `start_y` | 新配置 |
|---|---|
| -0.04 / -0.03 / -0.02 | 28/28 通过 |
| +0.01 / +0.03 | 28/28 通过 |

20 个入口姿态（`start_y` 从 -0.04 到 +0.04，均匀 20 点）的完整留出**被居中阶段阻塞**：
新登台修正让 28/28 段通过，但平台到达站姿变得不对称（后右足 y≈-0.26，后左足
y≈+0.13，均靠近侧沿）。从该站姿执行 10 轮居中时，foot 2 / foot 1 反复出现
自碰撞/穿透而失败；把后左目标从 ±0.16 收到 +0.10 仍未通过（改在 foot 1 失败）。
`holdout_full/` 的前 3 例均 `climb_ok=true, center_ok=false`。

进一步对照均失败：

| 尝试 | 结果 |
|---|---|
| 居中顺序 `2 3 0 1` / `3 2 0 1` / `3 0 1 2` | 分别在 foot 2 / foot 3 / foot 3 失败 |
| 后左目标 `+0.10`、`+0.14`；后右 `-0.16`、`-0.20` | 仍无通过 |
| 航向偏移 ±0.02…±0.06 rad 的诊断 | 无 `static_candidate`，不能解决 |
| 四足固定、机身平移 `advance_supported` | `no_static_four_foot_transfer` |
| 四足固定、2 cm 小步机身平移 | 第一步 `static_balance`，无法移动 |
| 居中步长缩到 1 cm（40 轮） | 仍在 foot 1 失败 |
| 旧登台 + 入口 x 偏移 3 cm | 第 7 段 `measured_support_lost`（登台本身失败） |
| 几何配置 `stair_tread=0.185`（旧登台） | 第 15 段失败（几何留出轴也不可用） |
| 旧 `+0.05` + 第 13/28 段实测航向 | 第 13 段仍自碰撞失败（旧到达站姿无法保留） |
| 两段归一化：新→旧到达站姿→通用居中 | Stage A 通过；Stage B 在 foot 1 失败 |
| 目标直接设为旧居中站姿 | foot 2 自碰撞失败 |
| 前足目标加宽到 ±0.20、后足 ±0.16 | foot 1 仍失败（支撑/碰撞） |
| 把居中目标写进登台最后一段（`--final-centered`，front 2.76/rear 2.59） | 第 22 段（最后一段的前足）失败；单步跨度太大 |
| 旧登台 + 入口航向 ±2°/±3° | 登台 28/28 通过，但到达后在居中 foot 1 失败（旧到达只在 y=0/+0.02 精确站姿可居中） |
| 航向到达后跳过居中、直接转向 | 前移阶段 foot 净空 -0.030 m，`platform_contact_or_clearance_limit` |

因此，新登台修正后的平台到达站姿需要**专门的归一化控制器**（例如按实测站姿
生成对称重排序列，或改最终落脚使到达站姿对称），不是继续调 offset/顺序能解决的。

因此：
- **旧到达站姿**的 20 次“转向+下坡”留出 19/20，成立；
- **新登台修正 + 20 个入口姿态的完整链路**尚未成立。阻塞点是“新到达站姿的
  平台居中/站姿归一化”，不是登台越级或下坡。

补充对照：把后足横向 offset 扩展到“所有台阶层级”
（`--all-level-offsets`）对第 13 段无效；真正的变量是**offset 的符号**
（向内而不是向外），不是层级。

## 2b. 20 次留出（转向 + 下坡）

留出集：

```
2 个已验证登台/居中检查点 (start_y = 0, +0.02)
  x 5 个转向速率 (.55, .60, .65, .70, .75 rad/s)
  x 2 个下坡速度 (.75, 1.0 m/s)
= 20 次
```

结果：**19/20 通过**（≥18/20）。

- `summary`：`terrain_nav/runs/competition_wood/holdout_td/final_summary.jsonl`
- 唯一失败：`run 20`（`start_y=+0.02`，转向 .75，下坡 1.0 m/s）。
  转向通过，但 1.0 m/s 下坡时横向漂到 x=3.29 m，超出坡宽允许的
  `2.75 ± 0.45 m`；其余 19 例四足到出口并稳定停驻。
- 4 个 .55 rad/s 案例在初版 400 行转向循环下超时；把循环上限提到 700 行后
  4/4 通过（最终控制器已包含该修改）。

**范围说明**：这 20 次留出固定了已验证的登台/居中检查点，只变化转向速率与
下坡速度；它不是 20 个独立入口姿态。独立的入口横移扫描见第 2 节，当前只有
`0 / +0.02` 通过。

## 2b-2. 20 次完整链路留出（登台 → 居中 → 转向 → 下坡）

2026-12-04 修复居中脚本的**前右足目标符号 bug**（`+0.16` → `-0.16`）后，
执行了真正的完整链路留出：

```
2 个已验证入口 (start_y = 0, +0.02)
  x 5 个转向速率 (.55, .60, .65, .70, .75)
  x 2 个下坡速度 (.75, 1.0 m/s)
= 20 次完整运行（每次重新登台 + 10 轮居中 + 转向 + 下坡）
```

结果：**18/20 通过**（满足 SPEC 木质组合 ≥18/20）。

- 20/20 的 `center_ok=true`；修复后居中恢复 40/40；
- 2 个失败均为 `start_y=+0.02`、下坡 1.0 m/s、转向 .70 / .75：
  下坡横向漂移超界，其余阶段通过；
- 汇总：`terrain_nav/runs/competition_wood/holdout_20_full_fixed/summary_shard*.jsonl`
- 复现：`terrain_nav/runs/competition_wood/run_holdout_20_full.py`

范围说明：入口只用了两个已验证的横向位置；20 次由“入口 × 转向速率 × 下坡速度”
组成，不是 20 个不同入口姿态，但每一次都是完整链路，并达到 SPEC 的 18/20 门槛。

## 2c. 居中目标敏感性

在 `y=0` / `+0.02` 两个入口上，把居中目标从 `(2.76, 2.59)` 向两侧各扩 2 cm：

| 目标（前足 x / 后足 x） | 结果 |
|---|---|
| `(2.74, 2.57)` | 转向失败（终端约 -83.5°，未到 -90°±5°） |
| `(2.75, 2.58)` | 通过 |
| `(2.76, 2.59)` | 通过 |
| `(2.77, 2.60)` | 通过 |
| `(2.78, 2.61)` | 转向在约 -19° 时足端净空为负，中止 |

结论：居中目标的安全带约为平台中心两侧 ±1 cm；极端目标会让原厂转向
在平台/坡道边缘丢足。20 次留出使用经过验证的 `2.76/2.59`。

## 3. 关键参数

- 场景：`competition_wood`；台阶含平台 4 级，75 mm/级，踏面 180 mm，
  净宽 900 mm；平台 1000×900 mm，顶高 300 mm。
- 复合坡道：2.0×1.0 m，折点 `(0,0)/(0.55,0.14)/(1.00,0.14)/(1.18,0.07)/(1.43,0.07)/(2.00,0.30)`。
- 登台：右脚先迈；第一次平台换足抬升上限 20 mm。
- 居中：4 cm 小步 × 10 轮，实测航向，有界后移，6 mm 落地探针；
  目标前足 x=2.76、后足 x=2.59（平台中心 x=2.75）。
- 转向：原厂策略，`wz=-0.65`，`turn_stop_error=.02`，hold 阶段航向反馈；
  目标 -Y。
- 下坡：原厂策略，速度 0.75 / 1.0 m/s，出口后零命令保持 2 s；
  0.45 m/s 无法越过中部低谷。

## 4. 复现命令

```powershell
$env:PATH = 'D:\miniconda\envs\lesson0\Library\bin;D:\miniconda\envs\lesson0\Scripts;D:\miniconda\envs\lesson0;' + $env:PATH
$py = 'D:/miniconda/envs/lesson0/python.exe'
$d = 'terrain_nav/runs/competition_wood/platform_arrival_v1'

# 1) 右脚登台（新目录；--old-climb 是能进入居中的已验证到达站姿，见第 2 节）
& $py -m terrain_nav.diagnostics.competition.audit_competition_platform `
  "$d/climb_y000" --scene competition_wood --start-y 0 --old-climb --rise-limit .02

# 2) 平台居中（10 轮 = 40 次换足）
& $py -m terrain_nav.diagnostics.competition.audit_competition_platform_center `
  "$d/climb_y000/platform_arrival.json" "$d/center.json" `
  --rounds 10 --step-length .04 --backshift --feet 0 1 2 3 --landing-probe `
  --front-x 2.76 --rear-x 2.59

# 3) 90° 转向（保存转向后检查点）
& $py -m terrain_nav.diagnostics.competition.audit_competition_platform_turn `
  "$d/center_arrival.json" "$d/turn.json" `
  --turn-stop-error .02 --hold-feedback --save-final "$d/turn_arrival.json"

# 4) 复合坡道下行
& $py -m terrain_nav.diagnostics.competition.audit_competition_wood_descent `
  "$d/turn_arrival.json" "$d/descent.json" --speed .75 --hold-ticks 100
```

链路脚本随仓库提供在 `terrain_nav/diagnostics/competition/`（本机 `runs/` 下有同名旧副本，
两者内容一致，只差 import 前缀）。完整复现说明见仓库根目录 `REPRODUCE.md`。

20 次留出编排：`terrain_nav/diagnostics/competition/run_holdout_20_full.py`
（2 个入口 × 5 个转向速率 × 2 档下坡速度）；平台目标敏感性用
`terrain_nav/runs/competition_wood/run_holdout_platform.py`（2 入口 × 5 组居中目标 × 2 档速度）。

## 4b. 全程仿真录像

一次连续运行的四阶段录像（同一个 MuJoCo 模型实例，不重载检查点）：

| 项 | 值 |
|---|---|
| 文件 | `terrain_nav/runs/claude_followup_record_wood/wood_full.mp4` |
| 画面 | 960×540 + 64 px 信息条，25 fps，**2× 回放** |
| 时长 | 194.8 s（仿真时间 389.6 s） |
| 结果 | 登台 28/28、居中 40/40、转向 `passed`（航向误差 2.78°）、下坡 `passed` |
| 关键帧 | `wood_full_frames/`（每章末帧 + 运行时抽取的中间帧） |
| 汇总 | `wood_full.json`（各阶段段数、通过标志、时间戳） |

画面信息条实时显示：章节（①登台 / ②居中 / ③转向 / ④下坡）、阶段
（如“平台居中 · 第20轮 · 右后足”“左转 90°”）、仿真时间与机体 x/y。

复现（约 10 分钟，输出路径必须不存在）：

```powershell
$env:PATH = 'D:\miniconda\envs\lesson0\Library\bin;D:\miniconda\envs\lesson0\Scripts;D:\miniconda\envs\lesson0;' + $env:PATH
& 'D:/miniconda/envs/lesson0/python.exe' -m terrain_nav.tools.day_record_wood_full `
  --output terrain_nav/runs/claude_followup_record_wood/wood_full.mp4
```

实现说明：只为诊断函数增加了可选的 `observe_frame` 钩子
（`first_descent`、`center`、`turn_from_state`、`descend`），默认 `None`，
不改变任何既有行为；`turn`/`descend` 的 CLI 已复跑确认结果一致。
采样速度只影响回放，不改变控制器步长。

## 5. 限制

- **完整 20 次链路留出：18/20 通过**（2 个已验证入口 ×5 个转向速率 ×2 档下坡速度；
  每次重新登台+居中+转向+下坡）。满足 SPEC 木质组合 ≥18/20。
- 入口只覆盖 2 个已验证横向位置（y=0/+0.02）；20 次由“入口 × 转向速率 × 下坡速度”
  组成，不是 20 个不同入口姿态。
- 新登台修正（左后足内收 -0.03 + 最终平台段实测航向）能让 `-0.04…+0.03`
  的登台 28/28 通过，但新到达站姿仍未通过居中；若要求 20 个不同入口姿态，
  仍需新的到达姿态归一化控制器。
- 下一步不应继续猜 offset；应专门设计**平台到达站姿归一化**（例如先重排后足、
  改后足 y 目标/顺序，或改最后一只脚的落点，使到达站姿对称），再重跑 20 个入口。
- `--all-level-offsets` 对第 13 段无效；真正变量是 offset 符号。
- 居中目标的安全带约 ±1 cm；极端目标（`2.74/2.57`、`2.78/2.61`）会让原厂转向失败。
- 场景尺寸是暂定值；实测后需重跑。
- 所有结果来自隔离控制器/原厂策略，不经过正式 `NavigationPipeline`；不是整场导航验收。
- 实机未验证；`adapters/dobot/` 仍为空。
- 下坡 0.45 m/s 失败，0.75 / 1.0 m/s 通过；速度窗口需要按实测地形重新确认。
