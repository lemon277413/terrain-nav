# 复现指南

> 2026-12-05 核对。所有命令在仓库根目录执行；`python` 指你自己的 3.10 解释器
> （开发环境实测 3.10.19）。

## 0. 环境

```powershell
git clone https://github.com/lemon277413/terrain-nav.git
cd terrain-nav
python -m venv .venv
.venv\Scripts\pip install -r requirements.txt
```

版本已在 `requirements.txt` 固定：NumPy 2.2.6、SciPy 1.15.3、MuJoCo 3.17.0、
onnxruntime 1.23.2（CPU）、OpenCV 5.0.0.93、Pillow 12.1.1、pytest 9.2.0。

三个环境约束：

1. **MuJoCo 不能打开非 ASCII 路径。** 克隆到中文路径时，`adapters/sim_mujoco/model.py`
   会把资产镜像到 `%PUBLIC%\terrain_nav_assets`（需要可写）；克隆到纯 ASCII 路径则直接读取仓库内资产。
2. **Windows + conda 的 BLAS**：若 numpy 矩阵乘崩溃（`0xc06d007f`），把 conda 环境的
   `Library\bin` 放到 `PATH` 最前面，再启动 Python。
3. **录像需要桌面 OpenGL 上下文**（Windows 用 WGL）。纯无桌面会话下离屏渲染会失败。

## 1. 复现一：导航系统整场仿真

```powershell
python -m pytest terrain_nav/tests -q                        # 216 项（含本仓库新增的 2 项导入冒烟）
python -m terrain_nav.tools.smoke_mujoco                     # MuJoCo 冒烟
python -m terrain_nav.sim.run_sim --scene flat --steps 500
python -m terrain_nav.sim.run_sim --scene narrow --steps 500
python -m terrain_nav.sim.run_sim --scene slope --steps 500
python -m terrain_nav.sim.run_sim --scene stairs --steps 500
python -m terrain_nav.sim.run_sim --scene obstacle --steps 500
```

比赛草模：`competition_stairs`、`competition_ramp`、`competition_arch`、
`competition_wood`、`competition_arena` 同样可作 `--scene`：

```powershell
python -m terrain_nav.sim.run_sim --scene competition_wood --viewer
python -m terrain_nav.sim.run_sim --scene competition_wood --steps 500 --diagnostics-jsonl out.jsonl
```

这是完整的 `NavigationPipeline`（感知 → 建图 → 规划 → 跟踪 → 状态机），
不是下文的隔离控制器链路。已知口径见 `terrain_nav/docs/DEFENSE_ARCHITECTURE.md`：
flat/narrow/obstacle 到达，slope/stairs 未到达（策略能力 + 1.5D 表示）。

## 2. 复现二：competition_wood 四阶段链路

链路脚本已随仓库提供：`terrain_nav/diagnostics/competition/`（11 个模块 + 1 个编排脚本）。
它们只调用仿真适配层与 MuJoCo，不改 `core/`。

```powershell
$py = '.venv\Scripts\python.exe'     # 替换成你的解释器
$d  = 'terrain_nav/runs/competition_wood/repro'

# 1) 右脚先迈连续登台（28 段，保存 platform_arrival.json）
& $py -m terrain_nav.diagnostics.competition.audit_competition_platform `
  "$d/climb" --scene competition_wood --start-y 0 --old-climb --rise-limit .02

# 2) 平台居中（10 轮 = 40 次换足）
& $py -m terrain_nav.diagnostics.competition.audit_competition_platform_center `
  "$d/climb/platform_arrival.json" "$d/center.json" `
  --rounds 10 --step-length .04 --backshift --feet 0 1 2 3 --landing-probe `
  --front-x 2.76 --rear-x 2.59

# 3) 原厂 90° 转向（保存转向后检查点）
& $py -m terrain_nav.diagnostics.competition.audit_competition_platform_turn `
  "$d/center_arrival.json" "$d/turn.json" `
  --turn-rate .65 --turn-stop-error .02 --hold-feedback --save-final "$d/turn_arrival.json"

# 4) 复合坡道下行（0.75 m/s，出口后 100 tick 零命令停驻）
& $py -m terrain_nav.diagnostics.competition.audit_competition_wood_descent `
  "$d/turn_arrival.json" "$d/descent.json" --speed .75 --hold-ticks 100
```

判定口径：

- 登台：28 段全部 `landing_stable=True`；
- 居中：40 次换足全部稳定，四足边缘余量 > 0；
- 转向：`turn.json` 的 `passed=True`（终端航向误差 < 5°、四足在平台、速度 < 0.05）；
- 下坡：`descent.json` 的 `passed=True`（到 y≤−2.55、z<0.50、|x−2.75|<0.45、尾部 13 tick 速度 < 0.05）。

单次实测结果见 `terrain_nav/docs/COMPETITION_WOOD.md`。20 个不同入口姿态目前**不成立**，
原因和已排除的对照都在该文档第 2 节。

## 3. 复现三：20 次完整链路留出

```powershell
# 4 个分片并行；每个分片独立进程，共享同一个 summary 文件
& $py -m terrain_nav.diagnostics.competition.run_holdout_20_full --shard 0 --shards 4
& $py -m terrain_nav.diagnostics.competition.run_holdout_20_full --shard 1 --shards 4
& $py -m terrain_nav.diagnostics.competition.run_holdout_20_full --shard 2 --shards 4
& $py -m terrain_nav.diagnostics.competition.run_holdout_20_full --shard 3 --shards 4
```

产物在 `terrain_nav/runs/competition_wood/holdout_20_full_repro/`，每行一个 JSON。
验收：20 次中至少 18 次 `overall=true`。
注意这 20 次由 **2 个已验证入口 × 5 个转向速率 × 2 档下坡速度** 组成，
不是 20 个不同入口姿态。

## 4. 复现四：全程录像

```powershell
& $py -m terrain_nav.tools.day_record_wood_full `
  --output terrain_nav/runs/claude_followup_record_wood/wood_full.mp4 --speed-factor 2
```

一个 MuJoCo 实例连续跑完四阶段，输出 960×540+64 px 信息条、25 fps、2× 回放
（约 4,900 帧）。任一阶段失败则不出片。`--speed-factor 1` 为实时。

## 5. 复现五：整场（competition_course）

`competition_course` 按 2026-12-05 的现场实测重建：场地 4.0×4.0 m（围挡内空），楼梯 3 级
（抬升 80/85/80、踏面 140、净宽 1200），平台 1.2×1.2（顶高 320，北、西两边贴围挡），
复合坡道宽 1200、水平总长 1489.65 mm，拱洞内宽 940、顶高 900、墙高 600、洞深 780（圆拱近似）。
拱洞在坡道出口之后，轴线平行于楼梯入场方向，机器人下坡后右转 90°、沿 −X 穿洞。

```powershell
& $py -m terrain_nav.tools.day_course_full `
  --summary terrain_nav/runs/claude_followup_goal/course_full_summary.json
```

一次运行、一个 MuJoCo 模型、一次初始化，依次执行：

1. 右脚先迈登台（28 段）；
2. 平台居中（10 轮 = 40 次换足）；
3. 原厂策略 90° 转向；
4. 复合坡道下行（停在拱洞中心线附近）；
5. 原厂策略在坡底右转 90°（面向 −X）；
6. 沿 −X 直行穿过拱洞到终点（原厂策略，0.45 m/s）。

`course_full_summary.json` 里 `climb/center/turn/descent/flat_turn/arch` 各自给出判定；`arch` 段记录
洞内帧数、最大中心线横偏、出口 x、最低机身高度、是否接触拱洞侧壁。验收：`passed=true`。

单次实测（2026-12-05）：登台 28/28、居中 40/40、平台转向 2.78°、下坡 `passed`、
坡底右转 1.07°、拱洞 124 帧 / 最大横向偏差 0.015 m / 无侧壁接触，整场 `passed=true`。

整场也可以录成回放（960×540 + 64 px 信息条、25 fps、2× 回放，输出路径必须不存在）：

```powershell
& $py -m terrain_nav.tools.day_course_full `
  --video terrain_nav/runs/claude_followup_goal/course_full.mp4 `
  --summary terrain_nav/runs/claude_followup_goal/course_full_video_summary.json `
  --speed-factor 2
```

本次录像 5,016 帧 / 200.6 s（仿真 401.3 s），画面按
①登台 / ②居中 / ③平台转向 / ④下坡 / ⑤坡底右转 / ⑥穿拱洞分章，并在每章末保存关键帧到
`course_full_frames/`。`--speed-factor 1` 为实时。

## 6. 已知边界

- `terrain_nav/runs/` 被 `.gitignore` 排除：历史检查点、原始日志和旧版诊断脚本
  只在开发机磁盘上，不在仓库里。仓库内可复现的是上面第 1–4 节。
- 四阶段链路使用隔离控制器与原厂 ONNX 策略，**不经过** `NavigationPipeline`，
  不是整场导航验收；实机未验证，`adapters/dobot/` 为空。
- 导航侧 A* 有 30 ms 墙钟预算，同一输入在机器负载不同时可能走出不同路径；
  链路侧控制是确定性的，同版本同入口应逐步一致。
- 场景几何（台阶 75 mm/180 mm、平台 300 mm、坡道折点）为暂定值，
  实测几何导入后需重跑。
