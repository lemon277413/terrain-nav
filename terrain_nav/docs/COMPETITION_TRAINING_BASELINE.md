# 比赛地形训练阶段 A 基线

## 实验条件

使用 `CompetitionParams` 的草模尺寸。当前工作树的扫图目录中只有计划，实际阶高和坡面控制点尚待校准。对照固定 MuJoCo 3.17.0、原厂 ONNX 和现有隔离仿真控制链。每个方向分别使用居中对准、横移 30 mm 且偏航 5° 两种固定起点。每种起点跑四档受控速度和一次现有导航，合计 **40 次**，共同时间上限 5 s。下行从对应的顶平台起步。基准提交为 `04f015d`，实验入口及草模为当前工作树内容。原始清单保存每次使用的策略 SHA-256 和几何参数。

受控组按初始朝向保持航向，比较 0.25、0.45、0.75、1.00 m/s 指令。导航组沿用现有深度、建图、规划、跟踪和命令发送。两组用相同采样口径记录命令、世界速度、姿态和地形接触。在两组草模测试中，倾角达到 40° 提前停止，属于隔离实验判据。基线到达表示进入目标 0.25 m 范围且轨迹位于测试走廊、终点高程合理。单独做 1 s 停驻复测，最后 0.25 s 要求全程低于 0.05 m/s。

## 结果与分流

| 方向 | 受控到达 | 导航到达 | 最早可见偏差与后续方向 |
|---|---:|---:|---|
| 上楼 | 0/8 | 0/2 | 居中对照在 1.00 m/s 下第 63 帧已见首阶立面接触。居中闭环第 72 帧出现立面接触，第 78 帧首次因可行前进行程不足否决。优先改进首阶落脚及移重，地图和跟踪器仍需独立核对。 |
| 下楼 | 5/8 | 1/2 | 原厂在部分速度下能到出口，0.25 m/s 没有有效离开平台。同一时间上限内，居中闭环到 x=0.552 m 后超时。受控到达后停驻复测仍未达标，撤掉前向与偏航命令也未达标。 |
| 复合坡道上行 | 0/8 | 0/2 | 闭环停留在首段一带。居中受控延长至 10 s 后，1.00 m/s 可推进到 x=2.582 m，仍在末段上坡。需继续区分末段坡面能力与闭环速度差。 |
| 复合坡道下行 | 4/8 | 0/2 | 受控 0.75、1.00 m/s 两个初始条件均可进入出口。闭环两组停在 x=1.77–1.98 m。优先对比谷底到末段的命令与实际速度，停驻另行验收。 |

草模楼梯首阶另复用了分步控制。从近首阶稳定站姿开始，左右前脚先迈两个名义起点均在同一连续运行内达到四足首阶承重。每组有效记录 7292 帧，未检测到超过 1 N 的足端立面接触。这是单级几何控制的结果，使用已知仿真地形，完整上楼与鲁棒性门槛仍待验收。

坡道居中下行在 x=1.60–2.20 m 比较同一区间。受控组 0.75 m/s 指令下，前向实速中位数为 0.520 m/s。闭环指令中位数为 0.695 m/s，前向实速中位数为 0.332 m/s。两组仍有横向和航向行为差异，当前证据支持检查闭环命令和跟踪状态。

在相同首阶控制之后继续第二阶，两种先迈顺序均让双前足在第二阶承重，随后原四足移重参考因穿透被拒。固定实测足位后各扫描 12 个不增加原抬升量的移重候选，全部因前髋穿入第三阶或机身穿入平台而被拒。扩展抬升后，每组 15 个候选中各有 10 个通过完整参考检查。其中前移 50 mm、抬升 50 mm 是通过检查的最小前移和抬升组合。

在左前足先迈的连续动态对照中，机身前移和抬升各 50 mm 后四足稳定，随后左右后足都在第一阶完成补步。左后足上第二阶时，872 个穿透候选全部涉及同侧前后小腿冲突。用交接时的实际足位重算，左后足落点向外移 50 mm 后得到完整参考。

左后足外移 50 mm 的动态验证与前一对照的前 12 段逐帧一致。第 14 段于 73.920 s 结束，四足均在第二阶稳定承重。自近首阶站姿起至此，每 5 ms 采样未发现超过 1 N 的足端立面接触。该对照只执行了一个居中起点，仍需校准赛道，并验证另一个起步顺序、更多偏差及完整上楼。

## 命令与日志

在仓库根目录执行。批量入口要求使用新的输出目录，重复实验可更换目录名。

```powershell
$env:PATH = 'D:\miniconda\envs\lesson0\Library\bin;' + $env:PATH
$py = 'D:/miniconda/envs/lesson0/python.exe'
$dir = 'terrain_nav/runs/competition_baseline'
& $py -m terrain_nav.tools.competition_baseline "$dir/stairs_v1" --cases stairs_up stairs_down --offset
& $py -m terrain_nav.tools.competition_baseline "$dir/ramp_v1" --cases ramp_up ramp_down --offset
& $py -m terrain_nav.tools.competition_baseline "$dir/stairs_stop_v1" --cases stairs_down --offset --mode control --steps 500 --hold-ticks 50
& $py -m terrain_nav.tools.competition_baseline "$dir/stairs_zero_stop_v1" --cases stairs_down --offset --mode control --steps 500 --hold-ticks 50 --zero-yaw-at-hold
& $py -m terrain_nav.tools.competition_baseline "$dir/ramp_extended_v1" --cases ramp_up ramp_down --mode control --steps 500 --hold-ticks 50
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 competition_first_tread "$dir/first_tread_control_v1.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 competition_second_tread "$dir/second_tread_control_v1.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 competition_second_tread_lift "$dir/second_tread_lift_control_v1.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 competition_second_tread_clearance "$dir/second_tread_clearance_v1.json"
& $py -m pytest terrain_nav/tests -q -p no:cacheprovider
```

全量测试 214 项通过。草模对照支持先推进上楼的分步控制和下行的闭环与停驻诊断。实测地形的阶段 A 和后续留出组尚未验收，当前未启动 RL。

## 后续停驻与第三阶对照

下楼沿用 0.45 m/s 指令，两个既有起点首次进入出口范围后将前向、横向和偏航命令同时清零，连续观察 3 s。两组进入出口时机身速度分别约 0.61、0.71 m/s。从首次三轴命令清零起算，持续低于 0.05 m/s 的时间分别为 0.84、1.12 s，沿下楼方向总位移约 0.140、0.159 m，3 s 时速度均低于 0.002 m/s。两组最终均满足末尾 0.25 s 停驻窗口。此前 1 s 的验证窗口包含了仍在减速的帧。上述为受控运动数据，闭环停驻仍需在独立航段验证。

在第二阶的四足实际足位上重算第三阶左前足轨迹。原姿态范围未产生候选。允许先后移机身后得到完整参考。地形、落点和动力学约束保持相同。

左前足先迈的连续动态回合共完成 28 个阶段，146.84 s 时四足均在高平台稳定承重。采样间隔 5 ms，全程未检出超过 1 N 的足端立面接触。右前足先迈的回合于 104.64 s 达到第三阶三足承重。右后足仍在第二阶，35 个端点候选均在重建当前四足站姿的首帧因逆运动学失败，未发出这一步动作。上述为两个名义居中用例，均依赖参考控制器读取仿真地形。

右脚顺序的失败快照中，零航向重建足位的最大误差为 5.219 mm。只将航向切换为实测 −0.02247 rad 后，误差降为 0.999 mm，并得到通过完整采样检查的参考。左脚顺序平台停驻时，机身速度约 0.00014 m/s。各类保持与摆腿前稳定阶段合计约 59.6 s，后续缩时可先对比固定等待与实测承重触发。

右脚顺序的动态复跑只在第三阶右后足换步使用实测航向。前 20 段与原对照逐帧一致，第 21 段四足稳定站上第三阶。第 22 段右前足在 114.630 s 首次接触高平台，但在 115.715 s 丢失预期前足支撑，触发 `measured_support_lost`，当时执行器饱和。该回合未检出超过 1 N 的足端立面接触。下一项诊断应对比两种顺序的平台着地、支撑反力和扭矩轨迹，定位首次失稳，而后再进入平台转向验收。

右脚登台失败的参考要求机身抬升 110 mm。进入着地保持后，前足支撑从约 6.4 和 3.9 N 降至约 2.7 和 1.5 N，同期扭矩持续饱和。左脚成功对照同期两只前足各保持约 15–20 N，扭矩峰值占限幅约 86%。在相同右脚交接快照限制候选抬升为不超过 20 mm 时，找到完整参考，两只前足的计划承重均约 20.1 N。限制高度也改变了选中的平面位置和承重分配，动态对照用于验证这项候选选择办法。

20 mm 抬升上限用于右脚第一次登台换足后，前 21 段与失败对照逐帧一致，随后全部 28 段通过。146.840 s 时四足在平台承重，机身速度约 0.00020 m/s。全程未观测到超过 1 N 的足端立面接触。保存了登台前及登台后的 MuJoCo 完整积分状态。

转向先恢复同一次右脚登台的积分状态并逐项核对。原厂策略接管后约 40 ms，右后足已失去平台接触，最小足部净空约 −28 mm，触发台沿保护。此时处于前移阶段，尚无转向指令。后续对照采用分步移足先获得可切换的站姿。

原始记录位于 `terrain_nav/runs/competition_baseline/stairs_stop_3s_v2/` 和 `third_tread_snapshot_v2.json`。停驻复测可运行下列命令，检查 0.45 m/s 两条记录。

```powershell
& $py -m terrain_nav.tools.competition_baseline "$dir/stairs_stop_3s_replay" --cases stairs_down --offset --mode control --steps 500 --hold-ticks 150 --zero-yaw-at-hold
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 competition_ascent_full "$dir/full_ascent_v2.json" --lead-foot 0
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 competition_ascent_full "$dir/full_ascent_right_v2.json" --lead-foot 1
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_stair_roundtrip_phase1 competition_ascent_yaw "$dir/full_ascent_right_yaw_v2.json"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_competition_platform "$dir/platform_rise20_v3"
& $py -m terrain_nav.runs.codex_mujoco_attitude.audit_competition_platform_turn "$dir/platform_rise20_v3/platform_arrival.json" "$dir/platform_rise20_v3/stock_turn_v3.json"
```
