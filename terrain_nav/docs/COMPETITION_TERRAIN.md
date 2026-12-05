# 比赛地形仿真模型

场地基于《地形建模描述.md》的俯视和坡道剖面。楼梯沿 +X 上行，复合坡道沿 +Y 上行，两者接同一高平台的相邻边。沿下行方向，复合坡道从高平台先下坡，经过低谷，再上到较低的平台，最后下坡回到地面。拱洞沿 X 轴开通两端。完整场地含外围围挡、加高围挡、中央隔断和地面转向区。

## 场景入口

| `--scene` | 地形 | 初始朝向与参考目标 |
|---|---|---|
| `competition_stairs` | 台阶和顶面 | 初始 +X，平台中央 `(2.04, 0)` |
| `competition_ramp` | 多折面坡道和顶面 | 初始 +X，平台中央 `(3.45, 0)` |
| `competition_arch` | 开口拱洞、顶板、侧壁和原地面 | 初始 +X，洞后 `(2.65, 0)` |
| `competition_wood` | 楼梯 → 共享平台转向 → 复合坡道 | 初始 +X，先朝平台 `(2.75, 0)` |
| `competition_arena` | 木质组合、拱洞、外围围挡与隔断 | 初始 +X，平地冒烟目标 `(1.2, 0)` |
| `competition_course` | 木质组合 + 坡道出口后的 X 向拱洞（坡底右转 90° 穿过） | 楼梯入口初始化，整场由 `day_course_full` 驱动 |

参考目标用于查看仿真。平台转向、逐个通过障碍的约束和实际比赛路线，需在后续航段验收中验证。单一终点的导航结果无法证明机器人经过了指定障碍。

```powershell
$env:PATH = 'D:\miniconda\envs\lesson0\Library\bin;' + $env:PATH
$py = 'D:/miniconda/envs/lesson0/python.exe'
& $py -m terrain_nav.sim.run_sim --scene competition_arena --goal 1.2 0 --steps 500 --viewer
& $py -m terrain_nav.tools.day_course_full --summary "$runs/course_full.json"
& $py -m pytest terrain_nav/tests/test_competition_terrain.py -q -p no:cacheprovider
```

## 暂定尺寸与实测校准

- `CompetitionParams` 集中管理尺寸、纵剖面与世界坐标中的布局。台阶含平台共 4 级，每级暂为 75 mm，踏面深 180 mm、净宽 900 mm。共用平台为 1000 × 900 mm，顶高 300 mm。
- 复合坡道长 2.0 m、宽 1.0 m。沿低处入口到高平台，用 `(s, z)` 表达的折点依次为 `(0, 0)`、`(0.55, 0.14)`、`(1.00, 0.14)`、`(1.18, 0.07)`、`(1.43, 0.07)`、`(2.00, 0.30)`，单位为米。每段用独立凸棱柱，末端高度取平台高度。
- 拱洞净宽 0.90 m、最高净空 0.85 m、直墙高 0.40 m、纵深 0.90 m。顶板暂为 0.18 m 宽平顶和两侧折面，板厚 35 mm。外围围挡参考跨度约 4.50 × 4.20 m，单层高 0.50 m。围挡开口、隔断端点和拱洞平面位置为草模假设。
- 实测后优先更新各级台阶、坡面折点、平台转向空间、拱洞横截面和围挡坐标。默认台阶等高，若现场级高不同，应记录各级顶面高程。当前物理接触沿用项目地面和几何默认参数。

Python 可使用 `compile_scene(kind, SceneParams(competition=CompetitionParams(...)))` 替换草模参数。场景生成器通过项目现有的 `build_spec()` 返回带官方机器人、相机和地形的 MuJoCo spec。

## 整场（competition_course）

`competition_course` 按 2026-12-05 的现场实测重建（`CompetitionParams.course`）：场地 4.0×4.0 m
（围挡内空），楼梯 3 级（抬升 80/85/80，平台顶 320；踏面 140、净宽 1200），平台 1.2×1.2
（北、西两条边与围挡内表面贴合），复合坡道宽 1200、水平总长 1489.65 mm（折点见 `CourseParams`），
拱洞内宽 940、顶高 900、直墙 600、洞深 780、圆拱近似（平顶宽 0，8 段折面，板厚沿用 35 mm）。
拱洞在坡道出口之后，轴线平行于楼梯入场方向，机器人下坡后右转 90°、沿 −X 穿洞。

整场由一次初始化、一个 MuJoCo 模型连续执行：

1. 右脚先迈登台（28 段）；
2. 平台居中（10 轮 = 40 次换足）；
3. 原厂策略 90° 转向；
4. 复合坡道下行（停在拱洞中心线附近）；
5. 原厂策略在坡底右转 90°（面向 −X）；
6. 沿 −X 直行穿过拱洞到终点（0.45 m/s）。

```powershell
& $py -m terrain_nav.tools.day_course_full --summary "$runs/course_full.json"
```

验收：`climb`、`center`、`turn`、`descent`、`flat_turn`、`arch` 各自 `passed`。`arch` 段记录洞内帧数、
最大中心线横偏、出口 `x`、最低机身高度和是否接触拱洞侧壁。

整场回放（960×540 + 64 px 信息条、25 fps、2× 回放）：

```powershell
& $py -m terrain_nav.tools.day_course_full `
  --video "$runs/course_full.mp4" --summary "$runs/course_full_video.json" --speed-factor 2
```

本次 5,016 帧 / 200.6 s（仿真 401.3 s），按六章切换并保存 6 张关键帧。

## 本次验证

- 六个场景均在 MuJoCo 3.17.0 编译并执行了物理步进。射线核验了台阶高度、坡道折点与低谷、平台接缝、拱洞开口和净空、围挡高度和隔断转口。独立动态探针验证了台阶立面、斜坡、拱洞地面、顶板、侧壁和隔断的接触。全量测试 219 项通过。
- 拱洞单项在第 177 步到达洞后目标。59 帧机身位置落在拱洞纵深范围内，最大中心线横偏约 0.073 m。完整场景的平地冒烟目标于第 79 步到达。旧 `flat`、`narrow` 分别于第 235 和 289 步到达。
- 2026-12-05 整场 `competition_course` 一次初始化连续跑通：登台 28/28、居中 40/40、平台转向终端误差 2.78°、坡道下行通过；坡底右转 90° 航向误差 1.07°、四足承重；随后沿 −X 穿过拱洞（洞内 124 帧，最大横向偏差 0.015 m，无侧壁接触，最低机身高度 0.381 m），终点 `x=1.17 m`。汇总见 `terrain_nav/runs/claude_followup_goal/course_turn90b_summary.json`。
- 当前导航与运动策略在 250 步内均未到达楼梯和复合坡道的平台目标。楼梯最终 `x=0.851 m`，状态为 `replan`。坡道最终 `x=1.355 m`，仍处于第一段上坡。木质组合的连续越障和完整比赛路线尚未验收。

```powershell
$runs = 'terrain_nav/runs/competition_model'
& $py -m pytest terrain_nav/tests -q -p no:cacheprovider
& $py -m terrain_nav.sim.run_sim --scene competition_arena --goal 1.2 0 --steps 110 --diagnostics-jsonl "$runs/competition_arena.jsonl"
& $py -m terrain_nav.sim.run_sim --scene competition_arch --goal 2.65 0 --steps 220 --diagnostics-jsonl "$runs/competition_arch.jsonl"
& $py -m terrain_nav.sim.run_sim --scene competition_stairs --goal 2.04 0 --steps 250 --diagnostics-jsonl "$runs/competition_stairs.jsonl"
& $py -m terrain_nav.sim.run_sim --scene competition_ramp --goal 3.45 0 --steps 250 --diagnostics-jsonl "$runs/competition_ramp.jsonl"
& $py -m terrain_nav.sim.run_sim --scene flat --goal 4 0 --steps 500 --diagnostics-jsonl "$runs/flat.jsonl"
& $py -m terrain_nav.sim.run_sim --scene narrow --goal 4 0 --steps 500 --diagnostics-jsonl "$runs/narrow.jsonl"
```
