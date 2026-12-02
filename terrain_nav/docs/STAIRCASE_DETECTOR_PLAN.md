# 台阶结构检测专项 — 计划与测量门禁

> 状态：**门禁未通过（2026-12-02）：合成楼梯可分，但真实地图无可检测的台阶结构，检测器不实现。**
> 结果见 §4b；结论与 `errata.md` E11 一致。
>
> 以下为审查批准的测量规范与实现约束，保留供未来提高分辨率后重跑。
> 基线：`main` @ `88011a9`（含只读诊断 `_lsq_slope_deg` / `_profile_metrics`）
> 依据：`AGENT_DEBUG_LOG.md` §6c/§6d、`errata.md` E11

## 1. 已确证的证据

- stairs 阻断格生产等价坡度：`slope3=40.3°`、`slope5=36.8°`、`slope7=30.6°`，均 ≥28° 阈值；
  粗尺度门控方案被硬门禁否决。
- 原始填充高度 9 格剖面（+x）：阻断格 `resid=0.0297, max_jump=0.096, risers=2`；
  楼梯段 `resid=0.032–0.075`，部分格 `max_jump=0.238`（两级融合或空洞）。
- 结论：残差是可分主信号，但跳变分布不一致，不能直接实现。

## 2. 测量门禁（必须先跑完，未通过不得改生产代码）

### 2.1 修正诊断

1. `_profile_metrics` 必须使用 `_fill()` 的 `ok` 掩码，不能用 `_filled()` 的 0 填充输出
   （未知格会被当成 0 m，制造虚假跳变）；剖面跨 `ok=False` 时视为无效。
2. 剖面方向改为**局部梯度方向**（同时保留 +x 版本用于轴对齐场景）。
3. 增加 **7×7 / 9×9 二维平面拟合残差**（旋转无关），作为主判据；一维剖面作为辅助。

### 2.2 需要比较的总体

| 总体 | 构造 |
|---|---|
| 真实楼梯 | 当前 stairs 地图，阻断格 + x=1.4..3.4 逐 0.05 采样 |
| 平滑 30° 坡 | 合成高度场 `h = x·tan30` + 地图噪声 |
| 粗糙 30° 坡 | 同上 + 幅值 ~0.02 m 的随机起伏 |
| 阶梯化 30° 坡 | 0.10 m 阶高 / 0.17 m 踏面 |
| 楼梯旋转 45°/90° | 合成旋转楼梯，验证旋转不变性 |

### 2.3 判定规则

- 只有楼梯总体在所有指标上与上述**三类 30° 坡**都可分时，才允许进入实现；
- 若楼梯的 `max_jump` 实测 ~0.057 或 9 格剖面经常只有 1 个 riser，则阈值需下调或方案停止；
- 不可分 → 记录并停止，不改生产代码。

## 3. 若门禁通过：实现约束（审查第二版，唯一接受的规则）

```text
剖面：沿局部梯度方向，n >= 13（>= 2 个台阶周期），原始填充高度，
      用 _fill() 的 ok 掩码排除无效格（不得用 0.0 代替）
staircase =
      resid_norm > T                     # 归一化残差，T 由门禁实测确定
  and max_jump <= 0.16                   # 硬上限：拒绝 0.238 的融合跳变
  and n_risers >= 2
  and 剖面单调不减（在噪声容差内）
  and median_riser in [0.05, 0.16]
  and median_tread >= 2 cells (0.10 m)
  and median_riser / median_tread < tan(28 deg) = 0.532
  and 该格 step_rise <= 0.16 且 step_drop <= 0.16   # 既有指标独立生效
```

补充约束：

- **2D 平面残差（7×7/9×9，原始高度 + 有效掩码）为主判据**，1D 梯度剖面负责
  riser/tread 计数；旋转 45°/90° 时由 2D 判据兜底。
- 只用结构判据**抑制坡度 lethal 项**；step/drop/roughness 判据保持权威。
- **不得用中位数豁免 0.238 的 max_jump**；该格保持 lethal 直到地图真正分辨出两级。
- 不允许改 `slope_lethal_deg=28`。
- 代价项是否也做结构抑制（影响速度剖面）需单独测试，不得默认。

## 4. 验收测试清单（来自独立审查）

测量门禁：
1. `test_staircase_detector_separates_from_30deg_ramp`
2. `test_staircase_detector_profile_phase`（逐 0.05 m 采样 + 13 格剖面）
3. `test_staircase_detector_ignores_invalid_cells`

正确性/安全：
4. `test_staircase_detector_separates_from_rough_30deg_ramp`
5. `test_staircase_detector_separates_from_stepped_30deg_ramp`（0.10/0.17，riser/tread=0.588 > 0.532）
6. `test_staircase_detector_rotated_45deg` / `_rotation_invariant`
7. `test_staircase_detector_invalid_cells_not_zero`（0.238 空洞伪影不得被当作 riser）
7b. `test_staircase_detector_max_jump_above_016_rejected`
7c. `test_staircase_detector_blocking_cell_passes`（rc 69,69）
7d. `test_staircase_detector_single_ledge_not_suppressed`
8. `test_stairs_side_wall_still_lethal`
9. `test_no_nonlethal_path_up_30deg_ramp`
10. `test_30deg_ramp_interior_all_lethal`
11. `test_5cm_lip_not_lethal` / `test_15cm_step_traversable` / `test_17cm_step_lethal`
12. `test_staircase_end_to_end_command`
13. `test_flat_and_slope_scene_unchanged`、`test_plan_latency_with_structure_test`、五场景回归

## 4b. 门禁实测结果（2026-12-02，`tools/probe_staircase.py`）

合成总体（沿梯度、13 格、有效掩码）：

| 总体 | resid_norm | max_jump | risers | ratio | 2D norm |
|---|---|---|---|---|---|
| 理想楼梯 0.15/0.30 | 0.1435 | 0.150 | 2 | 0.50 | 0.247 |
| 平滑 30° 坡 | 0 | 0.029 | 0 | — | 0 |
| 粗糙 30° 坡 | 0.008–0.059 | 0.034–0.093 | 0–4 | 0.08–1.03 | 0.036–0.071 |
| 阶梯化 30° 坡 0.10/0.17 | 0.072–0.095 | 0.100 | 3–4 | 0.571–0.667 | 0.138–0.247 |
| 楼梯旋转 45° | 0.148–0.249 | 0.150 | 1–2 | 0.25–0.60 | 0.286 |
| 楼梯旋转 90° | 0.1435 | 0.150 | 2 | 0.50 | 0.247 |

合成数据下 `resid_norm > 0.12` 可把楼梯（≥0.143）与粗糙/阶梯化 30° 坡（≤0.095）分开。

**但真实 stairs 地图不满足规则**（同一工具 `--live`，300 步后）：

| 位置 | resid_norm | max_jump | risers | ratio | 结论 |
|---|---|---|---|---|---|
| (1.4, 0.5) | 0.235 | 0.150 | 1 | 0.250 | risers<2 ✗ |
| (1.5, 0.5) | 0.148 | 0.084 | 2 | **1.622** | ratio 超标 ✗ |
| (1.6, 0.5) | 0.237 | 0.145 | 1 | 0.241 | risers<2 ✗ |
| (1.8, 0.5) | 0.175 | 0.112 | 4 | 0.632 | ratio 超标 ✗ |
| (2.0, 0.5) | 0.240 | **0.203** | 4 | 0.465 | max_jump>0.16 ✗ |
| (2.2, 0.5) | — | — | — | — | 3×3 无效 ✗ |

**没有任何一个真实楼梯格通过完整规则。** 融合后的地图里 riser/tread 比被抹成 0.24–1.62，且存在 0.203 的跳变；真实数据不具备可检测的离散台阶结构。

**门禁结论：合成可分、真实不可分 → 检测器不实现。** 这与 E11 一致：0.05 m 融合高程 + 5×5 中值滤波后，楼梯已是 ~35° 连续面，没有稳定的踏步/踏面模式可供计数。若未来提高高程分辨率或改用未融合的原始深度剖面，再重跑本门禁。

## 5. 下一步（新会话可直接执行）

1. 按 §2.1 修正诊断工具并构造 §2.2 全部总体；
2. 运行并输出总体统计（中位数/最小/最大），判断可分性；
3. 可分 → 按 §3 实现并跑 §4；不可分 → 更新 E11 与 debug log，停止。
