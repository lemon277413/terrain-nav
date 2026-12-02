# 台阶结构检测专项 — 计划与测量门禁

> 状态：**测量阶段（审查已批准仅测量，未批准生产改动）**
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

## 5. 下一步（新会话可直接执行）

1. 按 §2.1 修正诊断工具并构造 §2.2 全部总体；
2. 运行并输出总体统计（中位数/最小/最大），判断可分性；
3. 可分 → 按 §3 实现并跑 §4；不可分 → 更新 E11 与 debug log，停止。
