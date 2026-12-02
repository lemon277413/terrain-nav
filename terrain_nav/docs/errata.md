# Errata — errors found while implementing plan v3

These are corrections to the approved plan document. The code follows the
corrected versions; the plan text has not been silently changed.

## E1. Kalman posterior variance (plan v3 §7.1)

Plan text:

```
w = var / (var + var_meas)
h = w * z_meas + (1 - w) * h
var = clamp(w * var, ...)          # <-- wrong
```

With `w` defined as the Kalman gain `K = σ²/(σ² + σ²_meas)`, the posterior
variance is `(1 - K) · σ²`, not `K · σ²`. Using `w · var` makes the estimate
*overconfident after the first update and then wrong in the other direction*.

Correct (implemented in `core/mapping/elevation.py`):

```
k   = var / (var + var_meas)
h   = (1 - k) * h + k * z_meas
var = (1 - k) * var
```

Covered by `tests/test_elevation.py::test_repeated_observations_reduce_variance`.

## E2. Slope across a riser is fictitious (plan v3 §8.2 / §6)

The plan computes slope with a 3×3 least-squares plane fit. A 3×3 window
straddling a step sees `Δh = 0.08..0.16 m` over `Δx = 0.05 m`, i.e. 58–73°.
Applied naively, **every step at or above the soft threshold becomes lethal**,
and the carefully chosen 0.16 m step rating is never reached — the step metric
is pre-empted by a slope artefact.

Fix (implemented in `core/mapping/traversability.py`):

* A cell is "step-dominated" when `step_rise > step_soft` or `step_drop > drop_soft`.
* For step-dominated cells the slope term is suppressed; the step metric is the
  correct descriptor of the local shape.
* `free` still requires a *real* surface estimate (finite raw slope) so cells
  with too few valid neighbours are not planned on.

Covered by `tests/test_traversability.py::test_step_below_rating_is_traversable_but_costs_more`.

## E3. Single-miss probability equals the free threshold

One miss yields `p = sigmoid(logit(0.4)) = 0.40` exactly. Defaulting the free
threshold to `p_free = 0.40` with a strict `<` comparison makes a single miss
count as *not free*. Default raised to `0.45` in `OccupancyGrid.free_intervals`.

Not a plan error, but a boundary worth recording — it will bite again anywhere
`p_free` is compared against raw log-odds.

## E5. Sparse elevation makes the slope fit fail everywhere

The plan assumes a dense cloud. With points spaced at 0.10 m on a 0.05 m grid,
only every other cell is measured, so a 3x3 window has 2-4 valid neighbours and
`slope_deg` returns NaN almost everywhere. `free` then becomes empty and no plan
can be made — the failure looks like "A* is broken".

Fix (implemented in `ElevationMap._fill`): cells within `max_gap_fill_cells`
(default 2) of a real measurement inherit its **height, hit count, timestamp and
variance**. Inventing a height without inheriting the confidence would have
created unearned trust.

## E6. Traversability never consulted the 3D occupancy

`Traversability` derives lethality from elevation derivatives only. A wall whose
surface was never absorbed into the elevation map — or a bar above the ground —
was invisible to planning. `NavigationPipeline._apply_clearance_to_cost` now
folds the 3D clearance into the 2D cost, making `clearance < ROBOT_STAND_HEIGHT`
lethal.

## E7. `map_version` lived on the wrong class

The contract put `map_version` on `TerrainMap`, but the pipeline uses
`ElevationMap`. Added `map_version` / `bump_map_version()` to `ElevationMap` and
made the pipeline bump it whenever the **blocked set** changes (lethal OR
clearance), not only when the lethal set changes.

## E8. MuJoCo cannot open a non-ASCII path on Windows

`MjSpec.from_file` fails with "Error opening file" for this project's Chinese
path. `adapters/sim_mujoco/model.py` mirrors the assets to
`%PUBLIC%\terrain_nav_assets` and loads from there. Verified: the same model
loads from an ASCII path.

## E9. The seed slice was sized by `seed_radius`, so `seed_length` never applied

`_seed_under_robot` marks the forward blind strip (`seed_length`, 0.95 m) as
known because a forward camera cannot see the floor closer than ~0.87 m. The
array slice that bounds the loop was computed from `seed_radius` (0.55 m) only,
so the rectangle beyond 0.55 m was clipped away without any error. The result
was a 5-cell `unknown` band (x ≈ 0.60–0.80 m) that disconnected the start
region from the observed floor: A* failed from every frontier, no plan was
produced, and the robot froze at the origin.

Fix (implemented in `core/pipeline.py`): the slice is sized by
`max(seed_radius, seed_length)`. Measured on `obstacle`: connected component of
the robot 526 → 5146 cells, max reachable x +0.68 → +5.38 m.

Covered by `tests/test_pipeline.py::test_seed_reaches_seed_length_not_only_seed_radius`.

## E10. A 4 m plan did not fit the 30 ms A* budget

At `weight=2` a 4 m query over the 200×120 grid needed 96–242 ms (measured), so
`astar` returned `None` on its timeout; the pipeline then issued no command for
that tick. Weight 4 was marginal; weight 8 succeeded in every sampled query. The
weight only trades path optimality — the cost field, lethal mask and diagonal
corner rule are unchanged. `_plan_reduced_horizon` remains as a fallback when a
query still exhausts the budget.

Covered by the existing `tests/test_astar.py` contract (unreachable and
corner-rule cases still return `None`).

## E11. A 0.15 m staircase is aliased into a ~35 deg slope

Measured on the `stairs` scene at the blocking cell rc=(69,71):

```
h=+0.016  slope=38.0 deg (3x3)  slope5=35.1 deg (5x5)
rise=0.057  drop=0.003  rough=0.035
```

The staircase is 0.15 m rise / 0.30 m tread (26.6 deg average), with risers
inside the 16 cm step rating. But the fused elevation surface plus the 5x5
median filter smear each riser over 2-3 cells: the per-cell rise reads 0.057 m
(just below `step_soft_m = 0.06`, so slope suppression does not engage) and the
local slope reads 35-38 deg at both 3x3 and 5x5 scales. The map therefore
cannot distinguish this climbable staircase from a real 35 deg slope.

Ruled out:

* Multi-scale (3x3 vs 5x5) disagreement as a discriminator -- the two agree.
* **Coarse-scale gate (7x7)**: measured with a production-equivalent least-squares
  fit on the same 5x5 median-filtered surface. At the blocking cell the values
  are 3x3 = 40.3 deg, 5x5 = 36.8 deg, **7x7 = 30.6 deg** -- still above the
  28 deg lethal threshold, so the gate would not suppress the cell it targets.
  Across the staircase (y = 0.5, x = 1.4..3.4) the 7x7 slope samples 19.4-50.2 deg
  and several cells exceed 28 deg. The coarse-gate plan was rejected by its own
  hard gate; no code was changed.
* Lowering `step_soft_m` or wiring the old `slope_suppress_step_m = 0.02` --
  0.02 would suppress every slope above 21.8 deg, including legitimate
  28-30 deg ramps. The dead field was removed; do not re-add it.

A structure detector (flat tread + discrete riser) was measured as the next
candidate and also failed its gate: on synthetic staircases `resid_norm` is
0.143 and the riser/tread ratio is 0.50, separable from rough/stepped 30 deg
ramps, but **no live staircase cell passes the rule** — the fused map shows
riser/tread ratios of 0.24-1.62, frequent single-riser profiles and a 0.203 m
jump (above the 0.16 m rating). The real map does not preserve the discrete
structure. See `docs/STAIRCASE_DETECTOR_PLAN.md` §4b for the full table.

This is a representation limitation, not a threshold bug. Fixing it needs a
representation change (raw/multi-cell step detection, a period-aware >= 7x7 fit
with edge-safe logic, or staircase structure detection) and its own test set
(see `AGENT_DEBUG_LOG.md`). The `stairs` scene also dead-ends at 0.9 m with the
goal on the floor beyond, so it cannot validate a climbing fix until its
geometry is corrected.

## E4. ONNX download can silently produce a 0-byte file

`Invoke-WebRequest` exited 0 and produced a 0-byte file when the connection to
`raw.githubusercontent.com` dropped. Always verify size and hash
(`docs/onnx_verification.md`) before trusting the file.
