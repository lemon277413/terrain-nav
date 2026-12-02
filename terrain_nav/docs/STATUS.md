# Status — 2026-12-02

## Verified working

**Core stack — 191 unit tests, all passing (~7 s):**

| Layer | Modules |
|---|---|
| Contracts | `core/types.py` — PoseEstimate/RawTelemetry split, map_version, command_id, contract v3 |
| Mapping | `occupancy` (log-odds + vectorised 3D DDA), `elevation`, `traversability` |
| Perception | `depth`, `filter`, `pose` (MapICP + quality gate) |
| Planning | `astar`, `footprint`, `simplify`, `smooth`, `speed_profile`, `replanner` |
| Control | `motion_link`, `path_follower` |
| Mission | `dock`, `state_machine` |
| Assembly | `pipeline` |

**MuJoCo adapter:**
- Official `dobot_quad.xml` + meshes load; 12 actuators; joint order == training order.
- Camera verified 6/6 (axes, pitch, no self-occlusion, plausible depth).
- Depth is **z-depth**, not radial.
- Official `policy_1.onnx` drives the robot; stands at z≈0.395 m, tilt <2.6°.
- Velocity tracking: 0.5→0.40, 0.8→0.70 m/s. **Below 0.30 m/s it does not walk.**

## Scene results (run_sim, 500 steps, default parameters)

| Scene | Result | Steps | Notes |
|---|---|---|---|
| flat | **reached** | 235 | no regression after the 2026-12-02 fixes |
| narrow | **reached** | 297 | was frozen mid-session; fixed by `PLAN_WEIGHT=8` |
| obstacle | **reached** | 236 | was frozen at the start; root cause chain in `AGENT_DEBUG_LOG.md` §6c |
| slope | not reached | — | latest standard run stops at x≈1.49 m at the ramp foot. A passive trace found 491 map-version replans in 500 ticks; 9 full A* timeouts, of which 5 fallback searches also timed out and produced no command (steps 47–51). Commands later resume and the final stall is still at the policy/terrain boundary, but the planning chain is not healthy enough to call this a pure locomotion failure. |
| stairs (capability) | — | — | riser sweep with a constant heading-held command: climbs **0.05 m** risers stepwise (max body z 0.65 m, reaches the top at x 3.38 on a 2.4 m wide run); **0.10 m and 0.15 m fail at the first riser** (max z 0.42–0.47). The sim policy's climbable limit is ~0.05 m, far below the 0.16 m datasheet rating |
| stairs | not reached | — | scene corrected on 2026-12-02: a 1.9 m platform now continues from the top step, so the goal lies on it (the old run dead-ended in a 0.9 m cliff). Two independent failures remain: (a) the climbable staircase is aliased into a ~35° slope by the fused 5 cm elevation + 5×5 median filter (errata E11), giving a spurious lethal cell at the corner; (b) the locomotion policy destabilises on the 0.15 m risers (z drops 0.36→0.16, the same ramp-foot failure as `slope`) |

## 2026-12-02 fixes (all in `core/pipeline.py`)

1. `_seed_under_robot()` sized its slice with `seed_radius` only; `seed_length`
   (0.95 m) never applied. The 0.6–0.8 m blind band stayed unknown and
   disconnected the start from the observed floor.
2. `_make_plan()` retargeted an unknown goal to the globally nearest free cell,
   which could be in another connected component. It now retargets whenever the
   goal is unknown, out of bounds, **or finite but in another 4-connected
   component**, and marks such plans `partial`.
3. A* at weight 2 needed 96–242 ms for a 4 m query and missed the 30 ms budget.
   `PLAN_WEIGHT = 8.0` fits; `_plan_reduced_horizon()` remains as a fallback.

4. The robot-local support domain (`_apply_support`, `_support_region`) is
   re-asserted every tick, so a robot standing still for longer than
   `fresh_max_s` can still plan **and be commanded**. It opens only unknown,
   non-lethal, non-clearance-blocked cells inside the same 0.55 m disc +
   0.95×0.30 m strip the elevation seed already assumes. Planner, frontier and
   `PathFollower` all consume the same feasibility mask (`isfinite(cost)`), and
   the replanner is given that same cost.

Verification: 191 unit tests pass; flat / narrow / obstacle reach the goal.

Planning latency measured with `tools/diag_live.py` (`_make_plan`, wall clock):

| Scene | p50 | p95 | max | n |
|---|---|---|---|---|
| obstacle | 3.1 ms | 5.3 ms | 44.3 ms | 236 |
| narrow | 2.5 ms | 4.9 ms | 17.7 ms | 297 |

(Measured after the component-labelling change in `e902372`.)

The 30 ms design target holds at p95; the single 45 ms outlier is above it and
is not claimed as met.

## Not working / open

* `slope`: final stall remains at the ramp foot, but global `map_version` changes
  trigger near-per-frame A* and make command continuity depend on the 30 ms
  wall-clock cutoff. Separate planner timing from locomotion capability before
  assigning a single cause.
* `stairs`: stops with a 47° yaw; not yet diagnosed.
* Footprint validation does not reject an unsafe A* path: `_make_plan` falls
  back to the unsmoothed path when smoothing fails.
* No real-robot behaviour has been tested; every hardware parameter remains
  `[待实测]`.

## Environment notes

* `D:\miniconda\envs\lesson0\python.exe` needs `Library\bin` on `PATH` or numpy
  BLAS crashes the interpreter (`0xc06d007f`).
* MuJoCo cannot open non-ASCII paths; assets are mirrored to
  `%PUBLIC%\terrain_nav_assets`.

## Honest summary

Three of five scenes now reach the goal end-to-end. `slope` and `stairs` remain
open and are tracked as a separate issue in `AGENT_DEBUG_LOG.md`. Unit tests
passing is not end-to-end evidence; the table above is.
