# Status — 2026-12-01

## Verified working

**Core stack — 176 unit tests, all passing (~5 s):**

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
- Depth is **z-depth**, not radial (1.79 m at the principal row vs 7.07 m if radial).
- Official `policy_1.onnx` drives the robot; stands at z≈0.395 m, tilt <2.6°.
  Velocity tracking: 0.5→0.40, 0.8→0.70 m/s. **Below 0.30 m/s it does not walk.**

**Closed loop in the flat scene — WORKS:**
```
step 0  calibrate
step 2  map_build
step 9  navigate            cmd=1.0
step 244 reached=True  final (3.756, 0.005)  sim 4.88 s
```

## Not working

Four of five scenes fail at the origin:

| Scene | Result |
|---|---|
| flat | **reached** |
| slope | stop_safe, pose never changed |
| stairs | stop_safe, pose never changed |
| narrow | stop_safe, pose never changed |
| obstacle | stays navigate, pose never changed |

All four share a symptom: the plan never becomes long enough (or never
materialises) while the robot is still inside the seeded blind zone. The flat
scene escapes it because the floor returns clean returns all the way to 5.35 m;
the others put a feature at x = 1.5 m whose edges may be generating lethal cells
inside the near field.

Measured facts (20-tick diagnostics):

* The **point cloud is correct in every scene**: x ∈ [0.85, 5.35], z ∈ [0, 0.55]
  for the slope and [0, 0.61] for the narrow corridor. The depth image is 100 %
  valid in all four scenes.
* For slope and narrow, the **elevation map only holds the seeded patch**
  (542 cells), i.e. nothing past x ≈ 0.9 m is initialised even though thousands
  of points land there.
* For stairs the map fills out to x = 1.5 m (3938 free cells), so planning data
  exists but MAP_BUILD still never succeeds.
* `known=False` at x = 0.9 for both slope and narrow — this is an elevation
  initialisation problem, not a planning problem.

Ruled out: the elevation gate rejecting uphill cells (removing the gate on
first observation changed nothing and broke a test — reverted).

Next things to instrument, in order:
1. Count, per tick, how many points are in-bounds vs out-of-bounds for the
   elevation grid. The grid is y ∈ [−3, 3] while the cloud spans y ∈ [±3.76], and
   the near-field returns are sparse.
2. `_fill`'s nearest-neighbour rescue only spans 2 cells; on a slope the
   observed cells may be isolated enough that `known_mask` stays false.
3. For stairs, check `MIN_PLAN_LENGTH` against the actual plan length — the
   planning data exists, so the failure is in the gate, not the map.

## Environment notes

* `D:\miniconda\envs\lesson0\python.exe` needs `Library\bin` on `PATH` or numpy
  BLAS crashes the interpreter (`0xc06d007f`).
* MuJoCo cannot open non-ASCII paths; assets are mirrored to
  `%PUBLIC%\terrain_nav_assets`.

## Honest summary

The flat-ground closed loop is real and reproducible. Terrain scenes are not yet
working. No real-robot behaviour has been tested; every hardware parameter
remains `[待实测]`.
