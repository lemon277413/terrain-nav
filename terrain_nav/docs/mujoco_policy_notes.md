# MuJoCo policy — measured behaviour

Date: 2026-12-01. All numbers below are **simulation measurements** with the
official `policy_1.onnx` on the official `dobot_quad.xml`, `simulation_dt=0.005`,
`control_decimation=4` (50 Hz policy). Nothing here has been verified on the
physical robot.

## Setup used

| Item | Value |
|---|---|
| Model | `dobot_quad.xml` (official) |
| Policy | `policy_1.onnx`, sha256 `23D0F713…DCD7ACCA` |
| Physics rate | 200 Hz (`opt.timestep = 0.005`) |
| Policy rate | 50 Hz (decimation 4) |
| PD gains | kp = 10, kd = 1 |
| Action scale | 0.25 |
| Default stance | FL/FR `(0, 0.84, −1.30)`, RL/RR `(0, 0.75, −1.22)` |

## Velocity tracking (straight line, 3 s after a 1 s settle)

| Command (m/s) | Achieved (m/s) | Ratio |
|---|---|---|
| 0.10 | 0.004 | ~0 |
| 0.15 | 0.004 | ~0 |
| 0.20 | 0.005 | ~0 |
| 0.25 | 0.006 | ~0 |
| 0.30 | 0.161 | 0.54 |
| 0.40 | 0.296 | 0.74 |
| 0.50 | 0.401 | 0.80 |
| 0.80 | 0.698 | 0.87 |

Standing stability: base height ≈ 0.395–0.405 m, tilt < 2.6°.

## Consequences for the speed profile

1. **The policy does not walk below ~0.30 m/s command.** It stands still.
   Commands in 0.10–0.25 m/s produce no motion at all, silently.
2. Therefore `SpeedParams.v_stop_threshold = 0.12` is **wrong for this
   controller**. Anything below ~0.30 must be treated as "stop", not "creep".
3. The plan's terrain caps of **0.20 m/s (steps) and 0.20 m/s (crouch) are
   unachievable** with this policy. A robot commanded to 0.20 at a step would
   freeze on the edge. In simulation these caps must be raised to ≥ 0.30, or the
   behaviour must become explicit stop-and-go.
4. Tracking ratio is 0.54–0.87 across the usable range. The follower must not
   assume 1:1 tracking; the pose feedback loop is what closes this gap.

## Terrain capability gap

Measured slopes and stair risers are summarised in
[`SIM_POLICY_CAPABILITY_GAP.md`](SIM_POLICY_CAPABILITY_GAP.md): the policy climbs
about 0.05 m risers and destabilises at the foot of a 6 deg ramp. The datasheet
16 cm / 30-35 deg figures belong to the vendor gait (`gait="walk"`), not to this
RL policy (`gait="rl"`); the two are different controllers.

## What this does NOT tell us about the real robot

The robot's `gait="walk"` is the vendor's own controller, not this RL policy.
Its low-speed behaviour is unknown and **must be measured on site**:

* minimum command that produces motion,
* achieved-vs-commanded ratio,
* whether it can walk slowly enough for the 0.9 m narrow section.

Do not copy the 0.30 m/s threshold to `rover_x1.yaml` without measuring.

## Recommended config split

```yaml
# sim.yaml (measured)
v_stop_threshold: 0.30
v_cap_step: 0.30
v_cap_crouch: 0.30

# rover_x1.yaml (UNMEASURED — fill in after E-tests)
v_stop_threshold: null   # measure first
```
