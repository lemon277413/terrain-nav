"""Offline toe-profile diagnostic for the stock-slope failure trace.

Read-only: no production code, threshold or mask is modified.

1. Replays the recorded stock-slope trace (poses verified to 1e-8) into a
   passive map, exactly like ``probe_attitude_replay.capture_stock_trace``.
2. For ticks 96-100 finds the first blocked cell along the heading with the
   same post-support mask the follower uses, then extracts a 13-cell 5 cm
   profile from raw ``elevation._fill()`` height + validity mask.
3. Validates a piecewise line fit on analytic geometry first (stock 12 deg lip,
   continuous 12 deg, stock/flush 30 deg, 0.20 m step, 0.04 m lip only, 0.10 m
   drop, unknown cells, +/-2 cm sampling phase), then applies it to the
   observed profile. Any accepted mandatory counterexample, or insufficient
   observation, yields ``rejected_keep_original_mask``.

Run:
    python -m terrain_nav.tools.probe_ramp_profile \
        --trace terrain_nav/runs/slope_speed_nav_unwrapped.jsonl \
        --steps 101 --output terrain_nav/runs/claude_ramp_profile.json
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

from terrain_nav.core.mapping.traversability import TraversabilityParams  # noqa: E402
from terrain_nav.core.perception.depth import body_to_world  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline  # noqa: E402
from terrain_nav.sim.run_sim import PIPE_CFG  # noqa: E402
from terrain_nav.tools.probe_attitude_replay import capture_stock_trace  # noqa: E402

RES = 0.05
N = 13
TARGET_TICKS = (96, 97, 98, 99, 100)
PHASES = (-0.02, -0.01, 0.0, 0.01, 0.02)
TP = TraversabilityParams()
GATE = {
    "max_approach_deg": 6.0,
    "min_ramp_deg": 5.0,
    "max_ramp_deg": TP.slope_lethal_deg - 0.1,   # 27.9, keep the 28 deg gate
    "min_jump_m": 0.02,
    "max_jump_m": TP.step_soft_m,                # 0.06, keep step_soft
    "max_piecewise_resid_m": 0.012,
    "min_support_approach": 3,
    "min_support_ramp": 4,
}


def slope_geometry(angle_deg: float, flush: bool):
    """Top-surface toe/crest of the stock slope box (see probe_slope_transition)."""
    th = np.deg2rad(angle_deg)
    toe_x = 1.5 - 0.02 * np.sin(th)
    toe_z = 0.02 + 0.02 * np.cos(th)
    if flush:
        toe_z = 0.0
    crest_x = 1.5 + 2.5 * np.cos(th) - 0.02 * np.sin(th)
    return th, float(toe_x), float(toe_z), float(crest_x)


def analytic_cases():
    t12, x12, z12, c12 = slope_geometry(12.0, False)
    t12f, x12f, z12f, c12f = slope_geometry(12.0, True)
    t30, x30, z30, c30 = slope_geometry(30.0, False)
    t30f, x30f, z30f, c30f = slope_geometry(30.0, True)
    return [
        dict(name="stock12_lip_ramp", kind="ramp", th=t12, toe=x12, z=z12, crest=c12, expected="accept"),
        dict(name="flush12_continuous", kind="ramp", th=t12f, toe=x12f, z=z12f, crest=c12f, expected="reject"),
        dict(name="stock30_lip_ramp", kind="ramp", th=t30, toe=x30, z=z30, crest=c30, expected="reject"),
        dict(name="flush30_continuous", kind="ramp", th=t30f, toe=x30f, z=z30f, crest=c30f, expected="reject"),
        dict(name="overstep020", kind="step", th=0.0, toe=x12, z=0.0, crest=c12, h=0.20, expected="reject"),
        dict(name="lip004_flat", kind="step", th=0.0, toe=x12, z=0.0, crest=c12, h=0.04, expected="reject"),
        dict(name="drop010", kind="drop", th=0.0, toe=x12, z=0.0, crest=c12, h=0.10, expected="reject"),
        dict(name="unknown_stock12", kind="ramp", th=t12, toe=x12, z=z12, crest=c12, expected="reject", unknown=True),
    ]


def height_at(case: dict, x: float) -> float:
    if x < case["toe"]:
        return 0.0
    if case["kind"] == "step":
        return float(case["h"])
    if case["kind"] == "drop":
        return -float(case["h"])
    if x > case["crest"]:
        return float(case["z"] + (case["crest"] - case["toe"]) * np.tan(case["th"]))
    return float(case["z"] + (x - case["toe"]) * np.tan(case["th"]))


def sample_analytic(case: dict, center_x: float, phase: float):
    x = center_x + (np.arange(N) - N // 2) * RES + phase
    h = np.array([height_at(case, float(v)) for v in x])
    valid = np.ones(N, bool)
    if case.get("unknown"):
        valid[5:9] = False
    return x, h, valid


def piecewise_fit(x: np.ndarray, h: np.ndarray, valid: np.ndarray):
    """One-breakpoint piecewise line fit; returns slopes/jump/residual/support."""
    if valid.sum() < 7:
        return None
    best = None
    for k in range(1, N):
        av, bv = valid[:k], valid[k:]
        if av.sum() < GATE["min_support_approach"] or bv.sum() < GATE["min_support_ramp"]:
            continue
        pa = np.polyfit(x[:k][av], h[:k][av], 1)
        pb = np.polyfit(x[k:][bv], h[k:][bv], 1)
        ra = h[:k][av] - np.polyval(pa, x[:k][av])
        rb = h[k:][bv] - np.polyval(pb, x[k:][bv])
        rss = float(np.sum(ra * ra) + np.sum(rb * rb))
        if best is None or rss < best[0]:
            best = (rss, k, pa, pb)
    if best is None:
        return None
    rss, k, pa, pb = best
    xb = 0.5 * (x[k - 1] + x[k])
    a_ok, b_ok = valid[:k], valid[k:]
    a_vals, b_vals = h[:k][a_ok], h[k:][b_ok]
    adjacent = float(np.median(b_vals[:2]) - np.median(a_vals[-2:])) if len(a_vals) >= 2 and len(b_vals) >= 2 else float("nan")
    all_v = valid
    p1 = np.polyfit(x[all_v], h[all_v], 1)
    single_resid = float(np.sqrt(np.mean((h[all_v] - np.polyval(p1, x[all_v])) ** 2)))
    return {
        "break_index": int(k),
        "break_x_m": float(xb),
        "approach_deg": float(np.degrees(np.arctan(pa[0]))),
        "ramp_deg": float(np.degrees(np.arctan(pb[0]))),
        "toe_jump_m": float(np.polyval(pb, xb) - np.polyval(pa, xb)),
        "adjacent_jump_m": adjacent,
        "resid_m": float(np.sqrt(rss / max(int(valid.sum()), 1))),
        "single_line_resid_m": single_resid,
        "support_approach": int(a_ok.sum()),
        "support_ramp": int(b_ok.sum()),
        "support_total": int(valid.sum()),
    }


def candidate(fit: dict | None):
    if fit is None:
        return False, ["insufficient_support_or_no_breakpoint"]
    fail = []
    if abs(fit["approach_deg"]) > GATE["max_approach_deg"]:
        fail.append("approach_not_flat")
    if not (GATE["min_ramp_deg"] <= fit["ramp_deg"] <= GATE["max_ramp_deg"]):
        fail.append("ramp_outside_climbable_band")
    if not (GATE["min_jump_m"] <= fit["toe_jump_m"] <= GATE["max_jump_m"]):
        fail.append("toe_jump_outside_lip_band")
    if fit["resid_m"] > GATE["max_piecewise_resid_m"]:
        fail.append("piecewise_residual_too_large")
    if fit["support_approach"] < GATE["min_support_approach"] or fit["support_ramp"] < GATE["min_support_ramp"]:
        fail.append("support_too_small")
    return (not fail), fail


def first_blocked(free, elev, pose, max_m=4.0):
    yaw = float(pose[2])
    d = 0.0
    while d <= max_m + 1e-9:
        p = np.asarray(pose[:2], float) + d * np.array([np.cos(yaw), np.sin(yaw)])
        rc = np.floor((p - elev.origin) / elev.params.resolution).astype(int)
        r, c = int(rc[0]), int(rc[1])
        if not (0 <= r < free.shape[0] and 0 <= c < free.shape[1]):
            return None, "out_of_bounds", float(d)
        if not free[r, c]:
            return (r, c), "blocked", float(d)
        d += elev.params.resolution
    return None, "none", float(max_m)


def profile_from_fill(h, ok, r, c, dr=0, dc=0, n=N):
    rr = r + dr + np.arange(-(n // 2), n // 2 + 1)
    cc = c + dc + np.zeros(n, int)
    inb = (rr >= 0) & (rr < h.shape[0]) & (cc >= 0) & (cc < h.shape[1])
    heights = np.full(n, np.nan)
    valid = np.zeros(n, bool)
    heights[inb] = h[rr[inb], cc[inb]]
    valid[inb] = ok[rr[inb], cc[inb]]
    x = np.full(n, np.nan)
    return x, heights, valid


def observed_row(index, pose, qpos, pipe, result, free, now):
    block, reason, dist = first_blocked(free, pipe.elev, pose)
    if block is None:
        return {"tick": index, "pose": pose.tolist(), "first_block": None, "reason": reason, "free_ahead_m": dist}
    r, c = block
    h, hits, last, var, ok = pipe.elev._fill()
    x = pipe.elev.origin[0] + (r + np.arange(-(N // 2), N // 2 + 1) + 0.5) * RES
    heights = h[r + np.arange(-(N // 2), N // 2 + 1), c]
    valid = ok[r + np.arange(-(N // 2), N // 2 + 1), c]
    fit = piecewise_fit(x, heights, valid)
    passed, fail = candidate(fit)
    age = (now - last[r + np.arange(-(N // 2), N // 2 + 1), c]) / 1e9
    return {
        "tick": index,
        "pose": pose.tolist(),
        "first_block": [r, c],
        "reason": reason,
        "free_ahead_m": dist,
        "block_xyz": [float(pipe.elev.origin[0] + (r + 0.5) * RES),
                      float(pipe.elev.origin[1] + (c + 0.5) * RES),
                      float(h[r, c]) if np.isfinite(h[r, c]) else None],
        "production": {
            "slope_deg": float(result.slope_deg[r, c]) if np.isfinite(result.slope_deg[r, c]) else None,
            "rise_m": float(result.step_rise[r, c]) if np.isfinite(result.step_rise[r, c]) else None,
            "drop_m": float(result.step_drop[r, c]) if np.isfinite(result.step_drop[r, c]) else None,
            "rough_m": float(result.roughness[r, c]) if np.isfinite(result.roughness[r, c]) else None,
            "lethal": bool(result.lethal[r, c]),
            "known": bool(pipe.elev.known_mask(now)[r, c]),
        },
        "profile": {
            "x_m": [float(v) if np.isfinite(v) else None for v in x],
            "h_m": [float(v) if np.isfinite(v) else None for v in heights],
            "valid": valid.tolist(),
            "hits": [int(v) for v in hits[r + np.arange(-(N // 2), N // 2 + 1), c]],
            "age_s": [float(v) for v in age],
        },
        "fit": fit,
        "candidate": bool(passed),
        "failures": fail,
    }


def observed_variants(pose, pipe, free):
    """Grid-phase robustness: shift the profile by +/-1 cell in x and y."""
    h, _, _, _, ok = pipe.elev._fill()
    block, _, _ = first_blocked(free, pipe.elev, pose)
    if block is None:
        return []
    r, c = block
    rows = []
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            x = pipe.elev.origin[0] + (r + dr + np.arange(-(N // 2), N // 2 + 1) + 0.5) * RES
            heights = h[r + dr + np.arange(-(N // 2), N // 2 + 1), c + dc]
            valid = ok[r + dr + np.arange(-(N // 2), N // 2 + 1), c + dc]
            fit = piecewise_fit(x, heights, valid)
            passed, fail = candidate(fit)
            rows.append({"dr": dr, "dc": dc, "fit": fit, "candidate": bool(passed), "failures": fail})
    return rows


def _free_now(pipe, pose, now):
    result = pipe.trav.compute(pipe.elev, now)
    pipe._clearance = pipe._clearance_map()
    cost, blocked = pipe._apply_clearance_to_cost(result.cost, return_blocked=True)
    _, free = pipe._apply_support(cost, result.lethal, blocked, pose)
    return free


def summarize(analytic, observed, variants):
    names = {}
    for row in analytic:
        names.setdefault(row["case"], []).append(row["candidate"])
    a_sum = {k: {"n": len(v), "accepted": int(sum(v)), "all_accepted": bool(all(v))} for k, v in names.items()}
    pos = a_sum.get("stock12_lip_ramp", {}).get("all_accepted", False)
    mandatory = ["flush12_continuous", "stock30_lip_ramp", "flush30_continuous", "overstep020",
                 "lip004_flat", "drop010", "unknown_stock12"]
    neg_ok = all(a_sum.get(name, {}).get("accepted", 1) == 0 for name in mandatory)
    obs_pass = [row.get("candidate", False) for row in observed if row.get("first_block") is not None]
    obs_ok = len(obs_pass) >= 4 and all(obs_pass[:4]) if len(obs_pass) >= 4 else False
    var_ok = bool(variants) and sum(int(v["candidate"]) for v in variants) >= 7
    verdict = "candidate_passes_diagnostic_gate" if (pos and neg_ok and obs_ok and var_ok) else "rejected_keep_original_mask"
    return {
        "analytic": a_sum,
        "positive_stock12_all_phases": bool(pos),
        "mandatory_counterexamples_all_rejected": bool(neg_ok),
        "observed_accepted_ticks": int(sum(obs_pass)),
        "observed_ticks_with_block": len(obs_pass),
        "observed_ok": bool(obs_ok),
        "phase_variants_accepted": int(sum(int(v["candidate"]) for v in variants)),
        "phase_variants_n": len(variants),
        "phase_variants_ok": bool(var_ok),
        "verdict": verdict,
    }


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--trace", type=Path, default=Path("terrain_nav/runs/slope_speed_nav_unwrapped.jsonl"))
    ap.add_argument("--steps", type=int, default=101)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    if args.steps < max(TARGET_TICKS) + 1:
        ap.error("--steps must cover tick 100")
    if args.output.exists():
        ap.error("--output must name a new file")
    if not args.trace.exists():
        ap.error(f"trace not found: {args.trace}")

    live, frames = capture_stock_trace(args.trace, args.steps, 1)
    pipe = NavigationPipeline(goal_xy=np.array([4.0, 0.0]), cfg=PIPE_CFG)
    observed = []
    variants = []
    for index, pose, qpos, cloud in frames:
        now = index * 20_000_000
        ground = float(qpos[2]) - 0.39
        pipe._seed_under_robot(pose, ground, now)
        if cloud is not None:
            world = body_to_world(cloud, pose, height=float(qpos[2]))
            pipe._update_maps(world, now, np.array([pose[0], pose[1], ground + 0.40]), ground)
        result = pipe.trav.compute(pipe.elev, now)
        if index not in TARGET_TICKS:
            continue
        pipe._clearance = pipe._clearance_map()
        cost, blocked = pipe._apply_clearance_to_cost(result.cost, return_blocked=True)
        _, free = pipe._apply_support(cost, result.lethal, blocked, pose)
        observed.append(observed_row(index, pose, qpos, pipe, result, free, now))
        if index == 97:
            variants = observed_variants(pose, pipe, free)

    analytic = []
    center_x = 1.525 if not observed or observed[0].get("block_xyz") is None else observed[0]["block_xyz"][0]
    for case in analytic_cases():
        for phase in PHASES:
            x, h, valid = sample_analytic(case, center_x, phase)
            fit = piecewise_fit(x, h, valid)
            passed, fail = candidate(fit)
            analytic.append({
                "case": case["name"], "expected": case["expected"], "phase_m": phase,
                "fit": fit, "candidate": bool(passed), "failures": fail,
                "profile_h": [float(v) for v in h], "valid": valid.tolist(),
            })
    summary = summarize(analytic, observed, variants)
    payload = {
        "live": live,
        "gate": GATE,
        "target_ticks": list(TARGET_TICKS),
        "analytic": analytic,
        "observed": observed,
        "observed_phase_variants_tick97": variants,
        "summary": summary,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=1)
    print(json.dumps({"live": live, "summary": summary}, ensure_ascii=False))


if __name__ == "__main__":
    main()
