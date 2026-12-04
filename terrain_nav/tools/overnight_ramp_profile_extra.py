"""Overnight extra gate for the ramp-toe piecewise candidate.

Read-only. Extends the existing `probe_ramp_profile` analysis with the
counterexamples the handoff asks for:

  * a 0.17 m up-step and a 0.17 m drop (just above the 0.16 m rating),
  * missing-data gaps of several widths and positions,
  * a strict rule that the detected break must sit between two valid samples
    and that neither segment may contain an internal gap (the original fit can
    bridge an unknown band).

No production code is modified. Run:

    python -m terrain_nav.tools.overnight_ramp_profile_extra \
        --trace terrain_nav/runs/slope_speed_nav_unwrapped.jsonl \
        --steps 101 --output terrain_nav/runs/claude_overnight_<id>/p1_extra.json
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path

os.environ.setdefault("MUJOCO_GL", "glfw")

import numpy as np  # noqa: E402

from terrain_nav.core.perception.depth import body_to_world  # noqa: E402
from terrain_nav.core.pipeline import NavigationPipeline  # noqa: E402
from terrain_nav.sim.run_sim import PIPE_CFG  # noqa: E402
from terrain_nav.tools.probe_attitude_replay import capture_stock_trace  # noqa: E402
from terrain_nav.tools.probe_ramp_profile import (  # noqa: E402
    N,
    PHASES,
    RES,
    TARGET_TICKS,
    analytic_cases,
    candidate,
    first_blocked,
    observed_variants,
    piecewise_fit,
    sample_analytic,
    slope_geometry,
)

MIN_PHASE_VARIANTS = 7  # same threshold as the base tool (>= 7 of 9)


def strict_check(fit, valid: np.ndarray):
    """Apply the original gate plus the missing-data rule."""
    ok, fails = candidate(fit)
    fails = list(fails)
    if fit is not None:
        k = int(fit["break_index"])
        if not (valid[k - 1] and valid[k]):
            fails.append("break_inside_gap")
        for seg in (valid[:k], valid[k:]):
            idx = np.nonzero(seg)[0]
            if idx.size and not np.all(seg[idx[0]: idx[-1] + 1]):
                fails.append("segment_spans_gap")
    return (len(fails) == 0), fails


def extra_cases():
    t12, x12, z12, c12 = slope_geometry(12.0, False)
    base = analytic_cases()
    extra = [
        dict(name="overstep017", kind="step", th=0.0, toe=x12, z=0.0, crest=c12, h=0.17, expected="reject"),
        dict(name="drop017", kind="drop", th=0.0, toe=x12, z=0.0, crest=c12, h=0.17, expected="reject"),
        dict(name="stock12_gap1", kind="ramp", th=t12, toe=x12, z=z12, crest=c12, expected="reject", gap=(6, 7)),
        dict(name="stock12_gap2", kind="ramp", th=t12, toe=x12, z=z12, crest=c12, expected="reject", gap=(6, 8)),
        dict(name="stock12_gap3", kind="ramp", th=t12, toe=x12, z=z12, crest=c12, expected="reject", gap=(5, 8)),
        dict(name="stock12_gap5", kind="ramp", th=t12, toe=x12, z=z12, crest=c12, expected="reject", gap=(4, 9)),
        dict(name="stock12_gap_at_toe", kind="ramp", th=t12, toe=x12, z=z12, crest=c12, expected="reject", gap=(5, 7)),
    ]
    return base + extra


def sample_case(case, center_x, phase):
    x, h, valid = sample_analytic(case, center_x, phase)
    if case.get("gap"):
        a, b = case["gap"]
        valid = valid.copy()
        valid[a:b] = False
    return x, h, valid


def variant_rows(pose, pipe, free):
    """Strict evaluation of the tick-97 +/-1 cell variants (base tool >= 7/9)."""
    h, _, _, _, ok = pipe.elev._fill()
    block, _, _ = first_blocked(free, pipe.elev, pose)
    if block is None:
        return []
    r, c = block
    rows = []
    for dr in (-1, 0, 1):
        for dc in (-1, 0, 1):
            rr = r + dr + np.arange(-(N // 2), N // 2 + 1)
            cc = c + dc + np.zeros(N, int)
            heights = h[rr, cc]
            valid = ok[rr, cc]
            x = pipe.elev.origin[0] + (rr + 0.5) * RES
            fit = piecewise_fit(x, heights, valid)
            passed, fails = strict_check(fit, valid)
            rows.append({"dr": dr, "dc": dc, "candidate": bool(passed), "failures": fails})
    return rows


def gap_rule_unit_check() -> bool:
    """A gap inside a segment (break outside it) must be rejected."""
    fake = {
        "break_index": 9,
        "approach_deg": 0.0,
        "ramp_deg": 12.0,
        "toe_jump_m": 0.03,
        "resid_m": 0.001,
        "support_approach": 9,
        "support_ramp": 4,
    }
    valid = np.ones(N, bool)
    valid[2:4] = False
    _, fails = strict_check(fake, valid)
    return "segment_spans_gap" in fails


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--trace", type=Path, required=True)
    ap.add_argument("--steps", type=int, default=101)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    if args.output.exists():
        ap.error("--output must name a new file")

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
        block, reason, dist = first_blocked(free, pipe.elev, pose)
        if block is None:
            observed.append({"tick": index, "first_block": None, "reason": reason})
            continue
        r, c = block
        h, _, _, _, ok = pipe.elev._fill()
        x = pipe.elev.origin[0] + (r + np.arange(-(N // 2), N // 2 + 1) + 0.5) * RES
        heights = h[r + np.arange(-(N // 2), N // 2 + 1), c]
        valid = ok[r + np.arange(-(N // 2), N // 2 + 1), c]
        fit = piecewise_fit(x, heights, valid)
        passed, fails = strict_check(fit, valid)
        observed.append({
            "tick": index,
            "first_block": [int(r), int(c)],
            "free_ahead_m": dist,
            "fit": fit,
            "candidate": bool(passed),
            "failures": fails,
            "valid": valid.tolist(),
        })
        if index == 97:
            variants = variant_rows(pose, pipe, free)

    analytic = []
    center_x = 1.525
    if observed and observed[0].get("first_block"):
        analytic_center = 1.525
    else:
        analytic_center = center_x
    for case in extra_cases():
        for phase in PHASES:
            x, h, valid = sample_case(case, analytic_center, phase)
            fit = piecewise_fit(x, h, valid)
            passed, fails = strict_check(fit, valid)
            analytic.append({
                "case": case["name"], "expected": case["expected"], "phase_m": phase,
                "fit": fit, "candidate": bool(passed), "failures": fails,
            })

    by_case = {}
    for row in analytic:
        by_case.setdefault(row["case"], {"n": 0, "accepted": 0, "failure_reasons": {}})
        entry = by_case[row["case"]]
        entry["n"] += 1
        entry["accepted"] += int(row["candidate"])
        for f in row["failures"]:
            entry["failure_reasons"][f] = entry["failure_reasons"].get(f, 0) + 1

    mandatory = [
        "flush12_continuous", "stock30_lip_ramp", "flush30_continuous",
        "overstep020", "overstep017", "drop010", "drop017",
        "lip004_flat", "unknown_stock12",
    ]
    mandatory_ok = all(by_case.get(name, {}).get("accepted", 1) == 0 for name in mandatory)
    gaps = [name for name in by_case if "gap" in name]
    gaps_ok = all(by_case[name]["accepted"] == 0 for name in gaps)
    positive_ok = by_case.get("stock12_lip_ramp", {}).get("accepted", 0) == 5
    obs_with_block = [row for row in observed if row.get("first_block")]
    observed_ok = len(obs_with_block) >= 4 and all(row.get("candidate", False) for row in obs_with_block)
    variant_ok = len(variants) == 9 and sum(int(v["candidate"]) for v in variants) >= MIN_PHASE_VARIANTS
    gap_unit_ok = gap_rule_unit_check()
    verdict = (
        "candidate_passes_strict_gate"
        if (positive_ok and mandatory_ok and gaps_ok and observed_ok and variant_ok and gap_unit_ok)
        else "rejected_keep_original_mask"
    )

    payload = {
        "live": live,
        "summary": {
            "positive_stock12_all_phases": positive_ok,
            "mandatory_counterexamples_all_rejected": mandatory_ok,
            "missing_data_counterexamples_all_rejected": gaps_ok,
            "observed_ticks_all_accepted": observed_ok,
            "observed_ticks_with_block": len(obs_with_block),
            "phase_variants_accepted": int(sum(int(v["candidate"]) for v in variants)),
            "phase_variants_n": len(variants),
            "phase_variants_ok": variant_ok,
            "segment_gap_rule_unit": gap_unit_ok,
            "verdict": verdict,
            "by_case": by_case,
        },
        "analytic": analytic,
        "observed": observed,
        "observed_phase_variants_tick97": variants,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=1)
    print(json.dumps(payload["summary"], ensure_ascii=False))


if __name__ == "__main__":
    main()
