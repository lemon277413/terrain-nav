"""D2.3: associate raw-depth plateaus across independent approach poses.

Reads the `probe_staircase --raw-depth --raw-approach-views` JSONL (fixed poses
near the stairs failure) and groups plateaus that describe the same structure:
x-interval overlap > 50% and |z| within 2 cm. Reports, per candidate, the world
x range, height, and the distinct (x, yaw) poses that support it. Repeated
frames from the same pose never count as independent support.

Read-only: no simulation, no production code.

Run:
    python -m terrain_nav.tools.day_stair_assoc --input <log> --output <json>
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path


def load_rows(path: Path):
    rows = []
    with path.open(encoding="utf-8-sig") as stream:
        for line in stream:
            line = line.strip()
            if not line.startswith("{"):
                continue
            try:
                rows.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return rows


def overlap_frac(a, b) -> float:
    lo = max(a["x0"], b["x0"])
    hi = min(a["x1"], b["x1"])
    if hi <= lo:
        return 0.0
    inter = hi - lo
    return inter / min(a["x1"] - a["x0"], b["x1"] - b["x0"])


def associate(rows):
    # One candidate per (pose, plateau) then merge across poses.
    items = []
    for row in rows:
        pose_key = (round(row["start_x"], 3), round(row.get("start_y", 0.0), 3),
                    round(row["yaw_deg"], 1))
        for pl in row.get("blind_plateaus", []):
            items.append({"pose": pose_key, "x0": pl["x0"], "x1": pl["x1"], "z": pl["z"]})

    groups = []
    for item in items:
        placed = False
        for g in groups:
            if any(overlap_frac(item, m) > 0.5 and abs(item["z"] - m["z"]) <= 0.02 for m in g["members"]):
                g["members"].append(item)
                placed = True
                break
        if not placed:
            groups.append({"members": [item]})

    out = []
    for g in groups:
        poses = sorted({m["pose"] for m in g["members"]})
        xs = [m["x0"] for m in g["members"]] + [m["x1"] for m in g["members"]]
        zs = [m["z"] for m in g["members"]]
        out.append({
            "x0": round(min(xs), 3), "x1": round(max(xs), 3),
            "z": round(sum(zs) / len(zs), 3),
            "supporting_poses": len(poses),
            "poses": [list(p) for p in poses],
            "independent_of_failure_heading": any(p[2] != 47 for p in poses),
            "observed_at_failure_heading_47": any(p[2] == 47 for p in poses),
            "members": len(g["members"]),
        })
    out.sort(key=lambda c: (c["z"], c["x0"]))
    return out


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--input", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    if args.output.exists():
        ap.error("--output must name a new file")

    rows = load_rows(args.input)
    candidates = associate(rows)
    payload = {
        "input": str(args.input),
        "records": len(rows),
        "distinct_poses": sorted({(round(r["start_x"], 3), round(r.get("start_y", 0.0), 3),
                                   round(r["yaw_deg"], 1)) for r in rows}),
        "candidates": candidates,
        "any_candidate_with_two_independent_poses": any(c["supporting_poses"] >= 2 for c in candidates),
        "any_candidate_seen_at_failure_heading": any(c["observed_at_failure_heading_47"] for c in candidates),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=1)
    print(json.dumps({k: payload[k] for k in
                      ("records", "any_candidate_with_two_independent_poses",
                       "any_candidate_seen_at_failure_heading")}, ensure_ascii=False))
    for c in candidates:
        print(c["x0"], c["x1"], c["z"], "poses", c["supporting_poses"], c["poses"])


if __name__ == "__main__":
    main()
