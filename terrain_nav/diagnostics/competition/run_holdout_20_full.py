"""20 full-chain competition_wood runs (climb -> center -> turn -> ramp).

Two validated lateral entries (y=0, +0.02), five turn rates and two descent
speeds form 20 full runs. Every run re-executes the measured old climb and the
10-round platform centering; no stored checkpoint is used.

Run from the repository root:
    python -m terrain_nav.diagnostics.competition.run_holdout_20_full --shards 4 --shard 0
"""

from __future__ import annotations

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
BASE = ROOT / "terrain_nav" / "runs" / "competition_wood" / "holdout_20_full_repro"
PY = sys.executable
ENTRIES = [0.0, 0.02]
RATES = [.55, .60, .65, .70, .75]
SPEEDS = [.75, 1.0]


def run(args, log):
    print(" ".join(map(str, args)), flush=True)
    with log.open("a", encoding="utf-8") as stream:
        result = subprocess.run([str(a) for a in args], cwd=ROOT, text=True,
                                stdout=stream, stderr=subprocess.STDOUT)
    return result.returncode


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--shard", type=int, default=0)
    parser.add_argument("--shards", type=int, default=1)
    parser.add_argument("--summary", type=Path, default=BASE / "summary.jsonl")
    args = parser.parse_args()
    BASE.mkdir(parents=True, exist_ok=True)
    done = set()
    if args.summary.exists():
        for line in args.summary.read_text(encoding="utf-8").splitlines():
            if line.strip():
                done.add(json.loads(line)["run"])
    index = 0
    for y in ENTRIES:
        for rate in RATES:
            for speed in SPEEDS:
                index += 1
                if index in done or (index - 1) % args.shards != args.shard:
                    continue
                d = BASE / f"{index:02d}_y{y:+.2f}_r{rate:.2f}_v{speed:.2f}"
                d.mkdir(parents=True, exist_ok=True)
                log = d / "run.log"
                record = {"run": index, "start_y": y, "turn_rate": rate, "speed": speed}
                climb = d / "climb"
                code = run([PY, "-m", "terrain_nav.diagnostics.competition.audit_competition_platform",
                            climb, "--scene", "competition_wood", "--start-y", str(y),
                            "--old-climb", "--rise-limit", ".02"], log)
                record["climb_exit"] = code
                record["climb_ok"] = (climb / "platform_arrival.json").exists()
                if not record["climb_ok"]:
                    record["overall"] = False
                else:
                    center = d / "center.json"
                    code = run([PY, "-m", "terrain_nav.diagnostics.competition.audit_competition_platform_center",
                                climb / "platform_arrival.json", center, "--rounds", "10",
                                "--step-length", ".04", "--backshift", "--feet", "0", "1", "2", "3",
                                "--landing-probe", "--front-x", "2.76", "--rear-x", "2.59"], log)
                    record["center_exit"] = code
                    centered = center.with_name(center.stem + "_arrival.json")
                    record["center_ok"] = centered.exists()
                    if not record["center_ok"]:
                        record["overall"] = False
                    else:
                        turn = d / "turn.json"
                        turn_arrival = d / "turn_arrival.json"
                        code = run([PY, "-m", "terrain_nav.diagnostics.competition.audit_competition_platform_turn",
                                    centered, turn, "--turn-rate", str(rate), "--turn-stop-error", ".02",
                                    "--hold-feedback", "--save-final", turn_arrival], log)
                        record["turn_exit"] = code
                        record["turn_passed"] = False
                        if turn.exists():
                            record["turn_passed"] = bool(json.loads(turn.read_text(encoding="utf-8"))["passed"])
                        if not turn_arrival.exists():
                            record["overall"] = False
                        else:
                            descent = d / "descent.json"
                            code = run([PY, "-m", "terrain_nav.diagnostics.competition.audit_competition_wood_descent",
                                        turn_arrival, descent, "--speed", str(speed), "--hold-ticks", "100"], log)
                            record["descent_exit"] = code
                            record["descent_passed"] = False
                            if descent.exists():
                                payload = json.loads(descent.read_text(encoding="utf-8"))
                                record["descent_passed"] = bool(payload["passed"])
                                record["descent_final"] = payload["rows"][-1]["pose"]
                            record["overall"] = bool(record["turn_passed"] and record["descent_passed"])
                with args.summary.open("a", encoding="utf-8") as stream:
                    stream.write(json.dumps(record, ensure_ascii=False) + "\n")
                print(json.dumps(record, ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
