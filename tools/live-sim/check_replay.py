"""Check V5 AdvantageScope logs against the paired benchmark (requires RobotPy wpiutil)."""
import argparse
import csv
import math
from pathlib import Path

from wpiutil.log import DataLogReader


def check(log_path, rows):
    reader = DataLogReader(str(log_path))
    if not reader.isValid():
        raise ValueError(f"invalid log {log_path}")
    entries = {}
    last = {}
    samples = {}
    events = {}
    poses = set()
    for record in reader:
        if record.isStart():
            entry = record.getStartData()
            entries[entry.entry] = (entry.name.removeprefix("NT:/Sim1086/"), entry.type)
        elif not record.isControl():
            key, kind = entries[record.getEntry()]
            if kind.startswith("struct:Pose2d") and len(record.getRaw()):
                poses.add(key)
            if kind != "double":
                continue
            value = record.getDouble()
            tick = samples.get(key, 0)
            # Error estimates appear only when enough observations exist to score them.
            if not math.isfinite(value) or (record.getTimestamp()-1) % 20000:
                raise ValueError(f"bad sample for {key} at {tick}")
            if key in ("Seed","Elapsed","BaselineTime","CheckedExits") and record.getTimestamp() != 1+20000*tick:
                raise ValueError(f"bad sample for {key} at {tick}")
            if key == "CheckedExits" and value not in range(-1, 9):
                raise ValueError("invalid exit count")
            if key in ("RecoveryInterruptions", "RerankedPlans", "Stopped", "BaselineStopped", "EdgePlans"):
                if value > last.get(key, 0):
                    events.setdefault(key, []).append(round(.02 * tick, 2))
            last[key] = value
            samples[key] = tick + 1
    seed = int(last["Seed"])
    if not {"Robot", "BaselineRobot", "Opponents", "ExitPath"} <= poses:
        raise ValueError(f"missing field data in {log_path}")
    fields = {"Collected": "collected", "Stopped": "stops", "Dodges": "dodges",
              "Recoveries": "recoveries", "BrakeCount": "brakes"}
    for version, prefix in [("v4", "Baseline"), ("v5", "")]:
        row = rows[seed, version]
        checks = {prefix + k: v for k, v in fields.items()}
        checks["BaselineTime" if prefix else "Elapsed"] = "seconds"
        if version == "v5":
            checks.update(RecoveryInterruptions="interrupted", ScreenedLegs="screened",
                          RerankedPlans="reranked", RejectedLegs="rejected", EdgePlans="wall_approaches")
        for field, col in checks.items():
            if samples[field] != samples["Seed"] or not math.isclose(last[field], float(row[col]), abs_tol=1e-6):
                raise ValueError(f"{seed} {field}: replay {last[field]} vs benchmark {row[col]}")
    print(seed, samples["Seed"], "ticks including initial state", events)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("csv", type=Path)
    parser.add_argument("logs", type=Path, nargs="+")
    args = parser.parse_args()
    with args.csv.open() as stream:
        runs = {(int(r["seed"]), r["policy"]): r for r in csv.DictReader(stream)}
    for log in args.logs:
        check(log, runs)
