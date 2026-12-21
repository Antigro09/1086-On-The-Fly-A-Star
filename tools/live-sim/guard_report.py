"""Summarize paired terminal events. Descriptive counts overlap."""
from collections import Counter
import csv
import json
from pathlib import Path
from statistics import median
import sys


def report(paired, audit, policy):
    with Path(paired).open() as f:
        trials = list(csv.DictReader(f))
    a,b=("v4","v5") if any(r["policy"]=="v5" for r in trials) else ("v3","v4")
    by_version = {name: {int(r["seed"]): r for r in trials if r["policy"] == name}
                  for name in (a,b)}
    if by_version[a].keys() != by_version[b].keys() or not by_version[a]:
        raise ValueError("unpaired seeds")
    old, new = [{s for s, row in rows.items() if int(row["stops"])}
                for rows in by_version.values()]
    with Path(audit).open() as f:
        rows = list(csv.DictReader(f))
    seeds = {int(r["seed"]) for r in rows}
    if len(seeds) != len(rows) or seeds != {a: old, b: new}[policy]:
        raise ValueError("incomplete guard replay")
    if any(r["time"] != by_version[policy][int(r["seed"])]["seconds"] for r in rows):
        raise ValueError("replayed stop time mismatch")
    result = dict(audit=policy, trials=len(by_version[a]), both=len(old & new), events=len(rows))
    result[a+"_only"]=len(old-new)
    result[b+"_only"]=len(new-old)
    if not rows:
        return result
    def above(k, threshold):
        return sum(float(r[k]) > threshold for r in rows)
    result.update(
        guard=Counter(r["guard"] for r in rows),
        prior_action=Counter(r["prior_action"] for r in rows),
        median_error_320_m=median(float(r["error320"]) for r in rows),
        error_over_30cm=above("error320", .30),
        forecast_gap_over_46cm=above("predicted_gap320", .46),
        opponent_closing_faster=sum(float(r["opponent_closing"]) > float(r["own_closing"]) for r in rows),
        own_moving_away=sum(float(r["own_closing"]) < 0 for r in rows),
        stale_during_window=above("stale_ticks", 0),
        peak_dv_over_1_mps=above("peak_dv", 1),
        four_or_more_blocked=above("blocked_dirs", 3),
        evading_at_least_10_samples=above("evading_ticks", 9),
        after_15s=above("time", 15))
    return result


if __name__ == "__main__":
    print(json.dumps(report(*sys.argv[1:]), indent=2))
