"""Paired seed comparison. Each inference unit is a layout, never a video frame."""
import csv
import json
import math
from pathlib import Path
import random
from statistics import mean
import sys


def summarize(filename, *additional):
    policies = {}
    for source in (filename, *additional):
        with Path(source).open() as f:
            rows = list(csv.DictReader(f))
        for row in rows:
            d = policies.setdefault(row["policy"], {})
            key = int(row["seed"])
            if key in d:
                raise ValueError("duplicated seed")
            d[key] = row
            if int(row['collected']) > int(row['balls']) or float(row['min_gap']) < .025:
                raise ValueError("invalid run")
    current, previous = ("v4", "v3") if "v4" in policies else ("v3", "v2")
    if "v5" in policies:
        current,previous="v5","v4"
    base = policies[previous]
    result = dict(first=min(base), last=max(base), n=len(base), policies={})
    for name, rows in policies.items():
        if rows.keys() != base.keys() or any(r['balls'] != base[k]['balls'] for k, r in rows.items()):
            raise ValueError("unmatched layouts")
        latency = sorted(float(v) for r in rows.values() for v in r["solve_ms"].split('|'))
        def total(col):
            return sum(int(r[col]) for r in rows.values())
        if total("plans") != len(latency):
            raise ValueError("missing solves")
        result["policies"][name] = dict(
            collected=total('collected')/len(rows), at15=total('at15')/len(rows),
            clears=total('completed'), stops=total('stops'), traffic=total('traffic_stops'),
            timeouts=len(rows)-total("completed")-total("stops"), plans=len(latency),
            p95_ms=latency[math.ceil(.95*len(latency))-1], p99_ms=latency[math.ceil(.99*len(latency))-1],
            max_ms=latency[-1], over20=total("solve_over_20"))
        if "ticks" in rows[min(base)]:
            result["policies"][name].update(
                ticks=total('ticks'), ticks_over_20=total('ticks_over_20'),
                max_tick_ms=max(float(r["tick_max_ms"]) for r in rows.values()),
                dodges=total("dodges"), brakes=total("brakes"))
        if "brake_safe_dodges" in rows[min(base)]:
            if any(int(r["brake_safe_dodges"])>int(r["dodges"]) for r in rows.values()):
                raise ValueError("invalid dodge audit")
            exposure=sum(float(r["seconds"]) for r in rows.values())
            result["policies"][name].update(
                stops_by_15=sum(int(r["stops"]) for r in rows.values() if float(r["seconds"]) <= 15),
                stops_per_min=60*total("stops")/exposure,
                exposure_s=round(exposure,2), avg_evade_s=total("evade_ticks")*.02/len(rows),
                dodges_per_min=60*total("dodges")/exposure,
                brake_safe_per_min=60*total("brake_safe_dodges")/exposure,
                brake_safe_dodges=total("brake_safe_dodges"),
                wall_plans=total("wall_approaches"), recovery_interrupts=total("interrupted"),
                recoveries=total("recoveries"), screened=total("screened"), rejected=total("rejected"),
                reranked=total("reranked"))
    rng = random.Random(1086)
    comparators = [previous, "avoidance", "tracking"] if current == "v4" else [previous,"evasion"]
    metrics = ["at15", "collected", "completed", "stops"]
    if current == "v5":
        comparators = [previous, "exits", "selective", "walls"]
        metrics += ["dodges", "brake_safe_dodges", "evade_ticks"]
    for comparator in comparators:
        if comparator not in policies:
            continue
        comparison = result[current+"_minus_"+comparator] = {}
        for m in metrics:
            diffs = [int(policies[current][k][m])-int(policies[comparator][k][m]) for k in sorted(base)]
            reps = sorted(sum(rng.choices(diffs, k=len(diffs)))/len(diffs) for _ in range(10000))
            comparison[m] = dict(mean=mean(diffs), ci95=[reps[249], reps[9749]],
                                 positive=sum(x>0 for x in diffs), negative=sum(x<0 for x in diffs))
    return result


if __name__ == "__main__":
    print(json.dumps(summarize(*sys.argv[1:]), indent=2))
