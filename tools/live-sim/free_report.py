"""Paired seed comparison. Each inference unit is a layout, never a video frame."""
import csv
import json
import math
from pathlib import Path
import random
from statistics import mean
import sys


def summarize(filename):
    policies = {}
    with Path(filename).open() as f:
        for row in csv.DictReader(f):
            d = policies.setdefault(row["policy"], {})
            key = int(row["seed"])
            if key in d:
                raise ValueError("duplicated seed")
            d[key] = row
            if int(row['collected']) > int(row['balls']) or float(row['min_gap']) < .025:
                raise ValueError("invalid run")
    base = policies["v2"]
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
    rng = random.Random(1086)
    for comparator in ["v2", "evasion"]:
        if comparator not in policies:
            continue
        comparison = result["v3_minus_"+comparator] = {}
        for m in ["at15", "collected", "completed", "stops"]:
            diffs = [int(policies["v3"][k][m])-int(policies[comparator][k][m]) for k in sorted(base)]
            reps = sorted(sum(rng.choices(diffs, k=len(diffs)))/len(diffs) for _ in range(10000))
            comparison[m] = dict(mean=mean(diffs), ci95=[reps[249], reps[9749]],
                                 positive=sum(x>0 for x in diffs), negative=sum(x<0 for x in diffs))
    return result


if __name__ == "__main__":
    print(json.dumps(summarize(sys.argv[1]), indent=2))
