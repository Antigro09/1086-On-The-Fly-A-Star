"""Validate paired stress-test logs and report per-layout differences. Python 3, no dependencies."""
import csv
import json
import math
import random
import statistics
import sys

POLICIES = ("clean", "previous", "reactive", "updated")


def summary(path):
    by = {key: {} for key in POLICIES}
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            seed = int(r.pop("seed"))
            group = by[r.pop("policy")]
            samples = [float(x) for x in r.pop("solve_ms").split("|")]
            d = {k: float(v) for k, v in r.items()}
            if (seed in group or len(samples) != d["plans"] or
                    not all(math.isfinite(x) for x in [*samples, *d.values()]) or
                    not 0 <= d["at5"] <= d["at10"] <= d["at15"] <= d["collected"] <= d["balls"] or
                    d["completed"]+d["stops"] > 1 or
                    (d["completed"] and d["balls"] != d["collected"]) or
                    (not d["completed"] and not d["stops"] and d["seconds"] != 60)):
                raise ValueError(f"invalid run on seed {seed}")
            group[seed] = dict(d, solve=samples)
    seeds = sorted(by["clean"])
    if not seeds or any(sorted(g) != seeds for g in by.values()):
        raise ValueError("unpaired runs")
    if any(len({g[s]["balls"] for g in by.values()}) != 1 for s in seeds):
        raise ValueError("initial ball counts disagree")
    results = {}
    for p, group in by.items():
        runs = list(group.values())
        latencies = sorted(t for d in runs for t in d["solve"])
        counts = {k: int(sum(d[k] for d in runs)) for k in
                  ("completed","stops","traffic_stops","recoveries","plans","solve_over_20","missed","attempts")}
        values = {k: statistics.mean(d[k] for d in runs) for k in
                  ("balls","at5","at10","at15","collected","brakes","deflections")}
        results[p] = dict(**counts, **values, timeout=len(seeds)-counts["completed"]-counts["stops"],
                          solve_p95=latencies[math.ceil(.95*len(latencies))-1], solve_max=max(latencies),
                          capped_seconds=statistics.mean(d["seconds"] if d["completed"] else 60 for d in runs))
    paired = {}
    for ref in ("previous", "reactive"):
        for k in ("at15", "completed"):
            rng = random.Random(1086)
            delta = [by["updated"][s][k]-by[ref][s][k] for s in seeds]
            # Paired resampling, one independent layout per draw. Never resample ticks.
            reps = sorted(sum(rng.choices(delta, k=len(seeds)))/len(seeds) for _ in range(10000))
            paired[f"updated_minus_{ref}_{k}"] = dict(mean=statistics.mean(delta),
                ci95=[reps[249],reps[9749]], higher=sum(x>0 for x in delta),
                tied=delta.count(0), lower=sum(x<0 for x in delta))
    return dict(layouts=len(seeds), first=seeds[0], last=seeds[-1], results=results, paired=paired)


if __name__ == "__main__":
    print(json.dumps(summary(sys.argv[1]), indent=2))
