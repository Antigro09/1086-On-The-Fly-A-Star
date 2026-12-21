"""Build a local, dependency-free decision viewer from --record trace files."""
import csv
import json
from math import isclose
from pathlib import Path
import sys

def read(path):
    steps = {}
    with Path(path).open() as stream:
        for row in csv.DictReader(stream):
            r = {key: float(value) for key, value in row.items() if key != "hidden"}
            step = steps.setdefault(int(r["plan"]), dict(t=r["time"], old=int(r["baseline_here"]), branches={}))
            b = step["branches"].setdefault(int(r["rank"]), dict(
                id=int(r["target"]), nxt=int(r["next"]), expected=r["expected"], delay=r["delay"],
                seconds=r["delay"]+r["drive"], extra=r["extra"], second=r["second_drive"]+r["second_wait"],
                score=r["score"], exits=r.get("exits"), penalty=r.get("exit_penalty_s",0), balls={}))
            b["balls"][int(r["ball"])] = dict(
                p=r["probability"], x=[r[k] for k in ("near","lateral","forward","speed","turn","end",
                    "closing","slip","dwell","neighbors","age","scatter") if k in r],
                motion=[r[k] for k in ("rolling","drag","allowance","shift","horizon","raw") if k in r],
                h=list(map(float,row["hidden"].split("|"))))
    for step in steps.values():
        step["branches"] = [step["branches"][i] for i in sorted(step["branches"])]
        for b in step["branches"]:
            total = sum(item["p"] for item in b["balls"].values())
            time = b["seconds"]+.18+b["penalty"]+(.55*(b["second"]+.18) if b["nxt"]>0 else 0)
            if not isclose(total,b["expected"],abs_tol=1e-7) or not isclose(
                    (total+.55*b["extra"])/time,b["score"],abs_tol=1e-7):
                raise ValueError("trace totals did not match")
    return int(r["seed"]), list(steps.values())

if __name__ == "__main__":
    template = Path(__file__).with_name("trace.html").read_text()
    data = dict(read(p) for p in sys.argv[2:])
    Path(sys.argv[1]).write_text(template.replace("/*TRACE*/null",json.dumps(data,allow_nan=False)))
