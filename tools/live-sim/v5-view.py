"""Render a timestamped V5 JSONL trace as a self-contained, offline field replay."""

import argparse
import json
import math
from pathlib import Path


def numbers(values, n):
    if (not isinstance(values, list) or len(values) != n
            or not all(type(v) in (int, float) and math.isfinite(v) for v in values)):
        raise ValueError(f"expected {n} finite numbers")


def read(source):
    frames = []
    with source.open(encoding="utf-8") as stream:
        for line_num, line in enumerate(stream, start=1):
            if not line.strip():
                continue
            try:
                f = json.loads(line)
                numbers([f[key] for key in (
                    "t", "x", "y", "yaw", "vx", "vy", "omega", "target", "next",
                    "count", "exits", "score")], 12)
                if frames and f["t"] <= frames[-1]["t"]:
                    raise ValueError("time must increase")
                if not isinstance(f["status"], str):
                    raise ValueError("expected status text")
                for key, size in (("balls", 3), ("robots", 5), ("blocks", 3), ("path", 2)):
                    if not isinstance(f[key], list):
                        raise ValueError(f"expected {key} array")
                    for item in f[key]:
                        numbers(item, size)
                        if key == "blocks" and not 0 <= item[2] <= 20:
                            raise ValueError("invalid block radius")
                if not isinstance(f["forecasts"], list):
                    raise ValueError("expected forecasts array")
                for track in f["forecasts"]:
                    if not isinstance(track, list):
                        raise ValueError("expected opponent track")
                    for point in track:
                        numbers(point, 2)
                # A* may retain the same polyline for hundreds of frames.
                if frames and f["path"] == previous:
                    f["path"] = None
                else:
                    previous = f["path"]
                frames.append(f)
            except (KeyError, TypeError, ValueError, OverflowError) as exc:
                raise ValueError(f"{source}, line {line_num}: {exc}") from exc
    if not frames:
        raise ValueError("no frames to replay")
    return frames


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    template = Path(__file__).with_name("v5-view.html")
    if args.output.resolve() in (args.input.resolve(), template.resolve()):
        parser.error("choose a new output path")
    try:
        frames = read(args.input)
    except ValueError as exc:
        parser.error(str(exc))
    data = json.dumps(frames, allow_nan=False, separators=(",", ":")).replace("<", r"\u003c")
    page = template.read_text(encoding="utf-8").replace("/*FRAMES*/null", data)
    args.output.write_text(page, encoding="utf-8")
    print(f"{len(frames)} frames, {frames[-1]['count']} virtual pickups · {args.output}")


if __name__ == "__main__":
    main()
