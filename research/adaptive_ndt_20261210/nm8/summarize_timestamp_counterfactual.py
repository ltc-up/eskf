#!/usr/bin/env python3
"""Summarize the single-label NM7 legacy-runner timestamp counterfactual."""

from __future__ import annotations

import argparse
import csv
import json
import math
from pathlib import Path


def read(path: Path) -> dict[tuple[int, float], dict[str, str]]:
    with path.open(newline="") as stream:
        return {(int(row["branch"]), float(row["horizon_s"])): row
                for row in csv.DictReader(stream)}


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--legacy", type=Path, required=True)
    parser.add_argument("--header", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    legacy, header = read(args.legacy), read(args.header)
    result = {
        "scope": "legacy NM7 runner only; not a native full-history Gate 1 test",
        "changed_variable": "initial state stamp_ns only",
        "fixed_inputs": ["nominal checkpoint values", "truncated P", "held IMU",
                         "events and ordering", "binary/library", "parameters"],
        "branches": {},
    }
    for branch in sorted({key[0] for key in legacy}):
        horizons = sorted(h for b, h in legacy if b == branch)
        rows = []
        for horizon in horizons:
            a, b = legacy[(branch, horizon)], header[(branch, horizon)]
            dp = math.sqrt(sum((float(a[k]) - float(b[k])) ** 2
                               for k in ("px", "py", "pz")))
            qa = [float(a[k]) for k in ("qx", "qy", "qz", "qw")]
            qb = [float(b[k]) for k in ("qx", "qy", "qz", "qw")]
            dot = min(1.0, abs(sum(x * y for x, y in zip(qa, qb))))
            angle = 2.0 * math.acos(dot)
            rows.append({"horizon_s": horizon, "position_difference_m": dp,
                         "attitude_difference_rad": angle,
                         "legacy_stamp_ns": int(a["stamp_ns"]),
                         "header_stamp_ns": int(b["stamp_ns"])})
        result["branches"][str(branch)] = rows
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({k: v for k, v in result.items() if k != "branches"}, indent=2))
    for branch, rows in result["branches"].items():
        print(f"branch={branch} 10s_position_delta_m={rows[-1]['position_difference_m']:.6f}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
