#!/usr/bin/env python3
"""Compare one accepted 0.8 m wrong LiDAR branch with the clean sequence."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

def read(root, name):
    out = {}
    for row in csv.DictReader((root / f"{name}.csv").open()):
        if row["mode"] in "AEF":
            out[(int(row["tick"]), row["mode"])] = np.array(
                [float(row[k]) for k in ("x", "y", "z")])
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input-dir", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    good = read(args.input_dir, "deterministic_15d")
    bad = read(args.input_dir, "wrong_match_15d")
    results = {}
    for mode in "AEF":
        series = [(tick, float(np.linalg.norm(bad[tick, mode] - good[tick, mode])))
                  for tick in range(49, 131)]
        def recovery(threshold):
            return next((tick for tick, _ in series if tick >= 53 and
                         all(value < threshold for later, value in series
                             if later >= tick)), None)
        results[mode] = {
            "first_share_tick49_deviation_m": series[0][1],
            "last_share_tick53_deviation_m": series[4][1],
            "peak_tick_and_deviation_m": max(series, key=lambda x: x[1]),
            "stable_below_0p1m_tick": recovery(.1),
            "stable_below_0p05m_tick": recovery(.05),
            "final_tick130_deviation_m": series[-1][1],
        }
    with args.out.open("x") as output:
        output.write(json.dumps(results, indent=2) + "\n")
    print(json.dumps(results, indent=2))


if __name__ == "__main__":
    main()
