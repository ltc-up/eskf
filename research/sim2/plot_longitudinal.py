#!/usr/bin/env python3
"""Plot binned SIM-2 signed longitudinal error diagnostics from the scored CSV."""
import argparse
import csv
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    data = defaultdict(lambda: defaultdict(list))
    fields = {
        "GT speed (m/s)": "gt_speed_mps",
        "GT longitudinal acceleration (m/s²)": "gt_longitudinal_accel_mps2",
        "Track distance (m)": "track_s_m",
        "Header time (s)": "header_s",
    }
    with args.input.open(newline="") as stream:
        for row in csv.DictReader(stream):
            g = row["group"]
            for title, key in fields.items():
                data[g][title].append((float(row[key]), float(row["signed_longitudinal_m"])))
    colors = {"A": "#d55e00", "B": "#0072b2", "C": "#009e73", "D": "#cc79a7"}
    bins = {
        "GT speed (m/s)": 2.0,
        "GT longitudinal acceleration (m/s²)": 0.5,
        "Track distance (m)": 50.0,
        "Header time (s)": 5.0,
    }
    fig, axes = plt.subplots(2, 2, figsize=(13, 8), constrained_layout=True)
    for ax, title in zip(axes.flat, fields):
        width = bins[title]
        for group in sorted(data):
            xy = np.asarray(data[group][title])
            if not xy.size:
                continue
            x, y = xy[:, 0], xy[:, 1]
            edges = np.arange(np.floor(np.min(x) / width) * width,
                              np.ceil(np.max(x) / width) * width + width, width)
            centers, median, low, high = [], [], [], []
            for left, right in zip(edges[:-1], edges[1:]):
                values = y[(x >= left) & (x < right)]
                if values.size < 20:
                    continue
                centers.append((left + right) / 2)
                median.append(np.median(values))
                low.append(np.percentile(values, 10))
                high.append(np.percentile(values, 90))
            if centers:
                ax.plot(centers, median, label=group, color=colors[group])
                ax.fill_between(centers, low, high, color=colors[group], alpha=0.12)
        ax.axhline(0, color="black", linewidth=0.8)
        ax.set_title(title)
        ax.set_ylabel("Signed longitudinal error (m)")
        ax.grid(alpha=0.25)
    axes[0, 0].legend(title="Run", ncol=4, fontsize=8)
    fig.suptitle("SIM-2 longitudinal error by ground-truth operating condition\n"
                 "Binned median and 10–90% range; positive = estimated vehicle ahead")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=160)


if __name__ == "__main__":
    main()
