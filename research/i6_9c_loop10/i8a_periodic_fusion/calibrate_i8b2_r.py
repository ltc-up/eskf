#!/usr/bin/env python3
"""Fit an empirical, correlation-inflated V1 R from Converter-output innovations.

The first three I8-A4 windows calibrate per-axis R; the last three are held
out. The fit is an experimental effective-noise proxy, not a formal covariance
for a measurement correlated with the ESKF state.
"""
import argparse
import csv
import json
import math
from collections import defaultdict


WINDOWS = [
    (836.0, 870.0), (888.0, 910.0), (921.214946, 941.214946),
    (974.0, 1000.0), (1025.0, 1075.0), (1121.214946, 1141.214946),
]


def iat_positive_sequence(values):
    n = len(values)
    if n < 20:
        return 1.0
    mean = sum(values) / n
    centered = [v - mean for v in values]
    variance = sum(v * v for v in centered) / n
    if variance <= 1e-15:
        return 1.0
    max_lag = min(250, n // 5)
    acf = []
    for lag in range(1, max_lag + 1):
        cov = sum(centered[i] * centered[i - lag] for i in range(lag, n)) / (n - lag)
        acf.append(cov / variance)
    rho_sum = 0.0
    for i in range(0, len(acf) - 1, 2):
        pair = acf[i] + acf[i + 1]
        if pair <= 0.0:
            break
        rho_sum += pair
    return max(1.0, 1.0 + 2.0 * rho_sum)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("prediction_csv")
    parser.add_argument("output_json")
    parser.add_argument("--seed-ns", type=int, required=True)
    args = parser.parse_args()

    rows = []
    with open(args.prediction_csv, newline="") as f:
        for row in csv.DictReader(f):
            stamp = int(row["output_stamp_ns"])
            t = (stamp - args.seed_ns) * 1e-9
            widx = next((i for i, (a, b) in enumerate(WINDOWS) if a <= t < b), None)
            if widx is None:
                continue
            row["_window"] = widx
            row["_time"] = t
            rows.append(row)

    report = {"windows_s": WINDOWS, "training_windows": [0, 1, 2],
              "heldout_windows": [3, 4, 5], "axes": {}}
    for axis, flag in (("x", "use_x"), ("y", "use_y")):
        by_window = defaultdict(list)
        for row in rows:
            value = row[f"innovation_{axis}"]
            if row[flag] != "1" or value.lower() == "nan":
                continue
            by_window[row["_window"]].append({
                "time": row["_time"], "innovation": float(value),
                "hpht": float(row[f"HPHT_{axis}"]),
                "filter_p": float(row[f"P{axis}{axis}"]),
                "raw": float(row[f"raw_measurement_{axis}"]),
                "filtered": float(row[f"predicted_{axis}"]),
            })
        window_stats = []
        fit_terms = []
        for widx, samples in sorted(by_window.items()):
            if len(samples) < 20:
                continue
            innovations = [s["innovation"] for s in samples]
            mean = sum(innovations) / len(innovations)
            sample_var = sum((v - mean) ** 2 for v in innovations) / (len(innovations) - 1)
            mean_hpht = sum(s["hpht"] for s in samples) / len(samples)
            r_proxy = max(1e-5, sample_var - mean_hpht)
            # Trace samples are restricted to disjoint windows. Within each
            # window use the observed sequence; this prevents treating gaps as
            # adjacent samples. Header cadence is also reported.
            iat = iat_positive_sequence(innovations)
            r_eff = r_proxy * iat
            times = [s["time"] for s in samples]
            dt = sorted((times[i] - times[i - 1]) * 1000 for i in range(1, len(times))
                        if times[i] > times[i - 1])
            window_stats.append({
                "window_index": widx, "n": len(samples), "innovation_mean": mean,
                "innovation_variance": sample_var, "mean_HPH": mean_hpht,
                "R_proxy": r_proxy, "innovation_IAT": iat,
                "R_effective": r_eff,
                "header_dt_ms_median": dt[len(dt) // 2] if dt else None,
                "mean_converter_P": sum(s["filter_p"] for s in samples) / len(samples),
            })
            if widx < 3:
                fit_terms.extend([r_eff] * len(samples))
        if not fit_terms:
            raise RuntimeError(f"no calibration observations for axis {axis}")
        r_config = sum(fit_terms) / len(fit_terms)
        held = [s for wi in (3, 4, 5) for s in by_window.get(wi, [])]
        held_nis = [s["innovation"] ** 2 / (s["hpht"] + r_config) for s in held]
        held_mean_nis = sum(held_nis) / len(held_nis) if held_nis else math.nan
        held_accept_95 = (sum(n <= 3.841458820694124 for n in held_nis) / len(held_nis)
                          if held_nis else math.nan)
        report["axes"][axis] = {
            "R_config_variance": r_config,
            "converter_public_variance_reference": 0.01,
            "raw_ESKF_variance_reference_not_reused": 0.26,
            "calibration": [s for s in window_stats if s["window_index"] < 3],
            "heldout_windows": [s for s in window_stats if s["window_index"] >= 3],
            "heldout_n": len(held), "heldout_marginal_mean_NIS": held_mean_nis,
            "heldout_marginal_95pct_gate_fraction": held_accept_95,
        }

    report["interpretation"] = (
        "R_config = (Var(V1 innovation) - mean(H P H^T)) * positive-sequence IAT, "
        "fit on windows 1-3 and checked on windows 4-6. This is a conservative "
        "empirical independent-noise proxy. It does not model Cov(filtered Kistler, "
        "ESKF state); held-out marginal NIS is a consistency diagnostic, not proof "
        "of independence or absolute accuracy."
    )
    with open(args.output_json, "w") as f:
        json.dump(report, f, indent=2)
        f.write("\n")
    print(json.dumps({axis: {"R": detail["R_config_variance"],
                             "heldout_mean_NIS": detail["heldout_marginal_mean_NIS"],
                             "heldout_95_gate_fraction": detail["heldout_marginal_95pct_gate_fraction"]}
                      for axis, detail in report["axes"].items()}, indent=2))


if __name__ == "__main__":
    main()
