#!/usr/bin/env python3
"""Compare raw Kistler and the original Converter velocity filter by I8-A4 window."""
import argparse
import csv
from pathlib import Path

import numpy as np
from scipy.signal import coherence, csd, welch


WINDOWS = ((836., 870.), (888., 910.), (921.214946, 941.214946),
           (974., 1000.), (1025., 1075.), (1121.214946, 1141.214946))


class ConverterFilter:
    """Three-state filter copied from ekf_converter/velocity_sensor_filter.hpp."""
    def __init__(self):
        self.initialized = False
        self.last_t = 0.
        self.x = np.zeros(3)
        self.p = np.eye(3)

    def push(self, t, z):
        if not self.initialized or t - self.last_t > 1.:
            self.initialized, self.last_t = True, t
            self.x = np.array([z, 0., 0.])
            self.p = np.eye(3)
            return z
        dt = t - self.last_t
        a = np.array([[1., dt, .5*dt*dt], [0., 1., dt], [0., 0., 1.]])
        q = np.array([[dt**5/20, dt**4/8, dt**3/6],
                      [dt**4/8, dt**3/3, dt**2/2],
                      [dt**3/6, dt**2/2, dt]])
        self.x = a @ self.x
        self.p = a @ self.p @ a.T + q
        k = self.p[:, 0] / (self.p[0, 0] + .01**2)
        self.x += k * (z - self.x[0])
        self.p = (np.eye(3) - np.outer(k, [1., 0., 0.])) @ self.p
        self.last_t = t
        return float(self.x[0])


def lag_at_100hz(raw, filtered):
    lags = np.arange(-30, 31)
    corr = []
    for lag in lags:
        if lag >= 0:
            x, y = raw[:len(raw)-lag or None], filtered[lag:]
        else:
            x, y = raw[-lag:], filtered[:len(filtered)+lag]
        corr.append(np.corrcoef(x, y)[0, 1])
    return int(lags[int(np.nanargmax(corr))] * 10)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("trace", type=Path)
    parser.add_argument("seed", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    with args.seed.open(newline="") as f:
        seed_ns = int(next(csv.DictReader(f))["stamp_ns"])

    events = []
    with args.trace.open(newline="") as f:
        for r in csv.DictReader(f):
            if r["type"] == "3" and float(r["payload3"]) > .5:
                events.append((int(r["event_stamp_ns"]), int(r["event_id"]),
                               float(r["payload0"]), float(r["payload1"])))
    events.sort(key=lambda x: (x[0], x[1]))
    filters = (ConverterFilter(), ConverterFilter())
    window_rows = [[] for _ in WINDOWS]
    for stamp, _, vx, vy in events:
        rel = (stamp - seed_ns) * 1e-9
        filtered = (filters[0].push(stamp*1e-9, vx), filters[1].push(stamp*1e-9, vy))
        wi = next((i for i, (a, b) in enumerate(WINDOWS) if a <= rel < b), None)
        if wi is not None:
            window_rows[wi].append((rel, vx, vy, *filtered))

    output = []
    for (start, end), records in zip(WINDOWS, window_rows):
        z = np.asarray(records)
        t = z[:, 0]
        grid = np.arange(start, end, .01)
        for axis, raw_col, filter_col in (("vx", 1, 3), ("vy", 2, 4)):
            raw = np.interp(grid, t, z[:, raw_col])
            filtered = np.interp(grid, t, z[:, filter_col])
            raw -= raw.mean()
            filtered -= filtered.mean()
            step_raw = np.abs(np.diff(raw))
            step_filter = np.abs(np.diff(filtered))
            freq, raw_psd = welch(raw, fs=100., nperseg=min(1024, len(raw)))
            _, filter_psd = welch(filtered, fs=100., nperseg=min(1024, len(filtered)))
            ratios = {}
            for lo, hi in ((.2, 1.), (1., 5.), (5., 15.), (15., 40.)):
                band = (freq >= lo) & (freq < hi)
                ratios[f"power_ratio_{lo:g}_{hi:g}_hz"] = (
                    float(filter_psd[band].sum() / raw_psd[band].sum())
                    if raw_psd[band].sum() else float("nan"))
            fxy, cxy = csd(raw, filtered, fs=100., nperseg=min(512, len(raw)))
            fc, coh = coherence(raw, filtered, fs=100., nperseg=min(512, len(raw)))
            band = (fc >= .5) & (fc <= 5.) & (coh > .5)
            delay_ms = (float(-np.polyfit(fxy[band], np.unwrap(np.angle(cxy[band])), 1)[0]
                              / (2*np.pi) * 1000.) if band.sum() > 2 else float("nan"))
            row = {"window_start_s": start, "window_end_s": end, "axis": axis,
                   "samples": len(records), "raw_step_p95_mps": np.percentile(step_raw, 95),
                   "filtered_step_p95_mps": np.percentile(step_filter, 95),
                   "raw_step_p99_mps": np.percentile(step_raw, 99),
                   "filtered_step_p99_mps": np.percentile(step_filter, 99),
                   "raw_step_max_mps": np.max(step_raw),
                   "filtered_step_max_mps": np.max(step_filter),
                   "abs_raw_filter_error_p95_mps": np.percentile(np.abs(raw-filtered), 95),
                   "xcorr_lag_ms_100hz": lag_at_100hz(raw, filtered),
                   "phase_group_delay_0p5_5hz_ms": delay_ms,
                   "coherence_median_0p5_5hz": np.median(coh[band]) if band.any() else np.nan}
            row.update(ratios)
            output.append(row)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(output[0]))
        writer.writeheader()
        writer.writerows(output)


if __name__ == "__main__":
    main()
