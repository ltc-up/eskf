#!/usr/bin/env python3
"""Project a lightweight odometry CSV onto the Yas North boundary-derived centerline."""
import argparse
import csv
from pathlib import Path

import numpy as np


def line_xy(path):
    data = np.genfromtxt(path, delimiter=",", names=True)
    return np.column_stack((data["X"], data["Y"]))


def normalized_arc(points):
    lengths = np.linalg.norm(np.diff(points, axis=0), axis=1)
    s = np.r_[0.0, np.cumsum(lengths)]
    if s[-1] <= 0:
        raise ValueError("boundary has zero length")
    return s / s[-1], s[-1]


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("odometry_csv", type=Path)
    ap.add_argument("output_csv", type=Path)
    ap.add_argument("--boundary-dir", type=Path, default=Path(
        "/home/ltc/flyagle/auto-eagle/src/a2rl_launch/boundary/yas_north"))
    ap.add_argument("--stride", type=int, default=10, help="retain every Nth 100 Hz output (default 10 Hz)")
    ap.add_argument("--samples", type=int, default=2500)
    args = ap.parse_args()
    left = line_xy(args.boundary_dir / "left.csv")
    right = line_xy(args.boundary_dir / "right.csv")
    u_l, len_l = normalized_arc(left)
    u_r, len_r = normalized_arc(right)
    u = np.linspace(0.0, 1.0, args.samples, endpoint=False)
    L = np.column_stack((np.interp(u, u_l, left[:, 0]), np.interp(u, u_l, left[:, 1])))
    R = np.column_stack((np.interp(u, u_r, right[:, 0]), np.interp(u, u_r, right[:, 1])))
    center = 0.5 * (L + R)
    seg = np.roll(center, -1, axis=0) - center
    seg_len = np.linalg.norm(seg, axis=1)
    keep = seg_len > 1e-6
    center, seg, seg_len = center[keep], seg[keep], seg_len[keep]
    cum = np.r_[0.0, np.cumsum(seg_len[:-1])]
    track_length = float(seg_len.sum())
    denom = np.sum(seg * seg, axis=1)

    rows = []
    with args.odometry_csv.open() as f:
        for i, row in enumerate(csv.DictReader(f)):
            if i % max(1, args.stride):
                continue
            rows.append((int(row["header_ns"]), float(row["x"]), float(row["y"]),
                         float(row.get("vx", 0.0)), float(row.get("vy", 0.0))))
    xy = np.asarray([[r[1], r[2]] for r in rows])
    s_out = np.empty(len(rows)); d_out = np.empty(len(rows)); near = np.empty(len(rows))
    for start in range(0, len(rows), 256):
        pts = xy[start:start + 256]
        delta = pts[:, None, :] - center[None, :, :]
        t = np.clip(np.einsum("bsi,si->bs", delta, seg) / denom[None, :], 0.0, 1.0)
        proj = center[None, :, :] + t[:, :, None] * seg[None, :, :]
        err = pts[:, None, :] - proj
        dist2 = np.einsum("bsi,bsi->bs", err, err)
        idx = np.argmin(dist2, axis=1)
        j = np.arange(len(pts))
        signed = (seg[idx, 0] * err[j, idx, 1] - seg[idx, 1] * err[j, idx, 0]) / seg_len[idx]
        s_out[start:start + len(pts)] = cum[idx] + t[j, idx] * seg_len[idx]
        d_out[start:start + len(pts)] = signed
        near[start:start + len(pts)] = np.sqrt(dist2[j, idx])

    args.output_csv.parent.mkdir(parents=True, exist_ok=True)
    with args.output_csv.open("w", newline="") as f:
        w = csv.writer(f)
        w.writerow(("header_ns", "x", "y", "vx", "vy", "speed_mps", "s_m", "d_left_m", "centerline_distance_m"))
        for row, s, d, n in zip(rows, s_out, d_out, near):
            t, x, y, vx, vy = row
            w.writerow((t, x, y, vx, vy, np.hypot(vx, vy), s, d, n))
    print(f"boundary_length_left_m={len_l:.3f} boundary_length_right_m={len_r:.3f} "
          f"centerline_length_m={track_length:.3f} samples={len(rows)}")


if __name__ == "__main__":
    main()
