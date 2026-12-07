#!/usr/bin/env python3
"""Engineering-reference comparison for one complete H1 Loop8 run.

Production EKF positions are a system reference, not absolute ground truth.
Speed bins use the shared production trajectory's finite-difference speed.
"""
import argparse
import csv
import json
import math
from pathlib import Path


def rows(path):
    with Path(path).open(newline="") as f:
        return list(csv.DictReader(f))


def percentile(values, p):
    values = sorted(values)
    if not values:
        return None
    pos = (len(values) - 1) * p / 100
    lo, hi = math.floor(pos), math.ceil(pos)
    return values[lo] * (hi - pos) + values[hi] * (pos - lo)


def summary(values):
    av = [abs(v) for v in values]
    return {"count": len(values), "mean": sum(values) / len(values) if values else None,
            "rms": math.sqrt(sum(v*v for v in values) / len(values)) if values else None,
            "p50_abs": percentile(av, 50), "p95_abs": percentile(av, 95),
            "p99_abs": percentile(av, 99), "max_abs": max(av) if av else None}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--h1", required=True, type=Path, help="analyze_ros_output.py directory")
    ap.add_argument("--production", required=True, type=Path, help="header_ns,x,y,z CSV")
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--max-gap-ms", type=float, default=20.0)
    args = ap.parse_args()
    h1 = rows(args.h1 / "odom.csv")
    prod = rows(args.production)
    prod = sorted((int(r["header_ns"]), float(r["x"]), float(r["y"]), float(r["z"])) for r in prod)
    # Production path tangent and speed use centered differences, then linearly
    # interpolate all quantities at each H1 Header for one common grouping mask.
    times = [r[0] * 1e-9 for r in prod]
    positions = [(p[1], p[2], p[3]) for p in prod]
    tangent, speed = [], []
    for i, (t, x, y, _) in enumerate(prod):
        a, b = max(0, i-1), min(len(prod)-1, i+1)
        dt = times[b] - times[a]
        dx, dy = prod[b][1] - prod[a][1], prod[b][2] - prod[a][2]
        vx, vy = dx / dt, dy / dt
        norm = math.hypot(vx, vy)
        tangent.append((vx / norm, vy / norm) if norm > 1e-6 else (1.0, 0.0))
        speed.append(norm)
    curvature = [0.0] * len(prod)
    for i in range(1, len(prod)-1):
        ds = math.hypot(prod[i+1][1]-prod[i-1][1], prod[i+1][2]-prod[i-1][2])
        cross = tangent[i-1][0]*tangent[i+1][1] - tangent[i-1][1]*tangent[i+1][0]
        dot = tangent[i-1][0]*tangent[i+1][0] + tangent[i-1][1]*tangent[i+1][1]
        curvature[i] = math.atan2(cross, dot) / ds if ds > 1e-4 else 0.0

    def interp(t, vals):
        import bisect
        j = bisect.bisect_left(times, t)
        if j == 0:
            return vals[0], 0
        if j >= len(times):
            return vals[-1], 0
        a, b = j-1, j
        u = (t-times[a])/(times[b]-times[a])
        va, vb = vals[a], vals[b]
        if isinstance(va, tuple):
            v = tuple(x*(1-u)+y*u for x, y in zip(va, vb))
        else:
            v = va*(1-u)+vb*u
        return v, (times[b]-times[a])*1000

    paired = []
    for r in h1:
        ns = int(r["header_ns"])
        t = ns * 1e-9
        ref, gap = interp(t, positions)
        # Nearest timestamp is reported independently of interpolation gap.
        import bisect
        j = bisect.bisect_left(times, t)
        nearest = min((times[k] for k in (j-1, j) if 0 <= k < len(times)), key=lambda q: abs(q-t))
        dt_ms = abs(nearest-t)*1000
        if dt_ms > args.max_gap_ms:
            continue
        tan, _ = interp(t, tangent)
        ref_speed, _ = interp(t, speed)
        ref_curvature, _ = interp(t, curvature)
        dx, dy, dz = float(r["x"])-ref[0], float(r["y"])-ref[1], float(r["z"])-ref[2]
        along = dx*tan[0]+dy*tan[1] if ref_speed >= 0.1 else None
        cross = -dx*tan[1]+dy*tan[0] if ref_speed >= 0.1 else None
        paired.append({"header_ns": ns, "ref_nearest_gap_ms": dt_ms,
                       "h1_x": float(r["x"]), "h1_y": float(r["y"]), "h1_z": float(r["z"]),
                       "production_x": ref[0], "production_y": ref[1], "production_z": ref[2],
                       "delta_x": dx, "delta_y": dy, "delta_z": dz,
                       "relative_longitudinal_m": along, "relative_lateral_m": cross,
                       "production_path_speed_mps": ref_speed,
                       "production_path_curvature_1pm": ref_curvature,
                       "h1_speed_mps": math.hypot(float(r["vx"]), float(r["vy"]))})
    args.out.mkdir(parents=True, exist_ok=True)
    with (args.out / "h1_production_paired.csv").open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(paired[0]) if paired else [])
        w.writeheader(); w.writerows(paired)
    bins = [("0", 0, 0.1), ("0_10", .1, 10), ("10_20", 10, 20),
            ("20_25", 20, 25), ("25_30", 25, 30), ("gt30", 30, float("inf"))]
    by_bin = {}
    for name, lo, hi in bins:
        subset = [r for r in paired if lo <= r["production_path_speed_mps"] < hi]
        moving = [r for r in subset if r["relative_lateral_m"] is not None]
        by_bin[name] = {"count": len(subset),
                        "relative_lateral_m": summary([r["relative_lateral_m"] for r in moving]),
                        "relative_longitudinal_m": summary([r["relative_longitudinal_m"] for r in moving]),
                        "relative_xy_m": summary([math.hypot(r["delta_x"], r["delta_y"]) for r in subset])}
    fast_bends = [r for r in paired if r["production_path_speed_mps"] >= 25 and
                  abs(r["production_path_curvature_1pm"]) >= 0.005 and r["relative_lateral_m"] is not None]
    moving = [r for r in paired if r["relative_lateral_m"] is not None]
    gaps = [r["ref_nearest_gap_ms"] for r in paired]
    result = {"warning": "Production EKF is an engineering comparator, not independent truth.",
              "directional_projection_note": "Along/lateral components are omitted below 0.1 m/s production-path speed; curvature is finite-difference geometry from the production trajectory.",
              "pairing": {"h1_rows": len(h1), "production_rows": len(prod), "paired": len(paired),
                          "coverage": len(paired)/len(h1) if h1 else 0,
                          "nearest_header_gap_ms_p95": percentile(gaps, 95),
                          "nearest_header_gap_ms_max": max(gaps) if gaps else None,
                          "max_allowed_nearest_header_gap_ms": args.max_gap_ms},
              "all": {"moving_count": len(moving),
                      "relative_lateral_m": summary([r["relative_lateral_m"] for r in moving]),
                      "relative_longitudinal_m": summary([r["relative_longitudinal_m"] for r in moving]),
                      "relative_xy_m": summary([math.hypot(r["delta_x"], r["delta_y"]) for r in paired])},
              "common_speed_bins_from_production_path": by_bin,
              "high_speed_bend_proxy": {"definition": "production-path speed >=25 m/s and |finite-difference curvature| >=0.005 1/m (radius <=200 m)",
                                         "count": len(fast_bends),
                                         "relative_lateral_m": summary([r["relative_lateral_m"] for r in fast_bends]),
                                         "relative_xy_m": summary([math.hypot(r["delta_x"], r["delta_y"]) for r in fast_bends])}}
    (args.out / "h1_production_comparison.json").write_text(json.dumps(result, indent=2)+"\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
