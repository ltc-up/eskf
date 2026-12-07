#!/usr/bin/env python3
"""Summarize archived prior P/H/S and innovation diagnostics for I10-P5-S1-Fix."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np


def matrix(values, key, rows, cols):
    text = values.get(key, "")
    if not text:
        return None
    data = np.fromstring(text, sep=" ")
    if data.size != rows * cols:
        return None
    return data.reshape(rows, cols)


def percentile(x, p):
    return float(np.percentile(np.asarray(x, dtype=float), p)) if x else float("nan")


def interp_series(rows, times, stamp, xkey, ykey):
    if not rows:
        return None
    i = int(np.searchsorted(times, stamp))
    if i == 0 or i == len(rows):
        return None
    a, b = rows[i - 1], rows[i]
    ta, tb = int(a["header_ns"]), int(b["header_ns"])
    if tb <= ta or tb - ta > 100_000_000:
        return None
    f = (stamp - ta) / (tb - ta)
    return np.array([float(a[xkey]) + f * (float(b[xkey]) - float(a[xkey])),
                     float(a[ykey]) + f * (float(b[ykey]) - float(a[ykey]))])


def load_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--analysis-dir", required=True, type=Path)
    p.add_argument("--out", required=True, type=Path)
    args = p.parse_args()
    lidar = load_csv(args.analysis_dir / "prior_matrices_replay/lidar_observation.csv")
    odom = load_csv(args.analysis_dir / "prior_matrices_replay/odom.csv")
    prod = load_csv(args.analysis_dir / "h1_production_interpolated/h1_production_paired.csv")
    prod = [r for r in prod if r.get("production_x") and r.get("production_y")]
    prod.sort(key=lambda r: int(r["header_ns"]))
    odom.sort(key=lambda r: int(r["header_ns"]))
    odom_t = np.fromiter((int(r["header_ns"]) for r in odom), dtype=np.int64)
    prod_t = np.fromiter((int(r["header_ns"]) for r in prod), dtype=np.int64)

    records = []
    for row in lidar:
        try:
            v = json.loads(row["values_json"])
            P = matrix(v, "prior_state_covariance", 15, 15)
            S = matrix(v, "innovation_covariance", 6, 6)
            K = matrix(v, "kalman_gain", 15, 6)
            innov = np.fromstring(v.get("raw_innovation", ""), sep=" ")
            corr = np.fromstring(v.get("header_joseph_dp_map", ""), sep=" ")
            if P is None:
                continue
            t = int(v.get("header_ns", row["header_ns"]))
            # The odometry trajectory is used only to assign operating condition;
            # the state itself comes from the candidate replay.
            oi = int(np.searchsorted(odom_t, t))
            if oi == len(odom):
                oi -= 1
            if oi > 0 and abs(int(odom[oi - 1]["header_ns"]) - t) < abs(int(odom[oi]["header_ns"]) - t):
                oi -= 1
            speed = float(np.linalg.norm([float(odom[oi]["vx"]), float(odom[oi]["vy"])]))
            tangent = None
            before = interp_series(prod, prod_t, t - 50_000_000, "production_x", "production_y")
            after = interp_series(prod, prod_t, t + 50_000_000, "production_x", "production_y")
            if before is not None and after is not None:
                d = after - before
                norm = float(np.linalg.norm(d))
                tangent = d / norm if norm > 1e-5 else None
            else:
                tangent = None
            curve = float("nan")
            if tangent is not None:
                # Curvature column is a precomputed production-path quantity.
                pi = int(np.searchsorted(prod_t, t))
                pi = min(max(pi, 0), len(prod) - 1)
                curve = float(prod[pi]["production_path_curvature_1pm"] or "nan")
            pi = int(np.searchsorted(prod_t, t))
            pi = min(max(pi, 0), len(prod) - 1)
            prod_speed = float(prod[pi]["production_path_speed_mps"] or "nan")
            psym = float(np.linalg.norm(P - P.T, ord="fro"))
            peig = np.linalg.eigvalsh((P + P.T) * 0.5)
            ds = np.diag(P)
            pxy = P[:2, :2]
            if tangent is not None:
                lateral = np.array([-tangent[1], tangent[0]])
                basis = np.vstack((tangent, lateral))
                ptrack = basis @ pxy @ basis.T
                p_long, p_lat = float(ptrack[0, 0]), float(ptrack[1, 1])
            else:
                p_long = p_lat = float("nan")
            nis = float(v.get("nis", "nan"))
            reason = v.get("acceptance_reason", row["message"])
            if innov.size == 6 and tangent is not None:
                innov_long = float(innov[:2] @ tangent)
                innov_lateral = float(innov[:2] @ np.array([-tangent[1], tangent[0]]))
            else:
                innov_long = innov_lateral = float("nan")
            records.append({
                "frame_id": row["frame_id"], "header_ns": t, "reason": reason,
                "quality": v.get("quality", ""), "speed": speed, "reference_speed": prod_speed, "curvature": curve,
                "P_sym_fro": psym, "P_min_eig_sym": float(peig[0]),
                "P_negative_eigs": int(np.sum(peig < -1e-9)),
                "P_trace": float(np.trace(P)), "P_long": p_long, "P_lateral": p_lat,
                "P_p_diag": float(np.mean(ds[:3])), "P_v_diag": float(np.mean(ds[3:6])),
                "P_theta_diag": float(np.mean(ds[6:9])),
                "P_bg_diag": float(np.mean(ds[9:12])), "P_ba_diag": float(np.mean(ds[12:15])),
                "nis": nis, "innovation_norm": float(np.linalg.norm(innov)) if innov.size == 6 else float("nan"),
                "innovation_long": innov_long, "innovation_lateral": innov_lateral,
                "joseph_dp_norm": float(np.linalg.norm(corr)) if corr.size == 3 else float("nan"),
                "S_min_eig_sym": float(np.linalg.eigvalsh((S + S.T) * .5)[0]) if S is not None else float("nan"),
                "S_sym_fro": float(np.linalg.norm(S - S.T, ord="fro")) if S is not None else float("nan"),
                "K_position_trace": float(np.trace(K[:3, :3])) if K is not None else float("nan"),
                "tangent_x": float(tangent[0]) if tangent is not None else float("nan"),
                "tangent_y": float(tangent[1]) if tangent is not None else float("nan"),
            })
        except (ValueError, KeyError, json.JSONDecodeError, np.linalg.LinAlgError):
            continue

    args.out.parent.mkdir(parents=True, exist_ok=True)
    fields = list(records[0]) if records else []
    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader(); w.writerows(records)

    print(f"rows={len(records)} input_lidar_rows={len(lidar)} odom_rows={len(odom)} production_rows={len(prod)}")
    groups = {
        "static_lt0.5": lambda r: r["reference_speed"] < .5,
        "launch_0.5_3": lambda r: .5 <= r["reference_speed"] < 3,
        "low_3_10": lambda r: 3 <= r["reference_speed"] < 10,
        "mid_10_20": lambda r: 10 <= r["reference_speed"] < 20,
        "high_20_25": lambda r: 20 <= r["reference_speed"] < 25,
        "high_25_30": lambda r: 25 <= r["reference_speed"] < 30,
        "high_ge30": lambda r: r["reference_speed"] >= 30,
        "straight_abs_curv_lt0.01": lambda r: np.isfinite(r["curvature"]) and abs(r["curvature"]) < .01,
        "bend_abs_curv_ge0.01": lambda r: np.isfinite(r["curvature"]) and abs(r["curvature"]) >= .01,
    }
    for name, pred in groups.items():
        g = [r for r in records if pred(r)]
        print(name, "n", len(g), "P_long_med", percentile([r["P_long"] for r in g if np.isfinite(r["P_long"])], 50),
              "P_lat_med", percentile([r["P_lateral"] for r in g if np.isfinite(r["P_lateral"])], 50),
              "P_min_eig_min", min((r["P_min_eig_sym"] for r in g), default=float("nan")),
              "P_sym_max", max((r["P_sym_fro"] for r in g), default=float("nan")),
              "negative_eig_entries", sum(r["P_negative_eigs"] for r in g),
              "Pdiag_median[p,v,theta,bg,ba]", *[percentile([r[k] for r in g], 50) for k in ("P_p_diag", "P_v_diag", "P_theta_diag", "P_bg_diag", "P_ba_diag")],
              "NIS_p50_p95", percentile([r["nis"] for r in g if np.isfinite(r["nis"])], 50), percentile([r["nis"] for r in g if np.isfinite(r["nis"])], 95),
              "Joseph_p50_p95", percentile([r["joseph_dp_norm"] for r in g if np.isfinite(r["joseph_dp_norm"])], 50), percentile([r["joseph_dp_norm"] for r in g if np.isfinite(r["joseph_dp_norm"])], 95))
    print("reasons", {reason: sum(r["reason"] == reason for r in records) for reason in sorted({r["reason"] for r in records})})
    print("P min-eigen p01/p50/p99", *(percentile([r["P_min_eig_sym"] for r in records], q) for q in (1, 50, 99)))
    print("P symmetry p50/p99/max", *(percentile([r["P_sym_fro"] for r in records], q) for q in (50, 99)), max(r["P_sym_fro"] for r in records))
    print("P negative eigenvalue entries", sum(r["P_negative_eigs"] for r in records),
          "max P trace", max(r["P_trace"] for r in records),
          "max diag p/v/theta/bg/ba", *[max(r[k] for r in records) for k in ("P_p_diag", "P_v_diag", "P_theta_diag", "P_bg_diag", "P_ba_diag")])
    for component in ("innovation_long", "innovation_lateral"):
        values = np.asarray([r[component] for r in records], dtype=float)
        ok = np.isfinite(values)
        if np.sum(ok) > 0:
            signed = values[ok]
            print(f"{component}_mean={np.mean(signed)} median_abs={np.median(np.abs(signed))} positive_fraction={np.mean(signed > 0)}")
    # Adjacent innovation correlation is descriptive only: replay innovations are
    # time-correlated and the front-end Seed depends on prior filter outputs.
    for component in ("innovation_long", "innovation_lateral", "nis"):
        a = np.asarray([r[component] for r in records], dtype=float)
        ok = np.isfinite(a[:-1]) & np.isfinite(a[1:])
        rho = float(np.corrcoef(a[:-1][ok], a[1:][ok])[0, 1]) if np.sum(ok) > 10 else float("nan")
        print(f"lag1_{component}_correlation={rho}")
    for component in ("innovation_long", "innovation_lateral"):
        values = np.asarray([r[component] for r in records], dtype=float)
        ok = np.isfinite(values[:-1]) & np.isfinite(values[1:])
        same_sign = float(np.mean(np.sign(values[:-1][ok]) == np.sign(values[1:][ok]))) if np.sum(ok) > 10 else float("nan")
        print(f"adjacent_{component}_same_sign_fraction={same_sign}")


if __name__ == "__main__":
    main()
