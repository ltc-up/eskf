#!/usr/bin/env python3
"""Create FA8-R dynamic motion and static LiDAR attribution summaries from artifacts."""
from __future__ import annotations

import argparse
import csv
import json
import shutil
from pathlib import Path

import numpy as np


def read_csv(path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0]))
        w.writeheader(); w.writerows(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--archive", type=Path, required=True)
    ap.add_argument("--dynamic", type=Path, required=True)
    ap.add_argument("--static", type=Path, required=True)
    ap.add_argument("--vn-ins", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args(); args.output.mkdir(parents=True, exist_ok=True)
    dynamic = read_csv(args.dynamic)
    shutil.copy2(args.dynamic, args.output / "motion_prediction.csv")
    # One row per physical window and requested horizon: signed/absolute error,
    # paired branch displacement and whether the interval traversed high-speed bends.
    bend_rows = []
    for r in dynamic:
        bend_rows.append({k: r[k] for k in (
            "pair", "lidar_enabled", "arm", "anchor", "physical_bend_id",
            "same_physical_as_118_6_197_7", "requested_horizon_s", "target_header_ns",
            "selected_state_header_mc_ns", "selected_state_header_shadow_ns",
            "nearest_mc_sample_delta_ns", "nearest_shadow_sample_delta_ns",
            "gt_speed_mps", "gt_curvature_inv_m", "high_speed_bend_at_target",
            "requested_interval_high_speed_bend_fraction", "mc_signed_lateral_m",
            "alternative_signed_lateral_m", "mc_signed_longitudinal_m",
            "alternative_signed_longitudinal_m", "mc_xy_m", "alternative_xy_m",
            "mc_yaw_deg", "alternative_yaw_deg", "branch_relative_lateral_m",
            "branch_relative_longitudinal_m", "branch_relative_xy_m",
            "branch_relative_yaw_deg", "branch_relative_body_vx_mps",
            "branch_relative_body_vy_mps", "branch_relative_bgz_radps",
            "abs_error_improvement_signed_lateral_m", "abs_error_improvement_signed_longitudinal_m",
            "abs_error_improvement_xy_m", "abs_error_improvement_yaw_deg")})
    write_csv(args.output / "physical_bend_comparison.csv", bend_rows)
    static = json.loads(args.static.read_text()); vn = json.loads(args.vn_ins.read_text())
    gates = json.loads((args.archive / "dynamic_analysis/dynamic_run_qualification.json").read_text())
    runmap = json.loads((args.archive / "runs.json").read_text())
    control_repeatability = json.loads((args.archive / "primary_control_repeatability.json").read_text())
    control_sentence = "; ".join(
        f"{condition}: state and P are bit-identical over {values['shared_state_headers']} shared Headers, "
        f"but event cutoff differs on {values['event_cutoff_mismatch_headers']} Headers "
        f"(max ID delta {values['event_cutoff_max_abs_difference']})"
        for condition, values in control_repeatability.items())
    run_audits = {}
    for name, run in runmap.items():
        run_dir = Path(run)
        result = json.loads((run_dir / "result.json").read_text())
        shadow = json.loads((run_dir / "shadow_trace.csv.qualification.json").read_text())
        run_audits[name] = {"runner_status": gates[name]["qualification"],
            "native_initialized": result.get("native_initialized") == "true",
            "continuous_playback_complete": result.get("continuous_playback_complete", False),
            "receive_counts_match": result.get("final_receive_counts") == result.get("expected_total_counts"),
            "actual_receive_counts": result.get("final_receive_counts"),
            "expected_receive_counts": result.get("expected_total_counts"),
            "shadow_internal_comparator_status": shadow.get("status"),
            "shadow_comparator_first_mismatch": shadow.get("first_mismatch"),
            "shadow_expected_divergence_flag": shadow.get("expected_divergence", False),
            "interpretation": "The primary and shadow estimators receive the same decoded sensor callback in-process. State/event outcome equality is expected to fail under a deliberate velocity-mode intervention; its internal comparator is not a run-completeness gate."}
    gates_out = {
        "static_lidar_event": {"status": "VALID_DIAGNOSTIC",
            "first_ndt_scan_header_error": static["first_ndt_match_same_scan_header_error"],
            "first_accepted_lidar_frontier_planar_jump_m": static["first_lidar_frontier_delta_xy_m"],
            "first_accepted_lidar_frontier_3d_jump_m": static["first_lidar_frontier_delta_xyz_m"],
            "exact_scan_time_posterior_and_full_K_available": False,
            "limitation": static["limitation"]},
        "raw_vectornav_ins": {"status": "VALID_FRAME_CONTRACT_DIAGNOSTIC",
            "reference_is_independent_physical_truth": vn["gt_is_independent_physical_reference"],
            "queries": [{"event": x["event"], "base_xy_error_m": x["delta_xy_m"],
                         "lateral_error_m": x["delta_lateral_m"], "yaw_error_deg": x["delta_yaw_deg"]}
                        for x in vn["queries"]]},
        "dynamic_runs": run_audits,
        "dynamic_local_horizon_qualification": {"status": "NOT_RUN",
            "reason": "The registered arms were switched at initialization and ran continuously; they were not cloned and switched independently at each anchor, so horizon comparisons include prior accumulated model divergence."},
        "dynamic_intervention": {"status": "VALID_DIAGNOSTIC",
            "horizons_s": sorted({float(r["requested_horizon_s"]) for r in dynamic}),
            "window_count": len({r["anchor"] for r in dynamic}),
            "same_physical_bend_repeats": ["118.6s", "197.7s"],
            "actual_observed_receive_count_qualification": all(x["receive_counts_match"] and x["native_initialized"] and x["continuous_playback_complete"] for x in run_audits.values()),
            "separate_run_M_C_control_state_and_P_repeatability": control_repeatability,
            "notes": ["M-C is the unmodified primary estimator in each same-process run.", "The matched source callback is delivered to both estimators; mode M-D suppresses only Kistler y, M-E suppresses Kistler and Wheel submissions after initialization.", "This is a whole-route-from-initialization intervention, not an independently reset local 0.1–10 s drift test."]}}
    (args.output / "gate_results.json").write_text(json.dumps(gates_out, indent=2)+"\n")
    lat = np.asarray([float(r["abs_error_improvement_signed_lateral_m"]) for r in dynamic])
    summaries = {}
    for pair in sorted({r["pair"] for r in dynamic}):
        rr = [r for r in dynamic if r["pair"] == pair]
        imp = [float(r["abs_error_improvement_signed_lateral_m"]) for r in rr]
        summaries[pair] = {"n": len(rr), "lateral_abs_error_improvement_median_m": float(np.median(imp)),
                           "frames_better": sum(x > 0 for x in imp), "frames_worse": sum(x < 0 for x in imp),
                           "xy_relative_delta_median": float(np.median([float(r["alternative_xy_m"])-float(r["mc_xy_m"]) for r in rr])),
                           "yaw_abs_error_improvement_median_deg": float(np.median([float(r["abs_error_improvement_yaw_deg"]) for r in rr]))}
    report = f"""# FA8-R motion and static LiDAR attribution

## Scope and qualification

The source bag and production parameters were not modified. Four one-run synchronized paired diagnostics were completed (M-C/M-D and M-C/M-E, each with LiDAR enabled and disabled). Each run passed native initialization, complete short-window playback, and exact source receive-count checks. The four runs share the same 5 s pre-initialization warmup and 205 s post-initialization interval. One earlier M-E startup attempt was `NOT RUN` because the shell had not sourced the isolated FA8 overlay; it did not enter playback and was not counted. No full-bag replay was used.

The model branches are intentionally different, so native-vs-shadow state equality is not an acceptance criterion. The ROS callback decodes each source message once and passes the same sample to both estimator instances; M-D disables only the Kistler y row, M-E skips Kistler and Wheel velocity updates after initialization. M-C primary state and covariance repeatability across the independent paired runs is: {control_sentence}. The event cutoff IDs are not identical at every shared state Header; the state/P values nevertheless match exactly. The C++ shadow comparator still labels expected intervention-induced event/state outcome differences as `FAIL`; its status is not used as the data-completeness result. Because modes were active from initialization, the horizon rows include accumulated divergence before each listed anchor and are not local reset-at-anchor causal drift estimates.

## Recorded VectorNav INS at the first LiDAR event

The original SIM-0 input bag contains `/flyeagle/a2rl/vn/ins` (`a2rl_bs_msgs/msg/VectornavIns`). The message has a custom `timestamp.nanoseconds`, not a ROS Header, and `position_enu_ins` refers to `vectornav_ant1`. The same bag's `/tf_static` gives `base_link→local_origin=[1.5,0,0.31] m` and `local_origin→vectornav_ant1=[-0.1,0,1.06] m`, hence `base_link→antenna=[1.4,0,1.37] m`. Interpolating INS at the initialization and first NDT Scan Headers, then applying this transform and the INS RPY, yields base-link XY errors of **{vn['queries'][0]['delta_xy_m']:.3g} m** and **{vn['queries'][1]['delta_xy_m']:.3g} m** against same-Header GT. Yaw errors are **{vn['queries'][0]['delta_yaw_deg']:.3g}°** and **{vn['queries'][1]['delta_yaw_deg']:.3g}°**. A direct antenna-position comparison would show about 1.4 m of lever-arm displacement. This is a frame/time-contract check, not independent physical accuracy validation: the simulator INS and GT may share the same truth source.

At the first NDT Scan Header, NDT's match error is **{static['first_ndt_match_same_scan_header_error']['xy_m']:.3f} m XY** (lateral {static['first_ndt_match_same_scan_header_error']['signed_lateral_m']:+.3f} m, longitudinal {static['first_ndt_match_same_scan_header_error']['signed_longitudinal_m']:+.3f} m). The first accepted LiDAR update changes the replay frontier by **{static['first_lidar_frontier_delta_xy_m']:.3f} m planar** and **{static['first_lidar_frontier_delta_xyz_m']:.3f} m in 3D**, while reported NIS is {float(static['first_fused_lidar']['nis']):.3f}. The earliest old state trace is approximately 0.38 mm from GT, but its timestamp was ROS `now`; exact scan-time posterior state and full K were not stored. Thus the first NDT measurement is directly shown to carry the large offset and the update moves the frontier substantially; the exact posterior trajectory attribution remains limited by the old trace.

## Dynamic whole-route intervention

All 144 horizon records are in `motion_prediction.csv`; `physical_bend_comparison.csv` provides window/horizon entries. The reported lateral improvement is `abs(error_MC)-abs(error_arm)`; positive means the altered arm has lower absolute lateral error. Summary over all anchors and horizons:

| Arm | LiDAR | Median lateral absolute-error improvement (m) | Better / worse of 36 | Median XY error change (m) | Median yaw absolute-error improvement (deg) |
|---|---:|---:|---:|---:|---:|
""" + "\n".join(
        f"| {pair[:2].upper()} | {'off' if pair.endswith('_no_lidar') else 'on'} | {s['lateral_abs_error_improvement_median_m']:+.4f} | {s['frames_better']} / {s['frames_worse']} | {s['xy_relative_delta_median']:+.4f} | {s['yaw_abs_error_improvement_median_deg']:+.4f} |"
        for pair, s in summaries.items()) + """

The no-LiDAR arms accumulate very large trajectory errors over this full route: even M-C is tens of metres off at the later windows, so these results demonstrate that this run's inertial/velocity propagation alone does not retain global localization. M-D and especially M-E diverge further in many windows. With fixed recorded LiDAR observations still enabled, M-D changes are smaller and mixed; M-E sometimes has lower endpoint XY but mixed lateral/yaw effects. This does not support removing `vy` or velocity updates: the required anchor-reset 0.1–10 s causal comparison remains unrun, and long-history intervention confounds each window with earlier divergence.

118.6 s and 197.7 s are the same physical bend on different laps. Their rows are not independent bend replications. The selected interval's high-speed-bend fraction and actual speed/curvature are included per horizon; the 107 s extra window crosses the distinct 105.79–108.99 s high-speed bend. No independent high-speed-bend generalization claim is made from this diagnostic.

## Decision and limits

1. Static event: the available evidence points to the first NDT match as the source of the large pose innovation, not a misinterpreted VectorNav antenna/base reference. It does not yet prove the map is wrong; NDT branch/scan/map alignment remains a candidate cause.
2. Kistler lateral-velocity removal: M-D was exercised, but the continuous-from-initialization run is not a clean per-window causal test. With LiDAR enabled its endpoint results are mixed and do not justify removing `vy`; without LiDAR it diverges more than M-C at multiple windows.
3. Removing all Kistler/Wheel updates (M-E) is clearly unsuitable for long dynamic no-LiDAR propagation and is not a candidate model. With fixed LiDAR it remains a diagnostic only.
4. The next minimal valid motion test is a single target window with M-C/M-D branches copied from the same full checkpoint at the anchor, then 10 s continuation, preserving exact delayed-replay history; one high-speed bend and one straight are sufficient to first qualify that mechanism.

Per-row metrics are descriptive of the one paired run per condition. These are not repeatability-certified model rankings and do not alter production algorithms, ESKF Q/R, maps, or NDT settings.
"""
    (args.output / "motion_model_audit.md").write_text(report)
    print(json.dumps({"runs": list(run_audits), "rows": len(dynamic), "summary": summaries}, indent=2))


if __name__ == "__main__":
    main()
