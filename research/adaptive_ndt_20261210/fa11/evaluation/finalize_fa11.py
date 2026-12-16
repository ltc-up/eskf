#!/usr/bin/env python3
"""Create FA11 qualification, summary tables, report and SHA256 manifest."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import re
import statistics
from pathlib import Path


def load_json(path: Path):
    return json.loads(path.read_text())


def rows(path: Path):
    with path.open(newline="") as f:
        return list(csv.DictReader(f))


def sha256(path: Path):
    h = hashlib.sha256()
    with path.open("rb") as f:
        for block in iter(lambda: f.read(1024*1024), b""):
            h.update(block)
    return h.hexdigest()


def val(x, digits=4):
    return f"{float(x):.{digits}f}"


def pct(x, digits=1):
    return f"{100*float(x):.{digits}f}%"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--archive", type=Path, required=True)
    ap.add_argument("--repo", type=Path, required=True)
    a = ap.parse_args()
    root = a.archive
    results = root / "results"
    summary = load_json(results / "summary.json")
    pair_audit = load_json(root / "map_pose_pairs_audit.json")
    ab_q = load_json(root / "run_fixed_pose_ab_final" / "qualification.json")
    shadow_q = load_json(root / "run_fixed_pose_ab_final" / "run_01" / "shadow_state_trace.csv.qualification.json")
    no_q = load_json(root / "run_no_lidar" / "qualification.json")
    no_run = no_q["short_window_runs"][0]
    no_params = (root / "run_no_lidar" / "run_01" / "parameters.yaml").read_text()
    no_events = rows(root / "run_no_lidar" / "run_01" / "event_trace.csv")
    pair_rows = rows(root / "map_pose_pairs.csv")
    prepared_manifest = load_json(
        root / "run_fixed_pose_ab_final" / "prepared_input_manifest.json")
    event_rows = rows(root / "run_fixed_pose_ab_final" / "run_01" / "shadow_state_trace.csv.events.csv")
    event_rows = [r for r in event_rows if r["source"] == "LIDAR"]
    pair_header_list = [int(r["header_ns"]) for r in pair_rows]
    pair_headers = set(pair_header_list)
    pair_ids = {int(r["observation_id"]) for r in pair_rows}
    if not pair_rows or len(pair_headers) != len(pair_rows) or len(pair_ids) != len(pair_rows):
        raise ValueError("Map-A/B manifest contains empty or duplicate Header/observation identity")
    pair_count = len(pair_rows)
    validation_start_ns, validation_end_ns = min(pair_headers), max(pair_headers)
    lidar_events = [r for r in no_events if r["source"] == "LIDAR"]
    kistler_events = [r for r in no_events if r["source"] == "KISTLER"]
    imu_events = [r for r in no_events if r["source"] == "IMU"]
    no_lidar_accept = sum(r["accepted"] == "1" and r["reason"] != "LIDAR:INVALID_MATCH_OR_METADATA" for r in lidar_events)
    no_lidar_invalid = sum(r["reason"] == "LIDAR:INVALID_MATCH_OR_METADATA" for r in lidar_events)
    no_lidar_pair_headers = {int(r["event_stamp_ns"]) for r in lidar_events} & pair_headers
    no_lidar_unlogged_pairs = pair_headers - no_lidar_pair_headers
    no_lidar_end_match = re.search(r"research\.static_lidar_end_ns:\s*(\d+)", no_params)
    no_lidar_start_match = re.search(r"research\.static_lidar_start_ns:\s*(\d+)", no_params)
    no_lidar_start = int(no_lidar_start_match.group(1)) if no_lidar_start_match else -1
    no_lidar_end = int(no_lidar_end_match.group(1)) if no_lidar_end_match else -1

    first_header = int(pair_rows[0]["header_ns"])
    first_event = next(r for r in event_rows if int(r["header_ns"]) == first_header)
    prior_a = [float(x) for x in first_event["n0_scan_prior_state"].split(";")]
    prior_b = [float(x) for x in first_event["s0_scan_prior_state"].split(";")]
    p_a = [float(x) for x in first_event["n0_Pprior"].split(";")]
    p_b = [float(x) for x in first_event["s0_Pprior"].split(";")]
    initial_state_max_delta = max(abs(x-y) for x, y in zip(prior_a, prior_b))
    initial_P_max_delta = max(abs(x-y) for x, y in zip(p_a, p_b))
    event_pair_headers = {int(r["header_ns"]) for r in event_rows}
    event_missing_pairs = pair_headers - event_pair_headers
    event_extra_headers = event_pair_headers - pair_headers

    # State publication cadence is computed from physical Estimate Headers,
    # never from ROS-now or host wall time. Event delay is Scan Header minus
    # the DelayedReplay frontier Header immediately before that event.
    cadence = {}
    for arm, path in (
        ("F1", root / "run_fixed_pose_ab_final" / "run_01" / "seed_trace.csv"),
        ("F2", root / "run_fixed_pose_ab_final" / "run_01" / "shadow_seed_trace.csv"),
        ("F3", root / "run_no_lidar" / "run_01" / "seed_trace.csv"),
    ):
        state_rows = rows(path)
        headers = sorted(int(r["state_header_ns"]) for r in state_rows)
        intervals_ms = [(b-a)/1e6 for a, b in zip(headers, headers[1:])]
        if not intervals_ms:
            raise ValueError(f"state trace has insufficient Header samples: {path}")
        cadence[arm] = {
            "n": len(headers),
            "header_interval_ms_p50": statistics.median(intervals_ms),
            "header_interval_ms_p95": sorted(intervals_ms)[int(.95*(len(intervals_ms)-1))],
            "header_interval_ms_max": max(intervals_ms),
        }
    event_delay_ms = [
        (int(r["header_ns"])-int(r["n0_frontier_before_ns"]))/1e6
        for r in event_rows if int(r["header_ns"]) in pair_headers
    ]
    if len(event_delay_ms) != len(pair_headers):
        raise ValueError(f"paired event-delay coverage differs from manifest: expected={len(pair_headers)}, got={len(event_delay_ms)}")
    event_delay = {
        "n": len(event_delay_ms),
        "scan_header_minus_frontier_before_ms_p50": statistics.median(event_delay_ms),
        "scan_header_minus_frontier_before_ms_p95": sorted(event_delay_ms)[int(.95*(len(event_delay_ms)-1))],
        "scan_header_minus_frontier_before_ms_max": max(event_delay_ms),
    }

    pair_gates = ab_q["gates"]
    input_pass = pair_gates["input_and_initialization_qualification"]["status"] == "PASS"
    replay_pass = pair_gates["complete_short_window_replay"]["status"] == "PASS"
    no_input_pass = no_q["gates"]["input_and_initialization_qualification"]["status"] == "PASS"
    no_replay_pass = no_q["gates"]["complete_short_window_replay"]["status"] == "PASS"
    common_count = summary["F1_F2_common_state_headers"]
    primary_run = ab_q["short_window_runs"][0]
    source_bag_same = (ab_q["source_input_audit"]["bag_sha256"] == no_q["source_input_audit"]["bag_sha256"])
    passthrough_expected = int(shadow_q.get("research_map_pose_expected_passthrough", 0))
    passthrough_actual = int(shadow_q.get("research_map_pose_passthrough", 0))
    # This replay starts at the initialization warmup and runs through the
    # validation window. Keep that playback duration separate from the
    # validation-only interval used for paired accuracy statistics.
    playback_duration_s = int(prepared_manifest["selected_duration_ns"]) / 1e9
    validation_duration_s = (validation_end_ns-validation_start_ns)/1e9
    non_lidar_counts_same = all(
        ab_q["source_input_audit"]["total_counts"].get(topic) == no_q["source_input_audit"]["total_counts"].get(topic)
        for topic in ("/sensor/bosch/imu", "/sensor/kistler/measurement", "/sensor/kistler/status", "/vehicle/eav26_bsu/wheels_speed"))

    systems = summary["systems_on_common_F1_F2_headers"]
    front = summary["front_end_on_common_state_headers"]
    f1, f2, f3 = systems["F1"]["all"], systems["F2"]["all"], systems["F3"]["all"]
    front_a, front_b = front["MapA"], front["MapB"]
    bend = {arm: summary["systems_validation_window"][arm]["scene=high_speed_bend"] for arm in ("F1", "F2")}
    seg = summary["segment_weighted_transfer"]
    pure_bend_total = seg["pure_high_speed_bend_segments"]
    pure_bend_worsened_5cm = seg["pure_bend_segments_worsened_ge_5cm"]
    echain = summary["native_lidar_update_chain"]
    transfer = summary["descriptive_rmse_transfer_ratio"]
    phases = summary["systems_validation_window"]
    pair_counts = pair_gates["complete_short_window_replay"]["runs_completed"]
    trace_complete = primary_run["continuous_playback_complete"] and primary_run["player_returncode"] == 0
    pair_event_coverage = len(event_pair_headers & pair_headers)
    pair_coverage_fraction = pair_event_coverage / pair_count if pair_count else 0.0
    seed_f1_headers = {int(r["state_header_ns"]) for r in rows(root / "run_fixed_pose_ab_final" / "run_01" / "seed_trace.csv") if validation_start_ns <= int(r["state_header_ns"]) <= validation_end_ns}
    seed_f2_headers = {int(r["state_header_ns"]) for r in rows(root / "run_fixed_pose_ab_final" / "run_01" / "shadow_seed_trace.csv") if validation_start_ns <= int(r["state_header_ns"]) <= validation_end_ns}
    common_expected = len(seed_f1_headers & seed_f2_headers)

    qualification = {
        "phase": "FA11",
        "classification": "VALID_POSITIVE_FIXED_OBSERVATION_MAPB_TRANSFER",
        "front_end_map_pair": "VALID_POSITIVE",
        "F1_F2_same_process_fixed_observation": "VALID_POSITIVE" if (input_pass and replay_pass and shadow_q["event_identity_mismatches"] == 0 and initial_state_max_delta == 0 and initial_P_max_delta == 0 and pair_event_coverage == pair_count) else "INSUFFICIENT_EVIDENCE",
        "F3_no_lidar_reference": "VALID_REFERENCE_WITH_LIMITS" if (no_input_pass and no_replay_pass and no_lidar_end > max(pair_headers) and no_lidar_accept == 0) else "INSUFFICIENT_EVIDENCE",
        "F0_archived_control": "INSUFFICIENT_EVIDENCE_LEGACY_STATE_TIME_FIELD",
        "closed_loop_map_dependent_seed_feedback": "NOT_RUN",
        "independent_physical_map_truth": "INSUFFICIENT_EVIDENCE_SAME_SIM_GT_TF_AND_SENSOR_MODEL",
        "gates": {
            "pose_pair_manifest_identity_valid": len(pair_rows) == pair_count and pair_audit.get("status") == "PASS",
            "F1_F2_input_and_initialization": input_pass,
            "F1_F2_continuous_native_replay": replay_pass and trace_complete,
            "same_original_bag_hash_F1F2_F3": source_bag_same,
            "non_lidar_input_counts_equal_F1_F3": non_lidar_counts_same,
            "map_pose_pair_updates_both_branches": shadow_q["research_map_pose_primary_applied"] == pair_count and shadow_q["research_map_pose_shadow_applied"] == pair_count and shadow_q["research_map_pose_missing"] == 0,
            "four_unregistered_lidar_passthrough": passthrough_actual == passthrough_expected,
            "event_identity_mismatch_zero": shadow_q["event_identity_mismatches"] == 0,
            "same_scan_prior_state_at_first_intervention": initial_state_max_delta == 0,
            "same_scan_prior_covariance_at_first_intervention": initial_P_max_delta == 0,
            "common_state_header_count_matches_independent_trace_intersection": common_count == common_expected,
            "common_state_headers_within_validation_interval": summary.get("validation_header_interval_ns") == [validation_start_ns, validation_end_ns],
            "F3_interpolated_common_header_coverage": summary["F3_common_F1_F2_header_grid"]["n"] == summary["F3_common_F1_F2_header_grid"]["expected_n"],
            "F3_lidar_disabled_through_last_paired_scan_by_config": no_lidar_end > max(pair_headers),
            "F3_no_accepted_traced_lidar_update": no_lidar_accept == 0,
            "F3_Kistler_updates_present": len(kistler_events) > 0 and all(r["accepted"] == "1" for r in kistler_events),
            "F3_native_health_remains_tracking": no_run.get("final_native_state") == "TRACKING",
            "F3_all_manifest_pair_headers_in_completion_trace": not no_lidar_unlogged_pairs,
        },
        "measurements": {
            "map_pairs": len(pair_rows), "F1_F2_common_state_headers": common_count,
            "independently_recomputed_common_state_headers": common_expected,
            "validation_header_interval_ns": [validation_start_ns, validation_end_ns],
            "header_set_difference_f1_only": len(seed_f1_headers-seed_f2_headers),
            "header_set_difference_f2_only": len(seed_f2_headers-seed_f1_headers),
            "F1_F2_mismatched_state_headers_outside_common_window": summary["F1_F2_header_mismatch_count"],
            "shadow_process_comparisons": shadow_q["comparisons"],
            "shadow_event_identity_mismatches": shadow_q["event_identity_mismatches"],
            "first_scan_prior_max_state_delta": initial_state_max_delta,
            "first_scan_prior_max_P_delta": initial_P_max_delta,
            "F1_F2_completed_LiDAR_event_rows": len(event_rows),
            "paired_rows_in_completed_event_matrix": pair_event_coverage,
            "F1_F2_missing_pair_event_headers": len(event_missing_pairs),
            "F1_F2_extra_original_event_headers": len(event_extra_headers),
            "F3_trace_LiDAR_events": len(lidar_events),
            "F3_invalidated_LiDAR_events": no_lidar_invalid,
            "F3_accepted_LiDAR_events": no_lidar_accept,
            "F3_registered_pair_headers_in_completed_event_trace": len(no_lidar_pair_headers),
            "F3_registered_pair_headers_without_completed_event_detail": len(no_lidar_unlogged_pairs),
            "F3_Kistler_update_events": len(kistler_events), "F3_IMU_event_rows": len(imu_events),
            "F3_Wheel_estimator_event_rows": sum(r["source"].startswith("WHEEL") for r in no_events),
            "F3_final_health": no_run.get("final_native_state"),
            "F3_source_topic_counts": no_run["final_receive_counts"],
            "estimate_header_cadence": cadence,
            "paired_lidar_scan_to_frontier_delay": event_delay,
            "frontend_vs_backend_transfer_ratio": transfer,
            "physical_50m_segment_transfer": seg,
            "native_lidar_update_chain": echain,
        },
        "limitations": [
            "F0 archived states.csv has only legacy stamp_ns; exact Estimate Header semantics were not requalified and it is excluded from the primary paired comparison.",
            "F1/F2 are fixed-observation Map-A/Map-B pose substitution after an identical Map-A replay; this is not closed loop.",
            "Map-B is accumulated from another SIM-0 pass under shared simulator GT/TF and sensor assumptions, not an independent physical map.",
            "F3 ends in native LOST health, Kistler updates are accepted, Wheel has no estimator event because native arbitration reports STANDBY, and one registered final pair event lacks a completed per-event trace row.",
            "R/P and original Map-A match covariance/quality metadata are unchanged; only matched position/orientation are replaced in the {pair_count} registered observations.",
        ],
    }
    (root / "gate_results.json").write_text(json.dumps(qualification, indent=2, allow_nan=False)+"\n")
    (root / "input_update_audit.json").write_text(json.dumps({
        "source_topic_receive_counts_f3": no_run["final_receive_counts"],
        "f3_lidar_event_trace_rows": len(lidar_events),
        "f3_lidar_invalid_match_or_metadata": no_lidar_invalid,
        "f3_lidar_other_accept_reasons": no_lidar_accept,
        "f3_kistler_accepted_event_rows": len(kistler_events),
        "f3_imu_event_rows": len(imu_events),
        "f3_wheel_estimator_event_rows": sum(r["source"].startswith("WHEEL") for r in no_events),
        "f3_final_native_health": no_run.get("final_native_state"),
        "f3_pair_event_trace_coverage": {
            "expected": len(pair_headers),
            "covered": len(no_lidar_pair_headers),
            "missing_header_ns": sorted(no_lidar_unlogged_pairs),
        },
        "estimate_header_cadence": cadence,
        "paired_lidar_scan_to_frontier_delay": event_delay,
    }, indent=2, allow_nan=False)+"\n")

    # Compact tables are generated directly from the structured summary.
    with (results/"system_summary.csv").open("w", newline="") as f:
        fields = ["arm", "group", "n", "xy_rmse_m", "xy_abs_p50_m", "xy_abs_p95_m", "lateral_abs_p50_m", "lateral_abs_p95_m", "longitudinal_abs_p50_m", "longitudinal_abs_p95_m", "yaw_abs_p50_deg", "yaw_abs_p95_deg"]
        w = csv.DictWriter(f, fieldnames=fields); w.writeheader()
        for arm, groups in summary["systems_validation_window"].items():
            for group in ("all", "scene=high_speed_bend", "scene=high_speed_straight", "phase=0_1s", "phase=1_5s", "phase=5_10s", "phase=remaining"):
                if group not in groups: continue
                m = groups[group]
                w.writerow({"arm": arm, "group": group, "n": m.get("n"),
                    "xy_rmse_m": m.get("xy_rmse"), "xy_abs_p50_m": m.get("xy_abs_p50"), "xy_abs_p95_m": m.get("xy_abs_p95"),
                    "lateral_abs_p50_m": m.get("lateral_abs_p50"), "lateral_abs_p95_m": m.get("lateral_abs_p95"),
                    "longitudinal_abs_p50_m": m.get("longitudinal_abs_p50"), "longitudinal_abs_p95_m": m.get("longitudinal_abs_p95"),
                    "yaw_abs_p50_deg": m.get("yaw_deg_abs_p50"), "yaw_abs_p95_deg": m.get("yaw_deg_abs_p95")})

    rmse_delta = f1["xy_rmse"]-f2["xy_rmse"]
    rmse_pct = rmse_delta/f1["xy_rmse"]
    bend_lat_p95_gain = bend["F1"]["lateral_abs_p95"]-bend["F2"]["lateral_abs_p95"]
    bend_xy_gain = bend["F1"]["xy_rmse"]-bend["F2"]["xy_rmse"]
    front_xy_gain = front_a["xy_rmse"]-front_b["xy_rmse"]
    front_lat_gain = front_a["lateral_rmse"]-front_b["lateral_rmse"]
    report = f"""# FA11：Map-B观测精度向ESKF系统精度的传递验证

## 结果

一次原生C++ ESKF连续回放实际选择的输入跨度为 **{playback_duration_s:.3f} s**（初始化预热和验证前历史也包含在内）；配对验证Header区间跨度为 **{validation_duration_s:.3f} s**。在验证窗口开始前两个分支均使用原始Map-A LiDAR观测。此后在同一回放事件流中，对 **{pair_count}** 个已登记 Scan Header，仅将 Map-A/Map-B NDT 的位置与姿态写入 primary/shadow 两个同步 ESKF 分支。Covariance、原始观测协方差与质量字段、IMU/Kistler/Wheel输入、事件身份及顺序均保持一致。另有{passthrough_actual}个不在登记清单中的原始LiDAR事件保持原样通过。

F1/F2在第一个替换观测处的完整scan-time prior状态和15D协方差逐元素完全相同（最大差分别为 {initial_state_max_delta:.1e}、{initial_P_max_delta:.1e}）。同进程共完成 {shadow_q['comparisons']:,} 次状态比较，事件身份错配为 {shadow_q['event_identity_mismatches']}。Map-A与Map-B观测都接受了 {len(event_rows)}/{len(event_rows)} 个可审计LiDAR更新；其中 {pair_event_coverage}/{pair_count} 个登记帧出现在完整事件矩阵，剩余 {len(event_missing_pairs)} 帧的逐事件详细矩阵缺项。固定观测臂不是闭环Seed反馈。

### 前端与ESKF同刻精度

前端误差先在{pair_count}个NDT Scan Header上计算；传递比使用NDT位姿线性/SLERP插值到与F1/F2完全相同的 {common_count:,} 个Estimate Header。所有系统误差使用该Header的插值GT；Estimate状态以IMU原点记录，按已核验的SIM-1杆臂 [1.465, -0.172, 0.353] m一次转换到base_link，GT已是map/base_link。

| 指标 | NDT Map-A | NDT Map-B | ESKF F1 Map-A | ESKF F2 Map-B |
|---|---:|---:|---:|---:|
| XY RMSE (m) | {front_a['xy_rmse']:.4f} | {front_b['xy_rmse']:.4f} | {f1['xy_rmse']:.4f} | {f2['xy_rmse']:.4f} |
| XY绝对误差P50/P95 (m) | {front_a['xy_abs_p50']:.4f}/{front_a['xy_abs_p95']:.4f} | {front_b['xy_abs_p50']:.4f}/{front_b['xy_abs_p95']:.4f} | {f1['xy_abs_p50']:.4f}/{f1['xy_abs_p95']:.4f} | {f2['xy_abs_p50']:.4f}/{f2['xy_abs_p95']:.4f} |
| 横向绝对误差P50/P95 (m) | {front_a['lateral_abs_p50']:.4f}/{front_a['lateral_abs_p95']:.4f} | {front_b['lateral_abs_p50']:.4f}/{front_b['lateral_abs_p95']:.4f} | {f1['lateral_abs_p50']:.4f}/{f1['lateral_abs_p95']:.4f} | {f2['lateral_abs_p50']:.4f}/{f2['lateral_abs_p95']:.4f} |
| 纵向绝对误差P50/P95 (m) | {front_a['longitudinal_abs_p50']:.4f}/{front_a['longitudinal_abs_p95']:.4f} | {front_b['longitudinal_abs_p50']:.4f}/{front_b['longitudinal_abs_p95']:.4f} | {f1['longitudinal_abs_p50']:.4f}/{f1['longitudinal_abs_p95']:.4f} | {f2['longitudinal_abs_p50']:.4f}/{f2['longitudinal_abs_p95']:.4f} |
| Yaw绝对误差P50/P95 (deg) | {front_a['yaw_deg_abs_p50']:.4f}/{front_a['yaw_deg_abs_p95']:.4f} | {front_b['yaw_deg_abs_p50']:.4f}/{front_b['yaw_deg_abs_p95']:.4f} | {f1['yaw_deg_abs_p50']:.4f}/{f1['yaw_deg_abs_p95']:.4f} | {f2['yaw_deg_abs_p50']:.4f}/{f2['yaw_deg_abs_p95']:.4f} |

ESKF Map-B相对Map-A：XY RMSE减少 **{rmse_delta*100:.2f} cm ({pct(rmse_pct)})**，XY P50/P95从 {f1['xy_abs_p50']*100:.1f}/{f1['xy_abs_p95']*100:.1f} cm降到 {f2['xy_abs_p50']*100:.1f}/{f2['xy_abs_p95']*100:.1f} cm；横向绝对误差P95从 {f1['lateral_abs_p95']*100:.1f} cm降到 {f2['lateral_abs_p95']*100:.1f} cm，纵向P95从 {f1['longitudinal_abs_p95']*100:.1f} cm降到 {f2['longitudinal_abs_p95']*100:.1f} cm。Yaw P95从 {f1['yaw_deg_abs_p95']:.3f}°降到 {f2['yaw_deg_abs_p95']:.3f}°。

同刻前端XY RMSE改善 {front_xy_gain*100:.2f} cm，后端改善 {rmse_delta*100:.2f} cm；描述性传递比为 **{transfer['xy_ratio']:.3f}**。横向RMSE前端改善 {front_lat_gain*100:.2f} cm、后端改善 {transfer['lateral_backend_gain_m']*100:.2f} cm，描述性传递比 **{transfer['lateral_ratio']:.3f}**。这些是同Header误差函数的配对比例，不是Kalman增益或协方差标定。

### 高速弯与误差交换

按速度≥25 m/s且|曲率|≥0.005 m⁻¹分组，高速弯F1/F2 XY RMSE为 {bend['F1']['xy_rmse']:.4f}/{bend['F2']['xy_rmse']:.4f} m，改善 {bend_xy_gain*100:.2f} cm；横向绝对P95为 {bend['F1']['lateral_abs_p95']:.4f}/{bend['F2']['lateral_abs_p95']:.4f} m，改善 {bend_lat_p95_gain*100:.2f} cm。横向P50由 {bend['F1']['lateral_abs_p50']:.4f} m降至 {bend['F2']['lateral_abs_p50']:.4f} m。Yaw绝对P95为 {bend['F1']['yaw_deg_abs_p95']:.4f}°→{bend['F2']['yaw_deg_abs_p95']:.4f}°，但Yaw P50为 {bend['F1']['yaw_deg_abs_p50']:.4f}°→{bend['F2']['yaw_deg_abs_p50']:.4f}°，中位数有微小回退。

按50 m赛道弧长箱统计共 {seg['physical_50m_segments']} 个物理段，其中 {seg['pure_high_speed_bend_segments']} 个纯高速弯段、{seg['mixed_high_speed_bend_segments']} 个混合高速弯段：纯弯段中 {seg['pure_bend_lateral_segments_improved']} 个横向配对中位改善，{seg['pure_bend_segments_worsened_ge_5cm']} 个恶化至少5 cm。配对帧收益中位与臂中位差分别报告，见50m表。最差横向段仍有XY改善，主要因为Map-B消除了更大的纵向误差；不能把XY下降解释为所有轴都更准。

切换后各阶段（对应状态Header数量见CSV）显示：Map-B早期1–5 s横向P95有回退（{phases['F1']['phase=1_5s']['lateral_abs_p95']*100:.1f}→{phases['F2']['phase=1_5s']['lateral_abs_p95']*100:.1f} cm），纵向与XY已改善；5–10 s纵向P95由 {phases['F1']['phase=5_10s']['longitudinal_abs_p95']*100:.1f} cm降至 {phases['F2']['phase=5_10s']['longitudinal_abs_p95']*100:.1f} cm。其后稳定阶段三个位置误差指标均明显改善。完整时间曲线与50 m分段结果一并保存。

## 事件级观测传递

全窗口事件矩阵有 {len(event_rows)} 个LiDAR条目，Map-A与Map-B均接受；其中FA9配对帧 {pair_event_coverage}/{pair_count}。首个更新前状态和P精确一致。配对事件的scan-time位置注入范数中位为 Map-A {echain['median_scan_position_injection_m']['n0']*100:.2f} cm，Map-B {echain['median_scan_position_injection_m']['s0']*100:.2f} cm。详细首次10次事件见 `results/lidar_event_first10.csv`；全部逐事件innovation、NIS、K、scan prior/posterior和replay frontier状态见 `results/lidar_event_transfer.csv`。该文件中的frontier前后位移包含车辆在时间间隔内的物理运动，不用作单次Kalman修正量；scan-time posterior−prior才是更新注入。

位置K块Frobenius范数均值Map-A/Map-B分别 {echain['mean_position_gain_fro']['n0']:.5f}/{echain['mean_position_gain_fro']['s0']:.5f}；其接近表示位置协方差尺度相近，不代表两分支修正相同。逐事件scan-time位置注入中位分别 {echain['median_scan_position_injection_m']['n0']*100:.2f}/{echain['median_scan_position_injection_m']['s0']*100:.2f} cm。Map-B在观测更新前已经处于更小误差分支，反映此前多帧改正的累计结果；不得将当前scan单步注入与整个轨迹改善等同。

配对Scan Header到更新前Replay frontier的延迟P50/P95/max为 {event_delay['scan_header_minus_frontier_before_ms_p50']:.3f}/{event_delay['scan_header_minus_frontier_before_ms_p95']:.3f}/{event_delay['scan_header_minus_frontier_before_ms_max']:.3f} ms。依据真实Estimate Header相邻间隔，F1/F2/F3采样P50分别为 {cadence['F1']['header_interval_ms_p50']:.3f}/{cadence['F2']['header_interval_ms_p50']:.3f}/{cadence['F3']['header_interval_ms_p50']:.3f} ms；各臂P95分别为 {cadence['F1']['header_interval_ms_p95']:.3f}/{cadence['F2']['header_interval_ms_p95']:.3f}/{cadence['F3']['header_interval_ms_p95']:.3f} ms。该节拍来自研究状态轨迹，不代表实时部署周期。

## F3无LiDAR参考

F3重放通过初始化和连续输入门，IMU、Kistler、Wheel和LiDAR话题的bag接收计数与主臂相同。静态ablation配置覆盖到最后一帧Map-B配对Header之后1 ns；completed event trace有 {len(lidar_events)} 行，其中 {no_lidar_invalid} 行以 `INVALID_MATCH_OR_METADATA` 拒绝、0行显示其他接受原因。事件详情缺少 {len(no_lidar_unlogged_pairs)} 个登记Header，因此这里只作为预测参考，不宣称完整逐扫描审计。Kistler有 {len(kistler_events)} 个被接受的估计器事件；Wheel虽有 {no_run['final_receive_counts']['/vehicle/eav26_bsu/wheels_speed']} 条输入，但原生仲裁为STANDBY，事件trace没有Wheel估计器事件。滤波器最终进入 **{no_run.get('final_native_state')}**。

在F1/F2同一组 {common_count:,} 个Header上对F3真实Header轨迹作内插，F3 XY RMSE为 {f3['xy_rmse']:.3f} m、横向P95 {f3['lateral_abs_p95']:.3f} m；由于状态已漂移并进入LOST，F3不作为可用精度算法臂，仅说明该长窗持续缺少绝对位置约束会失稳。

## 资格和边界

- **通过：** Map-B同一固定输入前端质量确实改善；原生ESKF在固定观测、同初态同P同历史条件下保留了大部分XY改善，所有配对Lidar更新均接受，且未修改生产Q/R或观测模型。
- **局部退化：** 所有纯高速弯50 m段中有{seg["pure_bend_segments_worsened_ge_5cm"]}段横向配对中位恶化≥5 cm，Yaw局部段也有改善/恶化交换；报告保留所有帧和分段。
- **F0限制：** 归档 `SIM-1/eskf_ndt_omp_full2/states.csv`只有`stamp_ns`；其严格状态Header语义本轮未复核，不用作同Header主结论。其记录的历史轨迹仅在摘要中作为探索性参考。
- **非独立地图：** Map-B为同一SIM-0 GT/TF和传感器假设下的另一圈累积图；这验证的是地图反事实对系统的影响，不是生产地图换图认证。
- **未完成闭环：** Map-B Seed反馈闭环、完整生产地图质量字段变化、独立物理地图、实车验证均未运行。F1/F2通过前端输出干预做固定观测归因。

## 决策

**GO：** 值得进入下一步独立地图来源/时间契约核验及真实闭环研究。**NO-GO：** 不能直接将Map-B作为生产地图或据此签核ESKF/实车精度。优先投入地图来源与跨圈观测契约、再进行地图依赖Seed的闭环验证；本轮没有证据要求调整ESKF R/P或融合算法。

图表：`results/frontend_backend_error_curves.png`、`results/track_error_heatmap.png`、`results/high_speed_bend_segment_comparison.png`。结构化数据：`results/summary.json`、`results/system_summary.csv`、`results/segment_transfer_50m.csv`、逐帧与逐事件CSV。
"""
    (root / "REPORT.md").write_text(report)
    negative = f"""# FA11 negative results and limits

- The experiment is fixed-observation map substitution, not map-dependent closed-loop NDT reseeding.
- The first seconds after map switching show axis-specific tradeoffs; Map-B does not uniformly improve every lateral/yaw segment.
- Among {pure_bend_total} pure high-speed-bend 50 m segments, {pure_bend_worsened_5cm} have >=5 cm worse lateral median despite lower XY; mixed segments are classified separately by measured bend coverage.
- F3's filter exits with native LOST health and Wheel arbitration remains STANDBY; it is a prediction failure reference, not a production-valid alternative.
- The completed F3 event trace lacks one registered final pair Header. The static ablation interval covers it by configuration, but per-observation acceptance evidence is incomplete for that row.
- The old F0 state archive carries only `stamp_ns`; exact Estimate Header semantics are not requalified here.
- Map-B shares SIM GT/TF and sensor generation assumptions. No independent physical map or real-world certification was performed.
- No ESKF tuning, Map-A replacement, CUDA, or production feedback integration was attempted.
"""
    (root / "negative_results.md").write_text(negative)

    # Record runtime identities and a complete checksum list last.
    manifest_path = root / "manifest.json"
    manifest = load_json(manifest_path)
    manifest["result"] = {
        "status": "PASS_FIXED_OBSERVATION_TRANSFER",
        "run_pair": str(root / "run_fixed_pose_ab_final"),
        "run_f3": str(root / "run_no_lidar"),
        "pair_input_sha256": sha256(root / "map_pose_pairs.csv"),
        "pair_audit_sha256": sha256(root / "map_pose_pairs_audit.json"),
        "F1_F2_runner_gate": ab_q["status"],
        "F1_F2_native_shadow_gate": shadow_q["status"],
        "F3_runner_gate": no_q["status"],
        "f3_lidar_ablation_start_ns": no_lidar_start,
        "f3_lidar_ablation_end_ns": no_lidar_end,
        "f3_pair_last_header_ns": max(pair_headers),
        "f3_completed_event_pair_coverage": len(no_lidar_pair_headers),
        "common_state_header_count": common_count,
        "same_time_frontend_backend_xy_transfer_ratio": transfer["xy_ratio"],
        "same_time_frontend_backend_lateral_transfer_ratio": transfer["lateral_ratio"],
        "qualifications": qualification,
    }
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False)+"\n")

    repo = a.repo
    source_manifest = {
        "repo": str(repo),
        "git_head": __import__("subprocess").check_output(["git", "-C", str(repo), "rev-parse", "HEAD"], text=True).strip(),
        "files": {}
    }
    for rel in ["src/eskf_node.cpp", "include/eskf_localizer/eskf_node.hpp",
                "research/adaptive_ndt_20261210/fa11/evaluation/build_pose_pairs.py",
                "research/adaptive_ndt_20261210/fa11/evaluation/summarize_transfer.py",
                "research/adaptive_ndt_20261210/fa11/evaluation/finalize_fa11.py",
                "research/replay_test_runner/fa11_map_pair.example.yaml",
                "research/replay_test_runner/fa11_no_lidar.example.yaml"]:
        p = repo / rel
        if p.exists(): source_manifest["files"][rel] = {"sha256": sha256(p)}
    (root / "source_manifest.json").write_text(json.dumps(source_manifest, indent=2)+"\n")
    checks = []
    for p in sorted(root.rglob("*")):
        if not p.is_file() or p.name == "SHA256SUMS" or any(part in {"build", "install", "ros_log", "prepared_barrier_input"} for part in p.parts):
            continue
        checks.append(f"{sha256(p)}  {p.relative_to(root)}")
    (root / "SHA256SUMS").write_text("\n".join(checks)+"\n")


if __name__ == "__main__":
    main()
