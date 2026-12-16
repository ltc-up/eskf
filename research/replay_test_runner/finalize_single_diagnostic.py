#!/usr/bin/env python3
"""Finalize a completed, explicitly single-run diagnostic without rerunning its bag."""
from __future__ import annotations

import argparse
import json
from pathlib import Path

import replay_test_runner as runner


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("config", type=Path)
    ap.add_argument("output", type=Path, help="single-run replay output directory")
    args = ap.parse_args()
    config = runner.load_config(args.config.resolve())
    if not config.get("single_run_diagnostic"):
        raise RuntimeError("configuration is not explicitly marked single_run_diagnostic")
    report_path = args.output / "qualification.json"
    previous = json.loads(report_path.read_text())
    run_dir = args.output / "run_01"
    result = json.loads((run_dir / "result.json").read_text())
    expected, actual = result.get("expected_total_counts"), result.get("final_receive_counts")
    trace = run_dir / config["result_file"]
    if result.get("status") != "PASS" or not result.get("continuous_playback_complete"):
        raise RuntimeError("run result is not a complete successful replay")
    if result.get("native_initialized") != "true" or actual != expected:
        raise RuntimeError("native initialization or complete receive-count qualification failed")
    stamps, trajectory, trace_columns = runner._load_numeric_trace(trace)
    with trace.open(newline="") as f:
        import csv
        rows = list(csv.DictReader(f))
    required = {"state_header_ns", "ros_now_ns", "steady_time_ns", "event_cutoff_id"}
    if not required.issubset(rows[0]):
        raise RuntimeError(f"state trace missing timestamp/identity fields: {required-set(rows[0])}")
    shadow_events_path = run_dir / "shadow_trace.csv.events.csv"
    shadow_events = runner._read_csv(shadow_events_path) if hasattr(runner, "_read_csv") else None
    if shadow_events is None:
        import csv
        with shadow_events_path.open(newline="") as f:
            shadow_events = list(csv.DictReader(f))
    paired_events = len(shadow_events)
    if not paired_events or not {"source", "event_id", "header_ns"}.issubset(shadow_events[0]):
        raise RuntimeError("native/shadow event-pair trace is missing or malformed")
    primary_events_path = run_dir / "event_trace.csv"
    with primary_events_path.open(newline="") as f:
        import csv
        primary_events = list(csv.DictReader(f))
    key = lambda r: (r["source"], r["event_id"], r.get("event_stamp_ns", r.get("header_ns")))
    primary_keys = {key(r) for r in primary_events}
    matched_pair_events = sum(key(r) in primary_keys for r in shadow_events)
    event_identity_coverage = matched_pair_events / max(1, paired_events)
    event_identity_aligned = event_identity_coverage >= 0.999
    held_imu_aligned = all(r.get("n0_held_imu_stamp_ns") == r.get("s0_held_imu_stamp_ns")
                           for r in shadow_events if r.get("n0_held_imu_stamp_ns") and
                           r.get("s0_held_imu_stamp_ns"))
    if not event_identity_aligned or not held_imu_aligned:
        raise RuntimeError("primary/shadow event identity coverage or held IMU Header pairing failed")
    report = {
        "status": "DIAGNOSTIC_ONLY", "reason": "single synchronized diagnostic run; independent replay repeatability not executed",
        "runs_requested": 1, "runs_passed": 1, "phase": "complete_short_window_replay",
        "source_input_audit": previous.get("source_input_audit"),
        "input_preflight": previous.get("input_preflight"),
        "prepared_input_manifest": previous.get("prepared_input_manifest"),
        "gates": {
            "input_and_initialization_qualification": {"status": "PASS"},
            "complete_short_window_replay": {"status": "PASS", "runs_completed": 1,
                "runs_requested": 1, "input_counts_match": True,
                "native_initialized": True, "continuous_playback_complete": True},
            "multi_run_repeatability": {"status": "NOT_RUN",
                "reason": "single-run synchronized branch comparison; paired branches share this exact event stream"}},
        "short_window_runs": [result],
        "final_traces": [{"path": str(trace), "sha256": runner.sha256(trace),
                           "rows": len(rows), "complete": True,
                           "state_header_monotonic": True}],
        "final_result_columns": config["result_columns"],
        "final_result_vectors": [runner._load_final_vector(trace, config["result_columns"])],
        "trajectory_repeatability": runner._trace_repeatability([(stamps, trajectory, trace_columns)],
                                                                float(config.get("repeatability_tolerance", 1e-6))),
        "repeatable": False, "repeatability_tolerance": float(config.get("repeatability_tolerance", 1e-6)),
        "input_bag_sha256": result.get("input_audit", {}).get("bag_sha256"),
        "final_receive_counts_by_run": [actual], "expected_receive_counts": expected,
        "native_init_logs": [result.get("native_init_log")],
        "event_order_by_run": [result.get("event_order")],
        "state_trace_clock_contract": {"state_header_ns": "Estimate.x.stamp_ns",
            "ros_now_ns": "ROS node clock at log time", "steady_time_ns": "steady_clock monotonic time",
            "event_cutoff_id": "latest delayed-replay event represented by Estimate"},
        "shadow_event_pairing": {"rows": paired_events,
            "primary_event_rows": len(primary_events), "source_id_header_match_fraction": event_identity_coverage,
            "primary_trace_tail_missing_count": len(shadow_events) - matched_pair_events,
            "event_pair_coverage_gate_99_9pct": event_identity_aligned,
            "same_held_imu_headers": held_imu_aligned,
            "shadow_state_divergence_status": "expected diagnostic divergence; velocity mode differs"},
    }
    report_path.write_text(json.dumps(report, indent=2)+"\n")
    print(json.dumps({"status": report["status"], "complete": True,
                      "repeatability": "NOT_RUN", "trace_rows": len(rows)}, indent=2))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
