#!/usr/bin/env python3
"""Summarize saved short-window ROS replay qualifications without replaying data."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
from pathlib import Path

import yaml


RUNS = ("sim0_regression_final",) + tuple(
    f"fa8_{arm}_10s{suffix}"
    for suffix in ("", "_no_lidar") for arm in ("mc", "md", "me")
)


def read_json(path: Path) -> dict:
    return json.loads(path.read_text())


def digest(path: Path) -> str:
    hash_value = hashlib.sha256()
    with path.open("rb") as stream:
        for chunk in iter(lambda: stream.read(1 << 20), b""):
            hash_value.update(chunk)
    return hash_value.hexdigest()


def gates(report: dict) -> dict:
    """Read the archived singleton-list schema; leave the source file intact."""
    value = report["gates"]
    if isinstance(value, list) and len(value) == 1 and isinstance(value[0], dict):
        return value[0]
    if isinstance(value, dict):
        return value
    raise ValueError("unexpected replay qualification gate schema")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--archive", type=Path, required=True)
    args = parser.parse_args()
    archive = args.archive
    evidence = {}
    for name in RUNS:
        root = archive / name
        report = read_json(root / "qualification.json")
        manifest = read_json(root / "prepared_input_manifest.json")
        gate = gates(report)
        if report["runs_requested"] != 3 or report["runs_passed"] != 3:
            raise ValueError(f"{name}: expected three completed run records")
        if gate["input_and_initialization_qualification"]["status"] != "PASS":
            raise ValueError(f"{name}: initialization was not qualified")
        if gate["complete_short_window_replay"]["status"] != "PASS":
            raise ValueError(f"{name}: short playback did not complete")
        if manifest["selected_event_count"] <= 0:
            raise ValueError(f"{name}: empty selected window")
        evidence[name] = {
            "status": report["status"], "gates": gate,
            "selected_event_count": manifest["selected_event_count"],
            "selected_duration_s": manifest["selected_duration_ns"] / 1e9,
            "source_bag_sha256": manifest["source_bag_sha256"],
            "prepared_bag_sha256": report["input_bag_sha256"],
            "qualification_sha256": digest(root / "qualification.json"),
            "initialization_header_ns": manifest["initialization_header_ns"],
            "initialization_payload_unchanged": manifest["initialization_payload_unchanged"],
            "selected_topic_payloads_unchanged": manifest["selected_topic_payloads_unchanged"],
        }
    source_bag = Path(read_json(archive / RUNS[0] / "prepared_input_manifest.json")["source_bag"])
    source_meta = yaml.safe_load((source_bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    source_duration_s = source_meta["duration"]["nanoseconds"] / 1e9
    source_event_count = source_meta["message_count"]
    motion = read_json(archive / "motion_analysis/motion_ablation_summary.json")
    horizon_rows = list(csv.DictReader((archive / "motion_analysis/motion_prediction.csv").open(newline="")))
    ten_second = {}
    for row in horizon_rows:
        if row["requested_horizon_s"] == "10.0" and row["run_index"] == "1":
            key = f"fa8_{row['arm'].lower()}_10s" + ("" if row["lidar_enabled"] == "True" else "_no_lidar")
            ten_second[key] = {label: float(row[label]) for label in (
                "signed_lateral_error_cm", "signed_longitudinal_error_cm", "xy_error_cm", "yaw_error_deg")}
    if len(ten_second) != len(RUNS) - 1:
        raise ValueError("missing 10-second arm summary")
    gate_results = {
        "source_duration_s": source_duration_s, "source_event_count": source_event_count,
        "source_bag": str(source_bag), "runs": evidence,
        "motion_segment": motion["physical_segment"], "ten_second_errors": ten_second,
        "legacy_pre_fix_experiments": "NOT_RUN_FOR_THIS_QUALIFICATION",
        "archived_gate_schema": "singleton_list; final source now writes object; archived JSON unchanged",
    }
    (archive / "gate_results.json").write_text(json.dumps(gate_results, indent=2, allow_nan=False) + "\n")

    smoke = evidence[RUNS[0]]
    runner_file = Path(__file__).resolve().parents[3] / "replay_test_runner/replay_test_runner.py"
    audit = f"""# Replay qualification audit

Source MCAP: `{source_bag}`; SHA256 `{smoke['source_bag_sha256']}`. Its metadata records {source_event_count} messages over {source_duration_s:.3f} s. The selected SIM-0 initialization regression contains {smoke['selected_event_count']} messages over {smoke['selected_duration_s']:.3f} s, using 5 s before initialization and 2 s after it. The original bag was not played through for initialization testing.

The derived bag preserves the original initialization Header and every selected CDR payload. Only the initialization MCAP record time moves to the second eligible original clock tick; source record time, delivery clock payload and the production clock-age bound are recorded in each `prepared_input_manifest.json`. The three independent runs each require matching sensor callback counts, native `ESKF_INITIALIZED`, complete EOF and a timestamped state trace.

| Run | Input and initialization | Complete short replay | Three-run repeatability | Selected s | Events | Overall |
|---|---|---|---|---:|---:|---|
"""
    for name, item in evidence.items():
        gate = item["gates"]
        audit += (f"| {name} | {gate['input_and_initialization_qualification']['status']} | "
                  f"{gate['complete_short_window_replay']['status']} | "
                  f"{gate['multi_run_repeatability']['status']} | "
                  f"{item['selected_duration_s']:.3f} | {item['selected_event_count']} | {item['status']} |\n")
    md = evidence["fa8_md_10s_no_lidar"]["gates"]["multi_run_repeatability"]["trajectory"]
    audit += f"""
The no-LiDAR M-D arm completed all three inputs and initialization checks, but its state trace differed by {md['max_state_delta']:.9g} against the frozen {md['trace_tolerance']:.9g} tolerance. Its overall status remains `NOT_RUN`; no tolerance was relaxed. The archived qualification files contained a single-element list for `gates`, caused by a trailing comma in the old report assignment. The source now writes an object and preserves completed playback as `PASS` when only repeatability fails. `gate_results.json` normalizes the archived schema without changing the original reports.

Earlier FA8 replay attempts predate the explicit two-sided window and history checks. They are `NOT_RUN_FOR_THIS_QUALIFICATION`; their old Kistler figures are excluded. The exact output and source identities are in `gate_results.json` and `SHA256SUMS`.

Runner source SHA256: `{digest(runner_file)}`.
"""
    (archive / "qualification_audit.md").write_text(audit)

    report = "# Short-window replay repair and FA8 velocity ablation\n\n"
    report += (f"Three independent SIM-0 initialization runs passed on a {smoke['selected_duration_s']:.3f} s selected interval, "
               f"rather than the {source_duration_s:.3f} s source bag. All three retained the same initialization Header, "
               "original payload, sensor delivery counts, event order and complete state trace. "
               "The regression uses 5 s of pre-initialization history and 2 s of post-initialization replay.\n\n")
    report += "## FA8 ten-second continuation\n\n"
    report += "| Arm | LiDAR | Qualification | Lateral cm | Longitudinal cm | XY cm | Yaw deg |\n|---|---|---|---:|---:|---:|---:|\n"
    for name in RUNS[1:]:
        value = ten_second[name]
        report += (f"| {name} | {'off' if name.endswith('_no_lidar') else 'on'} | {evidence[name]['status']} | "
                   f"{value['signed_lateral_error_cm']:+.3f} | {value['signed_longitudinal_error_cm']:+.3f} | "
                   f"{value['xy_error_cm']:.3f} | {value['yaw_error_deg']:+.5f} |\n")
    segment = motion["physical_segment"]
    report += (f"\nThe ten-second GT path length is {segment['gt_path_length_m']:.4f} m with "
               f"{segment['gt_yaw_change_deg']:+.6f} deg net yaw change. This single nearly stationary startup segment "
               "does not qualify the velocity arms on independent bends. The no-LiDAR M-D numerical values are retained "
               "only as diagnostics because its repeatability gate failed. M-E begins from the same Kistler-seeded state "
               "and removes post-initialization Kistler and Wheel updates; it does not isolate vy alone. "
               "The LiDAR-on arms are separate full-system controls. No production motion-model decision follows from this segment.\n\n")
    report += ("## Reproduction\n\nUse `research/replay_test_runner/replay_test_runner.py` with the checked-in "
               "SIM-0 or FA8 arm YAML and an external output directory. See `qualification_audit.md`, "
               "`motion_analysis/motion_prediction.csv`, `gate_results.json`, and `SHA256SUMS`. "
               "The original source bag and production initialization state machine were not modified.\n")
    (archive / "REPORT.md").write_text(report)
    paths = sorted(path for path in archive.rglob("*") if path.is_file() and
                   path.name != "SHA256SUMS" and path.suffix != ".mcap")
    (archive / "SHA256SUMS").write_text("".join(
        f"{digest(path)}  {path.relative_to(archive)}\n" for path in paths))
    print(json.dumps({"status": smoke["status"], "smoke_duration_s": smoke["selected_duration_s"],
                      "source_duration_s": source_duration_s,
                      "motion_arm_statuses": {name: evidence[name]["status"] for name in RUNS[1:]},
                      "hash_entries": len(paths)}, indent=2))


if __name__ == "__main__":
    main()
