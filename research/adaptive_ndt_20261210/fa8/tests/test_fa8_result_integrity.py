"""Integrity checks for the external FA8 frozen-data archive."""
import csv
import json
import os
from pathlib import Path
import unittest

ROOT = Path(os.environ.get(
    "FA8_RESULTS_ROOT",
    "/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16",
))


def read_csv(name):
    with (ROOT / name).open(newline="") as stream:
        return list(csv.DictReader(stream))


class Fa8ResultIntegrity(unittest.TestCase):
    def test_exact_event_and_prior_join_counts_are_consistent(self):
        audit = json.loads((ROOT / "qualification_audit.json").read_text())
        rows = read_csv("prior_event_mcap_audit.csv")
        self.assertEqual(len(rows), audit["events_lidar_rows"])
        self.assertEqual(audit["events_lidar_rows"], audit["mcap_unique_observation_ids"])
        self.assertEqual(audit["events_lidar_rows"], audit["exact_event_id_header_matches"])
        self.assertEqual(audit["events_lidar_rows"], audit["scored_event_header_matches"])
        self.assertEqual(audit["innovation_max_abs_delta"], 0.0)
        self.assertEqual(len({r["observation_id"] for r in rows}), len(rows))

    def test_pair_summary_carries_non_independence_and_control_outputs(self):
        summary = json.loads((ROOT / "cross_lap_repeatability.json").read_text())
        counts = summary["counts"]
        audit = read_csv("spatial_bias_map/pair_bin_audit.csv")
        self.assertEqual(len(audit), counts["unique_physical_5m_bins"])
        self.assertEqual(sum(int(r["n_cross_lap_pairs"]) for r in audit), counts["old_pairs"])
        for name in ("random_same_condition_different_phase", "quarter_loop_phase_shift"):
            self.assertGreater(summary[name]["n_pairs"], 0)

    def test_source_query_denominators_include_all_frozen_points(self):
        audit = json.loads((ROOT / "surface_support_audit_summary.json").read_text())
        rows = read_csv("surface_support_audit.csv")
        # The CSV is point-wise (one row per frozen Source query); the JSON is
        # frame-wise. Compare the point-row count to the audited denominators,
        # then verify each frame retains exactly its declared Source queries.
        self.assertEqual(len(rows), sum(int(r["source_points"]) for r in audit["frames"]))
        expected = {int(r["physical_frame_id"]): int(r["source_points"]) for r in audit["frames"]}
        actual = {}
        for row in rows:
            frame_id = int(row["physical_frame_id"])
            actual[frame_id] = actual.get(frame_id, 0) + 1
        self.assertEqual(actual, expected)
        for row in rows:
            self.assertLess(int(row["source_index"]), int(row["source_count"]))
            if row["normal_compatible"] == "True":
                self.assertEqual(row["raw_fit_valid"], "True")
                self.assertEqual(row["roi_fit_valid"], "True")

    def test_motion_failure_is_not_reported_as_a_qualified_ablation(self):
        q = json.loads((ROOT / "motion_ablation/qualification.json").read_text())
        arms = {r["arm"]: r for r in q["arms"]}
        self.assertEqual(arms["M-C"]["status"], "NM8_CONTROL_QUALIFIED_NOT_FA8")
        self.assertEqual(arms["M-D"]["status"], "NOT_RUN")
        self.assertEqual(arms["M-E"]["status"], "NOT_RUN")
        self.assertTrue(q["fa8_replay_attempt"]["partial_outputs_excluded"])


if __name__ == "__main__":
    unittest.main()
