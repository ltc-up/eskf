import importlib.util
from pathlib import Path
import unittest

MODULE = Path(__file__).resolve().parent / "analyze_closed_loop.py"
spec = importlib.util.spec_from_file_location("fa12_analyze", MODULE)
fa12 = importlib.util.module_from_spec(spec)
spec.loader.exec_module(fa12)


class ClosedLoopAuditTests(unittest.TestCase):
    def test_nearest_time_does_not_claim_header_identity(self):
        audit = fa12.fixed_live_header_audit(
            [{"header_ns": "100"}, {"header_ns": "200"}], {"A": {150, 250}})
        a = audit["arms"]["A"]
        self.assertEqual(a["exact_header_intersection"], 0)
        self.assertEqual(a["fixed_headers_without_exact_live_match"], 2)
        self.assertAlmostEqual(a["nearest_live_minus_fixed_header_offset_ms"]["p50_abs"], 5e-05)

    def test_event_euler_yaw_is_not_match_yaw(self):
        rows = [{"arm": "A", "map_epoch": "1", "accepted": "1", "measurement_fused": "1",
                 "innovation_xyz_m": "0;0;0", "innovation_ypr": "0;0;0", "nis": "1",
                 "frontier_delta_xyz_m": "0;0;0"}]
        summary = fa12.event_diagnostics(rows)["A"]["1"]
        self.assertFalse(summary["stable_match_yaw_available"])


if __name__ == "__main__":
    unittest.main()
