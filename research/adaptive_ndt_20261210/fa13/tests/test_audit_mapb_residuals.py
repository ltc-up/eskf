import importlib.util
from pathlib import Path
import unittest

import numpy as np

MODULE = Path(__file__).resolve().parents[1] / "audit_mapb_residuals.py"
spec = importlib.util.spec_from_file_location("fa13_audit", MODULE)
audit = importlib.util.module_from_spec(spec)
spec.loader.exec_module(audit)


class MapBResidualAuditTests(unittest.TestCase):
    def test_g_positive_means_update_improvement_and_d_positive_means_inter_event_growth(self):
        before = np.array([1.0, 2.0, 3.0])
        after = np.array([0.5, 2.5, 2.0])
        result = audit.squared_error_balance(before, after)
        self.assertTrue(np.allclose(result["G"], [0.5, -0.5, 1.0]))
        self.assertTrue(np.allclose(result["D"], [1.5, 0.5]))
        self.assertEqual(result["closure_residual_m2"], 0.0)
        self.assertGreater(result["D"][0], 0.0)  # error grew from previous after to next before

    def test_gt_body_projection_is_independent_of_estimated_yaw(self):
        d = np.array([0.4, -0.2])
        projected = audit.project_gt_body(d, 0.0)
        self.assertTrue(np.allclose(projected, d))
        self.assertTrue(np.allclose(audit.project_gt_body(d, np.pi / 2), [-0.2, -0.4]))

    def test_state_error_uses_gt_yaw_for_primary_lateral_axis(self):
        gt = (np.array([0, 1_000_000_000]), np.zeros((2, 3)),
              np.array([[0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 1.0]]))
        error = audit.state_error({"header_ns": "500000000", "x": "1", "y": "0",
                                   "err_yaw_deg": "90"}, gt)
        self.assertAlmostEqual(error["lateral"], 0.0)
        self.assertAlmostEqual(error["lateral_legacy_estimated_yaw"], -1.0)

    def test_yaw_interpolation_uses_absolute_endpoint_attitudes(self):
        q = lambda yaw: [0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2)]
        gt = (np.array([0, 500_000_000, 1_000_000_000]), np.zeros((3, 3)),
              np.array([q(0.0), q(0.5), q(1.0)]))
        # Each endpoint estimate follows its GT exactly; it must remain exact at midpoint.
        value = audit.interpolate_yaw_error(500_000_000, 0, 1_000_000_000, 0.0, 0.0, gt)
        self.assertAlmostEqual(value, 0.0, places=12)


if __name__ == "__main__":
    unittest.main()
