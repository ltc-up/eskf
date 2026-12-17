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

    def test_match_position_is_already_base_link_and_does_not_apply_imu_lever(self):
        gt = (np.array([0, 1_000_000_000]), np.zeros((2, 3)),
              np.array([[0.0, 0.0, 0.0, 1.0], [0.0, 0.0, 0.0, 1.0]]))
        error = audit.match_base_position_error([0.03, -0.04, 0.0], 500_000_000, gt)
        self.assertAlmostEqual(error["xy_m"], 0.05)
        self.assertAlmostEqual(error["lateral_m"], -0.04)

    def test_yaw_interpolation_uses_absolute_endpoint_attitudes(self):
        q = lambda yaw: [0.0, 0.0, np.sin(yaw / 2), np.cos(yaw / 2)]
        gt = (np.array([0, 500_000_000, 1_000_000_000]), np.zeros((3, 3)),
              np.array([q(0.0), q(0.5), q(1.0)]))
        # Each endpoint estimate follows its GT exactly; it must remain exact at midpoint.
        value = audit.interpolate_yaw_error(500_000_000, 0, 1_000_000_000, 0.0, 0.0, gt)
        self.assertAlmostEqual(value, 0.0, places=12)

    def test_native_shadow_state_order_and_body_right_injection(self):
        state = audit.decode_state("1;2;3;4;5;6;0;0;0;1;7;8;9;10;11;12")
        self.assertTrue(np.allclose(state["p"], [1, 2, 3]))
        self.assertTrue(np.allclose(state["bg"], [7, 8, 9]))
        self.assertTrue(np.allclose(audit.quat_multiply(state["q"],
            audit.so3_exp_quat(np.array([0., 0., np.pi/2]))),
            [0., 0., np.sin(np.pi/4), np.cos(np.pi/4)]))

    def test_yaw_covariance_is_aligned_to_horizontal_yaw_in_so3_tangent(self):
        # 90-degree roll rotates map-up into body +/-Y; horizontal yaw must not
        # be mistaken for the residual vector's body-Z component.
        qroll = np.array([np.sin(np.pi/4), 0., 0., np.cos(np.pi/4)])
        state = np.r_[np.zeros(6), qroll, np.zeros(6)]
        P = np.eye(15); H = np.zeros((6, 15)); H[:, :6] = np.eye(6)
        R = np.diag([.25, .25, .25] + [np.deg2rad(1.)**2]*3)
        innovation = np.zeros(6)
        _, details = audit._one_step_pose_update(";".join(map(str,state)),
            ";".join(map(str,P.ravel())), ";".join(map(str,H.ravel())),
            ";".join(map(str,R.ravel())), ";".join(map(str,innovation)), np.deg2rad(.2))
        self.assertAlmostEqual(abs(details["yaw_axis_body"][2]), 0.0, places=12)
        self.assertLess(details["R"][4, 4], details["R"][5, 5])
        self.assertAlmostEqual(details["R"][5, 5], np.deg2rad(1.)**2, places=12)


if __name__ == "__main__":
    unittest.main()
