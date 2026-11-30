#!/usr/bin/env python3
"""Isolated ESKF Odometry-to-Observer rear-axle velocity contract.

This models a proposed ESKF-specific branch.  The production Observer route
and its original 6D EKF compatibility path are deliberately unchanged.
"""
from dataclasses import dataclass
import math
import unittest


@dataclass(frozen=True)
class OdomVelocity:
    stamp_ns: int
    frame_id: str
    child_frame_id: str
    vx: float
    vy: float
    vz: float
    wx: float
    wy: float
    wz: float
    covariance_xyz: tuple[float, float, float]


def proposed_eskf_rear_velocity(odom: OdomVelocity, now_ns: int,
                                timeout_ns: int = 200_000_000):
    """Use a single posterior timestamp, base_link reference, and covariance.

    A stale, frame-mismatched or invalid estimate must fall through to the
    existing Observer source priority rather than mix with compatibility twist.
    The actual Observer rear-to-CoG StateTransformer remains downstream.
    """
    if odom.frame_id != 'map' or odom.child_frame_id != 'base_link':
        return None
    if odom.stamp_ns <= 0 or now_ns < odom.stamp_ns or now_ns - odom.stamp_ns > timeout_ns:
        return None
    values = (odom.vx, odom.vy, odom.vz, odom.wx, odom.wy, odom.wz,
              *odom.covariance_xyz)
    if not all(math.isfinite(x) for x in values) or any(c < 0 for c in odom.covariance_xyz):
        return None
    return {'stamp_ns': odom.stamp_ns, 'velocity': (odom.vx, odom.vy, odom.vz),
            'angular_rate': (odom.wx, odom.wy, odom.wz),
            'velocity_stddev': tuple(math.sqrt(c) for c in odom.covariance_xyz),
            'reference_point': 'base_link'}


class ObserverContractTest(unittest.TestCase):
    def setUp(self):
        self.odom = OdomVelocity(1_000_000_000, 'map', 'base_link',
                                 20.0, 1.25, -0.2, 0.01, 0.02, 0.3,
                                 (0.04, 0.09, 0.16))

    def test_posterior_vy_and_single_header(self):
        out = proposed_eskf_rear_velocity(self.odom, 1_050_000_000)
        self.assertEqual(out['velocity'], (20.0, 1.25, -0.2))
        self.assertEqual(out['stamp_ns'], self.odom.stamp_ns)
        self.assertEqual(out['reference_point'], 'base_link')

    def test_covariance_is_converted_to_standard_deviation(self):
        self.assertEqual(proposed_eskf_rear_velocity(self.odom, 1_000_000_000)
                         ['velocity_stddev'], (0.2, 0.3, 0.4))

    def test_stale_or_wrong_frame_uses_existing_fallback(self):
        self.assertIsNone(proposed_eskf_rear_velocity(self.odom, 1_300_000_000))
        wrong = OdomVelocity(**{**self.odom.__dict__, 'child_frame_id': 'front_axle'})
        self.assertIsNone(proposed_eskf_rear_velocity(wrong, 1_000_000_000))

    def test_invalid_covariance_uses_existing_fallback(self):
        bad = OdomVelocity(**{**self.odom.__dict__, 'covariance_xyz': (0.04, math.nan, 0.16)})
        self.assertIsNone(proposed_eskf_rear_velocity(bad, 1_000_000_000))


if __name__ == '__main__':
    unittest.main()
