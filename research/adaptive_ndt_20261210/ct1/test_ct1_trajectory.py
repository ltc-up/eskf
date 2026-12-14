#!/usr/bin/env python3
"""Deterministic mechanism checks for causal trajectory readouts."""
import math
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from ct1_trajectory import Pose, ct0, ct_d, ct1, ct3


def make(t, p, yaw, v, event, version=0):
    return Pose(int(t * 1e9), np.asarray(p, float),
                Rotation.from_euler("z", yaw).as_quat(), np.asarray(v, float),
                event, version)


class CausalTrajectoryTest(unittest.TestCase):
    def test_cubic_constant_acceleration_and_yaw_crossing(self):
        samples = []
        for i in range(101):
            t = i * 0.01
            p = [20*t + 0.5*3*t*t, 0.2*t*t, 0]
            yaw = math.radians(170) + math.radians(80)*t
            samples.append(make(t, p, yaw, [20+3*t, 0.4*t, 0], i+1))
        q = ct1(samples, int(1e9), 0.04, 0.20)
        self.assertIsNotNone(q)
        truth_t = 0.96
        truth_p = np.array([20*truth_t + 1.5*truth_t**2, .2*truth_t**2, 0])
        self.assertLess(np.linalg.norm(q.p-truth_p), 1e-8)
        self.assertLess(np.linalg.norm(q.v-[20+3*truth_t, .4*truth_t, 0]), 3e-7)
        self.assertAlmostEqual(np.linalg.norm(q.q_xyzw), 1.0, places=12)
        self.assertEqual(q.stamp_ns, 960_000_000)

    def test_no_future_sample_is_visible(self):
        s = [make(i*.01, [i*.1,0,0], 0, [10,0,0], i) for i in range(31)]
        q1 = ct1(s, 250_000_000, .04, .10)
        s2 = s + [make(.31, [1e5,0,0], 3.14, [0,0,0], 999)]
        q2 = ct1(s2, 250_000_000, .04, .10)
        np.testing.assert_allclose(q1.p, q2.p, atol=0, rtol=0)
        self.assertLessEqual(q2.latest_event_id, 26)

    def test_late_revision_is_versioned_not_retroactive(self):
        s = [make(i*.01, [i*.01,0,0], 0, [1,0,0], i) for i in range(41)]
        before = ct1(s, 400_000_000, .04, .20)
        revised = [x for x in s if abs(x.stamp_ns-200_000_000)>100] + [
            make(.20, [9,0,0], math.pi, [1,0,0], 100, version=1)]
        after = ct1(revised, 400_000_000, .04, .20)
        self.assertIsNotNone(before)
        self.assertIsNotNone(after)
        self.assertEqual(before.latest_event_id, 40)
        # The revised state is visible only in the new cache snapshot.
        self.assertNotEqual(after.latest_event_id, before.latest_event_id)
        self.assertGreater(np.linalg.norm(after.p-before.p), 1e-4)

    def test_methods_share_query_time_and_ct0_is_current(self):
        s = [make(i*.01, [i*.02,0,0], 0, [2,0,0], i) for i in range(51)]
        now = 500_000_000
        a, b, c = ct_d(s, now, .05), ct1(s, now, .05, .20), ct3(s, now, .05, .20)
        self.assertEqual((a.stamp_ns, b.stamp_ns, c.stamp_ns), (450_000_000,)*3)
        self.assertEqual(ct0(s, now).stamp_ns, now)


if __name__ == "__main__":
    unittest.main()
