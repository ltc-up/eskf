import sys
import unittest
from pathlib import Path
import numpy as np

IMPL_DIR = Path(__file__).resolve().parents[1] / "historical_audit"
sys.path.insert(0, str(IMPL_DIR))
import udf_field_impl_snapshot as impl


class ActualUDFContract(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        u = np.arange(-4.0, 4.00001, 0.8)
        x, y = np.meshgrid(u, u, indexing="ij")
        cls.xy = np.column_stack((x.ravel(), y.ravel()))

    def test_documented_plane_offset_extrema(self):
        expected = {0.1: -0.1, 0.2: -0.2, 0.3: 0.2, 0.4: 0.1}
        shifts = np.linspace(-0.5, 0.5, 1001)
        for a, expected_shift in expected.items():
            points = np.column_stack((self.xy, np.full(len(self.xy), a)))
            field = impl.UDF(points, np.array([-5., -5., -2.]),
                             np.array([5., 5., 2.]), .5)
            costs = []
            for dz in shifts:
                d, _ = field.query(points + np.array([0., 0., dz]))
                costs.append(np.mean(.5 * d * d))
            got = shifts[int(np.argmin(costs))]
            self.assertAlmostEqual(got, expected_shift, delta=.002)

    def test_analytic_trilinear_gradient(self):
        points = np.column_stack((self.xy, np.zeros(len(self.xy))))
        field = impl.UDF(points, np.array([-5., -5., -2.]),
                         np.array([5., 5., 2.]), .5)
        rng = np.random.default_rng(1206)
        q = rng.uniform([-3., -3., -1.], [3., 3., 1.], (100, 3))
        # Keep each query away from grid cell faces.
        frac = ((q - field.lo) / field.h) % 1.
        q += (np.where(frac < .08, .2, np.where(frac > .92, -.2, 0.))) * field.h
        _, analytic = field.query(q)
        eps = 1e-5
        fd = np.column_stack([
            (field.query(q + np.eye(3)[k] * eps)[0] -
             field.query(q - np.eye(3)[k] * eps)[0]) / (2 * eps)
            for k in range(3)
        ])
        self.assertLess(float(np.max(np.abs(analytic - fd))), 1e-5)

    def test_full_pose_gradient_matches_finite_difference(self):
        from scipy.spatial.transform import Rotation
        points = np.column_stack((self.xy, np.zeros(len(self.xy))))
        field = impl.UDF(points, np.array([-6., -6., -3.]),
                         np.array([6., 6., 3.]), .5)
        src = points[::4] + np.array([.08, -.04, .12])
        p0 = np.array([.03, -.02, .01])
        R0 = Rotation.from_euler("xyz", [.03, -.02, .01]).as_matrix()
        def value_gradient(x):
            dr = Rotation.from_rotvec(x[3:])
            R = dr.as_matrix() @ R0
            y = src @ R.T + p0 + x[:3]
            d, g = field.query(y)
            active = d < 1.
            rho = np.where(active, .5*d*d, d-.5)
            der = np.where(active, d, 1.)[:, None] * g
            gt = der.mean(0)
            local = (src @ R0.T) @ dr.as_matrix().T
            gw = np.cross(local, der).mean(0)
            gr = impl.so3_left_jac(x[3:]).T @ gw
            return float(rho.mean()), np.r_[gt, gr]
        x = np.array([.01, -.02, .015, .002, -.003, .001])
        _, analytic = value_gradient(x)
        eps = 1e-6
        fd = np.array([(value_gradient(x + np.eye(6)[i]*eps)[0] -
                        value_gradient(x - np.eye(6)[i]*eps)[0])/(2*eps)
                       for i in range(6)])
        self.assertLess(float(np.max(np.abs(analytic-fd))), 1e-7)

    def test_out_of_domain_is_finite_and_capped(self):
        points = np.column_stack((self.xy, np.zeros(len(self.xy))))
        field = impl.UDF(points, np.array([-5., -5., -2.]),
                         np.array([5., 5., 2.]), .5)
        d, g = field.query(np.array([[100., 100., 100.], [-100., 0., 0.]]))
        self.assertTrue(np.all(np.isfinite(d)))
        self.assertTrue(np.all(np.isfinite(g)))
        self.assertTrue(np.allclose(d, 4.))
        self.assertTrue(np.allclose(g, 0.))

    def test_grid_storage_is_float32(self):
        points = np.column_stack((self.xy, np.zeros(len(self.xy))))
        field = impl.UDF(points, np.array([-5., -5., -2.]),
                         np.array([5., 5., 2.]), .5)
        self.assertEqual(field.grid.dtype, np.float32)


if __name__ == "__main__":
    unittest.main()
