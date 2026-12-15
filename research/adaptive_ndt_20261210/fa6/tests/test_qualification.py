import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration
from research.adaptive_ndt_20261210.fa6.evaluation.run_e1_diagnostic import geom_status

class QualificationTest(unittest.TestCase):
    def test_empty_field_zero_gradient_is_not_geometric_success(self):
        source=np.array([[0.,0.,0.],[.1,0.,0.],[0.,.1,0.]])
        field=ContinuousGeometryField([])
        fit=Registration(field,source,np.zeros(3),np.eye(3),'G1').solve(60)
        self.assertTrue(fit['converged'])  # numeric solver status only
        status=geom_status(field,source,np.zeros(3),np.eye(3),np.zeros(6))
        self.assertEqual(status['status'],'NO_GEOMETRIC_CONSTRAINT')
        self.assertEqual(status['supported'],0)

    def test_plane_reports_partial_directions_without_full_rank_gate(self):
        source=np.array([[x,y,.1] for x in np.linspace(-.8,.8,7) for y in np.linspace(-.8,.8,7)])
        comp=[{'key':[0,0,0],'mean':np.zeros(3),'normal':np.array([0.,0.,1.]),'sigma':.05,'radius':1.5,'point_count':100}]
        field=ContinuousGeometryField(comp)
        status=geom_status(field,source,np.zeros(3),np.eye(3),np.zeros(6))
        self.assertGreater(status['supported'],0)
        self.assertEqual(status['status'],'PARTIAL_DIRECTIONAL_INFORMATION')
        self.assertGreaterEqual(status['observable_rank'],1)
        self.assertLess(status['observable_rank'],6)

    def test_direction_proxy_uses_full_cost_winner_not_minimum_raw_residual(self):
        z_axis = np.array([0.,0.,1.])
        comp = [{'mean':[0.,0.,.2], 'normal':z_axis},
                {'mean':[0.,1.99,0.], 'normal':[1.,0.,0.]}]
        field = ContinuousGeometryField(comp, grouping='consistent')
        source = np.zeros((1,3))
        for arm in ('G0','G1'):
            q = field.query(source, arm)
            self.assertTrue(q.supported[0])
            np.testing.assert_allclose(q.gradient[0,:2], 0.)
            self.assertLess(q.gradient[0,2], 0.)
            status = geom_status(field, source, np.zeros(3), np.eye(3), np.zeros(6), arm)
            np.testing.assert_allclose(np.diag(status['direction_information_scaled'])[:3], z_axis)

    def test_plane_diagnostics_preserve_cost_and_keep_normalized_weights(self):
        comp = [{'mean':[0.,0.,0.], 'normal':[0.,0.,1.]},
                {'mean':[.5,0.,0.], 'normal':[0.,0.,-1.]}]
        field = ContinuousGeometryField(comp, grouping='consistent')
        source = np.array([[.1,0.,.1],[5.,0.,0.]])
        q = field.query(source,'G1')
        traced = field.query(source,'G1',plane_diagnostics=True)
        np.testing.assert_array_equal(traced.cost,q.cost)
        np.testing.assert_array_equal(traced.gradient,q.gradient)
        ids, _, weights = traced.plane_terms
        np.testing.assert_array_equal(ids,[0,0])
        self.assertAlmostEqual(weights.sum(),1.)
        self.assertNotEqual(weights[0],weights[1])
        g0 = field.query(source,'G0',plane_diagnostics=True)
        np.testing.assert_array_equal(g0.plane_terms[0],[0])

if __name__=='__main__':unittest.main()
