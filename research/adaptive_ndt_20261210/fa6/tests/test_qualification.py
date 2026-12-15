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

if __name__=='__main__':unittest.main()
