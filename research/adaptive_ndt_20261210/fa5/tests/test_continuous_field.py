import unittest
import numpy as np

from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField, CAP_M2
from research.adaptive_ndt_20261210.fa5.optimization.register import Registration


def plane(center, normal=(0.,0.,1.)):
    return {'key':np.floor(np.asarray(center)/1.5).astype(int).tolist(),
            'mean':list(center),'normal':list(normal),'point_count':8}


def native(comps, offset=(0.,0.,0.)):
    cells=[]
    for c in comps:
        cells.append({'key':c['key'],'mean':(np.asarray(c['mean'])+offset).tolist(),
                      'inverse_covariance_row_major':np.diag([.2,.4,.5]).reshape(-1).tolist()})
    return {'gauss_d2':1.,'gaussian_cells':cells}


class GeometryTest(unittest.TestCase):
    def assert_fd(self,field,x,arm='G2',tol=1e-5):
        q=field.query(np.asarray(x)[None,:],arm)
        fd=np.zeros(3);eps=1e-6
        for k in range(3):
            d=np.eye(3)[k]*eps
            fd[k]=(field.query((x+d)[None,:],arm).cost[0]-field.query((x-d)[None,:],arm).cost[0])/(2*eps)
        self.assertLess(np.linalg.norm(fd-q.gradient[0])/max(1.,np.linalg.norm(fd)),tol)

    def test_same_plane_no_tangential_bias_gaussian_offset_duplicate_and_phase(self):
        c=[plane((0.,0.,0.)),plane((.8,0.,0.)),plane((0.,.8,0.))]
        for comps in (c,c+c):
            f=ContinuousGeometryField(comps,native(comps,offset=(.3,-.4,.2)))
            for x in (np.array([.3,.4,0.]),np.array([.5,.1,.02])):
                q=f.query(x[None,:],'G2')
                self.assertLess(abs(q.cost[0]-(.25*x[2]**2/(.25+x[2]**2))),1e-12)
                self.assertLess(np.linalg.norm(q.gradient[0,:2]),1e-12)
                self.assert_fd(f,x)
        shifted=[plane(tuple(np.asarray(p['mean'])+np.array([.3,.2,0.]))) for p in c]
        f=ContinuousGeometryField(shifted,native(shifted,offset=(.2,.2,.1)))
        self.assertLess(f.query(np.array([[.4,.4,0.]]),'G2').cost[0],1e-12)

    def test_parallel_layers_do_not_create_middle_minimum(self):
        c=[plane((0.,0.,-.01)),plane((0.,0.,.01))]
        f=ContinuousGeometryField(c,native(c))
        v=f.query(np.array([[0.,0.,-.01],[0.,0.,0.],[0.,0.,.01]]),'G2').cost
        self.assertLess(v[0],v[1]);self.assertLess(v[2],v[1])
        self.assertEqual(f.n_structures,2)

    def test_no_support_transition_and_true_point_fallback(self):
        c=[plane((0.,0.,0.))]
        f=ContinuousGeometryField(c,native(c),map_points=np.array([[3.,0.,0.]]))
        self.assertEqual(f.query(np.array([[20.,0.,0.]]),'G3').cost[0],CAP_M2)
        self.assertEqual(f.query(np.array([[20.,0.,0.]]),'G3').gradient[0].tolist(),[0.,0.,0.])
        self.assertLess(f.query(np.array([[3.,0.,0.]]),'G3').cost[0],1e-12)
        for x in (np.array([1.95,0.,.1]),np.array([2.,0.,.1]),np.array([.1,.2,.3])):
            self.assert_fd(f,x,'G2',tol=1e-5)
        self.assertLess(abs(f.query(np.array([[1.999999,0,0]]),'G2').cost[0]-CAP_M2),1e-6)

    def test_full_six_dimensional_gradient(self):
        c=[plane((0.,0.,0.)),plane((.5,.5,0.)),plane((0.,0.,.5),(1.,0.,0.)),
           plane((0.,0.,-.5),(0.,1.,0.))]
        p=np.array([[.1,.2,.4],[.3,-.1,.6],[.4,.2,.7],[.2,.3,.5]])
        f=ContinuousGeometryField(c,native(c))
        reg=Registration(f,p,np.zeros(3),np.eye(3),'G2')
        z=np.array([.01,-.02,.03,.005,-.004,.003])
        val,g=reg.value_gradient(z)
        fd=np.empty(6);eps=1e-6
        for k in range(6):
            d=np.eye(6)[k]*eps
            fd[k]=(reg.value_gradient(z+d)[0]-reg.value_gradient(z-d)[0])/(2*eps)
        self.assertLess(np.linalg.norm(g-fd)/max(1.,np.linalg.norm(fd)),1e-5)

    def test_rotated_plane_and_line_degeneracy(self):
        n=np.array([1.,2.,3.]);n/=np.linalg.norm(n)
        c=[plane((0.,0.,0.),n)]
        f=ContinuousGeometryField(c,native(c))
        tangent=np.cross(n,[0.,0.,1.]);tangent/=np.linalg.norm(tangent)
        self.assertLess(f.query((.5*tangent)[None,:],'G2').cost[0],1e-12)
        self.assert_fd(f,.2*n+.3*tangent)

    def test_long_wall_orthogonal_corner_and_density(self):
        wall=[plane((float(k),0.,0.),(0.,1.,0.)) for k in range(-3,4)]
        for comps in (wall,wall+wall[2:5]*3):
            f=ContinuousGeometryField(comps,native(comps,offset=(.17,.1,-.09)))
            for x in (np.array([.2,0.,.4]),np.array([1.2,0.,.3])):
                q=f.query(x[None,:],'G2')
                self.assertLess(q.cost[0],1e-12)
                self.assertLess(np.linalg.norm(q.gradient[0]),1e-12)
            self.assert_fd(f,np.array([.3,.08,.2]))
        corner=[plane((0.,0.,0.),(1.,0.,0.)),plane((0.,0.,0.),(0.,1.,0.))]
        f=ContinuousGeometryField(corner,native(corner))
        self.assertEqual(f.n_structures,2)
        self.assertLess(f.query(np.array([[0.,.2,0.]]),'G2').cost[0],1e-12)

    def test_sparse_line_and_point_fallback_are_distinct(self):
        line=np.array([[float(t),0.,0.] for t in np.linspace(-.5,.5,8)])
        f=ContinuousGeometryField([],map_points=line,add_lines=True)
        self.assertGreaterEqual(int(np.count_nonzero(f.kinds==1)),1)
        q=f.query(np.array([[.1,.1,0.],[.1,0.,0.],[10.,0.,0.]]),'G3')
        self.assertLess(q.cost[1],1e-12)
        self.assertGreater(q.cost[0],q.cost[1])
        self.assertEqual(q.cost[2],CAP_M2)
        self.assert_fd(f,np.array([.13,.15,.03]),'G3')
        self.assert_fd(f,np.array([.13,.15,.03]),'G3S')

    def test_sparse_repair_preserves_reliable_plane(self):
        c=[plane((0.,0.,0.))]
        f=ContinuousGeometryField(c,native(c),map_points=np.array([[.2,.2,.1]]))
        x=np.array([[.2,.2,.05]])
        p=f.query(x,'G2');s=f.query(x,'G3S')
        self.assertAlmostEqual(p.cost[0],s.cost[0],places=12)
        self.assertFalse(s.point_used[0])

    def test_known_rigid_perturbation_with_true_map_points(self):
        rng=np.random.default_rng(17)
        map_points=rng.uniform(-.4,.4,size=(35,3))
        # Unique 3D points make six degrees observable near identity.
        f=ContinuousGeometryField([],map_points=map_points)
        reg=Registration(f,map_points,np.array([.02,-.03,.01]),np.eye(3),'G3')
        fit=reg.solve(maxiter=60)
        self.assertTrue(np.isfinite(fit['cost']))
        self.assertLess(fit['cost'],fit['initial_cost'])
        self.assertLess(np.linalg.norm(fit['pose_xyz']),.05)


if __name__=='__main__':
    unittest.main()
