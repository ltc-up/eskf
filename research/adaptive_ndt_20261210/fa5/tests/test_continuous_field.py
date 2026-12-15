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

    def test_sparse_gate_does_not_jump_at_residual_winner_switch(self):
        components = [plane((0.,0.,1.)),plane((1.9499233891109777,0.,0.))]
        x=np.array([[-1e-8,0.,0.],[1e-8,0.,0.]])
        for grouping in ('transitive','consistent'):
            f=ContinuousGeometryField(components,map_points=np.zeros((1,3)),grouping=grouping)
            old=f.query(x,'G3S_LEGACY')
            self.assertGreater(abs(old.cost[0]-old.cost[1]),.1)
            self.assertTrue(old.point_used[1])
            new=f.query(x,'G3S')
            self.assertFalse(new.point_used.any())
            np.testing.assert_array_equal(new.cost,f.query(x,'G2').cost)
            self.assertLess(abs(new.cost[0]-new.cost[1]),1e-6)

    def test_sparse_gate_has_full_derivative_in_transition_and_no_support_cap(self):
        f=ContinuousGeometryField([plane((1.96,0.,0.))],map_points=np.zeros((1,3)))
        x=np.array([0.,.09,.01])
        self.assertTrue(f.query(x[None,:],'G3S').point_used[0])
        self.assert_fd(f,x,'G3S')
        self.assertEqual(f.query(np.array([[0.,0.,0.]]),'G3').cost[0],0.)
        q=f.query(np.array([[-1.,0.,0.],[-5.,0.,0.]]),'G3S')
        np.testing.assert_array_equal(q.cost,[CAP_M2,CAP_M2])
        np.testing.assert_array_equal(q.gradient,np.zeros((2,3)))
        f=ContinuousGeometryField([],map_points=np.zeros((1,3)))
        self.assertEqual(f.query(np.zeros((1,3)),'G3S').cost[0],0.)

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


def group_plane(x, y, z, normal=(0., 0., 1.)):
    return {'mean': [x, y, z], 'normal': list(normal)}


def bridged_layers():
    lower = [group_plane(x, 0., -.01) for x in (0., 1., 2.1, 3.)]
    upper = [group_plane(x, 0., .01) for x in (0., 1., 2.1, 3.)]
    # All connecting vertices lie beyond the 2 m radius of the x=0 query.
    bridge = [group_plane(3.3, 0., z) for z in (-.005, 0., .005)]
    return lower + upper + bridge


class StructureGroupingTest(unittest.TestCase):
    def assert_gradient(self, field, x):
        q = field.query(x[None], 'G1')
        step = 1e-6
        fd = np.array([(field.query((x + np.eye(3)[k]*step)[None], 'G1').cost[0]
                        - field.query((x - np.eye(3)[k]*step)[None], 'G1').cost[0])
                       / (2*step) for k in range(3)])
        self.assertLess(np.linalg.norm(fd-q.gradient[0]), 1e-5)

    def test_remote_bridge_cannot_merge_two_centimeter_layers(self):
        components = bridged_layers()
        old = ContinuousGeometryField(components)
        self.assertTrue(np.array_equal(old.structure,
                         ContinuousGeometryField(components, grouping='transitive').structure))
        self.assertEqual(old.structure[0], old.structure[4])
        fixed = ContinuousGeometryField(components, grouping='consistent')
        for i in range(4):
            self.assertNotEqual(fixed.structure[i], fixed.structure[i+4])
        x = np.array([[0., 0., -.01], [0., 0., 0.], [0., 0., .01]])
        old_cost = old.query(x, 'G1').cost
        cost = fixed.query(x, 'G1').cost
        self.assertLess(old_cost[1], old_cost[0])
        self.assertLess(old_cost[1], old_cost[2])
        self.assertLess(cost[0], cost[1])
        self.assertLess(cost[2], cost[1])
        self.assertAlmostEqual(cost[0], 0., places=12)
        self.assertAlmostEqual(cost[2], 0., places=12)
        self.assert_gradient(fixed, np.array([.2, .13, -.007]))

    def test_input_order_and_coplanar_repetition(self):
        components = bridged_layers()
        reference = ContinuousGeometryField(components, grouping='consistent')
        samples = np.array([[0., 0., z] for z in (-.01, -.006, .006, .01)])
        base = reference.query(samples, 'G1')
        rng = np.random.default_rng(612)
        for order in (np.arange(len(components))[::-1], rng.permutation(len(components))):
            field = ContinuousGeometryField([components[i] for i in order],
                                            grouping='consistent')
            labels = field.structure[np.argsort(order)]
            self.assertTrue(np.array_equal(reference.structure[:, None] == reference.structure,
                                           labels[:, None] == labels))
            q = field.query(samples, 'G1')
            np.testing.assert_allclose(q.cost, base.cost, atol=1e-15, rtol=0.)
            np.testing.assert_allclose(q.gradient, base.gradient, atol=1e-14, rtol=0.)

        same = [group_plane(x, 0., 0.) for x in (0., .8, 1.6)]
        for components in (same, same + same):
            field = ContinuousGeometryField(components, grouping='consistent')
            self.assertEqual(field.n_structures, 1)
            x = np.array([.4, .1, .03])
            self.assertAlmostEqual(field.query(x[None], 'G1').cost[0],
                                   CAP_M2*x[2]**2/(CAP_M2+x[2]**2), places=14)
            self.assert_gradient(field, x)

    def test_long_guardrail_slow_bend_corner_and_layer_boundary(self):
        guardrail = [group_plane(float(x), 0., 0., (0., 1., 0.))
                     for x in range(-5, 6)]
        straight = ContinuousGeometryField(guardrail, grouping='consistent')
        self.assertEqual(straight.n_structures, 1)
        self.assert_gradient(straight, np.array([.37, .08, .12]))

        radius = 80.
        bend = [group_plane(float(x), x*x/(2*radius), 0., (-x/radius, 1., 0.))
                for x in range(-5, 6)]
        curved = ContinuousGeometryField(bend, grouping='consistent')
        path = np.linspace(-3.5, 3.5, 71)
        queries = np.column_stack((path, path*path/(2*radius), np.zeros(len(path))))
        result = curved.query(queries, 'G1')
        self.assertTrue(result.supported.all())
        self.assertLess(result.cost.max(), 3e-5)
        self.assertLess(np.max(np.abs(np.diff(result.cost))), 1e-5)
        self.assert_gradient(curved, np.array([.37, .37**2/(2*radius)+.03, .1]))

        corner = ContinuousGeometryField([group_plane(0., 0., 0., (1., 0., 0.)),
                                          group_plane(0., 0., 0., (0., 1., 0.))],
                                         grouping='consistent')
        self.assertEqual(corner.n_structures, 2)

        layers = ContinuousGeometryField(bridged_layers(), grouping='consistent')
        z = np.linspace(-.002, .002, 41)
        boundary = layers.query(np.column_stack((np.zeros(len(z)),
                                                  np.zeros(len(z)), z)), 'G1')
        self.assertLess(np.max(np.abs(np.diff(boundary.cost))), 1e-5)
        self.assert_gradient(layers, np.array([.1, .07, -.004]))
        self.assert_gradient(layers, np.array([.1, .07, .004]))

if __name__=='__main__':
    unittest.main()
