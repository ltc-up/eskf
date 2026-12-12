import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from research.adaptive_ndt_20261210.fa1.geometry.gaussian_patch_field import GaussianPatchField
from research.adaptive_ndt_20261210.fa1.optimization.patch_registration import objective_gradient, align_scaled, align_gn_lm

def plane(n, offset=0., extent=4., spacing=.12, seed=7):
    n=np.asarray(n,dtype=float);n/=np.linalg.norm(n)
    a=np.cross(n,[1,0,0])
    if np.linalg.norm(a)<.1:a=np.cross(n,[0,1,0])
    a/=np.linalg.norm(a);b=np.cross(n,a)
    uv=np.arange(-extent,extent+spacing/2,spacing)
    P=np.array([u*a+v*b+offset*n for u in uv for v in uv])
    rng=np.random.default_rng(seed);P+=rng.normal(0,1e-5,P.shape)
    return P

class PatchFieldTests(unittest.TestCase):
    def test_exact_plane_surface_and_normal_error(self):
        n=np.array([.3,-.4,.8660254]);n/=np.linalg.norm(n)
        f=GaussianPatchField(plane(n),voxel=.8,min_points=4)
        q=np.array([[0.,0.,0.],[.2,-.1,.3]])
        E,g,D=f.query_energy_gradient(q)
        self.assertLess(abs(D[0]),1e-3)
        self.assertAlmostEqual(E[1],.5*(q[1]@n)**2,places=4)
        self.assertLess(np.linalg.norm(g[1]-(q[1]@n)*n),1e-3)

    def test_gradient_finite_difference_smooth_region(self):
        n=np.array([0.2,.3,.93]);n/=np.linalg.norm(n)
        f=GaussianPatchField(plane(n),voxel=.8,min_points=4)
        x=np.array([.13,-.22,.41]);E,g,_=f.query_energy_gradient(x)
        h=1e-6;fd=np.array([(f.query_energy_gradient(x+np.eye(3)[i]*h)[0]-f.query_energy_gradient(x-np.eye(3)[i]*h)[0])/(2*h) for i in range(3)])
        self.assertLess(np.max(np.abs(fd-g)),1e-5)

    def test_planar_surface_points_keep_zero_distance(self):
        n=np.array([.3,-.4,.8660254]);n/=np.linalg.norm(n)
        points=plane(n,extent=3)
        f=GaussianPatchField(points,voxel=.8,min_points=4)
        _,_,d=f.query_energy_gradient(points)
        self.assertLess(float(np.max(d)),1e-3)

    def test_corner_support_is_recovered_by_normal_component_split(self):
        a=plane([1,0,0],extent=3,seed=1)
        b=plane([0,1,0],extent=3,seed=2)
        f=GaussianPatchField(np.vstack([a,b]),voxel=.8,min_points=4)
        _,_,d=f.query_energy_gradient(np.array([0.,0.,0.]))
        self.assertLess(float(d),1e-3)

    def test_known_failure_close_parallel_layers_share_one_gaussian(self):
        # Fixed 0.8 m cells cannot distinguish this 2 cm parallel double layer:
        # component averaging creates a near-zero midpoint that is not either wall.
        a=plane([1,0,0],offset=0.,extent=2,seed=1)
        b=plane([1,0,0],offset=.02,extent=2,seed=2)
        f=GaussianPatchField(np.vstack([a,b]),voxel=.8,min_points=4)
        _,_,d=f.query_energy_gradient(np.array([.01,0.,0.]))
        self.assertLess(float(d),.005)  # expected known failure: true set-distance is .01 m

    def test_two_walls_have_no_average_plane_zero_sheet(self):
        a=plane([1,0,0],offset=0,extent=3,seed=1)
        b=plane([0,1,0],offset=1.2,extent=3,seed=2)
        f=GaussianPatchField(np.vstack([a,b]),voxel=.8,min_points=4)
        # On a point between the walls, nearest patch distance must remain positive;
        # averaging signed planes would put a spurious zero at x=.5, y=.6.
        _,_,d=f.query_energy_gradient(np.array([.5,.6,0.]))
        self.assertGreater(float(d),.2)
        for x in [np.array([0.,-1.,0.]),np.array([1.,1.2,0.])]:
            _,_,dx=f.query_energy_gradient(x);self.assertLess(float(dx),.02)

    def test_six_dof_objective_gradient_finite_difference(self):
        pts=plane([0,0,1],extent=3)
        f=GaussianPatchField(pts,voxel=.8,min_points=4)
        rng=np.random.default_rng(9);src=rng.uniform(-1,1,(50,3))
        p0=np.array([.1,-.1,.2]);R0=Rotation.from_euler('xyz',[.01,.01,-.02]).as_matrix()
        x=np.array([.03,.02,-.04,.01,-.02,.015]);_,g=objective_gradient(x,src,p0,R0,f)
        h=1e-6;fd=np.array([(objective_gradient(x+np.eye(6)[i]*h,src,p0,R0,f)[0]-objective_gradient(x-np.eye(6)[i]*h,src,p0,R0,f)[0])/(2*h) for i in range(6)])
        self.assertLess(float(np.max(np.abs(fd-g))),1e-5)

    def test_huber_objective_gradient_finite_difference(self):
        f=GaussianPatchField(plane([0,0,1],extent=3),voxel=.8,min_points=4)
        rng=np.random.default_rng(12);src=rng.uniform(-1,1,(40,3));p0=np.array([.1,-.1,1.3]);R0=np.eye(3)
        x=np.array([.02,-.01,0.,.01,-.02,.005]);_,g=objective_gradient(x,src,p0,R0,f,1.0)
        h=1e-6;fd=np.array([(objective_gradient(x+np.eye(6)[i]*h,src,p0,R0,f,1.0)[0]-objective_gradient(x-np.eye(6)[i]*h,src,p0,R0,f,1.0)[0])/(2*h) for i in range(6)])
        self.assertLess(float(np.max(np.abs(fd-g))),1e-5)

    def test_damped_gn_lm_recovers_plane_normal_translation(self):
        pts=plane([0,0,1],extent=3);f=GaussianPatchField(pts,voxel=.8,min_points=4)
        src=pts[::4];result=align_gn_lm(src,np.array([0.,0.,.2]),np.eye(3),f,maxiter=30)
        self.assertAlmostEqual(result['pose_xyz'][2],0.,delta=2e-3)
        self.assertEqual(result['status'],'gradient_tolerance')

    def test_vertical_and_rotated_planes_are_supported(self):
        for n in ([0,1,0],[.4,.5,.7681146]):
            n=np.asarray(n,dtype=float);n/=np.linalg.norm(n)
            f=GaussianPatchField(plane(n,extent=3),voxel=.8,min_points=4)
            x=.25*n
            E,g,D=f.query_energy_gradient(x)
            self.assertAlmostEqual(float(D),.25,delta=.02)
            self.assertLess(np.linalg.norm(g-.25*n),.02)

if __name__=='__main__':unittest.main()
