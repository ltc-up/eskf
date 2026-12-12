import sys
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[4]
sys.path.insert(0,str(ROOT))
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import NativeSurfaceScore,build_components

def fake_field(component):
 cov=np.eye(3);cell={'key':[0,0,0],'mean':[.2,.1,-.1],'point_count':30,'inverse_covariance_row_major':cov.reshape(-1).tolist()}
 native={'gauss_d1':-1.,'gauss_d2':.7,'gaussian_cells':[cell],'point_support':[]}
 return NativeSurfaceScore(native,[component],np.array([[.3,.2,.1]]))

def test_finite_difference_smooth_fixed_direct7_region():
 c={'key':np.array([0,0,0]),'mean':np.array([.05,.0,.0]),'normal':np.array([1.,0.,0.]),'sigma':.08,'radius':1.5,'point_count':10}
 f=fake_field(c);source=np.array([[.3,.2,.1],[-.2,.4,.0],[.1,-.3,.2]])
 seedp=np.zeros(3);seedR=np.eye(3);x=np.array([.08,.02,-.01,.003,-.004,.002]);_,g,_=f.score_gradient(source,seedp,seedR,x,True)
 for k in range(6):
  h=1e-6;xp=x.copy();xm=x.copy();xp[k]+=h;xm[k]-=h
  ep=f.score_gradient(source,seedp,seedR,xp,True)[0];em=f.score_gradient(source,seedp,seedR,xm,True)[0];fd=(ep-em)/(2*h)
  assert abs(fd-g[k]) <= 1e-5*max(1.,abs(fd)),(k,fd,g[k])

def test_plane_gate_has_zero_normal_residual_at_surface():
 c={'key':np.array([0,0,0]),'mean':np.array([0.,0.,0.]),'normal':np.array([1.,0.,0.]),'sigma':.05,'radius':1.5,'point_count':10}
 f=fake_field(c);p=np.array([[.0,.2,.1]])
 s0=f.score_gradient(p,np.zeros(3),np.eye(3),np.zeros(6),True)[0]/f.score_gradient(p,np.zeros(3),np.eye(3),np.zeros(6),False)[0]
 p1=np.array([[.05,.2,.1]])
 s1=f.score_gradient(p1,np.zeros(3),np.eye(3),np.zeros(6),True)[0]/f.score_gradient(p1,np.zeros(3),np.eye(3),np.zeros(6),False)[0]
 # The finite surface factor peaks at the fitted physical plane x=0, even
 # where the native Gaussian mean has a 10 cm normal offset.
 assert abs(s0-1.0)<1e-12 and s1<s0

def test_same_normal_two_centimetre_layers_abstain():
 yy,zz=np.meshgrid(np.linspace(-.1,.1,4),np.linspace(-.1,.1,4));base=np.c_[np.zeros(16),yy.ravel(),zz.ravel()]
 two=np.vstack([base,base+np.array([.02,0,0])])
 comps,counts=build_components(two,voxel=1.5,min_points=4,normal_knn=16,radius=.75)
 assert counts['ambiguous_multilayer_components']>0
 assert len(comps)==0 or all(c['map_mad_m']<.01 for c in comps)

def test_rotated_plane_gate_is_sign_invariant_and_centered():
 n=np.array([1.,2.,-1.]);n/=np.linalg.norm(n)
 c={'key':np.array([0,0,0]),'mean':np.zeros(3),'normal':n,'sigma':.06,'radius':1.5,'point_count':10}
 f=fake_field(c);plane=np.array([[.01,.02,.03]]);plane-=((plane@ n).item())*n
 on=f.score_gradient(plane,np.zeros(3),np.eye(3),np.zeros(6),True)[0]/f.score_gradient(plane,np.zeros(3),np.eye(3),np.zeros(6),False)[0]
 off=plane+.02*n;factor=f.score_gradient(off,np.zeros(3),np.eye(3),np.zeros(6),True)[0]/f.score_gradient(off,np.zeros(3),np.eye(3),np.zeros(6),False)[0]
 cneg=dict(c);cneg['normal']=-n;fneg=fake_field(cneg);factor_neg=fneg.score_gradient(off,np.zeros(3),np.eye(3),np.zeros(6),True)[0]/fneg.score_gradient(off,np.zeros(3),np.eye(3),np.zeros(6),False)[0]
 assert abs(on-1.)<1e-12 and factor<on and abs(factor-factor_neg)<1e-12

def test_orthogonal_planes_coexist_and_empty_map_falls_back_to_native():
 c1={'key':np.array([0,0,0]),'mean':np.zeros(3),'normal':np.array([1.,0.,0.]),'sigma':.05,'radius':1.5,'point_count':10}
 c2={'key':np.array([0,0,0]),'mean':np.zeros(3),'normal':np.array([0.,1.,0.]),'sigma':.05,'radius':1.5,'point_count':10}
 f=fake_field(c1);f2=fake_field(c2);f=NativeSurfaceScore(f.data,[c1,c2],np.array([[.3,.2,.1]]))
 x0=np.array([[0.,0.,.1]]);xwall=np.array([[0.,.02,.1]])
 g0=f.score_gradient(x0,np.zeros(3),np.eye(3),np.zeros(6),True)[0]/f.score_gradient(x0,np.zeros(3),np.eye(3),np.zeros(6),False)[0]
 gw=f.score_gradient(xwall,np.zeros(3),np.eye(3),np.zeros(6),True)[0]/f.score_gradient(xwall,np.zeros(3),np.eye(3),np.zeros(6),False)[0]
 assert abs(g0-1.)<1e-12 and gw<g0
 empty=NativeSurfaceScore(f.data,[],np.array([[.3,.2,.1]]))
 assert empty.score_gradient(xwall,np.zeros(3),np.eye(3),np.zeros(6),True)[0]==empty.score_gradient(xwall,np.zeros(3),np.eye(3),np.zeros(6),False)[0]
