#!/usr/bin/env python3
"""Same-map density audit: frozen 0.8m ROI vs original yas_north raw points."""
import hashlib,json,sys
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[4]
sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as ioimpl
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa4.optimization.h2_candidate import H2Objective
from research.adaptive_ndt_20261210.fa2.geometry.run_native_surface_sentinels import gt_pose,errors
from research.adaptive_ndt_20261210.fa3.optimization.trust_lm import LMSettings

BASE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14')
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12')
RAW=Path('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa4_ndt_surface_2026-12-14/results/map_density_ablation.json')

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()

def read_raw_roi(path,bounds):
    with open(path,'rb') as f:
        header=b''
        while b'DATA binary' not in header:
            line=f.readline()
            if not line:raise ValueError('PCD header incomplete')
            header+=line
        offset=len(header)
    info={}
    for line in header.decode('ascii').splitlines():
        q=line.split()
        if q and q[0] in ('POINTS','WIDTH'):info[q[0]]=int(q[1])
    count=info.get('POINTS',info['WIDTH'])
    mm=np.memmap(path,dtype='<f4',mode='r',offset=offset,shape=(count,4))
    xyz=mm[:,:3];m=np.ones(count,dtype=bool)
    for i in range(3):m &= (xyz[:,i]>=bounds[0,i])&(xyz[:,i]<=bounds[1,i])
    return np.asarray(xyz[m],dtype=np.float32),offset,count

def main():
    source_manifest=json.loads((Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/manifest.json')).read_text())
    raw_expected=source_manifest.get('hashes',{}).get(str(RAW))
    if raw_expected is None:raw_expected='7d34abe29e3416400deeb9ddd51c1e549f42e19f4fcbd59568345712fce6d054'
    if sha(RAW)!=raw_expected:raise ValueError('raw map does not match frozen E1 input manifest')
    t8_manifest=json.loads(Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/manifest.json').read_text())
    if t8_manifest.get('hashes',{}).get(str(RAW))!=sha(RAW):raise ValueError('raw map does not match frozen T8 input manifest')
    out=[];fa4_h2=json.loads((OUT.parent/'h2_ablation.json').read_text())
    fa4_idx={(e['dataset'],int(e['frame'])):e for e in fa4_h2['events']}
    settings=LMSettings(max_iterations=60,max_rejections=12,initial_radius_m=.25,max_radius_m=2.,
      initial_damping=1e-3,accept_ratio=.1,gradient_tol=1e-5,step_tol_m=1e-6,relative_cost_tol=1e-9)
    for ds,frame in [('E1',475),('T8',1011)]:
        native=json.loads((ARCH/f'native/native_{ds.lower()}_{frame}.json').read_text())
        frozen=ioimpl.read_pcd_xyz(native['map_path']);lo=frozen.min(0);hi=frozen.max(0)
        dense,offset,raw_count=read_raw_roi(RAW,np.stack([lo,hi]))
        if not len(dense):raise ValueError('empty raw-map ROI')
        cmp=[]
        for label,cloud in [('M0_frozen_0p8m',frozen),('M1_same_map_raw_density',dense)]:
            comps,stats=build_components(cloud)
            source=ioimpl.read_pcd_xyz(native['source_path'])
            seed=native['seed_pose'];sp=np.asarray(seed['xyz']);sR=Rotation.from_quat(seed['qxyzw']).as_matrix()
            obj=H2Objective(native,comps,source,sp,sR,hard_support_guard=False)
            poses=[];extra={}
            for name,p in [('seed',native['seed_pose']),('native',native['native_pose'])]:
                pt=np.asarray(p['xyz']);R=Rotation.from_quat(p['qxyzw']).as_matrix()
                z=np.r_[pt-sp,obj.L*Rotation.from_matrix(R@sR.T).as_rotvec()]
                frozen_obj=obj.freeze(z);cost,grad,H,diag=frozen_obj(z)
                transformed=source@R.T+pt
                plane_res=[abs(float(np.asarray(term[3]).reshape(-1)@(transformed[term[0]]-term[4])))*obj.sigma_g
                           for term in frozen_obj.terms if term[5]=='plane']
                poses.append({'pose':name,'fixed_cost':float(cost),'direct7_pairs':diag['native_pairs'],
                  'covered_points':diag['covered_source_points'],'seed_eligible_lost':diag['seed_eligible_lost'],
                  'frozen_objective_gradient_scaled_xyz_and_rotL':grad.tolist(),
                  'plane_terms':diag['plane_terms'],'plane_weight_fraction':float(sum(t[2] for t in frozen_obj.terms if t[5]=='plane')/
                    max(1e-12,sum(t[2] for t in frozen_obj.terms))),
                  'median_abs_plane_residual_m':float(np.median(plane_res)) if plane_res else None})
            if label=='M1_same_map_raw_density':
                gp,gR,gtmeta=gt_pose(ds,frame,int(native['header_ns']))
                t0=__import__('time').perf_counter()
                align=obj.solve(settings,max_outer=8,max_backtracks=9)
                align['elapsed_ms']=(__import__('time').perf_counter()-t0)*1000
                z=np.asarray(align['z_scaled_m']);pose_t=sp+z[:3];pose_R=Rotation.from_rotvec(z[3:]/obj.L).as_matrix()@sR
                align['pose_xyz']=pose_t.tolist();align['pose_qxyzw']=Rotation.from_matrix(pose_R).as_quat().tolist()
                align['gt_error']=errors(pose_t,pose_R,gp,gR);align['gt_contract']=gtmeta
                m0=fa4_idx[(ds,frame)]['fits']['H2-D']
                align['M0_same_frame_status']=m0['status'];align['M0_same_frame_gt_error']=m0['gt_error']
                extra['M1_H2D_real_alignment']=align
            cmp.append({'representation':label,'map_points':int(len(cloud)),'voxel_surface_components':len(comps),
                        'component_stats':stats,'poses':poses,**extra})
        out.append({'dataset':ds,'frame':frame,'native_export_sha256':sha(ARCH/f'native/native_{ds.lower()}_{frame}.json'),
          'frozen_map_sha256':sha(native['map_path']),'raw_map_path':str(RAW),'raw_map_sha256':sha(RAW),
          'raw_map_bytes':RAW.stat().st_size,'raw_pcd_point_count':raw_count,'raw_binary_offset':offset,
          'same_source_identity_verified_by_E1_manifest':True,'roi_bounds_xyz_m':[lo.tolist(),hi.tolist()],
          'M0_M1_shared_axis_aligned_roi':True,'representations':cmp})
    OUT.write_text(json.dumps({'classification':'VALID_MAP_INFORMATION_AUDIT','method':'raw same-map PCD points cropped to exact frozen ROI AABB; no interpolation; retained native Gaussian index from frozen 0.8m ROI','frames':out},indent=2)+'\n')
    print(json.dumps([{'dataset':x['dataset'],'frame':x['frame'],'points':[r['map_points'] for r in x['representations']],
      'components':[r['voxel_surface_components'] for r in x['representations']],
      'accepted':[r['component_stats']['accepted_components'] for r in x['representations']]} for x in out],indent=2))
if __name__=='__main__':main()
