#!/usr/bin/env python3
"""Create plan-view figures for selected frozen FA1 Patch support audits."""
import csv,json,sys
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[4];sys.path.insert(0,str(ROOT/'research/adaptive_ndt_20261210/fa1'))
from historical_audit import udf_field_impl_snapshot as ioimpl
from geometry.gaussian_patch_field import GaussianPatchField
E1=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv');T8=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10/eskf_ndt_omp_t8_pass1_retry1/capture/capture_index.csv')
def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def main():
 import argparse
 a=argparse.ArgumentParser();a.add_argument('--output-dir',required=True);args=a.parse_args();out=Path(args.output_dir);out.mkdir(parents=True,exist_ok=True)
 for dataset,eid,idx in [('E1',26,E1),('E1',46,E1),('T8',45,T8)]:
  r=next(x for x in rows(idx) if int(x['event_id'])==eid);source=ioimpl.read_pcd_xyz(r['source_file']);target=ioimpl.read_pcd_xyz(r['map_file']);field=GaussianPatchField(target,voxel=1.5,min_points=4,max_planarity_ratio=.15,min_linearity_ratio=.05,neighbor_patches=32,normal_knn=16,normal_cosine=.8);p=np.array([float(r['match_'+k]) for k in 'xyz']);from scipy.spatial.transform import Rotation;R=Rotation.from_quat([float(r['match_q'+k]) for k in 'xyzw']).as_matrix();world=source@R.T+p;d,_,_=field.query_energy_gradient(world)
  rng=np.random.default_rng(20261212+eid);ti=rng.choice(len(target),min(len(target),30000),False);fig,ax=plt.subplots(figsize=(9,7));sc=ax.scatter(target[ti,0],target[ti,1],s=1,c='#c9cdd2',alpha=.35,label='ROI map');keep=d<1;sc2=ax.scatter(world[~keep,0],world[~keep,1],c=d[~keep],s=12,cmap='magma',vmin=0,vmax=4,marker='x',label='Source >1 m from Patch');ax.scatter(world[keep,0],world[keep,1],s=7,c='#1976d2',alpha=.65,label='Source <1 m');ax.scatter(field.patches.means[:,0],field.patches.means[:,1],s=4,c='#d32f2f',alpha=.45,label='Accepted Patch centres');ax.set_aspect('equal');ax.set_xlabel('map X (m)');ax.set_ylabel('map Y (m)');ax.set_title(f'{dataset} event {eid}, frame {r["physical_frame_id"]}: nearest local Patch support');ax.legend(markerscale=2,fontsize=8,loc='best');cb=fig.colorbar(sc2,ax=ax);cb.set_label('exact finite-disk distance (m)');fig.tight_layout();path=out/f'patch_support_{dataset.lower()}_{int(r["physical_frame_id"])}.png';fig.savefig(path,dpi=160);plt.close(fig);print(path,'source<1m',float(keep.mean()),'patches',field.patches.cells)
if __name__=='__main__':main()
