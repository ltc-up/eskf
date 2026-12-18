#!/usr/bin/env python3
"""Recompute separate directional geometry qualification for saved E1 endpoints."""
import argparse,json,sys,hashlib
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[4];sys.path[:0]=[str(ROOT),str(ROOT/'research/adaptive_ndt_20261210/fa1'),str(ROOT/'research/adaptive_ndt_20261210/fa2')]
from historical_audit import udf_field_impl_snapshot as pcd
from research.adaptive_ndt_20261210.fa2.geometry.native_surface_score import build_components
from research.adaptive_ndt_20261210.fa5.geometry.continuous_field import ContinuousGeometryField
from research.adaptive_ndt_20261210.fa6.evaluation.run_e1_diagnostic import geom_status
I=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results/e1_diagnostic.json')
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def main():
 parser=argparse.ArgumentParser(description=__doc__)
 parser.add_argument('--input',type=Path,default=I)
 parser.add_argument('--output',type=Path,required=True,help='new result file; existing archives are never overwritten')
 args=parser.parse_args()
 if args.output.exists():parser.error(f'output already exists: {args.output}')
 raw=json.loads(args.input.read_text());rows=[]
 for i,e in enumerate(raw['events']):
  for key in ('source','map'):
   if sha(e[key+'_path'])!=e[key+'_sha256']:raise ValueError(f'frame {e["frame"]}: {key} SHA mismatch')
  src=pcd.read_pcd_xyz(e['source_path']);components,_=build_components(pcd.read_pcd_xyz(e['map_path']));st=np.asarray(e['seed_xyz']);from scipy.spatial.transform import Rotation
  sR=Rotation.from_quat(e['seed_qxyzw']).as_matrix();results={}
  for name,group,arm in [('G0','transitive','G0'),('G1A','transitive','G1'),('G1B','consistent','G1')]:
   field=ContinuousGeometryField(components,grouping=group);fit=e['fits'][name];geo=geom_status(field,src,st,sR,np.asarray(fit['z_scaled_m']),arm=arm);results[name]={'geometry_qualification':geo,'numerical_convergence':fit['numerical_convergence'],'engineering_qualification':bool(fit['numerical_convergence'] and geo['status'] not in ('NO_GEOMETRIC_CONSTRAINT','NO_GEOMETRIC_INFORMATION') and not fit['at_bounds'] and fit['iterations']<60)}
  rows.append({'dataset':'E1','frame':e['frame'],'header_ns':e['header_ns'],'window':e['window'],'methods':results});print(f"{i+1}/69 frame={e['frame']} G1A {results['G1A']['geometry_qualification']['status']} rank={results['G1A']['geometry_qualification'].get('observable_rank')} support={results['G1A']['geometry_qualification']['supported']}",flush=True)
 with args.output.open('x') as out:
  out.write(json.dumps({'classification':'EXACT_ASSOCIATION_GEOMETRY_RECHECK','input_sha256':sha(args.input),'rows':rows},indent=2,allow_nan=False)+'\n')
if __name__=='__main__':main()
