#!/usr/bin/env python3
import csv,hashlib,json,sys,time
from pathlib import Path
import numpy as np
SCRIPT=Path(__file__).resolve();FA1=SCRIPT.parents[1]
sys.path.insert(0,str(FA1))
from historical_audit import udf_field_impl_snapshot as impl
from udf_phase.registration import optimize
from scipy.spatial.transform import Rotation
ROOT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e2_2026-12-10')
CAP=ROOT/'eskf_ndt_omp_t8_pass1_retry1/capture/capture_index.csv';ALIGN=ROOT/'analysis/b2_t8_align.csv';GT=ROOT/'analysis/sim0_gt_base.csv'
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/results')
H=.5;DMAX=4.;MARGIN=np.array([14.,14.,5.]);EVENTS=(1,45,89)
PHASES={'U0':(0.,0.,0.),'U1':(.25,0.,0.),'U2':(0.,.25,0.),'U3':(.25,.25,0.),'U4':(.25,.25,.25)}
def read(p):
 with p.open(newline='') as f:return list(csv.DictReader(f))
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def pose(r,prefix):
 p=np.array([float(r[prefix+k]) for k in 'xyz']);q=[float(r[prefix+'q'+k]) for k in 'xyzw']
 return p,Rotation.from_quat(q).as_matrix()
def score(field,src,p,R):
 d,g=field.query(src@R.T+p)
 return {'mean_distance_m':float(np.mean(d)),'mean_half_squared_m2':float(np.mean(.5*d*d)),'gradient_translation':np.mean(d[:,None]*g,axis=0).tolist(),'support_d_lt_1m':float(np.mean(d<1.)),'support_d_lt_4m':float(np.mean(d<4.))}
def main():
 OUT.mkdir(parents=True,exist_ok=True);caps={int(r['event_id']):r for r in read(CAP)};align={int(r['frame']):r for r in read(ALIGN)}
 gt=read(GT);gt_t=np.array([float(r['header_s']) for r in gt]);gt_xyz=np.array([[float(r[k]) for k in 'xyz'] for r in gt]);results=[]
 for event in EVENTS:
  row=caps[event];frame=int(row['physical_frame_id']);src=impl.read_pcd_xyz(row['source_file']);target=impl.read_pcd_xyz(row['map_file'])
  seedp,seedR=pose(row,'seed_');matchp,matchR=pose(row,'match_');world=src@seedR.T+seedp;phase_rows=[];term=[]
  for name,phase in PHASES.items():
   ph=np.asarray(phase);lo=np.floor((world.min(0)-MARGIN)/H)*H+ph;hi=np.ceil((world.max(0)+MARGIN)/H)*H+ph
   t=time.perf_counter();field=impl.UDF(target,lo,hi,H);bms=(time.perf_counter()-t)*1000
   fixed={'seed':score(field,src,seedp,seedR),'ndt_match':score(field,src,matchp,matchR)};opt=optimize(src,field,seedp,seedR)
   term.append(np.array(opt['pose_xyz']));phase_rows.append({'phase':name,'phase_m':list(phase),'field_build_ms':bms,'shape':field.shape.tolist(),'fixed_pose':fixed,'align':opt})
  ts=int(row['header_ns'])*1e-9;j=int(np.searchsorted(gt_t,ts));gp=None
  if 0<j<len(gt_t):
   a=(ts-gt_t[j-1])/(gt_t[j]-gt_t[j-1]);gp=((1-a)*gt_xyz[j-1]+a*gt_xyz[j]).tolist()
  sp=np.array(term)
  results.append({'event_id':event,'frame':frame,'header_ns':row['header_ns'],'source_sha256':sha(row['source_file']),'map_sha256':sha(row['map_file']),'source_file':row['source_file'],'map_file':row['map_file'],'gt_position_xyz_interpolated_m':gp,'gt_yaw':'UNAVAILABLE_IN_POSITION_ONLY_TABLE','ndt_match_xyz':matchp.tolist(),'ndt_match_quaternion_xyzw':[float(row['match_q'+k]) for k in 'xyzw'],'historical_ndt_row':align.get(frame),'phases':phase_rows,'max_phase_terminal_xy_spread_m':float(np.max(np.linalg.norm(sp[:,None,:2]-sp[None,:,:2],axis=2))),'max_phase_terminal_xyz_spread_m':float(np.max(np.linalg.norm(sp[:,None,:]-sp[None,:,:],axis=2)))})
 out={'study':'T8 frozen physical inputs; only distance lattice origin phase changes; GT used only for posthoc position context','preselected_event_ids':list(EVENTS),'spacing_m':H,'truncation_m':DMAX,'margin_m':MARGIN.tolist(),'phase_definitions_m':PHASES,'udf_sha256':sha(FA1/'historical_audit/udf_field_impl_snapshot.py'),'optimizer_sha256':sha(FA1/'udf_phase/registration.py'),'capture_index_sha256':sha(CAP),'capture_index_sha256':sha(CAP),'optimizer_script_sha256':sha(SCRIPT),'results':results}
 p=OUT/'t8_grid_phase_sentinel_results.json';p.write_text(json.dumps(out,indent=2))
 with (OUT/'t8_grid_phase_results.csv').open('w',newline='') as f:
  cols=['event_id','frame','phase','terminal_x','terminal_y','terminal_z','iterations','success','status','cost','seed_gradient_xyz','match_gradient_xyz'];w=csv.DictWriter(f,fieldnames=cols);w.writeheader()
  for r in results:
   for x in r['phases']:w.writerow({'event_id':r['event_id'],'frame':r['frame'],'phase':x['phase'],'terminal_x':x['align']['pose_xyz'][0],'terminal_y':x['align']['pose_xyz'][1],'terminal_z':x['align']['pose_xyz'][2],'iterations':x['align']['iterations'],'success':x['align']['success'],'status':x['align']['status'],'cost':x['align']['cost_mean_huber_m2'],'seed_gradient_xyz':json.dumps(x['fixed_pose']['seed']['gradient_translation']),'match_gradient_xyz':json.dumps(x['fixed_pose']['ndt_match']['gradient_translation'])})
 print(json.dumps({'out':str(p),'spreads':[(r['event_id'],r['max_phase_terminal_xy_spread_m'],r['max_phase_terminal_xyz_spread_m']) for r in results]},indent=2))
if __name__=='__main__':main()
