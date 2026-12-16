#!/usr/bin/env python3
import argparse,csv,json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

class GTTable:
 def __init__(self,rows):
  self.ns=np.asarray([int(r['header_ns']) for r in rows],np.int64)
  self.p=np.asarray([[float(r[k]) for k in ('x','y','z')] for r in rows])
  self.rot=Rotation.from_quat([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in rows])
  self.slerp=Slerp(self.ns.astype(float),self.rot)
 def at(self,t):
  j=int(np.clip(np.searchsorted(self.ns,t),1,len(self.ns)-1));u=(t-self.ns[j-1])/(self.ns[j]-self.ns[j-1])
  return self.p[j-1]*(1-u)+self.p[j]*u,self.slerp([float(t)])[0]
def err(p,q,gp,gr):
 d=np.asarray(p)-gp;f=gr.apply([1.,0,0]);f[2]=0;f/=np.linalg.norm(f);left=np.array([-f[1],f[0],0]);de=gr.inv()*Rotation.from_quat(q);return {'lateral_m':float(d@left),'longitudinal_m':float(d@f),'xy_m':float(np.linalg.norm(d[:2])),'z_m':float(d[2]),'yaw_deg':float(np.degrees(de.as_euler('xyz')[2]))}
def readcsv(p):return list(csv.DictReader(Path(p).open()))
def main():
 a=argparse.ArgumentParser();a.add_argument('--probe',required=True,type=Path);a.add_argument('--manifest',required=True,type=Path);a.add_argument('--gt',required=True,type=Path);a.add_argument('--out',required=True,type=Path);x=a.parse_args();pro=json.loads(x.probe.read_text());man={r['label']:r for r in readcsv(x.manifest)};gt=GTTable(readcsv(x.gt));out=[]
 for z in pro:
  r=man.get(z['label']);
  if not r or z.get('status')!='VALID_PROBE':continue
  gp,gr=gt.at(int(r['header_ns']));recp=[float(r[k]) for k in ('match_x','match_y','match_z')];recq=[float(r[k]) for k in ('match_qx','match_qy','match_qz','match_qw')];re=z['final_pose'];fp=re['xyz'];fq=re['qxyzw'];recerr=err(recp,recq,gp,gr);finalerr=err(fp,fq,gp,gr);delta=err(fp,fq,np.asarray(recp),Rotation.from_quat(recq));
  out.append({'label':z['label'],'arm':z['arm'],'header_ns':z['header_ns'],'converged_flag':z['converged'],'iterations':z['iterations'],'native_cells':z['native_cells'],'target_points':z['target_n'],'source_points':z['source_n_input'],'coverage_fraction':z['coverage_fraction'],'pairs':z['pairs'],'score':z['score'],'recorded_ndt_error':recerr,'replay_error':finalerr,'replay_minus_recorded_pose_error':delta,'replay_to_recorded_xy_m':float(np.linalg.norm((np.asarray(fp)-np.asarray(recp))[:2])),'replay_to_recorded_position_m':float(np.linalg.norm(np.asarray(fp)-np.asarray(recp))),'replay_to_recorded_yaw_deg':float(np.degrees((Rotation.from_quat(fq).inv()*Rotation.from_quat(recq)).magnitude()))})
 x.out.parent.mkdir(parents=True,exist_ok=True);x.out.write_text(json.dumps(out,indent=2)+'\n');
 summary={'rows':len(out),'arms':{},'mapA_replay_error_vs_recorded_pose':{}}
 for arm in sorted(set(z['arm'] for z in out)):
  rr=[z for z in out if z['arm']==arm];valid=[z for z in rr if z['iterations']>0 and z['coverage_fraction']>0];conv=[z for z in rr if z['converged_flag'] and z['iterations']>0 and z['coverage_fraction']>0];summary['arms'][arm]={'frames':len(rr),'all_endpoint_xy_p50_m':float(np.median([z['replay_error']['xy_m'] for z in rr])),'all_endpoint_xy_p95_m':float(np.percentile([z['replay_error']['xy_m'] for z in rr],95)),'all_endpoint_lateral_abs_p50_m':float(np.median([abs(z['replay_error']['lateral_m']) for z in rr])),'all_endpoint_lateral_abs_p95_m':float(np.percentile([abs(z['replay_error']['lateral_m']) for z in rr],95)),'nonzero_support_frames':len(valid),'converged_supported_frames':len(conv),'frames_zero_support':sum(z['coverage_fraction']==0 for z in rr),'median_xy_error_m_all_endpoints':float(np.median([z['replay_error']['xy_m'] for z in rr])),'median_lateral_error_m_signed':float(np.median([z['replay_error']['lateral_m'] for z in rr])),'median_lateral_abs_error_m':float(np.median([abs(z['replay_error']['lateral_m']) for z in rr])),'median_yaw_abs_deg':float(np.median([abs(z['replay_error']['yaw_deg']) for z in rr]))}
 mm=[z for z in out if z['arm']=='MapA']
 summary['mapA_replay_error_vs_recorded_pose']=({'xy_p50_cm':float(np.median([z['replay_to_recorded_xy_m'] for z in mm])*100),'xy_max_cm':float(np.max([z['replay_to_recorded_xy_m'] for z in mm])*100),'yaw_abs_p50_deg':float(np.median([abs(z['replay_to_recorded_yaw_deg']) for z in mm]))} if mm else None)
 x.out.with_suffix('.summary.json').write_text(json.dumps(summary,indent=2)+'\n');print(json.dumps(summary,indent=2))
if __name__=='__main__':main()
