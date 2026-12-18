#!/usr/bin/env python3
"""Export exact E1 fused PointCloud2 CDR to research PCD, with input manifest."""
import csv,hashlib,json,sys
from pathlib import Path
import numpy as np
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import PointCloud2
E=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10')
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm6_input_chain_2026-12-11')
SENTINEL={470,475,838,843,1165,1170,1907,1911}
def sha(p):
 h=hashlib.sha256()
 with open(p,'rb') as f:
  for b in iter(lambda:f.read(1<<20),b''):h.update(b)
 return h.hexdigest()
def main():
 OUT.mkdir(parents=True,exist_ok=True);dest=OUT/'fused_pcd';dest.mkdir(exist_ok=True)
 cap=list(csv.DictReader(open(E/'eskf_ndt_omp_unified_gt/capture/capture_index_precise.csv')));manifest=[]
 gt={int(r['frame']):int(r['window']) for r in csv.DictReader(open(E/'analysis/gt_pairs.csv'))}
 ids={int(r['physical_frame_id']) for r in cap if gt[int(r['physical_frame_id'])] in (1,2,4,6)} if len(sys.argv)>1 and sys.argv[1]=='full' else SENTINEL
 for r in cap:
  fid=int(r['physical_frame_id'])
  if fid not in ids:continue
  msg=deserialize_message(Path(r['scan_file']).read_bytes(),PointCloud2)
  fields={f.name:f.offset for f in msg.fields}
  if not all(k in fields for k in ('x','y','z','intensity')):raise ValueError(fields)
  n=msg.width*msg.height;raw=np.frombuffer(msg.data,dtype=np.uint8).reshape(n,msg.point_step)
  pts=np.column_stack([np.ndarray(n,dtype='<f4',buffer=msg.data,offset=fields[k],strides=(msg.point_step,)) for k in ('x','y','z','intensity')]).astype('<f4')
  if not np.isfinite(pts[:,:3]).all():raise ValueError('nonfinite points')
  p=dest/f'fused_{fid}.pcd'
  with open(p,'wb') as f:
   f.write(f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n'.encode());f.write(pts.tobytes())
  z={k:r[k] for k in ('event_id','physical_frame_id','header_ns','seed_x','seed_y','seed_z','seed_qx','seed_qy','seed_qz','seed_qw','match_x','match_y','match_z','match_qx','match_qy','match_qz','match_qw','source_file','map_file','scan_file','map_hash_fnv64','source_hash_fnv64')}
  z.update(fused_pcd=str(p),fused_points=n,fused_sha256=sha(p),scan_cdr_sha256=sha(r['scan_file']),source_sha256=sha(r['source_file']),map_sha256=sha(r['map_file']),fields=json.dumps(fields),point_step=msg.point_step,frame_id=msg.header.frame_id)
  manifest.append(z);print(fid,n,fields,flush=True)
 assert len(manifest)==len(ids)
 with open(OUT/('full_manifest.csv' if len(sys.argv)>1 and sys.argv[1]=='full' else 'sentinel_manifest.csv'),'w',newline='') as f:
  w=csv.DictWriter(f,fieldnames=list(manifest[0]));w.writeheader();w.writerows(manifest)
if __name__=='__main__':main()
