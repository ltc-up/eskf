#!/usr/bin/env python3
"""Strictly audit and summarize FA9 Map-A/Map-B frozen-input probes.

Every manifest row is emitted. Missing, duplicate, failed, unsupported, or
identity-mismatched arms are retained as explicit statuses and excluded only
from the separately labeled qualified-pair statistics.
"""
import argparse, csv, hashlib, json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation, Slerp


def read_csv(path):
    with Path(path).open(newline='') as f:
        return list(csv.DictReader(f))


def sha256(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for block in iter(lambda:f.read(1024*1024),b''): h.update(block)
    return h.hexdigest()


def duplicate_values(rows, key):
    vals=[str(r.get(key,'')) for r in rows]
    return sorted({v for v in vals if vals.count(v)>1})


class GT:
    def __init__(self, rows):
        self.t=np.asarray([int(r['header_ns']) for r in rows],np.int64)
        self.p=np.asarray([[float(r[k]) for k in ('x','y','z')] for r in rows])
        self.r=Rotation.from_quat([[float(r[k]) for k in ('qx','qy','qz','qw')] for r in rows])
        self.s=Slerp(self.t.astype(float),self.r)
    def at(self,t):
        if t < self.t[0] or t > self.t[-1]: raise ValueError(f'GT extrapolation requested at {t}')
        j=int(np.clip(np.searchsorted(self.t,t),1,len(self.t)-1)); u=(t-self.t[j-1])/(self.t[j]-self.t[j-1])
        return self.p[j-1]*(1-u)+self.p[j]*u,self.s([float(t)])[0]


def pose_error(pose,gp,gr):
    p=np.asarray(pose['xyz'],float); q=Rotation.from_quat(pose['qxyzw'])
    d=p-gp; forward=gr.apply([1.,0.,0.]); forward[2]=0.; forward/=np.linalg.norm(forward)
    left=np.array([-forward[1],forward[0],0.])
    dyaw=(gr.inv()*q).as_euler('xyz')[2]
    return {'world_dx_m':float(d[0]),'world_dy_m':float(d[1]),'world_dz_m':float(d[2]),
            'lateral_m':float(d@left),'longitudinal_m':float(d@forward),
            'xy_m':float(np.linalg.norm(d[:2])),'yaw_deg':float(np.degrees(dyaw))}


def summarize(x):
    x=np.asarray(x,float)
    if not len(x): return {'n':0,'p50':None,'p95':None,'rmse':None}
    return {'n':int(len(x)),'p50':float(np.median(x)),'p95':float(np.percentile(x,95)),
            'rmse':float(np.sqrt(np.mean(x*x)))}


def index_records(rows, key):
    by={}; dups=set()
    for r in rows:
        k=str(r.get(key,''))
        if k in by: dups.add(k)
        else: by[k]=r
    return by, sorted(dups)


def main():
    ap=argparse.ArgumentParser(); ap.add_argument('--manifest',type=Path,required=True)
    ap.add_argument('--mapa',type=Path,required=True); ap.add_argument('--mapb',type=Path,required=True)
    ap.add_argument('--gt',type=Path,required=True); ap.add_argument('--outdir',type=Path,required=True)
    ap.add_argument('--bin-m',type=float,default=50.); a=ap.parse_args(); a.outdir.mkdir(parents=True,exist_ok=True)
    manifest=read_csv(a.manifest); aa_all=json.loads(a.mapa.read_text()); bb_all=json.loads(a.mapb.read_text())
    # Accept either arm-specific result files or the combined raw-probe file.
    aa_raw=[r for r in aa_all if r.get('arm')=='MapA'] or aa_all
    bb_raw=[r for r in bb_all if r.get('arm')=='MapB'] or bb_all
    aa,dupa=index_records(aa_raw,'label'); bb,dupb=index_records(bb_raw,'label'); mm,dupm=index_records(manifest,'label')
    gt=GT(read_csv(a.gt)); labels=[str(r.get('label','')) for r in manifest]
    source_paths=sorted({str(Path(r['source_pcd']).resolve()) for r in manifest if r.get('source_pcd')})
    source_audit=[]; source_digest={}
    for p in source_paths:
        exists=Path(p).is_file(); digest=sha256(p) if exists else None; source_digest[p]=digest
        source_audit.append({'source_pcd':p,'exists':exists,'sha256':digest})
    with (a.outdir/'source_identity_audit.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=['source_pcd','exists','sha256']);w.writeheader();w.writerows(source_audit)
    rows=[]; paired=[]; outcomes={}
    for mr in manifest:
        label=str(mr.get('label','')); x=aa.get(label); y=bb.get(label)
        reasons=[]
        if label in dupa or label in dupb or label in dupm: reasons.append('DUPLICATE_LABEL')
        if x is None: reasons.append('MAPA_RESULT_MISSING')
        if y is None: reasons.append('MAPB_RESULT_MISSING')
        if x and int(x.get('header_ns',-1))!=int(mr['header_ns']): reasons.append('MAPA_HEADER_MISMATCH')
        if y and int(y.get('header_ns',-1))!=int(mr['header_ns']): reasons.append('MAPB_HEADER_MISMATCH')
        if x and y and (int(x.get('header_ns',-1))!=int(y.get('header_ns',-2))): reasons.append('ARM_HEADER_MISMATCH')
        if x and y and int(x.get('source_n_input',-1))!=int(y.get('source_n_input',-2)): reasons.append('SOURCE_COUNT_MISMATCH')
        for arm,z in [('MapA',x),('MapB',y)]:
            if z:
                if z.get('status')!='VALID_PROBE': reasons.append(f'{arm}_{z.get("status","UNKNOWN_STATUS")}')
                if not bool(z.get('converged')): reasons.append(f'{arm}_NOT_CONVERGED')
                if int(z.get('iterations') or 0)<=0: reasons.append(f'{arm}_ZERO_ITERATIONS')
                if float(z.get('coverage_fraction') or 0)<=0: reasons.append(f'{arm}_NO_SUPPORT')
                if not z.get('final_pose'): reasons.append(f'{arm}_NO_FINAL_POSE')
        if x and y and x.get('seed_pose')!=y.get('seed_pose'): reasons.append('ARM_SEED_POSE_MISMATCH')
        sp=str(Path(mr['source_pcd']).resolve()) if mr.get('source_pcd') else ''
        if not source_digest.get(sp): reasons.append('SOURCE_FILE_MISSING')
        qstatus='QUALIFIED_PAIR' if not reasons else '|'.join(sorted(set(reasons)))
        row={'label':label,'header_ns':int(mr['header_ns']),'observation_id':mr.get('observation_id'),
             'source_pcd':sp,'source_sha256':source_digest.get(sp),'seed_header_ns':mr.get('seed_header_ns'),
             'seed_to_scan_ms':mr.get('seed_to_scan_ms'),'status':qstatus}
        if x and y and not any(s.endswith('HEADER_MISMATCH') or s=='SOURCE_COUNT_MISMATCH' for s in reasons):
            try:
                gp,gr=gt.at(int(mr['header_ns'])); ex=pose_error(x['final_pose'],gp,gr); ey=pose_error(y['final_pose'],gp,gr)
                for prefix,e in [('mapA',ex),('mapB',ey)]:
                    for k,v in e.items(): row[f'{prefix}_{k}']=v
                row['lateral_signed_gain_m']=ex['lateral_m']-ey['lateral_m']
                row['lateral_abs_gain_m']=abs(ex['lateral_m'])-abs(ey['lateral_m'])
                row['longitudinal_signed_gain_m']=ex['longitudinal_m']-ey['longitudinal_m']
                row['longitudinal_abs_gain_m']=abs(ex['longitudinal_m'])-abs(ey['longitudinal_m'])
                row['xy_abs_gain_m']=ex['xy_m']-ey['xy_m']; row['yaw_abs_gain_deg']=abs(ex['yaw_deg'])-abs(ey['yaw_deg'])
            except Exception as e: reasons.append('GT_EVALUATION_ERROR:'+str(e)); row['status']='|'.join(sorted(set(reasons)))
        for arm,z in [('mapA',x),('mapB',y)]:
            row[f'{arm}_iterations']=z.get('iterations') if z else None
            row[f'{arm}_coverage_fraction']=z.get('coverage_fraction') if z else None
            row[f'{arm}_score']=z.get('score') if z else None
        if row['status']=='QUALIFIED_PAIR': paired.append(row)
        rows.append(row); outcomes[row['status']]=outcomes.get(row['status'],0)+1
    with (a.outdir/'all_frames.csv').open('w',newline='') as f:
        fields=list(dict.fromkeys(k for r in rows for k in r)); w=csv.DictWriter(f,fieldnames=fields);w.writeheader();w.writerows(rows)
    expected=set(labels); resultA=set(aa); resultB=set(bb)
    summary={'manifest_rows':len(manifest),'manifest_unique_labels':len(expected),'mapA_result_rows':len(aa_raw),
      'mapB_result_rows':len(bb_raw),'duplicate_manifest_labels':dupm,'duplicate_mapA_labels':dupa,'duplicate_mapB_labels':dupb,
      'missing_mapA_labels':sorted(expected-resultA),'extra_mapA_labels':sorted(resultA-expected),
      'missing_mapB_labels':sorted(expected-resultB),'extra_mapB_labels':sorted(resultB-expected),
      'unique_header_count':len({str(r.get('header_ns')) for r in manifest}),
      'unique_observation_id_count':len({str(r.get('observation_id')) for r in manifest}),
      'per_status_counts':outcomes,'qualified_paired_frames':len(paired),'source_files':len(source_paths),
      'source_files_missing':sum(not r['exists'] for r in source_audit),'paired_statistics':{
      'lateral_signed_gain_m':summarize([r['lateral_signed_gain_m'] for r in paired]),
      'lateral_abs_gain_m':summarize([r['lateral_abs_gain_m'] for r in paired]),
      'xy_abs_gain_m':summarize([r['xy_abs_gain_m'] for r in paired]),
      'longitudinal_abs_gain_m':summarize([r['longitudinal_abs_gain_m'] for r in paired]),
      'yaw_abs_gain_deg':summarize([r['yaw_abs_gain_deg'] for r in paired]),
      'mapA_lateral_signed':summarize([r['mapA_lateral_m'] for r in paired]),
      'mapB_lateral_signed':summarize([r['mapB_lateral_m'] for r in paired])}}
    (a.outdir/'qualification_audit.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))
    if dupa or dupb or dupm or resultA!=expected or resultB!=expected: raise SystemExit('FA9 identity audit failed; see qualification_audit.json; no missing records were silently dropped')

if __name__=='__main__': main()
