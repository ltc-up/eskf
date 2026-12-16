#!/usr/bin/env python3
import argparse,csv,json,subprocess
from pathlib import Path

def main():
 p=argparse.ArgumentParser();p.add_argument('--manifest',type=Path,required=True);p.add_argument('--map-dir',type=Path,required=True);p.add_argument('--source-dir',type=Path,required=True);p.add_argument('--probe',type=Path,required=True);p.add_argument('--out',type=Path,required=True);p.add_argument('--arms',nargs='+',choices=['MapA','MapB'],default=['MapA','MapB']);a=p.parse_args();rows=list(csv.DictReader(a.manifest.open()));out=[];oid=0
 for r in rows:
  label=r['label'].replace('.','_');source=a.source_dir/f"source08_cap_{label}.pcd"
  if not source.exists():out.append({'label':r['label'],'arm':'BOTH','status':'NOT_RUN_SOURCE_MISSING'});continue
  for arm in a.arms:
   target=a.map_dir/f"map{arm[-1]}_roi_{label}.pcd"
   if not target.exists() or target.stat().st_size<500:out.append({'label':r['label'],'arm':arm,'status':'NOT_RUN_EMPTY_MAP_ROI'});continue
   oid+=1;dest=a.out.parent/f"probe_{oid}_{label}_{arm}.json"
   args=[str(a.probe),str(target),str(source),str(dest),r['seed_x'],r['seed_y'],r['seed_z'],r['seed_qx'],r['seed_qy'],r['seed_qz'],r['seed_qw'],str(oid),'summary']
   cp=subprocess.run(args,capture_output=True,text=True)
   if cp.returncode!=0 or not dest.exists():out.append({'label':r['label'],'arm':arm,'status':'PROBE_FAILED','returncode':cp.returncode,'stderr':cp.stderr[-1000:]});continue
   d=json.loads(dest.read_text());pose=d.get('native_pose',{});seed=d.get('seed_pose',{});rowsize=d.get('source_n')
   rec={'label':r['label'],'arm':arm,'status':'VALID_PROBE','header_ns':int(r['header_ns']),'source_n_input':rowsize,'target_n':d.get('target_n'),'native_cells':d.get('native_cells'),'converged':d.get('converged'),'iterations':d.get('iterations'),'fitness':d.get('fitness'),'score':d.get('score'),'coverage_fraction':d.get('support',{}).get('coverage_fraction'),'pairs':d.get('support',{}).get('pairs'),'final_pose':pose,'seed_pose':seed}
   match_keys=['match_x','match_y','match_z','match_qx','match_qy','match_qz','match_qw']
   if all(k in r and r[k] not in ('',None) for k in match_keys): rec['recorded_match']={k:float(r[k]) for k in match_keys}
   if r.get('seed_to_scan_ms') not in ('',None): rec['recorded_seed_gap_ms']=float(r['seed_to_scan_ms'])
   if r.get('recorded_fitness') not in ('',None): rec['recorded_fitness']=float(r['recorded_fitness'])
   out.append(rec)
 a.out.parent.mkdir(parents=True,exist_ok=True);a.out.write_text(json.dumps(out,indent=2,allow_nan=False)+'\n');print(json.dumps({'rows':len(out),'valid':sum(x.get('status')=='VALID_PROBE' for x in out),'not_run':sum(x.get('status')!='VALID_PROBE' for x in out),'output':str(a.out)},indent=2))
if __name__=='__main__':main()
