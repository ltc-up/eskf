#!/usr/bin/env python3
"""Audit FA9 Map-A/Map-B frozen probe identity without dropping failures."""
import argparse, csv, json
from collections import Counter
from pathlib import Path

def rows(path):
    with open(path, newline='') as f: return list(csv.DictReader(f))

def counts(values): return {k:int(v) for k,v in Counter(values).items()}

def main():
    p=argparse.ArgumentParser(); p.add_argument('--manifest',required=True); p.add_argument('--probes',required=True); p.add_argument('--out',required=True); a=p.parse_args()
    manifest=rows(a.manifest); probes=json.load(open(a.probes)); out=Path(a.out); out.mkdir(parents=True,exist_ok=True)
    ids=lambda r:(str(r.get('label','')),str(r.get('header_ns','')),str(r.get('observation_id','')))
    by={}; duplicates=[]
    for r in probes:
        key=(str(r.get('label','')),str(r.get('arm','')))
        if key in by: duplicates.append(key)
        else: by[key]=r
    seen=set(); result=[]
    for m in manifest:
        label=str(m['label']); seen.add(label)
        arms={arm:by.get((label,arm)) for arm in ('MapA','MapB')}
        reasons=[]
        for arm,r in arms.items():
            if r is None: reasons.append(f'{arm}_MISSING')
            else:
                if str(r.get('header_ns'))!=str(m.get('header_ns')): reasons.append(f'{arm}_HEADER_MISMATCH')
                if r.get('status')!='VALID_PROBE': reasons.append(f'{arm}_{r.get("status","UNKNOWN")}')
                if not r.get('converged'): reasons.append(f'{arm}_NOT_CONVERGED')
                if not r.get('final_pose'): reasons.append(f'{arm}_NO_POSE')
        x,y=arms['MapA'],arms['MapB']
        if x and y and x.get('seed_pose')!=y.get('seed_pose'): reasons.append('SEED_MISMATCH')
        if x and y and x.get('source_n_input')!=y.get('source_n_input'): reasons.append('SOURCE_COUNT_MISMATCH')
        result.append({'label':label,'header_ns':m.get('header_ns'),'observation_id':m.get('observation_id'),
          'source_pcd':m.get('source_pcd'),'source_sha256_manifest':m.get('source_sha256',''),
          'mapA_status':x.get('status') if x else 'MISSING','mapB_status':y.get('status') if y else 'MISSING',
          'mapA_iterations':x.get('iterations') if x else '', 'mapB_iterations':y.get('iterations') if y else '',
          'qualification':'QUALIFIED_PAIR' if not reasons else '|'.join(sorted(set(reasons)))})
    fields=list(dict.fromkeys(k for r in result for k in r))
    with open(out/'pair_audit.csv','w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=fields); w.writeheader(); w.writerows(result)
    manifest_labels=[str(x['label']) for x in manifest]
    report={'manifest_rows':len(manifest),'manifest_unique_label_count':len(set(manifest_labels)),
      'duplicate_manifest_labels':sorted(k for k,v in Counter(manifest_labels).items() if v>1),
      'unique_headers':len({str(x.get('header_ns')) for x in manifest}),
      'unique_observation_ids':len({str(x.get('observation_id')) for x in manifest}),
      'probe_rows':len(probes),'probe_arms':counts(r.get('arm','') for r in probes),
      'duplicate_label_arm':duplicates,
      'missing_probe_keys':sorted((label,arm) for label in set(manifest_labels) for arm in ('MapA','MapB') if (label,arm) not in by),
      'extra_probe_keys':sorted(k for k in by if k[0] not in set(manifest_labels)),
      'pair_status':counts(r['qualification'] for r in result),
      'manifest_mapA_mapB_membership_match':not duplicates and all(r['qualification']=='QUALIFIED_PAIR' for r in result)}
    (out/'fa9_identity_audit.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps(report,indent=2))

if __name__=='__main__': main()
