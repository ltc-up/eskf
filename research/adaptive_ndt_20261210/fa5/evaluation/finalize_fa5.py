#!/usr/bin/env python3
"""Derive every reported experimental number from immutable structured data."""
import csv,hashlib,json,statistics
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[4]
OUT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14')
R=OUT/'results'

def median(v):return float(statistics.median(v))
def window(e):
    if e['dataset']=='T8':return 'T8'
    return 'E1-'+str(int(str(e['event_id']).split('_')[-1])//10)
def sha(p):
    h=hashlib.sha256()
    with open(p,'rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()

def main():
    raw=json.loads((R/'candidate_alignments.json').read_text())
    stalls=json.loads((R/'fa4_stall_gradient_audit.json').read_text())['rows']
    synth=json.loads((R/'synthetic_gate1.json').read_text())
    maps=json.loads((R/'map_expression_diagnostic.json').read_text())['rows']
    repair=json.loads((R/'sparse_repair_exploratory.json').read_text())['rows']
    events=raw['events']
    methods={}
    for arm in ('G0','G1','G2','G3'):
        vals=[];converged=[];support=[];times=[];lat=[];xy=[];yaw=[];windows=set();worse5=0;better5=0
        for e in events:
            f=e['fits'][arm];n=e['N0'];v=abs(n['gt_error']['lateral_m'])-abs(f['gt_error']['lateral_m'])
            vals.append(v);converged.append(f['converged']);support.append(f['supported']/e['source_n']);times.append(f['elapsed_ms'])
            lat.append(abs(f['gt_error']['lateral_m']));xy.append(f['gt_error']['xy_m']);yaw.append(abs(f['gt_error']['yaw_deg']))
            if v>=.01:windows.add(window(e))
            worse5+=v<=-.05;better5+=v>=.05
        qualifies=bool(synth['gate1_pass'] and all(converged) and median(vals)>=.01 and len(windows)>=2 and worse5==0)
        methods[arm]={'converged':sum(converged),'frames':len(events),
            'paired_median_lateral_improvement_m':median(vals),'lateral_improvement_ge_1cm_windows':sorted(windows),
            'lateral_improvement_ge_5cm':better5,'lateral_worsening_ge_5cm':worse5,
            'median_supported_fraction':median(support),'min_supported_fraction':min(support),
            'median_lateral_abs_m':median(lat),'median_xy_m':median(xy),'median_abs_yaw_deg':median(yaw),
            'median_align_ms_python':median(times),'seven_frame_gate':qualifies}
    n0={'converged':sum(e['N0']['converged'] for e in events),'frames':len(events),
        'median_lateral_abs_m':median([abs(e['N0']['gt_error']['lateral_m']) for e in events]),
        'median_xy_m':median([e['N0']['gt_error']['xy_m'] for e in events]),
        'median_abs_yaw_deg':median([abs(e['N0']['gt_error']['yaw_deg']) for e in events])}
    rsummary={'converged':sum(x['fit']['converged'] for x in repair),'frames':len(repair),
       'paired_median_lateral_improvement_m':median([abs(e['N0']['gt_error']['lateral_m'])-
          abs(next(x for x in repair if x['dataset']==e['dataset'] and x['frame']==e['frame'])['fit']['gt_error']['lateral_m']) for e in events]),
       'point_used_fraction_median':median([x['fit']['point_used']/next(e['source_n'] for e in events if e['dataset']==x['dataset'] and e['frame']==x['frame']) for x in repair])}
    map_summary=[]
    for e in maps:
        row={'dataset':e['dataset'],'frame':e['frame'],'representations':[]}
        for m in e['representations']:
            row['representations'].append({'name':m['representation'],'map_points':m['map_points'],
             'components':m['components'],'component_build_ms':m['component_build_ms'],
             'field_storage_mb':m['field_storage_bytes']/1e6,
             'native_parent_fraction':m['native_parent_fraction'],
             'seed_supported_G1':next(q['supported'] for q in m['fixed_pose_queries'] if q['pose']=='seed' and q['arm']=='G1'),
             'seed_query_ms_G1':next(q['query_ms'] for q in m['fixed_pose_queries'] if q['pose']=='seed' and q['arm']=='G1'),
             'aligns':{x['arm']:{'status':x['fit']['status'],'converged':x['fit']['converged'],
               'lateral_abs_m':abs(x['fit']['gt_error']['lateral_m']),'xy_m':x['fit']['gt_error']['xy_m']} for x in m['aligns']}})
        map_summary.append(row)
    gate={'classification':'VALID_NEGATIVE_FOR_THIS_IMPLEMENTATION_ON_SEVEN_FROZEN_FRAMES',
      'native_N0':n0,'synthetic_gate1':synth['gate1_pass'],'methods':methods,
      'any_pre_registered_candidate_advanced':any(v['seven_frame_gate'] for v in methods.values()),
      'G3S_exploratory_not_pre_registered':rsummary,
      'fa4_stall_negative_gradient_cosines':sum(x['gradient_cosine']<0 for x in stalls),
      'fa4_stall_count':len(stalls),'fa4_stall_central_fd_membership_unstable_axes':sum(not b for x in stalls for b in x['fd_same_direct7_membership_by_axis']),
      'map_expression_diagnostic':map_summary,
      'continuous_E1_69':'NOT_RUN_GATE','continuous_T8_89':'NOT_RUN_GATE',
      'G4_high_density_full_candidate':'NOT_RUN_GATE',
      'independent_bend':'NOT_RUN_GATE','missing_points':'NOT_RUN_GATE',
      'CUDA_ESKF':'NOT_RUN_GATE'}
    (OUT/'gate_results.json').write_text(json.dumps(gate,indent=2,allow_nan=False)+'\n')
    (OUT/'solver_qualification.md').write_text(solver_text(events,methods,stalls))
    (OUT/'negative_results.md').write_text(negative_text(methods,rsummary))
    (OUT/'REPORT.md').write_text(report_text(gate,events))
    for name,rel in [('historical_audit.md','historical_audit/historical_audit.md'),
                     ('literature_review.md','literature_review.md'),
                     ('source_audit.md','source_audit.md'),
                     ('candidate_math_final.md','candidate_math.md')]:
        (OUT/name).write_text((ROOT/'research/adaptive_ndt_20261210/fa5'/rel).read_text())
    manifest={'phase':'FA5','base_commit':'5be5127d82fee313a5043251630683490ef4ed34',
      'branch':'codex/fa5-continuous-geometric-field',
      'pre_registered_plan_sha256':sha(OUT/'plan.md'),
      'pre_registered_math_sha256':sha(OUT/'candidate_math.md'),
      'fa3_frozen_input_manifest_sha256':raw['source_fa3_manifest_sha256'],
      'raw_map_sha256':{f"{x['dataset']}-{x['frame']}":next(y['raw_map_sha256'] for y in maps if y['dataset']==x['dataset'] and y['frame']==x['frame']) for x in maps},
      'real_events':[{'dataset':e['dataset'],'frame':e['frame'],'header_ns':e['header_ns'],
          'source_sha256':e['source_sha256'],'map_sha256':e['map_sha256'],
          'native_export_sha256':e['native_export_sha256']} for e in events],
      'research_source_sha256':{str(p.relative_to(ROOT)):sha(p) for p in sorted((ROOT/'research/adaptive_ndt_20261210/fa5').rglob('*')) if p.is_file() and '__pycache__' not in p.parts}}
    (OUT/'manifest.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    # A compact manifest without full PCD/MCAP copies; source archive inputs are checked by runner.
    entries=[]
    for p in sorted(OUT.rglob('*')):
        if p.is_file() and p.name!='SHA256SUMS':entries.append(f'{sha(p)}  {p.relative_to(OUT)}')
    (OUT/'SHA256SUMS').write_text('\n'.join(entries)+'\n')
    print(json.dumps({'N0':n0,'methods':methods,'repair':rsummary,'gate':gate['any_pre_registered_candidate_advanced']},indent=2))

def solver_text(events,methods,stalls):
    lines=['# Solver qualification','',
      'FA5 uses SciPy L-BFGS-B on the complete dynamic objective and its exact analytic gradient, in the FA3 scaled SE(3) chart. A 60-iteration limit, line-search abnormal termination or bound hit is not a qualified convergence even if a finite endpoint or small gradient is observed. All seven outputs, including failures, remain in `results/candidate_alignments.json`.','',
      '| Arm | Qualified / total | Median projected gradient | Limit or line-search failures |','|---|---:|---:|---|']
    for arm in methods:
        fits=[e['fits'][arm] for e in events]
        bad=[f"{e['dataset']}-{e['frame']}: {e['fits'][arm]['status']}" for e in events if not e['fits'][arm]['converged']]
        lines.append(f"| {arm} | {methods[arm]['converged']}/{methods[arm]['frames']} | {median([x['projected_gradient_inf'] for x in fits]):.3g} | {', '.join(bad) if bad else 'none'} |")
    lines+=['','FA4 final-stall full-versus-frozen dynamic objective diagnostics:','',
            '| Event | cosine | frozen gradient norm | full FD norm | full proposal cost change | DIRECT7 pair changes |','|---|---:|---:|---:|---:|---:|']
    for x in stalls:lines.append(f"| {x['dataset']}-{x['frame']} | {x['gradient_cosine']:.3f} | {x['frozen_gradient_norm']:.4g} | {x['full_gradient_norm']:.4g} | {x['actual_dynamic_change']:.4g} | {x['direct7_pair_identity_changes_at_full_proposal']} |")
    lines+=['','The one central-difference axis marked unstable in `results/fa4_stall_gradient_audit.json` crosses a DIRECT7 membership boundary; one-sided values are archived and central magnitude there is not treated as a smooth analytic-gradient test. Negative cosines at stable axes plus positive full proposal cost on rejected steps demonstrate the FA4 inner/outer direction mismatch for that implementation.']
    return '\n'.join(lines)+'\n'

def negative_text(methods,repair):
    lines=['# Negative results and qualification boundaries','',
      'These outcomes apply to the exact FA5 formulas and frozen seven-frame input, not to every continuous field.','']
    for arm,v in methods.items():
        lines.append(f"- {arm}: {v['converged']}/{v['frames']} qualified; median paired lateral improvement {v['paired_median_lateral_improvement_m']*100:+.2f} cm; ≥5 cm worsening {v['lateral_worsening_ge_5cm']}; median fully supported fraction {v['median_supported_fraction']:.1%}. Seven-frame gate {'passed' if v['seven_frame_gate'] else 'failed'}.")
    lines+=['',f"- G3S is a post-result semantic repair, not independent evidence: {repair['converged']}/{repair['frames']} qualified, median paired lateral improvement {repair['paired_median_lateral_improvement_m']*100:+.2f} cm.",
      '- G2 Gaussian guidance is absent for most local surface components because only a minority share a valid exported native Gaussian key; a fully NDT-supported continuous field has not been qualified.',
      '- G0/G1/G2 have weak reliable-plane coverage. A low objective with a large no-support fraction cannot be treated as stronger geometry evidence.',
      '- M1 dense same-map points increase fitted surface coverage on two preselected frames, but no repeatable improvement over native NDT was demonstrated. Those frames are diagnostic, not an independent map oracle.',
      '- No candidate passed the seven-frame mechanism gate; E1/T8 full normal sequences, independent bend, missing-data stress, production integration and CUDA remain NOT_RUN by pre-registered stop rule.']
    return '\n'.join(lines)+'\n'

def report_text(gate,events):
    m=gate['methods'];n=gate['native_N0']
    lines=['# FA5 NDT continuous geometry field: research result','',
      'Branch `codex/fa5-continuous-geometric-field`; starting commit `5be5127d82fee313a5043251630683490ef4ed34`. Seven real frozen FA3/FA4 inputs were aligned with unchanged Source, ROI, first-consumed Seed and same-Header GT; production code, maps, bag and ESKF settings were untouched. This is a development-screening result, not independent accuracy qualification.','',
      '## Gates and actual alignment','',
      f"Synthetic Gate 1: {'PASS' if gate['synthetic_gate1'] else 'FAIL'}; ideal coplanar value/tangential gradient and numerical derivatives are archived in `results/synthetic_gate1.json`. Native N0 qualified {n['converged']}/{n['frames']} with median |lateral| {n['median_lateral_abs_m']*100:.2f} cm. Positive paired improvement below means candidate reduced absolute lateral error against the *same-frame* N0.",'',
      '| Arm | Qualified | Paired median lateral improvement | ≥5 cm better / worse | Median supported | Seven-frame gate |','|---|---:|---:|---:|---:|---|']
    for arm,v in m.items():
        lines.append(f"| {arm} | {v['converged']}/{v['frames']} | {v['paired_median_lateral_improvement_m']*100:+.2f} cm | {v['lateral_improvement_ge_5cm']} / {v['lateral_worsening_ge_5cm']} | {v['median_supported_fraction']:.1%} | {'PASS' if v['seven_frame_gate'] else 'FAIL'} |")
    lines+=['','Cross-axis medians describe all seven outputs, including any optimizer failures, and are not a success-subset comparison.','',
            '| Arm | Median abs lateral | Median XY | Median abs Yaw |','|---|---:|---:|---:|',
            f"| N0 | {n['median_lateral_abs_m']*100:.2f} cm | {n['median_xy_m']*100:.2f} cm | {n['median_abs_yaw_deg']:.4f}° |"]
    for arm,v in m.items():
        lines.append(f"| {arm} | {v['median_lateral_abs_m']*100:.2f} cm | {v['median_xy_m']*100:.2f} cm | {v['median_abs_yaw_deg']:.4f}° |")
    lines+=['',f"No pre-registered candidate advanced: `{gate['any_pre_registered_candidate_advanced']}`. The seven frames were used to reject specific implementations and expose support/solver issues; no E1 69, T8 89, new bend or damage experiment was run. G3S corrected sparse fallback semantics after seeing G3 support attribution and is excluded from the gate: {gate['G3S_exploratory_not_pre_registered']['converged']}/{gate['G3S_exploratory_not_pre_registered']['frames']} qualified, median paired lateral improvement {gate['G3S_exploratory_not_pre_registered']['paired_median_lateral_improvement_m']*100:+.2f} cm.",
      '', '## FA4 failure mechanism and mathematical result','',
      f"At six actual H2-D final outer rejection poses, {gate['fa4_stall_negative_gradient_cosines']}/{gate['fa4_stall_count']} frozen gradients oppose full dynamic finite-difference gradients. {gate['fa4_stall_central_fd_membership_unstable_axes']} of their 36 finite-difference axes crosses a DIRECT7 boundary; one-sided results are archived. This demonstrates a real frozen-responsibility versus complete-objective direction mismatch in FA4; it does not alone establish the physical correctness of FA5 surfaces. FA5's normalized squared proxy includes spatial and Gaussian weight derivatives, exact finite-support radius search and separate physical-surface hypotheses. On ideal planes it has zero true-surface value and tangential gradient; two 2 cm-separated synthetic planes have a higher midpoint cost than either surface. This removes the tested voxel-center and plane-average artifacts, but finite fitted component quality and structure labels remain limiting.",
      '', '## Map representation and sparse fallback','',
      '| Frame / map | Map points | Components | Seed supported | Gaussian-parent fraction | G1 / G2 |','|---|---:|---:|---:|---:|---|']
    for row in gate['map_expression_diagnostic']:
        for rep in row['representations']:
            a=rep['aligns']
            lines.append(f"| {row['dataset']}-{row['frame']} {rep['name']} | {rep['map_points']} | {rep['components']} | {rep['seed_supported_G1']} | {rep['native_parent_fraction']:.1%} | {a['G1']['lateral_abs_m']*100:.2f} / {a['G2']['lateral_abs_m']*100:.2f} cm |")
    lines+=['',
      'M1 is the same physical `yas_north_0911.pcd` map before frozen ROI downsampling, cropped to the identical ROI bounds. Higher density increases component support, but the two preselected frames do not establish repeatable accuracy gain over N0. Online field query and full Python align timings are in the structured results; they are CPU research timings, not 20 Hz service qualification. The pre-registered G3 selected real-map-point constraints in many already supported regions, so it is not a clean FAR-like sparse-only ablation. G3S removes this semantic leak but remains exploratory and misses one qualified stop.',
      '', '## Uncertainty and decision','',
      'The native negative-score Hessian and FA5 geometric gradient outer products were evaluated on the seven frozen endpoints in `results/direction_information.json`, with rotation scaled by the source RMS lever arm. They describe local curvature/sensitivity, not calibrated position error covariance. Native fitness, NDT score, local rank and support cannot identify a wrong absolute branch by themselves. FA3/FA4 spatial block influence evidence remains a local sensitivity proxy. No value is inserted into ESKF R.',
      '', 'Decision: stop this exact FA5 geometry formula from continuous/production/CUDA expansion. The main current limitations are incomplete reliable surface support, sparse valid Gaussian parent coverage, and mixed actual accuracy despite numerical correctness; G1/G2 also each have one iteration-limit failure. A next phase would need a map representation that covers the real scan without inventing surfaces, a truly sparse-only fallback with independent validation, and a verified common continuous objective before CUDA or ESKF consideration. The mathematical same-plane/no-support properties are reusable; no independent precision benefit has been proved.','',
      '## Reproduction and provenance','',
      'Run `python3 -m unittest research.adaptive_ndt_20261210.fa5.tests.test_continuous_field -v`, then `python3 -m research.adaptive_ndt_20261210.fa5.synthetic.run_gate1`, `...evaluation.audit_fa4_stalls`, `...evaluation.run_frozen_sentinels`, `...evaluation.run_sparse_repair`, `...evaluation.run_map_expression_diagnostic`, `...evaluation.direction_information`, and finally `...evaluation.finalize_fa5` from the worktree root. Full paths and input SHA values are in `results/candidate_alignments.json`; output SHA values are in `SHA256SUMS`. G3S and M1 are explicitly diagnostic after the main seven-frame gate.']
    return '\n'.join(lines)+'\n'

if __name__=='__main__':main()
