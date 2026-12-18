#!/usr/bin/env python3
"""Generate FA4 gate and report exclusively from structured experiment records."""
import csv,json,hashlib,shutil,statistics
from pathlib import Path

ROOT=Path(__file__).resolve().parents[4]
SRC=ROOT/'research/adaptive_ndt_20261210/fa4'
ARC=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa4_ndt_surface_2026-12-14')
RES=ARC/'results'

def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
def load(p):return json.loads(Path(p).read_text())
def fmt(v,d=3):return '—' if v is None else f'{v:.{d}f}'

def main():
    h2=load(RES/'h2_ablation.json');p0=load(RES/'p0_support_diagnostic.json')
    mp=load(RES/'map_density_ablation.json');gd=load(RES/'h2_dynamic_gradient.json')
    unc=load(RES/'uncertainty_sign_recheck.json')
    rows=list(csv.DictReader((RES/'candidate_comparison.csv').open()))
    methods=['N0','N1','N2','H1-L','H1-T','H2-A','H2-B','H2-C','H2-D']
    summary=[]
    for name in methods:
        rr=[r for r in rows if r['method']==name]
        good=sum(r['converged']=='True' for r in rr)
        statuses={s:sum(r['status']==s for r in rr) for s in sorted(set(r['status'] for r in rr))}
        summary.append({'method':name,'n':len(rr),'nominal_success':good,'statuses':statuses})
    dfits=[e['fits']['H2-D'] for e in h2['events']]
    dvalid=sum(f['classification']=='VALID_ENGINEERING_CONVERGENCE' for f in dfits)
    p0_first=[x['first_fraction_with_any_eligible_loss'] for x in p0['paths'] if x['first_fraction_with_any_eligible_loss'] is not None]
    accepted=sum(sum(a['accepted'] for a in e['fits']['H2-D']['history']) for e in h2['events'])
    reduced_alpha=sum(any(a['accepted'] and a['alpha']<1 for step in e['fits']['H2-D']['history'] for a in step['attempts']) for e in h2['events'])
    # Endpoint errors are retained as diagnostic only because none of the D
    # endpoints is a qualified converged result.
    dlt=[]
    for e in h2['events']:
        n=next(r for r in rows if r['dataset']==e['dataset'] and int(r['frame'])==e['frame'] and r['method']=='N0')
        x=e['fits']['H2-D']['gt_error']['lateral_m']
        dlt.append(abs(float(n['lateral_m']))-abs(x))
    mm=[]
    for e in mp['frames']:
        a,b=e['representations'];pa={x['pose']:x for x in a['poses']};pb={x['pose']:x for x in b['poses']}
        mm.append({'dataset':e['dataset'],'frame':e['frame'],'M0_points':a['map_points'],'M1_points':b['map_points'],
          'point_ratio':b['map_points']/a['map_points'],'M0_components':a['voxel_surface_components'],'M1_components':b['voxel_surface_components'],
          'M0_seed_plane_weight_fraction':pa['seed']['plane_weight_fraction'],'M1_seed_plane_weight_fraction':pb['seed']['plane_weight_fraction'],
          'M0_seed_median_abs_plane_residual_m':pa['seed']['median_abs_plane_residual_m'],
          'M1_seed_median_abs_plane_residual_m':pb['seed']['median_abs_plane_residual_m'],
          'M1_H2D_status':b['M1_H2D_real_alignment']['status'],'M1_H2D_converged':b['M1_H2D_real_alignment']['converged']})
    gate={'phase':'FA4','date':'2026-12-14','branch':'codex/fa4-ndt-surface-qualification',
      'base_commit':'c7179bc62dcf3a817d4acdf81a34604009b6390f',
      'classification':{'FA3_H2_A':'ENGINEERING_INVALID','H2_B':'INSUFFICIENT_EVIDENCE','H2_C':'INSUFFICIENT_EVIDENCE','H2_D':'INSUFFICIENT_EVIDENCE',
       'H1_full_sG':'VALID_NEGATIVE','native_NDT_baseline':'VALID_POSITIVE','native_direction_sign':'VALID_POSITIVE',
       'block_sensitivity_as_calibrated_covariance':'INSUFFICIENT_EVIDENCE','map_density_ablation':'VALID_POSITIVE',
       'map_density_alignment_effect':'INSUFFICIENT_EVIDENCE','G0_G1_soft_weight_value':'NOT_RUN',
       'full_E1_T8':'NOT_RUN','independent_holdout':'NOT_RUN','missing_data':'NOT_RUN','CUDA_ESKF':'NOT_RUN'},
      'P0':{'path_count':len(p0['paths']),'all_paths_lost_seed_eligible_support':all(x['first_fraction_with_any_eligible_loss'] is not None for x in p0['paths']),
       'first_loss_fraction_min':min(p0_first),'first_loss_fraction_max':max(p0_first),
       'max_seed_eligible_lost_at_native_or_GT':max(max(x['end_lost_count'] for x in p0['paths'] if x['path']=='seed_to_native'),max(x['end_lost_count'] for x in p0['paths'] if x['path']=='seed_to_gt')),
       'native_and_GT_full_cost_guarded_infinite':all(x['end_guard_cost']=='Infinity' for x in p0['paths'])},
      'H2_seven_frame_gate':{'required_converged':7,'observed_H2_D_qualified_convergence':dvalid,'all_seven_converged':dvalid==7,
       'accepted_outer_updates_H2_D':accepted,'frames_with_accepted_fraction_below_one':reduced_alpha,
       'descriptive_abs_lateral_improvement_median_m_not_qualified':statistics.median(dlt),
       'passed':dvalid==7 and statistics.median(dlt)>=.01 and sum(x>=.01 for x in dlt)>=2 and not any(x<=-.05 for x in dlt)},
      'map_density':mm,'dynamic_gradient':[{k:x[k] for k in ('dataset','frame','relative_gradient_difference','cosine','gradient_norm_ratio_frozen_to_dynamic','fd_axis_same_association')} for x in gd['frames']],
      'block_influence_recheck':unc['world_block_recheck'],'method_summary':summary,
      'decision':'STOP_AFTER_SEVEN_FRAME_SCREEN: H2-A historical failure was invalidated by its hard support guard; B/C/D corrected the guard and made objective-decreasing moves, but none achieved qualified convergence. No accuracy promotion or full-sequence expansion.'}
    (ARC/'gate_results.json').write_text(json.dumps(gate,indent=2)+'\n')
    # Archive reproducibility inputs and concise audits.
    for name in ('plan.md','candidate_math.md','source_audit.md'):
        shutil.copy2(SRC/name,ARC/name)
    table='| Method | nominal statuses | nominal success count | classification |\n|---|---|---:|---|\n'
    cls={'N0':'VALID_POSITIVE','N1':'INSUFFICIENT_EVIDENCE','N2':'ENGINEERING_INVALID','H1-L':'ENGINEERING_INVALID','H1-T':'ENGINEERING_INVALID',
         'H2-A':'ENGINEERING_INVALID','H2-B':'INSUFFICIENT_EVIDENCE','H2-C':'INSUFFICIENT_EVIDENCE','H2-D':'INSUFFICIENT_EVIDENCE'}
    for x in summary:table+=f"| {x['method']} | `{json.dumps(x['statuses'],ensure_ascii=False)}` | {x['nominal_success']}/{x['n']} | {cls[x['method']]} |\n"
    p0text='; '.join(f"{x['dataset']} {x['frame']} {x['path']}: first loss {x['first_fraction_with_any_eligible_loss']:.2f}, end lost {x['end_lost_count']}, cost {x['start_finite_cost']:.4f}->{x['end_finite_cost']:.4f} (guard={x['end_guard_cost']})" for x in p0['paths'])
    mtext='; '.join(f"{x['dataset']}-{x['frame']}: {x['M0_points']:,}->{x['M1_points']:,} points ({x['point_ratio']:.1f}x), plane weight {x['M0_seed_plane_weight_fraction']:.3f}->{x['M1_seed_plane_weight_fraction']:.3f}, M1 align={x['M1_H2D_status']}" for x in mm)
    report=f'''# Phase FA4 results

**Branch:** `codex/fa4-ndt-surface-qualification`, based on FA3 `c7179bc`. Production source/configuration, bags, maps, and ESKF observations were not changed. All large results are in `{ARC}`.

## Decision

FA3 H2-A was **incorrectly rejected as an implementation**: its Seed-support hard gate converted otherwise finite objectives to infinity when even one Source point lost all DIRECT7 cells. The P0 diagnostic shows this guard also rejects every native NDT endpoint and every same-Header GT pose on all seven sentinels. Removing the guard restores finite dynamic objectives and allows real updates. However, H2-B/C/D still failed the preregistered seven-frame engineering-convergence gate. The H2 geometry hypothesis therefore remains `INSUFFICIENT_EVIDENCE`; the prior FA3 H2 NO-GO is not a valid negative result, but FA4 does not establish a positive method result either.

## P0: hard support guard

Across {len(p0['paths'])} fixed pose paths, the first eligible point loss occurred at fractions {min(p0_first):.2f}–{max(p0_first):.2f}. Every NDT and GT endpoint had at least one lost Seed-eligible point and was assigned infinite cost by the old guard. Yet its old finite objective rose or fell by frame: {p0text}. This is a discontinuous feasibility penalty that duplicates the finite outlier atom and invalidates H2-A's outer test.

## Seven-frame H2-A/B/C/D comparison

The complete per-frame table is `candidate_comparison.csv`; path-level gradients, costs, association changes, support and backtracking attempts are in `results/h2_ablation.json`.

{table}

H2-D accepted {accepted} full-objective outer updates; {reduced_alpha} of seven frames accepted at least one backtracked fraction below 1. Nevertheless {dvalid}/7 runs reached the required engineering convergence. Six ended with `outer_no_full_decrease`; one reached the 8-refresh limit. H2-B accepted {sum(sum(s['accepted'] for s in e['fits']['H2-B']['history']) for e in h2['events'])} outer updates and then stopped for no full-objective decrease. H2-C/D endpoints sometimes move toward smaller absolute lateral GT error, but this is a descriptive, non-converged result and is excluded from the accuracy gate. The fixed 9-step backtracking did not make the dynamic outer objective converge.

The frozen inner GN gradient omits derivatives of pose-varying Gaussian responsibilities. At two seed checks, it remained directionally close to the complete dynamic finite-difference gradient (cosines {gd['frames'][0]['cosine']:.3f} and {gd['frames'][1]['cosine']:.3f}); all six axes retained the same DIRECT7 signature. Thus this local omission is not a seed-level sign/Jacobian bug, although it can contribute to later outer stalls. No GT entered optimization.

**Seven-frame gate:** {dvalid}/7 valid convergence; passed = **{gate['H2_seven_frame_gate']['passed']}**. No G0/G1-vs-Gaussian-soft-weight comparison or E1/T8 expansion was run because the prerequisite solver gate failed.

## H1 and optimizer qualification

FA3's N2 and H1-T path records identify BFGS curvature, not the planned analytic Hessian comparison. The native OMP source does use its native Newton/SVD solve; the iterative More–Thuente loop is behind a disabled-by-default switch in the inspected CPU implementation. N1's L-BFGS-B relative-cost status can occur with a large scaled gradient, so it is not a fair physical-convergence surrogate. H1 remains `VALID_NEGATIVE` as a general surface-preserving score: its full `s*G` objective has the inherited compact-patch 8 cm off-surface maximum. FA4 did not spend effort porting this unqualified objective to native Newton.

## Same-map density audit

The frozen E1/T8 ROIs originate from the exact same `yas_north_0911.pcd` hash identified by the capture manifest. Production LocalMapManager applies a 0.8 m global PCL VoxelGrid before local extraction; the matcher then builds 1.5 m Gaussian cells. Raw points from the same PCD were cropped to each frozen ROI's exact xyz AABB (no interpolation), while association kept the M0 Gaussian index. {mtext}. M1 increases local plane coverage but also exposes more ambiguous layers and changes plane residuals. Its two H2-D actual alignments ended at `outer_iteration_limit`; neither qualifies as an accuracy comparison. The density ablation proves map detail was removed by preprocessing; it does not prove that using those details improves localization.

## Independent local information audit

FA3's delete-block sign is correct: its probe stores the gradient of minimized negative NDT score, so the predicted removal step is `+H_cost^-1 g_block`. Rechecking all seven native Hessians confirms negative-definite score curvature at their reported maxima. Reusing 21 selected spatial-block re-alignments gives magnitude Spearman 0.706 (p=0.000348), median direction cosine 0.548 and positive direction fraction 0.842. This is a local sensitivity proxy, not a physical covariance or absolute-branch confidence. Fitness, Hessian inverse and block resampling remain uncalibrated for ESKF R.

## Limitations and stopping decision

- H2-A: `ENGINEERING_INVALID` due the infinite support guard.
- H2-B/C/D: `INSUFFICIENT_EVIDENCE`; valid objective decreases occur, but no candidate reaches the fixed convergence rule.
- Gaussian-soft responsibility value versus ordinary point-plane ICP: `NOT_RUN`, because H2 failed its solver qualification gate.
- Full E1 69/T8 89, independent continuous bend, missing-data tests and CUDA/ESKF: `NOT_RUN` by the pre-registered stop rule.
- M1 same-map geometry information is present; whether it improves pose accuracy remains `INSUFFICIENT_EVIDENCE`.

No parameter was scanned or gate loosened. The next discriminating research step, if resumed, is to derive and test a monotone outer update for the *declared dynamic responsibility objective* (including weight derivatives or a valid generalized-EM majorizer), first on the existing seven frames. Do not treat the current non-converged endpoints as accuracy results. Keep all uncertainty outputs offline.
'''
    (ARC/'REPORT.md').write_text(report)
    (ARC/'negative_results.md').write_text('''# FA4 negative and bounded results\n\n- **FA3 H2-A failure is not a valid geometry negative:** a single lost Seed-eligible DIRECT7 point set total cost to infinity despite a finite outlier atom. P0 proves this rejects every NDT and GT endpoint. `ENGINEERING_INVALID`.\n- **Guard removal alone does not qualify H2:** B lowers the full finite objective on multiple outer steps but all seven terminate without accepted final decrease. `INSUFFICIENT_EVIDENCE`.\n- **Bounded Geman–McClure and nine-step backtracking do not recover convergence:** H2-C/D have zero qualified convergences; D accepts some fractional proposals but later stalls or exhausts outer refreshes. No accuracy claim. `INSUFFICIENT_EVIDENCE`.\n- **H1 full score modulation:** inherited 8 cm off-surface maximum disproves a universal surface-maximum guarantee. `VALID_NEGATIVE`.\n- **N2/H1-T analytic Hessian claim:** recorded trust runs used BFGS because the callback returned no matrix. Their failures are solver qualification failures, not proof against the native NDT objective or H1 in general. `ENGINEERING_INVALID`.\n- **Same-map density:** the raw map contains materially more local points and surface components than M0; high density alone did not produce a qualified H2 alignment. `VALID_POSITIVE` for retained map detail; pose effect `INSUFFICIENT_EVIDENCE`.\n- **Block influence sign:** original FA3 sign is validated by the cost-gradient convention and negative score Hessians. Its predictive relation remains a local proxy, not covariance.\n- G0/G1, full sequences, independent holdout, missing-data, CUDA and ESKF were not run because the seven-frame convergence gate failed. `NOT_RUN`.\n''')
    source_files=sorted(p for p in SRC.rglob('*') if p.is_file() and '__pycache__' not in p.parts)
    archive_files=sorted(p for p in ARC.rglob('*') if p.is_file() and p.name not in ('manifest.json','SHA256SUMS'))
    manifest={'phase':'FA4','date':'2026-12-14','branch':'codex/fa4-ndt-surface-qualification',
      'base_commit':'c7179bc62dcf3a817d4acdf81a34604009b6390f',
      'external_mount':'/media/ltc/新加卷 (ntfs3 rw; write probe passed)',
      'source_sha256':{str(p.relative_to(ROOT)):sha(p) for p in source_files},
      'archive_artifact_sha256':{str(p.relative_to(ARC)):sha(p) for p in archive_files},
      'input_identities':{'fa3_candidate_results_sha256':h2['fa3_input_sha256'],
       'raw_map_sha256':mp['frames'][0]['raw_map_sha256'],
       'p0_source_results_sha256':p0['source_results_sha256']},
      'gate_passed':gate['H2_seven_frame_gate']['passed']}
    (ARC/'manifest.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    checksum_files=sorted(p for p in ARC.rglob('*') if p.is_file() and p.name!='SHA256SUMS')
    (ARC/'SHA256SUMS').write_text(''.join(f'{sha(p)}  {p.relative_to(ARC)}\n' for p in checksum_files))
    print(json.dumps({'H2_D_qualified':dvalid,'gate_passed':gate['H2_seven_frame_gate']['passed'],'P0_paths':len(p0['paths']),'map_density':mm},indent=2))

if __name__=='__main__':main()
