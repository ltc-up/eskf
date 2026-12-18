#!/usr/bin/env python3
"""Aggregate FA7 per-window checkpoints and frozen E1 pose chain into auditable outputs."""
import csv, json, math
from pathlib import Path
import numpy as np
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15')
FA6R=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15')
METHODS=['NDT','UDF','G1B']

def write_csv(path,rows):
    if not rows:return
    with open(path,'w',newline='') as f:
        fields=list(dict.fromkeys(k for row in rows for k in row));w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(rows)
def main():
    frames=[];profiles=[]
    for win in (1,2,4,6):
        d=json.load(open(ARCH/f'p2_window_{win}_checkpoint.json'))
        if len(d['completed_frames'])!=10 or len(d['frames'])!=10:raise ValueError(f'window {win}: incomplete checkpoint')
        if len({x['frame'] for x in d['frames']})!=10:raise ValueError(f'window {win}: duplicate frame')
        frames.extend(d['frames']);profiles.extend(d['profiles'])
    if len(frames)!=40 or len({x['header_ns'] for x in frames})!=40:raise ValueError('P2 expected 40 unique Headers')
    long=[];summary=[];dirs=[]
    for fr in sorted(frames,key=lambda x:x['header_ns']):
        for pose_name,pe in fr['poses'].items():
            for method in METHODS:
                e=fr['evaluations'][pose_name][method];g=pe['gt_error']
                row={'window':fr['window'],'physical_scene':{1:'bend_A',2:'straight',4:'bend_B_lap1',6:'bend_B_lap2'}[fr['window']],
                    'frame':fr['frame'],'event_id':fr['event_id'],'header_ns':fr['header_ns'],'pose':pose_name,'method':method,
                    'objective':e['value'],'gradient_norm_scaled':e['gradient_norm_scaled'],'gradient_descent_vs_gt_correction_cosine':e['gradient_descent_vs_gt_correction_cosine'],
                    'actual_1cm_gt_direction_cost_delta':e['actual_1cm_gt_direction_cost_delta'],'actual_1cm_descent_cost_delta':e['actual_1cm_gradient_descent_cost_delta'],
                    'support_fraction':e.get('support_fraction',None),'native_cell_support_fraction':e.get('native_cell_support_fraction',None),
                    'g1_plane_fraction':e.get('plane_fraction',None),'lat_error_m':g['lat_m'],'long_error_m':g['long_m'],'xy_error_m':g['xy_m'],'yaw_error_deg':g['yaw_deg']}
                long.append(row)
            # compare normalized descent vectors at each same pose
            gs={m:np.asarray(fr['evaluations'][pose_name][m]['scaled_gradient_dual'],float) for m in METHODS}
            for i,a in enumerate(METHODS):
                for b in METHODS[i+1:]:
                    x=-gs[a];y=-gs[b];den=np.linalg.norm(x)*np.linalg.norm(y)
                    dirs.append({'window':fr['window'],'frame':fr['frame'],'event_id':fr['event_id'],'pose':pose_name,'method_a':a,'method_b':b,
                        'descent_direction_cosine':float(x@y/den) if den>1e-20 else None})
    write_csv(ARCH/'objective_profiles/same_pose_objectives.csv',long)
    write_csv(ARCH/'gradient_decomposition/same_pose_direction_cosines.csv',dirs)
    gdecomp=[{'frame':f['frame'],'event_id':f['event_id'],'header_ns':f['header_ns'],'window':f['window'],'pose':pn,'gradient_right_body':f['evaluations'][pn]['G1B'].get('gradient_right_body'),'parts_right_body':f['evaluations'][pn]['G1B'].get('gradient_decomposition_right_body'),'sum_error':f['evaluations'][pn]['G1B'].get('gradient_decomposition_sum_error')} for f in frames for pn in f['evaluations']]
    (ARCH/'gradient_decomposition/g1_gradient_decomposition.json').write_text(json.dumps(gdecomp,indent=2,allow_nan=False)+'\n')
    comp=[]
    for win in (1,2,4,6):
        fs=[f for f in frames if f['window']==win]; by={}
        for m in METHODS:
            cs=[f['evaluations']['ndt_match'][m]['gradient_descent_vs_gt_correction_cosine'] for f in fs if f['evaluations']['ndt_match'][m]['gradient_descent_vs_gt_correction_cosine'] is not None]
            down=[f['evaluations']['ndt_match'][m]['actual_1cm_gt_direction_cost_delta'] for f in fs]
            by[m]={'median_gradient_descent_vs_gt_correction_cosine':float(np.median(cs)) if cs else None,'positive_cosine_frames':sum(x>0 for x in cs),'frames':len(cs),'gt_direction_1cm_step_lowers_objective':sum(x<0 for x in down),'gt_step_frames':len(down),'median_support_fraction':float(np.median([v for f in fs for v in [f['evaluations']['ndt_match'][m].get('support_fraction') if f['evaluations']['ndt_match'][m].get('support_fraction') is not None else f['evaluations']['ndt_match'][m].get('native_cell_support_fraction')] if v is not None]))}
        pair={}
        for a,b in [('NDT','UDF'),('NDT','G1B'),('UDF','G1B')]:
            zz=[x['descent_direction_cosine'] for x in dirs if x['window']==win and x['pose']=='ndt_match' and x['method_a']==a and x['method_b']==b and x['descent_direction_cosine'] is not None]
            pair[f'{a}_vs_{b}_median_descent_cosine']=float(np.median(zz)) if zz else None
        for m,pp in [('UDF','udf_endpoint'),('G1B','g1b_endpoint')]:
            pair[f'{m}_paired_lateral_improvement_vs_NDT_median_m']=float(np.median([abs(f['poses']['ndt_match']['gt_error']['lat_m'])-abs(f['poses'][pp]['gt_error']['lat_m']) for f in fs]))
        comp.append({'window':win,'physical_scene':{1:'bend_A',2:'straight',4:'bend_B',6:'bend_B_repeat_same_physical_bend'}[win],'gradient_at_NDT_match':by,'direction_and_error_comparison':pair})
    (ARCH/'error_complementarity.json').write_text(json.dumps({'method':'same-pose objective gradients and finite 1cm GT-directed probes; GT used only for offline diagnosis','per_window':comp,'online_identifiable_selector':'NOT_ESTABLISHED'},indent=2,allow_nan=False)+'\n')
    (ARCH/'objective_profiles/same_pose_objectives.json').write_text(json.dumps({'frames':frames,'profiles':profiles},indent=2,allow_nan=False)+'\n')
    (ARCH/'objective_profiles/lateral_yaw_profiles.json').write_text(json.dumps(profiles,indent=2,allow_nan=False)+'\n')
    # Final endpoint paired error summaries; historical development windows only.
    for win in (1,2,4,6):
        fs=[f for f in frames if f['window']==win]
        for method,pose_name in [('NDT','ndt_match'),('UDF','udf_endpoint'),('G1B','g1b_endpoint')]:
            err=[f['poses'][pose_name]['gt_error'] for f in fs]
            summary.append({'window':win,'physical_scene':{1:'bend_A',2:'straight',4:'bend_B_lap1',6:'bend_B_lap2'}[win],'method':method,'n':len(err),
              'lat_signed_median':float(np.median([x['lat_m'] for x in err])),'lat_abs_median':float(np.median(np.abs([x['lat_m'] for x in err]))),
              'long_signed_median':float(np.median([x['long_m'] for x in err])),'xy_median':float(np.median([x['xy_m'] for x in err])),
              'yaw_abs_median_deg':float(np.median(np.abs([x['yaw_deg'] for x in err])))})
    write_csv(ARCH/'window_summary.csv',summary)
    # Corrected Prior/Seed/Match chain: carry exact MCAP Prior and FA6R endpoint poses.
    prior=json.load(open(ARCH/'prior_reconstruction.json'))['rows'];prior_by={int(x['header_ns']):x for x in prior};fa=json.load(open(FA6R/'seed_prior_match_gt.json'))['rows'];fa_by={int(x['header_ns']):x for x in fa};out=[]
    for pr in prior:
        f=fa_by[pr['header_ns']]; methods=f['methods']; seedrel=f['seed_header_relation'];base={'event_id':pr['event_id'],'window':pr['window'],'header_ns':pr['header_ns'],'seed_header_ns':f['seed_header_ns'],'seed_minus_scan_ms':f['seed_minus_scan_ms'],'seed_header_relation':seedrel,
          'seed_own_header_lat_m':f['seed_at_own_header_errors']['lat_m'],'seed_own_header_long_m':f['seed_at_own_header_errors']['long_m'],'seed_own_header_xy_m':f['seed_at_own_header_errors']['xy_m'],'seed_own_header_yaw_deg':f['seed_at_own_header_errors']['yaw_deg'],
          'consumed_seed_scan_gt_lat_m':f['seed_as_initial_vs_scan_gt_errors']['lat_m'],'consumed_seed_scan_gt_long_m':f['seed_as_initial_vs_scan_gt_errors']['long_m'],'consumed_seed_scan_gt_xy_m':f['seed_as_initial_vs_scan_gt_errors']['xy_m'],'consumed_seed_scan_gt_yaw_deg':f['seed_as_initial_vs_scan_gt_errors']['yaw_deg'],
          'prior_scan_gt_xy_lat_m':pr['prior_errors_scan_gt']['lat_m'],'prior_scan_gt_xy_long_m':pr['prior_errors_scan_gt']['long_m'],'prior_scan_gt_xy_xy_m':pr['prior_errors_scan_gt']['xy_m'],'prior_scan_gt_z_m':pr['prior_errors_scan_gt']['z_m'],'prior_scan_gt_roll_deg':pr['prior_errors_scan_gt']['roll_deg'],'prior_scan_gt_pitch_deg':pr['prior_errors_scan_gt']['pitch_deg'],'prior_scan_gt_yaw_deg':pr['prior_errors_scan_gt']['yaw_deg'],'prior_full_attitude_available':True,'prior_reconstructed_from_same_event_raw_innovation':True}
        for method,m in f['methods'].items():
            e=m.get('errors',{})
            for axis in ('lat_m','long_m','xy_m','z_m','roll_deg','pitch_deg','yaw_deg'):base[f'{method}_{axis}']=e.get(axis)
            base[f'{method}_valid']=m.get('valid')
            base[f'{method}_status']=m.get('status')
            if 'lat_m' in e:
                base[f'{method}_lat_improvement_vs_consumed_seed_m']=abs(f['seed_as_initial_vs_scan_gt_errors']['lat_m'])-abs(e['lat_m'])
                base[f'{method}_lat_improvement_vs_same_header_prior_m']=abs(pr['prior_errors_scan_gt']['lat_m'])-abs(e['lat_m'])
                if 'N0_replay' in methods and 'lat_m' in methods['N0_replay'].get('errors',{}):base[f'{method}_lat_improvement_vs_NDT_m']=abs(methods['N0_replay']['errors']['lat_m'])-abs(e['lat_m'])
        out.append(base)
    if len(out)!=69:raise ValueError(f'expected 69 event rows, got {len(out)}')
    write_csv(ARCH/'seed_prior_match_gt.csv',out)
    chain_summary=[]
    for method in sorted({m for f in fa for m in f['methods']}):
        rr=[]
        for f in fa:
            m=f['methods'].get(method)
            if not m or not m.get('valid'):continue
            er=m['errors'];seed=f['seed_as_initial_vs_scan_gt_errors'];pr=prior_by[int(f['header_ns'])]['prior_errors_scan_gt']
            rr.append({'event_id':f['event_id'],'window':f['window'],'lat_gain_vs_seed_m':abs(seed['lat_m'])-abs(er['lat_m']),'xy_gain_vs_seed_m':seed['xy_m']-er['xy_m'],'yaw_abs_gain_vs_seed_deg':abs(seed['yaw_deg'])-abs(er['yaw_deg']),'lat_gain_vs_prior_m':abs(pr['lat_m'])-abs(er['lat_m']),'seed_abs_lat_m':abs(seed['lat_m']),'final_abs_lat_m':abs(er['lat_m'])})
        if not rr:continue
        chain_summary.append({'method':method,'valid_rows':len(rr),'lat_gain_vs_seed_median_m':float(np.median([x['lat_gain_vs_seed_m'] for x in rr])),'lat_improved_vs_seed_rows':sum(x['lat_gain_vs_seed_m']>0 for x in rr),'lat_worsened_vs_seed_rows':sum(x['lat_gain_vs_seed_m']<0 for x in rr),'lat_gain_vs_prior_median_m':float(np.median([x['lat_gain_vs_prior_m'] for x in rr])),'xy_gain_vs_seed_median_m':float(np.median([x['xy_gain_vs_seed_m'] for x in rr])),'yaw_abs_gain_vs_seed_median_deg':float(np.median([x['yaw_abs_gain_vs_seed_deg'] for x in rr])),'initial_seed_abs_lat_lt_5cm_rows':sum(x['seed_abs_lat_m']<.05 for x in rr),'among_initial_lt_5cm_final_abs_lat_gt_5cm':sum(x['seed_abs_lat_m']<.05 and x['final_abs_lat_m']>.05 for x in rr),'initial_seed_abs_lat_gt_10cm_rows':sum(x['seed_abs_lat_m']>.10 for x in rr),'among_initial_gt_10cm_gain_at_least_5cm':sum(x['seed_abs_lat_m']>.10 and x['lat_gain_vs_seed_m']>=.05 for x in rr),'window_results':[{'window':w,'n':sum(x['window']==w for x in rr),'lat_gain_vs_seed_median_m':float(np.median([x['lat_gain_vs_seed_m'] for x in rr if x['window']==w]))} for w in sorted({x['window'] for x in rr})]})
    later=sum(x['seed_header_relation']=='later' for x in out);earlier=sum(x['seed_header_relation']=='earlier' for x in out)
    (ARCH/'seed_prior_match_summary.json').write_text(json.dumps({'rows':chain_summary,'seed_header_timing':{'later_than_scan':later,'earlier_than_scan':earlier,'equal':sum(x['seed_header_relation']=='equal' for x in out)},'method':'exact Scan Header GT; Seed separately at own Header and consumed against Scan Header GT; full same-event ESKF Prior reconstructed from raw innovation'},indent=2,allow_nan=False)+'\n')
    # Report independent window-level pairings, retaining both repeats of the same bend as repeatability, not independent scenes.
    (ARCH/'physical_window_identity.csv').write_text('window,reference_times_s,physical_scene,independent_scene\n1,49,bend_A,yes\n2,85.8,straight,not_bend\n4,118.6,bend_B,yes\n6,197.7,bend_B,no_same_physical_bend_as_window4\n')
    # Gradient math qualification with discrete-boundary caveat.
    mv=json.load(open(ARCH/'objective_profiles/math_validation.json'))
    grad=[]
    for method in METHODS:
        rows=[x for x in mv['gradient_checks'] if x['method']==method]
        grad.append({'method':method,'checks':len(rows),'median_scaled_fd_error':float(np.median([x['max_scaled_central_difference_error'] for x in rows])),
          'p95_scaled_fd_error':float(np.percentile([x['max_scaled_central_difference_error'] for x in rows],95)),'max_scaled_fd_error':float(max(x['max_scaled_central_difference_error'] for x in rows)),
          'interpretation':'central finite differences include nonsmooth grid/association/support boundary probes; smooth local cases must be interpreted separately'})
    (ARCH/'objective_profiles/math_validation_summary.json').write_text(json.dumps({'native_score_reproduction':mv['native_score_reproduction'],'gradient_summary':grad,'details':mv['gradient_checks'],'native_key_identity':'PCL getLeafCenter voxel keys; DIRECT7 mismatch count is 0 in all 40 frames'},indent=2,allow_nan=False)+'\n')
    # Cross-lap approximate-bin summary, explicitly not lap-aligned independent samples.
    cb=json.load(open(ARCH/'sim1_spatial/cross_lap_spatial_bins.json'))
    csum=[]
    for method in ('ESKF','production_EKF'):
        rr=[x for x in cb['repeated_bins'] if x['method']==method]
        csum.append({'method':method,'repeated_spatial_bins':len(rr),'median_repeat_range_m':float(np.median([x['lap_repeat_range_m'] for x in rr])) if rr else None,
          'p95_repeat_range_m':float(np.percentile([x['lap_repeat_range_m'] for x in rr],95)) if rr else None,'binning':cb['method'],'qualification':'exploratory approximate XY+heading bins'})
    (ARCH/'cross_lap_repeatability.json').write_text(json.dumps({'summary':csum,'source_note':cb['note']},indent=2)+'\n')
    print('P2',len(frames),'objective rows',len(long),'profiles',len(profiles),'Prior/Seed chain',len(out))
    print('window medians',summary)
    print('FD',grad)
if __name__=='__main__':main()
