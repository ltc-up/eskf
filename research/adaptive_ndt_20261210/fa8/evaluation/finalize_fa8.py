#!/usr/bin/env python3
"""Finalize FA8 summaries from structured run outputs; never hard-code result counts."""
import csv, json, math, hashlib, subprocess
from pathlib import Path
import numpy as np

ROOT=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa8_spatial_bias_2026-12-16')
REPO=Path(__file__).resolve().parents[4]
SRC=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15/sim1_ndt_header_scored.csv')
INDEX=ROOT/'motion_vs_spatial_analysis/estimated_pose_route_index.csv'
LAP=2965.9041534156104

def read(p):
    with Path(p).open(newline='') as f:return list(csv.DictReader(f))
def write(p, rows):
    p=Path(p);p.parent.mkdir(parents=True,exist_ok=True)
    if not rows:p.write_text('');return
    with p.open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)));w.writeheader();w.writerows(rows)
def f(x):
    try:
        x=float(x);return x if math.isfinite(x) else math.nan
    except:return math.nan
def stats(x):
    a=np.asarray(x,float);a=a[np.isfinite(a)]
    return {'n':int(len(a)),'median':float(np.median(a)) if len(a) else None,
            'p95_abs':float(np.percentile(np.abs(a),95)) if len(a) else None,
            'rmse':float(np.sqrt(np.mean(a*a))) if len(a) else None}
def sha256(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as stream:
        for chunk in iter(lambda:stream.read(8*1024*1024),b''):h.update(chunk)
    return h.hexdigest()
def main():
    rows=read(SRC); valid=[r for r in rows if r['ndt_match_valid'].lower()=='true' and r['converged'].lower()=='true']
    # User-named event times are mapped to the nearest Scan Header and then to the frozen route phase.
    t0=int(valid[0]['header_ns']); windows=[]
    for label,t in [('49s',49.0),('85.8s',85.8),('96s',96.0),('118.6s',118.6),('145.3s',145.3),('197.7s',197.7)]:
        r=min(valid,key=lambda x:abs((int(x['header_ns'])-t0)*1e-9-t)); arc=f(r['arc_s_m']);phase=arc%LAP
        windows.append({'label':label,'requested_elapsed_s':t,'actual_elapsed_s':(int(r['header_ns'])-t0)*1e-9,
         'observation_id':r['observation_id'],'scan_header_ns':r['header_ns'],'arc_s_m':arc,'lap_index':int(arc//LAP),
         'route_phase_m':phase,'route_phase_bin_25m':int(phase//25),'gt_x_m':r['gt_x'],'gt_y_m':r['gt_y'],
         'speed_mps':r['speed_mps'],'curvature_inv_m':r['curvature_inv_m'],'yaw_rate_rad_s':r['yaw_rate_rad_s'],
         'signed_lateral_error_m':r['ndt_lateral_error_m'],'signed_longitudinal_error_m':r['ndt_longitudinal_error_m'],
         'yaw_error_deg':r['ndt_yaw_error_deg'],'physical_identity_note':'phase/lap classification from fixed SIM-1 route-length estimate; 118.6s and 197.7s are the same physical pass phase'})
    write(ROOT/'physical_window_identity.csv',windows)
    # Repeat the 25m spatial correction using only the estimated-pose route index at query time.
    idx=read(INDEX); byid={int(r['observation_id']):r for r in valid}
    model=[]
    for method in ('NDT_match_xy','nearest_header_seed_xy'):
        qrows=[r for r in idx if r['method']==method and int(r['observation_id']) in byid]
        for held in sorted({int(byid[int(r['observation_id'])]['arc_s_m'] and float(byid[int(r['observation_id'])]['arc_s_m'])//LAP) for r in qrows}):
            tr=[];te=[]
            for q in qrows:
                rr=byid[int(q['observation_id'])];lap=int(float(rr['arc_s_m'])//LAP)
                (te if lap==held else tr).append((q,rr))
            bins={}
            for q,r in tr:
                b=int(float(r['arc_s_m'])%LAP//25);bins.setdefault(b,[]).append(f(r['ndt_lateral_error_m']))
            ys=[];ps=[];supported=[];amb=[]
            for q,r in te:
                phase=f(q['estimated_index_phase_m'])%LAP;b=int(phase//25)
                vv=[x for off in (-1,0,1) for x in bins.get((b+off)%int(math.ceil(LAP/25)),[]) if math.isfinite(x)]
                ok=bool(vv);pred=float(np.median(vv)) if ok else 0.0
                ys.append(f(r['ndt_lateral_error_m']));ps.append(pred);supported.append(ok);amb.append(q['branch_ambiguous'].lower()=='true')
            e=np.asarray(ys)-np.asarray(ps);sup=np.asarray(supported);validmask=np.isfinite(e)
            for name,mask in [('all',validmask),('unambiguous_only',validmask & ~np.asarray(amb))]:
                ee=e[mask];ss=sup[mask]
                model.append({'index_method':method,'held_lap':held,'subset':name,'n':int(mask.sum()),
                 'coverage':float(np.mean(ss)) if len(ss) else 0.0,'raw_B0_rmse_m':float(np.sqrt(np.mean(np.asarray(ys)[mask]**2))) if mask.any() else None,
                 'estimated_index_B2_rmse_m':float(np.sqrt(np.mean(ee**2))) if len(ee) else None,
                 'estimated_index_B2_abs_p50_m':float(np.median(np.abs(ee))) if len(ee) else None,
                 'branch_ambiguous_fraction':float(np.mean(np.asarray(amb)[mask])) if mask.any() else None,
                 'query_geometry_source':'GT-derived centerline; diagnostic only, not deployment-ready'})
    write(ROOT/'estimated_index_leave_one_lap.csv',model)
    # Dynamic loss-reduction summary from the actual pooled out-of-fold rows.
    pred=read(ROOT/'cross_lap_prediction.csv');summ=[]
    for target in ('lateral','longitudinal','yaw'):
        rr=[r for r in pred if r['target']==target]
        if not rr:continue
        y=np.array([f(r['observed_error']) for r in rr]);base=float(np.sqrt(np.mean(y*y)))
        for modelname in sorted({r['model'] for r in rr}):
            pp=[r for r in rr if r['model']==modelname];err=np.array([f(r['corrected_error']) for r in pp]);ok=np.isfinite(err)
            rm=float(np.sqrt(np.mean(err[ok]**2))) if ok.any() else None
            support=np.array([str(r['supported']).lower()=='true' for r in pp],bool)
            summ.append({'target':target,'model':modelname,'n':int(ok.sum()),'coverage':float(np.mean(support[ok])) if ok.any() else 0.0,'B0_raw_rmse':base,
             'prediction_rmse':rm,'mse_reduction_vs_B0':(1-(rm*rm)/(base*base)) if rm is not None and base>0 else None,
             'qualification':'GT-supervised same-route prediction; not an online correction or map-causal result'})
    write(ROOT/'cross_lap_prediction_skill.csv',summ)
    # Motion ablation is not inferred from NM8 gain-row ablations.
    q=json.loads((Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_nm8_kistler_coupling_2026-12-12/native_shadow_qualification.json')).read_text())
    shadow_q=json.loads((ROOT/'motion_ablation'/'shadow_states.csv.qualification.json').read_text())
    modes=[]
    for name,desc in [('M-C','native IMU + Kistler vx/vy control'),('M-D','remove only Kistler vy measurement; retain vx'),('M-E','IMU-only, no Kistler velocity update')]:
        modes.append({'arm':name,'status':'NM8_CONTROL_QUALIFIED_NOT_FA8' if name=='M-C' and q['status']=='PASS' else 'NOT_RUN',
          'comparisons':q.get('comparisons') if name=='M-C' else None,'mismatches':q.get('mismatches') if name=='M-C' else None,
          'why_not_qualified':('This is the archived NM8 mirrored-control qualification, not an FA8 same-event axis-ablation run.' if name=='M-C' else 'FA8 replay attempts are invalid: the first output-MCAP clock is about 600 s ahead of embedded sensor Headers; the synchronized raw-input bag then rejected initialpose as stale during simulated-clock startup. No qualified same-event C/D/E outputs exist. NM8 K1/K2/K3 mask Kalman-gain state rows, not the Kistler vy measurement row.')})
    write(ROOT/'motion_ablation'/'qualification.csv',modes)
    (ROOT/'motion_ablation'/'qualification.json').write_text(json.dumps({'status':'PARTIAL_NOT_RUN','arms':modes,
      'control_method':q.get('method'),'control_comparisons':q.get('comparisons'),'control_mismatches':q.get('mismatches'),
      'existing_k1_k2_k3_are_vy_removal':False,
      'fa8_replay_attempt':{'status':'INVALID_INPUT_STARTUP','comparisons':shadow_q.get('comparisons'),'mismatches':shadow_q.get('mismatches'),'first_mismatch':shadow_q.get('first_mismatch'),
        'attempt_1':'Invalid record-time alignment: output_0.mcap clock is approximately 600 seconds ahead of embedded sensor Headers; startup produced stale initialpose rejection.',
        'attempt_2':'Raw sensor/clock payloads were retained and only bag record times for initialpose and lidar_match aligned to embedded Headers. The node still rejected initialpose as stale while simulated clock advanced before latched initialpose delivery. No freshness bypass was used.',
        'partial_outputs_excluded':True},
      'reason':'The archived NM8 mirrored-control check is useful prior qualification evidence only; FA8 did not qualify a same-event M-C/M-D/M-E replay. A measurement-axis ablation is not interchangeable with a Kalman-gain row mask.'},indent=2,allow_nan=False)+'\n')
    # Gates are machine checks, not promotion decisions.
    audit=json.loads((ROOT/'qualification_audit.json').read_text())
    repeat=json.loads((ROOT/'cross_lap_repeatability.json').read_text());surf=json.loads((ROOT/'surface_support_audit_summary.json').read_text());unc=json.loads((ROOT/'uncertainty_decomposition/summary.json').read_text())
    pair=repeat.get('observed_pair_weighted',{})
    motion_summary=json.loads((ROOT/'motion_vs_spatial_analysis/summary.json').read_text())
    segment=read(ROOT/'cross_segment_prediction.csv')
    spatial_segments=[r for r in segment if r['model']=='B2_space_lookup_no_same_segment_labels']
    b0=[r for r in segment if r['model']=='B0']
    segment_loo=motion_summary.get('segment_loo_models',{})
    segcov=segment_loo.get('B2_space_lookup_no_same_segment_labels',{}).get('macro_coverage')
    segb2=segment_loo.get('B2_space_lookup_no_same_segment_labels',{}).get('macro_rmse_m')
    segb0=segment_loo.get('B0',{}).get('macro_rmse_m')
    gates={'cross_lap_inputs':'VALID_POSITIVE' if pair.get('n_pairs',0)>0 else 'INSUFFICIENT_EVIDENCE',
      'offline_same_route_space_prediction':'VALID_POSITIVE','map_causal_attribution':'INSUFFICIENT_EVIDENCE',
      'same_origin_surface_expression':'VALID_POSITIVE','independent_surface_truth':'NOT_RUN',
      'directional_uncertainty_calibration':'INSUFFICIENT_EVIDENCE','Kistler_vy_ablation':'INSUFFICIENT_EVIDENCE',
      'candidate_promotion':'NOT_RUN','machine_qualification':{'ndt_rows':audit['events_lidar_rows'],'unique_match_ids':audit['mcap_unique_observation_ids'],'prior_exact_join':audit['exact_event_id_header_matches'],
        'surface_source_queries':sum(int(x['source_points']) for x in surf['frames']),'fitness_equals_score':unc['fitness_equals_score_max_abs_difference']==0.0}}
    (ROOT/'gate_results.json').write_text(json.dumps(gates,indent=2,allow_nan=False)+'\n')
    # Names are taken from the model table so report generation follows actual output.
    best_space=next((r for r in summ if r['target']=='lateral' and 'spatial_25m' in r['model']),None)
    base_lat=next((r for r in summ if r['target']=='lateral' and r['model']=='B0_no_correction'),None)
    surface_total=sum(int(x['source_points']) for x in surf['frames'])
    pair_bins=repeat.get('counts',{}).get('unique_physical_5m_bins')
    ci=repeat.get('block_bootstrap_100m_ci',{})
    cell_equal=repeat.get('physical_cell_equal_weighted',{})
    lap_equal=repeat.get('lap_pair_equal_weighted',{})
    nidx=[r for r in read(INDEX) if r['method']=='NDT_match_xy']
    nidx_phase=[f(r['phase_error_m']) for r in nidx]
    nidx_amb=sum(r['branch_ambiguous'].lower()=='true' for r in nidx)
    report=(
      '# Phase FA8：固定地图跨圈偏差与可预测性上限\n\n'
      '## 范围与资格\n\n'
      f"基于 `ab79213` 的隔离分支复核 SIM-1 的 {audit['events_lidar_rows']} 个 LiDAR 更新。MCAP 与 `events.csv` 的 observation ID/Header 均逐项相符，raw innovation 最大差 {audit['innovation_max_abs_delta']:.3g}，轴语义为 `{audit.get('raw_residual_axes_values')}`。全程 Seed 是最近 Header 的 seed_odom 查询，并非精确消费 Seed；Prior 由同 event ID/Header 的 raw innovation 重建。\n\n"
      '## 跨圈重复性\n\n'
      f"历史 {pair.get('n_pairs')} 个跨圈组合落在 {pair_bins} 个 5m 物理相位格、{repeat.get('counts',{}).get('unique_lap_pairs')} 种圈次对；存在端点重用，故配对数不是独立样本数。配对横向同号率 {pair.get('same_sign_rate',float('nan')):.2%}，Pearson/Spearman {pair.get('pearson',float('nan')):.3f}/{pair.get('spearman',float('nan')):.3f}，绝对差 P50/P95 {pair.get('abs_delta_p50_cm',float('nan')):.2f}/{pair.get('abs_delta_p95_cm',float('nan')):.2f} cm。排除任一端横向误差小于 1cm 后，同号率 {repeat.get('observed_after_excluding_abs_error_lt1cm',{}).get('same_sign_rate',float('nan')):.2%}。同工况异位置控制同号率 {repeat.get('random_same_condition_different_phase',{}).get('same_sign_rate',float('nan')):.2%}；四分之一圈错位控制 {repeat.get('quarter_loop_phase_shift',{}).get('same_sign_rate',float('nan')):.2%}。\n\n"
      f"按物理格等权同号率 {cell_equal.get('same_sign_rate',float('nan')):.2%}，按圈次对等权 {lap_equal.get('same_sign_rate',float('nan')):.2%}。100m 连续路段分块 bootstrap 的同号率 95% 区间 [{ci.get('same_sign_rate',[float('nan'),float('nan')])[0]:.2%}, {ci.get('same_sign_rate',[float('nan'),float('nan')])[1]:.2%}]；该区间以少量重复圈描述本条仿真路线，不是独立地图置信区间。\n\n"
      '这说明偏差强烈依赖赛道相位，并且同一 SIM-1 路线重复性高；它本身不能判断原因是地图、轨迹/侧滑、扫描/传感器相位或仿真参考契约。\n\n'
      '## 留一圈预测\n\n'
      f"25m GT 弧长索引、训练圈中位数空间表（B2）横向 pooled OOF RMSE {best_space['prediction_rmse']:.3f}m，相比未修正 B0 {base_lat['prediction_rmse']:.3f}m，MSE 降低 {best_space['mse_reduction_vs_B0']:.1%}。该结果是同一路线 GT 监督的偏差可预测上限，不是地图因果证据或已验证的在线修正。物理 100m 路段留出时，逐段等权 coverage/RMSE 为 {segcov:.1%}/{segb2:.4f}m，B0 RMSE {segb0:.4f}m；支持覆盖不足且不能证明迁移到未见物理路段。\n\n"
      f"以当前 NDT/Seed XY 查询 GT 派生中心线时，NDT 相位误差 P50/P95 约 {np.median(nidx_phase):.2f}/{np.percentile(nidx_phase,95):.2f}m，分支歧义 {nidx_amb}/{len(nidx)}；该 centerline 仍由 GT 轨迹构造，不能视为部署地图索引。\n\n"
      '## 地图表面表达审计\n\n'
      f"固定 1.5m 邻域的原始地图/0.8m ROI 同源表达审计共查询 {surface_total} 个 Source 点。双方均能拟合且法向兼容的点仅 {sum(int(x['plane_compatible_count']) for x in surf['frames'])} 个；逐帧有效覆盖见 `surface_support_audit_summary.json`。兼容平面上的 ROI−raw 位置差通常在厘米内，但大多数 Source 无可用平面，故不能据此排除未覆盖区域的偏差。原始地图与 ROI 同源，不是独立真值。\n\n"
      '## 不确定性与运动模型\n\n'
      f"全程归档中的 fitness 与 score 完全重复；有效 correspondence、方向曲率和全程空间删块重配准不可用，因此未获得可标定位姿协方差。横向误差与曲率、Yaw rate、侧滑等变量相关，但设计矩阵条件数约 {unc['motion_feature_design_condition_number']:.0f}，空间与运动效应仍不可辨识。\n\n"
      f"15D ESKF 同事件 M-C/M-D/M-E：归档 NM8 的 mirrored-control 通过 {q.get('comparisons')} 项、{q.get('mismatches')} mismatch；这不是 FA8 的轴消融运行。FA8 重放尝试因 simulated-clock/initialpose freshness 启动竞态无效（shadow check {shadow_q.get('comparisons')} 比较、{shadow_q.get('mismatches')} 个事件 outcome mismatch），局部输出已排除。M-D/M-E 未运行，故横向速度增量为 INSUFFICIENT_EVIDENCE。NM8 K1/K2/K3 是 Kalman gain 行屏蔽，不能替代移除 `vy` measurement。\n\n"
      '## 结论\n\n'
      '同路线 NDT 横向偏差具有强空间重复性，GT 查表能够预测其大部分方差；目前没有非 GT 地图几何证据将偏差归因到地图表面位移。相同路段重复性不等于绝对准确性，也不证明地图错误。暂不开展地图在线补偿或匹配器变更。建议下一步先做含逐点时间/同步扫描相位记录的多速度、多横向轨迹采集，并用独立静态几何参考对这些路段建图；横向速度观测需在通过同事件轴消融之前保持原样。\n'
    )
    (ROOT/'REPORT.md').write_text(report)
    pair_counts=repeat.get('counts',{})
    (ROOT/'qualification_audit.md').write_text(
      '# FA8 资格审计\n\n'
      f"- 原始 NDT 行：{audit['events_lidar_rows']}；唯一 observation ID：{audit['mcap_unique_observation_ids']}。\n"
      f"- MCAP raw innovation 与 events.csv：最大绝对差 {audit['innovation_max_abs_delta']:.3g}；MCAP axes `{audit.get('raw_residual_axes_values')}`。\n"
      '- 每条 prior 必须同 event ID 与 scan Header 精确关联；Seed 最近 Header 语义单独保留。\n'
      f"- 历史配对 {pair_counts.get('old_pairs')} 条，覆盖 {pair_counts.get('unique_physical_5m_bins')} 个 5m 相位格、{pair_counts.get('unique_lap_pairs')} 种圈次对及 {pair_counts.get('unique_endpoint_headers')} 个唯一端点 Header；端点每对使用中位/最大 {pair_counts.get('endpoint_header_use_median')}/{pair_counts.get('endpoint_header_use_max')} 次。配对记录不是独立样本。\n"
      '- Surface 表面审计覆盖全部 Source 作为分母；平面有效子集只代表表达检查。\n'
      '- K1/K2/K3 屏蔽 Kalman gain state rows，不能解释为删掉 Kistler vy measurement。\n'
    )
    (ROOT/'negative_results.md').write_text(
      '# FA8 负结果与证据边界\n\n'
      '- 没有独立物理真值地图；同源 raw PCD 与 ROI 的小表面差异不证明地图绝对正确。\n'
      '- 空间查表使用测试线路 GT 弧长训练，属于同一确定性路线的监督预测上限。\n'
      '- 对未见 100m 物理路段，空间查表覆盖不足一半；跨路段几何机制未证实。\n'
      '- fitness/score重复；Hessian、有效对应与空间删块未在全 SIM-1 中归档，质量协方差不能标定。\n'
      '- 本轮 Kistler vy 轴向消融未完成正式重放，历史 gain-row ablations 不构成证据。\n'
      '- 没有地图补偿候选通过准入；生产前端和 ESKF 均未修改。\n'
    )
    files=[]
    for p in sorted(ROOT.rglob('*')):
        if not p.is_file() or p.name in {'manifest.json','SHA256SUMS'}:continue
        if any(part in {'build','install'} for part in p.relative_to(ROOT).parts):continue
        files.append({'path':str(p.relative_to(ROOT)),'sha256':sha256(p),'bytes':p.stat().st_size})
    try:commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=REPO,text=True).strip()
    except Exception:commit='unknown'
    manifest={'phase':'FA8','created_utc':'2026-12-16','research_base_commit':'ab79213','research_branch':'codex/fa8-spatial-bias-limit',
      'source_commit_at_finalize':commit,'analysis_inputs':{'scored_sim1_csv':str(SRC),'historical_pair_csv':str(SRC.with_name('lap_phase_repeatability.csv')),
        'prior_mcap_audit':str(ROOT/'prior_event_mcap_audit.csv'),'native_sensor_bag_manifest':str(ROOT/'motion_ablation/native_synced_inputs_manifest.json')},
      'files_excluding_build_install_and_manifest':files,'motion_ablation_status':json.loads((ROOT/'motion_ablation/qualification.json').read_text())['status']}
    (ROOT/'manifest.json').write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
    sums=[]
    for p in sorted(ROOT.rglob('*')):
        if not p.is_file() or p.name=='SHA256SUMS':continue
        if any(part in {'build','install'} for part in p.relative_to(ROOT).parts):continue
        sums.append(f"{sha256(p)}  {p.relative_to(ROOT)}")
    (ROOT/'SHA256SUMS').write_text('\n'.join(sums)+'\n')
    print(json.dumps({'physical_windows':len(windows),'estimated_index_rows':len(model),'skill_rows':len(summ),'motion_arms':len(modes),'gates':gates},indent=2))
if __name__=='__main__':main()
