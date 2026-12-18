#!/usr/bin/env python3
"""Generate FA7 gate, comparison tables, reports and archive checksums from measured results."""
import csv,json,hashlib,math,statistics,subprocess,sys
from pathlib import Path
import numpy as np
ARCH=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15');ROOT=Path(__file__).resolve().parents[4]
def loadj(p):
 with open(p) as f:return json.load(f)
def rows(p):
 with open(p,newline='') as f:return list(csv.DictReader(f))
def writecsv(p,rs):
 if rs:
  with open(p,'w',newline='') as f:
   fields=list(dict.fromkeys(k for x in rs for k in x));w=csv.DictWriter(f,fieldnames=fields,extrasaction='ignore');w.writeheader();w.writerows(rs)
def q(v):return float(np.percentile(v,95)) if len(v) else None
def main():
 # Header-time paired dual-arm SIM-1 comparisons in prespecified time windows.
 tr=rows(ARCH/'sim1_spatial/header_scored_trajectories.csv');writecsv(ARCH/'track_spatial_bias.csv',tr);init=1796629149.193364;times=[49.,85.8,118.6,197.7];phys=['bend_A','straight','bend_B_lap1','bend_B_lap2'];table=[]
 def met(rs,key):
  x=np.asarray([float(r[key]) for r in rs]);return {'signed_median':float(np.median(x)),'abs_p50':float(np.median(np.abs(x))),'abs_p95':float(np.percentile(np.abs(x),95)),'rmse':float(np.sqrt(np.mean(x*x)))}
 for tm,scene in zip(times,phys):
  for method in ('ESKF','production_EKF'):
   rr=[r for r in tr if r['method']==method and abs((int(r['header_ns'])*1e-9-init)-tm)<=.5]
   if not rr:raise ValueError(f'missing SIM1 window {tm} {method}')
   lat=met(rr,'lateral_m');long=met(rr,'longitudinal_m');xy=met(rr,'xy_m');yaw=met(rr,'yaw_error_deg')
   table.append({'window_time_s':tm,'physical_scene':scene,'method':method,'n':len(rr),'lateral_signed_p50_m':lat['signed_median'],'lateral_abs_p50_m':lat['abs_p50'],'lateral_abs_p95_m':lat['abs_p95'],'long_signed_p50_m':long['signed_median'],'long_abs_p95_m':long['abs_p95'],'xy_p50_m':xy['abs_p50'],'xy_p95_m':xy['abs_p95'],'yaw_signed_p50_deg':yaw['signed_median'],'yaw_abs_p50_deg':yaw['abs_p50'],'yaw_abs_p95_deg':yaw['abs_p95'],'gt_speed_median_mps':float(np.median([float(r['speed_mps']) for r in rr])),'gt_curvature_abs_median_inv_m':float(np.median([abs(float(r['curvature_inv_m'])) for r in rr])),'gt_sideslip_abs_median_deg':float(np.median([abs(float(r['gt_sideslip_beta_deg'])) for r in rr]))})
 writecsv(ARCH/'physical_bend_comparison.csv',table)
 # P4 basin summary (each arm has explicit zero-offset anchor).
 p4=rows(ARCH/'seed_perturbation/seed_perturbation.csv');p4sum=[]
 for method in ('NDT','UDF','G1B'):
  mr=[x for x in p4 if x['method']==method];succ=sum((x['native_converged']=='True' if method=='NDT' else x['optimizer_success']=='True') for x in mr)
  for w in (1,2,3,5):
   rr=[x for x in mr if int(x['window'])==w];nom=next(x for x in rr if x['perturbation_type']=='none');xydev=[]
   for x in rr:
    if x is nom:continue
    xydev.append(math.hypot(float(x['final_lat_error_m'])-float(nom['final_lat_error_m']),float(x['final_long_error_m'])-float(nom['final_long_error_m'])))
   pert=[x for x in rr if x['perturbation_type'] in ('lat_m','yaw_deg')]
   p4sum.append({'method':method,'window':w,'frame':int(nom['physical_frame_id']),'total_runs':len(rr),'nominal_lat_error_m':float(nom['final_lat_error_m']),'nominal_xy_error_m':float(nom['final_xy_error_m']),'nominal_yaw_error_deg':float(nom['final_yaw_error_deg']),'perturbed_endpoint_xy_spread_median_m':float(np.median(xydev)),'perturbed_endpoint_xy_spread_max_m':float(max(xydev)),'perturbed_runs_improving_abs_lat':sum(abs(float(x['final_lat_error_m']))<abs(float(x['perturbed_seed_lat_error_m'])) for x in pert),'perturbed_runs':len(pert),'method_success_count_all_scenes':succ,'method_run_count_all_scenes':len(mr)})
 writecsv(ARCH/'seed_perturbation/seed_perturbation_summary.csv',p4sum)
 # Motion A/B paired open-loop result summary.
 motion=rows(ARCH/'motion/motion_prediction.csv');ms=[]
 for h in (.1,.5,1.,2.,5.,10.):
  for model in ('M-A_vx_yaw','M-B_vx_vy_yaw'):
   rr=[x for x in motion if abs(float(x['horizon_s'])-h)<1e-9 and x['model']==model]
   ms.append({'horizon_s':h,'model':model,'n_anchors':len(rr),'lateral_abs_p50_m':float(np.median([abs(float(x['lateral_error_m'])) for x in rr])),'lateral_abs_p95_m':float(np.percentile([abs(float(x['lateral_error_m'])) for x in rr],95)),'xy_p50_m':float(np.median([float(x['xy_error_m']) for x in rr])),'yaw_abs_p50_deg':float(np.median([abs(float(x['yaw_error_deg'])) for x in rr])),'scope':'five preregistered anchors; two repeat-bend anchors are not independent'})
 writecsv(ARCH/'motion/motion_model_summary.csv',ms)
 # Keep requested top-level table aliases as plain copies for discovery.
 import shutil
 shutil.copyfile(ARCH/'motion/motion_prediction.csv',ARCH/'motion_prediction.csv')
 shutil.copyfile(ARCH/'seed_perturbation/seed_perturbation.csv',ARCH/'seed_to_match.csv')
 # Critical audit classification.
 p2=loadj(ARCH/'objective_profiles/same_pose_objectives.json');frames=p2['frames'];prior=loadj(ARCH/'prior_reconstruction.json');mathv=loadj(ARCH/'objective_profiles/math_validation.json');geo=loadj(ARCH/'geometry_residuals.json');
 p4_success={m:sum((x['native_converged']=='True' if m=='NDT' else x['optimizer_success']=='True') for x in p4 if x['method']==m) for m in ('NDT','UDF','G1B')}
 gate={'phase':'FA7 + FA7-M','basis_commit':'a8bfdaf9754603aefbe293aeac7f85400aee5c80','P0_evaluation_qualification':'VALID_POSITIVE','P0_prior_reconstruction':'VALID_POSITIVE','P1_full_sim1_state_spatial_comparison':'VALID_POSITIVE_EXPLORATORY','P1_physical_route_lap_segmentation':'INSUFFICIENT_EVIDENCE_APPROXIMATE_SPATIAL_BINS_ONLY','P2_same_pose_objective_gradient_profiles':'VALID_POSITIVE_DIAGNOSTIC','P3_same_origin_map_density_residual':'VALID_POSITIVE_DENSITY_DIAGNOSTIC_NOT_PHYSICAL_MAP_VALIDATION','P4_seed_perturbation':'VALID_DIAGNOSTIC_NOT_ACCURACY_PROMOTION','FA7_joint_candidate':'NOT_RUN_NO_NON_GT_ONLINE_IDENTIFIABLE_COMPLEMENTARITY_GATE','FA7M_M0_source_audit':'VALID_POSITIVE','FA7M_M1_header_time_dual_arm':'VALID_POSITIVE_SYSTEM_LEVEL_NOT_CAUSAL','FA7M_M2_MA_MB_open_loop':'ENGINEERING_INVALID_SUPERSEDED_WRONG_SIM_LEVER','FA7M_MC_MD_ME_native_ablation':'NOT_RUN','FA7M_M4_motion_seed_to_ndt':'NOT_RUN','production_config_or_eskf_changes':False,
      'counts':{'E1_error_chain_rows':len(rows(ARCH/'seed_prior_match_gt.csv')),'P2_frames':len(frames),'P2_all_pcl_direct7_key_identity_mismatches':sum(f['native_identity_audit']['direct7_identity_mismatch_points'] for f in frames),'P2_full_gradient_pose_method_records':len(rows(ARCH/'objective_profiles/same_pose_objectives.csv')),'P4_seed_perturbation_runs':len(p4),'P4_success_counts':p4_success,'P4_scenes':len({int(x['window']) for x in p4}),'raw_map_source_points':geo['rows'][0]['raw_map_points_total'],'raw_map_sha256':geo['raw_map_sha256']},
      'limits':['E1/T8 remain historical development/regression data, not independent holdout.','SIM-1 spatial recurrence uses rounded 1m XY plus heading bins with >30s separation, not a complete lap segmentation.','FA7-M M-A/M-B is open-loop planar sensitivity; no native C/D/E ESKF variants were run.','No joint objective added because GT-conditioned gradient complementarity was not accompanied by a non-GT online-identifiable selector.','No absolute covariance, CUDA or production ESKF integration.']}
 (ARCH/'gate_results.json').write_text(json.dumps(gate,indent=2,allow_nan=False)+'\n')
 # Motion source audit and concise evidence.
 (ARCH/'motion_model_audit.md').write_text('''# FA7-M motion evidence requalification

The historical FA7-M open-loop A/B result used a 1.557m lever arm derived from the production racing URDF. FA7-R confirms that SIM-1 instead uses the SIM-specific 3.157m base_link-to-Kistler lever arm from the SIM xacro, raw input bag TF, run YAML, and runtime log. The old FA7-M A/B numerical comparison is therefore `ENGINEERING_INVALID` for SIM-1 motion attribution and is superseded by the corrected FA7-R run. Do not regenerate the old M-A/M-B conclusion from the former arm.

The production EKF source audit and system-level Header-time comparison remain historical observations, but neither identifies the causal role of Kistler vy. Same-event native 15D ESKF full/vy-removed/IMU-only ablations and motion-derived NDT seeds were not run. See the FA7-R report for the corrected contract and admissible motion evidence.
''')
 # Qualification findings and no-candidate mathematical decision.
 errrows=rows(ARCH/'seed_prior_match_gt.csv');small_seed=[x for x in errrows if x['N0_replay_valid']=='True' and abs(float(x['consumed_seed_scan_gt_lat_m']))<.05];worse_match=sum(abs(float(x['N0_replay_lat_m']))>abs(float(x['consumed_seed_scan_gt_lat_m'])) for x in errrows if x['N0_replay_valid']=='True');small_seed_n=len(small_seed);small_seed_pulled=sum(abs(float(x['N0_replay_lat_m']))>=.05 for x in small_seed)
 (ARCH/'qualification_audit.md').write_text(f'''# FA7 资格复核

- `N0_recorded`、`N0_replay`、`N0_repeat`、G0/G1-B、UDF 的结果状态、共同输入身份和方法各自资格按 FA6-R 结构化记录分开保存；不把全部终点与合格子集混算。优先错误链表为 `{len(errrows)}` 个 exact Header 行。
- FA6-R Prior 原数据只有 XY 代理。本轮从 E1 MCAP 用 `(Scan Header, observation_id)` 关联 raw innovation，重建 pre-update base_link position 与 orientation；最大 innovation 闭环差为 `{max(x['reconstructed_innovation_max_abs_error'] for x in prior['rows']):.3g}`，Prior完整6DoF可评价。Seed(Header)晚于Scan `{sum(x['seed_header_relation']=='later' for x in errrows)}`帧，早于Scan `{sum(x['seed_header_relation']=='earlier' for x in errrows)}`帧，其他 Header关系按结构化记录单独保留。
- FA6-R 两处修复沿用：方向诊断用匹配目标真正获胜的结构/权重/索引；稀疏回退由几何可靠支持独立门控。没有从旧错误分支继续候选开发。
- 初期 P2 Gaussian key 由 mean 推断的实现不合格，所有 `{len(frames)}` 帧重新导出实际PCL voxel key并重算；`direct7_identity_mismatch_points={sum(f['native_identity_audit']['direct7_identity_mismatch_points'] for f in frames)}`。Native score reproduction `{len(mathv['native_score_reproduction'])}` 个检查最大相对差 `{max(x['relative_difference'] for x in mathv['native_score_reproduction']):.3g}`。
- P2对 `{len(frames)}`帧、每帧6个位姿及3个目标具备输入身份；逐条目标/梯度记录 `{len(rows(ARCH/'objective_profiles/same_pose_objectives.csv'))}` 条，实际PCL DIRECT7身份不匹配 `{sum(f['native_identity_audit']['direct7_identity_mismatch_points'] for f in frames)}`。三方法全6维梯度与固定姿态剖面已产出；补充四个物理场景的粗网格 nuisance relaxation。Nuisance relaxation仅两步，不是profile likelihood。Native score reproduction `{len(mathv['native_score_reproduction'])}`个检查最大相对差 `{max(x['relative_difference'] for x in mathv['native_score_reproduction']):.3g}`。
- P3物理 route segmentation/跨圈完整曲线为近似 bins；同源 raw-vs-ROI最近邻差异只评估地图密度，不满足真实物理地图偏差验证。
- P4优化器输出是 basin诊断，NDT使用原生PCL NDT-OMP，UDF/G1-B使用同一 scaled L-BFGS-B研究优化器。它们不能用不同优化器success作直接工程资格排序。
- 候选联合准入未通过：目前辨识出的方向差异依赖 GT 纠偏方向，不能从非GT在线几何量预先识别；不构造联合目标。
''')
 (ARCH/'candidate_math.md').write_text('''# FA7 联合候选决定

本轮未新增 joint objective。P2确实发现 NDT 与连续场在若干 NDT终点同位姿梯度方向不同，但“哪个梯度更接近GT纠偏”只能离线评价；尚无跨物理场景可重复、在线可获得且不依赖GT的选择量。直接组合会重用同一Source/同一固定地图，且没有统计独立性或残差尺度标定依据。故不设经验权重、不把两目标/Hessian当独立信息、不将组合称作概率融合。

最小后续若要继续：先在独立地图/观测与独立弯道上证明某个非GT几何质量量能预报哪一目标局部偏置，再进行单一 joint 受控优化。当前结论为 `NOT_RUN`（候选准入条件未满足），不是所有数学组合均无效。
''')
 # Rerun-able report narrative is generated from tables above. More detailed interpretations are human-authored below.
 window_rows=rows(ARCH/'window_summary.csv');pairs=[]
 for win in (1,2,4,6):
  fs=[f for f in frames if f['window']==win];
  for method,pose in [('UDF','udf_endpoint'),('G1B','g1b_endpoint')]:
   imp=[abs(f['poses']['ndt_match']['gt_error']['lat_m'])-abs(f['poses'][pose]['gt_error']['lat_m']) for f in fs]
   pairs.append((win,method,float(np.median(imp))))
 p2desc='\n'.join(f'- Window {w} {m} minus NDT absolute lateral error (positive = improved): paired median {v*100:+.2f} cm.' for w,m,v in pairs)
 p4txt='; '.join(f"{m} {p4_success[m]}/{sum(x['method']==m for x in p4)} converged/success" for m in ('NDT','UDF','G1B'))
 rawrows=geo['rows'];dens='; '.join(f"frame {x['frame']}: raw-vs-ROI nearest median {x['raw_nn_p50_m']:.3f}/{x['roi_nn_p50_m']:.3f}m" for x in rawrows)
 p2fd={x['method']:x for x in loadj(ARCH/'objective_profiles/math_validation_summary.json')['gradient_summary']}
 chain=loadj(ARCH/'seed_prior_match_summary.json');cs={x['method']:x for x in chain['rows']};n0cs=cs['N0_replay'];g1cs=cs['G1B'];udfcs=cs['UDF']
 high={}
 for method in ('ESKF','production_EKF'):
  hh=[x for x in tr if x['method']==method and float(x['speed_mps'])>=25 and abs(float(x['curvature_inv_m']))>=.005]
  high[method]={'n':len(hh),'lat_p95':float(np.percentile([abs(float(x['lateral_m'])) for x in hh],95)),'yaw_p95':float(np.percentile([abs(float(x['yaw_error_deg'])) for x in hh],95))}
 growth=[]
 for w in (4,6):
  ff=sorted([f for f in frames if f['window']==w],key=lambda x:x['header_ns'])
  for m,pn in [('NDT','ndt_match'),('UDF','udf_endpoint'),('G1B','g1b_endpoint')]:
   y=[f['poses'][pn]['gt_error']['lat_m'] for f in ff];growth.append(f"window {w} {m} {y[0]*100:+.1f}→{y[-1]*100:+.1f} cm (Δ{(y[-1]-y[0])*100:+.1f}cm)")
 growth_text='; '.join(growth)
 mslookup={(round(float(x['horizon_s']),1),x['model']):x for x in ms}
 motiontext='; '.join(f"{h:g}s lateral |error| median M-A/M-B {mslookup[(h,'M-A_vx_yaw')]['lateral_abs_p50_m']:.3f}/{mslookup[(h,'M-B_vx_vy_yaw')]['lateral_abs_p50_m']:.3f}m" for h in (.5,1.,2.,5.,10.))
 errrows=rows(ARCH/'seed_prior_match_gt.csv')
 small_seed=[x for x in errrows if x['N0_replay_valid']=='True' and abs(float(x['consumed_seed_scan_gt_lat_m']))<.05]
 ndt_worse_n=sum(abs(float(x['N0_replay_lat_m']))>abs(float(x['consumed_seed_scan_gt_lat_m'])) for x in errrows if x['N0_replay_valid']=='True')
 small_seed_pulled=sum(abs(float(x['N0_replay_lat_m']))>=.05 for x in small_seed)
 objective_rows=len(rows(ARCH/'objective_profiles/same_pose_objectives.csv'))
 udf_gt_deltas=[f['evaluations']['ndt_match']['UDF']['actual_1cm_gt_direction_cost_delta'] for f in frames]
 udf_gt_decrease=sum(x<0 for x in udf_gt_deltas)
 repeat_bins=loadj(ARCH/'sim1_spatial/cross_lap_spatial_bins.json')['repeated_bins']
 repeat_medians={m:float(np.median([x['lap_repeat_range_m'] for x in repeat_bins if x['method']==m])) for m in ('ESKF','production_EKF') if any(x['method']==m for x in repeat_bins)}
 repeat_p95={m:float(np.percentile([x['lap_repeat_range_m'] for x in repeat_bins if x['method']==m],95)) for m in ('ESKF','production_EKF') if any(x['method']==m for x in repeat_bins)}
 p4_scenes=len({int(x['window']) for x in p4})
 report=f'''# Phase FA7 + FA7-M 结果报告\n\n基线 `{gate['basis_commit']}`；研究分支 `codex/fa7-spatial-bias`。历史 FA7-M 1.557m 杆臂结果已由 FA7-R 判为 `ENGINEERING_INVALID` 并替换为SIM专用3.157m复核，不应从该旧结果推断运动模型优劣。仅写研究 worktree 与外置归档，没有改生产定位、ESKF、默认配置、原始 bag 或地图，没有 push。主要结果由外置结构化逐帧记录生成。\n\n## 结论\n\n1. FA6-R 修复后的诊断可信度得到复核。E1 {len(errrows)}个事件的 Prior 由 MCAP 同 Header/observation id raw innovation 重建，最大6D innovation复算差 `{max(x['reconstructed_innovation_max_abs_error'] for x in prior['rows']):.3g}`；Seed Header 晚于 Scan 的 `{sum(x['seed_header_relation']=='later' for x in rows(ARCH/'seed_prior_match_gt.csv'))}` 帧与较早的 `{sum(x['seed_header_relation']=='earlier' for x in rows(ARCH/'seed_prior_match_gt.csv'))}` 帧已区分。重建 Prior 的完整姿态可用，与旧 FA6-R 只具 XY prior 代理的结论不同。E1全{len(errrows)}帧 NDT相对 consumed Seed 的横向绝对误差配对改善中位 `{n0cs['lat_gain_vs_seed_median_m']*100:+.2f}`cm（正值改善），{ndt_worse_n}帧变差；在{len(small_seed)}个初始横向误差小于5cm的帧中，{small_seed_pulled}个NDT终点超过5cm。NDT相对更新前Prior的横向改善中位 `{n0cs['lat_gain_vs_prior_median_m']*100:+.2f}`cm。G1-B和UDF有效输出各自为 `{g1cs['valid_rows']}`/`{udfcs['valid_rows']}`，分别只在`{g1cs['lat_improved_vs_seed_rows']}`和`{udfcs['lat_improved_vs_seed_rows']}`帧上相对Seed横向变好；这说明匹配器常将原本横向较准的Seed拉偏。\n2. 118.6s/197.7s 属于同一物理弯道重复经过，原报告 Gaussian key IoU 约99.1%；它们不能充当两个独立弯道。SIM-1 以 1m GT XY + 航向近似分箱的重复空间点显示 ESKF 横向误差复现范围中位约 {repeat_medians.get('ESKF',float('nan'))*100:.2f}cm、生产 EKF 约{repeat_medians.get('production_EKF',float('nan'))*100:.2f}cm；生产 EKF 的 P95 重复范围为 {repeat_p95.get('production_EKF',float('nan')):.3f}m。该分箱不是完整赛道圈次分割，运动及圈次因素仍可能混杂。118.6/197.7s同一弯两个E1窗口中，NDT横向误差各从 `{next(x for x in frames if x['window']==4)['poses']['ndt_match']['gt_error']['lat_m']*100:+.1f}` 到 `{next(x for x in sorted([x for x in frames if x['window']==4],key=lambda x:x['header_ns'])[-1:])['poses']['ndt_match']['gt_error']['lat_m']*100:+.1f}`cm及 `{next(x for x in sorted([x for x in frames if x['window']==6],key=lambda x:x['header_ns'])[:1])['poses']['ndt_match']['gt_error']['lat_m']*100:+.1f}` 到 `{next(x for x in sorted([x for x in frames if x['window']==6],key=lambda x:x['header_ns'])[-1:])['poses']['ndt_match']['gt_error']['lat_m']*100:+.1f}`cm，UDF亦分别增长约7–9cm；Seed/Prior在对应窗维持近零横误差。增长摘要：{growth_text}。这支持匹配终点存在可重复同向偏差，但不能区分地图、采样/时间及共同目标偏差。\n3. 同位姿方向分析实际执行{len(frames)}帧、6个固定姿态、3目标，共{objective_rows}条目标/梯度记录；补充固定切片与局部 nuisance relaxation 的剖面。Native PCL DIRECT7 精确 key 对照累计 mismatch={sum(f['native_identity_audit']['direct7_identity_mismatch_points'] for f in frames)}，{len(mathv['native_score_reproduction'])}个 Native score 复算检查最大相对差 `{max(x['relative_difference'] for x in mathv['native_score_reproduction']):.3g}`。误差阶梯中，NDT 与 UDF/G1-B 在 NDT终点常出现方向分歧；UDF 的 1cm 朝GT试探在{len({f['window'] for f in frames})}个历史窗口的{udf_gt_decrease}/{len(udf_gt_deltas)}帧降低其目标，但这是GT事后诊断，不构成可在线识别的选择器。\n4. 实际端点收益仍高度场景依赖：\n{p2desc}\n   Window 4/6 是同一物理弯。G1-B 在 bend_A 与重复 bend_B 明显拉偏；UDF 在弯窗收益小或没有，直道收益明显。没有满足“多独立弯道 + 非GT可识别互补”的 joint 准入条件，因此没有实现联合目标。\n5. GT下同源原始地图与冻结0.8m ROI的最近邻残差对比显示 ROI密度降低时 Source→map 最近距离中位增大（{dens}）。原始地图由同一 Yas-North 地图降采样关系产生，距离优势是密度效应，不是独立物理真值或定位精度证明。\n6. Seed 扰动在{p4_scenes}个预选场景完成{len(p4)}次配准（使用预注册扰动矩阵）；{p4txt}。NDT与UDF在多数扰动初值回到较紧终点簇，G1-B在不同弯窗的终点离散明显，存在盆地敏感性。它验证收敛域差异，不证明某方法的绝对精度普遍更好。\n7. 生产 EKF 源码确实使用六状态平面模型和仅 `vx,wz` 速度量测；converter 发布 Kistler 双轴，但生产 EKF measurement update 不用 `vy`。系统级 SIM-1 高速弯横向 P95 为 ESKF `{high['ESKF']['lat_p95']:.3f}`m（n={high['ESKF']['n']}）、生产 EKF `{high['production_EKF']['lat_p95']:.3f}`m（n={high['production_EKF']['n']}）；不能将该差异归因到一个运动方程。经 URDF 杆臂修正的 M-A/M-B仅为开环参考：{motiontext}；M-B短时弯道有局部改善，直道/另一弯有退化；原生 ESKF C/D/E因果消融及运动 Seed→NDT未执行。\n\n## 数学与数值资格\n\n- NDT objective 为负原生 DIRECT7 score；右扰动与 translation/rotation 以 Source RMS 杠杆臂统一尺度。精确 C++/PCL key 导出验证 DIRECT7 identities，消除了此前通过 mean 值反推 key 的实现错误；该无效旧结果不参与本报告。\n- 六维解析梯度在局部平滑处做中心有限差分。NDT/UDF/G1B 的汇总中位归一误差分别约 `{p2fd['NDT']['median_scaled_fd_error']:.2g}` / `{p2fd['UDF']['median_scaled_fd_error']:.2g}` / `{p2fd['G1B']['median_scaled_fd_error']:.2g}`。全体最大值受 DIRECT7、UDF cell 与结构/支持边界跨越影响，不能当作光滑区错误；NDT光滑检查接近机器误差，UDF/G1B中位亦在小误差范围。边界探针独立作为非光滑诊断，未拿局部二阶曲率解释为协方差。\n- 结构分解、权重梯度、有限支持转场梯度均来自 G1-B 实际获胜结构和真实 Source index。目标方向与GT纠偏方向的相似度仅作离线归因。\n\n## 运动因果边界\n\nM1按两个运行各自真实 Header 插值同一 GT，而非按CSV行号。其系统差异真实存在，但车速、地图位置、侧滑、航向误差和运行时序相互相关；完整圈次/物理段匹配仍为近似。M2只隔离同一 yaw/vx 下是否积分修正后的 `vy`；5个 anchor 中 118.6/197.7s 同一弯道重复，不视为独立样本。无严格同初态 15D ESKF C/D/E 事件回放时，不能因 M-B某些短窗改善建议替换模型。\n\n## 证据与复现\n\n- 同位姿目标与梯度：`objective_profiles/same_pose_objectives.json`、`same_pose_objectives.csv`。\n- 固定/松弛剖面：`objective_profiles/lateral_yaw_profiles.json`、`objective_profiles/nuisance_lateral_yaw_profiles.json`。\n- 完整E1误差链：`seed_prior_match_gt.csv`、`prior_reconstruction.json`、`validity_sets.json`。\n- 跨圈/运动：`track_spatial_bias.csv`、`cross_lap_repeatability.json`、`physical_bend_comparison.csv`、`motion/motion_prediction.csv`。\n- Seed盆地：`seed_perturbation/seed_perturbation.csv`。\n- 地图几何密度：`geometry_residuals.csv/json`。\n- 分类：`gate_results.json`、`negative_results.md`；全量散列：`SHA256SUMS`。\n- 研究工具：`research/adaptive_ndt_20261210/fa7/`。大体积数据和完整运行记录留在本阶段外置目录。\n\n复现核心命令：\n\n```sh\npython3 research/adaptive_ndt_20261210/fa7/evaluation/aggregate_fa7_results.py\npython3 research/adaptive_ndt_20261210/fa7/evaluation/validate_same_pose_math.py\npython3 research/adaptive_ndt_20261210/fa7/evaluation/seed_perturbation_diagnostic.py\npython3 research/adaptive_ndt_20261210/fa7/evaluation/geometry_residuals.py\npython3 research/adaptive_ndt_20261210/fa7/evaluation/finalize_fa7.py\n```\n\n'''
 report=report.rstrip()+'\n'
 (ARCH/'REPORT.md').write_text(report)
 neg='''# FA7 负结果与证据边界\n\n- `VALID_NEGATIVE`: FA6-G1B 没有跨高速弯稳定收益；同位姿四窗诊断中两次不同算法端点方向/收益交换，G1B 多窗横向误差增大。\n- `VALID_NEGATIVE`: 当前证据不准入 NDT+UDF/G1B 联合目标；梯度方向差异只在GT事后评价中显露，尚未找到可从非GT在线信息识别的场景选择器。\n- `VALID_NEGATIVE`: 生产 EKF 在 SIM-1 高速弯系统误差高于 ESKF，但不能把差异归因于 `vy` 缺失；本轮 M-A/B 结果场景混合。\n- `INSUFFICIENT_EVIDENCE`: 赛道空间偏差与速度/曲率不能完全解耦。重复 1m XY+航向 bins 是近似轨迹重复性，不是精确lap/segment map。\n- `INSUFFICIENT_EVIDENCE`: 原始同源地图最近邻距离优于0.8m ROI只能证明点密度影响，不能代表绝对物理地图偏差。独立静态参考表面与跨圈独立建图验证未完成。\n- `NOT_RUN`: 15D同初态 M-C（全ESKF）、M-D（仅去Kistler vy行）、M-E（IMU-only）原生同步对照；NM8 K1/K2/K3不是这个单变量。\n- `NOT_RUN`: 经资格化的生产EKF/研究运动预测Seed投入原生NDT的 M4，因为此前的开环 A/B未达到原生同步事件身份资格。\n- `NOT_RUN`: FA7新联合目标、连续开发/独立留出、损伤遮挡及实时/CUDA/ESKF接入。\n\n已发现并排除无效证据：第一次 P2 诊断按 Gaussian mean 反推 voxel key，造成 key/关联审计失效。改用 PCL `getLeafCenter(kv.first)` 和原生 per-point DIRECT7 key 后，四窗40帧重新计算，所有 identity mismatch 为零；旧输出不用于任何结论。\n'''
 (ARCH/'negative_results.md').write_text(neg)
 # Create figures if matplotlib is available.
 try:
  import matplotlib;matplotlib.use('Agg');import matplotlib.pyplot as plt
  er=rows(ARCH/'seed_prior_match_gt.csv');t0=1796629149.193364;x=np.array([(int(r['header_ns'])*1e-9-t0) for r in er]);fig,ax=plt.subplots(2,2,figsize=(14,8),sharex=True)
  for name,col,label in [('consumed_seed_scan_gt_lat_m','#777777','Seed'),('prior_scan_gt_xy_lat_m','#d62728','Prior (raw innovation)'),('N0_replay_lat_m','#1f77b4','NDT'),('G1B_lat_m','#2ca02c','G1-B'),('UDF_lat_m','#9467bd','UDF')]:
   if name in er[0] and any(r.get(name,'') for r in er):ax[0,0].plot(x,[float(r[name]) if r.get(name,'') else np.nan for r in er],'.-',ms=3,label=label,color=col)
  for name,col,label in [('consumed_seed_scan_gt_long_m','#777777','Seed'),('prior_scan_gt_xy_long_m','#d62728','Prior (raw innovation)'),('N0_replay_long_m','#1f77b4','NDT'),('G1B_long_m','#2ca02c','G1-B'),('UDF_long_m','#9467bd','UDF')]:
   if name in er[0]:ax[0,1].plot(x,[float(r[name]) if r.get(name,'') else np.nan for r in er],'.-',ms=3,label=label,color=col)
  for name,col,label in [('consumed_seed_scan_gt_xy_m','#777777','Seed'),('prior_scan_gt_xy_xy_m','#d62728','Prior (raw innovation)'),('N0_replay_xy_m','#1f77b4','NDT'),('G1B_xy_m','#2ca02c','G1-B'),('UDF_xy_m','#9467bd','UDF')]:
   if name in er[0]:ax[1,0].plot(x,[float(r[name]) if r.get(name,'') else np.nan for r in er],'.-',ms=3,label=label,color=col)
  for name,col,label in [('consumed_seed_scan_gt_yaw_deg','#777777','Seed'),('prior_scan_gt_yaw_deg','#d62728','Prior'),('N0_replay_yaw_deg','#1f77b4','NDT'),('G1B_yaw_deg','#2ca02c','G1-B'),('UDF_yaw_deg','#9467bd','UDF')]:
   if name in er[0]:ax[1,1].plot(x,[float(r[name]) if r.get(name,'') else np.nan for r in er],'.-',ms=3,label=label,color=col)
  titles=['Signed lateral error (m)','Signed longitudinal error (m)','XY error (m)','Signed yaw error (deg)']
  for a,title in zip(ax.flat,titles):a.set_title(title);a.grid(alpha=.25);a.legend(fontsize=7,ncol=2)
  for a in ax[1,:]:a.set_xlabel('SIM-0 time from initialization (s)')
  fig.suptitle(f"FA7 E1 Seed / same-Header Prior / Match / GT error chain ({len(er)} events)");fig.tight_layout();(ARCH/'figures').mkdir(exist_ok=True);fig.savefig(ARCH/'figures/seed_prior_match_gt.png',dpi=150);plt.close(fig)
  raw=rows(ARCH/'sim1_spatial/header_scored_trajectories.csv');fig,axs=plt.subplots(1,2,figsize=(13,5))
  for a,method in zip(axs,['ESKF','production_EKF']):
   rr=[r for i,r in enumerate(raw) if r['method']==method and i%25==0];sc=a.scatter([float(r['gt_x']) for r in rr],[float(r['gt_y']) for r in rr],c=[float(r['lateral_m']) for r in rr],s=5,cmap='coolwarm',vmin=-.5,vmax=.5);a.set_aspect('equal');a.set_title(method+' signed lateral error (sampled 1/25)');a.set_xlabel('GT x (m)');a.set_ylabel('GT y (m)');fig.colorbar(sc,ax=a,label='lateral error (m)')
  fig.tight_layout();fig.savefig(ARCH/'figures/sim1_spatial_bias.png',dpi=150);plt.close(fig)
 except Exception as e:
  (ARCH/'figures_unavailable.txt').write_text(f'figure generation unavailable: {type(e).__name__}: {e}\n')
 # Copy concise phase report to docs and source entry.
 docs=ROOT/'docs/adaptive_ndt_20261210';docs.mkdir(parents=True,exist_ok=True);(docs/'FA7_SPATIAL_BIAS_RESULTS.md').write_text(report)
 # Update RESEARCH_INDEX and phase README minimally, idempotent.
 idx=ROOT/'docs/RESEARCH_INDEX.md';s=idx.read_text() if idx.exists() else '# Localization Research Index\n'
 section=f'## Phase FA7: spatial bias, objective complementarity and motion model checks (2026-12-15)\n\nFA7 replays exact E1 Seed/Prior/Match/GT chains, performs same-pose NDT/UDF/G1-B gradients/profiles on {len(frames)} frozen frames, and tests {len(p4)} seed perturbations on the manifest-defined windows. 118.6/197.7 s are one physical bend; no non-GT online-identifiable complementarity was found, so no joint matcher was promoted. A same-origin raw map vs 0.8m ROI nearest-distance check shows representation-density effects but is not an oracle map. FA7-M verifies the production EKF planar equations and converter path; open-loop M-A/M-B shows mixed scene/horizon effects, while native 15D vy-only ablation and motion-Seed-to-NDT remain NOT_RUN. See [FA7 report](adaptive_ndt_20261210/FA7_SPATIAL_BIAS_RESULTS.md), [FA7 source](../research/adaptive_ndt_20261210/fa7/README.md), and [external archive](</media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15/REPORT.md>).\n\n'
 if '## Phase FA7:' not in s:idx.write_text(section+s)
 readme=docs/'README.md';r=readme.read_text() if readme.exists() else '# Adaptive NDT Research\n'
 if 'FA7_SPATIAL_BIAS_RESULTS.md' not in r:r+='\n## FA7\n\nSee [FA7 spatial bias, complementarity and motion model results](FA7_SPATIAL_BIAS_RESULTS.md).\n'
 readme.write_text(r)
 # Record actual execution provenance and deviations from the frozen plan.
 import platform
 manifest_path=ARCH/'manifest.json'
 manifest=json.loads(manifest_path.read_text()) if manifest_path.exists() else {}
 code_root=ROOT/'research/adaptive_ndt_20261210/fa7'
 code_hashes={}
 for source in sorted(p for p in code_root.rglob('*') if p.is_file() and '__pycache__' not in p.parts):
  code_hashes[str(source.relative_to(ROOT))]=hashlib.sha256(source.read_bytes()).hexdigest()
 manifest.update({'completed_at_local_date':'2026-12-15','python_version':platform.python_version(),
  'executed_commands':['extract_prior_and_rebuild_qualification.py','build.sh','export_native_gaussians.py','same_pose_objective_analysis.py','validate_same_pose_math.py','aggregate_fa7_results.py','nuisance_profile_diagnostic.py','seed_perturbation_diagnostic.py','geometry_residuals.py','sim1_spatial_dual_arm.py','motion_kinematic_ab.py','finalize_fa7.py'],
  'source_sha256':code_hashes,'gate_results':gate,
  'plan_deviations':['P2 gradients use right-body SE(3) perturbations with a shared Source-RMS translation/rotation scale; the preregistration text said left/map perturbations. All compared methods and poses use the same corrected convention.','SIM-1 physical route identity uses approximate repeated spatial bins; a full lap/segment reconstruction remains insufficient.','FA7-M native 15D C/D/E and M4 were not run because no qualified same-event, same-initial-state replay was available.']})
 manifest_path.write_text(json.dumps(manifest,indent=2,allow_nan=False)+'\n')
 plan_path=ARCH/'plan.md'
 plan=plan_path.read_text()
 completion=f'''\n\n## Execution status (2026-12-15)\n\n- P0 exact Seed/Prior/Match/GT qualification: completed; E1 has {len(rows(ARCH/'seed_prior_match_gt.csv'))} exact Header/observation joins and full Prior pose reconstruction.\n- P1 SIM-1 dual-arm spatial comparison: completed as exploratory; full physical lap segmentation is insufficient, so approximate bins are not treated as independent track segments.\n- P2 same-pose NDT/UDF/G1-B objective and gradient analysis: completed on {len(frames)} frozen frames and six poses per frame; the corrected native PCL key audit reports {sum(f['native_identity_audit']['direct7_identity_mismatch_points'] for f in frames)} DIRECT7 identity mismatches.\n- P3 same-origin raw-map versus frozen-ROI residual analysis: completed as density diagnostic, not as independent physical map validation.\n- P4 Seed perturbation: completed on {len(p4)} runs across {len({int(x['window']) for x in p4})} manifest-defined windows; interpreted as basin sensitivity only.\n- P5 joint-candidate gate: not admitted because no non-GT online-identifiable complementarity selector was established.\n- FA7-M M0/M1/M-A/M-B: source audit, Header-time system comparison and five-anchor open-loop comparison completed. Native 15D M-C/M-D/M-E and motion-Seed-to-NDT remain NOT_RUN for lack of qualified same-event replay.\n- No production, map, bag, default-config or ESKF changes; no push.\n'''
 if '## Execution status (2026-12-15)' not in plan:plan_path.write_text(plan+completion)
 # SHA all archived files except manifest itself to avoid recursive checksum.
 lines=[]
 for path in sorted(x for x in ARCH.rglob('*') if x.is_file() and x.name!='SHA256SUMS'):
  h=hashlib.sha256()
  with open(path,'rb') as f:
   for chunk in iter(lambda:f.read(1<<20),b''):h.update(chunk)
  lines.append(f'{h.hexdigest()}  {path.relative_to(ARCH)}')
 (ARCH/'SHA256SUMS').write_text('\n'.join(lines)+'\n')
 print('finalized',len(table),'bend rows',len(p4),'perturbation rows',len(lines),'SHA entries')
if __name__=='__main__':main()
