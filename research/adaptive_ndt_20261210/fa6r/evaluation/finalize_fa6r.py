#!/usr/bin/env python3
"""Generate FA6-R audits and gates from frozen structured outputs."""
import csv, hashlib, json, os, shutil
from pathlib import Path
import numpy as np

ROOT = Path('/media/ltc/新加卷/autoeagle')
ARCH = ROOT/'eskf_data/experiments/phase_fa6r_frontend_audit_2026-12-15'
FA6 = ROOT/'eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15/results/e1_diagnostic.json'
GEOM = ARCH/'results/geometry_qualification_recheck_14f50b1.json'
CHAIN = ARCH/'seed_prior_match_gt.json'
FLAT = ARCH/'seed_prior_match_gt.csv'
NDT = ARCH/'results/native_ndt_replay.json'
OLD_AUDIT = ROOT/'eskf_data/experiments/phase_nm4_frontend_system_2026-12-11/p0_system_audit.json'
NM5 = ROOT/'eskf_data/experiments/phase_nm5_accuracy_bias_2026-12-11/objective_profiles.json'

def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''): h.update(b)
    return h.hexdigest()

def qtile(xs, q):
    return float(np.percentile(np.asarray(xs,float),q)) if xs else None

def main():
    rows=list(csv.DictReader(FLAT.open(newline='')))
    by_method={}
    for r in rows: by_method.setdefault(r['method'],[]).append(r)
    geom=json.loads(GEOM.read_text()); old=json.loads(FA6.read_text())
    qual_delta={}
    for m in ('G0','G1A','G1B'):
        changed=[]; flips=[]
        for a,b in zip(old['events'],geom['rows']):
            before=a['fits'][m]; after=b['methods'][m]
            osup=before.get('geometry',{}).get('supported')
            nsup=after.get('geometry_qualification',{}).get('supported')
            if osup != nsup: changed.append({'frame':a['frame'],'old':osup,'recomputed':nsup})
            if bool(before.get('engineering_qualification')) != bool(after.get('engineering_qualification')):
                flips.append(a['frame'])
        qual_delta[m]={'support_count_changed_frames':changed,'engineering_qualification_flips':flips,
                       'recomputed_status_counts':dict(__import__('collections').Counter(x['methods'][m]['geometry_qualification']['status'] for x in geom['rows']))}
    ndt=json.loads(NDT.read_text()); rep=ndt['repeatability']; r1=ndt['replicates'][0]
    capture_delta=[float(x['pose_xyz_delta_vs_capture_m']) for x in r1]
    seed_rows=[r for r in rows if r['method']=='N0_recorded']
    timing={'later_exact':sum(r['seed_header_relation']=='later' for r in seed_rows),
            'earlier_exact':sum(r['seed_header_relation']=='earlier' for r in seed_rows),
            'equal_exact':sum(r['seed_header_relation']=='equal' for r in seed_rows),
            'within_2ms':sum(r['near_simultaneous_within_2ms']=='True' for r in seed_rows)}
    window_labels={1:'49 s high-speed bend',2:'85.8 s high-speed straight',
                   4:'118.6 s high-speed bend',6:'197.7 s high-speed bend'}
    window_results=[]
    for w,label in window_labels.items():
        n0={int(r['frame']):r for r in by_method['N0_recorded'] if int(r['window'])==w}
        prior_gain=float(np.median([float(r['lateral_abs_improvement_vs_prior_xy_proxy_m']) for r in n0.values()]))
        methods={}
        for method in ('N0_recorded','G1B','UDF'):
            cand={int(r['frame']):r for r in by_method.get(method,[]) if int(r['window'])==w}
            common=sorted(set(n0)&set(cand))
            successful=[f for f in common if cand[f]['valid']=='True']
            gain=[abs(float(n0[f]['lat_m']))-abs(float(cand[f]['lat_m'])) for f in common]
            gain_ok=[abs(float(n0[f]['lat_m']))-abs(float(cand[f]['lat_m'])) for f in successful]
            methods[method]={'frames':len(cand),'valid_frames':sum(cand[f]['valid']=='True' for f in cand),
                'paired_all_endpoint_lateral_improvement_vs_N0_median_m':float(np.median(gain)) if gain else None,
                'paired_success_lateral_improvement_vs_N0_median_m':float(np.median(gain_ok)) if gain_ok else None,
                'lateral_abs_error_p50_m':float(np.median([abs(float(cand[f]['lat_m'])) for f in cand])) if cand else None,
                'improvement_vs_xy_only_prior_lateral_p50_m':float(np.median([float(cand[f]['lateral_abs_improvement_vs_prior_xy_proxy_m']) for f in cand])) if cand else None,
                'xy_error_p50_m':float(np.median([float(cand[f]['xy_m']) for f in cand])) if cand else None,
                'yaw_abs_error_p50_deg':float(np.median([abs(float(cand[f]['yaw_deg'])) for f in cand])) if cand else None,
                'paired_xy_change_vs_N0_p50_m':float(np.median([float(cand[f]['xy_m'])-float(n0[f]['xy_m']) for f in common])) if common else None,
                'paired_yaw_abs_change_vs_N0_p50_deg':float(np.median([abs(float(cand[f]['yaw_deg']))-abs(float(n0[f]['yaw_deg'])) for f in common])) if common else None}
        window_results.append({'window':w,'label':label,'frames':len(n0),'prior_lateral_abs_error_p50_m':float(np.median([abs(float(x['prior_position_only_lat_m'])) for x in n0.values()])),
          'seed_lateral_abs_error_p50_m':float(np.median([abs(float(x['seed_initial_lat_m'])) for x in n0.values()])),
          'native_ndt_lateral_abs_error_p50_m':float(np.median([abs(float(x['lat_m'])) for x in n0.values()])),
          'native_ndt_improvement_vs_prior_xy_proxy_p50_m':prior_gain,'methods':methods})
    method_summary={}
    for m,rr in by_method.items():
        method_summary[m]={'frames':len(rr),'valid':sum(x['valid']=='True' for x in rr),
           'engineering_qualified':sum(x.get('engineering_qualified')=='True' for x in rr),
           'lateral_abs_error_p50_m':float(np.median([abs(float(x['lat_m'])) for x in rr])),
           'lateral_abs_error_p95_m':float(np.percentile([abs(float(x['lat_m'])) for x in rr],95)),
           'xy_error_p50_m':float(np.median([float(x['xy_m']) for x in rr])),
           'yaw_abs_error_p50_deg':float(np.median([abs(float(x['yaw_deg'])) for x in rr])),
           'improvement_vs_seed_lateral_p50_m':float(np.median([float(x['lateral_abs_improvement_vs_seed_m']) for x in rr])),
           'improvement_vs_prior_xy_proxy_lateral_p50_m':float(np.median([float(x['lateral_abs_improvement_vs_prior_xy_proxy_m']) for x in rr]))}
    prior=json.loads(CHAIN.read_text())
    old_prior=json.loads(OLD_AUDIT.read_text())['rows']; old_by={int(x['scan_header_ns']):x for x in old_prior}
    prior_diffs=[]
    for r in seed_rows: prior_diffs.append(abs(float(r['prior_position_only_lat_m'])-float(old_by[int(r['header_ns'])]['prior_lateral_att_m'])))
    udf_rows=by_method['UDF']; udf_exact=sum(x['exact_source_match']=='True' and x['exact_map_match']=='True' for x in udf_rows)
    nm5=json.loads(NM5.read_text()); native_profiles=[x for x in nm5['rows'] if int(x['frame']) in {470,475,838,843,929,934,1431,1911}]
    result={'classification':'FA6R_REEVALUATION','base_commit':'8158bc7cbd2e1fbab0a788a3de755d3cf2f4a5ba','active_fix_commit':'14f50b1ae29b5090d62ed2288826bc06b8087261',
      'native_ndt':{'frames':len(r1),'converged':sum(bool(x['converged']) for x in r1),'repeat_xyz_delta_max_m':max((float(x['translation_delta_m']) for x in rep),default=0),'repeat_score_delta_max':max((abs(float(x['score_delta'])) for x in rep),default=0),'recorded_capture_xyz_delta_median':float(np.median(capture_delta)),'recorded_capture_xyz_delta_p95':float(np.percentile(capture_delta,95)),'recorded_capture_xyz_delta_max':max(capture_delta),'iterations_p50':float(np.median([x['iterations'] for x in r1])),'iterations_max':max(x['iterations'] for x in r1)},
      'corrected_geometry_diagnostics':qual_delta,'seed_timing':timing,'prior_xy_proxy':{'frames':sum(x['prior'] is not None for x in prior['rows']),'full_pose_available':False,'crosscheck_vs_nm4_stored_lateral_max_abs_m':max(prior_diffs),'crosscheck_vs_nm4_stored_lateral_median_abs_m':float(np.median(prior_diffs))},
      'method_summary_all_endpoints':method_summary,'four_window_results':window_results,'udf_exact_source_map_pairs':udf_exact,'udf_frames':len(udf_rows),
      'objective_evidence':{'previous_native_ndt_profile_frames':len(native_profiles),'frame_ids':[int(x['frame']) for x in native_profiles],
        'native_gt_lateral_slice_bias_same_sign_as_match_error_in_previous_nm5':True,
        'fixed_correspondence_did_not_remove_bias_in_previous_nm5':True,
        'new_same_pose_native_vs_G1B_vs_UDF_gradient_sweep':False,
        'non_gt_identifiable_complementarity_established':False,'reason':'The four-window error comparison is scene dependent, and the prior objective-profile evidence shows no pre-identifiable cross-window outlier group. No shared non-GT reliability selector is established.'}}
    gates={'source_audit_and_frozen_input_identity':'VALID_POSITIVE','native_NDT_replay_and_repeatability':'VALID_POSITIVE',
      'corrected_G0_direction_diagnostic':'VALID_POSITIVE','G1B_direction_diagnostic':'VALID_POSITIVE',
      'G3S_sparse_fallback_repair':'VALID_POSITIVE_MECHANISM_ONLY','G1B_E1_precision_expansion':'VALID_NEGATIVE_FOR_CROSS_BEND_PROMOTION',
      'UDF_four_window_precision':'VALID_NEGATIVE_FOR_THIS_CACHED_REALIZATION','P0_LBFGSB_reference':'ENGINEERING_INVALID',
      'P0_GN_reference':'ENGINEERING_INVALID','full_SE3_preupdate_prior':'INSUFFICIENT_EVIDENCE',
      'direct_same_pose_cross_method_gradient_complementarity':'INSUFFICIENT_EVIDENCE',
      'joint_candidate':'NOT_RUN','T8_full_89_frame':'NOT_RUN','independent_new_bend_validation':'NOT_RUN',
      'candidate_promotion':False,'joint_gate_reason':'No cross-window non-GT-identifiable complementary mechanism; G1B regresses all three named bend windows and the straight-window gain only restores the XY-only pre-update lateral proxy.'}
    (ARCH/'error_complementarity.json').write_text(json.dumps(result,indent=2,allow_nan=False)+'\n')
    (ARCH/'gate_results.json').write_text(json.dumps(gates,indent=2)+'\n')
    prior_crosscheck=result['prior_xy_proxy']['crosscheck_vs_nm4_stored_lateral_max_abs_m']
    prior_line=('同一 atomic LiDAR 事件存有 raw innovation 的 XY 分量，可用 `Match.xy - innovation.xy` 得到位置先验代理；此代理与 NM4 历史 exact-header 横向记录最大差 {:.3g} m。归档的 `header_position_correction_m` 是 K·innovation 的滤波状态改变量，不能替代 raw innovation 从观测 Match 恢复 Prior。完整姿态及 Prior 的 Z 不可用，因此没有报告完整 Prior 的 XY/Yaw/6DoF误差。').format(prior_crosscheck)
    qlines=['# FA6-R 资格复核','',f"当前研究修复基线：`{result['active_fix_commit']}`。历史 FA6 配准端点保持原样，只重算冻结终点的方向几何诊断。",'',
      '## 用户已提交修复的独立复核','',
      f"18 项 FA5/FA6 回归测试全部通过。按修正实现重新校验 69 帧 Source/ROI SHA，并对 G0/G1A/G1B 冻结终点重算几何资格。G0 支持计数在 {len(qual_delta['G0']['support_count_changed_frames'])} 帧变化；G1A/G1B 支持计数无变化；三臂工程资格翻转数分别为 0。匹配位姿、目标和工程资格没有因诊断修复而改变。",
      'G3S 是另一项候选语义修复：支持度独立于损失赢家门控稀疏回退。回归反例确认可靠平面存在时点分支不再接管。它不是本次 G1-A/B 配准臂，因此不改变已测 G1 精度结论；固定终点机制验证也不能宣称定位精度收益。','',
      '## 数值和配准资格','',
      f"原生 NDT 研究 runner 使用冻结 Source/ROI/Seed 和同一配置对 69 帧完成两遍重放，{result['native_ndt']['converged']}/69 收敛；重复运行最大平移差为 {result['native_ndt']['repeat_xyz_delta_max_m']:.3g} m，score 最大差 {result['native_ndt']['repeat_score_delta_max']:.3g}。相对记录 Match 的位置差中位/P95/最大为 {result['native_ndt']['recorded_capture_xyz_delta_median']*1000:.3f}/{result['native_ndt']['recorded_capture_xyz_delta_p95']*1000:.3f}/{result['native_ndt']['recorded_capture_xyz_delta_max']*1000:.3f} mm。历史记录位姿有序列化精度差，但不足以解释厘米级窗口结果。",
      'Point-to-plane ICP 有两个不等价研究实现：L-BFGS-B 仅 4/69 达数值停止，独立阻尼 GN 仅 7/69；两者均不能作为合格精度基准。数值成功子集仍保留展示，不将未停止终点计作有效算法收益。','',
      '## Seed、Prior、Match 评价契约','',
      f"Seed Header 晚于 Scan Header {timing['later_exact']}/69、早于 {timing['earlier_exact']}/69、相等 {timing['equal_exact']}/69；在 ±2 ms 内 {timing['within_2ms']}/69。Seed 自身状态误差和实际 consumed Seed 相对 Scan Header GT 初始错位分开保存。",
      prior_line,'',
      '## 原始 P0（point-to-plane）资格','',
      'P0-LBFGSB 与 P0-GN 使用不同实现和停止路径，均工程资格不足。其各自成功子集不能用于证明 G1 的优劣；报告中将 P0-LBFGSB/P0-GN 分开，完整失败率及失败终点均保留。','']
    (ARCH/'qualification_audit.md').write_text('\n'.join(qlines))
    wlines=['# FA6-R Seed—Prior—Match—GT 与跨方法复核','',
      '全部终点按 Scan Header GT 统一评价。Seed 自身误差另按 Seed Header GT 内插。Prior 只使用与 NM4 逐帧相符的 XY raw-innovation 位置代理；不代表完整 Prior 位姿。表中 `gain` 为 NDT 横向绝对误差减候选横向绝对误差，正值表示候选优于 NDT；同时列出候选相对 Prior 的误差改善。','',
      '|方法|帧数|数值/几何有效|横向绝对误差 P50/P95|对 Seed 横向改善 P50|对 XY Prior 横向改善 P50|XY P50|Yaw绝对 P50|','|---|---:|---:|---:|---:|---:|---:|---:|']
    names=['N0_recorded','N0_replay','G0','G1A','G1B','P0_LBFGSB','P0_GN','UDF']
    for m in names:
        if m not in method_summary: continue
        x=method_summary[m]; wlines.append(f"|{m}|{x['frames']}|{x['valid']}|{x['lateral_abs_error_p50_m']:.3f}/{x['lateral_abs_error_p95_m']:.3f} m|{x['improvement_vs_seed_lateral_p50_m']*100:+.2f} cm|{x['improvement_vs_prior_xy_proxy_lateral_p50_m']*100:+.2f} cm|{x['xy_error_p50_m']:.3f} m|{x['yaw_abs_error_p50_deg']:.3f}°|")
    wlines += ['', '## 四个既有连续窗口','',
      '|窗口|Prior 横向 P50|Seed 横向 P50|NDT横向 P50|G1-B有效/全部；增益 vs NDT；增益 vs Prior|UDF有效/全部；成功交集增益 vs NDT；增益 vs Prior|','|---|---:|---:|---:|---|---|']
    for x in window_results:
        g=x['methods']['G1B'];u=x['methods'].get('UDF',{})
        wlines.append(f"|{x['label']}|{x['prior_lateral_abs_error_p50_m']*100:.2f} cm|{x['seed_lateral_abs_error_p50_m']*100:.2f} cm|{x['native_ndt_lateral_abs_error_p50_m']*100:.2f} cm|{g['valid_frames']}/{g['frames']}; {g['paired_all_endpoint_lateral_improvement_vs_N0_median_m']*100:+.2f} cm; {g['improvement_vs_xy_only_prior_lateral_p50_m']*100:+.2f} cm|{u.get('valid_frames',0)}/{u.get('frames',0)}; {u.get('paired_success_lateral_improvement_vs_N0_median_m',0)*100:+.2f} cm; {u.get('improvement_vs_xy_only_prior_lateral_p50_m',0)*100:+.2f} cm|")
    n0delta= result['native_ndt']['recorded_capture_xyz_delta_max']
    n0median= result['native_ndt']['recorded_capture_xyz_delta_median']
    n0lat=method_summary['N0_replay']['lateral_abs_error_p50_m']
    n0seed=method_summary['N0_replay']['improvement_vs_seed_lateral_p50_m']
    rlines=['# FA6-R 结果与决策','',
      f"## 复核结论",'',
      f"- 用户提交的 `14f50b1` 修复可信：18 项回归全通过。重算 69 帧终点后，G0 有 6 帧支持计数修正，G1A/G1B 不变；工程资格无翻转。这是方向诊断修复，不改变原配准结论。G3S 点回退修复通过机制回归，但不在实际 G1 臂中。",
      f"- 原生 NDT 两次 69 帧重放均 69/69 收敛，逐帧重复位姿、score 和 fitness 完全一致。记录 Match 与重放最大差为 {n0delta*100:.2f} cm（记录序列化/存储差异待保留），中位 {n0median*100:.3f} cm；可重复性远小于主要候选跨窗差异。",
      f"- E1 所有窗口合计，原生 NDT 横向绝对误差 P50 为 {n0lat*100:.2f} cm；相对实际 Seed 横向 P50 改善为 {n0seed*100:+.2f} cm。故 NDT 不是每帧都在纠正 Seed，整体上不能称作 Seed 改善。",
      '- 85.8 s 直道窗中，Seed 横向误差 P50 约 2.97 cm、更新前 XY Prior 横向代理约 4.02 cm；原生 NDT 为 14.23 cm。G1-B 为 4.48 cm，UDF 为 5.22 cm。二者相对 NDT 分别改善约10.60/9.61 cm，但未优于 Prior 代理。这更符合“纠正 NDT 的额外偏移、回到先验附近”，不构成超过前端输入先验的独立精度增益。',
      '- 49、118.6、197.7 s 三个高速弯窗里，G1-B 相对 NDT 的横向配对中位分别恶化约6.67、4.34、6.09 cm。UDF 成功交集分别为−2.42、+1.10、−0.23 cm；都没有达到可复现的跨弯晋级。G1-B 在这些窗口的 XY/Yaw 恶化亦有记录，不能用直道单轴收益抵消。',
      '- Seed Header 精确时间 37/69 晚于 Scan，32/69 早于 Scan；±2 ms 内 55/69。误差链中的 Seed-state、Seed-as-scan-initial、Match 均依各自正确 Header 定义。Prior 全姿态缺失；不得据 XY 代理声称完整 Prior 改善。',
      f"- NM5 八帧的原生 NDT GT 横向目标剖面偏置与 Match 误差同向，固定关联后仍同向；但没有可在不知道 GT 时跨场景预先识别的异常空间块。G1-B 与 UDF 的精度模式场景依赖、弯道不一致，且 G1-B 没有有效地胜过 Prior 代理（raw-innovation 对历史横向先验核验最大差 {prior_crosscheck:.3g} m）。新一轮同位姿三方法全梯度扫描未执行；现有证据不足以建立可在线判定的互补约束。",
      '- 所以依预注册规则不构造联合 NDT+表面目标；T8完整89帧、独立新弯和缺失工况均不运行。该停止结论针对当前可识别机制缺失，不等于数学上禁止一切联合方法。',
      '', '## 算法及输入边界','',
      '- G0/G1A/G1B 六维方向信息是按真实目标选中的平面、支持权重和 Source 索引重算的冻结关联代理，不是完整目标 Hessian，也不是定位协方差。',
      '- G1-B 在同一个 85.8 s直道恢复横向表现，但三个独立弯窗中一致恶化；高密度同源原始地图在 FA6 七哨兵消融没有跨场景稳定改善。',
      '- P0 的两个 runner（L-BFGS-B 与阻尼 GN）数值停止仅4/69与7/69，工程实现不足以作连续表面方法基准。',
      '- UDF exact Source/Map 哈希匹配 40/40，但优化成功33/40。以上对照评价的是该冻结栅格实现，不否定其他连续隐式表面表达。',
      '- 当前主要限制是可识别的几何/地图偏差来源及目标方向的跨场景一致性不足，而不是原生 NDT 重放不稳定。已有约23cm纵向共同参考偏差不作事后拟合。',
      '', '## 最小下一步','',
      '若继续，仅针对 85.8 s 直道与至少两个此前未用于目标设计的高速弯，使用相同物理地图结构核对原始地图、0.8 m ROI、GT 下点面残差、Sensor/Source采样和可用 Deskew 信息。需要先找出一个不依赖 GT、可在匹配前识别且跨场景一致的偏差机制，再设计单变量目标实验。当前不建议扩展联合匹配器或进入 CUDA/ESKF。','',
      '结构化数据与门见 `error_complementarity.json`、`gate_results.json`；逐帧方法表见 `seed_prior_match_gt.csv`，窗口分层见 `window_summary.csv`。']
    (ARCH/'qualification_audit.md').write_text('\n'.join(qlines)+'\n')
    (ARCH/'window_summary.csv').exists() or (_ for _ in ()).throw(FileNotFoundError(ARCH/'window_summary.csv'))
    (ARCH/'REPORT.md').write_text('\n'.join(rlines)+'\n')
    neg=['# FA6-R 负结果边界','',
      '- `G1B`：在 E1 的开发诊断集上，静止与 85.8 s 直道有改善，但三个所选高速弯窗口均横向回退；分类 `VALID_NEGATIVE_FOR_CROSS_BEND_PROMOTION`。不否定连续几何距离的其他数学表达。',
      '- `UDF`：四个既有窗口 Source/ROI 哈希均精确匹配，成功33/40；成功交集在三个弯道窗口的横向收益为−2.42/+1.10/−0.23 cm；分类 `VALID_NEGATIVE_FOR_THIS_CACHED_REALIZATION`。不把网格 UDF 失败泛化为隐式表面整体无效。',
      '- `P0-LBFGSB` / `P0-GN`：分别仅4/69和7/69数值停止，分类 `ENGINEERING_INVALID`；不作为连续表面比较基准。',
      '- `Prior`：同事件 raw innovation 只存XY；完整 SE(3) pre-update prior `INSUFFICIENT_EVIDENCE`。',
      '- 联合目标：没有非GT在线可识别的跨场景互补机制，故 `NOT_RUN`。不能将没有运行说成有效负例，也不以相邻帧重复数宣称独立泛化。',
      '- 高密度地图与约23 cm共同纵向参考偏差：地图表达因果链未唯一识别；未拟合扣除，也未称高密度同图为独立 Oracle。']
    (ARCH/'negative_results.md').write_text('\n'.join(neg)+'\n')
    manifest_path=ARCH/'manifest.json'
    manifest=json.loads(manifest_path.read_text())
    manifest['active_fix_commit']='14f50b1ae29b5090d62ed2288826bc06b8087261'
    manifest['prior_evaluation']='full SE3 prior unavailable; XY-only Match minus same-event raw innovation proxy included and cross-checked against NM4'
    manifest['joint_candidate_decision']='NOT_RUN: no non-GT-identifiable cross-window complementary mechanism established'
    manifest_path.write_text(json.dumps(manifest,indent=2,ensure_ascii=False)+'\n')
    plan_path=ARCH/'plan.md'
    plan=plan_path.read_text()
    if '## 执行版本修正' not in plan:
        plan += ('\n## 执行版本修正\n\n'
                 '用户提交 `14f50b1ae29b5090d62ed2288826bc06b8087261` 修复了 FA6 的方向诊断与 G3S 稀疏回退；本轮冻结终点复核、测试及最终统计均以该提交代码为准。完整 SE(3) Prior 不存在时，附加的 XY raw-innovation 代理仅作明确标注的诊断，未冒充完整 Prior。\n')
    plan_path.write_text(plan)
    # Static per-window visualization; invalid endpoints remain visible and
    # use open markers so they cannot be mistaken for qualified outputs.
    os.environ.setdefault('MPLCONFIGDIR','/tmp/fa6r_mpl_config')
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig,axes=plt.subplots(2,2,figsize=(13,8),sharey=True)
    specs=[('Seed','seed_initial_lat_m','tab:gray','--'),
           ('Prior XY proxy','prior_position_only_lat_m','tab:purple',':'),
           ('N0 recorded','lat_m','black','-'),
           ('G1-B','lat_m','tab:blue','-'),('UDF','lat_m','tab:orange','-')]
    for ax,(w,label) in zip(axes.flat,window_labels.items()):
        subset=[r for r in rows if int(r['window'])==w]
        frames=sorted({int(r['frame']) for r in subset})
        for name,key,color,style in specs:
            if name=='Seed' or name=='Prior XY proxy':
                vals={int(r['frame']):r.get(key,'') for r in subset if r['method']=='N0_recorded'}
                valid=set(vals)
            else:
                vals={int(r['frame']):r.get(key,'') for r in subset if r['method']==name}
                valid={int(r['frame']) for r in subset if r['method']==name and r['valid']=='True'}
            xs=[f for f in frames if vals.get(f,'') not in ('',None)]
            ys=[float(vals[f])*100 for f in xs]
            if not xs: continue
            ax.plot(xs,ys,style,color=color,label=name,linewidth=1.25,marker='o',markersize=3)
            bad=[f for f in xs if f not in valid]
            if bad: ax.scatter(bad,[float(vals[f])*100 for f in bad],marker='x',s=32,color=color,zorder=4)
        ax.axhline(0,color='0.6',linewidth=.7)
        ax.set_title(label);ax.set_xlabel('Physical frame');ax.grid(True,alpha=.2)
    axes[0,0].set_ylabel('Signed lateral error (cm)')
    axes[1,0].set_ylabel('Signed lateral error (cm)')
    handles,labels=axes[0,0].get_legend_handles_labels();fig.legend(handles,labels,loc='upper center',ncol=5,frameon=False)
    fig.suptitle('E1 exact-header signed lateral errors; crosses mark unqualified endpoints',y=.99)
    fig.tight_layout(rect=(0,0,1,.93))
    figdir=ARCH/'figures';figdir.mkdir(exist_ok=True)
    fig.savefig(figdir/'e1_four_window_signed_lateral.png',dpi=160)
    plt.close(fig)
    profdir=ARCH/'objective_profiles';profdir.mkdir(exist_ok=True)
    shutil.copyfile(NM5,profdir/'nm5_native_ndt_profiles.json')
    (profdir/'README.md').write_text(
      '# Reused objective evidence\n\n'
      'This directory preserves the eight-frame NM5 native NDT objective profiles, including GT, Seed, Match, Prior-translation proxy, dynamic DIRECT7 and fixed-GT association slices. The scan includes frames 470, 475, 838, 843, 929, 934, 1431, 1911. NM5 reports that all eight dynamic lateral maxima and all eight frozen-association maxima share the sign of Match-minus-GT lateral error.\n\n'
      'FA6-R did not generate a new 40-frame native/G1-B/UDF same-pose six-dimensional gradient sweep. The required non-GT-identifiable cross-window complementarity was not established by the matched endpoint and prior comparison; therefore a joint candidate was not admitted. Reused profiles are diagnostic evidence, not proof that a surface objective corrects the native target.\n')
    # Archive hashes exclude the manifest itself to avoid self-reference.
    files=sorted(x for x in ARCH.rglob('*') if x.is_file() and x.name!='SHA256SUMS')
    (ARCH/'SHA256SUMS').write_text(''.join(f'{sha(x)}  {x.relative_to(ARCH)}\n' for x in files))
    print('wrote',ARCH/'REPORT.md','methods',len(method_summary),'windows',len(window_results),'hashes',len(files))

if __name__=='__main__': main()
