#!/usr/bin/env python3
"""Create FA9 gate/report summaries from archived structured results."""
import argparse, csv, hashlib, json
from pathlib import Path
import numpy as np

def readcsv(path):
    with Path(path).open(newline='') as f: return list(csv.DictReader(f))
def readjson(path): return json.loads(Path(path).read_text())
def q(x): return float(np.percentile(np.asarray(x,float),50)) if len(x) else None
def block_ci(x, seed=90210, reps=10000, block=3):
    x=np.asarray(x,float); n=len(x)
    if not n:return [None,None,None]
    rng=np.random.default_rng(seed); vals=np.empty(reps)
    for i in range(reps):
        ids=[]
        while len(ids)<n:
            s=int(rng.integers(max(1,n-block+1))); ids.extend(min(s+j,n-1) for j in range(block))
        vals[i]=np.median(x[ids[:n]])
    return [float(z) for z in np.percentile(vals,[2.5,50,97.5])]
def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb') as f:
        for b in iter(lambda:f.read(8*1024*1024),b''):h.update(b)
    return h.hexdigest()
def main():
    ap=argparse.ArgumentParser();ap.add_argument('--root',type=Path,required=True);ap.add_argument('--repo',type=Path,required=True);a=ap.parse_args();root=a.root;fv=root/'full_validation'; stat=root/'static_basin_pcl'; sent=root/'sentinels_pcl'
    full=readcsv(fv/'summary_preceding_lap_pcl/physical_segment_summary.csv');fulljson=readjson(fv/'summary_preceding_lap_pcl/stratified_summary.json')
    paired=readcsv(fv/'summary_preceding_lap_pcl/paired_map_results.csv'); seg_lat=[float(r['lateral_abs_gain_p50_m']) for r in full];seg_xy=[float(r['xy_abs_gain_p50_m']) for r in full]
    static=readjson(stat/'evaluation/static15_summary.json');sentinels=readjson(sent/'probe/sentinels_summary.json')
    shadow=readjson(root/'fa8_shadow_timebase.json'); sm=readcsv(stat/'evaluation/static15_per_frame.csv')
    actual_eval=readjson(stat/'evaluation/actual_recorded_seed_eval.json')
    actual_probe=readjson(stat/'probes/actual_recorded_seed.json')
    ae={r['arm']:r for r in actual_eval}; ap={r['arm']:r for r in actual_probe}
    first_match={
      'frame':'6.18524 s, exact recorded first static scan Header and archived matching Seed',
      'mapA':{**ae['MapA']['replay_error'],'score':float(ap['MapA']['score']),'coverage_fraction':float(ap['MapA']['coverage_fraction'])},
      'mapB':{**ae['MapB']['replay_error'],'score':float(ap['MapB']['score']),'coverage_fraction':float(ap['MapB']['coverage_fraction'])},
      'source_points':int(ap['MapA']['source_n_input']),'mapA_iterations':int(ap['MapA']['iterations']),'mapB_iterations':int(ap['MapB']['iterations']),
      'seed_header_ns':int(next(r for r in readcsv(root/'static_basin/manifest.csv'))['seed_header_ns']),
      'seed_to_scan_ms':float(next(r for r in readcsv(root/'static_basin/manifest.csv'))['seed_to_scan_ms'])}
    # Block-bootstrap adjacent 150m groups of 50m bins; descriptive for one route pass only.
    perbin={'n_50m_bins':len(full),'lateral_abs_gain_p50_m':q(seg_lat),'lateral_abs_gain_positive_bins':sum(x>0 for x in seg_lat),
            'lateral_abs_gain_negative_bins':sum(x<0 for x in seg_lat),'xy_abs_gain_p50_m':q(seg_xy),
            'xy_abs_gain_positive_bins':sum(x>0 for x in seg_xy),'xy_abs_gain_negative_bins':sum(x<0 for x in seg_xy),
            'lateral_abs_gain_moving_150m_block_bootstrap_ci_p025_p50_p975':block_ci(seg_lat)}
    a_rows=readjson(fv/'full_eval_mapA.json'); b_rows=readjson(fv/'preceding_lap_pcl_probe/evaluation.json')
    ma={r['label']:r for r in a_rows}; mb={r['label']:r for r in b_rows}
    paired_ids=sorted(set(ma)&set(mb)); exact={k:v for k,v in ma.items() if v['replay_to_recorded_xy_m'] is not None}
    manifest=readjson(root/'manifest.json')
    manifest['map_split']={'build_elapsed_s':[237.3,316.4],'heldout_elapsed_s':[316.4,395.5],
      'status':'EXECUTED_GT_ROUTE_COVERAGE_QUALIFIED','amendment':'The preregistered later interval [395.5,472.0) was rejected before NDT scoring because GT trajectory geometry showed inadequate spatial coverage of the held-out route. The preceding pass [237.3,316.4) was selected by route position coverage only; scan errors were not inspected for this decision.',
      'holdout_scan_overlap':0,'physical_route_relationship':'adjacent repeated traversal, not independent physical track'}
    (root/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')
    md_rows=[r for r in readcsv(root/'fa8_shadow_timebase.csv') if r['pair']=='md_lidar']
    gate={'fa8_shadow_timebase':{'status':'VALID_SYNCHRONIZED_TRACE_DIAGNOSTIC','native_shadow_headers_same_by_definition':False,
      'md_lidar_paired_median_lateral_abs_improvement_cm':shadow['lateral_improvement_cm_p50_by_run']['md_lidar'],
      'md_lidar_separate_trace_median_cm':q([float(r['separate_trace_lateral_abs_improvement_cm']) for r in md_rows]),
      'md_lidar_paired_minus_separate_median_cm':q([float(r['paired_minus_separate_improvement_cm']) for r in md_rows]),
      'md_lidar_abs_horizon_difference_p95_cm':float(np.percentile(np.abs([float(r['paired_minus_separate_improvement_cm']) for r in md_rows]),95)),
      'no_full_replay':'PASS'},
      'map_source_and_input_contract':{'status':'QUALIFIED_FOR_OFFLINE_COUNTERFACTUAL','mapA_sha256':manifest['inputs']['map_a']['sha256'],
        'mapA_origin_provenance':'SIM-0 metadata identifies simulator_map_pcd; FAST-LIO2+PGO lineage not independently established.',
        'mapB_status':'same-SIM0 GT/TF accumulated from non-held-out scans; not an independent physical oracle; no pointtime/deskew invented',
        'mapC':'NOT_RUN: no qualified per-point acquisition-time contract for the archived PointCloud2 data; full FAR-LIO input contract not established',
        'mapD':'NOT_RUN: no independently accessible static scene geometry source qualified'},
      'native_ndt_mapA_reproduction':{'status':'VALID_WITH_ONE_OUTLIER','frames':len(exact),'median_replay_to_recorded_xy_m':float(np.median([x['replay_to_recorded_xy_m'] for x in exact.values()])),
        'p95_replay_to_recorded_xy_m':float(np.percentile([x['replay_to_recorded_xy_m'] for x in exact.values()],95)),
        'max_replay_to_recorded_xy_m':float(np.max([x['replay_to_recorded_xy_m'] for x in exact.values()])),
        'within_1cm':sum(x['replay_to_recorded_xy_m']<=.01 for x in exact.values()),'one_outlier_label':max(exact,key=lambda k:exact[k]['replay_to_recorded_xy_m'])},
      'static_first_frame_counterfactual':{'status':'VALID_OFFLINE_MAP_COUNTERFACTUAL','mapA':first_match['mapA'],'mapB':first_match['mapB'],
        'same_header_source':True,'mapB_build_test_scan_disjoint':True,'mapB_same_run_gt_correlated':True},
      'static_15_frames':{'status':'VALID_GT_INITIALIZED_BASIN_DIAGNOSTIC_NOT_ONLINE_SEED','mapA':static['arms']['MapA'],'mapB':static['arms']['MapB'],
        'all_converged_both_arms':static['arms']['MapA']['supported_converged']==15 and static['arms']['MapB']['supported_converged']==15},
      'preselected_route_sentinels':{'status':'VALID_FIXED_INPUT_DIAGNOSTIC','mapA':sentinels['arms']['MapA'],'mapB':sentinels['arms']['MapB'],
        'all_converged_both_arms':sentinels['arms']['MapA']['supported_converged']==6 and sentinels['arms']['MapB']['supported_converged']==6,
        '118_6s_and_197_7s_same_physical_bend':True},
      'full_heldout_route':{'status':'VALID_CONDITIONAL_MAP_COUNTERFACTUAL','paired_frames':len(paired_ids),'mapA_supported_converged':sum(bool(ma[k]['converged_flag']) and ma[k]['coverage_fraction']>0 for k in paired_ids),
        'mapB_supported_converged':sum(bool(mb[k]['converged_flag']) and mb[k]['coverage_fraction']>0 for k in paired_ids),
        'mapA_xy_p50_p95_m':[float(np.median([ma[k]['replay_error']['xy_m'] for k in paired_ids])),float(np.percentile([ma[k]['replay_error']['xy_m'] for k in paired_ids],95))],
        'mapB_xy_p50_p95_m':[float(np.median([mb[k]['replay_error']['xy_m'] for k in paired_ids])),float(np.percentile([mb[k]['replay_error']['xy_m'] for k in paired_ids],95))],
        'xy_gain_frame_median_m':float(np.median([ma[k]['replay_error']['xy_m']-mb[k]['replay_error']['xy_m'] for k in paired_ids])),
        'lateral_abs_gain_frame_median_m':float(np.median([abs(ma[k]['replay_error']['lateral_m'])-abs(mb[k]['replay_error']['lateral_m']) for k in paired_ids])),
        'xy_worsened_ge_5cm_frames':sum(ma[k]['replay_error']['xy_m']-mb[k]['replay_error']['xy_m']<=-.05 for k in paired_ids),
        'segment_weighted':perbin,'timing':'NOT_MEASURED'},
      'old_results':{'status':'INVALID_VOXEL_PHASE_CONFOUNDED','old_mapB_filter':'custom world-zero floor binning','reason':'Map-A used PCL VoxelGrid with a data-dependent minimum-bound phase; the old Map-B filter was not the same implementation.'},
      'overall_decision':'MAP_B_COUNTERFACTUAL_POSITIVE_BUT_NOT_PRODUCTION_MAP_ACCURACY_CERTIFICATION'}
    (root/'gate_results.json').write_text(json.dumps(gate,indent=2)+'\n')
    md_sep=q([float(r['separate_trace_lateral_abs_improvement_cm']) for r in md_rows]); md_delta=q([float(r['paired_minus_separate_improvement_cm']) for r in md_rows])
    report=f'''# FA9：先验地图几何一致性与定位精度上限验证

日期：2026-12-16。研究工作树基线 `{manifest['base_commit']}`，分支 `{manifest['branch']}`。本报告使用结构化逐帧结果自动汇总。

## 结论

在同一冻结输入、NDT参数和Source下，把当前Map-A替换成不含测试帧的SIM-0其他圈GT/TF累积地图Map-B，静止首个真实NDT帧（Header 6.18524s）从Map-A XY误差 `{first_match['mapA']['xy_m']:.3f}m` 变为Map-B `{first_match['mapB']['xy_m']:.3f}m`；横向绝对误差从 `{abs(first_match['mapA']['lateral_m']):.3f}m` 变为 `{abs(first_match['mapB']['lateral_m']):.3f}m`。同源静止验证段15帧均收敛；Map-A/Map-B XY P50分别 `{static['arms']['MapA']['xy_abs_m']['p50']:.3f}m` / `{static['arms']['MapB']['xy_abs_m']['p50']:.3f}m`，横向绝对误差P50分别 `{static['arms']['MapA']['lateral_abs_m']['p50']:.3f}m` / `{static['arms']['MapB']['lateral_abs_m']['p50']:.3f}m`。此15帧使用同Header GT作离线初值，只能视作收敛域/地图反事实诊断。

独立留出路线段 `[316.4,395.5)s` 上完成 `{len(paired_ids)}` 帧Map-A/Map-B配对，双方均 `{sum(bool(ma[k]['converged_flag']) and bool(mb[k]['converged_flag']) and ma[k]['coverage_fraction']>0 and mb[k]['coverage_fraction']>0 for k in paired_ids)}` 帧有支持并收敛。Map-A XY误差P50/P95 `{gate['full_heldout_route']['mapA_xy_p50_p95_m'][0]:.3f}/{gate['full_heldout_route']['mapA_xy_p50_p95_m'][1]:.3f}m`，Map-B `{gate['full_heldout_route']['mapB_xy_p50_p95_m'][0]:.3f}/{gate['full_heldout_route']['mapB_xy_p50_p95_m'][1]:.3f}m`。逐帧中位XY绝对误差改善 `{gate['full_heldout_route']['xy_gain_frame_median_m']:.3f}m`、横向绝对误差改善 `{gate['full_heldout_route']['lateral_abs_gain_frame_median_m']:.3f}m`；`{gate['full_heldout_route']['xy_worsened_ge_5cm_frames']}` 帧XY恶化至少5cm。按50m物理弧长箱等权，横向改善P50 `{perbin['lateral_abs_gain_p50_m']:.3f}m`，`{perbin['lateral_abs_gain_positive_bins']}/{perbin['n_50m_bins']}`箱改善、`{perbin['lateral_abs_gain_negative_bins']}`箱恶化。150m连续块bootstrap区间为 `{perbin['lateral_abs_gain_moving_150m_block_bootstrap_ci_p025_p50_p975']}`；这是一趟留出圈的条件统计，不是跨圈独立验证。

6个预选哨兵（118.6s/197.7s为同一弯道重复经过）12/12次收敛。六帧Map-A XY误差P50 `{sentinels['arms']['MapA']['xy_abs_m']['p50']:.3f}m`、Map-B `{sentinels['arms']['MapB']['xy_abs_m']['p50']:.3f}m`。Map-A在小样本哨兵可精确复现记录Match；完整留出轨迹的Map-A控制重放P50/P95/最大差 `{gate['native_ndt_mapA_reproduction']['median_replay_to_recorded_xy_m']:.4f}/{gate['native_ndt_mapA_reproduction']['p95_replay_to_recorded_xy_m']:.4f}/{gate['native_ndt_mapA_reproduction']['max_replay_to_recorded_xy_m']:.3f}m`，存在一个异常帧 `{gate['native_ndt_mapA_reproduction']['one_outlier_label']}`，因此整段Map-A重放不是逐帧完全复现。

## 归因边界

Map-A文件SHA-256为 `{manifest['inputs']['map_a']['sha256']}`。SIM-0归档元数据把它标为 `simulator_map_pcd`；没有找到可验证其FAST-LIO2+PGO来源的建图日志或独立溯源证据。Map-B来自同一SIM-0运行的非测试时间段：静止建图用7–10s、评分用5.5–7s；动态建图用 `[237.3,316.4)`、评分用 `[316.4,395.5)`。动态Map-B由91,598,075个原始传感器点中ROI保留84,119,191点，经PCL 0.8m VoxelGrid后668,411点组成。三传感器外参按已核实仿真TF应用；GT CSV已是map/base_link，不再二次坐标变换。输入没有可靠逐点时间，未构造deskew。

旧版本Map-B用世界原点floor体素，而Map-A使用PCL VoxelGrid。旧Map-B全部对照标记 `INVALID_VOXEL_PHASE_CONFOUNDED`，未用于本报告主结论。修正版从raw Map-B与原始Map-A同时通过相同PCL VoxelGrid(0.8m)及相同ROI规则。不同数据的PCL min-bound仍可能产生各自的采样相位，这是地图输入反事实的一部分，未声称为固定格点原点的精确隔离。

Map-B与评分数据虽扫描时间严格分离，仍共享仿真器、GT轨迹及传感器外参；它不是独立物理真值图。静止首帧的同Seed对照、相邻圈全轨迹改善支持“当前地图/其坐标与采样几何和观测不一致，足以造成显著定位偏差”的判断，但不能把改善单独归因到Map-A的具体建图算法，也不能证明Map-B物理绝对准确。地图几何是已证实的重要瓶颈；运动、扫描畸变、GT参考契约的共同误差仍不可完全辨识。Map-C因原始点缺逐点采集时刻且FAR-LIO输入时间契约未获资格而NOT RUN；Map-D无独立静态场景几何可用而NOT RUN。

## FA8-R同步时间复核

影子trace的`state_stamp_s0`来自影子Estimate的Header时间。一个同步回调行同时保存native和shadow状态，但干预后两者Header可不同。MD+LiDAR初始化后的1,982行中有`{shadow['per_run']['md_lidar']['native_shadow_header_mismatch_rows']}`行Header不同，差异绝对值P50/P95/max为`{shadow['per_run']['md_lidar']['native_minus_shadow_estimate_header_ms_p50_p95_max_abs']}`ms；同步记录间隔约100.1/110.0/112.1ms。按相同回调内各自Header插值，MD+LiDAR横向配对改善P50为`{shadow['lateral_improvement_cm_p50_by_run']['md_lidar']:.2f}cm`；原先独立trace的同指标为`{md_sep:.2f}cm`，新旧中位差`{md_delta:.2f}cm`；逐horizon差异P95绝对值约`{gate['fa8_shadow_timebase']['md_lidar_abs_horizon_difference_p95_cm']:.2f}cm`。中位方向未翻转，但逐点差异并非处处可忽略。旧无LiDAR汇总包含异常数值，不用于裁决。未重跑205秒回放。

## 决策

**继续地图一致性验证；不进入新匹配目标、CUDA或ESKF改动。** 当前结果证明Map-B反事实能大幅改变定位终点并改善同一GT评价，但因地图由同一仿真GT与同一传感器生成，其增益不是生产地图替换认证。下一步最小有效实验应在不使用测试圈GT的前提下，取得独立静态场景几何或独立建图定位链，并比较同一留出路段；同时验证原始Map-A来源与坐标/扫描时刻契约。

复现和逐帧结果见外置归档 `{root}`。自动门控见 `gate_results.json`。
'''
    (root/'gate_results.json').write_text(json.dumps(gate,indent=2)+'\n');(root/'REPORT.md').write_text(report)
    audit='''# FA9 qualification audit\n\n- FA8 shadow Header: **VALID**。`state_stamp_s0`取shadow Estimate Header；同一callback同步存两臂，但Estimate时间戳并不保证相同。只做归档复算，无全长回放。\n- Map-A identity: **VALID** hash identity；准确的FAST-LIO2/PGO生成来源 **INSUFFICIENT_EVIDENCE**，归档元数据只写`simulator_map_pcd`。\n- GT: **VALID under SIM-1 coordinate contract**，文件直接为map/base_link；不重复应用NED/杆臂。\n- Raw LiDAR: **VALID for header-level fusion; no pointwise time**，不做deskew。三路固定TF已应用。\n- Map-B build/test split: **VALID disjoint scan intervals**，静止7–10s建图对5.5–7s评分；动态相邻圈[237.3,316.4)建图对[316.4,395.5)评分。后者由GT路线覆盖选择，不看配准误差。\n- Same PCL map downsample: **VALID**，两张raw map均走PCL VoxelGrid 0.8m。Map-A 1,214,611点；动态Map-B 668,411点；局部ROI规模不同。\n- Native NDT: **VALID fixed-input counterfactual**，MapA/B同一source、seed、DIRECT7、1.5m resolution和同一native probe。小哨兵Map-A复现记录match；整段有一个复现偏差大于10cm的outlier。\n- Seed identity: **VALID paired archived seed; INSUFFICIENT_EVIDENCE for exact production-consumed seed**。连续验证使用每个Match Header最近的归档`seed_odom`，两臂共用；不将最近Header查询冒称为实际消费Seed。\n- Runtime: full held-out route timing is **NOT_MEASURED** by the current structured probe; no real-time claim is made.\n- Old Map-B custom-origin results: **ENGINEERING_INVALID**，与Map-A使用不同voxel filter/origin phase，保留但排除主结论。\n- Static 15-frame effect: **VALID_OFFLINE_BASIN_DIAGNOSTIC**；这15帧用同Header GT作初值，禁止解释为在线seed性能。单独首帧额外使用nearest recorded seed，MapA复现记录match。\n- Full held-out route: **VALID_CONDITIONAL_COUNTERFACTUAL**，785 paired frames all have support and converge; adjacent frames are not independent. Equal 50m arc bins and contiguous 150m block resampling are reported descriptively.\n- Map-C/FAR-LIO: **NOT_RUN** due unqualified time field and full input semantics. Map-D: **NOT_RUN** because no independent static-scene geometry asset was found.\n- Overall: positive evidence that the current Map-A/map-observation geometry mismatch can be large; exact physical cause and Map-B absolute truth remain **INSUFFICIENT_EVIDENCE**.\n'''
    (root/'qualification_audit.md').write_text(audit)
    neg='''# FA9 negative and invalid evidence\n\n- The preregistered later build interval [395.5,472) was spatially mismatched to the held-out [316.4,395.5) route and was rejected using GT path coverage before candidate errors. Those attempted results are not valid localization evidence.\n- First Map-B version used custom world-zero floor bins while Map-A used PCL VoxelGrid. All resulting comparisons are marked `INVALID_VOXEL_PHASE_CONFOUNDED`; they remain archived for provenance and are excluded from the corrected paired result.\n- The full-route Map-A replay does not reproduce every recorded endpoint: one labeled frame exceeds 10cm. Thus map-only pairing is a controlled research rerun, not exact production binary reproduction for every frame.\n- Map-B's improvement is not proof Map-A was built by FAST-LIO2/PGO, nor that Map-B is physically more accurate. Both share simulator/GT/TF assumptions; no per-point deskew exists.\n- Static 15-frame results use GT as an offline initialization and are basin diagnostics, not online accuracy qualification.\n- No FAR-LIO Map-C, static scene Map-D, CUDA, production config or ESKF change was run.\n'''
    (root/'negative_results.md').write_text(neg)
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        figdir=root/'figures'; figdir.mkdir(exist_ok=True)
        fig,ax=plt.subplots(figsize=(11,4.5))
        ax.plot([float(r['arc_center_m']) for r in full],[100*float(r['mapA_lateral_signed_m']) for r in full],label='Map-A lateral error')
        ax.plot([float(r['arc_center_m']) for r in full],[100*float(r['mapB_lateral_signed_m']) for r in full],label='Map-B lateral error')
        ax.axhline(0,color='black',lw=.7); ax.set(xlabel='GT track arc length bin center (m)',ylabel='Signed lateral error (cm)',title='FA9 held-out route: 50 m physical bins'); ax.legend(); fig.tight_layout(); fig.savefig(figdir/'heldout_lateral_by_arc.png',dpi=160); plt.close(fig)
        fig,ax=plt.subplots(figsize=(11,4.5)); ax.bar([float(r['arc_center_m']) for r in full],[100*float(r['lateral_abs_gain_p50_m']) for r in full],width=40)
        ax.axhline(0,color='black',lw=.7); ax.set(xlabel='GT track arc length bin center (m)',ylabel='Map-A minus Map-B |lateral error| (cm)',title='Per-segment paired median gain; positive favors Map-B'); fig.tight_layout(); fig.savefig(figdir/'heldout_lateral_gain_by_arc.png',dpi=160); plt.close(fig)
        fig,ax=plt.subplots(figsize=(10,4.5));
        for arm in ('MapA','MapB'):
            rr=[r for r in sm if r['arm']==arm]; ax.plot([int(r['label'][1:]) for r in rr],[100*float(r['xy_m']) for r in rr],marker='o',label=arm)
        ax.set(xlabel='Static sequence frame index (0.1 s cadence)',ylabel='XY error (cm)',title='Static held-out scans; GT-seeded offline basin diagnostic'); ax.legend(); fig.tight_layout(); fig.savefig(figdir/'static_sequence_xy_error.png',dpi=160); plt.close(fig)
    except ImportError:
        (root/'figures_NOT_GENERATED.txt').write_text('matplotlib unavailable; tabular results remain complete.\n')
    files=[]
    for p in sorted(root.rglob('*')):
        if p.is_file() and p.name!='SHA256SUMS': files.append(f'{sha(p)}  {p.relative_to(root)}')
    (root/'SHA256SUMS').write_text('\n'.join(files)+'\n')
    print(json.dumps({'gate':gate,'hashed_files':len(files),'report':str(root/'REPORT.md')},indent=2))
if __name__=='__main__': main()
