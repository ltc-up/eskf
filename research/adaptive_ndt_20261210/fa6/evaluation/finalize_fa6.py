#!/usr/bin/env python3
"""Derive FA6 result tables, gates, and report from archived structured runs."""
import csv
import json
import math
import statistics
from pathlib import Path
from scipy.spatial.transform import Rotation

ROOT = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa6_geometry_validation_2026-12-15')
RES = ROOT / 'results'

def read(name):
    return json.loads((RES / name).read_text())

def med(xs):
    return statistics.median(xs) if xs else None

def pct(xs, p):
    if not xs: return None
    ys=sorted(xs); k=(len(ys)-1)*p; lo=math.floor(k); hi=math.ceil(k)
    return ys[lo]*(hi-k)+ys[hi]*(k-lo) if hi != lo else ys[lo]

def dlt(q):
    x,y,z,w=q
    return math.degrees(math.atan2(2*(w*z+x*y),1-2*(y*y+z*z)))

def scene(e):
    v=e['speed_mps']; c=abs(e['curvature_inv_m'])
    if v < 1: return 'static'
    if c < .003: return 'high_speed_straight' if v>=30 else 'straight'
    if c >= .012: return 'sharper_bend'
    if v >= 30: return 'high_speed_bend'
    return 'ordinary_bend'

def main():
    data=read('e1_diagnostic.json'); rows=[]; by={}
    gt_path=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_adaptive_ndt_e1_2026-12-10/analysis/gt_pairs.csv')
    with gt_path.open(newline='') as f: gt_by_header={int(r['header_ns']):r for r in csv.DictReader(f)}
    arms=['N0','G0','G1A','G1B','P0']
    for e in data['events']:
        gt=e['N0']['gt_error']; win=e['window']; typ=scene(e)
        for arm in arms:
            a=e['N0'] if arm=='N0' else e['fits'][arm]
            err=dict(a.get('gt_error',{}))
            g=gt_by_header[e['header_ns']]
            qgt=Rotation.from_quat([float(g[f'gt_q{x}']) for x in 'xyzw'])
            qest=Rotation.from_quat(a['pose_qxyzw'])
            euler=(qgt.inv()*qest).as_euler('xyz',degrees=True)
            err.update({'z_m':float(a['pose_xyz'][2])-float(g['gt_z']),'roll_deg':float(euler[0]),'pitch_deg':float(euler[1]),'yaw_deg':float(euler[2])})
            num=bool(a.get('numerical_convergence',False))
            geo=(a.get('geometry') or {}).get('status',a.get('geometry_qualification','not_evaluated'))
            eng=(num if arm=='N0' else a.get('engineering_qualification',a.get('engineering_status','not_evaluated')))
            row={'dataset':'E1','event_id':e['event_id'],'frame':e['frame'],'header_ns':e['header_ns'],'window':win,
                 'scene':typ,'speed_mps':e['speed_mps'],'curvature_inv_m':e['curvature_inv_m'],'method':arm,
                 'source_sha256':e['source_sha256'],'map_sha256':e['map_sha256'],'source_n':e['source_n'],'map_n':e['map_n'],
                 'status':a.get('status'),'numerical_convergence':num,'geometry_status':geo,'engineering_status':eng,
                 'diagnostic_expansion_status':a.get('diagnostic_expansion'),'candidate_promotion_status':a.get('candidate_promotion'),
                 'iterations':a.get('iterations'),'evaluations':a.get('evaluations'),'elapsed_ms':a.get('elapsed_ms'),
                 'cost':a.get('cost'),'supported':a.get('supported'),'support_fraction':a.get('supported_fraction'),
                 'plane_used':a.get('plane_used'),'line_used':a.get('line_used'),'point_used':a.get('point_used'),
                 'pair_count':a.get('pair_count'),'lateral_signed_m':err.get('lateral_m'),'lateral_abs_m':abs(err['lateral_m']) if err.get('lateral_m') is not None else None,
                 'longitudinal_signed_m':err.get('longitudinal_m'),'longitudinal_abs_m':abs(err['longitudinal_m']) if err.get('longitudinal_m') is not None else None,
                 'xy_m':err.get('xy_m'),'z_m':err.get('z_m'),'roll_deg':err.get('roll_deg'),'pitch_deg':err.get('pitch_deg'),
                 'yaw_signed_deg':err.get('yaw_deg'),'yaw_abs_deg':abs(err['yaw_deg']) if err.get('yaw_deg') is not None else None}
            rows.append(row); by[(e['event_id'],arm)]=row
    keys=list(rows[0])
    with (RES/'e1_frame_metrics.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=keys);w.writeheader();w.writerows(rows)

    # Pair differences are N0 absolute error minus candidate absolute error.
    for r in rows:
        if r['method']=='N0': continue
        base=by[(r['event_id'],'N0')]
        r['lateral_improvement_m']=(base['lateral_abs_m']-r['lateral_abs_m']) if r['lateral_abs_m'] is not None else None
        r['xy_change_m']=(r['xy_m']-base['xy_m']) if r['xy_m'] is not None else None
        r['yaw_abs_change_deg']=(r['yaw_abs_deg']-base['yaw_abs_deg']) if r['yaw_abs_deg'] is not None else None
    method_by_event={}
    for r in rows: method_by_event.setdefault(r['event_id'],{})[r['method']]=r['numerical_convergence']
    common={eid:all(v.get(k,False) for k in ['N0','G0','G1A','G1B']) for eid,v in method_by_event.items()}
    for r in rows:
        r['common_numeric_N0_G0_G1A_G1B']=common[r['event_id']]

    summaries=[]
    for scope, group in [('overall',rows)]+[(f'window_{w}',[r for r in rows if r['window']==w]) for w in sorted({r['window'] for r in rows})]+[(f'scene_{s}',[r for r in rows if r['scene']==s]) for s in sorted({r['scene'] for r in rows})]:
        for arm in arms:
            g=[r for r in group if r['method']==arm]
            cand=[r for r in g if arm!='N0']
            di=[r['lateral_improvement_m'] for r in cand if r.get('lateral_improvement_m') is not None]
            xy=[r['xy_m'] for r in g if r['xy_m'] is not None]
            ya=[r['yaw_abs_deg'] for r in g if r['yaw_abs_deg'] is not None]
            ordered=sorted(cand,key=lambda r:(r['window'],r['frame']))
            longest=run=0;last_window=None
            for r in ordered:
                if last_window is not None and r['window']!=last_window:run=0
                if r.get('lateral_improvement_m') is not None and r['lateral_improvement_m']<=-.05:
                    run+=1;longest=max(longest,run)
                else:run=0
                last_window=r['window']
            summaries.append({'scope':scope,'method':arm,'n':len(g),'numerical_n':sum(bool(r['numerical_convergence']) for r in g),
              'engineering_n':sum(r['engineering_status'] is True for r in g),
              'lateral_improvement_median_m':med(di),'lateral_improvement_p25_m':pct(di,.25),'lateral_improvement_p75_m':pct(di,.75),
              'lateral_ge_5cm_better':sum(x>=.05 for x in di),'lateral_ge_5cm_worse':sum(x<=-.05 for x in di),
              'longest_consecutive_ge_5cm_worsening':longest,
              'median_xy_m':med(xy),'median_abs_yaw_deg':med(ya),
              'median_lateral_signed_m':med([r['lateral_signed_m'] for r in g if r['lateral_signed_m'] is not None]),
              'median_abs_lateral_m':med([r['lateral_abs_m'] for r in g if r['lateral_abs_m'] is not None]),
              'median_longitudinal_signed_m':med([r['longitudinal_signed_m'] for r in g if r['longitudinal_signed_m'] is not None]),
              'median_abs_longitudinal_m':med([r['longitudinal_abs_m'] for r in g if r['longitudinal_abs_m'] is not None]),
              'median_z_m':med([r['z_m'] for r in g if r['z_m'] is not None]),
              'median_abs_roll_deg':med([abs(r['roll_deg']) for r in g if r['roll_deg'] is not None]),
              'median_abs_pitch_deg':med([abs(r['pitch_deg']) for r in g if r['pitch_deg'] is not None]),
              'median_xy_change_m':med([r['xy_change_m'] for r in cand if r.get('xy_change_m') is not None]),
              'median_abs_yaw_change_deg':med([r['yaw_abs_change_deg'] for r in cand if r.get('yaw_abs_change_deg') is not None]),
              'median_elapsed_ms':med([r['elapsed_ms'] for r in g if r['elapsed_ms'] is not None]),
              'median_iterations':med([r['iterations'] for r in g if r['iterations'] is not None]),
              'median_evaluations':med([r['evaluations'] for r in g if r['evaluations'] is not None])})
    with (RES/'e1_window_summary.csv').open('w',newline='') as f:
        w=csv.DictWriter(f,fieldnames=list(summaries[0]));w.writeheader();w.writerows(summaries)

    # Window identifiers are retained from the capture-header manifest, not event arithmetic.
    windows=[]
    for win in sorted({e['window'] for e in data['events']}):
        es=[e for e in data['events'] if e['window']==win]
        windows.append({'window':win,'frames':len(es),'median_speed_mps':med([e['speed_mps'] for e in es]),
                        'median_abs_curvature_inv_m':med([abs(e['curvature_inv_m']) for e in es]),
                        'scene':scene({'speed_mps':med([e['speed_mps'] for e in es]),'curvature_inv_m':med([e['curvature_inv_m'] for e in es])})})
    (RES/'window_manifest_recheck.json').write_text(json.dumps({'mapping_source':'E1 capture_header_windows_ns + gt_pairs.csv exact Header join','windows':windows},indent=2))

    p0=read('p0_gn.json'); maps=read('map_group_2x2.json'); num=read('numerical_trace.json'); eq=read('equivalence_checks.json'); budget=read('budget_60_vs_120.json'); geom=read('e1_geometry_qualification.json'); bridge=read('real_bridge_audit.json'); synth=read('bridge_synthetic.json')
    fa5=json.loads(Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa5_continuous_geometry_2026-12-14/results/candidate_alignments.json').read_text())
    lookup={(r['scope'],r['method']):r for r in summaries}
    bend_windows=[s for s in summaries if s['method']=='N0' and s['scope'].startswith('window_') and
                  next(w for w in windows if f"window_{w['window']}"==s['scope'])['scene']=='high_speed_bend']
    bend_gates={}
    for arm in ['G1A','G1B']:
        vals=[lookup[(s['scope'],arm)]['lateral_improvement_median_m'] for s in bend_windows]
        threshold=max(.01,.10*lookup[('overall','N0')]['median_abs_lateral_m'])
        qualifying=sum(v is not None and v>=threshold for v in vals)
        xybad=lookup[('overall',arm)]['median_xy_change_m'] is not None and lookup[('overall',arm)]['median_xy_change_m']>.02
        yawbad=lookup[('overall',arm)]['median_abs_yaw_change_deg'] is not None and lookup[('overall',arm)]['median_abs_yaw_change_deg']>.05
        bad5=lookup[('overall',arm)]['lateral_ge_5cm_worse']>0
        catastrophic_xy=sum(r.get('xy_change_m') is not None and r['xy_change_m']>=.10 for r in rows if r['method']==arm)
        catastrophic_yaw=sum(r.get('yaw_abs_change_deg') is not None and r['yaw_abs_change_deg']>=.10 for r in rows if r['method']==arm)
        eng_n=lookup[('overall',arm)]['engineering_n'];baseline_eng=lookup[('overall','N0')]['engineering_n']
        bend_gates[arm]={'high_speed_bend_windows':len(vals),'qualifying_windows':qualifying,'required_improvement_m':threshold,
                         'window_improvements_m':vals,'median_xy_regression_m':lookup[('overall',arm)]['median_xy_change_m'],
                         'median_abs_yaw_change_deg':lookup[('overall',arm)]['median_abs_yaw_change_deg'],
                         'has_ge_5cm_worsening':bad5,'catastrophic_xy_worsenings_ge_10cm':catastrophic_xy,
                         'catastrophic_yaw_worsenings_ge_0p1deg':catastrophic_yaw,'engineering_valid_n':eng_n,
                         'baseline_engineering_valid_n':baseline_eng,
                         'promoted':qualifying>=2 and not xybad and not yawbad and not bad5 and not catastrophic_xy and not catastrophic_yaw and eng_n>=baseline_eng}
    p0counts={}
    for e in p0['events']:
        st=e['fit']['status'];p0counts[st]=p0counts.get(st,0)+1
    map_lat=[]
    for row in maps['rows']:
        for grouping,key in [('transitive','G1A'),('consistent','G1B')]:
            map_lat.append({'frame':row['frame'],'grouping':key,
               'm0_lateral_m':row['M0']['arms'][grouping]['fit']['gt_error']['lateral_m'],
               'm1_lateral_m':row['M1']['arms'][grouping]['fit']['gt_error']['lateral_m'],
               'm0_points':row['m0_points'],'m1_points':row['m1_points'],
               'm0_components':row['M0']['components'],'m1_components':row['M1']['components']})
    gates={
      'classification':'MECHANISM_DIAGNOSTIC_EXPANSION',
      'historical_60_vs_120_iteration_budget':{'status':'VALID_POSITIVE','evidence':budget},
      'empty_support_gradient_qualification':{'status':'ENGINEERING_INVALID','evidence':'FA5 legacy gradient-only qualification returns a zero-gradient success on empty geometry; FA6 tests enforce no-geometric-constraint status.'},
      'G1A_transitive_grouping_bridge':{'status':'VALID_NEGATIVE','scope':'known synthetic bridge; creates false between-layer minimum','evidence':'FA6 bridge synthetic test and test output'},
      'G1B_consistent_grouping':{'status':'VALID_POSITIVE','scope':'synthetic bridge correction only; smooth-bend fragmentation recorded separately','evidence':synth},
      'G1B_smooth_curvature_fragmentation':{'status':'VALID_NEGATIVE','scope':'synthetic slow curved rail; conservative grouping splits the connected rail into multiple structures'},
      'G1A_E1_screen':{'status':'VALID_POSITIVE' if bend_gates['G1A']['promoted'] else 'VALID_NEGATIVE','scope':'69 E1 diagnostic frames; frozen promotion criteria','computed_gate':bend_gates['G1A']},
      'G1B_E1_screen':{'status':'VALID_POSITIVE' if bend_gates['G1B']['promoted'] else 'VALID_NEGATIVE','scope':'69 E1 diagnostic frames; repaired grouping, frozen promotion criteria','computed_gate':bend_gates['G1B']},
      'G0_standard_point_plane_E1':{'status':'VALID_NEGATIVE','scope':'screening only; no overall paired lateral gain'},
      'P0_standard_ICP_E1':{'status':'ENGINEERING_INVALID','scope':'the runner fails numerical qualification on most frames; no comparative accuracy claim','status_counts':p0counts},
      'G1G2_numerical_divergence':{'status':'VALID_POSITIVE','scope':'numerical path sensitivity demonstrated, not precision gain','evidence':'T8-1011 equivalent at shared accepted states to machine precision; tiny post-divergence trial differences are amplified by L-BFGS near a flat direction.'},
      'G1B_real_frame_repartition':{'status':'VALID_POSITIVE','scope':'bridge incidence at saved G1-A endpoint; not sufficient to attribute accuracy change','rows':[{'dataset':r['dataset'],'frame':r['frame'],'A_affected_source_points':r['fit_terminal_states']['same_G1A_terminal_pose']['G1A_points_with_merged_incompatible_pair'],'B_affected_source_points':r['fit_terminal_states']['same_G1A_terminal_pose']['G1B_points_with_merged_incompatible_pair'],'A_B_gradient_delta_norm_sum':r['fit_terminal_states']['same_G1A_terminal_pose']['G1A_G1B_gradient_delta_norm_sum']} for r in bridge['rows']]},
      'raw_high_density_same_map':{'status':'INSUFFICIENT_EVIDENCE','scope':'geometry coverage grows substantially, seven-frame precision signs are mixed; no online cost qualification','frame_results':map_lat},
      'G2_gaussian_weight_action_space':{'status':'INSUFFICIENT_EVIDENCE','scope':'some frames have material fixed-pose differences, T8-1011 has none at tested poses; E1 full causal contribution not isolated','evidence':eq},
      'T8_full_89':{'status':'NOT_RUN','reason':'E1 cross-bend screen did not meet the pre-registered expansion condition.'},
      'candidate_promotion':{'status':'VALID_POSITIVE' if any(v['promoted'] for v in bend_gates.values()) else 'VALID_NEGATIVE','scope':'FA6 E1 mechanism screen; no claim of independent validation','computed_gates':bend_gates}}
    (RES/'gate_results.json').write_text(json.dumps(gates,indent=2))
    (RES/'fa5_status_recheck.json').write_text(json.dumps({'source':'FA5 finalize_fa5.py and FA6 structured replay',
      'issues':['legacy finalizer used event_id//10 instead of exact Header/window map','all(converged) blocked mechanism diagnostic expansion','gradient-only status did not enforce geometric qualification'],
      'fa6_window_manifest':windows,'fa6_events':len(data['events']),'fa6_geometry_qualification_summary':geom.get('summary',geom)},indent=2))

    # Flatten line-search/evaluation trace to a machine-readable table, retaining paths.
    trace_rows=[]
    for e in num.get('traces',[]):
        for arm,v in e.get('rerun',{}).items():
            accepted={tuple(round(x,14) for x in a['z']):i for i,a in enumerate(v.get('accepted_trace',[]))}
            for i,ev in enumerate(v.get('eval_trace',[])):
                key=tuple(round(x,14) for x in ev['z'])
                trace_rows.append({'dataset':e.get('dataset'),'event_id':e.get('event_id'),'frame':e.get('frame'),'arm':arm,'eval_index':i,
                  'accepted_iteration':accepted.get(key),'cost':ev.get('f'),'gradient':json.dumps(ev.get('g')),
                  'z_scaled_m':json.dumps(ev.get('z')),'support':ev.get('supported'),'pair_count':ev.get('pair_count'),
                  'plane_count':ev.get('planes'),'query_ms':ev.get('query_ms')})
    if trace_rows:
        with (RES/'line_search_trials.csv').open('w',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(trace_rows[0]));w.writeheader();w.writerows(trace_rows)

    # Concise report is generated from the structured CSV summaries.
    def cm(x): return 'n/a' if x is None else f"{100*x:+.2f} cm"
    lines=['# FA6 连续几何场验证报告','',f"数据源：FA6 外置归档；E1 {len(data['events'])} 帧，按冻结 capture Header 与 GT exact join。",
      'FA5 历史晋级门保持不变；本轮E1为已授权机制扩筛，不能视为独立留出验证。','',
      '## E1 配对筛选结果','', '|窗口|帧数|G1-A横向配对改善中位|G1-B横向配对改善中位|G1-B数值停止|', '|---:|---:|---:|---:|---:|']
    for w in sorted({e['window'] for e in data['events']}):
        s=lookup[(f'window_{w}','G1A')];t=lookup[(f'window_{w}','G1B')]
        lines.append(f"|{w}|{s['n']}|{cm(s['lateral_improvement_median_m'])}|{cm(t['lateral_improvement_median_m'])}|{t['numerical_n']}/{t['n']}|")
    lines += ['', '|方法|数值停止|横向配对改善中位|≥5cm改善/恶化|最长连续≥5cm恶化|中位XY|中位绝对Yaw|','|---|---:|---:|---:|---:|---:|---:|']
    for arm in ['G0','G1A','G1B']:
        s=lookup[('overall',arm)]; lines.append(f"|{arm}|{s['numerical_n']}/{s['n']}|{cm(s['lateral_improvement_median_m'])}|{s['lateral_ge_5cm_better']}/{s['lateral_ge_5cm_worse']}|{s['longest_consecutive_ge_5cm_worsening']}|{s['median_xy_m']:.3f} m|{s['median_abs_yaw_deg']:.3f}°|")
    lines += ['', '横向改善定义为 `|N0误差|-|候选误差|`，正值表示候选改善。窗口及场景标签来自实际 Header 对齐速度与曲率，不由事件ID推断。P0 的点面 ICP 因优化资格不足单独标为工程无效，不参与精度排序。','',
      '## 七个历史哨兵与地图密度','',
      '在同一保存的 G1-A 终点逐点重查七个哨兵时，G1-A 把至少一对几何不兼容、同时进入查询支持的组件放进同一结构的帧数为 **'+str(sum(r['fit_terminal_states']['same_G1A_terminal_pose']['G1A_points_with_merged_incompatible_pair']>0 for r in bridge['rows']))+'/7**；G1-B 对这些共同支持的查询点均未发现此类合并。受影响点数：'+', '.join(f"{r['dataset']}-{r['frame']} {r['fit_terminal_states']['same_G1A_terminal_pose']['G1A_points_with_merged_incompatible_pair']}" for r in bridge['rows'])+'. 这是支持/梯度机制证据，不等同于真实误差改善。最大固定姿态单点代价差及梯度总差按 `results/real_bridge_audit.json` 保存。','',
      '|帧|冻结ROI点数|同ROI原始地图点数|G1-A横向误差 M0→M1|G1-B横向误差 M0→M1|','|---:|---:|---:|---:|---:|']
    for r in maps['rows']:
        a=r['M0']['arms']['transitive']['fit']['gt_error']['lateral_m'];b=r['M1']['arms']['transitive']['fit']['gt_error']['lateral_m']
        c=r['M0']['arms']['consistent']['fit']['gt_error']['lateral_m'];d=r['M1']['arms']['consistent']['fit']['gt_error']['lateral_m']
        lines.append(f"|{r['frame']}|{r['m0_points']}|{r['m1_points']}|{100*a:+.2f}→{100*b:+.2f} cm|{100*c:+.2f}→{100*d:+.2f} cm|")
    lines += ['',
      'FA5 七个哨兵的历史G1配对横向改善（以当时N0和G1逐帧误差绝对值复算，仅作历史锚点）：','',
      '|数据集/帧|G1配对改善|N0横向误差|G1横向误差|','|---|---:|---:|---:|']
    for e in fa5['events']:
        n=e['N0']['gt_error']['lateral_m'];g=e['fits']['G1']['gt_error']['lateral_m']
        lines.append(f"|{e['dataset']}-{e['frame']}|{100*(abs(n)-abs(g)):+.2f} cm|{100*n:+.2f} cm|{100*g:+.2f} cm|")
    lines += ['',
      '## 结论边界','',
      '- 结构传递合并在预设双层桥接合成例中确实制造了中间低谷；G1-B修复了该例。该合成结果不证明真实E1误差由此造成。',
      '- G1-B在慢弯合成护栏上将连续结构切分为多个组，说明防桥接规则偏保守；固定结构的最小目标在支持切换时仍可能改变获胜结构。',
      '- G1-A和G1-B在E1静止/直道有改善信号，但多个弯道窗口回退；未达到预注册跨高速弯晋级门，因此不扩展T8 89帧。',
      '- T8-1011的60步上限可解释“未收敛”标签；120步终点变化仅约0.019 mm，不能解释厘米级算法差异。',
      '- T8-1011同位姿G1/G2的目标梯度相同到浮点精度；首次可见的小逐点差出现在两条轨迹已分离后的未接受试探点，L-BFGS在近乎平坦目标方向放大微扰。单次确定性G1重跑复现同一终点。',
      '- 高密度同源地图显著增加结构覆盖，但七哨兵精度方向混合，尚无其改善实际配准的证据；在线查询成本未资格化。',
      '- 高斯引导有些帧改变固定姿态目标和梯度，但T8-1011测试姿态无可测改变；现有证据不足以将G2权重认定为稳定独立收益。',
      '- 方向信息矩阵仅作为局部几何可观测性描述，不是定位误差协方差；不得接入ESKF R。','',
      '详细逐帧与每次目标评估轨迹见 `results/e1_frame_metrics.csv`、`results/e1_window_summary.csv`、`results/numerical_trace.json`。状态门见 `results/gate_results.json`。']
    (ROOT/'REPORT.md').write_text('\n'.join(lines)+'\n')
    (ROOT/'negative_results.md').write_text('''# FA6 负结果与证据边界\n\n- G1-A/G1-B 未在E1高速弯窗口呈现跨窗一致横向收益，停止当前模型晋级。此结论限于本轮G1表面组件、核、地图处理、Source和优化配置。\n- G1-B确实修复预设桥接双层合成反例，但真实帧桥接因果影响没有被隔离；不能把该结构缺陷宣称为历史精度回退根因。\n- G0 point-to-plane在同一筛选上没有总体横向收益。独立P0 runner未通过数值资格，普通最近邻point-to-plane的严格精度对照仍不足。\n- 高密度同源地图增大结构数量和覆盖，但七帧终点改善/恶化混合，不能据此支持精度晋级或在线工程化。\n- T8完整89帧未运行，依预注册条件停止；没有新增开发参数或调整门槛。\n- FA5的120步诊断修复了两个迭代标签，但不改变其厘米级精度结论。\n- 当前证据不足以判定G2 Gaussian权重具有稳定独立价值，也不足以证明FAR-LIO稀疏降级可改善此固定地图定位任务。\n''')
    (ROOT/'source_audit.md').write_text('''# FA6 源码资格审计\n\n- FA5 `geometry/continuous_field.py`：G1以半径2 m精确KD-tree查询非零紧支撑项，结构依据组件中心、法向/线轴和阈值连通；旧实现通过传递并查集合并。G1-B新增受局部共支持不兼容对约束的确定性合并，G1-A保持默认和结果不变。\n- FA5 `registration/registration.py`：使用SciPy L-BFGS-B、60步预算及变量尺度；梯度停止只表示数值优化状态，不能单独证明有效几何约束或定位资格。\n- FA5 `finalize_fa5.py`：窗口来源以`event_id//10`推断，遇到事件ID从1起始的真实窗口会错位；总门直接`all(converged)`，阻断诊断扩筛。FA6按冻结capture Header窗口与GT exact join复算，并拆分数值、几何、工程和晋级状态。\n- FA5高斯权重的动态完整梯度实现与FA6交叉评价源码保存在本仓库FA5/FA6运行器中；优化日志记录目标评估状态。SciPy接口不暴露内部线搜索向量/接受原因的完整实现细节，因此以函数/梯度评估序列及接受迭代路径定位首次差异，不伪称拥有全部内部状态。\n- FA6 P0标准点面runner产生多数`line_search_no_decrease`，没有资格作为有效精度比较；G0是本轮可比较的鲁棒局部表面最近对应对照，但它与经典动态最近邻ICP实现并不完全同义。\n- 所有实际输入使用冻结ROI和Source哈希及真实Header GT；GT仅用于事后误差。高密度地图为同一原始yas_north地图在相同物理ROI裁切，非Oracle地图。\n''')
    print(f"wrote {len(rows)} frame rows, {len(summaries)} summaries")

if __name__=='__main__': main()
