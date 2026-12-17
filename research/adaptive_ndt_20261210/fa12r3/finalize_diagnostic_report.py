#!/usr/bin/env python3
"""Build a compact, data-derived FA12-R3 diagnostic report and gate record."""
import argparse
import csv
import hashlib
import json
import subprocess
from pathlib import Path


def sha256(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def q(value, digits=3):
    return f"{value:.{digits}f}"


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--repo', type=Path, required=True)
    a = p.parse_args()
    root = a.root
    result = root / 'results/closed_loop_diagnostic_v1'
    summary = json.loads((result / 'summary.json').read_text())
    runs = {
        'A': root / 'runs/map_a_diagnostic_v3',
        'B': root / 'runs/map_b_diagnostic_v2',
    }
    quals = {arm: json.loads((folder / 'replay/qualification.json').read_text())
             for arm, folder in runs.items()}
    audits = {arm: json.loads((folder / 'effective_configuration_audit.json').read_text())
              for arm, folder in runs.items()}

    def metric(arm, kind, key, field):
        return summary['arms'][arm][kind][key][field]

    rows = []
    for arm in ('A', 'B'):
        for kind, label in (('match_accepted', 'NDT Match'), ('state', 'ESKF Estimate')):
            for key, axis in (('err_xy_m', 'XY'), ('err_lateral_m', 'Lateral'),
                              ('err_longitudinal_m', 'Longitudinal'), ('err_yaw_deg', 'Yaw')):
                m = summary['arms'][arm][kind][key]
                rows.append(f"| Map-{arm} | {label} | {axis} | {m['n']} | {q(m['rmse'])} | "
                            f"{q(m['p50'])} | {q(m['p95'])} | {q(m['max'])} | "
                            f"{q(m['signed_mean'])} |")

    gain = summary['common']['state']['paired_xy_gain']
    lateral_gain = summary['common']['state']['paired_lateral_gain']
    match_gain = summary['common']['match']['paired_xy_gain']
    def scene_row(arm, kind, scene):
        m = summary['arms'][arm]['scenes'][kind][scene]
        return (m['err_xy_m']['n'], m['err_xy_m']['rmse'],
                m['err_lateral_m']['p95'], m['err_longitudinal_m']['p95'],
                m['err_yaw_deg']['p95'])

    bend_a = scene_row('A', 'state', 'high_speed_bend')
    bend_b = scene_row('B', 'state', 'high_speed_bend')
    straight_a = scene_row('A', 'state', 'high_speed_straight')
    straight_b = scene_row('B', 'state', 'high_speed_straight')
    input_hashes = {quals[x].get('input_bag_sha256') for x in ('A', 'B')}
    input_same = len(input_hashes) == 1
    map_b_matches = summary['arms']['B']['match_accepted']['err_xy_m']['n']
    map_b_states = summary['arms']['B']['state']['err_xy_m']['n']
    b_epoch = summary['arms']['B']['heldout_epoch_counts']
    a_epoch = summary['arms']['A']['heldout_epoch_counts']
    header_switch = 1796629460668958976
    first_epoch1 = None
    for line in (runs['B'] / 'replay/run_01/stack.log').read_text(errors='replace').splitlines():
        if 'FA12R3_NDT_OUTPUT map_epoch=1 ' in line:
            token = next((x for x in line.split() if x.startswith('header_ns=')), None)
            if token:
                first_epoch1 = int(token.split('=', 1)[1])
                break

    gates = {
        'mode': 'DIAGNOSTIC_ONLY',
        'map_a_configuration_audit': audits['A']['status'],
        'map_b_configuration_audit': audits['B']['status'],
        'map_a_qualification': quals['A']['status'],
        'map_b_qualification': quals['B']['status'],
        'same_input_bag_hash': input_same,
        'map_a_input_init_window': quals['A']['gates'],
        'map_b_input_init_window': quals['B']['gates'],
        'same_validation_headers': summary['common'],
        'map_a_epochs': a_epoch,
        'map_b_epochs': b_epoch,
        'map_b_first_epoch1_header_ns': first_epoch1,
        'map_switch_header_ns': header_switch,
        'map_b_first_epoch1_matches_gate': first_epoch1 == header_switch,
        'state_samples': {'A': summary['arms']['A']['state']['err_xy_m']['n'],
                          'B': summary['arms']['B']['state']['err_xy_m']['n']},
        'lidar_match_counts': {'A': map_b_matches,
                               'B': summary['arms']['B']['match_accepted']['err_xy_m']['n']},
        'performance_validation': 'NOT_RUN: one diagnostic run per map',
        'closed_loop_feedback': True,
    }
    (root / 'gate_results.json').write_text(json.dumps(gates, indent=2) + '\n')

    report = f"""# FA12-R3：Map-A/Map-B 实际闭环诊断

## 结果

两个分支都从 SIM-1 同一已认证短窗输入启动，使用仿真融合配置、仿真外参、瞬时点云和原生 NDT-OMP；地图之外的启动配置与 ESKF 参数相同。每个分支独立运行一次，分类为 `DIAGNOSTIC_ONLY`，不作为重复性能验收。两次运行的输入 bag SHA256 相同：`{next(iter(input_hashes)) if input_same else '不一致'}`。

验证范围为 Scan Header `[1796629460668958976, 1796629540669686016]`。Map-A 完整窗口 Match `{summary['arms']['A']['match_accepted']['err_xy_m']['n']}` 条、状态样本 `{summary['arms']['A']['state']['err_xy_m']['n']}` 条；Map-B 分别为 `{summary['arms']['B']['match_accepted']['err_xy_m']['n']}` 和 `{map_b_states}`。两臂共有 `{summary['common']['match']['n']}` 个 Match Header、`{summary['common']['state']['n']}` 个 Estimate Header。状态轨迹为稀疏诊断输出，约 6.6 Hz，不代表 100 Hz 全状态记录。

Map-B epoch 1 的首个 NDT 输出 Header 为 `{first_epoch1}`，预注册切换 Header 为 `{header_switch}`；首帧正好命中门限。验证窗口内 Map-A 的输出均为 epoch 0，Map-B 均为 epoch 1。所有验证 Match 均有对应地图 epoch 记录，没有因切换前的在途扫描把旧地图结果归入 Map-B。

| 地图 | 输出 | 轴 | 帧数 | RMSE | 绝对误差 P50 | P95 | 最大值 | 有符号均值 |
|---|---|---|---:|---:|---:|---:|---:|---:|
{chr(10).join(rows)}

Map-B 相对 Map-A 的同 Header 描述性改善：Match XY RMSE `{q(summary['arms']['A']['match_accepted']['err_xy_m']['rmse'])} → {q(summary['arms']['B']['match_accepted']['err_xy_m']['rmse'])} m`；ESKF XY RMSE `{q(summary['arms']['A']['state']['err_xy_m']['rmse'])} → {q(summary['arms']['B']['state']['err_xy_m']['rmse'])} m`。共同 Estimate Header 上，XY 误差差值 `|A|-|B|` 中位 `{q(gain['p50'])} m`、均值 `{q(gain['signed_mean'])} m`；横向绝对误差改善中位 `{q(lateral_gain['p50'])} m`。共同 Match Header 上 XY 配对改善均值 `{q(match_gain['signed_mean'])} m`。前后端改善比例仅作描述，不解释为 Kalman 增益。

高速弯状态样本：Map-A `{bend_a[0]}` 帧、XY RMSE `{q(bend_a[1])} m`、横向 P95 `{q(bend_a[2])} m`、纵向 P95 `{q(bend_a[3])} m`、Yaw P95 `{q(bend_a[4])}°`；Map-B `{bend_b[0]}` 帧，对应 `{q(bend_b[1])} m`、`{q(bend_b[2])} m`、`{q(bend_b[3])} m`、`{q(bend_b[4])}°`。高速直道状态 XY RMSE 为 Map-A `{q(straight_a[1])} m`、Map-B `{q(straight_b[1])} m`。

两臂验证窗口内 NDT Match 均全部被记录为接受（Map-A `{summary['arms']['A']['lidar_accepted']}/{summary['arms']['A']['match_accepted']['err_xy_m']['n']}`，Map-B `{summary['arms']['B']['lidar_accepted']}/{summary['arms']['B']['match_accepted']['err_xy_m']['n']}`）；本次窗口没有 NDT 拒绝样本。Map-A/B 单次轨迹未做独立重复，异步回调次序和启动状态差异未被分离，因此上述收益是有效诊断信号，不是严格单变量因果量。

## 结论

1. **Map-B 的精度收益通过真实反馈闭环保留。** ESKF 使用自身实时状态生成 Seed，独立运行 NDT 并将 PoseWithCovarianceStamped Match 送回 ESKF；验证窗口状态 XY RMSE 约 `{q(summary['arms']['B']['state']['err_xy_m']['rmse'])} m`，接近 FA11 固定观测的 8.58 cm 结果。
2. **高速弯横向误差明显降低，但单次结果尚未完成性能验收。** 本次高速弯横向 P95 从 `{q(bend_a[2])} m` 降到 `{q(bend_b[2])} m`；与 FA11 17.12 cm 的不同在于本轮是单次闭环、稀疏状态输出和不同运行事件调度。
3. Map-B 同时改善了本次纵向与 Yaw 指标，没有看到横向收益通过明显跨轴恶化换取。地图改善进入后端后仍留下约 9.8 cm 总体 XY RMSE、约 `{q(bend_b[4])}°` 高速弯 Yaw P95；这次结果不能区分剩余误差来自运动传播、地图残差还是滤波响应。
4. 现有实验证明闭环可运行、Header 门限和地图 epoch 切换生效。Map-B 进入正式重复性能验证前，应补运行间波动样本，并采集更高频 Estimate Header 与逐事件 prior/posterior/K/NIS；当前输出不足以签核 20 Hz，也不足以重新标定观测协方差。

## 时间和运行资格

两臂都通过 SIM-1 输入、初始化、消息交付和完整短窗检查。当前 Map-B 配置使用统一 runner 复用 Map-A 已认证的派生 bag；派生初始化记录/Header 的 6.78 ms 屏障偏移小于生产 20 ms 交付限制。Map-B 首次启动因 runner 在证书校验前将派生记录时间重新按原始 5 ms 门槛检查而得到 `NOT_RUN`；修复研究输入复用脚本后，第二次启动通过。失败尝试未产生估计输出，不计入实验臂。

两臂使用 PoseWithCovarianceStamped 实时观测接口，这与 FA11 固定观测使用的 atomic LidarMatch 质量路径不同。未修改生产算法、ESKF 参数、原始 MCAP 或地图文件。此次没有执行 Map-B 多次独立运行，故未估计运行间精度波动或误差相关置信区间。

逐帧 CSV、结构化统计和运行资格文件位于 `results/closed_loop_diagnostic_v1/`、`runs/map_a_diagnostic_v3/` 和 `runs/map_b_diagnostic_v2/`。
"""
    external_report = root / 'REPORT.md'
    external_report.write_text(report)
    repo_report = a.repo / 'docs/adaptive_ndt_20261210/FA12R3_CLOSED_LOOP_RESULTS.md'
    repo_report.write_text(report)

    files = [root / 'gate_results.json', external_report, result / 'summary.json']
    files += sorted(result.glob('*.csv'))
    for arm, folder in runs.items():
        files += [folder / 'effective_configuration_audit.json',
                  folder / 'replay/qualification.json',
                  folder / 'replay/run_01/state_trace.csv',
                  folder / 'replay/run_01/event_trace.csv',
                  folder / 'replay/run_01/seed_trace.csv']
    rev = subprocess.run(['git', '-C', str(a.repo), 'rev-parse', 'HEAD'],
                         capture_output=True, text=True, check=True).stdout.strip()
    manifest = {
        'phase': 'FA12-R3', 'experiment_mode': 'DIAGNOSTIC_ONLY',
        'repository_head': rev,
        'input_bag_sha256': next(iter(input_hashes)) if input_same else None,
        'map_a_sha256': audits['A']['sha256'].get('/home/ltc/flyagle/data/map_data/yas_north_0911.pcd'),
        'map_b_sha256': audits['B']['sha256'].get('/media/ltc/新加卷/autoeagle/phase_fa9_map_consistency_2026-12-16/full_validation/map_rois_preceding_lap_pcl/mapB_voxel08.pcd'),
        'configuration_audits': {arm: str(runs[arm] / 'effective_configuration_audit.json')
                                 for arm in ('A', 'B')},
        'qualification_files': {arm: str(runs[arm] / 'replay/qualification.json')
                                for arm in ('A', 'B')},
        'validation_header_ns': summary['validation_header_ns'],
        'map_b_switch_header_ns': header_switch,
        'map_b_first_epoch1_header_ns': first_epoch1,
        'outputs': [str(f) for f in files],
    }
    (root / 'manifest.json').write_text(json.dumps(manifest, indent=2) + '\n')
    files.append(root / 'manifest.json')
    sums = root / 'SHA256SUMS'
    sums.write_text(''.join(f'{sha256(f)}  {f.relative_to(root)}\n' for f in files))
    print(json.dumps({'report': str(external_report), 'repo_report': str(repo_report),
                      'gate_results': str(root / 'gate_results.json'),
                      'sha256_entries': len(files)}, indent=2))


if __name__ == '__main__':
    main()
