"""Summarize a host-collected Phase I2 ROS bag and NDT frame profile."""
import argparse
import bisect
import csv
import json
import math
import statistics
from collections import Counter, defaultdict
from pathlib import Path


def percentile(values, fraction):
    if not values:
        return None
    ordered = sorted(values)
    index = (len(ordered) - 1) * fraction
    low = int(index)
    high = min(low + 1, len(ordered) - 1)
    return ordered[low] + (ordered[high] - ordered[low]) * (index - low)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def numeric_byte_field(value):
    if isinstance(value, (bytes, bytearray)):
        return int.from_bytes(value, byteorder='little')
    return int(value)


def read_rosbag(path):
    try:
        import rosbag2_py
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except ImportError as exc:
        raise RuntimeError('source ROS2 Jazzy and the package overlay before analysis') from exc

    metadata_path = path / 'metadata.yaml' if path.is_dir() else path.parent / 'metadata.yaml'
    storage_id = 'sqlite3'
    if metadata_path.is_file():
        import yaml
        metadata = yaml.safe_load(metadata_path.read_text())
        storage_id = metadata.get('rosbag2_bagfile_information', {}).get('storage_identifier', storage_id)
    reader = rosbag2_py.SequentialReader()
    reader.open(
        rosbag2_py.StorageOptions(uri=str(path), storage_id=storage_id),
        rosbag2_py.ConverterOptions(input_serialization_format='cdr', output_serialization_format='cdr'))
    types = {item.name: item.type for item in reader.get_all_topics_and_types()}
    counts = Counter()
    odometry = {}
    observer_loc = {}
    observer_state = []
    observer_status = Counter()
    eskf_states = Counter()
    diagnostics = Counter()
    diagnostic_latest = {}
    tf_frames = Counter()
    tf_base = []
    topic_times = defaultdict(list)
    cov_bad = 0
    while reader.has_next():
        topic, serialized, bag_time = reader.read_next()
        counts[topic] += 1
        topic_times[topic].append(bag_time)
        typename = types.get(topic)
        if typename not in {
            'nav_msgs/msg/Odometry',
            'a2rl_bs_msgs/msg/Localization',
            'a2rl_bs_msgs/msg/EgoState',
            'a2rl_bs_msgs/msg/ModuleStatusReport',
            'std_msgs/msg/String',
            'diagnostic_msgs/msg/DiagnosticArray',
            'tf2_msgs/msg/TFMessage',
        }:
            continue
        msg = deserialize_message(serialized, get_message(typename))
        if typename == 'nav_msgs/msg/Odometry':
            key = msg.header.stamp.sec * 1_000_000_000 + msg.header.stamp.nanosec
            if key:
                p = msg.pose.pose.position
                q = msg.pose.pose.orientation
                yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                odometry[key] = (p.x, p.y, p.z, yaw)
            values = list(msg.pose.covariance) + list(msg.twist.covariance)
            if any(not math.isfinite(x) for x in values) or any(values[i] < -1e-9 for i in (0, 7, 14, 21, 28, 35, 36, 43, 50, 57, 64, 71)):
                cov_bad += 1
        elif typename == 'a2rl_bs_msgs/msg/Localization' and topic.endswith('/ego_loc'):
            key = int(msg.timestamp.nanoseconds)
            if key:
                observer_loc[key] = (msg.position.x, msg.position.y, msg.position.z, msg.orientation_ypr.z)
        elif typename == 'a2rl_bs_msgs/msg/EgoState' and topic.endswith('/ego_state'):
            observer_state.append(int(msg.timestamp.nanoseconds))
        elif typename == 'a2rl_bs_msgs/msg/ModuleStatusReport':
            observer_status[str(msg.status_code)] += 1
        elif typename == 'std_msgs/msg/String' and topic.endswith('/state'):
            eskf_states[msg.data] += 1
        elif typename == 'diagnostic_msgs/msg/DiagnosticArray':
            for status in msg.status:
                diagnostics[f'{status.name}:{status.message}'] += 1
                values = {item.key: item.value for item in status.values}
                diagnostic_latest[status.name] = {**values, 'message': status.message,
                                                  'level': numeric_byte_field(status.level)}
        elif typename == 'tf2_msgs/msg/TFMessage':
            for transform in msg.transforms:
                tf_frames[f'{transform.header.frame_id}->{transform.child_frame_id}'] += 1
                if transform.header.frame_id == 'map' and transform.child_frame_id == 'base_link':
                    t = transform.transform.translation
                    q = transform.transform.rotation
                    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                                     1.0 - 2.0 * (q.y * q.y + q.z * q.z))
                    stamp = transform.header.stamp.sec * 1_000_000_000 + transform.header.stamp.nanosec
                    tf_base.append((stamp, t.x, t.y, t.z, yaw))

    return {
        'topic_counts': counts,
        'topic_times': topic_times,
        'odometry': odometry,
        'observer_loc': observer_loc,
        'observer_state': observer_state,
        'observer_status': observer_status,
        'eskf_states': eskf_states,
        'diagnostics': diagnostics,
        'diagnostic_latest': diagnostic_latest,
        'tf_frames': tf_frames,
        'tf_base': tf_base,
        'invalid_covariance_messages': cov_bad,
    }


def load_profile(path):
    if not path.exists():
        return [], 'No lidar_ndt profiling CSV found.'
    records = []
    with path.open(newline='') as handle:
        for row in csv.DictReader(handle):
            records.append(row)
    return records, ''


def input_bag_metadata(path):
    if path is None:
        return None
    try:
        import yaml
    except ImportError:
        return {'error': 'PyYAML unavailable'}
    metadata_path = path / 'metadata.yaml'
    if not metadata_path.is_file():
        return {'error': f'metadata.yaml missing: {metadata_path}'}
    payload = yaml.safe_load(metadata_path.read_text())['rosbag2_bagfile_information']
    topics = {}
    for entry in payload.get('topics_with_message_count', []):
        meta = entry['topic_metadata']
        topics[meta['name']] = {'type': meta['type'], 'messages': int(entry['message_count'])}
    return {'duration_ns': int(payload['duration']['nanoseconds']),
            'start_ns': int(payload['starting_time']['nanoseconds_since_epoch']),
            'message_count': int(payload['message_count']), 'topics': topics}


def numeric(rows, key):
    out = []
    for row in rows:
        try:
            value = float(row[key])
            if math.isfinite(value):
                out.append(value)
        except (KeyError, TypeError, ValueError):
            pass
    return out


def write_xy_plot(rows, target):
    if len(rows) < 2:
        return False
    xs = [float(row[1]) for row in rows] + [float(row[5]) for row in rows]
    ys = [float(row[2]) for row in rows] + [float(row[6]) for row in rows]
    xmin, xmax = min(xs), max(xs)
    ymin, ymax = min(ys), max(ys)
    width, height, margin = 1000, 760, 40
    sx = (width - 2 * margin) / max(xmax - xmin, 1e-9)
    sy = (height - 2 * margin) / max(ymax - ymin, 1e-9)
    scale = min(sx, sy)
    xoff = (width - scale * (xmax - xmin)) / 2
    yoff = (height - scale * (ymax - ymin)) / 2
    def point(x, y):
        return f'{xoff + (x - xmin) * scale:.1f},{height - yoff - (y - ymin) * scale:.1f}'
    eskf = ' '.join(point(float(r[1]), float(r[2])) for r in rows)
    obs = ' '.join(point(float(r[5]), float(r[6])) for r in rows)
    svg = f'''<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}" viewBox="0 0 {width} {height}">
<rect width="100%" height="100%" fill="white"/><text x="24" y="28" font-family="sans-serif" font-size="18">loop44 XY trajectories: ESKF base_link and base_observer ego_loc COG</text>
<polyline points="{eskf}" fill="none" stroke="#1565c0" stroke-width="2"/>
<polyline points="{obs}" fill="none" stroke="#ef6c00" stroke-width="2"/>
<text x="25" y="{height-20}" font-family="sans-serif" font-size="14" fill="#1565c0">ESKF base_link</text>
<text x="180" y="{height-20}" font-family="sans-serif" font-size="14" fill="#ef6c00">base_observer ego_loc COG</text></svg>'''
    target.write_text(svg)
    return True


def write_timing_plot(rows, target):
    points = []
    for row in rows:
        try:
            points.append((int(row['sensor_stamp_ns']), float(row['matching_total_ms'])))
        except (KeyError, TypeError, ValueError):
            pass
    if len(points) < 2:
        return False
    xmin, xmax = points[0][0], points[-1][0]
    ymax = max(1.0, max(y for _, y in points))
    width, height, margin = 1000, 500, 40
    xy = ' '.join(f'{margin + (t-xmin)/max(1,xmax-xmin)*(width-2*margin):.1f},{height-margin-y/ymax*(height-2*margin):.1f}' for t,y in points)
    target.write_text(f'''<svg xmlns="http://www.w3.org/2000/svg" width="{width}" height="{height}"><rect width="100%" height="100%" fill="white"/><text x="24" y="28" font-family="sans-serif" font-size="18">NDT per-frame matching total (ms)</text><polyline points="{xy}" fill="none" stroke="#6a1b9a" stroke-width="1.5"/></svg>''')
    return True


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run_dir', type=Path)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--baseline-csv', type=Path,
                        help='optional G2-N CSV with sensor_stamp_ns,x,y,yaw columns')
    parser.add_argument('--input-bag', type=Path,
                        help='original read-only bag directory; metadata is used for topic coverage')
    args = parser.parse_args()
    run_dir = args.run_dir.resolve()
    output = (args.output or run_dir / 'analysis').resolve()
    output.mkdir(parents=True, exist_ok=True)
    bag = run_dir / 'observed'
    if not bag.is_dir():
        raise SystemExit(f'output bag not found: {bag}')

    data = read_rosbag(bag)
    input_info = input_bag_metadata(args.input_bag)
    profile_files = sorted((run_dir / 'ndt').glob('lidar_ndt_runtime_profiling_*.csv'))
    profiles = []
    if profile_files:
        profiles, _ = load_profile(profile_files[-1])
    matched = sorted(set(data['odometry']) & set(data['observer_loc']))
    discrepancies = []
    trajectory_rows = []
    for stamp in matched:
        bx, by, bz, yaw = data['odometry'][stamp]
        ox, oy, oz, oyaw = data['observer_loc'][stamp]
        expected_x = bx + 1.332 * math.cos(yaw)
        expected_y = by + 1.332 * math.sin(yaw)
        error = math.hypot(ox - expected_x, oy - expected_y)
        yaw_error = math.atan2(math.sin(oyaw - yaw), math.cos(oyaw - yaw))
        discrepancies.append(error)
        trajectory_rows.append((stamp, bx, by, bz, yaw, ox, oy, oz, oyaw, expected_x, expected_y, error, yaw_error))
    odom_stamps_sorted = sorted(data['odometry'])
    tf_errors = []
    tf_offsets_ms = []
    for tf_stamp, tx, ty, tz, tyaw in data['tf_base']:
        if not odom_stamps_sorted:
            break
        index = bisect.bisect_left(odom_stamps_sorted, tf_stamp)
        candidates = odom_stamps_sorted[max(0, index - 1):min(len(odom_stamps_sorted), index + 1)]
        if not candidates:
            continue
        nearest = min(candidates, key=lambda t: abs(t - tf_stamp))
        bx, by, bz, yaw = data['odometry'][nearest]
        tf_errors.append(math.hypot(tx - bx, ty - by))
        tf_offsets_ms.append(abs(tf_stamp - nearest) * 1e-6)

    with (output / 'topic_counts.csv').open('w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['topic', 'count', 'first_bag_stamp_ns', 'last_bag_stamp_ns'])
        for topic, count in sorted(data['topic_counts'].items()):
            times = data['topic_times'][topic]
            writer.writerow([topic, count, min(times) if times else '', max(times) if times else ''])
    with (output / 'trajectory_observer_check.csv').open('w', newline='') as handle:
        writer = csv.writer(handle)
        writer.writerow(['header_stamp_ns', 'eskf_base_x', 'eskf_base_y', 'eskf_base_z', 'eskf_yaw',
                         'observer_cog_x', 'observer_cog_y', 'observer_cog_z', 'observer_yaw',
                         'expected_cog_x', 'expected_cog_y', 'xy_error_m', 'yaw_error_rad'])
        writer.writerows(trajectory_rows)
    write_xy_plot(trajectory_rows, output / 'trajectory_xy.svg')
    write_timing_plot(profiles, output / 'ndt_timing.svg')

    baseline_summary = 'No G2-N baseline CSV supplied; same-header baseline deltas were not calculated.'
    if args.baseline_csv:
        current = {str(row[0]): row for row in trajectory_rows}
        base = {}
        with args.baseline_csv.open(newline='') as handle:
            for row in csv.DictReader(handle):
                base[str(row['sensor_stamp_ns'])] = (float(row['x']), float(row['y']), float(row['yaw']))
        overlap = sorted(set(current) & set(base), key=int)
        diffs = [math.hypot(float(current[s][1]) - base[s][0], float(current[s][2]) - base[s][1]) for s in overlap]
        baseline_summary = f'G2-N same-header overlap: {len(overlap)} samples; XY delta median={statistics.median(diffs):.4f} m, p95={percentile(diffs, .95):.4f} m.' if diffs else 'G2-N CSV supplied but no matching Header timestamps.'

    timings = numeric(profiles, 'matching_total_ms')
    align = numeric(profiles, 'align_ms')
    valid = [row for row in profiles if str(row.get('measurement_valid') or '').lower() in ('1', 'true')]
    success = [row for row in profiles if str(row.get('success') or '').lower() in ('1', 'true')]
    converged = [row for row in profiles if str(row.get('converged') or '').lower() in ('1', 'true')]
    seed_dt = numeric(profiles, 'seed_dt_ms')
    raw_counts = data['topic_counts']
    lidar_diagnostic = data['diagnostic_latest'].get('eskf_localizer/LIDAR', {})
    try:
        lidar_accepted_total = int(lidar_diagnostic.get('accepted', 0))
        lidar_rejected_total = int(lidar_diagnostic.get('rejected', 0))
    except (TypeError, ValueError):
        lidar_accepted_total = lidar_rejected_total = None
    summary = {
        'run_dir': str(run_dir),
        'input_bag': input_info,
        'recorded_topics': dict(data['topic_counts']),
        'eskf_states': dict(data['eskf_states']),
        'observer_status_codes': dict(data['observer_status']),
        'observer_tf_frames': dict(data['tf_frames']),
        'map_base_tf_vs_eskf': {
            'matched_transforms': len(tf_errors),
            'time_offset_ms_p95': percentile(tf_offsets_ms, .95),
            'xy_error_m_median': statistics.median(tf_errors) if tf_errors else None,
            'xy_error_m_p95': percentile(tf_errors, .95),
            'xy_error_m_max': max(tf_errors) if tf_errors else None,
        },
        'odom_messages_with_invalid_covariance': data['invalid_covariance_messages'],
        'eskf_odom_count': raw_counts.get('/localization/pose_twist_fusion_filter/kinematic_state', 0),
        'deskew_pose_count': raw_counts.get('/localization/deskew/pose', 0),
        'lidar_observation_count': raw_counts.get('/localization/ndt_pose', 0),
        'observer_ego_loc_count': raw_counts.get('/flyeagle/a2rl/observer/ego_loc', 0),
        'observer_ego_state_count': raw_counts.get('/flyeagle/a2rl/observer/ego_state', 0),
        'observer_ego_loc_exact_header_matches': len(matched),
        'observer_cog_xy_error_m': {
            'median': statistics.median(discrepancies) if discrepancies else None,
            'p95': percentile(discrepancies, .95),
            'max': max(discrepancies) if discrepancies else None,
        },
        'lidar_profile_frames': len(profiles),
        'lidar_measurement_valid_frames': len(valid),
        'lidar_success_frames': len(success),
        'lidar_converged_frames': len(converged),
        'lidar_matching_ms': {'median': statistics.median(timings) if timings else None,
                              'p95': percentile(timings, .95), 'p99': percentile(timings, .99),
                              'max': max(timings) if timings else None},
        'lidar_align_ms_p95': percentile(align, .95),
        'causal_seed_age_ms': {'median': statistics.median(seed_dt) if seed_dt else None,
                               'p95': percentile(seed_dt, .95), 'max': max(seed_dt) if seed_dt else None},
        'lidar_diagnostic_latest': lidar_diagnostic,
        'lidar_accepted_total_at_end': lidar_accepted_total,
        'lidar_rejected_total_at_end': lidar_rejected_total,
        'g2n_baseline': baseline_summary,
    }
    if input_info and 'topics' in input_info:
        whitelist = {
            '/vectornav/raw/attitude', '/vectornav/raw/common', '/vectornav/raw/gps',
            '/vectornav/raw/gps2', '/vectornav/raw/imu', '/vectornav/raw/ins',
            '/sensor/bosch/imu', '/sensor/kistler/measurement', '/sensor/kistler/status',
            '/sensor/lidar_front/points', '/sensor/lidar_left/points', '/sensor/lidar_right/points',
        }
        summary['whitelisted_source_message_inventory'] = {
            topic: {'type': item['type'], 'available_messages': item['messages']}
            for topic, item in input_info['topics'].items() if topic in whitelist
        }
        odom_stamps = sorted(data['odometry'])
        source_start = input_info['start_ns']
        source_end = source_start + input_info['duration_ns']
        summary['odom_header_coverage'] = {
            'source_start_ns': source_start, 'source_end_ns': source_end,
            'first_odom_ns': odom_stamps[0] if odom_stamps else None,
            'last_odom_ns': odom_stamps[-1] if odom_stamps else None,
            'header_span_fraction_of_bag': ((odom_stamps[-1] - odom_stamps[0]) / input_info['duration_ns'])
                if len(odom_stamps) > 1 and input_info['duration_ns'] else 0.0,
            'initialization_offset_s': ((odom_stamps[0] - source_start) * 1e-9)
                if odom_stamps else None,
        }
    (output / 'metrics.json').write_text(json.dumps(summary, indent=2, sort_keys=True) + '\n')

    def fmt(value):
        return 'n/a' if value is None else f'{value:.4f}'
    lines = [
        '# Phase I2 loop44 / 0105 analysis', '',
        f"Run: `{run_dir}`", '',
        f"Input bag: {input_info.get('message_count', 'unknown') if input_info else 'not supplied'} messages over {input_info.get('duration_ns', 0) * 1e-9:.3f} s" if input_info and 'message_count' in input_info else 'Input bag metadata not supplied.', '',
        '## Closed-loop outputs', '',
        f"- ESKF Odometry: {summary['eskf_odom_count']}",
        f"- ESKF Odometry Header span fraction of source bag: {fmt(summary.get('odom_header_coverage', {}).get('header_span_fraction_of_bag'))}; initialization offset={fmt(summary.get('odom_header_coverage', {}).get('initialization_offset_s'))} s",
        f"- Deskew prediction poses: {summary['deskew_pose_count']}",
        f"- LiDAR pose output messages: {summary['lidar_observation_count']}",
        f"- NDT profile frames: {len(profiles)} (valid={len(valid)}, success={len(success)}, converged={len(converged)})",
        f"- ESKF states: `{dict(data['eskf_states'])}`",
        f"- Latest ESKF LiDAR health counters: accepted={lidar_accepted_total}, rejected={lidar_rejected_total}; last reason=`{lidar_diagnostic.get('message', 'unreceived')}`",
        f"- Base observer ego_loc / ego_state: {summary['observer_ego_loc_count']} / {summary['observer_ego_state_count']}",
        f"- Observer TF frames: `{dict(data['tf_frames'])}`", '',
        '## Timing and interface checks', '',
        f"- NDT total ms median/p95/p99/max: {fmt(summary['lidar_matching_ms']['median'])} / {fmt(summary['lidar_matching_ms']['p95'])} / {fmt(summary['lidar_matching_ms']['p99'])} / {fmt(summary['lidar_matching_ms']['max'])}",
        f"- Causal Seed age ms median/p95/max: {fmt(summary['causal_seed_age_ms']['median'])} / {fmt(summary['causal_seed_age_ms']['p95'])} / {fmt(summary['causal_seed_age_ms']['max'])}",
        f"- Exact-header ESKF/base_observer matches: {len(matched)}; COG reference conversion XY median/p95/max error: {fmt(summary['observer_cog_xy_error_m']['median'])} / {fmt(summary['observer_cog_xy_error_m']['p95'])} / {fmt(summary['observer_cog_xy_error_m']['max'])} m",
        f"- `map -> base_link` TF checks against nearest ESKF Header: {len(tf_errors)}; time offset p95={fmt(summary['map_base_tf_vs_eskf']['time_offset_ms_p95'])} ms; XY error median/p95/max={fmt(summary['map_base_tf_vs_eskf']['xy_error_m_median'])}/{fmt(summary['map_base_tf_vs_eskf']['xy_error_m_p95'])}/{fmt(summary['map_base_tf_vs_eskf']['xy_error_m_max'])} m",
        f"- Odometry messages with invalid covariance: {data['invalid_covariance_messages']}",
        f"- {baseline_summary}", '',
        f"- XY plot: `{output / 'trajectory_xy.svg'}`; NDT timing plot: `{output / 'ndt_timing.svg'}`",
        'The COG check applies base_observer’s documented 1.332 m forward offset to ESKF `base_link` using yaw. It is a contract check, not an independent truth comparison.',
        'This report does not by itself establish GO: verify full bag coverage, initialization, no LOST interval, device/compute delays, and all required outputs in the recorded topic counts.', '',
    ]
    (output / 'summary.md').write_text('\n'.join(lines))
    print(output / 'summary.md')


if __name__ == '__main__':
    main()
