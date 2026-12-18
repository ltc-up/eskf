#!/usr/bin/env python3
"""One-player Loop8 first-lap run with a single live start pose and activation."""
import hashlib
import csv
import os
from pathlib import Path
import re
import signal
import subprocess
import sys
import time

import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parents[2]
RESEARCH = Path(__file__).resolve().parent
ARCHIVE = Path(os.environ.get("I10P2_ARCHIVE", "/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p2_gicp_validation_2026-12-05"))
BAG = Path("/media/ltc/T7/loop8_loc")
MAP = Path("/home/ltc/flyagle/data/map_data/map_1224.pcd")
BASE_NS = 1791995938851263474
END_OFFSET_S = float(os.environ.get("I10P2_END_OFFSET_S", "925"))
CANDIDATES = {
    "G0": RESEARCH / "config/G0_cuda_ndt.yaml",
    "G1": RESEARCH / "config/G1_small_gicp_omp4.yaml",
    "G2": RESEARCH / "config/G2_far_cuda_gicp.yaml",
}

candidate = sys.argv[1] if len(sys.argv) > 1 else ""
if candidate not in CANDIDATES:
    raise SystemExit("usage: run_loop8_first_lap.py G0|G1|G2")
run_name = os.environ.get("I10P2_RUN_NAME", f"{candidate}_first_lap")
out = ARCHIVE / "replays" / run_name
if out.exists():
    raise SystemExit(f"refuse to overwrite {out}")
if not (BAG / "metadata.yaml").is_file() or not MAP.is_file():
    raise SystemExit("Loop8 bag or map is unavailable")
out.mkdir(parents=True)
for folder in ("ndt_profile", "ros_home", "ros_log", "ros_outputs"):
    (out / folder).mkdir()

eskf = RESEARCH / "config/eskf_calibrated_fixed.yaml"
deskew = RESEARCH / "config/loop8_deskew.yaml"
ndt = CANDIDATES[candidate]
env = os.environ.copy()
env.update({
    "ROS_DOMAIN_ID": os.environ.get("ROS_DOMAIN_ID", "167"),
    "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
    "ROS_AUTOMATIC_DISCOVERY_RANGE": "LOCALHOST",
    "ROS_HOME": str(out / "ros_home"),
    "ROS_LOG_DIR": str(out / "ros_log"),
    "GOMP_SPINCOUNT": "100",
})

def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()

manifest = {
    "candidate": candidate,
    "external_head": subprocess.check_output(["git", "-C", str(ROOT), "rev-parse", "HEAD"], text=True).strip(),
    "bag": str(BAG), "bag_file": str(BAG / "loop8_0.mcap"),
    "map": str(MAP), "map_sha256": sha(MAP),
    "eskf_config": str(eskf), "eskf_config_sha256": sha(eskf),
    "deskew_config": str(deskew), "deskew_config_sha256": sha(deskew),
    "frontend_config": str(ndt), "frontend_config_sha256": sha(ndt),
    "playback": "one ros2 bag player, rate=1, raw sensor whitelist only",
    "start_offset_s": 0, "init_offset_s": 3,
    "end_offset_s": END_OFFSET_S,
    "end_time_basis": "I9 full-run first return to start pose at 912.4s plus recovery buffer; verify again on this trajectory",
    "initial_pose": "one /initialpose3d topic pub from same raw bag production EKF pose near live /clock; used for init only",
    "activation": "one persistent /trigger_node request; no global_init",
    "seed_topic": "/localization/eskf/seed_odom",
    "atomic_topic": "/localization/lidar_match",
    "eskf_lidar": {"mode": "calibrated_fixed", "XYZ_variance_m2": [0.25, 0.25, 0.25], "attitude_std_deg": [1, 1, 1], "robust_update_mode": "hard_gate"},
    "use_gnss_online": False,
    "recorded_topics": [
        "/clock", "/initialpose3d", "/localization/pose_twist_fusion_filter/kinematic_state",
        "/localization/eskf/seed_odom", "/localization/ndt_pose", "/localization/lidar_match",
        "/localization/eskf/lidar_observation", "/localization/eskf/prediction",
        "/localization/deskew/pose", "/localization/twist_estimator/twist_from_ins",
        "/eskf_state", "/diagnostics", "/sensor/bosch/imu", "/vectornav/raw/imu",
        "/vectornav/raw/attitude", "/vectornav/raw/common", "/vectornav/raw/ins",
        "/vectornav/raw/gps", "/vectornav/raw/gps2", "/sensor/kistler/measurement",
        "/sensor/kistler/status", "/vehicle/eav26_bsu/wheels_speed",
    ],
}
(out / "manifest.yaml").write_text(yaml.safe_dump(manifest, sort_keys=False))
for src, name in ((eskf, "eskf_config.yaml"), (deskew, "deskew_config.yaml"), (ndt, "frontend_config.yaml")):
    (out / name).write_bytes(src.read_bytes())

proc = []
def start(name, argv):
    f = (out / f"{name}.log").open("w")
    p = subprocess.Popen(argv, env=env, stdout=f, stderr=subprocess.STDOUT, start_new_session=True)
    proc.append((name, p, f))
    return p

def stop():
    for _, p, _ in reversed(proc):
        if p.poll() is None:
            try: os.killpg(p.pid, signal.SIGINT)
            except ProcessLookupError: pass
    for _, p, f in reversed(proc):
        try: p.wait(timeout=20)
        except subprocess.TimeoutExpired:
            try: os.killpg(p.pid, signal.SIGTERM)
            except ProcessLookupError: pass
            p.wait(timeout=5)
        f.close()

def clock_ns():
    p = subprocess.run(["ros2", "topic", "echo", "--once", "/clock", "--field", "clock"], env=env, text=True, capture_output=True, timeout=15)
    if p.returncode: raise RuntimeError(f"cannot read /clock: {p.stderr}")
    m = re.search(r"sec:\s*(\d+)\s+nanosec:\s*(\d+)", p.stdout)
    if not m: raise RuntimeError("cannot parse /clock: " + p.stdout)
    return int(m.group(1)) * 1_000_000_000 + int(m.group(2))

def source_pose(target_ns):
    topic = "/localization/pose_twist_fusion_filter/kinematic_state"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(BAG), storage_id="mcap"), rosbag2_py.ConverterOptions("", ""))
    types = {x.name: x.type for x in reader.get_all_topics_and_types()}
    if topic not in types: raise RuntimeError("production pose topic absent in raw bag")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    reader.seek(target_ns)
    typ = get_message(types[topic])
    best = None
    for _ in range(80):
        if not reader.has_next(): break
        _, data, _ = reader.read_next()
        m = deserialize_message(data, typ)
        h = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        d = abs(h - target_ns)
        if best is None or d < best[0]: best = (d, m)
        if h > target_ns + 10_000_000: break
    if best is None or best[0] > 30_000_000: raise RuntimeError("no production pose within 30ms of initialization time")
    return best

try:
    launch_file = RESEARCH / "loop8_first_lap.launch.py"
    p = start("stack", ["ros2", "launch", str(launch_file),
        f"eskf_config:={eskf}", f"deskew_config:={deskew}", f"ndt_config:={ndt}",
        f"ndt_log_dir:={out / 'ndt_profile'}", "use_sim_time:=true",
        "atomic_match_topic:=/localization/lidar_match"])
    deadline = time.time() + 240
    while time.time() < deadline:
        text = (out / "stack.log").read_text(errors="replace")
        if "LocalMapManager started." in text: break
        if "process has died" in text and "component_container_mt" in text:
            raise RuntimeError("LiDAR component container exited during backend/map initialization")
        if p.poll() is not None: raise RuntimeError("stack exited before the map was ready")
        time.sleep(1)
    else: raise RuntimeError("map readiness timeout")
    time.sleep(1)

    # Save actual package resolution, parameters and graph before input playback.
    checks = {
        "ros2_pkg_eskf.txt": ["ros2", "pkg", "prefix", "eskf_localizer"],
        "ros2_pkg_lidar.txt": ["ros2", "pkg", "prefix", "lidar_ndt"],
        "nodes.txt": ["ros2", "node", "list", "-a"],
        "match_topic_info.txt": ["ros2", "topic", "info", "--verbose", "/localization/lidar_match"],
        "pose_topic_info.txt": ["ros2", "topic", "info", "--verbose", "/localization/ndt_pose"],
    }
    for name, argv in checks.items():
        q = subprocess.run(argv, env=env, text=True, capture_output=True, timeout=30)
        (out / name).write_text(q.stdout + q.stderr)
        if q.returncode: raise RuntimeError(f"ROS graph check failed: {name}")
    expected_eskf_prefix = str(ARCHIVE / "install/eskf")
    expected_lidar_prefix = str(ARCHIVE / "install/frontend_gicp")
    if Path((out / "ros2_pkg_eskf.txt").read_text().strip()).resolve() != Path(expected_eskf_prefix).resolve():
        raise RuntimeError("ESKF package did not resolve to the external P2 overlay")
    if Path((out / "ros2_pkg_lidar.txt").read_text().strip()).resolve() != Path(expected_lidar_prefix).resolve():
        raise RuntimeError("LiDAR package did not resolve to the external P2 overlay")
    (out / "eskf_parameters.yaml").write_text(subprocess.run(["ros2", "param", "dump", "/eskf_localizer"], env=env, text=True, capture_output=True, check=True, timeout=20).stdout)
    ndt_node = "/lidar_ndt"
    (out / "ndt_parameters.yaml").write_text(subprocess.run(["ros2", "param", "dump", ndt_node], env=env, text=True, capture_output=True, check=True, timeout=20).stdout)
    atomic_param = subprocess.run(["ros2", "param", "get", ndt_node, "publish_atomic_match"], env=env, text=True, capture_output=True, timeout=20)
    (out / "atomic_param.txt").write_text(atomic_param.stdout + atomic_param.stderr)
    if "Boolean value is: True" not in atomic_param.stdout: raise RuntimeError("atomic match ROS parameter did not take effect")
    if "eskf_localizer/msg/LidarMatch" not in (out / "match_topic_info.txt").read_text(): raise RuntimeError("atomic message type is absent")

    topics = manifest["recorded_topics"]
    record_uri = out / "ros_outputs" / "loop8_first_lap"
    rec = start("recorder", ["ros2", "bag", "record", "-s", "mcap", "-o", str(record_uri), "--topics", *topics])
    time.sleep(3)
    rec_log = (out / "recorder.log").read_text(errors="replace")
    if "Recording..." not in rec_log: raise RuntimeError("MCAP recorder did not enter Recording state")

    inputs = ["/vectornav/raw/attitude", "/vectornav/raw/common", "/vectornav/raw/gps", "/vectornav/raw/gps2",
        "/vectornav/raw/imu", "/vectornav/raw/ins", "/sensor/bosch/imu", "/sensor/kistler/measurement",
        "/sensor/kistler/status", "/vehicle/eav26_bsu/wheels_speed", "/sensor/lidar_front/points",
        "/sensor/lidar_left/points", "/sensor/lidar_right/points"]
    end_ns = BASE_NS + int(round(END_OFFSET_S * 1e9))
    player = start("single_player", ["ros2", "bag", "play", str(BAG), "--rate", "1", "--clock", "200",
        "--disable-keyboard-controls", "--playback-until-nsec", str(end_ns), "--topics", *inputs])

    init_target = BASE_NS + 3_000_000_000
    deadline = time.time() + 60
    while time.time() < deadline:
        now = clock_ns()
        if now >= init_target: break
        if player.poll() is not None: raise RuntimeError("player ended before start initialization")
        time.sleep(.2)
    else: raise RuntimeError("one-player clock failed to reach start initialization")
    delta, seed = source_pose(now)
    po = seed.pose.pose
    cov = list(seed.pose.covariance)
    msg = (f"{{header: {{stamp: {{sec: {now//10**9}, nanosec: {now%10**9}}}, frame_id: map}}, pose: "
        f"{{pose: {{position: {{x: {po.position.x:.17g}, y: {po.position.y:.17g}, z: {po.position.z:.17g}}}, "
        f"orientation: {{x: {po.orientation.x:.17g}, y: {po.orientation.y:.17g}, z: {po.orientation.z:.17g}, w: {po.orientation.w:.17g}}}}}, covariance: {cov}}}}}")
    (out / "initial_pose.txt").write_text(f"live_clock_ns={now}\nsource_header={seed.header.stamp.sec}.{seed.header.stamp.nanosec:09d}\nsource_delta_ms={delta/1e6:.6f}\nmessage={msg}\n")
    pub = subprocess.run(["ros2", "topic", "pub", "--once", "--qos-durability", "transient_local", "--max-wait-time-secs", "5",
        "--keep-alive", "1", "/initialpose3d", "geometry_msgs/msg/PoseWithCovarianceStamped", msg],
        env=env, text=True, capture_output=True, timeout=15)
    (out / "initial_pose_publish.log").write_text(pub.stdout + pub.stderr)
    if pub.returncode: raise RuntimeError("single start pose publish failed")
    deadline = time.time() + 30
    while time.time() < deadline:
        text = (out / "stack.log").read_text(errors="replace")
        if "ESKF_INITIALIZED" in text: break
        if player.poll() is not None: raise RuntimeError("player ended before ESKF initialization")
        time.sleep(.2)
    else: raise RuntimeError("ESKF start-line initialization timed out")
    call = subprocess.run(["ros2", "service", "call", "/trigger_node", "std_srvs/srv/SetBool", "{data: true}"],
        env=env, text=True, capture_output=True, timeout=15)
    (out / "activation.log").write_text(call.stdout + call.stderr)
    if call.returncode: raise RuntimeError("one activation request failed")
    (out / "RUNNING").write_text(f"init_clock_ns={now}\nsource_header={seed.header.stamp.sec}.{seed.header.stamp.nanosec:09d}\nactivation_count=1\nend_ns={end_ns}\n")
    print(f"{candidate}: initialized at live /clock; one activation sent; bag playback continues to {END_OFFSET_S:.3f}s", flush=True)
    while player.poll() is None:
        if p.poll() is not None or rec.poll() is not None: raise RuntimeError("stack or recorder exited during replay")
        time.sleep(2)
    if player.returncode: raise RuntimeError(f"rosbag player exited {player.returncode}")
    # Let queued scans drain before stopping the stack. G0 normally finishes
    # within the 3 s grace period, while CPU/GPU GICP may lag behind the
    # player. Require the recorded profiler to reach the final sensor window.
    profile_path = out / "ndt_profile"
    target_processed_ns = end_ns - 250_000_000
    drain_deadline = time.time() + 60
    latest_sensor_ns = 0
    while time.time() < drain_deadline:
        for profile in profile_path.glob("*.csv"):
            try:
                with profile.open(newline="") as f:
                    rows = csv.DictReader(f)
                    for row in rows:
                        latest_sensor_ns = max(latest_sensor_ns, int(row["sensor_stamp_ns"]))
            except (OSError, ValueError, KeyError):
                continue
        if latest_sensor_ns >= target_processed_ns:
            break
        if p.poll() is not None or rec.poll() is not None:
            raise RuntimeError("stack or recorder exited while waiting for queued scans to drain")
        time.sleep(1)
    (out / "drain_status.txt").write_text(
        f"target_sensor_ns={target_processed_ns}\nlatest_profile_sensor_ns={latest_sensor_ns}\n"
        f"drain_wait_s={60 - max(0, drain_deadline - time.time()):.3f}\n"
    )
    if latest_sensor_ns < target_processed_ns:
        raise RuntimeError("processed profiler did not reach final playback window within 60 s")
    (out / "COMPLETE").write_text(f"single player reached first-lap cutoff at bag offset {END_OFFSET_S:.3f}s\n")
    print(f"{candidate}: playback reached first-lap cutoff", flush=True)
except BaseException as exc:
    (out / "FAILED").write_text(f"{type(exc).__name__}: {exc}\n")
    raise
finally:
    stop()
