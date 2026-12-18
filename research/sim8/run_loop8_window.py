#!/usr/bin/env python3
"""Run one SIM-8 window on a cropped Loop8 bag (19.3 Hz real data).

Uses the proven i10p5 Loop8 launch with the SIM-8 ESKF overlay first in
AMENT_PREFIX_PATH, an NDT-OMP copy of the Loop8 frontend config, and the
i10p5 Loop8 ESKF/deskew extrinsics. No ground truth is used online; the
initial pose comes from the cropped bag's production EKF state.
"""
import argparse
import hashlib
import json
import os
import re
import signal
import subprocess
import time
from pathlib import Path

import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

ROOT = Path(__file__).resolve().parents[2]
I10P5 = ROOT / "research/i10p5"
I10P5_ARCHIVE = Path("/media/ltc/新加卷/autoeagle/eskf_data/archive/local_checkout_legacy_20261217/research/i10p5")
OUT = Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/loop8")
SIM8_INSTALL = Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/install")
NDT_PREFIX = Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p5_high_speed_recovery_2026-12-06/install/frontend_gicp")
HELPER_PREFIX = "/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p1_gicp_residual_2026-12-05/install"
BAG = Path("/media/ltc/T7/loop8_loc")
MAP = Path("/home/ltc/flyagle/data/map_data/map_1224.pcd")
INPUTS = ["/vectornav/raw/attitude", "/vectornav/raw/common", "/vectornav/raw/gps",
          "/vectornav/raw/gps2", "/vectornav/raw/imu", "/vectornav/raw/ins",
          "/sensor/bosch/imu", "/sensor/kistler/measurement", "/sensor/kistler/status",
          "/vehicle/eav26_bsu/wheels_speed", "/sensor/lidar_front/points",
          "/sensor/lidar_left/points", "/sensor/lidar_right/points"]
RECORD = ["/clock", "/initialpose3d",
          "/localization/pose_twist_fusion_filter/kinematic_state",
          "/localization/eskf/seed_odom", "/localization/ndt_pose",
          "/localization/lidar_match", "/localization/eskf/lidar_observation",
          "/localization/eskf/prediction", "/localization/twist_estimator/twist_from_ins",
          "/eskf_state", "/diagnostics", "/sensor/bosch/imu", "/vectornav/raw/imu",
          "/sensor/kistler/measurement", "/sensor/kistler/status",
          "/vehicle/eav26_bsu/wheels_speed", "/sensor/lidar_front/points",
          "/sensor/lidar_left/points", "/sensor/lidar_right/points"]


def sha(path):
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for block in iter(lambda: f.read(1 << 20), b""):
            h.update(block)
    return h.hexdigest()


def clock_ns(env):
    p = subprocess.run(["ros2", "topic", "echo", "--once", "/clock", "--field", "clock"],
                       env=env, text=True, capture_output=True, timeout=15)
    if p.returncode:
        raise RuntimeError(f"cannot read /clock: {p.stderr}")
    m = re.search(r"sec:\s*(\d+)\s+nanosec:\s*(\d+)", p.stdout)
    if not m:
        raise RuntimeError("cannot parse /clock: " + p.stdout)
    return int(m.group(1)) * 1_000_000_000 + int(m.group(2))


def source_pose(bag, target_ns):
    topic = "/localization/pose_twist_fusion_filter/kinematic_state"
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in types:
        raise RuntimeError("production pose topic absent from crop bag")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    reader.seek(target_ns)
    typ = get_message(types[topic])
    best = None
    for _ in range(200):
        if not reader.has_next():
            break
        _, data, _ = reader.read_next()
        m = deserialize_message(data, typ)
        h = m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec
        d = abs(h - target_ns)
        if best is None or d < best[0]:
            best = (d, m)
        if h > target_ns + 10_000_000:
            break
    if best is None or best[0] > 100_000_000:
        raise RuntimeError("no production pose within 100 ms of initialization time")
    return best


def first_front_stamp(bag):
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/sensor/lidar_front/points"]))
    if not reader.has_next():
        raise RuntimeError("crop bag has no front LiDAR")
    _, raw, _ = reader.read_next()
    m = deserialize_message(raw, get_message(types["/sensor/lidar_front/points"]))
    return m.header.stamp.sec * 1_000_000_000 + m.header.stamp.nanosec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--bag", type=Path, required=True, help="cropped Loop8 bag")
    ap.add_argument("--pose-bag", type=Path, default=None,
                    help="bag holding the production pose topic for initialization "
                         "(defaults to --bag; the raw crop may omit it)")
    ap.add_argument("--sim8", action="store_true")
    ap.add_argument("--sim8-motion", action="store_true")
    ap.add_argument("--sim8-fallback", action="store_true")
    ap.add_argument("--sim8-recovery", action="store_true")
    ap.add_argument("--sim8-sigma-floor", type=float, default=0.0)
    ap.add_argument("--domain", type=int, default=167)
    a = ap.parse_args()
    run = OUT / a.tag
    if run.exists():
        raise RuntimeError(f"refuse overwrite {run}")
    pose_bag = a.pose_bag or a.bag
    if not (a.bag / "metadata.yaml").is_file() or not MAP.is_file() \
            or not (pose_bag / "metadata.yaml").is_file():
        raise RuntimeError("crop bag, pose bag, or map unavailable")
    for d in ("ndt_profile", "ros_home", "ros_log", "snapshots"):
        (run / d).mkdir(parents=True, exist_ok=True)

    ndt = yaml.safe_load((I10P5 / "config/G0_cuda_ndt.yaml").read_text())
    ndt["use_gpu_ndt"] = False
    ndt["registration_backend"] = "ndt_omp"
    ndt["pcd_path"] = str(MAP)
    (run / "ndt.yaml").write_text(yaml.safe_dump(ndt, sort_keys=False))
    eskf = yaml.safe_load((I10P5_ARCHIVE / "config/eskf_calibrated_fixed.yaml").read_text())
    params = eskf["/**"]["ros__parameters"]
    params["research.export_lidar_matrices"] = True
    params["research.event_trace_path"] = str(run / "events.csv")
    params["research.state_trace_path"] = str(run / "states.csv")
    params["research.kistler_gain_path"] = str(run / "kistler_gain.csv")
    params["research.lidar_header_yaw_path"] = str(run / "lidar_header_yaw.csv")
    params["sim8.enable"] = bool(a.sim8)
    params["sim8.motion.enable"] = bool(a.sim8_motion)
    params["sim8.velocity.fallback"] = bool(a.sim8_fallback)
    params["sim8.recovery.enable"] = bool(a.sim8_recovery)
    params["sim8.motion.sigma_floor_m"] = a.sim8_sigma_floor
    (run / "eskf.yaml").write_text(yaml.safe_dump(eskf, sort_keys=False))
    deskew = I10P5_ARCHIVE / "config/loop8_deskew.yaml"

    manifest = dict(matcher="ndt_omp", bag=str(a.bag), source_bag=str(BAG),
                    map=str(MAP), map_sha256=sha(MAP),
                    pose_bag=str(pose_bag),
                    eskf_config=str(run / "eskf.yaml"),
                    deskew_config=str(deskew), frontend_config=str(run / "ndt.yaml"),
                    first_front_lidar_ns=first_front_stamp(a.bag),
                    sim8=dict(enable=a.sim8, motion=a.sim8_motion,
                              fallback=a.sim8_fallback, recovery=a.sim8_recovery,
                              sigma_floor_m=a.sim8_sigma_floor),
                    domain=a.domain, gt_online=False, raw_topics=INPUTS,
                    record_topics=RECORD)
    input_manifest = a.bag / "sim7_closed_loop_input.json"
    if input_manifest.is_file():
        manifest["input_fault_manifest"] = json.loads(input_manifest.read_text())
    (run / "manifest.json").write_text(json.dumps(manifest, indent=2))

    env = os.environ.copy()
    sim8_eskf_lib = str(SIM8_INSTALL / "eskf_localizer/lib")
    extra_libs = [sim8_eskf_lib, str(NDT_PREFIX / "lib"),
                  HELPER_PREFIX + "/lidar/lib", HELPER_PREFIX + "/param_management_cpp/lib",
                  "/home/ltc/flyagle/auto-eagle/install/ndt_omp/lib",
                  "/home/ltc/flyagle/auto-eagle/install/ndt_gpu_matcher/lib",
                  "/home/ltc/flyagle/auto-eagle/install/vectornav_msgs/lib",
                  "/home/ltc/flyagle/auto-eagle/install/eskf_localizer/lib"]
    env["AMENT_PREFIX_PATH"] = str(SIM8_INSTALL / "eskf_localizer") + ":" + \
        str(NDT_PREFIX) + ":" + env.get("AMENT_PREFIX_PATH", "")
    env["LD_LIBRARY_PATH"] = ":".join(extra_libs + [env.get("LD_LIBRARY_PATH", "")])
    env.update(ROS_DOMAIN_ID=str(a.domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", ROS_HOME=str(run / "ros_home"),
               ROS_LOG_DIR=str(run / "ros_log"), GOMP_SPINCOUNT="100", OMP_NUM_THREADS="4")
    prefixes = {}
    for package in ("eskf_localizer", "lidar_ndt"):
        prefixes[package] = subprocess.run(["ros2", "pkg", "prefix", package], env=env,
                                           text=True, capture_output=True, check=True,
                                           timeout=10).stdout.strip()
    if not prefixes["eskf_localizer"].startswith(str(SIM8_INSTALL) + "/"):
        raise RuntimeError(f"wrong ESKF overlay: {prefixes['eskf_localizer']}")
    if Path(prefixes["lidar_ndt"]).resolve() != NDT_PREFIX.resolve():
        raise RuntimeError(f"wrong NDT frontend overlay: {prefixes['lidar_ndt']}")
    executable = str(Path(prefixes["eskf_localizer"]) / "lib/eskf_localizer/eskf_node")
    dependencies = subprocess.run(["ldd", executable], env=env, text=True,
                                  capture_output=True, check=True, timeout=10).stdout
    core_line = next((line.strip() for line in dependencies.splitlines()
                      if "libeskf_core.so =>" in line), "")
    if not core_line or not core_line.split("=>", 1)[1].strip().startswith(sim8_eskf_lib):
        raise RuntimeError(f"ESKF runtime core library is not from SIM-8: {core_line}")
    manifest["resolved_eskf_core_library"] = core_line
    manifest["resolved_package_prefixes"] = prefixes
    (run / "manifest.json").write_text(json.dumps(manifest, indent=2))
    procs = []

    def start(name, argv):
        log = (run / f"{name}.log").open("w")
        proc = subprocess.Popen(argv, env=env, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)
        procs.append((proc, log))
        return proc

    try:
        stack = start("stack", ["ros2", "launch", str(I10P5_ARCHIVE / "loop8_full.launch.py"),
                                f"eskf_config:={run / 'eskf.yaml'}",
                                f"deskew_config:={deskew}", f"ndt_config:={run / 'ndt.yaml'}",
                                f"ndt_log_dir:={run / 'ndt_profile'}", "use_sim_time:=true",
                                "atomic_match_topic:=/localization/lidar_match",
                                "research_capture_enabled:=false"])
        deadline = time.time() + 240
        while time.time() < deadline:
            text = (run / "stack.log").read_text(errors="replace")
            if "LocalMapManager started." in text:
                break
            if stack.poll() is not None:
                raise RuntimeError("stack exited before the map was ready")
            time.sleep(1)
        else:
            raise RuntimeError("map readiness timeout")
        time.sleep(1)
        recorder = start("record", ["ros2", "bag", "record", "-s", "mcap",
                                    "-o", str(run / "output"), "--topics", *RECORD])
        time.sleep(3)
        start_ns = manifest["first_front_lidar_ns"]
        player = start("player", ["ros2", "bag", "play", str(a.bag), "--rate", "1",
                                  "--clock", "200", "--disable-keyboard-controls",
                                  "--topics", *INPUTS])
        target_ns = start_ns + 2_500_000_000
        deadline = time.time() + 60
        while time.time() < deadline:
            now = clock_ns(env)
            if now >= target_ns:
                break
            if player.poll() is not None:
                raise RuntimeError("player ended before initialization")
            time.sleep(.2)
        else:
            raise RuntimeError("clock did not reach initialization time")
        delta, seed = source_pose(pose_bag, now)
        po = seed.pose.pose
        cov = list(seed.pose.covariance)
        msg = (f"{{header: {{stamp: {{sec: {now // 10**9}, nanosec: {now % 10**9}}}, "
               f"frame_id: map}}, pose: {{pose: {{position: {{x: {po.position.x:.17g}, "
               f"y: {po.position.y:.17g}, z: {po.position.z:.17g}}}, orientation: "
               f"{{x: {po.orientation.x:.17g}, y: {po.orientation.y:.17g}, "
               f"z: {po.orientation.z:.17g}, w: {po.orientation.w:.17g}}}}}, "
               f"covariance: {cov}}}}}")
        (run / "initial_pose.txt").write_text(
            f"live_clock_ns={now}\nsource_header={seed.header.stamp.sec}."
            f"{seed.header.stamp.nanosec:09d}\nsource_delta_ms={delta / 1e6:.6f}\n"
            f"message={msg}\n")
        pub = subprocess.run(["ros2", "topic", "pub", "--once", "--qos-durability",
                              "transient_local", "--max-wait-time-secs", "5",
                              "--keep-alive", "1", "/initialpose3d",
                              "geometry_msgs/msg/PoseWithCovarianceStamped", msg],
                             env=env, text=True, capture_output=True, timeout=15)
        (run / "init_pub.log").write_text(pub.stdout + pub.stderr)
        if pub.returncode:
            raise RuntimeError("initial pose publication failed")
        deadline = time.time() + 30
        while time.time() < deadline:
            text = (run / "stack.log").read_text(errors="replace")
            if "ESKF_INITIALIZED" in text:
                break
            if player.poll() is not None:
                raise RuntimeError("player ended before ESKF initialization")
            time.sleep(.2)
        else:
            raise RuntimeError("ESKF start-line initialization timed out")
        call = subprocess.run(["ros2", "service", "call", "/trigger_node",
                               "std_srvs/srv/SetBool", "{data: true}"], env=env,
                              text=True, capture_output=True, timeout=15)
        (run / "activation.log").write_text(call.stdout + call.stderr)
        if call.returncode:
            raise RuntimeError("activation request failed")
        while player.poll() is None:
            if stack.poll() is not None or recorder.poll() is not None:
                raise RuntimeError("stack or recorder exited during replay")
            time.sleep(2)
        if player.returncode:
            raise RuntimeError(f"player exited {player.returncode}")
        target_processed_ns = start_ns + 55_000_000_000
        deadline = time.time() + 90
        latest = 0
        while time.time() < deadline:
            for profile in (run / "ndt_profile").glob("*.csv"):
                try:
                    with profile.open(newline="") as f:
                        import csv as _csv
                        for row in _csv.DictReader(f):
                            latest = max(latest, int(row["sensor_stamp_ns"]))
                except (OSError, ValueError, KeyError):
                    continue
            if latest >= target_processed_ns:
                break
            if stack.poll() is not None or recorder.poll() is not None:
                raise RuntimeError("stack or recorder exited while draining scans")
            time.sleep(1)
        (run / "drain_status.txt").write_text(
            f"target_sensor_ns={target_processed_ns}\nlatest_profile_sensor_ns={latest}\n")
        if latest < target_processed_ns:
            raise RuntimeError("frontend did not reach the final scan window")
        time.sleep(3)
        os.killpg(recorder.pid, signal.SIGINT)
        recorder.wait(timeout=15)
        import csv
        with (run / "events.csv").open() as stream:
            lidar_events = sum(row["source"] == "LIDAR" for row in csv.DictReader(stream))
        if lidar_events == 0:
            raise RuntimeError("invalid loop: no LiDAR Match events reached ESKF")
        (run / "lidar_event_count.txt").write_text(f"{lidar_events}\n")
        (run / "COMPLETE").write_text(f"crop replay reached EOF; lidar_events={lidar_events}\n")
        print(f"{a.tag}: complete, {lidar_events} LiDAR events", flush=True)
    except BaseException as exc:
        (run / "FAILED").write_text(f"{type(exc).__name__}: {exc}\n")
        raise
    finally:
        for proc, log in reversed(procs):
            if proc.poll() is None:
                try:
                    os.killpg(proc.pid, signal.SIGINT)
                except ProcessLookupError:
                    pass
        for proc, log in reversed(procs):
            try:
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(proc.pid, signal.SIGTERM)
                except ProcessLookupError:
                    pass
                proc.wait(timeout=5)
            log.close()


if __name__ == "__main__":
    main()
