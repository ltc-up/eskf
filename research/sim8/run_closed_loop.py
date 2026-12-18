#!/usr/bin/env python3
"""Run one real NDT-OMP SIM-8 closed loop (one player and one initialization).

This is the SIM-7 runner with an explicit SIM-8 install overlay and the fixed
SIM-8 candidate switches from SIM8_DESIGN.md §12.3. The ESKF core library and
package prefix are asserted to come from the SIM-8 install, so a SIM-7 or
production library can never silently satisfy the run.
"""
import argparse
import hashlib
import json
import os
import signal
import subprocess
import time
from pathlib import Path

import rosbag2_py
import yaml
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1] / "sim1"
DATA = Path("/media/ltc/新加卷/autoeagle/eskf_data/datasets/SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag")
OUT = Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/closed_loop")
SIM8_INSTALL = Path("/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/install")
MAP = Path("/home/ltc/flyagle/data/map_data/yas_north_0911.pcd")
R_NED_ENU = Rotation.from_matrix([[0, 1, 0], [1, 0, 0], [0, 0, -1]])
R_NWU_ENU = Rotation.from_euler("z", 90, degrees=True)
LEVER = [1.5, 0, 0.31]
RAW = ["/clock", "/tf_static", "/flyeagle/lidar_front/points",
       "/flyeagle/lidar_left/points", "/flyeagle/lidar_right/points",
       "/sensor/bosch/imu", "/sensor/kistler/measurement", "/sensor/kistler/status",
       "/vehicle/eav26_bsu/wheels_speed", "/vehicle/eav26_bsu/psa_status",
       "/flyeagle/vectornav/raw/imu", "/flyeagle/vectornav/raw/attitude",
       "/flyeagle/vectornav/raw/common", "/flyeagle/vectornav/raw/gps",
       "/flyeagle/vectornav/raw/gps2", "/flyeagle/vectornav/raw/ins"]
RECORD = ["/clock", "/initialpose3d", "/localization/ndt_pose",
          "/localization/lidar_match", "/localization/pose_twist_fusion_filter/kinematic_state",
          "/localization/eskf/seed_odom", "/localization/eskf/prediction",
          "/localization/eskf/lidar_observation", "/localization/twist_estimator/twist_from_ins",
          "/eskf_state", "/diagnostics", "/sensor/bosch/imu",
          "/sensor/kistler/measurement", "/sensor/kistler/status",
          "/vehicle/eav26_bsu/wheels_speed", "/flyeagle/lidar_front/points",
          "/flyeagle/lidar_left/points", "/flyeagle/lidar_right/points"]


def gt_start_pose():
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(DATA), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    reader.set_filter(rosbag2_py.StorageFilter(topics=["/flyeagle/ground_truth"]))
    first = None
    while reader.has_next():
        _, buf, _ = reader.read_next()
        m = deserialize_message(buf, get_message("geometry_msgs/msg/PoseStamped"))
        t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
        if first is None:
            first = t
        if t < first + 5:
            continue
        p, q = m.pose.position, m.pose.orientation
        rot = R_NWU_ENU * Rotation.from_quat([q.x, q.y, q.z, q.w])
        enu = R_NED_ENU.apply([p.x, p.y, p.z]) - rot.apply(LEVER)
        return t, enu, rot.as_quat()
    raise RuntimeError("GT initialization sample missing")


def bag_start_pose(bag, topic):
    """First recorded production pose in the bag, used only to initialize."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id="mcap"),
                rosbag2_py.ConverterOptions("", ""))
    types = {t.name: t.type for t in reader.get_all_topics_and_types()}
    if topic not in types:
        raise RuntimeError(f"init pose topic {topic} absent from {bag}")
    reader.set_filter(rosbag2_py.StorageFilter(topics=[topic]))
    if not reader.has_next():
        raise RuntimeError("init pose topic has no messages")
    _, raw, _ = reader.read_next()
    m = deserialize_message(raw, get_message(types[topic]))
    pose = m.pose.pose
    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
    p = [pose.position.x, pose.position.y, pose.position.z]
    q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    return t, p, q


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--tag", required=True)
    ap.add_argument("--duration", type=float, default=100.)
    ap.add_argument("--bag", type=Path, default=DATA,
                    help="raw input MCAP; defaults to the SIM-0 source bag")
    ap.add_argument("--quality-reject", nargs=2, type=float, metavar=("START_S", "END_S"))
    ap.add_argument("--fitness-backend", choices=("ndt_omp", ""), default=None)
    ap.add_argument("--recovery-confirmations", type=int, default=None)
    ap.add_argument("--sim8", action="store_true", help="enable the SIM-8 supervisor")
    ap.add_argument("--sim8-motion", action="store_true")
    ap.add_argument("--sim8-fallback", action="store_true")
    ap.add_argument("--sim8-recovery", action="store_true")
    ap.add_argument("--sim8-sigma-floor", type=float, default=0.0)
    ap.add_argument("--domain", type=int, default=192)
    ap.add_argument("--init-pose-topic", default=None,
                    help="initialize from the first recorded pose of this topic (no GT)")
    a = ap.parse_args()
    if a.sim8 and a.quality_reject:
        raise ValueError("SIM-8 supervisor and SIM-7 quality rejection are mutually exclusive")
    if (a.sim8_motion or a.sim8_fallback or a.sim8_recovery) and not a.sim8:
        raise ValueError("SIM-8 sub-switches require --sim8")
    bag = a.bag.resolve()
    run = OUT / a.tag
    if run.exists():
        raise RuntimeError(f"refuse overwrite {run}")
    for d in ("ndt_profile", "ros_home", "ros_log"):
        (run / d).mkdir(parents=True, exist_ok=True)
    ndt = yaml.safe_load((ROOT / "ndt_sim.yaml").read_text())
    assert ndt["registration_backend"] == "ndt_omp" and not ndt["use_gpu_ndt"]
    ndt["ekf_topic_name"] = "/localization/eskf/seed_odom"
    (run / "ndt.yaml").write_text(yaml.safe_dump(ndt, sort_keys=False))
    eskf = yaml.safe_load((ROOT / "eskf_sim.yaml").read_text())
    params = eskf["/**"]["ros__parameters"]
    params["research.export_lidar_matrices"] = True
    params["research.event_trace_path"] = str(run / "events.csv")
    params["research.state_trace_path"] = str(run / "states.csv")
    params["research.kistler_gain_path"] = str(run / "kistler_gain.csv")
    params["research.lidar_header_yaw_path"] = str(run / "lidar_header_yaw.csv")
    params["research.sim7_quality_reject.enabled"] = bool(a.quality_reject)
    params["research.sim7_quality_reject.start_s"] = a.quality_reject[0] if a.quality_reject else 0.
    params["research.sim7_quality_reject.end_s"] = a.quality_reject[1] if a.quality_reject else 0.
    params["sim8.enable"] = bool(a.sim8)
    params["sim8.motion.enable"] = bool(a.sim8_motion)
    params["sim8.velocity.fallback"] = bool(a.sim8_fallback)
    params["sim8.recovery.enable"] = bool(a.sim8_recovery)
    params["sim8.motion.sigma_floor_m"] = a.sim8_sigma_floor
    if a.fitness_backend is not None:
        params["lidar.fitness_backend"] = a.fitness_backend
    if a.recovery_confirmations is not None:
        if a.recovery_confirmations < 0:
            raise ValueError("recovery confirmations must be nonnegative")
        params["lidar.recovery_confirmations"] = a.recovery_confirmations
    (run / "eskf.yaml").write_text(yaml.safe_dump(eskf, sort_keys=False))
    if a.init_pose_topic:
        gt_t, init_p, init_q = bag_start_pose(bag, a.init_pose_topic)
        init_source = a.init_pose_topic
    else:
        gt_t, init_p, init_q = gt_start_pose()
        init_source = "SIM-0 ground truth offline"
    init = dict(position=[float(x) for x in init_p],
                quaternion=[float(x) for x in init_q],
                gt_header=gt_t, init_source=init_source)
    (run / "initial_pose.json").write_text(json.dumps(init, indent=2))
    hashes = {}
    for fp in (ROOT / "ndt_sim.yaml", ROOT / "lidar_fusion_sim.yaml", MAP):
        h = hashlib.sha256()
        with fp.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1 << 20), b""):
                h.update(chunk)
        hashes[str(fp)] = h.hexdigest()
    manifest = dict(matcher="ndt_omp", bag=str(bag), map=str(MAP), hashes=hashes,
                    init=init, raw_topics=RAW, record_topics=RECORD, duration=a.duration,
                    gt_online=False, quality_reject_window=a.quality_reject,
                    fitness_backend_override=a.fitness_backend,
                    recovery_confirmations=a.recovery_confirmations,
                    sim8=dict(enable=a.sim8, motion=a.sim8_motion,
                              fallback=a.sim8_fallback, recovery=a.sim8_recovery,
                              sigma_floor_m=a.sim8_sigma_floor),
                    domain=a.domain,
                    scan_inputs_recorded=True, roi_topic="not exposed by current frontend")
    input_manifest = bag / "sim7_closed_loop_input.json"
    if input_manifest.is_file():
        manifest["input_fault_manifest"] = json.loads(input_manifest.read_text())
    (run / "manifest.json").write_text(json.dumps(manifest, indent=2))
    env = os.environ.copy()
    ndt_prefix = "/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p5_high_speed_recovery_2026-12-06/install/frontend_gicp"
    helper_prefix = "/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p1_gicp_residual_2026-12-05/install"
    sim8_eskf_lib = str(SIM8_INSTALL / "eskf_localizer/lib")
    extra_libs = [sim8_eskf_lib, ndt_prefix + "/lib", helper_prefix + "/lidar/lib",
                  helper_prefix + "/param_management_cpp/lib",
                  "/home/ltc/flyagle/auto-eagle/install/ndt_omp/lib",
                  "/home/ltc/flyagle/auto-eagle/install/ndt_gpu_matcher/lib",
                  "/home/ltc/flyagle/auto-eagle/install/vectornav_msgs/lib",
                  "/home/ltc/flyagle/auto-eagle/install/eskf_localizer/lib"]
    env["AMENT_PREFIX_PATH"] = str(SIM8_INSTALL / "eskf_localizer") + ":" + \
        ndt_prefix + ":" + env.get("AMENT_PREFIX_PATH", "")
    env["LD_LIBRARY_PATH"] = ":".join(extra_libs + [env.get("LD_LIBRARY_PATH", "")])
    env.update(ROS_DOMAIN_ID=str(a.domain), ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST",
               RMW_IMPLEMENTATION="rmw_cyclonedds_cpp", ROS_HOME=str(run / "ros_home"),
               ROS_LOG_DIR=str(run / "ros_log"), GOMP_SPINCOUNT="100", OMP_NUM_THREADS="4")
    prefixes = {}
    for package in ("lidar_fusion_undistorition", "eskf_localizer", "lidar_ndt"):
        prefixes[package] = subprocess.run(["ros2", "pkg", "prefix", package], env=env,
                                           text=True, capture_output=True, check=True,
                                           timeout=10).stdout.strip()
    if not prefixes["lidar_fusion_undistorition"].startswith(
            "/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-1/install_fusion/"):
        raise RuntimeError(f"wrong fusion frontend overlay: {prefixes['lidar_fusion_undistorition']}")
    if not prefixes["eskf_localizer"].startswith(str(SIM8_INSTALL) + "/"):
        raise RuntimeError(f"wrong ESKF overlay: {prefixes['eskf_localizer']}")
    executable = str(Path(prefixes["eskf_localizer"]) / "lib/eskf_localizer/eskf_node")
    dependencies = subprocess.run(["ldd", executable], env=env, text=True,
                                  capture_output=True, check=True, timeout=10).stdout
    core_line = next((line.strip() for line in dependencies.splitlines()
                      if "libeskf_core.so =>" in line), "")
    if not core_line or not core_line.split("=>", 1)[1].strip().startswith(sim8_eskf_lib):
        raise RuntimeError(f"ESKF runtime core library is not from SIM-8: {core_line}")
    manifest["resolved_eskf_core_library"] = core_line
    (run / "manifest.json").write_text(json.dumps(manifest, indent=2))
    if prefixes["lidar_ndt"] != (
            "/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p5_high_speed_recovery_2026-12-06/"
            "install/frontend_gicp"):
        raise RuntimeError(f"wrong NDT frontend overlay: {prefixes['lidar_ndt']}")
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
        stack = start("stack", ["ros2", "launch", str(ROOT / "sim1_compare.launch.py"),
                                 "backend:=eskf", f"run_dir:={run}"])
        time.sleep(25)
        if stack.poll() is not None:
            raise RuntimeError("stack exited before playback")
        recorder = start("record", ["ros2", "bag", "record", "-s", "mcap", "-o", str(run / "output"),
                                     "--topics", *RECORD])
        time.sleep(3)
        player = start("player", ["ros2", "bag", "play", str(bag), "--rate", "1",
                                   "--disable-keyboard-controls", "--playback-duration", str(a.duration),
                                   "--topics", *RAW])
        deadline = time.time() + 60
        while time.time() < deadline:
            clock = subprocess.run(["ros2", "topic", "echo", "/clock", "rosgraph_msgs/msg/Clock",
                                    "--once", "--field", "clock"], env=env,
                                   text=True, capture_output=True, timeout=5)
            if clock.returncode == 0:
                import re
                sec = re.search(r"sec:\s*(\d+)", clock.stdout)
                if sec and int(sec.group(1)) >= int(gt_t):
                    break
            if player.poll() is not None:
                raise RuntimeError("player ended before initialization")
            time.sleep(.2)
        else:
            raise RuntimeError("clock did not reach initialization time")
        stamp = {"sec": int(gt_t), "nanosec": int((gt_t % 1) * 1e9)}
        pose = {"position": dict(zip(("x", "y", "z"), init_p.tolist())),
                "orientation": dict(zip(("x", "y", "z", "w"), init_q.tolist()))}
        msg = yaml.safe_dump({"header": {"stamp": stamp, "frame_id": "map"},
                              "pose": {"pose": pose, "covariance": [0.] * 36}},
                             default_flow_style=True)
        pub = subprocess.run(["ros2", "topic", "pub", "--once", "--qos-durability",
                              "transient_local", "--max-wait-time-secs", "5", "--keep-alive", "1",
                              "/initialpose3d", "geometry_msgs/msg/PoseWithCovarianceStamped", msg],
                             env=env, text=True, capture_output=True, timeout=20)
        (run / "init_pub.log").write_text(pub.stdout + pub.stderr)
        if pub.returncode:
            raise RuntimeError("initial pose publication failed")
        activation = subprocess.run(["ros2", "service", "call", "/trigger_node",
                                     "std_srvs/srv/SetBool", "{data: true}"], env=env,
                                    text=True, capture_output=True, timeout=20)
        (run / "activation.log").write_text(activation.stdout + activation.stderr)
        if activation.returncode:
            raise RuntimeError("ESKF activation failed")
        while player.poll() is None:
            if stack.poll() is not None:
                raise RuntimeError("stack exited during playback")
            time.sleep(2)
        if player.returncode:
            raise RuntimeError(f"player exited {player.returncode}")
        time.sleep(15)
        os.killpg(recorder.pid, signal.SIGINT)
        recorder.wait(timeout=15)
        with (run / "events.csv").open() as stream:
            import csv
            lidar_events = sum(row["source"] == "LIDAR" for row in csv.DictReader(stream))
        if lidar_events == 0:
            raise RuntimeError("invalid closed loop: no LiDAR Match events reached ESKF")
        (run / "lidar_event_count.txt").write_text(f"{lidar_events}\n")
        reader = rosbag2_py.SequentialReader()
        output = run / "output"
        reader.open(rosbag2_py.StorageOptions(uri=str(output), storage_id="mcap"),
                    rosbag2_py.ConverterOptions("", ""))
        topic_types = {t.name: t.type for t in reader.get_all_topics_and_types()}
        if "/localization/lidar_match" not in topic_types:
            raise RuntimeError("invalid closed loop: no atomic LiDAR Match topic")
        reader.set_filter(rosbag2_py.StorageFilter(topics=["/localization/lidar_match"]))
        match_types, match_valid, first_match_header_ns = {}, 0, None
        while reader.has_next():
            _, raw, _ = reader.read_next()
            msg = deserialize_message(raw, get_message(topic_types["/localization/lidar_match"]))
            match_types[msg.backend] = match_types.get(msg.backend, 0) + 1
            match_valid += bool(msg.matcher_valid and msg.converged)
            if first_match_header_ns is None:
                h = msg.pose.header.stamp
                first_match_header_ns = h.sec * 1_000_000_000 + h.nanosec
        if not match_types or set(match_types) != {"ndt_omp"} or match_valid == 0:
            raise RuntimeError(f"invalid NDT-OMP closure: backends={match_types}, "
                               f"matcher_valid_and_converged={match_valid}")
        (run / "match_backend_counts.json").write_text(json.dumps(
            {"backend_counts": match_types, "matcher_valid_and_converged": match_valid,
             "first_match_header_ns": first_match_header_ns}, indent=2))
        (run / "COMPLETE").write_text("one player EOF; one initialization; NDT-OMP seed feedback\n")
    except Exception as exc:
        (run / "FAILED").write_text(f"{type(exc).__name__}: {exc}\n")
        raise
    finally:
        for proc, log in reversed(procs):
            if proc.poll() is None:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
            log.close()


if __name__ == "__main__":
    main()
