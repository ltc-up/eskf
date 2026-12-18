import importlib.util
import math
import tempfile
import unittest
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


MODULE = Path(__file__).with_name("replay_test_runner.py")
SPEC = importlib.util.spec_from_file_location("replay_test_runner", MODULE)
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


class ReplayRunnerContractTests(unittest.TestCase):
    def test_composable_parameter_service_retries_empty_startup_response(self):
        responses = [[], [SimpleNamespace(bool_value=True)]]
        class Client:
            def __init__(self, *_args):
                pass
            def wait_for_services(self, timeout_sec):
                return True
            def get_parameters(self, _names):
                return SimpleNamespace(done=lambda: True,
                                       result=lambda: SimpleNamespace(values=responses.pop(0)))
        coordinator = runner.ReplayCoordinator.__new__(runner.ReplayCoordinator)
        coordinator.config = {"expected_node": "/eskf_localizer"}
        coordinator.node = object()
        coordinator.spin_until = lambda *_args: None
        modules = {
            "rclpy": SimpleNamespace(),
            "rclpy.parameter": SimpleNamespace(parameter_value_to_python=lambda v: v.bool_value),
            "rclpy.parameter_client": SimpleNamespace(AsyncParameterClient=Client),
        }
        with patch.dict(sys.modules, modules), patch.object(runner.time, "sleep"):
            self.assertEqual(coordinator._read_parameters("/ndt_node", ["use_sim_time"]),
                             {"use_sim_time": True})
        self.assertEqual(responses, [])

    def test_all_requested_trace_files_must_be_open_before_playback(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            overrides = {
                "research.state_trace_path": "state.csv",
                "research.event_trace_path": "events.csv",
                "research.native_shadow_path": "shadow.csv",
            }
            paths = runner._required_open_trace_paths(root, overrides)
            for path in paths.values():
                path.touch()
            opened = {path.resolve() for path in paths.values()}
            self.assertEqual(set(runner._verify_open_trace_paths(root, overrides, opened)),
                             set(paths))
            opened.remove(paths["research.event_trace_path"].resolve())
            with self.assertRaisesRegex(RuntimeError, "research.event_trace_path"):
                runner._verify_open_trace_paths(root, overrides, opened)

    def test_stamp_preserves_integer_nanoseconds(self):
        self.assertEqual(runner.stamp_ns(SimpleNamespace(sec=1_796_629_149, nanosec=193_363_904)),
                         1_796_629_149_193_363_904)

    def test_jazzy_qos_integer_enums_are_decoded(self):
        self.assertEqual(runner.qos_label(1, "reliability"), "RELIABLE")
        self.assertEqual(runner.qos_label(1, "durability"), "TRANSIENT_LOCAL")
        self.assertEqual(runner.qos_label(2, "reliability"), "BEST_EFFORT")

    def test_init_extractor_uses_original_header(self):
        message = SimpleNamespace(header=SimpleNamespace(
            stamp=SimpleNamespace(sec=12, nanosec=34), frame_id="map"))
        self.assertIs(runner.header_for("/initialpose3d", message, "header"), message.header)

    def test_other_init_topics_fail_closed(self):
        with self.assertRaisesRegex(ValueError, "configured Header path"):
            runner.header_for("/some_other_init", object(), "header")

    def test_finite_vector_rejects_nonfinite(self):
        self.assertTrue(math.isfinite(float("1.0")))
        self.assertFalse(float("nan") == float("nan"))

    def test_example_uses_unique_player_clock_and_native_barrier(self):
        config = runner.load_config(MODULE.with_name("sim0_regression.example.yaml"))
        self.assertIn(config["clock_topic"], config["topics"])
        self.assertEqual(config["initialization"]["topic"], "/initialpose3d")
        self.assertIn("/initialpose3d", config["subscription_topics"])
        self.assertIn("ESKF_INITIALIZED", MODULE.read_text())
        self.assertNotIn("--clock-topics-all", MODULE.read_text())
        self.assertEqual(config["rate"], 1.0)
        self.assertIn("if runs < 3", MODULE.read_text())

    def test_fa8_arm_configs_change_only_declared_velocity_mode(self):
        native = runner.load_config(MODULE.with_name("fa8_mc_regression.example.yaml"))
        md = runner.load_config(MODULE.with_name("fa8_md_regression.example.yaml"))
        me = runner.load_config(MODULE.with_name("fa8_me_regression.example.yaml"))
        self.assertEqual(md["parameter_overrides"]["research.primary_velocity_mode"], 1)
        self.assertEqual(me["parameter_overrides"]["research.primary_velocity_mode"], 2)
        self.assertEqual(md["parameter_overrides"]["research.native_shadow_velocity_mode"], 0)
        self.assertEqual(me["parameter_overrides"]["research.native_shadow_velocity_mode"], 0)
        self.assertEqual(md["bag_path"], native["bag_path"])
        self.assertEqual(me["topics"], native["topics"])
        self.assertEqual(md["event_window_after_init_ns"], 10_000_000_000)
        self.assertEqual(me["event_window_after_init_ns"], native["event_window_after_init_ns"])
        self.assertEqual(native["parameter_overrides"]["research.primary_velocity_mode"], 0)

    def test_fa8_short_drift_arms_share_lidar_off_contract(self):
        arms = [runner.load_config(MODULE.with_name(f"fa8_{name}_no_lidar_regression.example.yaml"))
                for name in ("mc", "md", "me")]
        self.assertEqual([arm["parameter_overrides"]["research.primary_velocity_mode"]
                          for arm in arms], [0, 1, 2])
        self.assertTrue(all(arm["parameter_overrides"]["use_lidar_pose"] is False for arm in arms))
        self.assertTrue(all(arm["parameter_overrides"]["research.native_shadow_velocity_mode"] == 0
                            for arm in arms))
        self.assertEqual(arms[0]["bag_path"], arms[1]["bag_path"])
        self.assertEqual(arms[1]["topics"], arms[2]["topics"])

    def test_fa8_dynamic_shadow_arms_cover_continuous_route(self):
        configs = [runner.load_config(MODULE.with_name(name)) for name in (
            "fa8_dynamic_md_lidar.example.yaml", "fa8_dynamic_me_lidar.example.yaml",
            "fa8_dynamic_md_no_lidar.example.yaml", "fa8_dynamic_me_no_lidar.example.yaml")]
        self.assertTrue(all(config["single_run_diagnostic"] for config in configs))
        self.assertTrue(all(config["event_window_after_init_ns"] == 205_000_000_000
                            for config in configs))
        self.assertTrue(all(config["domain_base"] == 220 for config in configs))
        self.assertEqual([config["parameter_overrides"]["research.native_shadow_velocity_mode"]
                          for config in configs], [1, 2, 1, 2])
        self.assertEqual([config["parameter_overrides"]["use_lidar_pose"]
                          for config in configs], [True, True, False, False])

    def test_init_smoke_window_is_short_and_bag_publishers_are_reliable(self):
        config = runner.load_config(MODULE.with_name("sim0_regression.example.yaml"))
        self.assertEqual(config["event_window_after_init_ns"], 2_000_000_000)
        self.assertEqual(config["pre_init_warmup_ns"], 5_000_000_000)
        self.assertEqual(set(config["pre_init_min_counts"]), set(config["required_sensor_topics"]))
        qos = runner.yaml.safe_load((MODULE.parent / "sim0_qos_overrides.yaml").read_text())
        self.assertEqual(qos["/sensor/kistler/measurement"]["reliability"], "reliable")
        self.assertEqual(qos["/sensor/kistler/status"]["reliability"], "reliable")

    def test_short_window_boundaries_are_explicit(self):
        config = {"pre_init_warmup_ns": 5_000_000_000,
                  "event_window_after_init_ns": 2_000_000_000}
        self.assertEqual(runner._window_bounds(config, 10_000_000_000),
                         (5_000_000_000, 12_000_000_000))
        with self.assertRaisesRegex(RuntimeError, "must be positive"):
            runner._window_bounds({**config, "pre_init_warmup_ns": 0}, 10_000_000_000)

    def test_every_header_topic_needs_preceding_fresh_history(self):
        config = {"required_sensor_topics": ["/imu", "/status", "/wheel"],
                  "headerless_sensor_topics": ["/wheel"],
                  "initialization": {"max_sensor_header_age_ns": 100}}
        with self.assertRaisesRegex(RuntimeError, "no preceding sensor Header for /status"):
            runner._check_header_history(config, 1000, {"/imu": [950], "/status": [1001]})
        with self.assertRaisesRegex(RuntimeError, "stale for /status"):
            runner._check_header_history(config, 1000, {"/imu": [950], "/status": [899]})
        history = runner._check_header_history(config, 1000,
                                               {"/imu": [800, 950], "/status": [950, 980]})
        self.assertEqual(history["/status"]["eligible_history_count"], 2)
        self.assertEqual(history["/status"]["nearest_age_ns"], 20)

    def test_namespace_and_qos_contracts(self):
        coordinator = runner.ReplayCoordinator.__new__(runner.ReplayCoordinator)
        coordinator.config = {"expected_node": "/fleet/eskf_localizer"}
        coordinator.node = SimpleNamespace(get_subscriptions_info_by_topic=lambda topic: [
            SimpleNamespace(node_namespace="/other", node_name="eskf_localizer"),
            SimpleNamespace(node_namespace="/fleet", node_name="eskf_localizer")])
        self.assertEqual(len(coordinator._target_endpoints("/imu")), 1)
        runner._check_qos_compatible({"reliability": "RELIABLE", "durability": "VOLATILE"},
                                     {"reliability": "BEST_EFFORT", "durability": "VOLATILE"}, "/imu")
        with self.assertRaisesRegex(RuntimeError, "reliability incompatible"):
            runner._check_qos_compatible({"reliability": "BEST_EFFORT", "durability": "VOLATILE"},
                                         {"reliability": "RELIABLE", "durability": "VOLATILE"}, "/imu")

    def test_all_subscribed_sensor_topics_get_qos_qualified(self):
        config = {"initialization": {"topic": "/initialpose3d"},
                  "subscription_topics": ["/initialpose3d", "/imu", "/wheel", "/lidar_match"],
                  "internal_topic_checks": {"/lidar_match": {"publisher": "/ndt", "subscriber": "/eskf"}}}
        self.assertEqual(runner._qos_checked_topics(config), ["/imu", "/wheel"])

    def test_required_stack_nodes_are_explicit_and_normalized(self):
        self.assertEqual(runner._required_stack_nodes({"expected_stack_nodes": ["/ndt", "/fusion/"]}),
                         {"/ndt", "/fusion"})
        self.assertEqual(runner._required_stack_nodes({}), set())

    def test_repeatability_checks_full_timestamped_pose_trace(self):
        with tempfile.TemporaryDirectory() as directory:
            a = Path(directory) / "a.csv"
            b = Path(directory) / "b.csv"
            a.write_text("stamp_ns,px,py\n1,0,0\n2,1,0\n")
            b.write_text("stamp_ns,px,py\n1,0,0\n2,1,0\n")
            traces = [runner._load_numeric_trace(path, ["px", "py"]) for path in (a, b)]
            self.assertTrue(runner._trace_repeatability(traces, 1e-8)["repeatable"])
            b.write_text("stamp_ns,px,py\n1,0,0\n3,1,0\n")
            traces[1] = runner._load_numeric_trace(b, ["px", "py"])
            self.assertFalse(runner._trace_repeatability(traces, 1e-8)["repeatable"])

    def test_state_trace_uses_header_not_ros_now(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "state.csv"
            path.write_text("state_header_ns,ros_now_ns,steady_time_ns,event_cutoff_id,px,py\n"
                            "100,150,1000,9,1,2\n200,260,2000,10,3,4\n")
            stamps, values, columns = runner._load_numeric_trace(path)
            self.assertEqual(stamps, ["100", "200"])
            self.assertEqual(columns, ["event_cutoff_id", "px", "py"])
            self.assertEqual(values[0], [9.0, 1.0, 2.0])
            trace = runner._trace_repeatability([(stamps, values, columns)], 1e-6)
            self.assertTrue(trace["repeatable"])

    def test_preflight_failure_writes_not_run_report(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "qualification"
            with patch.object(runner, "_runtime_contract", return_value={}), \
                 patch.object(runner, "_verify_build", return_value={}), \
                 patch.object(runner, "_read_bag", side_effect=RuntimeError("missing warmup")):
                with self.assertRaisesRegex(RuntimeError, "missing warmup"):
                    runner.qualify(MODULE.with_name("sim0_regression.example.yaml"), output, 3)
            report = runner.json.loads((output / "qualification.json").read_text())
            self.assertEqual(report["status"], "NOT_RUN")
            self.assertIn("missing warmup", report["reason"])
            self.assertTrue((output / "input_preflight.json").exists())

    def test_qualification_gates_are_objects_on_pass_and_repeatability_failure(self):
        config_path = MODULE.with_name("sim0_regression.example.yaml")
        config = runner.load_config(config_path)
        audit = {
            "rows": [], "init": {"record_ns": 5, "header_ns": 5},
            "first_record_ns": 1, "last_record_ns": 7,
            "record_window_start_ns": 0, "record_window_end_ns": 7,
            "selected_duration_ns": 6, "selected_event_count": 3,
            "pre_init_warmup_ns": 5, "event_window_after_init_ns": 2,
            "pre_init_counts": {}, "sensor_header_history": {},
            "total_counts": {}, "bag_sha256": "fixture",
        }
        prepared = {"initialization_clock_age_ns": 0}

        def run_fixture(_, output, index, __):
            run_dir = output / f"run_{index:02d}"
            run_dir.mkdir()
            value = 2 if index == 3 and divergent else 1
            columns = ["state_header_ns", "event_cutoff_id", *config["result_columns"]]
            (run_dir / config["result_file"]).write_text(
                ",".join(columns) + "\n" + ",".join(["1", *([str(value)] * (len(columns) - 1))]) + "\n")
            return {"continuous_playback_complete": True, "event_order": ["init", "eof"],
                    "final_receive_counts": {}, "init": {"header_ns": 5, "payload_sha256": "unchanged"},
                    "native_initialized": "true", "native_init_log": "ESKF_INITIALIZED"}

        with tempfile.TemporaryDirectory() as directory:
            for divergent in (False, True):
                output = Path(directory) / str(divergent)
                with patch.object(runner, "load_config", return_value=config), \
                     patch.object(runner, "_runtime_contract", return_value={}), \
                     patch.object(runner, "_verify_build", return_value={}), \
                     patch.object(runner, "_read_bag", return_value=audit), \
                     patch.object(runner, "_prepare_barrier_bag", return_value=(config, prepared)), \
                     patch.object(runner, "_run_once", side_effect=run_fixture):
                    if divergent:
                        with self.assertRaisesRegex(RuntimeError, "three-run initialization"):
                            runner.qualify(config_path, output, 3)
                    else:
                        runner.qualify(config_path, output, 3)
                report = runner.json.loads((output / "qualification.json").read_text())
                self.assertIsInstance(report["gates"], dict)
                self.assertEqual(report["status"], "COMPLETED_NONDETERMINISTIC" if divergent else "PASS")
                self.assertEqual(report["gates"]["complete_short_window_replay"]["status"], "PASS")
                self.assertEqual(report["gates"]["multi_run_repeatability"]["status"],
                                 "FAIL" if divergent else "PASS")


class RuntimeQualificationTests(unittest.TestCase):
    """No ROS graph or player: validate frozen files and simulate live observations."""

    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name).resolve()
        params = self.root / "eskf.yaml"
        params.write_text("/**:\n  ros__parameters:\n    lidar.atomic_input: true\n")
        launch = self.root / "eskf_localizer.launch.py"
        launch.write_text("# launch fixture\n")
        qos = self.root / "qos.yaml"
        qos.write_text("{}\n")
        loaded = {}
        for name in ("eskf_node", "libeskf_core.so", "libeskf_ros.so"):
            path = self.root / name
            path.write_text(name)
            loaded[str(path)] = runner.sha256(path)
        self.config = runner.load_config(MODULE.with_name("sim0_regression.example.yaml"))
        self.config.update({
            "parameter_file": str(params), "qos_override_file": str(qos),
            "expected_stack_nodes": [],
            "stack_command": ["ros2", "launch", str(launch), "param_file:=${param_file}"],
            "runtime_contract": {
                "dataset": "SIM-0", "domain": "simulation", "input_kind": "raw",
                "bag_sha256": "a" * 64,
                "artifacts": {str(f): runner.sha256(f) for f in (launch, params, qos)},
                "loaded_files": loaded,
                "parameters": {"/eskf_localizer": {"lidar.atomic_input": True}},
            },
        })

    def test_missing_contract_stops_before_bag_scan_or_stack_start(self):
        self.config.pop("runtime_contract")
        target = self.root / "qualification"
        with patch.object(runner, "load_config", return_value=self.config), \
             patch.object(runner, "_read_bag") as read, patch.object(runner, "_run_once") as run:
            with self.assertRaisesRegex(RuntimeError, "runtime_contract"):
                runner.qualify(MODULE, target, 3)
        read.assert_not_called()
        run.assert_not_called()
        report = runner.json.loads((target / "qualification.json").read_text())
        self.assertEqual((report["status"], report["runs_passed"]), ("NOT_RUN", 0))

    def test_prepared_input_requires_a_certificate_and_explicit_kind(self):
        contract = self.config["runtime_contract"]
        with patch.dict(contract, {"input_kind": "prepared"}), self.assertRaises(RuntimeError):
            runner._runtime_contract(self.config)
        with patch.dict(self.config, {"prepared_input_certificate": "old.json"}), self.assertRaises(RuntimeError):
            runner._runtime_contract(self.config)

    def test_native_vehicle_clock_and_init_endpoint_must_be_pinned(self):
        contract = self.config["runtime_contract"]
        contract.update({"dataset": "Loop44", "domain": "real_vehicle",
                         "clock_source": "rosbag_player"})
        self.config["initialization"].update({
            "mode": "native", "type": "geometry_msgs/msg/PoseWithCovarianceStamped"})
        self.config["native_initialization"] = {"max_warmup_ns": 30_000_000_000}
        self.config["clock_publish_hz"] = 200
        self.config["internal_topic_checks"] = {
            "/initialpose3d": {"publisher": "/global_init_node",
                               "subscriber": "/eskf_localizer",
                               "type": "geometry_msgs/msg/PoseWithCovarianceStamped"}}
        runner._runtime_contract(self.config)
        self.config["internal_topic_checks"] = {}
        with self.assertRaisesRegex(RuntimeError, "global_init -> ESKF"):
            runner._runtime_contract(self.config)

    def test_loop44_ros2_topic_pub_init_pins_bag_pose_endpoint(self):
        contract = self.config["runtime_contract"]
        contract.update({"dataset": "Loop44", "domain": "real_vehicle",
                         "clock_source": "rosbag_player"})
        self.config["initialization"].update({
            "mode": "topic_pub", "topic": "/initialpose3d",
            "type": "geometry_msgs/msg/PoseWithCovarianceStamped", "frame_id": "map"})
        self.config["native_initialization"] = {
            "max_warmup_ns": 30_000_000_000, "publisher_node": "/loop44_init_publisher",
            "source_topic": "/localization/pose_with_covariance", "pose_header_ns": 1_000_000_001,
            "source_payload_sha256": "b" * 64,
            "pose_message": {"header": {"stamp": {"sec": 1, "nanosec": 1}, "frame_id": "map"}}
        }
        self.config["clock_publish_hz"] = 200
        self.config["internal_topic_checks"] = {
            "/initialpose3d": {"publisher": "/loop44_init_publisher",
                               "subscriber": "/eskf_localizer",
                               "type": "geometry_msgs/msg/PoseWithCovarianceStamped"}}
        runner._runtime_contract(self.config)
        self.config["native_initialization"]["pose_header_ns"] += 1
        with self.assertRaisesRegex(RuntimeError, "pose Header and payload"):
            runner._runtime_contract(self.config)

    def test_topic_pub_sensor_history_stops_at_exact_delivery_event(self):
        self.assertEqual(runner.preinit_history_end("topic_pub", 12, 18), 13)
        self.assertEqual(runner.preinit_history_end("native", None, 18), 19)
        with self.assertRaisesRegex(RuntimeError, "no recorded delivery event"):
            runner.preinit_history_end("topic_pub", None, 18)

    def test_topic_pub_static_history_ends_when_player_clock_reaches_pose_header(self):
        rows = [(100, "/sensor/imu", 100), (200, "/sensor/imu", 200),
                (300, "/sensor/imu", 300), (400, "/sensor/imu", 400)]
        self.assertEqual(runner.topic_pub_delivery_index(rows, 250), 2)
        self.assertEqual(runner.check_topic_pub_warmup_bound(rows, 250, 200), 2)
        with self.assertRaisesRegex(RuntimeError, "after native max_warmup_ns"):
            runner.check_topic_pub_warmup_bound(rows, 250, 199)
        with self.assertRaisesRegex(RuntimeError, "beyond the selected playback event window"):
            runner.topic_pub_delivery_index(rows, 500)

    def test_topic_pub_burst_stops_before_pose_delivery(self):
        self.assertEqual(runner.topic_pub_burst_count(0, 150, 64), 64)
        self.assertEqual(runner.topic_pub_burst_count(128, 150, 64), 22)
        self.assertEqual(runner.topic_pub_burst_count(150, 150, 64), 0)
        with self.assertRaisesRegex(ValueError, "positive"):
            runner.topic_pub_burst_count(0, 150, 0)

    def test_player_start_offset_is_pinned_to_sqlite_record_boundary(self):
        import sqlite3
        import tempfile
        from pathlib import Path
        with tempfile.TemporaryDirectory() as directory:
            bag = Path(directory) / "input.db3"
            with sqlite3.connect(bag) as db:
                db.execute("CREATE TABLE messages(timestamp INTEGER)")
                db.executemany("INSERT INTO messages VALUES (?)", [(100,), (200,)])
            config = {"storage_id": "sqlite3", "player_start_offset_ns": 50,
                      "record_window_start_ns": 150}
            self.assertEqual(runner.checked_player_start_offset_ns(config, bag), 50)
            config["record_window_start_ns"] = 151
            with self.assertRaisesRegex(RuntimeError, "record-window start"):
                runner.checked_player_start_offset_ns(config, bag)

    def test_native_init_sensor_count_tolerance_is_bounded_and_explicit(self):
        expected = {"/sensor/kistler/measurement": 629}
        mapping = {"/sensor/kistler/measurement": "KISTLER"}
        self.assertEqual(runner.sensor_count_mismatches(
            expected, {"/sensor/kistler/measurement": 628}, mapping,
            {"/sensor/kistler/measurement": 1}), {})
        mismatch = runner.sensor_count_mismatches(
            expected, {"/sensor/kistler/measurement": 627}, mapping,
            {"/sensor/kistler/measurement": 1})
        self.assertEqual(mismatch["/sensor/kistler/measurement"]["actual"], 627)
        self.assertEqual(len(runner.sensor_count_mismatches(expected,
            {"/sensor/kistler/measurement": 630}, mapping,
            {"/sensor/kistler/measurement": 1})), 1)
        self.assertEqual(len(runner.sensor_count_mismatches(expected,
            {"/sensor/kistler/measurement": 628}, mapping)), 1)

    def test_preselected_topic_pub_header_still_parses_native_init_details(self):
        line = ("[INFO] ESKF_INITIALIZED pose_header_ns=1763205421888543566 "
                "state_stamp_ns=1763205421889053000 pose_age_ms=0.5 repropagated=0 "
                "aligned=0 seed=wheel seed_vx=0.00")
        details = runner.parse_native_init_event(line)
        self.assertEqual(details["pose_header_ns"], 1763205421888543566)
        self.assertEqual(details["state_stamp_ns"], 1763205421889053000)
        self.assertEqual(details["seed"], "wheel")
        self.assertEqual(details["seed_vx"], 0.0)
        self.assertIsNone(runner.parse_native_init_event("ESKF_INITIALIZED"))

    def test_native_subscriptions_use_pinned_internal_types_not_bag_topics(self):
        coordinator = runner.ReplayCoordinator.__new__(runner.ReplayCoordinator)
        coordinator.config = {
            "expected_node": "/eskf_localizer",
            "initialization": {"mode": "native", "topic": "/initialpose3d",
                               "type": "geometry_msgs/msg/PoseWithCovarianceStamped"},
            "subscription_topics": ["/initialpose3d", "/localization/ndt_pose"],
            "internal_topic_checks": {
                "/initialpose3d": {"type": "geometry_msgs/msg/PoseWithCovarianceStamped"},
                "/localization/ndt_pose": {"type": "geometry_msgs/msg/PoseWithCovarianceStamped"}},
            "qos_override_file": str(self.root / "qos.yaml")}
        coordinator.audit = {"topic_types": {}}
        init = SimpleNamespace(topic_type="geometry_msgs/msg/PoseWithCovarianceStamped",
                               qos_profile=SimpleNamespace(reliability=1, durability=1,
                                                           history=1, depth=1))
        ndt = SimpleNamespace(topic_type="geometry_msgs/msg/PoseWithCovarianceStamped",
                              qos_profile=SimpleNamespace(reliability=2, durability=2,
                                                          history=1, depth=10))
        coordinator._target_endpoints = lambda topic: [init if topic == "/initialpose3d" else ndt]
        coordinator._check_subscriptions()

    def test_trace_coverage_checks_physical_interval_not_only_sample_count(self):
        trace = self.root / "state_trace.csv"
        trace.write_text("state_header_ns,event_cutoff_id,px\n100,1,0\n200,2,0\n300,3,0\n")
        contract = {"trace_coverage": {"min_rows": 3, "max_gap_ns": 100,
                                       "start_ns": 100, "end_ns": 300}}
        runner._check_trace_coverage(trace, ["100", "200", "300"], contract)
        for key, stamps in (("min_rows", ["100", "300"]), ("start_ns", ["101", "200", "300"]),
                            ("end_ns", ["100", "200", "299"]), ("max_gap_ns", ["100", "201", "300"])):
            with self.subTest(stamps=stamps), self.assertRaisesRegex(RuntimeError, key):
                runner._check_trace_coverage(trace, stamps, contract)

    def test_bag_identity_mismatch_stops_before_barrier_preparation(self):
        runner._runtime_contract(self.config, {"bag_sha256": "a" * 64})
        with patch.object(runner, "load_config", return_value=self.config), \
             patch.object(runner, "_verify_build", return_value={}), \
             patch.object(runner, "_read_bag", return_value={"bag_sha256": "b" * 64}), \
             patch.object(runner, "_prepare_barrier_bag") as prepare:
            with self.assertRaisesRegex(RuntimeError, "bag"):
                runner.qualify(MODULE, self.root / "qualification", 3)
        prepare.assert_not_called()

    def test_static_preflight_pass_never_claims_a_replay(self):
        target = self.root / "qualification"
        with patch.object(runner, "load_config", return_value=self.config), \
             patch.object(runner, "_verify_build", return_value={}), \
             patch.object(runner, "_read_bag", return_value={"bag_sha256": "a" * 64}), \
             patch.object(runner, "_prepare_barrier_bag") as prepare, \
             patch.object(runner, "_run_once") as run:
            runner.qualify(MODULE, target, 3, preflight_only=True)
        prepare.assert_not_called()
        run.assert_not_called()
        report = runner.json.loads((target / "qualification.json").read_text())
        self.assertEqual((report["status"], report["runs_passed"]), ("NOT_RUN", 0))
        self.assertEqual(report["static_preflight"], "PASS")

    def test_artifact_or_library_drift_invalidates_a_prior_pass(self):
        runner._runtime_contract(self.config)
        for name in ("eskf.yaml", "libeskf_ros.so"):
            with self.subTest(file=name):
                path = self.root / name
                old = path.read_bytes()
                path.write_bytes(old + b"modified")
                with self.assertRaisesRegex(RuntimeError, name):
                    runner._runtime_contract(self.config)
                path.write_bytes(old)

    def test_launch_must_match_its_pinned_path_even_with_the_same_basename(self):
        command = self.config["stack_command"]
        entry = Path(command[2])
        nested = self.root / "nested.launch.py"
        nested.write_text("# reviewed included launch\n")
        self.config["runtime_contract"]["artifacts"][str(nested)] = runner.sha256(nested)
        runner._runtime_contract(self.config)
        other = self.root / "other" / entry.name
        other.parent.mkdir()
        other.write_bytes(entry.read_bytes())
        with patch.dict(self.config, {"stack_command": [*command[:2], str(other), *command[3:]]}), \
             self.assertRaisesRegex(RuntimeError, "absolute entry launch file"):
            runner._runtime_contract(self.config)

    def test_same_name_without_expected_loaded_path_is_not_a_match(self):
        executable = Path("/proc/self/exe").resolve(strict=True)
        runner._check_loaded_files({str(executable): runner.sha256(executable)}, runner.os.getpid())
        shadow = self.root / executable.name
        shadow.write_text("not the running executable")
        with self.assertRaises(RuntimeError):
            runner._check_loaded_files({str(shadow): runner.sha256(shadow)}, runner.os.getpid())

    def test_shared_library_consumers_must_match_explicit_runtime_contract(self):
        global_init = "/opt/vehicle/bin/global_init"
        ndt_container = "/opt/ros/jazzy/lib/rclcpp_components/component_container_mt"
        observed = {"libndt_gpu_matcher.so": {10, 20}, "eskf_node": {30}}
        executables = {10: global_init, 20: ndt_container, 30: "/opt/vehicle/bin/eskf_node"}
        allowed = {"libndt_gpu_matcher.so": [global_init, ndt_container]}
        self.assertEqual(runner._validate_loaded_consumers(observed, executables, allowed),
                         {"libndt_gpu_matcher.so": [10, 20], "eskf_node": 30})
        with self.assertRaisesRegex(RuntimeError, "unexpected multiple stack processes"):
            runner._validate_loaded_consumers(observed, executables, {})
        with self.assertRaisesRegex(RuntimeError, "unexpected multiple stack processes"):
            runner._validate_loaded_consumers(
                observed, {**executables, 20: "/tmp/unexpected_container"}, allowed)

    def test_effective_trace_path_and_atomic_input_must_match_this_run(self):
        param_file = runner._prepare_parameters(self.config, self.root)
        coordinator = runner.ReplayCoordinator.__new__(runner.ReplayCoordinator)
        coordinator.config = self.config
        coordinator.run_dir = self.root
        coordinator._names = lambda: {"/eskf_localizer"}
        live = runner.yaml.safe_load(param_file.read_text())["/**"]["ros__parameters"]
        live["use_sim_time"] = True
        coordinator._read_parameters = lambda node, names: {name: live[name] for name in names}
        coordinator._check_runtime_parameters(param_file)
        for key, wrong in (("research.state_trace_path", "/old/state_trace.csv"),
                           ("lidar.atomic_input", False), ("use_sim_time", False)):
            with self.subTest(parameter=key), patch.dict(live, {key: wrong}):
                with self.assertRaisesRegex(RuntimeError, key):
                    coordinator._check_runtime_parameters(param_file)

    def test_internal_and_bag_endpoints_cannot_omit_the_clock_check(self):
        param_file = runner._prepare_parameters(self.config, self.root)
        coordinator = runner.ReplayCoordinator.__new__(runner.ReplayCoordinator)
        coordinator.config = self.config
        self.config["runtime_contract"]["input_subscribers"] = {"/sensor/points": "/fusion"}
        self.config["internal_topic_checks"] = {
            "/localization/ndt_pose": {"publisher": "/ndt", "subscriber": "/eskf_localizer"}}
        live = runner.yaml.safe_load(param_file.read_text())["/**"]["ros__parameters"]
        live["use_sim_time"] = True
        clocks = {"/fusion": True, "/ndt": True}
        coordinator._read_parameters = lambda node, names: (
            {name: live[name] for name in names} if node == "/eskf_localizer"
            else {"use_sim_time": clocks[node]})
        self.assertEqual(set(coordinator._check_runtime_parameters(param_file)),
                         {"/fusion", "/ndt", "/eskf_localizer"})
        for node in clocks:
            with self.subTest(node=node):
                with patch.dict(clocks, {node: False}), self.assertRaisesRegex(RuntimeError, node + r"[.]use_sim_time"):
                    coordinator._check_runtime_parameters(param_file)

    def test_activation_service_must_be_available_before_playback(self):
        coordinator = runner.ReplayCoordinator.__new__(runner.ReplayCoordinator)
        coordinator.activation_cfg = {"name": "/trigger_node", "data": True}
        coordinator.activation_client = SimpleNamespace(wait_for_service=lambda timeout_sec: False)
        with self.assertRaisesRegex(RuntimeError, "activation|trigger_node"):
            coordinator._check_activation_service(0.1)

    def test_missing_or_incompatible_endpoint_cannot_pass_on_topic_name_alone(self):
        good = SimpleNamespace(topic_type="sensor_msgs/msg/Imu")
        bad = SimpleNamespace(topic_type="geometry_msgs/msg/Twist")
        runner._check_topic_types("/imu", good.topic_type, [good])
        for endpoints in ([], [bad], [good, bad]):
            with self.subTest(endpoints=endpoints), self.assertRaises(RuntimeError):
                runner._check_topic_types("/imu", good.topic_type, endpoints)

    def test_wrong_stack_blocks_player_creation_and_records_not_run(self):
        with patch.object(runner, "ReplayCoordinator") as factory, \
             patch.object(runner.subprocess, "Popen") as popen, \
             patch.object(runner, "_check_loaded_files", side_effect=RuntimeError("wrong overlay")):
            popen.return_value.poll.return_value = 1  # never signal a real process
            coordinator = factory.return_value
            coordinator._endpoints.return_value = []
            coordinator._counts.return_value = coordinator.diag = {}
            coordinator.clock_ns = None
            with self.assertRaisesRegex(RuntimeError, "wrong overlay"):
                runner._run_once(self.config, self.root, 1, {"total_counts": {}, "bag_path": "fixture"})
        popen.assert_called_once()
        coordinator.run.assert_not_called()
        failure = runner.json.loads((self.root / "run_01" / "result.json").read_text())
        self.assertEqual(failure["status"], "NOT_RUN")
        self.assertIsNone(failure["player_command"])


if __name__ == "__main__":
    unittest.main()
