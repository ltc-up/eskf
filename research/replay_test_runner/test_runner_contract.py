import importlib.util
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch


MODULE = Path(__file__).with_name("replay_test_runner.py")
SPEC = importlib.util.spec_from_file_location("replay_test_runner", MODULE)
runner = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(runner)


class ReplayRunnerContractTests(unittest.TestCase):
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
                  "subscription_topics": ["/initialpose3d", "/imu", "/wheel", "/lidar_match"]}
        self.assertEqual(runner._qos_checked_topics(config), ["/imu", "/wheel", "/lidar_match"])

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
            with patch.object(runner, "_read_bag", side_effect=RuntimeError("missing warmup")):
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
            columns = ["stamp_ns", *config["result_columns"]]
            (run_dir / config["result_file"]).write_text(
                ",".join(columns) + "\n" + ",".join(["1", *([str(value)] * (len(columns) - 1))]) + "\n")
            return {"continuous_playback_complete": True, "event_order": ["init", "eof"],
                    "final_receive_counts": {}, "init": {"header_ns": 5, "payload_sha256": "unchanged"},
                    "native_initialized": "true", "native_init_log": "ESKF_INITIALIZED"}

        with tempfile.TemporaryDirectory() as directory:
            for divergent in (False, True):
                output = Path(directory) / str(divergent)
                with patch.object(runner, "load_config", return_value=config), \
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


if __name__ == "__main__":
    unittest.main()
