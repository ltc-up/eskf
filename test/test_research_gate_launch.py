"""Research gate capability and launch truth-value regression; starts no ROS nodes."""
import importlib.util
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

from launch import LaunchContext

sys.dont_write_bytecode = True
source = Path(__file__).resolve().parents[1] / "launch" / "eskf_localizer.launch.py"
spec = importlib.util.spec_from_file_location("eskf_launch", source)
eskf_launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(eskf_launch)


class ResearchGateLaunch(unittest.TestCase):
    def actions(self, arg, prefix):
        context = LaunchContext()
        context.launch_configurations.update({
            "param_file": "config.yaml", "use_sim_time": "true",
            "log_level": "warn", "cpu_affinity": "none", "namespace": "",
            "start_ahrs": "false", "start_research_d_pair_gate": arg,
            "research_raw_topic": "/raw",
        })
        with patch.object(eskf_launch, "get_package_prefix", return_value=str(prefix)), \
             patch.object(eskf_launch, "get_package_share_directory", return_value=str(prefix / "share")):
            return eskf_launch._start_nodes(context)

    def test_stale_prefix_and_boolean_spellings(self):
        with tempfile.TemporaryDirectory() as directory:
            prefix = Path(directory)
            gate = prefix / "lib" / "eskf_localizer" / "eskf_d_pair_gate"
            gate.parent.mkdir(parents=True)
            gate.touch()  # stale ON binary remains in the reused installation
            marker = prefix / "share" / "research_d_pair_gate.enabled"
            marker.parent.mkdir()
            for capability in (None, "OFF", "ON"):
                if capability is not None:
                    marker.write_text(capability + "\n")
                for value in ("true", "True", "1"):
                    with self.subTest(capability=capability, value=value):
                        if capability == "ON":
                            self.assertEqual(len(self.actions(value, prefix)), 3)
                        else:
                            with self.assertRaisesRegex(RuntimeError, "research-only"):
                                self.actions(value, prefix)
                for value in ("false", "False", "0"):
                    self.assertEqual(len(self.actions(value, prefix)), 2)
            gate.unlink()
            with self.assertRaisesRegex(RuntimeError, "research-only"):
                self.actions("true", prefix)


if __name__ == "__main__":
    unittest.main()
