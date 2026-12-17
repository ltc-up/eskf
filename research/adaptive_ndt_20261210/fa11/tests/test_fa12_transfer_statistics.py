import importlib.util
import unittest
from pathlib import Path

HERE = Path(__file__).resolve()
MODULE = HERE.parent.parent / "evaluation" / "summarize_transfer.py"
spec = importlib.util.spec_from_file_location("summarize_transfer", MODULE)
summary = importlib.util.module_from_spec(spec)
spec.loader.exec_module(summary)


class TransferStatisticsTest(unittest.TestCase):
    def test_segment_classification_preserves_mixed_route_coverage(self):
        self.assertEqual(summary.segment_scene(0, 4), "non_high_speed_bend")
        self.assertEqual(summary.segment_scene(4, 4), "high_speed_bend")
        self.assertEqual(summary.segment_scene(1, 4), "mixed_high_speed_bend")

    def test_gain_median_is_not_difference_of_arm_medians(self):
        paired, arm_medians = summary.paired_absolute_gain([0, 0, 10], [0, 10, 10])
        self.assertEqual(paired, 0.0)
        self.assertEqual(arm_medians, -10.0)

    def test_rejects_invalid_segment_support(self):
        with self.assertRaises(ValueError):
            summary.segment_scene(1, 0)
        with self.assertRaises(ValueError):
            summary.segment_scene(5, 4)

    def test_rejects_unpaired_gain_arrays(self):
        with self.assertRaises(ValueError):
            summary.paired_absolute_gain([1], [1, 2])
        with self.assertRaises(ValueError):
            summary.paired_absolute_gain([], [])


if __name__ == "__main__":
    unittest.main()
