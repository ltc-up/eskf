import unittest
import numpy as np
from evaluation_windows import coverage_lengths, resolve_laps, within_laps


class WindowTests(unittest.TestCase):
    def test_selected_is_not_all_usable(self):
        m = dict(selected_ids=[2], all_laps=[
            dict(id=1, start_ns=10, end_ns=20, usable=True),
            dict(id=2, start_ns=30, end_ns=40, usable=True),
            dict(id=3, start_ns=40, end_ns=50, usable=False)])
        t = np.array([10, 19, 20, 29, 30, 39, 40, 49])
        self.assertEqual(within_laps(t, resolve_laps(m, 'selected')).tolist(),
                         [False, False, False, False, True, True, False, False])
        self.assertEqual(within_laps(t, resolve_laps(m, 'all-usable')).sum(), 4)
        m['selected_ids'] = [3]
        with self.assertRaises(ValueError):
            resolve_laps(m, 'selected')

    def test_sparse_valid_rows_do_not_bridge_gap(self):
        t = np.array([0, .2, 1., 1.2, 1.4, 1.6, 1.8])
        np.testing.assert_allclose(coverage_lengths(t, np.ones(7, dtype=bool)), [.2, .8])
        np.testing.assert_allclose(coverage_lengths(t, np.array([1,1,1,1,0,1,1])), [.2,.2,.2])


if __name__ == '__main__':
    unittest.main()
