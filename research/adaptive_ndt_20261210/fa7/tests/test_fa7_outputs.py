import csv
import json
import unittest
from pathlib import Path

ARCH = Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7_spatial_bias_2026-12-15')


def csvrows(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def jsonload(path):
    with open(path) as f:
        return json.load(f)


class FA7OutputContracts(unittest.TestCase):
    def test_e1_prior_chain_unique_and_full(self):
        rows = csvrows(ARCH / 'seed_prior_match_gt.csv')
        self.assertEqual(len(rows), 69)
        self.assertEqual(len({r['header_ns'] for r in rows}), 69)
        self.assertTrue(all(r['prior_full_attitude_available'] == 'True' for r in rows))
        self.assertEqual(sum(r['seed_header_relation'] == 'later' for r in rows), 37)
        p = jsonload(ARCH / 'prior_reconstruction.json')
        self.assertLess(max(r['reconstructed_innovation_max_abs_error'] for r in p['rows']), 2e-6)

    def test_p2_native_keys_and_frozen_input_count(self):
        frames = []
        for win in (1, 2, 4, 6):
            x = jsonload(ARCH / f'p2_window_{win}_checkpoint.json')
            self.assertEqual(len(x['completed_frames']), 10)
            frames.extend(x['frames'])
        self.assertEqual(len(frames), 40)
        self.assertEqual(len({r['header_ns'] for r in frames}), 40)
        self.assertTrue(all(r['native_identity_audit']['direct7_identity_mismatch_points'] == 0 for r in frames))
        self.assertTrue(all(r['source_sha256'] and r['map_sha256'] for r in frames))
        self.assertEqual(len(csvrows(ARCH / 'objective_profiles/same_pose_objectives.csv')), 720)

    def test_seed_basin_matrix_complete(self):
        rows = csvrows(ARCH / 'seed_perturbation/seed_perturbation.csv')
        self.assertEqual(len(rows), 108)
        self.assertEqual({r['method'] for r in rows}, {'NDT', 'UDF', 'G1B'})
        self.assertEqual({r['window'] for r in rows}, {'1', '2', '3', '5'})
        for method in ('NDT', 'UDF', 'G1B'):
            self.assertEqual(sum(r['method'] == method for r in rows), 36)
            for window in ('1', '2', '3', '5'):
                block = [r for r in rows if r['method'] == method and r['window'] == window]
                self.assertEqual(len(block), 9)
                self.assertEqual(sum(r['perturbation_type'] == 'none' for r in block), 1)

    def test_motion_matrix_and_gate_boundaries(self):
        rows = csvrows(ARCH / 'motion/motion_prediction.csv')
        self.assertEqual(len(rows), 60)
        gate = jsonload(ARCH / 'gate_results.json')
        self.assertEqual(gate['FA7M_MC_MD_ME_native_ablation'], 'NOT_RUN')
        self.assertEqual(gate['FA7M_M4_motion_seed_to_ndt'], 'NOT_RUN')
        self.assertFalse(gate['production_config_or_eskf_changes'])


if __name__ == '__main__':
    unittest.main()
