import csv
import json
import unittest
from pathlib import Path

ARCHIVE=Path('/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa7r_motion_udf_2026-12-15')

class FA7RReportInvariants(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not ARCHIVE.exists():
            raise unittest.SkipTest('FA7-R external archive is not mounted')
        cls.gate=json.loads((ARCHIVE/'gate_results.json').read_text())
        cls.motion=json.loads((ARCHIVE/'motion_contract_audit.json').read_text())

    def test_sim_urdf_and_runtime_extrinsic_agree(self):
        self.assertTrue(self.motion['tf_static_composed']['available'])
        self.assertAlmostEqual(self.motion['tf_static_composed']['base_link_to_kistler_xyz_m'][0],3.157,places=9)
        self.assertTrue(self.motion['sim_run_yaml_has_3.157_0.497'])
        self.assertTrue(self.motion['runtime_log_confirms_3.157_0.497'])

    def test_motion_integration_matches_analytic_lever_delta(self):
        with (ARCHIVE/'lever_arm_analytic_check.csv').open(newline='') as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),30)
        self.assertLess(max(float(x['absolute_formula_error_m']) for x in rows),5e-6)

    def test_udf_gradient_steps_are_finite_and_fd_qualified(self):
        with (ARCHIVE/'udf_direction_decomposition.csv').open(newline='') as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),360)
        self.assertTrue(all(float(x['udf_objective_delta']) < 0 for x in rows if x['method'].startswith('udf_gradient_')))
        self.assertTrue(all(float(x['fd_relative_error']) < 1e-5 for x in rows if x['fd_relative_error']))

    def test_lap_phase_pairs_are_geometry_checked(self):
        summary=json.loads((ARCHIVE/'lap_phase_repeatability.json').read_text())
        self.assertGreater(summary['accepted_cross_pass_pairs'],0)
        with (ARCHIVE/'lap_phase_repeatability.csv').open(newline='') as f:
            rows=list(csv.DictReader(f))
        self.assertEqual(len(rows),summary['accepted_cross_pass_pairs'])
        self.assertTrue(all(float(x['xy_visit_difference_m'])<=2.0 for x in rows))
        self.assertTrue(all(float(x['yaw_visit_difference_rad'])<=0.15 for x in rows))

    def test_status_does_not_promote_local_correction(self):
        status=self.gate['research_classifications']
        self.assertEqual(status['UDF_estimate_only_local_lateral_correction'],'VALID_NEGATIVE')
        self.assertEqual(status['physical_map_surface_offset'],'INSUFFICIENT_EVIDENCE')
        self.assertEqual(status['NDT_UDF_joint_candidate'],'NOT_RUN_NOT_ADMITTED')
        self.assertTrue(self.gate['all_automated_checks_pass'])

if __name__=='__main__':
    unittest.main()
