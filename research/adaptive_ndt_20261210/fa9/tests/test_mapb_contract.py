import csv
import importlib.util
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]

def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module

class MapBContractTests(unittest.TestCase):
    def test_archived_gt_csv_is_already_map_base(self):
        module = load('reconstruct_sim0_mapb', ROOT/'evaluation/reconstruct_sim0_mapb.py')
        with tempfile.TemporaryDirectory() as td:
            p = Path(td)/'gt.csv'
            p.write_text('header_ns,x,y,z,qx,qy,qz,qw\n10,234,85,27,0,0,0,1\n20,235,86,28,0,0,0,1\n')
            t, xyz, rot = module.read_gt(p)
        self.assertEqual(t.tolist(), [10, 20])
        self.assertEqual(xyz[0].tolist(), [234.0, 85.0, 27.0])
        self.assertAlmostEqual(rot.as_quat()[0, 3], 1.0)

    def test_all_validation_windows_excluded_half_open(self):
        module = load('build_mapb_excluding_holdout', ROOT/'evaluation/build_mapb_excluding_holdout.py')
        intervals = [[316.4,395.5],[5.5,7.0]]
        self.assertTrue(module.is_validation_time(316.4, intervals))
        self.assertTrue(module.is_validation_time(6.185, intervals))
        self.assertFalse(module.is_validation_time(395.5, intervals))
        self.assertFalse(module.is_validation_time(7.0, intervals))
        self.assertFalse(module.is_validation_time(85.8, intervals))

    def test_mapb_builder_keeps_raw_points_until_shared_pcl_stage(self):
        builder = (ROOT/'evaluation/build_mapb_excluding_holdout.py').read_text()
        prepare = (ROOT/'native/prepare_maps.cpp').read_text()
        self.assertIn("'mapB_is_raw':True", builder)
        self.assertIn("mapB_nonholdout_raw.pcd", builder)
        self.assertIn("auto a=down(a0),b=down(b0);", prepare)
        self.assertNotIn("floor(", builder)

    def test_static_mapbuild_interval_excludes_static_scored_interval(self):
        build=(7.0,10.0); score=(5.5,7.0)
        self.assertLessEqual(score[1],build[0])
        module=load('build_mapb_excluding_holdout', ROOT/'evaluation/build_mapb_excluding_holdout.py')
        self.assertTrue(module.is_validation_time(6.999999, [score]))
        self.assertFalse(module.is_validation_time(7.0, [score]))

if __name__ == '__main__': unittest.main()
