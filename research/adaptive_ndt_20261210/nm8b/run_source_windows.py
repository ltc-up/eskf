#!/usr/bin/env python3
"""One isolated NDT-OMP capture of preregistered unused SIM-0 windows."""
import importlib.util
import sys
import argparse
from pathlib import Path

PHASE_ROOT = Path("/media/ltc/新加卷/autoeagle/phase_nm8b_short_prediction_2026-12-12")
CAPTURE_ROOT = PHASE_ROOT / "source_capture"
RUNNER = Path(__file__).resolve().parents[1] / "e1_capture.py"

parser = argparse.ArgumentParser()
parser.add_argument("--tag", default="nm8b_source_indep_retry1")
args = parser.parse_args()

spec = importlib.util.spec_from_file_location("e1_capture", RUNNER)
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
module.OUT = CAPTURE_ROOT
module.WINDOWS_OFFSETS = [(302.0, 304.0), (315.0, 317.0),
                          (356.0, 358.0), (370.0, 372.0)]
sys.argv = [str(RUNNER), "eskf", "--duration", "373", "--rate", "1", "--tag", args.tag]
module.main()
