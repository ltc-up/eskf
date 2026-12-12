#!/usr/bin/env bash
set -euo pipefail
python3 -m unittest discover -s research/adaptive_ndt_20261210/fa1/tests -v
python3 research/adaptive_ndt_20261210/fa1/udf_phase/audit_actual_udf.py
python3 research/adaptive_ndt_20261210/fa1/udf_phase/phase_sentinel.py
python3 research/adaptive_ndt_20261210/fa1/udf_phase/t8_phase_sentinel.py
PYTHONPATH=research/adaptive_ndt_20261210/fa1 python3 research/adaptive_ndt_20261210/fa1/geometry/run_frozen_e1_patch.py
PYTHONPATH=research/adaptive_ndt_20261210/fa1 python3 research/adaptive_ndt_20261210/fa1/optimization/optimizer_cross_e1.py
PYTHONPATH=research/adaptive_ndt_20261210/fa1 python3 research/adaptive_ndt_20261210/fa1/uncertainty/patch_information_e1.py
