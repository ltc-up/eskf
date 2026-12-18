# FA1 Frontend Qualification

Research-only audits for NDT/GICP/VGICP and continuous distance-field front ends. This branch does not modify production registration or ESKF observation models.

Large inputs, results, and caches are archived under:
`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa1_frontend_qualification_2026-12-12/`.

## Reproduction

With the frozen historical study inputs available:

```bash
python3 -m unittest discover -s research/adaptive_ndt_20261210/fa1/tests -v
python3 research/adaptive_ndt_20261210/fa1/udf_phase/audit_actual_udf.py
python3 research/adaptive_ndt_20261210/fa1/udf_phase/phase_sentinel.py
python3 research/adaptive_ndt_20261210/fa1/udf_phase/t8_phase_sentinel.py
PYTHONPATH=research/adaptive_ndt_20261210/fa1 python3 research/adaptive_ndt_20261210/fa1/geometry/run_frozen_e1_patch.py
PYTHONPATH=research/adaptive_ndt_20261210/fa1 python3 research/adaptive_ndt_20261210/fa1/optimization/optimizer_cross_e1.py
PYTHONPATH=research/adaptive_ndt_20261210/fa1 python3 research/adaptive_ndt_20261210/fa1/uncertainty/patch_information_e1.py
```

The geometry runner performs the preselected four-frame E1 small-sample gate, not the full E1/T8 sweep. See [FA1_FRONTEND_QUALIFICATION.md](/home/ltc/flyagle/eskf_localizer/docs/adaptive_ndt_20261210/FA1_FRONTEND_QUALIFICATION.md) and the external `REPORT.md` for gates and limitations. No candidate passed the real-input promotion screen; later full-window and realtime stages were not run.
