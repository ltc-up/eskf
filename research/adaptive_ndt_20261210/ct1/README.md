# Phase CT1: causal continuous-time trajectory readout

Research-only code for comparing CT0/CT-D/CT1/CT3 outputs from the native
15D right-error ESKF. CT2 is a separate forward propagation overlay and must
consume only IMU/Kistler events that were already delivered in its causal event
snapshot. Nothing in this directory changes the production estimator or its
publishers.

`ct1_trajectory.py` is a projected-pose readout implementation. It fits
translation and rotation in a local SE(3) tangent chart, uses quaternion sign
continuity and SO(3) Exp/Log, derives velocity from the same position curve,
and bounds visible states by the query's processing time. It is not a full
paper reproduction: the official source was not found at the time of this
phase. The paper's ablation specifies the main `(window, lag)=(0.3, 0.2) s`
setting; other numerical robustification values in the attached reference are
treated as reproduction choices, not verified official settings. The frozen
candidate and score protocol are documented in the phase report.

Run the mechanism checks with:

```bash
python3 -m unittest discover -s research/adaptive_ndt_20261210/ct1 -p 'test_*.py'
```

Full MCAPs, high-rate captures, result tables, plots, report and hashes belong
under `/media/ltc/新加卷/autoeagle/phase_ct1_continuous_trajectory_2026-12-14/`.
