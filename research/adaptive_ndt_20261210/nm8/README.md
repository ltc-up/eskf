# NM8: Native replay qualification and Kistler coupling

This directory contains NM8 audit and verification code. It does not change
production defaults. State-coupling ablations and fixed-observation studies are
eligible only after a synchronized native control arm passes Gate 1.

## Current artifacts

- `audit_state_trace.py` compares legacy `states.csv` rows with the exact
  Header-stamped ESKF prediction pose recorded in the same SIM-1 MCAP. The
  match uses the configured IMU/base lever arm and quaternion, not GT fitting.
- `test/test_core.cpp` includes an all-15-coordinate, right-error central
  finite-difference test of the production Kistler observation Jacobian for
  x-only, y-only and two-axis updates.

Large data and build output belong under
`/media/ltc/新加卷/autoeagle/phase_nm8_kistler_coupling_<date>/`.

## Initial evidence status (2026-12-12)

`publishStatus()` writes ROS `now()` as the state trace timestamp, whereas
`EskfState::stamp_ns` is the last propagated sensor Header. The same-run SIM-1
MCAP confirms a typical +3.9 ms label offset; state values are serialized at
default stream precision. At 27.6–50.0 m/s, the per-window time displacement
scale in four of five NM7 windows is 10.8–19.7 cm. A one-window legacy-runner
counterfactual changing only the checkpoint time label changes 10 s position
by 6.8–12.2 cm across its three arms. This demonstrates material sensitivity,
but does not qualify native replay or prove that timestamp labeling is the
only root cause.

The production Kistler model's right-error Jacobian passes a central
finite-difference test over all 15 coordinates and x/y/xy cases. The fresh
full-suite attempt passed 8 of 9 registered tests; `test_adapters` could not
load `libvectornav_msgs__rosidl_generator_c.so` in the isolated NM8 build
environment. This is an environment limitation, not a test assertion failure.

Gate 1 is **NOT PASSED**: a same-run native synchronized control/shadow runner
has not yet been built. NM6/NM7 replay and Kistler gain ablations therefore
remain unqualified for system-level causal conclusions. No Kistler candidate,
fixed-LiDAR comparison, outage experiment, or source-decimation副线 was run.
