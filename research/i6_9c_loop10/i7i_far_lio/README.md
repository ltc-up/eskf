# I7-I: isolated FAR-LIO Kinematic comparison

This research adapter links the **unmodified** FAR-LIO `StateEstimation<EKF_3D,
VehicleModel::Kinematic>` library at `ef20510316ad1f8dbf2e428e4a193f700493eccd`
and TAM__common at `4b19b608bdd8b6d6c60747e3fcfa1288399c3186`.
It does not change the production ESKF, NDT Seed, Deskew, or Observer route.

## Reproduce and run a bounded check

```bash
./build.sh
python3 extract_ndt_cov.py /path/to/i7g/telemetry/ndt.csv.gz /tmp/i7i_ndt_cov.csv
/tmp/i7i_far_repro/adapter_build/i7i_far_lio_replay/i7i_far_lio_replay \
  /path/to/i7g/full_event_trace.csv /path/to/i7g/full_event_trace.seed.csv \
  /tmp/i7i_ndt_cov.csv /tmp/i7i_short.csv --max-seconds 5
python3 -m unittest observer_contract.py
```

`--max-seconds` limits the causal trace by event arrival relative to the saved
seed. The runner never manufactures an initial state from a cold bag window.
The output has 100 Hz slots with their real simulated Header time. The trace
arrival time is approximated by `max(event_stamp, frontier_before_ns)` because
the archived trace does not record ROS receipt time. This is not a live
scheduling or end-to-end latency measurement.

## Adapter mapping

- Initial 15D ESKF IMU state is converted to a `base_link` pose and body velocity
  using the archived IMU-to-base lever. The FAR state is initialized through its
  public API. FAR's internal covariance initialization remains FAR's own.
- Accepted fixed NDT position and full orientation enter FAR as cached pose
  observations. The archived NDT x/y/z/yaw covariance diagonal is restored by
  exact Header lookup. Roll/pitch variances use FAR reference minima because
  those entries and cross terms were not archived.
- The trace's ESKF-selected Wheel/Kistler velocity components form one composite
  FAR velocity input. Kistler sensor-point velocity is moved to `base_link`
  using the held body angular rate and the configured lever. `vz` is assigned
  negligible weight; it is not a zero-vertical-speed constraint.
- FAR's original IMU handler, 3D Kinematic EKF, state machine, delay
  compensation, cached-observation 100 Hz update, covariance adaptation, and
  outlier clipping execute in the linked library. The adapter applies the
  reference node's age-dependent covariance scale before each submission.

The trace contains only **ESKF-selected** IMU and velocity events. It cannot
validate FAR's independent multi-IMU input choice or an independent Wheel vs
Kistler arbitration. FAR's Kinematic state machine expects more than one
velocity channel for its full health state; this adapter supplies one genuine
composite channel and never fabricates a second channel to report `OK`.
Consequently its `WARN` status and all comparison numbers are exploratory.
FAR's static velocity `R_init` also cannot represent each event's archived
Wheel/Kistler variance, so the adapter preserves fixed reference weights.

## Analysis and Observer contract

`analyze.py` converts FAR's state and the archived ESKF A state to the same 3D
`base_link` point and common 100 Hz slots. It uses **actual output velocities**
and angular rates to evaluate position-velocity and attitude-rate consistency,
and groups both estimators by the same A speed and turn mask. It does not treat
A or the old 6D EKF as ground truth. Pass `--help` for input arguments.

`observer_contract.py` is an isolated proposed interface with tests. It uses
ESKF formal Odometry's posterior `base_link` vx/vy/vz, its own Header, and the
square root of its velocity variances. A stale, wrong-frame, or invalid input
falls through to Observer's existing priority. Production Observer and its
6D EKF compatibility behavior are unchanged; a C++ integration and full
rear-axle/CoG transform audit are required before changing its route.

See `REPORT.md` for the existing exploratory run and its limits. No raw MCAP,
map, or copied bag is included here.
