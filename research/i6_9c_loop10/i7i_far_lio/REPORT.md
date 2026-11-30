# I7-I coding checkpoint and exploratory comparison

## Scope

The isolated C++ adapter builds against pinned upstream FAR-LIO/TAM libraries.
It uses original `StateEstimation<EKF_3D, Kinematic>` and does not reimplement
the Kalman filter. Production ESKF and Observer source remain unchanged. After
the user limited this turn to coding and short checks, no further long replay
was started. The previously completed offline trace is retained only as
exploratory evidence.

## Existing offline trace result

The prior causal trace contained 542,364 rows and yielded 115,620 common 100 Hz
slots. There were 23,033 physical NDT observations, all matched to archived
x/y/z/yaw covariance, and 115,345 periodic NDT submissions. Approximately
80.1% of those submissions reused a physical observation. A submission is not
an acceptance count. NDT observation age was 81 ms median, 111 ms P95 and
3.29 s maximum. FAR update computation was 26.0 us median and 28.2 us P99
on this offline host; these numbers exclude ROS/MCAP and the adapter's CSV I/O.

On identical `base_link` slots, absolute lateral position-minus-integrated-
velocity residual P95 was 3.26 mm for ESKF A and 2.30 mm for FAR Kinematic.
For A speed >15 m/s, the respective P95 values were 3.99 and 2.13 mm. Jerk
norm P95 was 194 and 102 m/s^3 overall. FAR-minus-A position difference P95
was 20.4 cm. These are smoothness and divergence measurements, **not** a
localization accuracy comparison: no independent truth was available.

The FAR state machine reported WARN on 115,390 slots and ERROR on 231; it
never reported OK because the trace supports only one genuine composite
velocity channel whereas its validity contract expects two. The adapter also
uses selected ESKF IMU and speed events, lacks full NDT covariance, and uses
approximate arrival time. This is insufficient to decide whether the full
FAR-LIO framework should replace ESKF or enter a real NDT closed loop.

## Observer finding

Current Observer uses formal Odometry vx/vz but compatibility twist vy, then
applies a front-to-rear conversion. Formal ESKF Odometry already reports the
`base_link` point, so that conversion and the mixed vy/timestamp are unsuitable
for an ESKF-specific posterior route. Observer's fields named standard
deviation currently receive covariance entries. The isolated contract and
four unit tests express the intended ESKF-specific behavior; no production
interface has been switched.

## Next validation before a production choice

Extract raw Bosch, VectorNav, Kistler, Wheel and steering/status channels from
the same Loop10 MCAP with original timestamps; adapt both independent IMU and
velocity inputs without fabricating health. Recover full NDT covariance where
available. Confirm correct rear-axle and CoG frame transforms. Then repeat a
bounded common-slot comparison with reliable position reference, health,
innovation/clipping counts, age and computation cost. Only after those checks
should a real closed-loop experiment be considered.
