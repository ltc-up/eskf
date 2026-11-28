# loop44 Wheel and production converter interface audit

Read-only inspection of the original `/home/ltc/flyagle/data/rosbag/loop44/loop44_0.db3`
and the production sources in `/home/ltc/flyagle/auto-eagle-main`. No bag, old
converter, old EKF, or EAV26 input code was modified.

## Recorded interfaces

| Topic | Type | Count | Meaning |
|---|---|---:|---|
| `/flyeagle/a2rl/eav25_bsu/wheels_speed_01` | `eav25_bsu_msgs/msg/Wheels_Speed_01` | 229,404 | EAV25 FL/FR/RL/RR angular rates (`rad/s`), carried with the EAV25 custom timestamp |
| `/flyeagle/a2rl/eav25_bsu/psa_status_02` | `eav25_bsu_msgs/msg/PSA_Status_02` | 91,762 | EAV25 steering position used by the wheel conversion node |
| `/localization/wheel_velocity` | `geometry_msgs/msg/TwistWithCovarianceStamped` | 91,777 | Historical EAV25 wheel conversion output, expressed at `base_link` |

This confirms loop44 does contain raw EAV25 wheel data. The earlier audit
incorrectly treated the absence of raw EAV26 `WheelSpeed` as absence of wheel
input. It also contains the old converter's historical Twist output, which is
derived localization input and must not be replayed as a new-system output.

## Production conversion path

The old `wheel_velocity` node subscribes to EAV25 `Wheels_Speed_01`,
`PSA_Status_02`, and `/a2rl/vn/imu_2_eagleye`. It uses only the **front-left**
wheel angular rate, multiplies by the `0.30672 m` radius, applies steering scale
`1.10430802e-4` to compute wheel-point vx/vy, and adds yaw-rate lever terms using
`lb=0.35275 m` and `lf=1.6059 m`. Every 10 ms it publishes a
`TwistWithCovarianceStamped` on `/localization/wheel_velocity`, stamped with
the node clock and `frame_id=base_link`. Linear covariance diagonals are
`0.01, 0.01, 0.05`; angular covariance diagonals come from the latest IMU.
The timer can therefore republish held CAN values with a new output timestamp;
that topic does not preserve the raw wheel sample time.

The old `ekf_converter` consumes `/localization/wheel_velocity` as a
`TwistWithCovarianceStamped`, caches its x/y values, then chooses wheel vx when
filtered Kistler vx is below `1.0 m/s`; otherwise it uses the filtered Kistler
vx/vy. It marks the combined converter Twist usable with x/y covariance `0.01`
under its Kistler status/speed rules, or sets those diagonals to `50.0` on
failure. The old `ekf_localizer` then consumes the converter's generic
`in_twist_with_covariance` input; it does not subscribe directly to the EAV25
wheel message.

The ESKF's native `topics.wheel` input is `eav26_bsu_msgs/msg/WheelSpeed`, with
ROS Header time and EAV26 rear-wheel rad/s fields. `VelocityAdapter` averages
rear left/right rates, applies the configured radius and steering correction,
and emits the frozen G2 wheel-vx observation. The EAV25 and EAV26 raw message
schemas and wheel selection/conversion models differ. Replacing the EAV26
subscription with the old `/localization/wheel_velocity` Twist contract would
also change the input message type, reference timestamp semantics, and
conversion path. The EAV26 path remains the default native contract. For
Loop44 EAV25 only, the existing `VelocityAdapter::legacyTwist` path is enabled
by `loop44_0105_eskf.yaml`; the ESKF accepts one longitudinal event per new
custom raw-wheel timestamp, verifies a fresh raw packet and source/output time
proximity, and never replays the historical bag's derived Twist. Because the
production `wheel_velocity` timer stamps its cached output with current ROS
time, this raw-source cross-check rejects its pre-input default zero and stale
repeats. This compatibility route does not pretend EAV25 is EAV26 and does not
change the normal G2-V Kistler/Wheel selection policy.

The previous Kistler counts and comparisons remain in the earlier I2 run
report. They are not wheel-availability evidence and do not justify changing
Kistler validity or G2 observation covariance.
