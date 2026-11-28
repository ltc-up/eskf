# I5-Final: velocity arbitration and static initialization follow-up

Date: 2026-11-22. Workspace: `/home/ltc/flyagle/auto-eagle`, branch `eskf_test`.

## Findings

- Production `ekf_converter` retains the established longitudinal source rule: wheel velocity below the 1 m/s Kistler boundary, filtered Kistler at higher speed, with valid Kistler lateral velocity retained separately. The ESKF `onKistler`/`onWheel` arbitration already implemented the corresponding mutually exclusive G2-V route and uses `VelocityAdapter`; the normal observation policy was not retuned.
- Initialization had bypassed that policy. `resetToPose()` required `have_lateral_`, a fresh `last_kistler_ns_`, and evaluated `last_kistler_vx_` rather than the already-selected longitudinal `last_velocity_.x()`. Thus an invalid Kistler status rejected a vehicle even when a valid selected Wheel sample and fresh IMU were available. `updateStationaryEvidence()` made the same Kistler-only assumption, and an invalid Kistler packet cleared otherwise-valid wheel evidence.
- Loop44 is EAV25, not a no-wheel bag. The first 20 s contain 4,955 raw `wheels_speed_01`, 4,992 Kistler measurements and 200 KistlerStatus records. Initial KistlerStatus is `stst=1`; its zero velocity values are invalid and are not stationary evidence. Raw wheel values in this start interval are zero and carry increasing custom sensor timestamps.
- The existing EAV25 `wheel_velocity` node is a compatibility conversion, not an EAV26 source: it uses FL rad/s, steering and yaw-rate lever terms and publishes a 10 ms `base_link` Twist with `Header=ROS now()`. Its cached values initialize to zero and it can republish held values. The ESKF therefore requires a strictly newer real raw EAV25 timestamp, a finite FL rate in the message's `[0,409.5] rad/s` protocol range, steady receive age <=100 ms, and raw timestamp-to-Twist timestamp difference <=250 ms before using the existing `VelocityAdapter::legacyTwist`. The historical derived bag topic remains excluded.
- Another confirmed selection defect caused wheel starvation: while Kistler was invalid/absent, every incoming Wheel replaced `pending_wheel_`, so a live stream could continually reset the 100 ms arbitration wait and never be selected. Wheel is now selected immediately when no valid comparable Kistler can arbitrate. If a valid recent Kistler exists, the original exclusive low-speed Wheel/high-speed Kistler choice remains.

## Changes

- Static initialization and its continuous evidence now consume the same selected longitudinal `vx` used by normal fusion. A fresh valid Kistler `vy` provides an additional lateral-motion veto; when `vy` is unavailable it is not inserted as a zero-valued measurement. Missing or invalid sources do not create speed evidence. A detected wheel-only or Kistler motion above 0.2 m/s rejects reset; IMU angular rate above 0.05 rad/s also rejects it.
- Raw EAV25 freshness and field-range validity are tracked independently of the derived legacy Twist. Duplicate raw timestamps do not refresh the source.
- `loop44_0105_eskf.yaml` now enables the existing legacy wheel route and wheel fallback for EAV25 Loop44, and enables the already-supported VectorNav IMU backup. Native EAV26 `WheelSpeed` remains the general path; Q/R, 15D equations, gates, global_init Enter behavior, and the periodic compute architecture are unchanged.

## Verification

- Formal Release build in the existing workspace succeeded:

  ```bash
  cd /home/ltc/flyagle/auto-eagle
  source /opt/ros/jazzy/setup.bash
  source install/setup.bash
  colcon build --packages-select eskf_localizer --cmake-args -DCMAKE_BUILD_TYPE=Release
  colcon test --packages-select eskf_localizer --event-handlers console_direct+
  ```

- Core tests: 12/12 passed. Adapter tests: 10/10 passed.
- Final isolated Domain 87 `smoke_relocalize.py` passed with the formal Release binary. It covers rejection when raw Wheel reception is absent, valid Wheel-only static evidence with Kistler invalid, Wheel-only motion rejection, stale and repeated initial poses, Enter-equivalent `/initialpose3d` retry, and LOST then stationary recovery with new IMU/Wheel inputs.
- Real Loop44 short replay: Domain 82, original bag start through 35 s, original raw sensor whitelist, formal ESKF Release binary, installed production `wheel_velocity`, actual GPU BBS + CUDA-NDT global_init and map `/home/ltc/flyagle/data/map_data/map_0105_voxel_fix.pcd`. The operator pressed the existing Enter key after the first success. BBS/NDT retry completed in 1.82 s while new raw Wheel and IMU packets continued; ESKF logged `GLOBAL_INIT_RETRY_ACCEPTED` with pose Header `1763205443.063689951` and epoch IMU Header `1763205443.061587000`.
- In this 35 s ESKF run, maximum observed IMU receive gap was 12.241 ms, queue wait 1.060 ms, oldest queued input age 0.855 ms, Replay 0.079 ms, peak queue 11, and dropped inputs/IMUs and pending retries were all zero. Diagnostics contained `replay_source=WHEEL`. These are short-window engineering measures, not a full-loop result.
- The controlled ROS 2 launch used Domain 82, CycloneDDS, `use_sim_time=true`, `build/eskf_localizer/eskf_node`, `install/wheel_velocity/lib/wheel_velocity/wheel_velocity` with `/a2rl/vn/imu_2_eagleye:=/imu/vectornav/data`, `build/global_init/global_init`, and:

  ```bash
  ros2 bag play /home/ltc/flyagle/data/rosbag/loop44 --start-offset 0 \
    --playback-duration 35 --rate 1 --clock 100 --topics \
    /sensor/bosch/imu /sensor/kistler/imu /sensor/kistler/measurement \
    /sensor/kistler/status /sensor/lidar_front/points /sensor/lidar_left/points \
    /sensor/lidar_right/points /flyeagle/a2rl/eav25_bsu/wheels_speed_01 \
    /flyeagle/a2rl/eav25_bsu/psa_status_02 /imu/vectornav/data \
    /vectornav/raw/attitude /vectornav/raw/common /vectornav/raw/gps \
    /vectornav/raw/gps2 /vectornav/raw/imu /vectornav/raw/ins
  ```

- No full Loop44 run or I6 comparison was started. No commit or push was made.
