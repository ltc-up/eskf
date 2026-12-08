# SIM-1 coordinate and LiDAR input contract (T0 evidence)

Dataset: `SIM-0/20261207T073901Z_autoverse_eav24_template_eav26_can2026_cropped/rosbag` on the external volume. Map: `/home/ltc/flyagle/data/map_data/yas_north_0911.pcd`, SHA-256 `7d34abe29e3416400deeb9ddd51c1e549f42e19f4fcbd59568345712fce6d054` (matches the archived map). The simulator environment config declares the route coordinates NED and origin latitude 24.4710399, longitude 54.605548, altitude -29.96 m. `/flyeagle/ground_truth` has an empty `frame_id`; no TF lookup can be applied to it automatically.

## Fixed SE(3) contract

The recorded GT **position components** describe `local_origin` in a North/East/Down ordering. Let

```
R_ENU_NED = [[0,1,0], [1,0,0], [0,0,-1]]
R_ENU_NWU = [[0,-1,0], [1,0,0], [0,0,1]]
```

Both are proper SO(3) rotations. The recorded GT **quaternion** behaves as a vehicle-FLU-to-NWU rotation, rather than a conventional vehicle-FRD-to-NED `Pose` quaternion. The fixed transform supported by recorded TF and motion direction is

```
R_map_base = R_ENU_NWU * R_GT
p_map_local_origin = R_ENU_NED * p_GT
p_map_base = p_map_local_origin - R_map_base * [1.5, 0, 0.31] m
```

The last translation is the inverse of recorded `base_link -> local_origin`, which has identity rotation. Implementation uses full quaternion/SO(3) multiplication, interpolation on SO(3), and SE(3) lever-arm composition. The `+90°` matrix above is a fixed NWU→ENU basis rotation; it is **not** a yaw-only approximation applied to the vehicle attitude. A textbook `R_ENU_NED * R_GT * R_FLU_FRD` model gives a 37.26° median full-rotation residual and must not be used for this dataset.

For 9,440 recorded `map -> base_link` TF samples across the full bag, the fixed model gives complete SO(3) geodesic residual P50/P95/P99/max = 0.0030/0.0432/0.1925/0.4010 degrees. XYZ residual against time-interpolated GT is 0.0325/0.2312/0.3725/0.5255 m. GT and TF are separate sampled streams: nearest GT samples yield <1 mm position residual for 89.7% of TF records, while high-speed phase/sample-hold differences enlarge the remaining residual. The full-run moving (>5 m/s) forward-axis vs GT-displacement angle is 0.152/1.261/2.666/3.797 degrees (P50/P95/P99/max) after the fixed frame conversion; interpreting the raw quaternion forward axis as NED gives 37.28° median. No estimated EKF/ESKF/NDT trajectory was used to fit or select a transform. The simulator publisher source is unavailable here, so the quaternion convention is established by archived config, full recorded TF, and independent vehicle motion rather than a direct publisher-code citation.

Evaluate GT, EKF, ESKF, NDT and Seed at the same vehicle reference point (`base_link`) and same Header time. Interpolate GT position and quaternion only within supported intervals; do not extrapolate across missing GT. Treat recorded TF as an independent contract check, not as a candidate evaluation reference or a way to fit a time offset.

## Three-LiDAR fusion

SIM-0 raw clouds are `/flyeagle/lidar_{front,left,right}/points`, about 10 Hz. Fields are `intensity,x,y,z,scan_idx,ring`, point step 24 bytes, with **no per-point time**. The archived sensor is `GenericLidarIpd`; it contains scan pattern indices but does not document an instantaneous acquisition model. Instantaneous capture therefore remains unverified. Accurate intra-scan deskew cannot be reconstructed from these messages. Following the SIM-1 input decision, the SIM-only C++ `lidar_fusion_undistorition` build sets `use_undistortion: false`, `undistort_to_frame_end: false`, and `cuda_transform: false`, and publishes directly fused `base_link` clouds. This does not modify the real-car Deskew chain. Residual motion distortion, if the simulator generated points sequentially within a frame, remains a limitation for high-speed accuracy attribution.

The SIM-only fusion YAML uses the recorded `/tf_static` transforms composed as `T_base_lidar = T_base_local_origin * T_local_origin_lidar`, including full quaternion rotations. The original C++ node accepts six-parameter rigid transforms, so the fixed TF quaternions are converted once to the equivalent `Rz*Ry*Rx` Euler representation consumed by that node. Reconstructed rotation errors against the recorded TF are <2.1e-11 degrees, translations 0 m for all three sensors. This is a representation conversion, not a manually selected axis swap or a second runtime transform.

Front/left and front/right nearest Header differences are 0 ms through P99; 4,690/4,705 and 4,679/4,705 front frames respectively have counterparts within 10 ms. Unpaired outliers are approximately one 100 ms LiDAR period. The original synchronizer's Reliable subscription was incompatible with the bag's Best Effort publisher. A one-line Best Effort `SensorDataQoS` patch applies only to the staged SIM fusion copy on the external volume. The production parent source remains untouched. In a bounded bag smoke test, the C++ node published a `base_link` fused cloud with 106,217 points. That verifies nonempty fusion, not complete-run frequency or high-speed accuracy.

Scripts and archived machine-readable output:

- `research/sim1/validate_gt_map.py` → `SIM-1/gt_map_validation.json`
- `research/sim1/check_lidar_contract.py` → `SIM-1/lidar_contract.json`
- `research/sim1/stage_fusion.sh`, `lidar_fusion_sim.yaml`, `patches/fusion_qos.patch`

Full S0/S1/S2 closed-loop accuracy results are pending; this T0 contract does not imply localization acceptance.
