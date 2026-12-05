# Loop8 GNSS reference audit

## Data and local contract

The G0 recording contains 925 s from Loop8 at 1x with no GNSS fused online. It includes `/vectornav/raw/gps` (4,625 records, about 5 Hz), `/vectornav/raw/gps2` (4,624 records), and `/vectornav/raw/ins` (92,485 records, about 100 Hz). The local `InsStatus.msg` declares `MODE_TRACKING=2`; every recorded INS message has mode 2 and `gps_fix=true`. These are useful status indicators, but do not by themselves validate the absolute position solution.

The local `GpsGroup.msg` declares fix values 0–3. The vendored VectorNav SDK's `GpsFix` enum also declares 0–3, while its packet parser casts the raw byte directly (`GpsFix(p.extractUint8())`) and `vectornav.cc` copies `fix2()` directly to `GpsGroup.fix`. The G0 raw messages instead contain value 8 in 4,505/4,625 GPS records (97.4%) and 4,445/4,624 GPS2 records (96.1%), with values 5, 7, and 0 also present. The vendor ICD/user manual pages are access-controlled, so the meaning of raw value 8 could not be independently established from an authoritative public protocol table. Older project scripts treated 8 as a usable fix, but that is project convention rather than verified device semantics.

## Recorded quality fields

For GPS, raw `posu` component medians are 0.067, 0.049, and 0.130 m; P95 values are 0.110, 0.086, and 0.211 m. GPS2 medians are 0.143, 0.110, and 0.299 m; P95 values are 0.291, 0.234, and 0.574 m. Both streams contain large tails and sentinel-like values: GPS P99 component uncertainties are approximately 14.8, 24.1, and 45.4 m; GPS2 P99 values exceed 2 km and maxima are 72,000,000. GPS reported satellite-count median is 18, but the maximum is 136 (invalid for this receiver), showing that raw fields need validity filtering before use. INS status position uncertainty also has negative and large values. The overall message count and an `INS tracking` state are therefore not sufficient to claim continuous high-quality GNSS coverage.

## Coordinate and lever-arm contract

The map configuration uses WGS84 origin latitude 24.4710399°, longitude 54.605548°, altitude 0 m; the Loop8 PCD SHA-256 is `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`. The `yas_north` left/right boundary CSVs produce an approximately 2,998 m centerline and visually/geometrically align with the localization map. A different planner `yasnorth_enu_map.csv` has incompatible extent/elevation and was excluded. GPS conversion must use WGS84→ECEF→ENU against the map origin, then resolve the VectorNav solution reference point and apply its lever arm with the independent VectorNav attitude. The configured primary/secondary antenna offsets and the INS/IMU offset are distinct; the recording does not document which GNSS message's position is referenced to which physical point, nor does this audit validate the antenna boresight or attitude covariance.

## Evaluation decision

Do not use these GNSS streams as an independent absolute accuracy truth set in this phase. Their rate and reported uncertainty suggest potentially useful windows, but the dominant fix code is outside the local enum, uncertainty fields contain extreme values, and device-point/lever-arm semantics are unverified. No per-candidate alignment was performed. A defensible reference needs the deployed VN-300 firmware ICD or a verified decoded status mapping, filtering based on documented status and finite uncertainty fields, time/coordinate/lever-arm verification, and one shared fixed map offset calibrated on a common accepted start interval. Until then, use the boundary-derived Frenet geometry and cross-candidate/G0 differences as engineering comparisons only; neither establishes absolute truth.

## Source references

- `auto-eagle/src/a2rl_message/vectornav_msgs/msg/GpsGroup.msg`: local fix constants 0–3.
- `auto-eagle/src/a2rl_message/vectornav_msgs/msg/InsStatus.msg`: local INS mode constants.
- `auto-eagle/src/a2rl_3rdparty/vectornav_sdk/src/compositedata.cpp`: raw fix byte cast.
- `auto-eagle/src/a2rl_vehicle/vectornav/src/vectornav.cc`: direct publication of `fix2()`.
- [VectorNav VN-300 ICD access page](https://www.vectornav.com/resources/detail/vn-300-icd) and [user manual access page](https://www.vectornav.com/resources/detail/vn-300-user-manual): the authoritative resources require account/form access; their public pages do not disclose the fix-byte mapping.
