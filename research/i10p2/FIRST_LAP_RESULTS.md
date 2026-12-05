# I10-P2 Loop8 first-lap closed-loop results

## Run contract

The three runs used the same Loop8 MCAP, `map_1224.pcd` (SHA-256 `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`), the same external ESKF Release overlay, `calibrated_fixed` XYZ variance 0.25 m² / attitude standard deviation 1°, hard gate, Deskew, sensor topics and ESKF seed topic. Adaptive covariance, directional/subspace fusion and GNSS online fusion were off. Each stack used one bag player at 1× from the bag start, one initial pose at the live simulated clock and one activation; GlobalInit and mid-track reinitialization were not used. Only raw sensor topics were played. Production ESKF provided the one start pose and was not replayed as a continuous Seed.

The actual start poses differ by less than 0.2 mm in translation; initialization Header times differ by about 10 ms. Runs use their own internal `/localization/eskf/seed_odom` thereafter. Runtime package prefixes resolve to the external-volume ESKF and `lidar_ndt` overlays. G0/G2 profile and clock logs show the first Yas North centerline seam crossing at about bag offset 911.6 s and 911.8 s respectively; both continued to offset 925 s for output and queue drain. The boundary-derived centerline length is 2,997.85 m. Thus G0/G2 cover one official centerline crossing, Pit/entry history, and a short post-line buffer.

## Results

| Candidate | Frontend | First-lap status | Atomic matches / ESKF diagnostics | ESKF decisions | Registration time P50/P95/P99/max |
|---|---|---|---:|---|---:|
| G0 | CUDA-NDT | Complete | 18,350 / 18,350 exact Header pairs | 18,349 accepted; 1 invalid/non-converged | 1.31 / 3.95 / 5.19 / 7.62 ms |
| G1 | small_gicp OMP4 | Failed before first lap completion | 14,010 / 14,010 exact Header pairs | 8,276 accepted; 5,630 invalid; 81 physical-gate; 23 reference-gate | 2.25 / 10.30 / 15.31 / 52.49 ms |
| G2 | FAR CUDA-GICP | Complete | 18,352 / 18,352 exact Header pairs | 17,338 accepted; 1,014 invalid/non-converged | 3.27 / 7.56 / 14.60 / 22.40 ms |

Every observation ID was unique and paired to exactly one same-ID, same-Header ESKF diagnostic in all three runs. “Accepted” is taken from `acceptance_reason=ACCEPT`, not DiagnosticStatus level. G2's 1,014 invalid observations comprise 1,013 `MAX_ITERATIONS` and one `INVALID_RIGID_SEED`; all 1,014 were rejected as `INVALID_MATCH_OR_METADATA`, with zero Joseph position correction. G0 had one non-converged frame at bag offset about 144.14 s; it was rejected with zero position correction. These are successful lifecycle joins, not proof that accepted matches were globally correct.

G0 and G2 both remained in TRACKING and had no physical- or NIS-gated event in the per-frame observation stream. Their same-Header formal ESKF positions differ by P50 0.137 m, P95 0.186 m, P99 0.233 m, maximum 0.301 m across 91,578 paired outputs; no pair exceeds 0.5 m. This supports similar closed-loop trajectories in this run, not an accuracy ranking. Their output interval is median 10.019 ms (99.81 Hz), P99 15.03 ms. G0 traveled 3,249.8 m and G2 3,242.8 m, including the Pit/entry path.

The Loop8 first-lap speed maximum was only 19.86 m/s (P95 about 14.61, P99 about 19.39 m/s). It therefore does not validate the requested >25 m/s operating range. We do not report absolute positioning error: VectorNav raw fix codes and uncertainty semantics remain unverified, and no common GNSS map-bias/lever-arm reference was accepted.

## G1 failure sequence

The retained G1 full-stack recording shows a repeatable engineering failure rather than a completed candidate result. The frozen start poses were effectively identical. The first raw G1 registration position more than 0.5 m from G0 appears at offset 289.188 s (0.653 m). ESKF output first exceeds 0.5 m at offset 418.646 s and 1 m at 426.314 s. Kistler `vx/vy` and all four Wheel rates are zero for offsets 280–450 s; G0's ESKF speed stays below 0.14 m/s there. The initial divergence therefore occurs during recorded standstill. ESKF first reports LOST at offset 459.390 s. Later G1 registration reports `NO_CORRESPONDENCES` at 466.343 s (Seed `(-23.37,-47.25)`, target 51,263 points) and `TARGET_TOO_SMALL` at 470.643 s (Seed `(-33.82,32.36)`, ROI 114 points). The map-support failures follow the Seed walk-off. G1 reached 136 m/s output speed and 12.84 km path length in the partial recording; those values are divergence evidence, not vehicle performance.

The event order makes front-end registration/accepted local pose changes the leading source of divergence; the ESKF LOST transition and ROI starvation followed. Since there is no independent truth in this interval, the report does not assign the global-correct label to G0 or claim the exact wrong GICP basin. Full raw logs, partial MCAP, profile and this timeline are retained in the G1 run directory.

## Runtime evidence and limitations

G0/G2 generated one profile row per scan, with no frontend mailbox drops. G2 target ROI cache hit rate was 98.29%; 314 rows rebuilt the target. Registration matching P95 is about 1.91× CUDA-NDT, P99 about 2.81× and maximum about 2.94×. It did not improve end-to-end frontend latency in this run. G2 H2D time was P50 0.154 ms / P95 0.446 ms / P99 3.886 ms; GPU elapsed P50 2.611 / P95 6.576 / P99 8.078 ms; target build P99 10.64 ms, max 16.04 ms. The FAR target stays on GPU between cache changes, but the measured code still incurs synchronous ROI rebuild/transfer on cache misses. GPU telemetry during G2 showed memory P50 840 MiB including the desktop / P95 2,525 MiB / max 3,134 MiB and utilization P50 6% / P95 21% / max 69%. Component CPU was P50 27%, P95 31%, max 35% of one logical CPU according to pidstat; peak RSS 469 MiB. These are one laptop/run observations.

Service time stayed below 50 ms for all G0/G2 matches and all but one G1 match, and output stayed near 100 Hz. However, profile callback intervals had P95 around 60 ms, and the experiment did not record a precise steady-clock input-to-match-to-ESKF end-to-end latency for every event. Therefore this supports no sustained service-time overload or mailbox loss for G0/G2, but it is insufficient for a production real-time sign-off. CUDA Deskew and G2 shared the GPU; the telemetry does not isolate their contention.

## Artifacts

- G0 MCAP: `replays/G0_first_lap_live_20261205/ros_outputs/loop8_first_lap/loop8_first_lap_0.mcap`
- G1 partial failure MCAP and `FIRST_FAILURE.md`: `replays/G1_small_gicp_omp4_first_lap_live_20261205/`
- G2 MCAP: `replays/G2_far_cuda_gicp_first_lap_live_20261205/ros_outputs/loop8_first_lap/loop8_first_lap_0.mcap`
- Parsed per-topic tables and summaries: `analysis/G0_first_lap_live/`, `analysis/G1_small_gicp_omp4_first_lap_live_20261205/`, `analysis/G2_first_lap_live/`
- Header-paired G0/G2 comparisons: `analysis/candidate_comparison/`
- Plot generator: `research/i10p2/plot_first_lap.py`

These results are first-lap candidate screening, not production qualification.
