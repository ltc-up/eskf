# I10-P2 fixed-input GICP benchmark and convergence-domain screening

## Corpus and interpretation

The benchmark used the same 899 real Loop8 Deskewed scans, map ROI generation and map `map_1224.pcd` (SHA-256 `976af9e2ffc3ba28fa6741e56b93d209988952b64674c7572a22caa8714d4828`). Each scan was delivered with the closest production-EKF pose from an offline frozen manifest; its nearest-Header difference is only a few milliseconds. This is a repeatable frontend workload, not the candidate's live ESKF Seed and not a ground-truth pose. The 899 inputs were acknowledged by exact scan Header from the atomic match output; completed runs contain 899 unique profiler rows and zero frontend queue drops. Early incomplete retries and their logs are retained separately and excluded from these tables.

The fixed-input runs answer compute and sensitivity questions only. Registration objective values have different meanings: CUDA-NDT's PCL fitness, small_gicp's Mahalanobis objective and FAR's residual statistic are not cross-backend accuracy scores. Converged means the optimizer reports convergence; it does not establish the correct global branch.

## small_gicp thread sweep

| Configuration | Valid / 899 | Match P50 / P95 / P99 / max (ms) | >50 ms | Target cache hits | CPU P50 / P95 / max (%) | RSS P95 / max (MiB) |
|---|---:|---:|---:|---:|---:|---:|
| OMP1 | 790 | 5.76 / 33.45 / 98.07 / 122.49 | 2.45% | 877/899 | 29 / 51 / 67 | 311 / 313 |
| OMP4 | 790 | 1.98 / 10.77 / 27.78 / 31.77 | 0% | 877/899 | not captured | not captured |
| OMP8 | 790 | 1.34 / 6.24 / 19.06 / 24.54 | 0% | 877/899 | 35 / 84 / 294 | 381 / 388 |
| OMP12 | 790 | 0.99 / 6.56 / 13.23 / 16.61 | 0% | 877/899 | 21 / 124 / 196 | 427 / 430 |
| TBB4 | 790 | 1.88 / 11.51 / 25.69 / 34.98 | 0% | 877/899 | 34 / 71 / 95 | 308 / 309 |
| TBB8 | 790 | 1.87 / 9.23 / 16.86 / 19.47 | 0% | 877/899 | 47 / 104 / 271 | 314 / 314 |

All configurations converged on the same 790 frames and produced bit-identical transforms on those valid frames (relative to OMP4, max XY and yaw difference 0). Thread count therefore changed service time but did not improve this corpus's 109-frame nonconvergence set (12.1%). OMP12 has the lowest observed tail and maximum on this laptop; TBB8 has a better P99 than OMP8 with a lower sampled CPU/RSS than OMP8/OMP12. Treat these as machine- and workload-specific measurements, not a universal optimum. OMP12 is the fixed-input long-tail choice; OMP4 remains the live closed-loop candidate already tested and failed, and this offline sweep does not establish a reason to rerun a lap with another thread count because the valid registration outputs are unchanged.

Target covariance and KD-tree preparation dominate cache misses: OMP4 target build max 29.62 ms, target covariance max 25.05 ms, tree max 4.35 ms; OMP12 corresponding maxima were 15.74, 11.83 and 2.7 ms (rounded from profiler rows). OMP1 also showed covariance P99 81.62 ms / max 106.14 ms and target build P99 90.71 / max 119.95 ms. OMP8 reduced these to 13.06 / 18.27 ms and 16.51 / 22.65 ms. OMP12 reduced them to 8.85 / 11.83 ms and 11.57 / 15.74 ms. The 877/899 target cache hit rate means only 22 target rebuild events occurred; rebuilding the fixed-map target is the primary measured long-tail source at low thread count.

## CUDA-NDT and FAR CUDA-GICP on frozen scans

| Frontend | Valid / 899 | Match P50 / P95 / P99 / max (ms) | Target cache hits | H2D P50 / P95 / P99 (ms) | GPU elapsed P50 / P95 / P99 (ms) |
|---|---:|---:|---:|---:|---:|
| G0 CUDA-NDT | 898 | 1.20 / 3.77 / 4.86 / 5.09 | n/a | n/a | n/a |
| G2 FAR CUDA-GICP | 811 | 3.30 / 6.77 / 14.47 / 38.16 | 877/899 | 0.10 / 0.40 / 0.95 | 2.78 / 6.00 / 6.82 |

FAR had 88 `MAX_ITERATIONS` frames (9.8%) and one invalid rigid seed. GPU target cache misses still synchronously rebuild and transfer the ROI; the CPU LocalMapManager cache being asynchronous does not make this GPU rebuild asynchronous. The fixed benchmark's G2 P99 is about 3x G0, so it does not demonstrate an end-to-end latency improvement. In the live first-lap run the same direction held: G2 match P95/P99/max were 7.56/14.60/22.40 ms versus G0 3.95/5.19/7.62 ms. G2 remained below 50 ms in those recorded matches, but no production real-time qualification follows from this single run.

CUDA Deskew and G2 share a GPU. GPU event elapsed time is not complete frontend latency; H2D, CPU preparation, synchronization, executor scheduling and shared-device contention must be included. Live telemetry is reported in `FIRST_LAP_RESULTS.md`.

## Convergence-domain status

The selected frozen manifest provides a production-EKF offline Seed only. This phase did not save a paired real Deskewed scan at the G1 live-drift event, so it could not replay the actual drifted candidate ESKF Seed through G0/G1/G2. The requested controlled body-frame translation/yaw perturbation grid was also not run. Consequently there is no measured evidence that either GICP frontend escapes a wrong local basin, tolerates a specified initial-error radius, or recovers from a historical wrong branch. The G1 live run did produce an actual failure and shows why this question matters, but it cannot isolate the registration basin without the corresponding frozen scan/Seed pair and an independent reference.

## Reproduction and artifacts

Configurations are in `research/i10p2/config/G1_small_gicp_*.yaml`, `G0_cuda_ndt.yaml` and `G2_far_cuda_gicp.yaml`. `research/i10p2/benchmark/run_fixed_frontend.sh` launches the external overlay frontend and exact-Header-acknowledged frozen scan publisher. The raw frozen scans remain in the existing analyzer archive; no raw bag or map was copied. Benchmark outputs and full profiler/pidstat logs are under `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_i10p2_gicp_validation_2026-12-05/benchmarks/`.

The retained complete run directories are `G0_frozen_loop8_899`, `G1_frozen_loop8_retry04`, `G1_OMP1`, `G1_OMP8`, `G1_OMP12`, `G1_TBB4`, `G1_TBB8`, and `G2_frozen_loop8_retry06`. Earlier incomplete attempts remain in the archive with their incomplete markers and are excluded above.
