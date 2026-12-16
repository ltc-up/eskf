# FA10 negative and unresolved results

- The FA9 785-frame Map-A/B manifest is complete, but strict qualification is not: 480 valid pairs remain, while 305 Map-B records are unsupported, zero-iteration, empty-ROI, nonconverged or identity-mismatched. Do not quote the paired subset as 785-frame route performance.
- The static Map-B improvement is not an independent physical map validation. Map-B and GT share SIM-0 generation/extrinsic assumptions; correlated errors can make their agreement optimistic.
- The first ESKF update equations are reproduced. This establishes the immediate archived frontier change, not the whole later 39.35 cm endpoint.
- Production EKF per-observation acceptance counters are not in the archive and warnings are throttled; the exact number accepted/rejected cannot be inferred from the few warning lines. The unchanged odometry trace supports no material NDT correction but is not a per-message audit.
- The newly requested production no-LiDAR 15-second control did not pass runner endpoint discovery and therefore never began playback. Its status is NOT RUN.
- The Map-B ESKF sequence replay, same-R map-arm filter replay, Map-A-rigid transform fit/rematch, Map-B-INS independent build, second independent build/validation lap, and Map-C/FAR-LIO are NOT RUN. No production map replacement follows from the present evidence.
- PCL `min_b` does not shift the world voxel phase. The historical custom-floor phase attribution is unsupported unless the archived custom implementation is independently compared point-by-point.
