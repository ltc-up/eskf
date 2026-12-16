# FA10 plan and frozen inputs

This phase combines the FA10 map-error decomposition with the added first-LiDAR/backend attribution. It reuses the FA9 Map-A/Map-B static and held-out records, FA8-R event/shadow matrix archive, and the qualified 15-second SIM-0 input. No production algorithm, default, Q/R, source bag, or map is changed; no 472-second playback is permitted.

1. Audit all 785 dynamic FA9 identities and every arm status; keep failures visible.
2. Re-evaluate the 15-frame static Map-A/B sequence at each scan Header.
3. Independently recompute ESKF K, S and Joseph covariance for all archived accepted LiDAR events, with special attention to observation 41.
4. Audit production EKF NDT callback, covariance handling, gate, timing and output; run a single short no-LiDAR control only through the qualified replay runner.
5. Compute the same-prior first-event Map-B translation-only counterfactual. Mark full Map-B/backend sequence replay and rigid-map application as NOT RUN unless existing qualified inputs/tools prove sufficient.

Frozen event: Header `1796629150368613120`, observation ID 41. GT is the existing same-Header `sim0_ground_truth_map_base.csv`; frozen Source header differs by 120 ns, and this identity delta is reported. Static frame labels are not joined by observation ID because its archived field is absent/non-unique; Header and source identity are used.

The 785-frame dynamic summary is descriptive only: Map-B has empty/unsupported/nonconverged frames. No intersection-only summary may be interpreted as full-coverage performance. Any diagnostic replay failing input/QoS/subscription qualification remains NOT RUN.
