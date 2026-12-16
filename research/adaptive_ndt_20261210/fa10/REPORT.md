# FA10 results: map consistency × backend update attribution

## Map A/B result

The 15-frame static sequence has 15 unique scan Headers and paired valid Map-A/Map-B outputs. The archived observation ID field is non-unique, so pairing uses exact Source/scan Header, not that field. At the first LiDAR scan, the frozen Source Header is 120 ns before the pose Header.

At observation 41, Map-A has XY error 0.3757 m (signed lateral +0.1896 m, signed longitudinal +0.3244 m); Map-B has XY error 0.02107 m (lateral +0.00310 m, longitudinal +0.02084 m). Across the 15 static frames, median absolute XY error is 0.3757 m for Map-A and 0.0150 m for Map-B; median absolute lateral error is 0.1970 m versus 0.00365 m. This is a strong, same-input map-associated effect for this static segment. It does not establish Map-B as an independent physical truth because it is SIM-0-derived and shares the simulation coordinate/measurement contract.

## ESKF first LiDAR event

The accepted event trace records observation 41 at the same pose Header. The frontier immediately before the event is 8.56 ms earlier. The event is accepted and replayed. Logged XYZ frontier change is `[-0.20518,+0.21789,-0.22701] m`, with XY magnitude 0.29929 m. The event’s innovation is `[-0.25828,+0.27118,-0.23737] m` plus small attitude components.

Independent matrix reconstruction across 1,984 accepted/replayed LiDAR events gives max `|K_recomputed-K_logged| = 2.67e-15` and exact S agreement at archived precision. First-event position prior variances are `[1.00710,1.00909,6.67254] m²`, position R diagonal is `[0.25,0.25,0.25] m²`, and diagonal position gains are `[0.80034,0.80066,0.96362]`. Recomputed `K·innovation` differs from logged frontier XYZ displacement by 0.000060 m. Joseph-updated first three covariance diagonals are `[0.20060,0.20021,0.24146] m²` and the full covariance remains positive definite. Thus the ~30 cm immediate frontier movement is explained by the recorded measurement and gain; no gain-equation defect is indicated.

The first ten accepted observations show position gain diagonals falling from roughly 0.80/0.80/0.96 to 0.10/0.10/0.29. The first frontier correction is far larger than later per-event corrections. This explains the immediate large update but does not by itself explain the later 39.35 cm published endpoint; that endpoint includes later observations, replay, output reference conversion and accumulated state evolution.

With the first Map-B pose substituted into the exact first-event residual while freezing the Map-A prior `P,H,R,K`, the translation-only hypothetical innovation becomes `[-0.00744,+0.01820,-0.21831] m`; NIS changes from 0.11991 to 0.00849. The same gain predicts a 0.2852 m difference in XY state increment between map arms. This is a linear, fixed-prior counterfactual, not a Map-B filter replay or closed-loop result.

## Production EKF observation consumption

Source audit confirms `/localization/ndt_pose` subscription is created unconditionally. `callbackNDT` validates and rescales covariance, then queues only when `use_ndt` is enabled. The timer consumes the queue only after activation, runs delay selection and a Mahalanobis gate, then updates with a 3D `[x,y,yaw]` measurement and smoothed covariance. In the production short-window run the first NDT Header/observation ID match observation 41; callback logs show NDT enabled, while repeated logged gate distances greatly exceed configured threshold 10,000. The 1,001-row post-init odometry trace has exactly zero x/y range at recorded precision, consistent with no accepted NDT correction in that run. Because warnings are throttled and no per-observation production acceptance trace exists, exact accepted/rejected counts per pose are not recoverable. AHRS raw callbacks occurred but AHRS output was zero; production EKF consumes converted INS twist and does not depend on the AHRS output topic for the observed NDT path.

One attempted no-LiDAR control was stopped by runner subscription qualification and is retained as NOT RUN; a copied runner config omitted an endpoint and was corrected, but the second attempt still timed out on endpoint discovery. No manual replay or further retry was made. Existing static production run remains the evidence source; the no-LiDAR production differential is not newly measured here.

## FA9 qualification correction

The formal preceding-lap comparison uses `full_probe_mapA.json` and `preceding_lap_pcl_probe/results.json`. Its 785-row manifest has unique labels, Headers and observation IDs; both arms contain exactly 785 results, have matching Source counts and seeds, and all 785 pass status, iteration and support qualification. The earlier in-turn 480/785 count used `full_probe_results.json`, a different diagnostic probe set, and is withdrawn from the formal comparison. The corrected summarizer recomputes the formal pairing with signed gain defined as `abs(MapA error)-abs(MapB error)`. Formal paired medians: signed lateral absolute-error gain +0.0630 m, XY absolute-error gain +0.1756 m. The static 15-frame sequence is complete.

PCL 1.14 VoxelGrid computes `min_b=floor(min/leaf)` and indexes each point as `floor(point/leaf)-min_b`; this is an internal index offset and preserves the zero-origin world lattice. Therefore the old claim that `min_b` itself caused a world-grid phase difference is unsupported. A complete rerun of historical custom-floor maps was not done.

## Cross-validation decision

Measured: Map-A’s first static NDT observation is strongly biased relative to the recorded same-Header GT, and Map-B substantially reduces the static segment error. Measured/math-recomputed: ESKF accepted the Map-A event and its K/innovation explain the immediate 29.9 cm XY frontier correction. Measured but incomplete: production EKF received the pose path but its logged gate behavior and unchanged output indicate rejection/no material fusion.

Not established: full Map-B ESKF replay, exact production per-observation acceptance counts, robust map-to-map rigid transform trained only on independent non-test data, Map-A-rigid actual NDT run, and independent non-SIM map truth. The map is a major candidate cause for this static event; an ESKF implementation defect is not supported by the gain reconstruction. A later Map-B full trajectory/backend replay is required before claiming the 39 cm ESKF endpoint would disappear.
