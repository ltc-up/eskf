# FA8 — fixed-map spatial bias predictability limit

FA8 rechecked the full SIM-1 scan-header NDT archive and its raw innovation identity, audited the historical repeated-route pair statistics, performed leave-one-lap prediction, separated same-route spatial repeatability from operating-condition associations, and revisited raw-map versus 0.8 m ROI local surface support. The full tables, plots, manifests, and qualification records are in the external FA8 archive linked from the research index.

## Result

The cross-lap NDT lateral error is highly repeatable at the same route phase, and a leave-one-lap model indexed by ground-truth arc length predicts much of the same-route error. Random-location and phase-shift controls do not show that association. This establishes a route-conditioned prediction ceiling for this deterministic simulation; it does not establish that the map causes the error, nor does it provide a deployable correction. Space and motion variables remain strongly confounded, and the estimated-pose route index is noisy and branch-ambiguous.

The raw map and the frozen ROI are two expressions of the same map. Their local plane comparison has low all-Source coverage, so small surface differences on the compatible subset cannot certify absolute map accuracy or explain unsupported geometry. The full-run archive has fitness and score as duplicate fields and lacks the correspondence and direction-curvature detail needed to calibrate pose uncertainty.

The same-event Kistler `vy` removal was not qualified. The research-only velocity-axis hook compiled, but replay attempts did not initialize under the recorded simulated-clock/startup contract. The earlier NM8 mirrored control is not an FA8 axis ablation, and the historical K1/K2/K3 gain-row masks are not equivalent to removing the `vy` measurement.

## Follow-up: deterministic short replay

The initial replay attempts remain excluded. A subsequent [runner repair](FA8_REPLAY_RUNNER_REPAIR.md) clipped the source bag on both sides of initialization and qualified three independent 5 s warmup plus 2 s post-init SIM-0 runs. The FA8 10 s continuation passed for LiDAR-active M-C/M-D/M-E and no-LiDAR M-C/M-E. No-LiDAR M-D completed input delivery but failed the frozen whole-trace repeatability gate and remains `NOT_RUN`. The available segment is nearly stationary; it does not settle the independent high-speed bend or `vy` contribution questions.

## Decision

Do not promote an online map correction, matcher change, or uncertainty covariance from these results. The next discriminating dataset should vary speed and lateral path at the same physical route segments and include scan-time/synchronization evidence plus an independent static geometric reference. Keep the Kistler `vy` channel unchanged until a same-event, from-initialization axis ablation passes replay qualification.

Reproduce the analysis with the scripts in [`fa8`](../../research/adaptive_ndt_20261210/fa8/README.md). The external archive records frozen inputs, result tables, plots, qualification status, and SHA256 manifest.
