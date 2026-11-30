# I8-A3 short validation record

Date: 2026-11-30
Source baseline: `55cf481`; final code commit: `35b7f50`
Build: ROS 2 Jazzy, Release, isolated external checkout

## Tests

`test_core`, `test_adapters`, and `test_periodic_candidate` pass from both the
clean external-repository archive and the synchronized formal-workspace
package. The
Periodic suite has 21 cases, including raw Header Kistler/Wheel single-use,
late-history refusal and duplicate protection, epoch-aligned 100 Hz tick phase,
lever-arm turning compensation, NDT variance timing, physical identity and
gate/update-R independence. The initial run found an over-tight directional
clipping assertion (`1e-10` tolerance versus a measured `1.34e-8` residual);
the test tolerance was corrected to `2e-8` without changing the clipping code.

## Exact A reconstruction and six candidate modes

The run used the I7-G initial 15D seed and the first 10 seconds of the archived
causal event trace. It processed 4,690 input rows. The A reconstruction had
zero accept-flag and zero fusion-flag mismatches; maximum event-state error was
`5.73e-14 m` position and `3.96e-14 m/s` velocity. A, F5, periodic single-use,
FAR-reference repeated, bounded-information, and bounded-information plus raw
Header velocity were sampled at the same global epoch-aligned 100 Hz slots.

| Mode | Update attempts | Accepted | Replay/tick compute over 10 s | XY difference from A, P95 / max |
| --- | ---: | ---: | ---: | ---: |
| A | 2,691 physical observations | 2,691 | baseline event replay | 0 / 0 |
| F5 | 955 pose shares | 955 | 165.5 ms replay work | 4.6 mm / 5.0 cm |
| Periodic single-use | 779 virtual updates | 779 | 19.0 ms tick work | 3.4 cm / 3.7 cm |
| FAR-reference repeated | 1,543 virtual updates | 1,543 | 33.2 ms tick work | 3.9 cm / 19.6 cm |
| Bounded-information | 1,543 virtual updates | 1,543 | 32.4 ms tick work | 1.6 cm / 6.0 cm |
| Bounded + raw Header speed | 955 virtual LiDAR updates | 955 | 26.7 ms tick work | 1.6 cm / 6.1 cm |

Periodic tick timings include the isolated candidate's diagnostic record
construction (state corrections, covariance diagonals and update copies); they
are not pure filter-kernel timings and should be treated as upper bounds until
profiling separates math from audit-output overhead.

State-age P50/P95/max was `1.39/3.83/4.91 ms` for A/F5 and
`3.08/4.99/11.45 ms` for periodic modes. These are replay-frontier minus sample
time measurements, not ROS publication latency. The segment is near rest
(candidate base speed remained below `0.43 m/s`) and contains no Kistler
records. The raw-Header mode therefore exercised Wheel only; 66 late Wheel
Headers were explicitly returned as `VIRTUAL_HISTORY_REBUILD_REQUIRED` after a
periodic virtual tick, with no timestamp rewrite or hidden retry.

Candidate-to-A differences are not localization error. FAR-reference repeated
shows much larger divergence in this short segment; this alone does not decide
the method. The segment cannot establish high-speed smoothness, Kistler vy
behavior, absolute accuracy, cornering response or closed-loop NDT performance.

## Checkpoint limitation found

A 10-second probe from the nearest 1 Hz `TRACKING` checkpoint was rejected as
a comparison. Two delayed LiDAR events arrived after the checkpoint with
physical Headers 54.1 ms and 4.14 ms before the checkpoint state time
(their exact Header-to-checkpoint offsets are emitted in the causal trace).
The CSV checkpoint stores nominal 15D state and covariance, but not the
DelayedReplay event/snapshot history. A therefore reported two
`OUTSIDE_CHECKPOINT_HISTORY` results; max reconstruction errors were
`2.88 mm` and `1.34 mm/s`. This is evidence that the recorded state checkpoint
is incomplete for exact delayed replay. No candidate result from that window
is used in the comparison table.

## Reproduction

The command and three generated CSV outputs are recorded with this report in
the `i8a3_short_initial_seed` archive folder. The offline tool has a hard 120 s
limit and accepts `--modes` to restrict candidates. It outputs full 15D state
and 225 covariance elements at each slot, plus per-input/update R, P diagonal,
raw/applied innovation and NIS, state correction, physical Header/reuse,
cache drop/reject reason and compute time.

No ROS node, NDT closed-loop replay, or full Loop10/Loop44 was started.
