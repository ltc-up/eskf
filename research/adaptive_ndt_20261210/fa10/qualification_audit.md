# FA10 qualification audit

| Check | Result | Evidence boundary |
|---|---|---|
| FA9 dynamic manifest/result identity | PASS identity; 785 rows per arm, unique labels/Headers/observation IDs | 305 rows fail strict pair qualification and remain visible |
| FA9 valid pair status | 480/785 | 163 Map-B zero support/iterations; 142 empty ROI and identity/convergence failures |
| Static Map-A/B identity | 15/15 qualified; unique Headers | observation_id field is absent/non-unique |
| ESKF event count | 1,984 accepted and replayed | FA8-R archive, not a new replay |
| K/S matrix reconstruction | PASS 1,984/1,984 | max K discrepancy 2.67e-15; S exact at saved precision |
| First event correction | PASS algebraic agreement | K·innovation vs frontier XYZ difference 0.060 mm |
| Production EKF init/short replay | PASS existing run | 10 s post-init, 1,001 odometry rows |
| Production EKF per-pose accepted count | INSUFFICIENT | throttle logs only; output unchanged at recorded precision |
| Production no-LiDAR short control | NOT RUN | qualified runner stopped at subscription discovery twice; no playback |
| Map-B ESKF full sequence | NOT RUN | only a frozen first-event linear counterfactual was computed |
| Map-A rigid alignment and actual rematched map | NOT RUN | no qualified independent transform estimate/registration archive available |

PCL VoxelGrid `min_b` is an internal index shift, not a world-lattice phase. The historical phase claim is therefore not supported by that variable alone.
