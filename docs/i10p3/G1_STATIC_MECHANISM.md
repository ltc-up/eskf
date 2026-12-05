# I10-P3 E3: G1 static failure mechanism, evidence before fixed replay

Data: I10-P2 archived G0/G1 first-lap MCAP, their parsed observation/odometry/diagnostic CSV, and `research/i10p3/analyze_static_drift.py`. Bag offset uses origin `1791995938856317251` ns. The fixed static mask is 280–450 s: both runs have 42,499 Kistler raw zero vx/vy packets, 42,500 four-wheel zero packets and 1,700 Kistler status packets. In all status packets `stst=1`. This establishes raw reported zero, but *not* a valid Kistler measurement. G0 low estimated speed is supporting evidence, not the mask definition.

`src/adapters/velocity_adapter.cpp::checkedOptical()` accepts only status zero; `src/eskf_node.cpp::onKistler()` records `STATUS_INVALID` otherwise. Sampled ESKF diagnostics in 280–450 s show Kistler `STATUS_INVALID` in every sample (1,700), Wheel and Wheel-vx `ACCEPT` in every sample. `src/manager/velocity_input_manager.cpp` therefore uses Wheel longitudinal vx=0, not Kistler vx/vy; the lateral zero-speed component is unobserved directly. This is an input-contract finding, not proof of a velocity-fusion bug. B3 Kistler-R reduction is ineligible for this static window.

The retained G1 live front-end profiler closes the matcher side of the static-window count: 280–300 s had 392 `OPTIMIZER_CONVERGED` and 8 `NOT_CONVERGED_OR_INVALID`; 300–410 s had 2069 and 129; 410–450 s had 650 and 150. The ESKF accepted 392, 2066 and 628 of these respective windows, rejecting the remaining valid-looking poses via physical/reference gates. In 450–470 s only 162 of 400 matches reported optimizer convergence; 164 were not converged/invalid and 74 had no correspondences. Convergence is a local optimizer outcome, not global correctness.

I10-P2 `FIRST_FAILURE.md` records G1 registration position >0.5 m from G0 at 289.188 s (0.653 m), ESKF output >0.5 m at 418.646 s, >1 m at 426.314 s, LOST at 459.390 s, NO_CORRESPONDENCES at 466.343 s and TARGET_TOO_SMALL (114 ROI points) at 470.643 s. The order supports a front-end split followed by a slower backend/Seed/ROI feedback failure. It does not establish an independent globally correct branch.

| Window (s) | G1 net online odometry displacement map XYZ (m) | G1 online LiDAR accepted / invalid / physical / reference | Sum of accepted Header Joseph position corrections XYZ (m) |
|---|---:|---:|---:|
| 280–300 | +0.0015, +0.0413, −0.0151 | 392 / 8 / 0 / 0 | −0.223, +1.664, +0.036 |
| 300–410 | −0.0564, +0.0593, −0.0911 | 2066 / 129 / 3 / 0 | −0.346, +2.201, +0.035 |
| 410–450 | +0.286, +0.864, −1.283 | 628 / 150 / 17 / 5 | +5.604, −37.681, +1.541 |
| 450–470 | −19.965, +151.828, −11.337 | 83 / 238 / 61 / 18 | +1.380, −9.956, +0.627 |

The G1 410–450 s accepted XY innovation magnitude P50/P95/max was 0.860/1.229/1.771 m, actual NIS 3.67/11.25/21.93 and Header Joseph XY correction magnitude 0.0648/0.1051/0.2145 m. Such observations fit inside the 5 m physical gate and 22.457744 fixed-reference NIS gate; the gate tests individual raw innovation against predicted uncertainty, not a persistent branch bias. Accepted Y innovations had the same sign as the preceding accepted observation 99.7% of the time in this window. Normal G0 also had 99.1% adjacent same-sign accepted Y innovations in 410–450 s, so sign persistence alone is not discriminating; a short-run detector needs an independently tested signal before implementation.

The 628 accepted online G1 LiDAR updates in 410–450 s also had summed linearized `K·r` corrections to velocity `[+3.38, −23.79, +0.98]` m/s, attitude `[-0.0808, +0.0008, −0.0006]` rad, gyro bias `[+0.00167, −0.00002, +0.00003]` rad/s and accel bias `[−0.00079, +0.22927, +0.01824]` m/s². These are sums of *per-event corrections*, not net changes in the corresponding states; repeated small corrections can be canceled by subsequent propagation, velocity updates and Replay. Their existence confirms the 15D cross-gain distributes LiDAR information beyond position.

**Accounting limitation:** the table uses emitted online event diagnostics. `DelayedReplay` can revise suffix ACCEPT/REJECT and posteriors after a late event. Summing online Joseph corrections is not a committed-history decomposition of `Δp_total`, and the difference between summed correction and net odometry cannot be assigned solely to propagation. The newly added core decision revision test demonstrates this boundary. A full per-event committed-state decomposition, including Wheel cross-covariance position correction and IMU propagation, requires replay trace reconciliation. Do not infer from these sums that LiDAR alone caused the final 151 m drift.

Source-supported interpretation: small_gicp output first diverged; ESKF accepted many individually plausible, progressively biased pose observations and applied nonzero position/velocity/attitude/bias corrections through the 15D gain. Lateral Wheel zero speed did not constrain the drift. The corrected ESKF state was then used as next-frame Seed while ROI center followed it; eventually correspondences and map support were lost. Whether the first G1 match was wrong globally, and the exact partition of later displacement, remain unproven without independent reference and committed replay accounting.

## E3 state-probe reconstruction (G0 vs G1, 270–470 s)

Two fresh replays of the archived first-lap input with the state probe enabled — `R-G0_state_probe` (NDT, to sim 484.7 s) and `R-G1_state_probe` (small_gicp, to sim 485.0 s) — use the same binary, config, original initialization and Header windows as the earlier runs. `state_trace.csv` is written at 5 Hz with the full 15x15 covariance; `event_trace.csv` and parsed `lidar_observation.csv` give per-event innovations, NIS, gate decisions and gains; `analyze_g1_state.py` adds the gravity-compensated horizontal acceleration from the source Bosch IMU.

**Correction to an earlier draft.** An initial estimate of a 0.57 m/s² static gravity leak was wrong because it ignored the installed IMU extrinsic. `extrinsics.imu_bosch` is `[1.465, 0.172, 0.0403, 0, 0, 1, 0]`; the quaternion (x,y,z,w) = (0,0,1,0) is a 180° rotation about body z, so Bosch accelerations enter the ESKF body frame as (−x,−y,z). With the correct rotation the static horizontal leak is only 0.013–0.056 m/s². The 0.74–1.27 m/s² leak appears only after G1's roll estimate degrades at 416 s.

### A real platform pitch event at 412–414 s

The source Bosch IMU is byte-identical in the G0 and G1 bags (same recording). In 412–414 s the body-x specific force steps from +0.244 to −0.085 m/s² (Δ0.329 m/s², g·sin 1.8°) while the raw per-sample variance spikes (std 0.232/0.191/0.400) and gyro-y averages 0.0166 rad/s over the window. The integrated gyro-y angle is 0.033 rad = 1.9°, matching the specific-force change: the vehicle physically pitched about **1.8–1.9°** (front down) over ~2 s. Raw accel-y is unchanged (−0.009), so there is **no physical roll change**. Both frontends track the pitch (G0/G1 pitch 2.35° → 0.56°), confirming the event is real, not a matcher artifact.

### G1-specific failure begins after the real pitch event

After the pitch change, small_gicp's roll solution degrades on the same scans while NDT's stays at −2.50° ± 0.05°. G1 match roll reaches −6.7° ± 2.5° at 416 s, −8.9° at 417 s and −10.3° at 426 s, with 3–7 invalid registrations per second; its position and yaw remain near the G0 branch. The ESKF roll follows: −2.17° (410), −2.42 (416), −7.16 (418), −7.83 (426), −9.10 (450), −12.53 (470). G0 roll stays −2.1…−2.7° throughout.

Baseline-relative onset (each group's own 280–410 s mean subtracted, 0.15 s pairing):

| Quantity | G0 vs G1 onset |
|---|---|
| roll deviation >1° | 416.5 s |
| lateral velocity deviation >0.5 m/s | 417.3 s |
| lateral position deviation >0.2 m | 417.9 s |
| roll deviation >3° | 417.5 s |
| lateral position deviation >1 m | 426.4 s |

Before 412 s the two filters differ only by sub-meter matching offsets inherited from initialization (0.2–0.4 m position, ≤0.95° roll, ~0.1 m/s velocity); their drift rates are zero in both. The observable state divergence therefore starts at the 412–414 s physical pitch event: **attitude (roll) is the first state to become anomalous, ~0.6 s before lateral velocity and ~1 s before position.** Filter bias changes come much later: ba_y differs by only 0.03 by 426 s, 0.16 by 450 s and 0.21 by 470 s.

### Gravity-compensated horizontal acceleration and drift closure

`a_w = R · (a_bosch_raw ⊖ ba) + g` per IMU sample, using the correct 180° extrinsic and the state trace roll/pitch (world horizontal components):

| Window (s) | a_w horizontal mean (m/s²) | G1 state dv/dt fit (m/s²) | G0 dv/dt fit |
|---|---:|---:|---:|
| 280–300 | +0.015, −0.054 (norm 0.056) | ≈0 | ≈0 |
| 300–410 | ≈0.013 | ≈0 | ≈0 |
| 410–415 | ≈0.054 | 0.001, −0.005 | −0.001, 0.014 |
| 415–420 | +0.533 (y) | −0.051, +0.366 | ≈0.01 |
| 420–450 | +0.740 (y) | +0.001, −0.004 (net) | ≈0 |
| 450–470 | +1.273 (y) | −0.137, +1.048 | ≈0 |

The 415–420 s leak (+0.533 m/s²) matches the observed velocity slope +0.366 m/s² well; the 450–470 s leak (+1.273) matches +1.048. In 420–450 s LiDAR position updates still damp the velocity enough that the net slope is ≈0 while the system accumulates a lateral offset; once updates collapse, the full leak acts. Decomposition of the 420–450 s horizontal residual (0.747 m/s²): with ba set to zero it is 1.031 m/s², and with the pre-event (280 s) attitude substituted it is 0.380 m/s². **Attitude error is the primary source and accelerometer bias the secondary one**; the 180° extrinsic makes roll error leak into the ESKF +y (body lateral) axis, which is exactly the observed drift direction. Averaged static leak before 412 s (0.013–0.056 m/s², equivalent tilt 0.08–0.33°) is too small to produce the meter-level online drift by itself over 280–410 s, consistent with both groups' flat 130 s.

### Sensors, gates and the Wheel constraint

Wheel: 250 Hz, **all events ACCEPT in both groups** (27,500 in 300–410, 7,500 in 420–450). The Wheel body-x residual is tiny (mean |r| 0.0013–0.0035 m/s, p95 ≤0.0067), and the body longitudinal velocity stays ≤0.006 m/s throughout, including while the body lateral velocity grows to 1.20 m/s (420–450) and 8.15 m/s (450–470) and body z to 2.93 m/s. This confirms the Wheel model, Jacobian and transform act exactly as designed — and that a longitudinal-only zero constraint **cannot** bound lateral/vertical drift. The model observes body x only (`H_v = Rᵀ.row(0)`), so no lateral information exists in it.

LiDAR acceptance collapses as mismatch grows:

| Window | accepted / received | invalid | physical gate | reference gate | NIS p95 |
|---|---:|---:|---:|---:|---:|
| 300–410 | 2066 / 2198 (94%) | 129 | 3 | 0 | 0.26 |
| 410–415 | 92 / 100 | 5 | 2 | 1 | 0.64 |
| 415–420 | 77 / 100 (77%) | 13 | 9 | 0 | 15.9 |
| 420–450 | 459 / 600 (77%) | 132 | 6 | 3 | 10.2 |
| 450–470 | 83 / 400 (21%) | 238 | 61 | 18 | 16.2 |

NIS rises from ~0.3 to 10–16 while most observations still pass the 22.46 gate — the filter's own predicted covariance grows enough to admit the bad branch. After 450 s the front end also loses registrations outright.

### Information routing through the cross-covariance

Mean gains for accepted G1 updates: K(v_from_p) diag ≈ (0.005, 0.047, 0.045); K(v_from_att) y-from-roll ≈ −0.465; K(att_from_att) ≈ 0.07 per event; K(ba_from_att) ≈ 0.0042; K(bg_from_att) ≈ −0.0014. Cross-correlations v–θ are only 0.06–0.08 and v–ba_y ≈ −0.12 in the static phase, but reach 0.33–0.40 at 460–470 s as the leak saturates the velocity state. So LiDAR position **does** continuously feed velocity/attitude/bias through the 15D cross-covariance — the mechanism works in G0 as well — but in G1 it feeds a corrupted attitude measurement into the same cross terms, coherently reinforcing the wrong branch. The direction of correction follows the measurement sign (99.7% adjacent same-sign Y innovations, vs 99.1% in normal G0), so sign persistence alone cannot distinguish them.

### B1 attitude-only closure: the 280–300 s 16.7 m displacement

`R-G1_B1_attitude_only` enables only the LiDAR rotation rows. Because the full-6D `physicalGate` and `fixed_reference_gate` run **before** the projection, the first `PHYSICAL_GATE` fires at **289.74 s**; from 290 s onward essentially every LiDAR event is rejected by the physical gate (≈190 per 10 s), with INVALID_NIS rising to 156 per 10 s by 460 s. Attitude-only therefore never becomes a working attitude observer once the full-6D position residual exceeds 5 m — it degenerates into a free IMU run, which is the direct answer to why "keep attitude" cannot save B1.

Closure of the B1 odometry on 280–300 s: p0→p1 displacement (+2.2295, −16.6091) m, |16.758| m; quadratic fit a = (+0.0086, −0.0650) m/s², v0_fit = (+0.0277, −0.2007) m/s, v0 state = (+0.0034, −0.1339), v1 state = (−0.0015, −1.5170) m/s. The fitted acceleration magnitude 0.0656 m/s² equals the measured static gravity-leak horizontal component 0.056 m/s² in direction and magnitude (equivalent tilt 0.383° vs 0.33°), and ½·0.065·20² = 13.1 m plus an initial 0.2 m/s × 20 s ≈ 4 m closes the 16.7 m displacement. This is the quantitative closure: **a static attitude bias of ~0.3–0.4° leaks gravity into horizontal acceleration and produces the entire B1 displacement with zero LiDAR correction.**

A dedicated `R-G1_b1_state_probe` replay (full state trace) reproduces this closure bit-for-bit, so the result is not a single-run artifact. It also shows the free-IMU signature directly: from 289.74 s on, no LiDAR event updates the state, so `ba` stays frozen at [0.158, 0.173, −0.019] m/s², roll/pitch stay at −1.6°/2.3° (propagated only), and the covariance diverges without bound — σ_v_y grows 0.13 → 1.24 (300 s) → 34.4 (410 s) → 65.5 m/s (470 s), σ_roll 0.27° → 1.06° (300 s) → 6.3° (470 s) — while the mean velocity accelerates to v_y = −25 m/s and position to y = −2119 m. That is the definitive demonstration that attitude-only LiDAR is not a fallback attitude observer here: it is a no-observation run whose drift is set entirely by the static tilt/bias propagation error.

### The seven questions

1. **What becomes anomalous first?** Attitude (roll), not position or velocity: G1 roll deviation exceeds 1° at 416.5 s, lateral velocity at 417.3 s and lateral position at 417.9 s. Its onset coincides with the corrupted small_gicp roll that follows the real 412–414 s pitch event — before the sustained anomalous LiDAR innovation (NIS p95 jumps to 15.9 in 415–420 s). Bias is last.
2. **Does the Wheel longitudinal zero constraint hold?** Yes, exactly and stably: body vx ≤0.006 m/s, Wheel residual ≤0.007 m/s, all Wheel events accepted. The model, Jacobian and transform are correct. But it observes body x only, so lateral velocity grows unopposed to 1.2 m/s (420–450) and 8.2 m/s (450–470), and vertical to 2.9 m/s; there is no lateral/vertical Wheel information.
3. **Is the sustained horizontal acceleration explained?** Yes. Before 412 s the real leak is only 0.013–0.056 m/s². After G1's roll error, `a_w` horizontal rises to +0.53 (415–420), +0.74 (420–450) and +1.27 m/s² (450–470), matching the observed velocity slopes (+0.37, ≈0 net until updates collapse, +1.05). The leak is dominated by attitude error (decomposition: 0.747 net; 1.031 with ba=0; 0.380 with pre-event attitude), with accelerometer bias secondary, and its magnitude is sufficient to explain the displacement.
4. **Does LiDAR feed velocity/attitude/bias through cross-covariance?** Yes: per-event gains K(v_from_att), K(ba_from_att), K(bg_from_att) are nonzero and the summed 410–450 s corrections were velocity (+3.38,−23.79,+0.98) m/s, attitude 0.08 rad, ba_y +0.229 m/s². In G0 the same routing damps the true 0.056 m/s² residual and keeps the state flat; in G1 it injects the corrupted roll branch. The difference is the *measurement*, not the gain structure — G0 and G1 gains are of the same form; G1's attitude input is wrong by 4–7°.
5. **After 450 s, what causes rapid divergence?** All three: accumulated erroneous velocity/attitude/bias (v_y 1.5→20.9 m/s, roll −9→−12.5°), restart of motion (the vehicle pulls away, so body-lateral leak integrates into a large world displacement), and gating/front-end feedback (accepted rate 77%→21%, 61 physical + 18 reference rejections, INVALID 238/400, correspondences and ROI collapsing at 466–471 s). The dominant term is the accumulated attitude→gravity leak acting on the now-moving platform, with gating collapse preventing any correction.
6. **Why does G0 stay stable, and what is the earliest observable difference?** G0's NDT roll remains −2.50° ± 0.05° through the same physical pitch event; its leak stays ≤0.056 m/s² and LiDAR updates cancel it, keeping dv/dt ≈0 and displacement sub-meter over 130 s. The earliest observable difference is the frontend roll solution immediately after 412–414 s: G1 match roll diverges at 416 s and filter roll at 416.5 s, ~0.6 s before velocity and ~1 s before position. Before that, only sub-meter initialization/matching offsets exist.
7. **What does B1 lose, and why doesn't attitude observation help?** Removing the LiDAR position rows removes the direct position correction and cross-covariance corrections to velocity, attitude and bias that the position residual would have carried. In practice B1 loses everything: the unprojected 6D physical/reference gates still test the discarded position rows, so after 289.74 s every observation is rejected and no rotation update occurs at all. Attitude observation therefore cannot prevent drift even in principle for this implementation, and even if it were not gated, roll-only observation cannot correct the lateral position/velocity branch that the gravity leak drives.

### Scope and accounting caveat

These are online replay traces, not a committed-history decomposition: DelayedReplay may revise suffix decisions after late events, and summed per-event corrections are not net state changes. The gravity-leak closure uses state attitude/bias, so it isolates the propagation mechanism, but the split between "propagation error" and "front-end bias accepted by the filter" is established only at the window level, not per event. G0/G1 initialization offsets mean "same state" is never exact; onsets use each group's own 280–410 s baseline.
