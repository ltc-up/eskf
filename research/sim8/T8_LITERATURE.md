# T8 — Literature extraction: multi-source observation credibility, robust adaptive fusion, and short-time state correction

Status: research note for SIM-8 (single 15-D error-state ESKF, NDT-OMP map→base_link pose at 10 Hz sim / 20 Hz car, Bosch IMU, Kistler optical velocity, wheel speeds, no online GT).
Retrieval date: 2026-12-09. All thresholds and formulas below are quoted from the paper text or from the actual repository code; anything inferred or unverified is flagged explicitly (Section 7).

Repositories and papers were kept off the system disk: FAR-LIO was cloned to `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/lit/FAR-LIO/`, the Lee full text to `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/lit/lee2024/`. The production checkout `/home/ltc/flyagle/auto-eagle` was not touched.

---

## 1. Verified bibliographic data

### 1.1 Lee et al. (primary paper)

- Title: *Enhancing State Estimator for Autonomous Racing: Leveraging Multi-Modal System and Managing Computing Resources*
- Authors: Daegyu Lee, Hyunwoo Nam, Chanhoe Ryu, Sungwon Nah, Seongwoo Moon, D. Hyunchul Shim (KAIST; corresponding author D. Hyunchul Shim).
- Venue: IEEE Transactions on Intelligent Vehicles, vol. 11, no. 12, pp. 1341–1354, December 2026.
- DOI: 10.1109/TIV.2024.3366153 (Crossref: created 2024-02-15, i.e. early-access; `published-print` 2026-12).
- Preprint used for full text: arXiv:2308.07173v3, submitted 2023-08-14, v3 dated 2024-02-13.
- Verification: Crossref API record (`lit/crossref.json`) and arXiv API metadata (`lit/arxiv_meta.xml`). IEEE Xplore PDF was NOT downloaded (paywall); all mechanism extraction below is from arXiv v3.

Note on citation: the Crossref `published-print` of 2026-12 is later than the arXiv v3 (2024-02). Cite the journal version as T-IV 11(12):1341–1354, 2026, and cite the arXiv version for page/equation references, since the layer pagination was not checked.

### 1.2 FAR-LIO (code + paper)

- Paper: *FAR-LIO: Enabling High-Speed Autonomy through Fast, Accurate, and Robust LiDAR-Inertial Odometry*
- Authors: Maximilian Leitenstern, Marcel Weinmann, Patrick Haft, Tobias Lasser, Dominik Kulmer, Markus Lienkamp (TUM).
- arXiv:2606.26010v1, submitted 2026-06-24.
- Repository: https://github.com/TUMFTM/FAR-LIO, HEAD `ef20510316ad1f8dbf2e428e4a193f700493eccd`, last commit 2026-09-22 (repo is NEWER than the paper).
- Verification: arXiv API metadata; `git log`/`git remote -v` in the clone; README BibTeX.
- No citation of Lee et al. was found in the arXiv HTML or the repository README. The mapping in Section 4 is conceptual/structural, not a lineage claim.

Important: the code contains a wheel-speed/vehicle-model handler and a multi-IMU handler that the paper text does not describe (Section 4.4). This is treated as a paper-vs-code discrepancy, not as evidence about the paper.

### 1.3 Supporting works used narrowly (not a survey)

- KISS-ICP: I. Vizzo, T. Guadagnino, B. Mersch, L. Wiesmann, J. Behley, C. Stachniss, *KISS-ICP: In Defense of Point-to-Point ICP — Simple, Accurate, and Robust Registration If Done the Right Way*, IEEE RA-L 8(2):1029–1036, Feb 2023, DOI 10.1109/LRA.2023.3236571. Verified via Crossref (`lit/kissicp_crossref.json`). Used only because FAR-LIO implements its adaptive correspondence threshold.
- Q. Xia, M. Rao, Y. Ying, X. Shen, *Adaptive fading Kalman filter with an application*, Automatica 30(8):1333–1338, Aug 1994, DOI 10.1016/0005-1098(94)90112-0. Verified via Crossref. Used only for the adaptive fading-factor idea; full 1994 text was not read (paywall), so only the concept and the bibliographic record are verified.
- A. H. Mohamed, K. P. Schwarz, *Adaptive Kalman filtering for INS/GPS*, UCGE Reports No. 20127, Dept. of Geomatics Engineering, University of Calgary, 1999. Used for innovation-based adaptive estimation (IAE) formulas, which were read from the report. The journal version (J. Geodesy 73, 1999) was NOT independently verified. The exact report URL was not retained; the report number is the stable identifier.

---

## 2. Lee et al. — what is actually fused

### 2.1 EKF formulation and state

The paper uses a CTRV EKF with

```
x_t = [x_t, y_t, theta_t, b_t]^T          (Eq. 2)
u_t = [v_x,t, w_z,t]^T
y^k_t = [Z^k_x,t, Z^k_y,t, Z^k_theta,t]^T
```

`{x,y,theta} in SE(2)` and `b_t` is a yaw bias. The control input `{v_x, w_z}` is explicitly stated to be "obtained from the vehicle electronics and IMU". The motion model is

```
x_t = x_{t-1} + v_x,t-1 cos(theta_{t-1} + b_{t-1}) dt
y_t = y_{t-1} + v_x,t-1 sin(theta_{t-1} + b_{t-1}) dt
theta_t = theta_{t-1} + w_z,t-1 dt
b_t = b_{t-1},  v_x,t = v_x,t-1,  w_z,t = w_z,t-1
```

and the linearized update is `x_t = A_t x_{t-1} + q_t`, `q_t ~ N(0,Q)`.

Reproducibility note: Eq. (5) prints a **6x6** Jacobian with rows/columns for `v_x` and `w_z`, while Eq. (2) defines a **4**-element state. The augmented interpretation (state `[x,y,theta,b,v_x,w_z]`) is the only one consistent with the printed `A_t`; the paper does not reconcile this. This is a paper-internal inconsistency, not an implementation detail we could check (no public code for Lee was found).

### 2.2 Observation models per modality

| Modality | Role in Lee et al. | Observation model | Fused as EKF measurement? |
|---|---|---|---|
| LiDAR scan matching (ICP/GICP variant, **not NDT**) | Map→base_link pose `y_scan` | `y_scan = h_scan(x_t) + W_t`, 3-D pose `[Z_x,Z_y,Z_theta]` queried from a pre-built unified point-cloud map `M^W` (GPU hash + sliding-window submap) | Yes — one of the `k` pose observations |
| GPS/INS (2x NovAtel PwrPak7 + RTK) | Global pose `x^G`; also used to build the unified map and to re-initialize scan matching | `y_gps = h_gps(x_t) + W_t`, 3-D pose | Yes — the other `k` pose observation |
| IMU | Not a measurement. Supplies yaw rate / acceleration to the control input and to the LIV pre-integration used for the scan-match initial guess | — (input channel) | No |
| Wheel / vehicle electronics (velocity, steering angle) | Not a measurement. Supplies `v_x` and steering `delta` to the control input and to LIV pre-integration | — (input channel) | No |
| Kistler optical velocity | Not used / not reported | — | No |
| GNSS | Used online as a pose measurement AND for map building AND as the scan-match re-init pose | as above | Yes (as GPS/INS pose) |

So the "multi-modal" fusion in Lee is **two absolute pose sources (GPS/INS and LiDAR scan match)**, not {LiDAR, IMU, wheel} as independent measurement types. IMU and wheel data enter only the process model / initial guess. This distinction is decisive for transfer to SIM-8, which has exactly one absolute pose source (NDT).

### 2.3 Credibility computation

The paper defines a hyper-parameter `p(Theta^k | x_t)` from Bayesian decision theory:

```
p(Theta^k | x_t) = 1 - 1/(1 + exp(-Delta_k))                 (Eq. 11)
Delta_k = (x_{t-1} - y^k)^T Sigma_k^{-1} (x_{t-1} - y^k)     (Eq. 12)
```

`Sigma_k^{-1} = Lambda_k` is the measurement precision; `Sigma_k` is "updated with AWGN n_t and covariance value from measurement". Algebraically Eq. (11) equals `1/(1 + exp(+Delta_k))`, i.e. a decreasing sigmoid of the Mahalanobis distance (the paper calls it a sigmoid without noting the sign). Credibility therefore falls as the measurement moves away from the previous state.

Critical properties, all verified in the text:

1. The reference point is **`x_{t-1}` (the filter's previous posterior)**, not the predicted `x_t^-` and not an independent estimate.
2. The metric uses the **measurement precision `Sigma_k^{-1}` only**; it does **not** use the innovation covariance `S = H P^- H^T + R`. There is no chi-square / NIS test.
3. `Delta_k` is a squared, whitened distance (dimensionless after whitening). The paper then sets

```
epsilon = 0.2 m,   delta = 5.0 m      (stated in metres, Section IV implementation detail)
```

which is dimensionally inconsistent with a squared Mahalanobis distance. No ablation or normalization step is given that would make metres the right unit. Treat these numbers as unverified in meaning, even though the values themselves are printed.

### 2.4 Decision and fusion logic

Eq. (13) is a four-case selector over the `k` measurements:

```
if  all Delta_k <= epsilon:                     use  y^0
elif all Delta_k <= delta:                      use  sum_i lambda_i y^i
elif Delta_k <= delta and all Delta_{~k} > delta: use  y^k
else (all Delta_k > delta):                     reject all (lambda_reject)
lambda_k = 1 - Delta_k / sum_i Delta_i
```

Interpretation:
- Case 1: all measurements look good → use one (the first) instead of averaging, to save computation.
- Case 2: all are acceptable → precision-weighted (actually distance-weighted) blend `lambda_i y^i`.
- Case 3: exactly one acceptable → use it.
- Case 4: all bad → raise a warning and **propagate on the control input only**.

This is measurement **selection/weighting before an otherwise standard EKF update**. It is not a robust cost, not an R adaptation, and not a fault-isolation filter.

### 2.5 What is absent (verified by full-text search)

- No R adaptation, no covariance matching, no IAE.
- No P inflation, no fading memory, no forgetting factor.
- No chi-square / NIS gate against `S = H P^- H^T + R`.
- No per-sensor fault signature beyond the scalar `Delta_k` band.
- No state-vector or covariance reset; no "re-admission ramp" for a sensor returning after rejection.
- No online GT (consistent with SIM-8's constraint); GT is offline and as the paper states "manually generated".

### 2.6 Recovery and re-admission

- **Scan-match re-initialization**: "a reliability checker enables self-recovery ... in case of scan matching failure or when reliability exceeds safety thresholds. In such situations, we use the GPS/INS pose `x^G_t` for recovery ... as the initial pose for scan matching." This is re-seeding the registration, not correcting the EKF state, and it requires a second absolute sensor.
- **All-measurements-rejected fallback**: prediction-only, plus a warning that arms the resilient navigation mode.
- **Wall-following**: when the entire localization system fails, a direct-LiDAR wall detector (ground filtering, Euclidean clustering, longest right-side cluster = wall) generates a second-order-polynomial path at distance `d_gap` from the wall. The paper's Fig. 10 caption states the car is kept at a distance for "approximately 2 s" (verified quotation). This is a lateral-control fallback, not a state-estimation correction.
- **LIV odometry** (LiDAR-IMU-vehicle): IMU pre-integration plus wheel steering and velocity gives the scan-match initial guess (`Delta q_ij`, `Delta p_ij`, Eq. 21-23). This improves registration robustness but feeds prediction, not credibility.

### 2.7 Stated assumptions, complexity, and what was validated

Assumptions visible in the method:
- A pre-built, georeferenced unified map exists; RTK-GPS is available at map-build time.
- At least two independent absolute pose sources exist most of the time; when they do not, the system falls back to perception (wall following).
- Measurement precision `Sigma_k` is meaningful and not derived from the same scan match it is testing.
- Track is wall-bounded for the fallback.

Complexity: the paper's selling point is GPU acceleration of the scan-match nearest-neighbour/covariance search; it reports CPU usage percentages rather than a formal asymptotic bound.

Validated vs claimed (as printed in arXiv v3, Table VI, Everland Speedway dataset):
- `Proposed (cuda) with map`: RMSE 1.887 m, mean CPU 1.65 %.
- `Proposed (cpu)`: RMSE 12.45 m, CPU 6.26 %.
- `Proposed (cuda)` without map: RMSE 25.618 m, CPU 1.17 %.
- `with_pgo`: RMSE 6.764 m, CPU 3.68 %.
- KISS-ICP baseline in the same table: RMSE 29.802 m.
- Robust-kernel comparison: Laplacian kernel best at RMSE 10.67 m.
These are transcribed from the HTML; they were not re-run.

Author-acknowledged limitation (verified quote): "We designed a real-world test to operate the vehicle solely using the LiDAR-based state estimator without GPS/INS. However, further exploration is needed to assess the reliability of the LiDAR-only method, especially in high-speed scenarios. Therefore, in this study, we conducted a comprehensive evaluation using a dataset." Also: "Ground-truth is manually generated to compute error." So the LiDAR-only high-speed claim is **not** experimentally established by the paper's own account.

---

## 3. FAR-LIO — actual implemented mechanisms

All paths below are relative to `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/lit/FAR-LIO/`.

### 3.1 Filter structure (code)

- `lib_cpp/state_estimation_cpp/state_estimation_constants/include/state_estimation_constants/EKF_3D.hpp`: 9-state `[x,y,z,phi,theta,psi,vx,vy,vz]`; 6-D input `[dphi,dtheta,dpsi,ax,ay,az]`; 3-D position / orientation / velocity measurement blocks.
- `.../state_estimation_constants/KF_BASE.hpp`: `TS = 0.01` s (100 Hz), `NUM_IMU_MEASUREMENT = 3`, `NUM_BACKUP_IMU_MEASUREMENT = 1`; `NUM_POS_MEASUREMENT=4`, `NUM_ORIENTATION_MEASUREMENT=6`, `NUM_VEL_MEASUREMENT=5`, giving `MEASUREMENT_VECTOR_SIZE = 4*3 + 6*3 + 5*3 = 45`.
- `.../kalman_filter/ekf_3d.hpp` and `ekf_2d.hpp`: `P_pred = A P A^T + B Q B^T`, Euler-angle kinematics, 3-D gravity/centripetal compensation, gimbal-lock guard.
- Paper describes `x in R^9`, `u in R^6`, `z in R^11`; the 45-D vector is a padded container with 4 position slots, 6 orientation slots, 5 velocity slots. Only the active subset (6-D LiDAR pose + 2-D reference orientation + 3-D LiDAR velocity = 11) is populated, so paper and code are consistent once the padding is understood.

### 3.2 EKF update and the "outlier rejection" that is actually saturation

`.../kalman_filter/ekf.hpp`, `update()`:

```
residuals_raw_ = z - H_ * x_pred_;
S = H_ * P_pred_ * H_^T + R_;
K_ = P_pred_ * H_^T * S.inverse();
residuals_raw_ = residuals_raw_ .* fusion_vec_;
if (enable_mahalanobis_outlier_rejection)
    residuals_ = mahalanobis_outlier_rejection(residuals_raw_, outlier_bound_, x_);
else
    residuals_ = box_outlier_rejection(residuals_raw_, outlier_bound_);
residuals_ = residuals_ .* fusion_vec_;
x_ = x_pred_ + K_ * residuals_;
P_ = (I - K_ * H_) * P_pred_;
```

Note the ordering: `K_` is computed from the full `S`; the residual is then modified; the full `K_` is applied to the modified residual.

`.../helper/outlier_rejection.hpp`:

```
box_outlier_rejection(r, bound) = sign(r) .* min(|r|, bound)          # per-axis clamp
mahalanobis_outlier_rejection(r, covariance_diag, x):
    C = diag(covariance_diag)
    for each position block:
        r_rot = R(x)^{-1} r                  # rotate into vehicle frame
        d = sqrt(r_rot^T C_pos^{-1} r_rot)
        if d > 1: r = R(x) (r_rot / d)       # unit Mahalanobis length
    for each orientation block:
        r = box_outlier_rejection(r, covariance_diag)   # per-axis clamp
    for each velocity block:
        d = sqrt(r^T C_vel^{-1} r)
        if d > 1: r = r / d
```

Two findings, both load-bearing:

1. **This is residual soft-saturation, not rejection and not a statistical test.** When `d>1` the residual is scaled to unit Mahalanobis norm; no measurement is set to zero, and no state-machine transition is triggered by it. A large fault can still move the state by `K * (unit-norm residual)`.
2. **The call site passes `outlier_bound_` into a parameter named `covariance_diag`.** Confirmed at `ekf.hpp` line 82. Thus the "Mahalanobis" metric uses a diagonal matrix built from the configured outlier bounds (e.g. LiDAR position `[5.0, 1.0, 4.0]`), not `S`, not `R`, and not a covariance at all. The naming strongly suggests a refactor that renamed the semantics without updating the call site. This is a real implementation/concept conflation, and the paper's description should not be read as a probabilistic gate.

### 3.3 R adaptation: valid-bit jumps plus a fixed linear decay

`.../kalman_filter/base.hpp`, `update_measurement_covariance_matrix(valid_map)`:

- `R_adaptive_` is initialized from configured `R_init` and is floored at `R_init` (`if |R_adaptive_(i)| < R_configured(i): R_adaptive_(i) = R_configured(i)`). It is **never** driven by registration quality.
- If `R_(i,i) > R_adaptive_(i)`, R is clamped to `covariance_adaption_limit` (position: 0.60; orientation: 0.60/100 = 0.006) and then reduced by `covariance_adaption_decay` per step (position: 0.00150; orientation: 0.00150/5 = 0.00030) until it reaches `R_adaptive_`.
- A **change in a valid bit** for any position/orientation slot resets that block's R to the limit.
- At position limit 0.60 and decay 0.00150, the ramp is `0.60/0.00150 = 400` updates = **4.0 s at 100 Hz**; the orientation ramp is `0.006/0.0003 = 20` updates = **0.2 s**. (The parameter defaults in code are 1.5 / 0.00165, but `config/far-lio.yml` overrides to 0.60 / 0.00150.)

Consequences: the adaptation is an event-triggered **re-admission ramp**, not innovation-driven R estimation. It reacts to the state machine toggling a valid bit, and it is slow relative to a 0.5–2 s anomaly. During the anomaly it does nothing unless a valid bit changes.

### 3.4 Why the LiDAR pose covariance carries no registration information

- `.../lib_cpp/odometry_cpp/modules/covariance_handler/include/covariance_handler/constant_covariance.hpp`: `get_pose_covariance()` returns a **zero 6x6** matrix, then floors it to `min_cov_translation` / `min_cov_orientation`. Inputs `correspondences[]` and `kernel_scale` are explicitly `[[maybe_unused]]`, and the Cramér-Rao bound helper in `covariance_handler_base.hpp` is unused.
- `.../odometry_pipeline/.../odometry_pipeline_impl.hpp` only computes a non-constant covariance if the covariance module is not `CONSTANT`; the registered module is `ConstantCovariance`.
- Config floors: translation `[0.01, 0.01, 0.02]`, orientation `[0.02, 0.02, 0.0001]`, linear twist `[0.1,0.1,0.1]`, angular twist `[0.01,0.01,0.01]`.

So in the shipped configuration, the R that reaches the ESKF for the LiDAR pose is a **constant floor**, independent of NDT/GICP fitness, inlier count, Hessian conditioning, or convergence. This is precisely the channel SIM-8 wants for credibility, and FAR-LIO leaves it unused.

### 3.5 State machine, valid bits, and "overwrite"

`.../submodules/state_machine.hpp`:
- Valid bits per measurement type; `valid_loc = valid_orientation & valid_pos`; states `OK/WARN/ERROR/STALE`; `min_valid_imus` (config 1); optional backup IMU.
- `update(true)` allows any transition (used for recovery); `update(false)` latches `ERROR` and can only worsen.
- Each measurement type has its own hard-outlier counter.

`.../state_estimation.hpp`, end of `step()`:
```
mean_position_variance = (P(pos_x,pos_x) + P(pos_y,pos_y)) / 2
if mean_position_variance < overwrite_pose_covariance_threshold (config 0.05):
    state_machine_->update(true)     # allow recovery transitions
else:
    state_machine_->update()         # normal, latching
```
This is the opposite of the condition SIM-8 needs: recovery is only enabled when the filter is already confident. A drifted-but-honest filter has large position variance, so it stays latched and cannot recover from a still-correct NDT stream.

### 3.6 Hard outlier rejection on inputs (velocity / IMU)

`.../state_estimation.hpp`, `set_input_linear_velocity`, `set_input_angular_velocity`, `set_input_acceleration`:
```
squared_distance = (x_out_or_u - measurement).^2      # element-wise
if all(squared_distance < threshold) or all(state segment == 0): accept, counter = 0
else: reject (fusion_vec = 0), counter++
```
Thresholds from config: `linear_velocity_mps 10.0` (m²/s²), `angular_velocity_radps 1.0` (rad²/s²), `accelerometer_mps2 1000.0` (m²/s⁴); `max_consecutive_outlier.linear_velocity 250`, `.imu 50` (i.e. 2.5 s and 0.5 s at 100 Hz before the state machine is forced to `ERROR`).

These compare an input to the filter's own current state/output. They are input sanity checks, not pose-credibility checks, and they share the filter's information (Section 6).

### 3.7 IMU handling (multi-IMU, bias)

`.../submodules/imu_handler.hpp`:
- Inverse-covariance weighted average across 3 primary + 1 backup IMU, covariance clamped to `[1e-6, 10]`.
- Per-IMU FIR filtering (config coefficient vector in `far-lio.yml`).
- Bias FIFO (mean over up to 10000 samples), with motion gates: yaw-rate sample admitted only if `|dpsi| < 0.05`; `|ax|,|ay| < 1.0`; 3-D also `|dphi|,|dtheta| < 0.05`, `|az| < 1.0`. `ax`/`ay` bias is held at the initial value (not updated online).
- 2-D variant applies banking compensation to `dpsi`, `ay` and gravity, with a `+/-1.5 rad` clamp on the banking angle.

With a single IMU (SIM-8), the weighted average degenerates to that IMU; this mechanism cannot provide cross-sensor fault detection.

### 3.8 Vehicle model (wheel speeds, steering)

`.../submodules/vehicle_model_handler.hpp`:
```
avg_abs_v = ((w_FL + w_FR) r_front + (w_RL + w_RR) r_rear) / 4 * dyn_scale
Kinematic:      vx = avg_abs_v
SingleTrack:    vx = avg_abs_v cos(beta),  vy = avg_abs_v sin(beta)
                beta = atan( tan(delta) * l_R / (l_F + l_R) )
```
Config: tyre radii 0.3085/0.3088 m, wheelbase F/R 1.733/1.382 m, `R_init [0.1, 1.2, 0.1]`, outlier bounds `[2.0, 1.0, 2.0]`. The paper does **not** describe this module; it says the system uses no wheel/vehicle data. Code and paper diverge here.

### 3.9 Reference roll/pitch pseudo-measurement

`.../submodules/ref_orientation_handler.hpp`: central-difference derivative of the filter's own velocity (FIR-filtered), combined with IMU accelerations and yaw rates:
```
phi   = asin(clamp((-v_dot_y + a_y - dpsi*vx + dphi*vz) / (g cos(theta)), -0.5, 0.5))
theta = asin(clamp(( v_dot_x - a_x - dpsi*vy + dtheta*vz) / g,                  -0.5, 0.5))
```
This produces a weak attitude observation, but `v_dot` is computed from the filter state, so it is not independent of the filter.

### 3.10 Registration-side mechanisms

- `.../modules/registration_handler/.../gicp.hpp`: GICP precision `(C_map + C_frame)^{-1}` (NaN entries zeroed), robust kernel weight applied to the residual, Jacobian `J_r = [I, -[p]_x]`. `register_frame` returns an SE(3) only — no covariance.
- `.../registration_handler_base.hpp`: `max_iter 500`, `max_time 200 ms`, `convergence_criterion 5e-3`; a `converged` flag exists but no covariance output.
- `.../modules/threshold_handler/.../adaptive_threshold.hpp` (KISS-ICP adaptive threshold, verified line by line):
```
model_error = ||Delta t|| + 2 * max_correspondence_range * sin(theta/2)
if ||prev_guess^{-1} * guess|| > 3 * min_motion_threshold and model_error > min_motion_threshold:
    model_sse += model_error^2;  num_samples += 1
threshold = min(sqrt(model_sse / num_samples), 10.0)
initial: model_sse = initial_threshold^2, num_samples = 1
```
Config: `initial_threshold 1.0`, `min_motion_threshold 0.25`, `max_correspondence_range 100.0`, voxel 4.0 m, max distance 1000 m. This is a genuine, transferable robustness mechanism.
- `.../modules/diagnostic_handler/.../diagnostic_handler_base.hpp` (odometry node):
  - not converged → `ERROR`;
  - frame duration > `frame_outdated` (100 ms) → `WARN`;
  - forward check: motion > `min_motion 0.5 m` and `x <= 0` → `ERROR` (disabled in config);
  - ellipse check: `(x/5.0)^2 + (y/2.5)^2 < 1`, else `ERROR`;
  - time diff < 50 ms, else `ERROR`;
  - velocity check → `WARN` if disabled / too slow / zero.
  These compare the scan-match result to a constant-velocity model derived from the filter/odometry, so under filter drift they reject correct scan matches.

### 3.11 Paper-vs-code discrepancies (verified)

1. Paper: no wheel/vehicle data, standstill IMU bias calibration. Code: `vehicle_model_handler.hpp` consumes wheel angular velocities and steering angle, and `imu_handler.hpp` runs a continuous FIFO bias estimator with motion gates. The repo is a superset of the paper's described system.
2. Paper: "no EKF-level gating, no divergence detection/reset". Code: there is residual soft-saturation, per-input hard rejection with consecutive counters, the valid-bit state machine, and the variance-conditioned `overwrite` transition. There is still no state/covariance **reset** and no divergence detector in the EKF sense, so the paper's statement is only partly accurate.
3. Paper calls the mechanism "outlier rejection"; code implements clipping/normalization (Section 3.2), and the call site supplies outlier bounds as if they were a covariance.
4. Paper reports a Cauchy robust kernel for GICP; the code applies a configurable robust-kernel weight, and the exact kernel constant was not traced end-to-end.
5. Paper measurement `z in R^11` vs code `MEASUREMENT_VECTOR_SIZE = 45` padded container; active subset is 11 (Section 3.1).

---

## 4. Supporting works — only what transfers

### 4.1 Mohamed & Schwarz (1999), IAE covariance matching

For innovation `v_k = z_k - H x_k^-` and window `N`:
```
C_v_hat = (1/N) sum_{i} v_i v_i^T
R_hat   = C_v_hat - H P^- H^T
Q_hat   = K C_v_hat K^T
ML criterion: sum_k ln|C_v| + sum_k v_k^T C_v^{-1} v_k
```
Transfer value: provides the textbook formula for adapting R and Q from innovations. Limitation for SIM-8: it assumes zero-mean, unbiased innovations over the window; a 0.5–2 s fault (5–20 samples at 10 Hz) biases `C_v_hat`, and the method cannot tell "R too small / filter drifted" from "measurement bad". It is the canonical example of the conflation in Section 6.

### 4.2 Xia et al. (1994), adaptive fading

Concept (bibliographic record verified; full text not read): inflate the predicted covariance by a scalar fading factor `lambda > 1` when a normalized innovation statistic exceeds a threshold, restoring gain after model mismatch. Transfer value: a cheap way to re-open the gain after drift. Risk: a measurement fault produces the same large innovation, so fading without a robust gate makes the filter chase bad data. It does not solve SIM-8 alone.

### 4.3 KISS-ICP adaptive threshold

Already captured in Section 3.10; it is the one registration-side mechanism in this set that is genuinely independent of the EKF prior (it depends on the registration initial guess, but not on the filter's covariance or innovation). Directly portable to NDT: replace the constant fitness threshold with a motion-scaled running estimate.

---

## 5. Transferability matrix for SIM-8

Legend: **U** = usable nearly as-is; **C** = conditionally usable with the stated change; **N** = not usable / counterproductive in SIM-8.

| # | Mechanism | Source | Verdict | Reason / required change |
|---|---|---|---|---|
| 1 | `Delta_k` credibility as decreasing sigmoid of Mahalanobis to `x_{t-1}` | Lee Eq. 11-12 | **N** | Reference is the filter's own posterior; a drifted filter makes correct NDT look far. Circular. |
| 2 | Four-case selection with `epsilon=0.2 m`, `delta=5.0 m` | Lee Eq. 13 | **N** (as written) | Units inconsistent with a squared Mahalanobis distance; and with one NDT stream the weighted-sum and "pick one" branches degenerate. |
| 3 | `lambda_k = 1 - Delta_k / sum Delta_i` multi-measurement blend | Lee | **N** | Requires >=2 independent absolute pose sources. With one NDT stream it is identically 1 or 0. |
| 4 | Prediction-only propagation when all measurements rejected | Lee | **U** | Standard; must be bounded in time and accompanied by P inflation, or the filter silently diverges. |
| 5 | Wall-following fallback | Lee III-D | **N** | Requires wall perception and a wall-bounded track; out of SIM-8 scope and not a state-correction mechanism. |
| 6 | GPS/INS re-init of scan matching on failure | Lee III-C3 | **N** | Requires a second absolute sensor; GT is forbidden; this is the very redundancy SIM-8 lacks. |
| 7 | Unified map / pose-graph / loop closure | Lee III-B | **N** | Offline map-building machinery; SIM-8 already has a map and does not need frame unification. |
| 8 | LIV initial guess from IMU + wheel + steering | Lee III-C2 | **U** | SIM-8 has IMU, Kistler and wheel speeds. A motion-model prior reduces NDT failure rate and gives a short-horizon consistency check. |
| 9 | Innovation covariance `S = H P^- H^T + R`, `K = P^- H^T S^{-1}` | FAR-LIO / standard | **U** | Already in the ESKF. Necessary but not sufficient. |
| 10 | NIS / chi-square gate against `S` | standard (not in either paper) | **C** | Usable as a first-line check, but a drifted filter's small `S` rejects correct NDT. Must be paired with a drift-aware prior or an absolute registration-quality signal. |
| 11 | Residual soft-saturation to unit Mahalanobis norm using configured bounds | FAR-LIO `outlier_rejection.hpp` | **C** | Legitimate Huber-like clipping if the diagonal is replaced by `S` or `R`; as shipped it uses `outlier_bound_` and is not a covariance. |
| 12 | Per-axis box clamp of angle residuals | FAR-LIO | **U** | Trivial, safe. |
| 13 | R jump to 0.60 then linear decay 0.00150/step (~4 s at 100 Hz) on valid-bit change | FAR-LIO `base.hpp` | **C** | Too slow for a 0.5–2 s anomaly, but a good post-anomaly re-admission ramp if shortened (e.g. 0.3–0.5 s). |
| 14 | R floor at configured `R_init` | FAR-LIO | **U** | As a floor only; note it currently *replaces* registration quality. |
| 15 | Constant pose covariance ignoring correspondences and kernel scale | FAR-LIO `constant_covariance.hpp` | **N** (as "adaptive") | It is a placeholder. The unused `cramer_rao_bound` shows the intended channel. |
| 16 | State machine OK/WARN/ERROR/STALE + valid bits + `min_valid_imus` | FAR-LIO | **C** | Useful bookkeeping, but with one IMU `min_valid_imus=1` gives no redundancy, and `ERROR` latches. |
| 17 | `overwrite` state machine only when mean position variance < 0.05 | FAR-LIO `state_estimation.hpp` | **N** (for recovery) | Reverse condition: a drifted filter has large variance and cannot recover. Needs an external-correction path, not this. |
| 18 | Hard outlier rejection of velocity/IMU vs filter state (10 / 1 / 1000; 250 / 50 consecutive) | FAR-LIO | **N** (for NDT) | Input sanity only, and circular: compares sensor to filter output. |
| 19 | Inverse-covariance multi-IMU averaging | FAR-LIO `imu_handler.hpp` | **N** (with 1 IMU) | Degenerates; cannot provide cross-IMU fault detection. |
| 20 | Reference roll/pitch from velocity derivative + accelerations | FAR-LIO `ref_orientation_handler.hpp` | **C** | Weak attitude observation, but `v_dot` comes from the filter, so it is not independent. |
| 21 | Diagnostic forward / ellipse / time / velocity checks | FAR-LIO `diagnostic_handler` | **N** (as credibility) | Constant-velocity/ellipse tests compare scan match to the filter's prediction; a correct NDT is rejected exactly when the filter has drifted. |
| 22 | Adaptive correspondence threshold (KISS-ICP) | FAR-LIO / KISS-ICP | **U** | Portable to NDT; uses registration model error, largely independent of EKF covariance. |
| 23 | GICP precision from map/frame covariances + robust kernel | FAR-LIO `gicp.hpp` | **U** (concept) | The idea of a registration-derived information matrix transfers to NDT-OMP; FAR-LIO does not expose it. |
| 24 | Cramér-Rao / Hessian-based pose covariance | FAR-LIO (unused) / standard | **U** | Best available *absolute* credibility signal for a single NDT stream: computed from correspondences, not from the EKF. |
| 25 | IMU bias FIFO with motion gates | FAR-LIO `imu_handler.hpp` | **U** (limited) | Useful for bias stability; does not correct position drift. |
| 26 | IAE covariance matching (`R_hat = C_v_hat - H P^- H^T`) | Mohamed & Schwarz | **C** | Needs a clean, zero-mean innovation window; a fault biases it. Use only with a robust pre-gate and a floor. |
| 27 | Adaptive fading factor | Xia et al. | **C** | Re-opens gain after drift but also chases faults; must not be the only defense. |
| 28 | ML innovation criterion `sum ln|C_v| + sum v^T C_v^{-1} v` | Mohamed & Schwarz | **C** | Good diagnostic; same independence problem as NIS. |

### 5.1 The structural conclusion

Every mechanism above that is "adaptive" in the statistical sense (NIS gate, IAE, fading, innovation-based R) uses the **same quantity** to diagnose two different faults:

- the filter's own covariance/state is wrong (drift), or
- the measurement is wrong (outlier).

A single absolute pose stream cannot disambiguate them, because both produce a large innovation. This is the circular shared-information assumption in Lee (Eq. 12 uses `x_{t-1}`) and in FAR-LIO (diagnostics and hard gates use the filter/CV prediction). Copying either mechanism into SIM-8 reproduces the failure mode SIM-8 is trying to fix: a drifted ESKF downweights or rejects a still-correct NDT.

The mechanisms that are **not** circular are exactly the ones neither paper uses for credibility:

1. **Registration-internal quality** of the NDT result: fitness score, inlier/correspondence count, Hessian/CRB covariance, convergence and iteration count. These are produced by the scan-to-map alignment and are (mostly) independent of the EKF state. Caveat: the *initial guess* comes from the filter, so the fitness is not perfectly independent; a correct NDT re-seeded from a drifted filter can still converge poorly. Report both the final-transform fitness and the convergence path.
2. **Short-horizon motion consistency** between the NDT pose *delta* and the IMU/Kistler/wheel-propagated *delta* over 0.1–0.2 s. A constant position offset cancels in the delta, so this remains valid under drift and is the closest thing to an independent arbiter available in SIM-8.
3. **Temporal persistence**: a genuine NDT stream stays self-consistent over the 0.5–2 s anomaly; a step fault does not. This distinguishes transient registration degradation from a real fault without GT.

Recommendation: keep the ESKF's standard `S`-based update, but drive R (or an explicit credibility weight) from (1) and (2), not from the innovation. Use the innovation only as a secondary check, and never let a latch (`ERROR`, hard counter) be the only path back. The re-admission ramp (FAR-LIO's 4 s decay is a useful shape, but should be ~0.3–0.5 s) is the right pattern once credibility returns.

---

## 6. Claims that could NOT be verified

1. **IEEE Xplore final version of Lee et al.** — not accessed (paywall). Bibliographic data are from Crossref; equations, figure/table text and the `epsilon/delta` values are from arXiv v3. Page/equation numbering may differ in the published version.
2. **Meaning of Lee's `epsilon = 0.2 m` and `delta = 5.0 m`.** The values are printed, but they are dimensionally inconsistent with the squared Mahalanobis `Delta_k`; no normalization or ablation is given. We could not determine what quantity they actually threshold.
3. **Lee's Table VI numbers** (RMSE, CPU %) — transcribed from the arXiv HTML, not re-run; the CPU percentages depend on hardware not available here.
4. **Lee's `A_t` inconsistency** (6x6 Jacobian for a 4-state vector) — noted, but we could not check against any public implementation; no Lee code repository was found.
5. **FAR-LIO paper equations** — read via the arXiv HTML; the HTML extraction loses some typesetting. State/measurement dimensions were cross-checked against code, but individual symbols in the paper were not verified against a PDF.
6. **Whether the FAR-LIO repo at commit `ef205103` matches the paper's snapshot.** The repo (2026-09-22) postdates the paper (2026-06-24), and it contains a wheel/vehicle model the paper says does not exist. We treat the code as the current implementation and the paper as an earlier description.
7. **Cauchy kernel constant in FAR-LIO GICP** — the paper reports Cauchy; the code exposes a robust-kernel weight but the exact kernel and scale were not traced end-to-end.
8. **Xia et al. (1994) full text** — bibliographic record verified; the fading-factor formula was not read from the original (paywall). Only the concept is asserted.
9. **Mohamed & Schwarz journal version** (J. Geodesy 73, 1999) — not verified; the UCGE report 20127 was the source for the IAE formulas. The exact report URL was not retained.
10. **KISS-ICP source vs FAR-LIO's reimplementation** — FAR-LIO's `adaptive_threshold.hpp` was verified line by line; it was not diffed against KISS-ICP's own source.
11. **FAR-LIO "no online GT"** — inferred from the architecture and configuration; not audited node by node.
12. **Runtime at 100 Hz on the target hardware** — not measured. `TS=0.01` is the filter period; actual scheduling was not verified.
13. **Lee's "no NDT"** — verified positively: the paper uses an ICP/GICP-style scan matcher, not NDT. No claim of NDT is made anywhere in the text.
14. **Any lineage from Lee to FAR-LIO** — no citation of Lee was found in the FAR-LIO paper HTML or repository README. The mapping in Section 4 is ours, not the authors'.
15. **Bloesch's two-step / robust Mahalanobis update** — deliberately excluded; the search returned ambiguous/adjacent results and we did not want to misattribute it.

---

## 7. Source URLs

- Lee et al., arXiv abstract: https://arxiv.org/abs/2308.07173
- Lee et al., arXiv HTML (full text used): https://arxiv.org/html/2308.07173v3
- Lee et al., DOI: https://doi.org/10.1109/TIV.2024.3366153
- FAR-LIO, arXiv abstract: https://arxiv.org/abs/2606.26010
- FAR-LIO, arXiv HTML (full text used): https://arxiv.org/html/2606.26010v1
- FAR-LIO, repository: https://github.com/TUMFTM/FAR-LIO
- KISS-ICP, DOI: https://doi.org/10.1109/LRA.2023.3236571
- KISS-ICP, repository: https://github.com/PRBonn/kiss-icp
- Xia et al., DOI: https://doi.org/10.1016/0005-1098(94)90112-0
- Mohamed & Schwarz, UCGE Report 20127, University of Calgary, 1999 (report number is the stable identifier; URL not retained)

### Local artifacts (not part of the repo, kept on the external volume)

- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/lit/lee2024/lee2024.pdf`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/lit/lee2024/lee2024.html`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/lit/crossref.json`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/lit/arxiv_meta.xml`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/lit/kissicp_crossref.json`
- `/media/ltc/新加卷/autoeagle/eskf_data/experiments/SIM-8/lit/FAR-LIO/` (git clone, HEAD `ef20510316ad1f8dbf2e428e4a193f700493eccd`)

### Key FAR-LIO code paths (relative to the clone root)

- `lib_cpp/state_estimation_cpp/tam_state_estimation/include/tam_state_estimation/kalman_filter/ekf.hpp` — update, `S`, `K`, call to outlier rejection
- `.../kalman_filter/base.hpp` — `update_measurement_covariance_matrix` (R ramp), `set_position_covariance`
- `.../kalman_filter/ekf_2d.hpp`, `.../ekf_3d.hpp` — prediction, Q
- `.../helper/outlier_rejection.hpp` — box clamp, "Mahalanobis" normalization
- `.../state_estimation.hpp` — hard input rejection, `overwrite` logic, initialization
- `.../submodules/state_machine.hpp` — valid bits, latch, `min_valid_imus`
- `.../submodules/imu_handler.hpp` — inverse-covariance averaging, bias FIFO, banking compensation
- `.../submodules/vehicle_model_handler.hpp` — wheel-speed velocity, single-track side slip
- `.../submodules/ref_orientation_handler.hpp` — roll/pitch pseudo-measurement
- `lib_cpp/state_estimation_cpp/state_estimation_constants/include/state_estimation_constants/KF_BASE.hpp` — TS, counts
- `.../state_estimation_constants/EKF_3D.hpp` — 9-state, 45-D measurement layout
- `lib_cpp/odometry_cpp/modules/covariance_handler/include/covariance_handler/constant_covariance.hpp` — constant pose covariance
- `.../covariance_handler/covariance_handler_base.hpp` — unused Cramér-Rao bound
- `lib_cpp/odometry_cpp/modules/threshold_handler/include/threshold_handler/adaptive_threshold.hpp` — KISS-ICP threshold
- `lib_cpp/odometry_cpp/modules/registration_handler/include/registration_handler/gicp.hpp` — GICP factor
- `.../registration_handler/registration_handler_base.hpp` — convergence/time limits
- `lib_cpp/odometry_cpp/modules/diagnostic_handler/include/diagnostic_handler/diagnostic_handler_base.hpp` — forward/ellipse/time/velocity checks
- `lib_cpp/odometry_cpp/odometry_pipeline/.../odometry_pipeline_impl.hpp` — covariance module selection, registration call
- `config/far-lio.yml` — all numeric thresholds quoted above
