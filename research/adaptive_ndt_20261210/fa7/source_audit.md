# FA7 source audit

## Baseline and active corrections

The research worktree is based on FA6-R commit `a8bfdaf9754603aefbe293aeac7f85400aee5c80`; user-provided `14f50b1` geometry-direction and sparse fallback fixes are present in the baseline ancestry. FA7 does not use G3S or direction reports from the earlier wrong-structure branch.

The production `yas_north_0911.pcd` identity is SHA256 `7d34abe29e3416400deeb9ddd51c1e549f4fcbd59568345712fce6d054` (verified against the E1 manifest; exact hash recorded in the external geometry audit).

## Evaluation inputs

- E1 frozen `capture_index_precise.csv`, exact GT `gt_pairs.csv`, and raw E1 MCAP are used for scan Header, consumed Seed, matched result, raw innovation, and full Prior recovery.
- `extract_prior_and_rebuild_qualification.py` joins diagnostics and matches by `(scan Header ns, observation_id)`, reconstructs `p_prior = p_match - r_p`, `R_prior = R_match Exp(-r_R)`, and checks the residual reconstruction. It does not use filtered-state correction as innovation.
- FA6-R result rows supply method-specific convergence and geometry status; FA7 aggregates each method's own qualification set and separate common sets.
- NDT P2 evaluation is the native 1.5m DIRECT7 Gaussian score with native `d1/d2`, not the earlier Python mean-to-voxel-key approximation. `native_ndt_probe_fa7.cpp` exports actual PCL leaf identities, association responses, and score. Every P2 row has exact Source/ROI hashes and reports zero per-point DIRECT7 key mismatch.
- UDF is the archived 0.5m trilinear, 4m truncated unsigned nearest point distance field, with the same Source and frozen ROI. For P4 scenes without a historical cache, the runner constructs the same vertex-distance definition and records its hash and build metadata.
- G1-B uses the corrected consistent grouping in FA5 continuous geometry, including its full geometry, normalized weight, and finite-support derivatives. Diagnostics follow the field's actual winning structure.
- P4 uses PCL-OMP NDT natively and a shared scaled L-BFGS-B diagnostic optimizer for UDF/G1-B. It is a basin sensitivity study; the solvers' success flags are not compared as identical engineering qualifications.

## Motion audit

Production source was read only in `/home/ltc/flyagle/auto-eagle-main/src/a2rl_localization/ekf_localizer` and `ekf_converter`, plus the Kistler correction node and `fast_lio/config/a2rl_race.urdf.xacro`. The exact equation/state/measurement findings and the Kistler lever arm are in the external `motion_model_audit.md`.

## Known gaps / plan implementation notes

- The pre-registration file names left/map perturbations; the evaluated objective code actually parameterizes a right-body SE(3) increment and scales rotation with source RMS radius. This mismatch is recorded rather than retroactively represented as if the original plan had specified right perturbations. The same physical pose, finite-difference checks, and same convention across methods make the cross-method objective comparison valid; this is a plan deviation.
- SIM-1 cross-lap bins are rounded GT XY plus route heading with a visit gap, not a complete track-lap/arc-length data association.
- The short-window motion A/B integration shares an ESKF state seed and converter `vx/wz`; it is open-loop and not a strict native 15D ESKF causal ablation.
- No independent physical static map, reliable per-point simulated LiDAR time, or independent new bend holdout was added.
