# Existing G1 source reuse

Extracted from auto-eagle branch ndt_test, commit aa50e35467f89b4963f882d1f5abaace46d0ce70, src/a2rl_localization/lidar_ndt.

GicpRegistration::SMALL_GICP, original OMP/TBB implementation, immutable target/source cache and solver parameters are reused. Native small_gicp fa0cfc983417c044b6036f71dfa448038bb9c820 (MIT).

I10 additive changes: RegistrationInput original Header fields, RegistrationDiagnostics GPU-stage metadata, and result.H export into diagnostic final_score_hessian (last native linearization, not calibrated pose covariance). No optimizer/residual/covariance change. Original FAST_VGICP/SMALL_VGICP code is retained as source provenance but not exposed as new I10 candidates.
