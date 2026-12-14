# Optimizer qualification audit

## Native NDT-OMP path

Source: `/home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp` (read-only reference).

`computeTransformation` computes score/gradient/Hessian, solves `H δ = -g` with Eigen SVD, normalizes the six-coordinate Newton direction, then calls `computeStepLengthMT` (`computeTransformation`, about lines 115–181). The update coordinates are translation plus additive Euler Rx/Ry/Rz, not an SE(3) retraction. `computeStepLengthMT` always evaluates one initial trial clamped to the configured step interval, and refreshes score, gradient and Hessian. The repeated More–Thuente bracketing loop is inside `if (params_.use_line_search)` (about line 995); the constructor sets `params_.use_line_search = false` (`ndt_omp_impl.hpp:70`). Thus the normal CPU path is one clamped Newton-direction trial, rather than repeated More–Thuente search. Source comments cite local-solution convergence and unchanged-variable loops as reasons the repeated search was disabled.

With the switch enabled, More–Thuente uses sufficient decrease `mu=1e-4`, curvature `nu=0.9`, at most 10 trial iterations. The cap returns the last trial without a separate failure status. Outer termination marks convergence after the iteration budget or when the mixed six-coordinate step norm is below `trans_epsilon`; that norm mixes metres and radians. A native `converged=true` flag is not a strict stationarity or correct-branch certificate.

## FA2 N1/H1 and NM3 PF0

FA2 N1/H1 used SciPy L-BFGS-B (`research/adaptive_ndt_20261210/fa2/geometry/run_native_surface_sentinels.py:45–55`), not the native optimizer. Settings were maxiter 60, ftol 1e-9, gtol 1e-5, maxls 20, maxcor 10, translation bounds ±1.5 m, rotation-vector bounds ±0.08 times source RMS radius. Raw FA2 JSON has 7/7 native N0 converged, N1 L-BFGS-B success 4/7, H1 success 1/7, and H1 status 2 on 6/7. N1's four success flags include relative-function-reduction exits with large final scaled gradients (38–171 in four frames); success is not evidence of a physical stationary point. These are research optimizer results; they do not establish that native NDT's objective or H1 geometry failed.

NM3 PF0 (`research/adaptive_ndt_20261210/nm3/stage2_align.py:47–55`) optimized the native-equivalent score with SciPy L-BFGS-B, maxiter 35, ftol 1e-10, gtol 1e-5, maxls 20, bounds ±2 m and ±0.1 rad. Its eight-frame E1 archived screen had four abnormal line-search exits, two relative-reduction stops, and two iteration-limit exits. These are SciPy statuses on a research Python objective, not PCL-OMP More–Thuente failures. Relative reduction and iteration cap do not certify a small physical gradient. NM3 PF3's later normal relative-reduction exits likewise do not certify accuracy.

## Adapter feasibility

The FA2 export provides native Gaussian means, regularized inverse covariances, score constants, DIRECT7 terminal identities and responses. `NativeSurfaceScore` recomputes DIRECT7 at every query and checks identity/score reproduction at exported terminal points. A same-objective alternate solver is feasible if it recomputes associations at every trial pose and verifies score/gradient against C++ at seed, native terminal and perturbed poses. DIRECT7 makes the objective piecewise smooth at voxel-support transitions. Freezing terminal associations would change the objective. An alternate trust-region solve should therefore report association switches, actual/predicted reduction, final gradient, step and stop reason. It must not be labeled a native solver: matching native iteration semantics would additionally require SVD Newton direction, normalized direction, one-trial default step, additive Euler updates and the native stopping rule.
