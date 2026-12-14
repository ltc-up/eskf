# FA3 preregistration

Base commit: `320d20df8d472e5cb1c0417896ff87f364845c4c` on `codex/fa3-ndt-surface`.

## Predeclared inputs

Reuse the seven FA2 frozen sentinels exactly: E1 frames 475, 843, 1170, 1911 and T8 frames 1011, 1055, 1099. Source, ROI map, first-consumed Seed, same-Header GT contract, source cap (0.8 m), NDT resolution (1.5 m), and DIRECT7 semantics are fixed. E1 and T8 are development/regression data, not independent validation.

## Candidate and optimizer matrix

- N0: native PCL-OMP Newton/More-Thuente output, unchanged.
- N1 and H1-L: reuse FA2 same-objective L-BFGS-B outputs without rewriting them.
- N2: exact native NDT score and DIRECT7 associations with the preregistered research trust-region solver.
- H1-T: FA2 H1 score with the same solver and physical Seed/bounds.
- H1-N only if native Newton integration can preserve the identical H1 objective and association semantics without editing production code.
- H2: independent Gaussian-support-weighted local signed-plane residual. One parameter set only; see candidate_math.md.

All newly computed paths retain the full original Source count. No GT-driven association, weighting, Seed, or stopping choice is allowed. Every refresh/accept event, support count, objective before/after, gradient, step, damping, and termination reason is recorded.

## Gates

1. Native objective equivalence: N2 must match native NDT score/gradient at fixed poses and reproduce all seven N0 endpoints as valid finite stationary/bounded outputs. Line-search failure, iteration cap, finite-only output, or inappropriate boundary stop is not success.
2. H1 math: validate complete `s*G` extrema and gradients, full 6D finite differences in smooth fixed-DIRECT7 regions, and separate association-boundary behavior. H1 is method-judged only if Gate 1 passes.
3. H2: pass analytic derivative/finite-difference and synthetic geometry/support tests before seven real sentinels.
4. Seven-frame research screen: all seven valid convergence; no new clear wrong branch; at least two distinct windows show lateral improvement signal; paired median absolute-lateral improvement >=0.01 m; no new >=0.05 m lateral worsening. Always report XY, longitudinal, yaw, all endpoints and failures.
5. Only if Gate 4 passes: E1 69, T8 89, then one previously unused continuous high-speed bend. Damage tests follow independent normal validation only.
6. NDT uncertainty is independent of candidate gates. First compare linear block influence against existing real spatial deletion re-alignments on preselected frames. Use only physically meaningful common SE(3) tangent coordinates. No ESKF use.

## Stop rules

Do not tune parameters after seeing GT results. If N2 fails N0 reproduction, classify optimizer/adapter qualification failure and do not call H1 negative. H2 remains an independent candidate. Stop H2 if map support/plane reliability is inadequate or if the gate fails. Do not run CUDA, ESKF integration, NDT resolution/regularization scans, UDF/PF3/FastVGICP rescans, or empirical R/P changes.
