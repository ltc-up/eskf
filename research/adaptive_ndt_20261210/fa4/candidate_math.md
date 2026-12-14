# FA4 candidate math and semantics

## H2 inherited outer objective

For source point `i`, exact native DIRECT7 cells `N_i(x)` have
`q_ij=(x-mu_j)^T Sigma_j^-1 (x-mu_j)` and `a_ij=exp(-d2*q_ij/2)`. With
fixed outlier atom `eta=0.1`, `alpha_ij=a_ij/(eta+sum a_ik)` and
`beta_i=eta/(eta+sum a_ik)`. These are engineering weights, not calibrated
probabilities. Reliable finite surface components retain FA3 normal, center,
radius/taper and point-count mixing; unsupported component mass falls back to
the native whitened Gaussian residual. Source normalization is always `1/N`.

FA3 also imposed `F=+inf` if any point supported at Seed lost all DIRECT7
cells. This duplicated the finite outlier atom and changed the objective into
a discontinuous feasibility constraint. H2-B removes only that guard.

## H2-A/B loss

Inherited Huber on dimensionless residual norm `u`, delta 2:
`rho(u)=u^2/2` for `u<=2`, else `2u-2`. A point with no Gaussian support
costs 2. H2-A is byte-for-byte inherited behavior; H2-B changes only the
hard support guard.

## H2-C/D bounded loss

Use the dimensionless bounded Geman–McClure radial loss
`rho(u)=0.5*c^2*u^2/(c^2+u^2)`, `c=2`. It is monotone and has supremum 2.
The no-support atom is exactly 2. Thus losing support cannot lower a point's
cost below its bounded maximum; association weights and a fixed `1/N`
denominator prevent point deletion from silently removing rows. The IRLS
factor for vector residual Jacobian is `c^4/(c^2+u^2)^2` (unit at zero).
The same radial loss applies to scalar signed plane residual and the native
whitened 3-vector norm. `sigma_g=0.05 m` remains a geometric scale, not a
sensor variance.

For each outer pose, freeze DIRECT7 membership, Gaussian weights, and surface
mixing for inner damped GN. The inner objective is only a proposal mechanism.
Each outer trial recomputes associations, weights, finite components, and the
complete objective. H2-D tests at most nine predetermined fractions
`1, 1/2, ..., 1/256`; accepts the first strict dynamic-objective decrease
greater than `1e-12`, otherwise stops with an explicit rejection. Up to eight
outer refreshes. No change to input, map components, Seed, or geometry.

This outer objective is piecewise nonsmooth at DIRECT7 switches. The solver
does not differentiate through discrete key changes; inner gradients are
conditional on frozen keys/weights. Outer dynamic-objective decrease is the
acceptance condition. A local Hessian is conditional curvature, not calibrated
pose covariance.

## G0/G1/H2 comparison definition

Only after H2-D passes the seven-frame engineering gate: G0 uses the closest
valid local finite plane per point; G1 uses the same DIRECT7 plane candidates
with uniform valid-geometry weights; H2 uses the Gaussian response weights.
Keep plane construction, finite support, sigma, bounded loss, denominator,
outer refresh/backtracking and solver budget identical. This isolates the
value of Gaussian weighting from the benefit of point-plane residuals.

## H1 status

H1 modifies native score by a finite-support taper. FA3 already demonstrated
the full `s*G` objective can have an off-surface maximum (8 cm in a compact
synthetic geometry). FA4 does not tune/replace that objective. Any native
Newton implementation must first reproduce native NDT with modulation off;
no new general-purpose Python optimizer is authorized by this plan.
