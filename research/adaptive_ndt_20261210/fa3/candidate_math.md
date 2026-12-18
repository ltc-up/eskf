# FA3 preregistered mathematics and synthetic gates

This specification precedes real alignment. The only candidates are H1 (the
unchanged FA2 score with a controlled solver) and H2 (the independent, locally
planar residual objective below). N0 native NDT and N1 native score under the
same research solver are controls. No parameter sweep, covariance or noise
calibration, CUDA, production change, or GT-selected tuning is authorized here.

## Common geometry and solver

The native adapter receives actual exported PCL-OMP Gaussian cell keys, means,
regularized inverse covariances, `gauss_d1`, `gauss_d2`, and resolution. It
constructs exactly the DIRECT7 offsets `[0,+x,-x,+y,-y,+z,-z]` from
`floor(x/resolution)`. Missing cells contribute nothing. The source set and
denominator `N` remain fixed. This adapter does not synthesize a native export.

Pose is `x=Exp([w]x) R_seed p + t_seed+dt` with `z=(dt,Lw)` and
`L=max(1e-6 m, source RMS radius)`. Thus all six `z` coordinates have metre
units. Physical bounds relative to the frozen seed are `|dt_k|<=1.5 m` and
`|w_k|<=0.08 rad`. The exact point Jacobian is
`[I,-[R p]x J_l(w)]`; conversion to scaled coordinates divides the last
three columns by `L`.

The shared damped trust-region solver uses the supplied analytic gradient and
supplied positive-semidefinite GN matrix when available. Otherwise it starts
with identity curvature in scaled coordinates and updates a positive-definite
BFGS matrix only after an accepted step. It solves `(B+lambda I)d=-g`, clips
to the trust radius, then scales to physical bounds. Predicted decrease is
`-g.d-.5 d.B.d`, actual decrease is `f(z)-f(z+d)`, and `rho=actual/predicted`.
Accept iff predicted is positive, actual is positive, and `rho>=0.1`.
Initial radius `0.25 m`, maximum `2 m`, initial damping `1e-3`, damping
factors `4` on rejection and `1/2` on strong acceptance; radius factors
`1/2` for `rho<0.25` and `2` for `rho>0.75` at the boundary. At most 60
iterations and 12 rejected proposals per iteration. Scaled gradient infinity
norm `<=1e-5` (objective units/m), scaled step `<=1e-6 m`, or accepted
relative objective decrease `<=1e-9` stop with named status. Only projected
gradient tolerance is declared solver convergence; small step or small
relative decrease alone is an incomplete or stalled stop. Bound active
directions use projected gradient. Every proposal records current/trial cost,
predicted/actual decrease, ratio, damping, radius, step, support signature,
and acceptance. Each proposal also stores the six scaled gradient entries,
projected gradient, curvature model kind (`gauss_newton` or `bfgs`), SHA-256
of its 6x6 matrix, diagonal and extreme eigenvalues. The hash identifies the
exact matrix without repeating it in every log row. Exhaustion is a failure,
never a convergence claim.

## H1: exact FA2 objective, new solver only

`S1=sum_ij s_ij G_j`, `s_ij=(-d1)exp(-d2 q_ij/2)`,
`q_ij=(x-mu_j)^T Sigma_j^-1(x-mu_j)`. Minimize `F1=-S1/N`.
The finite plane gate is `f=exp[-r² h(v)/(2 sigma_jk²)]` with
`r=n^T(x-c)`, `v=(I-nn^T)(x-c)`,
`h(v)=(1-|v|²/R²)²` for `|v|<R` and zero otherwise, `R=1.5 m`.
Reliable components use FA2 point-count mixing; absent or ambiguous
components use `G=1`. FA2's map-only `sigma=max(0.05 m,1.4826 MAD)` and
component acceptance rules remain frozen: voxel `1.5 m`, at least four
points, `kNN=16`, normal cosine `0.8`, planarity ratio `<=0.15`, linearity
ratio `>=0.05`, multilayer gap `>=0.01 m` with at least four samples per
side. Native DIRECT7 association is refreshed at every objective evaluation;
its membership changes are logged. The full derivative is
`grad_x(sG)=G(-d2 s Sigma^-1(x-mu))+s grad_x G`. Inside the disk,
`grad h=-4(1-u)v/R²`, `u=|v|²/R²`, and
`grad f=-f[(rh/sigma²)n+(r²/(2sigma²))grad h]`.

For a flat plane and a Gaussian centered on it with normal principal axis,
the normal profile at fixed tangent `v` is
`sG=A(v)exp[-r²(d2 a_nn+h(v)/sigma²)/2]`, hence `r=0` is the unique
normal maximum while `h>0`. In general, write native quadratic at fixed
`v` as `a r²+2b(v)r+c(v)` and `m=h(v)/sigma²`. The stationary normal is
`r*=-d2 b/(d2 a+m)`. Thus a shifted Gaussian center or normal/tangent
covariance coupling can move the maximum off the true plane even with the
gate. At `|v|>=R`, `m=0`, so the native Gaussian extremum returns. The
tangent derivative includes `r² grad h/(2sigma²)` and can create competing
stationary points. These profiles are necessary diagnostics; H1 is not
guaranteed to peak on a surface in arbitrary native Gaussian geometry.

## H2: independent fixed-association robust residual candidate

At each outer pose, use exact DIRECT7 cells. Define unnormalized engineering
weights `a_ij=exp(-d2 q_ij/2)` and normalized per-source responsibilities
`alpha_ij=a_ij/(eta+sum_j a_ij)`, with fixed `eta=0.1` and outlier atom
`beta_i=eta/(eta+sum_j a_ij)`. They are **weights**, not calibrated posterior
probabilities. For each reliable FA2 component in cell j, define signed plane
residual `e_jk=n_jk^T(x-c_jk)/sigma_g`, with `sigma_g=0.05 m` and finite
support taper `h_jk(v)` as above. Component mixing `pi_jk` uses map point
counts. The native fallback residual is the 3-vector
`e_N=sqrt(d2) chol(Sigma_j^-1)^T(x-mu_j)`, whose norm squared is `d2 q`.
For each cell, component weights are `pi_jk h_jk`; remaining weight
`1-sum_k pi_jk h_jk` goes to the native fallback. A cell with no reliable
plane uses fallback weight one. All weights are nonnegative and sum to one.
The objective is
`F2(T)=N^-1 sum_i {2 beta_i + sum_j alpha_ij [sum_k pi_jk h_jk rho(e_jk)
                       +(1-sum_k pi_jk h_jk) rho(||e_N||)]}`.
`rho(u)=u²/2` for `|u|<=2`, and `2|u|-2` otherwise (dimensionless Huber).
No-Gaussian points contribute the fixed outlier cost `2`; no-surface cells
retain a native Gaussian residual, and no remote plane is sought. Every
Source point with DIRECT7 support at the frozen Seed is permanently eligible:
any trial losing all support for such a point has infinite objective and is
rejected. This per-point coverage invariant prevents support loss from
lowering the objective. Same-normal multilayers rejected by
FA2 use fallback. This is a dimensionless engineering objective, not a
likelihood; `sigma_g` is a geometric scale, not measured LiDAR noise.

At one outer pose, freeze DIRECT7 membership, `alpha`, taper and component
weights. Inner robust GN/LM differentiates the signed plane and native
whitened residuals with the exact SE(3) point Jacobian. Its GN matrix uses
IRLS `min(1,2/|e|)`; the native vector uses its norm. After the inner solve,
refresh all associations and weights and evaluate the *full declared F2*.
Accept an outer update only for a strict full-objective decrease exceeding
`1e-12` and preserved Seed-eligible support; otherwise reject and stop. At most eight outer refreshes. Inner
budget is 60 iterations, same trust settings and physical bounds as H1.
Stop on inner converged+outer pose change `<=1e-6 m` or full objective
relative change `<=1e-9`; only the former, with unchanged association identity,
is labeled fixed-point convergence. Report association/plane support changes and every
inner/outer exit. A fixed-association descent is not sufficient evidence of
full-objective descent.

## Gates before real alignment

Synthetic central finite differences check H1 and H2 fixed-association
analytic gradients at non-boundary poses, flat/rotated planes, orthogonal
corners, parallel 2 cm layers, sparse/missing support, exact DIRECT7 keys,
and a damping rejection. Real-frame qualification additionally requires the
FA2 native export identity audit, N1/H1 same solver and seed, recorded
association changes and actual/predicted decrease. No real performance claim
follows from the synthetic checks alone.

Run the deterministic audit from the repository root with
`PYTHONDONTWRITEBYTECODE=1 PYTHONPATH=. python3 -m research.adaptive_ndt_20261210.fa3.synthetic.check_candidates`.
It reports both the six-dimensional central-difference objective-gradient
error and the 6x6 gradient-Jacobian versus objective-Hessian error. The latter
uses a `2e-6 m` gradient difference and a `1e-5 m` second objective
difference; its absolute error reflects curvature scale and subtraction
roundoff, so the relative Frobenius error is the pass criterion.

In the deterministic audit, H1 gradient maximum error was `1.74e-9` and
H1 gradient-Jacobian/Hessian maximum error was `5.70e-5`, relative Frobenius
`1.31e-7`. Frozen H2 corresponding errors were `2.03e-9`, `1.20e-5`, and
`1.55e-8`. A separate DIRECT7 support-boundary probe jumped by `0.77414`
score units across a `2e-7 m` translation in its deliberately broad
synthetic Gaussian; no smooth derivative comparison is made across that
boundary.

Full-product H1 extrema differ from fixed-tangent normal profiles. In the
offset/correlated synthetic Gaussian with `mu=(0.2,0,0.08) m`, inverse
covariance `[[4,0,2],[0,6,0],[2,0,9]] m^-2`, `sigma=0.05 m`, and
`R=1.5 m`, multistart stationary optimization gives
`x*=(0.2392316,0,0.00164958) m`, `sG=0.975240`. Its nonzero normal
residual agrees with the fixed-tangent analytic formula to `<1e-10 m`.
At `x=(0.25,0,0.06) m`, the tangent part contributed specifically by the
gate, `grad_t(sG)-G grad_t(s)`, is `(0.156772,0)` score/m. This shows why
dropping the taper derivative changes the stationary equations.

For a compact `R=0.3 m` disk and Gaussian centre `(0.5,0,0.08) m` outside
the disk, the full product is globally maximized at that off-plane centre:
`sG=1` there, while its best point on the plane has `sG=0.953134`.
This global claim follows from `s<=1`, `G<=1`, and `G=1` at the Gaussian
centre; the multistart solver reproduces it. The correlated example is a
local numerical extremum, not a global proof. Both show that H1 cannot be
called a surface-maximum objective without qualification.

The inherited map construction accepts one component at both 7x7 (49 point)
and 13x13 (169 point) deterministic flat-plane sampling densities, with
`sigma=0.05 m`. It abstains on the two 2 cm separated 9x9 layers
(`ambiguous_multilayer_components=1`) and accepts no component from the
three-point sparse map. These are controlled geometry cases, not a parameter
scan or evidence on a real map.

## Expanded H1 matrix diagnostic (synthetic only)

The same test script writes structured results with `--output PATH`.
The archived result is
`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa3_ndt_surface_2026-12-14/results/synthetic_h1_matrix.json`.
The new cases do not alter the preregistered `R=1.5 m`, `sigma` floor,
DIRECT7 semantics, real inputs, or gates. The earlier `R=0.3 m` compact
construction remains a mathematical finite-support counterexample, not a
candidate parameter change.

- **Long guardrail:** 420 deterministic map samples over 8.8 m produce six
  accepted components in six voxels. A six-point Source retains 16 native
  DIRECT7 pairs. Its complete H1 score sums are `9.16942`, `11.71565`, and
  `9.16942` at normal translations `-0.05`, `0`, and `+0.05 m`.
- **Slanted wall:** 121 map points produce one component whose fitted normal
  has absolute dot product `1.0` with the constructed normal. Six-dimensional
  objective-gradient FD maximum error is `1.06e-7`; the gradient-Jacobian vs
  cost-Hessian relative Frobenius error is `8.29e-7`. Its full-product local
  stationary point has normal residual magnitude `0.000741 m`.
- **Orthogonal walls:** two 9x9 planes in one cell produce two reliable
  components. At their intersection the full product is `1.0`, its global
  upper bound for this one-cell construction. Offsets of `0.05 m` along x,
  y, and both yield `0.79777`, `0.79777`, and `0.60080`.
- **Parallel 2 cm layers and sparse map:** the two-layer component abstains;
  a three-point map has no component. Each H1 result exactly equals native
  fallback cost `-0.98960441` at the fixed probe.
- **Sampling density:** 7x7 and 13x13 flat planes each produce one component
  with `sigma=0.05 m`; the full H1 score at the same fixed probe is
  `0.5997454282805` for both.
- **Across voxel boundaries:** three Gaussian cells with full finite plane
  gates form a complete summed DIRECT7 objective. The x=3 m boundary drops
  pair count from three to two and has right-minus-left one-sided score jump
  `-0.348959` at z=0.2 m. Numerical maxima in the two open association
  slabs are `2.096730` and `1.553414`; the best is at
  `(x,z)=(2.224961,0.202737) m`, `2.74 mm` off the constructed plane.
  The best plane score is `2.094667`. This is a fixed-y two-dimensional
  numerical profile; it does not certify a 6D global maximum. The jump is an
  association effect, not a smooth gradient failure.
