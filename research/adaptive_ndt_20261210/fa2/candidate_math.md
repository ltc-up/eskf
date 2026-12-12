# FA2 candidate mathematics (pre-alignment)

## Native NDT reference

For transformed source point (x_i=Rp_i+t), the original PCL-OMP score is

\[
S_0(T)=\sum_i\sum_{j\in\mathcal N_i^{DIRECT7}}
s_{ij}(x_i),\qquad
s_{ij}=(-d_1)\exp[-\tfrac12 d_2 (x_i-\mu_j)^T\Sigma_j^{-1}(x_i-\mu_j)].
\]

The `DIRECT7` cell list, regularized covariance, and coefficients (d_1,d_2)
are taken from the native PCL-OMP target and settings. The response is the
engineering NDT score, not a normalized probability density. Native NDT's
existing outlier response shaping remains the only outlier model in this
candidate.

## H1: finite local surface modulation of native Gaussian responses

FA1 support auditing shows that its global nearest-patch objective forces
points with no nearby surface into distant patches. The replacement candidate
does not search outside the exact native DIRECT7 set. It also does not mix a
distance-squared loss into the dimensionless NDT score.

For each reliable local planar component (k) attached to Gaussian cell (j),
let (c_{jk}), (n_{jk}), and (R=1.5\,m) be its mean, unoriented unit
normal, and finite disk radius. Let (r=n^T(x-c)), (v=(I-nn^T)(x-c)),

\[
h(v)=\begin{cases}(1-\|v\|^2/R^2)^2,&\|v\|<R,\\0,&\text{otherwise},\end{cases}
\quad
f_{jk}(x)=\exp[-\tfrac12(r/\sigma_{jk})^2h(v)].
\]

The taper makes (f=1) with zero taper derivative at the finite support
boundary.
\(\sigma_{jk}=\max(0.05\,m,1.4826\,MAD(r_{map}))\) is computed from the
component's map-point normal residuals before any GT evaluation. It describes a
local geometric bandwidth; it is not LiDAR measurement noise or a calibrated
uncertainty. If several reliable components share a cell, combine their gates
by component point-count weights. If the cell has no reliable component, set
its gate to one.

Before accepting a component, sort its raw-map signed plane residuals. If a
gap of at least 0.01 m has at least four samples on each side, treat that
component as an unresolved same-normal multi-layer and abstain (native gate
one). This preregistered rule is tied to the known 2 cm layer canary.

\[
S_1(T)=\sum_i\sum_{j\in\mathcal N_i^{DIRECT7}}s_{ij}(x_i)G_j(x_i),
\qquad
G_j=\begin{cases}\sum_k\pi_{jk}f_{jk},&\text{reliable finite components},\\1,&\text{otherwise.}\end{cases}
\]

This is a native-response geometry modulation, not a probability fusion and
not (S_{NDT}+\lambda D^2). Unsupported/nonplanar Gaussians preserve the
original native score; points without a native DIRECT7 Gaussian remain
unsupported, matching native NDT semantics. The overall source denominator is
fixed and no point is removed to lower the objective.

The exact map-frame point derivative is

\[
\nabla_x(sG)=G[-d_2s\Sigma^{-1}(x-\mu)]+s\nabla_xG,
\]

including the derivative of the taper and normal-distance factor. For the
implemented left perturbation (R=\exp([w]_\times)R_0), the pose Jacobian is
\([I,-[Rp_i]_\times J_l(w)]). DIRECT7 set changes remain piecewise
discontinuous exactly as in native NDT; they are logged and not treated as
smooth derivative failures.

N1 is the same reference NDT response optimized by the same research L-BFGS
implementation as H1. N0 is the native More-Thuente/Newton NDT baseline. H1
and N1 use the same frozen physical bounds, source-scale rotation
preconditioning, iteration budget, fixed ROI, source, and seed. The candidate
is not parameter-scanned. H2 is not implemented because normal-scaling the
same native covariance without additional surface-center/support information
would repeat C1.

## Qualifications

Before real alignment, test native DIRECT7 key identity, native score
reproduction, the full analytic derivative by central finite differences in a
fixed-association region, flat/rotated plane extremum behavior, orthogonal
corners, parallel 2 cm layers, sparse support, and missing plane fallback. A
cell where multiple same-direction layers cannot be separated must fall back
to the native Gaussian response. Candidate score improvement alone is not a
localization accuracy result.
