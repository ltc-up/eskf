# FA1 candidate mathematics

## Historical point-set UDF

For frozen map points `q_j`, exact distance is `D(x)=min_j ||x-q_j||`. The historical runner samples this at grid vertices, stores float32, truncates at 4 m, and trilinearly interpolates. This is a different function from exact nearest-point distance; interpolation need not preserve its zero set or extrema. FA1 reproduced displaced planar minima while the smooth-cell derivative remained numerically correct.

## Point-to-plane and implicit residual

For a fixed correspondence `(q_i,n_i)`, point-to-plane residual is `r_i(T)=n_i^T(Tp_i-q_i)`. Where a continuous field represents the same signed plane, `D(Tp_i)=r_i`, so the residual values and local Jacobians agree. This equivalence does not extend across a wrong plane association, support boundary, unsigned-distance medial axis, or a field made by averaging incompatible planes.

## Implemented candidate B: bounded Gaussian patch union

Raw target map points are grouped into fixed 1.5 m voxels. Local PCA normals are estimated from a fixed-map KNN; sign-invariant normal clusters split mixed-structure voxels. Each retained component yields unregularized mean/covariance and least-eigenvector normal `(mu_j,n_j)`, after population, planarity, and linearity checks. The component represents a finite disk with radius `r=1.5m` in the E1 sentinel.

Let `delta=x-mu_j`, `a=n_j^T delta`, `v=delta-a*n_j`, and `e=max(0,||v||-r)`. Then

`D_j(x)^2 = a^2 + e^2`, `D(x)^2=min_j D_j(x)^2`, and `E(x)=0.5*D(x)^2`.

Within a disk this is exactly point-to-plane squared error. Outside it is distance to the disk boundary. The union's zero set is the selected finite patches; no signed-plane averaging creates a zero sheet between distinct walls. The value is continuous. At equal-distance/medial-axis switches the gradient may be discontinuous; tests and finite-difference tolerances apply only in smooth regions. The six-DoF optimizer uses the analytic left-SE(3) Jacobian with a consistent parameterization.

This proposal differs materially from NM1's normalized soft multi-plane pseudo-likelihood: candidate B selects the nearest bounded component, without a weighted signed-plane average, pseudocount, or likelihood floor. It resembles established bounded surfel, point-to-plane, and implicit distance-set registration families; FA1 makes no broad novelty claim.

## Qualification outcome

Synthetic planes, rotated planes, a split corner, double walls, field gradients, and the six-DoF objective gradient passed. A single-Gaussian-per-voxel prototype had a 0.535 m corner support hole; local normal clustering removed that hole in the tested synthetic setup. Real E1 events 16/26/46/65 failed promotion under both quadratic and fixed 1 m Huber objectives. The bounded local geometry had weak initial support and the optimizer sometimes reached large corrections, translation bounds, or its iteration cap. Candidate B is therefore `VALID_NEGATIVE` for the tested real input and configuration; full-window testing and NDT fusion were stopped by the gate.

## Uncertainty semantics

Map scatter, sensor/map error, objective curvature, and estimator covariance are distinct. Neither a curvature inverse nor a VGICP regularized Gaussian is calibrated pose covariance without a valid noise model, association treatment, spatial correlation model, and observable-subspace handling.
