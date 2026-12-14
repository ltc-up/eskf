# FA4 source and experiment qualification audit

## Provenance

- Branch `codex/fa4-ndt-surface-qualification`, based on FA3 commit
  `c7179bc62dcf3a817d4acdf81a34604009b6390f`.
- FA3 report and source reviewed: `FA3_NDT_SURFACE_RESULTS.md`, FA3
  `optimization/candidates.py`, `trust_lm.py`, `evaluation/run_fa3_sentinels.py`,
  `synthetic/check_candidates.py`, and structured archived
  `candidate_alignments.json` plus every native export.
- FA3 frozen seven events and exact data identities are inherited from FA2's
  `candidate_alignments.json`; no bag replay or Source reconstruction was done.
- The FA4 H2 variant lives in `fa4/optimization/h2_candidate.py`; inherited
  FA3 source is unchanged. FA3 Python H1/N2 trust paths report `curvature_model`
  `bfgs` whenever the callback has no matrix. This is a BFGS approximation,
  not the originally intended analytic Hessian comparison.

## H2 support guard and objective semantics

FA3 `H2Objective.full_cost` first evaluates the finite Huber/outlier objective,
then replaces it with infinity whenever any Source point that had support at
Seed has no current DIRECT7 cell. FA3 `solve` proposes one inner minimizer,
reevaluates the full objective once, and stops on rejection. Thus its finite
outlier atom cannot prevent total-objective rejection. P0 now evaluates Seed,
native NDT endpoint, GT and old H2 proposal and scans fixed 1% pose fractions.
The support diagnostic uses the same exported Gaussian keys and no GT in any
candidate operation.

FA4 H2-B differs only by removing that guard. H2-C uses a bounded radial
Geman–McClure loss with maximum 2 and no-support cost 2. H2-D adds the frozen
nine-step backtracking ladder, recomputing DIRECT7, weights and total target at
each trial. The denominator remains the original Source count. Unit tests
confirm default FA3 guard compatibility, finite B behavior, matched outlier
cap, and six-dimensional finite differences for the frozen C residual.

In two fixed-association seed checks, frozen-weight GN and the full dynamic
finite-difference gradient have cosine 0.997 (E1-475) and 0.992 (T8-1011),
with relative norm differences 0.089 and 0.262. All six perturbation axes in
each frame retained the same DIRECT7 signature. This does not prove agreement
over the full path; final dynamic-objective rejection remains real.

## Solver identity, stopping and H1

- N0 is the archived native OMP Newton trajectory, reproduced by FA3's exact
  native probe. It uses the native SVD Newton solve and configured step cap.
- The actual OMP `computeStepLengthMT` path computes the initial clamped step
  and derivatives; its repeated More–Thuente loop is guarded by
  `params_.use_line_search`. In inspected current constructor/defaults this is
  false. Documentation/configuration strings mentioning line search do not
  establish that the CPU OMP loop is enabled.
- FA3 N1/H1-L SciPy L-BFGS-B can return relative-function-tolerance status with
  a large scaled gradient; two N1 runs and six H1-L runs report abnormal line
  search. They are solver statuses, not NDT-equivalent physical convergence.
- FA3 N2/H1-T trust runs use BFGS because H1 returns no Hessian. Their seven
  terminal statuses are all stalls/relative-cost stops, not converged results.
- H1's complete `s*G` score has a compact finite-patch off-surface global
  maximum 8 cm from the plane. FA4 therefore did not build a native-Newton H1
  port: the objective itself is not qualified as surface-maximum preserving.

## Map data path

E1 manifests identify `/home/ltc/flyagle/data/map_data/yas_north_0911.pcd` by
SHA-256 `7d34abe29e3416400deeb9ddd51c1e549f42e19f4fcbd59568345712fce6d054`
(40,161,958 points). The inspected Auto-Eagle `LocalMapManager` loads the
global PCD, applies PCL `VoxelGrid` at `downsample_size=0.8 m`, stores that
immutable cloud in a 2D sparse grid, then extracts local box/cylinder snapshots.
The E1/T8 frozen ROIs are those downsampled local snapshots. Their Source is
also the inherited 0.8 m preprocessing. Native Gaussian construction then
builds 1.5 m voxel statistics from the frozen ROI.

The checked production tree's YAML currently names `map_1224.pcd`, which is a
different asset and is not the FA1–FA4 experiment map. FA4 uses only the
archived E1/T8 `yas_north_0911` map and its exact hash; no production path or
configuration was changed.

M0/M1 use the same physical raw map. M0 is the exact frozen 0.8 m ROI. M1
selects raw points from that map inside the frozen ROI's xyz AABB, with no
interpolation, while keeping the same native Gaussian association index.
M1 is a map-density ablation, not an independent map oracle. This AABB is a
transparent comparison crop, not a claim to reproduce the original cylindrical
ROI boundary exactly.

## NDT uncertainty sign convention

The probe's positive `response=-gauss_d1*exp(-d2*q/2)` and
`d2*response*Sigma^-1(x-mu)` are the point gradient of minimized negative NDT
score. Native exported Hessians are negative definite at the seven checked
score maxima, so `H_cost=-H_score` is positive definite. Deleting a block
changes remaining cost gradient to `-g_block`; Newton predicts
`delta=-H_cost^-1*(-g_block)=+H_cost^-1*g_block`. Recomputing FA3's sign is
therefore correct. This validates local direction algebra only, not calibrated
uncertainty or correct absolute branch.

## Permissions and boundaries

`AGENTS.md` was read. The external NTFS3 volume mounted `rw`; a uniquely named
write/read/delete probe passed with host execution permission. Only this FA4
worktree, its branch, and FA4's external result directory were written.
