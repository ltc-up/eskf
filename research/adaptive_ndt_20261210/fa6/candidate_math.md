# FA6 candidate and qualification math (frozen)

FA6 changes no residual. G1-A retains FA5's normalized within-structure
squared plane residual, compact spatial kernel, finite-support cap, and
minimum-over-independent-structure rule. G1-B changes only how map components
are assigned to structures. A local edge-compatibility test alone is
insufficient: a chain of compatible neighbors can bridge two incompatible
planes. The repair uses a deterministic map-only group consistency constraint
so every accepted group remains compatible as a whole; it must also preserve
smooth support entry/exit under the unchanged compact kernel. The exact
compatibility predicate and code hash are recorded after the delegated source
audit, before real candidate alignments.

FA6's single repair is deterministic constrained merging: normalize axis signs
for canonicalization; exact duplicate component geometries share a grouping
vertex while every original term remains in the query sum. Candidate compatible
edges retain FA5's plane/line angle and offset thresholds and are ordered by
center distance. For each pair of components with center distance below 4 m
(the maximum distance that can share a 2 m query support), an incompatible pair
is recorded as a cannot-link constraint. A merge is rejected if it would place
any cannot-link pair in one group. G1-A remains the unchanged transitive default;
G1-B is selected explicitly with `grouping='consistent'`.

This repair has a known conservatism cost: on the preregistered 11-element
slow-curvature synthetic rail, G1-A produces one group and G1-B produces six.
The compact kernel still gives finite continuous entry/exit, but the minimum
over these separated groups can change support identity. This synthetic split
is recorded as a limitation; it is not tuned away in FA6.

FA6's single repair is deterministic constrained merging: normalize axis signs
for canonicalization; exact duplicate component geometries share a grouping
vertex while every original term remains in the query sum. Candidate compatible
edges retain FA5's plane/line angle and offset thresholds and are ordered by
center distance. For each pair of components with center distance below 4 m
(the maximum distance that can share a 2 m query support), an incompatible pair
is recorded as a cannot-link constraint. A merge is rejected if it would place
any cannot-link pair in one group. G1-A remains the unchanged transitive default;
G1-B is selected explicitly with `grouping='consistent'`.

This repair has a known conservatism cost: on the preregistered 11-element
slow-curvature synthetic rail, G1-A produces one group and G1-B produces six.
The compact kernel still gives finite continuous entry/exit, but the minimum
over these separated groups can change support identity. This synthetic split
is recorded as a limitation; it is not tuned away in FA6.

For one plane component, with signed residual `r=nᵀ(x-c)` and compact spatial
weights `b_j(x)`, the normalized geometry is `F=Σ b_j r_j² / Σ b_j`. Its exact
spatial derivative includes both residual and normalized-weight terms:
`∇F = [Σ(∇b_j r_j² + 2 b_j r_j n_j) - F Σ∇b_j] / Σb_j`.
The FA5 smooth support gate and bounded penalty remain unchanged. A single
active component is exactly its squared point-to-plane residual up to the same
support gate/cap. Different physical structures are not averaged; the winning
structure is selected by the existing objective.

P0 is a separate baseline: at each transformed source point select the nearest
map point in the frozen ROI, fit target normals from its 16 nearest map points
using covariance PCA, and minimize Huber point-to-plane residuals with scale
0.20 m. The correspondence and normal are frozen per outer iteration; propose
an inner update and accept only when the recomputed dynamic nearest-neighbor
objective decreases. This is not G0: G0 uses finite component surfaces, whereas
P0 uses nearest raw map points and their local PCA normals.

Geometry qualification does not equate a zero gradient with localization.
Report supported points, distinct component/structure counts, spatial extent,
scaled information eigen spectrum, and observable dimension. Partial directional
information remains explicitly partial; zero supported points or zero
information is never an eligible position estimate. Numerical convergence,
geometry qualification, engineering budget, diagnostic expansion, and accuracy
promotion are separate fields.

No parameters may be selected from GT. Original FA5 60-step status and any
120-step diagnostic are stored separately.

G1-B qualification does not imply general connected-surface reconstruction:
the grouping is map-only and conflict-constrained within overlapping query
support. It resolves the demonstrated remote bridge but may fragment gradual
curvature. Real-frame incidence and fixed-pose target/gradient changes are
reported separately from GT accuracy.
