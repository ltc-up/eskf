# FA3 historical evidence qualification

## FA2 structured endpoints

`/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/candidate_alignments.json` is the source for all seven FA2 N0/N1/H1 records. N0 is the native PCL-OMP reference. N1 (same research L-BFGS-B objective) sometimes stopped on relative-cost reduction with large scaled gradient norms; these `success` flags are not physical convergence certificates. H1-L has both accepted statuses and `ABNORMAL_TERMINATION_IN_LNSRCH` and should not be precision-ranked as if every terminal were a valid optimum.

FA2's `finalize_fa2.py` hardcodes a test-count string, replaces report text after formatting, and writes some metrics under a misleading pairwise-span key. Counts available from structured records are internally consistent, but archived pytest output did not substantiate the exact test-count prose. FA3 emits report values directly from structured results.

## Exact native source

Native code is `/home/ltc/flyagle/auto-eagle/src/a2rl_3rdparty/ndt_omp/include/pclomp/ndt_omp_impl.hpp`. The research binary was built from the unmodified FA2 native probe and matched its SHA256: `f1262ee2f2391257d28ac9662930e7ea250c25c456e3ea1d6d08b787259ea596`. Seven baseline runs reproduced the exact stored native translation output. The PCL implementation uses a Newton direction and a clamped step; More-Thuente's iterative line-search loop is disabled by default (`use_line_search=false` in the current config). The optimizer's `hasConverged` and iteration/epsilon stopping are implementation termination signals, not a general proof of global or local stationarity.

## FA1/FA2 candidates

- UDF phase sensitivity and Gaussian Patch map-support shortcomings remain as reported in FA1/FA2. FA3 did not rerun UDF or independent Gaussian Patch parameter scans.
- FA2 H1 uses native DIRECT7 score times a finite locally planar taper. FA3 found a deterministic full-product extremum counterexample, so avoid calling it a geometry-preserving surface likelihood.
- FA2 H2 was not previously present; its FA3 fixed-association analytic derivatives pass synthetic checks, but its real full-objective path rejects all proposals under the preregistered support invariant.
- No high-resolution independent map oracle was present in the frozen input manifest; this prevents attributing a better geometric support to the same physical map at finer resolution.
