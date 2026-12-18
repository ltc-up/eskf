# FA2 raw result and report audit

Input: immutable external `/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/candidate_alignments.json`, `gate_results.json`, and tracked `research/adaptive_ndt_20261210/fa2/evaluation/finalize_fa2.py`.

## JSON-derived status counts

Reproducible snippet:

```python
import json
p='/media/ltc/新加卷/autoeagle/eskf_data/experiments/phase_fa2_ndt_surface_2026-12-12/candidate_alignments.json'
es=json.load(open(p))['events']
for ds in ('E1','T8'):
 r=[e for e in es if e['dataset']==ds]
 print(ds,len(r),sum(e['fits']['N1']['success'] for e in r),sum(e['fits']['N1']['status']==2 for e in r),sum(e['fits']['H1']['success'] for e in r),sum(e['fits']['H1']['status']==2 for e in r))
```

Raw rows give E1 4 frames and T8 3. Native N0 converged 7/7. N1 succeeded 4/7 and had status 2 on 3/7. H1 succeeded 1/7 and had status 2 on 6/7. H1 absolute lateral error improved over N0 on 4/4 E1 and 2/3 T8. This agrees with the tracked phase summary and the final report after substitution. T8 frame 1099 changes signed lateral error sign but its absolute lateral error is slightly worse; sign crossing must not be described as absolute-error improvement.

## Reporting defects and evidence limits

- `finalize_fa2.py:44–45` writes the gate field `tests` first as `'3 passed'`, then unconditionally overwrites it with `'5 passed'`. The FA2 test module has five test functions, but there is no archived pytest transcript proving they ran and passed in the finalized experiment. The proper finding is unsupported provenance, not proof that the count is false.
- `finalize_fa2.py:44` stores `[min,max]` across per-frame UDF phase spreads under `max_pairwise_xy_terminal_span_m`. It is a range, not a single maximum or pairwise vector. The final report's prose 4.15–10.15 cm range is consistent with raw data; rename the key in future structured output.
- `finalize_fa2.py:65–68` drafts the final REPORT/negative-results prose with “5/7” then performs literal string substitutions to “6/7” and “1/7 optimizer-success”. Current emitted documents match JSON, but the conclusion is brittle: changed source wording or partial rerun can silently leave stale numbers.
- Seven-frame counts, endpoint records and the core FA2 conclusion are not contradicted by the raw JSON. H1 remains `INSUFFICIENT_EVIDENCE` because only 1/7 L-BFGS-B success states; method efficacy is not thereby `VALID_NEGATIVE`.
- Candidate alignment rows are embedded in the JSON; the CSV is derived. No independent per-frame source file exists. Do not count the derived CSV as independent evidence.

FA3 final summaries must compute every count and statistic from structured rows and must not use prose replacement to repair numeric claims.
