#!/usr/bin/env python3
"""Print SIM-8 trace columns around a time window from one events.csv.

Read-only diagnostic for §12.4: shows per-LiDAR trust attribution and the
window evidence the supervisor used, plus velocity shadow coverage.
"""
import argparse
import csv
from collections import Counter
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run", type=Path)
    ap.add_argument("--center", type=float, required=True, help="absolute UNIX s")
    ap.add_argument("--half", type=float, default=1.5)
    ap.add_argument("--source", default=None)
    a = ap.parse_args()
    path = a.run / "events.csv"
    rows = list(csv.DictReader(path.open()))
    if not rows:
        raise SystemExit("empty trace")
    print("columns:", len(rows[0]), "rows:", len(rows))
    print("sources:", Counter(r["source"] for r in rows))
    if "sim8_phase" not in rows[0]:
        raise SystemExit("trace has no SIM8 columns (stale build)")
    shadows = [r for r in rows if r.get("shadow") == "1"]
    print("shadow rows:", len(shadows), Counter(r["source"] for r in shadows))
    lo = int((a.center - a.half) * 1e9)
    hi = int((a.center + a.half) * 1e9)
    sel = [r for r in rows if lo <= int(r["event_stamp_ns"]) <= hi
           and (a.source is None or r["source"] == a.source)]
    print(f"selected {len(sel)} rows in [{a.center-a.half:.3f},{a.center+a.half:.3f}]")
    cols = ["sim8_phase", "trust_source", "motion_win_long_k", "motion_win_long_w",
            "vel_mu_x", "match_kistler", "match_wheel",
            "rho_l", "rho_p", "veto_source", "suppress_until_ns",
            "would_be_veto", "shadow", "sim8_reason"]
    for r in sel:
        t = (int(r["event_stamp_ns"]) - int(a.center * 1e9)) * 1e-9
        vals = " ".join(f"{c}={r[c]}" for c in cols if c in r)
        print(f"{t:+.3f} {r['source']:<8} {r['reason']:<28} {vals}")


if __name__ == "__main__":
    main()
