#!/usr/bin/env python3
"""Build a strict 785-frame Map-A/Map-B pose intervention table."""
from __future__ import annotations

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

HEADER = ["observation_id", "header_ns", "mapa_x", "mapa_y", "mapa_z",
          "mapa_qx", "mapa_qy", "mapa_qz", "mapa_qw", "mapb_x", "mapb_y",
          "mapb_z", "mapb_qx", "mapb_qy", "mapb_qz", "mapb_qw"]


def read_probe(path: Path, label: str) -> dict:
    value = json.loads(path.read_text())
    if value.get("converged") is not True:
        raise ValueError(f"{label}: probe did not converge: {path}")
    pose = value.get("native_pose", {})
    xyz, q = pose.get("xyz"), pose.get("qxyzw")
    if not isinstance(xyz, list) or len(xyz) != 3 or not isinstance(q, list) or len(q) != 4:
        raise ValueError(f"{label}: incomplete native pose in {path}")
    values = [float(x) for x in xyz + q]
    if not all(math.isfinite(x) for x in values) or abs(math.sqrt(sum(x*x for x in q))-1) > 1e-4:
        raise ValueError(f"{label}: invalid native pose in {path}")
    support = value.get("support", {}).get("coverage_fraction")
    if support is None or not math.isfinite(float(support)) or float(support) <= 0:
        raise ValueError(f"{label}: missing/zero native support in {path}")
    return {"pose": values, "source_n": int(value["source_n"]),
            "support": float(support), "iterations": int(value["iterations"]),
            "fitness": float(value["fitness"]), "score": float(value["score"]),
            "seed": value["seed_pose"], "probe": str(path)}


def source_identity(path: Path) -> tuple[int, str]:
    digest = hashlib.sha256(path.read_bytes()).hexdigest()
    points = None
    with path.open("rb") as f:
        for raw in f:
            line = raw.decode("ascii", errors="ignore").strip()
            if line.startswith("POINTS "):
                points = int(line.split()[1]); break
            if line.startswith("DATA "):
                break
    if points is None:
        raise ValueError(f"missing PCD POINTS header: {path}")
    return points, digest


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest", type=Path, required=True)
    ap.add_argument("--mapa-probes", type=Path, required=True)
    ap.add_argument("--mapb-probes", type=Path, required=True)
    ap.add_argument("--source-dir", type=Path, required=True)
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--audit", type=Path, required=True)
    args = ap.parse_args()
    with args.manifest.open(newline="") as f:
        rows = list(csv.DictReader(f))
    if len(rows) != 785:
        raise ValueError(f"expected exact FA9 held-out set of 785 rows, got {len(rows)}")
    labels = [r["label"] for r in rows]
    headers = [int(r["header_ns"]) for r in rows]
    ids = [int(r["observation_id"]) for r in rows]
    if len(set(labels)) != 785 or len(set(headers)) != 785 or len(set(ids)) != 785:
        raise ValueError("duplicate label, Scan Header, or observation ID in FA9 manifest")
    out_rows, audits = [], []
    for row in rows:
        label = row["label"]
        a_matches = list(args.mapa_probes.glob(f"probe_*_{label}_MapA.json"))
        b_matches = list(args.mapb_probes.glob(f"probe_*_{label}_MapB.json"))
        if len(a_matches) != 1 or len(b_matches) != 1:
            raise FileNotFoundError(f"expected one paired probe for {label}: A={len(a_matches)} B={len(b_matches)}")
        a_path, b_path = a_matches[0], b_matches[0]
        a, b = read_probe(a_path, label), read_probe(b_path, label)
        expected_n = int(row["production_source_points"])
        source_path = args.source_dir / f"source08_cap_{label}.pcd"
        source_n, source_sha = source_identity(source_path)
        if source_n != expected_n:
            raise ValueError(f"{label}: frozen Source PCD point count does not match manifest")
        if a["source_n"] != expected_n or b["source_n"] != expected_n:
            raise ValueError(f"{label}: Source point count mismatch with frozen production input")
        for arm, result in (("A", a), ("B", b)):
            seed_xyz = [float(x) for x in result["seed"]["xyz"]]
            expected_xyz = [float(row[k]) for k in ("seed_x", "seed_y", "seed_z")]
            if math.dist(seed_xyz, expected_xyz) > 2e-4:
                raise ValueError(f"{label}: Map-{arm} probe Seed identity mismatch")
        out_rows.append([int(row["observation_id"]), int(row["header_ns"]), *a["pose"], *b["pose"]])
        audits.append({"label": label, "observation_id": int(row["observation_id"]),
                       "header_ns": int(row["header_ns"]), "source_n": expected_n,
                       "source_pcd": str(source_path), "source_sha256": source_sha,
                       "mapa_support": a["support"], "mapb_support": b["support"],
                       "mapa_iterations": a["iterations"], "mapb_iterations": b["iterations"],
                       "mapa_probe": a["probe"], "mapb_probe": b["probe"]})
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="") as f:
        writer = csv.writer(f, lineterminator="\n"); writer.writerow(HEADER); writer.writerows(out_rows)
    args.audit.write_text(json.dumps({"status": "PASS", "row_count": len(out_rows),
        "unique_headers": len(set(headers)), "unique_observation_ids": len(set(ids)),
        "source_count_matches": True, "all_probes_converged_and_supported": True,
        "rows": audits}, indent=2) + "\n")


if __name__ == "__main__":
    main()
