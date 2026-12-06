#!/usr/bin/env python3
"""Fold event-trace insertions and retroactive replay revisions to final decisions."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('trace', type=Path)
    ap.add_argument('output', type=Path)
    args = ap.parse_args()
    final = {}
    revisions = 0
    lidar_events = 0
    with args.trace.open(newline='') as f:
        for row in csv.DictReader(f):
            if row.get('source') == 'LIDAR' and row.get('event_id'):
                event_id = int(row['event_id'])
                final[event_id] = {
                    'event_id': event_id,
                    'observation_id': int(row.get('observation_id', '-1')),
                    'header_ns': int(row['event_stamp_ns']),
                    'accepted': row.get('measurement_fused') == '1',
                    'reason': row.get('measurement_reason', 'UNKNOWN'),
                    'revisions': 0,
                }
                lidar_events += 1
            payload = row.get('revised_decisions', '')
            if not payload:
                continue
            for item in payload.split(';'):
                fields = item.split('@', 4)
                if len(fields) != 5:
                    raise ValueError(f'malformed replay revision payload: {item!r}')
                event_id, stamp, accepted, reason, nis = fields
                event_id = int(event_id)
                record = final.get(event_id)
                if record is None:
                    record = final[event_id] = {
                        'event_id': event_id, 'header_ns': int(stamp),
                        'accepted': accepted == '1', 'reason': reason, 'revisions': 0,
                        'final_nis': float(nis), 'source': 'non_lidar_or_unobserved'}
                else:
                    record.update(accepted=accepted == '1', reason=reason, final_nis=float(nis))
                record['revisions'] += 1
                revisions += 1
    reasons = Counter(r['reason'] for r in final.values())
    result = {
        'trace': str(args.trace),
        'lidar_insertions': lidar_events,
        'retained_events_with_decisions': len(final),
        'revision_updates_folded': revisions,
        'final_reason_counts': dict(sorted(reasons.items())),
        'final_lidar_accepted': sum(r.get('source') != 'non_lidar_or_unobserved' and r['accepted']
                                    for r in final.values()),
        'final_lidar_rejected': sum(r.get('source') != 'non_lidar_or_unobserved' and not r['accepted']
                                    for r in final.values()),
        'decisions': sorted(final.values(), key=lambda r: (r['header_ns'], r['event_id'])),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2) + '\n')


if __name__ == '__main__':
    main()
