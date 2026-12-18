"""Track-window provenance and GPS coverage for archived evaluation."""
import numpy as np


def resolve_laps(manifest, scope):
    rows = manifest['all_laps']
    ids = [row['id'] for row in rows]
    if len(set(ids)) != len(ids):
        raise ValueError('Duplicate lap ID')
    usable = {row['id']: row for row in rows if row['usable']}
    requested = manifest['selected_ids'] if scope == 'selected' else sorted(usable)
    if not requested or len(set(requested)) != len(requested) or set(requested) - set(usable):
        raise ValueError('Declared lap set is empty, duplicated, or contains unusable laps')
    windows = sorted(({k: usable[i][k] for k in ('id', 'start_ns', 'end_ns')}
                      for i in requested), key=lambda r: r['start_ns'])
    for i, row in enumerate(windows):
        if row['start_ns'] >= row['end_ns'] or (i and windows[i-1]['end_ns'] > row['start_ns']):
            raise ValueError('Inverted or overlapping lap windows')
    return windows


def within_laps(timestamp_ns, windows):
    return np.logical_or.reduce([(timestamp_ns >= row['start_ns']) &
                                 (timestamp_ns < row['end_ns']) for row in windows])


def coverage_lengths(t, good, max_gap_s=.30):
    dt = np.diff(t)
    links = good[1:] & good[:-1] & (dt > 0) & (dt <= max_gap_s)
    edges = np.diff(np.r_[False, links, False].astype(int))
    return (t[np.flatnonzero(edges == -1)] -
            t[np.flatnonzero(edges == 1)]).tolist()
