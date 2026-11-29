#!/usr/bin/env python3
"""Exact linear E/F comparison with delayed, interleaved partial observations.

E retains a full joint state/cross-covariance (an intentionally unoptimized
clone reference). F keeps only a chronological event log and replays a 2D
Kalman filter from its checkpoint whenever a released share changes history.
Both observe the same original state at the same Header. No ROS or ESKF core.
"""

import copy
import json

import numpy as np


F = np.array([[1.0, 0.1], [0.0, 1.0]])
Q = np.array([[0.0004, 0.0002], [0.0002, 0.004]])
M0 = np.array([0.0, 12.0])
P0 = np.array([[0.4, 0.02], [0.02, 0.2]])


def kalman(mean, covariance, matrix, value, variance):
    if not np.isfinite(variance) or variance <= 0:
        raise ValueError("invalid variance")
    matrix = np.asarray(matrix).reshape(1, -1)
    innovation_covariance = float((matrix @ covariance @ matrix.T)[0, 0] + variance)
    if innovation_covariance <= 0:
        raise ValueError("invalid innovation covariance")
    gain = covariance @ matrix.T / innovation_covariance
    updated_mean = mean + gain[:, 0] * (value - (matrix @ mean)[0])
    identity = np.eye(len(mean))
    projection = identity - gain @ matrix
    updated_covariance = projection @ covariance @ projection.T + variance * gain @ gain.T
    return updated_mean, 0.5 * (updated_covariance + updated_covariance.T)


class CloneE:
    def __init__(self):
        self.mean = M0.copy()
        self.covariance = P0.copy()
        self.base_stamp = 0
        self.frontier = 0

    def advance(self):
        n = len(self.mean)
        cross = self.covariance[:, -2:] @ F.T
        next_covariance = F @ self.covariance[-2:, -2:] @ F.T + Q
        augmented = np.zeros((n + 2, n + 2))
        augmented[:n, :n] = self.covariance
        augmented[:n, n:] = cross
        augmented[n:, :n] = cross.T
        augmented[n:, n:] = next_covariance
        self.covariance = augmented
        self.mean = np.r_[self.mean, F @ self.mean[-2:]]
        self.frontier += 1

    def update(self, event):
        stamp, channel, value, variance = event
        if stamp < self.base_stamp or stamp > self.frontier:
            raise ValueError("stamp outside retained history")
        h = np.zeros(len(self.mean))
        index = 2 * (stamp - self.base_stamp)
        h[index + (0 if channel == "position" else 1)] = 1.0
        self.mean, self.covariance = kalman(self.mean, self.covariance, h, value, variance)

    def prune_to_current(self, pending_count=0):
        if pending_count:
            raise ValueError("pending shares still reference retained clones")
        self.mean = self.mean[-2:].copy()
        self.covariance = self.covariance[-2:, -2:].copy()
        self.base_stamp = self.frontier

    def current(self):
        return self.mean[-2:].copy(), self.covariance[-2:, -2:].copy()


class ReplayF:
    def __init__(self):
        self.base_stamp = 0
        self.base_mean = M0.copy()
        self.base_covariance = P0.copy()
        self.frontier = 0
        self.events = []
        self.current_mean = M0.copy()
        self.current_covariance = P0.copy()

    def rebuild(self, events=None, frontier=None):
        events = self.events if events is None else events
        frontier = self.frontier if frontier is None else frontier
        mean, covariance = self.base_mean.copy(), self.base_covariance.copy()
        if any(e[0] <= self.base_stamp or e[0] > frontier or e[3] <= 0 for e in events):
            raise ValueError("invalid event or pruned Header")
        for stamp in range(self.base_stamp + 1, frontier + 1):
            mean, covariance = F @ mean, F @ covariance @ F.T + Q
            # Stable sensor-time order; physically distinct factors can commute here.
            for event in sorted((e for e in events if e[0] == stamp), key=lambda e: e[1]):
                _, channel, value, variance = event
                h = [1.0, 0.0] if channel == "position" else [0.0, 1.0]
                mean, covariance = kalman(mean, covariance, h, value, variance)
        return mean, covariance

    def advance(self):
        proposed_frontier = self.frontier + 1
        mean, covariance = self.rebuild(frontier=proposed_frontier)
        self.frontier = proposed_frontier
        self.current_mean, self.current_covariance = mean, covariance

    def update(self, event):
        proposed_events = [*self.events, event]
        mean, covariance = self.rebuild(events=proposed_events)
        self.events = proposed_events
        self.current_mean, self.current_covariance = mean, covariance

    def prune_to_current(self, pending_count=0):
        if pending_count:
            raise ValueError("pending shares still reference retained history")
        self.base_stamp = self.frontier
        self.base_mean = self.current_mean.copy()
        self.base_covariance = self.current_covariance.copy()
        self.events.clear()

    def current(self):
        return self.current_mean.copy(), self.current_covariance.copy()


def information_reference(frontier, events):
    """Independent batch normal equations for the entire retained experiment."""
    size = 2 * (frontier + 1)
    precision = np.zeros((size, size))
    information = np.zeros(size)
    initial_precision = np.linalg.inv(P0)
    precision[:2, :2] += initial_precision
    information[:2] += initial_precision @ M0
    process_precision = np.linalg.inv(Q)
    for stamp in range(1, frontier + 1):
        before = slice(2 * (stamp - 1), 2 * stamp)
        after = slice(2 * stamp, 2 * stamp + 2)
        precision[before, before] += F.T @ process_precision @ F
        precision[before, after] -= F.T @ process_precision
        precision[after, before] -= process_precision @ F
        precision[after, after] += process_precision
    for stamp, channel, value, variance in events:
        index = 2 * stamp + (0 if channel == "position" else 1)
        precision[index, index] += 1.0 / variance
        information[index] += value / variance
    mean = np.linalg.solve(precision, information)
    covariance = np.linalg.inv(precision)
    return mean[-2:], covariance[-2:, -2:]


def main():
    e, f = CloneE(), ReplayF()
    # Three delayed position sources with 3+4+2 shares. A/B overlap while
    # velocity observations at their own times are fused between shares.
    measurements = {
        "A": (1, 1.42, 0.09, [3, 5, 6]),
        "B": (2, 2.31, 0.16, [4, 5, 6, 7]),
        "C": (4, 5.05, 0.25, [5, 7]),
    }
    velocity = {1: 12.1, 2: 11.9, 3: 12.4, 4: 12.2,
                5: 12.3, 6: 12.0, 7: 11.8, 8: 12.1, 9: 12.0}
    largest_mean_error = largest_covariance_error = 0.0
    largest_batch_error = 0.0
    checks = 0
    pending_at_prune = None
    all_released = []
    for tick in range(1, 10):
        e.advance(); f.advance()
        factors = [(tick, "velocity", velocity[tick], 0.04)]
        for stamp, value, variance, releases in measurements.values():
            if tick in releases:
                factors.append((stamp, "position", value, len(releases) * variance))
        for factor in factors:
            e.update(factor); f.update(factor)
            all_released.append(factor)
            em, ep = e.current(); fm, fp = f.current()
            bm, bp = information_reference(tick, all_released)
            largest_mean_error = max(largest_mean_error, float(np.max(np.abs(em - fm))))
            largest_covariance_error = max(largest_covariance_error, float(np.max(np.abs(ep - fp))))
            largest_batch_error = max(largest_batch_error, float(np.max(np.abs(em - bm))),
                                      float(np.max(np.abs(ep - bp))))
            assert np.allclose(em, fm, rtol=0, atol=1e-10)
            assert np.allclose(ep, fp, rtol=0, atol=1e-10)
            assert np.allclose(em, bm, rtol=0, atol=1e-9)
            assert np.allclose(ep, bp, rtol=0, atol=1e-9)
            assert np.linalg.eigvalsh(ep).min() > 0
            checks += 1
        if tick == 5:
            # A, B and C are unfinished. Pruning to the current frontier
            # would erase their Header states, so it must be deferred.
            pending_at_prune = sum(tick < max(spec[3]) for spec in measurements.values())
            assert pending_at_prune == 3
            for candidate in (e, f):
                original_mean, original_covariance = candidate.current()
                try:
                    candidate.prune_to_current(pending_at_prune)
                except ValueError:
                    pass
                else:
                    raise AssertionError("pruned an unfinished delayed factor")
                now_mean, now_covariance = candidate.current()
                assert np.array_equal(now_mean, original_mean)
                assert np.array_equal(now_covariance, original_covariance)
        if tick == 7:
            # Every delayed share is now complete; marginalize old clones and
            # checkpoint F. Later velocity factors must remain equivalent.
            e.prune_to_current(); f.prune_to_current()
        if tick == 8:
            # Invalid R and a Header before checkpoint must fail atomically.
            for invalid in ((8, "position", 9.0, -1.0),
                            (1, "position", 9.0, 0.2)):
                snapshot_e, snapshot_f = copy.deepcopy(e.__dict__), copy.deepcopy(f.__dict__)
                for candidate in (e, f):
                    try:
                        candidate.update(invalid)
                    except ValueError:
                        pass
                    else:
                        raise AssertionError("invalid factor was accepted")
                for name, before in snapshot_e.items():
                    after = e.__dict__[name]
                    assert np.array_equal(before, after) if isinstance(before, np.ndarray) else before == after
                for name, before in snapshot_f.items():
                    after = f.__dict__[name]
                    assert np.array_equal(before, after) if isinstance(before, np.ndarray) else before == after
    final_mean, final_covariance = e.current()
    result = {"status": "PASS", "checks": checks, "delayed_observations": len(measurements),
              "pending_at_deferred_prune": pending_at_prune,
              "max_mean_error": largest_mean_error,
              "max_covariance_error": largest_covariance_error,
              "max_batch_reference_error": largest_batch_error,
              "final_mean": final_mean.tolist(),
              "final_covariance_diag": np.diag(final_covariance).tolist(),
              "failure_rollback_checks": 4, "completed_prune_checkpoint": 7}
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
