#!/usr/bin/env python3
"""Small linear-Gaussian check; independent of the production ESKF.

x0 is a delayed state, x1=x0+w is the current state.  A measures x0 and
B measures x1.  The experiment distinguishes fractional information on the
retained x0 clone from incorrectly reusing A as a measurement of x1.
"""

import numpy as np


def update(mean, cov, h, value, variance):
    h = np.asarray(h, dtype=float).reshape(1, 2)
    gain = cov @ h.T / (h @ cov @ h.T + variance)
    mean = mean + gain[:, 0] * (value - (h @ mean)[0])
    identity = np.eye(2)
    projection = identity - gain @ h
    cov = projection @ cov @ projection.T + variance * gain @ gain.T
    return mean, cov


def run():
    # x0 has variance 1.0; independent process noise from x0 to x1 is 0.4.
    mean0 = np.array([0.0, 0.0])
    cov0 = np.array([[1.0, 1.0], [1.0, 1.4]])
    h_old, h_now = [1.0, 0.0], [0.0, 1.0]
    a_value, a_variance = 2.0, 0.5
    b_value, b_variance = -0.5, 0.8
    count = 5

    once_mean, once_cov = update(mean0, cov0, h_old, a_value, a_variance)
    once_mean, once_cov = update(once_mean, once_cov, h_now, b_value, b_variance)

    split_mean, split_cov = mean0.copy(), cov0.copy()
    for _ in range(2):
        split_mean, split_cov = update(split_mean, split_cov, h_old, a_value, count * a_variance)
    split_mean, split_cov = update(split_mean, split_cov, h_now, b_value, b_variance)
    for _ in range(count - 2):
        split_mean, split_cov = update(split_mean, split_cov, h_old, a_value, count * a_variance)

    wrong_mean, wrong_cov = mean0.copy(), cov0.copy()
    for _ in range(2):
        wrong_mean, wrong_cov = update(wrong_mean, wrong_cov, h_old, a_value, count * a_variance)
    wrong_mean, wrong_cov = update(wrong_mean, wrong_cov, h_now, b_value, b_variance)
    for _ in range(count - 2):
        wrong_mean, wrong_cov = update(wrong_mean, wrong_cov, h_now, a_value, count * a_variance)

    raw_mean, raw_cov = mean0.copy(), cov0.copy()
    for _ in range(count):
        raw_mean, raw_cov = update(raw_mean, raw_cov, h_old, a_value, a_variance)
    raw_mean, raw_cov = update(raw_mean, raw_cov, h_now, b_value, b_variance)

    print("single         mean", once_mean, "cov_diag", np.diag(once_cov))
    print("split_clone    mean", split_mean, "cov_diag", np.diag(split_cov))
    print("split_current  mean", wrong_mean, "cov_diag", np.diag(wrong_cov))
    print("repeat_raw_R   mean", raw_mean, "cov_diag", np.diag(raw_cov))
    print("clone_vs_single_max_abs", max(np.max(np.abs(split_mean - once_mean)),
                                         np.max(np.abs(split_cov - once_cov))))
    print("current_vs_single_max_abs", max(np.max(np.abs(wrong_mean - once_mean)),
                                           np.max(np.abs(wrong_cov - once_cov))))
    print("raw_R_vs_single_max_abs", max(np.max(np.abs(raw_mean - once_mean)),
                                         np.max(np.abs(raw_cov - once_cov))))
    assert np.allclose(split_mean, once_mean, atol=1e-12)
    assert np.allclose(split_cov, once_cov, atol=1e-12)


if __name__ == "__main__":
    run()
