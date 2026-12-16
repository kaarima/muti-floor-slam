"""Height signal from the IMU for the real logs (eval/real/stata_export.py)."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'real'))
import stata_export  # noqa: E402


def _ride(t, a, t0, sign, cruise):
    a[(t >= t0) & (t < t0 + 1.25)] += 0.8 * sign
    a[(t >= t0 + 1.25 + cruise) & (t < t0 + 2.5 + cruise)] -= 0.8 * sign


def test_lift_rides_give_their_height_change():
    t = np.arange(0.0, 400.0, 0.01)
    a = np.zeros_like(t)
    _ride(t, a, 100.0, +1, 3.3)   # up 4.55 m
    _ride(t, a, 250.0, -1, 6.6)   # down 7.85 m
    rng = np.random.default_rng(0)
    acc = np.stack([0.02 * rng.standard_normal(len(t)), 0.02 * rng.standard_normal(len(t)),
                    9.81 + 0.03 + a + 0.03 * rng.standard_normal(len(t))], axis=1)
    h = stata_export.inertial_height(t, acc, [(95.0, 115.0), (240.0, 265.0)])
    at = lambda s: h[int(s * 100)]  # noqa: E731
    assert abs(at(90.0)) < 1e-9                      # no standstill yet: flat
    assert abs(at(120.0) - at(90.0) - 4.55) < 0.3
    assert abs(at(270.0) - at(200.0) + 7.85) < 0.3
    assert at(200.0) == at(120.0)                    # driving: height held


def test_standstills_from_odometry():
    t = np.arange(0.0, 20.0, 0.1)
    x = np.where(t < 5, t * 0.5, np.where(t < 12, 2.5, 2.5 + (t - 12) * 0.5))
    still = stata_export.standstills(t, x, np.zeros_like(t), np.zeros_like(t))
    assert len(still) == 1 and abs(still[0][0] - 5.0) < 0.2 and abs(still[0][1] - 12.0) < 0.2
