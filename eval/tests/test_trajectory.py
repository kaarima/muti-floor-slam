import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from mfslam_eval.trajectory import (Trajectory, align_4dof, associate, ate, error_timeline, floor_accuracy,  # noqa: E402
                                    floor_of_height, load_tum, planar, rpe, save_tum, transform)


def square_path(n=400, side=10.0, z=0.0):
    """Robot driving around a square, heading along the path."""
    s = np.linspace(0, 4 * side, n, endpoint=False)
    xyz = np.zeros((n, 3))
    yaw = np.zeros(n)
    for k, d in enumerate(s):
        leg, u = int(d // side), d % side
        x, y = [(u, 0), (side, u), (side - u, side), (0, side - u)][leg]
        xyz[k] = (x, y, z)
        yaw[k] = leg * math.pi / 2
    return Trajectory(np.arange(n) * 0.1, xyz, yaw)


def test_tum_round_trip(tmp_path):
    t = square_path(50)
    t.xyz[:, 2] = np.linspace(0, 3, 50)
    p = tmp_path / 'a.tum'
    save_tum(p, t)
    r = load_tum(p)
    assert np.allclose(r.t, t.t) and np.allclose(r.xyz, t.xyz, atol=1e-6)
    assert np.allclose(np.cos(r.yaw - t.yaw), 1.0)


def test_load_sorts_and_validates(tmp_path):
    p = tmp_path / 'b.tum'
    p.write_text('# comment\n2 1 0 0 0 0 0 1\n1 0 0 0 0 0 0 1\n')
    r = load_tum(p)
    assert list(r.t) == [1.0, 2.0]
    p.write_text('1 2 3\n')
    with pytest.raises(ValueError):
        load_tum(p)


def test_associate():
    a = np.array([0.0, 0.1, 0.2, 0.3, 5.0])
    b = np.array([0.01, 0.12, 0.29, 0.31])
    i, j = associate(a, b, max_dt=0.03)
    assert list(i) == [0, 1, 3] and list(j) == [0, 1, 2]  # 0.2 too far; 0.3 -> 0.29; 5.0 unmatched
    i, j = associate(a, np.array([]), 0.1)
    assert len(i) == 0


def test_ate_zero_after_rigid_transform():
    gt = square_path()
    est = transform(gt, 0.7, np.array([3.0, -2.0, 1.5]))  # a different map frame
    r = ate(est, gt)
    assert r.rmse < 1e-9 and r.yaw_rmse < 1e-9
    yaw, t = align_4dof(est, gt)
    assert math.isclose(math.cos(yaw - (-0.7)), 1.0, abs_tol=1e-12)
    # Without alignment the frame offset shows up.
    assert ate(est, gt, align=False).rmse > 1.0


def test_ate_measures_noise():
    rng = np.random.default_rng(0)
    gt = square_path(2000)
    est = Trajectory(gt.t.copy(), gt.xyz + rng.normal(0, 0.05, gt.xyz.shape), gt.yaw.copy())
    r = ate(est, gt)
    assert 0.07 < r.rmse < 0.1  # sqrt(3) * 0.05 = 0.087
    assert 0.04 < r.rmse_z < 0.06


def test_rpe_drift():
    gt = square_path(800)
    # 2 % scale error: every metre of path is 2 cm too long.
    est = Trajectory(gt.t.copy(), gt.xyz * 1.02, gt.yaw.copy())
    r = rpe(est, gt, delta=1.0)
    assert r.trans_percent == pytest.approx(2.0, rel=0.05)
    assert r.yaw_rmse < 1e-9
    assert rpe(gt, gt).trans_rmse < 1e-12
    with pytest.raises(ValueError):
        rpe(gt, gt, delta=1000.0)


def test_floor_labels():
    assert list(floor_of_height([0.0, 1.5, 3.1, 6.0], [0.0, 3.0, 6.0])) == [0, -1, 1, 2]
    # Ground truth: floor 0 for 20 s, ride 10 s, floor 1 for 20 s.
    t = np.arange(0, 50, 0.5)
    z = np.clip((t - 20) * 0.3, 0, 3)
    gt = Trajectory(t, np.column_stack([np.zeros_like(t), np.zeros_like(t), z]), np.zeros_like(t))
    good = floor_accuracy([(0.0, 0), (33.0, 1)], gt, [0.0, 3.0])
    assert good.accuracy == 1.0 and good.sequence == [0, 1]
    late = floor_accuracy([(0.0, 0), (45.0, 1)], gt, [0.0, 3.0])
    assert late.wrong > 0 and late.accuracy < 1.0
    wrong = floor_accuracy([(0.0, 0), (33.0, 2)], gt, [0.0, 3.0])
    assert wrong.sequence == [0, 2] and wrong.accuracy < 0.6


def test_planar_ignores_height():
    gt = square_path()
    gt.xyz[:, 2] = np.where(np.arange(len(gt)) > 200, 3.0, 0.0)  # changes floor half way
    flat = planar(gt)  # a 2D SLAM estimate: perfect x, y, no z
    assert ate(flat, gt).rmse > 1.0
    assert ate(planar(flat), planar(gt)).rmse < 1e-9


def test_error_timeline_shows_when_the_error_starts():
    gt = square_path(400)
    est = transform(gt, 0.7, np.array([2.0, -1.0, 0.0]))  # other frame, same shape
    late = est.t >= 20.0
    est.xyz[late, 0] += 1.0  # 1 m jump at t = 20 s
    rows = error_timeline(est, gt, period=5.0)
    times = [r[0] for r in rows]
    assert times[:3] == [0.0, 5.0, 10.0] and times[-1] == pytest.approx(gt.t[-1])
    errors = {round(r[0]): r[5] for r in rows}
    assert errors[5] < errors[25]  # the jump shows up after t = 20 s
    with pytest.raises(ValueError):
        error_timeline(est.subset(slice(0, 2)), gt)
