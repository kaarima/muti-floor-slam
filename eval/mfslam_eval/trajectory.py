"""Trajectory evaluation for multi-floor SLAM: ATE, RPE and floor labels.

Trajectories are TUM files ("t x y z qx qy qz qw" per line). Ground robots
keep roll and pitch observable from gravity, so trajectories are aligned with
a 4-DoF transform (yaw + translation), like the estimator itself; no scale.

References:
- Sturm et al., "A benchmark for the evaluation of RGB-D SLAM systems", IROS 2012
  (ATE, RPE, TUM format).
- Umeyama, "Least-squares estimation of transformation parameters between two
  point patterns", TPAMI 1991 (closed-form alignment; here its 2D, no-scale case).
"""

import math
from dataclasses import dataclass

import numpy as np


@dataclass
class Trajectory:
    t: np.ndarray    # (N,) seconds
    xyz: np.ndarray  # (N, 3) metres
    yaw: np.ndarray  # (N,) radians

    def __len__(self):
        return len(self.t)

    def subset(self, idx):
        return Trajectory(self.t[idx], self.xyz[idx], self.yaw[idx])


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


def yaw_from_quaternion(qx, qy, qz, qw):
    return np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))


def load_tum(path):
    rows = []
    with open(path) as f:
        for line in f:
            line = line.strip()
            if not line or line.startswith('#'):
                continue
            v = [float(x) for x in line.split()]
            if len(v) != 8:
                raise ValueError(f'{path}: expected 8 values per line, got {len(v)}')
            rows.append(v)
    if not rows:
        return Trajectory(np.zeros(0), np.zeros((0, 3)), np.zeros(0))
    a = np.array(rows)
    order = np.argsort(a[:, 0], kind='stable')
    a = a[order]
    return Trajectory(a[:, 0], a[:, 1:4], yaw_from_quaternion(a[:, 4], a[:, 5], a[:, 6], a[:, 7]))


def save_tum(path, traj):
    with open(path, 'w') as f:
        for t, p, y in zip(traj.t, traj.xyz, traj.yaw):
            f.write(f'{t:.9f} {p[0]:.6f} {p[1]:.6f} {p[2]:.6f} 0 0 {math.sin(y / 2):.9f} {math.cos(y / 2):.9f}\n')


def associate(t_a, t_b, max_dt=0.05):
    """Pairs (i, j) with |t_a[i] - t_b[j]| <= max_dt, nearest neighbour in b for
    each a, each b used at most once. Both arrays sorted ascending."""
    t_a, t_b = np.asarray(t_a), np.asarray(t_b)
    if len(t_a) == 0 or len(t_b) == 0:
        return np.zeros(0, int), np.zeros(0, int)
    j = np.clip(np.searchsorted(t_b, t_a), 1, len(t_b) - 1) if len(t_b) > 1 else np.zeros(len(t_a), int)
    if len(t_b) > 1:
        left_closer = np.abs(t_a - t_b[j - 1]) <= np.abs(t_a - t_b[j])
        j = np.where(left_closer, j - 1, j)
    ok = np.abs(t_a - t_b[j]) <= max_dt
    ia, jb = np.nonzero(ok)[0], j[ok]
    _, first = np.unique(jb, return_index=True)  # drop duplicate uses of b
    keep = np.sort(first)
    return ia[keep], jb[keep]


def align_4dof(est, gt):
    """Yaw rotation R and translation t minimising sum |R est + t - gt|^2 over
    positions (x, y by Umeyama in 2D, z by the mean offset). Returns
    (yaw, t (3,))."""
    a, b = est.xyz, gt.xyz
    ma, mb = a.mean(axis=0), b.mean(axis=0)
    a2, b2 = a[:, :2] - ma[:2], b[:, :2] - mb[:2]
    h = a2.T @ b2  # 2x2 cross-covariance
    yaw = math.atan2(h[0, 1] - h[1, 0], h[0, 0] + h[1, 1])
    c, s = math.cos(yaw), math.sin(yaw)
    r = np.array([[c, -s], [s, c]])
    t = np.empty(3)
    t[:2] = mb[:2] - r @ ma[:2]
    t[2] = mb[2] - ma[2]
    return yaw, t


def alignment(est, gt, max_dt=0.05):
    """The 4-DoF alignment ate() uses: (yaw, t) taking the estimate's frame to
    the ground truth's. Also maps an estimated map into ground-truth coordinates."""
    i, j = associate(est.t, gt.t, max_dt)
    if len(i) < 3:
        raise ValueError(f'only {len(i)} matching timestamps')
    return align_4dof(est.subset(i), gt.subset(j))


def transform(traj, yaw, t):
    c, s = math.cos(yaw), math.sin(yaw)
    xyz = traj.xyz.copy()
    xyz[:, 0] = c * traj.xyz[:, 0] - s * traj.xyz[:, 1] + t[0]
    xyz[:, 1] = s * traj.xyz[:, 0] + c * traj.xyz[:, 1] + t[1]
    xyz[:, 2] = traj.xyz[:, 2] + t[2]
    return Trajectory(traj.t.copy(), xyz, wrap(traj.yaw + yaw))


@dataclass
class AteResult:
    rmse: float
    mean: float
    median: float
    max: float
    rmse_xy: float
    rmse_z: float
    yaw_rmse: float  # rad
    pairs: int


def planar(traj):
    """Copy with z set to 0 (for 2D SLAM systems that do not estimate it)."""
    xyz = traj.xyz.copy()
    xyz[:, 2] = 0.0
    return Trajectory(traj.t.copy(), xyz, traj.yaw.copy())


def ate(est, gt, max_dt=0.05, align=True):
    """Absolute trajectory error after (optional) 4-DoF alignment."""
    i, j = associate(est.t, gt.t, max_dt)
    if len(i) < 3:
        raise ValueError(f'only {len(i)} matching timestamps')
    e, g = est.subset(i), gt.subset(j)
    if align:
        e = transform(e, *align_4dof(e, g))
    d = e.xyz - g.xyz
    n = np.linalg.norm(d, axis=1)
    return AteResult(
        rmse=float(np.sqrt(np.mean(n ** 2))), mean=float(n.mean()), median=float(np.median(n)), max=float(n.max()),
        rmse_xy=float(np.sqrt(np.mean(np.sum(d[:, :2] ** 2, axis=1)))), rmse_z=float(np.sqrt(np.mean(d[:, 2] ** 2))),
        yaw_rmse=float(np.sqrt(np.mean(wrap(e.yaw - g.yaw) ** 2))), pairs=len(i))


def error_timeline(est, gt, period=5.0, max_dt=0.05):
    """Aligned estimate next to ground truth about every `period` seconds, to see
    when an error appears. Rows: (t, gt Trajectory row, aligned estimate row,
    position error). Uses the same alignment as ate()."""
    i, j = associate(est.t, gt.t, max_dt)
    if len(i) < 3:
        raise ValueError(f'only {len(i)} matching timestamps')
    e, g = est.subset(i), gt.subset(j)
    e = transform(e, *align_4dof(e, g))
    rows, next_t = [], -math.inf
    for k in range(len(g)):
        if g.t[k] >= next_t or k == len(g) - 1:
            rows.append((float(g.t[k]), g.xyz[k].copy(), float(g.yaw[k]), e.xyz[k].copy(), float(e.yaw[k]),
                         float(np.linalg.norm(e.xyz[k] - g.xyz[k]))))
            next_t = g.t[k] + period
    return rows


@dataclass
class RpeResult:
    trans_rmse: float  # m per segment
    trans_percent: float  # 100 * mean(|error|) / delta
    yaw_rmse: float  # rad per segment
    segments: int


def _relative(xyz, yaw, i, j):
    """Pose j in the frame of pose i (planar rotation, z difference)."""
    c, s = math.cos(yaw[i]), math.sin(yaw[i])
    d = xyz[j] - xyz[i]
    return np.array([c * d[0] + s * d[1], -s * d[0] + c * d[1], d[2]]), wrap(yaw[j] - yaw[i])


def rpe(est, gt, delta=1.0, max_dt=0.05):
    """Relative pose error over segments of `delta` metres of ground-truth path
    (KITTI-style, distance based). No alignment needed."""
    i, j = associate(est.t, gt.t, max_dt)
    e, g = est.subset(i), gt.subset(j)
    if len(g) < 2:
        raise ValueError('not enough matching poses')
    dist = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(g.xyz, axis=0), axis=1))])
    t_err, r_err = [], []
    for a in range(len(g)):
        b = np.searchsorted(dist, dist[a] + delta)
        if b >= len(g):
            break
        de, ye = _relative(e.xyz, e.yaw, a, b)
        dg, yg = _relative(g.xyz, g.yaw, a, b)
        t_err.append(np.linalg.norm(de - dg))
        r_err.append(wrap(ye - yg))
    if not t_err:
        raise ValueError(f'trajectory shorter than delta = {delta} m')
    t_err, r_err = np.array(t_err), np.array(r_err)
    return RpeResult(trans_rmse=float(np.sqrt(np.mean(t_err ** 2))), trans_percent=float(100 * t_err.mean() / delta),
                     yaw_rmse=float(np.sqrt(np.mean(r_err ** 2))), segments=len(t_err))


def floor_of_height(z, floor_heights, tolerance=0.3):
    """Floor index for each height, -1 between floors."""
    z = np.asarray(z)
    out = np.full(z.shape, -1, int)
    for k, h in enumerate(floor_heights):
        out[np.abs(z - h) <= tolerance] = k
    return out


@dataclass
class FloorResult:
    accuracy: float     # fraction of on-floor ground-truth samples with the right label
    samples: int
    wrong: int
    sequence: list      # estimated floor labels in order of change


def floor_accuracy(floor_events, gt, floor_heights, tolerance=0.3, grace=5.0):
    """floor_events: list of (t, floor) when the estimate changed floor (first
    entry = start). Ground-truth samples less than `grace` seconds after a
    true floor change are skipped (detection needs the robot to be level again)."""
    ev = sorted(floor_events)
    if not ev:
        raise ValueError('no floor events')
    times = np.array([t for t, _ in ev])
    floors = np.array([f for _, f in ev])
    true_floor = floor_of_height(gt.xyz[:, 2], floor_heights, tolerance)
    # Last time each sample's true floor started (to apply the grace period).
    change_t = np.full(len(gt), gt.t[0] - 1e9)
    for k in range(1, len(gt)):
        change_t[k] = gt.t[k] if true_floor[k] != true_floor[k - 1] else change_t[k - 1]
    mask = (true_floor >= 0) & (gt.t - change_t >= grace) & (gt.t >= times[0])
    idx = np.searchsorted(times, gt.t[mask], side='right') - 1
    est = floors[np.clip(idx, 0, len(floors) - 1)]
    wrong = int(np.sum(est != true_floor[mask]))
    n = int(mask.sum())
    seq = [int(floors[0])] + [int(f) for k, f in enumerate(floors[1:], 1) if f != floors[k - 1]]
    return FloorResult(accuracy=1.0 - wrong / n if n else 0.0, samples=n, wrong=wrong, sequence=seq)
