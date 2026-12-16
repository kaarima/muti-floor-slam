#!/usr/bin/env python3
"""Exports a log of the MIT Stata Center dataset to the open benchmark format.

  eval/real/stata_export.py BAG OUT_DIR [--gt PART.gt.laser.poses ...] [--rate 10]

The MIT Stata Center dataset (Fallon et al., IJRR 2013; CC BY 3.0) was
recorded by a PR2 robot driving through the Stata Center at MIT, a 10-storey
building, with elevator rides between floors. The PR2's base laser (Hokuyo
UTM-30LX, 270 degrees, 30 m, 40 Hz) is a planar 2D LiDAR mounted level about
0.25 m above the floor, which is what mfslam expects.

Written to OUT_DIR (all poses are poses of the base laser, so the scan frame is
the robot frame, as in the simulated sequences):

  scans.txt          base laser, every 40/rate-th scan: "t angle_min angle_increment ranges..."
  odometry.tum       raw wheel odometry at the scan times, moved to the laser frame
  altitude_imu.txt   "t height": a height signal from the torso IMU's vertical
                     acceleration while the wheels are still (the PR2 has no
                     barometer, see inertial_height())
  ground_truth.tum   the dataset's ground truth laser poses (--gt), when given
  info.txt           what was found in the bag

Needs `pip install rosbags numpy`.
"""

import argparse
import math
import os
import sys

import numpy as np

G = 9.80665


def quat_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def stamp(msg):
    return msg.header.stamp.sec + 1e-9 * msg.header.stamp.nanosec


def se2_compose(a, b):
    """a * b for SE(2) poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2])))


def interp_pose(ts, xs, ys, yaws, t):
    i = int(np.searchsorted(ts, t))
    if i <= 0 or i >= len(ts):
        return None
    if ts[i] - ts[i - 1] > 0.5:  # gap in the odometry
        return None
    w = (t - ts[i - 1]) / (ts[i] - ts[i - 1])
    dyaw = math.atan2(math.sin(yaws[i] - yaws[i - 1]), math.cos(yaws[i] - yaws[i - 1]))
    return (xs[i - 1] + w * (xs[i] - xs[i - 1]), ys[i - 1] + w * (ys[i] - ys[i - 1]), yaws[i - 1] + w * dyaw)


def standstills(ot, ox, oy, oyaw, v_max=0.02, w_max=0.02, min_duration=1.0):
    """Time intervals (start, end) in which the wheels did not move."""
    dt = np.diff(ot)
    dt[dt <= 0] = 1e-3
    speed = np.hypot(np.diff(ox), np.diff(oy)) / dt
    rate = np.abs(np.diff(oyaw)) / dt
    still = (speed < v_max) & (rate < w_max)
    out, k = [], 0
    while k < len(still):
        if not still[k]:
            k += 1
            continue
        j = k
        while j < len(still) and still[j]:
            j += 1
        if ot[j] - ot[k] >= min_duration:
            out.append((ot[k], ot[j]))
        k = j
    return out


def inertial_height(t, acc, still):
    """Height signal from the IMU's accelerometer and the wheel odometry.

    The PR2 has no barometer, so mfslam's height signal is made from the torso
    IMU, with the constraint every wheeled robot on flat floors gives for
    free: while its wheels turn, its vertical speed is zero. Height can only
    change while the wheels are still (standing, or riding a lift). For every
    such standstill (still: list of (start, end)), the specific force along
    gravity (direction: mean acceleration over the standstill) minus its median
    over the standstill is integrated to a vertical speed; the speed must be
    zero at both ends (the robot stands on a floor), so its linear drift is
    removed (zero-velocity update, as in foot-mounted inertial navigation),
    and the height is its integral. Between standstills the height is constant.

    This is not causal within a standstill: the height of a ride is known when
    the robot drives off the lift (a barometer would give it during the ride).
    """
    h = np.zeros(len(t))
    level = 0.0
    k0 = 0
    for a, b in still:
        i0, i1 = np.searchsorted(t, a), np.searchsorted(t, b)
        h[k0:i0] = level
        if i1 - i0 > 20:
            seg_t, seg_a = t[i0:i1], acc[i0:i1]
            gdir = seg_a.mean(axis=0)
            gdir /= np.linalg.norm(gdir)
            av = seg_a @ gdir
            av -= np.median(av)
            dt = np.diff(seg_t, prepend=seg_t[0])
            v = np.cumsum(av * dt)
            v -= v[-1] * (seg_t - seg_t[0]) / max(1e-6, seg_t[-1] - seg_t[0])
            seg_h = level + np.cumsum(v * dt)
            h[i0:i1] = seg_h
            level = float(seg_h[-1])
        else:
            h[i0:i1] = level
        k0 = i1
    h[k0:] = level
    return h


def read_gt(paths):
    """The dataset's .gt.laser.poses files: one pose per line, time first.

    The column layout is detected from the first data line: time (s, or us if
    larger than 1e12), then x y z and either a quaternion (7 values) or roll
    pitch yaw (6 values). Returns sorted rows (t, x, y, yaw).
    """
    rows = []
    for path in paths:
        with open(path) as f:
            for line in f:
                parts = line.replace(',', ' ').split()
                if not parts or not parts[0].replace('.', '', 1).replace('e', '', 1).replace('+', '').isdigit():
                    continue
                vals = [float(v) for v in parts]
                t = vals[0] / 1e6 if vals[0] > 1e12 else vals[0]
                rest = vals[1:]
                if len(rest) >= 7:   # x y z qw qx qy qz or x y z qx qy qz qw
                    x, y = rest[0], rest[1]
                    q = rest[3:7]
                    # the larger of the two candidate scalar parts is the w for a mostly-level robot
                    if abs(q[0]) >= abs(q[3]):
                        w, qx, qy, qz = q
                    else:
                        qx, qy, qz, w = q
                    yaw = math.atan2(2 * (w * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
                elif len(rest) >= 6:  # x y z roll pitch yaw
                    x, y, yaw = rest[0], rest[1], rest[5]
                elif len(rest) >= 3:  # x y yaw
                    x, y, yaw = rest[0], rest[1], rest[2]
                else:
                    continue
                rows.append((t, x, y, yaw))
    rows.sort()
    return rows


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--gt', nargs='*', default=[], help='ground truth .gt.laser.poses files of this log')
    ap.add_argument('--rate', type=float, default=10.0, help='scan rate to keep (Hz)')
    args = ap.parse_args()

    from rosbags.highlevel import AnyReader
    from pathlib import Path

    os.makedirs(args.out, exist_ok=True)
    info = []
    with AnyReader([Path(args.bag)]) as reader:
        topics = {c.topic: c.msgtype for c in reader.connections}
        info.append('topics: ' + ', '.join(f'{k} ({v})' for k, v in sorted(topics.items())))
        scan_topic = '/base_scan'
        odom_topic = next((t for t in ('/base_odometry/odom', '/base_odometry/odm') if t in topics), None)
        imu_topic = '/torso_lift_imu/data' if '/torso_lift_imu/data' in topics else None
        info.append(f'scan {scan_topic}, odometry {odom_topic}, imu {imu_topic}')
        if scan_topic not in topics or odom_topic is None:
            print('\n'.join(info))
            sys.exit('missing scan or odometry topic')

        # Pass 1: odometry, IMU and the base -> laser transform.
        ot, ox, oy, oyaw = [], [], [], []
        it, ia = [], []
        base_laser = None
        wanted = [c for c in reader.connections if c.topic in (odom_topic, imu_topic, '/tf', '/tf_static')]
        for conn, _, raw in reader.messages(connections=wanted):
            msg = reader.deserialize(raw, conn.msgtype)
            if conn.topic == odom_topic:
                p = msg.pose.pose
                ot.append(stamp(msg)); ox.append(p.position.x); oy.append(p.position.y); oyaw.append(quat_yaw(p.orientation))
            elif conn.topic == imu_topic:
                a = msg.linear_acceleration
                it.append(stamp(msg)); ia.append((a.x, a.y, a.z))
            elif base_laser is None:
                for tr in msg.transforms:
                    if tr.child_frame_id.lstrip('/') == 'base_laser_link' and tr.header.frame_id.lstrip('/') == 'base_link':
                        q = tr.transform.translation
                        base_laser = (q.x, q.y, quat_yaw(tr.transform.rotation))
                        info.append(f'base_link -> base_laser_link: x {q.x:.3f} y {q.y:.3f} z {q.z:.3f} '
                                    f'yaw {base_laser[2]:.4f}')
        if base_laser is None:
            base_laser = (0.275, 0.0, 0.0)  # PR2 URDF value
            info.append('base_laser_link not in /tf: using the PR2 URDF offset x 0.275')
        order = np.argsort(ot)
        ot = np.asarray(ot)[order]; ox = np.asarray(ox)[order]; oy = np.asarray(oy)[order]
        oyaw = np.unwrap(np.asarray(oyaw)[order])
        info.append(f'odometry: {len(ot)} messages, {ot[-1] - ot[0]:.1f} s')

        # Height signal from the IMU.
        if it:
            order = np.argsort(it)
            it = np.asarray(it)[order]; ia = np.asarray(ia)[order]
            still = standstills(ot, ox, oy, oyaw)
            h = inertial_height(it, ia, still)
            info.append(f'wheels still: {len(still)} intervals, {sum(b - a for a, b in still):.0f} s')
            info.append(f'imu acceleration norm: mean {np.linalg.norm(ia, axis=1).mean():.3f} m/s^2')
            for a, b in still:
                i0, i1 = np.searchsorted(it, a), np.searchsorted(it, b)
                if i1 - i0 < 2:
                    continue
                lv = h[max(0, i0 - 1)]
                info.append(f'  still {a - ot[0]:7.1f}..{b - ot[0]:7.1f} s ({b - a:5.1f} s): height '
                            f'{lv:6.2f} -> {h[i1 - 1]:6.2f} m, peak change {np.abs(h[i0:i1] - lv).max():5.2f} m')
            with open(os.path.join(args.out, 'altitude_imu.txt'), 'w') as f:
                f.write('# t height (m), from the torso IMU (eval/real/stata_export.py inertial_height)\n')
                step = max(1, int(round(len(it) / max(1.0, it[-1] - it[0]) / 20.0)))  # about 20 Hz
                for k in range(0, len(it), step):
                    f.write(f'{it[k]:.3f} {h[k]:.4f}\n')
            info.append(f'imu: {len(it)} messages, height range {h.min():.2f}..{h.max():.2f} m')

        # Pass 2: scans, decimated to --rate, with odometry at their times.
        n_in = n_out = 0
        last_t = -1e9
        scan_conns = [c for c in reader.connections if c.topic == scan_topic]
        with open(os.path.join(args.out, 'scans.txt'), 'w') as fs, open(os.path.join(args.out, 'odometry.tum'), 'w') as fo:
            for conn, _, raw in reader.messages(connections=scan_conns):
                msg = reader.deserialize(raw, conn.msgtype)
                n_in += 1
                t = stamp(msg)
                if t - last_t < 1.0 / args.rate - 0.005:
                    continue
                pose = interp_pose(ot, ox, oy, oyaw, t)
                if pose is None:
                    continue
                last_t = t
                lp = se2_compose(pose, base_laser)
                r = np.asarray(msg.ranges, dtype=float)
                r[~np.isfinite(r) | (r < msg.range_min) | (r > msg.range_max)] = 0.0
                fs.write(f'{t:.4f} {msg.angle_min:.9f} {msg.angle_increment:.9f} ' + ' '.join(f'{v:.3f}' for v in r) + '\n')
                fo.write(f'{t:.4f} {lp[0]:.5f} {lp[1]:.5f} 0 0 0 {math.sin(lp[2] / 2):.7f} {math.cos(lp[2] / 2):.7f}\n')
                n_out += 1
        info.append(f'scans: {n_in} in the bag, {n_out} written at {args.rate:g} Hz')

    if args.gt:
        rows = read_gt(args.gt)
        with open(os.path.join(args.out, 'ground_truth.tum'), 'w') as f:
            for t, x, y, yaw in rows:
                f.write(f'{t:.4f} {x:.5f} {y:.5f} 0 0 0 {math.sin(yaw / 2):.7f} {math.cos(yaw / 2):.7f}\n')
        if rows:
            info.append(f'ground truth: {len(rows)} poses, t {rows[0][0]:.1f}..{rows[-1][0]:.1f}')
            gt_t = np.array([r[0] for r in rows])
            gaps = np.diff(gt_t)
            for k in np.nonzero(gaps > 5.0)[0]:
                info.append(f'  ground truth gap {gt_t[k]:.1f}..{gt_t[k + 1]:.1f} ({gaps[k]:.0f} s, not on the ground truth floor)')
            for path in args.gt:
                with open(path) as f:
                    head = [next(f, '').rstrip() for _ in range(3)]
                info.append(f'  {os.path.basename(path)} first lines: ' + ' | '.join(head))
    with open(os.path.join(args.out, 'info.txt'), 'w') as f:
        f.write('\n'.join(info) + '\n')
    print('\n'.join(info))


if __name__ == '__main__':
    main()
