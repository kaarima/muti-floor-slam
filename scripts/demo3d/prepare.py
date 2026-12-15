#!/usr/bin/env python3
"""Plans the 3D demo video from a core simulator run (step 1 of 3).

  scripts/demo3d/prepare.py RUN_DIR PLAN.json [--fps 30] [--drive-speed 10] [--lift-speed 3]

RUN_DIR comes from `mfslam_run_sim RUN_DIR SEED --save-scans`. Writes one JSON
file that scene.py (inside Blender) renders and finish.py overlays:

  walls      the true walls and furniture of each floor (walls/floor_k.txt)
  map        per floor, the scan points mfslam put in that floor's map, at
             its online pose estimate, each with the time it appeared
             (5 cm voxels, first hit kept)
  path       per floor, the online estimate of the path, with times
  frames     per video frame: simulated time, robot pose (online estimate),
             current floor, the current scan's hits, the camera, HUD values

Everything the video shows about the robot comes from what mfslam estimated
online (estimate.tum, floors.csv), not from the ground truth. Floors are drawn
FLOOR_GAP apart instead of 3 m so the camera can look between them.
"""

import argparse
import json
import math
import os

import numpy as np

FLOOR_HEIGHT = 3.0    # m, simulator
FLOOR_GAP = 6.0       # m, drawn
LIFT_XY = (1.0, 7.0)
BUILDING_CENTRE = (15.0, 7.0)
INTRO, OUTRO = 5.0, 8.0   # video seconds


def load_run(run_dir):
    est = np.loadtxt(os.path.join(run_dir, 'estimate.tum'))
    gt = np.loadtxt(os.path.join(run_dir, 'ground_truth.tum'))
    t = est[:, 0]
    # The estimate's frame is the start pose; put it in the building's frame
    # with the start pose (known, as for any robot that starts mapping somewhere).
    x0, y0 = gt[0, 1], gt[0, 2]
    yaw0 = 2.0 * math.atan2(gt[0, 6], gt[0, 7])
    c, s = math.cos(yaw0), math.sin(yaw0)
    ex = x0 + c * est[:, 1] - s * est[:, 2]
    ey = y0 + s * est[:, 1] + c * est[:, 2]
    ez = est[:, 3]
    eyaw = yaw0 + 2.0 * np.arctan2(est[:, 6], est[:, 7])
    changes = np.loadtxt(os.path.join(run_dir, 'floors.csv'), ndmin=2)
    floor = np.zeros(len(t), int)
    for ct, f in changes:
        floor[t >= ct - 1e-6] = int(f)
    scans = []
    with open(os.path.join(run_dir, 'scans.txt')) as f:
        for line in f:
            v = np.array(line.split(), float)
            r = v[3:]
            ang = v[1] + v[2] * np.arange(len(r))
            ok = (r > 0.05) & (r < 11.9)
            scans.append((r[ok], ang[ok]))
    walls = {}
    for k in sorted(set(floor.tolist())):
        path = os.path.join(run_dir, 'walls', f'floor_{k}.txt')
        walls[k] = np.loadtxt(path, ndmin=2).tolist() if os.path.exists(path) else []
    baro = np.loadtxt(os.path.join(run_dir, 'barometer.txt'), ndmin=2)
    return dict(t=t, x=ex, y=ey, z=ez, yaw=eyaw, floor=floor, changes=changes, scans=scans,
                walls=walls, gt=gt, baro=baro)


def split_walls(segments):
    """Splits a floor's segments into walls and furniture: chains of 3 or 4
    consecutive segments that close on themselves are furniture outlines
    (polygons, unless larger than 20 m2), everything else is a wall."""
    walls, furniture, i = [], [], 0
    segs = [tuple(s) for s in segments]
    while i < len(segs):
        closed = None
        for n in (4, 3):
            chain = segs[i:i + n]
            if len(chain) == n and all(abs(chain[j][2] - chain[j + 1][0]) < 1e-6 and
                                       abs(chain[j][3] - chain[j + 1][1]) < 1e-6 for j in range(n - 1)) \
                    and abs(chain[-1][2] - chain[0][0]) < 1e-6 and abs(chain[-1][3] - chain[0][1]) < 1e-6:
                closed = n
                break
        if closed:
            pts = segs[i:i + closed]
            area = 0.5 * abs(sum(a[0] * a[3] - a[2] * a[1] for a in pts))
            if area > 20.0:  # the building's outline, not furniture
                closed = None
        if closed:
            furniture.append([[c[0], c[1]] for c in segs[i:i + closed]])
            i += closed
        else:
            walls.append(list(segs[i]))
            i += 1
    return walls, furniture


def lift_rides(gt):
    """[(start, end)] of the true lift rides (height changing)."""
    t, z = gt[:, 0], gt[:, 3]
    moving = np.abs(np.gradient(z, t)) > 0.02
    rides, start = [], None
    for i, m in enumerate(moving):
        if m and start is None:
            start = t[i]
        if not m and start is not None:
            rides.append((start, t[i]))
            start = None
    return [(float(a), float(b)) for a, b in rides if b - a > 1.0]


def time_map(t_end, rides, fps, drive_speed, lift_speed):
    """Simulated time of every video frame: INTRO s frozen at 0, then the run
    at drive_speed (lift_speed during rides, eased), then OUTRO s frozen."""
    sim, v = [], 0.0
    for _ in range(int(INTRO * fps)):
        sim.append(0.0)
    while v < t_end:
        sim.append(v)
        speed = drive_speed
        for a, b in rides:
            # Ease into and out of slow motion over 3 simulated seconds.
            d = max(a - 3 - v, v - b - 3, 0.0) if not (a <= v <= b) else 0.0
            if d < 3.0:
                w = 0.5 + 0.5 * math.cos(math.pi * d / 3.0)
                speed = min(speed, drive_speed + (lift_speed - drive_speed) * w)
        v += speed / fps
    for _ in range(int(OUTRO * fps)):
        sim.append(t_end)
    return np.array(sim)


def voxel_map(run, k, voxel=0.05, stride=1):
    """Scan points of floor k at the online estimate, first-seen time per voxel."""
    seen = {}
    for i in range(0, len(run['t']), stride):
        if run['floor'][i] != k or abs(run['z'][i] - k * FLOOR_HEIGHT) > 0.3:
            continue  # other floor, or riding the lift
        r, a = run['scans'][i]
        th = run['yaw'][i] + a
        px = run['x'][i] + r * np.cos(th)
        py = run['y'][i] + r * np.sin(th)
        for key in zip(np.round(px / voxel).astype(int).tolist(), np.round(py / voxel).astype(int).tolist()):
            if key not in seen:
                seen[key] = run['t'][i]
    pts = sorted(((kx * voxel, ky * voxel, tt) for (kx, ky), tt in seen.items()), key=lambda p: p[2])
    return [[round(x, 3), round(y, 3), round(tt, 2)] for x, y, tt in pts]


def gaussian_smooth(a, sigma):
    """Gaussian smoothing along axis 0 with edge padding (sigma in samples)."""
    if sigma <= 0:
        return a
    n = int(3 * sigma) + 1
    k = np.exp(-0.5 * (np.arange(-n, n + 1) / sigma) ** 2)
    k /= k.sum()
    pad = np.concatenate([np.repeat(a[:1], n, 0), a, np.repeat(a[-1:], n, 0)])
    return np.stack([np.convolve(pad[:, j], k, mode='valid') for j in range(a.shape[1])], 1)


def camera_plan(sim, rx, ry, rz, ryaw, rides, t_end, fps):
    """Camera position and look-at per frame: an orbit of the building for the
    intro and outro, a drone shot following the robot on the floors, and a side
    shot of the shaft during lift rides; blended and smoothed into one take."""
    n = len(sim)
    vt = np.arange(n) / fps
    top = 2 * FLOOR_GAP
    cx, cy = BUILDING_CENTRE
    # Orbit (intro: descending; outro: rising and pulling out).
    ang = 0.35 + 0.12 * vt
    rad = np.where(vt < INTRO, 34 - 2.0 * vt, 30 + 1.0 * np.maximum(0, vt - vt[-1] + OUTRO))
    orbit_pos = np.stack([cx + rad * np.cos(ang - math.pi / 2 - 0.6), cy + rad * np.sin(ang - math.pi / 2 - 0.6),
                          np.where(vt < INTRO, 30 - 1.6 * vt, 19 + 1.2 * np.maximum(0, vt - vt[-1] + OUTRO))], 1)
    orbit_look = np.stack([np.full(n, cx), np.full(n, cy), np.full(n, top * 0.45)], 1)
    # Drone: behind and above the robot along its smoothed heading, slowly swinging.
    head = np.unwrap(ryaw)
    head = gaussian_smooth(head[:, None], 4.0 * fps)[:, 0]
    swing = 0.5 * np.sin(vt * 0.11)
    # Stays under the next floor's slab (FLOOR_GAP above): 4.2 m up, 6.5 m back.
    d = 6.5
    drone_pos = np.stack([rx - d * np.cos(head + 0.55 + swing), ry - d * np.sin(head + 0.55 + swing), rz + 4.2], 1)
    drone_look = np.stack([rx + 1.2 * np.cos(head), ry + 1.2 * np.sin(head), rz + 0.3], 1)
    # Lift: from the west-south-west, just above the robot, so that the slab it
    # rides past crosses the view only while the robot passes it.
    lift_pos = np.stack([np.full(n, LIFT_XY[0] - 5.5), np.full(n, LIFT_XY[1] - 4.5), rz + 1.0], 1)
    lift_look = np.stack([np.full(n, LIFT_XY[0] + 1.5), np.full(n, LIFT_XY[1]), rz + 0.5], 1)
    # Weights: orbit in intro/outro, lift around rides, drone otherwise.
    w_orbit = np.clip(np.maximum(INTRO + 1.5 - vt, vt - (vt[-1] - OUTRO)) / 1.5, 0, 1)
    w_lift = np.zeros(n)
    for a, b in rides:
        inside = np.clip(np.minimum(sim - (a - 4.0), (b + 3.0) - sim) / 3.0, 0, 1)
        w_lift = np.maximum(w_lift, inside)
    w_lift *= 1 - w_orbit
    w_drone = 1 - w_orbit - w_lift
    pos = w_orbit[:, None] * orbit_pos + w_lift[:, None] * lift_pos + w_drone[:, None] * drone_pos
    look = w_orbit[:, None] * orbit_look + w_lift[:, None] * lift_look + w_drone[:, None] * drone_look
    pos = gaussian_smooth(pos, 0.6 * fps)
    look = gaussian_smooth(look, 0.4 * fps)
    return pos, look


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir')
    ap.add_argument('plan')
    ap.add_argument('--fps', type=int, default=30)
    ap.add_argument('--drive-speed', type=float, default=10.0)
    ap.add_argument('--lift-speed', type=float, default=3.0)
    args = ap.parse_args()

    run = load_run(args.run_dir)
    t = run['t']
    rides = lift_rides(run['gt'])
    sim = time_map(t[-1], rides, args.fps, args.drive_speed, args.lift_speed)
    idx = np.clip(np.searchsorted(t, sim, side='right') - 1, 0, len(t) - 1)
    # Robot pose, interpolated between estimates for smooth motion.
    nxt = np.minimum(idx + 1, len(t) - 1)
    span = np.maximum(t[nxt] - t[idx], 1e-9)
    f = np.clip((sim - t[idx]) / span, 0, 1)
    rx = run['x'][idx] + f * (run['x'][nxt] - run['x'][idx])
    ry = run['y'][idx] + f * (run['y'][nxt] - run['y'][idx])
    rz_true = run['z'][idx] + f * (run['z'][nxt] - run['z'][idx])
    dyaw = np.arctan2(np.sin(run['yaw'][nxt] - run['yaw'][idx]), np.cos(run['yaw'][nxt] - run['yaw'][idx]))
    ryaw = run['yaw'][idx] + f * dyaw
    rz = rz_true * FLOOR_GAP / FLOOR_HEIGHT
    cam_pos, cam_look = camera_plan(sim, rx, ry, rz, ryaw, rides, t[-1], args.fps)

    baro_t, baro_z = run['baro'][:, 0], run['baro'][:, 1]
    frames = []
    for i, s in enumerate(sim):
        j = int(idx[i])
        r, a = run['scans'][j]
        keep = slice(None, None, 2)
        riding = any(a0 <= s <= b0 for a0, b0 in rides)
        frames.append({
            't': round(float(s), 3),
            'robot': [round(float(rx[i]), 3), round(float(ry[i]), 3), round(float(rz[i]), 3),
                      round(float(ryaw[i]), 4)],
            'z_est': round(float(rz_true[i]), 3),
            'baro': round(float(np.interp(s, baro_t, baro_z)), 3),
            'floor': int(run['floor'][j]),
            'riding': riding,
            # Scan hits in the robot frame (every second beam).
            'scan': [[round(float(rr), 2), round(float(aa), 3)] for rr, aa in zip(r[keep], a[keep])]
            if 0 < i and s < t[-1] - 0.05 else [],
            'cam': [round(float(v), 3) for v in cam_pos[i]],
            'look': [round(float(v), 3) for v in cam_look[i]],
        })

    floors = sorted(run['walls'])
    plan = {
        'fps': args.fps, 'floor_gap': FLOOR_GAP, 'floor_height': FLOOR_HEIGHT, 'lift': LIFT_XY,
        'intro': INTRO, 'outro': OUTRO, 'rides': rides, 't_end': float(t[-1]),
        'changes': run['changes'].tolist(),
        'walls': {str(k): split_walls(run['walls'][k])[0] for k in floors},
        'furniture': {str(k): split_walls(run['walls'][k])[1] for k in floors},
        'map': {str(k): voxel_map(run, k) for k in floors},
        'path': {str(k): [[round(float(run['x'][i]), 3), round(float(run['y'][i]), 3), round(float(t[i]), 2)]
                          for i in range(0, len(t), 2) if run['floor'][i] == k
                          and abs(run['z'][i] - k * FLOOR_HEIGHT) < 0.3] for k in floors},
        'frames': frames,
    }
    with open(args.plan, 'w') as fh:
        json.dump(plan, fh, separators=(',', ':'))
    print(f'{len(frames)} frames ({len(frames) / args.fps:.1f} s), lift rides {rides}, '
          f'map points {[len(plan["map"][str(k)]) for k in floors]}')


if __name__ == '__main__':
    main()
