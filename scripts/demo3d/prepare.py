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
INTRO, OUTRO = 7.0, 17.0  # video seconds
# Outro, in seconds from its start: the building sinks away, the floor maps
# fall onto one plane (what a single 2D map would hold), spring back apart,
# the lift links between them light up, then the end card.
OUTRO_DISSOLVE = (0.0, 1.5)
OUTRO_COLLAPSE = (1.5, 4.0)
OUTRO_SPLIT = (6.5, 8.5)
OUTRO_LINKS = (8.5, 10.5)
OUTRO_CARD = 11.5
MIN_CAM_DIST = 3.4   # m, chase camera never closer to the robot than this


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


def smooth01(x):
    x = np.clip(x, 0.0, 1.0)
    return x * x * (3 - 2 * x)


def outro_phase(u, span):
    return smooth01((u - span[0]) / (span[1] - span[0]))


def outro_collapse(u):
    """1 while the floor maps lie on one plane, 0 when stacked."""
    return outro_phase(u, OUTRO_COLLAPSE) * (1 - outro_phase(u, OUTRO_SPLIT))


def camera_plan(sim, rx, ry, rz, ryaw, rides, changes, t_end, fps):
    """Camera position and look-at per frame: an orbit of the building for the
    intro and outro, a drone shot following the robot on the floors, and a side
    shot of the shaft during lift rides; blended and smoothed into one take."""
    n = len(sim)
    vt = np.arange(n) / fps
    top = 2 * FLOOR_GAP
    cx, cy = BUILDING_CENTRE
    # Orbit (intro: descending as the floors drop in; outro: slowly pulling out,
    # looking lower while the floor maps lie on one plane).
    ang = 0.35 + 0.12 * vt
    u_out = np.maximum(0, vt - (vt[-1] - OUTRO))
    collapse = outro_collapse(u_out)
    # The intro ends low (between floor 0's walls and floor 1's slab), so the
    # move into the chase shot does not cut through a slab.
    # (The first half of the video uses the intro's end values, so that the
    # blend into the chase shot after INTRO does not jump up to the outro.)
    first = vt < vt[-1] / 2
    down = smooth01(np.minimum(vt / INTRO, 1.0))
    rad = np.where(first, 36 - 14 * down, 23 + 0.45 * u_out)
    orbit_pos = np.stack([cx + rad * np.cos(ang - math.pi / 2 - 0.6), cy + rad * np.sin(ang - math.pi / 2 - 0.6),
                          np.where(first, 31 - 26.5 * down, 15 + 0.5 * u_out - 4.0 * collapse)], 1)
    orbit_look = np.stack([np.full(n, cx), np.full(n, cy),
                           np.where(first, top * 0.45 * (1 - 0.8 * down), top * 0.45 * (1 - 0.85 * collapse))], 1)
    # Drone: beside and ahead of the robot (so its face shows), swinging
    # slowly between front three-quarter and side; close and steep, so the
    # robot is large and the walls (1.25 m) rarely hide it; stays under the
    # next floor's slab (FLOOR_GAP above).
    head = np.unwrap(ryaw)
    head = gaussian_smooth(head[:, None], 4.0 * fps)[:, 0]
    side = head + math.pi - 1.25 + 0.6 * np.sin(vt * 0.13)
    d = 4.3
    drone_pos = np.stack([rx + d * np.cos(side), ry + d * np.sin(side), rz + 3.9], 1)
    drone_look = np.stack([rx + 0.6 * np.cos(head), ry + 0.6 * np.sin(head), rz + 0.4], 1)
    # Lift: from the west, a little south, just above the robot, so that the
    # slab it rides past crosses the view only while the robot passes it, and
    # the shaft's corner posts and the barometer gauge stay beside it.
    lift_pos = np.stack([np.full(n, LIFT_XY[0] - 6.5), np.full(n, LIFT_XY[1] - 1.2), rz + 1.0], 1)
    lift_look = np.stack([np.full(n, LIFT_XY[0] + 1.5), np.full(n, LIFT_XY[1]), rz + 0.5], 1)
    # Weights: orbit in intro/outro, lift around rides, drone otherwise.
    w_orbit = np.clip(np.maximum(INTRO + 1.5 - vt, vt - (vt[-1] - OUTRO)) / 1.5, 0, 1)
    w_lift = np.zeros(n)
    for a, b in rides:
        # Hold the lift shot until mfslam has declared the floor (the robot
        # waits in the lift until then).
        c = next((ct for ct, _ in changes[1:] if ct >= a), b)
        inside = np.clip(np.minimum(sim - (a - 4.0), max(b + 3.0, c + 1.5) - sim) / 3.0, 0, 1)
        w_lift = np.maximum(w_lift, inside)
    w_lift *= 1 - w_orbit
    w_drone = 1 - w_orbit - w_lift
    pos = w_orbit[:, None] * orbit_pos + w_lift[:, None] * lift_pos + w_drone[:, None] * drone_pos
    look = w_orbit[:, None] * orbit_look + w_lift[:, None] * lift_look + w_drone[:, None] * drone_look
    robot_c = np.stack([rx, ry, rz + 0.5], 1)
    lift_c = np.array(LIFT_XY)

    def out_of_shaft(p):
        # The chase camera never enters the lift shaft or looks out from
        # its glass: pushed out to 2.4 m from the shaft's centre.
        v = p[:, :2] - lift_c
        dist = np.linalg.norm(v, axis=1)
        far = np.maximum(dist, 1e-6)
        scale = np.where((dist < 2.4) & (w_lift < 0.5) & (w_orbit < 0.5), 2.4 / far, 1.0)
        q = p.copy()
        q[:, :2] = lift_c + v * scale[:, None]
        return q

    def keep_away(p):
        # Blending two shots on either side of the robot would pass through
        # it: push the camera out to MIN_CAM_DIST (not in the orbits).
        v = p - robot_c
        dist = np.linalg.norm(v, axis=1)
        far = np.maximum(dist, 1e-6)
        scale = np.where((dist < MIN_CAM_DIST) & (w_orbit < 0.5), MIN_CAM_DIST / far, 1.0)
        return robot_c + v * scale[:, None]

    pos = keep_away(out_of_shaft(pos))
    pos = gaussian_smooth(pos, 0.6 * fps)
    pos = keep_away(out_of_shaft(pos))
    look = gaussian_smooth(look, 0.4 * fps)
    return pos, look


def video_time(sim, x, fps):
    """Video time of the first frame at simulated time x or later."""
    return float(np.searchsorted(sim[int(INTRO * fps):], x)) / fps + INTRO


def mood(s, i, rides, changes, n, fps):
    """The robot's face: 'question' from the start of a lift ride until mfslam
    declares the floor, 'happy' for a moment after, 'normal' otherwise."""
    if i < INTRO * fps or i >= n - OUTRO * fps:
        return 'normal'
    for a, _ in rides:
        c = next((ct for ct, _ in changes[1:] if ct >= a), None)
        if c is not None and a <= s < c:
            return 'question'
        if c is not None and c <= s < c + 20.0:
            return 'happy'
    return 'normal'


def story(run, rides, sim, fps):
    """Floor-change events (video time, floor, new or revisited) and the
    captions that explain what is happening, as video-time spans."""
    changes = [(float(t), int(f)) for t, f in run['changes']]
    seen = {changes[0][1]}
    events, captions = [], []
    captions.append([INTRO - 0.3, INTRO + 5.5, 'Floor 0: the LiDAR maps as the robot drives',
                     'Red rays: one 2D LiDAR scan. Glowing dots: the floor map growing'])
    for a, b in rides:
        c = next(((ct, f) for ct, f in changes[1:] if ct >= a), None)
        if c is None:
            continue
        ct, f = c
        va, vc = video_time(sim, a - 3.0, fps), video_time(sim, ct, fps)
        captions.append([va, vc, "In the lift, a 2D scan can't tell the floors apart",
                         "The barometer follows the height; the floor stays open (?) until it's sure"])
        kind = 'revisit' if f in seen else 'new'
        seen.add(f)
        events.append({'vt': round(vc, 2), 'floor': f, 'kind': kind})
        if kind == 'new':
            captions.append([vc, vc + 4.5, f'Floor {f} is new: a new map starts',
                             'Same pose graph: the floors are joined through the lift'])
        else:
            captions.append([vc, vc + 4.5, f'Floor {f} recognised from its scans and its height',
                             'The robot carries on in the map it already has: no duplicate'])
    end = len(sim) / fps
    o = end - OUTRO
    captions.append([o + OUTRO_COLLAPSE[0], o + OUTRO_SPLIT[0], 'Without floors, a 2D SLAM puts everything in one map',
                     'Three floors on top of each other: walls cross and rooms blur together'])
    captions.append([o + OUTRO_SPLIT[0], o + OUTRO_CARD, 'mfslam keeps one clean map per floor',
                     'All in one pose graph, joined where the robot rode the lift'])
    return events, [[round(a, 2), round(b, 2), t1, t2] for a, b, t1, t2 in captions]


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
    cam_pos, cam_look = camera_plan(sim, rx, ry, rz, ryaw, rides, run['changes'].tolist(), t[-1], args.fps)

    baro_t, baro_z = run['baro'][:, 0], run['baro'][:, 1]
    vt = np.arange(len(sim)) / args.fps
    u_out = np.maximum(0, vt - (vt[-1] - OUTRO))
    events, captions = story(run, rides, sim, args.fps)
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
            'mood': mood(s, i, rides, run['changes'], len(sim), args.fps),
            # Outro animation, 0..1 each.
            'dissolve': round(float(outro_phase(u_out[i], OUTRO_DISSOLVE)), 3),
            'collapse': round(float(outro_collapse(u_out[i])), 3),
            'links': round(float(outro_phase(u_out[i], OUTRO_LINKS)), 3),
        })

    floors = sorted(run['walls'])
    plan = {
        'fps': args.fps, 'floor_gap': FLOOR_GAP, 'floor_height': FLOOR_HEIGHT, 'lift': LIFT_XY,
        'intro': INTRO, 'outro': OUTRO, 'rides': rides, 't_end': float(t[-1]),
        'card_at': round(float(vt[-1] - OUTRO + OUTRO_CARD), 2), 'events': events, 'captions': captions,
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
