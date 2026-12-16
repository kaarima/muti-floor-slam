#!/usr/bin/env python3
"""StrataSLAM after a Gazebo tour: its own same-level candidates and 2D maps.

  eval/baselines/strataslam_post.py RUN_DIR [--building-floors 3]

RUN_DIR is one system's tour directory (run_tour.sh): launch.log,
estimate.tum, ground_truth.tum, floors.csv and strataslam_map/ (its saved map).

1. Same-level candidates. StrataSLAM joins floors that come back offline
   (`strataslam fuse --same-level A,B`) and says in its log which pairs it
   would join ("floors A and B could be the same level ... (score S ...)").
   For each later floor B the pair with the best score is kept and written to
   RUN_DIR/same_level.txt ("A,B score" per line), for evaluate.py --same-floor.
2. 2D maps. Its maps are 3D point clouds, one per floor. Each floor's cloud
   is cut to a horizontal slice (0.2 to 1.5 m above that floor's ground, the
   height band the walls and furniture of the building fill), placed in the
   map frame by the floor's saved placement (metadata.yaml: theta, t; the
   floor clouds are kept in each floor's own frame) and drawn as an
   occupancy grid (0.05 m; a cell is occupied with 3 points or more), written
   to RUN_DIR/maps/floor_<id>.yaml. The clouds come from the saved map
   directory, after `strataslam export` when the map holds no PCD files.
   Every step prints what it found, so the log shows the map layout.
3. Map scores, like mfslam's: each floor grid against the walls of that floor
   of the Gazebo building, moved into the world frame by the 4-DoF alignment
   of the whole trajectory (RUN_DIR/map_floor_<id>.json). Floor ids are
   StrataSLAM's own after the same-level joins; a level it opened by mistake
   (joined to an earlier floor) is scored as that floor. Floors above the
   building's (--building-floors) are not scored.
"""

import argparse
import glob
import os
import re
import shutil
import struct
import subprocess
import sys

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
EVAL = os.path.join(HERE, '..')
sys.path.insert(0, EVAL)
from mfslam_eval.map_quality import FREE, OCCUPIED, UNKNOWN, OccupancyMap, save_map  # noqa: E402,F401

CANDIDATE = re.compile(r'floors (-?\d+) and (-?\d+) could be the same level: compatible structure \(score ([\d.]+)')


def same_level_candidates(log_path):
    """{B: (A, score)}: the best-scoring earlier floor A for each floor B."""
    best = {}
    if not os.path.exists(log_path):
        return best
    with open(log_path, errors='replace') as f:
        for line in f:
            m = CANDIDATE.search(line)
            if not m:
                continue
            a, b, score = int(m.group(1)), int(m.group(2)), float(m.group(3))
            a, b = min(a, b), max(a, b)
            if b not in best or score > best[b][1]:
                best[b] = (a, score)
    return best


# ---------------------------------------------------------------------------
# PCD reading (ascii, binary, binary_compressed)


def _lzf_decompress(data, out_len):
    out = bytearray()
    i = 0
    n = len(data)
    while i < n:
        ctrl = data[i]
        i += 1
        if ctrl < 32:
            out += data[i:i + ctrl + 1]
            i += ctrl + 1
        else:
            length = ctrl >> 5
            ref = len(out) - ((ctrl & 0x1f) << 8) - 1
            if length == 7:
                length += data[i]
                i += 1
            ref -= data[i]
            i += 1
            for _ in range(length + 2):
                out.append(out[ref])
                ref += 1
    if len(out) != out_len:
        raise ValueError(f'LZF: {len(out)} bytes, expected {out_len}')
    return bytes(out)


def read_pcd(path):
    """(N, 3) float array of x, y, z."""
    with open(path, 'rb') as f:
        header = {}
        while True:
            line = f.readline()
            if not line:
                raise ValueError(f'{path}: no DATA line')
            parts = line.decode('ascii', 'replace').strip().split()
            if not parts or parts[0].startswith('#'):
                continue
            header[parts[0].upper()] = parts[1:]
            if parts[0].upper() == 'DATA':
                break
        body = f.read()
    fields = header['FIELDS']
    sizes = [int(s) for s in header['SIZE']]
    types = header['TYPE']
    counts = [int(c) for c in header.get('COUNT', ['1'] * len(fields))]
    n = int(header['POINTS'][0]) if 'POINTS' in header else int(header['WIDTH'][0]) * int(header['HEIGHT'][0])
    kind = header['DATA'][0].lower()
    code = {('F', 4): 'f4', ('F', 8): 'f8', ('I', 1): 'i1', ('I', 2): 'i2', ('I', 4): 'i4', ('I', 8): 'i8',
            ('U', 1): 'u1', ('U', 2): 'u2', ('U', 4): 'u4', ('U', 8): 'u8'}
    names = []
    for fld, c in zip(fields, counts):
        names += [fld] if c == 1 else [f'{fld}_{k}' for k in range(c)]
    dts = []
    for fld, s, t, c in zip(fields, sizes, types, counts):
        dts += [code[(t, s)]] * c
    if kind == 'ascii':
        rows = np.loadtxt(body.decode('ascii', 'replace').splitlines(), ndmin=2)
        cols = {name: rows[:, k] for k, name in enumerate(names)}
    elif kind == 'binary':
        dtype = np.dtype([(name, '<' + d) for name, d in zip(names, dts)])
        arr = np.frombuffer(body[:n * dtype.itemsize], dtype=dtype, count=n)
        cols = {name: arr[name] for name in names}
    elif kind == 'binary_compressed':
        comp, raw = struct.unpack('<II', body[:8])
        data = _lzf_decompress(body[8:8 + comp], raw)
        cols, off = {}, 0
        for name, d in zip(names, dts):
            dt = np.dtype('<' + d)
            cols[name] = np.frombuffer(data[off:off + n * dt.itemsize], dtype=dt, count=n)
            off += n * dt.itemsize
    else:
        raise ValueError(f'{path}: DATA {kind} not supported')
    xyz = np.stack([cols['x'], cols['y'], cols['z']], axis=1).astype(float)
    return xyz[np.all(np.isfinite(xyz), axis=1)]


def ground_height(z):
    """Height of the floor in a floor's cloud: the densest 0.05 m bin among
    the lower half of the points (the ceiling is the other dense plane)."""
    zs = np.sort(z)
    low = zs[: max(1, len(zs) // 2)]
    bins = np.arange(low[0], low[-1] + 0.1, 0.05)
    if len(bins) < 2:
        return float(low[0])
    hist, edges = np.histogram(low, bins=bins)
    k = int(np.argmax(hist))
    return float(0.5 * (edges[k] + edges[k + 1]))


def floor_placement(floor_dir):
    """(theta, t) from a floor's metadata.yaml, or None."""
    path = os.path.join(floor_dir, 'metadata.yaml')
    if not os.path.exists(path):
        return None
    text = open(path).read()
    th = re.search(r'^\s*theta:\s*([-+\d.eE]+)', text, re.M)
    t = re.search(r'^\s*t:\s*\[([^\]]*)\]', text, re.M)
    if not th or not t:
        return None
    return float(th.group(1)), np.array([float(v) for v in t.group(1).split(',')])


def place(xyz, placement):
    if placement is None:
        return xyz
    th, t = placement
    c, s = np.cos(th), np.sin(th)
    out = xyz.copy()
    out[:, 0] = c * xyz[:, 0] - s * xyz[:, 1] + t[0]
    out[:, 1] = s * xyz[:, 0] + c * xyz[:, 1] + t[1]
    out[:, 2] = xyz[:, 2] + t[2]
    return out


def floor_keyframes(floor_dir):
    """Keyframe rows of keyframes.csv (id, stamp_ns, session, x, y, z, ...), floor frame."""
    path = os.path.join(floor_dir, 'keyframes.csv')
    if not os.path.exists(path):
        return None
    kf = np.loadtxt(path, delimiter=',', skiprows=1, ndmin=2)
    return kf if len(kf) else None


def height_above_ground(xyz, kf, ground_offset, chunk=20000):
    """Each point's height above the floor under the nearest keyframe: the
    keyframe's z (the base) plus the base's own height above the floor
    (ground_offset, negative). Follows the floor if its z drifts."""
    kxy, kz = kf[:, 3:5], kf[:, 5]
    h = np.empty(len(xyz))
    for i in range(0, len(xyz), chunk):
        p = xyz[i:i + chunk, :2]
        d = ((p[:, None, :] - kxy[None, :, :]) ** 2).sum(axis=2)
        h[i:i + chunk] = xyz[i:i + chunk, 2] - (kz[np.argmin(d, axis=1)] + ground_offset)
    return h


def base_height(xyz, kf):
    """Floor height relative to the base frame: the densest 0.05 m bin of the
    points' heights relative to their nearest keyframe, within 0.6 m below it."""
    rel = height_above_ground(xyz, kf, 0.0)
    rel = rel[(rel > -0.6) & (rel < 0.05)]
    if len(rel) < 50:
        return -0.1
    hist, edges = np.histogram(rel, bins=np.arange(-0.6, 0.051, 0.05))
    k = int(np.argmax(hist))
    return float(0.5 * (edges[k] + edges[k + 1]))


def grid_from_points(xy, resolution=0.05, min_points=3):
    lo = xy.min(axis=0) - 0.5
    hi = xy.max(axis=0) + 0.5
    shape = (int(np.ceil((hi[1] - lo[1]) / resolution)), int(np.ceil((hi[0] - lo[0]) / resolution)))
    ix = ((xy[:, 0] - lo[0]) / resolution).astype(int)
    iy = ((xy[:, 1] - lo[1]) / resolution).astype(int)
    counts = np.zeros(shape, np.int32)
    np.add.at(counts, (iy, ix), 1)
    cells = np.full(shape, UNKNOWN, np.int8)
    cells[counts >= min_points] = OCCUPIED
    return OccupancyMap(cells, resolution, (float(lo[0]), float(lo[1]), 0.0))


def floor_of_file(path):
    """Floor id from the file name, or else from the nearest folder named for a
    floor (StrataSLAM saves floor_000/floor_cloud.pcd)."""
    for part in reversed(os.path.normpath(path).split(os.sep)):
        m = re.search(r'(?:floor|level)[_-]?(m?-?\d+)', part, re.I)
        if m:
            s = m.group(1)
            return -int(s[1:]) if s.startswith('m') else int(s)
    return None


def pick_clouds(clouds):
    """One cloud set per floor: a floor's own merged cloud (floor_cloud.pcd)
    when it has one, else its other clouds. Clouds of no floor (the global
    cloud) are left out."""
    by_floor = {}
    for path in clouds:
        k = floor_of_file(path)
        if k is not None:
            by_floor.setdefault(k, []).append(path)
    picked = []
    for k, paths in sorted(by_floor.items()):
        merged = [p for p in paths if os.path.basename(p) == 'floor_cloud.pcd']
        picked += merged or paths
    return picked


def show_small_files(root, limit=2000):
    for path in sorted(glob.glob(os.path.join(root, '**', '*.yaml'), recursive=True)):
        if os.path.getsize(path) <= limit:
            print(f'--- {os.path.relpath(path, root)}')
            with open(path) as f:
                print(f.read().rstrip())


def show_tree(root, depth=3):
    print(f'---- {root}')
    for dirpath, dirs, files in os.walk(root):
        level = dirpath[len(root):].count(os.sep)
        if level >= depth:
            dirs[:] = []
            continue
        for name in sorted(files)[:40]:
            p = os.path.join(dirpath, name)
            print(f'  {os.path.relpath(p, root)}  {os.path.getsize(p)} B')


def find_clouds(map_dir):
    clouds = sorted(glob.glob(os.path.join(map_dir, '**', '*.pcd'), recursive=True))
    if clouds or shutil.which('strataslam') is None:
        return clouds
    for cmd in (['strataslam', 'export', '--help'], ['strataslam', 'export', map_dir]):
        print('$ ' + ' '.join(cmd))
        r = subprocess.run(cmd, capture_output=True, text=True, timeout=600)
        print((r.stdout + r.stderr)[-3000:])
    show_tree(map_dir)
    return sorted(glob.glob(os.path.join(map_dir, '**', '*.pcd'), recursive=True))


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir')
    ap.add_argument('--building-floors', type=int, default=3)
    args = ap.parse_args()
    d = args.run_dir

    best = same_level_candidates(os.path.join(d, 'launch.log'))
    with open(os.path.join(d, 'same_level.txt'), 'w') as f:
        for b, (a, score) in sorted(best.items()):
            f.write(f'{a},{b} {score}\n')
    print('same-level candidates (best per floor):',
          ', '.join(f'{b} -> {a} (score {s:.2f})' for b, (a, s) in sorted(best.items())) or 'none')
    join = {b: a for b, (a, _) in best.items()}

    map_dir = os.path.join(d, 'strataslam_map')
    if not os.path.isdir(map_dir):
        print('no saved map: no map score')
        return
    show_tree(map_dir)
    show_small_files(map_dir)
    clouds = pick_clouds(find_clouds(map_dir))
    if not clouds:
        print('no PCD clouds found: no map score')
        return
    est = np.loadtxt(os.path.join(d, 'estimate.tum'), ndmin=2) if os.path.exists(os.path.join(d, 'estimate.tum')) else None
    if est is not None and len(est):
        print(f'estimate: x {est[:, 1].min():.2f}..{est[:, 1].max():.2f}, y {est[:, 2].min():.2f}..'
              f'{est[:, 2].max():.2f}, z {est[:, 3].min():.2f}..{est[:, 3].max():.2f}')
    per_floor = {}
    for path in clouds:
        k = floor_of_file(path)
        try:
            xyz = read_pcd(path)
        except (ValueError, KeyError) as e:
            print(f'{path}: {e}')
            continue
        print(f'{os.path.relpath(path, d)}: floor {k}, {len(xyz)} points, x {xyz[:, 0].min():.2f}..'
              f'{xyz[:, 0].max():.2f}, y {xyz[:, 1].min():.2f}..{xyz[:, 1].max():.2f}, '
              f'z {xyz[:, 2].min():.2f}..{xyz[:, 2].max():.2f}' if len(xyz) else f'{path}: empty')
        if not len(xyz):
            continue
        floor_dir = os.path.dirname(path)
        while floor_dir.startswith(map_dir) and floor_of_file(os.path.basename(floor_dir)) is None:
            floor_dir = os.path.dirname(floor_dir)
        kf = floor_keyframes(floor_dir)
        if kf is not None:
            g = base_height(xyz, kf)
            h = height_above_ground(xyz, kf, g)
            how = f'floor {g:+.2f} m from the base, per nearest keyframe ({len(kf)})'
        else:
            g = ground_height(xyz[:, 2])
            h = xyz[:, 2] - g
            how = f'floor at z {g:.2f} (densest bin)'
        band = xyz[(h > 0.2) & (h < 1.5)]
        pl = floor_placement(floor_dir)
        band = place(band, pl)
        print(f'floor {k}: {how}, placement {pl[0]:.4f} rad, t {np.round(pl[1], 3).tolist()}'
              if pl else f'floor {k}: {how}, no placement')
        if kf is not None and est is not None and len(est):
            pk = place(kf[:, 3:6], pl)
            ts = kf[:, 1] * 1e-9
            j = np.clip(np.searchsorted(est[:, 0], ts), 0, len(est) - 1)
            ok = np.abs(est[j, 0] - ts) < 0.2
            if ok.any():
                err = np.linalg.norm(pk[ok, :2] - est[j[ok], 1:3], axis=1)
                print(f'floor {k}: placed keyframes vs estimate, {ok.sum()} matched, xy gap median '
                      f'{np.median(err):.3f} m, max {err.max():.3f} m')
        k = join.get(k, k)
        per_floor.setdefault(k, []).append(band)
    os.makedirs(os.path.join(d, 'maps'), exist_ok=True)
    for k, parts in sorted(per_floor.items()):
        band = np.concatenate(parts)
        print(f'floor {k}: {len(band)} points in the 0.2-1.5 m band')
        if len(band) < 100:
            continue
        name = f'floor_{k}' if k >= 0 else f'floor_m{-k}'
        yaml_path = os.path.join(d, 'maps', name + '.yaml')
        save_map(yaml_path, grid_from_points(band[:, :2]))
        if not 0 <= k < args.building_floors:
            print(f'floor {k} is not a floor of the building: not scored')
            continue
        cmd = [sys.executable, os.path.join(EVAL, 'map_quality.py'), yaml_path, '--building-floor', str(k),
               '--estimate', os.path.join(d, 'estimate.tum'), '--ground-truth', os.path.join(d, 'ground_truth.tum'),
               '--json', os.path.join(d, f'map_{name}.json')]
        r = subprocess.run(cmd, capture_output=True, text=True)
        print(r.stdout.strip() or r.stderr.strip())


if __name__ == '__main__':
    main()
