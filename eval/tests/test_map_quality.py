import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
from mfslam_eval.map_quality import (FREE, OCCUPIED, UNKNOWN, OccupancyMap, distance_to_segments,  # noqa: E402
                                     load_map, map_quality, read_segments, rectangle, sample_segments,
                                     save_map)

RES = 0.05
# A 10 m x 6 m room split by an inner wall with a 1 m door.
WALLS = np.concatenate([rectangle(0, 0, 10, 6), [[5, 0, 5, 2.5], [5, 3.5, 5, 6]]])


def rasterize(walls, known=(-0.5, -0.5, 10.5, 6.5), origin=(-1.0, -1.0, 0.0), size=(12.0, 8.0),
              transform=(0.0, 0.0, 0.0)):
    """Map with every cell under a wall occupied and the cells in `known`
    (x0, y0, x1, y1, world frame) free. The walls are drawn in a map frame
    that is `transform` (yaw, tx, ty) away from the world: map = R world + t."""
    w, h = int(round(size[0] / RES)), int(round(size[1] / RES))
    m = OccupancyMap(np.full((h, w), UNKNOWN, np.int8), RES, origin)
    yaw, tx, ty = transform
    c, s = math.cos(yaw), math.sin(yaw)

    def to_map(p):
        return np.stack([c * p[:, 0] - s * p[:, 1] + tx, s * p[:, 0] + c * p[:, 1] + ty], axis=1)

    centers = m.centers(np.ones((h, w), bool))
    # world coordinates of the centres: inverse transform
    wc = np.stack([c * (centers[:, 0] - tx) + s * (centers[:, 1] - ty),
                   -s * (centers[:, 0] - tx) + c * (centers[:, 1] - ty)], axis=1)
    inside = ((wc[:, 0] >= known[0]) & (wc[:, 0] <= known[2]) & (wc[:, 1] >= known[1]) & (wc[:, 1] <= known[3]))
    flat = m.cells.reshape(-1)
    flat[inside] = FREE
    if len(walls):
        ix, iy = m.point_to_index(to_map(sample_segments(np.asarray(walls, float), RES / 4)))
        ok = (ix >= 0) & (ix < w) & (iy >= 0) & (iy < h)
        m.cells[iy[ok], ix[ok]] = OCCUPIED
    return m


def test_distance_to_segments():
    segs = np.array([[0, 0, 2, 0], [0, 0, 0, 2]], float)
    d = distance_to_segments([[1, 1], [3, 0], [-1, -1], [0.5, 0.1]], segs)
    assert d == pytest.approx([1.0, 1.0, math.sqrt(2), 0.1])


def test_perfect_map_scores_one():
    q = map_quality(rasterize(WALLS), WALLS, tolerance=0.1)
    assert q.precision == 1.0
    assert q.recall > 0.99 and q.completeness > 0.99
    assert q.f1 > 0.99
    assert q.mean_error < RES


def test_ghost_wall_from_heading_error_lowers_precision():
    # The same walls drawn twice, once rotated 5 deg about the door: what a
    # heading error after a turn leaves in a map.
    yaw = math.radians(5)
    c, s = math.cos(yaw), math.sin(yaw)
    rot = WALLS.copy()
    for k in (0, 2):
        x, y = WALLS[:, k] - 5, WALLS[:, k + 1] - 3
        rot[:, k], rot[:, k + 1] = c * x - s * y + 5, s * x + c * y + 3
    q = map_quality(rasterize(np.concatenate([WALLS, rot])), WALLS, tolerance=0.1)
    assert q.recall > 0.99           # the true walls are all there...
    assert 0.3 < q.precision < 0.7   # ...but so is a second, wrong copy
    assert q.f1 < 0.8


def test_missing_wall_lowers_recall_but_not_unobserved_area():
    # Inner wall missing although the space around it is known: recall drops.
    q = map_quality(rasterize(WALLS[:4]), WALLS, tolerance=0.1)
    assert q.precision == 1.0
    assert q.recall == pytest.approx(32 / 37, abs=0.01)  # 5 m of the 37 m of wall missing
    # Only the west room was seen: the east walls are unknown, not missing.
    west = rasterize([[0, 0, 5, 0], [5, 0, 5, 6], [5, 6, 0, 6], [0, 6, 0, 0]], known=(-0.5, -0.5, 5.0, 6.5))
    q = map_quality(west, WALLS, tolerance=0.1)
    assert q.recall > 0.97
    assert 0.4 < q.completeness < 0.7


def test_map_frame_alignment():
    # Map built in a frame rotated 30 deg and shifted (SLAM map frame = first pose).
    tf = (math.radians(30), 2.0, -1.0)
    m = rasterize(WALLS, origin=(-6.0, -6.0, 0.0), size=(20.0, 20.0), transform=tf)
    assert map_quality(m, WALLS).f1 < 0.2
    # map_to_world is the inverse of world -> map.
    yaw, tx, ty = tf
    c, s = math.cos(-yaw), math.sin(-yaw)
    inv = (-yaw, -(c * tx - s * ty), -(s * tx + c * ty))
    q = map_quality(m, WALLS, map_to_world=inv)
    assert q.f1 > 0.97


def test_wall_thickness():
    # Thick walls: the map has both faces, 0.1 m apart, around the centre line.
    faces = np.concatenate([WALLS + [0, -0.05, 0, -0.05], WALLS + [0, 0.05, 0, 0.05],
                            WALLS + [-0.05, 0, -0.05, 0], WALLS + [0.05, 0, 0.05, 0]])
    m = rasterize(faces)
    thin = map_quality(m, WALLS, tolerance=0.03)
    thick = map_quality(m, WALLS, tolerance=0.03, wall_thickness=0.1)
    assert thick.precision > 0.99 and thick.recall > 0.99
    assert thin.precision < thick.precision


def test_save_load_round_trip(tmp_path):
    m = rasterize(WALLS)
    m.origin = (-1.0, -1.0, 0.3)
    p = tmp_path / 'floor_0.yaml'
    save_map(str(p), m)
    back = load_map(str(p))
    assert np.array_equal(back.cells, m.cells)
    assert back.resolution == pytest.approx(RES)
    assert back.origin == pytest.approx(m.origin)
    # Unknown (205) stays unknown although free_thresh 0.25 > 50 / 255.
    assert (back.cells == UNKNOWN).sum() > 0


def test_load_map_like_map_server(tmp_path):
    # Scale mode with negate: p = v / 255.
    img = np.array([[0, 128, 255]], np.uint8)
    (tmp_path / 'm.pgm').write_bytes(b'P5\n# comment\n3 1\n255\n' + img.tobytes())
    (tmp_path / 'm.yaml').write_text('image: m.pgm\nmode: scale\nresolution: 0.1\norigin: [1.0, 2.0, 0.0]\n'
                                     'negate: 1\noccupied_thresh: 0.65\nfree_thresh: 0.196\n')
    m = load_map(str(tmp_path / 'm.yaml'))
    assert list(m.cells[0]) == [FREE, UNKNOWN, OCCUPIED]
    assert m.index_to_point([0], [0])[0] == pytest.approx([1.05, 2.05])


def test_read_segments(tmp_path):
    p = tmp_path / 'walls.txt'
    p.write_text('# x0 y0 x1 y1\n0 0 1 0\n\n1 0 1 1  # east\n')
    assert read_segments(str(p)).tolist() == [[0, 0, 1, 0], [1, 0, 1, 1]]


def test_command_line(tmp_path):
    import json
    import subprocess

    from mfslam_eval.trajectory import Trajectory, save_tum

    # Map drawn in a frame shifted 1 m in x; the trajectories carry that shift.
    m = rasterize(WALLS, size=(13.0, 8.0), transform=(0.0, 1.0, 0.0))
    save_map(str(tmp_path / 'floor_0.yaml'), m)
    np.savetxt(tmp_path / 'walls.txt', WALLS)
    t = np.arange(50) * 0.1
    gt = Trajectory(t, np.stack([np.linspace(1, 9, 50), np.full(50, 3.0), np.zeros(50)], axis=1), np.zeros(50))
    est = Trajectory(t, gt.xyz + [1.0, 0.0, 0.0], np.zeros(50))
    save_tum(tmp_path / 'gt.tum', gt)
    save_tum(tmp_path / 'est.tum', est)
    script = os.path.join(os.path.dirname(__file__), '..', 'map_quality.py')
    base = [sys.executable, script, str(tmp_path / 'floor_0.yaml'), '--walls', str(tmp_path / 'walls.txt')]
    ok = subprocess.run(base + ['--estimate', str(tmp_path / 'est.tum'), '--ground-truth', str(tmp_path / 'gt.tum'),
                                '--min-f1', '0.95', '--json', str(tmp_path / 'q.json')], capture_output=True, text=True)
    assert ok.returncode == 0, ok.stdout + ok.stderr
    assert json.loads((tmp_path / 'q.json').read_text())['quality']['f1'] > 0.95
    bad = subprocess.run(base + ['--min-f1', '0.95'], capture_output=True, text=True)  # no alignment
    assert bad.returncode == 1 and 'FAIL' in bad.stdout


def test_building_walls():
    sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))
    from map_quality import building_walls
    layout = read_segments(os.path.join(os.path.dirname(__file__), '..', '..', 'sim', 'layouts', 'office_floor.txt'))
    w0, thickness = building_walls('0')
    w_all, _ = building_walls('all')
    assert thickness == pytest.approx(0.1)
    assert len(w0) == len(layout) + 4 * 2      # two pieces of furniture on floor 0
    assert len(w_all) == len(layout) + 4 * 6
