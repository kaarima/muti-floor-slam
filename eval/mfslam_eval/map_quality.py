"""Map quality of an occupancy grid against the true walls of a floor.

ATE says where the robot thought it was; a map can still be wrong where the
trajectory looks fine (a second copy of a wall after a heading error, walls
that were never closed). This module compares a saved occupancy grid (ROS
map_server format: YAML + PGM) with the true walls as line segments:

- precision: fraction of occupied cells within `tolerance` of a true wall
  (low = ghost walls, smeared walls, clutter);
- recall: fraction of the *observed* true walls that the map has as occupied
  (low = walls missing or shifted). A wall sample counts as observed if the map
  knows any cell (free or occupied) next to it, so rooms the robot never
  looked into are not counted against it;
- completeness: same, over all true walls (depends on the route);
- f1: harmonic mean of precision and recall, the single "map score";
- mean / rms error: distance of occupied cells to the nearest wall surface.

Walls have a thickness (Gazebo walls are 0.1 m thick, the core simulator's are
lines): distances are measured to the wall surface, not its centre line.

The map is in the SLAM system's map frame; `map_to_world` (yaw, tx, ty) moves
it into the walls' frame. For a SLAM run, use the trajectory alignment
(trajectory.alignment()), so map and trajectory are judged in the same frame.

Related metrics: the map precision used in the core tests (same idea, without
recall); "map quality" of occupancy grids in Santos et al., "An evaluation of
2D SLAM techniques available in ROS", SSRR 2013 (k-nearest error of occupied
cells, needs a ground-truth grid instead of segments).
"""

import math
import os
from dataclasses import dataclass

import numpy as np

OCCUPIED, FREE, UNKNOWN = 1, 0, -1


@dataclass
class OccupancyMap:
    cells: np.ndarray   # (H, W) int8: OCCUPIED / FREE / UNKNOWN; row 0 is the lowest y
    resolution: float   # m per cell
    origin: tuple       # (x, y, yaw) of the lower-left corner of cell (0, 0)

    def centers(self, mask):
        """Map-frame centres (N, 2) of the cells where mask is true."""
        iy, ix = np.nonzero(mask)
        return self.index_to_point(ix, iy)

    def index_to_point(self, ix, iy):
        local = np.stack([(np.asarray(ix) + 0.5) * self.resolution, (np.asarray(iy) + 0.5) * self.resolution], axis=-1)
        return _rotate(local, self.origin[2]) + np.array(self.origin[:2])

    def point_to_index(self, points):
        """Cell (ix, iy) containing each map-frame point (may be outside the grid)."""
        local = _rotate(np.asarray(points, float) - np.array(self.origin[:2]), -self.origin[2])
        idx = np.floor(local / self.resolution).astype(int)
        return idx[:, 0], idx[:, 1]


def _rotate(points, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    p = np.asarray(points, float)
    return np.stack([c * p[..., 0] - s * p[..., 1], s * p[..., 0] + c * p[..., 1]], axis=-1)


# ---------------------------------------------------------------------------
# Reading and writing ROS maps


def _read_yaml(path):
    """The few keys of a map_server YAML file (flat "key: value" lines)."""
    out = {}
    with open(path) as f:
        for line in f:
            line = line.split('#', 1)[0].strip()
            if ':' not in line:
                continue
            key, value = (s.strip() for s in line.split(':', 1))
            if value.startswith('['):
                out[key] = [float(v) for v in value.strip('[]').split(',')]
            else:
                out[key] = value.strip('"\'')
    return out


def _read_pgm(path):
    """Binary (P5) or ASCII (P2) PGM, 8-bit. Returns (H, W) uint8, first row = top."""
    with open(path, 'rb') as f:
        data = f.read()
    tokens, pos = [], 0
    while len(tokens) < 4:  # magic, width, height, maxval (comments allowed between)
        while data[pos:pos + 1].isspace():
            pos += 1
        if data[pos:pos + 1] == b'#':
            pos = data.index(b'\n', pos) + 1
            continue
        end = pos
        while not data[end:end + 1].isspace():
            end += 1
        tokens.append(data[pos:end].decode())
        pos = end
    magic, w, h, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if maxval > 255:
        raise ValueError(f'{path}: 16-bit PGM not supported')
    if magic == 'P5':
        img = np.frombuffer(data, np.uint8, w * h, pos + 1)
    elif magic == 'P2':
        img = np.array(data[pos:].split()[:w * h], dtype=np.uint8)
    else:
        raise ValueError(f'{path}: not a PGM file ({magic})')
    return img.reshape(h, w)


def load_map(yaml_path):
    """Occupancy grid saved by map_saver, slam_toolbox or mfslam (YAML + PGM).

    Cells are classified like map_server: p = (255 - v) / 255 (v / 255 with
    negate: 1), occupied if p > occupied_thresh, free if p < free_thresh. In
    trinary mode the value 205 always means unknown: that is what the writers
    use for unknown, and it would read as free with free_thresh 0.25."""
    meta = _read_yaml(yaml_path)
    image = meta['image']
    if not os.path.isabs(image):
        image = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), image)
    img = _read_pgm(image)
    p = img.astype(float) / 255.0
    if int(float(meta.get('negate', 0))) == 0:
        p = 1.0 - p
    occ_t, free_t = float(meta.get('occupied_thresh', 0.65)), float(meta.get('free_thresh', 0.196))
    cells = np.full(img.shape, UNKNOWN, np.int8)
    cells[p > occ_t] = OCCUPIED
    cells[p < free_t] = FREE
    if meta.get('mode', 'trinary') == 'trinary':
        cells[img == 205] = UNKNOWN
    origin = meta.get('origin', [0.0, 0.0, 0.0])
    return OccupancyMap(cells[::-1].copy(), float(meta['resolution']), (origin[0], origin[1], origin[2]))


def save_map(yaml_path, m):
    """Writes m as trinary PGM + YAML (0 occupied, 254 free, 205 unknown)."""
    img = np.full(m.cells.shape, 205, np.uint8)
    img[m.cells == OCCUPIED] = 0
    img[m.cells == FREE] = 254
    pgm = os.path.splitext(yaml_path)[0] + '.pgm'
    h, w = img.shape
    with open(pgm, 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode())
        f.write(img[::-1].tobytes())
    with open(yaml_path, 'w') as f:
        f.write(f'image: {os.path.basename(pgm)}\nmode: trinary\nresolution: {m.resolution}\n'
                f'origin: [{m.origin[0]}, {m.origin[1]}, {m.origin[2]}]\nnegate: 0\n'
                f'occupied_thresh: 0.65\nfree_thresh: 0.25\n')


# ---------------------------------------------------------------------------
# True walls


def read_segments(path):
    """Line segments "x0 y0 x1 y1" per line (# comments), as (M, 4)."""
    rows = []
    with open(path) as f:
        for line in f:
            line = line.split('#', 1)[0].strip()
            if line:
                rows.append([float(v) for v in line.split()[:4]])
    return np.array(rows, float).reshape(-1, 4)


def rectangle(x0, y0, x1, y1):
    return np.array([[x0, y0, x1, y0], [x1, y0, x1, y1], [x1, y1, x0, y1], [x0, y1, x0, y0]], float)


def distance_to_segments(points, segments):
    """Distance from each point (N, 2) to the nearest segment (M, 4)."""
    points = np.asarray(points, float).reshape(-1, 2)
    best = np.full(len(points), np.inf)
    a, b = segments[:, :2], segments[:, 2:]
    for k in range(0, len(points), 4096):  # chunks keep the (n, M, 2) arrays small
        p = points[k:k + 4096, None, :]
        e = b - a
        len2 = np.maximum((e ** 2).sum(axis=1), 1e-12)
        u = np.clip(((p - a) * e).sum(axis=2) / len2, 0.0, 1.0)
        d = np.linalg.norm(a + u[..., None] * e - p, axis=2)
        best[k:k + 4096] = d.min(axis=1)
    return best


def sample_segments(segments, step):
    """Points every `step` metres along every segment (end points included)."""
    out = []
    for x0, y0, x1, y1 in segments:
        n = max(1, int(math.ceil(math.hypot(x1 - x0, y1 - y0) / step)))
        u = np.linspace(0.0, 1.0, n + 1)
        out.append(np.stack([x0 + u * (x1 - x0), y0 + u * (y1 - y0)], axis=1))
    return np.concatenate(out) if out else np.zeros((0, 2))


# ---------------------------------------------------------------------------
# The metric


@dataclass
class MapQuality:
    precision: float      # occupied cells on a true wall
    recall: float         # observed wall length present in the map
    completeness: float   # all wall length present in the map
    f1: float             # harmonic mean of precision and recall
    mean_error: float     # m, occupied cell -> nearest wall surface
    rms_error: float
    occupied_cells: int
    wall_samples: int
    observed_samples: int
    tolerance: float


def _any_cell_within(m, points, mask, radius):
    """For each map-frame point: is there a cell with mask true whose centre is
    within `radius`? Exact (looks at every cell in a square window)."""
    hit = np.zeros(len(points), bool)
    if len(points) == 0:
        return hit
    ix, iy = m.point_to_index(points)
    k = int(math.ceil(radius / m.resolution)) + 1
    h, w = mask.shape
    for dy in range(-k, k + 1):
        for dx in range(-k, k + 1):
            cx, cy = ix + dx, iy + dy
            inside = (cx >= 0) & (cx < w) & (cy >= 0) & (cy < h)
            cand = np.zeros(len(points), bool)
            cand[inside] = mask[cy[inside], cx[inside]]
            if not cand.any():
                continue
            c = m.index_to_point(cx[cand], cy[cand])
            near = np.linalg.norm(c - points[cand], axis=1) <= radius
            hit[np.nonzero(cand)[0][near]] = True
    return hit


def map_quality(m, walls, tolerance=0.1, wall_thickness=0.0, map_to_world=(0.0, 0.0, 0.0), sample_step=None):
    """Compares map m with the true walls (M, 4) in the world frame.

    tolerance: m, how far from a wall surface an occupied cell may be.
    map_to_world: (yaw, tx, ty) taking map-frame points to world coordinates.
    """
    walls = np.asarray(walls, float).reshape(-1, 4)
    if len(walls) == 0:
        raise ValueError('no walls to compare with')
    yaw, tx, ty = map_to_world
    half = wall_thickness / 2.0

    occ = m.centers(m.cells == OCCUPIED)
    occ_world = _rotate(occ, yaw) + np.array([tx, ty])
    err = np.maximum(distance_to_segments(occ_world, walls) - half, 0.0) if len(occ) else np.zeros(0)
    precision = float(np.mean(err <= tolerance)) if len(err) else 0.0

    step = sample_step or m.resolution / 2.0
    samples_world = sample_segments(walls, step)
    samples_map = _rotate(samples_world - np.array([tx, ty]), -yaw)
    present = _any_cell_within(m, samples_map, m.cells == OCCUPIED, half + tolerance)
    observed = present | _any_cell_within(m, samples_map, m.cells != UNKNOWN, half + tolerance + m.resolution)
    n_obs = int(observed.sum())
    recall = float(present.sum() / n_obs) if n_obs else 0.0
    completeness = float(present.mean()) if len(present) else 0.0
    f1 = 2 * precision * recall / (precision + recall) if precision + recall > 0 else 0.0
    return MapQuality(precision=precision, recall=recall, completeness=completeness, f1=float(f1),
                      mean_error=float(err.mean()) if len(err) else 0.0,
                      rms_error=float(np.sqrt(np.mean(err ** 2))) if len(err) else 0.0,
                      occupied_cells=int(len(occ)), wall_samples=int(len(samples_world)),
                      observed_samples=n_obs, tolerance=tolerance)
