"""StrataSLAM post-processing (eval/baselines/strataslam_post.py)."""

import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'baselines'))
import strataslam_post as sp  # noqa: E402


def test_best_same_level_candidate_per_floor(tmp_path):
    log = tmp_path / 'launch.log'
    log.write_text(
        '[x] floors 0 and 3 could be the same level: compatible structure (score 0.89, but it also fits '
        'elsewhere), heights 1.00 m apart (a candidate, not applied)\n'
        '[x] floors 1 and 3 could be the same level: compatible structure (score 0.88), heights 1.09 m apart\n'
        '[x] floor 0 reached again: its level\n')
    assert sp.same_level_candidates(str(log)) == {3: (0, 0.89)}
    assert sp.same_level_candidates(str(tmp_path / 'missing.log')) == {}


def _write_pcd(path, xyz, kind):
    head = (f'# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\n'
            f'WIDTH {len(xyz)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(xyz)}\nDATA {kind}\n')
    data = np.hstack([xyz, np.ones((len(xyz), 1))]).astype('<f4')
    with open(path, 'wb') as f:
        f.write(head.encode())
        if kind == 'ascii':
            f.write('\n'.join(' '.join(f'{v:.4f}' for v in r) for r in data).encode() + b'\n')
        else:
            f.write(data.tobytes())


def test_pcd_ascii_and_binary(tmp_path):
    xyz = np.random.default_rng(1).uniform(-5, 5, (50, 3))
    for kind in ('ascii', 'binary'):
        p = tmp_path / f'floor_2_{kind}.pcd'
        _write_pcd(p, xyz, kind)
        assert np.allclose(sp.read_pcd(str(p)), xyz, atol=1e-3)
        assert sp.floor_of_file(str(p)) == 2
    assert sp.floor_of_file('level_m1.pcd') == -1
    assert sp.floor_of_file('map/floor_003/floor_cloud.pcd') == 3
    assert sp.floor_of_file('map/global_cloud.pcd') is None


def test_one_cloud_set_per_floor():
    clouds = ['m/global_cloud.pcd', 'm/floor_000/floor_cloud.pcd', 'm/floor_000/clouds/1.pcd',
              'm/floor_001/clouds/7.pcd', 'm/floor_001/clouds/8.pcd']
    assert sp.pick_clouds(clouds) == ['m/floor_000/floor_cloud.pcd', 'm/floor_001/clouds/7.pcd',
                                      'm/floor_001/clouds/8.pcd']


def test_lzf_literal_and_back_reference():
    # literal "abc" (ctrl 2), then a back reference of length 3 at distance 3.
    data = bytes([2]) + b'abc' + bytes([(1 << 5) | 0, 2])
    assert sp._lzf_decompress(data, 6) == b'abcabc'


def test_slice_finds_the_ground_and_draws_the_walls():
    rng = np.random.default_rng(2)
    ground = np.column_stack([rng.uniform(0, 10, 4000), rng.uniform(0, 5, 4000), 3.0 + rng.normal(0, 0.01, 4000)])
    ceiling = ground + [0, 0, 2.8]
    wall = np.column_stack([rng.uniform(0, 10, 3000), np.full(3000, 5.0), rng.uniform(3.0, 5.8, 3000)])
    xyz = np.vstack([ground, ceiling, wall])
    g = sp.ground_height(xyz[:, 2])
    assert abs(g - 3.0) < 0.06
    band = xyz[(xyz[:, 2] > g + 0.2) & (xyz[:, 2] < g + 1.5)]
    grid = sp.grid_from_points(band[:, :2])
    occ = grid.centers(grid.cells == sp.OCCUPIED)
    assert len(occ) > 100 and np.all(np.abs(occ[:, 1] - 5.0) < 0.1)


def test_floor_frame_placed_in_the_map(tmp_path):
    f = tmp_path / 'floor_001'
    f.mkdir()
    (f / 'metadata.yaml').write_text('floor_id: 1\nplacement:\n  theta: 1.5707963\n  t: [1, 2, 3]\n')
    th, t = sp.floor_placement(str(f))
    assert abs(th - np.pi / 2) < 1e-6 and np.allclose(t, [1, 2, 3])
    assert np.allclose(sp.place(np.array([[1.0, 0.0, 0.5]]), (th, t)), [[1, 3, 3.5]], atol=1e-6)
    (f / 'keyframes.csv').write_text('id,stamp_ns,session,x,y,z,qx,qy,qz,qw\n'
                                     '1,0,0,0,0,0.3,0,0,0,1\n2,0,0,10,0,0.8,0,0,0,1\n')
    kf = sp.floor_keyframes(str(f))
    # the floor is 0.1 m under the base, which drifts up 0.5 m along x
    xyz = np.array([[0.5, 0, 0.2], [9.5, 0, 0.7], [9.5, 1, 1.7]])
    assert np.allclose(sp.height_above_ground(xyz, kf, -0.1), [0.0, 0.0, 1.0])
    floor = np.column_stack([np.r_[np.linspace(0, 1, 200), np.linspace(9, 10, 200)], np.zeros(400),
                             np.r_[np.full(200, 0.2), np.full(200, 0.7)]])
    assert abs(sp.base_height(floor, kf) - (-0.1)) < 0.05
