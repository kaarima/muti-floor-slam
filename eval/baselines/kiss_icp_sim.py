#!/usr/bin/env python3
"""KISS-ICP (Vizzo et al., RA-L 2023) on the core simulator's scans.

  eval/baselines/kiss_icp_sim.py RUN_DIR [--voxel-size 0.1]

RUN_DIR comes from `mfslam_run_sim RUN_DIR SEED --save-scans`. Writes
RUN_DIR/estimate.tum. KISS-ICP is LiDAR odometry for 3D point clouds, with
no loop closure and no wheel odometry: the 2D scan goes in as a flat cloud
(z = 0) and the planar part of the pose comes out. Needs `pip install kiss-icp`.
"""

import argparse
import math
import os

import numpy as np


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir')
    ap.add_argument('--voxel-size', type=float, default=0.1)
    ap.add_argument('--max-range', type=float, default=12.0)
    ap.add_argument('--min-range', type=float, default=0.15)
    args = ap.parse_args()

    from kiss_icp.config import KISSConfig
    from kiss_icp.kiss_icp import KissICP

    cfg = KISSConfig()
    cfg.data.deskew = False
    cfg.data.max_range = args.max_range
    cfg.data.min_range = args.min_range
    cfg.mapping.voxel_size = args.voxel_size
    cfg.registration.max_num_threads = 1  # repeatable: several threads give a different result each run
    odom = KissICP(cfg)

    rows = []
    with open(os.path.join(args.run_dir, 'scans.txt')) as f:
        for line in f:
            v = np.array(line.split(), float)
            t, a0, da, r = v[0], v[1], v[2], v[3:]
            ang = a0 + da * np.arange(len(r))
            ok = (r > args.min_range) & (r < args.max_range)
            pts = np.zeros((int(ok.sum()), 3))
            pts[:, 0] = r[ok] * np.cos(ang[ok])
            pts[:, 1] = r[ok] * np.sin(ang[ok])
            odom.register_frame(pts, np.zeros(len(pts)))
            p = odom.last_pose
            yaw = math.atan2(p[1, 0], p[0, 0])
            rows.append((t, p[0, 3], p[1, 3], yaw))
    with open(os.path.join(args.run_dir, 'estimate.tum'), 'w') as f:
        for t, x, y, yaw in rows:
            f.write(f'{t:.6f} {x:.6f} {y:.6f} 0 0 0 {math.sin(yaw / 2):.9f} {math.cos(yaw / 2):.9f}\n')
    print(f'{len(rows)} scans, KISS-ICP estimate written to {args.run_dir}/estimate.tum')


if __name__ == '__main__':
    main()
