#!/usr/bin/env python3
"""Floor-change demo video from a core simulator run.

  mfslam_run_sim RUN_DIR 1 --save-scans
  scripts/render_demo.py RUN_DIR demo.mp4 [--speed 10] [--fps 20]

Replays the run as mfslam saw it, live: every scan is drawn at mfslam's
online pose estimate (estimate.tum) into the map of the floor mfslam
believed it was on at that moment (floors.csv). Nothing comes from the
ground truth, so the video shows what the robot knew, when it knew it.

  big panel     the map of the current floor as it grows, path, robot, scan
  right column  the three floor maps side by side in time, current one framed
  bottom        estimated height (barometer + graph) and the floor changes

Needs numpy, Pillow and ffmpeg (libx264).
"""

import argparse
import math
import os
import subprocess

import numpy as np
from PIL import Image, ImageDraw, ImageFont

W, H = 1280, 720
MAIN = (20, 64, 820, 480)     # x0, y0, x1, y1 of the current-floor map
ALT = (20, 510, 820, 700)     # height plot
SIDE_X0, SIDE_X1 = 850, 1260  # floor thumbnails
BG = (250, 250, 248)
INK = (40, 40, 40)
GREY = (150, 150, 150)
ACCENT = (214, 96, 40)
PATH = (46, 110, 190)
FLOOR_COLOURS = [(46, 110, 190), (40, 150, 110), (150, 90, 180), (200, 140, 30)]


def font(size, bold=False):
    name = 'DejaVuSans-Bold.ttf' if bold else 'DejaVuSans.ttf'
    for d in ('/usr/share/fonts/truetype/dejavu', '/usr/share/fonts/dejavu', '/Library/Fonts'):
        p = os.path.join(d, name)
        if os.path.exists(p):
            return ImageFont.truetype(p, size)
    return ImageFont.load_default()


def load(run_dir):
    est = np.loadtxt(os.path.join(run_dir, 'estimate.tum'))
    t = est[:, 0]
    yaw = 2.0 * np.arctan2(est[:, 6], est[:, 7])
    pose = np.column_stack([est[:, 1], est[:, 2], est[:, 3], yaw])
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
            ok = r > 0.05
            scans.append((v[0], r[ok], ang[ok]))
    if len(scans) != len(t):
        raise SystemExit('scans.txt and estimate.tum do not match: run mfslam_run_sim with --save-scans')
    return t, pose, floor, changes, scans


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('run_dir')
    ap.add_argument('out')
    ap.add_argument('--speed', type=float, default=10.0, help='simulated seconds per video second')
    ap.add_argument('--fps', type=int, default=20)
    args = ap.parse_args()

    t, pose, floor, changes, scans = load(args.run_dir)
    floors = sorted(set(floor.tolist()))
    # World points of every scan at the online estimate.
    pts = []
    for (ts, r, a), p in zip(scans, pose):
        c, s = math.cos(p[3]), math.sin(p[3])
        lx, ly = r * np.cos(a), r * np.sin(a)
        pts.append(np.column_stack([p[0] + c * lx - s * ly, p[1] + s * lx + c * ly]))
    allp = np.vstack([np.vstack(pts), pose[:, :2]])
    lo = np.percentile(allp, 0.2, axis=0) - 1.0
    hi = np.percentile(allp, 99.8, axis=0) + 1.0
    mw, mh = MAIN[2] - MAIN[0], MAIN[3] - MAIN[1]
    scale = min(mw / (hi[0] - lo[0]), mh / (hi[1] - lo[1]))
    gw, gh = int((hi[0] - lo[0]) * scale), int((hi[1] - lo[1]) * scale)
    ox, oy = MAIN[0] + (mw - gw) // 2, MAIN[1] + (mh - gh) // 2

    def to_px(xy):
        return (xy[..., 0] - lo[0]) * scale, gh - 1 - (xy[..., 1] - lo[1]) * scale

    hits = {f: np.zeros((gh, gw), np.float32) for f in floors}
    paths = {f: [] for f in floors}

    n_side = len(floors)
    side_h = (ALT[3] - MAIN[1] - 30 * n_side) // n_side
    side_scale = min((SIDE_X1 - SIDE_X0) / gw, side_h / gh)
    tw, th = int(gw * side_scale), int(gh * side_scale)

    z_lo, z_hi = pose[:, 2].min() - 0.8, pose[:, 2].max() + 0.8
    t0, t1 = t[0], t[-1]

    def alt_px(tt, zz):
        x = ALT[0] + 50 + (tt - t0) / (t1 - t0) * (ALT[2] - ALT[0] - 60)
        y = ALT[3] - 22 - (zz - z_lo) / (z_hi - z_lo) * (ALT[3] - ALT[1] - 50)
        return x, y

    f_title, f_big, f_mid, f_small = font(22, True), font(20, True), font(16), font(13)
    ff = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
                           '-s', f'{W}x{H}', '-r', str(args.fps), '-i', '-', '-c:v', 'libx264', '-pix_fmt',
                           'yuv420p', '-crf', '26', '-preset', 'medium', '-movflags', '+faststart', args.out],
                          stdin=subprocess.PIPE)

    def hit_image(f, w, h):
        g = hits[f]
        v = np.clip(g / 3.0, 0, 1)
        img = np.empty((gh, gw, 3), np.uint8)
        for k in range(3):
            img[..., k] = (BG[k] * (1 - v) + INK[k] * v).astype(np.uint8)
        im = Image.fromarray(img)
        return im if (w, h) == (gw, gh) else im.resize((w, h), Image.LANCZOS)

    i = 0
    dt = args.speed / args.fps
    frame_t = t0
    last_change = None
    while frame_t <= t1 + dt:
        while i < len(t) and t[i] <= frame_t:
            f = floor[i]
            u, v = to_px(pts[i])
            ok = (u >= 0) & (u < gw) & (v >= 0) & (v < gh)
            np.add.at(hits[f], (v[ok].astype(int), u[ok].astype(int)), 1.0)
            paths[f].append(pose[i, :2].copy())
            i += 1
        k = max(i - 1, 0)
        f = floor[k]
        for ct, cf in changes[1:]:
            if ct <= t[k]:
                last_change = (ct, int(cf))

        im = Image.new('RGB', (W, H), BG)
        d = ImageDraw.Draw(im)
        d.text((20, 14), 'Multi-floor SLAM, live: map, floor and height as the robot knows them', font=f_title, fill=INK)
        d.text((W - 20, 18), f't = {t[k]:5.1f} s   ({args.speed:g}x)', font=f_mid, fill=GREY, anchor='ra')

        # Current floor, big.
        im.paste(hit_image(f, gw, gh), (ox, oy))
        col = FLOOR_COLOURS[floors.index(f) % len(FLOOR_COLOURS)]
        d.rectangle([MAIN[0] - 2, MAIN[1] - 2, MAIN[2] + 2, MAIN[3] + 2], outline=col, width=3)
        d.text((MAIN[0] + 10, MAIN[1] + 8), f'Floor {f}', font=f_big, fill=col)
        if len(paths[f]) > 1:
            u, v = to_px(np.array(paths[f]))
            d.line(list(zip((u + ox).tolist(), (v + oy).tolist())), fill=PATH, width=2)
        su, sv = to_px(pts[k])
        for a, b in zip((su + ox)[::3], (sv + oy)[::3]):
            d.point((a, b), fill=ACCENT)
        pu, pv = to_px(pose[k, :2])
        pu, pv, yaw = pu + ox, pv + oy, pose[k, 3]
        tri = [(pu + 13 * math.cos(yaw), pv - 13 * math.sin(yaw)),
               (pu + 8 * math.cos(yaw + 2.5), pv - 8 * math.sin(yaw + 2.5)),
               (pu + 8 * math.cos(yaw - 2.5), pv - 8 * math.sin(yaw - 2.5))]
        d.polygon(tri, fill=ACCENT, outline=INK)
        moving_z = k > 5 and abs(pose[k, 2] - pose[k - 5, 2]) > 0.05
        if moving_z:
            msg = 'In the lift: height changing'
        elif last_change and t[k] - last_change[0] < 6.0:
            msg = f'Floor change detected: now on floor {last_change[1]}'
        else:
            msg = None
        if msg:
            bw = d.textlength(msg, font=f_big) + 24
            d.rounded_rectangle([MAIN[2] - bw - 10, MAIN[1] + 8, MAIN[2] - 10, MAIN[1] + 40], 6, fill=ACCENT)
            d.text((MAIN[2] - bw + 2, MAIN[1] + 12), msg, font=f_big, fill=(255, 255, 255))

        # All floors, small.
        y = MAIN[1] - 2
        for g in reversed(floors):
            c = FLOOR_COLOURS[floors.index(g) % len(FLOOR_COLOURS)]
            d.text((SIDE_X0, y), f'Floor {g}' + ('  (robot here)' if g == f else ''), font=f_mid,
                   fill=c if g == f else GREY)
            im.paste(hit_image(g, tw, th), (SIDE_X0, y + 22))
            d.rectangle([SIDE_X0 - 1, y + 21, SIDE_X0 + tw, y + 22 + th], outline=c if g == f else (210, 210, 210),
                        width=3 if g == f else 1)
            y += th + 30

        # Height.
        d.text((ALT[0], ALT[1] - 4), 'Estimated height (m) and floor', font=f_mid, fill=INK)
        for g in floors:
            zz = 3.0 * g
            if z_lo <= zz <= z_hi:
                _, yy = alt_px(t0, zz)
                d.line([(ALT[0] + 50, yy), (ALT[2] - 10, yy)], fill=(225, 225, 225), width=1)
                d.text((ALT[0] + 42, yy), f'{zz:g}', font=f_small, fill=GREY, anchor='rm')
        for ct, cf in changes[1:]:
            if ct <= t[k]:
                xx, _ = alt_px(ct, 0)
                d.line([(xx, ALT[1] + 22), (xx, ALT[3] - 22)], fill=ACCENT, width=1)
                d.text((xx + 3, ALT[1] + 22), f'floor {int(cf)}', font=f_small, fill=ACCENT)
        xs, ys = alt_px(t[:k + 1:5], pose[:k + 1:5, 2])
        if len(xs) > 1:
            d.line(list(zip(xs.tolist(), ys.tolist())), fill=PATH, width=2)
        xx, yy = alt_px(t[k], pose[k, 2])
        d.ellipse([xx - 4, yy - 4, xx + 4, yy + 4], fill=ACCENT)
        d.text((ALT[2] - 10, ALT[3] - 4), 'time', font=f_small, fill=GREY, anchor='rd')

        ff.stdin.write(im.tobytes())
        frame_t += dt
    ff.stdin.close()
    if ff.wait() != 0:
        raise SystemExit('ffmpeg failed')
    print(f'{args.out}: {int((t1 - t0) / dt)} frames, {(t1 - t0) / args.speed:.0f} s')


if __name__ == '__main__':
    main()
