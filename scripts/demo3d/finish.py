#!/usr/bin/env python3
"""Adds the overlay to the rendered frames and encodes the video (step 3 of 3).

  scripts/demo3d/finish.py PLAN.json FRAMES_DIR OUT.mp4 [--crf 23] [--maxrate 6M] [--title ...]
                           [--card LINE ...] [--keep DIR]

FRAMES_DIR holds scene.py's frames (00000.png ...). Overlay, all from the plan
(what mfslam estimated online):

  title       for the first seconds, then a small tag top left
  floor       the current floor, top right; "LIFT" with an arrow while riding
  time        simulated time and how much it is sped up, bottom right
  height      barometric height and mfslam's floor height over the run,
              bottom left, with the floor bands and a cursor
  toasts      "Floor 0 -> 1" when mfslam declares a floor change
  captions    what is happening and why it matters (from the plan), bottom
  end card    results over the last seconds (--card, one line each)

Needs Pillow, NumPy and ffmpeg. Missing frames are skipped with a warning, so
a partial render can be checked.
"""

import argparse
import glob
import json
import os
import shutil
import subprocess
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

FLOOR_RGB = [(26, 179, 255), (64, 255, 115), (255, 77, 217)]
# Results from docs/results.md (Gazebo full tour, 5 runs, section 4; MIT
# Stata, section 5). Keep in step with that file.
CARD = [
    'Online multi-floor SLAM: 2D LiDAR + barometer',
    'Gazebo, 5 runs: trajectory error 3.2 ± 0.4 cm',
    'slam_toolbox: 5.1 cm, with no floors (one map for all)',
    'Floor labels right 99.4 % of the time',
    'Map score 0.97 per floor',
    'One real log (MIT Stata): 11 cm, floors right',
]
FONT_PATHS = [
    '/usr/share/fonts/opentype/inter/Inter-SemiBold.otf',
    '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
    '/usr/share/fonts/TTF/DejaVuSans-Bold.ttf',
]
FONT_PATHS_REGULAR = [
    '/usr/share/fonts/opentype/inter/Inter-Regular.otf',
    '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf',
    '/usr/share/fonts/TTF/DejaVuSans.ttf',
]


def font(size, bold=True):
    for path in (FONT_PATHS if bold else FONT_PATHS_REGULAR):
        if os.path.exists(path):
            return ImageFont.truetype(path, size)
    return ImageFont.load_default(size)


def ease(x):
    x = min(max(x, 0.0), 1.0)
    return x * x * (3 - 2 * x)


class Overlay:
    def __init__(self, plan, width, height, title, card):
        self.plan = plan
        self.w, self.h = width, height
        self.s = height / 1080.0
        self.title, self.card = title, card
        fr = plan['frames']
        self.n = len(fr)
        self.fps = plan['fps']
        self.t = np.array([f['t'] for f in fr])
        self.baro = np.array([f['baro'] for f in fr])
        self.zest = np.array([f['z_est'] for f in fr])
        # Speed-up: simulated seconds per video second, smoothed.
        dt = np.gradient(self.t) * self.fps
        k = max(1, int(self.fps))
        self.speed = np.convolve(dt, np.ones(k) / k, mode='same')
        self.changes = [(t, int(f)) for t, f in plan['changes'][1:]]
        prev = [int(plan['changes'][0][1])] + [f for _, f in self.changes[:-1]]
        self.toasts = [(t, a, b) for (t, b), a in zip(self.changes, prev)]
        # Video time of each frame.
        self.vt = np.arange(self.n) / self.fps
        self.f_big = font(int(64 * self.s))
        self.f_mid = font(int(34 * self.s))
        self.f_small = font(int(24 * self.s), bold=False)
        self.f_tag = font(int(22 * self.s))
        self.f_cap = font(int(30 * self.s))
        self.f_cap_sub = font(int(22 * self.s), bold=False)

    def px(self, v):
        return int(round(v * self.s))

    def panel(self, d, box, alpha=150):
        d.rounded_rectangle(box, radius=self.px(14), fill=(10, 14, 22, alpha))

    def draw(self, i, img):
        ov = Image.new('RGBA', img.size, (0, 0, 0, 0))
        d = ImageDraw.Draw(ov)
        f = self.plan['frames'][i]
        vt = self.vt[i]
        end = self.vt[-1]
        outro = self.plan['outro']
        intro = self.plan['intro']
        hud = ease((vt - (intro - 0.3)) / 0.6) * (1 - ease((vt - (end - outro + 0.5)) / 0.8))
        if hud > 0.01:
            self.draw_floor(d, f, hud)
            self.draw_time(d, i, hud)
            self.draw_height(d, i, hud)
            self.draw_toast(d, f['t'], hud)
            self.draw_tag(d, hud)
        self.draw_captions(d, vt, hud)
        self.draw_title(d, vt, self.plan['intro'])
        self.draw_card(d, vt, end, outro)
        return Image.alpha_composite(img.convert('RGBA'), ov).convert('RGB')

    def draw_title(self, d, vt, intro):
        a = ease((vt + 0.2) / 0.5) * (1 - ease((vt - (intro - 0.5)) / 0.6))
        if a <= 0.01:
            return
        al = int(255 * a)
        y = self.h * 0.70
        d.text((self.w / 2, y), self.title[0], font=self.f_big, fill=(255, 255, 255, al), anchor='mm')
        if len(self.title) > 1:
            d.text((self.w / 2, y + self.px(64)), self.title[1], font=self.f_small,
                   fill=(210, 225, 240, al), anchor='mm')

    def draw_tag(self, d, a):
        al = int(220 * a)
        d.text((self.px(40), self.px(36)), self.title[0], font=self.f_tag, fill=(255, 255, 255, al))

    def draw_floor(self, d, f, a):
        floors = sorted(int(k) for k in self.plan['walls'])
        bw, bh, gap = self.px(150), self.px(54), self.px(10)
        x1 = self.w - self.px(40)
        x0 = x1 - bw
        y = self.px(36)
        self.panel(d, (x0 - self.px(16), y - self.px(14), x1 + self.px(16),
                       y + len(floors) * (bh + gap) + self.px(52)), int(140 * a))
        d.text(((x0 + x1) / 2, y + self.px(4)), 'FLOOR', font=self.f_tag,
               fill=(200, 210, 225, int(255 * a)), anchor='mt')
        y += self.px(38)
        doubt = f.get('mood') == 'question'
        for k in reversed(floors):
            on = k == f['floor'] and not f['riding'] and not doubt
            c = FLOOR_RGB[k % len(FLOOR_RGB)]
            box = (x0, y, x1, y + bh)
            if on:
                d.rounded_rectangle(box, radius=self.px(10), fill=c + (int(230 * a),))
                tc = (10, 14, 22, int(255 * a))
            else:
                d.rounded_rectangle(box, radius=self.px(10), outline=c + (int(160 * a),), width=self.px(2))
                tc = c + (int(170 * a),)
            d.text(((x0 + x1) / 2, y + bh / 2), str(k), font=self.f_mid, fill=tc, anchor='mm')
            y += bh + gap
        if f['riding']:
            i = int(round(f['t'] * self.fps))
            up = self.zest_rate(f) >= 0
            label = 'LIFT ↑' if up else 'LIFT ↓'
            blink = 0.6 + 0.4 * abs(np.sin(i / self.fps * 4.0))
            d.text(((x0 + x1) / 2, y + self.px(18)), label, font=self.f_mid,
                   fill=(255, 190, 60, int(255 * a * blink)), anchor='mm')
        elif doubt:
            i = int(round(f['t'] * self.fps))
            blink = 0.6 + 0.4 * abs(np.sin(i / self.fps * 4.0))
            d.text(((x0 + x1) / 2, y + self.px(18)), 'checking ?', font=self.f_mid,
                   fill=(255, 210, 60, int(255 * a * blink)), anchor='mm')

    def zest_rate(self, f):
        i = int(np.searchsorted(self.t, f['t']))
        j0, j1 = max(i - 3, 0), min(i + 3, self.n - 1)
        return self.baro[j1] - self.baro[j0]

    def draw_time(self, d, i, a):
        t = self.t[i]
        m, s = divmod(int(t), 60)
        sp = self.speed[i]
        text = f'{m:d}:{s:02d}  sim time'
        sub = f'{sp:.0f}x' if sp >= 1.5 else 'real time'
        x1, y1 = self.w - self.px(40), self.h - self.px(36)
        self.panel(d, (x1 - self.px(260), y1 - self.px(96), x1 + self.px(16), y1 + self.px(14)), int(140 * a))
        d.text((x1, y1 - self.px(50)), text, font=self.f_mid, fill=(255, 255, 255, int(255 * a)), anchor='rb')
        d.text((x1, y1), sub, font=self.f_small, fill=(255, 190, 60, int(255 * a)), anchor='rb')

    def draw_height(self, d, i, a):
        gw, gh = self.px(560), self.px(190)
        x0, y1 = self.px(40), self.h - self.px(40)
        y0, x1 = y1 - gh, x0 + gw
        self.panel(d, (x0 - self.px(16), y0 - self.px(50), x1 + self.px(16), y1 + self.px(14)), int(140 * a))
        d.text((x0, y0 - self.px(40)), 'Height: barometer (grey), mfslam floor (colour)', font=self.f_small,
               fill=(220, 228, 240, int(255 * a)))
        fh = self.plan['floor_height']
        floors = sorted(int(k) for k in self.plan['walls'])
        zmin, zmax = -0.8, fh * floors[-1] + 0.8
        tmax = self.plan['t_end']

        def P(t, z):
            return x0 + gw * t / tmax, y1 - gh * (z - zmin) / (zmax - zmin)

        for k in floors:
            _, y = P(0, k * fh)
            c = FLOOR_RGB[k % len(FLOOR_RGB)]
            d.line((x0, y, x1, y), fill=c + (int(70 * a),), width=self.px(1))
            d.text((x0 - self.px(6), y), str(k), font=self.f_tag, fill=c + (int(200 * a),), anchor='rm')
        step = max(1, self.n // 600)
        pts = [P(self.t[j], self.baro[j]) for j in range(0, i + 1, step)]
        if len(pts) > 1:
            d.line(pts, fill=(170, 175, 185, int(200 * a)), width=self.px(2))
        # mfslam's floor height, coloured by floor.
        fr = self.plan['frames']
        seg, col = [], None
        for j in range(0, i + 1, step):
            c = FLOOR_RGB[fr[j]['floor'] % len(FLOOR_RGB)]
            p = P(self.t[j], self.zest[j])
            if c != col and seg:
                d.line(seg + [p], fill=col + (int(255 * a),), width=self.px(4))
                seg = []
            seg.append(p)
            col = c
        if len(seg) > 1:
            d.line(seg, fill=col + (int(255 * a),), width=self.px(4))
        cx, cy = P(self.t[i], self.zest[i])
        r = self.px(7)
        d.ellipse((cx - r, cy - r, cx + r, cy + r), fill=(255, 255, 255, int(255 * a)))

    def draw_toast(self, d, t, a):
        for tc, fa, fb in self.toasts:
            # Toast for 6 simulated seconds, faded in and out.
            u = (t - tc) / 6.0
            if 0 <= u <= 1:
                al = a * ease(u / 0.12) * (1 - ease((u - 0.8) / 0.2))
                c = FLOOR_RGB[fb % len(FLOOR_RGB)]
                text = f'Floor change detected: {fa} → {fb}'
                cx, y = self.w / 2, self.px(70)
                tw = d.textlength(text, font=self.f_mid)
                self.panel(d, (cx - tw / 2 - self.px(28), y - self.px(36), cx + tw / 2 + self.px(28),
                               y + self.px(36)), int(170 * al))
                d.rounded_rectangle((cx - tw / 2 - self.px(28), y - self.px(36), cx - tw / 2 - self.px(20),
                                     y + self.px(36)), radius=self.px(4), fill=c + (int(255 * al),))
                d.text((cx, y), text, font=self.f_mid, fill=(255, 255, 255, int(255 * al)), anchor='mm')

    def draw_captions(self, d, vt, hud):
        """Caption at the bottom: between the height graph and the clock while
        the HUD shows, centred and larger once it has gone."""
        for t0, t1, head, sub in self.plan.get('captions', []):
            a = ease((vt - t0) / 0.4) * (1 - ease((vt - (t1 - 0.4)) / 0.4))
            if a <= 0.01:
                continue
            if hud > 0.5:
                cx = (self.px(40 + 560 + 40) + self.w - self.px(40 + 260 + 40)) / 2
                f1, f2, y = self.f_cap, self.f_cap_sub, self.h - self.px(118)
            else:
                cx = self.w / 2
                f1, f2, y = self.f_mid, self.f_small, self.h - self.px(130)
            tw = max(d.textlength(head, font=f1), d.textlength(sub, font=f2))
            x0, x1 = cx - tw / 2 - self.px(30), cx + tw / 2 + self.px(30)
            self.panel(d, (x0, y - self.px(44), x1, y + self.px(52)), int(175 * a))
            d.rounded_rectangle((x0, y - self.px(44), x0 + self.px(8), y + self.px(52)), radius=self.px(4),
                                fill=(255, 160, 50, int(255 * a)))
            d.text((cx, y - self.px(14)), head, font=f1, fill=(255, 255, 255, int(255 * a)), anchor='mm')
            d.text((cx, y + self.px(26)), sub, font=f2, fill=(205, 218, 235, int(255 * a)), anchor='mm')

    def draw_card(self, d, vt, end, outro):
        start = self.plan.get('card_at', end - outro + 1.5)
        a = ease((vt - start) / 1.2)
        if a <= 0.01:
            return
        lines = self.card
        lh = self.px(58)
        top = self.h / 2 - len(lines) * lh / 2
        wmax = max(d.textlength(s, font=self.f_mid) for s in lines)
        self.panel(d, (self.w / 2 - wmax / 2 - self.px(48), top - self.px(40),
                       self.w / 2 + wmax / 2 + self.px(48), top + len(lines) * lh + self.px(24)), int(175 * a))
        for k, s in enumerate(lines):
            fnt = self.f_mid
            fill = (255, 255, 255, int(255 * a)) if k else (255, 190, 60, int(255 * a))
            d.text((self.w / 2, top + k * lh + lh / 2), s, font=fnt, fill=fill, anchor='mm')


def double_rate(rate):
    """'6M' -> '12M': x264's rate buffer, two seconds at the cap."""
    num, unit = (rate[:-1], rate[-1]) if rate[-1] in 'kKmM' else (rate, '')
    return f'{2 * float(num):g}{unit}'


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('plan')
    ap.add_argument('frames')
    ap.add_argument('out')
    ap.add_argument('--crf', type=int, default=23, help='x264 quality (lower: better, bigger file)')
    ap.add_argument('--maxrate', default='6M', help='bitrate cap, so the file stays small (e.g. 6M)')
    ap.add_argument('--title', nargs='+', default=['Multi-floor SLAM',
                                                    'One robot, three floors, a lift: mapped online'])
    ap.add_argument('--card', nargs='+', default=CARD, help='end card lines (the first is the heading)')
    ap.add_argument('--keep', help='also keep the overlaid frames in this directory')
    args = ap.parse_args()

    if not shutil.which('ffmpeg'):
        sys.exit('ffmpeg not found')
    plan = json.load(open(args.plan))
    files = sorted(glob.glob(os.path.join(args.frames, '*.png')))
    if not files:
        sys.exit(f'no frames in {args.frames}')
    w, h = Image.open(files[0]).size
    ov = Overlay(plan, w, h, args.title, args.card)
    have = {int(os.path.splitext(os.path.basename(p))[0]): p for p in files}
    missing = [i for i in range(ov.n) if i not in have]
    if missing:
        print(f'warning: {len(missing)} of {ov.n} frames missing (first {missing[0]}); they are skipped')
    if args.keep:
        os.makedirs(args.keep, exist_ok=True)
    cmd = ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}',
           '-r', str(plan['fps']), '-i', '-', '-c:v', 'libx264', '-preset', 'slow', '-crf', str(args.crf),
           '-maxrate', args.maxrate, '-bufsize', double_rate(args.maxrate),
           '-pix_fmt', 'yuv420p', '-movflags', '+faststart', args.out]
    enc = subprocess.Popen(cmd, stdin=subprocess.PIPE)
    done = 0
    for i in range(ov.n):
        if i not in have:
            continue
        img = ov.draw(i, Image.open(have[i]))
        if args.keep:
            img.save(os.path.join(args.keep, f'{i:05d}.png'))
        enc.stdin.write(img.tobytes())
        done += 1
        if done % 300 == 0:
            print(f'{done} frames')
    enc.stdin.close()
    if enc.wait():
        sys.exit('ffmpeg failed')
    print(f'{args.out}: {done} frames, {done / plan["fps"]:.1f} s')


if __name__ == '__main__':
    main()
