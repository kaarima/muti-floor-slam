# 3D demo video

A rendered video (about 38 s) of one run of the core simulator: the robot
takes the lift twice up and once down through the three-floor building, and
each floor's map grows out of the scans mfslam puts in it. Everything shown about the
robot (pose, floor, map) is what mfslam estimated online; the ground truth is
only used to place the start pose in the building.

The scene, at dusk: each floor has its own look (a tiled lobby, a wooden
office, a lab) with desks, screens, chairs, sofas and plants, lit from inside;
the outer walls are cut down, with windows, so the camera sees in. The robot is
a small rounded delivery robot with a screen face: it blinks, looks puzzled
(with a "?" over its head) from the start of a lift ride until mfslam declares
the floor, then smiles. Its 2D LiDAR shows as red rays with a bright sweep and
glowing hits; the antenna bulb has the colour of the floor it believes it is
on. A barometer gauge on the lift shaft follows the barometric height.

The story: it opens on the building with the robot already in the lift and
floor 0's map (made before the first ride) sweeping in; at each lift ride
(the first starts at 3 s) the floor stays open until the barometer and the scans settle it, then a ring spreads
over the floor found (a new floor starts a new map; floor 0, recognised on the
way back, flashes its map). At the end the building sinks away, the three
floor maps fall onto one plane (what a single 2D map would hold), spring back
apart, and the lift links that join them in one pose graph light up, before
the results.

Shots: a swoop from outside the building down to the lift, a view of the
lift from straight west during each ride (slowed down; the gauge stands beside
the robot, and a shaft post that would stand in front of it is hidden), a
chase camera beside and ahead of the robot (so its face shows; walls between
the camera and the robot are cut away), an orbit at the end. Floor labels
only show when the camera is far enough for them to fit in the frame. Overlay: current floor ("checking ?" while open), lift
indicator, barometric height against mfslam's floor height, simulated time and
speed-up, a note at each floor change, and captions that say what is happening
and why it matters.

## One command

```bash
sudo apt install blender ffmpeg python3-numpy python3-pil   # or Blender from blender.org (has the denoiser)
scripts/demo3d/render.sh demo3d_out                          # Cycles on the GPU, 1920x1080
```

The video is `demo3d_out/multi_floor_slam_3d.mp4` (about 38 s, H.264 capped
at 6 Mbit/s, so under 30 MB at 1080p). The first step builds the core
(`cmake`) if `build/` is missing.

| quality | engine | size | samples | for |
|---|---|---|---|---|
| `final` (default) | Cycles, GPU | 1920x1080 | 128 | the video |
| `eevee` | EEVEE | 1920x1080 | 64 | faster, less bounce light |
| `preview` | EEVEE | 1280x720 | 16 | checking the shots |

```bash
FRAMES=60-200 scripts/demo3d/render.sh demo3d_out preview    # the first lift ride only
SAMPLES=256 scripts/demo3d/render.sh demo3d_out final        # cleaner, slower
BLENDER=~/blender-4.2/blender scripts/demo3d/render.sh demo3d_out
EXPOSURE=-0.5 scripts/demo3d/render.sh demo3d_out preview    # darker, if it looks washed out
```

Re-running resumes: the simulator run, the plan and every rendered frame are
kept; delete `demo3d_out/frames` to render again with other settings or
after changing `scene.py`, and `plan.json` too after changing `prepare.py`.

Cycles picks OptiX, CUDA, HIP or oneAPI, whichever has a device; the log
(`demo3d_out/blender_0.log`) says which, or that it fell back to the CPU.
Blender from a Linux distribution may have no denoiser: then frames are
rendered without it and need more samples.

## The three steps

1. `prepare.py RUN_DIR plan.json`: from `mfslam_run_sim RUN_DIR SEED --save-scans`,
   the plan: walls and furniture, each floor's map points with the time they
   appeared, the robot and camera per frame, the values for the overlay.
   Floors are drawn 6 m apart (3 m in the simulator) so the camera fits
   between them. The video starts 2 s (simulated) before the first lift ride
   and stops 16 s after the last floor change. Options: `--fps`,
   `--drive-speed` (speed-up while driving, 24x), `--lift-speed` (4x).
2. `blender -b --python scene.py -- plan.json frames [options]`: one PNG per
   frame. Options are in the file's header (`--gpu 1` for Cycles, `--start`,
   `--end`, `--still N` for one frame, effects on or off, `--outline 0` without
   the ink lines, `--exposure -0.5` if your Blender renders it too bright).
3. `finish.py plan.json frames out.mp4`: overlay and H.264 encoding.
   `--title` and `--card` change the opening title and the end card's lines
   (the default card quotes `docs/results.md`); `--crf` (23) and `--maxrate`
   (6M) set the quality and the file size.

## Times

Estimates for the 1129 frames at 1920x1080 (the GPU figures are not measured:
this was set up without one): a recent NVIDIA GPU with
Cycles at 128 samples, about 2 to 6 s a frame (40 min to 2 h); EEVEE on a GPU, under
1 s a frame. Without a GPU, EEVEE in software takes about 20 s a frame at
960x540 and 16 samples (with the ink lines), so use `preview` there, or
several processes (`JOBS=4`).
