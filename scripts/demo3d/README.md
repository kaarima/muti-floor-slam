# 3D demo video

A rendered video of one run of the core simulator: the robot drives the
three-floor building, takes the lift twice up and once down, and each floor's
map grows out of the scans mfslam puts in it. Everything shown about the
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

The story: the floors drop in; floor 0 is mapped; at each lift ride the floor
stays open until the barometer and the scans settle it, then a ring spreads
over the floor found (a new floor starts a new map; floor 0, recognised on the
way back, flashes its map). At the end the building sinks away, the three
floor maps fall onto one plane (what a single 2D map would hold), spring back
apart, and the lift links that join them in one pose graph light up, before
the results.

Shots: an orbit around the building, a chase camera beside and ahead of the
robot (so its face shows; walls between the camera and the robot are cut
away), a view of the lift from the west during each ride (slowed down), an
orbit at the end. Overlay: current floor ("checking ?" while open), lift
indicator, barometric height against mfslam's floor height, simulated time and
speed-up, a note at each floor change, and captions that say what is happening
and why it matters.

## One command

```bash
sudo apt install blender ffmpeg python3-numpy python3-pil   # or Blender from blender.org (has the denoiser)
scripts/demo3d/render.sh demo3d_out                          # Cycles on the GPU, 1920x1080
```

The video is `demo3d_out/multi_floor_slam_3d.mp4` (about 79 s). The first
step builds the core (`cmake`) if `build/` is missing.

| quality | engine | size | samples | for |
|---|---|---|---|---|
| `final` (default) | Cycles, GPU | 1920x1080 | 128 | the video |
| `eevee` | EEVEE | 1920x1080 | 64 | faster, less bounce light |
| `preview` | EEVEE | 1280x720 | 16 | checking the shots |

```bash
FRAMES=600-700 scripts/demo3d/render.sh demo3d_out preview   # the first lift ride only
SAMPLES=256 scripts/demo3d/render.sh demo3d_out final        # cleaner, slower
BLENDER=~/blender-4.2/blender scripts/demo3d/render.sh demo3d_out
EXPOSURE=-0.5 scripts/demo3d/render.sh demo3d_out preview    # darker, if it looks washed out
```

Re-running resumes: the simulator run, the plan and every rendered frame are
kept; delete `demo3d_out/frames` to render again with other settings, and
`plan.json` after changing `prepare.py`.

Cycles picks OptiX, CUDA, HIP or oneAPI, whichever has a device; the log
(`demo3d_out/blender_0.log`) says which, or that it fell back to the CPU.
Blender from a Linux distribution may have no denoiser: then frames are
rendered without it and need more samples.

## The three steps

1. `prepare.py RUN_DIR plan.json`: from `mfslam_run_sim RUN_DIR SEED --save-scans`,
   the plan: walls and furniture, each floor's map points with the time they
   appeared, the robot and camera per frame, the values for the overlay.
   Floors are drawn 6 m apart (3 m in the simulator) so the camera fits
   between them. Options: `--fps`, `--drive-speed` (speed-up while driving,
   10x), `--lift-speed` (3x).
2. `blender -b --python scene.py -- plan.json frames [options]`: one PNG per
   frame. Options are in the file's header (`--gpu 1` for Cycles, `--start`,
   `--end`, `--still N` for one frame, effects on or off, `--outline 0` without
   the ink lines, `--exposure -0.5` if your Blender renders it too bright).
3. `finish.py plan.json frames out.mp4`: overlay and H.264 encoding.
   `--title` and `--card` change the opening title and the end card's lines.

## Times

Estimates for the 2360 frames at 1920x1080 (the GPU figures are not measured:
this was set up without one): a recent NVIDIA GPU with
Cycles at 128 samples, about 2 to 6 s a frame (1 to 3 h); EEVEE on a GPU, under
1 s a frame. Without a GPU, EEVEE in software takes about 20 s a frame at
960x540 and 16 samples (with the ink lines), so use `preview` there, or
several processes (`JOBS=4`).
