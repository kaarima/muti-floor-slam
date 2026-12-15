# 3D demo video

A rendered video of one run of the core simulator: the robot drives the
three-floor building, takes the lift twice up and once down, and each floor's
map grows out of the scans mfslam puts in it. Everything shown about the
robot (pose, floor, map) is what mfslam estimated online; the ground truth is
only used to place the start pose in the building.

Shots: an orbit around the building, a chase camera behind the robot, a side
view of the lift during each ride (slowed down), an orbit at the end with the
results. Overlay: current floor, lift indicator, barometric height against
mfslam's floor height, simulated time and speed-up, a note at each floor
change.

## One command

```bash
sudo apt install blender ffmpeg python3-numpy python3-pil   # or Blender from blender.org (has the denoiser)
scripts/demo3d/render.sh demo3d_out                          # Cycles on the GPU, 1920x1080
```

The video is `demo3d_out/multi_floor_slam_3d.mp4` (about 68 s). The first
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
   `--end`, `--still N` for one frame, effects on or off).
3. `finish.py plan.json frames out.mp4`: overlay and H.264 encoding.
   `--title` and `--card` change the opening title and the end card's lines.

## Times

Estimates for the 2030 frames at 1920x1080 (the GPU figures are not measured:
this was set up without one): a recent NVIDIA GPU with
Cycles at 128 samples, about 2 to 6 s a frame (1 to 3 h); EEVEE on a GPU, under
1 s a frame. Without a GPU, EEVEE in software takes about 12 s a frame at
1280x720 and 16 samples, so use `preview` there, or several processes
(`JOBS=4`).
