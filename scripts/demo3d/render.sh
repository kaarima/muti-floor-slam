#!/usr/bin/env bash
# Makes the 3D demo video in one go: a core simulator run, the plan, the
# Blender frames, the overlay and the MP4.
#
#   scripts/demo3d/render.sh [OUT_DIR] [final|eevee|preview] [SEED]
#
#   final    1920x1080, Cycles on the GPU, 128 samples (default)
#   eevee    1920x1080, EEVEE, 64 samples: faster, less light bouncing
#   preview  1280x720, EEVEE, 16 samples, no bounce light: to check the shots
#
# Env: BLENDER (default blender), JOBS (Blender processes sharing the frames,
# default 1; more only helps on the CPU or with several GPUs), SAMPLES (to
# override the quality's sample count), FRAMES=FIRST-LAST (render only those,
# e.g. 600-700 for the first lift ride, to check a shot), EXPOSURE (stops,
# e.g. -0.5 if your Blender renders the scene too bright).
# Writes OUT_DIR/run (simulator), plan.json, frames/, multi_floor_slam_3d.mp4.
# Re-running resumes: the run, the plan and rendered frames are kept.
set -euo pipefail
root=$(cd "$(dirname "$0")/../.." && pwd)
out=$(realpath -m "${1:-demo3d_out}")
quality=${2:-final}
seed=${3:-1}
blender=${BLENDER:-blender}
jobs=${JOBS:-1}

case "$quality" in
  final)   opts=(--width 1920 --height 1080 --gpu 1 --samples "${SAMPLES:-128}") ;;
  eevee)   opts=(--width 1920 --height 1080 --samples "${SAMPLES:-64}") ;;
  preview) opts=(--width 1280 --height 720 --samples "${SAMPLES:-16}" --gi 0) ;;
  *) echo "quality: final, eevee or preview" >&2; exit 2 ;;
esac
opts+=(--exposure "${EXPOSURE:-0}")

mkdir -p "$out"
if [ ! -x "$root/build/mfslam_run_sim" ]; then
  cmake -S "$root/core" -B "$root/build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$root/build" -j
fi
if [ ! -f "$out/run/scans.txt" ]; then
  "$root/build/mfslam_run_sim" "$out/run" "$seed" --save-scans
fi
if [ ! -f "$out/plan.json" ]; then
  python3 "$root/scripts/demo3d/prepare.py" "$out/run" "$out/plan.json"
fi

# EEVEE needs a display (OpenGL); on a machine without one, xvfb-run gives it.
wrap=()
if [ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ] && command -v xvfb-run > /dev/null; then
  wrap=(xvfb-run -a)
fi
n=$(python3 -c "import json, sys; print(len(json.load(open(sys.argv[1]))['frames']))" "$out/plan.json")
first=0; last=$n
if [ -n "${FRAMES:-}" ]; then first=${FRAMES%-*}; last=$(( ${FRAMES#*-} + 1 )); fi
chunk=$(( (last - first + jobs - 1) / jobs ))
pids=()
for ((j = 0; j < jobs; j++)); do
  start=$(( first + j * chunk )); end=$(( start + chunk < last ? start + chunk : last ))
  "${wrap[@]}" "$blender" -b --python "$root/scripts/demo3d/scene.py" -- \
    "$out/plan.json" "$out/frames" "${opts[@]}" --start "$start" --end "$end" \
    > "$out/blender_$j.log" 2>&1 &
  pids+=($!)
done
echo "rendering frames $first to $((last - 1)) of $n ($quality) with $jobs Blender process(es); progress: tail -f $out/blender_0.log"
status=0
for p in "${pids[@]}"; do wait "$p" || status=1; done
if [ "$status" -ne 0 ]; then
  echo "a Blender process failed; see $out/blender_*.log" >&2
  exit 1
fi
python3 "$root/scripts/demo3d/finish.py" "$out/plan.json" "$out/frames" "$out/multi_floor_slam_3d.mp4"
