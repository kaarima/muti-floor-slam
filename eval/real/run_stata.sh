#!/usr/bin/env bash
# Downloads one MIT Stata Center log, exports it and runs the systems on it.
#   eval/real/run_stata.sh LOG WORK_DIR OUT_DIR
# LOG: a key of eval/real/stata_logs.json. Needs the core tools built in
# build/ (cmake -S core -B build) and `pip install rosbags numpy gdown`.
# Writes OUT_DIR/<system>/{estimate.tum, planar.json, ...} and OUT_DIR/data/info.txt.
set -euo pipefail
log=$1 work=$2 out=$3
here=$(cd "$(dirname "$0")" && pwd)
root="$here/../.."
mkdir -p "$work" "$out/data"
field() { python3 -c "import json,sys; d=json.load(open('$here/stata_logs.json'))['$log']; print($1)"; }

echo "== download $log ($(field "d['size_gb']") GB)"
bag="$work/$log.bag"
[ -s "$bag" ] || gdown --quiet "$(field "d['bag']")" -O "$bag"
gts=()
for part in $(field "' '.join(d['gt'])"); do
  f="$work/${log}_$part.gt.laser.poses"
  [ -s "$f" ] || gdown --quiet "$(field "d['gt']['$part']")" -O "$f"
  gts+=("$f")
done
ls -la "$work"

echo "== export"
python3 "$here/stata_export.py" "$bag" "$out/data" --gt "${gts[@]}"
rm -f "$bag"  # the export is all we need; frees the disk for the next log

echo "== height signal: standstills with a height change over 1 m"
python3 - "$out/data/altitude_imu.txt" <<'PY'
import sys
rows = [tuple(map(float, l.split())) for l in open(sys.argv[1]) if l[0] != '#']
t0 = rows[0][0]
prev = rows[0]
for r in rows[1:]:
    if abs(r[1] - prev[1]) > 1.0:
        print(f'  height {prev[1]:.2f} -> {r[1]:.2f} m between {prev[0]-t0:.0f} and {r[0]-t0:.0f} s')
    if abs(r[1] - prev[1]) > 1.0 or r[0] - prev[0] > 30:
        prev = r
    elif r[0] - prev[0] > 15:
        prev = r
PY

ev() {  # system dir: planar ATE/RPE (+ floor labels when floors.csv exists) against the ground truth parts
  local d=$1; local fl=()
  [ -s "$d/floors.csv" ] && fl=(--floors "$d/floors.csv" --num-floors 3)
  python3 "$root/eval/evaluate.py" "$d/estimate.tum" "$out/data/ground_truth.tum" --planar "${fl[@]}" \
    --json "$d/planar.json" --max-dt 0.02 || true
}
floorseq() {  # system dir: visited floor sequence vs the log's (both in order of first visit)
  python3 - "$1/floors.csv" "$(field "d['floors']")" <<'PY' || true
import ast, sys
seq = []
for line in open(sys.argv[1]):
    parts = line.split()
    if len(parts) >= 2 and (not seq or seq[-1] != parts[1]):
        seq.append(parts[1])
def canon(s):
    ids = {}
    return [ids.setdefault(x, len(ids)) for x in s]
want = ast.literal_eval(sys.argv[2])
got, exp = canon(seq), canon(want)
print(f'floor sequence {got}, log {exp} (floors {want}): ' + ('match' if got == exp else 'MISMATCH'))
PY
}
echo "== wheel odometry"
mkdir -p "$out/odometry" && cp "$out/data/odometry.tum" "$out/odometry/estimate.tum" && ev "$out/odometry"
echo "== 2D SLAM, single map"
"$root/build/mfslam_run_dataset" "$out/data" "$out/slam2d" --slam2d && ev "$out/slam2d"
echo "== mfslam"
"$root/build/mfslam_run_dataset" "$out/data" "$out/mfslam" --altitude altitude_imu.txt && ev "$out/mfslam" && floorseq "$out/mfslam"
echo "== mfslam without the building-grid heading prior"
"$root/build/mfslam_run_dataset" "$out/data" "$out/mfslam_no_grid" --altitude altitude_imu.txt --no-grid \
  && ev "$out/mfslam_no_grid" && floorseq "$out/mfslam_no_grid"
echo "== mfslam without floor-to-floor alignment"
"$root/build/mfslam_run_dataset" "$out/data" "$out/mfslam_no_cross" --altitude altitude_imu.txt --no-cross-floor \
  && ev "$out/mfslam_no_cross" && floorseq "$out/mfslam_no_cross"
