#!/usr/bin/env bash
# Downloads standard 2D pose-graph benchmarks (g2o format) into data/.
# Copies hosted with SE-Sync (Rosen et al.); originally from the Intel
# Research Lab (D. Haehnel), MIT Killian Court, MIT CSAIL, Olson's Manhattan
# world (M3500), Kaess' City10000 and the ais2klinik dataset (Freiburg).
set -euo pipefail
cd "$(dirname "$0")/.."
mkdir -p data
base="https://raw.githubusercontent.com/david-m-rosen/SE-Sync/master/data"
for f in intel MIT CSAIL manhattan city10000 ais2klinik; do
  if [[ -s "data/$f.g2o" ]]; then
    echo "data/$f.g2o already present"
  else
    echo "fetching $f.g2o"
    curl -sSfL -o "data/$f.g2o" "$base/$f.g2o"
  fi
done
