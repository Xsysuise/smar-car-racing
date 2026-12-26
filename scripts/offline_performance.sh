#!/usr/bin/env bash
# Local files only. No network calls, ROS processes, serial or camera access.
set -euo pipefail
umask 077
cd "$(dirname "$0")/.."
device=${1:-cuda}
if (( $# > 1 )) || [[ $device != cuda && $device != cpu ]]; then
    echo "Usage: bash scripts/offline_performance.sh [cuda|cpu]" >&2
    exit 2
fi
py=${RACE_PYTHON:-python3}
if [[ -z ${RACE_PYTHON:-} && -x "$HOME/miniforge3/envs/ml/bin/python" ]]; then
    py="$HOME/miniforge3/envs/ml/bin/python"
fi
"$py" -B -c "import torch, cv2, numpy, PIL, yaml"
mkdir -p run/performance
out=$(mktemp -d "$PWD/run/performance/trial.XXXXXXXX")
echo "Output $out"
"$py" -B -m chassis.lab > "$out/chassis.json"
"$py" -B -m chassis.trial > "$out/trial.json"
"$py" -B -m perception.replay --synthetic --motion > "$out/vision.jsonl"
"$py" -B -m chassis.sweep --device "$device" > "$out/sweep.json"
"$py" -B -m chassis.report "$out"
