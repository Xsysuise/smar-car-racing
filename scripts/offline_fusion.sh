#!/usr/bin/env bash
# One private ROS master and simulated clock per case. No vehicle access.
set -euo pipefail
umask 077
root="$(cd "$(dirname "$0")/.." && pwd -P)"
bags="${1:-$root/../ros 实训/机器人状态估计（选做）/下发内容}"
if (( $# > 1 )) || [[ $# == 1 && ! -d "$bags" && ! -f "$bags" ]]; then
    echo "Usage: bash scripts/offline_fusion.sh [course-directory | encoder.bag]" >&2
    exit 2
fi
if [[ -e "$bags" ]]; then bags=$(realpath -- "$bags"); fi
cd "$root"
cases=(speed_lag turn_reverse stationary ramp laser_fault wheel_dropout encoder_turn)
if [[ -f "$bags" ]]; then
    cases=(encoder)
elif [[ -f "$bags/forward.bag" && -f "$bags/right.bag" ]]; then
    cases+=(forward right)
elif (( $# == 1 )); then
    echo 'Missing forward.bag or right.bag' >&2
    exit 2
else
    echo 'No course bags found. Running seven synthetic cases only.'
fi
mkdir -p run/fusion
out=$(mktemp -d "$root/run/fusion/trial.XXXXXXXX")
echo "Experiment: $out"
run_case() {
    local name="$1" bag=""
    local mounts=() args=()
    if [[ "$name" = forward || "$name" = right ]]; then
        bag=$(realpath -- "$bags/$name.bag")
    elif [[ "$name" = encoder ]]; then
        bag="$bags"
    fi
    if [[ -n "$bag" ]]; then
        mounts=(--mount "type=bind,src=$bag,dst=/input.bag,readonly")
        args=(/input.bag)
    fi
    docker run --rm --pull=never --network none --user "$(id -u):$(id -g)" \
        --read-only --cap-drop ALL --security-opt=no-new-privileges \
        --tmpfs /tmp:rw,exec,mode=1777 -e HOME=/tmp -e ROS_HOME=/tmp/.ros \
        -e ROS_MASTER_URI=http://127.0.0.1:11341 -e ROS_HOSTNAME=127.0.0.1 \
        -e OPENBLAS_NUM_THREADS=1 --workdir /repo \
        --mount "type=bind,src=$root/fusion,dst=/repo/fusion,readonly" \
        --mount "type=bind,src=$out,dst=/out" "${mounts[@]}" \
        --entrypoint /bin/bash ros-noetic-course:latest -ec \
        'source /opt/ros/noetic/setup.bash
         mkdir -p /tmp/.ros/log
         exec python3 -B -m fusion.replay "$@"' replay "$name" "${args[@]}"
}
# Limit concurrency on laptops. An interrupted run cannot reuse previous results.
jobs=()
failed=0
for name in "${cases[@]}"; do
    run_case "$name" &
    jobs+=("$!")
    if (( ${#jobs[@]} >= 3 )); then
        wait "${jobs[0]}" || failed=1
        jobs=("${jobs[@]:1}")
    fi
done
for pid in "${jobs[@]}"; do wait "$pid" || failed=1; done
if (( failed )); then
    echo "Replay failed. Check $out/*.log" >&2
    exit 1
fi
python3 -B -m fusion.summary "$out" "${cases[@]}"
