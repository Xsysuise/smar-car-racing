#!/usr/bin/env bash
# Private ROS master, real Noetic AMCL/map_server, synthetic odom and scans only.
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd -P)"
mounts=()
args=()
while (( $# )); do
    case "$1" in
        --g6-mask)
            if [[ $# -lt 2 || ! -f "$2" || -L "$2" || -n "${mounts[*]}" ]]; then
                echo "Expected one --g6-mask FILE.raw (regular capture file)" >&2
                exit 2
            fi
            capture=$(realpath -- "$2")
            [[ "$capture" != *,* && "$capture" != *$'\n'* ]] || exit 2
            mounts+=(--mount "type=bind,src=$capture,dst=/g6.raw,readonly"
                     --mount "type=bind,src=$root/car_packages/scorpio_web_teleop/scripts/g6_partial.py,dst=/repo/g6_partial.py,readonly")
            args+=(--g6-mask /g6.raw)
            shift 2 ;;
        *) args+=("$1"); shift ;;
    esac
done
docker run --rm --pull=never --network none --read-only --cap-drop ALL \
    --security-opt=no-new-privileges --user "$(id -u):$(id -g)" \
    --tmpfs /tmp:rw,exec,mode=1777 --workdir /repo \
    -e HOME=/tmp -e ROS_HOME=/tmp/.ros -e ROS_MASTER_URI=http://127.0.0.1:11347 \
    -e ROS_HOSTNAME=127.0.0.1 -e OPENBLAS_NUM_THREADS=1 \
    --mount "type=bind,src=$root/fusion,dst=/repo/fusion,readonly" \
    --mount "type=bind,src=$root/competition,dst=/repo/competition,readonly" \
    --mount "type=bind,src=$root/telemetry,dst=/repo/telemetry,readonly" \
    --mount "type=bind,src=$root/console/maps.py,dst=/repo/console/maps.py,readonly" \
    --mount "type=bind,src=$root/console/rviz,dst=/repo/rviz,readonly" \
    --mount "type=bind,src=$root/scripts/offline_amcl.py,dst=/repo/offline_amcl.py,readonly" \
    --mount "type=bind,src=$root/car_packages/scorpio_web_teleop/config/race/amcl.yaml,dst=/repo/amcl.yaml,readonly" \
    --mount "type=bind,src=$root/car_packages/scorpio_web_teleop/config/race/amcl_trial.yaml,dst=/repo/amcl_trial.yaml,readonly" \
    "${mounts[@]}" \
    --entrypoint /bin/bash ros-noetic-course:latest -ec '
        source /opt/ros/noetic/setup.bash
        mkdir -p "$ROS_HOME/log"
        roscore -p 11347 >/tmp/master.log 2>&1 &
        for i in {1..30}; do
            if rosparam set /use_sim_time true 2>/dev/null; then break; fi
            sleep .1
        done
        python3 -Bu offline_amcl.py "$@" || { tail -n 30 /tmp/*.log >&2; exit 1; }
    ' trial "${args[@]}"
