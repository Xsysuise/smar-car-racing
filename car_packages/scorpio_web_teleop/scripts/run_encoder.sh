#!/usr/bin/env bash
set -euo pipefail
master=http://127.0.0.1:11321
[[ "${ROS_MASTER_URI:-}" == "$master" || "${ROS_MASTER_URI:-}" == "$master/" ]]
[[ "${ROS_HOSTNAME:-}" == 127.0.0.1 && "${SCORPIO_TRACK_SESSION:-}" == local ]]
[[ "${1:-}" == /dev/ttyS0 ]]
exec "$HOME/xsysuise_racing/run/build-encoder/scorpio_base_encoder_node" "$@"
