#!/usr/bin/env bash
set -euo pipefail
master=http://127.0.0.1:11321
[[ "${ROS_MASTER_URI:-}" == "$master" || "${ROS_MASTER_URI:-}" == "$master/" ]]
[[ "${ROS_HOSTNAME:-}" == 127.0.0.1 && "${SCORPIO_TRACK_SESSION:-}" == local ]]
cd "$HOME/xsysuise_racing/repo"
exec python3 -Bu -m telemetry.anchor "$@"
