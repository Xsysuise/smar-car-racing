#!/bin/bash
# Read one existing sensor bag in a container with no ROS master or vehicle.
set -euo pipefail
[[ ( $# == 1 || ( $# == 2 && $2 == --scan ) ) && -f "$1" ]] || { echo "Usage: bash scripts/score_stationary.sh FILE.bag [--scan]" >&2; exit 2; }
root=$(cd "$(dirname "$0")/.." && pwd -P)
module=stationary
if [[ ${2:-} == --scan ]]; then module=coverage; fi
docker run --rm --pull=never --network none --read-only --cap-drop ALL \
  --security-opt=no-new-privileges --user "$(id -u):$(id -g)" \
  --tmpfs /tmp:rw,mode=1777 --workdir /repo -e HOME=/tmp \
  --mount "type=bind,src=$root/fusion,dst=/repo/fusion,readonly" \
  --mount "type=bind,src=$(realpath "$1"),dst=/input.bag,readonly" \
  --entrypoint /bin/bash ros-noetic-course:latest -ec \
  'source /opt/ros/noetic/setup.bash; exec python3 -B -m "fusion.$1" /input.bag' read "$module"
