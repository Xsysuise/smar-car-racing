#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
export ROS_HOSTNAME=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export DISPLAY=:98 LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=3 QT_X11_NO_MITSHM=1
if [[ -n "${RACE_DISPLAY:-}" ]]; then
    mkdir -p -m 1777 /tmp/.X11-unix
    ln -s /tmp/race.socket "/tmp/.X11-unix/X${RACE_DISPLAY#:}"
fi
Xvfb :98 -screen 0 1120x660x24 -nolisten tcp >&2 &
roscore >&2 &
for i in {1..35}; do
    if (exec 3<>/dev/tcp/127.0.0.1/11311) 2>/dev/null; then break; fi
    sleep .15
done
if [[ -n "${RACE_DISPLAY:-}" ]]; then
    DISPLAY="$RACE_DISPLAY" XAUTHORITY=/tmp/race.auth python3 -u /renderer/native.py </dev/null >&2 &
fi
exec python3 -u /renderer/render.py
