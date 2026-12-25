#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
export ROS_HOSTNAME=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export DISPLAY=:98 LIBGL_ALWAYS_SOFTWARE=1 LP_NUM_THREADS=3 QT_X11_NO_MITSHM=1
Xvfb :98 -screen 0 1120x660x24 -nolisten tcp >&2 &
roscore >&2 &
for i in {1..35}; do
    if (exec 3<>/dev/tcp/127.0.0.1/11311) 2>/dev/null; then break; fi
    sleep .15
done
exec python3 -u /renderer/render.py
