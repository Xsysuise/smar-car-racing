#!/bin/bash
set -eo pipefail
source /opt/ros/noetic/setup.bash
export ROS_HOSTNAME=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
export ROS_PACKAGE_PATH="/assets:${ROS_PACKAGE_PATH}"
unset LIBGL_ALWAYS_SOFTWARE
export QT_X11_NO_MITSHM=1 __NV_PRIME_RENDER_OFFLOAD=1 __GLX_VENDOR_LIBRARY_NAME=nvidia
glxinfo -B | grep 'OpenGL renderer string: NVIDIA' >&2 || exit 42
if [[ ! -x /build/viewport || /renderer/viewport.cpp -nt /build/viewport ]]; then
    g++ -Wno-register -std=c++17 -fPIC -O1 /renderer/viewport.cpp -o /build/viewport.$$ \
        $(pkg-config --cflags --libs rviz Qt5Widgets) -lGL -lX11 >&2
    mv /build/viewport.$$ /build/viewport
fi
roscore </dev/null >&2 &
for i in {1..50}; do
    if (exec 3<>/dev/tcp/127.0.0.1/11311) 2>/dev/null; then break; fi
    sleep .1
done
rosparam set /use_sim_time true >&2
python3 -u /renderer/render.py <&0 >&2 &
relay=$!
/build/viewport </dev/null &
viewer=$!
wait -n "$viewer" "$relay"
