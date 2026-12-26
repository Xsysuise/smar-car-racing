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
/opt/ros/noetic/lib/amcl/amcl _use_map_topic:=true _tf_broadcast:=false \
    _global_frame_id:=local_map _odom_frame_id:=odom _base_frame_id:=base_footprint \
    _min_particles:=250 _max_particles:=1600 _resample_interval:=1 _update_min_d:=-1.0 \
    _update_min_a:=-1.0 _laser_max_beams:=100 _save_pose_rate:=-1.0 \
    map:=/race/amcl_map initialpose:=/race/seed </dev/null >&2 &
amcl=$!
python3 -u /renderer/render.py <&0 >&2 &
relay=$!
/build/viewport </dev/null &
viewer=$!
wait -n "$viewer" "$relay" "$amcl"
