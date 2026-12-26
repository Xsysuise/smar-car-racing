#!/usr/bin/env bash
# Build only. No master, driver or other ROS node is started here.
set -eo pipefail
umask 077
if (( $# > 1 )) || [[ ${1:-} != "" && ${1:-} != --encoder ]]; then
    echo "Usage: bash scripts/build_car.sh [--encoder]" >&2
    exit 2
fi
mode=${1:-}
set --
base="$HOME/xsysuise_racing"
ws="$base/catkin_ws"
repo="$(cd "$(dirname "$0")/.." && pwd -P)"
[[ "$repo" == "$base/repo" && ! -L "$base" && ! -L "$ws" ]] || {
    echo "Run from the separate xsysuise_racing/repo checkout on the car." >&2
    exit 2
}
revision=0703d212d97256c266e453cdce4f42141b539ee2
mkdir -p "$base"/run/{ros,logs,maps,experiments,debug_records}
if [[ ! -e "$ws" ]]; then
    git -C "$HOME/scorpio" cat-file -e "$revision^{commit}"
    mkdir "$ws"
    git -C "$HOME/scorpio" archive "$revision" src/CMakeLists.txt \
        src/scorpio/{rf2o_laser_odometry,scorpio_bringup,scorpio_description,scorpio_teleop} \
        src/scorpio_app/{scorpio_navigation,scorpio_slam} \
        src/scorpio_driver/{base,lidar/ydlidar_g6,camera} | tar -x -C "$ws"
    git -C "$HOME/scorpio" show "$revision:LICENSE" > "$ws/PLATFORM-LICENSE"
    echo "$revision" > "$ws/PLATFORM-REVISION"
fi
[[ "$(cat "$ws/PLATFORM-REVISION")" == "$revision" && ! -L "$ws/src" ]]
# The silver model includes the G2 lidar URDF even when the driver is G6.
geometry=src/scorpio_driver/lidar/ydlidar_g2
if [[ ! -d "$ws/$geometry" ]]; then
    git -C "$HOME/scorpio" archive "$revision" "$geometry" | tar -x -C "$ws"
fi
# Only the device calibration is outside the platform commit.
cfg=src/scorpio_driver/base/scorpio_base/cfg/device_config.yaml
if [[ ! -e "$ws/$cfg" ]]; then
    echo "12e71c8ec55ccf0f192c471f417ef9d5a4f51e26b0d992ccea34121670fc0972  $HOME/scorpio/$cfg" | sha256sum -c -
    cp -n "$HOME/scorpio/$cfg" "$ws/$cfg"
fi
if [[ "$mode" == --encoder ]] && ! cmp -s "$ws/$cfg" "$HOME/scorpio/$cfg"; then
    echo "Team calibration differs from the vehicle workspace or calibration unavailable. Check /motor/angle_offset before starting the chassis." >&2
fi
pkg=scorpio_web_teleop
if [[ ! -e "$ws/src/$pkg" ]]; then
    ln -s "$repo/car_packages/$pkg" "$ws/src/$pkg"
fi
[[ "$(readlink -f "$ws/src/$pkg")" == "$repo/car_packages/$pkg" ]]
cd "$ws"
env -i HOME="$HOME" USER="$USER" PATH=/usr/local/bin:/usr/bin:/bin LANG=C.UTF-8 \
    ROS_HOME="$base/run/ros" ROS_LOG_DIR="$base/run/logs" \
    ROS_MASTER_URI=http://127.0.0.1:11321 ROS_HOSTNAME=127.0.0.1 \
    bash --noprofile --norc -ec '
        source /opt/ros/noetic/setup.bash
        nice -n 15 catkin_make -DCMAKE_BUILD_TYPE=Release -DCATKIN_ENABLE_TESTING=OFF -j1 -l1 --no-color
    '
source "$repo/scripts/team_env.bash"
for pkg in scorpio_web_teleop scorpio_navigation scorpio_base scorpio_bringup ydlidar_g2 ydlidar_ros_driver; do
    dir=$(rospack find "$pkg")
    [[ "$(realpath "$dir")" == "$base/"* ]] || exit 1
    printf "%s -> %s\n" "$pkg" "$dir"
done
# Parse the complete include chains offline, without starting any ROS node.
for file in driver_g6 driver_fusion web_teleop mapping_nodes nav_nodes race_navigation; do
    roslaunch --nodes scorpio_web_teleop "$file.launch" > "$base/run/logs/$file.nodes"
    echo "$file.launch parsed"
done

# Build the separate binary only. This script never starts either chassis.
if [[ "$mode" == --encoder ]]; then
    out="$base/run/build-encoder"
    cmake -S "$repo/chassis/encoder" -B "$out" -DSCORPIO_WS="$ws" -DCMAKE_BUILD_TYPE=Release
    cmake --build "$out" -j1
    [[ -x "$out/scorpio_base_encoder_node" ]]
fi
