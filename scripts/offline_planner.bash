# Source once before launching isolated ROS probes. Only the temporary output
# directory is writable. The selected navigation libraries are the probe's.
planner_build=$(mktemp -d)
trap 'rm -f -- "$planner_build/libscorpio_dual_planner.so"; rmdir -- "$planner_build"' EXIT
docker run --rm -i --network none --pull=never --read-only --user "$(id -u):$(id -g)" \
    --cap-drop ALL --security-opt=no-new-privileges --tmpfs /tmp:rw,exec,mode=1777 \
    -e HOME=/tmp -v "$cache:/pkgs:ro" -v "$root/car_packages/scorpio_web_teleop:/pkg:ro" \
    -v "$planner_build:/out" --entrypoint /bin/bash ros-noetic-course:latest -se <<'BUILD'
source /opt/ros/noetic/setup.bash
cd /tmp
while read -r digest package; do
    dpkg-deb -x "/pkgs/${package##*/}" overlay
done < /pkgs/manifest
r=/tmp/overlay/opt/ros/noetic
g++ -std=c++14 -shared -fPIC -I"$r/include" -I/usr/include/eigen3 -I/opt/ros/noetic/include/pluginlib \
    /pkg/src/dual_planner.cpp -L"$r/lib" -lglobal_planner -lcostmap_2d -lclass_loader \
    $(pkg-config --libs --cflags roscpp) -o /out/libscorpio_dual_planner.so
BUILD
