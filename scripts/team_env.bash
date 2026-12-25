# Source on the car only. Do not change the user's .bashrc.
export TEAM_ROOT="$HOME/xsysuise_racing"
export ROS_HOME="$TEAM_ROOT/run/ros"
export ROS_LOG_DIR="$TEAM_ROOT/run/logs"
export ROS_MASTER_URI=http://127.0.0.1:11321
export ROS_HOSTNAME=127.0.0.1
unset ROS_IP ROS_NAMESPACE ROS_PACKAGE_PATH CMAKE_PREFIX_PATH ROS_WORKSPACE
if [[ ! -f "$TEAM_ROOT/catkin_ws/devel/setup.bash" ]]; then
    echo "Build the team workspace first." >&2
    return 1
fi
source "$TEAM_ROOT/catkin_ws/devel/setup.bash" || return 1
case "$CMAKE_PREFIX_PATH:$ROS_PACKAGE_PATH" in
    *"$HOME/scorpio/"*) echo "Unexpected shared workspace in ROS paths" >&2; return 1 ;;
esac
