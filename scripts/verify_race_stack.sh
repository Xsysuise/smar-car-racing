#!/usr/bin/env bash
# Load the real Noetic plugins in a private container without hardware.
# bash scripts/verify_race_stack.sh --local  (synthetic goals and sensors only)
# bash scripts/verify_race_stack.sh --reverse  (reverse bends, no hardware)
# bash scripts/verify_race_stack.sh --gated  (verify arbiter input in a networkless container)
# bash scripts/verify_race_stack.sh --fetch  (first run)
# bash scripts/verify_race_stack.sh          (offline)
set -eo pipefail
umask 077
root="$(cd "$(dirname "$0")/.." && pwd -P)"
cache="${RACE_NAV_CACHE:-$root/run/nav-runtime}"
image=ros-noetic-course:latest
case "${1:-}" in
    --fetch|--local|--reverse|--gated|"") ;;
    *) echo "Usage: $0 [--fetch|--local|--reverse|--gated]" >&2; exit 2 ;;
esac
[[ -r "$root/competition/map/map.yaml" && -r "$root/competition/map/map.pgm" ]] ||
    { echo "Missing private competition/map/map.yaml or map.pgm" >&2; exit 2; }
mkdir -p "$cache"
cd "$cache"
[[ -O . && "$(uname -m)" == x86_64 ]] || exit 2
runtime=(docker run --rm --pull=never --network none --user "$(id -u):$(id -g)"
    --read-only --cap-drop ALL --security-opt=no-new-privileges
    --tmpfs /tmp:rw,exec,mode=1777 -e HOME=/tmp -e ROS_HOME=/tmp/.ros
    --entrypoint /bin/bash)
fetch() {
    local local_name="$1" path="$2" host
    [[ -s "$local_name" ]] && return
    [[ "$online" == --fetch ]] ||
        { echo "Missing $local_name. Run once with --fetch." >&2; return 1; }
    for host in mirrors.tuna.tsinghua.edu.cn mirrors.ustc.edu.cn; do
        if curl --proto '=https' --connect-timeout 5 --max-time 25 -fsSL \
            "https://$host/ros/ubuntu/$path" -o "$local_name.part"; then
            mv "$local_name.part" "$local_name"
            return
        fi
    done
    return 1
}
online="${1:-}"
# Trust only the Open Robotics signing key in the pre-existing local image.
"${runtime[@]}" "$image" -c 'cat /usr/share/keyrings/ros-archive-keyring.gpg' > ros.gpg
fetch InRelease dists/focal/InRelease
gpgv --status-fd 1 --keyring "$PWD/ros.gpg" InRelease |
    grep -F 'VALIDSIG C1CF6E31E6BADE8868B172B4F42ED6FBAB17C654 ' >/dev/null
fetch Packages.gz dists/focal/main/binary-amd64/Packages.gz
awk 'length($1)==64 && $3=="main/binary-amd64/Packages.gz" {print $1"  Packages.gz"}' InRelease |
    sha256sum -c -
# Overlay all navigation libraries together. Mixing 1.17.1 and 1.17.3 can
# crash move_base during plugin initialization even if ldd finds every file.
gzip -dc Packages.gz | awk '
    /^Package: / {pick=($2 ~ /^ros-noetic-(amcl|base-local-planner|clear-costmap-recovery|costmap-2d|global-planner|map-server|move-base|nav-core|navfn|rotate-recovery|voxel-grid|costmap-converter|mbf-abstract-core|mbf-costmap-core|mbf-msgs|mbf-utility|teb-local-planner)$/)}
    pick && /^Filename: / {file=$2}
    pick && /^SHA256: / {print $2, file}
' > manifest
[[ "$(wc -l <manifest)" == 17 ]]
while read -r digest path; do
    fetch "${path##*/}" "$path"
    echo "$digest  ${path##*/}" | sha256sum --quiet -c -
done < manifest
source "$root/scripts/offline_planner.bash"

# Use both live course definitions, including updates to the start or parking pose.
routes=$(cd "$root" && python3 -B - <<'PY'
import json
from competition.course import START, MIN_TURNING_RADIUS, course
from competition.move_base import profile, global_profile
print(json.dumps(dict(start=vars(START), radius=MIN_TURNING_RADIUS,
    legs={bay: [(leg.key, vars(leg.target), leg.axis_limit, profile(leg), global_profile(leg))
                for leg in course(bay)]
          for bay in "AB"})))
PY
)
run_check() {
"${runtime[@]}" -i -e ROS_HOSTNAME=127.0.0.1 -e ROS_MASTER_URI=http://127.0.0.1:11321 \
    -e "RACE_MODE=$online" -e "RACE_ROUTES=$routes" -e "RACE_PROBE=${1:-}" \
    -v "$planner_build:/planner:ro" --mount "type=bind,src=$root/scripts/probe_teb.py,dst=/probe_teb.py,readonly" \
    --mount "type=bind,src=$root/car_packages/scorpio_web_teleop,dst=/ws/scorpio_web_teleop,readonly" \
    --mount "type=bind,src=$root/competition/map,dst=/map,readonly" \
    --mount "type=bind,src=$PWD,dst=/pkgs,readonly" "$image" -se <<'OFFLINE'
set -eo pipefail
source /opt/ros/noetic/setup.bash
cd /tmp
mkdir -p /tmp/overlay /tmp/log /tmp/.ros
while read -r digest path; do
    dpkg-deb -x "/pkgs/${path##*/}" /tmp/overlay
done </pkgs/manifest
r=/tmp/overlay/opt/ros/noetic
cp /planner/libscorpio_dual_planner.so "$r/lib/"
touch "$r/.catkin"
export CMAKE_PREFIX_PATH="$r:$CMAKE_PREFIX_PATH" ROS_PACKAGE_PATH="/ws:$r/share:$ROS_PACKAGE_PATH"
export LD_LIBRARY_PATH="$r/lib:$LD_LIBRARY_PATH" PYTHONPATH="$r/lib/python3/dist-packages:$PYTHONPATH"
export ROS_LOG_DIR=/tmp/log
launch=(scorpio_web_teleop race_navigation.launch)
if [[ -n "$RACE_PROBE" ]]; then
    # Only the private copy omits AMCL. The probe supplies an exact pose.
    sed '/<node pkg="amcl"/,/<\/node>/d' /ws/scorpio_web_teleop/launch/race_navigation.launch > /tmp/probe.launch
    launch=(/tmp/probe.launch)
fi
# The alternate mode has no arbiter, converter, actuator subscriber or physical devices.
gated=false
if [[ "$RACE_MODE" == --gated ]]; then gated=true; fi
roslaunch --screen -p 11321 "${launch[@]}" map_yaml:=/map/map.yaml enable_drive:="$gated" >start.log 2>&1 &
job=$!
trap 'kill -INT "$job" 2>/dev/null || true; wait "$job" || true' EXIT
# roslaunch starts its own private master asynchronously.
timeout 8 python3 -B - <<'PY'
import time
import rosgraph
while not rosgraph.is_master_online():
    time.sleep(0.1)
PY
if [[ -n "$RACE_PROBE" ]]; then
    timeout 20 python3 -Bu /probe_teb.py || { tail -20 start.log; exit 1; }
    exit 0
fi
# Fixed transforms, stamped at 20 Hz. No /scan, /odometry/filtered or goals.
# Without a real scan AMCL does not publish map -> odom.
tf=/opt/ros/noetic/lib/tf/static_transform_publisher
read -r x y yaw < <(python3 -c 'import os,json; p=json.loads(os.environ["RACE_ROUTES"])["start"]; print(p["x"], p["y"], p["yaw"])')
"$tf" "$x" "$y" 0 "$yaw" 0 0 map odom 50 __name:=fixture_map >map_tf.log 2>&1 &
"$tf" 0 0 0 0 0 0 odom base_footprint 50 __name:=fixture_odom >base_tf.log 2>&1 &
timeout 20 python3 -B - <<'PY' || { tail -60 start.log; exit 1; }
import hashlib
import json
import math
import os
import rospy
from dynamic_reconfigure.client import Client
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import OccupancyGrid
from nav_msgs.srv import GetPlan
from actionlib_msgs.msg import GoalStatusArray
routes = json.loads(os.environ["RACE_ROUTES"])
rospy.init_node("race_stack_probe", disable_rosout=True)
teb = "/move_base/TebLocalPlannerROS"
rospy.wait_for_service(teb + "/set_parameters", timeout=12)
local_client = Client(teb, timeout=2)
cfg = local_client.get_configuration(timeout=2)
expected = {"max_vel_x", "max_vel_x_backwards", "xy_goal_tolerance", "yaw_goal_tolerance",
            "free_goal_vel", "include_costmap_obstacles", "allow_init_with_backwards_motion",
            "global_plan_overwrite_orientation"}
assert expected <= cfg.keys(), expected - cfg.keys()
assert cfg["include_costmap_obstacles"] and not cfg["cmd_angle_instead_rotvel"]
assert cfg["min_turning_radius"] == routes["radius"] > 0 and not cfg["free_goal_vel"]
angle = local_client.update_configuration({"max_vel_theta": 0.40})["max_vel_theta"]
assert angle == 0.40, angle
assert local_client.update_configuration({"max_vel_theta": cfg["max_vel_theta"]})["max_vel_theta"] == cfg["max_vel_theta"]
print(f"TEB max_vel_theta accepted {angle}, restored {cfg['max_vel_theta']}")
rosmap = rospy.wait_for_message("/map", OccupancyGrid, timeout=2)
grid = hashlib.sha256(bytes(v & 255 for v in rosmap.data)).hexdigest()
assert grid == "7a9d66baec89a928064c71ec849630146915b070a9d495dfda43e83d91f91144", grid
local = rospy.wait_for_message("/move_base/local_costmap/costmap", OccupancyGrid, timeout=2)
assert local.header.frame_id == "odom" and 0 in local.data
assert not rospy.wait_for_message("/move_base/status", GoalStatusArray, timeout=2).status_list
topics = dict(rospy.get_published_topics())
preview, planned = "/xsysuise_racing/preview/cmd_vel", "/xsysuise_racing/planner/cmd_vel"
chosen, other = (planned, preview) if os.environ["RACE_MODE"] == "--gated" else (preview, planned)
publishers, subscribers, _ = map(dict, rospy.get_master().getSystemState()[2])
assert chosen in topics and other not in topics
assert publishers[chosen] == ["/move_base"] and not subscribers.get(chosen)
assert not {"/cmd_vel", "/ackermann_cmd"} & (publishers.keys() | subscribers.keys())
print("Verified sole isolated move_base output", chosen)
assert not {"/cmd_vel", "/ackermann_cmd", "/scan", "/odometry/filtered"} & topics.keys()
print("Verified map, move_base, TEB profile, local costmap and isolated velocity topic")

# GetPlan queries the global planner without executing a plan or setting an action goal.
costmap = rospy.wait_for_message("/move_base/global_costmap/costmap", OccupancyGrid, timeout=3)
assert costmap.header.frame_id == "map"
assert not rospy.get_param("/move_base/make_plan_clear_costmap")
assert not rospy.get_param("/move_base/make_plan_add_unreachable_goal")
rospy.wait_for_service("/move_base/make_plan", timeout=2)
make_plan = rospy.ServiceProxy("/move_base/make_plan", GetPlan)
planner = Client("/move_base/GlobalPlanner", timeout=2)
grid_planner = Client("/move_base/GlobalPlannerGrid", timeout=2)
assert not rospy.get_param("/move_base/GlobalPlanner/use_grid_path")
assert rospy.get_param("/move_base/GlobalPlannerGrid/use_grid_path")
original = {"cost_factor": 3.0, "orientation_mode": 1}
initial = planner.get_configuration(timeout=2)
assert all(initial[k] == v for k,v in original.items())

def query(start, goal, settings):
    actual = planner.update_configuration(settings.copy())
    grid = grid_planner.update_configuration(settings.copy())
    assert all(grid[k] == v for k,v in settings.items())
    assert all(actual[k] == v for k,v in settings.items()), (actual, settings)
    path = make_plan(pose(start), pose(goal), 0.0).plan.poses
    assert all(p.header.frame_id == "map" for p in path)
    return [(p.pose.position.x, p.pose.position.y) for p in path]

def pose(p):
    msg = PoseStamped()
    msg.header.frame_id = "map"
    msg.header.stamp = rospy.Time.now()
    msg.pose.position.x, msg.pose.position.y = p["x"], p["y"]
    msg.pose.orientation.z = math.sin(p["yaw"] / 2)
    msg.pose.orientation.w = math.cos(p["yaw"] / 2)
    return msg

def cost(p):
    m = costmap.info
    x = math.floor((p["x"] - m.origin.position.x) / m.resolution)
    y = math.floor((p["y"] - m.origin.position.y) / m.resolution)
    assert 0 <= x < m.width and 0 <= y < m.height
    return costmap.data[y * m.width + x]

failures = []
for bay, legs in routes["legs"].items():
    start = routes["start"]
    assert len(legs) == 13 and legs[-1][1] == start
    length = 0
    passed = 0
    for key, goal, axis_limit, profile, global_profile in legs:
        baseline = query(start, goal, original)
        assert expected <= profile.keys()
        response = local_client.update_configuration(profile.copy())
        assert all(response[k] == v for k, v in profile.items()), (bay, key, profile)
        factor = global_profile["cost_factor"]
        assert factor == (0.01 if axis_limit else original["cost_factor"]), (key, factor)
        mode = 2 if key in ("park", "exit") else 4 if profile["allow_init_with_backwards_motion"] else 1
        assert global_profile["orientation_mode"] == mode
        xy = query(start, goal, global_profile)
        if (len(xy) < 2 or len(baseline) < 2
                or not all(0 <= cost(p) < 99 for p in (start, goal))
                or math.dist(xy[0], (start["x"], start["y"])) > 1.5 * costmap.info.resolution
                or math.dist(xy[-1], (goal["x"], goal["y"])) > 1e-5):
            failures.append((bay, key, len(xy), cost(start), cost(goal), xy[:1], xy[-1:]))
        else:
            passed += 1
            length += sum(math.dist(a, b) for a, b in zip(xy, xy[1:]))
            if axis_limit:
                def drift(points):
                    yaw = goal["yaw"]
                    return max(abs((x-goal["x"])*math.sin(yaw) - (y-goal["y"])*math.cos(yaw))
                               for x, y in points)
                print(f"{bay} {key}: global offset {drift(baseline):.4f} -> {drift(xy):.4f} m, limit {axis_limit:.3f} m")
                if drift(xy) > axis_limit + 1e-6:
                    failures.append((bay, key, drift(xy), axis_limit))
            elif xy != baseline:
                failures.append((bay, key, "ordinary plan changed"))
        start = goal
    print(f"{bay}: {passed}/13 static global plans, {length:.2f} m total")
planner.update_configuration(original)
local_client.update_configuration({k:cfg[k] for k in profile})
assert not failures, failures
print("Verified TEB settings on all legs and identical ordinary routes. Static plans only.")
assert not rospy.wait_for_message("/move_base/status", GoalStatusArray, timeout=2).status_list
PY
OFFLINE
}

if [[ "$online" == --local || "$online" == --reverse ]]; then
    # Independent masters prevent TF, action or costmap history leaking between fixtures.
    jobs=()
    segments=(A_cross A_park B_park A_exit B_exit)
    if [[ "$online" == --reverse ]]; then
        # The approach is common until the lane-specific turn at WP12.
        segments=(A_inner A_gate A_turn A_align B_align A_turn_left A_turn_right)
    fi
    for segment in "${segments[@]}"; do
        run_check "$segment" &
        jobs+=("$!")
    done
    status=0
    for job in "${jobs[@]}"; do wait "$job" || status=1; done
    exit "$status"
fi
run_check
