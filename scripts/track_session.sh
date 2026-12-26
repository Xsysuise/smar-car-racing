#!/usr/bin/env bash
# Explicit hardware handover powers the chassis even in preview.
set -eo pipefail
umask 077
cd "$(dirname "$0")/.."
[[ "$(pwd -P)" == "$HOME/xsysuise_racing/repo" ]] || exit 2
case "$#:${1:-}:${2:-}" in
    2:--hardware-handover:--preview|2:--hardware-handover:--trial|2:--hardware-handover:--onboard) ;;
    *) echo "需要现场交接。底盘会通电。用法 track_session.sh --hardware-handover --preview|--trial|--onboard" >&2; exit 2 ;;
esac
mode=$2
set --
source scripts/team_env.bash
[[ "$ROS_MASTER_URI" == http://127.0.0.1:11321 && "$ROS_HOSTNAME" == 127.0.0.1 ]]
systemctl --user is-active --quiet xsysuise-onboard.service
# Run both ROS launch trees in the vehicle's user manager. Losing SSH must not
# hang up a sensor or a planner that the local supervisor still needs.
if [[ -z "$INVOCATION_ID" || "$SCORPIO_TRACK_SESSION" != local ]]; then
    exec systemd-run --user --collect --unit=xsysuise-track --setenv=SCORPIO_TRACK_SESSION=local \
        --property=Restart=no --property=KillMode=control-group --property=KillSignal=SIGINT --property=TimeoutStopSec=18 \
        /bin/bash "$PWD/scripts/track_session.sh" --hardware-handover "$mode"
fi
exec 8>"$TEAM_ROOT/run/hardware.lock"
flock -n 8 || exit 1
session_mode=$mode
if [[ "$mode" == --trial ]]; then mode=--preview; fi
preview_arg=preview:=false
if [[ "$mode" == --preview ]]; then preview_arg=preview:=true; fi
degraded="$TEAM_ROOT/run/navigation-degraded"
retry="$TEAM_ROOT/run/retry-navigation"
rm -f -- "$degraded" "$retry"
python3 -B - "$mode" "$preview_arg" <<'PY'
import os, socket, sys
from pathlib import Path
import roslaunch
import roslib.packages
import rospkg
from competition.course import CALIBRATED
from fusion.live import OWNERS
from telemetry.onboard import MASTER, ROOT, RaceMatcher
from car_packages.scorpio_web_teleop.scripts.guard_g6 import check

if sys.argv[1] == "--onboard" and not CALIBRATED:
    raise SystemExit("实车标定尚未放行")
if (ROOT / "run/onboard/active-run").exists():
    raise SystemExit("上轮停车未确认，禁止重新上电")
preview = sys.argv[1] == "--preview"
if not preview:
    RaceMatcher(ROOT / "run/maps/competition")
encoder = ROOT / "run/build-encoder/scorpio_base_encoder_node"
if encoder.is_symlink() or not encoder.is_file() or not os.access(encoder, os.X_OK):
    raise SystemExit("缺少本组编码器底盘程序，请先完成构建")
if any(p.stat().st_mtime_ns > encoder.stat().st_mtime_ns
       for p in Path("chassis/encoder").iterdir() if p.suffix in (".py", ".hpp")):
    raise SystemExit("底盘源码已变更，请重新构建编码器程序")
if Path("/opt/nxrobo/ScorpioMotorType.txt").read_text().strip() != "JZD":
    raise SystemExit("底盘电机型号与本组编码器程序不符")
package = Path(rospkg.RosPack().get_path("scorpio_web_teleop")).resolve()
if package != Path.cwd() / "car_packages/scorpio_web_teleop":
    raise SystemExit("硬件启动包来自其他工作空间")
# Resolve includes, xacro, executable paths and actual merged parameters before
# the chassis is powered. No ROS master or driver is started by this parser.
launch = str(package / "launch/driver_fusion.launch")
config = roslaunch.config.load_config_default([(launch, [sys.argv[2]])], None)
names = [n.namespace + n.name for n in config.nodes]
for node in set(OWNERS.values()) | {"/ydlidar_lidar_publisher", "/rf2o_laser_odometry",
                                   "/cmd_vel_to_ackermann_cmd_node"}:
    if names.count(node) != 1:
        raise SystemExit("硬件启动文件缺少唯一节点 " + node)
for node in config.nodes:
    if node.namespace + node.name == "/ydlidar_lidar_publisher":
        identity = (("scorpio_web_teleop", "g6_partial.py") if preview else
                    ("ydlidar_ros_driver", "ydlidar_ros_driver_node"))
        if (node.package, node.type) != identity or node.respawn or node.required:
            raise SystemExit("G6 驱动与当前会话不符")
    if not roslib.packages.find_node(node.package, node.type):
        raise SystemExit("未找到节点程序 " + node.package + "/" + node.type)
for key, value in {"/scorpio_base_driver/hall_encoder": False,
                   "/scorpio_base_driver/static_test": False, "/motor/angle_offset": 10,
                   "/camera/realsense2_camera/publish_tf": False,
                   "/rf2o_laser_odometry/publish_tf": False, "/team_ekf/publish_tf": False,
                   "/ydlidar_lidar_publisher/partial_scan": preview,
                   **({"/ydlidar_lidar_publisher/rotation_setting": "auto"} if preview else {})}.items():
    actual = config.params[key].value
    if type(actual) is not type(value) or actual != value:
        raise SystemExit("硬件参数不符 " + key)
for port in (11311, 11321, 11342, 8180):
    with socket.socket() as s:
        s.settimeout(0.3)
        if s.connect_ex(("127.0.0.1", port)) == 0:
            raise SystemExit(f"端口 {port} 正在使用，请先核实设备交接")
for dev in ("/dev/ydlidar", "/dev/CanBase", "/dev/ttyS0"):
    if preview and dev == "/dev/ydlidar" and not Path(dev).exists():
        print("未接入 G6，仅保留手动与诊断")
        continue
    if not os.access(dev, os.R_OK | os.W_OK):
        raise SystemExit("设备不可用 " + dev)
    check(MASTER, Path(dev))
for dev in Path("/dev").glob("video[0-9]*"):
    check(MASTER, dev)
PY
# The driver launch owns its local master. Navigation is optional only in
# isolated preview. Never respawn a driver or retry a failed launch here.
drivers=
nav=
marker="$TEAM_ROOT/run/segmented-trial"
owned_marker=
cleanup() {
    trap - EXIT INT TERM
    if [[ -n "$owned_marker" ]]; then
        # Only remove our exact inode, and only while it still contains our ID.
        if [[ ! -L "$marker" && "$owned_marker" -ef "$marker" ]] &&
                printf '%s\n' "$INVOCATION_ID" | cmp -s - "$marker"; then
            rm -f -- "$marker"
        fi
        rm -f -- "$owned_marker"
    fi
    rm -f -- "$degraded" "$retry"
    if [[ -n "$nav" ]]; then kill -TERM "$nav" 2>/dev/null || true; fi
    if [[ -n "$drivers" ]]; then kill -TERM "$drivers" 2>/dev/null || true; fi
    wait || true
}
trap cleanup EXIT
trap 'exit 1' INT TERM
if [[ "$session_mode" == --trial ]]; then
    [[ "$INVOCATION_ID" =~ ^[0-9a-f]{32}$ ]] || exit 2
    owned_marker=$(mktemp "$TEAM_ROOT/run/.segmented-trial.XXXXXXXX")
    printf '%s\n' "$INVOCATION_ID" > "$owned_marker"
    # Publish without overwriting any pre-existing path, including a symlink.
    ln -T -- "$owned_marker" "$marker" || {
        echo "试车标记已存在，请先核查归属，未启动硬件" >&2
        exit 1
    }
fi
roslaunch -p 11321 scorpio_web_teleop driver_fusion.launch "$preview_arg" &
drivers=$!
timeout 28s python3 -B - "$mode" <<'PYREADY'
import sys, time
import rosgraph
from fusion.live import OWNERS

master = rosgraph.Master("/team_launch_check")
expected = {**OWNERS, "/scan": "/ydlidar_lidar_publisher",
            "/odom_rf2o": "/rf2o_laser_odometry",
            "/ackermann_cmd": "/cmd_vel_to_ackermann_cmd_node"}
optional = {"/scan", "/odom_rf2o"} if sys.argv[1] == "--preview" else set()
while True:
    try:
        pubs, subs, _ = map(dict, master.getSystemState())
        if pubs.get("/cmd_vel") or any(set(pubs.get(t, ())) - {n} for t, n in expected.items()):
            raise SystemExit("硬件启动时发现额外控制源或传感器发布者")
        if (all(pubs.get(t) == [n] for t, n in expected.items() if t not in optional)
                and "/scorpio_base_driver" in subs.get("/ackermann_cmd", ())
                and "/cmd_vel_to_ackermann_cmd_node" in subs.get("/cmd_vel", ())):
            break
    except OSError:
        pass
    time.sleep(0.4)
PYREADY
attempt=0
while kill -0 "$drivers" 2>/dev/null; do
    bash scripts/race_stack.sh "$mode" &
    nav=$!
    status=0
    wait -n "$nav" "$drivers" || status=$?
    if [[ "$mode" != --preview || "$status" == 65 ]] || ! kill -0 "$drivers" 2>/dev/null; then
        exit "$status"
    fi
    nav=
    echo "导航已退出，保留本组底盘、融合与手动诊断。故障码 $status" >&2
    attempt=$((attempt + 1))
    token="$INVOCATION_ID:$attempt"
    printf '%s\n' "$token" > "$degraded"
    # One explicit operator request per failed attempt. The driver tree is
    # deliberately outside this loop and cannot be respawned by recovery.
    while kill -0 "$drivers" 2>/dev/null; do
        if [[ -f "$retry" ]] && read -r request < "$retry" && [[ "$request" == "$token" ]]; then
            rm -f -- "$degraded" "$retry"
            break
        fi
        sleep .25
    done
done
exit 1
