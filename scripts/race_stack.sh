#!/usr/bin/env bash
# Team car only. --preview isolates output unless a session-bound trial was requested.
set -eo pipefail
umask 077
case "$#:${1:-}" in
    0:|1:--preview|1:--onboard) ;;
    *) echo "Usage: bash scripts/race_stack.sh [--preview|--onboard]" >&2; exit 2 ;;
esac
mode=${1:-}
set --
cd "$(dirname "$0")/.."
[[ "$(pwd -P)" == "$HOME/xsysuise_racing/repo" ]] ||
    { echo "请在车端本组独立仓库执行" >&2; exit 2; }
source scripts/team_env.bash
[[ "$ROS_MASTER_URI" == http://127.0.0.1:11321 && "$ROS_HOSTNAME" == 127.0.0.1 ]] || exit 2
if [[ "$mode" == --onboard ]]; then
    systemctl --user is-active --quiet xsysuise-onboard.service
    python3 -B - <<'PY'
from competition.course import CALIBRATED
if not CALIBRATED:
    raise SystemExit("赛道标定待实车复核，不能接入自主速度通道")
PY
fi
if [[ -n "$mode" ]]; then
    exec 9>"$TEAM_ROOT/run/navigation.lock"
    flock -n 9 || { echo "本组导航预览已占用" >&2; exit 1; }
fi
trial=false
marker="$TEAM_ROOT/run/segmented-trial"
if [[ "$mode" == --preview && -f "$marker" && ! -L "$marker" &&
      "${INVOCATION_ID:-}" =~ ^[0-9a-f]{32}$ ]] &&
        [[ "$(head -c 34 -- "$marker")" == "$INVOCATION_ID" ]]; then
    # An old marker cannot upgrade or prevent a fresh ordinary preview.
    # The Python preflight rechecks exact bytes, owner and the live ROS graph.
    trial=true
fi
SCORPIO_TRIAL_REQUEST="$trial" timeout 12s python3 -B - "$mode" <<'PY'
import json
import os
import stat
import sys
from hashlib import sha256
from pathlib import Path
import time

import rospkg
from competition.check_map import YAML_HASH, PGM_HASH
from fusion.live import OWNERS, STATUS
from telemetry.agent import master_pid
from telemetry.navigation import stopped
from telemetry.view import CONVERTER, DRIVER, Reader, ready, stamp_age

uri = os.environ["ROS_MASTER_URI"]
pid = master_pid(uri)
if not pid:
    raise SystemExit("本组 11321 未运行，未启动任何服务")
maps = Path(os.environ["TEAM_ROOT"]) / "run/maps/competition"
for name, digest in (("map.yaml", YAML_HASH), ("map.pgm", PGM_HASH)):
    src = maps / name
    if not src.is_file() or sha256(src.read_bytes()).hexdigest() != digest:
        raise SystemExit("期末地图缺失或原件校验失败 " + str(src))
packages = rospkg.RosPack()
for name in ("map_server", "amcl", "move_base", "global_planner", "costmap_2d", "teb_local_planner"):
    try:
        packages.get_path(name)
    except rospkg.ResourceNotFound:
        raise SystemExit("缺少本组导航依赖 " + name)
if Path(packages.get_path("scorpio_web_teleop")).resolve() != Path.cwd() / "car_packages/scorpio_web_teleop":
    raise SystemExit("导航启动包来自其他工作空间")

import rospy
import tf2_ros
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String

expected = {**OWNERS, "/scan": "/ydlidar_lidar_publisher",
            "/odom_rf2o": "/rf2o_laser_odometry", "/ackermann_cmd": CONVERTER}
automatic = sys.argv[1] == "--onboard"
preview_only = sys.argv[1] == "--preview"
trial_requested = os.environ["SCORPIO_TRIAL_REQUEST"] == "true"
last_fusion = -float("inf")

def verify_trial(marker, invocation, partial):
    # Never let a stale file, symlink, forged multi-line value or switched
    # sensor silently opt a new preview into the planner's arbiter channel.
    if (len(invocation) != 32 or any(c not in "0123456789abcdef" for c in invocation)
            or partial is not True):
        raise SystemExit("分段试车需要本轮硬件会话与 G6 单圈驱动")
    try:
        fd = os.open(marker, os.O_RDONLY | os.O_NOFOLLOW | os.O_NONBLOCK)
        with os.fdopen(fd, "rb") as stream:
            info = os.fstat(stream.fileno())
            if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
                    or stream.read(34) not in (invocation.encode(), (invocation + "\n").encode())):
                raise SystemExit("分段试车标记不属于本轮硬件会话")
    except OSError as exc:
        raise SystemExit("无法核实分段试车标记") from exc

def observation_ready(frame):
    # Preview can display degraded raw data. It still needs a real recent scan,
    # a valid mount, fresh odometry, and the checks below. No frame is changed
    # or forwarded to /fusion/scan, and no drive gate is relaxed.
    return ready(dict(frame, scan_issue="")) if preview_only else ready(frame)

def fusion_status(msg):
    global last_fusion
    try:
        data = json.loads(msg.data)
        valid = ((getattr(msg, "_connection_header", None) or {}).get("callerid") == OWNERS[STATUS]
                 and isinstance(data, dict) and data.get("ready") is True
                 and (not automatic or (data.get("continuity") is True and data.get("scan_issue") == ""))
                 and type(data.get("stamp")) in (int, float)
                 and 0 <= rospy.get_time() - data["stamp"] <= 0.4)
    except (TypeError, ValueError, OverflowError):
        valid = False
    last_fusion = time.monotonic() if valid else -float("inf")

def inspect_graph(preview_only=False, trial_requested=False):
    code, _, actual = rospy.get_master().getUri()
    if code != 1 or actual not in (uri, uri + "/"):
        print("当前 master 并非本组 11321")
        raise SystemExit(65)
    if master_pid(uri) != pid or rospy.get_param("/use_sim_time", False):
        print("本组 master 已改变或正在使用仿真时钟")
        raise SystemExit(65)
    if trial_requested:
        if not preview_only or os.environ.get("SCORPIO_TRACK_SESSION") != "local":
            raise SystemExit("分段试车仅限本组硬件预览会话")
        verify_trial(Path(os.environ["TEAM_ROOT"]) / "run/segmented-trial",
                     os.environ.get("INVOCATION_ID", ""),
                     rospy.get_param("/ydlidar_lidar_publisher/partial_scan", False))
    code, _, graph = rospy.get_master().getSystemState()
    if code != 1:
        raise SystemExit("无法检查本组 ROS 图")
    pub, sub, srv = map(dict, graph)
    nodes = {n for group in graph for _, names in group for n in names}
    clashes = {n for n in nodes if "gmapping" in n.lower() or
               n.rsplit("/", 1)[-1] in ("map_server", "amcl", "move_base", "web_teleop", "trial_anchor")}
    preview = "/xsysuise_racing/preview/cmd_vel"
    planned = "/xsysuise_racing/planner/cmd_vel"
    for topic in ("/map", "/amcl_pose", "/initialpose", "/cmd_vel", "/move_base/status",
                  "/move_base/goal", "/move_base_simple/goal", "/xsysuise_racing/unused/simple_goal",
                  "/move_base/TebLocalPlannerROS/via_points", preview, planned):
        clashes.update(pub.get(topic, ()))
    clashes.update(sub.get(preview, ()))
    clashes.update(srv.get("/static_map", ()))
    if clashes:
        print("本组地图、导航或控制链存在冲突 " + ", ".join(sorted(clashes)))
        raise SystemExit(65)
    for topic, node in expected.items():
        if preview_only and topic == "/odom_rf2o" and not pub.get(topic):
            continue
        if pub.get(topic) != [node]:
            print(topic + " 需要唯一发布者 " + node)
            raise SystemExit(65 if pub.get(topic) or topic not in ("/scan", "/odom_rf2o") else 1)
    if CONVERTER not in sub.get("/cmd_vel", ()) or DRIVER not in sub.get("/ackermann_cmd", ()):
        print("底盘转向控制链不完整")
        raise SystemExit(65)

rospy.init_node("race_preview_check", anonymous=True, disable_rosout=True)
inspect_graph(preview_only, trial_requested)
tf = tf2_ros.Buffer(rospy.Duration(4))
listener = tf2_ros.TransformListener(tf)
reader = Reader(rospy, tf)
reader.tf_error = tf2_ros.TransformException
scan = rospy.Subscriber("/scan", LaserScan, reader.scan, queue_size=1)
odom = rospy.Subscriber("/odometry/filtered", Odometry, reader.odometry, queue_size=1)
fusion = rospy.Subscriber(STATUS, String, fusion_status, queue_size=1)
deadline = time.monotonic() + 4
while time.monotonic() < deadline:
    time.sleep(0.08)
    if tf.can_transform("map", "odom", rospy.Time(0)):
        raise SystemExit("已存在 map 到 odom 的变换")
    frame = reader.snapshot()
    if not (reader.seq >= 2 and observation_ready(frame) and stopped(frame)
            and time.monotonic() - last_fusion <= 0.4):
        continue
    body, stamp = reader.transform("odom", "base_footprint")
    laser, mount_stamp = reader.transform("base_footprint", "laser_frame")
    now = rospy.get_time()
    if (body and laser and reader.last_scan[0].frame_id.strip("/") == "laser_frame"
            and stamp_age(stamp, now) <= 0.4
            and (mount_stamp == 0 or stamp_age(mount_stamp, now) <= 0.4)):
        inspect_graph(preview_only, trial_requested)
        if frame.get("scan_issue"):
            print("原始扫描质量告警", frame["scan_issue"])
        if trial_requested:
            print("本轮分段试车接入仲裁器，仍须逐段确认")
        print("本组地图、扫描输入、编码器与 IMU 融合、停车、TF 和控制源检查通过")
        break
else:
    raise SystemExit("预检未通过，请检查 /scan、/fusion/status、/odometry/filtered、停稳状态和 TF")
PY
if [[ "$mode" == --preview ]]; then
    exec roslaunch --wait scorpio_web_teleop race_navigation.launch enable_drive:=false trial:="$trial"
elif [[ "$mode" == --onboard ]]; then
    exec roslaunch --wait scorpio_web_teleop race_navigation.launch enable_drive:=true
fi
