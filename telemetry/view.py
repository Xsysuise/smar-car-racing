"""On-demand SSH view stream. A passive subscriber until an explicit manual lease."""

import hashlib
import json
import math
import os
import select
import sys
import time
import threading
from collections import deque
from pathlib import Path

from .agent import master_pid
from .handover import Handover
from .signals import orientation
from .storage import PROFILES

# Ackermann vehicle: change steering only in combination with forward/reverse.
KEYS = {
    "w": (1, 0),
    "wa": (1, 1),
    "wd": (1, -1),
    "s": (-1, 0),
    "sa": (-1, 1),
    "sd": (-1, -1),
}


def pose(p, q):
    yaw, pitch, roll = orientation(q)
    if yaw is not None and all(math.isfinite(v) for v in (p.x, p.y)):
        return [round(p.x, 5), round(p.y, 5), math.radians(yaw)]


def grid_id(msg):
    m = msg.info
    p = pose(m.origin.position, m.origin.orientation)
    if (
        msg.header.frame_id.strip("/") != "map"
        or (m.width, m.height) != (384, 384)
        or abs(m.resolution - 0.05) > 1e-6
        or p != [-10.0, -10.0, 0.0]
        or len(msg.data) != 384 * 384
    ):
        return "different"
    return hashlib.sha256(bytes(v & 255 for v in msg.data)).hexdigest()


def stamp_age(stamp, now):
    delay = now - stamp
    return delay if stamp > 0 and -0.1 <= delay < 60 else 99.0


class Manual:
    """Only renew a fresh, explicit input. Watchdog runs outside the SSH read loop."""

    def __init__(self, publish, clock=time.monotonic):
        self.lock = threading.Lock()
        self.publish, self.clock = publish, clock
        self.until = 0
        self.active = False

    def update(self, key="", safe=False):
        with self.lock:
            if key in KEYS and safe:
                direction, steer = KEYS[key]
                self.active = True
                self.until = self.clock() + 0.29
                self.publish(0.10 * direction, 0.24 * steer * direction)
            elif self.active:
                self.publish(0.0, 0.0)
                self.active = False

    def watchdog(self):
        with self.lock:
            if self.active and self.clock() >= self.until:
                self.publish(0.0, 0.0)
                self.active = False


class Reader:
    def __init__(self, ros, tf):
        self.ros, self.tf = ros, tf
        self.last_scan = self.odom = self.amcl = self.grid = None
        self.stamps = deque(maxlen=200)
        self.shared = None
        self.conflict_reason = "正在确认控制权"
        self.conflict_until = time.monotonic() + 1
        self.seq = 0

    def scan(self, msg):
        if (
            not 1 <= len(msg.ranges) <= 8192
            or not all(
                map(
                    math.isfinite,
                    (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max),
                )
            )
            or not msg.angle_increment
        ):
            return
        now = time.monotonic()
        self.seq += 1
        self.stamps.append(now)
        mm = [
            round(d * 1000)
            if 0 < d <= 100 and msg.range_min <= d <= msg.range_max
            else 0
            for d in msg.ranges
        ]
        self.last_scan = (
            msg.header,
            now,
            dict(seq=self.seq, mm=mm, angle=msg.angle_min, step=msg.angle_increment),
        )

    def odometry(self, msg):
        p, twist = msg.pose.pose, msg.twist.twist
        if (
            msg.header.frame_id.strip("/") == "odom"
            and msg.child_frame_id.strip("/") == "base_footprint"
            and all(map(math.isfinite, (twist.linear.x, twist.angular.z)))
        ):
            self.odom = (
                msg.header,
                time.monotonic(),
                pose(p.position, p.orientation),
                twist.linear.x,
                twist.angular.z,
            )

    def localize(self, msg):
        p = msg.pose.pose
        if msg.header.frame_id.strip("/") == "map":
            self.amcl = (msg.header, time.monotonic(), pose(p.position, p.orientation))

    def transform(self, parent, child):
        try:
            t = self.tf.lookup_transform(parent, child, self.ros.Time(0))
        except (LookupError, RuntimeError, self.tf_error):
            return None, 0
        return pose(
            t.transform.translation, t.transform.rotation
        ), t.header.stamp.to_sec()

    def command(self, msg):
        source = msg._connection_header.get("callerid")
        if source == self.ros.get_name():
            return
        if (
            source == "/web_teleop"
            and self.shared
            and self.shared.observe(msg.linear.x, msg.angular.z)
        ):
            return
        self.conflict_reason = "其他控制源活动中 · " + str(source)
        self.conflict_until = max(self.conflict_until, time.monotonic() + 1.0)

    def nav(self, msg):
        if any(x.status in (0, 1, 6, 7) for x in msg.status_list):
            self.conflict_reason = "导航目标正在执行"
            self.conflict_until = time.monotonic() + 2.0

    def snapshot(self):
        now, wall = time.monotonic(), self.ros.get_time()

        def age(record):
            return (
                max(now - record[1], stamp_age(record[0].stamp.to_sec(), wall), 0.0)
                if record
                else 99.0
            )

        scan, odom, amcl = self.last_scan, self.odom, self.amcl
        sa, oa = age(scan), age(odom)
        points = None
        # A late frame is useful for observation only. ready() independently gates motion.
        if sa <= 3.0:
            mount, _ = self.transform("base_footprint", scan[0].frame_id.strip("/"))
            points = dict(scan[2], mount=mount)
        mapped, stamp = self.transform("map", "base_footprint")
        method = "TF"
        if stamp_age(stamp, wall) > 0.5 or not mapped:
            mapped = amcl[2] if age(amcl) <= 0.5 else None
            method = "AMCL"
        hz = sum(t >= now - 3 for t in tuple(self.stamps)) / 3
        return dict(
            scan=points,
            scan_age=round(sa, 3),
            hz=round(hz, 1),
            odom_age=round(oa, 3),
            odom=odom[2] if oa <= 0.5 else None,
            v=odom[3] if oa <= 0.5 else None,
            w=odom[4] if oa <= 0.5 else None,
            grid=self.grid,
            mapped=mapped,
            method=method if mapped else None,
            conflict=now < self.conflict_until,
            conflict_reason=self.conflict_reason if now < self.conflict_until else "",
        )


def ready(frame):
    s = frame["scan"]
    return bool(
        s
        and s["mount"]
        and any(s["mm"])
        and frame["scan_age"] <= 0.75
        and frame["odom"]
        and frame["odom_age"] <= 0.4
        and not frame["conflict"]
    )


def main(profile, allow_manual=False):
    root = Path.home() / "xsysuise_racing/run/view"
    root.mkdir(parents=True, exist_ok=True)
    uri = "http://127.0.0.1:" + str(PROFILES[profile])
    os.environ.update(
        ROS_MASTER_URI=uri,
        ROS_HOSTNAME="127.0.0.1",
        ROS_HOME=str(root),
        ROS_LOG_DIR=str(root / "log"),
    )
    for name in ("ROS_NAMESPACE", "ROS_IP"):
        os.environ.pop(name, None)
    owner = master_pid(uri)
    if not owner:
        return
    import rospy
    import tf2_ros
    from actionlib_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import LaserScan

    rospy.init_node(
        "scorpio_race_view", anonymous=True, disable_rosout=True, log_level=rospy.ERROR
    )
    reader = Reader(rospy, tf2_ros.Buffer(rospy.Duration(4)))
    shared = Handover() if profile == "shared" and allow_manual else None
    reader.shared = shared
    reader.tf_error = tf2_ros.TransformException
    listener = tf2_ros.TransformListener(reader.tf)
    subs = [
        rospy.Subscriber(topic, cls, callback, queue_size=1)
        for topic, cls, callback in (
            ("/scan", LaserScan, reader.scan),
            ("/odometry/filtered", Odometry, reader.odometry),
            ("/amcl_pose", PoseWithCovarianceStamped, reader.localize),
            ("/map", OccupancyGrid, lambda msg: setattr(reader, "grid", grid_id(msg))),
            ("/cmd_vel", Twist, reader.command),
            ("/move_base/status", GoalStatusArray, reader.nav),
        )
    ]
    publisher = None

    def send(linear, angular):
        msg = Twist()
        msg.linear.x, msg.angular.z = linear, angular
        publisher.publish(msg)

    drive = Manual(shared.send if shared else send)

    def monitor():
        while not rospy.is_shutdown():
            drive.watchdog()
            time.sleep(0.025)

    threading.Thread(target=monitor, daemon=True).start()
    last = check = 0
    bridge = False
    try:
        while not rospy.is_shutdown() and select.select([sys.stdin], [], [], 2)[0]:
            line = sys.stdin.readline(512)
            if not line:
                break
            cmd = json.loads(line)
            if time.monotonic() > check:
                if master_pid(uri) != owner:
                    break
                if allow_manual:
                    # An observer of /cmd_vel is not proof of a connected vehicle.
                    code, _, state = rospy.get_master().getSystemState()
                    bridge = code == 1 and "/cmd_vel_to_ackermann_cmd_node" in dict(
                        state[1]
                    ).get("/cmd_vel", [])
                    if shared:
                        sources = dict(state[0]).get("/cmd_vel", [])
                        bridge = bool(
                            bridge
                            and "/web_teleop" in sources
                            and rospy.get_param("/web_teleop/port", None) == 8080
                            and rospy.get_param("/web_teleop/bind_host", "")
                            == "127.0.0.1"
                            and 0
                            < rospy.get_param("/web_teleop/command_timeout", 0)
                            <= 0.5
                        )
                check = time.monotonic() + 1.0
            valid = not shared or (bridge and shared.check())
            frame = reader.snapshot()
            frame["route"] = "shared" if shared else "team" if allow_manual else "off"
            if shared and not valid:
                frame.update(
                    conflict=True, conflict_reason=shared.reason or "共享遥控配置不符"
                )

            frame["bridge"] = bridge
            requested = (
                allow_manual
                and bridge
                and cmd.get("manual") is True
                and (not shared or cmd.get("handover") is True)
                and ready(frame)
                and time.monotonic() - last < 0.28
            )
            if not shared and requested and publisher is None:
                publisher = rospy.Publisher("/cmd_vel", Twist, queue_size=1)
            connected = bool(requested and (shared or publisher.get_num_connections()))
            drive.update(cmd.get("key", ""), connected)
            if publisher is not None and not requested:
                # Flush the release before disconnecting.
                time.sleep(0.04)
                publisher.unregister()
                publisher = None
            last = time.monotonic()
            print(
                json.dumps(
                    dict(frame, connected=connected, driving=drive.active),
                    allow_nan=False,
                    separators=(",", ":"),
                ),
                flush=True,
            )
    finally:
        drive.update()
        time.sleep(0.055)
        rospy.signal_shutdown("view closed")
        del listener, subs


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2:] == ["--manual"])
