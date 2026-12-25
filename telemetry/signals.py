"""Reduce ROS messages to bounded numeric summaries. No image, raw range, or arbitrary log text."""

from collections import deque
from math import asin, atan2, degrees, isfinite
import shutil
import threading
import time
from pathlib import Path

STATUS = (
    "PENDING",
    "ACTIVE",
    "CANCELLED",
    "SUCCEEDED",
    "ABORTED",
    "REJECTED",
    "PREEMPTING",
    "RECALLING",
    "RECALLED",
    "LOST",
)


def number(x):
    return round(x, 4) if isfinite(x) else None


def orientation(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    if not 0.9 < x * x + y * y + z * z + w * w < 1.1:
        return None, None, None
    yaw = atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
    pitch = asin(max(-1, min(1, 2 * (w * y - z * x))))
    roll = atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    return tuple(round(degrees(a), 2) for a in (yaw, pitch, roll))


class Signals:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.since = clock()
        self.seen = {}
        self.hz = {k: deque(maxlen=4000) for k in ("scan", "odom", "imu")}
        self.values = {}
        self.gap = None

    def update(self, topic, **values):
        with self.lock:
            now = self.clock()
            if topic == "scan" and topic in self.seen:
                self.gap = max(self.gap or 0, now - self.seen[topic])
            self.seen[topic] = now
            if topic in self.hz:
                self.hz[topic].append(now)
            self.values.update(values)

    def scan(self, msg):
        valid = sum(1 for r in msg.ranges if isfinite(r) and msg.range_min <= r <= msg.range_max)
        self.update("scan", scan_valid=round(100 * valid / max(len(msg.ranges), 1), 1))

    def odom(self, msg):
        pose, v = msg.pose.pose, msg.twist.twist
        self.update(
            "odom",
            odom_x=number(pose.position.x),
            odom_y=number(pose.position.y),
            odom_yaw=orientation(pose.orientation)[0],
            speed=number(v.linear.x),
            turn=number(v.angular.z),
        )

    def imu(self, msg):
        _, pitch, roll = (
            orientation(msg.orientation) if msg.orientation_covariance[0] != -1 else (None, None, None)
        )
        self.update("imu", pitch=pitch, roll=roll)

    def command(self, msg):
        self.update("cmd", cmd_v=number(msg.linear.x), cmd_w=number(msg.angular.z))

    def amcl(self, msg):
        p = msg.pose.pose
        self.update(
            "map",
            map_x=number(p.position.x),
            map_y=number(p.position.y),
            map_yaw=orientation(p.orientation)[0],
        )

    def nav(self, msg):
        if not msg.status_list:
            return self.update("nav", nav="IDLE")
        item = max(msg.status_list, key=lambda s: s.goal_id.stamp.to_sec())
        self.update("nav", nav=STATUS[item.status] if 0 <= item.status < len(STATUS) else "UNKNOWN")

    def snapshot(self, online):
        with self.lock:
            now = self.clock()
            v = dict(
                self.values, ros=online, scan_gap=number(self.gap) if self.gap is not None else None
            )
            self.gap = None
            for k, q in self.hz.items():
                while q and q[0] <= now - 5:
                    q.popleft()
                v[k + "_hz"] = round(len(q) / min(5, max(now - self.since, 1)), 2) if online else None
            for k in ("scan", "odom", "cmd"):
                v[k + "_age"] = number(now - self.seen[k]) if k in self.seen else None
            flags = [] if online else ["ROS_OFFLINE"]
            for topic, age, fields in (
                ("scan", 0.75, ("scan_valid",)),
                ("odom", 0.5, ("odom_x", "odom_y", "odom_yaw", "speed", "turn")),
                ("imu", 0.5, ("pitch", "roll")),
                ("cmd", 0.5, ("cmd_v", "cmd_w")),
                ("map", 3, ("map_x", "map_y", "map_yaw")),
                ("nav", 2, ("nav",)),
            ):
                if not online or topic not in self.seen or now - self.seen[topic] > age:
                    for field in fields:
                        v.pop(field, None)
                    if online and topic in self.hz:
                        flags.append(topic.upper() + "_STALE")
            if (v["scan_gap"] or 0) > 0.75:
                flags.append("SCAN_GAP")
            if v.get("scan_valid") == 0:
                flags.append("NO_RANGES")
            if v.get("nav") in ("ABORTED", "LOST", "REJECTED"):
                flags.append("NAV_FAILURE")
            v["flags"] = "|".join(flags)
            return v


class Host:
    def __init__(self):
        self.before = None

    def read(self):
        stats = {}
        try:
            nums = list(map(int, Path("/proc/stat").read_text().splitlines()[0].split()[1:9]))
            total, idle = sum(nums), sum(nums[3:5])
            if self.before and total > self.before[0]:
                stats["cpu"] = round(100 * (1 - (idle - self.before[1]) / (total - self.before[0])), 1)
            self.before = (total, idle)
            m = dict(line.split(":") for line in Path("/proc/meminfo").read_text().splitlines())
            stats["mem"] = round(
                100 * (1 - int(m["MemAvailable"].split()[0]) / int(m["MemTotal"].split()[0])), 1
            )
            stats["disk_gb"] = round(shutil.disk_usage(Path.home()).free / 2**30, 2)
            temperatures = []
            for file in Path("/sys/class/thermal").glob("thermal_zone*/temp"):
                if file.with_name("type").read_text().strip() in (
                    "x86_pkg_temp",
                    "cpu-thermal",
                    "cpu_thermal",
                ):
                    temperatures.append(int(file.read_text()) / 1000)
            if temperatures:
                stats["temp"] = round(max(temperatures), 1)
        except (OSError, KeyError, ValueError):
            pass
        return stats
