"""Private ROS graph only. Keep the car's map -> odom intact.

local_map is an independent child of odom. AMCL estimates base in local_map.
Only accept a correction when actual laser endpoints also fit occupied cells.
"""

import base64
from collections import deque
import json
import threading
import time
from math import atan2, cos, hypot, sin

import numpy as np
import rospy
import tf2_ros
from amcl import SLAM_PARAMS, Matcher
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import OccupancyGrid
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from survey import Survey
from tf.transformations import quaternion_matrix


def compose(a, b):
    x, y, t = a
    return (
        x + cos(t) * b[0] - sin(t) * b[1],
        y + sin(t) * b[0] + cos(t) * b[1],
        atan2(sin(t + b[2]), cos(t + b[2])),
    )


def inverse(p):
    x, y, t = p
    return (-cos(t) * x - sin(t) * y, sin(t) * x - cos(t) * y, -t)


def xytheta(p, q):
    return (
        p.x,
        p.y,
        atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)),
    )


def make_grid(config):
    grid = OccupancyGrid()
    info = grid.info
    if config["mode"] in ("blank", "mapping"):
        info.width = info.height = 400
        info.resolution = 0.05
        info.origin.position.x = info.origin.position.y = -10
        grid.data = [-1] * (info.width * info.height)
    else:
        spec = config["grid"]
        info.width, info.height = spec["width"], spec["height"]
        info.resolution = spec["resolution"]
        info.origin.position.x, info.origin.position.y = spec["origin"]
        grid.data = np.frombuffer(
            base64.b64decode(spec["cells"]), dtype=np.int8
        ).tolist()
    info.origin.orientation.w = 1
    return grid


class Localization:
    def __init__(self, display):
        self.lock = threading.RLock()
        self.display = display
        self.survey = None
        self.matcher = Matcher()
        self.task = False
        self.verified = False
        self.command = 0
        self.live = self.grid = self.offset = self.seed = self.pose = None
        self.scans = deque(maxlen=16)
        self.epoch = self.count = self.attempt = 0
        self.mode = "live"
        self.note = ""
        self.tf = tf2_ros.Buffer(rospy.Duration(8))
        self.listener = tf2_ros.TransformListener(self.tf)
        self.broadcaster = tf2_ros.TransformBroadcaster()
        self.status = rospy.Publisher(
            "/race/localization", String, queue_size=2, latch=True
        )
        self.map_pub = rospy.Publisher(
            "/race/amcl_map", OccupancyGrid, queue_size=1, latch=True
        )
        self.seed_pub = rospy.Publisher(
            "/race/seed", PoseWithCovarianceStamped, queue_size=1, latch=False
        )
        self.subs = [
            rospy.Subscriber("/scan", LaserScan, self.on_scan, queue_size=2),
            rospy.Subscriber(
                "/initialpose", PoseWithCovarianceStamped, self.on_initial, queue_size=1
            ),
            rospy.Subscriber(
                "/amcl_pose", PoseWithCovarianceStamped, self.on_estimate, queue_size=2
            ),
        ]
        self.last_tick = 0.0
        self.last_tf_stamp = None
        threading.Thread(target=self.refresh, daemon=True).start()

    def refresh(self):
        # Keep the selected static grid and confidence status available even
        # when the vehicle clock stops or the SSH observation link is idle.
        while not rospy.is_shutdown():
            self.tick()
            time.sleep(0.09)

    def on_scan(self, msg):
        with self.lock:
            self.scans.append(msg)

    def on_map(self, raw):
        with self.lock:
            self.live = raw
            if self.mode != "live":
                return
            msg = rospy.AnyMsg()
            msg._buff = raw
            self.display.publish(msg)

    def tf_pose(self, parent, child, stamp=None):
        try:
            return self.tf.lookup_transform(
                parent, child, stamp or rospy.Time(0)
            ).transform
        except tf2_ros.TransformException:
            return None

    def base(self, parent="odom", stamp=None):
        t = self.tf_pose(parent, "base_footprint", stamp)
        return xytheta(t.translation, t.rotation) if t else None

    def load(self, cfg):
        with self.lock:
            if self.survey:
                self.survey.close()
                self.survey = None
            self.matcher.finish("idle")
            self.command = 0
            self.verified = False
            self.task = cfg.get("task", False)
            self.epoch = cfg["id"]
            self.mode = cfg["mode"]
            self.note = ""
            self.count = 0
            self.offset = self.seed = self.pose = None
            if self.mode == "live":
                self.attempt += 1
                if self.live:
                    self.on_map(self.live)
                else:
                    empty = make_grid({"mode": "blank"})
                    empty.header.frame_id = "odom"
                    self.display.publish(empty)
                return
            self.prepare(make_grid(cfg), cfg.get("seed"), cfg.get("resume", False),
                         preview=cfg.get("preview", False))
            if self.mode == "mapping":
                self.survey = Survey(self, cfg["session"])

    def prepare(self, grid, seed, resume=False, *, preview=False):
        self.grid = grid
        grid.header.frame_id = "local_map"
        grid.header.stamp = rospy.Time.now()
        self.display.publish(grid)
        info = grid.info
        self.origin = info.origin.position.x, info.origin.position.y
        self.res = info.resolution
        self.cells = np.asarray(grid.data, dtype=np.int8).reshape(
            info.height, info.width
        )
        self.extent = None
        self.distance = None
        if self.mode not in ("blank", "mapping"):
            self.distance = distance_transform_edt(self.cells != 100) * self.res
            self.map_pub.publish(grid)
            known = self.cells >= 0
            cols = np.flatnonzero(known.any(axis=0))
            rows = np.flatnonzero(known.any(axis=1))
            if len(cols) and len(rows):
                self.extent = [
                    self.origin[0] + float(cols[0] + cols[-1] + 1) * self.res / 2,
                    self.origin[1] + float(rows[0] + rows[-1] + 1) * self.res / 2,
                    float(cols[-1] - cols[0] + 1) * self.res,
                    float(rows[-1] - rows[0] + 1) * self.res,
                ]
        if seed is None:
            # Camera anchor only. A custom map has no declared starting pose.
            seed = [
                self.origin[0] + info.width * self.res / 2,
                self.origin[1] + info.height * self.res / 2,
                0,
            ]
            self.reset(seed, waiting=True)
        else:
            self.reset(seed, resume=resume, preview=preview)

    def reset(self, seed, waiting=False, resume=False, preview=False):
        self.matcher.finish("idle")
        self.verified = False
        self.attempt += 1
        self.seed = seed
        self.pose = self.offset = None
        self.waiting = waiting
        self.count = 0
        self.last_match = self.last_score = 0
        self.last_stamp = 0
        self.quality = None
        self.note = ""
        self.started = rospy.Time.now()
        self.seed_sent = False
        if self.mode in ("blank", "mapping") or waiting:
            return
        if preview:
            self.matcher.finish("preview")
        elif resume:
            self.matcher.finish("interrupted")
        elif not self.free(seed):
            self.note = "occupied"
            self.waiting = True
        else:
            self.matcher.start(self.attempt, self.task)

    def on_initial(self, msg):
        p = msg.pose.pose
        if msg.header.frame_id.strip("/") == (
            "map" if self.mode == "live" else "local_map"
        ):
            self.relocate(
                {"id": self.epoch, "pose": xytheta(p.position, p.orientation)}
            )

    def free(self, p):
        x, y = np.floor((np.asarray(p[:2]) - self.origin) / self.res).astype(int)
        return (
            0 <= x < self.cells.shape[1]
            and 0 <= y < self.cells.shape[0]
            and self.cells[y, x] == 0
        )

    def relocate(self, request):
        with self.lock:
            if self.survey or request["id"] != self.epoch:
                return
            if "command" in request:
                if request["command"] <= self.command:
                    return
                self.command = request["command"]
            action = request.get("action")
            if action == "stop":
                # id + attempt also identify the RViz view. Retain the grid,
                # scans and last verified odom offset, never a launch match.
                if self.matcher.running:
                    self.matcher.finish("cancelled", background=True)
                self.count = 0
                self.last_match = self.last_score = 0
                self.quality = None
                self.task = request.get("task", False)
                self.note = ""
                return
            if action == "track":
                # A native RViz seed can change the attempt after web confirmation.
                if (
                    self.task
                    and self.mode == "race"
                    and request.get("attempt") == self.attempt
                    and self.verified
                    and self.count >= 3
                    and 0 <= time.monotonic() - self.last_match <= 0.75
                ):
                    self.matcher.track()
                return
            if "task" in request:
                self.task = request["task"]
            seed = request.get("pose")
            if self.mode == "live":
                if not self.live:
                    self.note = "no_map"
                    return
                grid = OccupancyGrid().deserialize(self.live)
                seed = seed or self.base("map")
                if seed is None:
                    self.note = "no_pose"
                    return
                self.mode = "snapshot"
                self.prepare(grid, seed)
                return
            if self.waiting and seed is None:
                self.note = "no_pose"
                return
            anchored = self.verified and seed is None and self.pose is not None
            self.reset(seed or self.pose or self.seed)
            self.verified = anchored and not self.waiting

    def publish_seed(self):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = "local_map"
        msg.header.stamp = rospy.Time.now()
        p = msg.pose.pose
        p.position.x, p.position.y, t = self.seed
        p.orientation.z, p.orientation.w = sin(t / 2), cos(t / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.12**2
        msg.pose.covariance[35] = 0.14**2
        self.started = msg.header.stamp
        self.seed_pub.publish(msg)
        self.seed_sent = True

    def score(self, pose, scan):
        mount = self.tf_pose("base_footprint", scan.header.frame_id.lstrip("/"))
        if not mount:
            return None
        r = np.asarray(scan.ranges)
        indices = np.flatnonzero(
            np.isfinite(r)
            & (r > max(scan.range_min, SLAM_PARAMS["laser_min_range"]))
            & (r < min(scan.range_max, SLAM_PARAMS["laser_max_range"]))
        )
        if len(indices) < 40:
            return None
        indices = indices[:: max(1, len(indices) // 300)]
        angles = scan.angle_min + scan.angle_increment * indices
        points = np.array([np.cos(angles), np.sin(angles)]) * r[indices]
        q = mount.rotation
        xy = quaternion_matrix([q.x, q.y, q.z, q.w])[:2, :2] @ points
        xy += np.array([[mount.translation.x], [mount.translation.y]])
        x, y, t = pose
        world = np.array([[cos(t), -sin(t)], [sin(t), cos(t)]]) @ xy
        world += np.array([[x - self.origin[0]], [y - self.origin[1]]])
        u, v = np.floor(world / self.res).astype(int)
        h, w = self.cells.shape
        valid = (u >= 0) & (u < w) & (v >= 0) & (v < h)
        matched = self.distance[v[valid], u[valid]] <= max(0.115, self.res * 1.5)
        return float(np.sum(matched) / len(indices))

    def on_estimate(self, msg):
        with self.lock:
            # AMCL stamps /amcl_pose with the observation time. A newer scan
            # may already have arrived by the time the particle filter returns.
            scan = next((s for s in reversed(self.scans) if s.header.stamp == msg.header.stamp), None)
            sample_age = (rospy.Time.now() - msg.header.stamp).to_sec()
            if (
                not self.matcher.running
                or self.mode in ("blank", "live", "mapping")
                or self.waiting
                or not self.seed_sent
                or (msg._connection_header or {}).get("callerid")
                != "/race_amcl_" + str(self.attempt)
                or not scan
                or msg.header.stamp <= self.started
                or not 0 <= sample_age < 1.2
            ):
                return
            odom = self.base(stamp=msg.header.stamp)
            if not odom or not self.offset:
                return
            p = msg.pose.pose
            estimate = xytheta(p.position, p.orientation)
            if not all(map(np.isfinite, estimate)):
                return
            stamp = scan.header.stamp.to_nsec()
            if stamp <= self.last_stamp:
                return
            self.last_stamp = stamp
            self.quality = self.score(estimate, scan)
            self.last_score = time.monotonic()
            delta = compose(inverse(compose(inverse(self.offset), odom)), estimate)
            cov = msg.pose.covariance
            if (
                self.quality is None
                or self.quality < 0.55
                or not self.free(estimate)
                or hypot(*delta[:2]) > 0.55
                or abs(delta[2]) > 0.55
                or not all(0 <= cov[i] <= 0.12 for i in (0, 7, 35))
            ):
                self.count = 0
                return
            self.count += 1
            self.last_match = time.monotonic() - sample_age
            if self.count >= 3:
                self.matcher.matched()
                # The process may have exited or timed out while scoring.
                if self.matcher.state in ("done", "matched"):
                    self.offset = compose(odom, inverse(estimate))
                    self.verified = True

    def tick(self):
        now = time.monotonic()
        if now - self.last_tick < 0.075:
            return
        self.last_tick = now
        with self.lock:
            data = dict(
                id=self.epoch,
                mode=self.mode,
                attempt=self.attempt,
                note=self.note,
                command=self.command,
                **self.matcher.status(),
            )
            if self.mode != "live":
                odom = self.base()
                if odom and not self.offset:
                    self.offset = compose(odom, inverse(self.seed))
                if self.offset and odom:
                    self.pose = compose(inverse(self.offset), odom)
                    tf = TransformStamped()
                    tf.header.frame_id = "odom"
                    tf.child_frame_id = "local_map"
                    tf.header.stamp = rospy.Time.now() + rospy.Duration(0.12)
                    tf.transform.translation.x, tf.transform.translation.y, t = (
                        self.offset
                    )
                    tf.transform.rotation.z, tf.transform.rotation.w = (
                        sin(t / 2),
                        cos(t / 2),
                    )
                    if self.last_tf_stamp != tf.header.stamp:
                        self.broadcaster.sendTransform(tf)
                        self.last_tf_stamp = tf.header.stamp
                    if (
                        self.matcher.running
                        and not self.seed_sent
                        and not self.waiting
                        and self.mode not in ("blank", "mapping")
                        and self.seed_pub.get_num_connections()
                        and (rospy.Time.now() - self.started).to_sec() > 0.35
                    ):
                        self.publish_seed()
                if now - self.last_match > 1.2:
                    self.count = 0
                state = (
                    "odom"
                    if self.mode == "blank"
                    else "pick"
                    if self.waiting
                    else self.matcher.state
                    if not self.matcher.running
                    else "matched"
                    if self.count >= 3
                    else "weak"
                    if self.quality is not None and self.count == 0
                    else "seeding"
                )
                data.update(
                    state=state,
                    extent=self.extent,
                    verified=self.verified,
                    matchAge=round(max(0, now - self.last_match), 3)
                    if self.last_match
                    else None,
                    pose=self.pose or self.seed,
                    quality=round(self.quality * 100)
                    if self.quality is not None
                    and (now - self.last_score < 2 or state == "done")
                    else None,
                )
            else:
                data["state"] = "live"
            if self.survey:
                data.update(self.survey.status())
            self.status.publish(
                String(json.dumps(data, separators=(",", ":"), allow_nan=False))
            )
