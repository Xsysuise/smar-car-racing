"""Vehicle-side sensor conditioning and sole centre odometry/TF publisher.

No commands are consumed or produced. Slow RF2O never delays the two primary
streams. Only the Noetic EKF has permission to rewind its own private history.
"""

import heapq
import itertools
import json
import os
import threading
from collections import Counter, deque

from .bag import ENCODER_TOPIC, _attitude
from .coverage import ScanQuality
from .kinematics import REAR, center_odometry
from .messages import measurement
from .sensors import Inputs, MAX_AGE, number

IMU = "/imu_data"
REAR_ODOM = "/fusion/rear/odometry"
CENTER_ODOM = "/odometry/filtered"
STATUS = "/fusion/status"
QUALIFIED_SCAN = "/fusion/scan"
LASER_OWNERS = {"/scan": "/ydlidar_lidar_publisher", "/odom_rf2o": "/rf2o_laser_odometry"}
INPUTS = {k: "/fusion/input/" + k for k in ("wheel", "imu", "laser")}
OWNERS = {
    ENCODER_TOPIC: "/scorpio_base_driver", IMU: "/scorpio_base_driver",
    REAR_ODOM: "/team_ekf", CENTER_ODOM: "/race_fusion", STATUS: "/race_fusion",
    QUALIFIED_SCAN: "/race_fusion",
    **{t: "/race_fusion" for t in INPUTS.values()},
}


def decode(kind, msg):
    frame = msg.header.frame_id.lstrip("/")
    t = msg.header.stamp.to_sec()
    if kind == "encoder" and frame == REAR:
        return dict(kind=kind, t=t, ds=msg.vector.x, dt=msg.vector.y, valid=msg.vector.z == 1)
    if kind == "imu" and frame == "IMU_link" and msg.angular_velocity_covariance[0] != -1:
        angles = _attitude(msg.orientation) if msg.orientation_covariance[0] != -1 else None
        return dict(kind=kind, t=t, w=msg.angular_velocity.z, pitch=-angles[0] if angles else None)
    if kind == "laser" and frame == "odom" and msg.child_frame_id.lstrip("/") == "base_link":
        p = msg.pose.pose
        angles = _attitude(p.orientation)
        if angles:
            return dict(kind=kind, t=t, pose=[p.position.x, p.position.y, angles[1]])
    return None


class Stream:
    """One writer under the adapter lock. All times use real ROS seconds."""

    def __init__(self):
        self.primary, self.laser = Inputs(), Inputs()
        self.quality = ScanQuality()
        self.scan = None
        self.history = deque(maxlen=256)
        self.pending = []
        self.serial = itertools.count()
        self.counts = Counter()
        self.scale = 1.0
        self.waiting = None
        self.paired = False
        self.continuity = True
        self.last_output = 0.0
        self.min_stamp = 0.0

    def lost(self, reason):
        self.counts[reason] += 1
        if self.paired:
            self.continuity = False
        self.waiting = None
        self.history.clear()
        self.laser.previous_laser = None
        self.primary._reset_still()
        self.primary.last.clear()
        self.min_stamp = 0.0

    def enqueue(self, row, now):
        if (not row or not number(row["t"]) or row["t"] <= 0
                or not 0 <= now - row["t"] <= MAX_AGE or len(self.pending) >= 128):
            self.lost("bad_primary")
            return
        heapq.heappush(self.pending, (row["t"], next(self.serial), row))

    def fresh(self, now):
        return all(self.primary.fresh(k, now) for k in ("wheel", "imu"))

    def drain(self, now):
        # Allow small scheduling inversions between two independent TCPROS sockets.
        out = []
        p = self.primary
        while self.pending and self.pending[0][0] <= now - 0.015:
            t, _, row = heapq.heappop(self.pending)
            if now - t > MAX_AGE:
                self.lost("queue_age")
                continue
            if self.min_stamp and not self.fresh(t):
                self.lost("primary_gap")
            missing = p.stats["encoder_missing"]
            baseline = p.stats["encoder_baseline"]
            obs = p.push(row)
            if p.stats["encoder_missing"] > missing:
                self.lost("lost_interval")
            if not obs:
                if p.stats["encoder_baseline"] == baseline:
                    self.lost("invalid_sample")
                continue
            if not self.fresh(t):
                # Don't integrate several seconds of unpaired IMU during CAN setup.
                self.waiting = obs
                continue
            if not self.min_stamp:
                self.paired = True
                self.min_stamp = t
                if self.waiting:
                    out.append(self.waiting)
                    self.waiting = None
            self.history.append((t, p.last.copy(), p.v, p.w, p.bias, p.stationary))
            out.append(obs)
        if self.min_stamp and not self.fresh(now):
            self.lost("primary_timeout")
        return out

    def observe(self, t, scan):
        self.scan = (t, self.quality.observe(t, scan))
        return self.scan[1].allowed

    def rf2o(self, row, now):
        l = self.laser
        t = row["t"] if row else 0
        if not number(t) or not 0 < t or not 0 <= now - t <= MAX_AGE or t <= l.now:
            self.counts["rf2o_time"] += 1
            l.previous_laser = None
            return None
        quality = self.quality.assess(t)
        state = next((item for item in reversed(self.history) if item[0] <= t), None)
        if not quality.allowed or not state or not self.fresh(now):
            self.counts["rf2o_rejected"] += 1
            l.previous_laser = None
            l.now = t
            return None
        _, last, l.v, l.w, l.bias, l.stationary = state
        l.last.update(last)
        scale = max(self.scale, quality.variance_scale)
        self.scale = quality.variance_scale
        obs = l.push(row)
        if obs:
            obs["variance_scale"] = scale
        return obs

    def accept_output(self, stamp, now):
        if (not self.min_stamp or stamp < self.min_stamp or stamp <= self.last_output
                or not 0 <= now - stamp <= MAX_AGE or not self.fresh(now)):
            return False
        self.last_output = stamp
        return True

    def status(self, now):
        q = self.scan[1] if self.scan and 0 <= now - self.scan[0] <= MAX_AGE else None
        return dict(
            stamp=now, ready=bool(self.min_stamp and self.last_output >= self.min_stamp
                                 and self.fresh(now) and 0 <= now - self.last_output <= MAX_AGE),
            continuity=self.continuity, stationary=self.primary.stationary,
            gyro_bias=self.primary.bias, coverage=q.coverage if q else None,
            overlap=q.overlap if q else None, scan_issue=q.reason if q else "无新鲜扫描",
            counts=dict(self.counts + self.primary.stats + self.laser.stats),
        )


def main():
    import rosgraph
    import rospy
    import tf2_ros
    from geometry_msgs.msg import Vector3Stamped, TransformStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    allowed = ("http://127.0.0.1:11321", "http://127.0.0.1:11342")
    if (os.getenv("ROS_MASTER_URI", "").rstrip("/") not in allowed
            or os.getenv("ROS_HOSTNAME") != "127.0.0.1"):
        raise SystemExit("仅限本组本机 ROS 或静止测试")
    rospy.init_node("race_fusion")
    if rospy.get_name() != "/race_fusion" or rospy.get_param("/use_sim_time", False):
        raise SystemExit("必须使用本组独立节点和实时时钟")
    graph = rosgraph.Master(rospy.get_name())
    stream = Stream()
    lock = threading.Lock()
    clock = rospy.get_time
    pubs = {k: rospy.Publisher(t, Imu if k == "imu" else Odometry, queue_size=16)
            for k, t in INPUTS.items()}
    qualified = rospy.Publisher(QUALIFIED_SCAN, LaserScan, queue_size=2)
    center = rospy.Publisher(CENTER_ODOM, Odometry, queue_size=8)
    status = rospy.Publisher(STATUS, String, queue_size=2)
    tf = tf2_ros.TransformBroadcaster()

    def emit(obs):
        pubs[obs["kind"]].publish(measurement(obs, rospy.Time.from_sec(obs["t"])))

    topics = {"imu": IMU, "encoder": ENCODER_TOPIC, "scan": "/scan",
              "laser": "/odom_rf2o", "rear": REAR_ODOM}
    expected = {**OWNERS, **LASER_OWNERS}

    def receive(msg, kind):
        if msg._connection_header.get("callerid") != expected[topics[kind]]:
            rospy.signal_shutdown("融合数据来源不符 " + topics[kind])
            return
        with lock:
            now = clock()
            if kind == "scan":
                stamp = msg.header.stamp.to_sec()
                if (msg.header.frame_id.strip("/") == "laser_frame"
                        and 0 <= now - stamp <= MAX_AGE and stream.observe(stamp, msg)):
                    qualified.publish(msg)
            elif kind == "laser":
                obs = stream.rf2o(decode(kind, msg), now)
                if obs:
                    emit(obs)
            elif kind == "rear":
                try:
                    odom = center_odometry(msg, zero_initial_center=True)
                except ValueError:
                    stream.lost("bad_ekf")
                    return
                if not stream.accept_output(msg.header.stamp.to_sec(), now):
                    return
                p = odom.pose.pose
                trans = TransformStamped(header=odom.header, child_frame_id=odom.child_frame_id)
                trans.transform.translation.x = p.position.x
                trans.transform.translation.y = p.position.y
                trans.transform.rotation = p.orientation
                tf.sendTransform(trans)
                center.publish(odom)
            else:
                stream.enqueue(decode(kind, msg), now)

    def flush(_):
        with lock:
            for obs in stream.drain(clock()):
                emit(obs)

    def check_tf(msg):
        if msg._connection_header.get("callerid") == "/race_fusion":
            return
        if any(t.child_frame_id.strip("/") == "base_footprint" for t in msg.transforms):
            rospy.signal_shutdown("检测到其他 base_footprint TF 发布者")

    subscriptions = [
        rospy.Subscriber(topic, cls, receive, kind, queue_size=32, tcp_nodelay=True)
        for topic, cls, kind in (
            (ENCODER_TOPIC, Vector3Stamped, "encoder"), (IMU, Imu, "imu"),
            ("/scan", LaserScan, "scan"), ("/odom_rf2o", Odometry, "laser"),
            (REAR_ODOM, Odometry, "rear"),
        )
    ]
    subscriptions.extend(rospy.Subscriber(t, TFMessage, check_tf, queue_size=8)
                         for t in ("/tf", "/tf_static"))
    timer = rospy.Timer(rospy.Duration(0.005), flush)
    rate = rospy.Rate(5)
    while not rospy.is_shutdown():
        sources = dict(graph.getSystemState()[0])
        conflicts = [t for t, node in expected.items() if set(sources.get(t, ())) - {node}]
        if conflicts:
            raise RuntimeError("融合来源冲突 " + str(conflicts))
        with lock:
            state = stream.status(clock())
        status.publish(String(data=json.dumps(state, ensure_ascii=False, allow_nan=False)))
        rate.sleep()
    timer.shutdown()
    del subscriptions


if __name__ == "__main__":
    main()
