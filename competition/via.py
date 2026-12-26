"""Rolling TEB via-points. No ROS dependencies until a vehicle planner is built."""

from itertools import accumulate
from math import atan2, cos, isfinite, sin
import time

from .course import Pose, preview_curve

TOPIC = "/move_base/TebLocalPlannerROS/via_points"


class Window:
    """Track the active leg in travel order, including on reverse bends."""

    def __init__(self, leg, horizon):
        if leg.start is None or not 0.3 < horizon <= 1.6:
            raise ValueError("途经点缺少已知起点或局部规划距离无效")
        self.path = preview_curve(leg.start, leg)
        self.arc = tuple(accumulate(
            (a.distance(b) for a, b in zip(self.path, self.path[1:])), initial=0.0
        ))
        self.direction = -1 if leg.speed < 0 else 1
        self.horizon = horizon
        self.progress = 0.0
        # Keep the original knots, sampling between them without adding stops.
        # Leave the final approach to the action's position and yaw tolerances.
        knots = {min(range(len(self.path)), key=lambda i: self.path[i].distance(p))
                 for p, _ in leg.via}
        self.samples = []
        last = 0.0
        for i, s in enumerate(self.arc):
            if self.arc[-1] - s < max(0.12, leg.tolerance):
                break
            if i in knots or (s - last >= 0.24 and not any(
                0 < self.arc[j] - s < 0.16 for j in knots
            )):
                self.samples.append((s, self.path[i]))
                last = s

    def ahead(self, robot):
        nearest = min(range(len(self.path)), key=lambda i: self.path[i].distance(robot))
        # A detour should be free to leave the nominal path. Never pull the car
        # back to already passed points when AMCL moves its pose estimate.
        if robot.distance(self.path[nearest]) > 0.25:
            return ()
        self.progress = max(self.progress, self.arc[nearest])
        c, s = self.direction * cos(robot.yaw), self.direction * sin(robot.yaw)
        return tuple(
            p for distance, p in self.samples
            if 0.15 < distance - self.progress < self.horizon - 0.10
            and robot.distance(p) < self.horizon
            and (p.x - robot.x) * c + (p.y - robot.y) * s > 0.05
        )


def planar(transform):
    """Reject invalid TF data before sending local-frame coordinates to TEB."""
    v, q = transform.translation, transform.rotation
    if not all(isfinite(x) for x in (v.x, v.y, q.x, q.y, q.z, q.w)) or (
        abs(q.x) + abs(q.y) > 1e-3 or abs(q.z**2 + q.w**2 - 1) > 1e-3
    ):
        raise ValueError("途经点变换无效或不在平面内")
    return Pose(v.x, v.y, 2 * atan2(q.z, q.w))


def convert(point, target_from_map):
    c, s = cos(target_from_map.yaw), sin(target_from_map.yaw)
    return Pose(target_from_map.x + c * point.x - s * point.y,
                target_from_map.y + s * point.x + c * point.y,
                point.yaw + target_from_map.yaw)


class RosViaPoints:
    """One non-latched publisher for a single authorized navigation run."""

    def __init__(self, tf=None):
        import rospy
        from nav_msgs.msg import Path

        self.ros = rospy
        self.frame = rospy.get_param("/move_base/local_costmap/global_frame").strip("/")
        if self.frame not in ("map", "odom"):
            raise RuntimeError("未知局部代价地图坐标系")
        publishers, subscribers, _ = map(dict, rospy.get_master().getSystemState()[2])
        if publishers.get(TOPIC) or "/move_base" not in subscribers.get(TOPIC, []):
            raise RuntimeError("TEB 途经点通道冲突或未就绪")
        self.window = self.listener = None
        if tf is None:
            import tf2_ros

            tf = tf2_ros.Buffer(rospy.Duration(4))
            self.listener = tf2_ros.TransformListener(tf)
        self.tf = tf
        self.publisher = rospy.Publisher(TOPIC, Path, queue_size=1, latch=False)
        # Master registration precedes the actual TCPROS connection. Only
        # the background planner warmup may wait, never the command loop.
        deadline = time.monotonic() + 1.1
        while not self.publisher.get_num_connections():
            if time.monotonic() >= deadline:
                self.close()
                raise RuntimeError("等待 TEB 途经点连接超时，未发送目标")
            time.sleep(.015)

    def publish(self, points, stamp):
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path

        if not self.publisher.get_num_connections():
            raise RuntimeError("TEB 途经点通道断开")
        msg = Path()
        msg.header.frame_id, msg.header.stamp = self.frame, stamp
        for point in points:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = point.x, point.y
            pose.pose.orientation.z = sin(point.yaw / 2)
            pose.pose.orientation.w = cos(point.yaw / 2)
            msg.poses.append(pose)
        self.publisher.publish(msg)

    def start(self, leg, horizon):
        # Straight, guarded sections keep their independently validated profiles.
        # Empty Paths also discard any stale TEB points from a previous run.
        if leg.axis_limit:
            self.window = None
            self.publish((), self.ros.Time.now())
        else:
            self.window = Window(leg, horizon)
            try:
                self.refresh()
            except Exception:
                # No goal was submitted. Do not convert a failed first
                # publication into a fictitious goal cancellation failure.
                self.window = None
                raise

    def refresh(self):
        if self.window is None:
            return
        # TEB 0.9.1 reads bare (x,y) and ignores Path.header.frame_id.
        # Use a single common TF time for projection and frame conversion.
        base = self.tf.lookup_transform("map", "base_footprint", self.ros.Time(0))
        stamp = base.header.stamp
        if stamp.to_sec() <= 0 or not -0.05 <= self.ros.get_time() - stamp.to_sec() <= 0.5:
            raise RuntimeError("途经点定位过期")
        points = self.window.ahead(planar(base.transform))
        if points and self.frame != "map":
            link = self.tf.lookup_transform(self.frame, "map", stamp)
            offset = planar(link.transform)
            points = tuple(convert(p, offset) for p in points)
        self.publish(points, stamp)

    def clear(self):
        if self.window is not None:
            self.window = None
            self.publish((), self.ros.Time.now())

    def close(self):
        try:
            self.clear()
        finally:
            self.publisher.unregister()
            if self.listener is not None:
                self.listener.unregister()
