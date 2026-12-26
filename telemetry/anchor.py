"""Trial-only map→odom broadcaster. EKF supplies all incremental motion."""

import math
import threading

from .quality import map_issue, planar_covariance

TOPIC = "/xsysuise_racing/map_correction"


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    x, y, h = a
    c, s = math.cos(h), math.sin(h)
    return (x + c*b[0] - s*b[1], y + s*b[0] + c*b[1], wrap(h+b[2]))


def inverse(p):
    x, y, h = p
    c, s = math.cos(h), math.sin(h)
    return (-x*c-y*s, x*s-y*c, -h)


class Anchor:
    """All corrections compare poses at the *same* measurement time."""

    def __init__(self):
        self.transform = None
        self.accepted = self.last = self.seed = 0.

    def reset(self, stamp):
        if stamp > self.seed:
            self.seed = stamp
            self.accepted = 0.

    def correct(self, stamp, estimate, odom, covariance):
        if (not estimate or not odom or stamp <= max(self.last, self.seed)
                or not all(map(math.isfinite, (*estimate, *odom, stamp)))):
            return False
        self.last = stamp
        good = not map_issue(0., covariance, 0., 0.)
        if self.transform is None:
            # Bootstrap TF for a stationary planner. A provisional initial
            # estimate never counts as an accepted correction for launch.
            self.transform = compose(estimate, inverse(odom))
        if not good:
            return False
        prior = compose(self.transform, odom)
        dx, dy = estimate[0] - prior[0], estimate[1] - prior[1]
        da = wrap(estimate[2] - prior[2])
        if self.accepted:
            if math.hypot(dx, dy) > .12 or abs(da) > .20:
                return False
            # Correct at the robot, not around the distant map origin.
            gain = min(.35, .018 / max(.018, math.hypot(dx, dy)), .025 / max(.025, abs(da)))
            estimate = (prior[0]+gain*dx, prior[1]+gain*dy, wrap(prior[2]+gain*da))
        self.transform = compose(estimate, inverse(odom))
        self.accepted = stamp
        return True


def main():
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Header
    from std_srvs.srv import Empty
    from .view import pose

    rospy.init_node("trial_anchor")
    if (rospy.get_param("/amcl/tf_broadcast", True) is not False
            or rospy.get_param("/move_base/xsysuise_segmented_trial", False) is not True):
        raise RuntimeError("分段试车需要唯一的地图变换发布者")
    buf = tf2_ros.Buffer(rospy.Duration(4))
    listener = tf2_ros.TransformListener(buf)
    broadcaster = tf2_ros.TransformBroadcaster()
    receipt = rospy.Publisher(TOPIC, Header, queue_size=1)
    lock, anchor = threading.Lock(), Anchor()

    def seed(msg):
        if (msg._connection_header.get("callerid","").startswith("/scorpio_race_view_")
                and msg.header.frame_id.lstrip("/") == "map"):
            with lock:
                anchor.reset(msg.header.stamp.to_sec())

    def correct(msg):
        ts = msg.header.stamp
        if (msg._connection_header.get("callerid") != "/amcl" or msg.header.frame_id.lstrip("/") != "map"
                or not 0 <= rospy.get_time() - ts.to_sec() <= .65):
            return
        try:
            tf = buf.lookup_transform("odom","base_footprint",ts,rospy.Duration(.13)).transform
        except tf2_ros.TransformException:
            return
        p = msg.pose.pose
        with lock:
            anchor.correct(ts.to_sec(), pose(p.position,p.orientation),
                           pose(tf.translation,tf.rotation), planar_covariance(msg.pose.covariance))

    def broadcast(msg):
        if (msg._connection_header.get("callerid") != "/race_fusion"
                or msg.header.frame_id.lstrip("/") != "odom"
                or msg.child_frame_id.lstrip("/") != "base_footprint"
                or not 0 <= rospy.get_time()-msg.header.stamp.to_sec() <= .3):
            return
        with lock:
            offset, stamp = anchor.transform, anchor.accepted
        if offset is None:
            return
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = "map","odom"
        tf.header.stamp = msg.header.stamp + rospy.Duration(.18)
        t, q = tf.transform.translation, tf.transform.rotation
        t.x, t.y = offset[:2]
        q.z, q.w = math.sin(offset[2]/2), math.cos(offset[2]/2)
        broadcaster.sendTransform(tf)
        receipt.publish(Header(stamp=rospy.Time.from_sec(stamp),frame_id="map"))

    inputs = (rospy.Subscriber("/initialpose",PoseWithCovarianceStamped,seed,queue_size=1),
              rospy.Subscriber("/amcl_pose",PoseWithCovarianceStamped,correct,queue_size=2),
              rospy.Subscriber("/odometry/filtered",Odometry,broadcast,queue_size=1))
    # AMCL may have consumed its first stationary scan before TF history
    # was available. Request observations, never another initialpose.
    observe = rospy.ServiceProxy("/request_nomotion_update", Empty)
    for _ in range(6):
        rospy.sleep(.45)
        if anchor.transform is not None or rospy.is_shutdown():
            break
        try:
            observe()
        except rospy.ServiceException:
            pass
    rospy.spin()
    del listener, inputs


if __name__ == "__main__":
    main()
