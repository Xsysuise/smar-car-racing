"""Planar Scorpio geometry. Poses use radians and metres, positive X forward."""

import math
from copy import deepcopy

# NXROBO car_base_silver.urdf places wheel centres at x = +/-0.1575 m.
# This is a model parameter pending physical measurement on the race chassis.
WHEELBASE = 0.315
REAR_OFFSET = WHEELBASE / 2
REAR = "rear_axle"
CENTER = "base_footprint"


def _offset(pose, d):
    x, y, yaw = pose
    return x + d * math.cos(yaw), y + d * math.sin(yaw), yaw


def rear_to_center(pose):
    """Change the point on the body, retaining the same parent frame."""
    return _offset(pose, REAR_OFFSET)


def center_to_rear(pose):
    return _offset(pose, -REAR_OFFSET)


def centered_track_pose(pose):
    """A track starting at rear pose (0,0,0), expressed from the initial centre."""
    x, y, yaw = rear_to_center(pose)
    return x - REAR_OFFSET, y, yaw


def _shift_covariance(values, dx, dy):
    """Planar J P J^T in ROS row-major order, preserving all cross terms.

    J is the 6x6 identity with J[x,yaw]=dx and J[y,yaw]=dy.
    """
    if len(values) != 36 or not all(map(math.isfinite, values)):
        raise ValueError("无效里程计协方差")
    result = list(values)
    for i, scale in enumerate((dx, dy)):
        for j in range(6):
            result[6 * i + j] += scale * values[30 + j]
    for i in range(6):
        for j, scale in enumerate((dx, dy)):
            result[6 * i + j] += scale * result[6 * i + 5]
    return result


def center_odometry(msg, *, zero_initial_center=False):
    """Return a centred copy of a 2D EKF Odometry including its uncertainty.

    Use zero_initial_center only when the EKF starts at zero rear pose and
    the comparison frame is the initial car centre. Never rebase map poses.
    """
    if msg.header.frame_id != "odom" or msg.child_frame_id != REAR:
        raise ValueError("需要 odom 下的 rear_axle 位姿")
    pose, twist = msg.pose.pose, msg.twist.twist
    q = pose.orientation
    if not (abs(q.x) < 1e-5 and abs(q.y) < 1e-5 and abs(math.hypot(q.z, q.w) - 1) < 1e-5):
        raise ValueError("需要平面 EKF 的单位姿态四元数")
    yaw = math.atan2(2 * q.w * q.z, 1 - 2 * q.z * q.z)
    rear = (pose.position.x, pose.position.y, yaw)
    if not all(map(math.isfinite, (*rear, twist.linear.x, twist.linear.y, twist.angular.z))):
        raise ValueError("无效后轴位姿或速度")
    convert = centered_track_pose if zero_initial_center else rear_to_center
    out = deepcopy(msg)
    out.child_frame_id = CENTER
    out.pose.pose.position.x, out.pose.pose.position.y, _ = convert(rear)
    out.twist.twist.linear.y += REAR_OFFSET * twist.angular.z
    out.pose.covariance = _shift_covariance(
        msg.pose.covariance, -REAR_OFFSET * math.sin(yaw), REAR_OFFSET * math.cos(yaw)
    )
    out.twist.covariance = _shift_covariance(msg.twist.covariance, 0.0, REAR_OFFSET)
    return out
