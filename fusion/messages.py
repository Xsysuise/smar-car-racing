"""Common ROS measurements for recorded, simulated and live EKFs."""

from .kinematics import REAR


def measurement(obs, stamp):
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    if obs["kind"] == "imu":
        msg = Imu()
        msg.header.frame_id = REAR
        msg.orientation_covariance[0] = -1
        msg.linear_acceleration_covariance[0] = -1
        msg.angular_velocity.z = obs["w"]
        msg.angular_velocity_covariance[8] = (
            0.003 if obs["stationary"] else 0.015
        ) ** 2
    else:
        msg = Odometry()
        msg.header.frame_id = "odom"
        msg.child_frame_id = REAR
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = obs["v"]
        r = msg.twist.covariance
        if obs["kind"] == "wheel":
            r[0] = (0.004 if obs["stationary"] else 0.025) ** 2
            r[7] = 0.02**2  # nonholonomic vy constraint, not a second sensor
        else:
            msg.twist.twist.angular.z = obs["w"]
            scale = obs.get("variance_scale", 1.0)
            r[0], r[35] = 0.06**2 * scale, 0.05**2 * scale
    msg.header.stamp = stamp
    return msg
