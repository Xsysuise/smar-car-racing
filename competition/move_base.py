"""ROS Noetic action boundary. The offline UI never instantiates this client."""

from math import cos, sin

from . import course

STATES = {
    0: "ACTIVE",
    1: "ACTIVE",
    2: "CANCELLED",
    3: "SUCCEEDED",
    4: "ABORTED",
    5: "REJECTED",
    6: "ACTIVE",
    7: "ACTIVE",
    8: "CANCELLED",
    9: "LOST",
}


def build_goal(leg, factory, stamp):
    goal = factory()
    target = goal.target_pose
    target.header.frame_id = "map"
    target.header.stamp = stamp
    target.pose.position.x, target.pose.position.y = leg.target.x, leg.target.y
    target.pose.orientation.z = sin(leg.target.yaw / 2)
    target.pose.orientation.w = cos(leg.target.yaw / 2)
    return goal


def global_profile(leg):
    # Only the three short, axis-guarded legs need reduced inflation weighting.
    # Obstacle layers and the local planner's footprint checks remain active.
    return {
        "cost_factor": 0.01 if leg.key in ("cross", "park", "exit") else 3.0,
        # Keep the heading along the bay axis even when velocity is negative.
        "orientation_mode": 2 if leg.key in ("park", "exit") else 1,
    }


def profile(leg):
    reverse = leg.key == "park"
    # TEB reports a radial tolerance. It must also satisfy the FSM's narrower
    # lateral limit on the ramp and while driving into or out of a bay.
    tolerance = min(leg.tolerance, leg.axis_limit or leg.tolerance)
    return dict(
        max_vel_x=0.04 if reverse else leg.speed,
        max_vel_x_backwards=abs(leg.speed) if reverse else 0.04,
        xy_goal_tolerance=tolerance * 0.8,
        yaw_goal_tolerance=leg.heading * 0.8,
        include_costmap_obstacles=True,
        free_goal_vel=False,
        allow_init_with_backwards_motion=reverse,
        global_plan_overwrite_orientation=leg.key not in ("park", "exit"),
    )


class MoveBase:
    """Requires an exclusive, connected SimpleActionClient and verified TEB writer.

    Activation stays closed until the physical course is calibrated. The caller
    owns ROS lifecycle, sensor fusion and restoring the original TEB settings.
    """

    def __init__(self, client, apply_profile):
        self.client = client
        self.apply_profile = apply_profile
        self.sent = False

    def send(self, leg):
        if not course.CALIBRATED:
            raise RuntimeError("静态版坐标尚未标定，禁止发送实车目标")
        if self.sent:
            raise RuntimeError("上一目标尚未结束")
        import rospy
        from move_base_msgs.msg import MoveBaseGoal

        if not self.apply_profile(profile(leg), global_profile(leg)):
            raise RuntimeError("未能验证导航参数")
        goal = build_goal(leg, MoveBaseGoal, rospy.Time.now())
        self.sent = True
        self.client.send_goal(goal)

    def result(self):
        if not self.sent:
            return "CANCELLED"
        state = STATES.get(self.client.get_state(), "LOST")
        if state not in ("ACTIVE", "LOST"):
            self.sent = False
        return state

    def cancel(self):
        if self.sent:
            self.client.cancel_goal()
