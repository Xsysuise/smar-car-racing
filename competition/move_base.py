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
    # The global planner's BACKWARD mode keeps the body facing against
    # the path tangent on bends. INTERPOLATE preserves the straight bay axis.
    orientation = 4 if leg.speed < 0 else 1
    if leg.key in ("park", "exit"):
        orientation = 2
    return {
        "cost_factor": 0.01 if leg.axis_limit else 3.0,
        "orientation_mode": orientation,
    }


def profile(leg):
    reverse = leg.speed < 0
    backing_curve = reverse and not leg.axis_limit
    # TEB reports a radial tolerance. It must also satisfy the FSM's narrower
    # lateral limit on the ramp and while driving into or out of a bay.
    tolerance = min(leg.tolerance, leg.axis_limit or leg.tolerance)
    # Starting the curving approach to the unloading stop and the A-bay
    # return required additional optimizer iterations in fixed-pose probes.
    # Reset the cheaper defaults on the next goal, especially on reverse.
    inner, outer = {"unload": (20, 10), "home": (10, 6)}.get(leg.key, (5, 4))
    weight = 8.0 if leg.key in ("load", "unload", "island", "home") else 1.0
    if leg.key == "turn":
        weight = 2.0
    return dict(
        max_vel_x=0.04 if reverse else leg.speed,
        max_vel_x_backwards=abs(leg.speed) if reverse else 0.04,
        global_plan_viapoint_sep=-0.1,  # Disable competing automatic extraction.
        via_points_ordered=True,
        weight_viapoint=0.0 if leg.axis_limit else weight,
        no_inner_iterations=inner,
        no_outer_iterations=outer,
        # Reset the curve settings before the final straight. The shorter
        # horizon is unsuitable for checking the entire bay from its mouth.
        max_global_plan_lookahead_dist=1.10 if backing_curve else 1.60,
        min_turning_radius=0.35 if backing_curve else course.MIN_TURNING_RADIUS,
        weight_kinematics_turning_radius=200.0 if backing_curve else 40.0,
        max_vel_theta=0.30 if backing_curve else 0.60,
        # WP11 -> WP12 needs a finer time grid to initialize in reverse
        # from either side of the nominal approach (see --reverse).
        dt_ref=0.15 if leg.key == "turn" else 0.20,
        xy_goal_tolerance=tolerance * 0.8,
        yaw_goal_tolerance=leg.heading * 0.8,
        include_costmap_obstacles=True,
        free_goal_vel=False,
        allow_init_with_backwards_motion=reverse,
        global_plan_overwrite_orientation=not reverse and leg.key != "exit",
    )


class MoveBase:
    """Requires an exclusive, connected SimpleActionClient and verified TEB writer.

    Uncalibrated routes require a separately confirmed, speed-limited trial.
    The caller owns ROS lifecycle, sensor fusion and restoring TEB settings.
    """

    def __init__(self, client, apply_profile, via=None):
        self.client = client
        self.apply_profile = apply_profile
        self.via = via
        self.permitted = lambda: True
        self.trial = False
        self.sent = False

    def send(self, leg):
        if self.trial:
            if not -0.05 <= leg.speed <= 0.08 or not leg.speed:
                raise RuntimeError("分段试车速度超限")
        elif not course.CALIBRATED:
            raise RuntimeError("静态版坐标尚未标定，禁止发送实车目标")
        if self.sent:
            raise RuntimeError("上一目标尚未结束")
        if self.via is None or not self.permitted():
            raise RuntimeError("途经点或控制授权未就绪")
        import rospy
        from move_base_msgs.msg import MoveBaseGoal

        settings = profile(leg)
        if not self.apply_profile(settings, global_profile(leg)):
            raise RuntimeError("未能验证导航参数")
        if not self.permitted():
            raise RuntimeError("控制授权失效")
        self.via.start(leg, settings["max_global_plan_lookahead_dist"])
        goal = build_goal(leg, MoveBaseGoal, rospy.Time.now())
        if not self.permitted():
            self.via.clear()
            raise RuntimeError("控制授权失效")
        self.sent = True
        self.client.send_goal(goal)

    def result(self):
        if not self.sent:
            return "CANCELLED"
        state = STATES.get(self.client.get_state(), "LOST")
        if state == "ACTIVE":
            self.via.refresh()
        else:
            self.sent = state == "LOST"  # Keep cancellation available on lost goals.
            self.via.clear()
        return state

    def cancel(self):
        try:
            if self.sent:
                self.client.cancel_goal()
        finally:
            if self.via is not None:
                self.via.clear()

    def close(self):
        if self.via is not None:
            self.via.close()
