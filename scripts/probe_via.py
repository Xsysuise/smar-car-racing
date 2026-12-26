"""One fixed pose in verify_via.sh. Verify the optimizer's own ViaPoints marker."""

import hashlib
import math
import os
import time

from probe_teb import check_isolation, scan_ranges


def main():
    check_isolation()
    import actionlib
    import rosgraph
    import rospy
    import tf2_ros
    from dynamic_reconfigure.client import Client
    from geometry_msgs.msg import TransformStamped, Twist
    from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from sensor_msgs.msg import LaserScan
    from visualization_msgs.msg import Marker

    from competition.course import MIN_TURNING_RADIUS, Pose, course
    from competition.move_base import build_goal, global_profile, profile
    from competition.via import TOPIC, RosViaPoints

    while not rosgraph.is_master_online():
        time.sleep(0.1)
    rospy.init_node("via_fixture", disable_rosout=True)
    fixture = os.environ["RACE_PROBE"]
    bay, key, *offset = fixture.split("_")
    leg = next(item for item in course(bay) if item.key == key)
    start = leg.start
    if key == "entry" and offset:
        from competition.mission import route
        leg = next(item for item in route(bay, trial=True) if item.key == key)
        start = {
            "load": Pose(.93162, 3.24659, -1.5242),
            "bend": Pose(.7592, 1.86143, -1.80153),
            "inside": Pose(.72413, 1.72438, -1.81828),
            "exit": Pose(.1934, .75261, -2.49257),
        }[offset[0]]
    elif offset:
        assert key == "turn" and len(offset) == 1
        sign = {"left": 1, "right": -1}[offset[0]]
        start = Pose(start.x - sign * 0.01 * math.sin(start.yaw),
                     start.y + sign * 0.01 * math.cos(start.yaw),
                     start.yaw + sign * math.radians(1))
    preview = "/xsysuise_racing/preview/cmd_vel"
    teb = "/move_base/TebLocalPlannerROS"

    def check_graph():
        pubs, subs, _ = map(dict, rospy.get_master().getSystemState()[2])
        drive = {"/cmd_vel", "/ackermann_cmd", "/xsysuise_racing/planner/cmd_vel"}
        assert not drive & (pubs.keys() | subs.keys())
        assert pubs.get(preview) == ["/move_base"] and subs.get(preview) == [rospy.get_name()]
        assert pubs.get(TOPIC) == [rospy.get_name()] and subs.get(TOPIC) == ["/move_base"]
        assert subs.get("/move_base/goal") == ["/move_base"]
        assert set(pubs["/move_base/goal"]) == {rospy.get_name(), "/move_base"}
        assert not pubs.get("/xsysuise_racing/unused/simple_goal") and not pubs.get("/tf")
        assert all(pubs.get(t) == [rospy.get_name()] for t in
                   ("/scan", "/odometry/filtered", "/tf_static"))

    def transform(parent, child, x=0, y=0, z=0, yaw=0):
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.header.stamp = rospy.Time.now()
        t = tf.transform
        t.translation.x, t.translation.y, t.translation.z = x, y, z
        t.rotation.z, t.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return tf

    # A non-identity map -> odom on the first curve catches missing conversion.
    dx = 0.5 if key == "load" else 0.0
    local = Pose(start.x - dx, start.y, start.yaw)
    tf = tf2_ros.StaticTransformBroadcaster()
    anchor = transform("map", "odom", x=dx)
    tf.sendTransform([anchor, transform("odom", "base_footprint", **vars(local)),
                      transform("base_footprint", "laser_frame", x=-0.042, z=0.272)])
    grid = rospy.wait_for_message("/map", OccupancyGrid, timeout=5)
    digest = hashlib.sha256(bytes(v & 255 for v in grid.data)).hexdigest()
    assert digest == "7a9d66baec89a928064c71ec849630146915b070a9d495dfda43e83d91f91144"
    scan = LaserScan()
    scan.header.frame_id = "laser_frame"
    scan.angle_min, scan.angle_increment = -math.pi, 2 * math.pi / 720
    scan.angle_max = math.pi - scan.angle_increment
    scan.range_min, scan.range_max = 0.1, 8.0
    scan.ranges = list(scan_ranges(grid, vars(start), 720))
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = "odom", "base_footprint"
    odom.pose.pose.position.x, odom.pose.pose.position.y = local.x, local.y
    odom.pose.pose.orientation = transform("odom", "base_footprint", **vars(local)).transform.rotation
    lidar = rospy.Publisher("/scan", LaserScan, queue_size=1)
    encoder = rospy.Publisher("/odometry/filtered", Odometry, queue_size=1)
    buffer = tf2_ros.Buffer(rospy.Duration(4))
    buffer.set_transform_static(anchor, "fixture")

    def publish(_):
        scan.header.stamp = odom.header.stamp = rospy.Time.now()
        buffer.set_transform(transform("odom", "base_footprint", **vars(local)), "fixture")
        lidar.publish(scan)
        encoder.publish(odom)

    timer = rospy.Timer(rospy.Duration(0.08), publish)
    action = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
    assert action.wait_for_server(rospy.Duration(8)), "move_base unavailable"
    cfg = profile(leg)
    for name, settings in ((teb, cfg),
                           ("/move_base/GlobalPlanner", global_profile(leg)),
                           ("/move_base/GlobalPlannerGrid", global_profile(leg))):
        actual = Client(name, timeout=2).update_configuration(settings.copy())
        assert all(actual[k] == v for k, v in settings.items()), settings
    assert cfg["include_costmap_obstacles"] and cfg["via_points_ordered"]
    assert cfg["global_plan_viapoint_sep"] < 0
    assert (cfg["weight_viapoint"] > 0) == (not leg.axis_limit)
    hints = RosViaPoints(buffer)
    plans, commands, markers = [], [], []
    rospy.Subscriber(teb + "/local_plan", Path, plans.append)
    rospy.Subscriber(teb + "/teb_markers", Marker, markers.append)
    rospy.Subscriber(preview, Twist, commands.append)
    time.sleep(0.7)
    check_graph()
    assert lidar.get_num_connections() and encoder.get_num_connections()
    hints.start(leg, cfg["max_global_plan_lookahead_dist"])
    expected = () if leg.axis_limit else hints.window.ahead(start)
    assert bool(expected) == (not leg.axis_limit)
    action.send_goal(build_goal(leg, MoveBaseGoal, rospy.Time.now()))
    try:
        for _ in range(16 if key == "entry" and offset else 8):
            time.sleep(0.105)
            hints.refresh()
        check_graph()
        assert action.get_state() == 1, (fixture, action.get_goal_status_text())
    finally:
        action.cancel_goal()
        hints.clear()
        action.wait_for_result(rospy.Duration(1))
        hints.close()
        timer.shutdown()

    assert len(plans) >= 3 and all(p.header.frame_id == "odom" and p.poses for p in plans)
    # This is the optimizer's echo, independent of our outgoing Path messages.
    echoed = [m for m in markers if m.ns == "ViaPoints" and m.points]
    assert bool(echoed) == bool(expected), (fixture, len(echoed), len(expected))
    for m in echoed:
        assert m.header.frame_id == "odom" and len(m.points) == len(expected)
        assert all(math.hypot(a.x + dx - b.x, a.y - b.y) < 1e-5
                   for a, b in zip(m.points, expected)), fixture
    speeds = [c.linear.x for c in commands if c.linear.x]
    direction = -1 if leg.speed < 0 else 1
    assert len(speeds) >= 3 and all(0 < v * direction <= abs(leg.speed) + 1e-6
                                    for v in speeds), (fixture, speeds)
    if leg.axis_limit:
        c, s = math.cos(leg.target.yaw), math.sin(leg.target.yaw)
        poses = [p.pose.position for plan in plans for p in plan.poses]
        drift = max(abs((p.x + dx - leg.target.x) * s - (p.y - leg.target.y) * c) for p in poses)
        assert drift <= leg.axis_limit + 1e-6, (fixture, drift)
        summary = f"max lateral offset {drift:.4f} m"
    else:
        radius = min((abs(c.linear.x / c.angular.z) for c in commands if c.angular.z),
                     default=math.inf)
        assert radius >= MIN_TURNING_RADIUS, (fixture, radius)
        summary = f"min radius {radius:.3f} m"
    print(f"{fixture} plans={len(plans)} via={len(expected)} {summary} "
          f"preview {min(speeds):+.4f} to {max(speeds):+.4f} m/s")


if __name__ == "__main__":
    main()
