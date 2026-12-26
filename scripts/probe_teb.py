"""Fixed-pose TEB smoke test, run only by verify_race_stack.sh --local."""

import hashlib
import json
import math
import os
import socket
import time


def check_isolation():
    # Reject a host, a networked container, a different ROS master or hardware
    # passthrough before importing ROS or registering even a sensor publisher.
    devices = set("core fd full mqueue null ptmx pts random shm stderr stdin stdout tty urandom zero".split())
    if (not __debug__ or not os.path.isfile("/.dockerenv") or __file__ != "/probe_teb.py"
            or socket.if_nameindex() != [(1, "lo")] or set(os.listdir("/dev")) - devices
            or os.environ.get("ROS_MASTER_URI") != "http://127.0.0.1:11321"
            or os.environ.get("ROS_HOSTNAME") != "127.0.0.1"):
        raise SystemExit("Refusing TEB probe outside the isolated, device-free test container")


def scan_ranges(grid, start, count):
    """Raycast the supplied occupancy map at the team's provisional laser offset."""
    m = grid.info
    x = start["x"] - 0.042 * math.cos(start["yaw"]) - m.origin.position.x
    y = start["y"] - 0.042 * math.sin(start["yaw"]) - m.origin.position.y
    for beam in range(count):
        angle = start["yaw"] - math.pi + beam * 2 * math.pi / count
        dx, dy = math.cos(angle), math.sin(angle)
        hit = 0.0
        for step in range(10, 800):
            d = step * 0.01
            u = math.floor((x + d * dx) / m.resolution)
            v = math.floor((y + d * dy) / m.resolution)
            if not (0 <= u < m.width and 0 <= v < m.height):
                break
            if grid.data[v * m.width + u] > 0:
                hit = d
                break
        yield hit


def main():
    check_isolation()
    import actionlib
    import rospy
    import tf2_ros
    from dynamic_reconfigure.client import Client
    from geometry_msgs.msg import TransformStamped, Twist
    from move_base_msgs.msg import MoveBaseAction, MoveBaseGoal
    from nav_msgs.msg import OccupancyGrid, Odometry, Path
    from sensor_msgs.msg import LaserScan

    fixture = os.environ["RACE_PROBE"]
    bay, key, *offset = fixture.split("_")
    assert bay in ("A", "B") and key in ("cross", "inner", "gate", "turn", "align", "park", "exit")
    routes = json.loads(os.environ["RACE_ROUTES"])
    legs = routes["legs"][bay]
    index = next(i for i, leg in enumerate(legs) if leg[0] == key)
    start = dict(legs[index - 1][1])
    if offset:
        assert key == "turn" and len(offset) == 1
        sign = {"left": 1, "right": -1}[offset[0]]
        start["x"] -= sign * 0.01 * math.sin(start["yaw"])
        start["y"] += sign * 0.01 * math.cos(start["yaw"])
        start["yaw"] += sign * math.radians(1)
    _, goal, limit, profile, global_profile = legs[index]
    preview = "/xsysuise_racing/preview/cmd_vel"
    teb = "/move_base/TebLocalPlannerROS"
    rospy.init_node("teb_fixture", disable_rosout=True)

    def check_graph():
        pubs, subs, _ = map(dict, rospy.get_master().getSystemState()[2])
        assert not {"/cmd_vel", "/ackermann_cmd"} & (pubs.keys() | subs.keys())
        assert pubs.get(preview) == ["/move_base"] and subs.get(preview) == ["/teb_fixture"]
        assert subs.get("/move_base/goal") == ["/move_base"]
        # move_base internally forwards its (remapped and unused) simple goal.
        assert set(pubs["/move_base/goal"]) == {"/teb_fixture", "/move_base"}
        assert not pubs.get("/xsysuise_racing/unused/simple_goal")
        assert all(pubs.get(topic) == ["/teb_fixture"]
                   for topic in ("/scan", "/odometry/filtered", "/tf_static"))
        assert not pubs.get("/tf")

    def transform(parent, child, x=0, y=0, z=0, yaw=0):
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id = parent, child
        tf.header.stamp = rospy.Time.now()
        t = tf.transform
        t.translation.x, t.translation.y, t.translation.z = x, y, z
        t.rotation.z, t.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return tf

    tf = tf2_ros.StaticTransformBroadcaster()
    tf.sendTransform([transform("map", "odom"), transform("odom", "base_footprint", **start),
                      transform("base_footprint", "laser_frame", x=-0.042, z=0.272)])
    grid = rospy.wait_for_message("/map", OccupancyGrid, timeout=5)
    digest = hashlib.sha256(bytes(v & 255 for v in grid.data)).hexdigest()
    assert digest == "7a9d66baec89a928064c71ec849630146915b070a9d495dfda43e83d91f91144"
    scan = LaserScan()
    scan.header.frame_id = "laser_frame"
    scan.angle_min, scan.angle_increment = -math.pi, 2 * math.pi / 720
    scan.angle_max = math.pi - scan.angle_increment
    scan.range_min, scan.range_max = 0.1, 8.0
    scan.ranges = list(scan_ranges(grid, start, 720))
    odom = Odometry()
    odom.header.frame_id, odom.child_frame_id = "odom", "base_footprint"
    odom.pose.pose.position.x, odom.pose.pose.position.y = start["x"], start["y"]
    odom.pose.pose.orientation = transform("odom", "base_footprint", **start).transform.rotation
    lidar = rospy.Publisher("/scan", LaserScan, queue_size=1)
    encoder = rospy.Publisher("/odometry/filtered", Odometry, queue_size=1)

    def publish(_):
        scan.header.stamp = odom.header.stamp = rospy.Time.now()
        lidar.publish(scan)
        encoder.publish(odom)

    timer = rospy.Timer(rospy.Duration(0.08), publish)
    action = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
    assert action.wait_for_server(rospy.Duration(8)), "move_base unavailable"
    for name, settings in ((teb, profile),
                           ("/move_base/GlobalPlanner", global_profile),
                           ("/move_base/GlobalPlannerGrid", global_profile)):
        client = Client(name, timeout=2)
        actual = client.update_configuration(settings.copy())
        assert all(actual[k] == v for k, v in settings.items()), settings
    assert profile["include_costmap_obstacles"]
    straight = key in ("cross", "park", "exit")
    assert (limit > 0) == straight
    backwards = key not in ("cross", "exit")
    assert profile["allow_init_with_backwards_motion"] == backwards
    plans, commands = [], []
    rospy.Subscriber(teb + "/local_plan", Path, plans.append)
    rospy.Subscriber(preview, Twist, commands.append)
    time.sleep(0.7)
    check_graph()
    assert lidar.get_num_connections() and encoder.get_num_connections()
    request = MoveBaseGoal()
    request.target_pose.header.frame_id = "map"
    request.target_pose.header.stamp = rospy.Time.now()
    request.target_pose.pose.position.x, request.target_pose.pose.position.y = goal["x"], goal["y"]
    request.target_pose.pose.orientation = transform("map", "goal", **goal).transform.rotation
    action.send_goal(request)
    try:
        time.sleep(0.85)
        check_graph()
        assert action.get_state() == 1, (bay, key, action.get_goal_status_text())
    finally:
        action.cancel_goal()
        action.wait_for_result(rospy.Duration(1))
        timer.shutdown()

    # map -> odom is identity, so either frame gives the same lateral distance.
    assert len(plans) >= 3 and all(p.header.frame_id in ("map", "odom") and p.poses for p in plans)
    c, s = math.cos(goal["yaw"]), math.sin(goal["yaw"])
    offsets = [abs((p.pose.position.x - goal["x"]) * s - (p.pose.position.y - goal["y"]) * c)
               for plan in plans for p in plan.poses]
    direction = -1 if backwards else 1
    cap = profile["max_vel_x_backwards" if direction < 0 else "max_vel_x"]
    speeds = [cmd.linear.x for cmd in commands if cmd.linear.x != 0]
    assert len(speeds) >= 3 and all(0 < v * direction <= cap + 1e-6 for v in speeds), (bay, key, speeds)
    if not straight:
        # TEB turning radius is a soft cost. Reject a preview that actually
        # requests a tighter arc than the chassis model can follow.
        moving = [cmd for cmd in commands if cmd.angular.z]
        radius = min((abs(c.linear.x / c.angular.z) for c in moving), default=math.inf)
        assert radius >= routes["radius"], (bay, key, radius)
        print(f"{fixture}: {len(plans)} fixed-pose reverse plans, min radius {radius:.3f} m, preview "
              f"{min(speeds):+.4f} to {max(speeds):+.4f} m/s")
        return
    print(f"{bay} {key}: {len(plans)} fixed-pose TEB plans, peak lateral offset "
          f"{max(offsets):.4f}/{limit:.3f} m, preview {min(speeds):+.4f} to {max(speeds):+.4f} m/s")
    assert all(d <= limit + 1e-6 for d in offsets), (bay, key, max(offsets), limit)


if __name__ == "__main__":
    main()
