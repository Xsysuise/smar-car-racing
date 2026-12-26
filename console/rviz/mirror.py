"""Read-only car end of the native RViz mirror. Sent on SSH stdin, no installation."""

import os
import sys
import struct
import threading
import time
from pathlib import Path

# ROS or shell diagnostics must never be part of a ROS payload.
stream = os.fdopen(os.dup(1), "wb")
os.dup2(2, 1)
lock = threading.Lock()


def send(channel, raw):
    with lock:
        stream.write(struct.pack(">cI", channel, len(raw)))
        stream.write(raw)
        stream.flush()


def main():
    port = {"team": 11321, "shared": 11311}[sys.argv[1]]
    home = Path.home() / "xsysuise_racing/run/view"
    os.environ.update(
        ROS_MASTER_URI=f"http://127.0.0.1:{port}",
        ROS_HOSTNAME="127.0.0.1",
        ROS_HOME=str(home),
        ROS_LOG_DIR=str(home / "log"),
    )
    for key in ("ROS_IP", "ROS_NAMESPACE"):
        os.environ.pop(key, None)
    import rospy

    rospy.init_node(
        "scorpio_rviz_mirror",
        anonymous=True,
        disable_rosout=True,
        log_level=rospy.ERROR,
    )
    topics = [
        ("/map", b"M", "nav_msgs/OccupancyGrid"),
        ("/scan", b"S", "sensor_msgs/LaserScan"),
        ("/tf", b"T", "tf2_msgs/TFMessage"),
        ("/tf_static", b"F", "tf2_msgs/TFMessage"),
    ]

    def relay(msg, spec):
        channel, kind = spec
        if msg._connection_header.get("type") == kind and len(msg._buff) < 32000000:
            send(channel, msg._buff)

    description = ""
    subs = [
        rospy.Subscriber(
            t, rospy.AnyMsg, relay, (c, k), queue_size=4, buff_size=4 * 1024 * 1024
        )
        for t, c, k in topics
    ]
    tick = 0
    while not rospy.is_shutdown():
        if tick % 100 == 0:
            robot = rospy.get_param("/robot_description", "")
            if robot and robot != description:
                send(b"R", robot.encode())
                description = robot
        send(b"C", struct.pack(">d", rospy.get_time()))
        tick += 1
        time.sleep(0.05)
    del subs


if __name__ == "__main__":
    main()
