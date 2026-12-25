"""Private Noetic container. stdin = view snapshots, stdout = framed JPEGs."""

import os
import sys
import time
import math
import threading
import json

# Keep any ROS/Qt/Ogre diagnostics out of the frame pipe.
output = os.fdopen(os.dup(1), "wb")
os.dup2(2, 1)
import rospy
import tf2_ros
from geometry_msgs.msg import Point, TransformStamped
from visualization_msgs.msg import Marker, MarkerArray
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from PyQt5.QtCore import QByteArray, QBuffer, QIODevice
from PyQt5.QtWidgets import QApplication, QToolBar
from rviz import bindings as rviz

latest = None


def read():
    global latest
    for line in sys.stdin:
        latest = json.loads(line)
    os._exit(0)


def marker(key, kind, color, width, points, z=0):
    m = Marker()
    m.header.frame_id = "view"
    m.id, m.type, m.pose.orientation.w = key, kind, 1
    m.color.r, m.color.g, m.color.b, m.color.a = color
    m.scale.x = m.scale.y = m.scale.z = width
    m.points = [Point(x, y, z) for x, y in points]
    if not m.points:
        m.action = Marker.DELETE
    return m


def guides():
    result = []
    for i in range(1, 7):
        points = [
            (i * math.cos(j * math.pi / 128), i * math.sin(j * math.pi / 128))
            for j in range(257)
        ]
        result.append(
            marker(i, Marker.LINE_STRIP, (0.20, 0.39, 0.48, 0.65), 0.012, points)
        )
    result.append(
        marker(
            7,
            Marker.LINE_LIST,
            (0.23, 0.52, 0.59, 0.7),
            0.012,
            [(-9, 0), (9, 0), (0, -9), (0, 9)],
        )
    )
    result.append(
        marker(
            8,
            Marker.LINE_STRIP,
            (1, 0.73, 0.33, 1),
            0.025,
            [
                (-0.15, -0.30),
                (0.15, -0.30),
                (0.15, 0.30),
                (-0.15, 0.30),
                (-0.15, -0.30),
            ],
            0.1,
        )
    )
    result.append(
        marker(
            9,
            Marker.TRIANGLE_LIST,
            (1, 0.71, 0.26, 1),
            1,
            [(0, 0.19), (-0.1, -0.12), (0, -0.05), (0, 0.19), (0, -0.05), (0.1, -0.12)],
            0.11,
        )
    )
    result.append(
        marker(
            10,
            Marker.LINE_STRIP,
            (1, 0.73, 0.33, 1),
            0.025,
            [(-0.08, 0.39), (0, 0.48), (0.08, 0.39)],
            0.1,
        )
    )
    return result


def publish(data):
    scan = data["scan"]
    mount = scan["mount"]
    x, y, yaw = mount or (0, 0, 0)
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id = "view", "laser"
    t.header.stamp = rospy.Time.now()
    t.transform.translation.x, t.transform.translation.y = -y, x
    angle = yaw / 2 + math.pi / 4
    t.transform.rotation.z, t.transform.rotation.w = math.sin(angle), math.cos(angle)
    tf.sendTransform(t)
    msg = LaserScan()
    msg.header.frame_id = "laser"
    msg.header.stamp = t.header.stamp
    msg.angle_min, msg.angle_increment = scan["angle"], scan["step"]
    msg.angle_max = msg.angle_min + (len(scan["mm"]) - 1) * msg.angle_increment
    msg.range_min, msg.range_max = 0.001, 100.0
    msg.ranges = [r / 1000.0 if r else math.inf for r in scan["mm"]]
    laser.publish(msg)
    timing.publish(
        String(data=json.dumps([data["time"], data["profile"], data["source"]]))
    )
    walls = data["walls"] if mount else []
    track.publish(
        MarkerArray(
            (base if mount else rings)
            + [
                marker(
                    15, Marker.CUBE_LIST, (0.35, 0.62, 0.92, 0.74), 0.048, walls, -0.08
                ),
                marker(
                    16,
                    Marker.LINE_STRIP,
                    (0.35, 0.62, 0.92, 0.7),
                    0.022,
                    data["trail"] if mount else [],
                    -0.04,
                ),
            ]
            + (
                []
                if mount
                else [
                    marker(i, Marker.LINE_STRIP, (0, 0, 0, 0), 0.01, [])
                    for i in (8, 9, 10)
                ]
            )
        )
    )


if __name__ == "__main__":
    threading.Thread(target=read, daemon=True).start()
    app = QApplication([])
    frame = rviz.VisualizationFrame()
    frame.setSplashPath("")
    frame.initialize()
    config = rviz.Config()
    rviz.YamlConfigReader().readFile(config, "/renderer/cockpit.rviz")
    frame.load(config)
    frame.setMenuBar(None)
    frame.setStatusBar(None)
    frame.setHideButtonVisibility(False)
    for bar in frame.findChildren(QToolBar):
        bar.hide()
    frame.setGeometry(0, 0, 1120, 660)
    frame.show()
    frame.statusBar().hide()
    frame.setGeometry(0, 0, 1120, 638)
    rospy.init_node("view_pipe", disable_signals=True)
    tf = tf2_ros.StaticTransformBroadcaster()
    laser = rospy.Publisher("/view/scan", LaserScan, queue_size=1, latch=True)
    timing = rospy.Publisher("/view/timing", String, queue_size=1, latch=True)
    track = rospy.Publisher("/view/track", MarkerArray, queue_size=1, latch=True)
    base = guides()
    rings = base[:7]
    sent = captured = None
    due = 0
    while not rospy.is_shutdown():
        app.processEvents()
        now = time.monotonic()
        if sent is not None and now >= due and sent is not captured:
            jpg = QByteArray()
            buf = QBuffer(jpg)
            buf.open(QIODevice.WriteOnly)
            app.primaryScreen().grabWindow(0, 0, 0, 1120, 638).save(buf, "JPEG", 90)
            output.write(("%d %d\n" % (sent["id"], len(jpg))).encode())
            output.write(jpg.data())
            output.flush()
            captured = sent
        if latest and sent is captured and sent is not latest:
            captured = None
            sent = latest
            publish(sent)
            due = now + 0.145
        time.sleep(0.006)
