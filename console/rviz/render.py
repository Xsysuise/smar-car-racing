"""Mirror ROS wire messages onto the local, network-isolated ROS master."""

import json
import struct
import sys
import xml.etree.ElementTree as ET

import rospy
from localization import Localization
from nav_msgs.msg import OccupancyGrid
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def validate_robot(xml):
    # Do not allow the parameter server to send RViz arbitrary resource URLs.
    root = ET.fromstring(xml)
    for element in root.iter():
        path = element.get("filename")
        if path and (
            not path.startswith(
                (
                    "package://scorpio_description/meshes/",
                    "package://ydlidar_g2/meshes/",
                )
            )
            or ".." in path
            or "%" in path
        ):
            return False
    return root.tag == "robot"


def mirror():
    rospy.init_node("scorpio_local_mirror", disable_rosout=True)
    topics = {
        b"M": ("/map", OccupancyGrid, True),
        b"S": ("/scan", LaserScan, False),
        b"T": ("/tf", TFMessage, False),
        b"F": ("/tf_static", TFMessage, True),
        b"C": ("/clock", Clock, False),
        b"V": ("/race/view", String, False),
    }
    out = {
        k: rospy.Publisher(t, cls, queue_size=8, latch=latch)
        for k, (t, cls, latch) in topics.items()
    }
    model = rospy.Publisher("/race/model", String, queue_size=1, latch=True)
    maps = Localization(out[b"M"])
    static = {}
    while not rospy.is_shutdown():
        header = sys.stdin.buffer.read(5)
        if len(header) != 5:
            return
        k, n = struct.unpack(">cI", header)
        if n > 32000000:
            raise ValueError("bad message size")
        buf = sys.stdin.buffer.read(n)
        if len(buf) != n:
            return
        if k == b"T" and maps.survey:
            maps.survey.forward(buf)
        if k == b"M":
            maps.on_map(buf)
            continue
        if k == b"L":
            maps.load(json.loads(buf))
            continue
        if k == b"P":
            maps.relocate(json.loads(buf))
            continue
        if k == b"R":
            desc = buf.decode()
            if validate_robot(desc):
                rospy.set_param("/robot_description", desc)
                model.publish("ready")
            continue
        if k == b"C":
            msg = Clock(rospy.Time.from_sec(struct.unpack(">d", buf)[0]))
        elif k == b"V":
            msg = String(buf.decode())
        elif k == b"F":
            for t in TFMessage().deserialize(buf).transforms:
                static[t.child_frame_id] = t
            msg = TFMessage(list(static.values()))
        elif k in topics:
            # Preserve frame IDs, timestamps, intensities, map origin and unknown cells.
            msg = rospy.AnyMsg()
            msg._buff = buf
        else:
            continue
        out[k].publish(msg)


if __name__ == "__main__":
    mirror()
