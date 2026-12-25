"""Interactive desktop RViz on the local, private ROS graph."""

import json
import time
import yaml

import rospy
from std_msgs.msg import String
from PyQt5.QtWidgets import QApplication, QLabel
from PyQt5.QtCore import QTimer
from rviz import bindings as rviz

latest = None
unstable_until = 0.0


def on_frame(msg):
    global latest
    latest = json.loads(msg.data)


def update_status():
    global unstable_until
    if latest is None:
        return
    stamp, profile, source = latest
    age = max(0.0, time.monotonic() - stamp)
    if age > 0.75:
        unstable_until = time.monotonic() + 1.4
    if age > 2:
        label, color = "FROZEN - LAST SCAN", "#b73448"
    elif time.monotonic() < unstable_until:
        label, color = "IRREGULAR", "#ad5c14"
    else:
        label, color = "LIVE", "#14816d"
    status.setText(
        f"  {label}   |   {profile.upper()}   |   Scan age {age:.2f} s   |   {source or 'No map pose'}   |   Read only"
    )
    status.setStyleSheet(f"background:{color};color:white;font-weight:bold;padding:5px")


def fit(*_):
    frame.setGeometry(app.primaryScreen().geometry())


app = QApplication([])
frame = rviz.VisualizationFrame()
frame.setSplashPath("")
frame.initialize()
with open("/renderer/cockpit.rviz") as file:
    options = yaml.safe_load(file)
options["Panels"] = [{"Class": "rviz/Displays", "Name": "Displays"}]
options["Visualization Manager"]["Tools"] = [
    {"Class": "rviz/MoveCamera"},
    {"Class": "rviz/Select"},
    {"Class": "rviz/FocusCamera"},
]
with open("/tmp/native.rviz", "w") as file:
    yaml.safe_dump(options, file)
config = rviz.Config()
rviz.YamlConfigReader().readFile(config, "/tmp/native.rviz")
frame.load(config)
frame.setMenuBar(None)
frame.show()
fit()
app.primaryScreen().geometryChanged.connect(fit)
status = QLabel("  Scorpio RViz  |  Waiting for scan  |  Read only")
frame.statusBar().addPermanentWidget(status, 1)
rospy.init_node("scorpio_desktop", disable_signals=True)
sub = rospy.Subscriber("/view/timing", String, on_frame, queue_size=1)
timer = QTimer()
timer.timeout.connect(update_status)
timer.start(100)
app.exec_()
