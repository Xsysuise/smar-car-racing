"""Private GMapping worker. Each run has its own TF topic and map publisher."""

import json
import signal
import subprocess
from pathlib import Path


def snapshot(path, grid):
    info = grid.info
    w, h = info.width, info.height
    if not (2 <= w <= 4096 and 2 <= h <= 4096 and w * h == len(grid.data) <= 4194200):
        raise ValueError("地图尺寸超限")
    p = info.origin.position
    pixels = bytes(
        205 if v < 0 else 0 if v >= 65 else 254 if v <= 19 else 205 for v in grid.data
    )
    if 254 not in pixels or 0 not in pixels:
        raise ValueError("等待激光观测到空闲区域和障碍物")
    meta = dict(
        image="map.pgm",
        resolution=round(info.resolution, 7),
        origin=[p.x, p.y, 0.0],
        negate=0,
        occupied_thresh=0.65,
        free_thresh=0.196,
    )
    tmp = path.with_suffix(".tmp")
    with tmp.open("wb") as stream:
        stream.write(
            (json.dumps(meta, allow_nan=False) + f"\nP5\n{w} {h}\n255\n").encode()
        )
        for row in range(h - 1, -1, -1):
            stream.write(pixels[row * w : (row + 1) * w])
    tmp.replace(path)


class Survey:
    def __init__(self, owner, session):
        import rospy
        from nav_msgs.msg import OccupancyGrid
        from tf2_msgs.msg import TFMessage

        self.owner = owner
        self.path = Path("/maps") / ("." + session + ".grid")
        self.count = 0
        self.error = ""
        self.tf = None
        self.child = None
        # Never silently replace the last good grid after a renderer restart.
        if self.path.exists():
            self.error = "建图连接已重启，请保存中断前的地图"
            return
        base = "/race/survey_" + session
        self.tf = rospy.Publisher(base + "/tf", TFMessage, queue_size=50)
        self.subs = [
            rospy.Subscriber(base + "/tf", TFMessage, self.transform, queue_size=50),
            rospy.Subscriber(base + "/grid", OccupancyGrid, self.update, queue_size=1),
        ]
        try:
            self.child = subprocess.Popen(
                [
                    "/opt/ros/noetic/lib/gmapping/slam_gmapping",
                    "__name:=race_survey",
                    "_map_frame:=survey",
                    "_odom_frame:=odom",
                    "_base_frame:=base_footprint",
                    "_delta:=0.05",
                    "_xmin:=-10.0",
                    "_ymin:=-10.0",
                    "_xmax:=10.0",
                    "_ymax:=10.0",
                    "_maxRange:=8.0",
                    "_maxUrange:=7.5",
                    "_map_update_interval:=0.7",
                    "_linearUpdate:=0.08",
                    "_angularUpdate:=0.08",
                    "_temporalUpdate:=1.0",
                    "_particles:=20",
                    "map:=" + base + "/grid",
                    "/tf:=" + base + "/tf",
                    "scan:=/scan",
                ],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
            )
        except OSError:
            self.error = "未找到 GMapping"

    def forward(self, raw):
        if self.tf is not None:
            from tf2_msgs.msg import TFMessage

            msg = TFMessage().deserialize(raw)
            msg.transforms = [
                t
                for t in msg.transforms
                if t.child_frame_id.strip("/") != "odom"
                and t.header.frame_id.strip("/") != "map"
            ]
            if msg.transforms:
                self.tf.publish(msg)

    def transform(self, msg):
        from localization import inverse, xytheta

        for t in msg.transforms:
            if (
                t.header.frame_id.strip("/") == "survey"
                and t.child_frame_id.strip("/") == "odom"
            ):
                with self.owner.lock:
                    if self.owner.survey is self:
                        self.owner.offset = inverse(
                            xytheta(t.transform.translation, t.transform.rotation)
                        )

    def update(self, msg):
        if msg.header.frame_id.strip("/") != "survey":
            return
        try:
            snapshot(self.path, msg)
        except (OSError, ValueError) as error:
            self.error = (
                str(error)
                if isinstance(error, ValueError)
                else "无法写入本机建图工作区"
            )
            return
        with self.owner.lock:
            if self.owner.survey is self:
                self.count += 1
                self.error = ""
                msg.header.frame_id = "local_map"
                self.owner.display.publish(msg)

    def status(self):
        if self.child and self.child.poll() is not None:
            self.error = "建图进程已退出"
        return dict(state="mapping", updates=self.count, note=self.error)

    def close(self):
        if self.child and self.child.poll() is None:
            self.child.send_signal(signal.SIGINT)
            try:
                self.child.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.child.kill()
                self.child.wait()
        if self.tf is not None:
            self.tf.unregister()
            for sub in self.subs:
                sub.unregister()
