"""Bounded, stationary AMCL requests on the team's vehicle. Never drive to localize."""

import math
import threading
import time

from competition import course
from .navigation import GRID, at_start, stopped
from .view import ready


class Amcl:
    """A publisher exists only for the single seed, never while navigating."""

    def __init__(self, reader):
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from std_srvs.srv import Empty

        self.reader = reader
        self.ros = reader.ros
        self.message = PoseWithCovarianceStamped
        self.update = self.ros.ServiceProxy("/request_nomotion_update", Empty)

    def check(self):
        code, _, graph = self.ros.get_master().getSystemState()
        pubs, subs, services = map(dict, graph)
        if (code != 1 or set(pubs.get("/initialpose", ())) - {self.ros.get_name()}
                or set(subs.get("/initialpose", ())) != {"/amcl"}
                or set(pubs.get("/amcl_pose", ())) != {"/amcl"}
                or set(services.get("/request_nomotion_update", ())) != {"/amcl"}
                or set(pubs.get("/map", ())) != {"/map_server"}
                or any(len(pubs.get(t, ())) != 1 for t in ("/odometry/filtered", "/scan"))):
            raise ValueError("车端定位节点或传感器来源不唯一")

    def seed(self, pose, commit):
        self.check()
        pub = self.ros.Publisher("/initialpose", self.message, queue_size=1, latch=False)
        try:
            until = time.monotonic() + 0.6
            while pub.get_num_connections() != 1 and time.monotonic() < until:
                time.sleep(0.02)
            self.check()
            if pub.get_num_connections() != 1:
                raise ValueError("AMCL 未连接到初始位姿")
            msg = self.message()
            msg.header.frame_id = "map"
            p = msg.pose.pose
            p.position.x, p.position.y, yaw = pose
            p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            msg.pose.covariance[0] = msg.pose.covariance[7] = 0.12**2
            msg.pose.covariance[35] = 0.14**2

            def publish():
                msg.header.stamp = self.ros.Time.now()
                pub.publish(msg)
                return msg.header.stamp.to_sec()

            stamp = commit(publish)
            time.sleep(0.06)
            return stamp
        finally:
            pub.unregister()


class Relocation:
    """One attempt. A later stop/manual command invalidates even a pending ROS call."""

    def __init__(self, reader, amcl, matcher, clock=time.monotonic):
        self.reader, self.amcl, self.matcher, self.clock = reader, amcl, matcher, clock
        self.lock = threading.RLock()
        self.generation = 0
        self.result = dict(state="IDLE", detail="等待定位请求")
        self.deadline = 0
        self.worker = None

    def cancel(self, reason="已取消车端定位"):
        with self.lock:
            self.generation += 1
            if self.result["state"] in ("WAITING", "MATCHING", "READY"):
                self.result = dict(self.result, state="FAILED", detail=reason)

    def consume(self):
        with self.lock:
            self.cancel()
            self.result = dict(state="IDLE", detail="本轮起点已确认")

    def status(self):
        with self.lock:
            if self.result["state"] in ("WAITING", "MATCHING", "READY") and self.clock() >= self.deadline:
                self.cancel("定位超时或已过期，请重新定位")
            return self.result.copy()

    def begin(self, purpose):
        with self.lock:
            if self.matcher is None:
                self.result = dict(state="FAILED", purpose=purpose, detail="车端地图原件校验失败")
                return "拒绝定位，车端地图原件校验失败"
            if self.worker and self.worker.is_alive():
                return "拒绝重复定位，请等待当前请求结束"
            self.generation += 1
            self.deadline = self.clock() + 12
            self.result = dict(state="WAITING", purpose=purpose, detail="等待车端确认停稳")
            self.worker = threading.Thread(
                target=self._work, args=(self.generation, purpose), daemon=True, name="race-amcl"
            )
            self.worker.start()
            return "已请求车端重定位"

    def _valid(self, generation):
        return generation == self.generation and self.clock() < self.deadline

    def _still(self, frame):
        r = self.reader
        return (not r.run.busy and not r.run.unconfirmed and r.planner_idle
                and 0 <= self.clock() - r.last_status <= 0.5
                and frame.get("grid") == GRID and ready(frame)
                and frame["odom_age"] <= 0.25 and stopped(frame))

    def launch_issue(self, frame):
        if self.matcher is None:
            return "车端地图原件校验失败"
        result = self.status()
        if result["state"] != "READY" or result["purpose"] != "start":
            return "请先完成车端起点定位"
        if (not self._still(frame) or not at_start(frame.get("mapped"))
                or frame.get("localization_issue") or frame["pose_age"] > 0.5
                or frame["amcl_age"] > 2.0
                or self.matcher.score(frame["mapped"], frame["scan"]) < 0.55):
            return "起点匹配已失效，请重新定位"
        return ""

    def _work(self, generation, purpose):
        try:
            self._match(generation, purpose)
        except Exception as exc:
            with self.lock:
                if generation == self.generation:
                    self.cancel(str(exc) if isinstance(exc, ValueError) else "车端 AMCL 服务异常")

    def _match(self, generation, purpose):
        since = None
        r = self.reader
        while self._valid(generation):
            frame = r.snapshot()
            if r.run.unconfirmed:
                raise ValueError("停车未确认，禁止重定位")
            if not self._still(frame):
                since = None
            elif since is None:
                since = self.clock()
            elif self.clock() - since >= 0.3:
                break
            time.sleep(0.06)
        else:
            raise ValueError("未获得有效地图、扫描、里程计和停稳回执")
        if purpose == "start":
            seed = (course.START.x, course.START.y, course.START.yaw)
        else:
            seed = frame["mapped"]
            if not seed or frame["pose_age"] > 0.5:
                raise ValueError("当前位置不可用，未写入起点")

        def commit(publish):
            with self.lock:
                if not self._valid(generation) or not self._still(r.snapshot()):
                    raise ValueError("定位条件已变化")
                self.result.update(state="MATCHING", detail="正在核对激光、地图和 AMCL")
                return publish()

        stamp = self.amcl.seed(seed, commit)
        hits = 0
        last_seq = -1
        while self._valid(generation):
            self.amcl.update()
            time.sleep(0.16)
            frame = r.snapshot()
            if not self._still(frame):
                raise ValueError("车辆状态或扫描已变化，定位中止")
            a, scan = r.amcl, r.last_scan
            if not a or not scan or not a[2] or a[0].stamp.to_sec() <= stamp:
                continue
            if frame["scan"]["seq"] == last_seq or abs(
                a[0].stamp.to_sec() - scan[0].stamp.to_sec()
            ) > 0.25:
                continue
            stamp, last_seq = a[0].stamp.to_sec(), frame["scan"]["seq"]
            estimate, prior = course.Pose(*a[2]), course.Pose(*seed)
            score = self.matcher.score(a[2], frame["scan"])
            ok = (not frame["localization_issue"] and score >= 0.55
                  and estimate.distance(prior) <= 0.55 and estimate.error(prior) <= 0.55
                  and (purpose != "start" or at_start(a[2])))
            hits = hits + 1 if ok else 0
            if hits >= 3:
                self.amcl.check()
            with self.lock:
                if not self._valid(generation):
                    return
                self.result.update(score=round(score, 3), matches=hits)
                if hits >= 3:
                    self.deadline = self.clock() + 15
                    self.result.update(state="READY", detail="车端已连续三帧匹配")
                    break
        # Keep a short confirmation window while stationary, then stop all requests.
        while purpose == "start" and self._valid(generation):
            time.sleep(0.2)
            if not self._valid(generation):
                return
            frame = r.snapshot()
            if not self._still(frame) or not at_start(frame.get("mapped")):
                raise ValueError("已离开起点或停车条件失效")
            if frame["amcl_age"] >= 0.85:
                self.amcl.update()
