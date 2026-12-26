"""Bounded, stationary AMCL requests on the team's vehicle. Never drive to localize."""

import math
import threading
import time

from competition import course
from .navigation import GRID, at_start, stopped
from .quality import MATCH_MIN, MatchWindow
from .view import pose, ready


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
                or (getattr(self.reader, "require_fusion", False) is True and (
                    pubs.get("/fusion/scan") != ["/race_fusion"]
                    or "/amcl" not in subs.get("/fusion/scan", ())))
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
        self.worker = self.refresh_worker = None
        self.window = None
        self.still_since = None
        self.next_update = 0.0
        self.refresh_error = ""

    def _refresh(self, key, generation):
        # XML-RPC and the ROS service may stall. Never call them from the
        # controller or watchdog and never queue another request behind one.
        try:
            self.amcl.check()
            run = self.reader.run
            if (run.busy and run.key == key and not run.revoked
                    and generation == self.generation and self.still_since is not None):
                self.amcl.update()
        except Exception:
            if self.window and self.window.key == key and generation == self.generation:
                self.refresh_error = "车端 AMCL 静止更新服务或定位来源异常"

    def _scan_pose(self, frame, header):
        """Use the historical map pose at the first ray, never a future seed."""
        r = self.reader
        try:
            t = r.tf.lookup_transform("map", "base_footprint", header.stamp)
            return pose(t.transform.translation, t.transform.rotation)
        except (LookupError, RuntimeError, r.tf_error):
            # A scan can arrive just before its odom transform. For nearly
            # simultaneous measurements, tolerate a single control period.
            if abs(frame["pose_age"] - frame["scan_age"]) <= 0.10:
                return frame["mapped"]

    def guard(self, frame):
        """Apply only to a running vehicle mission. Never publish a pose or TF."""
        r, now = self.reader, self.clock()
        run = r.run
        if not run.busy or run.revoked:
            return
        if self.window is None or self.window.key != run.key:
            self.window = MatchWindow(run.key)
            self.still_since = None
            self.next_update = 0.0
            self.refresh_error = ""
        if frame.get("localization_issue"):
            return
        if self.matcher is None or self.refresh_error:
            frame["localization_issue"] = self.refresh_error or "车端地图原件校验失败"
            return
        if not (frame.get("grid") == GRID and ready(frame) and frame.get("mapped")
                and 0 <= frame.get("pose_age", 99) <= 0.5):
            # Existing scan hold, odometry and map checks keep their own
            # thresholds. In particular a partial G6 scan never gets scored.
            self.still_since = None
            return
        scan, record = frame["scan"], r.last_scan
        stamp = score = None
        if record and record[2]["seq"] == scan.get("seq"):
            stamp = record[0].stamp.to_sec()
            if self.window.stamp is None or stamp > self.window.stamp:
                at_scan = self._scan_pose(frame, record[0])
                if at_scan is not None:
                    score = self.matcher.score(at_scan, scan)
                else:
                    stamp = None
        issue = self.window.observe(now, stamp, score)
        frame["match_score"] = self.window.score if stamp == self.window.stamp else None
        if issue:
            frame["localization_issue"] = issue
            return
        if not stopped(frame) or frame["odom_age"] > 0.25:
            self.still_since = None
            return
        if self.still_since is None:
            self.still_since = now
        if (
            now - self.still_since >= 0.30 and frame["amcl_age"] >= 0.85
            and now >= self.next_update and score is not None and score >= MATCH_MIN
            and (not self.refresh_worker or not self.refresh_worker.is_alive())
        ):
            self.next_update = now + 0.75
            self.refresh_worker = threading.Thread(
                target=self._refresh, args=(run.key, self.generation),
                name="amcl-stationary", daemon=True,
            )
            self.refresh_worker.start()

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
            if self.result["state"] in ("WAITING", "MATCHING", "READY"):
                left = self.deadline - self.clock()
                if left > 0:
                    return dict(self.result, remaining=math.ceil(left))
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
                or frame.get("localization_issue") or not 0 <= frame["pose_age"] <= 0.5
                or not 0 <= frame["amcl_age"] <= 2.0
                or not MATCH_MIN <= self.matcher.score(frame["mapped"], frame["scan"]) <= 1.0):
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
        last_seq, last_scan_stamp = -1, stamp
        while self._valid(generation):
            self.amcl.update()
            time.sleep(0.16)
            frame = r.snapshot()
            if not self._still(frame):
                raise ValueError("车辆状态或扫描已变化，定位中止")
            a, scan = r.amcl, r.last_scan
            if not a or not scan or not a[2] or a[0].stamp.to_sec() <= stamp:
                continue
            scan_stamp, seq = scan[0].stamp.to_sec(), frame["scan"]["seq"]
            if (seq <= last_seq or scan_stamp <= last_scan_stamp
                    or (len(scan) > 2 and scan[2]["seq"] != seq)
                    or abs(a[0].stamp.to_sec() - scan_stamp) > 0.25):
                continue
            stamp, last_seq, last_scan_stamp = a[0].stamp.to_sec(), seq, scan_stamp
            estimate, prior = course.Pose(*a[2]), course.Pose(*seed)
            score = self.matcher.score(a[2], frame["scan"])
            ok = (not frame["localization_issue"] and MATCH_MIN <= score <= 1.0
                  and 0 <= frame["pose_age"] <= 0.5 and 0 <= frame["amcl_age"] <= 2.0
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
        next_refresh = self.clock()
        while purpose == "start" and self._valid(generation):
            time.sleep(0.2)
            if not self._valid(generation):
                return
            frame = r.snapshot()
            if not self._still(frame) or not at_start(frame.get("mapped")):
                raise ValueError("已离开起点或停车条件失效")
            if self.launch_issue(frame):
                raise ValueError("起点匹配或定位质量已失效，请重新定位")
            if frame["amcl_age"] >= 0.85 and self.clock() >= next_refresh:
                next_refresh = self.clock() + 0.75
                self.amcl.update()
