"""Bounded, stationary AMCL requests on the team's vehicle. Never drive to localize."""

import math
import threading
import time

from competition import course
from .matching import partial_g6
from .trial import trial_graph, epoch, fusion_ok, tracking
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

    def check(self, *, preview=False):
        """Detect mode only on an explicit probe. Every later check pins it."""
        code, _, graph = self.ros.get_master().getSystemState()
        pubs, subs, services = map(dict, graph)
        isolated = "/xsysuise_racing/preview/cmd_vel"
        direct = "/xsysuise_racing/planner/cmd_vel"
        team = getattr(self.reader, "require_fusion", False) is True
        observing = team and bool(pubs.get(isolated))
        trial = team and getattr(self.reader, "trial", False) is True
        raw = observing or trial
        if (code != 1 or set(pubs.get("/initialpose", ())) - {self.ros.get_name()}
                or set(subs.get("/initialpose", ())) != ({"/amcl", "/trial_anchor"} if trial else {"/amcl"})
                or set(pubs.get("/amcl_pose", ())) != {"/amcl"}
                or set(services.get("/request_nomotion_update", ())) != {"/amcl"}
                or set(pubs.get("/map", ())) != {"/map_server"}
                or (preview is not None and observing != preview)
                or (team and (
                    pubs.get("/fusion/scan") != ["/race_fusion"]
                    or pubs.get("/scan") != ["/ydlidar_lidar_publisher"]
                    or pubs.get("/odometry/filtered") != ["/race_fusion"]
                    or pubs.get("/fusion/status") != ["/race_fusion"]
                    or "/amcl" not in subs.get("/map", ())
                    or ("/amcl" in subs.get("/scan", ())) != raw
                    or ("/amcl" in subs.get("/fusion/scan", ())) == raw))
                or (trial and (not trial_graph(self.ros, pubs, subs)
                               or set(pubs.get("/cmd_vel", ())) - {self.ros.get_name()}))
                or (observing and (pubs.get(isolated) != ["/move_base"] or subs.get(isolated)
                                   or pubs.get(direct) or pubs.get("/cmd_vel")))
                or any(len(pubs.get(t, ())) != 1 for t in ("/odometry/filtered", "/scan"))):
            raise ValueError("车端定位节点或传感器来源不唯一")
        return observing

    def seed(self, pose, commit, *, preview=False):
        self.check(preview=preview)
        pub = self.ros.Publisher("/initialpose", self.message, queue_size=1, latch=False)
        try:
            until = time.monotonic() + 0.6
            expected = 2 if getattr(self.reader, "trial", False) is True else 1
            while pub.get_num_connections() != expected and time.monotonic() < until:
                time.sleep(0.02)
            self.check(preview=preview)
            if pub.get_num_connections() != expected:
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
        self.recovery_matches = None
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
                if self.window and self.window.key == key and generation == self.generation:
                    self.refresh_error = ""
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

    def _score(self, pose, frame):
        if frame.get("trial") is True:
            return self.matcher.score(pose, frame["scan"], preview=True)
        return self.matcher.score(pose, frame["scan"])

    def guard(self, frame):
        """Apply only to a running vehicle mission. Never publish a pose or TF."""
        r, now = self.reader, self.clock()
        run = r.run
        if not run.busy or run.revoked:
            return
        if self.window is None or self.window.key != run.key:
            self.window = MatchWindow(run.key)
            self.recovery_matches = None
            self.still_since = None
            self.next_update = 0.0
            self.refresh_error = ""
        trial = frame.get("trial") is True
        if trial:
            frame["map_verified"] = False
        if frame.get("localization_issue") and (
                not trial or frame["localization_issue"] != frame.get("amcl_issue")):
            return
        if self.matcher is None or (self.refresh_error and not trial):
            frame["localization_issue"] = self.refresh_error or "车端地图原件校验失败"
            return
        if not (frame.get("grid") == GRID and ready(frame) and frame.get("mapped")
                and 0 <= frame.get("pose_age", 99) <= 0.5):
            # Stale scans and invalid odometry never advance matching.
            self.still_since = None
            if self.recovery_matches is not None:
                self.recovery_matches = 0
            return
        scan, record = frame["scan"], r.last_scan
        stamp = score = None
        if record and record[2]["seq"] == scan.get("seq"):
            stamp = record[0].stamp.to_sec()
            if self.window.stamp is None or stamp > self.window.stamp:
                at_scan = self._scan_pose(frame, record[0])
                if at_scan is not None:
                    score = self._score(at_scan, frame)
                else:
                    stamp = None
        previous_good = self.window.last_good
        issue = self.window.observe(now, stamp, score)
        frame["match_score"] = self.window.score if stamp == self.window.stamp else None
        if issue and (not trial or frame.get("method") != "TF"
                      or not frame.get("anchor_stamp", 0) > 0):
            frame["localization_issue"] = issue
            return
        recovering = still = False
        if trial:
            if issue and self.window.misses:
                self.recovery_matches = 0
            if self.recovery_matches is not None:
                # A pre-launch loss can be latched in continuity. The epoch
                # binds this recovery to the same uninterrupted run.
                fusion = frame.get("fusion")
                turns = getattr(r, "turns", None)
                if (not fusion_ok(fusion) or epoch(fusion) != getattr(turns, "confirmed", None)
                        or frame.get("method") != "TF" or not frame.get("anchor_stamp", 0) > 0
                        or not 0 <= frame.get("odom_age", 99) <= .25):
                    frame["localization_issue"] = issue or "地图复核期间融合定位中断"
                    return
                # Polling the same scan, including a cached good score, never
                # counts towards the three fresh stationary observations.
                still = stopped(frame) and fusion.get("stationary") is True
                if not still or stamp is None or previous_good is None or now - previous_good > .30:
                    self.recovery_matches = 0
                if score is not None:
                    valid = still and MATCH_MIN <= score <= 1.
                    self.recovery_matches = self.recovery_matches + 1 if valid else 0
                if self.recovery_matches >= 3:
                    self.recovery_matches = None
                else:
                    recovering = True
            # Never feed rejected AMCL estimates into move_base. A new
            # geometric match of the EKF pose is independent evidence even
            # when AMCL has not published an acceptable correction recently.
            last = self.window.last_good
            # MatchWindow already debounces isolated misses. Never extend
            # the time of the last good match with a rejected measurement.
            frame["map_verified"] = (not issue and not recovering
                                     and last is not None and 0 <= now - last <= .30)
            if self.refresh_error:
                frame["amcl_refresh_warning"] = self.refresh_error
            m = run.mission
            tracking(frame, bool(m and m.leg.speed < 0))
            if recovering and frame.get("trial_hold"):
                reason = "激光与期末地图连续不吻合"
                frame.update(localization_issue=reason, trial_hold=reason, tracking_detail=reason,
                             map_recovery_matches=self.recovery_matches)
            elif issue and not frame.get("trial_hold"):
                frame["localization_issue"] = issue
                return
        if not stopped(frame) or frame["odom_age"] > 0.25:
            self.still_since = None
            return
        if self.still_since is None:
            self.still_since = now
        if (
            now - self.still_since >= 0.30
            and (frame["amcl_age"] >= 0.85 or (trial and frame.get("correction_age", 99) > .85))
            and now >= self.next_update and score is not None
            and (score >= MATCH_MIN or (recovering and still and frame.get("trial_hold")))
            and (not self.refresh_worker or not self.refresh_worker.is_alive())
        ):
            self.next_update = now + (.25 if trial and frame.get("trial_hold") else .75)
            self.refresh_worker = threading.Thread(
                target=self._refresh, args=(run.key, self.generation),
                name="amcl-stationary", daemon=True,
            )
            self.refresh_worker.start()

    def cancel(self, reason="已取消车端定位"):
        with self.lock:
            self.generation += 1
            if self.result["state"] == "OBSERVED":
                self.result = dict(state="IDLE", detail="预览已结束")
            elif self.result["state"] in ("WAITING", "MATCHING", "READY"):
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

    def _still(self, frame, *, preview=False, prior_gap=False):
        r = self.reader
        idle = r.planner_idle and 0 <= self.clock() - r.last_status <= 0.5
        if frame.get("trial") and (frame.get("fusion") or {}).get("stationary") is not True:
            return False
        if preview:
            # move_base may be waiting for its first map transform. Its output
            # has already been verified isolated; never ignore a stale goal.
            idle = idle or (r.last_status == -math.inf and not r.active_goal)
            fusion = frame.get("fusion") or {}
            if (frame.get("preview", True) is not True or fusion.get("ready") is not True
                    or fusion.get("stationary") is not True
                    or (fusion.get("continuity") is not True and
                        not (prior_gap and fusion.get("continuity") is False))):
                return False
            scan = frame.get("scan")
            if frame.get("scan_issue"):
                if (not partial_g6(scan) or frame["scan_issue"] != scan["issue"]
                        or fusion.get("scan_issue") != "G6 单圈降级观测，禁止参与融合"
                        or not r.last_scan or r.last_scan[0].frame_id.strip("/") != "laser_frame"):
                    return False
                # Keep the raw issue on the actual frame, matcher and all gates.
                frame = dict(frame, scan_issue="")
        return (not r.run.busy and not r.run.unconfirmed and idle
                and frame.get("grid") == GRID and ready(frame)
                and frame["odom_age"] <= 0.25 and stopped(frame))

    def launch_issue(self, frame):
        result = self.status()
        if result.get("preview") or frame.get("preview"):
            return "仅供观测定位，禁止发车"
        if self.matcher is None:
            return "车端地图原件校验失败"
        if result["state"] != "READY" or result["purpose"] != "start":
            return "请先完成车端起点定位"
        trial = frame.get("trial") is True
        if trial != (result.get("trial") is True):
            return "导航模式已变化，请重新定位"
        if trial and self.reader.turns.confirmed != epoch(frame.get("fusion") or {}):
            return "定位后融合曾中断，请重新定位"
        if trial and not 0 <= frame.get("correction_age", 99) <= 2.0:
            return "等待融合里程计与起点校正同步"
        if not self._still(frame):
            return frame.get("scan_issue") or "等待停稳、里程计与规划器空闲回执"
        if not at_start(frame.get("mapped")):
            return "等待地图位姿与起点吻合"
        if (frame.get("localization_issue") or not 0 <= frame["pose_age"] <= 0.5
                or not 0 <= frame["amcl_age"] <= 2.0
                or not MATCH_MIN <= self._score(frame["mapped"], frame) <= 1.0):
            return frame.get("localization_issue") or "等待激光与起点位姿重新匹配"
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
        preview = (getattr(r, "require_fusion", False) is True
                   and self.amcl.check(preview=None) is True)
        trial = getattr(r, "trial", False) is True
        # A gap latched before the request cannot invalidate a fresh isolated
        # fix. A new loss, motion or stale sensor still invalidates the request.
        prior_gap = preview and (r.snapshot().get("fusion") or {}).get("continuity") is False

        def still(frame):
            return ((frame.get("trial") is True) == trial
                    and self._still(frame, preview=preview, prior_gap=prior_gap))

        if preview:
            with self.lock:
                if not self._valid(generation):
                    return
                self.result.update(preview=True)
        while self._valid(generation):
            frame = r.snapshot()
            if r.run.unconfirmed:
                raise ValueError("停车未确认，禁止重定位")
            if not still(frame):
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
            if (prior_gap or trial) and not MATCH_MIN <= self.matcher.score(seed, frame["scan"], preview=True) <= 1.0:
                raise ValueError("里程计曾中断，当前位姿与激光不吻合。请核对位置后再定位")

        def commit(publish):
            with self.lock:
                if not self._valid(generation) or not still(r.snapshot()):
                    raise ValueError("定位条件已变化")
                self.result.update(state="MATCHING", detail="正在核对激光、地图和 AMCL")
                return publish()

        initial_epoch = epoch(frame.get("fusion") or {})
        if (preview or trial) and partial_g6(frame.get("scan")):
            if r.ros.get_param("/ydlidar_lidar_publisher/partial_scan", False) is not True:
                raise ValueError("未核实 G6 单圈扫描来源")
        stamp = (self.amcl.seed(seed, commit, preview=True) if preview else self.amcl.seed(seed, commit))
        seeded = stamp
        hits = 0
        last_seq, last_scan_stamp = -1, stamp
        window_odom = None
        next_refresh = self.clock()
        while self._valid(generation):
            confirming = window_odom is not None and hits >= 3
            if not confirming and (window_odom is None or still(frame)):
                self.amcl.update()
            time.sleep(0.2 if confirming else 0.16)
            if not self._valid(generation):
                return
            frame = r.snapshot()
            fusion = frame.get("fusion")
            if window_odom is not None:
                # A missing receipt is recoverable. Motion, lost ownership and
                # odometry discontinuity invalidate this seed permanently.
                if (frame.get("conflict") or r.run.busy or r.run.unconfirmed or not r.planner_idle
                        or (frame.get("trial") is True) != trial or frame.get("preview")
                        or frame.get("grid") != GRID):
                    raise ValueError("控制来源、导航状态或地图已变化，请重新定位")
                if trial and fusion and initial_epoch != epoch(fusion):
                    raise ValueError("定位后融合曾中断，请重新定位")
                if frame.get("odom"):
                    current = course.Pose(*frame["odom"])
                    if (not stopped(frame) or current.distance(window_odom) > .015
                            or current.error(window_odom) > .05):
                        raise ValueError("检测到车辆移动，请停稳后重新定位")
                if confirming:
                    reason = self.launch_issue(frame)
                    if not reason:
                        refresh = frame["amcl_age"] >= .85 or (trial and frame["correction_age"] >= .85)
                        if refresh and self.clock() >= next_refresh:
                            next_refresh = self.clock() + .75
                            self.amcl.update()
                        continue
                    # Close the launch gate before collecting fresh matches.
                    # Never reseed or extend the original confirmation window.
                    hits = 0
                    with self.lock:
                        if not self._valid(generation):
                            return
                        self.result.update(state="MATCHING", matches=0, detail="暂停发车 · " + reason)
                    last_pose = r.amcl
                    if last_pose:
                        stamp = max(stamp, last_pose[0].stamp.to_sec())
                    continue
                if not still(frame):
                    hits = 0
                    continue
            elif not still(frame) or (trial and initial_epoch != epoch(fusion or {})):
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
            score = (self.matcher.score(a[2], frame["scan"], preview=True) if preview
                     else self._score(a[2], frame))
            issue = frame["localization_issue"]
            if prior_gap and frame["fusion"]["continuity"] is False:
                issue = frame.get("amcl_issue", issue)
            ok = (not issue and MATCH_MIN <= score <= 1.0
                  and (not trial or (frame.get("anchor_stamp", 0) > seeded
                                     and 0 <= frame.get("correction_age", 99) <= .6))
                  and 0 <= frame["pose_age"] <= 0.5 and 0 <= frame["amcl_age"] <= 2.0
                  and estimate.distance(prior) <= 0.55 and estimate.error(prior) <= 0.55
                  and (purpose != "start" or at_start(a[2])))
            if ok and purpose == "start" and not preview:
                # Verify the pose move_base will use, not just raw AMCL.
                ok = (at_start(frame.get("mapped"))
                      and MATCH_MIN <= self._score(frame["mapped"], frame) <= 1.0)
            hits = hits + 1 if ok else 0
            if hits >= 3:
                self.amcl.check(preview=preview)
                if preview and not still(r.snapshot()):
                    raise ValueError("观测定位条件已变化")
            with self.lock:
                if not self._valid(generation):
                    return
                self.result.update(score=round(score, 3), matches=hits)
                if hits >= 3:
                    if preview:
                        self.result.update(state="OBSERVED", preview=True, detail="静止预览匹配完成，禁止发车")
                        return
                    if trial:
                        r.turns.confirmed = initial_epoch
                        self.result.update(trial=True)
                    if window_odom is None:
                        self.deadline = self.clock() + (30 if trial else 15)
                        window_odom = course.Pose(*frame["odom"])
                    self.result.update(state="READY", detail="车端已连续三帧匹配")
                    if purpose != "start":
                        return
