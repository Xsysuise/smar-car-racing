"""Vehicle side of a single, explicitly confirmed move_base run."""

from concurrent.futures import Future
from dataclasses import replace
import json
from math import isfinite
import sys
import threading
import time

from competition import course
from competition.mission import RESUME_STATES, TERMINAL, TRIAL_HOLD_STATES, Mission, Reading, route
from competition.move_base import MoveBase

from .matching import partial_g6
from .quality import axis_issue, corridor_clear
from .trial import SCAN_WAIT

# SHA-256 of ROS trinary grid bytes after checking frame, origin, size and resolution.
GRID = "7a9d66baec89a928064c71ec849630146915b070a9d495dfda43e83d91f91144"
TEB = "/move_base/TebLocalPlannerROS"
GLOBAL = "/move_base/GlobalPlanner"
GRID_PLANNER = GLOBAL + "Grid"
DWELL_LEGS = ("unload", "park")
EDITABLE = ("NAVIGATING", "VERIFY", "RETRY", "SCAN_HOLD", "AWAITING")


def dwell_settings(legs):
    return {leg.key: leg.dwell for leg in legs if leg.key in DWELL_LEGS}


def at_start(xyt):
    if not xyt:
        return False
    p = course.Pose(*xyt)
    return p.distance(course.START) <= 0.12 and p.error(course.START) <= 0.20


def stopped(frame):
    return all(
        type(frame.get(k)) in (int, float) and abs(frame[k]) <= limit
        for k, limit in (("v", 0.015), ("w", 0.05))
    )


def scan_lapse(frame):
    """A timing or angular gap can request a stopped hold, never a drive grant."""
    fusion, scan = frame.get("fusion") or {}, frame.get("scan") or {}
    issue = frame.get("scan_issue")
    coverage = fusion.get("coverage")
    angular = (
        issue in ("扫描覆盖不足", "扫描存在局部方向缺口", "上一帧扫描质量不合格",
                  "相邻扫描重叠不足或存在局部缺口")
        and type(coverage) in (int, float) and 0 < coverage <= 1
        and frame.get("front_clear") is True
    )
    return bool(
        (angular or issue in ("无新鲜扫描", "扫描帧间隔异常"))
        and fusion.get("scan_issue") == frame["scan_issue"]
        and fusion.get("ready") is True and fusion.get("continuity") is True
        and not scan.get("issue") and scan.get("mount") and any(scan.get("mm", ()))
        and type(scan.get("seq")) is int and scan["seq"] > 0
        and 0 <= frame.get("scan_age", 99) < 3.0
    )


def trial_scan_gap(frame):
    """Only a marked, recently received G6 turn may request a stopped wait."""
    scan = frame.get("scan")
    return bool(
        frame.get("trial") is True and frame.get("trial_hold") == SCAN_WAIT
        and frame.get("scan_issue") == SCAN_WAIT
        and 0 <= frame.get("scan_age", 99) <= .75
        and partial_g6(scan) and scan.get("mount") and any(scan["mm"])
        and type(scan.get("seq")) is int and scan["seq"] > 0
        and not frame.get("conflict") and not frame.get("front_obstacle")
        and not frame.get("rear_obstacle")
    )


def trial_gap(frame):
    """Reader marks only missing evidence, never an observed obstruction."""
    reason = frame.get("trial_hold")
    issue = frame.get("localization_issue")
    missing_scan = trial_scan_gap(frame)
    # A missing turn can only wait with the anchored EKF pose.
    if (missing_scan and issue == frame.get("amcl_issue") and frame.get("method") == "TF"
            and frame.get("anchor_stamp", 0) > 0):
        issue = ""
    if (frame.get("trial") is True and isinstance(reason, str) and reason.strip()
            and (missing_scan or not frame.get("scan_issue")) and 0 <= frame.get("scan_age", 99) <= .75
            and frame.get("odom") and 0 <= frame.get("odom_age", 99) <= .40
            and 0 <= frame.get("pose_age", 99) <= .50
            and (not issue or issue == reason)):
        return reason
    return ""


def trial_sample_fault(frame, available):
    """Return a diagnostic and whether the stopped trial can wait a few ticks."""
    if frame.get("conflict") or not frame.get("exclusive") or frame.get("via_conflict"):
        return frame.get("conflict_reason") or "导航控制权丢失", False
    if frame.get("grid") != GRID or not all(frame.get(k) for k in ("planner", "global_planner", "teb")):
        return "赛道地图或规划器不可用", False
    scan = frame.get("scan")
    issue = frame.get("localization_issue")
    if issue and issue != frame.get("amcl_issue") and issue not in (
        "缺少融合地图变换", "融合地图变换或起点锚点不可用", "本轮定位后轮速或 IMU 融合中断"
    ) and not trial_gap(frame):
        return issue, False
    # A changed fusion epoch requires a new fix even if reports resume.
    if issue == "本轮定位后轮速或 IMU 融合中断" and frame.get("fusion"):
        return issue, False
    if not available:
        if not scan or not scan.get("mount") or not any(scan.get("mm", ())):
            return "激光数据或安装变换无效", False
        if scan.get("issue") and not partial_g6(scan):
            return scan["issue"], False
        if frame.get("scan_age", 99) >= 1.5:
            return "激光断流超时", False
        if not frame.get("odom") or not 0 <= frame.get("odom_age", 99) <= .5:
            return "里程计中断", False
        problem = frame.get("scan_issue")
        if not problem and .4 < frame["odom_age"] <= .5:
            return "里程计更新延迟", True
        if not partial_g6(scan) or problem not in (
                "分段试车等待新鲜的编码器、IMU 与 G6 单圈回执", "G6 单圈数据不可用或过期"):
            return problem or "里程计或激光数据无效", False
        return problem, True
    if not frame.get("costmap"):
        return "避障地图过期", .75 < frame.get("costmap_age", 99) < 1.5
    if not frame.get("mapped") or issue in ("缺少融合地图变换", "融合地图变换或起点锚点不可用"):
        return issue or "缺少融合地图变换", True
    return "", False


def hold_detail(reason, reverse=False):
    direction = "后向扫描" if reverse else "前向扫描"
    if reason in ("前方缺少有效观测", "后方缺少有效观测"):
        return reason + "（等待" + direction + "补齐）"
    return reason.replace("行驶方向扫描", direction)


def blockers(frame, starting=True, *, holding=False, trial_wait=False):
    errors = []
    # Every velocity and goal check uses the strict default. Only a parked
    # warmup or a held resident tick can ignore the marked transient.
    waiting = trial_wait and trial_gap(frame)
    if frame.get("trial") is not True and (not course.CALIBRATED or not frame.get("calibrated")):
        errors.append("赛道标定待实车复核")
    if not frame.get("planner"):
        errors.append("move_base 未连接")
    elif not frame.get("global_planner"):
        errors.append("全局规划参数服务未就绪")
    elif not frame.get("teb"):
        errors.append("TEB 未就绪")
    elif not frame.get("costmap") and not holding:
        errors.append("避障地图过期")
    if frame.get("scan_issue") and not waiting:
        errors.append(frame["scan_issue"])
    if frame.get("via_conflict"):
        errors.append("TEB 途经点存在其他发布者")
    if frame.get("localization_issue") and not waiting:
        errors.append(frame["localization_issue"])
    elif frame.get("trial") is True and frame.get("trial_hold") and not waiting:
        errors.append("分段试车等待观测恢复")
    if starting and frame.get("front_obstacle"):
        errors.append("前方检测到近障")
    elif starting and frame.get("front_clear") is False and not waiting:
        errors.append("前方缺少有效观测" if frame.get("trial") else "前向净空或扫描覆盖不足")
    if frame.get("preview"):
        errors.append("当前为隔离导航预览，速度未接底盘")
    elif frame.get("route") == "shared":
        errors.append("共享 ROS 仅允许手动交接，自动驾驶需本组 11321")
    elif not frame.get("exclusive"):
        errors.append("导航未独占底盘")
    if frame.get("grid") != GRID or (not frame.get("mapped") and not holding):
        errors.append("车端未在期末图定位")
    elif starting and not at_start(frame["mapped"]):
        errors.append("车端偏离起点")
    if frame.get("conflict"):
        errors.append("其他控制源活动中")
    if starting and not stopped(frame):
        errors.append("等待停稳")
    return errors


def rear_clear(scan):
    return corridor_clear(scan, -1)


def axis_check(frame, leg):
    covariance = frame.get("amcl_covariance")
    if frame.get("trial") is True and leg.axis_limit and "tracking_covariance" in frame:
        covariance = frame["tracking_covariance"]
        if (not isinstance(covariance, (list, tuple)) or len(covariance) != 6
                or not all(type(v) in (float, int) and isfinite(v) for v in covariance)
                or min(covariance[0], covariance[3], covariance[5]) <= 0):
            return "窄段跟踪协方差无效"
    return axis_issue(covariance, leg)


def segment_issue(frame, leg, *, confirming=False):
    if frame.get("trial"):
        if leg.speed > 0 and frame.get("front_obstacle"):
            return "前方检测到近障"
        if leg.speed < 0 and frame.get("rear_obstacle"):
            return "后方检测到近障"
    if leg.speed > 0 and frame.get("front_clear", not confirming) is not True:
        return "前向净空或扫描覆盖不足"
    if leg.speed < 0 and frame.get("rear_clear", not confirming) is not True:
        return "后向净空或扫描覆盖不足"
    return axis_check(frame, leg)


class Planner:
    def __init__(self, tf=None):
        import actionlib
        import rospy
        from dynamic_reconfigure.client import Client
        from move_base_msgs.msg import MoveBaseAction
        from competition.via import RosViaPoints

        self.client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        if not self.client.wait_for_server(rospy.Duration(0.4)):
            raise RuntimeError("move_base 连接超时")
        self.local = Client(TEB, timeout=0.5)
        self.global_planner = Client(GLOBAL, timeout=0.5)
        self.grid_planner = Client(GRID_PLANNER, timeout=0.5)
        self.original = {}
        self.nav = MoveBase(self.client, self.apply, via=RosViaPoints(tf))

    def configure(self, client, values):
        previous = client.get_configuration(timeout=0.35)
        if not previous or not values.keys() <= previous.keys():
            return False
        original = self.original.setdefault(client, {})
        for key in values:
            original.setdefault(key, previous[key])
        actual = client.update_configuration(values.copy())
        return all(actual.get(k) == v for k, v in values.items())

    def apply(self, local_values, global_values):
        # Full TEB obstacle handling stays active on every leg, including axes.
        return self.configure(self.local, local_values) and self.configure(
            self.global_planner, global_values
        ) and self.configure(self.grid_planner, global_values)

    def close(self):
        # A failed service must not prevent restoration of the other planner.
        failed = []
        if getattr(self, "nav", None) is not None:
            try:
                self.nav.close()
            except Exception:
                failed.append(self.nav)
        for client, saved in reversed(list(self.original.items())):
            try:
                actual = client.update_configuration(saved.copy())
                if any(actual.get(k) != v for k, v in saved.items()):
                    failed.append(client)
            except Exception:
                failed.append(client)
        self.original.clear()
        if failed:
            raise RuntimeError("规划器参数未完全恢复")


class Warmup:
    """Open action and configuration clients off the control thread, once per launch."""

    def __init__(self, factory, bay, deadline, *, trial=False):
        self.bay, self.deadline = bay, deadline
        self.trial = trial
        self.result = Future()

        def connect():
            try:
                planner = factory()
            except Exception as exc:
                self.result.set_exception(exc)
            else:
                self.result.set_result(planner)

        threading.Thread(target=connect, name="race-planner", daemon=True).start()

    def discard(self):
        def release(done):
            if not done.exception():
                done.result().close()

        self.result.add_done_callback(release)


class Run:
    def __init__(self, planner_factory=Planner):
        self.factory = planner_factory
        self.planner = self.mission = None
        self.status = {}
        self.lock = threading.RLock()
        self.deadline = 0
        self.key = None
        self.background = False
        self.resident = False
        self.last_trace = None
        self.plan_archive = None
        self.continuation = None
        self.trial_waiting = False
        self.pending = None
        self.revoked = False
        self.revoke_reason = ""
        self.probe = None
        self.next_probe = 0.
        self.emergency = None
        self.authorized = lambda key: True
        self.check_sensors = lambda leg: True
        self.prepare_trial = lambda: False

    @property
    def busy(self):
        return self.pending is not None or self.mission is not None

    def permitted(self):
        # MoveBase calls this after dynamic_reconfigure, just before send_goal.
        m = self.mission
        return bool(
            m and m.active and not self.trial_waiting and not self.revoked and self.authorized(self.key)
            and time.monotonic() < self.deadline and self.check_sensors(m.leg)
            and not self.revoked and self.authorized(self.key)
            and time.monotonic() < self.deadline
            and (m.state != "SCAN_HOLD" or time.monotonic() < m.stop_deadline)
        )

    def owns(self, goal=None):
        mission, planner = self.mission, self.planner
        if not mission or not mission.active or not planner:
            return False
        if goal is None:
            return True
        handle = planner.client.gh
        state = getattr(handle, "comm_state_machine", None)
        action = getattr(state, "action_goal", None)
        return bool(goal and getattr(getattr(action, "goal_id", None), "id", None) == goal)

    @property
    def unconfirmed(self):
        return self.status.get("state") == "UNCONFIRMED"

    def acknowledge(self, key):
        """Close only the reviewed run. Never resend it, even on a repeated launch."""
        with self.lock:
            if not self.unconfirmed or self.mission or key != self.status["id"]:
                return False
            self.status = dict(self.status, state="ABORTED", detail="现场已复核停车")
            return True

    def abort_warmup(self, reason):
        pending, self.pending = self.pending, None
        self.status = dict(self.status, bay=pending.bay, state="ABORTED", detail=reason)
        pending.discard()

    def continue_trial(self, run_id, index, hold_id=None):
        """Authorize one next-leg check. Only the next fresh vehicle tick can dispatch."""
        with self.lock:
            m, now = self.mission, time.monotonic()
            resuming = m and m.state in RESUME_STATES
            if (not self.resident or not m or not m.trial
                    or not ((resuming and type(hold_id) is int and hold_id == m.hold_id)
                            or (m.state == "AWAITING" and hold_id is None and m.index + 1 < len(m.legs)))
                    or m.active or self.revoked or self.unconfirmed or self.continuation
                    or not isinstance(run_id, str) or not run_id or run_id != self.key
                    or type(index) is not int or index != m.index
                    or not self.authorized(run_id) or now >= self.deadline):
                return "拒绝继续，任务编号、已完成路段或停车授权已变化"
            if self.trial_waiting:
                return "拒绝继续，请在观测恢复后重新确认"
            if self.status.get("confirmation_issue"):
                return "拒绝继续，" + self.status["confirmation_issue"] + "，恢复后请重新确认"
            self.continuation = (run_id, index, now, hold_id)
            if resuming:
                return "已接受继续请求，等待车端复核停稳与当前路段净空"
            return "已接受本段确认，等待车端复核停稳与下一段安全条件"

    def change_dwell(self, run_id, change):
        """Only change a future dwell in this resident run. Keep all deadlines."""
        with self.lock:
            m, now = self.mission, time.monotonic()
            if not isinstance(run_id, str) or not run_id or run_id != self.key:
                return "拒绝调整停车时长，任务编号不匹配"
            if (not self.resident or not m or self.revoked or m.state not in EDITABLE
                    or not self.authorized(run_id) or self.unconfirmed
                    or self.continuation or now >= min(self.deadline, m.deadline, m.started + m.paused + m.limit)):
                return "拒绝调整停车时长，任务未在运行或已撤权"
            if not isinstance(change, dict) or set(change) != {"leg", "seconds"}:
                return "拒绝调整停车时长，参数无效"
            key, seconds = change["leg"], change["seconds"]
            if key not in DWELL_LEGS or type(seconds) is not int or not 2 <= seconds <= 10:
                return "拒绝调整，仅可将卸货或倒库停车设为 2 至 10 整秒"
            for i in range(m.index + 1, len(m.legs)):
                leg = m.legs[i]
                if leg.key == key:
                    updated = replace(leg, dwell=seconds)
                    m.legs = m.legs[:i] + (updated,) + m.legs[i + 1:]
                    self.status = dict(self.status, dwell=dwell_settings(m.legs))
                    place = "卸货" if key == "unload" else "倒库"
                    return f"已将{place}停车时长调整为 {seconds} 秒"
            return "拒绝调整停车时长，该路段已开始或已完成"

    def change_bay(self, run_id, bay):
        """Change only a future branch. Never re-send or rebuild the active goal."""
        with self.lock:
            if not isinstance(run_id, str) or not run_id or run_id != self.key:
                return False, "拒绝换库，任务编号不匹配"
            if bay not in ("A", "B"):
                return False, "拒绝换库，库位无效"
            if (not self.busy or self.unconfirmed or self.revoked or self.continuation
                    or time.monotonic() >= self.deadline or not self.authorized(run_id)):
                return False, "拒绝换库，任务未在运行或已撤权"
            if self.status.get("bay") == bay:
                return False, "拒绝换库，当前任务已选 " + bay + " 库"
            if self.pending:
                self.pending.bay = bay
            else:
                m = self.mission
                if m.state not in EDITABLE:
                    return False, "拒绝换库，当前状态无法切换"
                # Apply the same dwell settings before comparing prefixes.
                # A completed unload may already have a non-default duration.
                dwell = dwell_settings(m.legs)
                future = tuple(
                    replace(leg, dwell=dwell[leg.key]) if leg.key in dwell else leg
                    for leg in route(bay, trial=m.trial)
                )
                keep = m.index + 1
                if m.legs[:keep] != future[:keep]:
                    return False, "拒绝换库，已进入库位分叉段"
                m.legs = m.legs[:keep] + future[keep:]
                m.bay = bay
            self.status = dict(self.status, bay=bay)
            return True, "已切换至 " + bay + " 库，当前目标保持不变"

    def cancel(self, why):
        self.revoked = True
        with self.lock:
            if self.pending:
                self.abort_warmup(why)
            if self.mission and self.mission.state not in TERMINAL:
                self.mission.fail(why, abort=True)

    def watchdog(self):
        if not self.busy:
            return
        if self.revoked or time.monotonic() >= self.deadline or not self.authorized(self.key):
            # Revoke first. A slow planner RPC cannot hold the watchdog hostage
            # or gain permission to send a late goal once it unblocks.
            self.revoked = True
            if self.lock.acquire(blocking=False):
                try:
                    self.cancel(self.revoke_reason or "控制授权或心跳中断")
                finally:
                    self.lock.release()
            else:
                # A blocked callback (e.g. TF/TEB refresh) may hold the FSM lock
                # while a goal is active. Cancel this handle only, never all goals.
                mission, planner = self.mission, self.planner
                if (mission and mission.active and planner and planner.nav.sent
                        and self.emergency is not mission):
                    try:
                        planner.client.cancel_goal()
                    except Exception:
                        return  # Retry on the next watchdog period.
                    self.emergency = mission

    def close(self):
        self.cancel("退出观测")
        if self.planner:
            self.planner.close()
            self.planner = None

    def path_available(self, m, now, pose):
        """Do not spend the last retry on the same empty global path."""
        if self.probe:
            worker, owner, leg, origin, started, reply = self.probe
            if worker.is_alive():
                return False
            self.probe = None
            if (owner is m and leg is m.leg and 0 <= now - started <= .7
                    and pose.distance(origin) < .04 and pose.error(origin) < .06
                    and reply.result() is True):
                return True
        if now < self.next_probe:
            return False
        reply, leg = Future(), m.leg

        def query():
            try:
                ok = (self.mission is m and m.state == "RETRY" and m.leg is leg and not m.active
                      and not self.revoked and self.authorized(self.key) and m.nav.probe(leg))
            except Exception:
                ok = False
            reply.set_result(ok)

        worker = threading.Thread(target=query, name="race-get-plan", daemon=True)
        self.probe = (worker, m, leg, pose, now, reply)
        self.next_probe = now + .8
        worker.start()
        return False

    def trace(self, frame):
        """Journal only transitions, including brief stops, without raw scan data."""
        if not self.resident:
            return
        s = self.status
        signature = (self.key, s["index"], s["state"], s["detail"], stopped(frame))
        if signature == self.last_trace:
            return
        self.last_trace = signature
        values = {k: frame.get(k) for k in (
            "v", "w", "tracking", "anchor_stamp", "method", "correction_age",
            "uncorrected_distance", "uncorrected_turn", "scan_age", "odom_age",
            "front_sectors", "rear_sectors", "front_obstacle", "rear_obstacle",
            "front_mask", "rear_mask", "scan_issue", "ray_count",
            "costmap_age", "amcl_issue", "localization_issue", "conflict_reason",
            "mapped", "amcl_covariance", "stop_fixes", "stop_score", "amcl_refresh_warning")}
        values["target"] = vars(self.mission.leg.target)
        failure = getattr(self.mission.nav, "failure", "")
        if isinstance(failure, str) and failure:
            values["move_base_reason"] = failure
        if self.plan_archive is not None:
            self.plan_archive.transition(dict(values, **s))
        try:
            print("race-transition", json.dumps(dict(values, **s), ensure_ascii=False),
                  file=sys.stderr, flush=True)
        except (OSError, TypeError, ValueError):
            pass

    def step(self, request, frame, travel, allowed, *, received=None, sample_ready=None):
        with self.lock:
            if self.unconfirmed:
                return self.status
            key = request.get("id") if request else None
            now = time.monotonic()
            # The default route keeps the original SSH receipt time. Only the
            # resident scheduler may supply a new local sensor sampling time.
            received = now if received is None else received
            new = (
                isinstance(key, str)
                and key.strip()
                and self.key != key
                and not self.busy
            )
            if new:
                self.key = key
                self.probe = None
                self.next_probe = 0.
                self.continuation = None
                self.trial_waiting = False
                self.emergency = None
                self.revoked = False
                self.revoke_reason = ""
                trial = request.get("trial") is True
                self.status = dict(
                    id=key, bay=request.get("bay"), dwell=dict.fromkeys(DWELL_LEGS, 2),
                    state="FAILED", detail="车端预检未通过",
                )
                if (
                    not allowed or blockers(frame) or request.get("launch") is not True
                    or type(request.get("trial", False)) is not bool
                    or trial != (frame.get("trial") is True) or (trial and not self.resident)
                    or request.get("bay") not in ("A", "B")
                    or not 0 <= now - received < 0.28 or not self.authorized(key)
                ):
                    return self.status
                self.deadline = received + 0.45
                if trial:
                    self.status["trial"] = True
                if self.background:
                    self.pending = Warmup(self.factory, request["bay"], now + 2.0, trial=trial)
                    if trial:
                        self.prepare_trial()
                    self.status = dict(self.status, state="STARTING", detail="连接规划器并复核起点")
                    return self.status
            if self.pending:
                p = self.pending
                trial = p.trial
                gap = trial_gap(frame) if trial and self.resident else ""
                if (
                    key != self.key or not allowed or self.revoked
                    or now >= min(p.deadline, self.deadline)
                    or request.get("bay") != p.bay or blockers(frame, trial_wait=bool(gap))
                    or trial != (frame.get("trial") is True) or request.get("trial", trial) is not trial
                    or (trial and not self.resident)
                    or not self.authorized(self.key)
                ):
                    if gap and now >= p.deadline:
                        self.abort_warmup("启动复核超时 · " + hold_detail(gap))
                    else:
                        self.abort_warmup("启动授权过期或车辆状态改变")
                    return self.status
                self.deadline = received + 0.45
                if gap:
                    if p.result.done() and p.result.exception():
                        self.abort_warmup("规划器连接失败")
                    else:
                        self.status = dict(self.status, detail="启动复核等待恢复 · " + hold_detail(gap))
                    return self.status
                if trial and not self.prepare_trial():
                    self.status = dict(self.status, detail="等待底盘转向链与观测连接")
                    return self.status
                if not p.result.done():
                    return self.status
                new = True
            if new:
                # Keep busy true throughout the handoff. The resident service
                # tracks outstanding runs independently for crash recovery.
                pending = self.pending
                try:
                    self.planner = pending.result.result() if pending else self.factory()
                    self.planner.nav.permitted = self.permitted
                    self.planner.nav.trial = trial
                    self.mission = Mission(request["bay"], self.planner.nav, trial=trial)
                    self.pending = None
                except Exception as exc:
                    self.pending = None
                    self.status = dict(
                        self.status, state="FAILED",
                        detail="无法连接导航或规划器参数服务 · " + (
                            str(exc)[:100] if isinstance(exc, RuntimeError) else type(exc).__name__),
                    )
                    if self.planner:
                        self.planner.close()
                        self.planner = None
                    return self.status
                if time.monotonic() - now > 0.25 or self.revoked or not self.authorized(key):
                    self.mission = None
                    self.planner.close()
                    self.planner = None
                    self.status = dict(self.status, state="FAILED", detail="请重新核验定位和授权")
                    return self.status
            m = self.mission
            if not m:
                return self.status
            if now >= self.deadline:
                self.revoked = True
            if key == self.key and not self.revoked:
                self.deadline = received + 0.45
            allowed = (allowed and not self.revoked and self.authorized(self.key)
                       and (frame.get("trial") is True) == m.trial
                       and (not m.trial or self.resident)
                       and (request or {}).get("trial", m.trial) is m.trial)
            confirmed, self.continuation = self.continuation, None
            if self.revoked and self.revoke_reason:
                m.fail(self.revoke_reason, abort=True)
            elif key == self.key and not allowed and self.resident and m.trial:
                m.fail(frame.get("conflict_reason") or "车端控制授权失效", abort=True)
            if (not new and m.trial and self.resident and allowed and key == self.key
                    and sample_ready is not None and m.state in TRIAL_HOLD_STATES):
                fault, transient = trial_sample_fault(frame, sample_ready)
                if fault:
                    # Never construct Reading from partial data or consume an
                    # operator confirmation, dwell or goal result while blind.
                    # Time since last FSM tick bounds consecutive mixed faults.
                    if (transient and 0 <= now - m.last <= .5
                            and not frame.get("front_obstacle") and not frame.get("rear_obstacle")):
                        self.trial_waiting = True
                        m.since = None
                        self.status = dict(self.status, trial_hold=fault,
                                           detail="保持停车，等待恢复 · " + fault)
                        self.trace(frame)
                        return self.status
                    m.fail(("观测恢复超时 · " if transient else "") + fault)
            gap = ""
            side = "rear" if m.leg.speed < 0 else "front"
            blocked = False
            if m.trial and self.resident and m.state in TRIAL_HOLD_STATES:
                blocked = bool(frame.get(side + "_obstacle")) and m.state != "AWAITING"
                if not blocked:
                    gap = trial_gap(frame)
                    if (not gap and not frame.get("localization_issue") and not frame.get("scan_issue")
                            and frame.get("rear_clear" if m.leg.speed < 0 else "front_clear") is True):
                        # Keep the current goal during a short-lived rise in
                        # uncertainty. The gate still enforces axis_check.
                        gap = axis_check(frame, m.leg)
            # Sensor gaps retain the goal. A real obstacle cancels it and
            # latches a separate confirmation, even if the next scan clears.
            self.trial_waiting = bool(gap or blocked)
            advance = bool(confirmed and not gap and not blocked and m.trial
                           and ((m.state == "AWAITING" and confirmed[3] is None)
                                or (m.state in RESUME_STATES and confirmed[3] == m.hold_id))
                           and confirmed[:2] == (key, m.index) and 0 <= now - confirmed[2] < .28)
            lapse = self.resident and not m.trial and not new and scan_lapse(frame)
            # A parked checkpoint has no active goal. Check the next
            # direction once, consume a stale click and stay parked.
            waiting = m.trial and m.state == "AWAITING"
            issue = "" if gap else frame.get("localization_issue")
            if waiting:
                checkpoint_issue = segment_issue(frame, m.legs[m.index + 1], confirming=True)
                advance = advance and not checkpoint_issue
            elif not gap and not blocked and m.state not in RESUME_STATES:
                issue = segment_issue(frame, m.leg) or issue
            if not issue and not lapse and not gap:
                issue = ("激光断流超时" if frame.get("scan_age", 99) >= 3.0
                         else frame.get("scan_issue"))
            if issue and not new and m.state not in TERMINAL:
                m.fail(issue)
            # A missing velocity cannot count as zero during cancellation.
            odom_age = (
                frame["odom_age"]
                if frame.get("odom")
                and frame.get("v") is not None
                and frame.get("w") is not None
                else 99.0
            )
            # The raw frame still blocks the velocity gate and every goal check.
            # For a running resident mission only, let the FSM cancel and wait
            # instead of classifying this one timing fault as a lost grant.
            checks = dict(frame, scan_issue="") if lapse else frame
            # Only an existing stopped-hold can wait for dependent TF/costmap
            # data. The speed gate and goal dispatch use the strict defaults.
            holding = self.resident and m.state == "SCAN_HOLD"
            r = Reading(
                course.Pose(*(frame.get("mapped") or [0.0, 0.0, 0.0])),
                frame.get("v") or 0.0,
                frame.get("w") or 0.0,
                travel,
                frame.get("pose_age", 99) if frame.get("mapped") else 99,
                frame["scan_age"],
                odom_age,
                allowed and not blockers(checks, False, holding=holding, trial_wait=bool(gap)),
                frame["grid"] == GRID,
                frame["costmap"],
                frame["rear_clear"] if "rear_clear" in frame else rear_clear(frame["scan"]),
                blocked=blocked,
                direction_clear=(m.state in RESUME_STATES and frame.get(side + "_clear") is True and not blocked
                                 and not segment_issue(frame, m.leg, confirming=True)),
                scan_seq=(frame.get("scan") or {}).get("seq"),
                scan_lapse=lapse,
            )
            if (m.state == "RETRY" and m.recheck_until and m.trial and self.resident
                    and not blocked and not gap and not r.issue() and r.stopped()
                    and m.since is not None and now - m.since >= .5
                    and frame.get(side + "_clear") is True and key == self.key):
                r = replace(r, path_ready=self.path_available(m, now, r.pose))
            if new:
                if self.plan_archive is not None:
                    self.plan_archive.context = dict(id=self.key, bay=m.bay, state="STARTING", index=0)
                m.start(now, r)
            else:
                m.tick(now, r, abort=key != self.key or not allowed, continue_trial=advance,
                       trial_hold=bool(gap))
            self.status = dict(
                id=self.key,
                bay=m.bay,
                dwell=dwell_settings(m.legs),
                state=m.state,
                index=m.index,
                detail=m.events[-1]["message"],
                elapsed=round(m.elapsed, 1),
            )
            if m.trial:
                self.status["trial"] = True
                if gap and m.state in TRIAL_HOLD_STATES:
                    self.status["trial_hold"] = gap
                    self.status["detail"] = "保持停车，等待恢复 · " + hold_detail(gap, m.leg.speed < 0)
                    if m.state == "AWAITING":
                        self.status["detail"] += "，恢复后请重新确认"
                if m.state == "RETRY" and m.recheck_until and not gap:
                    self.status["detail"] = "全局规划无路 · 停车复核定位，查询可行路径"
                if m.state in RESUME_STATES:
                    self.status.update(hold_id=m.hold_id, next_name=m.leg.name)
                    plan = m.state == "PLAN_HOLD"
                    if gap or m.hold_issue:
                        reason = hold_detail(gap, m.leg.speed < 0) if gap else m.hold_issue
                        label = "全局规划无路" if plan else "近障停车"
                        self.status.update(confirmation_issue=reason, detail=label + " · " + reason)
                    elif plan:
                        self.status["detail"] = "全局规划无路，核实路线后可重试「" + m.leg.name + "」"
                    else:
                        self.status["detail"] = "净空已恢复，点击继续「" + m.leg.name + "」"
                if m.state == "AWAITING":
                    next_leg = m.legs[m.index + 1]
                    self.status["next_name"] = next_leg.name
                    if not waiting:  # arrived during this tick
                        checkpoint_issue = segment_issue(frame, next_leg, confirming=True)
                    if checkpoint_issue and not gap:
                        self.status["confirmation_issue"] = checkpoint_issue
                        self.status["detail"] = checkpoint_issue + "，保持停车，恢复后请重新确认"
                if m.state in TRIAL_HOLD_STATES and getattr(m, "sample_hold", ""):
                    self.trial_waiting = True
                    self.status["trial_hold"] = m.sample_hold
                    self.status["detail"] = "保持停车，复核观测 · " + m.sample_hold
                    if m.state in RESUME_STATES or m.state == "AWAITING":
                        self.status["confirmation_issue"] = m.sample_hold
            self.trace(frame)
            if m.state in TERMINAL:
                try:
                    self.planner.close()
                except Exception as exc:
                    self.status["detail"] += (
                        "，需核查全局规划和 TEB 参数恢复 · " + type(exc).__name__
                    )
                self.planner = self.mission = None
            return self.status
