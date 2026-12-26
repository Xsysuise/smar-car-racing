"""Vehicle side of a single, explicitly confirmed move_base run."""

from concurrent.futures import Future
import threading
import time

from competition import course
from competition.mission import TERMINAL, Mission, Reading
from competition.move_base import MoveBase

from .quality import axis_issue, corridor_clear

# SHA-256 of ROS trinary grid bytes after checking frame, origin, size and resolution.
GRID = "7a9d66baec89a928064c71ec849630146915b070a9d495dfda43e83d91f91144"
TEB = "/move_base/TebLocalPlannerROS"
GLOBAL = "/move_base/GlobalPlanner"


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


def blockers(frame, starting=True):
    errors = []
    if not course.CALIBRATED or not frame.get("calibrated"):
        errors.append("赛道标定待实车复核")
    if not frame.get("planner"):
        errors.append("move_base 未连接")
    elif not frame.get("global_planner"):
        errors.append("全局规划参数服务未就绪")
    elif not frame.get("teb"):
        errors.append("TEB 未就绪")
    elif not frame.get("costmap"):
        errors.append("避障地图过期")
    if frame.get("scan_issue"):
        errors.append(frame["scan_issue"])
    if frame.get("via_conflict"):
        errors.append("TEB 途经点存在其他发布者")
    if frame.get("localization_issue"):
        errors.append(frame["localization_issue"])
    if starting and frame.get("front_clear") is False:
        errors.append("前向净空或扫描覆盖不足")
    if frame.get("preview"):
        errors.append("当前为隔离导航预览，速度未接底盘")
    elif frame.get("route") == "shared":
        errors.append("共享 ROS 仅允许手动交接，自动驾驶需本组 11321")
    elif not frame.get("exclusive"):
        errors.append("导航未独占底盘")
    if frame.get("grid") != GRID or not frame.get("mapped"):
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


def segment_issue(frame, leg):
    if leg.speed > 0 and frame.get("front_clear") is False:
        return "前向净空或扫描覆盖不足"
    if leg.speed < 0 and frame.get("rear_clear") is False:
        return "后向净空或扫描覆盖不足"
    return axis_issue(frame.get("amcl_covariance"), leg)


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
        )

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

    def __init__(self, factory, bay, deadline):
        self.bay, self.deadline = bay, deadline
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
        self.pending = None
        self.revoked = False
        self.emergency = None
        self.authorized = lambda key: True
        self.check_sensors = lambda leg: True

    @property
    def busy(self):
        return self.pending is not None or self.mission is not None

    def permitted(self):
        # MoveBase calls this after dynamic_reconfigure, just before send_goal.
        m = self.mission
        return bool(
            m and m.active and not self.revoked and self.authorized(self.key)
            and time.monotonic() < self.deadline and self.check_sensors(m.leg)
            and not self.revoked and self.authorized(self.key)
            and time.monotonic() < self.deadline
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
        self.status = dict(id=self.key, state="ABORTED", detail=reason)
        pending.discard()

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
                    self.cancel("控制授权或心跳中断")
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

    def step(self, request, frame, travel, allowed, *, received=None):
        with self.lock:
            if self.unconfirmed:
                return self.status
            key = request.get("id") if request else None
            now = time.monotonic()
            # Only a new SSH packet can renew the lease. Timer ticks supply
            # the original receipt time and cannot manufacture a heartbeat.
            received = now if received is None else received
            new = (
                isinstance(key, str)
                and key.strip()
                and self.key != key
                and not self.busy
            )
            if new:
                self.key = key
                self.emergency = None
                self.revoked = False
                self.status = dict(id=key, state="FAILED", detail="车端预检未通过")
                if (
                    not allowed or blockers(frame) or request.get("launch") is not True
                    or request.get("bay") not in ("A", "B")
                    or not 0 <= now - received < 0.28
                ):
                    return self.status
                self.deadline = received + 0.45
                if self.background:
                    self.pending = Warmup(self.factory, request["bay"], now + 2.0)
                    self.status = dict(id=key, state="STARTING", detail="连接规划器并复核起点")
                    return self.status
            if self.pending:
                p = self.pending
                if (
                    key != self.key or not allowed or self.revoked
                    or now >= min(p.deadline, self.deadline)
                    or request.get("bay") != p.bay or blockers(frame)
                    or not self.authorized(self.key)
                ):
                    self.abort_warmup("启动授权过期或车辆状态改变")
                    return self.status
                self.deadline = received + 0.45
                if not p.result.done():
                    return self.status
                new = True
            if new:
                pending, self.pending = self.pending, None
                try:
                    self.planner = pending.result.result() if pending else self.factory()
                    self.planner.nav.permitted = self.permitted
                    self.mission = Mission(request["bay"], self.planner.nav)
                except Exception as exc:
                    self.status = dict(
                        id=key, state="FAILED",
                        detail="无法连接导航或规划器参数服务 · " + type(exc).__name__,
                    )
                    if self.planner:
                        self.planner.close()
                        self.planner = None
                    return self.status
                if time.monotonic() - now > 0.25 or self.revoked or not self.authorized(key):
                    self.mission = None
                    self.planner.close()
                    self.planner = None
                    self.status = dict(id=key, state="FAILED", detail="请重新核验定位和授权")
                    return self.status
            m = self.mission
            if not m:
                return self.status
            if now >= self.deadline:
                self.revoked = True
            if key == self.key and not self.revoked:
                self.deadline = received + 0.45
            allowed = allowed and not self.revoked and self.authorized(self.key)
            issue = frame.get("localization_issue") or segment_issue(frame, m.leg)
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
            r = Reading(
                course.Pose(*(frame.get("mapped") or [0.0, 0.0, 0.0])),
                frame.get("v") or 0.0,
                frame.get("w") or 0.0,
                travel,
                frame.get("pose_age", 99),
                frame["scan_age"],
                odom_age,
                allowed and not blockers(frame, False),
                frame["grid"] == GRID,
                frame["costmap"],
                frame["rear_clear"] if "rear_clear" in frame else rear_clear(frame["scan"]),
                scan_seq=(frame.get("scan") or {}).get("seq"),
            )
            if new:
                m.start(now, r)
            else:
                m.tick(now, r, abort=key != self.key or not allowed)
            self.status = dict(
                id=self.key,
                state=m.state,
                index=m.index,
                detail=m.events[-1]["message"],
                elapsed=round(m.elapsed, 1),
            )
            if m.state in TERMINAL:
                try:
                    self.planner.close()
                except Exception as exc:
                    self.status["detail"] += (
                        "，需核查全局规划和 TEB 参数恢复 · " + type(exc).__name__
                    )
                self.planner = self.mission = None
            return self.status
