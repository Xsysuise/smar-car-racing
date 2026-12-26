"""Vehicle side of a single, explicitly confirmed move_base run."""

import math
import threading
import time

from competition import course
from competition.mission import TERMINAL, Mission, Reading
from competition.move_base import MoveBase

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
    if frame.get("preview"):
        errors.append("当前为隔离导航预览，速度未接底盘")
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
    # Require direct observations across the rear corridor, including both edges.
    if not scan or not scan.get("mount"):
        return False
    x, y, t = scan["mount"]
    # A 0.60 m body needs 0.30 m to the rear + 0.06 m stopping margin.
    # Requiring 0.65 m here would also reject the wall behind a parked car.
    seen = set()
    for i, mm in enumerate(scan["mm"]):
        angle = t + scan["angle"] + i * scan["step"]
        c, s = math.cos(angle), math.sin(angle)
        if c >= -0.01 or not mm:
            continue
        d = mm * 0.001
        if x + d * c < 0 and x + d * c >= -0.36 and abs(y + d * s) < 0.17:
            return False
        lateral = y + (-0.36 - x) * s / c
        if -0.16 <= lateral < 0.16 and x + d * c < -0.36:
            seen.add(int((lateral + 0.16) / 0.04))
    return len(seen) == 8


class Planner:
    def __init__(self):
        import actionlib
        import rospy
        from dynamic_reconfigure.client import Client
        from move_base_msgs.msg import MoveBaseAction

        self.client = actionlib.SimpleActionClient("/move_base", MoveBaseAction)
        if not self.client.wait_for_server(rospy.Duration(0.4)):
            raise RuntimeError("move_base 连接超时")
        self.local = Client(TEB, timeout=0.5)
        self.global_planner = Client(GLOBAL, timeout=0.5)
        self.original = {}
        self.nav = MoveBase(self.client, self.apply)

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


class Run:
    def __init__(self, planner_factory=Planner):
        self.factory = planner_factory
        self.planner = self.mission = None
        self.status = {}
        self.lock = threading.RLock()
        self.deadline = 0
        self.key = None

    def owns(self, goal=None):
        mission, planner = self.mission, self.planner
        if not mission or not mission.active or not planner:
            return False
        if goal is None:
            return True
        handle = planner.client.gh
        return bool(
            goal and handle and handle.comm_state_machine.action_goal.goal_id.id == goal
        )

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

    def cancel(self, why):
        with self.lock:
            if self.mission and self.mission.state not in TERMINAL:
                self.mission.fail(why, abort=True)

    def watchdog(self):
        if self.mission and time.monotonic() > self.deadline:
            self.cancel("控制心跳中断")

    def close(self):
        self.cancel("退出观测")
        if self.planner:
            self.planner.close()

    def step(self, request, frame, travel, allowed):
        with self.lock:
            if self.unconfirmed:
                return self.status
            key = request.get("id") if request else None
            now = time.monotonic()
            new = (
                isinstance(key, str)
                and key.strip()
                and self.key != key
                and self.mission is None
            )
            if new:
                self.key = key
                self.status = dict(id=key, state="FAILED", detail="车端预检未通过")
                if not allowed or blockers(frame) or request.get("launch") is not True:
                    return self.status
                try:
                    self.planner = self.factory()
                    self.mission = Mission(request["bay"], self.planner.nav)
                except (
                    Exception
                ) as exc:  # ROS transport, actionlib and dynamic_reconfigure errors
                    self.status["detail"] = (
                        "无法连接导航或规划器参数服务 · " + type(exc).__name__
                    )
                    return self.status
                if time.monotonic() - now > 0.25:
                    self.mission = None
                    self.planner.close()
                    self.planner = None
                    self.status["detail"] = "启动耗时过长，请重新核验定位"
                    return self.status
            m = self.mission
            if not m:
                return self.status
            self.deadline = now + 0.45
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
                rear_clear(frame["scan"]),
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
