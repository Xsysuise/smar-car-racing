"""On-demand SSH view stream. A passive subscriber until an explicit manual lease."""

import hashlib
import json
import math
import os
import select
import sys
import threading
import time
from collections import deque
from dataclasses import dataclass
from pathlib import Path

from .agent import master_pid
from .gate import PLANNER_INPUT, VelocityGate
from .handover import SERVICE_ERRORS, Handover, speeds
from .lidar import g6_issue
from .navigation import GLOBAL, TEB, Planner, Run, blockers, course, scan_lapse, segment_issue, stopped
from .quality import corridor_clear, map_issue, planar_covariance
from .runtime import VehicleLoop
from .signals import orientation
from .storage import PROFILES
from .trial import CORRECTION, TrialScans, trial_graph, fusion_ok, epoch, projected_uncertainty

# Ackermann vehicle: change steering only in combination with forward/reverse.
KEYS = {
    "w": (1, 0),
    "wa": (1, 1),
    "wd": (1, -1),
    "s": (-1, 0),
    "sa": (-1, 1),
    "sd": (-1, -1),
}
CONVERTER = "/cmd_vel_to_ackermann_cmd_node"
DRIVER = "/scorpio_base_driver"
WEB = "/web_teleop"
PLANNER = "/move_base"


def pose(p, q):
    yaw, _, _ = orientation(q)
    if yaw is not None and all(math.isfinite(v) for v in (p.x, p.y)):
        return [round(p.x, 5), round(p.y, 5), math.radians(yaw)]


def grid_id(msg):
    m = msg.info
    p = pose(m.origin.position, m.origin.orientation)
    if (
        msg.header.frame_id.strip("/") != "map"
        or (m.width, m.height) != (384, 384)
        or abs(m.resolution - 0.05) > 1e-6
        or p != [-10.0, -10.0, 0.0]
        or len(msg.data) != 384 * 384
    ):
        return "different"
    return hashlib.sha256(bytes(v & 255 for v in msg.data)).hexdigest()


def stamp_age(stamp, now):
    delay = now - stamp
    return delay if stamp > 0 and -0.1 <= delay < 60 else 99.0


class Manual:
    """Only renew a fresh, explicit input. Watchdog runs outside the SSH read loop."""

    def __init__(self, publish, clock=time.monotonic):
        self.lock = threading.Lock()
        self.publish, self.clock = publish, clock
        self.until = 0
        self.active = False
        self.paused = False
        self.authorized = lambda: True

    def update(self, key="", safe=False, linear=0.10, angular=0.24, *, received=None):
        with self.lock:
            if not key:
                self.paused = False
            if key in KEYS and safe and not self.paused and self.authorized():
                linear, angular = speeds(linear, angular)
                direction, steer = KEYS[key]
                self.active = True
                self.until = self.clock() + 0.29 if received is None else received + VehicleLoop.MANUAL_COMMAND
                self.publish(linear * direction, angular * steer * direction)
            elif self.active:
                self.publish(0.0, 0.0)
                self.active = False

    def pause(self):
        with self.lock:
            self.paused = True
            if self.active:
                self.publish(0.0, 0.0)
                self.active = False

    def watchdog(self):
        with self.lock:
            if self.active and (self.clock() >= self.until or not self.authorized()):
                self.publish(0.0, 0.0)
                self.active = False
                self.paused = True


class Reader:
    def __init__(self, ros, tf):
        self.ros, self.tf = ros, tf
        self.last_scan = self.odom = self.amcl = self.grid = None
        self.stamps = deque(maxlen=200)
        self.require_fusion = False
        self.trial = False
        self.correction = None
        self.map_history = deque(maxlen=16)
        self.twist_history = deque(maxlen=32)
        self.turns = TrialScans()
        self.fusion = None
        self.shared = None
        self.last_web = self.last_status = -math.inf
        self.planner_idle = False
        self.active_goal = None
        self.conflict_reason = "正在确认控制权"
        self.conflict_until = time.monotonic() + 1
        self.seq = 0
        self.travel = 0.0
        self.costmap = None
        self.distance = self.turn = 0.0
        self.run = Run(lambda: Planner(self.tf))

    def scan(self, msg):
        if (
            not 1 <= len(msg.ranges) <= 8192
            or not all(
                map(
                    math.isfinite,
                    (msg.angle_min, msg.angle_increment, msg.range_min, msg.range_max),
                )
            )
            or not msg.angle_increment
        ):
            return
        now = time.monotonic()
        self.seq += 1
        self.stamps.append(now)
        mm = [
            round(d * 1000)
            if 0 < d <= 100 and msg.range_min <= d <= msg.range_max
            else 0
            for d in msg.ranges
        ]
        record = (
            msg.header,
            now,
            dict(
                seq=self.seq,
                mm=mm,
                angle=msg.angle_min,
                step=msg.angle_increment,
                issue=g6_issue(msg.scan_time, msg.time_increment, len(mm)),
            ),
        )

        if self.trial:
            if (msg.header.frame_id.strip("/") == "laser_frame"
                    and (getattr(msg, "_connection_header", None) or {}).get("callerid") == "/ydlidar_lidar_publisher"
                    and .07 <= msg.scan_time <= .18):
                self.turns.push(msg.header.stamp.to_sec(), record[2], self.odom)
            else:
                self.turns.turns.clear()
        self.last_scan = record

    def fusion_status(self, msg):
        try:
            state = json.loads(msg.data)
            if (msg._connection_header.get("callerid") == "/race_fusion" and isinstance(state, dict)
                    and type(state.get("stamp")) in (int, float) and math.isfinite(state["stamp"])
                    and isinstance(state.get("scan_issue"), str)):
                self.fusion = (time.monotonic(), state)
                return
        except (AttributeError, ValueError, TypeError, OverflowError):
            pass
        self.fusion = None

    def check_fusion(self, frame, now, wall):
        recent = self.fusion
        if recent and recent[0] > now:
            # The callback may have completed while this frame was assembled.
            now, wall = time.monotonic(), self.ros.get_time()
        frame.pop("fusion", None)
        if (not recent or not 0 <= now - recent[0] <= 0.5
                or not 0 <= wall - recent[1]["stamp"] <= 0.5):
            frame["localization_issue"] = "轮速与 IMU 融合状态不可用"
            return
        state = recent[1]
        # The operator can inspect live scan coverage while EKF initializes.
        frame["fusion"] = state
        if state.get("ready") is not True:
            frame["localization_issue"] = "轮速与 IMU 融合状态不可用"
        elif state.get("continuity") is not True:
            frame["localization_issue"] = "轮速或 IMU 曾中断，需停稳后重建里程计并重新定位"
        if state["scan_issue"] and not frame["scan_issue"]:
            frame["scan_issue"] = state["scan_issue"]

    def odometry(self, msg):
        if self.require_fusion and msg._connection_header.get("callerid") != "/race_fusion":
            return
        p, twist = msg.pose.pose, msg.twist.twist
        if (
            msg.header.frame_id.strip("/") == "odom"
            and msg.child_frame_id.strip("/") == "base_footprint"
            and all(map(math.isfinite, (twist.linear.x, twist.angular.z)))
        ):
            if self.odom:
                dt = msg.header.stamp.to_sec() - self.odom[0].stamp.to_sec()
                if 0 < dt < 0.45:
                    self.travel += dt * (self.odom[3] + twist.linear.x) * 0.5
                    self.distance += dt * (abs(self.odom[3]) + abs(twist.linear.x)) * 0.5
                    self.turn += dt * (abs(self.odom[4]) + abs(twist.angular.z)) * 0.5
            if self.trial:
                self.twist_history.append((msg.header.stamp.to_sec(),
                                           planar_covariance(getattr(msg.twist, "covariance", None))))
            self.odom = (
                msg.header,
                time.monotonic(),
                pose(p.position, p.orientation),
                twist.linear.x,
                twist.angular.z,
            )

    def corrected(self, msg):
        if (msg._connection_header.get("callerid") == "/trial_anchor" and msg.frame_id == "map"):
            stamp = msg.stamp.to_sec()
            previous = self.correction
            origin = previous[2:] if previous and stamp == previous[1] else (self.distance, self.turn)
            self.correction = (time.monotonic(), stamp, *origin)

    def localize(self, msg):
        p = msg.pose.pose
        if msg.header.frame_id.strip("/") == "map":
            if self.amcl and msg.header.stamp.to_sec() <= self.amcl[0].stamp.to_sec():
                return
            self.amcl = (
                msg.header,
                time.monotonic(),
                pose(p.position, p.orientation),
                planar_covariance(getattr(msg.pose, "covariance", None)),
                self.distance,
                self.turn,
            )
            if self.trial and (getattr(msg, "_connection_header", None) or {}).get("callerid") == "/amcl":
                self.map_history.append((msg.header.stamp.to_sec(), self.amcl[3], self.distance))

    def transform(self, parent, child):
        try:
            t = self.tf.lookup_transform(parent, child, self.ros.Time(0))
        except (LookupError, RuntimeError, self.tf_error):
            return None, 0
        return pose(
            t.transform.translation, t.transform.rotation
        ), t.header.stamp.to_sec()

    def command(self, msg):
        source = msg._connection_header.get("callerid")
        if source == WEB:
            self.last_web = time.monotonic()
        if source == self.ros.get_name():
            return
        # Direct move_base output, including a zero, is never the gated team path.
        if (
            source == WEB
            and self.shared
            and self.shared.observe(msg.linear.x, msg.angular.z)
        ):
            return
        self.conflict_reason = "其他控制源活动中 · " + str(source)
        self.conflict_until = max(self.conflict_until, time.monotonic() + 1.0)

    def steering(self, msg):
        source = msg._connection_header.get("callerid")
        if source != CONVERTER:
            self.conflict_reason = "其他转向控制源 · " + str(source)
            self.conflict_until = max(self.conflict_until, time.monotonic() + 1.0)

    def goal(self, msg):
        # Catch a new external action before the next periodic status array.
        if msg._connection_header.get("callerid") != self.ros.get_name():
            self.conflict_reason = "其他控制源下发了导航目标"
            self.conflict_until = max(self.conflict_until, time.monotonic() + 2.0)

    def nav(self, msg):
        active = [x for x in msg.status_list if x.status in (0, 1, 6, 7)]
        if getattr(msg, "_connection_header", {}).get("callerid") == PLANNER:
            self.planner_idle = not active
            self.active_goal = (
                getattr(getattr(active[0], "goal_id", None), "id", None)
                if len(active) == 1 and active[0].status == 1 else None
            )
            self.last_status = time.monotonic()
        if any(
            not self.run.owns(getattr(getattr(x, "goal_id", None), "id", ""))
            for x in active
        ):
            self.conflict_reason = "导航目标正在执行"
            self.conflict_until = time.monotonic() + 2.0

    def snapshot(self):
        # Read the receipt before the clock. The 20 Hz callback can run in
        # the middle of scan projection, making an older clock look invalid.
        c = self.correction
        now, wall = time.monotonic(), self.ros.get_time()

        def age(record):
            return (
                max(now - record[1], stamp_age(record[0].stamp.to_sec(), wall), 0.0)
                if record
                else 99.0
            )

        scan, odom, amcl = self.last_scan, self.odom, self.amcl
        sa, oa = age(scan), age(odom)
        points = None
        # Display timing is independent of both motion gates.
        if sa <= 3.0:
            mount, _ = self.transform("base_footprint", scan[0].frame_id.strip("/"))
            points = dict(scan[2], mount=mount)
        mapped, stamp = self.transform("map", "base_footprint")
        method = "TF"
        if stamp_age(stamp, wall) > 0.5 or not mapped:
            mapped = amcl[2] if age(amcl) <= 0.5 else None
            method = "AMCL"
        amcl_age = age(amcl)
        covariance = amcl[3] if amcl and amcl[2] else None
        issue = map_issue(
            amcl_age, covariance, self.distance - amcl[4] if amcl else 0.0,
            self.turn - amcl[5] if amcl else 0.0,
        )
        hz = sum(t >= now - 3 for t in tuple(self.stamps)) / 3
        frame = dict(
            scan=points,
            amcl_age=round(amcl_age, 3),
            amcl_covariance=covariance,
            amcl_issue=issue,
            localization_issue=issue,
            front_clear=corridor_clear(points, 1) if sa <= 0.75 else None,
            rear_clear=corridor_clear(points, -1) if sa <= 0.75 else None,
            scan_age=round(sa, 3),
            scan_issue=scan[2].get("issue", "") if scan else "",
            hz=round(hz, 1),
            odom_age=round(oa, 3),
            odom=odom[2] if oa <= 0.5 else None,
            v=odom[3] if oa <= 0.5 else None,
            w=odom[4] if oa <= 0.5 else None,
            grid=self.grid,
            calibrated=course.CALIBRATED,
            pose_age=max(0.0, stamp_age(stamp, wall)) if method == "TF" else age(amcl),
            costmap=age(self.costmap) <= 0.75,
            costmap_age=age(self.costmap),
            mapped=mapped,
            method=method if mapped else None,
            conflict=now < self.conflict_until,
            conflict_reason=self.conflict_reason if now < self.conflict_until else "",
        )
        if self.require_fusion:
            self.check_fusion(frame, now, wall)
            if self.trial:
                self.turns.qualify(frame, wall, self.run.busy)
                frame["correction_age"] = stamp_age(c[1], wall) if c and 0 <= now-c[0] <= .25 else 99.
                frame["anchor_stamp"] = c[1] if c else 0.
                frame["uncorrected_distance"] = self.distance - c[2] if c else 99.
                frame["uncorrected_turn"] = self.turn - c[3] if c else 99.
                if (self.run.mission and self.run.mission.leg.axis_limit and c and amcl
                        and amcl[0].stamp.to_sec() > c[1] + 1e-6):
                    fix = next((p for p in reversed(tuple(self.map_history))
                                if abs(p[0] - c[1]) < 1e-6), None)
                    frame["tracking_covariance"] = projected_uncertainty(
                        fix[1], [v for ts, v in tuple(self.twist_history) if ts >= c[1]],
                        frame["correction_age"], self.distance - fix[2]) if fix else None
                if method != "TF":
                    frame["localization_issue"] = "缺少融合地图变换"
        guard = getattr(self, "localization_guard", None)
        if guard and self.run.busy:
            guard(frame)
        return frame


def odometry_ready(frame):
    odom = frame.get("odom")
    return bool(
        isinstance(odom, (list, tuple))
        and len(odom) == 3
        and type(frame.get("odom_age")) in (int, float)
        and 0 <= frame.get("odom_age", 99) <= 0.4
        and all(
            type(x) in (float, int) and math.isfinite(x)
            for x in (*odom, frame.get("v"), frame.get("w"))
        )
        and frame.get("conflict") is False
    )


def manual_ready(frame):
    """Permission to request the manual route, before a publisher is connected."""
    return frame.get("bridge") is True and odometry_ready(frame)


def ready(frame, *, running=False):
    """A stale but valid last frame may only enter an existing mission's stop path."""
    scan = frame.get("scan")
    age = frame.get("scan_age", 99)
    return bool(
        odometry_ready(frame)
        and scan
        and not frame.get("scan_issue")
        and scan.get("mount")
        and any(scan.get("mm", ()))
        and (
            0 <= age <= 0.75
            or (
                running
                and 0.75 < age < 3.0
                and type(scan.get("seq")) is int
                and scan["seq"] > 0
            )
        )
    )


@dataclass(frozen=True)
class Topology:
    bridge: bool = False
    planner: bool = False
    global_planner: bool = False
    preview: bool = False
    teb: bool = False
    exclusive: bool = False
    web: bool = False
    via_conflict: bool = False
    problem: str = ""
    trial: bool = False


def topology(ros, shared, local_publisher=False):
    """Check both halves of the command path, independent of the display topics."""
    code, _, state = ros.get_master().getSystemState()
    if code != 1:
        return Topology(problem="无法核实底盘连接")
    pubs, subs, services = map(dict, state)
    sources = set(pubs.get("/cmd_vel", ()))
    steering = set(pubs.get("/ackermann_cmd", ()))
    statuses = set(pubs.get("/move_base/status", ()))
    chain = (
        CONVERTER in subs.get("/cmd_vel", ())
        and CONVERTER in steering
        and DRIVER in subs.get("/ackermann_cmd", ())
    )
    planner = statuses == {PLANNER} and PLANNER in subs.get("/move_base/goal", ())
    teb = (
        planner
        and TEB + "/set_parameters" in services
        and ros.get_param("/move_base/base_local_planner", "")
        == "teb_local_planner/TebLocalPlannerROS"
    )
    global_planner = (
        planner
        and GLOBAL + "/set_parameters" in services
        and ros.get_param("/move_base/base_global_planner", "")
        == "global_planner/GlobalPlanner"
    )
    preview_topic = "/xsysuise_racing/preview/cmd_vel"
    preview = PLANNER in pubs.get(preview_topic, ())
    gated = (
        not shared and not preview and PLANNER not in sources
        and set(pubs.get(PLANNER_INPUT, ())) == {PLANNER}
        and set(subs.get(PLANNER_INPUT, ())) == {ros.get_name()}
    )
    web = WEB in sources
    allowed = set()
    if shared:
        # Preserve the idle shared graph, but never permit direct team output.
        allowed.update((WEB, PLANNER))
    elif local_publisher:
        allowed.add(ros.get_name())
    other = (sources - allowed) | (steering - {CONVERTER}) | (statuses - {PLANNER})
    problem = ""
    if other:
        problem = "其他控制源已注册 · " + "、".join(sorted(other))
    elif preview and (subs.get(preview_topic) or PLANNER in sources):
        problem = "预览速度被订阅或接入底盘"
    elif (PLANNER in sources or statuses) and not planner:
        problem = "无法核实 move_base 目标"
    elif shared and web:
        timeout = ros.get_param(WEB + "/command_timeout", None)
        if not (
            ros.get_param(WEB + "/port", None) == 8080
            and ros.get_param(WEB + "/bind_host", "") == "127.0.0.1"
            and type(timeout) in (float, int)
            and 0 < timeout <= 0.5
        ):
            problem = "共享遥控配置不符"
    return Topology(
        bridge=chain and (not shared or web),
        planner=planner,
        teb=teb,
        global_planner=global_planner,
        preview=preview,
        exclusive=chain and planner and gated and not problem,
        trial=gated and trial_graph(ros, pubs, subs),
        web=web,
        via_conflict=bool(set(pubs.get(TEB + "/via_points", ())) - {ros.get_name()}),
        problem=problem,
    )


class Controller:
    """One vehicle-side arbiter. A mode switch never tears down the Reader."""

    def __init__(self, reader, enabled, make_publisher, twist):
        self.reader, self.enabled = reader, enabled
        self.shared = reader.shared
        self.make_publisher, self.twist = make_publisher, twist
        self.publisher = None
        self.drive = Manual(self.shared.send if self.shared else self.send)
        self.graph = Topology()
        self.refresh = 0
        self.last = -math.inf
        self.armed = False
        self.interrupted = False
        self.pending = self.stationary_since = None
        self.locked_at = 0
        self.request = None
        self.autonomous = False
        reader.run.check_sensors = self.check_sensors
        self.assessment = None
        self.gate = (
            VelocityGate(make_publisher, twist, self.permission, self.revoke)
            if enabled and not self.shared else None
        )
        if self.gate:
            reader.run.prepare_trial = self.gate.prepare_trial

    def revoke(self, reason):
        self.reader.conflict_reason = reason
        self.reader.conflict_until = time.monotonic() + 1.0
        self.reader.run.revoked = True

    def permission(self, now):
        # Runs in subscriber and watchdog callbacks. No master calls or FSM lock.
        reader = self.reader
        run = reader.run
        m = run.mission
        goal = getattr(reader, "active_goal", None)
        trial = getattr(m, "trial", False) is True
        if (
            not (course.CALIBRATED or trial) or not m or m.state != "NAVIGATING"
            or not goal or run.revoked or now >= run.deadline
            or not run.authorized(run.key) or not run.owns(goal)
            or now < reader.conflict_until or now - reader.last_status > 0.5
            or self.drive.active or self.publisher is not None
            or not self.assessment
        ):
            return None
        sampled, frame = self.assessment
        if trial != (frame.get("trial") is True) or (trial and getattr(run, "trial_hold_until", None) is not None):
            return None
        lag = now - sampled
        # A fusion callback may have revoked the scan since the 10 Hz sample.
        # Recheck its receipt and source timestamps on every write/watchdog,
        # using only local data (no master lookup or transform resolution).
        if getattr(reader, "require_fusion", False):
            latest = {"scan_issue": ""}
            reader.check_fusion(latest, now, reader.ros.get_time())
            if trial:
                fusion = latest.get("fusion")
                if (self.gate.publisher.get_num_connections() < 2 or not fusion_ok(fusion)
                        or reader.turns.confirmed != epoch(fusion)
                        or frame.get("scan_age", 99) + lag > .46):
                    return None
            elif latest["scan_issue"] or latest.get("localization_issue"):
                return None
        if (
            not 0 <= lag <= 0.22 or frame.get("trial_hold") or blockers(frame, False)
            or not ready(frame) or segment_issue(frame, m.leg)
            or frame["odom_age"] + lag > 0.40
            or frame["scan_age"] + lag > 0.75
            or frame.get("costmap_age", 0) + lag > 0.75
            or (trial and frame.get("map_verified") is not True)
            or (not trial and frame.get("amcl_age", 0) + lag > 5.0)
            or frame.get("pose_age", 99) + lag > 0.5
        ):
            return None
        return goal, m.leg

    def reconcile(self):
        if not self.gate or self.gate.publisher is None:
            return
        self.gate.watchdog()
        if not self.reader.run.busy:
            self.gate.close()
            self.refresh = 0

    def check_sensors(self, leg):
        # Re-sample immediately before each goal, including segment changes.
        if not self.gate or self.publisher is not None or not self.gate.connect():
            return False
        frame = self.sample(True)
        if frame.get("trial") and self.gate.publisher.get_num_connections() < 2:
            return False
        state = self.reader.run.mission.state
        return bool(
            ready(frame) and not frame.get("trial_hold") and not blockers(frame, state == "CHECK")
            and (not frame.get("trial") or frame.get("map_verified") is True)
            and (state not in ("SCAN_HOLD", "AWAITING") or (frame["odom_age"] <= 0.25 and stopped(frame)))
            and frame.get("pose_age", 99) <= 0.5
            and not segment_issue(frame, leg)
        )

    def send(self, linear, angular):
        msg = self.twist()
        msg.linear.x, msg.angular.z = linear, angular
        self.publisher.publish(msg)

    def release(self):
        self.drive.update()
        self.armed = False
        if self.publisher is not None:
            time.sleep(0.04)  # Flush the release before disconnecting.
            self.publisher.unregister()
            self.publisher = None
            self.refresh = 0

    def sample(self, refresh):
        r = self.reader
        if self.enabled and (refresh or time.monotonic() >= self.refresh):
            local = self.publisher is not None or bool(self.gate and self.gate.publisher)
            self.graph = topology(r.ros, bool(self.shared), local)
            if getattr(r, "require_fusion", False) is True:
                r.trial = self.autonomous and self.graph.trial is True
            self.refresh = time.monotonic() + 0.5
        g = self.graph
        problem = g.problem
        web = self.shared and g.web
        if web and not problem and not self.shared.check():
            problem = self.shared.reason
        frame = r.snapshot()
        now = time.monotonic()
        if g.planner and now - r.last_status > 1.0:
            problem = "等待 move_base 目标状态"
        if problem:
            frame.update(conflict=True, conflict_reason=problem)
        # Registration alone does not mean web_teleop is driving. A new
        # command (even zero) while move_base runs revokes its exclusivity.
        quiet = not web or (self.shared.idle() and now - r.last_web > 0.5)
        frame.update(
            route="shared" if self.shared else "team" if self.enabled else "off",
            bridge=g.bridge,
            planner=g.planner,
            teb=g.teb,
            via_conflict=g.via_conflict,
            global_planner=g.global_planner,
            preview=g.preview,
            exclusive=g.exclusive
            and quiet
            and not self.drive.active
            and not frame["conflict"],
        )
        self.assessment = (now, frame)
        return frame

    def review_stop(self, frame, cmd, manual, fresh, now):
        """Require a new idle planner status and stable odometry after a failed cancel."""
        r = self.reader
        pending = r.run.status["id"] if r.run.unconfirmed else None
        ack = cmd.get("ackStop")
        if pending != self.pending:
            self.pending, self.locked_at, self.stationary_since = pending, now, None
        frame.update(unconfirmed=pending, can_ack_stop=False)
        if not pending:
            if ack is not None:
                frame.update(conflict=True, conflict_reason="停车复核任务不匹配")
            return
        safe = (
            fresh
            and manual_ready(frame)
            and frame["odom_age"] <= 0.25
            and stopped(frame)
            and (
                not self.graph.planner
                or (r.planner_idle and r.last_status > self.locked_at)
            )
            and (not self.shared or (self.shared.idle() and now - r.last_web > 0.5))
        )
        if not safe:
            self.stationary_since = None
        elif self.stationary_since is None:
            self.stationary_since = now
        elif now - self.stationary_since >= 0.3:
            frame["can_ack_stop"] = True
            if (
                manual
                and cmd.get("key", "") == ""
                and ack == pending
                and r.run.acknowledge(ack)
            ):
                frame.update(unconfirmed=None, can_ack_stop=False, mission=r.run.status)
                return
        if not frame["conflict"]:
            frame.update(
                conflict=True, conflict_reason="自动驾驶停车未确认，请现场核查"
            )
        frame["exclusive"] = False

    def observe(self, intervention=""):
        """Read a resident run without driving the state machine from SSH."""
        frame = self.sample(False)
        frame.update(mission=self.reader.run.status.copy(), connected=False,
                     driving=self.drive.active, intervention=intervention)
        self.review_stop(frame, {}, False, True, time.monotonic())
        return frame

    def pause_manual(self):
        """Brake without dropping the publisher. Only a fresh neutral command resumes."""
        self.drive.pause()
        frame = self.observe("手动输入已超时，已停车，请松开方向键")
        if (self.armed and not self.interrupted and not self.reader.run.busy
                and manual_ready(frame) and self.publisher is not None
                and self.publisher.get_num_connections()
                and 0 <= time.monotonic() - self.last < VehicleLoop.MANUAL_OWNER):
            frame.update(connected=True, driving=False, manualPaused=True)
        else:
            self.release()
            self.interrupted = True
        return frame

    def poll(self):
        """Advance using fresh vehicle data, never resubmit a previous manual key."""
        r = self.reader
        manual = self.drive.active or (self.autonomous and self.armed)
        review = self.autonomous and r.run.unconfirmed
        if not r.run.busy and not manual and not review:
            return
        frame = self.sample(False)
        now = time.monotonic()
        if manual:
            age = now - self.last
            if (not manual_ready(frame) or self.interrupted or
                    age >= (VehicleLoop.MANUAL_OWNER if self.autonomous else VehicleLoop.MANUAL_COMMAND)):
                self.release()
                self.interrupted = True
            elif self.autonomous and age >= VehicleLoop.MANUAL_COMMAND:
                self.drive.pause()
        if review:
            self.review_stop(frame, {}, False, True, now)
        if r.run.busy:
            # Only the resident local timer can extend a running autonomous
            # grant. SSH observations never extend it or refresh manual keys.
            local = self.autonomous and r.run.authorized(r.run.key)
            # Permission to process a cancellation only. ready(), goal checks
            # and the velocity gate still reject the original scan fault.
            hold = local and r.run.mission is not None and odometry_ready(frame) and scan_lapse(frame)
            r.run.step(
                self.request, frame, r.travel,
                self.enabled and bool(self.request)
                and (local if self.autonomous else now - self.last < 0.45)
                and (hold or ready(frame, running=r.run.mission is not None)),
                received=now if local else self.last,
            )
            self.reconcile()

    def step(self, cmd, received=None):
        r = self.reader
        request = cmd.get("mission")
        manual = (
            self.enabled
            and not request
            and not r.run.busy
            and cmd.get("manual") is True
            and (not self.shared or cmd.get("handover") is True)
        )
        # Release first, including when an ill-timed launch arrives mid-press.
        moving = self.drive.active
        if not manual:
            self.release()
            self.interrupted = False
        elif cmd.get("key") not in KEYS:
            self.drive.update()
            self.interrupted = False
        frame = self.sample(
            (manual and not self.armed) or (request and request.get("launch"))
        )
        now = time.monotonic()
        received = now if received is None else received
        initial = self.autonomous and (
            (request and r.run.authorized(request.get("id")))
            or (manual and cmd.get("key") == "")
        )
        fresh = (initial or 0 <= received - self.last < 0.28) and 0 <= now - received < 0.28
        self.last = received
        self.request = request if cmd.get("manual") is False and cmd.get("ackStop") is None else None
        if manual and (not fresh or self.interrupted):
            frame.update(
                conflict=True, conflict_reason="手动控制中断，请松键后重新接管"
            )
        allowed = (
            self.enabled
            and cmd.get("manual") is False
            and cmd.get("ackStop") is None
            and not moving
            and fresh
            and ready(frame, running=r.run.mission is not None)
        )
        # Production heartbeats update the mailbox only. Mode changes, invalid
        # inputs and first launch remain immediate, independent of timer phase.
        if (
            r.run.background and r.run.busy and allowed and request
            and request.get("id") == r.run.key and not request.get("launch")
        ):
            frame["mission"] = r.run.status
        else:
            frame["mission"] = r.run.step(
                request, frame, r.travel, allowed, received=received,
            )
        self.reconcile()
        self.review_stop(frame, cmd, manual, fresh, now)
        connected = False
        if manual and fresh and manual_ready(frame) and (self.armed or stopped(frame)):
            self.armed = True
            if not self.shared and self.publisher is None:
                self.publisher = self.make_publisher(
                    "/cmd_vel", self.twist, queue_size=1
                )
            connected = bool(self.shared or self.publisher.get_num_connections())
            try:
                self.drive.update(
                    cmd.get("key", ""),
                    connected,
                    cmd.get("linear", 0.10),
                    cmd.get("angular", 0.24),
                    received=received if self.autonomous else None,
                )
                if self.autonomous and cmd.get("key") in KEYS and not self.drive.active:
                    if self.drive.paused and connected and not self.interrupted:
                        frame.update(connected=True, driving=False, manualPaused=True)
                        return frame
                    self.release()
                    connected = False
                    frame.update(conflict=True, conflict_reason="手动授权已过期，请松键后重新接管")
            except SERVICE_ERRORS:
                self.release()
                connected = False
                frame.update(
                    conflict=True, conflict_reason="遥控指令未确认，请检查控制权"
                )
        else:
            self.release()
        if manual and not self.armed and cmd.get("key") in KEYS:
            # Recovery of a sensor or SSH alone must not replay a held key.
            self.interrupted = True
        frame.update(connected=connected, driving=self.drive.active)
        return frame


def open_ros(profile, allow_manual=False):
    root = Path.home() / "xsysuise_racing/run/view"
    root.mkdir(parents=True, exist_ok=True)
    uri = "http://127.0.0.1:" + str(PROFILES[profile])
    os.environ.update(
        ROS_MASTER_URI=uri,
        ROS_HOSTNAME="127.0.0.1",
        ROS_HOME=str(root),
        ROS_LOG_DIR=str(root / "log"),
    )
    for name in ("ROS_NAMESPACE", "ROS_IP"):
        os.environ.pop(name, None)
    owner = master_pid(uri)
    if not owner:
        raise RuntimeError("无法连接 ROS master " + uri)
    import rospy
    import tf2_ros
    from actionlib_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import OccupancyGrid, Odometry
    from sensor_msgs.msg import LaserScan

    rospy.init_node(
        "scorpio_race_view", anonymous=True, disable_rosout=True, log_level=rospy.ERROR
    )
    reader = Reader(rospy, tf2_ros.Buffer(rospy.Duration(4)))
    shared = Handover() if profile == "shared" and allow_manual else None
    reader.shared = shared
    reader.tf_error = tf2_ros.TransformException
    listener = tf2_ros.TransformListener(reader.tf)
    subs = [
        rospy.Subscriber(topic, cls, callback, queue_size=1)
        for topic, cls, callback in (
            ("/scan", LaserScan, reader.scan),
            ("/odometry/filtered", Odometry, reader.odometry),
            ("/amcl_pose", PoseWithCovarianceStamped, reader.localize),
            ("/map", OccupancyGrid, lambda msg: setattr(reader, "grid", grid_id(msg))),
            ("/cmd_vel", Twist, reader.command),
            ("/ackermann_cmd", rospy.AnyMsg, reader.steering),
            ("/move_base/goal", rospy.AnyMsg, reader.goal),
            ("/move_base/status", GoalStatusArray, reader.nav),
            (
                "/move_base/local_costmap/costmap",
                OccupancyGrid,
                lambda msg: setattr(
                    reader,
                    "costmap",
                    (msg.header, time.monotonic())
                    if msg.data and any(v == 0 for v in msg.data)
                    else None,
                ),
            ),
        )
    ]
    if profile == "team":
        from std_msgs.msg import String, Header
        reader.require_fusion = True
        subs.append(rospy.Subscriber(CORRECTION, Header, reader.corrected, queue_size=1))
        subs.append(rospy.Subscriber("/fusion/status", String, reader.fusion_status, queue_size=1))
    controls = Controller(reader, allow_manual, rospy.Publisher, Twist)

    if profile == "team" and controls.gate:
        subs.append(rospy.Subscriber(
            PLANNER_INPUT, Twist, controls.gate.receive, queue_size=1, tcp_nodelay=True,
        ))
    return rospy, uri, owner, reader, controls, listener, subs


def main(profile, allow_manual=False):
    if profile == "team" and allow_manual:
        raise SystemExit("请使用 telemetry.onboard client，不允许第二个本组控制器")
    rospy, uri, owner, reader, controls, listener, subs = open_ros(profile, allow_manual)
    runtime = VehicleLoop(controls)
    runtime.start()
    check = 0
    try:
        while not rospy.is_shutdown() and select.select([sys.stdin], [], [], 2)[0]:
            line = sys.stdin.readline(512)
            if not line:
                break
            received = time.monotonic()
            cmd = json.loads(line)
            if time.monotonic() > check:
                if master_pid(uri) != owner:
                    break
                check = time.monotonic() + 1.0
            frame = runtime.exchange(cmd, received)
            print(
                json.dumps(frame, allow_nan=False, separators=(",", ":")),
                flush=True,
            )
    finally:
        runtime.close()
        time.sleep(0.055)
        rospy.signal_shutdown("view closed")
        del listener, subs


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2:] == ["--manual"])
