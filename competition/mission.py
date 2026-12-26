"""Single-owner competition state machine. All times are monotonic seconds."""

from dataclasses import dataclass, replace
from math import ceil, cos, isfinite, sin
from typing import Optional, Protocol

from .course import START, Pose, course, trial_speed

LIMIT = 300
TRIAL_LIMIT = 600  # The low-speed route needs about 385 s before operator pauses.
TRIAL_CHECKPOINTS = {"entry": "cross", "align": "park"}
RESUME_STATES = {"OBSTACLE_HOLD", "PLAN_HOLD"}
TRIAL_HOLD_STATES = {"NAVIGATING", "VERIFY", "RETRY", "AWAITING"} | RESUME_STATES
TERMINAL = {"FINISHED", "FAILED", "ABORTED", "UNCONFIRMED"}
SCAN_HOLD_SECONDS = 3.0
SCAN_RETRY_LEGS = {"load", "unload", "outer", "island", "inner", "gate", "home"}
STALE_SCAN = "激光数据过期"


def route(bay, *, trial=False):
    """Apply the same trial limits at launch and after a bay change."""
    legs = course(bay)
    if not trial:
        return legs
    limited = []
    for leg in legs:
        # Keep the original low-speed deadline even if climbing under load.
        budget_speed = max(-0.05, min(0.08, leg.speed))
        timeout = ceil(leg.timeout * abs(leg.speed / budget_speed))
        limited.append(replace(leg, speed=trial_speed(leg), timeout=timeout))
    return tuple(limited)


class Navigation(Protocol):
    def send(self, leg): ...
    def result(self) -> str: ...
    def cancel(self): ...


@dataclass(frozen=True)
class Reading:
    pose: Pose
    velocity: float
    turn_rate: float
    travel: float  # signed longitudinal odometry in metres
    pose_age: float
    scan_age: float
    odom_age: float
    owns_control: bool
    map_matches: bool
    avoidance_ready: bool
    rear_clear: bool
    blocked: bool = False
    scan_seq: Optional[int] = None
    scan_lapse: bool = False  # Fusion lost a timely pair before the raw scan expired.
    direction_clear: bool = False
    path_ready: bool = False

    def issue(self, *, holding=False):
        if not all(
            isfinite(x)
            for x in (
                self.pose.x,
                self.pose.y,
                self.pose.yaw,
                self.velocity,
                self.turn_rate,
                self.travel,
                self.pose_age,
                self.scan_age,
                self.odom_age,
            )
        ):
            return "无效观测"
        if not self.owns_control:
            return "控制权丢失"
        if not self.map_matches or (not self.avoidance_ready and not holding):
            return "地图或避障预检失败"
        if self.pose_age < 0 or (self.pose_age > 0.5 and not holding) or not 0 <= self.odom_age <= 0.5:
            return "定位或里程计过期"
        if self.scan_age < 0:
            return "激光时间无效"
        if self.scan_lapse or self.scan_age > 0.75:
            return STALE_SCAN
        return ""

    def stopped(self):
        return (
            0 <= self.odom_age <= 0.25 and abs(self.velocity) <= 0.015 and abs(self.turn_rate) <= 0.05
        )


class Mission:
    def __init__(self, bay, navigator: Navigation, *, trial=False):
        self.bay, self.nav = bay, navigator
        self.trial = trial is True
        self.legs = route(bay, trial=self.trial)
        self.limit = TRIAL_LIMIT if self.trial else LIMIT
        self.paused = 0.0
        self.index = 0
        self.state = "IDLE"
        self.events = []
        self.reason = ""
        self.started = self.last = self.deadline = 0.0
        self.attempt = 0
        self.last_pose = None
        self.active = False
        self.trial_reached = False
        self.sample_hold = ""
        self.sample_since = self.direction_clean = None
        self.hold_id = 0
        self.hold_issue = ""
        self.recheck_until = 0.
        self.since = None
        self.reverse = 0.0

    @property
    def leg(self):
        return self.legs[self.index]

    @property
    def elapsed(self):
        return self.last - self.started - self.paused

    def transition(self, state, message):
        self.state, self.since = state, None
        self.sample_hold = ""
        self.sample_since = self.direction_clean = None
        self.events.append(
            dict(
                t=round(self.elapsed, 2),
                index=self.index,
                state=state,
                message=message,
                attempt=self.attempt,
            )
        )

    def start(self, now, reading):
        if self.state != "IDLE":
            raise ValueError("本轮已启动，请创建新一轮")
        if not isfinite(now):
            raise ValueError("时钟无效")
        self.started = self.last = now
        self.last_pose = reading.pose
        self.transition("CHECK", "检查起点、定位和控制权")
        issue = reading.issue()
        if not issue and (
            not reading.stopped()
            or reading.pose.distance(START) > 0.12
            or reading.pose.error(START) > 0.20
        ):
            issue = "起点位置、方向或停车状态不符"
        if issue:
            self.fail(issue)
        else:
            self.dispatch(reading)

    def rolling(self, current, following):
        """Only ordinary, same-direction trial waypoints can be joined in motion."""
        return (
            self.trial and current is not None and following is not None
            and current.key not in TRIAL_CHECKPOINTS and not current.dwell
            and not current.axis_limit and not following.axis_limit
            and current.speed * following.speed > 0
        )

    def dispatch(self, r, *, resuming=False):
        key = self.leg.key
        reverse = self.leg.speed < 0
        previous = self.legs[self.index - 1] if self.index else None
        if self.trial and not resuming and key in TRIAL_CHECKPOINTS.values() and (
            self.state != "AWAITING" or previous is None or TRIAL_CHECKPOINTS.get(previous.key) != key
        ):
            return self.fail("未在指定停车点确认")
        # The first reverse goal starts at the verified turnaround. Replanning
        # later on that leg must not require driving back to the turnaround.
        change_direction = previous is not None and (previous.speed < 0) != reverse
        check_start = key in ("cross", "park", "exit") or (change_direction and self.attempt == 0)
        if check_start and not resuming and (not self.arrived(previous, r) or not r.stopped()):
            return self.fail("上一段未停稳对正")
        if reverse:
            rolling = self.state == "REACHED" and self.attempt == 0 and self.rolling(previous, self.leg)
            if not rolling and not r.stopped():
                return self.fail("未停稳，禁止倒车")
            if not r.rear_clear:
                return self.fail("后向净空未确认")
        if r.blocked:
            return self.fail("通道被占用")
        if not resuming:
            if self.attempt == 0:
                self.deadline = self.last + self.leg.timeout
            self.attempt += 1
            self.origin = r.travel
        self.active = True
        self.recheck_until = 0.
        try:
            self.nav.send(self.leg)
        except Exception as exc:
            detail = str(exc)[:100] if isinstance(exc, RuntimeError) else type(exc).__name__
            return self.fail("目标发送失败 " + detail)
        self.transition("NAVIGATING", self.leg.name)

    @staticmethod
    def arrived(leg, r):
        return r.pose.distance(leg.target) <= leg.tolerance and r.pose.error(leg.target) <= leg.heading

    def fail(self, why, abort=False):
        if self.state in TERMINAL or self.state == "STOPPING":
            return
        self.reason = why
        self.outcome = "ABORTED" if abort else "FAILED"
        pending = self.state in ("SCAN_HOLD", "OBSTACLE_HOLD") and self.active
        if not pending:
            self.stop_deadline = self.last + 3.0
        self.transition("STOPPING", why + "，核实停车")
        if self.active and not pending:
            self.cancel_goal()

    def cancel_goal(self):
        try:
            self.nav.cancel()
        except Exception:
            self.reason = "取消异常，需人工确认停车"
            self.transition("UNCONFIRMED", self.reason)

    def plan_hold(self):
        self.held_state = "NAVIGATING"
        self.hold_id += 1
        self.hold_issue = "等待停稳和净空"
        self.stop_deadline = self.last + 3.
        self.recheck_until = 0.
        self.transition("PLAN_HOLD", "全局规划无路，保留当前路段")

    def retained_stop(self, r, confirm, gap):
        """Latch an actual obstruction until a new, incident-specific confirmation."""
        if self.state not in RESUME_STATES:
            self.held_state = self.state
            self.hold_id += 1
            self.hold_issue = "后方近障" if self.leg.speed < 0 else "前方近障"
            self.stop_deadline = self.last + 3.
            self.transition("OBSTACLE_HOLD", self.hold_issue + "，保留当前路段")
            if self.active:
                self.cancel_goal()
            return
        if self.active:
            try:
                result = self.nav.result()
            except Exception:
                result = "LOST"
            if result == "ACTIVE" and self.last < self.stop_deadline:
                self.hold_issue = "等待导航撤销回执"
                return
            if result not in ("CANCELLED", "SUCCEEDED", "ABORTED", "REJECTED"):
                return self.transition("UNCONFIRMED", "近障停车未收到撤销回执，请人工核查")
            self.active = False
            if result == "SUCCEEDED":
                self.trial_reached = True
        if self.last >= self.stop_deadline and not r.stopped():
            return self.transition("UNCONFIRMED", "暂停后未停稳，请人工核查")
        was_ready = not self.hold_issue
        if r.blocked or gap or not r.direction_clear or not r.stopped() or type(r.scan_seq) is not int or r.scan_seq < 1:
            self.since = None
            self.hold_issue = "等待停稳和行驶方向净空"
        else:
            if self.since is None or r.scan_seq < self.clear_seq:
                self.since = None
                self.clear_seq = r.scan_seq
            stable = self.stationary(r, .6) and r.scan_seq > self.clear_seq
            self.hold_issue = "" if stable else "核验连续净空"
        if was_ready and self.hold_issue:
            self.hold_id += 1  # Invalidate even an open confirmation dialog.
        if confirm and was_ready and not self.hold_issue:
            if self.held_state == "NAVIGATING" and not self.trial_reached:
                return self.dispatch(r, resuming=True)
            self.transition(self.held_state, "近障已清，继续核验当前路段")

    def scan_hold(self, r):
        """Only an isolated scan lapse may use the ordinary leg's single retry."""
        if type(r.scan_seq) is not int or r.scan_seq < 1 or r.scan_age >= 3.0:
            return self.fail("激光帧序或时效异常")
        if self.state != "SCAN_HOLD":
            if (
                self.state != "NAVIGATING"
                or self.leg.speed < 0
                or self.leg.key not in SCAN_RETRY_LEGS
                or self.attempt > self.leg.retries
            ):
                return self.fail(STALE_SCAN)
            # Never turn a goal that was already cancelled by someone else
            # into a new request when the lidar returns.
            try:
                result = self.nav.result()
            except Exception:
                return self.fail("导航通信异常")
            if result != "ACTIVE":
                return self.fail("断扫时目标已结束或失联")
            self.scan_seq = r.scan_seq
            self.good_scans = 0
            self.stop_deadline = self.last + SCAN_HOLD_SECONDS
            self.transition("SCAN_HOLD", "扫描中断，撤销目标并停车等待新扫描")
            return self.cancel_goal()
        if self.last >= self.stop_deadline or r.scan_seq < self.scan_seq:
            return self.fail("等待扫描超时或帧序回退")
        if self.active:
            try:
                result = self.nav.result()
            except Exception:
                return self.fail("导航通信异常")
            if result == "ACTIVE":
                self.scan_seq = r.scan_seq
                return
            if result != "CANCELLED":
                return self.fail("未收到本轮目标取消回执")
            self.active = False
        stopped = self.stationary(r, 0.6)
        # No evidence accumulates until the full observation is healthy again.
        if r.issue() or not r.stopped():
            self.good_scans = 0
        elif r.scan_seq > self.scan_seq:
            self.good_scans += 1
        self.scan_seq = r.scan_seq
        if stopped and self.good_scans >= 2:
            # Do not reset the stage deadline or use a separate retry budget.
            self.dispatch(r)

    def stationary(self, r, duration):
        if not r.stopped():
            self.since = None
            return False
        if self.since is None:
            self.since = self.last
        return self.last - self.since >= duration - 1e-8

    def pose_pending(self, message):
        # Only parked or completed goals may wait for a transient pose error.
        # Restart dwell timing and discard any click made during the mismatch.
        if not self.trial or self.leg.axis_limit:
            return False
        if not self.sample_hold:
            self.sample_since = self.last
            self.sample_hold = message
        self.since = None
        return self.last - self.sample_since < .4 - 1e-8

    def retry(self, why):
        if self.attempt > self.leg.retries:
            return self.fail(why + "，无可用重试")
        self.transition("RETRY", why + "，停车后重新规划")

    def tick(self, now, r, abort=False, *, continue_trial=False, trial_hold=False):
        if self.state == "IDLE" or self.state in TERMINAL:
            return
        if not isfinite(now) or now < self.last:
            return self.fail("时钟异常")
        dt, self.last = now - self.last, now
        waiting = self.trial and self.state == "AWAITING"
        trial_hold = self.trial and trial_hold is True and self.state in TRIAL_HOLD_STATES
        retained = self.trial and self.state in RESUME_STATES
        if waiting or retained:
            self.paused += dt
            self.deadline += dt
            if self.recheck_until:
                self.recheck_until += dt
        if dt > 0.30:
            self.since = None
        if self.state == "STOPPING":
            if self.active:
                try:
                    self.active = self.nav.result() not in (
                        "SUCCEEDED",
                        "ABORTED",
                        "CANCELLED",
                        "REJECTED",
                    )
                except Exception:
                    self.active = True
            if not self.active and self.stationary(r, 0.3):
                self.transition(self.outcome, self.reason + "，已确认停稳")
            elif now >= self.stop_deadline:
                self.transition("UNCONFIRMED", "未确认停车，请人工核查")
            return
        if abort:
            return self.fail("人工终止", abort=True)
        if self.elapsed >= self.limit:
            return self.fail("分段测试达到 600 秒" if self.trial else "比赛达到 300 秒")
        if now >= self.deadline:
            return self.fail("分段超时")
        if dt > 0.75:
            return self.fail("监测中断")
        holding = self.state == "SCAN_HOLD"
        issue = r.issue(holding=holding)
        if issue and (issue != STALE_SCAN or self.trial):
            return self.fail(issue)
        # After cancellation AMCL may lose its TF until qualified scans return.
        # Preserve the last valid pose for the jump check at reacquisition.
        p = self.last_pose if holding and r.pose_age > 0.5 else r.pose
        if p.distance(self.last_pose) > 0.16 + 0.4 * dt or p.error(self.last_pose) > 0.38 + dt:
            return self.fail("定位跳变")
        self.last_pose = p
        leg = self.leg
        if leg.axis_limit:
            target = leg.target
            cross = abs((p.x - target.x) * sin(target.yaw) - (p.y - target.y) * cos(target.yaw))
            if cross > leg.axis_limit or p.error(target) > leg.heading:
                return self.fail("偏离坡道或库位轴线")
        obstacle = retained or (self.trial and r.blocked and self.state in ("NAVIGATING", "RETRY", "VERIFY"))
        wrong = r.velocity > .015 if leg.speed < 0 else r.velocity < -.015
        # Reject the first contrary velocity at the gate. Only an isolated
        # non-axis trial sample can recover, after fresh stationary readings.
        if (self.trial and self.state == "NAVIGATING" and not leg.axis_limit
                and not obstacle and (self.sample_hold or leg.speed > 0 or r.rear_clear)):
            if wrong and not self.sample_hold:
                self.sample_hold = "实测方向异常，等待停稳复核"
                self.sample_since = now
                return
            if self.sample_hold and not wrong:
                if now - self.sample_since > .5:
                    return self.fail("实测方向异常后未能确认停稳")
                if not r.stopped() or trial_hold or (leg.speed < 0 and not r.rear_clear):
                    self.direction_clean = None
                    return
                if self.direction_clean is None:
                    self.direction_clean = now - r.odom_age
                if now - r.odom_age - self.direction_clean < .05 - 1e-8:
                    return
                self.sample_hold = ""
                self.sample_since = self.direction_clean = None
        if leg.speed < 0:
            if (not r.rear_clear and not trial_hold and not waiting and not obstacle) or wrong:
                return self.fail("倒车方向或后向净空异常")
            if leg.key == "park":
                # Only the final straight counts towards the parking minimum.
                self.reverse = self.origin - r.travel
        elif wrong:
            return self.fail("前进段出现反向运动")
        if obstacle:
            return self.retained_stop(r, continue_trial is True, trial_hold)
        if r.blocked:
            return self.fail("通道被占用")
        if waiting:
            if issue or not r.stopped() or not self.arrived(leg, r):
                if not issue and r.stopped() and self.pose_pending("等待确认点位姿恢复"):
                    return
                return self.fail(issue or "等待确认期间车辆移动或偏离停车点")
            if self.sample_hold:
                self.sample_hold = ""
                self.sample_since = None
                return
            if continue_trial is True and not trial_hold:
                self.index += 1
                self.attempt = 0
                self.dispatch(r)
            return
        if self.state == "SCAN_HOLD" or issue == STALE_SCAN:
            return self.scan_hold(r)
        if trial_hold and self.state in ("VERIFY", "RETRY"):
            # A valid dwell or retry stop needs uninterrupted fresh evidence.
            self.since = None
            return
        if self.state == "RETRY":
            if self.stationary(r, 0.6):
                if self.recheck_until and not r.path_ready:
                    if now >= self.recheck_until:
                        self.plan_hold()
                    return
                self.dispatch(r)
            return
        if self.state == "NAVIGATING":
            try:
                # move_base consumes a terminal receipt. Defer its verification
                # until the next healthy sample without issuing a second goal.
                result = "SUCCEEDED" if self.trial_reached else self.nav.result()
            except Exception as exc:
                return self.fail("导航通信异常 " + type(exc).__name__)
            if result == "ACTIVE":
                return
            if result in ("CANCELLED", "LOST"):
                if result == "CANCELLED":
                    self.active = False
                return self.fail("目标被取消或失联")
            if result not in ("SUCCEEDED", "ABORTED", "REJECTED"):
                return self.fail("未知导航状态")
            self.active = False
            if result != "SUCCEEDED":
                if (result == "ABORTED" and self.trial and not leg.axis_limit
                        and getattr(self.nav, "no_global_plan", False) is True):
                    if self.attempt > leg.retries:
                        return self.plan_hold()
                    self.recheck_until = now + 8.
                    return self.retry("全局规划无路")
                return self.retry("规划未完成")
            if trial_hold:
                self.trial_reached = True
                return
            self.trial_reached = False
            self.transition("VERIFY", "核实位姿与停稳")
        if not self.arrived(leg, r):
            if self.pose_pending("复核到点误差"):
                return
            return self.retry("到点误差超限")
        self.sample_hold = ""
        self.sample_since = None
        if leg.key == "park" and self.reverse < 1.10:
            return self.fail("倒车里程不足")
        following = self.legs[self.index + 1] if self.index + 1 < len(self.legs) else None
        if not self.rolling(leg, following) and not self.stationary(r, max(0.3, leg.dwell)):
            return
        self.transition("REACHED", leg.name + "完成")
        if self.index == len(self.legs) - 1:
            self.transition("FINISHED", "返程停稳，整圈完成")
            return
        if self.trial and leg.key in TRIAL_CHECKPOINTS:
            action = "上坡" if leg.key == "entry" else "倒库"
            self.transition("AWAITING", leg.name + "已停稳，等待确认" + action)
            return
        self.index += 1
        self.attempt = 0
        self.dispatch(r)
