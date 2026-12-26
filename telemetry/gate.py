"""Single team output for explicitly authorized move_base commands only."""

from collections import deque
import math
import threading
import time

from competition.move_base import profile

PLANNER_INPUT = "/xsysuise_racing/planner/cmd_vel"


class VelocityGate:
    """Never relay a cached Twist. Recheck the current goal before every write."""

    TIMEOUT = 0.23  # slightly over two 10 Hz controller periods

    def __init__(self, make_publisher, twist, permission, revoke):
        self.make_publisher, self.twist = make_publisher, twist
        self.permission, self.revoke = permission, revoke
        self.lock = threading.Lock()
        self.publisher = None
        self.until = 0.0
        self.goal = None
        self.denial = ""
        self.stops = deque(maxlen=16)

    def connect(self):
        if self.publisher is None:
            self.publisher = self.make_publisher("/cmd_vel", self.twist, queue_size=1)
            # Allow the converter to subscribe. Called only from the control worker.
            for _ in range(10):
                if self.publisher.get_num_connections():
                    return True
                time.sleep(0.01)
        return bool(self.publisher.get_num_connections())

    def prepare_trial(self):
        # Called only while an explicitly confirmed resident launch is pending.
        # Let TCPROS negotiate without blocking the independent control loop.
        # The observer itself subscribes to /cmd_vel, so one link isn't enough.
        if self.publisher is None:
            self.publisher = self.make_publisher("/cmd_vel", self.twist, queue_size=1)
        return self.publisher.get_num_connections() >= 2

    def write(self, v=0.0, w=0.0):
        out = self.twist()
        out.linear.x, out.angular.z = v, w
        self.publisher.publish(out)

    def stop(self, reason="关闭输出"):
        if self.goal is not None:
            self.write()
            self.stops.append((time.time(), reason))
            self.goal = None
            self.until = 0.0

    def receive(self, msg):
        with self.lock:
            if self.publisher is None:
                return
            now = time.monotonic()
            authorized = self.permission(now)
            if not authorized:
                self.stop(self.denial or "速度授权中止")
                return
            goal, leg = authorized
            v, w = msg.linear.x, msg.angular.z
            if (
                (getattr(msg, "_connection_header", None) or {}).get("callerid") != "/move_base"
                or not math.isfinite(v) or not math.isfinite(w)
                or any(getattr(vec, key, 0.0) != 0.0 for vec, key in (
                    (msg.linear, "y"), (msg.linear, "z"),
                    (msg.angular, "x"), (msg.angular, "y"),
                ))
                or v * leg.speed < 0
                or (not v and w)
                or abs(v) > abs(leg.speed) + 1e-6
                or abs(w) > profile(leg)["max_vel_theta"] + 1e-6
            ):
                self.revoke("规划器来源、方向或速度越界")
                self.stop("规划器来源、方向或速度越界")
                return
            # Discard the late command. Only a new valid callback can drive
            # again. Silence does not invalidate the move_base action.
            if self.goal is not None and now >= self.until:
                self.stop("规划器指令超时")
                return
            if not v:
                self.stop("move_base 输出零速")
                return
            if self.goal is not None and self.goal != goal:
                self.stop("目标切换")
                return
            self.goal, self.until = goal, now + self.TIMEOUT
            self.write(v, w)

    def watchdog(self):
        with self.lock:
            if self.goal is None:
                return
            now = time.monotonic()
            granted = self.permission(now)
            if not granted or self.goal != granted[0]:
                self.stop((self.denial or "速度授权中止") if not granted else "目标切换")
            elif now >= self.until:
                self.stop("规划器指令超时")

    def close(self):
        with self.lock:
            if self.publisher is None:
                return
            self.stop()
            publisher, self.publisher = self.publisher, None
        time.sleep(0.04)
        publisher.unregister()
