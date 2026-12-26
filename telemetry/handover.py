"""Explicit handover to the existing car-local web_teleop velocity owner."""

import http.client
import json
import math
import threading
import time

SERVICE_ERRORS = (
    OSError,
    http.client.HTTPException,
    ValueError,
    KeyError,
    TypeError,
)


def speeds(linear=0.10, angular=0.24):
    if not all(
        type(v) in (int, float) and math.isfinite(v) for v in (linear, angular)
    ) or not (0.04 <= linear <= 0.20 and 0.10 <= angular <= 0.60):
        raise ValueError("直行限 0.04–0.20 m/s，转弯限 0.10–0.60 rad/s")
    return linear, angular


def request(path, payload=None):
    # No shell, redirects, proxy or arbitrary URL. This runs on the vehicle.
    conn = http.client.HTTPConnection("127.0.0.1", 8080, timeout=0.09)
    try:
        if payload is None:
            conn.request("GET", path)
        else:
            conn.request(
                "POST", path, json.dumps(payload), {"Content-Type": "application/json"}
            )
        response = conn.getresponse()
        if response.status != 200:
            raise OSError("共享遥控接口请求失败")
        return json.loads(response.read(8192))
    finally:
        conn.close()


class Handover:
    def __init__(self, call=request, clock=time.monotonic):
        self.call = call
        self.clock = clock
        self.target = None
        self.cooldown = 0.0
        self.lock = threading.RLock()
        self.reason = "等待共享遥控服务"

    def observe(self, v, w):
        # Disabled web_teleop goes silent after its final braking command.
        # /api/state also checks ownership, including an enabled zero target.
        if not math.isfinite(v) or not math.isfinite(w):
            return False
        if v == 0 and w == 0:
            return True
        return (
            (self.target is not None or self.clock() < self.cooldown)
            and abs(v) <= 0.2001
            and abs(w) <= 0.6001
        )

    def idle(self):
        with self.lock:
            return (
                not self.reason
                and self.target is None
                and self.clock() >= self.cooldown
            )

    def check(self):
        with self.lock:
            try:
                s = self.call("/api/state")
                if s["ros_ok"] is not True or s["base_connected"] is not True:
                    raise ValueError
                target = (s["target_linear"], s["target_angular"])
                if self.target is not None:
                    if s["enabled"] is not True or target != self.target:
                        self.target = None
                        self.reason = "共享遥控目标已被改变，请重新交接"
                        return False
                elif s["enabled"] is not False or target != (0, 0):
                    self.reason = "共享遥控正在驱动，等待交接"
                    return False
                if not self.observe(s["linear"], s["angular"]):
                    self.reason = "共享遥控输出异常，等待停车"
                    return False
                self.reason = ""
                return True
            except SERVICE_ERRORS:
                self.reason = "共享遥控服务或底盘未就绪"
                return False

    def send(self, v, w):
        with self.lock:
            if not v and not w:
                if self.target is None:
                    return
                # Only stop a verified target. If the API is unavailable, the
                # car's command timeout remains in effect; keep the watchdog alive.
                try:
                    if self.check():
                        self.call("/api/stop", {})
                        self.cooldown = self.clock() + 0.45
                except SERVICE_ERRORS:
                    self.reason = "共享遥控停车未确认"
                finally:
                    self.target = None
                return
            speeds(abs(v), abs(w) if w else 0.24)
            if not self.check():
                raise ValueError("遥控交接失效")
            self.target = (v, w)
            reply = self.call("/api/cmd", dict(linear=v, angular=w, active=True))
            if (
                reply["enabled"] is not True
                or (reply["target_linear"], reply["target_angular"]) != self.target
            ):
                raise ValueError("共享遥控未确认指令")
