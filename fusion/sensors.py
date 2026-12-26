"""Causal conditioning shared by live and offline Noetic EKFs. SI units only."""

import math
import statistics
from collections import Counter, deque

from .kinematics import center_to_rear

MAX_AGE = 0.25
MAX_STEP = 0.25


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def relative(origin, pose):
    """Body-frame delta from two poses expressed in the same odometric frame."""
    x, y, yaw = origin
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = pose[0] - x, pose[1] - y
    return c * dx + s * dy, c * dy - s * dx, wrap(pose[2] - yaw)


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


class Inputs:
    """Sanitize native streams. Never infer movement from a command or truth."""

    def __init__(self):
        self.stats = Counter()
        self.last = {}
        self.v = self.w = self.bias = 0.0
        self.pitch = None
        self.still = deque()
        self.recent_speed = deque()
        self.stationary = False
        self.previous_laser = None
        self.now = -1.0
        self.last_encoder = None
        self.wheel_source = None

    def _encoder(self, event):
        """Validate a signed interval. A missing interval is never a zero tick."""
        t = event["t"]
        prior = self.last_encoder
        if prior is not None and t <= prior:
            self.stats["encoder_bad_time"] += 1
            return None
        self.last_encoder = t
        ds, dt = event.get("ds"), event.get("dt")
        # The first JZD counter read seeds the driver's baseline. It carries
        # no interval and provides no evidence that the car is stationary.
        if prior is None and event.get("valid") is False and ds == dt == 0:
            self.stats["encoder_baseline"] += 1
            return None
        if (
            event.get("valid") is not True
            or not number(ds)
            or not number(dt)
            or not 0.005 <= dt <= MAX_STEP
            or abs(ds) > dt
        ):
            self.stats["encoder_invalid"] += 1
        elif prior is not None and dt > t - prior + 0.002:
            self.stats["encoder_overlap"] += 1
        else:
            if prior is not None and t - prior > dt + 0.002:
                # Still use this well-formed interval, but flag earlier lost travel.
                self.stats["encoder_missing"] += 1
                self._reset_still()
            self.stats["encoder"] += 1
            return ds / dt
        self._reset_still()
        return None

    def _reset_still(self):
        self.stationary = False
        self.still.clear()
        self.recent_speed.clear()

    def fresh(self, kind, t):
        return 0 <= t - self.last.get(kind, -math.inf) <= MAX_AGE

    def push(self, event):
        kind, t = event["kind"], event["t"]
        if kind not in ("wheel", "imu", "laser", "encoder"):
            raise ValueError("Only sensor events are accepted")
        if not number(t) or t < 0 or t < self.now or t <= self.last.get(kind, -1):
            self.stats[kind + "_bad_time"] += 1
            return None
        self.now = t
        if kind == "laser":
            return self.laser(event)
        if kind in ("wheel", "encoder"):
            if self.wheel_source is not None and self.wheel_source != kind:
                raise ValueError("同一 EKF 不能混用编码器增量和里程计速度")
            self.wheel_source = kind
        if kind == "encoder":
            value = self._encoder(event)
            if value is None:
                return None
            kind, key = "wheel", "v"
        else:
            key = "v" if kind == "wheel" else "w"
            value = event.get(key)
        if not number(value) or abs(value) > (1.5 if key == "v" else 3.0):
            self.stats[kind + "_invalid"] += 1
            return None
        if kind in self.last and not self.fresh(kind, t):
            self.stats[kind + "_gap"] += 1
            self._reset_still()
        self.last[kind] = t
        if kind == "wheel":
            self.v = value
            self.recent_speed.append((t, abs(value)))
            while self.recent_speed[0][0] < t - 0.7:
                self.recent_speed.popleft()
        else:
            self.w = value
            self.pitch = event.get("pitch")
            if not number(self.pitch) or abs(self.pitch) > math.pi / 4:
                self.pitch = None
        stationary_candidate = (
            self.fresh("imu", t)
            and self.fresh("wheel", t)
            # A single 1 mm encoder tick at 20 Hz gives a 0.02 m/s pulse.
            # Require sustained low mean absolute speed to reject slow driving.
            and abs(self.v) <= 0.025
            and abs(self.w - self.bias) < 0.025
        )
        if not stationary_candidate:
            self.still.clear()
            self.stationary = False
        elif kind == "imu":
            self.still.append((t, self.w))
            while self.still[0][0] < t - 1.5:
                self.still.popleft()
            self.stationary = (
                len(self.still) >= 10
                and t - self.still[0][0] >= 0.7
                and len(self.recent_speed) >= 5
                and statistics.mean(v for _, v in self.recent_speed) < 0.005
            )
            if self.stationary:
                self.bias = statistics.median(z for _, z in self.still)
        if kind == "wheel" and abs(self.v) > 0.012:
            self.stationary = False
        if self.stationary:
            self.stats["zero_" + kind] += 1
            value = 0.0
        elif kind == "imu":
            value -= self.bias
        elif self.fresh("imu", t) and self.pitch is not None:
            # Project wheel travel onto the horizontal map. No acceleration integration.
            value *= math.cos(self.pitch)
            if abs(self.pitch) > math.radians(4):
                self.stats["incline_samples"] += 1
        self.stats[kind] += 1
        return dict(kind=kind, t=t, stationary=self.stationary, **{key: value})

    def laser(self, event):
        t = event["t"]
        self.last["laser"] = t
        pose = event.get("pose")
        if (
            event.get("partial_scan")
            or event.get("scan_issue")
            or not isinstance(pose, (list, tuple))
            or len(pose) != 3
            or not all(map(number, pose))
        ):
            self.previous_laser = None
            self.stats["laser_invalid"] += 1
            return None
        prev = self.previous_laser
        # RF2O observations are of the vehicle centre. Remove the lever arm
        # before differencing, including when the vehicle is reversing.
        self.previous_laser = t, center_to_rear(pose)
        if prev is None:
            return None
        dt = t - prev[0]
        if not 0.035 <= dt <= MAX_STEP:
            self.stats["laser_gap"] += 1
            return None
        if self.stationary:
            self.stats["laser_at_rest"] += 1
            return None
        if not (self.fresh("wheel", t) and self.fresh("imu", t)):
            self.stats["laser_unpaired"] += 1
            return None
        dx, dy, da = relative(prev[1], self.previous_laser[1])
        # Project the chord along the midpoint heading, correcting arc length.
        c, s = math.cos(da / 2), math.sin(da / 2)
        dx, dy = c * dx + s * dy, c * dy - s * dx
        v, w = dx / dt * (da / (2 * s) if s else 1.0), da / dt
        if (
            abs(v - self.v) > 0.30
            or abs(dy / dt) > 0.18
            or abs(w - (self.w - self.bias)) > 0.45
        ):
            self.stats["laser_jump"] += 1
            return None
        self.stats["laser"] += 1
        return {"t": t, "kind": "laser", "v": v, "w": w}


def prepare(rows):
    """Return only measurements for the EKF, strip reference poses at the boundary."""
    inputs = Inputs()
    clean = []
    for row in rows:
        if row["kind"] == "truth":
            continue
        obs = inputs.push(row)
        if obs is not None:
            clean.append(obs)
    if not inputs.stats["wheel"] or not inputs.stats["imu"]:
        raise ValueError("缺少轮速或 IMU，无法做双源对照")
    stats = dict(inputs.stats, gyro_bias_rad_s=inputs.bias)
    stats["wheel_source"] = inputs.wheel_source
    stats["lost_encoder_interval"] = any(
        inputs.stats["encoder_" + name]
        for name in ("invalid", "overlap", "missing", "bad_time")
    )
    return clean, stats


def incremental(rows):
    """Alternative wheel input for course logs with delayed odometry twist.

    Use only the latest pose and its predecessor, before the driver's speed
    smoothing. A gap or discontinuity is not a measurement of zero velocity.
    """
    previous = None
    for row in rows:
        if row["kind"] == "imu":
            yield row
        if row["kind"] != "wheel":
            continue
        t, pose = row["t"], row.get("pose")
        if not pose or len(pose) != 3 or not all(map(number, pose)):
            previous = None
            continue
        last = previous
        previous = t, pose
        if last is None:
            continue
        dt = t - last[0]
        if not 0.01 <= dt <= MAX_AGE:
            continue
        dx, dy, da = relative(last[1], pose)
        if abs(dx) > dt * 1.5 or abs(dy) > dt * 0.2 or abs(da) > dt * 3:
            continue
        yield {"t": t, "kind": "wheel", "v": dx / dt}
