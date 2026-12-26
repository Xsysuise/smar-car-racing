"""Autonomy-only map and directional clearance checks (SI, map coordinates)."""

import math


def planar_covariance(values):
    """Validate the planar ROS covariance; zeros alone do not certify accuracy."""
    if values is None or len(values) != 36:
        return None
    selected = [values[6 * i + j] for i in (0, 1, 5) for j in (0, 1, 5)]
    if not all(math.isfinite(n) and abs(n) <= 1e6 for n in selected):
        return None
    xx, xy, xa, yx, yy, ya, ax, ay, aa = selected
    if any(abs(a - b) > 1e-8 for a, b in ((xy, yx), (xa, ax), (ya, ay))):
        return None
    if min(xx, yy, aa) < 1e-20:
        return None
    # Normalize before checking the principal minors for positive semidefiniteness.
    u, v, w = xy / math.sqrt(xx * yy), xa / math.sqrt(xx * aa), ya / math.sqrt(yy * aa)
    if max(abs(u), abs(v), abs(w)) > 1.000001:
        return None
    if 1 + 2 * u * v * w - u * u - v * v - w * w < -1e-6:
        return None
    return [xx, xy, xa, yy, ya, aa]


def map_issue(age, covariance, distance, turn):
    # AMCL need not update while stopped. Republished TF is not a new match.
    if not (0 <= age <= 5.0 and 0 <= distance <= 0.10 and 0 <= turn <= 0.15):
        return "AMCL 未及时更新"
    if (covariance is None or len(covariance) != 6
            or not all(math.isfinite(value) for value in covariance)):
        return "AMCL 协方差无效"
    xx, xy, _, yy, _, aa = covariance
    major_variance = (xx + yy + math.hypot(xx - yy, 2 * xy)) / 2
    if major_variance > 0.10**2 or aa > 0.15**2:
        return "AMCL 位置或航向不确定度过高"
    return ""


MATCH_MIN = 0.55


class MatchWindow:
    """Count distinct, time-aligned observations. Polling cannot produce evidence."""

    def __init__(self, key):
        self.key = key
        self.stamp = None
        self.score = None
        self.last_good = None
        self.misses = 0
        self.since = None

    def observe(self, now, stamp, score):
        if stamp is not None and (self.stamp is None or stamp > self.stamp):
            self.stamp, self.score = stamp, score
            if score is not None and MATCH_MIN <= score <= 1.0:
                self.last_good = now
                self.misses = 0
                self.since = None
                return ""
            self.misses += 1
        elif self.since is None and stamp == self.stamp and stamp is not None:
            return ""
        if self.since is None:
            self.since = now
        # One transient TF/scan skew must not cancel a goal. Limit elapsed
        # time too: missing transforms cannot defer a decision indefinitely.
        if self.misses >= 3 or now - self.since >= 0.30:
            return "激光与期末地图连续不吻合" if self.misses else "扫描时刻的地图位姿不可用"
        return ""


def axis_issue(covariance, leg):
    """Project one sigma onto the corridor normal at both ends of a 60 cm body."""
    if not leg.axis_limit:
        return ""
    if not covariance:
        return "窄段缺少定位协方差"
    xx, xy, xa, yy, ya, aa = covariance
    u, v = -math.sin(leg.target.yaw), math.cos(leg.target.yaw)
    lateral = u * u * xx + 2 * u * v * xy + v * v * yy
    end = lateral + 0.30**2 * aa + 0.60 * abs(u * xa + v * ya)
    if end > leg.axis_limit**2 or aa > leg.heading**2:
        return "窄段横向或航向不确定度过高"
    return ""


def corridor_clear(scan, direction):
    """Eight 4 cm bins at the bumper + 6 cm. Missing ranges are unknown."""
    if not scan or not scan.get("mount"):
        return False
    x, y, t = scan["mount"]
    x *= direction
    if not x < 0.36:
        return False
    seen = 0
    for i, mm in enumerate(scan["mm"]):
        if not mm:
            continue
        angle = t + scan["angle"] + i * scan["step"]
        c, s = math.cos(angle) * direction, math.sin(angle)
        d = mm * 0.001
        endpoint = x + d * c
        if 0 < endpoint <= 0.36 and abs(y + d * s) < 0.17:
            return False
        if c <= 0.01 or endpoint <= 0.36:
            continue
        lateral = y + (0.36 - x) * s / c
        if -0.16 <= lateral < 0.16:
            seen |= 1 << min(7, int((lateral + 0.16) / 0.04))
    return seen == 0xFF
