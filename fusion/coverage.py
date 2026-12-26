"""Causal quality checks for optional RF2O measurements on the 10 Hz G6.

Coverage and overlap both divide by the full angular grid, so two equally
sparse scans cannot score 100% overlap. No ranges are filled or republished.
The thresholds and variance multiplier are conservative experiment settings.
An accepted pair only qualifies for further fusion checks, never for driving.
"""

import math
from collections import deque
from dataclasses import dataclass
from operator import and_
from threading import Lock


@dataclass(frozen=True)
class Assessment:
    allowed: bool
    variance_scale: float
    reason: str
    coverage: float = 0.0
    overlap: float = 0.0
    gap_deg: float = 360.0


@dataclass(frozen=True)
class _Scan:
    grid: tuple
    mask: bytes
    coverage: float
    gap: float
    issue: str


def _stamp(t):
    return type(t) in (int, float) and 0 < t < 2**32


def _gap(mask):
    """Longest circular run without a valid ray, including the rear seam."""
    longest = max(map(len, (mask + mask).split(b"\x01")))
    return 360.0 * min(longest, len(mask)) / len(mask)


def _sparse_sector(mask):
    # A few isolated echoes can split a long gap without restoring visibility.
    # Check overlapping 30 degree sectors, including straight ahead and behind.
    circle = mask + mask
    width = round(len(mask) / 12)
    return any(circle.count(b"\x01", i, i + width) < width / 4
               for i in range(0, len(mask), width // 2))


def _timing(duration, increment, beams):
    if increment == 0:
        return "G6 单圈降级观测，禁止参与融合"
    if not (0 < increment and math.isfinite(increment) and 0 < duration <= 1):
        return "G6 扫描时间参数异常"
    # SDK fixed-size output can hide multiple revolutions in one scan.
    slots = duration / increment
    if not math.isfinite(slots) or round(slots) + 1 >= 7199:
        return "G6 组帧达到 7199 点上限"
    count = round(slots) + 1
    if count * 10 > beams * 11:
        return "G6 扫描疑似跨圈合帧"
    if count < beams * 0.80 or not 0.06 <= duration <= 0.14:
        return "G6 圈时或采样点数异常"
    return ""


def _scan(msg):
    n = len(msg.ranges)
    step, start, end = msg.angle_increment, msg.angle_min, msg.angle_max
    low, high = msg.range_min, msg.range_max
    # RF2O assumes a symmetric, ascending full circle. Both common endpoint
    # conventions are allowed, provided successive scans use the same grid.
    if not (
        180 <= n <= 8192 and 0 < step < 0.04
        and abs(start + math.pi) <= step and abs(end - math.pi) <= step + 1e-5
        and abs(start + (n - 1) * step - end) <= step + 1e-5
        and abs(n * step - math.tau) <= step + 1e-5
        and 0 <= low < high < math.inf
    ):
        raise ValueError("invalid grid")
    mask = bytes(0 < d and low <= d <= high for d in msg.ranges)
    coverage = sum(mask) / n
    gap = _gap(mask)
    issue = _timing(msg.scan_time, msg.time_increment, n)
    if not issue:
        if coverage < 0.60:
            issue = "扫描覆盖不足"
        elif gap > 20 or _sparse_sector(mask):
            issue = "扫描存在局部方向缺口"
    frame = getattr(getattr(msg, "header", None), "frame_id", "")
    return _Scan((frame, n, start, end, step, low, high), mask, coverage, gap, issue)


def _pair(current, prior, interval):
    issue = current.issue
    overlap = 0.0
    if not prior or prior.grid != current.grid:
        issue = issue or "等待同一栅格的相邻扫描"
    else:
        common = bytes(map(and_, prior.mask, current.mask))
        overlap = sum(common) / len(common)
        if not 0.05 <= interval <= 0.15:
            issue = issue or "扫描帧间隔异常"
        elif prior.issue:
            issue = issue or "上一帧扫描质量不合格"
        elif overlap < 0.45 or _gap(common) > 30 or _sparse_sector(common):
            issue = issue or "相邻扫描重叠不足或存在局部缺口"
    # Independent rays would give inverse sample count scaling. Penalize
    # blind sectors further because neighboring rays share errors.
    scale = 1.0 if issue else (1 + max(current.gap, prior.gap) / 20) / overlap
    return Assessment(not issue, scale, issue, current.coverage, overlap, current.gap)


class ScanQuality:
    """Cache recent scan pairs by sensor time, not by callback arrival order."""

    def __init__(self):
        self.lock = Lock()
        self.latest = None
        self.previous = None
        self.history = deque(maxlen=8)

    def observe(self, stamp, scan_msg):
        with self.lock:
            if not _stamp(stamp) or (self.latest is not None and stamp <= self.latest):
                self.previous = None
                self.history.clear()
                return Assessment(False, 1.0, "扫描时间戳无效、重复或回退")
            last, self.latest = self.latest, stamp
            prior, self.previous = self.previous, None
            try:
                self.previous = _scan(scan_msg)
            except (AttributeError, TypeError, ValueError, OverflowError):
                result = Assessment(False, 1.0, "扫描栅格或数据无效")
            else:
                result = _pair(self.previous, prior, stamp - last if last else 0)
            self.history.append((stamp, result))
            return result

    def assess(self, stamp):
        """Look up the specific scan used by RF2O, allowing only float rounding."""
        with self.lock:
            if _stamp(stamp) and self.latest is not None and self.latest - stamp <= 0.25:
                for t, result in reversed(self.history):
                    if abs(t - stamp) <= 1e-6:
                        return result
            return Assessment(False, 1.0, "未匹配到有效期内同时间戳的扫描")


def summarize(records):
    """Replay in receipt order so late RF2O poses cannot see future scans."""
    from collections import Counter
    from statistics import median

    quality = ScanQuality()
    scans, ages, reasons = [], [], Counter()
    for topic, msg, receipt in records:
        t = msg.header.stamp.to_sec()
        if topic == "/scan":
            scans.append(quality.observe(t, msg))
        elif topic == "/odom_rf2o":
            ages.append(receipt.to_sec() - t)
            q = quality.assess(t)
            reasons[q.reason or "通过扫描检查"] += 1
    if not scans:
        raise ValueError("未找到 /scan")
    return dict(scan_frames=len(scans), accepted_scans=sum(x.allowed for x in scans),
                median_coverage=median(x.coverage for x in scans),
                median_overlap=median(x.overlap for x in scans),
                median_gap_deg=median(x.gap_deg for x in scans),
                max_gap_deg=max(x.gap_deg for x in scans),
                rf2o_count=len(ages), rf2o_scan_checks=dict(reasons),
                rf2o_age_median_s=median(ages) if ages else None)


if __name__ == "__main__":
    import argparse
    import json
    import rosbag

    parser = argparse.ArgumentParser(description="离线检查 G6 录包，不启动节点")
    parser.add_argument("bag")
    with rosbag.Bag(parser.parse_args().bag, "r") as bag:
        data = summarize(bag.read_messages(topics=["/scan", "/odom_rf2o"]))
    print(json.dumps(data, ensure_ascii=False, indent=2))
