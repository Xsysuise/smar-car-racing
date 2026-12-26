#!/usr/bin/env python3
"""Sample ROS 1 /scan and G6 driver process counters on the vehicle, read only."""
from __future__ import annotations

import argparse
import json
import math
import statistics
import sys
import time
import xmlrpc.client
from pathlib import Path
from typing import NamedTuple

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from telemetry.lidar import SDK_CAP, g6_issue, sdk_slots

MAX_AGE = 0.75


class Frame(NamedTuple):
    received: float
    seq: int
    age: float
    increment: float
    duration: float
    beams: int
    fixed_circle: bool = True
    valid_echoes: int | None = None
    max_no_echo_deg: float | None = None


def echo_coverage(msg):
    """Count valid returns and the largest circular run of empty angle bins."""
    size = len(msg.ranges)
    if not size or not math.isclose(size * msg.angle_increment, math.tau, abs_tol=0.01):
        return None, None
    count = longest = 0
    first = last = None
    for i, distance in enumerate(msg.ranges):
        if (
            math.isfinite(distance)
            and distance > 0
            and msg.range_min <= distance <= msg.range_max
        ):
            if first is None:
                first = i
            else:
                longest = max(longest, i - last - 1)
            last = i
            count += 1
    if not count:
        return 0, 360.0
    longest = max(longest, size - last - 1 + first)
    return count, longest * 360.0 / size


def summarize(frames, end, baud, read_rate=None, *, partial_scan=False):
    """Compute header age up to each next frame, including trailing silence."""
    result = {"frames": len(frames), "baud": baud, "process_read_Bps": read_rate}
    if partial_scan:
        result.update(
            partial_scan=True,
            autonomous_allowed=False,
            warning="单圈观测模式，禁止自动驾驶。无回波角度包含物理无回波，不能直接当作丢包角度。",
        )
    if not frames:
        return dict(result, error="未收到 /scan")
    gaps = [f.received - frames[i - 1].received for i, f in enumerate(frames) if i]
    intervals = gaps + [max(0.0, end - frames[-1].received)]
    worst = [f.age + intervals[i] for i, f in enumerate(frames)]
    result.update(
        hz=round(len(gaps) / sum(gaps), 3) if sum(gaps) > 0 else None,
        max_gap_s=round(max(intervals), 4),
        max_age_s=round(max(worst), 4),
        stale_intervals=sum(t > MAX_AGE for t in worst),
        seq_breaks=sum(
            (f.seq - frames[i - 1].seq) % (2**32) != 1
            for i, f in enumerate(frames)
            if i
        ),
        beams_median=statistics.median(f.beams for f in frames),
    )
    if partial_scan:
        # Reverse acquisition and missing sectors rule out per-beam timestamps.
        durations = [
            f.duration
            for f in frames
            if f.increment == 0 and math.isfinite(f.duration) and f.duration > 0
        ]
        echoes = [f.valid_echoes for f in frames if f.valid_echoes is not None]
        arcs = [f.max_no_echo_deg for f in frames if f.max_no_echo_deg is not None]
        return dict(
            result,
            invalid_timing_frames=len(frames) - len(durations),
            scan_time_max_s=round(max(durations), 5) if durations else None,
            invalid_grid_frames=len(frames) - len(echoes),
            valid_echoes_median=statistics.median(echoes) if echoes else None,
            max_no_echo_deg=round(max(arcs), 3) if arcs else None,
        )
    measured = [(f, sdk_slots(f.duration, f.increment)) for f in frames]
    valid = [(f, n) for f, n in measured if n is not None]
    fixed = [f for f, _ in valid if f.fixed_circle and f.beams >= 2]
    rates = [1 / f.increment for f, _ in valid if math.isfinite(1 / f.increment)]
    durations = [f.duration for f, _ in valid]
    result.update(
        scan_time_max_s=round(max(durations), 5) if durations else None,
        invalid_timing_frames=len(frames) - len(valid),
        sdk_slots_max=max((n for _, n in valid), default=None),
        sdk_capped_frames=sum(n == SDK_CAP for _, n in valid),
        # A conservative warning for a fixed 360-degree grid. A short batch
        # can still contain missing sectors, so a zero count cannot clear it.
        multi_turn_checked_frames=len(fixed),
        multi_turn_risk_frames=sum(
            bool(g6_issue(f.duration, f.increment, f.beams)) for f in fixed
        ),
    )
    if rates and baud:
        # This SDK reports point timing from its selected rate. It does not
        # count samples on the wire. Non-intensity G6 packets use 2 B/point.
        rate = statistics.median(rates)
        result.update(
            sdk_points_per_s=round(rate),
            uart_8n1_Bps=baud / 10,
            payload_min_Bps=round(rate * 2),
            payload_exceeds_uart=rate * 2 > baud / 10,
        )
    return result


def read_counter(pid):
    try:
        for line in Path(f"/proc/{pid}/io").read_text().splitlines():
            if line.startswith("rchar:"):
                return int(line.split()[1])
    except (OSError, ValueError):
        pass
    return None


def sample(seconds):
    import rospy
    from sensor_msgs.msg import LaserScan

    rospy.init_node("race_lidar_audit", anonymous=True, disable_rosout=True)
    name = "/ydlidar_lidar_publisher"
    code, _, uri = rospy.get_master().lookupNode(name)
    if code != 1:
        raise RuntimeError("当前 ROS 未找到 " + name)
    code, _, pid = xmlrpc.client.ServerProxy(uri).getPid(rospy.get_name())
    if code != 1:
        raise RuntimeError("无法查询雷达节点 PID")
    params = rospy.get_param(name)
    partial_scan = params.get("partial_scan") is True
    frames = []

    def record(msg):
        now = time.monotonic()
        age = (rospy.Time.now() - msg.header.stamp).to_sec()
        frames.append(
            Frame(
                now,
                msg.header.seq,
                max(0, age) if -0.1 <= age < 60 else 99,
                msg.time_increment,
                msg.scan_time,
                len(msg.ranges),
                params.get("resolution_fixed") is True
                and abs(msg.angle_max - msg.angle_min - math.tau) < 0.01,
                *(echo_coverage(msg) if partial_scan else (None, None)),
            )
        )

    before = read_counter(pid)
    start = time.monotonic()
    sub = rospy.Subscriber("/scan", LaserScan, record, queue_size=100)
    try:
        time.sleep(seconds)
    finally:
        sub.unregister()
    end = time.monotonic()
    after = read_counter(pid)
    rate = None
    if before is not None and after is not None and after >= before:
        rate = round((after - before) / (end - start))
    result = summarize(
        frames[:], end, params.get("baudrate"), rate, partial_scan=partial_scan
    )
    if partial_scan:
        return result
    result.update(
        requested_k=params.get("sample_rate"), requested_hz=params.get("frequency")
    )
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=30)
    args = parser.parse_args()
    if not math.isfinite(args.seconds) or not 1 <= args.seconds <= 600:
        parser.error("--seconds 范围为 1 到 600")
    try:
        result = sample(args.seconds)
    except (OSError, RuntimeError, KeyError, xmlrpc.client.Error) as exc:
        parser.exit(2, f"无法读取雷达数据 · {exc}\n")
    print(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False))
    return int("error" in result)


if __name__ == "__main__":
    raise SystemExit(main())
