"""Compare tracks at common timestamps. Never pass a reference into a filter."""

import math
from bisect import bisect_right

from .kinematics import centered_track_pose
from .sensors import MAX_AGE, relative, wrap


def reference(rows, source):
    if source == "synthetic":
        return [[r["t"], *r["pose"]] for r in rows if r["kind"] == "truth"]
    if any(r["kind"] == "encoder" for r in rows):
        # Dedicated raw bags have no ground truth or independent reference.
        return []
    poses = [r for r in rows if r["kind"] == "wheel" and "pose" in r]
    if len(poses) < 2:
        raise ValueError("课程包缺少可用于对照的位姿")
    # Legacy Scorpio wheel odometry integrates cur_dist at the previous yaw.
    # Despite its child frame label, this implements rear-axle kinematics.
    return [
        [r["t"], *centered_track_pose(relative(poses[0]["pose"], r["pose"]))]
        for r in poses
    ]


def score(ref, track):
    """Resample estimates at the reference timestamps, without extrapolating."""
    times = [p[0] for p in track]
    if len(times) < 2 or any(t2 <= t1 for t1, t2 in zip(times, times[1:])):
        raise ValueError("没有足够的单调时间戳")
    errors = []
    for t, x, y, yaw in ref:
        if not times[0] <= t <= times[-1]:
            continue
        i = min(bisect_right(times, t), len(times) - 1)
        t0, x0, y0, a0 = track[i - 1]
        t1, x1, y1, a1 = track[i]
        if t1 - t0 > MAX_AGE and t0 < t < t1:
            continue
        f = (t - t0) / (t1 - t0)
        dist = math.hypot(x0 + f * (x1 - x0) - x, y0 + f * (y1 - y0) - y)
        angle = abs(math.degrees(wrap(a0 + f * wrap(a1 - a0) - yaw)))
        errors.append((t, dist, angle))
    if not errors:
        raise ValueError("没有重叠的参考轨迹")
    return {
        "end_s": errors[-1][0],
        "end_m": errors[-1][1],
        "end_yaw_deg": errors[-1][2],
        "rmse_m": math.sqrt(sum(d * d for _, d, _ in errors) / len(errors)),
        "max_m": max(d for _, d, _ in errors),
        "compared": len(errors),
    }


def health(events, duration):
    """A fresh EKF output alone cannot prove that the two source streams are fresh."""
    windows = []
    for key in ("wheel", "imu"):
        ts = [e["t"] for e in events if e["kind"] == key]
        for a, b in zip([0.0, *ts], [*ts, duration]):
            if b - a > MAX_AGE:
                windows.append({"source": key, "start": a + MAX_AGE, "end": b})
    return sorted(windows, key=lambda w: w["start"])
