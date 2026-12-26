"""G6 SDK 1.0.3 timing checks for the fixed, full-circle race profile."""

import math

SDK_CAP = 7199  # MAX_SCAN_NODES minus the guarded final slot in SDK 1.0.3.


def sdk_slots(duration, increment):
    """Recover point slots before this G6 SDK resizes the outgoing ROS grid."""
    if not (
        isinstance(duration, (int, float))
        and isinstance(increment, (int, float))
        and math.isfinite(duration)
        and math.isfinite(increment)
        and duration > 0
        and increment > 0
    ):
        return None
    steps = duration / increment
    if not math.isfinite(steps):
        return None
    slots = round(steps) + 1
    return slots if 2 <= slots <= SDK_CAP else None


def g6_issue(duration, increment, beams):
    """Return a hazard for this G6 frame, without inferring safety from silence."""
    if (
        increment == 0
        and isinstance(duration, (int, float))
        and math.isfinite(duration)
        and duration > 0
    ):
        return "G6 单圈降级观测，缺少逐点时间，禁止自动驾驶"
    slots = sdk_slots(duration, increment)
    if slots is None:
        return "G6 扫描时间参数异常"
    if slots == SDK_CAP:
        return "G6 组帧达到 7199 点上限"
    if not isinstance(beams, int) or beams < 2:
        return "G6 扫描栅格无效"
    # Allow ordinary speed variation and grid rounding. The SDK can also
    # produce short partial batches, which this one-sided warning cannot see.
    if slots * 10 > beams * 11:
        return "G6 扫描疑似跨圈合帧"
    return ""
