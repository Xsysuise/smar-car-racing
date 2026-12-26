"""Offline timing diagnostic for the recorded Scorpio /odom message.

Positive lag means twist.linear.x follows pose displacement. The comparison
uses future samples, so it must never be used to time-shift a live input.
"""

import math
from bisect import bisect_left

from .sensors import number, relative

_HALF_WINDOW = 0.25
_STEPS = 200  # Examine a delay of 0 to 2 s in 10 ms steps.


def _sample(times, values, t):
    i = bisect_left(times, t, lo=1)
    ratio = (t - times[i - 1]) / (times[i] - times[i - 1])
    return values[i - 1] + ratio * (values[i] - values[i - 1])


def _center(values):
    mean = sum(values) / len(values)
    delta = [x - mean for x in values]
    norm = math.sqrt(sum(x * x for x in delta))
    # Avoid correlating stationary noise or nearly constant speeds.
    if not math.isfinite(norm) or norm < 0.01 * math.sqrt(len(values)):
        return None
    return [x / norm for x in delta]


def estimate_lag(rows):
    """Compare signed pose speed at t with twist speed at t+lag.

    Every candidate uses the same interior samples with no extrapolation.
    Return None for missing data, long gaps, or a weak/ambiguous peak.
    The grid step is a search interval, not the accuracy of the estimate.
    """
    times, speed, path = [], [], []
    previous = None
    for row in rows:
        if row.get("kind") != "wheel":
            continue
        t, v, pose = row.get("t"), row.get("v"), row.get("pose")
        if not isinstance(pose, (list, tuple)) or len(pose) != 3:
            return None
        if not all(number(x) for x in (t, v, *pose)):
            return None
        if times and not 0 < t - times[-1] <= _HALF_WINDOW:
            return None
        times.append(t)
        speed.append(v)
        path.append(0.0 if previous is None else path[-1] + relative(previous, pose)[0])
        previous = pose

    centers = [(a + b) / 2 for a, b in zip(times, times[1:])]
    centers = [
        t
        for t in centers
        if t - _HALF_WINDOW > times[0] and t + _STEPS / 100 < times[-1]
    ]
    if len(centers) < 40 or centers[-1] - centers[0] < 2:
        return None

    # A symmetric derivative smooths encoder quantization without shifting
    # the comparison signal in time.
    pose_speed = _center(
        [
            (
                _sample(times, path, t + _HALF_WINDOW)
                - _sample(times, path, t - _HALF_WINDOW)
            )
            / (2 * _HALF_WINDOW)
            for t in centers
        ]
    )
    if pose_speed is None:
        return None
    scores = []
    for step in range(_STEPS + 1):
        twist = _center([_sample(times, speed, t + step / 100) for t in centers])
        if twist is None:
            return None
        scores.append(sum(a * b for a, b in zip(pose_speed, twist)))
    best = max(range(len(scores)), key=scores.__getitem__)
    competing = max(s for i, s in enumerate(scores) if abs(i - best) >= 40)
    if best == _STEPS or scores[best] < 0.75 or scores[best] - competing < 0.02:
        return None
    return {
        "lag_s": best / 100,
        "correlation": scores[best],
        "zero_lag_correlation": scores[0],
    }
