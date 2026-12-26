"""Offline two-wall estimate from a single scan in the vehicle-centre frame.

X points forward, Y left. The corridor direction is the one nearest the
vehicle heading. This cannot establish along-track position or travel direction.
"""

import math
from statistics import median

_BINS = 8
_MIN_SUPPORT = 16
_MAX_RESIDUAL = 0.035


def _fit(points, lo, hi, quality):
    """Seed from spatial medians, then fit and check individual wall returns."""
    quality["points"] = len(points)
    if len(points) < _MIN_SUPPORT:
        return None, "few_points"
    span = hi - lo

    def bin_id(x):
        return min(_BINS - 1, int((x - lo) / span * _BINS))

    bins = [[] for _ in range(_BINS)]
    for x, y in points:
        bins[bin_id(x)].append((x, y))
    # A dense group of returns on one post must not dominate the line seed.
    anchors = []
    for bucket in bins:
        if len(bucket) >= 2:
            xs, ys = zip(*bucket)
            anchors.append((median(xs), median(ys)))
    if len(anchors) < 6:
        return None, "coverage"
    slopes = [(v - y) / (u - x) for i, (x, y) in enumerate(anchors)
              for u, v in anchors[i + 1:] if u - x >= 0.3 * span]
    if not slopes:
        return None, "coverage"
    slope = median(slopes)
    intercept = median(y - slope * x for x, y in anchors)
    for _ in range(2):
        scale = math.hypot(1, slope)
        kept = [(x, y) for x, y in points
                if abs(y - slope * x - intercept) <= _MAX_RESIDUAL * scale]
        quality.update(inliers=len(kept), inlier_ratio=len(kept) / len(points))
        if len(kept) < _MIN_SUPPORT or quality["inlier_ratio"] < 0.70:
            return None, "few_inliers"
        mx = sum(x for x, _ in kept) / len(kept)
        my = sum(y for _, y in kept) / len(kept)
        xx = sum((x - mx) ** 2 for x, _ in kept)
        if xx <= 1e-9:
            return None, "coverage"
        slope = sum((x - mx) * (y - my) for x, y in kept) / xx
        intercept = my - slope * mx

    xs = sorted(x for x, _ in kept)
    counts = [0] * _BINS
    for x in xs:
        counts[bin_id(x)] += 1
    supported = sum(n >= 2 for n in counts)
    gap = max(b - a for a, b in zip([lo] + xs, xs + [hi]))
    quality.update(supported_bins=supported, max_gap_m=gap, span_m=xs[-1] - xs[0])
    if (supported < 6 or gap > span * 0.22 or xs[0] >= 0 or xs[-1] <= 0
            or xs[-1] - xs[0] < span * 0.75):
        return None, "coverage"
    rms = math.sqrt(sum((y - slope * x - intercept) ** 2 for x, y in kept) / len(kept))
    quality["rmse_m"] = rms / math.hypot(1, slope)
    if quality["rmse_m"] > 0.015:
        return None, "wall_residual"
    return (slope, intercept), None


def estimate_corridor(points_xy, expected_width_m, *, x_limits=(-0.6, 1.0),
                      width_tolerance_m=0.08):
    """Return signed vehicle offset (left +) and yaw error (CCW +) in SI units.

    Width is the measured wall-to-wall distance, not the width of the wooden
    ramp or of the car. A rejected scan returns no pose. All gates are offline
    trial settings, and do not establish clearance or obstacle-free travel.
    """
    quality = {"left": {}, "right": {}, "discarded": 0}
    result = dict(valid=False, reason="", heading_rad=None, lateral_m=None,
                  width_m=None, quality=quality)

    def reject(reason):
        result["reason"] = reason
        return result

    try:
        width, tolerance = float(expected_width_m), float(width_tolerance_m)
        lo, hi = map(float, x_limits)
    except (TypeError, ValueError, OverflowError):
        return reject("invalid_geometry")
    if not (all(map(math.isfinite, (width, tolerance, lo, hi))) and lo < 0 < hi
            and hi - lo >= 0.6 and 0 < tolerance < 0.25 * width):
        return reject("invalid_geometry")

    sides = {"left": [], "right": []}
    try:
        for point in points_xy:
            x, y = map(float, point)
            if not (lo <= x <= hi and 0 < abs(y) <= width):
                quality["discarded"] += 1
                continue
            sides["left" if y > 0 else "right"].append((x, y))
    except (TypeError, ValueError, OverflowError):
        return reject("invalid_points")

    fits = {}
    for side, points in sides.items():
        fits[side], error = _fit(points, lo, hi, quality[side])
        if error:
            return reject(side + "_" + error)
    (ml, bl), (mr, br) = fits["left"], fits["right"]
    al, ar = math.atan(ml), math.atan(mr)
    axis = (al + ar) / 2
    quality["parallel_error_rad"] = abs(al - ar)
    if abs(al - ar) > math.radians(3):
        return reject("nonparallel")
    if abs(axis) > math.radians(20):
        return reject("heading_out_of_range")
    projection = math.cos(axis)
    measured = (bl - br) * projection
    errors = [abs(measured + x * (ml - mr) * projection - width) for x in (lo, hi)]
    quality["max_width_error_m"] = max(errors)
    if max(errors) > tolerance or not br < 0 < bl:
        return reject("width_mismatch")
    result.update(valid=True, reason="ok", lateral_m=-0.5 * (bl + br) * projection,
                  heading_rad=-axis, width_m=measured)
    return result
