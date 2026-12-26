"""Historical 2026-12-24 survey comparison. Use verify_reference for the V4 baseline."""

import json
from hashlib import sha256
from math import cos, pi, sin
from pathlib import Path

from . import check_map
from .course import RAMP_LANE_Y, Leg, Pose, overlaps, preview_curve, traces

REFERENCE = "bd6ef4f7c6fc138a911cbb2619d7f871f8136c249e3fa182e713390c316304ae"
KEYS = [
    "START",
    "MID1",
    "LOAD",
    "ENTRY",
    "EXIT",
    "UNLOAD",
    "YELLOW",
    "PINK",
    "MID2",
    "RED",
    "BAY",
    "UP",
    "DOWN",
]


def transform(p, offset):
    x, y, t = p
    dx, dy, a = offset
    return Pose(dx + x * cos(a) - y * sin(a), dy + x * sin(a) + y * cos(a), t + a)


def fit(old, new):
    import numpy as np
    from PIL import Image
    from scipy.optimize import minimize
    from scipy.spatial import cKDTree

    def walls(path, center):
        with Image.open(path) as image:
            y, x = np.nonzero(np.asarray(image) == 0)
        points = np.column_stack((x + 0.5, 383.5 - y)) * 0.05 - 10
        x, y = (points - center).T
        return points[(abs(x) < 3.1) & (y > -5.85) & (y < 0.95)]

    a, b = walls(old, [0, 0]), walls(new, [-1.3, 5.3])
    u, v = cKDTree(a), cKDTree(b)

    def distances(z):
        t = z[2]
        rot = np.array([[cos(t), sin(t)], [-sin(t), cos(t)]])
        return v.query(a @ rot + z[:2])[0], u.query((b - z[:2]) @ rot.T)[0]

    # Start near the two starting lanes. Trim unmatched exterior walls.
    z = np.array([-1.25, 5.27, -0.04])
    for radius in (0.30, 0.15, 0.08):

        def loss(x, radius=radius):
            return sum(np.mean(np.minimum(d, radius) ** 2) for d in distances(x))

        result = minimize(loss, z, method="Powell", tol=1e-5)
        if not result.success:
            raise ValueError("墙线配准未收敛")
        z = result.x
    return z.tolist(), [np.percentile(d, [50, 80, 95]).tolist() for d in distances(z)]


def margins(path, free):
    """Lateral displacement to first grid conflict in 5 mm steps, capped at 0.5 m."""

    def side(sign):
        for step in range(101):
            d = sign * step * 0.005
            if any(
                overlaps(Pose(p.x - d * sin(p.yaw), p.y + d * cos(p.yaw), p.yaw), free)
                for p in path
            ):
                return None if step == 0 else (step - 1) / 200.0
        return 0.5

    return [side(-1), side(1)]


def compare(old, points):
    _, _, _, free = check_map.read_map()
    if sha256(old.read_bytes()).hexdigest() != REFERENCE:
        raise ValueError("参考图版本不符")
    offset, errors = fit(old, check_map.MAP_DIR / "map.pgm")
    poses = {key: transform(points[key], offset) for key in KEYS}

    def straight(start, end):
        return preview_curve(start, Leg("", "", "", end, 0, 1))

    bay = poses["BAY"]
    approach = Pose(bay.x + 1.25 * cos(bay.yaw), bay.y + 1.25 * sin(bay.yaw), bay.yaw)
    ramp = traces("B")[2]
    paths = {
        "lane_center": [Pose(p.x, RAMP_LANE_Y, p.yaw) for p in ramp],
        "reference_ramp": straight(poses["ENTRY"], poses["EXIT"]),
        "reference_reverse": straight(approach, bay),
        "course_ramp": ramp,
        "course_B": traces("B")[10],
        "course_A": traces("A")[10],
    }
    return dict(
        offset=offset,
        degrees=offset[2] * 180 / pi,
        wall_distances_p50_p80_p95=errors,
        points={
            k: dict(x=p.x, y=p.y, yaw=p.yaw, conflict=overlaps(p, free))
            for k, p in poses.items()
        },
        conflicts={
            k: sum(overlaps(p, free) for p in path) for k, path in paths.items()
        },
        lateral_margins={k: margins(path, free) for k, path in paths.items()},
    )


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reference_pgm", type=Path)
    parser.add_argument("points_json", type=Path)
    args = parser.parse_args()
    print(
        json.dumps(
            compare(args.reference_pgm, json.loads(args.points_json.read_text())),
            indent=2,
        )
    )
