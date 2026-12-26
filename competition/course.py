"""Independent, provisional landmarks on the supplied map. No hardware access."""

from dataclasses import dataclass
from functools import lru_cache
from math import atan2, ceil, cos, floor, hypot, radians, sin
from typing import Tuple

from . import check_map

RESOLUTION = 0.05
ORIGIN = -10.0
HEIGHT = 384
LENGTH, WIDTH = 0.60, 0.30  # historical envelope, pending physical measurement
MIN_TURNING_RADIUS = 0.30
CALIBRATED = False


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float

    def distance(self, other):
        return hypot(self.x - other.x, self.y - other.y)

    def error(self, other):
        delta = self.yaw - other.yaw
        return abs(atan2(sin(delta), cos(delta)))

    def pixel(self):
        return ((self.x - ORIGIN) / RESOLUTION - 0.5, HEIGHT - 0.5 - (self.y - ORIGIN) / RESOLUTION)


def landmark(u, v, deg):
    return Pose(ORIGIN + (u + 0.5) * RESOLUTION, ORIGIN + (HEIGHT - 0.5 - v) * RESOLUTION, radians(deg))


@dataclass(frozen=True)
class Leg:
    key: str
    stage: str
    name: str
    target: Pose
    speed: float
    timeout: float
    dwell: float = 0
    tolerance: float = 0.10
    heading: float = 0.20
    retries: int = 1
    handles: Tuple[float, float] = (0.0, 0.0)  # cubic preview handles, in map cells
    axis_limit: float = 0.0  # nonzero only for straight, constrained segments


# Wall registration and lane corrections are documented in calibration.md.
START = Pose(-1.082, 5.312, 0.0)
# Preserve the registered depth for comparison. The candidate is 3 cm
# closer to the mouth to balance rear scan and front corner clearance.
BAY_B_REFERENCE = Pose(-3.550, 5.250, 0.0)
BAY_B_STOP = Pose(BAY_B_REFERENCE.x + 0.030, BAY_B_REFERENCE.y, BAY_B_REFERENCE.yaw)

# The deck touches the inner barrier, toward the start (+Y). Its edges
# cannot be inferred from /map. Only use this offset for rehearsals.
RAMP_LANE_Y = 0.275
RAMP_INWARD = 0.210
RAMP_Y = RAMP_LANE_Y + RAMP_INWARD
RAMP_LATERAL_LIMIT = 0.030
RAMP_HEADING_LIMIT = 0.050
STAGES = ("装货", "过坡", "卸货", "绕障", "倒库", "出库", "返程")


def course(bay):
    if bay not in ("A", "B"):
        raise ValueError("请指定 A 库或 B 库")
    lane = 91.5 if bay == "A" else 78.5
    turn = 72 if bay == "A" else 92.5
    # A has only 5 cm of static side clearance. Allow for the front or rear
    # corner swinging out in addition to a lateral error at the car centre.
    bay_offset, bay_yaw = (0.025, 0.055) if bay == "A" else (0.035, 0.075)
    return (
        Leg("load", "装货", "装货区停车", Pose(0.909, 3.464, radians(-90)), 0.11, 55, 2, handles=(28, 34)),
        Leg(
            "entry",
            "过坡",
            "坡前对正",
            Pose(-0.206, RAMP_Y, radians(180)),
            0.14,
            48,
            tolerance=RAMP_LATERAL_LIMIT,
            heading=RAMP_HEADING_LIMIT,
            handles=(32, 20),
        ),
        Leg(
            "cross",
            "过坡",
            "直行离坡",
            Pose(-2.585, RAMP_Y, radians(180)),
            0.14,
            24,
            heading=RAMP_HEADING_LIMIT,
            retries=0,
            axis_limit=RAMP_LATERAL_LIMIT,
        ),
        Leg("unload", "卸货", "卸货区停车", Pose(-3.358, 2.056, radians(90)), 0.15, 35, 2, handles=(18, 20)),
        Leg("outer", "绕障", "外侧绕行", landmark(143, 113, 0), 0.14, 35, handles=(19, 12)),
        Leg("island", "绕障", "绕过隔板", landmark(155, 130, -90), 0.13, 25, handles=(9, 13)),
        Leg("inner", "绕障", "穿过内场", landmark(182, 144, 30), 0.15, 32, handles=(15, 13)),
        Leg("gate", "绕障", "进入库前通道", landmark(191, 113, 90), 0.15, 30, handles=(11, 14)),
        Leg("turn", "倒库", "库前转向", landmark(156, turn, 180), 0.14, 45, handles=(23, 20)),
        Leg(
            "align",
            "倒库",
            "库口对正",
            landmark(154, lane, 0),
            0.10,
            32,
            tolerance=bay_offset,
            heading=bay_yaw,
            handles=(13, 12) if bay == "A" else (12, 10),
        ),
        Leg(
            "park",
            "倒库",
            bay + " 库倒车停车",
            landmark(129, lane, 0) if bay == "A" else BAY_B_STOP,
            -0.07,
            32,
            2,
            tolerance=0.04,
            heading=bay_yaw,
            retries=0,
            axis_limit=bay_offset,
        ),
        Leg(
            "exit",
            "出库",
            "前驶出库",
            landmark(151, lane, 0),
            0.10,
            25,
            heading=bay_yaw if bay == "A" else 0.12,
            retries=0,
            axis_limit=bay_offset,
        ),
        Leg("home", "返程", "回起点停车", START, 0.14, 32, 2, handles=(13, 13)),
    )


def preview_curve(start, leg):
    """Only the offline driver follows this interpolation. ROS plans between goals."""
    end = leg.target
    if not any(leg.handles):
        n = ceil(start.distance(end) / 0.0125)
        return tuple(
            Pose(start.x + (end.x - start.x) * i / n, start.y + (end.y - start.y) * i / n, end.yaw)
            for i in range(n + 1)
        )
    a, b = (length * RESOLUTION for length in leg.handles)
    points = [
        (start.x, start.y),
        (start.x + a * cos(start.yaw), start.y + a * sin(start.yaw)),
        (end.x - b * cos(end.yaw), end.y - b * sin(end.yaw)),
        (end.x, end.y),
    ]
    n = ceil(3 * max(hypot(x - u, y - v) for (x, y), (u, v) in zip(points, points[1:])) / 0.0125)
    samples = []
    for i in range(n + 1):
        t, s = i / n, 1 - i / n
        xy, tangent = [], []
        for p, q, r, z in zip(*points):
            xy.append(s**3 * p + 3 * s * s * t * q + 3 * s * t * t * r + t**3 * z)
            tangent.append(s * s * (q - p) + 2 * s * t * (r - q) + t * t * (z - r))
        samples.append(Pose(*xy, atan2(tangent[1], tangent[0])))
    return tuple(samples)


@lru_cache(maxsize=2)
def traces(bay):
    legs = course(bay)
    return tuple(
        preview_curve(a, leg) for a, leg in zip([START] + [step.target for step in legs], legs)
    )


def overlaps(pose, free):
    """Separating axes of a cell and the rotated car, including unknown cells."""
    u, v = pose.pixel()
    a, b = LENGTH / (2 * RESOLUTION), WIDTH / (2 * RESOLUTION)
    c, s = cos(pose.yaw), -sin(pose.yaw)
    du, dv = a * abs(c) + b * abs(s), a * abs(s) + b * abs(c)
    proj = 0.5 * (abs(c) + abs(s))
    for i in range(floor(u - du - 0.5) + 1, ceil(u + du + 0.5)):
        for j in range(floor(v - dv - 0.5) + 1, ceil(v + dv + 0.5)):
            if (i, j) in free:
                continue
            x, y = i - u, j - v
            if abs(x * c + y * s) < a + proj - 1e-8 and abs(y * c - x * s) < b + proj - 1e-8:
                return True
    return False


def minimum_radius(path):
    return min(
        (a.distance(b) / a.error(b) for a, b in zip(path, path[1:]) if a.error(b) > 1e-7),
        default=None,
    )


def inspect(bay):
    resolution, size, _, free = check_map.read_map()
    if resolution != RESOLUTION or size != (384, HEIGHT):
        raise ValueError("地图规格不符")
    rows = []
    for leg, path in zip(course(bay), traces(bay)):
        hits = [p.pixel() for p in path if overlaps(p, free)]
        length = sum(a.distance(b) for a, b in zip(path, path[1:]))
        radius = minimum_radius(path)
        rows.append(
            dict(
                key=leg.key,
                length=round(length, 3),
                samples=len(path),
                radius=radius,
                conflicts=len(hits),
                first=hits[0] if hits else None,
            )
        )
    return rows


OBSTACLE = (164, 143, 2.5)  # synthetic disc for a reproducible replanning exercise


def detour():
    from dataclasses import replace

    legs = course("A")
    return preview_curve(legs[5].target, replace(legs[6], handles=(25, 22)))


def check_detour():
    _, _, _, free = check_map.read_map()
    u, v, radius = OBSTACLE
    available = {(x, y) for x, y in free if hypot(x - u, y - v) > radius}
    alternate = detour()
    radius = minimum_radius(alternate)
    return (
        (radius is None or radius >= MIN_TURNING_RADIUS)
        and any(overlaps(p, available) for p in traces("A")[6])
        and not any(overlaps(p, available) for p in alternate)
    )
