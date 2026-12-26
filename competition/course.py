"""V4 landmarks registered to the official map, with offline clearance corrections."""

from dataclasses import dataclass, replace
from functools import lru_cache
from math import atan2, ceil, cos, floor, hypot, radians, sin
from typing import Optional, Tuple

from . import check_map
from .baseline import HEIGHT, ORIGIN, REFERENCE, RESOLUTION, Pose

LENGTH, WIDTH = 0.60, 0.30  # historical envelope, pending physical measurement
MIN_TURNING_RADIUS = 0.30
CALIBRATED = False


def landmark(u, v, deg):
    return Pose(
        ORIGIN + (u + 0.5) * RESOLUTION, ORIGIN + (HEIGHT - 0.5 - v) * RESOLUTION, radians(deg)
    )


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
    # Internal preview knots do not create extra stops or ROS goals.
    via: Tuple[Tuple[Pose, Tuple[float, float]], ...] = ()
    start: Optional[Pose] = None  # Nominal anchor stays fixed across retries.


# V4 has one unnamed parking destination. Project its depth onto B for
# comparison; the raw WP13 footprint intersects the divider on this map.
START = REFERENCE[1]
BAY_B_REFERENCE = Pose(REFERENCE[13].x, 5.250, 0.0)
BAY_B_STOP = Pose(-3.520, BAY_B_REFERENCE.y, 0.0)

# Keep WP5/6 longitudinal positions. The V4 midpoint gives 45 mm of
# initial TEB lateral error. The wall-parallel line below gives 9 mm.
RAMP_LANE_Y = 0.275
RAMP_INWARD = 0.210
RAMP_Y = RAMP_LANE_Y + RAMP_INWARD
RAMP_LATERAL_LIMIT = 0.030
RAMP_HEADING_LIMIT = 0.050
STAGES = ("装货", "过坡", "卸货", "绕障", "倒库", "出库", "返程")


def crossing(leg):
    # Entry is a bend in the same stage. Only the straight after its checkpoint
    # may request the nominal ramp speed.
    return (leg.key == "cross" and leg.axis_limit == RAMP_LATERAL_LIMIT
            and leg.start == Pose(REFERENCE[5].x, RAMP_Y, radians(180))
            and leg.target == Pose(REFERENCE[6].x, RAMP_Y, radians(180))
            and not leg.via)


def trial_speed(leg):
    return max(-0.05, min(0.14 if crossing(leg) else 0.08, leg.speed))


def course(bay):
    if bay not in ("A", "B"):
        raise ValueError("请指定 A 库或 B 库")
    lane = 91.5 if bay == "A" else 78.5
    # A has only 5 cm of static side clearance. Allow for the front or rear
    # corner swinging out in addition to a lateral error at the car centre.
    bay_offset, bay_yaw = (0.025, 0.055) if bay == "A" else (0.035, 0.075)
    legs = (
        Leg(
            "load",
            "装货",
            "装货区停车",
            REFERENCE[3],
            0.11,
            55,
            2,
            handles=(23, 23),
            via=((REFERENCE[2], (8, 8)),),
        ),
        Leg(
            "entry",
            "过坡",
            "坡前对正",
            Pose(REFERENCE[5].x, RAMP_Y, radians(180)),
            0.14,
            48,
            tolerance=RAMP_LATERAL_LIMIT,
            heading=RAMP_HEADING_LIMIT,
            handles=(25, 19),
            via=((REFERENCE[4], (5, 5)),),
        ),
        Leg(
            "cross",
            "过坡",
            "直行离坡",
            Pose(REFERENCE[6].x, RAMP_Y, radians(180)),
            0.14,
            24,
            heading=RAMP_HEADING_LIMIT,
            retries=0,
            axis_limit=RAMP_LATERAL_LIMIT,
        ),
        Leg(
            "unload",
            "卸货",
            "卸货区停车",
            REFERENCE[7],
            0.15,
            35,
            2,
            handles=(18, 20),
            via=((Pose(-2.585, RAMP_Y, radians(180)), (0, 0)),),
        ),
        Leg("outer", "绕障", "卸货区驶出", REFERENCE[8], 0.14, 35, handles=(5, 5)),
        Leg("island", "绕障", "停稳换向", REFERENCE[9], 0.13, 25, 1, handles=(7, 7)),
        Leg("inner", "绕障", "倒车绕过隔板", REFERENCE[10], -0.10, 32, handles=(10, 10)),
        Leg("gate", "绕障", "倒车穿过内场", REFERENCE[11], -0.10, 30, handles=(7, 7)),
        Leg("turn", "倒库", "倒车转入库前通道", REFERENCE[12], -0.10, 45, handles=(21, 21)),
        Leg(
            "align",
            "倒库",
            "倒车对正库口",
            landmark(154, lane, 0),
            -0.10,
            45,
            tolerance=bay_offset,
            heading=bay_yaw,
            handles=(17, 22) if bay == "A" else (22, 22),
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
    return tuple(
        replace(leg, start=legs[i - 1].target if i else START) for i, leg in enumerate(legs)
    )


def preview_curve(start, leg):
    """The offline driver follows this path. TEB uses a local subset as soft hints."""
    path = ()
    for target, handles in (*leg.via, (leg.target, leg.handles)):
        segment = _segment(start, target, handles, leg.speed < 0)
        path += segment[1:] if path else segment
        start = target
    return path


def _segment(start, end, handles, reverse):
    if not any(handles):
        n = ceil(start.distance(end) / 0.0125)
        return tuple(
            Pose(start.x + (end.x - start.x) * i / n, start.y + (end.y - start.y) * i / n, end.yaw)
            for i in range(n + 1)
        )
    # A reversing car points against the path tangent at both endpoints.
    sign = -1 if reverse else 1
    a, b = (sign * length * RESOLUTION for length in handles)
    points = [
        (start.x, start.y),
        (start.x + a * cos(start.yaw), start.y + a * sin(start.yaw)),
        (end.x - b * cos(end.yaw), end.y - b * sin(end.yaw)),
        (end.x, end.y),
    ]
    n = ceil(3 * max(hypot(x - u, y - v) for (x, y), (u, v) in zip(points, points[1:])) / 0.0125)
    samples = [start]
    for i in range(1, n):
        t, s = i / n, 1 - i / n
        xy, tangent = [], []
        for p, q, r, z in zip(*points):
            xy.append(s**3 * p + 3 * s * s * t * q + 3 * s * t * t * r + t**3 * z)
            tangent.append(s * s * (q - p) + 2 * s * t * (r - q) + t * t * (z - r))
        samples.append(Pose(*xy, atan2(sign * tangent[1], sign * tangent[0])))
    samples.append(end)
    return tuple(samples)


@lru_cache(maxsize=2)
def traces(bay):
    return tuple(preview_curve(leg.start, leg) for leg in course(bay))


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


OBSTACLE = (143, 117, 2.5)  # synthetic disc for a reproducible replanning exercise


def detour():
    from dataclasses import replace

    legs = course("A")
    # Same start and end headings, diverted toward the open side of the bend.
    bypass = Pose(-3.075, 2.949, radians(150))
    return preview_curve(legs[5].target, replace(legs[6], via=((bypass, (6, 6)),), handles=(6, 6)))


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
