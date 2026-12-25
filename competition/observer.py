"""Passive position and phase inference. Never acknowledges a goal or runs a mission."""

from hashlib import sha256
from math import cos, sin
from PIL import Image
from . import check_map
from .course import Pose, START, course, traces, landmark


def reference():
    """Match map_server trinary data in bottom-up row order, not merely the frame name."""
    try:
        check_map.read_map()
        with Image.open(check_map.MAP_DIR / "map.pgm") as im:
            cells = list(im.getdata())
    except (ValueError, OSError):
        return None, []
    values = {0: 100, 205: 255, 254: 0}
    digest = sha256(
        bytes(
            values[cells[(383 - v) * 384 + u]] for v in range(384) for u in range(384)
        )
    )
    walls = [landmark(i % 384, i // 384, 0) for i, v in enumerate(cells) if v == 0]
    return digest.hexdigest(), walls


def relative(origin, p):
    dx, dy = p.x - origin.x, p.y - origin.y
    c, s = cos(origin.yaw), sin(origin.yaw)
    return Pose(dx * c + dy * s, dy * c - dx * s, p.yaw - origin.yaw)


def from_start(origin, odom):
    local = relative(origin, odom)
    c, s = cos(START.yaw), sin(START.yaw)
    return Pose(
        START.x + c * local.x - s * local.y,
        START.y + s * local.x + c * local.y,
        START.yaw + local.yaw,
    )


def projection(p, points):
    # RViz's local X points right and Y points forward.
    return [
        [round(-q.y, 3), round(q.x, 3)]
        for q in (relative(p, o) for o in points)
        if abs(q.y) < 5.65 and abs(q.x) < 3.25
    ]


class Observer:
    def __init__(self, digest, bay="A"):
        self.digest = digest
        self.select_bay(bay)
        self.anchor = self.previous = self.stamp = self.index = None
        self.candidate = self.since = None
        self.trail = []
        self.source = None

    def select_bay(self, bay):
        self.bay = bay
        self.legs = course(bay)
        self.paths = [path[::4] + (path[-1],) for path in traces(bay)]
        self.index = self.candidate = None

    def align(self, frame):
        if (
            not self.digest
            or frame["grid"]
            or not frame["odom"]
            or abs(frame["v"]) > 0.015
            or abs(frame["w"]) > 0.05
        ):
            raise ValueError("仅在无车端地图、已停稳且有里程计时可对齐起点")
        self.__init__(self.digest, self.bay)
        self.anchor = Pose(*frame["odom"])

    def classify(self, p, v, now):
        # Nearest route geometry, with direction to separate the overlapping bay legs.
        scores = []
        for i, path in enumerate(self.paths):
            near = min(path, key=p.distance)
            d = p.distance(near)
            score = d + 0.19 * p.error(near)
            if self.index is not None:
                score += 0 if i == self.index else 0.06 if i == self.index + 1 else 0.16
            if abs(v) > 0.02 and (self.legs[i].speed < 0) != (v < 0):
                score += 0.5
            if i == 12 and self.index in (None, 0) and p.distance(START) < 0.2:
                score += 0.4
            scores.append((score, i, d))
        score, best, d = min(scores)
        if d > 0.55 or score > 0.84:
            self.index = self.candidate = None
            return None
        if self.index != best:
            if self.candidate != best:
                self.candidate, self.since = best, now
            if now - self.since < 0.28:
                return (
                    None
                    if self.index is None or scores[self.index][2] > 0.55
                    else self.index
                )
            self.index = best
        self.candidate = None
        return best

    def update(self, f, now):
        p = source = None
        info = "等待地图定位"
        if not self.digest:
            info = "缺少已核验的期末地图"
        elif f["grid"]:
            self.anchor = None
            if f["grid"] != self.digest:
                info = "车端地图与期末图不符"
            elif f["mapped"]:
                p, source = Pose(*f["mapped"]), f["method"]
            else:
                info = "等待有效 TF 或 AMCL"
        elif self.anchor and f["odom"]:
            p, source = from_start(self.anchor, Pose(*f["odom"])), "DR"
        elif self.anchor:
            self.anchor = None
            info = "里程计过期，需重新对齐"
        elif f["odom"]:
            info = "无地图定位，可在起点对齐"
        if p and self.previous and self.source == source:
            dt = now - self.stamp
            if (
                dt > 1.5
                or p.distance(self.previous) > 0.25 + 0.5 * dt
                or p.error(self.previous) > 0.55 + dt
            ):
                self.anchor = None
                p = source = None
                info = "位姿跳变，重新核对位置"
        if self.source != source:
            self.trail = []
            self.index = self.candidate = None
        self.source = source
        if p:
            self.previous, self.stamp = p, now
            if not self.trail or self.trail[-1].distance(p) > 0.04:
                self.trail = (self.trail + [p])[-300:]
        else:
            self.previous = None
        index = self.classify(p, f["v"] or 0.0, now) if p else None
        if p:
            info = (
                "匹配路线中"
                if self.candidate is not None
                else "偏离预设路线"
                if index is None
                else "按位姿估计"
            )
        return dict(
            source=source,
            info=info,
            index=index,
            pose=[p.x, p.y, p.yaw] if p else None,
            trail=[o.pixel() for o in self.trail],
            distance=round(p.distance(self.legs[index].target), 2)
            if index is not None
            else None,
            canAlign=bool(
                self.digest
                and not f["grid"]
                and f["odom"]
                and abs(f["v"]) <= 0.015
                and abs(f["w"]) <= 0.05
            ),
        )
