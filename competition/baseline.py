"""Offline race calibration, in the supplied map frame. Distances in m, angles in rad."""

from dataclasses import dataclass
from math import atan2, cos, hypot, sin

RESOLUTION = 0.05
ORIGIN = -10.0
HEIGHT = 384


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


# Official-frame projection of the V4 station metadata, 2026-12-26 19:51.
# Keep the uncorrected projection distinct from our collision-checked goals.
REFERENCE = {
    1: Pose(-1.175671, 5.369002, -0.042438),
    2: Pose(-0.090256, 5.327410, -0.304677),
    3: Pose(0.935188, 3.181734, -1.612132),
    4: Pose(0.907472, 2.511603, -1.612132),
    5: Pose(-0.647098, 0.452298, 3.077653),
    6: Pose(-2.014116, 0.539823, 3.077653),
    7: Pose(-3.342004, 2.084815, 1.495222),
    8: Pose(-3.153015, 2.702456, 1.186975),
    9: Pose(-3.524587, 3.539348, 2.317975),
    10: Pose(-2.385153, 2.767690, 2.522868),
    11: Pose(-1.659853, 2.187354, 2.960031),
    12: Pose(-0.069486, 3.821585, -1.221857),
    13: Pose(-3.542122, 5.018262, -0.075332),
}
