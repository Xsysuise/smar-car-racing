"""Score Reader scans against the verified race map, without ROS or SciPy."""

import math
from hashlib import sha256
from io import BytesIO

import yaml
from PIL import Image

from competition import check_map
from .lidar import g6_issue


def partial_g6(scan):
    """Only the driver's actual full-angle single-turn grid, with holes intact."""
    if not isinstance(scan, dict) or scan.get("issue") != g6_issue(0.1, 0, 1818):
        return False
    mm = scan.get("mm")
    angle, step = scan.get("angle"), scan.get("step")
    return (isinstance(mm, (list, tuple)) and len(mm) == 1818
            and _finite((angle, step)) and abs(angle + math.pi) < 1e-5
            and abs(step * 1817 - math.tau) < 1e-5
            and any(d == 0 for d in mm))


def _verified(path, digest):
    data = path.read_bytes()
    if sha256(data).hexdigest() != digest:
        raise ValueError(f"{path.name} 与期末地图原件不符")
    return data


def _finite(values):
    return all(type(v) in (float, int) and math.isfinite(v) for v in values)


class RaceMatcher:
    def __init__(self, directory):
        meta = yaml.safe_load(_verified(directory / "map.yaml", check_map.YAML_HASH))
        data = _verified(directory / "map.pgm", check_map.PGM_HASH)
        self.res = meta["resolution"]
        self.x0, self.y0, _ = meta["origin"]
        with Image.open(BytesIO(data)) as image:
            self.width, self.height = image.size
            cells = image.tobytes()

        # Only the thresholded Euclidean distance matters. Mark that disk around
        # each occupied cell once, keeping unknown cells out of the pose mask.
        radius = max(0.115, self.res * 1.5)
        limit = math.floor(radius / self.res)
        offsets = range(-limit, limit + 1)
        disk = [(i, j) for i in offsets for j in offsets
                if math.hypot(i, j) * self.res <= radius]
        self.free = bytearray(len(cells))
        self.near = bytearray(len(cells))
        for index, gray in enumerate(cells):
            occupancy = 1 - gray / 255
            if occupancy < meta["free_thresh"]:
                self.free[index] = 1
            elif occupancy > meta["occupied_thresh"]:
                row, col = divmod(index, self.width)
                for i, j in disk:
                    if 0 <= col + i < self.width and 0 <= row + j < self.height:
                        self.near[index + i + j * self.width] = 1

    def _index(self, x, y):
        col = math.floor((x - self.x0) / self.res)
        row = self.height - 1 - math.floor((y - self.y0) / self.res)
        if 0 <= col < self.width and 0 <= row < self.height:
            return row * self.width + col
        return None

    def score(self, pose, scan, *, preview=False):
        """Fraction of sampled endpoints near a wall. Off-map hits count as misses."""
        if not isinstance(scan, dict) or (scan.get("issue") and not (preview and partial_g6(scan))):
            return 0.0
        try:
            mount, mm = scan["mount"], scan["mm"]
            angle, step = scan["angle"], scan["step"]
            if (
                any(not isinstance(p, (list, tuple)) or len(p) != 3 or not _finite(p)
                    for p in (pose, mount))
                or not _finite((angle, step)) or not step
                or not isinstance(mm, (list, tuple)) or not 40 <= len(mm) <= 8192
            ):
                return 0.0
            x, y, yaw = pose
            cell = self._index(x, y)
            if cell is None or not self.free[cell]:
                return 0.0
            indices = []
            near, far = (150, 6000) if preview else (80, 8000)
            for i, d in enumerate(mm):
                if type(d) is not int or not 0 <= d <= 100000:
                    return 0.0
                if near < d < far:
                    indices.append(i)
            if len(indices) < 40:
                return 0.0
            indices = indices[::max(1, len(indices) // 300)]
            dx, dy, heading = mount
            c, s = math.cos(yaw), math.sin(yaw)
            sx, sy = x + c * dx - s * dy, y + s * dx + c * dy
            matches = 0
            for i in indices:
                a = yaw + heading + angle + i * step
                r = mm[i] / 1000
                k = self._index(sx + r * math.cos(a), sy + r * math.sin(a))
                if k is not None:
                    matches += self.near[k]
            return matches / len(indices)
        except (KeyError, ValueError, OverflowError):
            return 0.0
