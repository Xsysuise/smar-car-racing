"""Bench observations from registered and rectified D435 colour and depth."""

from dataclasses import dataclass
from math import isfinite, radians

import cv2
import numpy as np


class FrontCamera:
    """Precompute optical rays in base_footprint, with z=0 at flat ground."""

    def __init__(self, shape, K, base_from_optical):
        h, w = shape
        k = np.asarray(K, dtype=float)
        tf = np.asarray(base_from_optical, dtype=float)
        if (k.shape != (3, 3) or tf.shape != (4, 4)
                or not np.isfinite(k).all() or not np.isfinite(tf).all()
                or min(k[0, 0], k[1, 1]) <= 0 or not np.allclose(k[2], [0, 0, 1])
                or not np.allclose(tf[3], [0, 0, 0, 1])
                or not np.allclose(tf[:3, :3].T @ tf[:3, :3], np.eye(3), atol=1e-4)
                or not np.isclose(np.linalg.det(tf[:3, :3]), 1, atol=1e-4)
                or not 0 < tf[2, 3] < 1 or tf[0, 2] < 0.5):
            raise ValueError("缺少有效的前置相机内外参")
        self.shape = h, w
        self.roi = (slice(h // 3, None, 2), slice(None, None, 2))
        v, u = np.mgrid[:h, :w][(slice(None),) + self.roi]
        pixels = np.stack([u, v, np.ones_like(u)])
        self.rays = ((tf[:3, :3] @ np.linalg.inv(k)) @ pixels.reshape(3, -1)).astype("f")
        self.origin = tf[:3, 3:4].astype("f")

    def observe(self, bgr, depth_m, skew_s):
        # Missing points never imply free space. No rear coverage, no actuator output.
        if (bgr.shape != (*self.shape, 3) or bgr.dtype != np.uint8
                or depth_m.shape != self.shape or depth_m.dtype.kind != "f"):
            raise ValueError("需要已配准的 BGR8 和以米为单位的浮点深度图")
        if not isfinite(skew_s) or abs(skew_s) > 0.035:
            return dict(valid=False, reason="彩色与深度帧不同步")
        d = depth_m[self.roi].ravel()
        good = np.isfinite(d) & (d > 0.12) & (d < 2.5)
        if good.mean() < 0.18:
            return dict(valid=False, reason="深度覆盖不足")
        x, y, z = self.origin + self.rays * np.where(good, d, 0)
        hsv = cv2.cvtColor(bgr[self.roi], cv2.COLOR_BGR2HSV)
        amber = cv2.inRange(hsv, (7, 32, 60), (35, 210, 255)).ravel() > 0
        near = good & (x > 0.30) & (x < 1.6)
        central = near & (abs(y) < 0.20)
        # Require actual samples on both sides of the projected driving corridor.
        if min((central & (y < 0)).sum(), (central & (y >= 0)).sum()) < 20:
            return dict(valid=False, reason="前向深度样本不足")
        wood = near & amber & (abs(y) < 0.65) & (z > -0.025) & (z < 0.32)
        deck = self.deck(x[wood], y[wood], z[wood])
        high = central & (z > 0.035) & (z < 0.5)
        # Keep raised ramp returns in this independent warning channel.
        mask = high.reshape(hsv.shape[:2]).astype(np.uint8)
        n, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
        obstacles = [float(np.quantile(x[labels.ravel() == i], 0.05)) for i in range(1, n)
                     if stats[i, cv2.CC_STAT_AREA] >= 8]
        return dict(valid=True, coverage=float(good.mean()), ramp=deck,
                    nearest_raised_x_m=min(obstacles, default=None))

    @staticmethod
    def deck(x, y, z):
        """Match a broad rising plane across contiguous 4 cm longitudinal strips."""
        if len(x) < 80:
            return None
        strips = []
        bins = np.floor(x / 0.04).astype(int)
        for i in np.unique(bins):
            selected = bins == i
            if selected.sum() < 10:
                continue
            right, left = np.quantile(y[selected], (0.03, 0.97))
            if left - right >= 0.26:
                strips.append((i, np.median(x[selected]), np.median(z[selected]), right, left))
        for j in range(len(strips) - 4):
            part = np.array(strips[j:j + 5])
            if part[-1, 0] - part[0, 0] != 4:
                continue
            slope, intercept = np.polyfit(part[:, 1], part[:, 2], 1)
            residual = np.abs(part[:, 2] - slope * part[:, 1] - intercept)
            if not 0.075 < slope < 0.55 or max(residual) > 0.012:
                continue
            entry = -intercept / slope
            if not 0.30 < entry < 1.5 or abs(entry - part[0, 1]) > 0.15:
                continue
            right, left = np.median(part[:, 3:5], axis=0)
            return dict(entry_x_m=float(entry), rise_per_m=float(slope),
                        visible_center_y_m=float((left + right) / 2),
                        visible_width_m=float(left - right), strips=5)
        return None


@dataclass
class Crossing:
    """Evidence sequence for inspection only. Positive pitch means nose up."""
    phase: str = "search"
    last: float = None
    start_m: float = None
    count: int = 0
    previous_m: float = None

    def update(self, stamp, pitch, metres, observation):
        if (not all(map(isfinite, (stamp, pitch, metres))) or abs(pitch) > radians(40)
                or not observation.get("valid")
                or self.last is not None and not 0 < stamp - self.last <= 0.25
                or self.previous_m is not None and not -0.005 <= metres - self.previous_m <= 0.10):
            self.phase = "unknown"
        self.last, self.previous_m = stamp, metres
        if self.phase in ("unknown", "passed"):
            return self.phase
        transitions = {
            "search": (bool(observation.get("ramp")), "approach"),
            "approach": (pitch > radians(4), "ascending"),
            "ascending": (pitch < -radians(4), "descending"),
            "descending": (abs(pitch) < radians(2), "passed"),
        }
        accept, next_phase = transitions[self.phase]
        if self.phase == "approach" and metres - self.start_m > 1.7:
            self.phase = "unknown"
            return self.phase
        if self.phase == "descending" and metres - self.start_m < 0.40:
            accept = False
        self.count = self.count + 1 if accept else 0
        if self.count >= 2:
            if next_phase in ("approach", "ascending"):
                self.start_m = metres
            self.phase, self.count = next_phase, 0
        return self.phase
