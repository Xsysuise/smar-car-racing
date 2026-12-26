"""Replay an aligned RGB-D sequence from NPZ files. No ROS imports."""

import argparse
import json
from pathlib import Path

import numpy as np

from .front import Crossing, FrontCamera
from .corridor import estimate_corridor


def synthetic():
    """Analytic horizontal camera looking over a floor, incline and low box."""
    h, w = 240, 320
    k = np.array([[205., 0, w / 2], [0, 205., h / 2], [0, 0, 1]])
    tf = np.array([[0., 0, 1, 0.1], [-1., 0, 0, 0], [0, -1., 0, 0.25], [0, 0, 0, 1.]])
    v, u = np.mgrid[:h, :w]
    down = (v - h / 2) / 205
    right = (u - w / 2) / 205
    floor = 0.25 / np.maximum(down, 0.01)
    inclined = (0.25 + 0.18 * 0.70) / np.maximum(down + 0.18, 0.01)
    ramp = (inclined >= 0.70) & (inclined < 1.35) & (abs(right * inclined + 0.03) < 0.32)
    box = (abs(right * 0.51 - 0.10) < 0.045) & (abs(0.25 - down * 0.51 - 0.04) < 0.04)
    # Independent geometric fixture. Both walls are in vehicle coordinates.
    x = np.linspace(-0.6, 1.0, 81)
    walls = np.vstack([np.column_stack((x, np.full_like(x, side * 0.6 + 0.21)))
                       for side in (1, -1)])
    for i in range(28):
        depth = np.where(ramp, inclined, floor).astype("f")
        bgr = np.full((h, w, 3), 150, np.uint8)
        bgr[ramp] = (97, 163, 210)
        if i == 0:
            bgr[box] = 90
            depth[box] = 0.51
        pitch = 0.12 if 4 <= i < 13 else -0.12 if 13 <= i < 24 else 0.
        yield dict(bgr=bgr, depth_m=depth, K=k, base_from_optical=tf, stamp=i / 10,
                   depth_stamp=i / 10, pitch=pitch, metres=0.024 * i,
                   walls_xy=walls, width_m=1.20, scan_stamp=i / 10)


def recording(folder):
    files = sorted(folder.glob("*.npz"))
    if not files:
        raise ValueError("目录中没有 RGB-D 帧")
    for path in files:
        with np.load(path, allow_pickle=False) as data:
            yield dict(data)


def process(frames, motion=False):
    camera = previous = None
    prior_valid = False
    crossing = Crossing()
    if motion:
        from .odometry import estimate_motion
    for f in frames:
        stamp, k, tf = float(f["stamp"]), f["K"], f["base_from_optical"]
        bgr = f["bgr"]
        if not np.isfinite(stamp):
            raise ValueError("无效帧时间")
        if camera is None:
            camera = FrontCamera(bgr.shape[:2], k, tf)
        elif not np.allclose(previous["K"], k) or not np.allclose(previous["base_from_optical"], tf):
            raise ValueError("同一段回放期间相机标定发生变化")
        obs = camera.observe(bgr, f["depth_m"], stamp - float(f["depth_stamp"]))
        phase = crossing.update(stamp, float(f["pitch"]), float(f["metres"]), obs)
        row = dict(t=stamp, phase=phase, front=obs)
        if "walls_xy" in f:
            skew = abs(float(f["scan_stamp"]) - stamp)
            row["corridor"] = (estimate_corridor(f["walls_xy"], float(f["width_m"]))
                               if skew <= 0.05 else dict(valid=False, reason="stale_scan"))
        if motion and previous is not None and obs["valid"] and prior_valid:
            row["motion"] = estimate_motion(previous["bgr"], previous["depth_m"], bgr,
                                            k, stamp - float(previous["stamp"]))
            if row["motion"]["valid"]:
                import cv2

                m = row["motion"]
                change = np.eye(4)
                change[:3, :3] = cv2.Rodrigues(np.asarray(m["rotation_vector_rad"]))[0]
                change[:3, 3] = m["translation_m"]
                body = tf @ change @ np.linalg.inv(tf)
                m["base_translation_m"] = body[:3, 3].tolist()
                m["base_yaw_rad"] = float(np.arctan2(body[1, 0], body[0, 0]))
                m["encoder_delta_m"] = float(f["metres"]) - float(previous["metres"])
        previous, prior_valid = f, obs["valid"]
        yield row


def main():
    parser = argparse.ArgumentParser(description="D435 对齐深度离线观测")
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--synthetic", action="store_true")
    source.add_argument("--frames", type=Path)
    parser.add_argument("--motion", action="store_true")
    args = parser.parse_args()
    frames = synthetic() if args.synthetic else recording(args.frames)
    for row in process(frames, args.motion):
        print(json.dumps(row, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
