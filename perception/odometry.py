"""Offline RGB-D odometry from rectified BGR frames and aligned depth in metres.

The result is the current camera pose in the previous optical frame (right,
down, forward). No map pose, vehicle extrinsics, TF or ROS publication here.
"""

import math
from numbers import Real

MIN_INLIERS = 20
MIN_RATIO = 0.65
MAX_RMSE_PX = 1.25
MAX_SPEED = 1.0
MAX_ROTATION_RATE = 3.0


def estimate_motion(previous_bgr, previous_depth_m, current_bgr, K, dt):
    """Track corners both ways, match 3-D to 2-D and validate an inverse PnP pose."""
    result = dict(
        valid=False, reason="", dt_s=None,
        tracked=0, depth_points=0, inliers=0, inlier_ratio=0.0,
        reprojection_rmse_px=None, translation_m=None, rotation_vector_rad=None,
    )

    def reject(reason):
        result["reason"] = reason
        return result

    if isinstance(dt, bool) or not isinstance(dt, Real) or not math.isfinite(dt):
        return reject("invalid_time")
    result["dt_s"] = float(dt)
    if not 0.005 <= dt <= 0.25:
        return reject("invalid_time")

    try:
        import cv2
        import numpy as np
    except ImportError:
        return reject("missing_opencv_or_numpy")

    try:
        K = np.asarray(K, dtype=np.float64)
        depth = np.asarray(previous_depth_m)
        a, b = np.asarray(previous_bgr), np.asarray(current_bgr)
    except (ValueError, TypeError, OverflowError):
        return reject("invalid_input")
    if (
        a.dtype != np.uint8 or b.dtype != np.uint8 or a.shape != b.shape
        or a.ndim != 3 or a.shape[2] != 3 or min(a.shape[:2]) < 32
    ):
        return reject("invalid_image")
    if depth.shape != a.shape[:2] or depth.dtype.kind != "f":
        return reject("invalid_depth")
    h, w = depth.shape
    if (
        K.shape != (3, 3) or not np.isfinite(K).all() or K[0, 0] <= 0 or K[1, 1] <= 0
        or not (0 <= K[0, 2] < w and 0 <= K[1, 2] < h)
        or not np.allclose(K[2], [0, 0, 1]) or K[0, 1] or K[1, 0]
    ):
        return reject("invalid_intrinsics")

    try:
        first = cv2.cvtColor(a, cv2.COLOR_BGR2GRAY)
        second = cv2.cvtColor(b, cv2.COLOR_BGR2GRAY)
        p = cv2.goodFeaturesToTrack(first, 500, 0.015, 8, blockSize=5)
        if p is None or len(p) < MIN_INLIERS:
            return reject("few_features")
        opts = dict(winSize=(21, 21), maxLevel=3)
        q, ok, _ = cv2.calcOpticalFlowPyrLK(first, second, p, None, **opts)
        if q is None:
            return reject("few_tracks")
        back, reverse, _ = cv2.calcOpticalFlowPyrLK(second, first, q, None, **opts)
        if back is None:
            return reject("few_tracks")
        good = (ok & reverse).ravel().astype(bool)
        good &= np.linalg.norm((back - p).reshape(-1, 2), axis=1) <= 1.0
        for pts in (p, q):
            good &= ((pts[:, 0] >= [2, 2]) & (pts[:, 0] < [w - 2, h - 2])).all(axis=1)
        p, q = p[good, 0], q[good, 0]
        result["tracked"] = len(p)
        if len(p) < MIN_INLIERS:
            return reject("few_tracks")

        # Reject mixed foreground/background depths at silhouette edges.
        u, v = np.rint(p).astype(int).T
        offsets = np.arange(-1, 2)
        patch = depth[v[:, None, None] + offsets[:, None], u[:, None, None] + offsets]
        z = np.median(patch, axis=(1, 2))
        good = np.isfinite(z) & (z >= 0.25) & (z <= 5.0)
        with np.errstate(invalid="ignore"):
            good &= (np.abs(patch - z[:, None, None]) <= 0.03 * z[:, None, None]).sum((1, 2)) >= 6
        result["depth_points"] = int(good.sum())
        if result["depth_points"] < MIN_INLIERS:
            return reject("few_depth_points")
        q = q[good].astype(np.float64)
        xy = (p[good] - K[:2, 2]) / K.diagonal()[:2]
        xyz = np.column_stack((xy * z[good, None], z[good]))
        ok, r, t, idx = cv2.solvePnPRansac(
            xyz, q, K, None, iterationsCount=100, reprojectionError=2.5,
            confidence=0.995, flags=cv2.SOLVEPNP_EPNP,
        )
        if not ok or idx is None:
            return reject("pnp_failed")
        idx = idx.ravel()
        result.update(inliers=len(idx), inlier_ratio=len(idx) / len(xyz))
        if len(idx) < MIN_INLIERS or result["inlier_ratio"] < MIN_RATIO:
            return reject("few_inliers")
        hull = cv2.convexHull(q[idx].astype(np.float32))
        if cv2.contourArea(hull) < 0.05 * w * h:
            return reject("localized_inliers")
        r, t = cv2.solvePnPRefineLM(xyz[idx], q[idx], K, None, r, t)
        R = cv2.Rodrigues(r)[0]
        if not np.isfinite(R).all() or not np.isfinite(t).all():
            return reject("invalid_pose")
        if np.any(xyz[idx] @ R[2] + t[2, 0] <= 0.0):
            return reject("behind_camera")
        projected = cv2.projectPoints(xyz[idx], r, t, K, None)[0][:, 0]
        rmse = float(np.sqrt(np.mean(np.sum((projected - q[idx]) ** 2, axis=1))))
    except cv2.error:
        return reject("opencv_error")

    if not math.isfinite(rmse):
        return reject("invalid_reprojection")
    result["reprojection_rmse_px"] = rmse
    if rmse > MAX_RMSE_PX:
        return reject("high_reprojection_error")
    # PnP maps previous landmarks into the current camera. Invert that transform.
    translation = -R.T @ t
    distance, angle = float(np.linalg.norm(translation)), float(np.linalg.norm(r))
    if not math.isfinite(distance) or not math.isfinite(angle):
        return reject("invalid_pose")
    result.update(distance_m=distance, angle_rad=angle)
    if distance > MAX_SPEED * dt + 0.005 or angle > MAX_ROTATION_RATE * dt + 0.02:
        return reject("implausible_motion")
    result.update(
        valid=True, reason="ok", translation_m=translation.ravel().tolist(),
        rotation_vector_rad=(-r).ravel().tolist(),
    )
    return result
