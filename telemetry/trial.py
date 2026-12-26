"""Supervised, low-speed segmented run. No publishers, commands or scan interpolation."""

from collections import deque
import math

from .gate import PLANNER_INPUT
from .matching import partial_g6
from .anchor import TOPIC as CORRECTION

FLAG = "/move_base/xsysuise_segmented_trial"
PARTIAL = "/ydlidar_lidar_publisher/partial_scan"
PARTIAL_REASON = "G6 单圈降级观测，禁止参与融合"
SCAN_WAIT = "分段试车等待连续有效单圈扫描"
LOSSES = ("primary_gap", "primary_timeout", "bad_primary", "queue_age", "lost_interval", "invalid_sample")


def trial_graph(ros, pub, sub):
    """Only an isolated raw-scan AMCL with a single armed-by-request velocity gate."""
    return (
        pub.get(PLANNER_INPUT) == ["/move_base"] and sub.get(PLANNER_INPUT) == [ros.get_name()]
        and not pub.get("/xsysuise_racing/preview/cmd_vel")
        and not sub.get("/xsysuise_racing/preview/cmd_vel")
        and pub.get("/map") == ["/map_server"] and pub.get("/amcl_pose") == ["/amcl"]
        and pub.get("/scan") == ["/ydlidar_lidar_publisher"]
        and pub.get("/odometry/filtered") == ["/race_fusion"]
        and pub.get("/fusion/status") == ["/race_fusion"]
        and pub.get(CORRECTION) == ["/trial_anchor"]
        and ros.get_param("/amcl/tf_broadcast", True) is False
        and "/amcl" in sub.get("/scan", ()) and "/amcl" not in sub.get("/fusion/scan", ())
        and not set(pub.get("/initialpose", ())) - {ros.get_name()}
        and ros.get_param(FLAG, False) is True and ros.get_param(PARTIAL, False) is True
    )


def epoch(fusion):
    counts = fusion.get("counts", {})
    return tuple(counts.get(key, 0) for key in LOSSES)


def fusion_ok(fusion):
    # The 5 Hz EKF report describes its own laser input. In a trial the
    # 10 Hz G6 is checked directly, including source, geometry and age.
    return bool(fusion and fusion.get("ready") is True
                and type(fusion.get("continuity")) is bool
                and fusion.get("scan_issue") in (PARTIAL_REASON, "无新鲜扫描")
                and all(type(fusion.get("counts", {}).get(k)) is int
                        and fusion["counts"][k] > 0 for k in ("imu", "encoder", "wheel")))


def projected_uncertainty(fix, velocities, age, distance):
    """Short EKF bridge for a rejected AMCL sample on a constrained leg.

    Use the accepted map covariance and measured twist uncertainties. Add
    standard deviations rather than assuming independent filter outputs.
    """
    if not fix or not velocities or not 0 <= age <= .5 or not 0 <= distance <= .06:
        return None
    if not all(velocities):
        return None
    xx, xy, _, yy, _, aa = fix
    yaw = math.sqrt(aa) + age * max(math.sqrt(v[5]) for v in velocities)
    speed = max(math.sqrt(v[0] + v[3]) for v in velocities)
    extra = speed * age + distance * yaw
    major = math.sqrt((xx + yy + math.hypot(xx - yy, 2 * xy)) / 2)
    pad = (2 * major + extra) * extra
    # Bound the projected vehicle-end error even with correlated yaw.
    pad += .60 * (major + extra) * yaw
    return [xx + pad, xy, 0., yy + pad, 0., yaw * yaw]


class TrialScans:
    """Observe each real ray. Reproject a short history into the current base frame."""

    def __init__(self):
        self.turns = deque(maxlen=4)
        self.confirmed = None

    def push(self, stamp, scan, odom):
        if not partial_g6(scan) or not odom or not odom[2] or abs(stamp - odom[0].stamp.to_sec()) > .22:
            self.turns.clear()
            return
        if self.turns and not 0 < stamp - self.turns[-1][0] <= .24:
            self.turns.clear()
        rays = []
        for i, mm in enumerate(scan["mm"]):
            if mm:
                a = scan["angle"] + i * scan["step"]
                rays.append((mm * .001 * math.cos(a), mm * .001 * math.sin(a)))
        self.turns.append((stamp, scan["seq"], odom[2], rays))

    def qualify(self, f, wall, busy):
        f["trial"] = True
        raw = f.get("scan")
        f["raw_scan_issue"] = f.get("scan_issue")
        f["front_clear"] = f["rear_clear"] = False
        fusion = f.get("fusion")
        if not fusion_ok(fusion) or not f.get("odom") or not 0 <= f["odom_age"] <= .25:
            f["scan_issue"] = "分段试车等待新鲜的编码器、IMU 与 G6 单圈回执"
            return
        if busy and self.confirmed != epoch(fusion):
            f["localization_issue"] = "本轮定位后里程计发生中断，须停稳后重新定位"
            return
        # Past faults remain recorded. Only an explicit new fix can bind this
        # epoch to a run. Recheck the bound epoch at every velocity write.
        f["localization_issue"] = f["amcl_issue"]
        turns = [turn for turn in tuple(self.turns)
                 if raw and turn[1] <= raw["seq"] and 0 <= wall - turn[0] <= .52]
        if (not partial_g6(raw) or not raw.get("mount") or not 0 <= f["scan_age"] <= .75
                or not any(raw["mm"])):
            f["scan_issue"] = "G6 单圈数据不可用或过期"
            return
        if (f["scan_age"] > .38 or not turns or turns[-1][1] != raw["seq"]
                or not turns[-1][3]):
            f["scan_issue"] = SCAN_WAIT
            if busy:
                f["trial_hold"] = SCAN_WAIT
            return
        f["ray_count"] = len(turns[-1][3])
        f["scan_issue"] = ""
        blocked = [False, False]
        sectors = [0, 0]
        f["front_clear"], f["rear_clear"] = corridors(turns, raw["mount"], f["odom"], blocked, sectors)
        f["front_sectors"], f["rear_sectors"] = (bin(mask).count("1") for mask in sectors)
        f["front_mask"], f["rear_mask"] = sectors
        f["front_obstacle"], f["rear_obstacle"] = blocked


def tracking(frame, reverse=False):
    """Use the map check at the scan time, not the last AMCL publication time."""
    side = "rear" if reverse else "front"
    if frame.get(side + "_obstacle") or frame.get("scan_issue") or frame.get("conflict"):
        return
    if (frame.get("method") != "TF" or frame.get("localization_issue") != frame.get("amcl_issue")
            or not 0 <= frame.get("odom_age", 99) <= .25):
        return
    gap = frame.get(side + "_clear") is not True
    age = frame.get("correction_age", 99)
    distance = frame.get("uncorrected_distance", 0.)
    if not frame.get("anchor_stamp", 0) > 0 or frame.get("map_verified") is not True:
        reason = "等待当前激光与地图吻合"
        frame.update(tracking="hold", tracking_detail=reason, trial_hold=reason, localization_issue=reason)
        return
    # TF retains the last accepted offset. Do not use the rejected AMCL pose.
    frame["localization_issue"] = ""
    if gap:
        reason = "后方缺少有效观测" if reverse else "前方缺少有效观测"
        frame.update(tracking="hold", tracking_detail=reason, trial_hold=reason)
    elif frame["amcl_issue"] or age > .7:
        frame.update(tracking="ekf", tracking_detail=f"激光与地图吻合，轮速与 IMU 已推算 {distance:.2f} m")
    else:
        frame.update(tracking="corrected", tracking_detail="轮速与 IMU 连续跟踪，AMCL 校正地图坐标")


def corridors(turns, mount, pose, blocked=None, sectors=None):
    # Report the original 60 cm cross-section for comparison with old logs.
    # Test actual rays crossing the near-obstacle boundary separately. A
    # persistent G6 hole may place every useful return on the same side.
    mx, my, mt = mount
    x, y, heading = pose
    ca, sa = math.cos(heading), math.sin(heading)
    seen = [0, 0]
    crossings = [0, 0]
    if blocked is None:
        blocked = [False, False]
    for _, _, (ox, oy, theta), rays in turns:
        dh = theta - heading
        c, s = math.cos(dh), math.sin(dh)
        sx = ca * (ox-x) + sa * (oy-y) + mx*c - my*s
        sy = ca * (oy-y) - sa * (ox-x) + mx*s + my*c
        c, s = math.cos(dh+mt), math.sin(dh+mt)
        for px, py in rays:
            dx, dy = c*px - s*py, s*px + c*py
            end, side = sx + dx, sy + dy
            back = end < 0
            if abs(end) < .46:
                if abs(side) < .18:
                    blocked[back] = True
                continue
            if abs(dx) < .01:
                continue
            t = ((-.46 if back else .46) - sx) / dx
            if 0 <= t <= 1 and abs(sy + t * dy) < .16:
                crossings[back] += 1
            if abs(end) < .60:
                continue
            lat = sy + ((-.60 if back else .60) - sx) * dy / dx
            if -.16 <= lat < .16:
                seen[back] |= 1 << min(7, int((lat + .16) / .04))
    if sectors is not None:
        sectors[:] = seen
    # A lone outlier cannot establish directional visibility. Any close
    # hit in that direction still wins, regardless of scan density.
    return tuple(count >= 2 and not obstacle for count, obstacle in zip(crossings, blocked))
