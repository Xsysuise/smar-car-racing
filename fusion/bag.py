"""Read Scorpio course bags offline, without starting ROS or replaying topics.

Read either signed encoder intervals or legacy wheel speed together with IMU.
The optional pose is the original odometry track for comparison. In these bags
its heading already comes from the IMU. It must not be used as ground truth.
"""

import math
from collections import Counter
from pathlib import Path

from .kinematics import REAR

ENCODER_TOPIC = "/fusion/raw/encoder"
_TOPICS = {"/odom": "wheel", "/imu_data": "imu", ENCODER_TOPIC: "encoder"}


def _attitude(q):
    """Return (pitch, yaw) from a finite, approximately unit quaternion."""
    scale = math.hypot(q.x, q.y, q.z, q.w)
    if not 0.95 <= scale <= 1.05:
        return None
    x, y, z, w = (v / scale for v in (q.x, q.y, q.z, q.w))
    return (
        math.asin(max(-1.0, min(1.0, 2 * (w * y - x * z)))),
        math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)),
    )


def _events(records):
    rows = []
    dropped, missing, counts = Counter(), Counter(), Counter()
    latest = {}
    heading = {"imu": {}, "wheel": {}}
    for topic, msg, _ in records:
        kind = _TOPICS[topic]
        stamp = msg.header.stamp.to_nsec()
        if stamp <= latest.get(kind, 0):
            dropped[kind + "_stamp"] += 1
            continue
        frame = msg.header.frame_id.lstrip("/")
        event = {"kind": kind}
        angles = None
        if kind == "encoder":
            if frame != REAR:
                dropped["encoder_frame"] += 1
                continue
            event.update(ds=msg.vector.x, dt=msg.vector.y, valid=msg.vector.z == 1.0)
        elif kind == "wheel":
            if frame != "odom" or msg.child_frame_id.lstrip("/") != "base_footprint":
                dropped["wheel_frame"] += 1
                continue
            speed = msg.twist.twist.linear.x
            if not math.isfinite(speed):
                dropped["wheel_speed"] += 1
                continue
            event["v"] = speed
            p = msg.pose.pose
            angles = _attitude(p.orientation)
            if angles and math.isfinite(p.position.x) and math.isfinite(p.position.y):
                event["pose"] = [p.position.x, p.position.y, angles[1]]
            else:
                missing["pose"] += 1
        else:
            if frame != "IMU_link":
                dropped["imu_frame"] += 1
                continue
            rate = msg.angular_velocity.z
            if msg.angular_velocity_covariance[0] == -1 or not math.isfinite(rate):
                dropped["imu_rate"] += 1
                continue
            event["w"] = rate
            angles = None
            if msg.orientation_covariance[0] != -1:
                angles = _attitude(msg.orientation)
            if angles:
                # Scorpio's IMU_link is mounted at yaw pi. Body pitch flips,
                # gyro Z keeps its sign. The bags have no TF for cross-checks.
                event["pitch"] = -angles[0]
            else:
                missing["pitch"] += 1

        if angles:
            heading[kind][msg.header.seq] = (stamp, angles[1])
        latest[kind] = stamp
        counts[kind] += 1
        rows.append((stamp, event))

    if not counts["imu"] or not (counts["wheel"] or counts["encoder"]):
        raise ValueError(f"缺少可用的 IMU、轮速或编码器记录，跳过项 {dict(dropped)}")
    # The bag recorder occasionally receives /odom first. Preserve sensor stamp
    # precision by subtracting the common origin in integer nanoseconds.
    rows.sort(key=lambda row: row[0])
    origin = rows[0][0]
    for stamp, event in rows:
        event["t"] = (stamp - origin) * 1e-9

    # Compare near-simultaneous, same-sequence headings for diagnostics only.
    diffs = []
    for seq in heading["imu"].keys() & heading["wheel"].keys():
        ti, yi = heading["imu"][seq]
        tw, yw = heading["wheel"][seq]
        if abs(ti - tw) <= 1_000_000:
            diffs.append(abs(math.remainder(yi - yw, math.tau)))
    meta = {
        "duration_s": rows[-1][1]["t"],
        "counts": dict(counts),
        "dropped": dict(dropped),
        "missing": dict(missing),
        "yaw_pairs": len(diffs),
        "max_yaw_difference_rad": max(diffs, default=None),
        "pose_is_ground_truth": False,
    }
    return [event for _, event in rows], meta


def load_bag(path, *, require_encoder=False):
    """Read an indexed ROS 1 bag. Times are relative seconds, angles in radians."""
    import rosbag

    with rosbag.Bag(str(path), "r") as bag:
        info = bag.get_type_and_topic_info().topics
        # On the shared stack /odom may be RF2O, even with a working encoder.
        # Exclude it completely if the dedicated raw stream is present.
        wheel_topic = (
            (ENCODER_TOPIC, "geometry_msgs/Vector3Stamped")
            if require_encoder or ENCODER_TOPIC in info
            else ("/odom", "nav_msgs/Odometry")
        )
        for topic, expected in (wheel_topic, ("/imu_data", "sensor_msgs/Imu")):
            if topic not in info or info[topic].msg_type != expected:
                raise ValueError(f"需要 {topic} ({expected})")
        events, meta = _events(bag.read_messages(topics=[wheel_topic[0], "/imu_data"]))
        meta["wheel_topic"] = wheel_topic[0]
    meta["source"] = Path(path).name
    return events, meta
