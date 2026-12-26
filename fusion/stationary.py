"""Quantify a *known stationary* raw JZD + live EKF bag. Never infers ground truth."""

import argparse
import json
import math
import statistics as st
from collections import defaultdict

from .bag import _attitude
from .live import CENTER_ODOM, ENCODER_TOPIC, IMU, STATUS
from .sensors import wrap


def summarize(records):
    streams = defaultdict(list)
    states = []
    for topic, msg, _ in records:
        if topic == STATUS:
            states.append(json.loads(msg.data))
        elif topic in (IMU, ENCODER_TOPIC, CENTER_ODOM):
            streams[topic].append((msg.header.stamp.to_sec(), msg))
    rates = {}
    for key in (IMU, ENCODER_TOPIC, CENTER_ODOM):
        data = streams[key]
        if len(data) < 3:
            raise ValueError("缺少实测数据 " + key)
        gaps = [b[0] - a[0] for a, b in zip(data, data[1:])]
        if min(gaps) <= 0:
            raise ValueError("时间戳重复或回退 " + key)
        rates[key] = dict(n=len(data), hz=len(gaps) / sum(gaps), max_gap_s=max(gaps))
    track = streams[CENTER_ODOM]
    start, end = track[0][0], track[-1][0]
    imu = streams[IMU]
    if start < imu[0][0] - 0.25 or end > imu[-1][0] + 0.25:
        raise ValueError("IMU 未覆盖融合输出")
    # Trapezoidal integral of the uncorrected gyro over the same interval.
    angle = 0.0
    for (a, first), (b, second) in zip(imu, imu[1:]):
        low, high = max(a, start), min(b, end)
        if low >= high:
            continue
        w = first.angular_velocity.z
        slope = (second.angular_velocity.z - w) / (b - a)
        angle += (high - low) * (w + slope * ((low - a) + (high - a)) / 2)
    gyro = [m.angular_velocity.z for t, m in imu if start <= t <= end]
    enc = [m.vector for _, m in streams[ENCODER_TOPIC] if m.vector.z == 1.0]
    if not enc or not gyro:
        raise ValueError("无有效双源区间")
    poses = [m.pose.pose for _, m in track]
    distances = [math.hypot(p.position.x - poses[0].position.x,
                            p.position.y - poses[0].position.y) for p in poses]
    yaw = [_attitude(p.orientation)[1] for p in poses]
    drift = [math.degrees(wrap(a - yaw[0])) for a in yaw]
    active = [s for s in states if start <= s["stamp"] <= end]
    return dict(
        reference="assumed stationary, relative to first published centre pose",
        rates=rates, duration_s=end-start, ready_delay_s=start-imu[0][0],
        encoder_valid=len(enc), absolute_wheel_m=sum(abs(v.x) for v in enc),
        gyro_mean_rad_s=st.mean(gyro), gyro_std_rad_s=st.pstdev(gyro),
        raw_yaw_deg=math.degrees(angle), ekf_start_yaw_deg=math.degrees(yaw[0]),
        ekf_end_yaw_drift_deg=drift[-1], ekf_peak_yaw_drift_deg=max(map(abs, drift)),
        ekf_end_drift_m=distances[-1], ekf_peak_drift_m=max(distances),
        ekf_rms_m=math.sqrt(st.mean(d*d for d in distances)),
        status_samples=len(active), interruptions=sum(not (s["ready"] and s["continuity"]) for s in active),
    )


if __name__ == "__main__":
    import rosbag

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag")
    args = parser.parse_args()
    with rosbag.Bag(args.bag, "r") as bag:
        result = summarize(bag.read_messages(topics=[IMU, ENCODER_TOPIC, CENTER_ODOM, STATUS]))
    print(json.dumps(result, indent=2, allow_nan=False))
