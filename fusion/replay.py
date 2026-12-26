"""Run a single recorded or synthetic drive with a fresh, private Noetic graph."""

import json
import math
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

from .bag import load_bag
from .lag import estimate_lag
from .scenarios import scenarios
from .score import health, reference, score
from .sensors import incremental, prepare

MASTER = "http://127.0.0.1:11341"
BASE = "base_footprint"
START = 0.21


def guard():
    if (
        os.getenv("ROS_MASTER_URI") != MASTER
        or os.getenv("ROS_HOSTNAME") != "127.0.0.1"
        or not Path("/.dockerenv").exists()
        or set(os.listdir("/sys/class/net")) != {"lo"}
    ):
        raise RuntimeError("请用 scripts/offline_fusion.sh 在断网容器中运行")


def measurement(obs):
    import rospy
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu

    stamp = rospy.Time.from_sec(START + obs["t"])
    if obs["kind"] == "imu":
        msg = Imu()
        msg.header.frame_id = BASE
        msg.orientation_covariance[0] = -1
        msg.linear_acceleration_covariance[0] = -1
        msg.angular_velocity.z = obs["w"]
        msg.angular_velocity_covariance[8] = (
            0.003 if obs["stationary"] else 0.015
        ) ** 2
    else:
        msg = Odometry()
        msg.header.frame_id = "odom"
        msg.child_frame_id = BASE
        msg.pose.pose.orientation.w = 1.0
        msg.twist.twist.linear.x = obs["v"]
        r = msg.twist.covariance
        if obs["kind"] == "wheel":
            r[0] = (0.004 if obs["stationary"] else 0.025) ** 2
            r[7] = 0.02**2  # nonholonomic vy constraint, not a second sensor
        else:
            msg.twist.twist.angular.z = obs["w"]
            r[0], r[35] = 0.06**2, 0.05**2
    msg.header.stamp = stamp
    return msg


def play(events, duration, with_laser, process, delta):
    import rosgraph
    import rospy
    from nav_msgs.msg import Odometry
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Imu

    master = rosgraph.Master("/fusion/monitor")

    def wait_for(ready, label):
        limit = time.monotonic() + 12
        while time.monotonic() < limit and process.poll() is None:
            try:
                if ready():
                    return
            except (OSError, rosgraph.MasterError, KeyError):
                pass
            time.sleep(0.03)
        raise RuntimeError(f"等待 {label} 失败，请检查回放日志")

    wait_for(lambda: master.getParam("/use_sim_time") is True, "仿真时钟")
    rospy.init_node("fusion_player", disable_rosout=True, disable_signals=True)
    clock = rospy.Publisher("/clock", Clock, queue_size=100)
    topics = {"wheel": Odometry, "imu": Imu}
    outputs = {"ekf": "/fusion/odometry"}
    if with_laser:
        topics["laser"] = Odometry
        outputs["assisted"] = "/fusion/assisted"
    if delta:
        topics.update(delta_imu=Imu, delta_wheel=Odometry)
        outputs["delta"] = "/fusion/delta"
    pubs = {
        k: rospy.Publisher("/fusion/input/" + k, cls, queue_size=128)
        for k, cls in topics.items()
    }
    tracks = {k: [] for k in outputs}
    errors = []

    def receive(msg, key):
        if msg.header.frame_id != "odom" or msg.child_frame_id != BASE:
            errors.append("EKF 坐标系异常")
            return
        q = msg.pose.pose.orientation
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        t = round(msg.header.stamp.to_sec() - START, 8)
        if not all(map(math.isfinite, (x, y, yaw, t))) or t < 0:
            errors.append("EKF 位姿无效")
            return
        if tracks[key] and t == tracks[key][-1][0]:
            return
        tracks[key].append([t, x, y, yaw])

    subs = [
        rospy.Subscriber(topic, Odometry, receive, callback_args=k, queue_size=256)
        for k, topic in outputs.items()
    ]
    clock.publish(Clock(rospy.Time.from_sec(START - 0.2)))
    wait_for(
        lambda: (
            all(s.get_num_connections() == 1 for s in subs)
            and all(
                p.get_num_connections()
                == (2 if with_laser and k in ("imu", "wheel") else 1)
                for k, p in pubs.items()
            )
        ),
        "EKF 连接",
    )
    published = dict(master.getSystemState()[0])
    if any(
        t not in ("/clock", "/rosout", "/rosout_agg", "/diagnostics")
        and not t.startswith("/fusion/")
        for t in published
    ):
        raise RuntimeError("回放中发现未隔离的发布者")
    # Advance a private clock in small steps. Keep original measurement stamps
    # and sample rates, never publish a reference, command or transform.
    messages = [(e["t"], pubs[e["kind"]], measurement(e)) for e in events]
    messages.extend((e["t"], pubs["delta_" + e["kind"]], measurement(e)) for e in delta)
    messages.sort(key=lambda item: item[0])
    index = 0
    for i in range(-10, math.ceil((duration + 0.24) * 50) + 1):
        t = i / 50
        while index < len(messages) and messages[index][0] <= t:
            _, pub, msg = messages[index]
            pub.publish(msg)
            index += 1
        clock.publish(Clock(rospy.Time.from_sec(START + t)))
        time.sleep(0.0025)
    wait_for(
        lambda: all(p and p[-1][0] >= duration - 0.1 for p in tracks.values()), "末帧"
    )
    for sub in subs:
        sub.unregister()
    if process.poll() is not None or errors:
        raise RuntimeError(errors[:1] or "EKF 提前退出")
    for key, track in tracks.items():
        if not track or track[0][0] > 0.25 or len(track) < duration * 10:
            raise RuntimeError(f"{key} 频率过低或首帧超时")
    return tracks


def run(name, path=None):
    guard()
    if path:
        rows, meta = load_bag(path)
        source = "bag"
    else:
        rows = scenarios()[name]
        source, meta = "synthetic", {}
    duration = rows[-1]["t"]
    events, stats = prepare(rows)
    with_laser = any(e["kind"] == "laser" for e in rows)
    delta = []
    if source == "bag" or name == "speed_lag":
        delta, meta["delta_stats"] = prepare(incremental(rows))
        meta["delta_outages"] = health(delta, duration)
    cmd = [
        "roslaunch",
        "-p",
        "11341",
        "/repo/fusion/ros/replay.launch",
        "use_laser:=" + str(with_laser).lower(),
        "use_delta:=" + str(bool(delta)).lower(),
    ]
    with open("/out/" + name + ".log", "w") as log:
        proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT)
        try:
            tracks = play(events, duration, with_laser, proc, delta)
        finally:
            if proc.poll() is None:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=10)
    if delta:
        meta["lag"] = estimate_lag(rows)
    ref = reference(rows, source)
    if with_laser:
        tracks["laser"] = [[r["t"], *r["pose"]] for r in rows if r["kind"] == "laser"]
    gaps = health(events, duration)
    metrics = {k: score(ref, track) for k, track in tracks.items()}
    tracks["reference"] = ref
    result = {
        "name": name,
        "source": source,
        "metadata": meta,
        "stats": stats,
        "duration_s": duration,
        "tracks": tracks,
        "metrics": metrics,
        "outages": gaps,
        "continuous_inputs": not (gaps or meta.get("delta_outages")),
        "autonomous_allowed": False,
    }
    Path("/out", name + ".json").write_text(
        json.dumps(result, ensure_ascii=False, allow_nan=False)
    )
    baseline = "原始里程计" if source == "bag" else "仿真真值"
    differences = "  ".join(
        f"{k} {v['rmse_m'] * 100:.2f} cm" for k, v in metrics.items()
    )
    print(
        f"{name}  相对{baseline}的位置均方根差  {differences}  轮速或 IMU 断流 {len(gaps)} 次"
    )


if __name__ == "__main__":
    run(*sys.argv[1:])
