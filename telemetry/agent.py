"""Car side, entered through a fixed SSH command. Only this workspace's files are written."""

import argparse
import fcntl
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid
import xmlrpc.client

from .storage import CAR_LIMIT, PROFILES, Store, encode, valid_id
from .signals import Host, Signals

BASE = Path.home() / "xsysuise_racing" / "run" / "telemetry"
LEASE = 600


def master_pid(uri):
    class Transport(xmlrpc.client.Transport):
        def make_connection(self, host):
            conn = super().make_connection(host)
            conn.timeout = 0.45
            return conn

    try:
        with xmlrpc.client.ServerProxy(uri, transport=Transport()) as master:
            code, _, pid = master.getPid("/scorpio_state_reader")
            return pid if code == 1 else None
    except (OSError, xmlrpc.client.Error):
        return None


def subscribe(signals):
    import rospy
    from actionlib_msgs.msg import GoalStatusArray
    from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import Imu, LaserScan

    rospy.init_node(
        "scorpio_state_reader",
        anonymous=True,
        disable_signals=True,
        disable_rosout=True,
        log_level=rospy.ERROR,
    )
    topics = (
        ("/scan", LaserScan, signals.scan),
        ("/odometry/filtered", Odometry, signals.odom),
        ("/imu_data", Imu, signals.imu),
        ("/cmd_vel", Twist, signals.command),
        ("/amcl_pose", PoseWithCovarianceStamped, signals.amcl),
        ("/move_base/status", GoalStatusArray, signals.nav),
    )
    return rospy, [rospy.Subscriber(t, cls, fn, queue_size=10) for t, cls, fn in topics]


def record(store):
    # A second process may be launched before the first reports its heartbeat.
    # Only one process can own the observer lock, even across SSH reconnections.
    with (store.path.parent / "observer.lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            return
        settings = store.meta()
        profile = settings.get("desired")
        if profile not in PROFILES:
            return
        uri = "http://127.0.0.1:" + str(PROFILES[profile])
        os.environ.update(
            ROS_MASTER_URI=uri,
            ROS_HOSTNAME="127.0.0.1",
            ROS_HOME=str(store.path.parent / "ros"),
            ROS_LOG_DIR=str(store.path.parent / "ros/log"),
        )
        for key in ("ROS_IP", "ROS_NAMESPACE"):
            os.environ.pop(key, None)
        uid = uuid.uuid4().hex
        sensors, host = Signals(), Host()
        ros = None
        pid = None
        subs = []
        stop = []
        for sig in (signal.SIGTERM, signal.SIGINT):
            signal.signal(sig, lambda *_: stop.append(True))
        due = time.monotonic()
        with store.db() as db:
            store.put(db, "observer", uid)
            store.put(db, "source", profile)
            store.put(db, "error", "")
        try:
            while not stop:
                config = store.meta()
                if config.get("desired") != profile or float(config.get("until", 0)) < time.monotonic():
                    break
                current = master_pid(uri)
                if ros is not None and (ros.is_shutdown() or current != pid):
                    store.append(
                        uid, time.time(), profile, dict(sensors.snapshot(False), **host.read())
                    )
                    break
                if current and ros is None:
                    pid = current
                    ros, subs = subscribe(sensors)
                store.append(
                    uid, time.time(), profile, dict(sensors.snapshot(bool(ros)), **host.read())
                )
                with store.db() as db:
                    store.put(db, "heartbeat", time.monotonic())
                due = max(due + 1.0, time.monotonic())
                time.sleep(max(0, due - time.monotonic()))
        except Exception as exc:
            with store.db() as db:
                store.put(db, "error", type(exc).__name__)
            raise
        finally:
            with store.db() as db:
                store.put(db, "observer", "")
                store.put(db, "heartbeat", 0)
            if ros:
                for sub in subs:
                    sub.unregister()
                ros.signal_shutdown("telemetry closed")


def running(store):
    with (store.path.parent / "observer.lock").open("a") as f:
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            return False
        except BlockingIOError:
            return True


def launch():
    # No ROS launch, hardware access or service manager. Inherit no console pipes.
    subprocess.Popen(
        [
            "/bin/bash",
            "--noprofile",
            "--norc",
            "-c",
            "source /opt/ros/noetic/setup.bash && exec /usr/bin/python3 -B -m telemetry.agent record",
        ],
        cwd=Path(__file__).resolve().parents[1],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
        start_new_session=True,
        close_fds=True,
    )


def exchange(store, action, origin, cursor):
    now = time.monotonic()
    if action != "pull":
        with store.db() as db:
            store.put(db, "desired", action)
            store.put(db, "until", now + LEASE if action in PROFILES else 0)
    alive = running(store)
    meta = store.meta()
    if action in PROFILES and not alive:
        launch()
    page = store.batch(origin, cursor)
    beat = float(meta.get("heartbeat", 0))
    page.update(
        running=alive,
        session=meta.get("observer", "") if alive else "",
        profile=meta.get("source") if alive else None,
        age=round(max(0, now - beat), 2) if alive and beat else None,
        error=meta.get("error", ""),
        car_time=time.time(),
    )
    return page


def main():
    os.umask(0o077)
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=(*PROFILES, "off", "pull", "record"))
    parser.add_argument("origin", nargs="?", default="-")
    parser.add_argument("cursor", type=int, nargs="?", default=0)
    args = parser.parse_args()
    if args.cursor < 0 or not (args.origin == "-" or valid_id(args.origin)):
        parser.error("bad cursor")
    store = Store(BASE, CAR_LIMIT)
    if args.action == "record":
        record(store)
    else:
        print(encode(exchange(store, args.action, args.origin, args.cursor)))


if __name__ == "__main__":
    main()
