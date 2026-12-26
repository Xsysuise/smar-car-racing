"""Vehicle-only RealSense recorder. Nothing streams back while recording."""

import fcntl
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
from pathlib import Path

from .storage import PROFILES

ROOT = Path.home() / "xsysuise_racing/run/recordings"
TOPIC = "/camera/color/image_raw"
FPS = 15


def session(key):
    if not re.fullmatch(r"[0-9]{8}_[0-9]{6}_[a-f0-9]{8}", key):
        raise ValueError("录像编号无效")
    return ROOT / key


def write(path, data):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, ensure_ascii=False))
    tmp.replace(path)


def inspect(folder):
    path = folder / "state.json"
    if not path.is_file():
        return {"state": "starting"}
    state = json.loads(path.read_text())
    if (
        state["state"] in ("starting", "recording", "closing")
        and time.time() - path.stat().st_mtime > 20
    ):
        return {"state": "error", "detail": "车端录制进程失联，请检查车端文件"}
    return state


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            sha.update(chunk)
    return sha.hexdigest()


def encode(folder, next_image, stopped, healthy):
    """Sample the latest color frame on a wall clock, independent of camera FPS."""
    deadline = time.monotonic() + 7
    while True:
        stamp, frame = next_image()
        if frame is not None:
            break
        if stopped() or time.monotonic() > deadline:
            raise RuntimeError("未收到相机彩色帧，请检查 ROS 来源和相机")
        time.sleep(0.04)
    h, w = frame.shape[:2]
    video = folder / "color.mp4"
    tmp = folder / "color.part.mp4"
    command = [
        "ffmpeg",
        "-v",
        "error",
        "-nostdin",
        "-n",
        "-f",
        "rawvideo",
        "-pix_fmt",
        "bgr24",
        "-s",
        f"{w}x{h}",
        "-r",
        str(FPS),
        "-i",
        "pipe:0",
        "-an",
        "-c:v",
        "libx264",
        "-preset",
        "ultrafast",
        "-threads",
        "2",
        "-crf",
        "23",
        "-pix_fmt",
        "yuv420p",
        "-movflags",
        "+faststart",
        str(tmp),
    ]
    writer = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL)
    started = time.time()
    count = 0
    due = time.monotonic()
    try:
        while not stopped():
            stamp, frame = next_image()
            if (
                not healthy()
                or time.monotonic() - stamp > 3
                or frame.shape[:2] != (h, w)
            ):
                raise RuntimeError("相机中断或画面尺寸变化")
            if count % FPS == 0 and shutil.disk_usage(folder).free < 512 * 1024**2:
                raise RuntimeError("车端可用空间不足")
            writer.stdin.write(frame.tobytes())
            count += 1
            if count == 1 or count % FPS == 0:
                write(
                    folder / "state.json",
                    dict(state="recording", started=started, frames=count),
                )
            due = max(due + 1 / FPS, time.monotonic())
            time.sleep(max(0, due - time.monotonic()))
    finally:
        try:
            writer.stdin.close()
            writer.wait(timeout=15)
        finally:
            if writer.poll() is None:
                writer.kill()
                writer.wait()
    if writer.returncode or not count or not tmp.stat().st_size:
        raise RuntimeError("车端视频编码失败")
    write(folder / "state.json", dict(state="closing", started=started))
    tmp.replace(video)
    return dict(
        state="ready",
        started=started,
        ended=time.time(),
        frames=count,
        size=video.stat().st_size,
        sha256=digest(video),
    )


def capture(folder, profile):
    with (ROOT / "recorder.lock").open("a") as mutex:
        fcntl.flock(mutex, fcntl.LOCK_EX | fcntl.LOCK_NB)
        os.environ.update(
            ROS_MASTER_URI=f"http://127.0.0.1:{PROFILES[profile]}",
            ROS_HOSTNAME="127.0.0.1",
            ROS_HOME=str(folder),
            ROS_LOG_DIR=str(folder / "log"),
        )
        for key in ("ROS_IP", "ROS_NAMESPACE"):
            os.environ.pop(key, None)
        import rospy
        from cv_bridge import CvBridge
        from sensor_msgs.msg import Image

        rospy.init_node("race_color_record", anonymous=True, disable_rosout=True)
        bridge = CvBridge()
        latest = (0.0, None)

        def receive(msg):
            nonlocal latest
            if time.monotonic() - latest[0] >= 0.045:
                latest = (time.monotonic(), bridge.imgmsg_to_cv2(msg, "bgr8"))

        sub = rospy.Subscriber(
            TOPIC, Image, receive, queue_size=1, buff_size=12 * 1024**2
        )
        try:
            result = encode(
                folder,
                lambda: latest,
                lambda: (folder / "stop").exists(),
                lambda: not rospy.is_shutdown(),
            )
            write(folder / "state.json", result)
        finally:
            sub.unregister()
            rospy.signal_shutdown("record complete")


def command(action, key, profile):
    folder = session(key)
    if profile not in PROFILES:
        raise ValueError("来源无效")
    if action == "start":
        folder.mkdir(mode=0o700, parents=True, exist_ok=False)
        write(folder / "state.json", dict(state="starting"))
        with (folder / "encoder.log").open("ab") as log:
            subprocess.Popen(
                [
                    sys.executable,
                    "-Bu",
                    "-m",
                    "telemetry.camera",
                    "capture",
                    key,
                    profile,
                ],
                stdin=subprocess.DEVNULL,
                stderr=log,
                stdout=log,
                start_new_session=True,
                close_fds=True,
            )
    elif not folder.is_dir():
        if action in ("status", "stop"):
            return dict(
                state="error", detail="车端没有此录制，请确认车端连接后重新开始"
            )
        raise ValueError("找不到车端录制")
    elif action == "stop":
        (folder / "stop").touch()
    elif action == "fetch":
        if not (folder / "stop").exists() or inspect(folder)["state"] != "ready":
            raise ValueError("手动结束录制后才能传输")
        with (folder / "color.mp4").open("rb") as stream:
            shutil.copyfileobj(stream, sys.stdout.buffer, 1024 * 1024)
        return None
    elif action != "status":
        raise ValueError("无效操作")
    return inspect(folder)


if __name__ == "__main__":
    os.umask(0o077)
    action, key, profile = sys.argv[1:]
    if action == "capture":
        try:
            capture(session(key), profile)
        except Exception as error:
            write(
                session(key) / "state.json",
                dict(state="error", detail=str(error)[:160]),
            )
            raise
    else:
        result = command(action, key, profile)
        if result is not None:
            print(json.dumps(result, ensure_ascii=False))
