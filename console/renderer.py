"""Native RViz, connected to a private ROS graph by a strictly inbound ROS mirror."""

import json
import os
import queue
import select
import struct
import subprocess
import threading
import time
from collections import deque, namedtuple
from pathlib import Path

from telemetry.storage import PROFILES

from .desktop import graphics_args

Picture = namedtuple(
    "Picture", "seq jpg received profile frame beams scanned meta", defaults=(None,)
)
FOLDER = Path(__file__).resolve().parent / "rviz"
ROOT = FOLDER.parents[1]


def command_line(visible):
    build = ROOT / "run" / "rviz"
    build.mkdir(exist_ok=True, parents=True)
    maps = ROOT / "run" / "maps"
    maps.mkdir(mode=0o700, exist_ok=True)
    assets = Path(
        os.environ.get("SCORPIO_MODEL_SRC", ROOT.parent / "catkin_ws" / "src")
    ).resolve()
    opts = [
        "docker",
        "run",
        "--pull=never",
        "--rm",
        "-i",
        "--network",
        "none",
        "--cap-drop=ALL",
        "--security-opt=no-new-privileges",
        "--user",
        f"{os.getuid()}:{os.getgid()}",
        "-e",
        "HOME=/tmp",
        "-v",
        f"{FOLDER}:/renderer:ro",
        "-v",
        f"{build}:/build",
        "-v",
        f"{maps}:/maps",
    ]
    for package in ("scorpio_description", "ydlidar_g2"):
        src = assets / package
        if (src / "package.xml").is_file():
            opts += ["-v", f"{src}:/assets/{package}:ro"]
    return (
        opts
        + graphics_args(visible)
        + ["--entrypoint", "/bin/bash", "ros-noetic-course:latest", "/renderer/run.sh"]
    )


def close_process(proc):
    if proc:
        if proc.stdin and not proc.stdin.closed:
            try:
                proc.stdin.close()
            except OSError:
                pass
        try:
            proc.wait(timeout=2)
        except subprocess.TimeoutExpired:
            proc.terminate()
            try:
                proc.wait(1)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
        proc.stdout.close()


class Renderer:
    def __init__(self, desktop):
        self.visible = desktop
        self.picture = None
        self.recent = deque(maxlen=12)
        self.actions = queue.Queue(maxsize=20)
        self.message = "正在启动 NVIDIA RViz"
        self.sequence = 0
        self.gpu = ""
        self.source = None
        self.next_watch = 0.0
        self.selected = dict(id=0, mode="live")
        self.loaded = None
        self.command = 0
        self.lifecycle = queue.SimpleQueue()
        self.sent = None

    def load_map(self, config):
        self.command = 0
        self.selected = dict(config, id=self.selected["id"] + 1)

    def current(self, profile):
        pic = self.picture
        if (
            pic
            and pic.profile == profile
            and (pic.meta or {}).get("id", 0) == self.selected["id"]
        ):
            return pic

    def relocate(self, profile, pose, task=False):
        if not self.current(profile) or self.source != profile:
            raise ValueError("请等待当前地图加载完成")
        raw = json.dumps(
            dict(
                id=self.selected["id"], pose=pose, task=task, command=self.command + 1
            ),
            allow_nan=False,
        ).encode()
        try:
            self.actions.put_nowait((profile, b"P", raw))
            self.command += 1
        except queue.Full:
            raise ValueError("视图更新中") from None

    def localization_action(self, profile, action, task=False, attempt=None):
        # Stop and handoff must remain available even during a queue of camera pans.
        self.command += 1
        request = dict(
            id=self.selected["id"], action=action, task=task, command=self.command
        )
        if action == "track":
            request["attempt"] = attempt
        raw = json.dumps(request).encode()
        self.lifecycle.put((profile, b"P", raw))

    def fresh(self, profile, now):
        pic = self.current(profile)
        return bool(
            pic
            and pic.profile == profile
            and now - pic.received < 0.6
            and pic.beams > 0
            and pic.scanned is not None
            and now - pic.scanned <= 0.75
        )

    def jpeg(self, seq, profile):
        return next(
            (
                p.jpg
                for p in self.recent.copy()
                if str(p.seq) == seq
                and p.profile == profile
                and (p.meta or {}).get("id", 0) == self.selected["id"]
            ),
            None,
        )

    def watch(self, profile, now):
        # The desktop uses the GPU directly. Only an observing web page
        # needs a periodic framebuffer readback, JPEG encode and pipe write.
        if now >= self.next_watch:
            try:
                self.actions.put_nowait((profile, b"V", b"watch"))
            except queue.Full:
                return
            self.next_watch = now + 0.4

    def camera(self, profile, payload):
        mode = payload.get("mode")
        a, b = payload.get("a", 0), payload.get("b", 0)
        if (
            mode not in ("home", "zoom", "pan", "fit")
            or any(type(x) not in (int, float) or not -2 <= x <= 2 for x in (a, b))
            or (mode == "zoom" and a < 0.5)
        ):
            raise ValueError("无效视角参数")
        if not self.picture or self.source != profile:
            raise ValueError("RViz 视图尚未就绪")
        try:
            self.actions.put_nowait((profile, b"V", f"{mode} {a} {b}".encode()))
        except queue.Full:
            raise ValueError("视图更新中") from None

    def read_images(self, proc, profile, stop):
        try:
            while not stop.is_set():
                header = proc.stdout.readline(4096)
                if not header:
                    return
                n, mode, count, age, gpu = header.decode().strip().split(" ", 4)
                gpu, _, details = gpu.partition("|")
                meta = json.loads(details) if details else {}
                n = int(n)
                if not 0 < n < 8000000 or not gpu.startswith("NVIDIA "):
                    return
                jpg = proc.stdout.read(n)
                if len(jpg) != n or not jpg.startswith(b"\xff\xd8"):
                    return
                self.sequence += 1
                received = time.monotonic()
                self.gpu = gpu.split("/")[0]
                scanned = received - float(age) if 0 <= float(age) < 1e8 else None
                picture = Picture(
                    self.sequence,
                    jpg,
                    received,
                    profile,
                    "map" if mode == "1" else "odom",
                    int(count),
                    scanned,
                    meta,
                )
                self.recent.append(picture)
                self.picture = picture
                self.message = ""
        except (OSError, ValueError):
            return
        finally:
            stop.set()

    def send_local(self, dest, profile):
        config = self.selected
        if self.sent != config["id"]:
            if self.loaded == config["id"]:
                # Restoring RViz after a crash never reissues a previous localization.
                config = dict(config, resume=True)
            raw = json.dumps(config, allow_nan=False, separators=(",", ":")).encode()
            dest.write(struct.pack(">cI", b"L", len(raw)) + raw)
            dest.flush()
            self.sent = self.loaded = config["id"]
        for commands in (self.lifecycle, self.actions):
            while not commands.empty():
                source, kind, raw = commands.get_nowait()
                if source == profile:
                    dest.write(struct.pack(">cI", kind, len(raw)) + raw)
                    dest.flush()

    def pump(self, src, dest, profile, active):
        while active():
            self.send_local(dest, profile)
            if not select.select([src], [], [], 0.08)[0]:
                continue
            head = src.read(5)
            if len(head) != 5:
                return
            kind, n = struct.unpack(">cI", head)
            if kind not in [b"M", b"F", b"T", b"S", b"C", b"R"] or n > 32000000:
                raise ValueError
            payload = src.read(n)
            if len(payload) != n:
                return
            dest.write(head)
            dest.write(payload)
            dest.flush()

    def session(self, live, profile):
        if profile not in PROFILES:
            raise ValueError
        epoch, address = live.link_epoch, live.ip
        stop = threading.Event()
        proc = client = None
        self.source = profile
        self.sent = None
        self.message = "正在启动 NVIDIA RViz"

        def active():
            return (
                not live.shutdown.is_set()
                and not stop.is_set()
                and live.profile == profile
                and live.link_epoch == epoch
            )

        try:
            proc = subprocess.Popen(
                command_line(self.visible),
                stdin=subprocess.PIPE,
                stdout=subprocess.PIPE,
            )
            thread = threading.Thread(
                target=self.read_images, args=(proc, profile, stop), daemon=True
            )
            thread.start()
            while active():
                if not live.active():
                    self.send_local(proc.stdin, profile)
                    stop.wait(0.25)
                    continue
                command = (
                    "source /opt/ros/noetic/setup.bash && exec python3 -Bu - " + profile
                )
                with (FOLDER / "mirror.py").open("rb") as script:
                    client = subprocess.Popen(
                        [
                            "ssh",
                            "-TC",
                            "-i",
                            str(live.key),
                            "-o",
                            "BatchMode=yes",
                            "-o",
                            "IdentitiesOnly=yes",
                            "-o",
                            "StrictHostKeyChecking=yes",
                            "-o",
                            "ConnectTimeout=4",
                            "-o",
                            "ServerAliveInterval=2",
                            "-o",
                            "ServerAliveCountMax=2",
                            "scorpio@" + address,
                            command,
                        ],
                        stdin=script,
                        stdout=subprocess.PIPE,
                    )
                self.pump(
                    client.stdout,
                    proc.stdin,
                    profile,
                    lambda: active() and live.active(),
                )
                if client.poll() is None:
                    client.terminate()
                close_process(client)
                client = None
                stop.wait(1.0)
            if stop.is_set():
                raise OSError
        finally:
            stop.set()
            if client and client.poll() is None:
                client.terminate()
            close_process(client)
            close_process(proc)
            self.picture = None
            self.recent.clear()
            self.gpu = ""
            self.source = None

    def run(self, live):
        while not live.shutdown.is_set():
            try:
                self.session(live, live.profile)
            except (OSError, ValueError):
                self.message = "独显 RViz 启动失败，请检查 NVIDIA、Docker 和 X11"
                live.shutdown.wait(12)
