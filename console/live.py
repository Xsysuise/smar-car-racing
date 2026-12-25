"""One bounded SSH stream and one disposable, network-isolated RViz per local desk."""

import ipaddress
import json
import os
from pathlib import Path
import queue
import secrets
import select
import subprocess
import threading
import time

from competition.observer import Observer, reference, projection
from telemetry.storage import PROFILES
from telemetry.view import KEYS, ready


def close_child(proc):
    if not proc:
        return
    try:
        proc.stdin.close()
    except OSError:
        pass
    try:
        proc.wait(3)
    except subprocess.TimeoutExpired:
        proc.terminate()
        try:
            proc.wait(2)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()
    proc.stdout.close()


class Renderer:
    def __init__(self):
        self.images = queue.Queue(maxsize=1)
        self.picture = None
        self.message = "正在启动 RViz"

    def submit(self, item):
        try:
            self.images.get_nowait()
        except queue.Empty:
            pass
        self.images.put_nowait(item)

    def run(self, active):
        folder = Path(__file__).resolve().parent / "rviz"
        cmd = [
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
            str(folder) + ":/renderer:ro",
            "--entrypoint",
            "/bin/bash",
            "ros-noetic-course:latest",
            "/renderer/run.sh",
        ]
        while active():
            proc = None
            try:
                proc = subprocess.Popen(
                    cmd,
                    stdin=subprocess.PIPE,
                    stdout=subprocess.PIPE,
                    stderr=subprocess.DEVNULL,
                )
                self.message = "正在启动 RViz"
                while active():
                    try:
                        item = self.images.get(timeout=0.4)
                    except queue.Empty:
                        if proc.poll() is not None:
                            raise OSError
                        continue
                    proc.stdin.write(
                        (
                            json.dumps(item, allow_nan=False, separators=(",", ":"))
                            + "\n"
                        ).encode()
                    )
                    proc.stdin.flush()
                    # Consume the matching render, skipping earlier queued pictures.
                    while True:
                        if not select.select([proc.stdout], [], [], 10)[0]:
                            raise OSError
                        seq, size = map(int, proc.stdout.readline(80).split())
                        if not 1 < size <= 1000000:
                            raise ValueError
                        jpg = proc.stdout.read(size)
                        if len(jpg) != size or not jpg.startswith(b"\xff\xd8"):
                            raise ValueError
                        if seq == item["id"]:
                            self.picture = (
                                seq,
                                jpg,
                                item["time"],
                                item["revision"],
                                item["source"],
                            )
                            self.message = ""
                            break
            except (OSError, ValueError):
                self.message = "RViz 不可用，使用网页扫描图"
                self.picture = None
                time.sleep(2)
            finally:
                close_child(proc)


class Live:
    def __init__(self, ip, key, driver=None, profile="team", clock=time.monotonic):
        self.ip = str(ipaddress.IPv4Address(ip)) if ip else None
        self.key = key
        self.manual = bool(
            driver and self.ip and str(ipaddress.IPv4Address(driver)) == self.ip
        )
        self.profile = profile if profile in PROFILES else "team"
        self.clock = clock
        self.lock = threading.RLock()
        self.shutdown = threading.Event()
        self.digest, self.walls = reference()
        self.observer = Observer(self.digest)
        self.renderer = Renderer()
        self.revision = self.count = 0
        self.watched = self.received = -1e9
        self.error = "正在连接车端" if self.ip else "未配置观测地址"
        self.frame = self.location = self.last_scan = None
        self.release()

    def release(self):
        self.token = None
        self.direction = ""
        self.number = -1
        self.until = self.pressed = 0

    def reset(self, bay=None):
        self.release()
        self.observer = Observer(self.digest, bay or self.observer.bay)
        self.frame = self.location = self.last_scan = None
        self.received = -1e9
        self.revision += 1

    def reason(self, now):
        f = self.frame
        if not self.manual:
            return "未配置实车接管地址"
        if not f or now - self.received > 0.28:
            return "等待实时数据"
        if not f["bridge"]:
            return "未发现底盘转向节点"
        if f["conflict"]:
            return "其他控制源活动中"
        if (
            not ready(f)
            or f["scan_age"] + now - self.received > 0.75
            or f["odom_age"] + now - self.received > 0.4
        ):
            return "等待新鲜扫描、安装变换和里程计"
        return ""

    def control(self, now):
        if (
            now >= self.until
            or self.reason(now)
            or (self.direction and now - self.pressed > 0.24)
        ):
            self.release()
        return dict(manual=bool(self.token), key=self.direction)

    def command(self, p):
        with self.lock:
            action = p.get("action")
            now = self.clock()
            self.control(now)
            if action == "watch":
                self.watched = now
                return self.state()
            if action == "stop":
                self.release()
                return {"ok": True}
            if p.get("revision") != self.revision:
                raise ValueError("观测来源已更新，请重试")
            if action == "drive":
                key = p.get("key")
                if not self.token or p.get("token") != self.token:
                    raise ValueError("接管已解除")
                n = p.get("n")
                if type(n) != int or n <= self.number:
                    raise ValueError("已忽略迟到指令")
                if not isinstance(key, str) or key not in ("", *KEYS):
                    raise ValueError("方向无效")
                if key and (
                    not self.frame["connected"]
                    or type(p.get("frame")) != int
                    or not 0 <= self.count - p["frame"] <= 3
                ):
                    self.release()
                    raise ValueError("画面滞后，已解除接管")
                self.number, self.direction, self.pressed = n, key, now
                self.until = now + 15
                return {"ok": True}
            if self.token:
                raise ValueError("请先解除实车接管")
            if action == "profile" and p.get("profile") in PROFILES:
                self.profile = p["profile"]
                self.reset()
                self.error = "切换中"
            elif action == "bay" and p.get("bay") in ("A", "B"):
                self.observer.select_bay(p["bay"])
                self.location = None
                self.revision += 1
            elif action == "align" and p.get("confirm") is True:
                if now - self.received > 0.25 or not self.frame:
                    raise ValueError("里程计未连接")
                self.observer.align(self.frame)
                self.location = self.last_scan = None
                self.revision += 1
            elif action == "clear":
                self.reset()
            elif action == "arm" and p.get("confirm") == self.profile:
                reason = self.reason(now)
                if (
                    reason
                    or abs(self.frame["v"]) > 0.015
                    or abs(self.frame["w"]) > 0.05
                ):
                    raise ValueError(reason or "请先停稳车辆")
                self.token = secrets.token_urlsafe(24)
                self.until = now + 15
                return {"token": self.token}
            else:
                raise ValueError("操作无效")
            return self.state()

    def state(self):
        with self.lock:
            now = self.clock()
            self.control(now)
            lag = now - self.received
            f = self.frame if lag < 0.5 else None
            scan = f["scan"] if f and f["scan_age"] + lag <= 0.75 else None
            pos = self.location if f else None
            pic = self.renderer.picture
            image = None
            if (
                pic
                and scan
                and now - pic[2] < 0.75
                and pic[3] == self.revision
                and pos
                and pic[4] == pos["source"]
            ):
                image = pic[0]
            return dict(
                profile=self.profile,
                bay=self.observer.bay,
                revision=self.revision,
                message="" if f else self.error or "数据中断，重连中",
                blocked=self.reason(now),
                armed=bool(self.token),
                frame=self.count,
                sample=dict(f, scan=scan, scan_age=round(f["scan_age"] + lag, 3))
                if f
                else None,
                location=pos,
                image=image,
                renderer=self.renderer.message,
            )

    def accept(self, f, now):
        self.error = ""
        self.count += 1
        self.received = now
        self.frame = f
        self.location = self.observer.update(f, now)
        if self.token and self.direction and not f["connected"]:
            self.release()
        self.control(now)
        scan = f["scan"]
        if scan and scan["seq"] != self.last_scan:
            p = self.observer.previous
            self.last_scan = scan["seq"]
            self.renderer.submit(
                dict(
                    id=self.count,
                    time=now - f["scan_age"],
                    revision=self.revision,
                    source=self.location["source"],
                    scan=scan,
                    walls=projection(p, self.walls) if p else [],
                    trail=projection(p, self.observer.trail) if p else [],
                )
            )

    def active(self):
        return bool(
            self.ip and not self.shutdown.is_set() and self.clock() - self.watched < 12
        )

    def stream(self, profile):
        remote = (
            "cd ~/xsysuise_racing/repo && source /opt/ros/noetic/setup.bash && "
            "exec python3 -Bu -m telemetry.view "
            + profile
            + (" --manual" if self.manual else "")
        )
        proc = subprocess.Popen(
            [
                "ssh",
                "-T",
                "-i",
                str(self.key),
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
                "scorpio@" + self.ip,
                remote,
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
        )
        first = True
        try:
            while self.active() and self.profile == profile:
                sent = self.clock()
                with self.lock:
                    cmd = self.control(sent)
                proc.stdin.write((json.dumps(cmd) + "\n").encode())
                proc.stdin.flush()
                if not select.select([proc.stdout], [], [], 8 if first else 1.0)[0]:
                    raise OSError
                f = json.loads(proc.stdout.readline(131072))
                now = self.clock()
                if not first and now - sent > 0.28:
                    raise OSError
                first = False
                with self.lock:
                    if self.profile != profile:
                        break
                    self.accept(f, now)
                self.shutdown.wait(
                    max(
                        0.0, (0.075 if cmd["manual"] else 0.105) - (self.clock() - sent)
                    )
                )
        finally:
            with self.lock:
                self.reset()
            close_child(proc)

    def loop(self):
        thread = None
        while not self.shutdown.wait(0.3):
            if not self.active():
                continue
            if not thread or not thread.is_alive():
                thread = threading.Thread(
                    target=self.renderer.run, args=(self.active,), daemon=True
                )
                thread.start()
            try:
                self.stream(self.profile)
            except (OSError, ValueError, KeyError, TypeError):
                self.error = "未连接所选 ROS，自动重试中"
                self.shutdown.wait(1.2)
