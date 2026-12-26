"""Host side of a recoverable capture. Only fetch bytes after an explicit stop."""

import json
import os
import secrets
import subprocess
import threading
import time
from datetime import datetime, timedelta, timezone
from pathlib import Path

from telemetry.camera import digest, session, write
from telemetry.storage import PROFILES

LOCAL = Path(__file__).resolve().parents[1] / "run" / "recordings"
CST = timezone(timedelta(hours=8))


def clock(ts):
    return datetime.fromtimestamp(ts, CST).strftime("%Y%m%d_%H%M%S")


class Recorder:
    def __init__(self, ip, key, root=LOCAL):
        self.root = root
        self.ip, self.key = ip, key
        self.lock = threading.RLock()
        self.path = root / "active.json"
        self.data = dict(state="idle")
        self.worker = None
        if self.path.is_file():
            data = json.loads(self.path.read_text())
            session(data["key"])
            if data["profile"] in PROFILES:
                self.data = data
                if data["state"] not in ("saved", "error"):
                    self.data.update(
                        state="interrupted", detail="可查询车端状态或结束录制"
                    )

    def status(self):
        with self.lock:
            return dict(self.data)

    def update(self, **changes):
        with self.lock:
            self.data.update(changes)
            write(self.path, self.data)

    def command(self, action, profile):
        with self.lock:
            if not self.ip:
                raise ValueError("未配置车辆")
            if self.worker and self.worker.is_alive():
                raise ValueError("正在处理录像请求")
            current = self.data["state"]
            if action == "start" and current in ("idle", "saved", "error"):
                self.root.mkdir(mode=0o700, parents=True, exist_ok=True)
                self.data = dict(
                    key=clock(time.time()) + "_" + secrets.token_hex(4), profile=profile
                )
                self.update(state="starting", stopped=False)
            elif action == "stop" and current in ("recording", "interrupted", "retry"):
                self.update(state="closing", stopped=True, detail="")
            elif action == "status" and current in ("recording", "interrupted"):
                self.update(state="checking", detail="")
            else:
                raise ValueError("录像状态已改变")
            self.worker = threading.Thread(target=self.run, args=(action,), daemon=True)
            self.worker.start()

    def remote(self, action, output=None):
        s = self.data
        cmd = [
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
            "ServerAliveInterval=5",
            "-o",
            "ServerAliveCountMax=3",
            "scorpio@" + self.ip,
            "cd ~/xsysuise_racing/repo && source /opt/ros/noetic/setup.bash && exec python3 -Bu -m telemetry.camera "
            + action
            + " "
            + s["key"]
            + " "
            + s["profile"],
        ]
        p = subprocess.run(
            cmd,
            stdin=subprocess.DEVNULL,
            stdout=output or subprocess.PIPE,
            stderr=subprocess.PIPE,
            check=True,
            timeout=3600 if output else 12,
        )
        if output is None:
            return json.loads(p.stdout)

    def run(self, action):
        try:
            state = self.remote(action)
            deadline = time.monotonic() + 100
            while state["state"] in ("starting", "closing") or (
                action == "stop" and state["state"] == "recording"
            ):
                if time.monotonic() > deadline:
                    raise TimeoutError()
                time.sleep(0.7)
                state = self.remote("status")
            if state["state"] == "recording":
                self.update(state="recording", started=state["started"], detail="")
            elif state["state"] == "ready" and self.data["stopped"]:
                self.download(state)
            elif state["state"] == "error":
                self.update(state="error", detail=state.get("detail", "录像失败"))
            else:
                self.update(state="interrupted", detail="请确认结束录制")
        except (OSError, subprocess.SubprocessError, ValueError, KeyError):
            self.update(
                state="retry" if self.data.get("stopped") else "interrupted",
                detail="连接或校验失败，车端原件保留",
            )

    def download(self, state):
        if not self.data.get("stopped"):
            raise ValueError("未确认结束")
        name = (
            clock(state["started"])
            + "__"
            + clock(state["ended"])
            + "_"
            + self.data["key"][-8:]
            + ".mp4"
        )
        self.update(state="transferring", size=state["size"], file=name)
        dest = self.root / name
        part = dest.with_suffix(".part")
        with part.open("wb") as target:
            self.remote("fetch", target)
        if part.stat().st_size != state["size"] or digest(part) != state["sha256"]:
            raise ValueError("视频校验失败")
        os.replace(part, dest)
        self.update(state="saved", detail="")
