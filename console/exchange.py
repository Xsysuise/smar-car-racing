"""Laptop side. One independent sync loop, no ROS, subprocess or motion APIs."""

import csv
from datetime import datetime, timezone
import io
import ipaddress
import json
import threading
import time

from telemetry.storage import FIELDS, PROFILES, PC_LIMIT, Store, encode, valid_id


def export(rows, fmt):
    if fmt == "jsonl":
        return "".join(encode(row) + "\n" for row in rows)
    if fmt != "csv":
        raise ValueError("未知导出格式")
    out = io.StringIO()
    writer = csv.writer(out)
    writer.writerow(("time_utc", "seq", "session", "profile", *FIELDS))
    for r in rows:
        writer.writerow(
            (
                datetime.fromtimestamp(r["time"], timezone.utc).isoformat(),
                r["seq"],
                r["session"],
                r["profile"],
                *(r["values"].get(k) for k in FIELDS),
            )
        )
    return "\ufeff" + out.getvalue()


class Exchange:
    def __init__(self, directory, address, transport):
        self.store = Store(directory, PC_LIMIT)
        self.address = str(ipaddress.IPv4Address(address)) if address else ""
        self.transport = transport
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.shutdown = threading.Event()
        meta = self.store.meta()
        self.desired = (
            meta.get("desired", "off")
            if self.address and self.address == meta.get("address")
            else "off"
        )
        self.error = ""
        self.synced = None
        self.remote = {}
        self.pending = 0
        self.generation = 0

    def command(self, body):
        if set(body) != {"action"} or body["action"] not in (*PROFILES, "stop", "pull"):
            raise ValueError("采集指令无效")
        action = body["action"]
        if not self.address:
            raise ValueError("未配置日志主机，请设置 SCORPIO_LOG_IP")
        with self.lock:
            if action == "stop":
                action = "stopping"
            elif self.desired != "off":
                raise ValueError("请等待本轮采集停止或补传完成")
            self._set(action)
            self.error = ""
            self.generation += 1
            self.wake.set()

    def _set(self, desired):
        with self.store.db() as db:
            self.store.put(db, "desired", desired)
            self.store.put(db, "address", self.address)
        self.desired = desired

    def sync(self):
        with self.lock:
            action = self.desired
            generation = self.generation
        if action == "off":
            return
        meta = self.store.meta()
        origin = meta.get("origin", "-")
        cursor = int(meta.get("cursor", 0))
        if (
            action not in (*PROFILES, "pull", "stopping")
            or cursor < 0
            or not (valid_id(origin) or origin == "-")
        ):
            raise ValueError("本地同步状态无效")
        verb = "off" if action == "stopping" else action
        command = (
            'cd "$HOME/xsysuise_racing/repo" && '
            f"exec /usr/bin/python3 -B -m telemetry.agent {verb} {origin} {cursor}"
        )
        raw, rc = self.transport(self.address, command, timeout=7)
        if rc:
            raise ConnectionError("车端不可达或采集包未就绪，正在重试")
        page = json.loads(raw.splitlines()[-1])
        if type(page.get("running")) is not bool or not (page.get("profile") in (*PROFILES, None)):
            raise ValueError("车端状态异常")
        pending = self.store.accept(page)
        with self.lock:
            self.synced = time.time()
            self.remote = {
                k: page.get(k) for k in ("running", "session", "profile", "age", "car_time", "last")
            }
            self.error = "采集进程异常，等待重试" if page.get("error") and action in PROFILES else ""
            self.pending = pending
            if generation == self.generation and not pending:
                if action == "pull" or (action == "stopping" and not page["running"]):
                    self._set("off")

    def loop(self):
        while not self.shutdown.is_set():
            self.wake.clear()
            try:
                self.sync()
            except Exception as exc:
                with self.lock:
                    self.error = (
                        str(exc) if isinstance(exc, ConnectionError) else "同步异常，保留上次进度重试"
                    )
            self.wake.wait(0.15 if self.pending and not self.error else 2.0)

    def status(self):
        with self.lock:
            meta = self.store.meta()
            info = dict(
                configured=bool(self.address),
                desired=self.desired,
                error=self.error,
                pending=self.pending,
                synced=self.synced,
                remote=dict(self.remote),
                cursor=int(meta.get("cursor", 0)),
                missed=int(meta.get("missed", 0)),
            )
        info["now"] = time.time()
        return info
