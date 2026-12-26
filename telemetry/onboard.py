"""Resident team controller. SSH connects to a private socket, never owns the mission."""

import argparse
from contextlib import contextmanager, nullcontext
import fcntl
import json
import os
from pathlib import Path
import signal
import socket
import socketserver
import sys
import threading
import time
from urllib.parse import urlsplit

from competition import course
from .agent import master_pid
from .handover import speeds
from .matching import RaceMatcher
from .navigation import blockers
from .plan_archive import PlanArchive
from .relocalize import Amcl, Relocation
from .runtime import VehicleLoop
from .view import KEYS, open_ros, ready

ROOT = Path.home() / "xsysuise_racing"
RUNTIME = ROOT / "run/onboard"
SOCKET = RUNTIME / "control.sock"
MASTER = "http://127.0.0.1:11321"
IDLE = {"manual": False, "key": ""}
STOP = dict(IDLE, interrupt=True)
OBSERVE = dict(IDLE, observe=True)
BRANCH = next(i for i, (a, b) in enumerate(zip(course.course("A"), course.course("B"))) if a != b)


def operation(cmd):
    """Whitelist mutually exclusive operations. Never accept raw goals or ROS names."""
    if not isinstance(cmd, dict) or type(cmd.get("manual")) is not bool:
        raise ValueError("无效控制请求")
    key = cmd.get("key")
    if cmd["manual"]:
        if isinstance(key, str) and key in KEYS and set(cmd) <= {"manual", "key", "linear", "angular"}:
            speeds(cmd.get("linear", 0.10), cmd.get("angular", 0.24))
            return "manual"
        if key == "" and set(cmd) <= {"manual", "key", "ackStop"}:
            return "manual"
    elif key == "":
        fields = cmd.keys() - IDLE.keys()
        if not fields:
            return "idle"
        if fields == {"observe"} and cmd["observe"] is True:
            return "observe"
        if fields == {"interrupt"} and cmd["interrupt"] is True:
            return "interrupt"
        if fields == {"relocate"} and (cmd["relocate"] is True or cmd["relocate"] == "current"):
            return "relocate"
        if fields == {"relocate", "run_id"} and cmd["relocate"] == "current":
            uid = cmd["run_id"]
            if uid is None or (isinstance(uid, str) and uid.isascii() and uid.isalnum() and len(uid) <= 64):
                return "relocate"
        if fields == {"change_bay", "run_id"} and cmd["change_bay"] in ("A", "B"):
            return "change_bay"
        if (fields - {"hold_id"} == {"trial_continue", "run_id"}
                and ("hold_id" not in fields or (type(cmd["hold_id"]) is int and cmd["hold_id"] > 0))
                and type(cmd["trial_continue"]) is int
                and cmd["trial_continue"] >= 0 and isinstance(cmd["run_id"], str)
                and cmd["run_id"].isascii() and cmd["run_id"].isalnum() and len(cmd["run_id"]) <= 64):
            return "trial_continue"
        if fields == {"change_dwell", "run_id"}:
            d = cmd["change_dwell"]
            if (isinstance(d, dict) and set(d) == {"leg", "seconds"}
                    and d["leg"] in ("unload", "park") and type(d["seconds"]) is int
                    and 2 <= d["seconds"] <= 10):
                return "change_dwell"
        if fields == {"mission"} and isinstance(cmd["mission"], dict):
            m = cmd["mission"]
            if ((set(m) == {"id", "launch", "bay"} or
                 (set(m) == {"id", "launch", "bay", "trial"} and m["trial"] is True))
                    and m["launch"] is True
                    and m["bay"] in ("A", "B") and isinstance(m["id"], str)
                    and m["id"].isascii() and m["id"].isalnum() and len(m["id"]) <= 64):
                return "launch"
    raise ValueError("拒绝组合或无效指令")


def waiting(detail="车端常驻待命，等待本组 ROS 11321"):
    return dict(
        service="waiting", route="team", autonomous=True, maintenanceGuard=True,
        connected=False, driving=False,
        odom=None, v=None, w=None, odom_age=99, mapped=None, pose_age=99, grid=None,
        scan=None, scan_age=99, hz=0, method=None, bridge=False, exclusive=False,
        conflict=True, conflict_reason=detail, preflight=[detail], mission={},
        relocation=dict(state="IDLE", detail=detail), can_change_bay=False,
    )


@contextmanager
def session_guard(directory, *, exclusive=False):
    """Serialize shutdown against a new manual lease or launch on any SSH connection."""
    fd = os.open(directory, os.O_DIRECTORY | os.O_NOFOLLOW | os.O_RDONLY)
    try:
        try:
            fcntl.flock(fd, (fcntl.LOCK_EX if exclusive else fcntl.LOCK_SH) | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("车端控制或硬件运维进行中，请稍后重新确认") from exc
        yield
    finally:
        os.close(fd)


class Station:
    """Serialize user actions, keeping the supervisor and the local 10 Hz loop independent."""

    def __init__(self, runtime, location, directory):
        self.loop, self.location = runtime, location
        self.lock = threading.Lock()
        self.manual_owner = self.last = None
        self.start_owner = None
        self.until = 0.0
        self.mark = directory / "active-run"
        self.recorded = self.mark.exists()
        if self.recorded:
            # Recovery is fail-closed even if the process died before the first response.
            uid = self.mark.read_text().strip() or "recovery"
            runtime.run.key = uid
            runtime.run.status = dict(id=uid, state="UNCONFIRMED", detail="服务曾中断，请现场复核停车")
            runtime.seen.add(uid)

    def remember(self, uid):
        with self.mark.open("x", encoding="ascii") as out:
            out.write(uid)
            out.flush()
            os.fsync(out.fileno())
        self.recorded = True

    def reconcile(self):
        # Never clear an interrupted run just because its client vanished.
        if (self.recorded and not self.loop.closed.is_set()
                and not self.loop.run.busy and not self.loop.run.unconfirmed):
            self.mark.unlink()
            self.recorded = False

    def disconnect(self, session):
        with self.lock:
            # The session can maintain a pending start fix or hold a manual
            # lease. Once launched, both trial and formal runs live on board.
            if self.start_owner is session:
                self.start_owner = None
            if self.manual_owner is session:
                self.manual_owner = None
                self.loop.interrupt("手动连接已断开")

    def display(self):
        # Independent socket, no station lock or command queue. Do not read
        # location.status() here: it can cancel an expired localization attempt.
        raw = self.loop.display()
        f = {k: raw[k] for k in (
            "scan", "scan_age", "scan_issue", "hz", "grid", "mapped", "method", "pose_age",
            "odom", "odom_age", "v", "w", "amcl_age", "amcl_covariance", "amcl_issue",
            "localization_issue", "fusion", "costmap_age", "costmap", "calibrated",
        ) if k in raw}
        return dict(f, displayOnly=True, displayStream=True, autonomous=True, service="ready",
                    route="team", connected=False, bridge=False, exclusive=False)

    def manual_frame(self, raw):
        # This reply never carries a laser array, map, sensor history or a
        # launch permission. Older consoles can consume the empty display.
        f = {k: raw[k] for k in (
            "odom", "odom_age", "v", "w", "connected", "driving", "bridge",
            "conflict", "conflict_reason", "manualPaused", "intervention", "trial", "preview",
            "unconfirmed", "can_ack_stop",
        ) if k in raw}
        mission = raw.get("mission") or {}
        f.update(manualFast=True, displayStream=True, service="ready", autonomous=True, residentTrial=True,
                 route="team", maintenanceGuard=True, exclusive=False,
                 mission={k: mission[k] for k in ("id", "state", "bay", "detail") if k in mission},
                 relocation={"state": "IDLE"}, preflight=["手动模式，禁止自动发车"],
                 scan=None, scan_age=99, hz=0, mapped=None, method=None, grid=None, pose_age=99)
        event = self.loop.controls.last_manual_stop
        if isinstance(event, dict):
            f["manualStop"] = event
        self.last = f
        return f

    def frame(self, raw, note=""):
        if raw.get("manualFast") and not self.loop.run.busy and not self.loop.run.unconfirmed:
            return self.manual_frame(raw)
        f = raw.copy()
        state = f.get("mission") or {}
        f.update(autonomous=True, residentTrial=True, service="ready", maintenanceGuard=True, displayStream=True,
                 relocation=self.location.status(),
                 can_change_bay=(self.loop.run.busy and not self.loop.run.revoked
                     and state.get("state") in ("STARTING", "NAVIGATING", "VERIFY", "RETRY", "SCAN_HOLD")
                     and state.get("index", 0) < BRANCH))
        f["editable_dwell"] = []
        if (self.loop.run.busy and not self.loop.run.revoked
                and state.get("state") in ("NAVIGATING", "VERIFY", "RETRY", "SCAN_HOLD")):
            f["editable_dwell"] = [
                leg.key for leg in course.course(state["bay"])[state["index"] + 1:]
                if leg.key in ("unload", "park")
            ]
        running = self.loop.run.busy
        errors = blockers(f, starting=not running)
        if not ready(f) or f.get("pose_age", 99) > 0.5 or f.get("odom_age", 99) > 0.25:
            errors.append("等待有效的车端定位、扫描和里程计")
        if not running:
            reason = self.location.launch_issue(f)
            if reason:
                errors.append(reason)
        f["preflight"] = errors
        event = self.loop.controls.last_manual_stop
        if isinstance(event, dict):
            f["manualStop"] = event
        if note:
            f["intervention"] = note
        self.last = f
        return f

    def exchange(self, session, cmd, received, previous):
        op = operation(cmd)
        if op == "observe":
            return self.display()
        if op == "interrupt":
            # The writer could be inside a planner call. Revoke before waiting on its lock.
            self.loop.interrupt()
            self.location.cancel()
        # Monitoring and emergency interruption stay available during shutdown.
        guard = nullcontext() if op in ("idle", "interrupt") else session_guard(self.mark.parent)
        with self.lock, guard:
            run = self.loop.run
            now = time.monotonic()
            self.reconcile()
            if self.manual_owner is not None and (now >= self.until or not self.loop.controls.armed):
                self.manual_owner = None
                self.loop.interrupt("手动控制租约失效")
            if op == "interrupt":
                self.manual_owner = None
                self.start_owner = None
                return self.frame(self.loop.exchange(STOP, received))
            if self.manual_owner is not None and self.manual_owner is not session:
                # An observer must never send an idle packet to the arbiter:
                # only the owner can release its claim (or anyone can STOP).
                return dict(self.last, connected=False, conflict=True, manualPaused=False,
                            driving=self.loop.controls.drive.active,
                            conflict_reason="另一个连接持有手动控制权",
                            intervention="拒绝操作，请先中断并确认停稳" if op != "idle" else "")
            if op != "idle" and (not 0 <= received - previous < 0.28 or not 0 <= now - received < 0.28):
                if op == "manual" and self.manual_owner is session:
                    # This private sentinel never enters the wire protocol.
                    reason = ("手动请求在车端排队超时" if now - received >= VehicleLoop.MANUAL_COMMAND
                              else "手动请求间隔过长")
                    f = self.loop.exchange(dict(manual=True, key="", _pause=True, _pauseReason=reason), received)
                    if not f.get("manualPaused"):
                        self.manual_owner = None
                    return self.frame(f)
                self.manual_owner = None
                return self.frame(self.loop.exchange(IDLE), "拒绝过期指令，请重新确认")
            if op == "manual":
                if cmd["key"] and self.manual_owner is not session:
                    return self.frame(self.loop.exchange(IDLE), "拒绝行驶，请先松键接管")
                if self.manual_owner is not session:
                    self.start_owner = None
                    self.location.cancel()
                f = self.loop.exchange(cmd, received)
                if not run.busy and not run.unconfirmed and not f.get("conflict") and self.loop.controls.armed:
                    self.manual_owner = session
                    if not f.get("manualPaused"):
                        self.until = received + VehicleLoop.MANUAL_OWNER
                else:
                    self.manual_owner = None
                self.reconcile()
                return self.frame(f)
            self.manual_owner = None
            if op == "relocate":
                if cmd["relocate"] is True and run.busy:
                    return self.frame(self.loop.exchange(IDLE), "拒绝运行中重置起点，请先停车")
                # A delayed request from another tab must never stop a newer run.
                # Legacy clients without a run id may only relocate while idle.
                if cmd.get("run_id") != (run.key if run.busy else None):
                    return self.frame(self.loop.exchange(IDLE), "任务已变化，请重新确认原地重定位")
                f = self.loop.exchange(STOP, received)
                if run.unconfirmed:
                    return self.frame(f, "拒绝定位，请现场核查停车")
                purpose = "start" if cmd["relocate"] is True else "current"
                generation = self.location.generation
                note = self.location.begin(purpose)
                # A second client's rejected duplicate must not adopt the fix.
                if self.location.generation != generation:
                    self.start_owner = session if purpose == "start" else None
                return self.frame(f, note)
            if op == "launch":
                f = self.frame(self.loop.exchange(IDLE, received))
                trial = cmd["mission"].get("trial") is True
                if (run.busy or run.unconfirmed or self.recorded or f["preflight"]
                        or trial != (f.get("trial") is True)):
                    return dict(f, intervention="拒绝发车，请检查车端预检与停车状态")
                # Each matching attempt can authorize at most one mission. No relaunch on reconnect.
                self.start_owner = None
                self.location.consume()
                self.remember(cmd["mission"]["id"])
            f = self.loop.exchange(cmd, received)
            self.reconcile()
            f = self.frame(f)
            if (op == "idle" and self.start_owner is session and not run.busy and not run.unconfirmed
                    and not self.loop.controls.armed and not f["preflight"]):
                self.location.keep_ready(f)
            return f


class Handler(socketserver.StreamRequestHandler):
    timeout = 2.0

    def handle(self):
        session = object()
        station = self.server.station
        previous = -float("inf")
        display = None
        try:
            while True:
                line = self.rfile.readline(2049)
                if not line or len(line) > 2048 or not line.endswith(b"\n"):
                    return
                received = time.monotonic()
                if self.server.station is not station:
                    return  # Reconnect after a master change and require a new idle handshake.
                cmd = json.loads(line)
                # The first packet fixes the socket role for its lifetime.
                # A renderer cannot send STOP, a handover, or a task change.
                observing = isinstance(cmd, dict) and "observe" in cmd
                if display is None:
                    display = observing
                if display != observing or (display and operation(cmd) != "observe"):
                    return
                frame = (station.exchange(session, cmd, received, previous)
                         if station else waiting())
                self.wfile.write(json.dumps(frame, allow_nan=False, separators=(",", ":")).encode() + b"\n")
                previous = time.monotonic()
        except (ValueError, OSError, RuntimeError, RecursionError):
            return
        finally:
            if station and not display:
                station.disconnect(session)


class Server(socketserver.ThreadingUnixStreamServer):
    daemon_threads = True
    station = None


def client():
    """One JSON reply per request, without a local controller or any ROS connection."""
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.settimeout(1.4)
        sock.connect(str(SOCKET))
        with sock.makefile("rb") as replies:
            while True:
                line = sys.stdin.buffer.readline(2049)
                if not line or len(line) > 2048 or not line.endswith(b"\n"):
                    return
                sock.sendall(line)
                frame = replies.readline(131072)
                if not frame.endswith(b"\n"):
                    return
                sys.stdout.buffer.write(frame)
                sys.stdout.buffer.flush()


def attach(server, closing, matcher):
    # Keep the TF listener and subscribers alive independently of any client.
    rospy, uri, owner, reader, controls, listener, subs = open_ros("team", True)
    code, _, actual = rospy.get_master().getUri()
    if (uri != MASTER or code != 1 or urlsplit(actual).port != 11321
            or urlsplit(actual).hostname not in ("127.0.0.1", "localhost")
            or rospy.get_param("/use_sim_time", False)):
        raise RuntimeError("拒绝非本组 ROS 或仿真时钟")
    loop = VehicleLoop(controls, autonomous=True)
    location = Relocation(reader, Amcl(reader), matcher)
    reader.localization_guard = location.guard
    station = Station(loop, location, RUNTIME)
    archive = PlanArchive(RUNTIME)
    subs.extend(archive.subscribe(rospy))
    reader.run.plan_archive = archive
    loop.start()
    server.station = station
    try:
        while not closing.wait(0.3) and not rospy.is_shutdown():
            if loop.closed.is_set() or master_pid(uri) != owner:
                raise RuntimeError("本组 ROS 或控制循环中断，退出并重新待命")
            if station.recorded and station.lock.acquire(blocking=False):
                try:
                    station.reconcile()
                finally:
                    station.lock.release()
    finally:
        server.station = None
        loop.interrupt()
        location.cancel()
        loop.close()
        rospy.signal_shutdown("onboard stopped")
        archive.close()
        del listener, subs


def serve():
    if (Path.cwd() != ROOT / "repo" or os.environ.get("ROS_MASTER_URI") != MASTER
            or os.environ.get("ROS_HOSTNAME") != "127.0.0.1"):
        raise SystemExit("仅限本组车端工作区与独立 ROS")
    os.umask(0o077)
    RUNTIME.mkdir(mode=0o700, parents=True, exist_ok=True)
    if RUNTIME.is_symlink() or RUNTIME.stat().st_uid != os.getuid():
        raise SystemExit("无效车端工作目录")
    try:
        matcher = RaceMatcher(ROOT / "run/maps/competition")
    except (OSError, ValueError):
        # Manual takeover cannot depend on a map, AMCL or the RViz laptop.
        matcher = None
    closing = threading.Event()
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: closing.set())
    with (RUNTIME / "service.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        SOCKET.unlink(missing_ok=True)
        with Server(str(SOCKET), Handler) as server:
            SOCKET.chmod(0o600)
            threading.Thread(target=server.serve_forever, daemon=True).start()
            try:
                while not closing.is_set():
                    if master_pid(MASTER):
                        attach(server, closing, matcher)
                        return
                    closing.wait(1.0)
            finally:
                server.shutdown()
                SOCKET.unlink(missing_ok=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=("serve", "client"))
    if parser.parse_args().mode == "serve":
        serve()
    else:
        client()


if __name__ == "__main__":
    main()
