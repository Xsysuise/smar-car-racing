"""Live telemetry and a separate read-only RViz mirror per local console."""

import ipaddress
import json
import secrets
import select
import subprocess
import threading
import time

from competition.observer import Observer, reference
from console import maps, survey
from console.recording import Recorder
from console.renderer import Renderer
from console.task import Task
from telemetry.handover import speeds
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


class Live:
    def __init__(
        self, ip, key, driver=None, profile="team", clock=time.monotonic, desktop=False
    ):
        self.ip = str(ipaddress.IPv4Address(ip)) if ip else None
        self.key = key
        self.manual = bool(
            driver and self.ip and str(ipaddress.IPv4Address(driver)) == self.ip
        )
        self.profile = profile if profile in PROFILES else "team"
        self.clock = clock
        self.lock = threading.RLock()
        self.shutdown = threading.Event()
        self.digest, _ = reference()
        self.observer = Observer(self.digest)
        self.renderer = Renderer(desktop)
        self.recorder = Recorder(self.ip, key)
        self.task = Task()
        self.survey = dict(state="idle")
        self.view = None
        self.map_attempt = None
        self.revision = self.count = 0
        self.watched = self.received = -1e9
        self.error = "正在连接车端" if self.ip else "未配置观测地址"
        self.frame = self.location = self.last_scan = None
        self.release()

    def release(self):
        self.linear, self.angular = speeds()
        self.token = None
        self.direction = ""
        self.number = -1
        self.until = self.pressed = 0

    def reset(self, bay=None, keep_view=False):
        if self.task.key:
            self.renderer.localization_action(self.profile, "stop")
        self.task.disconnected()
        if not keep_view:
            self.view = None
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
            return (
                "共享遥控接口或底盘未就绪"
                if self.profile == "shared"
                else "未发现底盘转向节点"
            )
        if f["conflict"]:
            return f.get("conflict_reason") or "其他控制源活动中"
        if not self.renderer.fresh(self.profile, now):
            return "等待 RViz 实时扫描"
        if (
            not ready(f)
            or f["scan_age"] + now - self.received > 0.75
            or f["odom_age"] + now - self.received > 0.4
        ):
            return "等待新鲜扫描、安装变换和里程计"
        return ""

    def control(self, now):
        reason = self.reason(now)
        # A short G6 gap while at rest can pause an idle handover, but never
        # permits a key or a velocity command to survive the gap.
        paused = bool(
            self.token
            and not self.direction
            and self.frame
            and self.frame.get("route") == "shared"
            and not self.frame.get("driving")
            and reason in ("等待 RViz 实时扫描", "等待新鲜扫描、安装变换和里程计")
            and self.frame["odom"]
            and self.frame["odom_age"] + now - self.received <= 0.4
            and self.frame["scan_age"] + now - self.received <= 2.0
            and abs(self.frame["v"]) <= 0.015
            and abs(self.frame["w"]) <= 0.05
        )
        if (
            now >= self.until
            or (reason and not paused)
            or (self.direction and now - self.pressed > 0.24)
        ):
            self.release()
        control = dict(manual=bool(self.token) and not paused, key=self.direction)
        if control["manual"] and self.direction:
            control.update(linear=self.linear, angular=self.angular)
        if self.task.key:
            if now - self.watched > 0.8 or now - self.received > 0.45:
                self.task.stop()
            request = self.task.command(self.observer.bay)
            if request:
                control.update(mission=request)
        if control["manual"] and self.profile == "shared":
            control["handover"] = True
        return control

    def command(self, p):
        # Parsing an image must not hold the manual-control lock.
        config = (
            maps.selection(p)
            if p.get("action") == "map"
            else maps.selection({"mode": "race"})
            if p.get("action") in ("task_start", "task_reset")
            else None
        )
        with self.lock:
            action = p.get("action")
            now = self.clock()
            self.control(now)
            if action == "watch":
                self.watched = now
                self.renderer.watch(self.profile, now)
                return self.state()
            if action == "stop":
                if self.task.active:
                    self.renderer.localization_action(self.profile, "stop")
                self.task.stop()
                self.release()
                return {"ok": True}
            if p.get("revision") != self.revision:
                raise ValueError("观测来源已更新，请重试")
            if action in ("record_start", "record_stop", "record_status"):
                if action == "record_start" and not self.manual:
                    raise ValueError("未配置实车控制地址")
                self.recorder.command(action.split("_")[1], self.profile)
                return self.state()
            if action == "camera":
                self.renderer.camera(self.profile, p)
                return {"ok": True}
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
                    self.reason(now)
                    or not self.frame["connected"]
                    or type(p.get("frame")) != int
                    or not 0 <= self.count - p["frame"] <= 3
                ):
                    self.release()
                    raise ValueError("画面滞后，已解除接管")
                try:
                    self.linear, self.angular = speeds(
                        p.get("linear", 0.1), p.get("angular", 0.24)
                    )
                except ValueError:
                    self.release()
                    raise
                self.number, self.direction, self.pressed = n, key, now
                self.until = now + 15
                return {"ok": True}
            if self.token:
                raise ValueError("请先解除实车接管")
            mapping = self.survey["state"] == "mapping"
            if mapping and action not in ("survey_stop", "survey_cancel", "arm"):
                raise ValueError("请先结束建图")
            if self.task.key:
                raise ValueError("请先停止本轮任务并等待停车确认")
            if self.task.preparing and action not in (
                "task_launch",
                "relocate",
                "relocate_stop",
                "task_reset",
            ):
                raise ValueError("请先退出起点定位")
            if action == "relocate_stop":
                self.renderer.localization_action(
                    self.profile, "stop", task=self.task.preparing
                )
                self.location = None
                self.revision += 1
                return self.state()
            if action == "task_launch" and p.get("confirm") is True:
                self.task.launch(self, now)
                self.renderer.localization_action(
                    self.profile,
                    "track" if self.task.key else "stop",
                    task=self.task.preparing,
                )
                self.revision += 1
                return self.state()
            if action in (
                "task_start",
                "task_reset",
                "survey_start",
                "survey_stop",
                "survey_cancel",
            ):
                if action == "task_start":
                    self.task.begin()
                elif action == "task_reset" and self.task.preparing:
                    self.task.status = dict(state="LOCALIZING", detail="重新核对起点")
                elif action == "survey_start":
                    config = survey.begin()
                    self.survey = dict(state="mapping", started=config["started"])
                elif action in ("survey_stop", "survey_cancel") and mapping:
                    if action == "survey_stop":
                        pic = self.renderer.current(self.profile)
                        config = survey.finish(
                            self.renderer.selected,
                            (pic.meta or {}).get("pose") if pic else None,
                        )
                        self.survey = dict(state="saved", file=config["name"])
                    else:
                        config = dict(mode="live")
                        self.survey = dict(state="idle")
                else:
                    raise ValueError("操作状态已变化")
                action = "map"
            if (
                action in ("map", "profile", "bay", "clear", "align")
                and not self.task.active
                and self.task.status["state"] != "UNCONFIRMED"
            ):
                self.task = Task()
            if action in ("map", "relocate"):
                if action == "map":
                    self.renderer.load_map(
                        dict(config, task=True) if self.task.preparing else config
                    )
                else:
                    self.renderer.relocate(
                        self.profile, maps.pose_request(p), task=self.task.preparing
                    )
                    if self.task.preparing:
                        self.task.status = dict(
                            state="LOCALIZING", detail="重新检查起点"
                        )
                self.observer = Observer(self.digest, self.observer.bay)
                self.location = None
                self.revision += 1
            elif action == "profile" and p.get("profile") in PROFILES:
                self.renderer.load_map(dict(mode="live"))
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
                self.view = None
                self.location = self.last_scan = None
                self.revision += 1
            elif action == "clear":
                self.reset()
            elif action == "arm" and p.get("confirm") == self.profile:
                if self.profile == "shared" and p.get("handover") is not True:
                    raise ValueError("需明确确认共享遥控交接")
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
            scan = (
                f["scan"]
                if f
                and f["scan_age"] + lag <= 0.75
                and f["scan"]
                and any(f["scan"]["mm"])
                else None
            )
            pos = self.location if f else None
            # Continuity for the status feed never extends the manual lease.
            view = self.view
            pic = self.renderer.current(self.profile)
            selected = self.renderer.selected
            active_map = dict(
                id=selected["id"],
                mode=selected["mode"],
                name=selected.get("name", ""),
                state="loading",
            )
            image = None
            display = None
            if view:
                age = max(0.0, now - view["time"])
                if age <= 12.0:
                    status = (
                        "lost"
                        if not f or age > 2
                        else "delayed"
                        if not scan or age > 0.75
                        else "live"
                    )
                    display = dict(
                        id=view["id"],
                        age=round(age, 3),
                        status=status,
                        scan=view["scan"] if not scan else None,
                        pose=view["pose"],
                    )
            # The viewport has its own sequence and clock. A scan gap never
            # switches the page to a different renderer or clears the map.
            if pic and pic.profile == self.profile and now - pic.received < 2:
                image = pic.seq
                active_map.update({"state": "live", **(pic.meta or {})})
            return dict(
                profile=self.profile,
                bay=self.observer.bay,
                revision=self.revision,
                message="" if f else self.error or "数据中断，重连中",
                blocked=self.reason(now),
                armed=bool(self.token),
                task=dict(
                    self.task.status,
                    active=self.task.active,
                    preparing=self.task.preparing,
                ),
                recording=self.recorder.status(),
                survey=self.survey,
                frame=self.count,
                sample=dict(f, scan=scan, scan_age=round(f["scan_age"] + lag, 3))
                if f
                else None,
                location=pos,
                map=active_map,
                image=image,
                renderer=self.renderer.message,
                desktop=self.renderer.visible,
                gpu=self.renderer.gpu if image else "",
                fixedFrame=pic.frame if image else None,
                beams=pic.beams if image else 0,
                scanAge=round(now - pic.scanned, 3)
                if image and pic.scanned is not None
                else None,
                display=display,
            )

    def accept(self, f, now):
        self.error = ""
        self.count += 1
        self.received = now
        self.frame = f
        was_active = bool(self.task.key)
        self.task.accept(f)
        if was_active and not self.task.key:
            self.renderer.localization_action(self.profile, "stop")
        pic = self.renderer.current(self.profile)
        meta = (pic.meta or {}) if pic and now - pic.received < 0.6 else {}
        attempt = (meta.get("id"), meta.get("attempt"))
        if meta and attempt != self.map_attempt:
            # Native RViz can receive a new seed independently of the web UI.
            if self.map_attempt is not None:
                self.release()
                if self.task.key:
                    self.task.stop()
            self.map_attempt = attempt
            self.observer = Observer(self.digest, self.observer.bay)
        mode = meta.get("mode", self.renderer.selected["mode"])
        observed = f
        if mode != "live":
            # A seed alone must never advance the course state machine.
            coasting = meta.get("state") == "done" or (
                not meta.get("running") and meta.get("verified") is True
            )
            confirmed = (
                mode == "race"
                and (meta.get("state") == "matched" or coasting)
                and meta.get("command", 0) == self.renderer.command
                and f["odom"]
                and self.renderer.fresh(self.profile, now)
            )
            observed = dict(
                f,
                grid=self.digest if confirmed else "local",
                mapped=meta.get("pose") if confirmed else None,
                method="DR" if coasting else "AMCL",
            )
        self.location = self.observer.update(observed, now)
        if mode != "live" and not self.location["pose"]:
            self.location["info"] = (
                "起点估计，等待激光匹配" if mode == "race" else "当前为非赛道地图"
            )
        if self.token and self.direction and not f["connected"]:
            self.release()
        self.control(now)
        scan = f["scan"]
        if (
            scan
            and any(scan["mm"])
            and (scan["seq"], self.revision, self.location["source"]) != self.last_scan
        ):
            self.last_scan = scan["seq"], self.revision, self.location["source"]
            self.view = dict(
                id=self.count,
                scan=scan,
                time=now - f["scan_age"],
                received=now,
                pose=self.location["pose"],
                source=self.location["source"],
            )

    def active(self):
        return bool(
            self.ip
            and not self.shutdown.is_set()
            and (
                self.renderer.visible
                or self.survey["state"] == "mapping"
                or self.clock() - self.watched < 12
            )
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
                    if cmd.get("mission"):
                        self.task.sent = True
                proc.stdin.write((json.dumps(cmd) + "\n").encode())
                proc.stdin.flush()
                if not select.select([proc.stdout], [], [], 8 if first else 1.0)[0]:
                    raise OSError
                f = json.loads(proc.stdout.readline(131072))
                if self.manual and f.get("route") != profile:
                    f.update(
                        bridge=False,
                        conflict=True,
                        conflict_reason="请同步车端遥控接口",
                    )
                now = self.clock()
                if not first and now - sent > 0.28:
                    # A slow reply invalidates motion, not the entire SSH session.
                    with self.lock:
                        self.release()
                    continue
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
                if self.profile == profile:
                    self.reset(keep_view=True)
            close_child(proc)

    def loop(self):
        # Warm up RViz immediately. Closing the desktop never tears down the web feed.
        worker = threading.Thread(
            target=self.renderer.run,
            args=(self,),
            daemon=True,
            name="race-rviz",
        )
        worker.start()
        try:
            while not self.shutdown.wait(0.25):
                if not self.active():
                    continue
                try:
                    self.stream(self.profile)
                except (OSError, ValueError, KeyError, TypeError):
                    self.error = "未连接所选 ROS，自动重试中"
                    self.shutdown.wait(1.2)
        finally:
            self.shutdown.set()
            worker.join(timeout=5)
