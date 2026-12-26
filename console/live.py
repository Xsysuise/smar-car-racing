"""Live telemetry and a separate read-only RViz mirror per local console."""

import ipaddress
import json
import logging
import secrets
import select
import subprocess
import threading
import time
from collections import deque

from competition.mission import TERMINAL
from competition.observer import Observer, reference
from console import maps, survey
from console.recording import Recorder
from console.renderer import Renderer
from console.task import Task
from telemetry.handover import speeds
from telemetry.navigation import stopped
from telemetry.storage import PROFILES
from telemetry.view import KEYS, manual_ready


# A display socket can only enrich these fields. Neither speed feedback,
# control ownership nor a task's preflight is ever taken from that socket.
DISPLAY_FIELDS = (
    "scan", "scan_age", "scan_issue", "hz", "grid", "mapped", "method",
    "pose_age", "amcl_age", "amcl_issue", "amcl_covariance", "fusion",
    "localization_issue", "costmap", "costmap_age", "calibrated",
)
MANUAL_LINK = .35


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
        self.link_epoch = 0
        self.device_busy = False
        self.digest, _ = reference()
        self.observer = Observer(self.digest)
        self.renderer = Renderer(desktop)
        self.recorder = Recorder(self.ip, key)
        self.task = Task()
        self.onboard = False
        self.pending = None
        self.awaiting = False
        self.feedback = ""
        self.feedback_until = 0
        self.last_run = None
        self.still_since = None
        self.survey = dict(state="idle")
        self.view = None
        self.map_attempt = None
        self.revision = self.count = 0
        self.watched = self.received = -1e9
        self.error = "正在连接车端" if self.ip else "未配置观测地址"
        self.frame = self.location = self.last_scan = None
        self.release()

    def release(self):
        self.independent_manual = self.paused = False
        self.display_sample = None
        self.pause_reason = ""
        self.neutral_ack = False
        self.manual_frames = deque(maxlen=16)
        self.paused_since = None
        self.linear, self.angular = speeds()
        self.token = None
        self.connected = False
        self.ack_stop = None
        self.direction = ""
        self.number = -1
        self.until = self.pressed = 0

    def manual_event(self, now, reason):
        logging.getLogger(__name__).warning(
            "manual-stop reason=%s key_age_ms=%s reply_age_ms=%d odom_age=%s",
            reason, round((now - self.pressed) * 1000) if self.direction else "-",
            round((now - self.received) * 1000), (self.frame or {}).get("odom_age"))

    def valid_manual_frame(self, frame, now):
        # Sampling rate changes with RPC latency. Use this session's actual
        # receipt times, independent of browser, RViz and scan clocks.
        limit = MANUAL_LINK if self.fast_manual() else .25
        return type(frame) is int and any(
            frame == number and 0 <= now - received <= limit
            for number, received in reversed(self.manual_frames)
        )

    def fast_manual(self):
        return bool(self.token and self.independent_manual and self.connected and self.onboard
                    and self.profile == "team" and self.frame and self.frame.get("manualFast") is True)

    def feedback_limit(self):
        # The car checks actual key arrival and odometry on each write.
        # A single delayed readback need not revoke a still-fresh input.
        return MANUAL_LINK if self.fast_manual() else .28

    def pause_manual(self, now, reason):
        """Discard motion, retaining only this page's ability to send a new key."""
        if self.token and not self.paused:
            self.manual_event(now, reason)
            self.pause_reason = reason
        self.neutral_ack = False
        if not self.token or not self.independent_manual:
            self.release()
            return
        self.direction = ""
        self.paused = True
        if self.paused_since is None:
            self.paused_since = now
        if now - self.paused_since >= 1.2:
            self.release()

    def reset(self, bay=None, keep_view=False):
        if self.onboard:
            # Losing the observer never cancels or replays a vehicle command.
            self.task = Task()
            self.pending = None
            self.awaiting = False
            self.feedback = ""
            self.last_run = None
            self.onboard = keep_view and self.profile == "team"
        else:
            if self.task.key:
                self.renderer.localization_action(self.profile, "stop")
            self.task.disconnected()
        self.still_since = None
        if not keep_view:
            self.view = None
        self.release()
        self.observer = Observer(self.digest, bay or self.observer.bay)
        self.frame = self.location = self.last_scan = None
        self.received = -1e9
        self.revision += 1

    def reason(self, now, *, acknowledging=False):
        if self.device_busy:
            return "正在切换设备，请等待操作完成"
        f = self.frame
        if not self.manual:
            return "未配置实车接管地址"
        if not f or now - self.received > self.feedback_limit():
            return "等待车端实时回执"
        if self.onboard and not self.vehicle_online(now):
            return f.get("conflict_reason") or "等待本组 ROS 11321"
        if not f.get("bridge"):
            return f.get("conflict_reason") or (
                "共享遥控接口或底盘未就绪"
                if self.profile == "shared"
                else "未发现底盘转向节点"
            )
        if f.get("unconfirmed"):
            # can_ack_stop excludes all other conflicts and requires measured rest.
            if (
                not (acknowledging or self.ack_stop == f["unconfirmed"])
                or f.get("can_ack_stop") is not True
            ):
                return f.get("conflict_reason") or "车端未确认停车"
            f = dict(f, conflict=False)
        if f.get("conflict"):
            return f.get("conflict_reason") or "其他控制源活动中"
        if not manual_ready(f) or f["odom_age"] + now - self.received > 0.4:
            return "等待新鲜里程计"
        return ""

    def stop_task(self):
        if self.task.active and self.task.mode != "stopping":
            self.renderer.localization_action(self.profile, "stop")
        self.task.stop()

    def vehicle_online(self, now):
        return bool(
            self.onboard and self.frame and self.frame.get("autonomous") is True
            and self.frame.get("service") == "ready" and self.frame.get("route") == "team"
            and 0 <= now - self.received <= self.feedback_limit()
        )

    def queue(self, now, **command):
        self.pending = dict(manual=False, key="", **command)
        self.feedback = ""
        self.queued = now
        self.watched = now
        self.revision += 1

    def outgoing(self, now):
        """Only the SSH writer may consume a one-shot command."""
        if self.onboard and self.pending:
            cmd, self.pending = self.pending, None
            if not cmd.get("interrupt") and (
                not self.vehicle_online(now) or now - self.queued > 0.28
            ):
                if cmd.get("mission") or cmd.get("relocate") is True:
                    self.task = Task()
                self.feedback = "请求过期，请重新核验"
                self.feedback_until = now + 5
                return dict(manual=False, key="")
            self.awaiting = True
        else:
            cmd = self.control(now)
        if cmd.get("mission"):
            self.task.sent = True
        return cmd

    def control(self, now):
        # Both resident modes run on the car. Polling, losing a tab or
        # reconnecting must never synthesize a mission interrupt.
        if self.onboard and (self.task.key or self.pending or self.awaiting):
            return dict(manual=False, key="")
        if self.task.key:
            # Only a confirmed launch can reach this branch. A second browser
            # watching the map must never prolong an abandoned run.
            if now - self.task.heartbeat > 0.8 or now - self.received > 0.45:
                self.stop_task()
            elif not self.task.sent and not self.task.tracking(self, now):
                if not self.task.key:
                    self.renderer.localization_action(self.profile, "stop")
                return dict(manual=False, key="")
            request = self.task.command(self.observer.bay)
            if request:
                return dict(manual=False, key="", mission=request)
        if self.token:
            f = self.frame or {}
            reason = self.reason(now)
            if (now >= self.until or self.task.mode != "manual" or self.device_busy
                    or not f or now - self.received >= 1.2
                    or (f.get("conflict") and not self.ack_stop) or not f.get("bridge")
                    or (f.get("unconfirmed") and self.ack_stop != f["unconfirmed"])):
                self.manual_event(now, reason or "手动授权到期或任务切换")
                self.release()
            elif reason or (self.direction and now - self.pressed > 0.24):
                self.pause_manual(now, reason or "网页按键超时")
            elif self.paused_since is not None and now - self.paused_since >= 1.2:
                self.release()
        control = dict(manual=bool(self.token), key=self.direction)
        if self.token:
            if self.ack_stop:
                control.update(ackStop=self.ack_stop, key="")
            elif self.direction:
                control.update(linear=self.linear, angular=self.angular)
            if self.profile == "shared":
                control["handover"] = True
        return control

    def arm(self, p, now):
        if p.get("confirm") != self.profile or self.token:
            raise ValueError("接管确认无效或已有页面接管")
        if self.profile == "shared" and p.get("handover") is not True:
            raise ValueError("需明确确认共享遥控交接")
        review = self.task.mode == "unconfirmed"
        if review and p.get("ackStop") is not True:
            raise ValueError("须现场核实自动驾驶已停车")
        reason = self.reason(now, acknowledging=review)
        if reason or not stopped(self.frame):
            raise ValueError(reason or "请先停稳车辆")
        if review:
            if self.still_since is None or self.received - self.still_since < 0.3:
                raise ValueError("请等待里程计连续确认停车")
            self.ack_stop = self.frame.get("unconfirmed")
            self.task = Task()
        if self.onboard and self.task.preparing:
            # The car invalidates its start fix as soon as manual takes over.
            self.task.stop()
            self.revision += 1
        self.token = secrets.token_urlsafe(24)
        self.until = now + 15
        return {"token": self.token, "frame": self.count}

    @staticmethod
    def trial_waiting(frame, key, index, hold_id=None):
        mission = frame.get("mission") or {}
        checkpoint = mission.get("state") == "AWAITING" and hold_id is None
        retained = (mission.get("state") in ("OBSTACLE_HOLD", "PLAN_HOLD") and type(hold_id) is int
                    and hold_id > 0 and mission.get("hold_id") == hold_id)
        return (frame.get("trial") is True and mission.get("trial") is True
                and mission.get("id") == key and (checkpoint or retained)
                and not mission.get("confirmation_issue") and not mission.get("trial_hold")
                and type(index) is int and index >= 0 and type(mission.get("index")) is int
                and mission["index"] == index and bool(mission.get("next_name"))
                and stopped(frame) and 0 <= frame.get("odom_age", 99) <= 0.25)

    def intervene(self, p, now):
        action = p["action"]
        if not self.manual or not self.vehicle_online(now):
            raise ValueError("需启用本组控制并等待车端上线")
        if self.pending or self.awaiting or self.task.mode in ("stopping", "unconfirmed"):
            raise ValueError("请先等待车端回执或核实停车")
        if self.frame.get("conflict") or self.frame.get("unconfirmed"):
            raise ValueError(self.frame.get("conflict_reason") or "车端控制权或停车状态未确认")
        if self.survey["state"] == "mapping":
            raise ValueError("请先结束建图")
        if p.get("token") != self.token:
            raise ValueError("手动会话已变化")
        if self.token and (self.direction or not self.connected or not stopped(self.frame)):
            raise ValueError("请先松开按键并等待车辆停稳")
        if action in ("task_start", "task_reset"):
            if self.task.key or self.task.preparing != (action == "task_reset"):
                raise ValueError("任务状态已变化")
            if not stopped(self.frame):
                raise ValueError("请先在起点停稳")
            if self.renderer.selected["mode"] in ("race", "snapshot"):
                # The local matcher stops after a fix. Use the vehicle's map
                # and corrected TF through the run and subsequent takeover.
                self.renderer.load_map(dict(mode="live"))
            self.task.status = dict(state="LOCALIZING", detail="等待车端起点定位")
            self.release()
            self.queue(now, relocate=True)
        elif action == "trial_continue":
            index = p.get("index")
            hold_id = p.get("hold_id")
            if (p.get("confirm") is not True or not self.task.key or p.get("run_id") != self.task.key
                    or not self.trial_waiting(self.frame, self.task.key, index, hold_id)):
                raise ValueError("请重新核对本轮试车、停车状态及路段净空")
            extra = {} if hold_id is None else {"hold_id": hold_id}
            self.queue(now, trial_continue=index, run_id=self.task.key, **extra)
        elif action == "change_bay":
            if (
                not self.task.key or p.get("run_id") != self.task.key
                or self.frame.get("can_change_bay") is not True
                or p.get("bay") not in ("A", "B")
            ):
                raise ValueError("任务或目标车库已变化")
            self.queue(now, change_bay=p["bay"], run_id=self.task.key)
        elif action == "change_dwell":
            leg, seconds = p.get("leg"), p.get("seconds")
            if (
                not self.task.key or p.get("run_id") != self.task.key
                or leg not in ("unload", "park")
                or leg not in (self.frame.get("editable_dwell") or [])
            ):
                raise ValueError("任务已变化或该路段不可修改")
            if type(seconds) is not int or not 2 <= seconds <= 10:
                raise ValueError("停留时间须为 2 至 10 秒的整数")
            self.queue(now, change_dwell=dict(leg=leg, seconds=seconds), run_id=self.task.key)
        else:
            if p.get("confirm") is not True or "run_id" not in p or p["run_id"] != self.task.key:
                raise ValueError("请重新确认当前任务及原地重定位")
            if not self.task.key and not stopped(self.frame):
                raise ValueError("请先停稳")
            self.task.stop()
            self.release()
            self.queue(now, relocate="current", run_id=p["run_id"])
        return self.state()

    def command(self, p):
        # Parsing an image must not hold the manual-control lock.
        config = (
            maps.selection(p)
            if p.get("action") == "map"
            else maps.selection({"mode": "race"})
            if p.get("action") in ("task_start", "task_reset") and not self.onboard
            and not (self.profile == "team" and self.frame is None)
            else None
        )
        with self.lock:
            action = p.get("action")
            now = self.clock()
            self.control(now)
            if action == "manual_status":
                owned = bool(self.token and p.get("token") == self.token)
                if owned:
                    self.independent_manual = True
                    self.until = now + 15
                    self.watched = now
                return dict(owned=owned, armed=bool(self.token), connected=owned and self.connected,
                            frame=self.count, blocked="" if owned and self.paused else self.reason(now),
                            mode=self.task.mode,
                            pauseReason=self.pause_reason if owned and self.paused else "",
                            paused=owned and self.paused)
            if action == "watch":
                self.watched = now
                self.renderer.watch(self.profile, now)
                owned = bool(self.token and p.get("token") == self.token)
                auto_owned = bool(self.task.owner and p.get("owner") == self.task.owner)
                if owned:
                    self.until = now + 15
                if auto_owned:
                    self.task.heartbeat = now
                return dict(self.state(), owned=owned, autoOwned=auto_owned)
            if action == "stop":
                self.release()
                if self.onboard or (self.profile == "team" and self.frame is None):
                    self.pending = None
                    if not self.frame or now - self.received >= 0.5 or self.frame.get("service") == "waiting":
                        raise ValueError("车端失联，停止未送达，任务可能仍在运行")
                    self.task.stop()
                    self.queue(now, interrupt=True)
                else:
                    self.stop_task()
                    self.revision += 1  # Invalidate any arm or launch still in flight.
                return {"ok": True}
            if action == "disarm":
                if self.token and p.get("token") == self.token:
                    self.release()
                return {"ok": True}
            # The token is invalidated on source changes. Camera/map revisions
            # cannot race a valid key-up or interrupt steering.
            if action != "drive" and p.get("revision") != self.revision:
                raise ValueError("观测来源已更新，请重试")
            if self.device_busy and action not in ("camera", "relocate_stop"):
                raise ValueError("正在切换设备，请等待操作完成")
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
                if key and (self.paused or
                    self.reason(now)
                    or not self.connected
                    or not self.valid_manual_frame(p.get("frame"), now)
                ):
                    if self.independent_manual:
                        self.pause_manual(now, self.reason(now) or (
                            "车端尚未接管" if not self.connected else "按键引用的回执已失效"))
                        self.number = n
                        return dict(ok=False, paused=True, frame=self.count)
                    self.release()
                    raise ValueError("车端回执滞后，已解除接管")
                try:
                    self.linear, self.angular = speeds(
                        p.get("linear", 0.1), p.get("angular", 0.24)
                    )
                except ValueError:
                    self.release()
                    raise
                self.number, self.direction, self.pressed = n, key, now
                self.until = now + 15
                if not key and self.paused and self.neutral_ack and self.connected and not self.reason(now):
                    self.paused = False
                    self.paused_since = None
                    self.neutral_ack = False
                    self.pause_reason = ""
                return dict(ok=True, frame=self.count, paused=self.paused)
            if self.profile == "team" and self.frame is None and action in ("task_start", "task_reset", "task_launch"):
                raise ValueError("请等待车端上线")
            if self.onboard and action in (
                "task_start", "task_reset", "change_bay", "change_dwell", "vehicle_relocate", "trial_continue"
            ):
                return self.intervene(p, now)
            if self.onboard and (self.pending or self.awaiting):
                raise ValueError("请等待车端回执")
            local_view = self.onboard and action in ("map", "relocate", "relocate_stop")
            if self.task.key and not local_view:
                raise ValueError("请先停止本轮任务并等待停车确认")
            if action == "arm":
                return self.arm(p, now)
            if self.task.mode == "unconfirmed":
                raise ValueError("请先现场核实停车并接管")
            if p.get("token") != self.token:
                raise ValueError("手动会话已变化，请在接管页面重新确认")
            if self.token:
                if action in ("profile", "clear", "align"):
                    raise ValueError("请先解除实车接管")
                if self.direction or not self.connected or not stopped(self.frame):
                    raise ValueError("请先松开按键并等待车辆停稳")
            mapping = self.survey["state"] == "mapping"
            if mapping and action not in ("survey_stop", "survey_cancel"):
                raise ValueError("请先结束建图")
            if self.task.preparing and not local_view and action not in (
                "task_launch",
                "relocate",
                "relocate_stop",
                "task_reset",
            ):
                raise ValueError("请先退出起点定位")
            if action == "relocate_stop":
                self.renderer.localization_action(
                    self.profile, "stop", task=self.task.preparing and not self.onboard
                )
                self.location = None
                self.revision += 1
                return self.state()
            if action == "task_launch" and p.get("confirm") is True:
                if "trial" in p and p["trial"] is not True:
                    raise ValueError("无效分段试车标识")
                self.task.launch(self, now, trial=p.get("trial", False))
                if self.onboard:
                    if self.task.key:
                        if self.renderer.selected["mode"] in ("race", "snapshot"):
                            self.renderer.load_map(dict(mode="live"))
                        self.release()
                        self.queue(now, mission=self.task.command(self.observer.bay))
                    else:
                        self.revision += 1
                    return self.state()
                if self.task.key:
                    self.release()
                    self.renderer.localization_action(
                        self.profile, "track", attempt=self.map_attempt[1]
                    )
                else:
                    self.renderer.localization_action(self.profile, "stop", task=True)
                self.revision += 1
                status = self.state()
                if self.task.owner:
                    status["owner"] = self.task.owner
                return status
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
            ):
                self.task = Task()
            if action in ("map", "relocate"):
                if action == "map":
                    # The local grid remains useful while the team ROS master
                    # is down. Never queue localization for a future connection.
                    if (config["mode"] == "race" and self.profile == "team"
                            and (self.onboard or self.frame is None)
                            and not self.vehicle_online(now)
                            and not self.renderer.fresh(self.profile, now)):
                        config = dict(config, preview=True)
                    self.renderer.load_map(
                        dict(config, task=True) if self.task.preparing and not self.onboard else config
                    )
                else:
                    self.renderer.relocate(
                        self.profile, maps.pose_request(p), task=self.task.preparing and not self.onboard
                    )
                    if self.task.preparing and not self.onboard:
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
            resident = self.onboard or (self.profile == "team" and self.frame is None)
            unknown = resident and (not f or f.get("service") != "ready" or f.get("route") != "team")
            task = dict(
                self.task.status,
                active=self.task.active,
                preparing=self.task.preparing,
            )
            if unknown:
                task = dict(
                    state="UNKNOWN", active=False, preparing=False,
                    detail=(f or {}).get("conflict_reason") or "车端状态未知，自动任务可能仍在运行",
                )
            return dict(
                profile=self.profile,
                autonomous=resident,
                vehicleOnline=self.vehicle_online(now),
                intervention=self.feedback if now < self.feedback_until else "",
                canControl=self.manual,
                intervening=bool(self.pending or self.awaiting),
                bay=self.observer.bay,
                revision=self.revision,
                message="" if f else self.error or "数据中断，重连中",
                blocked=self.reason(now),
                armed=bool(self.token),
                mode="unknown" if unknown else self.task.mode,
                preflight=self.task.preflight(self, now),
                task=task,
                recording=self.recorder.status(),
                survey=self.survey,
                frame=self.count,
                sample=dict(
                    f,
                    connected=self.connected,
                    scan=scan,
                    **{
                        field: round(f[field] + lag, 3)
                        for field in ("scan_age", "pose_age", "amcl_age", "odom_age", "costmap_age")
                        if type(f.get(field)) in (int, float)
                    },
                )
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

    def accept(self, f, now, *, current_session=True, neutral=False):
        if f.get("displayOnly"):
            raise ValueError("观测消息不能用作控制回执")
        if current_session and f.get("manualFast") and self.display_sample:
            sent, sample = self.display_sample
            lag = now - sent
            if 0 <= lag <= .75:
                f = dict(f, **{key: sample[key] for key in DISPLAY_FIELDS if key in sample})
                for field in ("scan_age", "pose_age", "amcl_age", "costmap_age"):
                    if type(f.get(field)) in (float, int):
                        f[field] += lag
                if f.get("pose_age", 99) > .5:
                    f.update(mapped=None, method=None)
                if f.get("scan_age", 99) > .75:
                    f.update(scan=None, hz=0)
        self.error = ""
        self.count += 1
        if self.onboard and self.task.preparing:
            old = (self.frame or {}).get("relocation") or {}
            new = f.get("relocation") or {}
            if old.get("state") == "READY" and (
                now - self.received > 0.28 or new.get("state") != "READY"
                or new.get("purpose") != old.get("purpose")
                or (self.frame or {}).get("trial") != f.get("trial")
            ):
                # Do not let a confirmation dialog survive a lost start fix.
                self.revision += 1
        if now - self.received > self.feedback_limit():
            if self.token:
                self.pause_manual(now, "车端回执间隔过长")
            self.still_since = None
        self.received = now
        self.frame = f
        if self.reason(now, acknowledging=True) or not stopped(f):
            self.still_since = None
        elif self.still_since is None:
            self.still_since = now
        # An idle reply can arrive after the browser has just claimed control.
        # It cannot acknowledge or reject the new handover.
        awaiting_review = (
            not current_session
            and self.ack_stop
            and self.ack_stop == f.get("unconfirmed")
            and f.get("can_ack_stop") is True
        )
        was_tracking = self.task.mode == "auto"
        if self.profile == "team" and f.get("autonomous") is True:
            self.onboard = True
            self.awaiting = False
            if f.get("intervention"):
                self.feedback = f["intervention"]
                self.feedback_until = now + 5
            # If a different operator launched while our request was in flight,
            # discard unsent relocations/launches rather than replacing their run.
            incoming = f.get("mission") or {}
            if self.pending and not self.pending.get("interrupt"):
                running = incoming.get("id") if incoming.get("state") not in TERMINAL else None
                if (
                    not self.vehicle_online(now) or f.get("conflict") or f.get("unconfirmed")
                    or (running and running != self.task.key)
                    or ("trial_continue" in self.pending and
                        not self.trial_waiting(f, self.task.key, self.pending["trial_continue"],
                                               self.pending.get("hold_id")))
                    or (self.pending.get("mission") and
                        (self.pending["mission"].get("trial") is True) != (f.get("trial") is True))
                    or (self.task.key and not self.pending.get("mission") and not running)
                ):
                    self.pending = None
                    self.feedback = "车端任务或控制权已变化，未发送请求"
                    self.feedback_until = now + 5
                    self.revision += 1
            # An older idle poll may return after an operator has queued a command.
            if not self.pending and not awaiting_review and self.vehicle_online(now):
                previous = (self.task.key, self.task.preparing)
                self.task.accept_onboard(f, manual=bool(self.token))
                if previous != (self.task.key, self.task.preparing):
                    # Invalidate open confirmation dialogs from another round.
                    self.revision += 1
                if self.task.key:
                    self.release()
                bay = incoming.get("bay")
                if self.task.key or incoming.get("id") != self.last_run:
                    self.last_run = incoming.get("id")
                    if not self.task.preparing and bay in ("A", "B") and bay != self.observer.bay:
                        self.observer.select_bay(bay)
        else:
            self.task.accept(f)
        if f.get("unconfirmed") and not awaiting_review:
            self.task.disconnected()
            self.task.status = dict(
                state="UNCONFIRMED", detail="请现场核实停车后再接管"
            )
            self.release()
        if not self.onboard and was_tracking and self.task.mode != "auto":
            self.renderer.localization_action(self.profile, "stop")
        pic = self.renderer.current(self.profile)
        meta = (pic.meta or {}) if pic and now - pic.received < 0.6 else {}
        attempt = (meta.get("id"), meta.get("attempt"))
        if meta and attempt != self.map_attempt:
            # Native RViz can receive a new seed independently of the web UI.
            if not self.onboard and self.map_attempt is not None and self.task.key:
                self.stop_task()
            self.map_attempt = attempt
            self.observer = Observer(self.digest, self.observer.bay)
        mode = meta.get("mode", self.renderer.selected["mode"])
        observed = f
        if mode != "live" and not (self.onboard and self.task.active):
            # A seed alone must never advance the course state machine.
            coasting = meta.get("state") == "done" or (
                not meta.get("running") and meta.get("verified") is True
            )
            confirmed = (
                mode == "race"
                and (meta.get("state") == "matched" or coasting)
                and meta.get("command", 0) == self.renderer.command
                and f["odom"]
                and f["odom_age"] <= 0.4
                and (coasting or self.renderer.fresh(self.profile, now))
            )
            observed = dict(
                f,
                grid=self.digest if confirmed else "local",
                mapped=meta.get("pose") if confirmed else None,
                method="DR" if coasting else "AMCL",
            )
        self.location = self.observer.update(observed, now)
        if observed is not f and not self.location["pose"]:
            self.location["info"] = (
                "起点估计，等待激光匹配" if mode == "race" else "当前为非赛道地图"
            )
        if self.token and current_session:
            self.ack_stop = None
            if f.get("manualPaused") is True:
                self.pause_manual(now, f.get("intervention") or "车端暂停手动输入")
            if f.get("connected"):
                self.connected = True
                self.manual_frames.append((self.count, now))
                # A browser POST only updates the mailbox. Wait for the
                # vehicle's neutral reply before accepting another press.
                if self.paused and neutral and not f.get("manualPaused") and not self.reason(now):
                    self.neutral_ack = True
            elif self.connected:
                self.connected = False
                self.pause_manual(now, f.get("conflict_reason") or "车端遥控连接中断")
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

    def client(self, profile, address):
        remote = (
            "cd ~/xsysuise_racing/repo && source /opt/ros/noetic/setup.bash && "
            "exec python3 -Bu -m "
            + (
                "telemetry.onboard client"
                if profile == "team"
                else "telemetry.view " + profile + (" --manual" if self.manual else "")
            )
        )
        return subprocess.Popen(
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
                "scorpio@" + address,
                remote,
            ],
            stdin=subprocess.PIPE,
            stdout=subprocess.PIPE,
            stderr=subprocess.DEVNULL,
        )

    def display_loop(self):
        """Optional low-priority observer. Never writes into the command stream."""
        while not self.shutdown.wait(.1):
            with self.lock:
                if not self.fast_manual() or not self.frame.get("displayStream"):
                    continue
                epoch, session, address = self.link_epoch, self.token, self.ip
            proc = None
            try:
                proc = self.client("team", address)
                first = True
                while self.active() and session == self.token and epoch == self.link_epoch:
                    sent = self.clock()
                    proc.stdin.write(b'{"manual":false,"key":"","observe":true}\n')
                    proc.stdin.flush()
                    if not select.select([proc.stdout], [], [], 4 if first else 1)[0]:
                        break
                    f = json.loads(proc.stdout.readline(131072))
                    first = False
                    if (not isinstance(f, dict) or f.get("displayOnly") is not True
                            or f.get("route") != "team" or f.get("service") != "ready"):
                        break
                    with self.lock:
                        if session != self.token or epoch != self.link_epoch or not self.fast_manual():
                            break
                        self.display_sample = (sent, f)
                    self.shutdown.wait(max(0., 1/6 - (self.clock() - sent)))
            except (OSError, ValueError, TypeError):
                self.shutdown.wait(.5)
            finally:
                close_child(proc)

    def stream(self, profile):
        with self.lock:
            epoch, address = self.link_epoch, self.ip
        proc = self.client(profile, address)
        first = True
        try:
            while self.active() and self.profile == profile:
                with self.lock:
                    if self.profile != profile or self.link_epoch != epoch:
                        break
                    sent = self.clock()
                    cmd = (
                        dict(manual=False, key="")
                        if first and profile == "team"
                        else self.outgoing(sent)
                    )
                    session = self.token
                    max_rtt = self.feedback_limit()
                proc.stdin.write((json.dumps(cmd) + "\n").encode())
                proc.stdin.flush()
                if not select.select([proc.stdout], [], [], 8 if first else 1.0)[0]:
                    raise OSError
                f = json.loads(proc.stdout.readline(131072))
                if profile == "team" and f.get("autonomous") is not True:
                    raise ValueError("未接入本组车端常驻服务")
                if self.manual and f.get("route") != profile:
                    f.update(
                        bridge=False,
                        conflict=True,
                        conflict_reason="请同步车端遥控接口",
                    )
                now = self.clock()
                if not first and now - sent > max_rtt:
                    # A slow reply invalidates motion, not the entire SSH session.
                    with self.lock:
                        if self.link_epoch != epoch:
                            break
                        if session and session == self.token:
                            self.pause_manual(self.clock(), "车端指令往返超时")
                    continue
                first = False
                with self.lock:
                    if self.profile != profile or self.link_epoch != epoch:
                        break
                    self.accept(f, now, current_session=session == self.token,
                                neutral=cmd.get("manual") is True and cmd.get("key") == "")
                self.shutdown.wait(
                    max(
                        0.0, (0.060 if cmd["manual"] else 0.105) - (self.clock() - sent)
                    )
                )
        finally:
            with self.lock:
                if self.profile == profile and self.link_epoch == epoch:
                    if self.token:
                        self.manual_event(self.clock(), "车端控制通道关闭")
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
        observer = threading.Thread(target=self.display_loop, daemon=True, name="race-observe")
        observer.start()
        try:
            while not self.shutdown.wait(0.25):
                if not self.active():
                    continue
                try:
                    self.stream(self.profile)
                except (OSError, ValueError, KeyError, TypeError):
                    self.error = (
                        "车端常驻服务未连接，任务状态未知，自动重试中"
                        if self.profile == "team" else "未连接所选 ROS，自动重试中"
                    )
                    self.shutdown.wait(1.2)
        finally:
            self.shutdown.set()
            worker.join(timeout=5)
            observer.join(timeout=2)
