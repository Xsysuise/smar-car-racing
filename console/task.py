"""One launch authorization per explicit end-of-localization request."""

import secrets

from competition.mission import TERMINAL
from telemetry.navigation import GRID, at_start, blockers
from telemetry.view import ready


class Task:
    def __init__(self):
        self.status = dict(state="IDLE", detail="")
        self.key = None
        self.sent = False
        # The mission id is visible to observers. Only the launch tab gets this secret.
        self.owner = None
        self.heartbeat = -1e9

    @property
    def mode(self):
        if self.status["state"] == "UNCONFIRMED":
            return "unconfirmed"
        if self.key:
            return "stopping" if self.status["state"] == "STOPPING" else "auto"
        return "manual"

    @property
    def preparing(self):
        return self.status["state"] in ("LOCALIZING", "BLOCKED")

    @property
    def active(self):
        return bool(self.key or self.preparing)

    def begin(self):
        if self.active or self.mode != "manual":
            raise ValueError("已有任务")
        self.status = dict(state="LOCALIZING", detail="检查起点位置与车头方向")

    def issues(self, live, now, purpose):
        if live.onboard or (live.profile == "team" and live.frame is None):
            # The car owns localization and the final safety checks. No host
            # map, RViz process or local AMCL job is required for dispatch.
            f = live.frame or {}
            if not live.manual:
                return ["未配置实车控制地址"]
            if not f or now - live.received > 0.25:
                return ["等待车端实时回执"]
            if not live.vehicle_online(now):
                return [f.get("conflict_reason") or "等待车端 ROS 11321"]
            if not isinstance(f.get("preflight"), list):
                return ["等待车端完整预检结果"]
            errors = list(f["preflight"])
            # A second connection can receive the last good preflight with a
            # fresh conflict flag while the manual owner still holds the car.
            if f.get("conflict") or f.get("unconfirmed"):
                errors.insert(0, f.get("conflict_reason") or "车端控制权或停车状态未确认")
            loc = f.get("relocation") or {}
            if loc.get("preview") is True or f.get("preview") is True:
                if not any("预览" in str(issue) for issue in errors):
                    errors.insert(0, "当前为隔离预览，匹配结果不可发车")
            if live.pending or live.awaiting or loc.get("purpose") != "start" or loc.get("state") != "READY":
                errors.insert(0, "等待车端确认起点定位")
            return errors
        pic = live.renderer.current(live.profile)
        meta = (pic.meta or {}) if pic else {}
        f = live.frame or {}
        errors = []
        if (
            meta.get("mode") != "race"
            or meta.get("state") != "matched"
            or meta.get("running") is not True
            or meta.get("purpose") != purpose
            or meta.get("verified") is not True
            or type(meta.get("attempt")) is not int
            or live.map_attempt != (meta.get("id"), meta.get("attempt"))
            or meta.get("command", 0) != live.renderer.command
            or meta.get("matchAge") is None
            or not 0 <= meta["matchAge"] + now - pic.received <= 0.75
            or not at_start(meta.get("pose"))
            or not live.renderer.fresh(live.profile, now)
        ):
            errors.append("本机起点尚未匹配")
        lag = now - live.received
        if not live.manual or not f or lag > 0.25:
            errors.append("等待实车控制链路和车端回执")
        else:
            if not f.get("odom") or f["odom_age"] + lag > 0.25:
                errors.append("里程计数据过期")
            if f["scan_age"] + lag > 0.75:
                errors.append("激光扫描已超过 0.75 秒")
            elif not ready(f) and not (f.get("scan_issue") or f.get("conflict")):
                errors.append("需有效扫描、安装变换和里程计")
        if live.digest != GRID:
            errors.append("期末图数据不符")
        errors.extend(blockers(f))
        return errors

    def preflight(self, live, now):
        if self.mode != "manual":
            return ["请先完成本轮任务或核实停车"]
        issues = self.issues(live, now, "prepare")
        if live.survey["state"] == "mapping":
            issues.insert(0, "请先结束建图")
        if not self.preparing:
            issues.insert(0, "尚未准备本轮起点定位")
        if live.token and (live.direction or not live.connected):
            issues.insert(0, "请松开行驶键并等待底盘确认")
        return issues

    def launch(self, live, now, *, trial=False):
        if trial is not (live.onboard and (live.frame or {}).get("trial") is True):
            raise ValueError("车端试车模式已变化，请重新确认")
        if not self.preparing:
            raise ValueError("请先开始任务")
        errors = self.preflight(live, now)
        if errors:
            self.status = dict(
                state="BLOCKED", detail=" · ".join(errors), issues=errors
            )
            return
        self.key = secrets.token_hex(12)
        self.owner = None if live.onboard and not trial else secrets.token_urlsafe(24)
        self.heartbeat = now
        self.sent = False
        self.deadline = now + 0.8
        self.status = dict(
            state="STARTING",
            detail="等待车端发车回执" if live.onboard else "正在确认定位跟踪与车端控制权",
        )
        if trial:
            self.status.update(trial=True, detail="等待车端分段试车回执")
        live.watched = now

    def tracking(self, live, now):
        """Before the first goal, require the matching RViz localization ACK."""
        pic = live.renderer.current(live.profile)
        meta = (pic.meta or {}) if pic else {}
        if now >= self.deadline:
            errors = ["定位跟踪确认超时"]
        elif meta.get("command") != live.renderer.command:
            return False
        else:
            errors = self.issues(live, now, "tracking")
        if not errors:
            return True
        self.key = self.owner = None
        self.status = dict(state="BLOCKED", detail=" · ".join(errors), issues=errors)
        return False

    def stop(self):
        self.owner = None
        if self.key and not self.sent:
            self.key = None
            self.status = dict(state="ABORTED", detail="已取消发车")
        elif self.key:
            self.status = dict(state="STOPPING", detail="正在取消本轮目标并确认停车")
        elif self.preparing:
            self.status = dict(state="ABORTED", detail="已退出起点定位")

    def disconnected(self):
        if self.key:
            self.owner = None
            self.status = dict(state="UNCONFIRMED", detail="车端失联，请现场核查停车")
            self.key = None

    def command(self, bay):
        if self.key and self.status["state"] != "STOPPING":
            request = dict(id=self.key, bay=bay, launch=not self.sent)
            if self.status.get("trial") is True:
                request["trial"] = True
            return request

    def accept_onboard(self, frame, *, manual=False):
        """Adopt the authoritative run on first connect and every reconnect."""
        response = frame.get("mission") or {}
        active = response.get("id") and response.get("state") not in TERMINAL
        if not active and not manual and not frame.get("unconfirmed") and response.get("state") != "UNCONFIRMED":
            # A previous run's terminal result can still be in every frame.
            # Recover only the opportunity to confirm, never a launch command.
            loc = frame.get("relocation") or {}
            start = loc.get("purpose") == "start"
            if start and loc.get("state") == "OBSERVED" and loc.get("preview") is True:
                self.key = self.owner = None
                self.sent = False
                self.status = dict(state="IDLE", detail=loc.get("detail") or "起点预览定位已完成")
                return
            if start and loc.get("state") in ("WAITING", "MATCHING", "READY"):
                self.key = self.owner = None
                self.sent = False
                self.status = dict(
                    state="LOCALIZING",
                    detail=loc.get("detail") or "等待车端起点定位",
                )
                return
            if self.preparing:
                detail = (loc.get("detail") if start else None) or "未获得车端起点定位，请重新定位"
                self.status = dict(state="BLOCKED", detail=detail)
                return
        # Preserve the trial operator only for this exact run, including
        # AWAITING. A reconnect or a different run never grants ownership.
        if not active or self.key != response.get("id"):
            self.owner = None
        self.key = response["id"] if active else None
        self.sent = bool(active)
        self.status = dict(response) if response.get("state") else dict(state="IDLE", detail="")

    def accept(self, frame):
        if not self.key:
            return
        response = frame.get("mission") or {}
        if response.get("id") != self.key:
            if self.sent:
                self.disconnected()
            return
        if response["state"] in TERMINAL:
            self.key = None
            self.owner = None
        elif self.status["state"] == "STOPPING":
            return
        elif response["state"] == "STOPPING":
            self.owner = None
        self.status = response
