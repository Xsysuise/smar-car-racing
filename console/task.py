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

    @property
    def preparing(self):
        return self.status["state"] in ("LOCALIZING", "BLOCKED")

    @property
    def active(self):
        return bool(self.key or self.preparing)

    def begin(self):
        if self.active:
            raise ValueError("已有任务")
        self.status = dict(state="LOCALIZING", detail="检查起点位置与车头方向")

    def launch(self, live, now):
        if not self.preparing:
            raise ValueError("请先开始任务")
        pic = live.renderer.current(live.profile)
        meta = (pic.meta or {}) if pic else {}
        f = live.frame or {}
        errors = []
        if (
            meta.get("mode") != "race"
            or meta.get("state") != "matched"
            or meta.get("running") is not True
            or meta.get("purpose") != "prepare"
            or meta.get("command", 0) != live.renderer.command
            or meta.get("matchAge") is None
            or not 0 <= meta["matchAge"] + now - pic.received <= 0.75
            or not at_start(meta.get("pose"))
            or not live.renderer.fresh(live.profile, now)
        ):
            errors.append("本机起点尚未匹配")
        if (
            not live.manual
            or now - live.received > 0.25
            or not f
            or not ready(f)
            or f["scan_age"] + now - live.received > 0.75
            or f["odom_age"] + now - live.received > 0.25
        ):
            errors.append("等待实车连接与新鲜数据")
        if live.digest != GRID:
            errors.append("期末图数据不符")
        errors.extend(blockers(f))
        if errors:
            self.status = dict(
                state="BLOCKED", detail=" · ".join(errors), issues=errors
            )
            return
        self.key = secrets.token_hex(12)
        self.sent = False
        self.status = dict(state="STARTING", detail="正在核实车端任务")
        live.watched = now

    def stop(self):
        if self.key and not self.sent:
            self.key = None
            self.status = dict(state="ABORTED", detail="已取消发车")
        elif self.key:
            self.status = dict(state="STOPPING", detail="正在取消本轮目标并确认停车")
        elif self.preparing:
            self.status = dict(state="ABORTED", detail="已退出起点定位")

    def disconnected(self):
        if self.key:
            self.status = dict(state="UNCONFIRMED", detail="车端失联，请现场核查停车")
            self.key = None

    def command(self, bay):
        if self.key and self.status["state"] != "STOPPING":
            return dict(id=self.key, bay=bay, launch=not self.sent)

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
        elif self.status["state"] == "STOPPING":
            return
        self.status = response
