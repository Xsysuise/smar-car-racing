"""Local operator actions, independent of the vehicle heartbeat and RViz stream."""

import ipaddress
import os
import tempfile
import threading
import time

from competition import check_map
from telemetry.navigation import stopped
from . import network, ros_control


def save_target(path, address, mode):
    """Only a verified IPv4 goes to disk. Keep unrelated settings and no Wi-Fi secrets."""
    address = str(ipaddress.IPv4Address(address))
    keys = dict.fromkeys(("SCORPIO_IP", "SCORPIO_LOG_IP", "SCORPIO_VIEW_IP",
                          "SCORPIO_DRIVER_IP", "SCORPIO_" + mode.upper() + "_IP"), address)
    keys["SCORPIO_VIEW_ROS"] = "team"
    path.parent.mkdir(exist_ok=True, mode=0o700)
    current = path.read_text().splitlines() if path.exists() else []
    lines = [line for line in current if line.partition("=")[0].strip() not in keys]
    lines.extend(f"{k}={v}" for k, v in keys.items())
    with tempfile.NamedTemporaryFile(dir=path.parent, mode="w", delete=False) as tmp:
        tmp.write("\n".join(lines) + "\n")
    os.replace(tmp.name, path)


class Devices:
    messages = dict(check="正在检查本机和车端", connect="正在验证网络与车端身份",
                    start="正在启动本组 ROS，等待节点就绪", stop="正在停止本组 ROS",
                    recover="正在重连车端与本机 RViz")
    done = dict(check="自检完成", connect="已连接并切换至本组车端", start="启动请求已处理",
                stop="停机请求已处理", recover="已重建本机连接，RViz 正在刷新")

    def __init__(self, live, exchange, config):
        self.live, self.exchange, self.config = live, exchange, config
        self.lock = threading.RLock()
        self.worker = None
        self.data = dict(busy=False, action="", message="", error="", updated=0, checks=[],
                         network=dict(interfaces=[], profiles=[]), running=False, mode="unknown",
                         canStart=False, canStop=False, canRecover=False, onboard=False)

    def blocked(self):
        """Called under live.lock. No I/O on the control path."""
        app = self.live
        f = app.frame or {}
        if app.token or app.direction or app.pending or app.awaiting or f.get("driving"):
            return "请先松键、解除接管并等待停车回执"
        if app.task.active or app.task.mode != "manual" or f.get("unconfirmed"):
            return "请先结束任务或定位并确认停车"
        if app.survey["state"] == "mapping":
            return "请先结束建图"
        if app.recorder.status()["state"] not in ("idle", "saved", "error"):
            return "请先完成录像和传输"
        capture = getattr(app, "ramp", None)
        if capture and capture.status()["state"] not in ("idle", "saved", "error", "analysis_error"):
            return "请先完成采集"
        if (0 <= app.clock() - app.received < 0.5 and f.get("v") is not None
                and f.get("w") is not None and not stopped(f)):
            return "车辆尚未停稳"
        return ""

    def status(self):
        with self.lock, self.live.lock:
            block = self.blocked()
            # Use the current telemetry receipt. Neither an old SSH report nor
            # the manual control lease indicates that the link is alive.
            recent = bool(self.live.frame and 0 <= self.live.clock() - self.live.received < .5)
            s = dict(self.data, ip=self.live.ip or "", profile=self.live.profile,
                     online=recent, waiting=recent and self.live.frame.get("service") == "waiting",
                     blocked=block, canChange=not block and not self.data["busy"])
            if not self.live.manual:
                s.update(canStart=False, canStop=False)
            # Recovery can always rebuild the local streams, even when the
            # supervisor is already running and no remote repair is needed.
            s["canRecover"] = bool(self.live.ip)
            if s["checks"] and s["checks"][-1]["name"] == "本机 RViz":
                s["checks"] = s["checks"][:-1] + [self.viewport()]
            return s

    def command(self, p):
        action = p.get("action")
        if action == "status":
            return self.status()
        if action == "interfaces":
            # The first connection needs local profiles, not a remote inspection.
            before = self.status()
            if not before["canChange"]:
                raise ValueError(before["blocked"] or "已有设备操作正在进行")
            choices = network.inspect(before["ip"])
            after = self.status()
            if not after["canChange"] or after["ip"] != before["ip"]:
                raise ValueError("设备状态已变化，请重新选择连接")
            return dict(after, network=choices)
        if not isinstance(action, str) or action not in self.messages:
            raise ValueError("无效设备操作")
        with self.lock, self.live.lock:
            if self.data["busy"]:
                if action == "check":
                    return self.status()
                raise ValueError("已有设备操作正在进行")
            app = self.live
            if action == "check" and self.blocked():
                return self.status()
            if action != "check":
                if p.get("confirm") is not True:
                    raise ValueError("请先确认设备操作")
                block = self.blocked()
                if block:
                    raise ValueError(block)
                if action == "connect":
                    if p.get("mode") not in ("wired", "wifi"):
                        raise ValueError("请选择有线或热点")
                    if self.exchange.desired != "off":
                        raise ValueError("切换车辆前请先结束日志采集或补传")
                elif not app.ip:
                    raise ValueError("请先连接车辆")
                if action in ("start", "stop"):
                    if not app.manual or p.get("ip") != app.ip:
                        raise ValueError("请核对当前控制目标并重新确认")
                    if not self.data["canStart" if action == "start" else "canStop"]:
                        raise ValueError("请刷新自检并排除启停阻碍")
                app.device_busy = True
                app.revision += 1
            self.data.update(busy=True, action=action, error="", message=self.messages[action])
            self.worker = threading.Thread(target=self.run, args=(action, app.ip, p),
                                           daemon=True, name="console-device")
            self.worker.start()
            return self.status()

    def rebind(self, address, mode=None, *, team=False):
        app = self.live
        with app.lock:
            reason = self.blocked()
            if reason:
                raise ValueError(reason)
            if mode:
                with self.exchange.lock:
                    if self.exchange.desired != "off":
                        raise ValueError("日志采集状态已变化，请停止后重新连接")
                    save_target(self.config, address, mode)
                    self.exchange.generation += 1
                    self.exchange.address = address
                    self.exchange.remote, self.exchange.synced = {}, None
                    self.exchange.error = ""
                    self.exchange.wake.set()
                app.ip, app.manual = address, True
                app.recorder.ip = address
                if hasattr(app, "ramp"):
                    app.ramp.ip = address
            if mode or (team and app.profile != "team"):
                app.profile = "team"
                app.renderer.load_map(dict(mode="live"))
            app.link_epoch += 1
            app.renderer.picture = None
            app.renderer.recent.clear()
            app.map_attempt = None
            app.reset()
            app.error = "重新连接中"
            app.watched = app.clock()

    def viewport(self):
        view = self.live.renderer
        pic = view.current(self.live.profile)
        recent = pic and 0 <= self.live.clock() - pic.received < 2
        return dict(name="本机 RViz", state="ok" if recent else "warn",
                    detail=(view.gpu or "本机视口正常") if recent else
                    view.message or "等待视口刷新，可使用恢复重连")

    def local_checks(self):
        rows = []
        try:
            check_map.read_map()
            rows.append(dict(name="期末地图", state="ok", detail="本机 PGM 与 YAML 校验通过"))
        except (ValueError, OSError, KeyError):
            rows.append(dict(name="期末地图", state="error", detail="请恢复本组地图原件"))
        with self.live.lock:
            rows.append(self.viewport())
        return rows

    def run(self, action, ip, p):
        problem = ""
        report = None
        try:
            if action == "connect":
                fields = ("mode", "interface", "profile", "ip", "ssid", "password")
                address = network.connect(*(p.get(k, "") for k in fields), current=ip,
                                          confirm=p.get("confirm") is True)
                address = str(ipaddress.IPv4Address(address))
                self.rebind(address, p["mode"])
                ip = address
            elif action == "recover":
                self.rebind(ip)
                report = ros_control.recover(ip) if self.live.manual else ros_control.check(ip)
            elif action in ("start", "stop"):
                report = getattr(ros_control, action)(ip)
                if action == "start" and self.live.profile != "team" and report.get("running"):
                    self.rebind(ip, team=True)
        except (ValueError, RuntimeError) as exc:
            problem = str(exc)[:350]
            if p.get("password") and str(p["password"]) in problem:
                problem = "无法连接热点，请检查网络和凭据"
        except Exception:
            problem = "设备操作失败，请重新自检并核对网络、权限和配置"
        finally:
            # Never retain credentials in a status, server log, or pending job.
            p.pop("password", None)
        result = dict(running=False, mode="unknown", canStart=False, canStop=False,
                      canRecover=bool(ip), onboard=False, navigation=False)
        rows = []
        try:
            try:
                result["network"] = network.inspect(ip)
                active = [i["name"] + " " + i["ip"] for i in result["network"]["interfaces"]
                          if i["connected"] and i["ip"]]
                rows.append(dict(name="本机网络", state="ok" if active else "warn",
                                 detail=" · ".join(active) or "请选择有线或热点"))
            except (ValueError, OSError):
                rows.append(dict(name="本机网络", state="warn", detail="请检查 NetworkManager 与 nmcli"))
            if not ip:
                rows.append(dict(name="车辆连接", state="warn", detail="请先选择网卡并验证车辆地址"))
            else:
                report = report or ros_control.check(ip)
                result.update({k: report[k] for k in result if k != "network" and k in report})
                rows.extend(report["checks"])
                if action in ("start", "stop") and report.get("detail"):
                    result["message"] = report["detail"]
                if action == "recover" and report.get("detail"):
                    result["message"] = "本机正在重连 · " + report["detail"]
                if action == "start" and not result["running"] and not problem:
                    problem = report.get("detail") or "启动未通过，请查看自检结果"
                if action == "stop" and result["running"] and not problem:
                    problem = report.get("detail") or "仍在运行，请检查停车状态"
        except (ValueError, RuntimeError, OSError) as exc:
            rows.append(dict(name="车辆连接", state="error", detail=str(exc)[:250]))
            problem = problem or str(exc)[:250]
        except Exception:
            problem = problem or "自检未完成，请核对车端版本和连接"
        finally:
            try:
                rows.extend(self.local_checks())
            finally:
                with self.lock, self.live.lock:
                    if action != "check":
                        self.live.device_busy = False
                        self.live.revision += 1
                    result.setdefault("message", self.done[action])
                    self.data.update(**result, checks=rows, error=problem, updated=time.time(), busy=False)
