"""Closed set of SSH operations for the isolated Scorpio ROS stack.

The same file runs under the vehicle's team environment. No ROS package is
required on the laptop. Neither check nor recovery invokes hardware launch.
"""

import ipaddress
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
import xmlrpc.client

ROOT = Path.home() / "xsysuise_racing"
REPO = ROOT / "repo"
RUNTIME = ROOT / "run/onboard"
DEGRADED = ROOT / "run/navigation-degraded"
RETRY = ROOT / "run/retry-navigation"
UNIT = "xsysuise-track.service"
SUPERVISOR = "xsysuise-onboard.service"
MASTER = "http://127.0.0.1:11321"
TIMEOUTS = {"check": 15, "recover": 20, "start": 70, "stop": 38}


def _request(ip, action):
    if action not in TIMEOUTS or not isinstance(ip, str):
        raise ValueError("无效的设备或操作")
    ip = str(ipaddress.IPv4Address(ip))
    command = ('set -eo pipefail; cd "$HOME/xsysuise_racing/repo"; '
               'source scripts/team_env.bash >&2; exec python3 -B -m console.ros_control ' + action)
    try:
        proc = subprocess.run(
            ["ssh", "-T", "-i", str(Path.home() / ".ssh/id_ed25519_scorpio"),
             "-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes", "-o", "StrictHostKeyChecking=yes",
             "-o", "ConnectTimeout=4", "-o", "ServerAliveInterval=3", "-o", "ServerAliveCountMax=2",
             "scorpio@" + ip, "bash -se"],
            input=command + "\n", capture_output=True, text=True, timeout=TIMEOUTS[action],
        )
    except subprocess.TimeoutExpired as exc:
        raise RuntimeError("车端回执超时，状态未知。请先重新自检，未自动重试") from exc
    if proc.returncode == 255:
        raise RuntimeError("SSH 未连接或已断开，请核对网络、主机密钥和设备地址后自检")
    try:
        data = json.loads(proc.stdout)
    except ValueError as exc:
        raise RuntimeError("车端工作区或运维模块不可用，请检查部署与构建") from exc
    if proc.returncode or not isinstance(data, dict) or "checks" not in data:
        raise RuntimeError(data.get("error", "车端未完成操作") if isinstance(data, dict) else "无效车端回执")
    return data


def check(ip):
    return _request(ip, "check")


def recover(ip):
    return _request(ip, "recover")


def start(ip):
    return _request(ip, "start")


def stop(ip):
    return _request(ip, "stop")


def _run(*args, timeout=4):
    result = subprocess.run(args, capture_output=True, stdin=subprocess.DEVNULL, timeout=timeout, text=True)
    if result.returncode:
        raise RuntimeError((result.stderr.strip() or "车端操作失败，请查看用户服务日志")[-320:])
    return result.stdout


def _service(name):
    props = "MainPID,LoadState,FragmentPath,ActiveState,Transient,InvocationID"
    proc = subprocess.run(["systemctl", "--user", "show", name, "--property=" + props],
                          text=True, capture_output=True, timeout=3)
    state = dict(line.split("=", 1) for line in proc.stdout.splitlines() if "=" in line)
    if not state.get("ActiveState") or state.get("LoadState") not in ("loaded", "not-found"):
        raise RuntimeError("无法核验车端用户服务 " + name)
    return state


def _mode(unit):
    if unit["ActiveState"] in ("inactive", "failed") and unit.get("MainPID", "0") == "0":
        return "idle" if unit["LoadState"] == "not-found" or unit.get("Transient") == "yes" else "unknown"
    if unit.get("Transient") != "yes" or unit["ActiveState"] != "active" or not unit.get("InvocationID"):
        return "unknown"
    try:
        pid = int(unit["MainPID"])
        cmd = (Path("/proc") / str(pid) / "cmdline").read_bytes().rstrip(b"\0").decode().split("\0")
    except (OSError, ValueError, KeyError):
        return "unknown"
    if (cmd[:-1] == ["/bin/bash", str(REPO / "scripts/track_session.sh"), "--hardware-handover"]
            and cmd[-1] in ("--preview", "--onboard", "--trial")):
        return "preview" if cmd[-1] == "--trial" else cmd[-1][2:]
    return "unknown"


def _frame():
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.settimeout(1.5)
        sock.connect(str(RUNTIME / "control.sock"))
        sock.sendall(b'{"manual":false,"key":""}\n')
        with sock.makefile("rb") as stream:
            frame = json.loads(stream.readline(131072))
    if not isinstance(frame, dict) or frame.get("route") != "team" or frame.get("autonomous") is not True:
        raise ValueError("非常驻控制台回执")
    return frame


def _listening(port):
    with socket.socket() as sock:
        sock.settimeout(.3)
        return sock.connect_ex(("127.0.0.1", port)) == 0


def _token(unit):
    try:
        token = DEGRADED.read_text().strip()
    except OSError:
        return ""
    owner, _, attempt = token.partition(":")
    if owner and owner == unit.get("InvocationID") and attempt.isdecimal():
        return token
    return ""


def _idle(frame):
    from telemetry.navigation import stopped
    from telemetry.view import odometry_ready

    mission = frame.get("mission") or {}
    return (frame.get("service") == "ready" and frame.get("maintenanceGuard") is True
            and frame.get("driving") is False and frame.get("connected") is False
            and not frame.get("unconfirmed") and not frame.get("intervention")
            and mission.get("state") in (None, "IDLE", "ABORTED", "FINISHED", "FAILED")
            and (frame.get("relocation") or {}).get("state") not in ("WAITING", "MATCHING", "READY")
            and odometry_ready(frame) and frame["odom_age"] <= .25 and stopped(frame))


def _hardware(in_use):
    from car_packages.scorpio_web_teleop.scripts.guard_g6 import check as device_check
    encoder = ROOT / "run/build-encoder/scorpio_base_encoder_node"
    if encoder.is_symlink() or not encoder.is_file() or not os.access(encoder, os.X_OK):
        raise RuntimeError("缺少本组 JZD 编码器程序，请先完成 --encoder 构建")
    if Path("/opt/nxrobo/ScorpioMotorType.txt").read_text().strip() != "JZD":
        raise RuntimeError("底盘型号与 JZD 不符")
    devices = [Path("/dev/CanBase"), Path("/dev/ttyS0")]
    lidar = Path("/dev/ydlidar")
    if lidar.exists():
        devices.append(lidar)
    for dev in devices:
        if not os.access(dev, os.R_OK | os.W_OK):
            raise RuntimeError("设备不存在或权限不足 " + str(dev))
    if not in_use:
        for dev in devices + list(Path("/dev").glob("video[0-9]*")):
            device_check(MASTER, dev)
    return lidar.exists()


def _topics():
    with xmlrpc.client.ServerProxy(MASTER) as master:
        code, _, state = master.getSystemState("/team_console_check")
    if code != 1:
        raise RuntimeError("本组 ROS 图不可用")
    return dict(state[0]), dict(state[1])


def _graph(report, frame, mode):
    from fusion.live import OWNERS, LASER_OWNERS
    from telemetry.view import CONVERTER, DRIVER
    pubs, subs = _topics()
    wrong = [t for t, n in {**OWNERS, **LASER_OWNERS, "/ackermann_cmd": CONVERTER,
                           "/map": "/map_server", "/amcl_pose": "/amcl"}.items()
             if pubs.get(t) and pubs[t] != [n]]
    if pubs.get("/cmd_vel"):
        wrong.append("/cmd_vel")
    preview = "/xsysuise_racing/preview/cmd_vel"
    trial = mode == "preview" and frame.get("trial") is True and frame.get("exclusive") is True
    if subs.get(preview) or (mode == "preview" and not trial and pubs.get("/xsysuise_racing/planner/cmd_vel")):
        wrong.append("规划速度通道")
    chain = (pubs.get("/ackermann_cmd") == [CONVERTER] and DRIVER in subs.get("/ackermann_cmd", ())
             and CONVERTER in subs.get("/cmd_vel", ()))
    report("控制链", "error" if wrong or not chain else "ok",
           "检查占用 " + "、".join(wrong) if wrong else "转向链已接通" if chain else "转向链缺失")
    fusion = frame.get("fusion") or {}
    fresh = fusion.get("ready") is True and 0 <= frame.get("odom_age", 99) <= .4
    if mode == "preview" and fresh and fusion.get("continuity") is False:
        report("轮速 / IMU / EKF", "warn", "融合已恢复，需按本轮停稳定位结果判定" if trial else "融合已恢复，曾有中断。可停稳后预览定位，禁止发车")
    else:
        continuous = fresh and fusion.get("continuity") is True
        report("轮速 / IMU / EKF", "ok" if continuous else "error",
               "融合里程计连续" if continuous else "等待新鲜、连续的融合里程计")
    issue = frame.get("scan_issue") or fusion.get("scan_issue")
    if trial and not frame.get("scan_issue"):
        issue = "单圈有缺口，分段试车检查运动方向净空"
    hz = frame.get("hz") or 0
    scan = frame.get("scan") and frame.get("scan_age", 99) <= .75
    report("G6 / RF2O", "ok" if scan and not issue and pubs.get("/odom_rf2o") else "warn",
           f"{hz:.1f} Hz · " + (issue or ("激光里程计已注册" if scan and pubs.get("/odom_rf2o") else "等待激光数据")))
    camera = bool(pubs.get("/camera/color/image_raw"))
    report("D435 相机", "ok" if camera else "warn", "彩色图像已注册" if camera else "未检测到彩色图像话题")
    nav = bool(frame.get("planner") and frame.get("teb") and frame.get("global_planner")
               and pubs.get("/map") and pubs.get("/amcl_pose")
               and (trial or (frame.get("preview") if mode == "preview" else frame.get("exclusive"))))
    report("地图 / AMCL / move_base", "ok" if nav else "warn",
           "规划器已加载，定位另行确认" if nav else "导航未就绪，禁止自动驾驶")
    return not wrong and chain, nav


def _inspect():
    from telemetry.onboard import RaceMatcher

    rows = []
    def report(name, state, detail):
        rows.append(dict(name=name, state=state, detail=str(detail)[:240]))

    track, service = _service(UNIT), _service(SUPERVISOR)
    mode = _mode(track)
    running = mode in ("preview", "onboard")
    deployed = (service["LoadState"] == "loaded" and
                Path(service.get("FragmentPath", "")).resolve() == REPO / "scripts" / SUPERVISOR)
    onboard = deployed and service["ActiveState"] == "active"
    master = _listening(11321)
    foreign = [str(p) for p in (11311, 11342, 8180) if _listening(p)]
    if master and not running:
        foreign.append("11321")
    marked = os.path.lexists(RUNTIME / "active-run")
    frame = {}
    if onboard:
        try:
            frame = _frame()
        except (OSError, ValueError):
            pass
    guarded = frame.get("maintenanceGuard") is True
    report("车端常驻服务", "ok" if guarded else "error",
           "已连接" if guarded else "请更新或恢复车端常驻服务" if deployed else "未部署本组用户服务")
    report("ROS 11321", "error" if mode == "unknown" else "ok",
           {"idle":"硬件未启动", "preview":"本组分段试车" if frame.get("trial") else "本组隔离预览", "onboard":"本组自主会话",
            "unknown":"会话归属不明或正在切换，禁止启停"}[mode])
    report("端口和控制权", "error" if foreign else "ok",
           "请先交接端口 " + "、".join(foreign) if foreign else "未发现其他会话占用")
    report("任务记录", "error" if marked else "ok",
           "任务仍在运行或需现场核实停车" if marked else "无未确认任务")
    can_recover = (deployed and not marked and mode != "unknown" and (not master or running)
                   and service["ActiveState"] in ("inactive", "failed"))
    hardware = False
    try:
        lidar = _hardware(running or bool(foreign))
        hardware = True
        report("底盘与串口", "ok" if lidar else "warn",
               "JZD 设备与编码器程序可用" if lidar else "G6 未连接，仅可尝试手动与诊断")
    except (OSError, RuntimeError) as exc:
        report("底盘与串口", "error", exc)
    try:
        RaceMatcher(ROOT / "run/maps/competition")
        report("期末地图", "ok", "地图原件校验通过")
    except (OSError, ValueError):
        report("期末地图", "warn", "地图原件校验失败，仅保留手动与诊断")
    graph_ok = nav = False
    if running and master:
        try:
            graph_ok, nav = _graph(report, frame, mode)
        except (OSError, RuntimeError, xmlrpc.client.Error):
            report("ROS 图", "error", "无法读取本组节点及控制源")
    if running:
        report("停车核验", "ok" if _idle(frame) else "warn",
               "本组车辆已停稳" if _idle(frame) else "先解除接管、结束任务并确认停稳")
    can_start = (not marked and not foreign and hardware and mode == "idle" and
                 (can_recover or (guarded and frame.get("service") == "waiting")))
    can_stop = (running and not marked and graph_ok and _idle(frame))
    retry = mode == "preview" and can_stop and not foreign and bool(_token(track))
    if retry:
        report("导航恢复", "warn", "恢复仅重试本轮隔离导航，不重启底盘")
    summary = next((row["detail"] for row in rows if row["state"] == "error"), None)
    detail = summary or ("本组 ROS 运行中" if nav else "仅手动与诊断，导航未就绪" if running else "本组硬件待命")
    return dict(checks=rows, running=running, canStart=can_start, canStop=can_stop,
                canRecover=can_recover or retry, retryNavigation=retry, onboard=onboard,
                mode=mode, navigation=nav, detail=detail)


def _recover():
    if os.path.lexists(RUNTIME / "active-run"):
        raise RuntimeError("存在未确认任务，禁止恢复服务")
    _run("systemctl", "--user", "start", SUPERVISOR, timeout=6)
    for _ in range(15):
        try:
            if _frame().get("maintenanceGuard"):
                return
        except (OSError, ValueError):
            pass
        time.sleep(.2)
    raise RuntimeError("监督服务未就绪，请检查车端部署")


def _control(action):
    from telemetry.onboard import session_guard
    state = _inspect()
    if action == "check":
        return state
    if action == "recover":
        if os.path.lexists(RUNTIME / "active-run"):
            raise RuntimeError("存在未确认任务，禁止恢复服务")
        if state["retryNavigation"]:
            with session_guard(RUNTIME, exclusive=True):
                current = _inspect()
                token = _token(_service(UNIT))
                if not token or not current["retryNavigation"]:
                    raise RuntimeError("本组停稳或会话已变化，请重新自检")
                with RETRY.open("x") as request:
                    request.write(token + "\n")
                try:
                    until = time.monotonic() + 15
                    while time.monotonic() < until:
                        time.sleep(.35)
                        if _token(_service(UNIT)) not in ("", token):
                            break
                        if not RETRY.exists() and _frame().get("planner"):
                            break
                finally:
                    RETRY.unlink(missing_ok=True)
                return _inspect()
        if state["onboard"]:
            return state
        if not state["canRecover"]:
            raise RuntimeError("未找到可恢复的本组常驻服务，请核对部署和任务状态")
        _recover()
        return _inspect()
    if action == "start":
        if not state["canStart"]:
            raise RuntimeError("不可启动，请重新自检 · " + state["detail"])
        if state["canRecover"]:
            _recover()
        with session_guard(RUNTIME, exclusive=True):
            current = _inspect()
            if not current["canStart"] or not current["onboard"]:
                raise RuntimeError("交接状态已变化，未启动硬件")
            # A manual-only preview never implicitly enables the planner's drive channel.
            _run("bash", "scripts/track_session.sh", "--hardware-handover", "--preview", timeout=8)
        until = time.monotonic() + 43
        while time.monotonic() < until:
            time.sleep(.6)
            service = _service(UNIT)
            if service["ActiveState"] in ("inactive", "failed"):
                raise RuntimeError("本组硬件启动失败，未重试，请核对车端 xsysuise-track 日志")
            try:
                frame = _frame()
                if frame.get("planner") and frame.get("teb") and frame.get("bridge"):
                    break
                if frame.get("bridge") and _token(service):
                    break
            except (OSError, ValueError):
                pass
        return _inspect()
    if action != "stop" or not state["canStop"]:
        raise RuntimeError("仅允许停止本组已停稳且无人接管的会话，请先自检")
    with session_guard(RUNTIME, exclusive=True):
        before = _service(UNIT)
        time.sleep(.36)
        if (not _inspect()["canStop"] or before != _service(UNIT)
                or _mode(before) not in ("preview", "onboard")):
            raise RuntimeError("任务、控制权或停车状态变化，未执行停机")
        _run("systemctl", "--user", "stop", UNIT, timeout=24)
    result = _inspect()
    if result["mode"] != "idle" or _listening(11321):
        raise RuntimeError("停机尚未确认，请检查车端 11321，未强杀其他进程")
    return result


def main():
    if (len(sys.argv) != 2 or sys.argv[1] not in TIMEOUTS or Path.cwd() != REPO
            or os.environ.get("ROS_MASTER_URI") != MASTER or os.environ.get("ROS_HOSTNAME") != "127.0.0.1"):
        raise SystemExit("仅允许本组车端独立环境")
    socket.setdefaulttimeout(1.5)
    try:
        print(json.dumps(_control(sys.argv[1]), ensure_ascii=False, allow_nan=False))
    except (ValueError, RuntimeError, OSError, subprocess.TimeoutExpired) as exc:
        print(json.dumps(dict(error=str(exc)[:320]), ensure_ascii=False))
        raise SystemExit(1)


if __name__ == "__main__":
    main()
