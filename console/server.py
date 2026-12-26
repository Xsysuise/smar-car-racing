#!/usr/bin/env python3
"""Scorpio local visual console.

A local web dashboard that wraps the existing shell scripts.
Live manual control requires a dedicated address and an explicit short lease.

Default: http://127.0.0.1:8091
"""
import argparse
import ipaddress
import base64
import json
import os
import re
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
import uuid
import webbrowser
from datetime import datetime
from PIL import Image, ImageOps
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, quote, urlparse

ROOT = Path(__file__).resolve().parent.parent
if __package__ in (None, ""):
    sys.path.insert(0, str(ROOT))
from console import race, exchange, live, devices
from telemetry.storage import PC_LIMIT, valid_id

DESK = race.Desk()
EXCHANGE = LIVE = DEVICES = None
CONSOLE = Path(__file__).resolve().parent
STATIC = CONSOLE / "static"
JOBS = CONSOLE / "jobs"
EXPERIMENTS = ROOT / "experiments"
OLD_DOC = ROOT / "README.md"
MAPS_DIR = ROOT / "competition" / "map"
MAP_PREVIEW_DIR = CONSOLE / "cache" / "maps"
MAP_PREVIEW_DIR.mkdir(parents=True, exist_ok=True)
CONFIG_FILE = ROOT / "run" / "connection.env"
ACTIVE_RUN = ROOT / "run" / "experiment_run"
SCREEN_STATE = ROOT / "run" / "screenrecord.env"
SSH_KEY = Path.home() / ".ssh" / "id_ed25519_scorpio"
JOBS.mkdir(parents=True, exist_ok=True)

STATE_LOCK = threading.Lock()
STATE = {}
STATUS_REQUESTED = threading.Event()
JOBS_LOCK = threading.Lock()
JOB_DATA = {}

ACTION_LABELS = {
    "doctor": "检查期末地图",
    "selftest": "离线自检",
    "open_maps_folder": "打开地图目录",
}


def now_iso():
    return datetime.now().astimezone().isoformat(timespec="seconds")


def run(cmd, timeout=3.0, input_text=None, env=None):
    try:
        p = subprocess.run(
            cmd, input=input_text, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
            text=True, errors="replace", timeout=timeout, env=env,
        )
        return p.stdout.strip(), p.returncode
    except Exception as exc:
        return str(exc), 124


def parse_env_file(path):
    values = {}
    try:
        for line in path.read_text(encoding="utf-8", errors="replace").splitlines():
            line = line.strip()
            if not line or line.startswith("#") or "=" not in line:
                continue
            key, value = line.split("=", 1)
            values[key.strip()] = value.strip().strip('"').strip("'")
    except OSError:
        pass
    return values


def tcp_ok(ip, port, timeout=0.7):
    try:
        with socket.create_connection((ip, port), timeout=timeout):
            return True
    except Exception:
        return False


def ping_ok(ip, timeout=1.0):
    out, _ = run(["ping", "-c", "1", "-W", str(max(1, int(timeout))), ip], timeout=timeout + 0.5)
    return "1 received" in out or "1 packets received" in out or "ttl=" in out.lower()


def ssh_run(ip, script, timeout=8.0):
    if not SSH_KEY.exists():
        return "", 125
    cmd = [
        "ssh", "-i", str(SSH_KEY), "-o", "BatchMode=yes", "-o", "LogLevel=ERROR",
        "-o", "ConnectTimeout=3", "-o", "StrictHostKeyChecking=yes",
        "-o", "ControlMaster=auto", "-o", f"ControlPath={Path.home()}/.ssh/cm-racing-%r@%h:%p",
        "-o", "ControlPersist=10m",
        "scorpio@%s" % ip, "bash -s",
    ]
    return run(cmd, timeout=timeout, input_text=script)


def local_status():
    active, _ = run(["nmcli", "-t", "-f", "DEVICE,STATE,CONNECTION", "device", "status"], timeout=2.5)
    wifi = None
    signal = None
    iface = None
    for line in active.splitlines():
        parts = line.split(":")
        if len(parts) >= 3 and parts[0] == "wlp4s0":
            iface, state, conn = parts[0], parts[1], ":".join(parts[2:])
            if state == "connected":
                wifi = conn
    if wifi:
        scan, _ = run(["nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL", "device", "wifi", "list"], timeout=2.0)
        for line in scan.splitlines():
            if line.startswith("*:"):
                p = line.split(":")
                if len(p) >= 3:
                    try:
                        signal = int(p[2])
                    except ValueError:
                        signal = None
                break
    ips, _ = run(["ip", "-brief", "-4", "addr", "show"], timeout=1.5)
    addrs = {}
    for line in ips.splitlines():
        m = re.match(r"(\S+)\s+UP\s+([0-9.]+)/", line)
        if m:
            addrs[m.group(1)] = m.group(2)
    load = os.getloadavg() if hasattr(os, "getloadavg") else (None, None, None)
    total = avail = None
    try:
        for line in Path("/proc/meminfo").read_text().splitlines():
            if line.startswith("MemTotal:"):
                total = int(line.split()[1]) // 1024
            elif line.startswith("MemAvailable:"):
                avail = int(line.split()[1]) // 1024
    except Exception:
        pass
    try:
        du = shutil.disk_usage("/")
        disk_free = round(du.free / 1024 ** 3, 1)
        disk_used = round(du.used / du.total * 100, 1)
    except Exception:
        disk_free = disk_used = None
    procs, _ = run(["pgrep", "-af", "rviz"], timeout=1.0)
    rviz = sum(1 for x in procs.splitlines() if "rviz -d" in x)
    gpu = LIVE.renderer.gpu if LIVE else ""
    if gpu:
        rviz += 1
    docker, _ = run(["docker", "ps", "--format", "{{.Names}} {{.Status}}"], timeout=2.0)
    return {
        "wifi_ssid": wifi,
        "wifi_signal": signal,
        "hotspot_iface": iface,
        "ips": addrs,
        "load1": load[0], "load5": load[1], "load15": load[2],
        "mem_total_mb": total, "mem_avail_mb": avail,
        "disk_free_gb": disk_free, "disk_used_pct": disk_used,
        "rviz_procs": rviz, "rviz_gpu": gpu,
        "docker": [x for x in docker.splitlines() if x],
    }


def choose_car():
    address = (LIVE.ip if LIVE else None) or os.environ.get("SCORPIO_IP") or parse_env_file(CONFIG_FILE).get("SCORPIO_IP")
    if not address:
        return {}, [], None
    ip = str(ipaddress.IPv4Address(address))
    return {"SCORPIO_IP": ip}, [ip], ip if tcp_ok(ip, 22) else None


def route_for(ip):
    if not ip:
        return None, None
    out, _ = run(["ip", "route", "get", ip], timeout=1.0)
    dev = re.search(r"\bdev\s+(\S+)", out)
    src = re.search(r"\bsrc\s+(\S+)", out)
    return (dev.group(1) if dev else None, src.group(1) if src else None)


def basic_car(ip):
    script = r'''
set +u
source "$HOME/xsysuise_racing/repo/scripts/team_env.bash" || exit 1
echo "HOST=$(hostname)"
echo "IPS=$(hostname -I 2>/dev/null)"
echo "WLP=$(ip -brief -4 addr show wlp2s0 2>/dev/null | awk '{print $3}')"
echo "WIFI=$(LC_ALL=C nmcli -t -f DEVICE,STATE,CONNECTION device status 2>/dev/null | grep -E 'wlp2s0|eno1|enp3s0' | tr '\n' ';')"
WIFI_INFO_RAW=$(iw dev wlp2s0 info 2>/dev/null)
echo "WIFI_SSID=$(printf '%s' "$WIFI_INFO_RAW" | sed -n 's/^[[:space:]]*ssid //p' | head -1)"
echo "WIFI_MODE=$(printf '%s' "$WIFI_INFO_RAW" | sed -n 's/^[[:space:]]*type //p' | head -1)"
echo "WIFI_CHANNEL=$(printf '%s' "$WIFI_INFO_RAW" | sed -n 's/^[[:space:]]*channel \([0-9]*\).*/\1/p' | head -1)"
echo "WIFI_INFO=$(printf '%s' "$WIFI_INFO_RAW" | grep -E 'ssid|type|channel' | tr '\n' '|')"
echo "LOAD=$(awk '{print $1","$2","$3}' /proc/loadavg)"
echo "MEM=$(free -m | awk '/Mem:/ {print $3"/"$2"MB"}')"
echo "DISK=$(df -h / | awk 'NR==2 {print $4}')"
echo "TEMP=$(cat /sys/class/thermal/thermal_zone*/temp 2>/dev/null | sort -nr | head -1)"
echo "NODES=$(rosnode list 2>/dev/null | wc -l)"
if timeout 2 rosnode list >/dev/null 2>&1; then echo "ROS_OK=1"; else echo "ROS_OK=0"; fi
echo "BAG=$(if [ -f /home/scorpio/xsysuise_racing/run/debug_records/record.pid ] && kill -0 $(cat /home/scorpio/xsysuise_racing/run/debug_records/record.pid) 2>/dev/null; then echo recording; else echo off; fi)"
echo "EXPERIMENTS=$(ls -1t /home/scorpio/xsysuise_racing/run/experiments 2>/dev/null | head -5 | tr '\n' ',')"
echo "PS=$(ps -eo cmd | grep xsysuise_racing | grep -E '[r]oslaunch|[s]lam_gmapping|[w]eb_teleop|[y]dlidar' | head -5 | tr '\n' ';')"
'''
    out, rc = ssh_run(ip, script, timeout=9.0)
    data = {}
    for line in out.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            data[k] = v
    return data, rc


def rate_info(ip):
    script = r'''
set +u
source "$HOME/xsysuise_racing/repo/scripts/team_env.bash" || exit 1
echo "SCAN=$(timeout 2 rostopic hz /scan 2>/dev/null | grep -o 'average rate: [0-9.]*' | tail -1 | awk '{print $3}')"
echo "ODOM=$(timeout 2 rostopic hz /odometry/filtered 2>/dev/null | grep -o 'average rate: [0-9.]*' | tail -1 | awk '{print $3}')"
MAP=$(timeout 2 rostopic echo -n1 /map/info 2>/dev/null | grep -E 'width|height|resolution' | tr '\n' ' ')
echo "MAP=$MAP"
'''
    out, rc = ssh_run(ip, script, timeout=8.0)
    data = {}
    for line in out.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            data[k] = v
    return data, rc


def remote_web_json(ip, path, payload=None, timeout=4.0):
    """Device tools may inspect 8180, request a stop or save its map."""
    if (path, payload is None) not in {
        ("/api/state", True), ("/api/stop", False), ("/api/save_map", False)
    }:
        raise ValueError("请通过赛道操作台接管车辆")
    if payload is None:
        script = "curl -sS --max-time 2 http://127.0.0.1:8180%s" % path
    else:
        b64 = base64.b64encode(json.dumps(payload, ensure_ascii=False).encode("utf-8")).decode("ascii")
        script = (
            "echo %s | base64 -d | "
            "curl -sS --max-time 2 -X POST -H 'Content-Type: application/json' "
            "--data-binary @- http://127.0.0.1:8180%s"
        ) % (b64, path)
    out, rc = ssh_run(ip, script, timeout=timeout)
    text = out.strip()
    if rc != 0 or not text:
        raise RuntimeError(text or "ssh rc=%s" % rc)
    try:
        return json.loads(text)
    except Exception:
        # Remote shell/SSH may print one warning line before JSON.
        for line in reversed(text.splitlines()):
            try:
                return json.loads(line)
            except Exception:
                continue
        raise


def web_state(ip):
    if not ip:
        return {"ok": False}
    try:
        data = remote_web_json(ip, "/api/state", timeout=4.0)
        if not isinstance(data, dict):
            return {"ok": False}
        return {"ok": True, **data}
    except Exception:
        return {"ok": False}


def teleop_car_ip():
    with STATE_LOCK:
        car = STATE.get("car")
    return car.get("ip") if car else None


def teleop_state():
    ip = teleop_car_ip()
    if not ip:
        raise RuntimeError("车端不可达（SSH）")
    try:
        data = remote_web_json(ip, "/api/state", timeout=3.0)
        return {"ok": True, "car_ip": ip, "state": data}
    except Exception as exc:
        raise RuntimeError("网页遥控不可达（SSH 通道）：%s" % exc)


def teleop_post(path, payload):
    ip = teleop_car_ip()
    if not ip:
        raise RuntimeError("车端不可达（SSH）")
    try:
        data = remote_web_json(ip, path, payload, timeout=3.0)
        return {"ok": True, "car_ip": ip, "state": data}
    except Exception as exc:
        raise RuntimeError("指令发送失败（SSH 通道）：%s" % exc)


def screen_state():
    result = {"file": None, "mb": None, "active": False}
    try:
        text = SCREEN_STATE.read_text(encoding="utf-8", errors="replace")
        for line in text.splitlines():
            if line.startswith("SCREENREC_FILE="):
                result["file"] = line.split("=", 1)[1].strip().strip("'").strip('"')
        if result["file"] and Path(result["file"]).exists():
            result["mb"] = round(Path(result["file"]).stat().st_size / 1048576, 2)
            result["active"] = True
    except Exception:
        pass
    return result


def latest_experiment():
    data = {"run_id": None, "local_run": None, "meta": {}, "monitor_samples": 0,
            "car_samples": 0, "report": False, "bag_mb": None, "active": False,
            "screen_file": None, "screen_mb": None, "screen_active": False}
    active = None
    try:
        active = ACTIVE_RUN.read_text().strip()
    except OSError:
        pass
    local_run = None
    if active:
        p = EXPERIMENTS / active
        if p.is_dir():
            local_run = p
    if local_run is None and (EXPERIMENTS / "latest").exists():
        local_run = (EXPERIMENTS / "latest").resolve()
    if local_run is None:
        return data
    data["run_id"] = local_run.name
    data["local_run"] = str(local_run)
    try:
        data["meta"] = json.loads((local_run / "meta.json").read_text())
    except Exception:
        pass
    try:
        data["monitor_samples"] = sum(1 for _ in open(local_run / "local" / "monitor.jsonl"))
    except Exception:
        pass
    try:
        data["car_samples"] = sum(1 for _ in open(local_run / "car" / "car_metrics.jsonl"))
    except Exception:
        pass
    data["report"] = (local_run / "report.md").exists()
    bag = local_run / "car" / "bag"
    if bag.is_dir():
        data["bag_mb"] = round(sum(p.stat().st_size for p in bag.rglob("*") if p.is_file()) / 1048576, 2)
    data["active"] = any(
        (local_run / "local" / name).exists() and pid_alive(local_run / "local" / name)
        for name in ("monitor.pid", "sync.pid")
    )
    screen = screen_state()
    data["screen_file"] = screen["file"]
    data["screen_mb"] = screen["mb"]
    data["screen_active"] = screen["active"]
    return data


def pid_alive(path):
    try:
        pid = int(path.read_text().strip())
        os.kill(pid, 0)
        return True
    except Exception:
        return False


def make_checks(car, local, ros, web, rates, exp):
    checks = []

    def add(cid, level, title, detail, action=None):
        checks.append({"id": cid, "level": level, "title": title, "detail": detail, "action": action if action in ACTION_LABELS else None})

    if not car:
        add("car", "error", "车端不可达", "请在赛道操作台选择有线或热点，确认地址后重新自检。", "connect_auto")
    else:
        if car.get("ssh_ok", False):
            add("car", "ok", "车端可达", "%s（SSH 登录正常）" % car["ip"])
            add("ssh", "ok", "SSH 登录正常", "可执行远端状态检查。")
        else:
            add("car", "warn", "车端部分可达", "%s（SSH 失败；网页/ROS 状态见下）" % car["ip"])
            add("ssh", "error", "SSH 异常", "SSH 命令失败，检查密钥/登录/车端 sshd。")
        if not ros.get("ok"):
            add("ros", "error", "ROS master 不可达", "经 SSH 检查车端 11321 未监听；当前只检查本组独立环境。", "mapping_start")
        else:
            add("ros", "ok", "ROS master 正常", "经 SSH 检查，节点数 %s。" % ros.get("nodes", "?"))
        if not web.get("ok"):
            add("web", "warn", "网页遥控不可达", "SSH 通道正常，但车端 127.0.0.1:8180 无响应；未切换到本组遥控。", "mapping_start")
        elif web.get("enabled"):
            add("web", "warn", "网页遥控处于使能状态", "enabled=true，确认是否有人在操作。")
        else:
            add("web", "ok", "网页遥控就绪（未使能）", "请核对底盘与速度状态。")
        scan = rates.get("scan")
        if scan is not None and scan < 5.0:
            add("scan", "warn", "scan 频率偏低", "当前约 %.2f Hz，检查雷达/USB/负载。" % scan)
        elif scan is not None:
            add("scan", "ok", "scan 采样", "约 %.2f Hz。" % scan)
        odom = rates.get("odom")
        if odom is not None and odom < 1.0:
            add("odom", "warn", "odom 频率偏低", "当前约 %.2f Hz。" % odom)
        if car.get("wifi_mode") == "AP":
            if local.get("wifi_ssid") == car.get("wifi_ssid"):
                add("wifi", "warn", "本机直连车端热点", "会占用本机无线并断开校园网；SSH-only 架构请改用校园网/有线，不要直连热点。")
            else:
                add("wifi", "info", "车端热点开启（未占用本机 WiFi）",
                    "本机保持 %s；SSH-only 走 %s，正常。" % (local.get("wifi_ssid") or "当前网络", car.get("ip")))
        else:
            add("wifi", "info", "车端 WiFi 不是 AP", "当前模式：%s。" % (car.get("wifi_mode") or "未知"))
        temp = car.get("temp_c")
        if temp is not None and temp > 80:
            add("temp", "warn", "车端温度偏高", "%s °C。" % temp)
        disk = car.get("disk_free_gb")
        if disk is not None and disk < 5:
            add("disk", "error", "车端磁盘不足", "只剩 %s GB；实验会停止 bag。" % disk)
        elif disk is not None and disk < 15:
            add("disk", "warn", "车端磁盘偏低", "只剩 %s GB。" % disk)
        if car.get("bag") == "recording":
            add("bag", "info", "车端简易 bag 正在录", "debug_records 录制中。")
    if local.get("rviz_gpu"):
        add("rviz", "ok", "赛道 RViz 运行中", local["rviz_gpu"])
    elif local.get("rviz_procs", 0) == 0:
        add("rviz", "warn", "本机 RViz 未就绪", "请检查 NVIDIA、Docker 和本机 X11 会话。")
    else:
        add("rviz", "ok", "本机 RViz 运行中", "%s 个进程。" % local.get("rviz_procs"))
    if exp and exp.get("active"):
        add("experiment", "info", "实验正在记录", "%s（本机 %s 条 / 车端 %s 条）" % (
            exp.get("run_id"), exp.get("monitor_samples"), exp.get("car_samples")))
    elif exp and exp.get("run_id"):
        add("experiment", "info", "最近一次实验", "%s（报告：%s）" % (
            exp.get("run_id"), "有" if exp.get("report") else "无"))
    else:
        add("experiment", "info", "还没有实验记录", "仅展示本组 experiments 目录。")
    if not local.get("docker"):
        add("docker", "warn", "Docker ROS 容器未运行", "本机 RViz 依赖 ros-noetic-course 容器。")
    return checks


def collect_once():
    local = local_status()
    cfg, candidates, car_ip = choose_car()
    exp = latest_experiment()
    car = None
    ros = {"ok": False, "nodes": None}
    web = {"ok": False}
    rates = {}
    if car_ip:
        if DEVICES and not DEVICES.status()["canChange"]:
            return
        raw, rc = basic_car(car_ip)
        wifi_info = raw.get("WIFI_INFO", "")
        ssid = (raw.get("WIFI_SSID") or "").strip() or None
        mode = (raw.get("WIFI_MODE") or "").strip() or None
        channel = None
        if raw.get("WIFI_CHANNEL", "").strip().isdigit():
            channel = int(raw["WIFI_CHANNEL"])
        # Backward/fallback parsing for older agents that only provide WIFI_INFO.
        if not ssid:
            for line in wifi_info.split("|"):
                m = re.match(r"\s*ssid\s+(.*?)\s*$", line)
                if m:
                    ssid = m.group(1).strip() or None
                    break
        if not mode:
            for line in wifi_info.split("|"):
                m = re.match(r"\s*type\s+(\S+)\s*$", line)
                if m:
                    mode = m.group(1).strip()
                    break
        if channel is None:
            for line in wifi_info.split("|"):
                m = re.match(r"\s*channel\s+(\d+)", line)
                if m:
                    channel = int(m.group(1))
                    break
        temp = raw.get("TEMP")
        try:
            temp = round(float(temp) / 1000.0, 1) if temp and float(temp) > 1000 else float(temp)
        except Exception:
            temp = None
        car = {
            "ip": car_ip,
            "host": raw.get("HOST"),
            "ips": raw.get("IPS", "").split(),
            "wlp_ip": raw.get("WLP"),
            "wifi_status": raw.get("WIFI", "").split(";"),
            "wifi_mode": mode,
            "wifi_ssid": ssid,
            "wifi_channel": channel,
            "load": raw.get("LOAD"),
            "mem": raw.get("MEM"),
            "disk": raw.get("DISK"),
            "disk_free_gb": None,
            "temp_c": temp,
            "nodes": int(raw.get("NODES") or 0) if (raw.get("NODES") or "0").isdigit() else None,
            "bag": raw.get("BAG"),
            "experiments": [x for x in raw.get("EXPERIMENTS", "").split(",") if x],
            "processes": [x for x in raw.get("PS", "").split(";") if x],
            "ssh_ok": rc == 0,
        }
        try:
            car["disk_free_gb"] = float(str(raw.get("DISK", "")).replace("G", ""))
        except Exception:
            pass
        ros = {"ok": raw.get("ROS_OK") == "1", "nodes": car.get("nodes")}
        web = web_state(car_ip)
        # Cache rates in the state loop; rates can take ~5 s, so only run if stale.
        global LAST_RATES, LAST_RATES_IP, LAST_RATES_AT
        now = time.time()
        if not ros["ok"]:
            LAST_RATES_IP = None
        elif LAST_RATES_IP == car_ip and now - LAST_RATES_AT < 12:
            rates = LAST_RATES
        else:
            if DEVICES and not DEVICES.status()["canChange"]:
                return
            r, _ = rate_info(car_ip)
            try:
                scan = float(r["SCAN"]) if r.get("SCAN") else None
            except Exception:
                scan = None
            try:
                odom = float(r["ODOM"]) if r.get("ODOM") else None
            except Exception:
                odom = None
            map_raw = r.get("MAP", "")
            mw = re.search(r"width:\s*(\d+)", map_raw)
            mh = re.search(r"height:\s*(\d+)", map_raw)
            mr = re.search(r"resolution:\s*([0-9.]+)", map_raw)
            rates = {
                "scan": scan, "odom": odom,
                "map": ("%sx%s@%s" % (mw.group(1), mh.group(1), mr.group(1))) if (mw and mh and mr) else None,
            }
            LAST_RATES, LAST_RATES_IP, LAST_RATES_AT = rates, car_ip, now
    else:
        LAST_RATES_IP = None
    checks = make_checks(car, local, ros, web, rates, exp)
    if car:
        if car.get("wifi_mode") == "AP":
            car["ap"] = True
        else:
            car["ap"] = False
    data = {
        "ts": now_iso(),
        "car": car,
        "candidates": candidates,
        "config": cfg,
        "local": local,
        "ros": ros,
        "web": web,
        "rates": rates,
        "experiment": exp,
        "checks": checks,
        "actions": ACTION_LABELS,
    }
    with STATE_LOCK:
        STATE.clear()
        STATE.update(data)


LAST_RATES = {}
LAST_RATES_IP = None
LAST_RATES_AT = 0.0


def status_loop():
    while True:
        # Only /tools consumes these expensive SSH and topic-rate probes.
        STATUS_REQUESTED.wait()
        STATUS_REQUESTED.clear()
        try:
            if DEVICES and DEVICES.status()["canChange"]:
                collect_once()
        except Exception as exc:
            print("status collection failed: %s" % exc, file=sys.stderr)
        time.sleep(4)


def build_action(action, p):
    # No launch, network, or process management on the shared car.
    if action == "doctor":
        return [sys.executable, str(ROOT / "competition/check_map.py")], {}
    if action == "selftest":
        return [sys.executable, "-m", "unittest", "discover", "-s", "tests"], {}
    if action == "open_maps_folder" and MAPS_DIR.is_dir():
        return ["xdg-open", str(MAPS_DIR)], {}
    raise ValueError("操作不在本组白名单内")


def start_job(action, payload):
    argv, extra_env = build_action(action, payload)
    jid = uuid.uuid4().hex[:12]
    log_path = JOBS / ("%s.log" % jid)
    env = os.environ.copy()
    env.update(extra_env)
    try:
        log = open(log_path, "w", encoding="utf-8")
        proc = subprocess.Popen(
            argv, cwd=str(ROOT), stdout=log, stderr=subprocess.STDOUT,
            text=True, env=env, start_new_session=True,
        )
    except Exception as exc:
        raise RuntimeError(str(exc))
    job = {
        "id": jid, "action": action, "label": ACTION_LABELS.get(action, action),
        "argv": argv, "pid": proc.pid, "started_at": now_iso(),
        "status": "running", "returncode": None, "log": str(log_path),
    }
    with JOBS_LOCK:
        JOB_DATA[jid] = job

    def wait():
        rc = proc.wait()
        with JOBS_LOCK:
            job["returncode"] = rc
            job["status"] = "done" if rc == 0 else "failed"
            job["ended_at"] = now_iso()
        log.close()
    threading.Thread(target=wait, daemon=True).start()
    return job


def job_list():
    with JOBS_LOCK:
        jobs = list(JOB_DATA.values())
    jobs.sort(key=lambda x: x.get("started_at", ""), reverse=True)
    return jobs[:30]


def latest_log(pattern):
    files = sorted(pattern.parent.glob(pattern.name), key=lambda p: p.stat().st_mtime, reverse=True) if pattern.parent.exists() else []
    return files[0] if files else None


def read_log(name, lines=160, job_id=None):
    if name == "watch":
        f = latest_log(Path(ROOT / "notes" / "wireless_debug" / "watch_[0-9]*.log"))
    elif name == "sync":
        f = latest_log(Path(ROOT / "notes" / "wireless_debug" / "sync_[0-9]*.log"))
    elif name == "commands":
        f = None
        if (EXPERIMENTS / "latest").exists():
            f = (EXPERIMENTS / "latest").resolve() / "commands.log"
    elif name == "experiment_local":
        f = None
        if (EXPERIMENTS / "latest").exists():
            f = (EXPERIMENTS / "latest").resolve() / "local" / "monitor.jsonl"
    elif name == "experiment_car":
        f = None
        if (EXPERIMENTS / "latest").exists():
            f = (EXPERIMENTS / "latest").resolve() / "car" / "car_metrics.jsonl"
    elif name == "job" and job_id:
        with JOBS_LOCK:
            j = JOB_DATA.get(job_id)
        f = Path(j["log"]) if j else None
    else:
        f = None
    if not f or not f.exists():
        return {"name": name, "path": None, "lines": []}
    try:
        all_lines = f.read_text(encoding="utf-8", errors="replace").splitlines()
        return {"name": name, "path": str(f), "lines": all_lines[-max(1, min(lines, 1000)):]}
    except Exception as exc:
        return {"name": name, "path": str(f), "lines": ["read error: %s" % exc]}


def experiments_list():
    out = []
    if not EXPERIMENTS.exists():
        return out
    for d in sorted(EXPERIMENTS.iterdir(), key=lambda p: p.stat().st_mtime, reverse=True):
        if not d.is_dir() or d.name == "latest":
            continue
        meta = {}
        try:
            meta = json.loads((d / "meta.json").read_text())
        except Exception:
            pass
        size = sum(f.stat().st_size for f in d.rglob("*") if f.is_file())
        active = any((d / "local" / x).exists() and pid_alive(d / "local" / x) for x in ("monitor.pid", "sync.pid"))
        out.append({
            "run_id": d.name,
            "name": meta.get("name", ""),
            "note": meta.get("note", ""),
            "started_at": meta.get("started_at"),
            "ended_at": meta.get("ended_at"),
            "size_mb": round(size / 1048576, 2),
            "active": active,
            "report": (d / "report.md").exists(),
        })
    return out


def experiment_detail(run_id):
    if not re.match(r"^[A-Za-z0-9_.-]+$", run_id or "") or run_id in (".", "..", "latest"):
        raise ValueError("run not found")
    d = EXPERIMENTS / run_id
    if not d.is_dir():
        raise ValueError("run not found")
    result = {"run_id": run_id, "meta": {}, "report": "", "summary": None,
              "commands": "", "monitor_tail": [], "car_tail": []}
    try:
        result["meta"] = json.loads((d / "meta.json").read_text())
    except Exception:
        pass
    try:
        result["report"] = (d / "report.md").read_text(encoding="utf-8", errors="replace")
    except Exception:
        pass
    try:
        result["summary"] = json.loads((d / "summary.json").read_text())
    except Exception:
        pass
    try:
        result["commands"] = (d / "commands.log").read_text(encoding="utf-8", errors="replace")[-20000:]
    except Exception:
        pass
    for key, path in (("monitor_tail", d / "local" / "monitor.jsonl"),
                      ("car_tail", d / "car" / "car_metrics.jsonl")):
        try:
            result[key] = path.read_text(encoding="utf-8", errors="replace").splitlines()[-80:]
        except Exception:
            pass
    return result


def safe_map_name(name):
    return bool(re.match(r"^[A-Za-z0-9_.-]+$", name or ""))


def pgm_size(path):
    try:
        with open(path, "rb") as f:
            f.readline()  # PGM magic line
            line = f.readline()
            while line.startswith(b"#"):
                line = f.readline()
            w, h = line.split()[:2]
            return int(w), int(h)
    except Exception:
        return None, None


def map_entries():
    entries = []
    if not MAPS_DIR.exists():
        return entries
    for yml in sorted(MAPS_DIR.glob("*.yaml"), key=lambda p: p.stat().st_mtime, reverse=True):
        try:
            text = yml.read_text(encoding="utf-8", errors="replace")
            image = None
            m = re.search(r"^image:\s*(.+)$", text, re.M)
            if m:
                image = m.group(1).strip()
            m = re.search(r"^resolution:\s*([0-9.]+)", text, re.M)
            resolution = float(m.group(1)) if m else None
            m = re.search(r"^origin:\s*\[([^\]]+)\]", text, re.M)
            origin = m.group(1).strip() if m else None
            pgm = yml.parent / (image if image else yml.with_suffix(".pgm").name)
            if not pgm.exists():
                pgm = yml.with_suffix(".pgm")
            width, height = pgm_size(pgm) if pgm.exists() else (None, None)
            stem = yml.stem
            entries.append({
                "name": stem,
                "yaml": str(yml),
                "pgm": str(pgm) if pgm.exists() else None,
                "size_mb": round(pgm.stat().st_size / 1048576, 2) if pgm.exists() else 0,
                "mtime": datetime.fromtimestamp(yml.stat().st_mtime).astimezone().isoformat(timespec="seconds"),
                "resolution": resolution,
                "width": width,
                "height": height,
                "origin": origin,
                "is_latest": stem == "latest_map",
                "is_auto": stem == "auto_map",
                "preview": "/api/map_preview?name=%s" % quote(stem),
                "yaml_url": "/api/map_file?name=%s&type=yaml" % quote(stem),
                "pgm_url": "/api/map_file?name=%s&type=pgm" % quote(stem),
            })
        except Exception:
            continue
    return entries


def map_preview(name):
    if not safe_map_name(name):
        raise ValueError("bad map name")
    yml = MAPS_DIR / (name + ".yaml")
    if not yml.exists():
        raise ValueError("map not found")
    pgm = None
    try:
        text = yml.read_text(encoding="utf-8", errors="replace")
        m = re.search(r"^image:\s*(.+)$", text, re.M)
        if m:
            pgm = MAPS_DIR / Path(m.group(1).strip()).name
    except Exception:
        pass
    if not pgm or not pgm.exists():
        pgm = yml.with_suffix(".pgm")
    if not pgm.exists():
        raise ValueError("pgm not found")
    cache = MAP_PREVIEW_DIR / (name + ".png")
    try:
        if cache.exists() and cache.stat().st_mtime >= pgm.stat().st_mtime:
            return cache.read_bytes()
    except Exception:
        pass
    img = Image.open(pgm).convert("L")
    img = ImageOps.autocontrast(img)
    img.thumbnail((720, 720))
    out = MAP_PREVIEW_DIR / (name + ".png")
    img.save(out, "PNG", optimize=True)
    return out.read_bytes()


def map_file(name, kind):
    if not safe_map_name(name):
        raise ValueError("bad map name")
    if kind == "yaml":
        path = MAPS_DIR / (name + ".yaml")
        ctype = "text/plain; charset=utf-8"
    elif kind == "pgm":
        path = MAPS_DIR / (name + ".pgm")
        ctype = "application/octet-stream"
    else:
        raise ValueError("bad type")
    if not path.exists() or MAPS_DIR.resolve() not in path.resolve().parents:
        raise ValueError("map file not found")
    return path.read_bytes(), ctype, path.name


class Handler(BaseHTTPRequestHandler):
    server_version = "ScorpioConsole/1.0"

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, body, ctype="application/json; charset=utf-8"):
        if isinstance(body, str):
            body = body.encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("X-Frame-Options", "DENY")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        try:
            self.wfile.write(body)
        except BrokenPipeError:
            pass

    def _json(self, obj, code=200):
        self._send(code, json.dumps(obj, ensure_ascii=False, indent=2))

    def do_GET(self):
        parsed = urlparse(self.path)
        path = parsed.path
        qs = parse_qs(parsed.query)
        if path == "/api/live/rviz.jpg":
            picture = LIVE.renderer.jpeg(qs.get("id", [""])[0], LIVE.profile)
            return self._send(200 if picture else 204, picture or b"", "image/jpeg")
        if path == "/api/telemetry":
            return self._json(EXCHANGE.status())
        if path == "/api/telemetry/history":
            session = qs.get("session", [None])[0]
            if session is not None and not valid_id(session):
                return self._json({"error":"轮次无效"}, 400)
            store = EXCHANGE.store
            return self._send(200, json.dumps(dict(sessions=store.sessions(), samples=store.recent(session)),
                                              ensure_ascii=False, separators=(",",":")))
        if path == "/api/telemetry/export":
            session = qs.get("session", [""])[0]
            fmt = qs.get("format", [""])[0]
            if not valid_id(session) or fmt not in ("csv", "jsonl"):
                return self._json({"error":"请指定有效轮次和格式"}, 400)
            rows = EXCHANGE.store.recent(session, PC_LIMIT)
            if not rows:
                return self._json({"error":"本机没有该轮记录"}, 404)
            data = exchange.export(rows, fmt).encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/csv; charset=utf-8" if fmt=="csv" else "application/x-ndjson")
            self.send_header("Content-Disposition", f'attachment; filename="scorpio-{session}.{fmt}"')
            self.send_header("Content-Length", str(len(data)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(data)
            return
        if path == "/api/race/course":
            return self._send(200, json.dumps(race.geometry(), ensure_ascii=False, separators=(",", ":")))
        if path == "/api/race/state":
            return self._json(DESK.state())
        if path == "/api/race/export":
            return self._json(DESK.export())
        if path == "/api/health":
            return self._json({"ok": True, "ts": now_iso()})
        if path == "/api/status":
            STATUS_REQUESTED.set()
            with STATE_LOCK:
                return self._json(STATE)
        if path == "/api/teleop/state":
            try:
                return self._json(teleop_state())
            except Exception as exc:
                return self._json({"ok": False, "error": str(exc)}, 503)
        if path == "/api/experiments":
            return self._json({"experiments": experiments_list()})
        if path == "/api/maps":
            return self._json({"dir": str(MAPS_DIR), "maps": map_entries()})
        if path == "/api/map_preview":
            name = (qs.get("name") or [""])[0]
            try:
                return self._send(200, map_preview(name), "image/png")
            except Exception as exc:
                return self._json({"error": str(exc)}, 404)
        if path == "/api/map_file":
            name = (qs.get("name") or [""])[0]
            kind = (qs.get("type") or ["yaml"])[0]
            try:
                data, ctype, filename = map_file(name, kind)
                self.send_response(200)
                self.send_header("Content-Type", ctype)
                self.send_header("Content-Length", str(len(data)))
                self.send_header("Content-Disposition", 'inline; filename="%s"' % filename)
                self.send_header("Cache-Control", "no-store")
                self.end_headers()
                self.wfile.write(data)
                return
            except Exception as exc:
                return self._json({"error": str(exc)}, 404)
        if path == "/api/experiment":
            run_id = (qs.get("run_id") or [""])[0]
            try:
                return self._json(experiment_detail(run_id))
            except Exception as exc:
                return self._json({"error": str(exc)}, 404)
        if path == "/api/logs":
            name = (qs.get("name") or ["watch"])[0]
            try:
                lines = int((qs.get("lines") or ["160"])[0])
            except ValueError:
                lines = 160
            job_id = (qs.get("job") or [None])[0]
            return self._json(read_log(name, lines, job_id))
        if path == "/api/jobs":
            return self._json({"jobs": job_list()})
        if path == "/api/docs/old":
            if OLD_DOC.exists():
                return self._json({"path": str(OLD_DOC), "text": OLD_DOC.read_text(encoding="utf-8", errors="replace")})
            return self._json({"path": str(OLD_DOC), "text": "旧版说明不存在。"}, 404)
        if path.startswith("/static/"):
            rel = path[len("/static/"):]
            target = (STATIC / rel).resolve()
            if not str(target).startswith(str(STATIC.resolve()) + os.sep) or not target.is_file():
                return self._send(404, "not found", "text/plain; charset=utf-8")
            ctype = {".css": "text/css", ".js": "application/javascript", ".svg": "image/svg+xml",
                     ".png": "image/png", ".html": "text/html"}.get(target.suffix, "application/octet-stream")
            return self._send(200, target.read_bytes(), ctype + "; charset=utf-8")
        if path == "/telemetry":
            return self._send(200, (STATIC/"telemetry.html").read_bytes(), "text/html; charset=utf-8")
        if path in ("/", "/index.html", "/tools", "/race"):
            target = STATIC / {"/tools":"index.html","/race":"race.html"}.get(path,"live.html")
            if target.exists():
                return self._send(200, target.read_bytes(), "text/html; charset=utf-8")
            return self._send(500, "console static files missing", "text/plain; charset=utf-8")
        return self._send(404, "not found", "text/plain; charset=utf-8")

    def do_POST(self):
        # Only local JSON requests from this console can reach the action handlers.
        host = self.headers.get("Host")
        expected = "127.0.0.1:%d" % self.server.server_port
        if (host != expected or self.headers.get("Origin") not in (None, "http://" + expected)
                or self.headers.get_content_type() != "application/json"):
            return self._json({"error": "expected local JSON request"}, 403)
        parsed = urlparse(self.path)
        if parsed.path not in ("/api/device", "/api/live", "/api/telemetry", "/api/race", "/api/action", "/api/teleop/cmd", "/api/teleop/stop", "/api/teleop/save_map"):
            return self._json({"error": "not found"}, 404)
        try:
            length = int(self.headers.get("Content-Length", "0"))
            if length <= 0 or length > (5700000 if parsed.path == "/api/live" else 65536):
                raise ValueError("bad body")
            body = self.rfile.read(length).decode("utf-8", "replace")
            payload = json.loads(body or "{}")
            if not isinstance(payload, dict):
                raise ValueError("body must be object")
            if parsed.path in ("/api/device", "/api/live"):
                if self.headers.get("Origin") != "http://" + expected:
                    return self._json({"error":"需要本机操作台来源"}, 403)
                if parsed.path == "/api/device":
                    return self._json(DEVICES.command(payload))
                return self._send(200,json.dumps(LIVE.command(payload),ensure_ascii=False,
                                                 allow_nan=False,separators=(",",":")))
            if parsed.path == "/api/telemetry":
                with DEVICES.lock:
                    if LIVE.device_busy and payload.get("action") != "stop":
                        raise ValueError("正在切换设备，请等待操作完成")
                    EXCHANGE.command(payload)
                return self._json(EXCHANGE.status(), 202)
            if parsed.path == "/api/race":
                return self._json(DESK.command(payload))
            if parsed.path == "/api/teleop/cmd":
                # An old tab can keep polling this route with active=true.
                return self._json({"error": "旧遥控接口已关闭，请前往赛道操作台接管车辆"}, 410)
            if parsed.path == "/api/teleop/stop":
                return self._json(teleop_post("/api/stop", {}))
            if parsed.path == "/api/teleop/save_map":
                return self._json(teleop_post("/api/save_map", {}))
            action = str(payload.get("action", ""))
            job = start_job(action, payload)
            return self._json({"ok": True, "job": job})
        except Exception as exc:
            return self._json({"ok": False, "error": str(exc)}, 400)


def main():
    global EXCHANGE, LIVE, DEVICES
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8091)
    ap.add_argument("--open", action="store_true")
    ap.add_argument("--no-rviz-window", action="store_true")
    args = ap.parse_args()
    if args.host != "127.0.0.1" or args.port == 8090:
        ap.error("请用回环地址，保留 8090 给现有控制台")
    # Bind/serve first; status collection can take several seconds when the
    # car is offline or an SSH probe stalls. The UI shows "collecting" until
    # the first snapshot arrives.
    with STATE_LOCK:
        STATE.update({
            "ts": now_iso(), "car": None, "candidates": [], "config": {},
            "local": {}, "ros": {"ok": False}, "web": {"ok": False},
            "rates": {}, "experiment": {}, "checks": [
                {"id": "booting", "level": "info", "title": "正在采集状态",
                 "detail": "车端探测可能需要几秒。", "action": None}
            ], "actions": ACTION_LABELS,
        })
    threading.Thread(target=status_loop, daemon=True).start()
    try:
        httpd = ThreadingHTTPServer((args.host, args.port), Handler)
    except OSError as exc:
        print("无法监听 %s:%d：%s（换端口：--port 8091）" % (args.host, args.port, exc), file=sys.stderr)
        sys.exit(1)
    settings = parse_env_file(CONFIG_FILE)
    # A log-only address must never implicitly enable the teleop endpoints.
    log_ip = (os.environ.get("SCORPIO_LOG_IP") or settings.get("SCORPIO_LOG_IP")
              or os.environ.get("SCORPIO_IP") or settings.get("SCORPIO_IP"))
    def setting(name, default=None):
        return os.environ.get(name) or settings.get(name) or default
    LIVE = live.Live(setting("SCORPIO_VIEW_IP", log_ip), SSH_KEY,
                     setting("SCORPIO_DRIVER_IP"), setting("SCORPIO_VIEW_ROS", "team"),
                     desktop=not args.no_rviz_window and setting("SCORPIO_RVIZ_WINDOW","1")!="0")
    live_thread = threading.Thread(target=LIVE.loop, daemon=True, name="race-view")
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    live_thread.start()
    EXCHANGE = exchange.Exchange(ROOT/"run"/"telemetry", log_ip, ssh_run)
    DEVICES = devices.Devices(LIVE, EXCHANGE, CONFIG_FILE)
    threading.Thread(target=EXCHANGE.loop, daemon=True, name="log-exchange").start()
    url = "http://%s:%d/" % (args.host, args.port)
    print("Scorpio console: %s" % url)
    if args.open:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        print("\nbye")
    finally:
        LIVE.shutdown.set()
        EXCHANGE.shutdown.set()
        EXCHANGE.wake.set()
        httpd.server_close()
        live_thread.join(timeout=6)


if __name__ == "__main__":
    main()
