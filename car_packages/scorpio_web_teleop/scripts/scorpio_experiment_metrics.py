#!/usr/bin/env python3
"""Car-side experiment metrics collector.

Runs on the Scorpio (ROS Noetic) while an experiment is active. Writes one JSON
object per line; no external Python packages beyond the standard library.

It is started by scorpio_experiment_agent.sh after ROS environment sourcing, so
`rostopic`, `rosnode` and the ROS master are available through the inherited
environment.
"""
import argparse
import glob
import json
import os
import re
import shutil
import signal
import subprocess
import sys
import time
import urllib.request
from datetime import datetime


def run(cmd, timeout=2.0):
    try:
        p = subprocess.run(
            cmd, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
            text=True, timeout=timeout,
        )
        return p.stdout.strip()
    except Exception:
        return ""


def as_float(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return None


def as_int(value):
    try:
        return int(float(value))
    except (TypeError, ValueError):
        return None


def read_load():
    try:
        with open("/proc/loadavg", "r") as f:
            parts = f.read().split()
        return [float(parts[0]), float(parts[1]), float(parts[2])]
    except Exception:
        return [None, None, None]


def read_mem():
    total = avail = None
    try:
        with open("/proc/meminfo", "r") as f:
            for line in f:
                if line.startswith("MemTotal:"):
                    total = int(line.split()[1]) // 1024
                elif line.startswith("MemAvailable:"):
                    avail = int(line.split()[1]) // 1024
    except Exception:
        pass
    used = (total - avail) if (total is not None and avail is not None) else None
    return total, avail, used


def read_disk():
    try:
        u = shutil.disk_usage("/")
        return round(u.free / (1024 ** 3), 2), round(u.used / u.total * 100, 1)
    except Exception:
        return None, None


def read_temp():
    values = []
    for path in glob.glob("/sys/class/thermal/thermal_zone*/temp"):
        try:
            with open(path, "r") as f:
                v = float(f.read().strip())
            if v > 1000:
                v /= 1000.0
            values.append(v)
        except Exception:
            continue
    return round(max(values), 1) if values else None


def net_counters(iface):
    try:
        with open("/proc/net/dev", "r") as f:
            for line in f:
                if ":" not in line:
                    continue
                name, data = line.split(":", 1)
                if name.strip() != iface:
                    continue
                fields = data.split()
                return int(fields[0]), int(fields[8])
    except Exception:
        pass
    return None, None


def route_iface(ip):
    out = run(["ip", "route", "get", ip], timeout=1.0)
    m = re.search(r"\bdev\s+(\S+)", out)
    return m.group(1) if m else ""


def ipv4_addrs():
    out = run(["ip", "-4", "-o", "addr", "show"], timeout=1.0)
    result = {}
    for line in out.splitlines():
        m = re.match(r"\d+:\s+(\S+)\s+inet\s+([0-9.]+)/", line)
        if m:
            result[m.group(1)] = m.group(2)
    return result


def wifi_info():
    info = {
        "wifi_iface": "wlp2s0",
        "wifi_mode": None,
        "wifi_ssid": None,
        "wifi_channel": None,
        "wifi_signal_dbm": None,
        "wifi_clients": None,
    }
    out = run(["iw", "dev", "wlp2s0", "info"], timeout=1.0)
    m = re.search(r"ssid\s+(.+)", out)
    if m:
        info["wifi_ssid"] = m.group(1).strip()
    m = re.search(r"type\s+(\S+)", out)
    if m:
        info["wifi_mode"] = m.group(1)
    m = re.search(r"channel\s+(\d+)", out)
    if m:
        info["wifi_channel"] = as_int(m.group(1))

    link = run(["iw", "dev", "wlp2s0", "link"], timeout=1.0)
    m = re.search(r"signal:\s*(-?\d+)\s*dBm", link)
    if m:
        info["wifi_signal_dbm"] = as_int(m.group(1))

    stations = run(["iw", "dev", "wlp2s0", "station", "dump"], timeout=1.0)
    if stations:
        info["wifi_clients"] = stations.count("Station ")

    # Fallback for AP mode / nmcli: active row may be empty when AP.
    nm = run(["nmcli", "-t", "-f", "IN-USE,SSID,SIGNAL", "device", "wifi", "list"], timeout=1.5)
    for line in nm.splitlines():
        if line.startswith("*:"):
            parts = line.split(":")
            if len(parts) >= 3 and not info["wifi_ssid"]:
                info["wifi_ssid"] = parts[1]
            if len(parts) >= 3 and info["wifi_signal_dbm"] is None:
                info["wifi_signal"] = as_int(parts[2])
    return info


_cpu_prev = None


def cpu_usage():
    global _cpu_prev
    try:
        with open("/proc/stat", "r") as f:
            fields = f.readline().split()[1:]
        values = [int(x) for x in fields[:8]]
        idle = values[3] + values[4]
        total = sum(values)
        if _cpu_prev is None:
            _cpu_prev = (total, idle)
            return None
        dt = total - _cpu_prev[0]
        di = idle - _cpu_prev[1]
        _cpu_prev = (total, idle)
        if dt <= 0:
            return None
        return round((1.0 - di / dt) * 100.0, 1)
    except Exception:
        return None


def ros_rate(topic):
    out = run(["timeout", "2", "rostopic", "hz", topic], timeout=3.0)
    matches = re.findall(r"average rate:\s*([0-9.]+)", out)
    return as_float(matches[-1]) if matches else None


def map_info():
    out = run(["timeout", "2", "rostopic", "echo", "-n1", "/map/info"], timeout=3.0)
    result = {}
    for key in ("width", "height"):
        m = re.search(r"\b%s:\s*(\d+)" % key, out)
        if m:
            result["map_" + key] = as_int(m.group(1))
    m = re.search(r"\bresolution:\s*([0-9.]+)", out)
    if m:
        result["map_resolution"] = as_float(m.group(1))
    return result


def ros_nodes():
    out = run(["rosnode", "list"], timeout=1.5)
    return len([x for x in out.splitlines() if x.strip().startswith("/")])


def web_state():
    result = {"web_enabled": None, "web_linear": None, "web_angular": None,
              "web_save_status": None}
    try:
        with urllib.request.urlopen("http://127.0.0.1:8180/api/state", timeout=2.0) as resp:
            data = json.loads(resp.read().decode("utf-8", "replace"))
        result.update({
            "web_enabled": data.get("enabled"),
            "web_linear": data.get("linear"),
            "web_angular": data.get("angular"),
            "web_save_status": data.get("save_status"),
        })
    except Exception:
        pass
    return result


_rosout_offset = 0
_rosout_errors = 0
_rosout_warnings = 0


def rosout_counts():
    """Incrementally count [ERROR]/[ WARN] lines in the current rosout log."""
    global _rosout_offset, _rosout_errors, _rosout_warnings
    path = os.path.expanduser("~/xsysuise_racing/run/logs/latest/rosout.log")
    if not os.path.exists(path):
        return _rosout_errors, _rosout_warnings
    try:
        size = os.path.getsize(path)
        if size < _rosout_offset:
            _rosout_offset = 0
        with open(path, "r", errors="replace") as f:
            f.seek(_rosout_offset)
            chunk = f.read()
            _rosout_offset = f.tell()
        for line in chunk.splitlines():
            if "[ERROR]" in line:
                _rosout_errors += 1
            elif "[ WARN]" in line or "[WARN]" in line:
                _rosout_warnings += 1
    except Exception:
        pass
    return _rosout_errors, _rosout_warnings


def bag_info(run_dir):
    size = 0
    for path in glob.glob(os.path.join(run_dir, "bag", "*.bag*")):
        try:
            size += os.path.getsize(path)
        except OSError:
            pass
    pid = os.path.join(run_dir, "bag.pid")
    active = False
    if os.path.exists(pid):
        try:
            with open(pid, "r") as f:
                p = int(f.read().strip())
            os.kill(p, 0)
            active = True
        except Exception:
            pass
    return round(size / (1024 ** 2), 2), active


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--run-dir", required=True)
    ap.add_argument("--interval", type=float, default=5.0)
    ap.add_argument("--stop-file", required=True)
    ap.add_argument("--hz-every", type=int, default=3)
    ap.add_argument("--map-every", type=int, default=10)
    ap.add_argument("--min-disk-gb", type=float, default=2.0)
    args = ap.parse_args()

    os.makedirs(os.path.dirname(args.out), exist_ok=True)
    prev_net = {}
    prev_time = None
    sample = 0
    disk_low = False

    while not os.path.exists(args.stop_file):
        sample += 1
        now = time.time()
        ts = datetime.now().astimezone().isoformat(timespec="seconds")
        addrs = ipv4_addrs()
        wlan = wifi_info()
        iface = route_iface("192.168.127.1") or "enp3s0"
        rx, tx = net_counters(iface)
        rx_bps = tx_bps = None
        if iface in prev_net and prev_time:
            p_rx, p_tx = prev_net[iface]
            dt = now - prev_time
            if dt > 0:
                if rx is not None and p_rx is not None:
                    rx_bps = round((rx - p_rx) / dt, 1)
                if tx is not None and p_tx is not None:
                    tx_bps = round((tx - p_tx) / dt, 1)
        if rx is not None:
            prev_net[iface] = (rx, tx)
        prev_time = now

        total, avail, used = read_mem()
        disk_free, disk_used = read_disk()
        load = read_load()
        bag_mb, bag_active = bag_info(args.run_dir)
        errors, warnings = rosout_counts()
        if disk_free is not None and disk_free < args.min_disk_gb and not disk_low:
            disk_low = True
            try:
                with open(os.path.join(args.run_dir, "DISK_LOW"), "w") as f:
                    f.write("disk_free_gb=%s\n" % disk_free)
            except Exception:
                pass
            try:
                with open(os.path.join(args.run_dir, "bag.pid"), "r") as f:
                    bag_pid = int(f.read().strip())
                os.kill(bag_pid, signal.SIGINT)
            except Exception:
                pass

        row = {
            "ts": ts,
            "sample": sample,
            "host": os.uname().nodename,
            "ips": addrs,
            "wlp_ip": addrs.get("wlp2s0"),
            "eth_ips": {k: v for k, v in addrs.items() if k.startswith("en")},
            **wlan,
            "wifi_signal": wlan.get("wifi_signal"),
            "load1": load[0],
            "load5": load[1],
            "load15": load[2],
            "cpu_pct": cpu_usage(),
            "mem_total_mb": total,
            "mem_avail_mb": avail,
            "mem_used_mb": used,
            "disk_free_gb": disk_free,
            "disk_used_pct": disk_used,
            "temp_c": read_temp(),
            "net_iface": iface,
            "net_rx_bps": rx_bps,
            "net_tx_bps": tx_bps,
            "ros_nodes": ros_nodes(),
            "rosout_errors": errors,
            "rosout_warnings": warnings,
            **web_state(),
            "bag_mb": bag_mb,
            "bag_active": bag_active,
            "disk_low": disk_low,
            "scan_hz": None,
            "odom_hz": None,
            "map_width": None,
            "map_height": None,
            "map_resolution": None,
        }

        if args.hz_every > 0 and sample % args.hz_every == 0:
            row["scan_hz"] = ros_rate("/scan")
            row["odom_hz"] = ros_rate("/odometry/filtered")
        if args.map_every > 0 and sample % args.map_every == 0:
            row.update(map_info())

        try:
            with open(args.out, "a", encoding="utf-8") as f:
                f.write(json.dumps(row, ensure_ascii=False) + "\n")
        except Exception as exc:
            print("metrics write failed: %s" % exc, file=sys.stderr)
        time.sleep(max(0.6, args.interval))


if __name__ == "__main__":
    main()
