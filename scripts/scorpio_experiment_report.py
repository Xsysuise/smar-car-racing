#!/usr/bin/env python3
"""Turn a Scorpio experiment run directory into report.md + summary.json.

Usage:
    python3 scripts/scorpio_experiment_report.py experiments/scorpio_...
    python3 scripts/scorpio_experiment_report.py --json-only <run_dir>

No third-party packages; works offline on a synced run directory.
"""
import argparse
import json
import math
import os
import re
import statistics
import sys
from datetime import datetime


def load_json(path):
    try:
        with open(path, "r", encoding="utf-8") as f:
            return json.load(f)
    except Exception:
        return {}


def load_jsonl(path):
    rows = []
    bad = 0
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue
                try:
                    rows.append(json.loads(line))
                except Exception:
                    bad += 1
    except OSError:
        pass
    return rows, bad


def parse_ts(value):
    if not value:
        return None
    try:
        return datetime.fromisoformat(str(value).replace("Z", "+00:00"))
    except Exception:
        return None


def fmt_num(value, digits=2, suffix=""):
    if value is None:
        return "—"
    if isinstance(value, float):
        if math.isnan(value) or math.isinf(value):
            return "—"
        return ("%." + str(digits) + "f%s") % (value, suffix)
    return "%s%s" % (value, suffix)


def pct(part, total):
    return (100.0 * part / total) if total else None


def percentile(values, p):
    values = sorted(v for v in values if v is not None)
    if not values:
        return None
    k = (len(values) - 1) * p
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    if lo == hi:
        return values[lo]
    return values[lo] * (hi - k) + values[hi] * (k - lo)


def stat(values):
    vals = [v for v in values if v is not None]
    if not vals:
        return {"n": 0, "min": None, "max": None, "avg": None, "p95": None}
    return {
        "n": len(vals),
        "min": min(vals),
        "max": max(vals),
        "avg": statistics.fmean(vals),
        "p95": percentile(vals, 0.95),
    }


def group_false(rows, key):
    groups = []
    start = None
    for i, row in enumerate(rows):
        bad = not bool(row.get(key))
        if bad and start is None:
            start = i
        elif not bad and start is not None:
            groups.append((start, i - 1))
            start = None
    if start is not None:
        groups.append((start, len(rows) - 1))
    return groups


def group_low(rows, key, threshold, min_count=3):
    groups = []
    start = None
    for i, row in enumerate(rows):
        value = row.get(key)
        bad = value is not None and value < threshold
        if bad and start is None:
            start = i
        elif not bad and start is not None:
            if i - start >= min_count:
                groups.append((start, i - 1))
            start = None
    if start is not None and len(rows) - start >= min_count:
        groups.append((start, len(rows) - 1))
    return groups


def group_high(rows, key, threshold):
    groups = []
    start = None
    for i, row in enumerate(rows):
        value = row.get(key)
        bad = value is not None and value > threshold
        if bad and start is None:
            start = i
        elif not bad and start is not None:
            groups.append((start, i - 1))
            start = None
    if start is not None:
        groups.append((start, len(rows) - 1))
    return groups


def window_label(rows, start, end):
    a = rows[start].get("ts", "?")
    b = rows[end].get("ts", "?")
    return "%s → %s (%d 样本)" % (a, b, end - start + 1)


def total_size(path):
    size = 0
    for root, _, files in os.walk(path):
        for name in files:
            try:
                size += os.path.getsize(os.path.join(root, name))
            except OSError:
                pass
    return size


def parse_bag_info(path):
    try:
        text = open(path, "r", encoding="utf-8", errors="replace").read()
    except OSError:
        return []
    blocks = re.split(r"^===== .* =====$", text, flags=re.M)
    out = []
    for block in blocks:
        block = block.strip()
        if not block:
            continue
        info = {}
        for key in ("duration", "size", "messages"):
            m = re.search(r"^%s:\s*(.+)$" % key, block, re.M)
            if m:
                info[key] = m.group(1).strip()
        topics = re.search(r"^topics:\s*(.+)$", block, re.M)
        if topics:
            info["topics"] = topics.group(1).strip()
        if info:
            out.append(info)
    return out


def make_report(run_dir):
    local_rows, local_bad = load_jsonl(os.path.join(run_dir, "local", "monitor.jsonl"))
    car_rows, car_bad = load_jsonl(os.path.join(run_dir, "car", "car_metrics.jsonl"))
    meta = load_json(os.path.join(run_dir, "meta.json"))
    run_id = meta.get("run_id") or os.path.basename(run_dir.rstrip("/"))
    start = parse_ts(meta.get("started_at"))
    end = parse_ts(meta.get("ended_at"))
    if not start and local_rows:
        start = parse_ts(local_rows[0].get("ts"))
    if not end and local_rows:
        end = parse_ts(local_rows[-1].get("ts"))
    duration_s = (end - start).total_seconds() if start and end else None

    ping_ok = sum(1 for r in local_rows if r.get("ping_ok"))
    ssh_ok = sum(1 for r in local_rows if r.get("ssh_ok"))
    ros_ok = sum(1 for r in local_rows if r.get("ros_master_ok"))
    web_ok = sum(1 for r in local_rows if r.get("web_ok"))
    ping_stats = stat([r.get("ping_ms") for r in local_rows if r.get("ping_ok")])
    signal_stats = stat([r.get("wifi_signal") for r in local_rows if r.get("wifi_signal") is not None])
    bitrate_stats = stat([r.get("wifi_bitrate") for r in local_rows if r.get("wifi_bitrate") is not None])
    scan_stats = stat([r.get("scan_hz") for r in car_rows])
    odom_stats = stat([r.get("odom_hz") for r in car_rows])
    temp_stats = stat([r.get("temp_c") for r in car_rows])
    load_stats = stat([r.get("load1") for r in car_rows])
    mem_used_stats = stat([r.get("mem_used_mb") for r in car_rows])
    disk_stats = stat([r.get("disk_free_gb") for r in car_rows])
    node_stats = stat([r.get("ros_nodes") for r in car_rows])
    rviz_stats = stat([r.get("rviz_procs") for r in local_rows])
    car_wifi_modes = sorted({r.get("wifi_mode") for r in car_rows if r.get("wifi_mode")})
    car_wifi_ssids = sorted({r.get("wifi_ssid") for r in car_rows if r.get("wifi_ssid")})
    car_wifi_clients = stat([r.get("wifi_clients") for r in car_rows])
    car_wifi_dbm = stat([r.get("wifi_signal_dbm") for r in car_rows])
    local_link_types = sorted({r.get("link_type") for r in local_rows if r.get("link_type")})

    anomalies = []

    def add_anomaly(kind, severity, detail):
        anomalies.append({"kind": kind, "severity": severity, "detail": detail})

    for key, label in (("ssh_ok", "ssh"), ("ros_master_ok", "ros_master"), ("web_ok", "web")):
        for a, b in group_false(local_rows, key):
            add_anomaly(label + "_gap", "error" if key != "web_ok" else "warn",
                        window_label(local_rows, a, b))

    for a, b in group_low(car_rows, "scan_hz", 1.0, min_count=2):
        add_anomaly("scan_hz_low", "warn", window_label(car_rows, a, b))
    for a, b in group_low(car_rows, "odom_hz", 1.0, min_count=2):
        add_anomaly("odom_hz_low", "warn", window_label(car_rows, a, b))
    for a, b in group_high(car_rows, "temp_c", 80.0):
        add_anomaly("temperature_high", "warn", window_label(car_rows, a, b))
    for a, b in group_low(car_rows, "disk_free_gb", 5.0, min_count=1):
        add_anomaly("disk_low", "error", window_label(car_rows, a, b))
    for a, b in group_high(car_rows, "load1", 8.0):
        add_anomaly("load_high", "warn", window_label(car_rows, a, b))
    for a, b in group_false(car_rows, "bag_active"):
        if car_rows and not meta.get("no_bag"):
            add_anomaly("bag_inactive", "warn", window_label(car_rows, a, b))

    err_first = next((r.get("rosout_errors") for r in car_rows if r.get("rosout_errors") is not None), None)
    err_last = next((r.get("rosout_errors") for r in reversed(car_rows) if r.get("rosout_errors") is not None), None)
    warn_first = next((r.get("rosout_warnings") for r in car_rows if r.get("rosout_warnings") is not None), None)
    warn_last = next((r.get("rosout_warnings") for r in reversed(car_rows) if r.get("rosout_warnings") is not None), None)
    rosout_errors = (err_last - err_first) if (err_first is not None and err_last is not None) else None
    rosout_warnings = (warn_last - warn_first) if (warn_first is not None and warn_last is not None) else None

    map_sizes = sorted({
        (r.get("map_width"), r.get("map_height"), r.get("map_resolution"))
        for r in car_rows if r.get("map_width") and r.get("map_height")
    })
    bag_info = parse_bag_info(os.path.join(run_dir, "car", "bag_info.txt"))
    screen_files = []
    screen_dir = os.path.join(run_dir, "screen")
    if os.path.isdir(screen_dir):
        for name in sorted(os.listdir(screen_dir)):
            path = os.path.join(screen_dir, name)
            if name.endswith((".webm", ".mp4")) and os.path.isfile(path):
                screen_files.append({"name": name, "mb": round(os.path.getsize(path) / 1048576, 2)})
    bag_files = []
    for root, _, files in os.walk(os.path.join(run_dir, "car", "bag")):
        for name in files:
            if name.endswith((".bag", ".bag.active")):
                path = os.path.join(root, name)
                bag_files.append({"name": name, "mb": round(os.path.getsize(path) / 1048576, 2)})

    summary = {
        "run_id": run_id,
        "name": meta.get("name"),
        "note": meta.get("note"),
        "started_at": meta.get("started_at"),
        "ended_at": meta.get("ended_at"),
        "duration_s": duration_s,
        "car_ip": meta.get("car_ip"),
        "local_ip": meta.get("local_ip"),
        "local_iface": meta.get("local_iface"),
        "topics": meta.get("topics"),
        "local_samples": len(local_rows),
        "local_bad_json": local_bad,
        "car_samples": len(car_rows),
        "car_bad_json": car_bad,
        "link": {
            "ping_ok_pct": pct(ping_ok, len(local_rows)),
            "ssh_ok_pct": pct(ssh_ok, len(local_rows)),
            "ros_master_ok_pct": pct(ros_ok, len(local_rows)),
            "web_ok_pct": pct(web_ok, len(local_rows)),
            "ping_ms": ping_stats,
            "wifi_signal": signal_stats,
            "wifi_bitrate_mbps": bitrate_stats,
            "rviz_procs": rviz_stats,
            "link_types": local_link_types,
        },
        "car_wifi": {
            "modes": car_wifi_modes,
            "ssids": car_wifi_ssids,
            "clients": car_wifi_clients,
            "signal_dbm": car_wifi_dbm,
        },
        "car": {
            "scan_hz": scan_stats,
            "odom_hz": odom_stats,
            "temp_c": temp_stats,
            "load1": load_stats,
            "mem_used_mb": mem_used_stats,
            "disk_free_gb": disk_stats,
            "ros_nodes": node_stats,
            "rosout_errors_delta": rosout_errors,
            "rosout_warnings_delta": rosout_warnings,
            "map_sizes": [
                {"width": w, "height": h, "resolution": res}
                for w, h, res in map_sizes
            ],
        },
        "bag": {
            "files": bag_files,
            "info": bag_info,
            "total_mb": round(sum(x["mb"] for x in bag_files), 2),
        },
        "screen": {
            "files": screen_files,
            "total_mb": round(sum(x["mb"] for x in screen_files), 2),
        },
        "anomalies": anomalies,
        "run_size_mb": round(total_size(run_dir) / 1048576, 2),
    }

    # Machine-readable JSON
    with open(os.path.join(run_dir, "summary.json"), "w", encoding="utf-8") as f:
        json.dump(summary, f, ensure_ascii=False, indent=2, sort_keys=True)

    lines = []
    lines.append("# Scorpio 实验报告：%s" % run_id)
    lines.append("")
    if meta.get("name"):
        lines.append("- 名称：`%s`" % meta.get("name"))
    if meta.get("note"):
        lines.append("- 备注：%s" % meta.get("note"))
    lines.append("- 开始：%s" % (meta.get("started_at") or "—"))
    lines.append("- 结束：%s" % (meta.get("ended_at") or "—"))
    lines.append("- 时长：%s" % (("%.1f s" % duration_s) if duration_s is not None else "—"))
    lines.append("- 车端：`%s`，本机：`%s`（%s）" % (
        meta.get("car_ip") or "—", meta.get("local_ip") or "—", meta.get("local_iface") or "—"))
    lines.append("- 采样：本机 %d 条，车端 %d 条" % (len(local_rows), len(car_rows)))
    lines.append("- Run 大小：%.1f MB" % summary["run_size_mb"])
    lines.append("")

    lines.append("## 1. 链路质量")
    lines.append("")
    lines.append("| 指标 | 值 |")
    lines.append("|---|---:|")
    lines.append("| ping 成功率 | %s |" % fmt_num(summary["link"]["ping_ok_pct"], 1, "%"))
    lines.append("| SSH 成功率 | %s |" % fmt_num(summary["link"]["ssh_ok_pct"], 1, "%"))
    lines.append("| ROS master 成功率 | %s |" % fmt_num(summary["link"]["ros_master_ok_pct"], 1, "%"))
    lines.append("| 网页成功率 | %s |" % fmt_num(summary["link"]["web_ok_pct"], 1, "%"))
    lines.append("| ping 平均 / P95 / 最大 | %s / %s / %s ms |" % (
        fmt_num(summary["link"]["ping_ms"]["avg"]), fmt_num(summary["link"]["ping_ms"]["p95"]),
        fmt_num(summary["link"]["ping_ms"]["max"])))
    lines.append("| WiFi 信号 平均 / 最低 | %s / %s |" % (
        fmt_num(summary["link"]["wifi_signal"]["avg"], 1), fmt_num(summary["link"]["wifi_signal"]["min"], 1)))
    lines.append("| WiFi 速率 平均 | %s MB/s |" % fmt_num(summary["link"]["wifi_bitrate_mbps"]["avg"], 1))
    lines.append("| RViz 进程 最大/平均 | %s / %s |" % (
        fmt_num(summary["link"]["rviz_procs"]["max"]), fmt_num(summary["link"]["rviz_procs"]["avg"], 1)))
    lines.append("| 本机链路类型 | %s |" % (", ".join(local_link_types) or "—"))
    lines.append("| 车端 WiFi 模式 / SSID | %s / %s |" % (
        ", ".join(car_wifi_modes) or "—", ", ".join(car_wifi_ssids) or "—"))
    lines.append("| 车端 AP 客户端数 最大 | %s |" % fmt_num(summary["car_wifi"]["clients"]["max"], 0))
    lines.append("")

    lines.append("## 2. 车端健康")
    lines.append("")
    lines.append("| 指标 | 平均 | 最小 | 最大 | 样本 |")
    lines.append("|---|---:|---:|---:|---:|")
    for label, key, suffix in (
        ("scan Hz", "scan_hz", ""), ("odom Hz", "odom_hz", ""),
        ("温度 °C", "temp_c", ""), ("load1", "load1", ""),
        ("内存使用 MB", "mem_used_mb", ""), ("磁盘剩余 GB", "disk_free_gb", ""),
        ("ROS 节点数", "ros_nodes", ""),
    ):
        s = summary["car"][key]
        lines.append("| %s | %s%s | %s%s | %s%s | %d |" % (
            label, fmt_num(s["avg"]), suffix, fmt_num(s["min"]), suffix,
            fmt_num(s["max"]), suffix, s["n"]))
    lines.append("")
    lines.append("- rosout 新增 ERROR / WARN：%s / %s" % (
        fmt_num(summary["car"]["rosout_errors_delta"], 0),
        fmt_num(summary["car"]["rosout_warnings_delta"], 0)))
    lines.append("- 地图尺寸：%s" % (
        ", ".join("%dx%d@%s" % (m["width"], m["height"], m["resolution"]) for m in summary["car"]["map_sizes"]) or "—"))
    lines.append("")

    lines.append("## 3. 数据文件")
    lines.append("")
    lines.append("- bag 总大小：%.2f MB" % summary["bag"]["total_mb"])
    for item in bag_files:
        lines.append("- `%s`：%.2f MB" % (item["name"], item["mb"]))
    for info in bag_info:
        lines.append("- bag info：%s" % ", ".join("%s=%s" % (k, v) for k, v in info.items()))
    lines.append("- 录屏总大小：%.2f MB" % summary["screen"]["total_mb"])
    for item in screen_files:
        lines.append("- 录屏 `%s`：%.2f MB" % (item["name"], item["mb"]))
    lines.append("")
    lines.append("- 本机指标：`local/monitor.jsonl`")
    lines.append("- 车端指标：`car/car_metrics.jsonl`")
    lines.append("- 车端参数：`car/params_start.yaml` / `params_end.yaml`")
    lines.append("- 车端日志：`car/ros_logs/`")
    lines.append("- 地图快照：`car/maps/`")
    lines.append("")

    lines.append("## 4. 异常时间线")
    lines.append("")
    if anomalies:
        lines.append("| 类型 | 级别 | 时间窗口 / 说明 |")
        lines.append("|---|---|---|")
        for item in anomalies:
            lines.append("| %s | %s | %s |" % (item["kind"], item["severity"], item["detail"]))
    else:
        lines.append("未检测到阈值类异常（不代表没有视觉/建图质量问题，仍需看 bag/RViz）。")
    lines.append("")

    lines.append("## 5. 复现信息")
    lines.append("")
    lines.append("- ROS master：`%s`" % (meta.get("ros_master_uri") or "—"))
    lines.append("- topics：`%s`" % " ".join(meta.get("topics") or []))
    lines.append("- 脚本哈希：`%s`" % json.dumps(meta.get("script_sha256_16") or {}, ensure_ascii=False))
    lines.append("- 命令日志：`commands.log`")
    lines.append("")
    lines.append("> 本报告由 `scripts/scorpio_experiment_report.py` 自动生成；阈值异常只是线索，建图质量需结合 bag / RViz / 地图文件判断。")
    lines.append("")

    with open(os.path.join(run_dir, "report.md"), "w", encoding="utf-8") as f:
        f.write("\n".join(lines))
    return summary


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dir")
    ap.add_argument("--json-only", action="store_true")
    args = ap.parse_args()
    summary = make_report(args.run_dir)
    if args.json_only:
        print(json.dumps(summary, ensure_ascii=False, indent=2))
    else:
        print("report: %s/report.md" % args.run_dir)
        print("summary: %s/summary.json" % args.run_dir)
        print("samples: local=%d car=%d anomalies=%d" % (
            summary["local_samples"], summary["car_samples"], len(summary["anomalies"])))


if __name__ == "__main__":
    main()
