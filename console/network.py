"""NetworkManager selection and pinned SSH identity checks for the race console."""

import csv
import fcntl
from ipaddress import IPv4Address
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import threading


HOME = Path.home()
KEY = HOME / ".ssh" / "id_ed25519_scorpio"
KNOWN = HOME / ".ssh" / "known_hosts"
SETTINGS = Path(__file__).resolve().parents[1] / "run" / "connection.env"
TYPES = {"ethernet": "wired", "802-3-ethernet": "wired",
         "wifi": "wifi", "802-11-wireless": "wifi"}
SWITCH = threading.Lock()


def _run(args, timeout=3, secret=None):
    # Never expose nmcli output or the Wi-Fi password to the job log or argv.
    try:
        result = subprocess.run(
            args, input="" if secret is None else secret + "\n", timeout=timeout,
            text=True, encoding="utf-8", errors="replace", env=dict(os.environ, LC_ALL="C.UTF-8"),
            stdout=subprocess.PIPE if secret is None else subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    return (result.stdout or "") if result.returncode == 0 else None


def _rows(fields, *args):
    raw = _run(["nmcli", "-t", "-e", "yes", "-f", fields, *args])
    if raw is None:
        raise ValueError("无法读取 NetworkManager，请检查 nmcli 服务")
    for row in csv.reader(raw.splitlines(), delimiter=":", escapechar="\\", quoting=csv.QUOTE_NONE):
        if len(row) == fields.count(",") + 1:
            yield row


def _ip(*args):
    try:
        data = json.loads(_run(["ip", "-j", "-4", *args]) or "[]")
        return data if isinstance(data, list) else []
    except ValueError:
        return []


def inspect(ip=None):
    """Read current local devices and saved profiles. No scan, association or SSH."""
    profiles, active = [], {}
    for uid, name, kind, dev in _rows("UUID,NAME,TYPE,DEVICE", "connection", "show"):
        if kind in TYPES and re.fullmatch(r"[a-fA-F0-9-]{36}", uid):
            profiles.append(dict(id=uid, name=name, type=TYPES[kind]))
            if dev:
                active[dev] = uid
    addresses = {item["ifname"]: next((a["local"] for a in item.get("addr_info", [])
                                      if a.get("family") == "inet" and a.get("local")), "")
                 for item in _ip("address", "show") if "ifname" in item}
    gateways = {r["dev"]: r["gateway"] for r in _ip("route", "show", "default")
                if "dev" in r and "gateway" in r}
    interfaces = []
    for name, kind, state in _rows("DEVICE,TYPE,STATE", "device", "status"):
        if kind in TYPES and re.fullmatch(r"[a-zA-Z0-9_][a-zA-Z0-9_.-]{0,14}", name):
            interfaces.append(dict(name=name, type=TYPES[kind], connected=state.startswith("connected"),
                                   ip=addresses.get(name, ""), profile=active.get(name, ""),
                                   gateway=gateways.get(name, "")))
    return dict(ip=ip or "", interfaces=interfaces, profiles=profiles)


def _address(value):
    try:
        addr = IPv4Address(value) if isinstance(value, str) else None
        if (addr and addr.is_private and not (addr.is_loopback or addr.is_multicast or
                addr.is_unspecified or addr.is_reserved)):
            return str(addr)
    except ValueError:
        pass
    raise ValueError("请填写车端局域网 IPv4 地址")


def _lookup(ip):
    """Distinguish a missing host from an unreadable or malformed trust store."""
    try:
        result = subprocess.run(["ssh-keygen", "-F", ip, "-f", str(KNOWN)], timeout=3,
                                capture_output=True, text=True, errors="replace")
    except (OSError, subprocess.TimeoutExpired):
        raise ValueError("无法读取 SSH 主机记录") from None
    if result.returncode == 1 and not result.stdout and not result.stderr:
        return ""
    if result.returncode or result.stderr or not result.stdout:
        raise ValueError("SSH 主机记录读取异常，请检查已信任地址")
    return result.stdout


def _pin(record):
    # Bind exactly one existing key, even for a host with multiple key types.
    keys = {}
    for row in record.splitlines():
        fields = row.split()
        if not fields or fields[0].startswith("#"):
            continue
        if (len(fields) < 3 or fields[0].startswith("@") or "*" in fields[0]
                or "?" in fields[0] or not re.fullmatch(r"[a-zA-Z0-9+/]+=*", fields[2])):
            raise ValueError("当前车端主机记录无法安全复用")
        keys.setdefault(fields[1], set()).add(fields[2])
    for kind in ("ssh-ed25519", "ecdsa-sha2-nistp256", "ssh-rsa"):
        if kind in keys:
            if len(keys[kind]) != 1:
                raise ValueError("当前车端存在冲突的主机指纹")
            return kind, next(iter(keys[kind]))
    raise ValueError("未找到当前小车已信任的主机公钥")


def _remember(target, alias, pin):
    """Append only the exact verified host key. Never replace existing entries."""
    try:
        with os.fdopen(os.open(KNOWN, os.O_RDWR | os.O_APPEND | os.O_NOFOLLOW), "ab+") as f:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
            info = os.fstat(f.fileno())
            if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or
                    info.st_mode & 0o022 or not os.path.samestat(info, KNOWN.stat())):
                raise ValueError("SSH 主机记录文件权限不安全")
            if _lookup(target) or _pin(_lookup(alias)) != pin:
                raise ValueError("SSH 主机记录已变化，拒绝覆盖")
            tail = os.pread(f.fileno(), 1, max(0, info.st_size - 1))
            line = ("" if tail in (b"", b"\n") else "\n") + f"{target} {pin[0]} {pin[1]}\n"
            f.write(line.encode("ascii"))
            f.flush()
            os.fsync(f.fileno())
    except OSError:
        raise ValueError("无法安全追加已验证的小车 SSH 主机记录") from None


def _alias_key(target, current):
    if not current or current == target:
        raise ValueError("该车端地址尚未信任，请先核对 SSH 主机指纹")
    return _pin(_lookup(current))


def _candidates(device):
    try:
        items = dict(line.split("=", 1) for line in SETTINGS.read_text().splitlines()
                     if "=" in line and not line.startswith("#"))
    except (OSError, UnicodeError):
        items = {}
    preferred = "SCORPIO_WIRED_IP" if device["type"] == "wired" else "SCORPIO_WIFI_IP"
    keys = (preferred, "SCORPIO_DRIVER_IP", "SCORPIO_VIEW_IP", "SCORPIO_IP", "SCORPIO_LOG_IP")
    values = [os.getenv(key) or items.get(key, "").strip().strip("\"'") for key in keys]
    values.append(device["gateway"])
    for value in dict.fromkeys(values):
        try:
            yield _address(value)
        except ValueError:
            continue


def _verify(device, ip, current):
    if not device["connected"] or not device["ip"]:
        raise ValueError("所选网卡没有 IPv4 连接，请检查网线或选择网络配置")
    routed = trusted = False
    for target in [ip] if ip else _candidates(device):
        routes = _ip("route", "get", target)
        if not routes or routes[0].get("dev") != device["name"]:
            continue
        routed = True
        options, pin = [], None
        if not _lookup(target):
            if not current or current == target:
                continue
            pin = _alias_key(target, current)
            algorithm = "rsa-sha2-512,rsa-sha2-256" if pin[0] == "ssh-rsa" else pin[0]
            options = ["-o", "HostKeyAlias=" + current, "-o", "HostKeyAlgorithms=" + algorithm,
                       "-o", "CheckHostIP=no"]
        trusted = True
        source = routes[0].get("prefsrc") or device["ip"]
        result = _run([
            "ssh", "-4", "-F", "/dev/null", "-b", source, "-i", str(KEY),
            "-o", "BatchMode=yes", "-o", "IdentitiesOnly=yes", "-o", "ConnectTimeout=3",
            "-o", "StrictHostKeyChecking=yes", "-o", "UpdateHostKeys=no",
            "-o", "UserKnownHostsFile=" + str(KNOWN), "-o", "GlobalKnownHostsFile=/dev/null",
            "-o", "PreferredAuthentications=publickey", *options, "scorpio@" + target,
            'test -f "$HOME/xsysuise_racing/repo/scripts/team_env.bash" && printf team-ready',
        ], timeout=5)
        if result and result.strip() == "team-ready":
            if pin:
                _remember(target, current, pin)
            return target
    if not routed:
        raise ValueError("车端地址未通过所选网卡路由，请指定该链路的车端 IP")
    if not trusted:
        raise ValueError("未找到已信任的车端地址，请先核对 SSH 主机指纹")
    raise ValueError("车端 SSH 登录或本组工作区校验失败，请核对地址和密钥")


def _device(snapshot, mode, name):
    options = [d for d in snapshot["interfaces"] if d["type"] == mode and
               (not name or d["name"] == name)]
    if not name and len(options) > 1:
        options = [d for d in options if d["connected"]]
    if len(options) != 1:
        raise ValueError("请选择匹配的本机网卡")
    return options[0]


def _activate(uid, name):
    return _run(["nmcli", "--wait", "20", "connection", "up", "uuid", uid,
                 "ifname", name], timeout=24) is not None


def connect(mode, interface, profile, ip, ssid="", password="", *, current=None, confirm=False):
    """Only call after explicit operator selection. Return the verified car IPv4."""
    if mode not in ("wired", "wifi") or not all(isinstance(v, str) for v in
            (interface, profile, ssid, password)):
        raise ValueError("无效网络选择")
    # Only the device arbiter can supply the current address, never a form field.
    current = _address(current) if confirm is True and current else None
    if ip not in (None, ""):
        ip = _address(ip)
        if not _lookup(ip):
            _alias_key(ip, current)
    if ssid or password:
        if mode != "wifi" or profile or not ssid.strip() or ssid.startswith("-"):
            raise ValueError("请选择已保存的网络或单独填写热点名称")
        if (len(ssid.encode("utf-8")) > 32 or len(password.encode("utf-8")) > 64 or
                any(ord(c) < 32 for c in ssid + password)):
            raise ValueError("热点名称或密码格式无效")
    if not SWITCH.acquire(blocking=False):
        raise ValueError("正在切换网络，请稍候")
    try:
        snapshot = inspect(ip)
        device = _device(snapshot, mode, interface)
        name, previous = device["name"], device["profile"]
        if profile and not any(p["type"] == mode and p["id"] == profile for p in snapshot["profiles"]):
            raise ValueError("所选网络配置已变化，请刷新")
        if not ssid and (not profile or (previous == profile and device["connected"])):
            return _verify(device, ip, current)
        try:
            if ssid:
                ok = _run(["nmcli", "--ask", "--wait", "20", "device", "wifi", "connect",
                           ssid, "ifname", name], timeout=24, secret=password) is not None
            else:
                ok = _activate(profile, name)
            if not ok:
                raise ValueError("网络连接失败，请检查接线、热点、密码和 NetworkManager 权限")
            device = _device(inspect(ip), mode, name)
            if profile and profile != device["profile"]:
                raise ValueError("实际激活的配置与选择不一致")
            return _verify(device, ip, current)
        except ValueError as exc:
            if previous and device["name"] == name:
                restored = _activate(previous, name)
                suffix = "已恢复原网络" if restored else "未能恢复原网络，请检查本机连接"
                raise ValueError(f"{exc}，{suffix}") from None
            raise
    finally:
        SWITCH.release()
