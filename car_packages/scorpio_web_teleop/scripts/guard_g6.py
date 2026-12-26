#!/usr/bin/env python3
"""Launch prefix for this team's G6 driver. Never open the serial device here."""

import os
import stat
import sys
from pathlib import Path


def check(master, device, proc=Path("/proc")):
    # roslaunch may append the root path when exporting the master's URI.
    if master not in ("http://127.0.0.1:11321", "http://127.0.0.1:11321/"):
        raise RuntimeError("G6 只允许在本组 ROS 11321 启动")
    info = device.stat()
    if not stat.S_ISCHR(info.st_mode):
        raise RuntimeError("G6 设备不是串口字符设备")
    for link in proc.glob("[0-9]*/fd/*"):
        try:
            target = link.stat()
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
        if stat.S_ISCHR(target.st_mode) and target.st_rdev == info.st_rdev:
            raise RuntimeError(
                f"G6 串口已被 PID {link.parent.parent.name} 占用，请先交接"
            )


if __name__ == "__main__":
    try:
        check(os.environ.get("ROS_MASTER_URI"), Path("/dev/ydlidar"))
        os.execv(sys.argv[1], sys.argv[1:])
    except (OSError, RuntimeError) as exc:
        sys.exit(str(exc))
