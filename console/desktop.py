"""Native NVIDIA GLX only. Use the current user's local X socket, never xhost."""

import os
import re
import socket
from pathlib import Path


def graphics_args(visible):
    display = os.environ.get("DISPLAY", "")
    match = re.fullmatch(r":(\d+)(?:\.\d+)?", display)
    authority = Path(os.environ.get("XAUTHORITY") or Path.home() / ".Xauthority")
    if not match or not authority.is_file():
        raise OSError("需要本机 X11 会话和 Xauthority")
    sock = "/tmp/.X11-unix/X" + match.group(1)
    if not Path(sock).is_socket():
        raise OSError("找不到 X11 显示套接字")
    args = [
        "--gpus",
        "device=0",
        "-e",
        "NVIDIA_DRIVER_CAPABILITIES=graphics,display,utility,compute",
        "-e",
        "DISPLAY=" + display,
        "-e",
        "XAUTHLOCALHOSTNAME=" + socket.gethostname(),
        "-e",
        "XAUTHORITY=/tmp/auth",
        "-v",
        f"{sock}:{sock}:ro",
        "-v",
        f"{authority}:/tmp/auth:ro",
    ]
    if visible:
        args += ["-e", "RACE_WINDOW=1"]
    return args
