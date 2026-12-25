"""One private, nested X display. The container never receives the login display or its cookie."""

import os
from pathlib import Path
import secrets
import select
import shutil
import struct
import subprocess
import tempfile


class Desktop:
    def __init__(self, enabled):
        self.enabled = enabled
        self.proc = None
        self.folder = None
        self.message = ""

    def running(self):
        return self.proc is not None and self.proc.poll() is None

    def start(self):
        if not self.enabled:
            return []
        if not os.environ.get("DISPLAY") or not shutil.which("Xephyr"):
            self.message = "没有可用桌面或 Xephyr，仅网页显示"
            return []
        self.folder = tempfile.TemporaryDirectory(prefix="scorpio-rviz-")
        auth = Path(self.folder.name) / "auth"
        # Xauthority FamilyWild: the isolated display has a different hostname in Docker.
        auth.write_bytes(
            b"\xff\xff"
            + b"".join(
                struct.pack(">H", len(x)) + x
                for x in (b"", b"", b"MIT-MAGIC-COOKIE-1", secrets.token_bytes(16))
            )
        )
        auth.chmod(0o600)
        r, w = os.pipe()
        try:
            self.proc = subprocess.Popen(
                [
                    "Xephyr",
                    "-displayfd",
                    str(w),
                    "-auth",
                    str(auth),
                    "-screen",
                    "1120x720",
                    "-resizeable",
                    "-noreset",
                    "-no-host-grab",
                    "-nolisten",
                    "tcp",
                    "-title",
                    "Scorpio | RViz - Live LaserScan",
                ],
                pass_fds=(w,),
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
            )
            if not select.select([r], [], [], 4)[0]:
                raise OSError("nested display startup timeout")
            n = int(os.read(r, 16))
            sock = f"/tmp/.X11-unix/X{n}"
            if n == 98 or not Path(sock).is_socket() or not self.running():
                raise OSError("nested display unavailable")
            self.message = ""
            return [
                "-e",
                f"RACE_DISPLAY=:{n}",
                "-v",
                f"{sock}:/tmp/race.socket:ro",
                "-v",
                f"{auth}:/tmp/race.auth:ro",
            ]
        except (ValueError, OSError):
            self.message = "独立窗口启动失败，仅网页显示"
            self.close()
            return []
        finally:
            os.close(r)
            os.close(w)

    def close(self):
        if self.running():
            self.proc.terminate()
            try:
                self.proc.wait(2)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        if self.folder:
            self.folder.cleanup()
        self.proc = self.folder = None
