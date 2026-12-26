"""Vehicle-side scheduler. The SSH stream transports heartbeats, never a clock."""

import queue
import threading
import time


class VehicleLoop:
    """Single-writer controller with immediate key handling and independent supervision."""

    PERIOD = 0.1
    WATCH = 0.025

    def __init__(self, controls):
        self.controls = controls
        self.run = controls.reader.run
        self.run.background = True
        self.run.authorized = self.authorized
        self.closed = threading.Event()
        # One outstanding command per connection. Never build a queue of keypresses.
        self.inbox = queue.Queue(maxsize=1)
        self.latest = None
        self.worker = threading.Thread(target=self.loop, name="race-control", daemon=True)
        self.monitor = threading.Thread(target=self.watch, name="race-guard", daemon=True)

    def start(self):
        self.monitor.start()
        self.worker.start()

    def authorized(self, key):
        packet = self.latest
        if not packet or self.closed.is_set():
            return False
        received, cmd = packet
        request = cmd.get("mission")
        return bool(
            isinstance(request, dict)
            and request.get("id") == key
            and cmd.get("manual") is False
            and cmd.get("ackStop") is None
            and 0 <= time.monotonic() - received < 0.45
        )

    def exchange(self, cmd, received=None):
        """Only the SSH thread calls this. Output backpressure cannot stall polling."""
        if self.closed.is_set():
            raise RuntimeError("车端控制循环已停止")
        received = time.monotonic() if received is None else received
        self.latest = (received, cmd)
        reply = queue.Queue(maxsize=1)
        self.inbox.put_nowait((received, cmd, reply))
        try:
            result = reply.get(timeout=0.8)
        except queue.Empty as exc:
            self.closed.set()
            raise RuntimeError("车端控制循环超时") from exc
        if isinstance(result, Exception):
            raise result
        return result

    def loop(self):
        due = time.monotonic() + self.PERIOD
        try:
            while not self.closed.is_set():
                try:
                    packet = self.inbox.get(timeout=max(0.0, due - time.monotonic()))
                except queue.Empty:
                    packet = None
                if self.closed.is_set():
                    break
                if packet is not None:
                    received, cmd, reply = packet
                    try:
                        reply.put_nowait(self.controls.step(cmd, received))
                    except Exception as exc:
                        reply.put_nowait(exc)
                        return
                if time.monotonic() >= due and not self.closed.is_set():
                    self.controls.poll()
                    # Keep a stable cadence while skipping missed periods.
                    due += self.PERIOD
                    if due <= time.monotonic():
                        due = time.monotonic() + self.PERIOD
        finally:
            self.closed.set()
            # Stop both output paths before an RPC to restore planner settings.
            try:
                if self.controls.gate:
                    self.controls.gate.close()
                self.controls.release()
            finally:
                self.run.close()

    def watch(self):
        try:
            while not self.closed.wait(self.WATCH):
                if self.controls.gate:
                    self.controls.gate.watchdog()
                self.run.watchdog()
                self.controls.drive.watchdog()
        finally:
            # No control worker is allowed to outlive a failed supervisor.
            self.closed.set()

    def close(self):
        self.closed.set()
        if self.controls.gate:
            self.controls.gate.watchdog()
        self.run.watchdog()
        try:
            self.inbox.put_nowait(None)
        except queue.Full:
            pass
        self.worker.join(timeout=0.6)
        self.monitor.join(timeout=0.25)
        if self.worker.is_alive():
            # The control thread may be in a slow graph RPC. Revoke any active
            # manual lease before returning to the SSH shutdown path.
            self.controls.drive.update()
