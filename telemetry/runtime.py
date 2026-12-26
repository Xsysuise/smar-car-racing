"""Vehicle scheduler with separate SSH leases and opt-in resident mission ownership."""

from concurrent.futures import Future, TimeoutError as ReplyTimeout
import math
import queue
import threading
import time


class VehicleLoop:
    """Single-writer controller with immediate key handling and independent supervision."""

    REPLY_TIMEOUT = 0.8
    PERIOD = 0.1
    WATCH = 0.025
    MANUAL_COMMAND = 0.28
    MANUAL_OWNER = 1.2

    def __init__(self, controls, *, autonomous=False):
        if type(autonomous) is not bool:
            raise ValueError("常驻自主模式需要显式布尔值")
        if autonomous and (not controls.enabled or controls.shared or not controls.gate):
            raise ValueError("常驻自主模式仅允许本组独占控制器")
        self.controls = controls
        self.autonomous = controls.autonomous = autonomous
        self.grant = None
        self.seen = set()
        self.epoch = self.processing = 0
        self.revoked_at = -math.inf
        self.last_poll = self.last_watch = -math.inf
        self.guard = threading.Lock()
        if autonomous:
            controls.drive.authorized = self.manual_allowed
        self.run = controls.reader.run
        self.run.resident = autonomous
        self.run.background = True
        self.run.authorized = self.authorized
        self.closed = threading.Event()
        # One outstanding command per connection. Never build a queue of keypresses.
        self.inbox = queue.Queue(maxsize=1)
        self.latest = None
        self.worker = threading.Thread(target=self.loop, name="race-control", daemon=True)
        self.monitor = threading.Thread(target=self.watch, name="race-guard", daemon=True)

    def start(self):
        self.last_poll = self.last_watch = time.monotonic()
        self.monitor.start()
        self.worker.start()

    def manual_allowed(self):
        # A publisher can take time to connect. Check again at the write itself.
        now = time.monotonic()
        return bool(
            not self.closed.is_set() and self.processing == self.epoch and not self.run.busy
            and now >= getattr(self.controls.reader, "conflict_until", 0)
            and 0 <= now - self.controls.last < self.MANUAL_COMMAND
            and 0 <= now - self.last_watch < 0.22
            and self.controls.manual_fresh(now)
        )

    def authorized(self, key):
        if self.autonomous:
            # A resident run is bound to the one-shot grant and both local
            # control threads. The operator's SSH session is not a heartbeat.
            now = time.monotonic()
            return bool(
                key and self.grant == (key, self.epoch)
                and not self.closed.is_set() and not self.run.revoked
                and 0 <= now - self.last_poll < 0.45
                and 0 <= now - self.last_watch < 0.22
            )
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

    def interrupt(self, reason=""):
        """Invalidate pending writes before waiting on any worker or ROS RPC."""
        with self.guard:
            self.grant = None
            self.epoch += 1
            self.revoked_at = time.monotonic()
            self.latest = None
            self.run.revoked = True
            self.controls.interrupted = True
        # The independent guard cancels only this run's action handle. Avoid
        # waiting on the FSM lock here, especially during a planner RPC.
        if self.controls.gate:
            self.controls.gate.watchdog()
        moving = self.controls.drive.active
        self.controls.drive.update()
        if reason and moving:
            self.controls.manual_fault(reason)

    def exchange(self, cmd, received=None):
        """One reply per packet. A busy mailbox cannot queue a second launch."""
        if self.closed.is_set():
            raise RuntimeError("车端控制循环已停止")
        received = time.monotonic() if received is None else received
        if not isinstance(cmd, dict) or type(received) not in (int, float) or not math.isfinite(received):
            raise ValueError("车端指令或接收时间无效")
        cmd = dict(cmd)
        for field in ("mission", "change_dwell"):
            if isinstance(cmd.get(field), dict):
                cmd[field] = dict(cmd[field])
        if self.autonomous and (cmd.get("interrupt") is True or (
            cmd.get("manual") is True and (self.run.busy or self.grant is not None)
        )):
            self.interrupt()
        reply = Future()
        expires = time.monotonic() + self.REPLY_TIMEOUT
        with self.guard:
            if not self.autonomous:
                self.latest = (received, cmd)
            try:
                self.inbox.put_nowait((received, cmd, reply, self.epoch, expires))
            except queue.Full as exc:
                raise RuntimeError("车端控制队列忙，未接受指令") from exc
        try:
            result = reply.result(timeout=max(0., expires - time.monotonic()))
        except ReplyTimeout as exc:
            # Cancel atomically against worker admission. A missing observer
            # reply is not loss of the resident controller's local heartbeat.
            if not reply.cancel() and not reply.done():
                self.request_failed(cmd, "控制请求执行超时")
            raise RuntimeError("车端请求回执超时") from exc
        if isinstance(result, Exception):
            raise result
        return result

    def request_failed(self, cmd, reason):
        # Read-only polls of an active resident mission must not revoke it.
        # An in-flight write may have partially applied; invalidate it first.
        if self.autonomous and self.run.busy and cmd == {"manual": False, "key": ""}:
            return
        self.interrupt(reason)

    def display(self):
        """Read live display data without queueing a control packet or touching a lease."""
        if not self.autonomous or self.closed.is_set():
            raise RuntimeError("车端观测已停止")
        return self.controls.reader.snapshot(manual=True)

    def resident_step(self, cmd, received, epoch):
        """The only admission path for an independent single-run grant."""
        c, run = self.controls, self.run
        self.processing = epoch
        if cmd.get("interrupt") is True:
            c.release()
            c.interrupted = True
            if run.busy:
                c.poll()
            return c.observe("已撤销控制授权，请核实停车")

        request = cmd.get("mission")
        fresh = (
            epoch == self.epoch and received > self.revoked_at
            and 0 <= time.monotonic() - received < 0.28
        )
        idle = cmd.get("manual") is False and cmd.get("key") == ""
        if "mission" in cmd:
            key = request.get("id") if isinstance(request, dict) else None
            if not (
                idle and set(cmd) == {"manual", "key", "mission"}
                and isinstance(key, str) and key.strip() == key and 0 < len(key) <= 128
                and (set(request) == {"id", "bay", "launch"} or
                     (set(request) == {"id", "bay", "launch", "trial"} and request["trial"] is True))
                and request.get("bay") in ("A", "B") and request.get("launch") is True
            ):
                return c.observe("拒绝启动，需完整的一次性确认")
            if key in self.seen:
                return c.observe("拒绝重复启动同一任务")
            self.seen.add(key)
            if run.busy or run.unconfirmed or not fresh:
                return c.observe("拒绝启动，任务未结束、停车未确认或指令过期")
            # Never resurrect a grant revoked while this packet was queued.
            with self.guard:
                current = epoch == self.epoch
                if current:
                    self.grant = (key, epoch)
                    run.revoked = False
            if not current:
                return c.observe("拒绝启动，授权已撤销")
            frame = c.step(cmd, received)
            if not run.busy:
                self.grant = None
                frame["intervention"] = "拒绝启动，车端预检未通过"
            else:
                frame["intervention"] = "已接受本轮自主任务"
            return frame

        if "trial_continue" in cmd:
            # A reconnected operator can confirm this exact run and checkpoint.
            # Run.continue_trial validates the paused state and consumes one click.
            if not (fresh and idle and set(cmd) - {"hold_id"} == {"manual", "key", "trial_continue", "run_id"}
                    and ("hold_id" not in cmd or (type(cmd["hold_id"]) is int and cmd["hold_id"] > 0))
                    and self.authorized(cmd["run_id"])):
                return c.observe("拒绝继续，分段测试授权已失效")
            if "hold_id" in cmd:
                return c.observe(run.continue_trial(cmd["run_id"], cmd["trial_continue"], cmd["hold_id"]))
            return c.observe(run.continue_trial(cmd["run_id"], cmd["trial_continue"]))

        if "change_dwell" in cmd:
            if not (fresh and idle and set(cmd) == {"manual", "key", "change_dwell", "run_id"}):
                return c.observe("拒绝调整停车时长，指令过期或格式无效")
            return c.observe(run.change_dwell(cmd["run_id"], cmd["change_dwell"]))

        if "change_bay" in cmd:
            if not (fresh and idle and set(cmd) == {"manual", "key", "change_bay", "run_id"}):
                return c.observe("拒绝换库，指令过期或格式无效")
            changed, note = run.change_bay(cmd["run_id"], cmd["change_bay"])
            if changed:
                c.request = dict(c.request, bay=cmd["change_bay"])
            return c.observe(note)

        if run.busy:
            if cmd.get("manual") is True:
                # A launch ahead of us may have become active after enqueue.
                if not run.revoked:
                    self.interrupt()
                c.interrupted = True
                c.poll()
                return c.observe("已请求接管，等待自动任务停稳")
            return c.observe()
        if (cmd.get("manual") is True and c.armed and not c.interrupted
                and epoch == self.epoch and received > self.revoked_at
                and 0 <= time.monotonic() - c.last < self.MANUAL_OWNER
                and (cmd.get("_pause") or not fresh or
                     (cmd.get("key") and (c.drive.paused or received - c.last >= self.MANUAL_COMMAND)))):
            # Preserve only the operator's claim. Do not extend either timer
            # with rejected motion, even if a browser keeps sending a held key.
            return c.pause_manual(cmd.get("_pauseReason", "手动输入已超时"))
        if cmd.get("manual") is True and (
            cmd.get("_pause") or not fresh or "key" not in cmd or not isinstance(cmd["key"], str)
        ):
            c.release()
            c.interrupted = True
            return c.observe("拒绝手动指令，请松键并重新接管")
        # Idle may release an existing manual publisher but never drives an
        # active mission. A held key alone cannot acknowledge a failed stop.
        frame = c.step(cmd if cmd.get("manual") is True else {}, received)
        if not frame.get("manualPaused"):
            frame["intervention"] = ""
        return frame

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
                    received, cmd, reply, epoch, expires = packet
                    if reply.set_running_or_notify_cancel():
                        if time.monotonic() >= expires:
                            reply.set_result(RuntimeError("车端排队请求过期"))
                        else:
                            try:
                                frame = (self.resident_step(cmd, received, epoch) if self.autonomous
                                         else self.controls.step(cmd, received))
                            except Exception as exc:
                                self.request_failed(cmd, "控制请求处理失败")
                                reply.set_result(exc)
                            else:
                                reply.set_result(frame)
                if time.monotonic() >= due and not self.closed.is_set():
                    self.controls.poll()
                    self.last_poll = time.monotonic()
                    if self.autonomous and not self.run.busy:
                        self.grant = None
                    # Keep a stable cadence while skipping missed periods.
                    due += self.PERIOD
                    if due <= time.monotonic():
                        due = time.monotonic() + self.PERIOD
                self.controls.flush_stops()
        finally:
            self.closed.set()
            # Stop both output paths before an RPC to restore planner settings.
            try:
                if self.controls.gate:
                    self.controls.gate.close()
                self.controls.release()
                self.controls.flush_stops()
            finally:
                self.run.close()

    def watch(self):
        try:
            while not self.closed.wait(self.WATCH):
                if self.controls.gate:
                    self.controls.gate.watchdog()
                self.run.watchdog()
                self.controls.drive.watchdog()
                self.last_watch = time.monotonic()
        finally:
            # No control worker is allowed to outlive a failed supervisor.
            self.closed.set()
            if self.autonomous:
                self.interrupt()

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
