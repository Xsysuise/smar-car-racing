import threading
import unittest
from unittest.mock import Mock

from telemetry.runtime import VehicleLoop


IDLE = {"manual": False, "key": ""}


class RequestTests(unittest.TestCase):
    def setUp(self):
        c = Mock(enabled=True, shared=False)
        c.reader.run.busy = True
        c.reader.run.revoked = False
        c.drive.active = False
        self.loop = VehicleLoop(c, autonomous=True)
        self.loop.grant = ("run", 0)
        self.loop.REPLY_TIMEOUT = .05
        self.c = c

    def test_queued_write_expires_without_late_execution(self):
        cmd = dict(IDLE, run_id="run", change_bay="B")
        with self.assertRaisesRegex(RuntimeError, "超时"):
            self.loop.exchange(cmd)
        self.loop.start()
        self.addCleanup(self.loop.close)
        self.assertTrue(self.loop.inbox.empty() or self.wait_drained())
        self.c.reader.run.change_bay.assert_not_called()
        self.assertTrue(self.loop.authorized("run"))

    def wait_drained(self):
        for _ in range(30):
            if self.loop.inbox.empty():
                return True
            threading.Event().wait(.005)
        return False

    def test_observer_error_and_timeout_leave_worker_and_grant_alive(self):
        resume = threading.Event()
        self.c.observe.side_effect = [ValueError("bad frame")]
        self.loop.start()
        self.addCleanup(self.loop.close)
        self.addCleanup(resume.set)
        with self.assertRaisesRegex(ValueError, "bad frame"):
            self.loop.exchange(IDLE)
        self.c.observe.side_effect = lambda: resume.wait(.2)
        with self.assertRaisesRegex(RuntimeError, "超时"):
            self.loop.exchange(IDLE)
        resume.set()
        self.c.observe.side_effect = None
        self.c.observe.return_value = {"ok": True}
        self.assertEqual(self.loop.exchange(IDLE), {"ok": True})
        self.assertTrue(self.loop.authorized("run"))

    def test_failed_write_revokes_but_does_not_kill_worker(self):
        self.c.reader.run.change_bay.side_effect = ValueError("write failed")
        self.loop.start()
        self.addCleanup(self.loop.close)
        with self.assertRaisesRegex(ValueError, "write failed"):
            self.loop.exchange(dict(IDLE, run_id="run", change_bay="B"))
        self.assertFalse(self.loop.authorized("run"))
        self.c.drive.update.assert_called_once()
        self.c.observe.return_value = {}
        self.assertEqual(self.loop.exchange(IDLE), {})
