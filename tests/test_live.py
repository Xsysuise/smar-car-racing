"""Offline contract tests. No real ROS, Docker, SSH or movement."""

from io import BytesIO
from math import cos, pi, sin
from pathlib import Path
from threading import Event
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from competition.course import START, Pose, traces
from competition.observer import Observer, from_start, projection
from console.live import Live
from console.renderer import Picture, Renderer
from telemetry.view import Manual, ready, stamp_age


def sample(**extra):
    return dict(
        {
            "scan": {"mount": [-0.04, 0, 0], "mm": [1000], "seq": 12},
            "scan_age": 0.1,
            "odom_age": 0.1,
            "odom": [4, 5, pi / 2],
            "v": 0.0,
            "w": 0.0,
            "mapped": None,
            "grid": None,
            "method": None,
            "bridge": True,
            "conflict": False,
            "connected": False,
        },
        **extra,
    )


class ObserverTests(TestCase):
    def test_no_implicit_alignment(self):
        t = Observer("official")
        for f in [
            sample(),
            sample(grid="other", mapped=[1, 2, 3]),
            sample(grid="official"),
        ]:
            s = t.update(f, 1)
            self.assertIsNone(s["pose"])
            self.assertIsNone(s["index"])
        for f in [
            sample(grid="other"),
            sample(v=0.1),
            sample(w=0.2),
            sample(odom=None),
        ]:
            with self.assertRaises(ValueError):
                t.align(f)
        with self.assertRaises(ValueError):
            Observer(None).align(sample())

    def test_known_pose(self):
        t = Observer("official")
        message = sample(
            grid="official", mapped=[START.x, START.y, START.yaw], method="TF"
        )
        self.assertIsNone(t.update(message, 1)["index"])
        self.assertEqual(t.update(message, 1.4)["index"], 0)
        self.assertIsNone(t.update(sample(grid="official"), 1.5)["pose"])
        self.assertIsNone(t.update(sample(grid="other"), 1.6)["pose"])

    def test_rotated_alignment(self):
        p = from_start(Pose(0, 0, pi / 2), Pose(0, 1, pi / 2))
        self.assertAlmostEqual(p.x, START.x + cos(START.yaw))
        self.assertAlmostEqual(p.y, START.y + sin(START.yaw))
        self.assertAlmostEqual(p.yaw, START.yaw)
        self.assertEqual(projection(START, [p]), [[-0.0, 1.0]])
        t = Observer("hash")
        t.align(sample())
        self.assertEqual(t.update(sample(), 1)["source"], "DR")
        self.assertIsNone(t.update(sample(odom=[10, 0, 0]), 1.1)["pose"])
        self.assertIsNone(t.update(sample(), 1.2)["pose"])

    def test_lost_odometry_cannot_reuse_alignment(self):
        t = Observer("hash")
        t.align(sample())
        self.assertIsNotNone(t.update(sample(), 1)["pose"])
        self.assertIsNone(t.update(sample(odom=None), 1.1)["pose"])
        self.assertIsNone(t.update(sample(), 1.2)["pose"])

    def test_estimation_overlaps_both_bays(self):
        for bay in "AB":
            t = Observer("map", bay)
            now = 0.0
            for i, path in enumerate(traces(bay)):
                for p in path[::2]:
                    now += 0.12
                    current = t.classify(p, t.legs[i].speed, now)
                self.assertEqual(current, i)
            self.assertIsNone(t.classify(Pose(90, 90, 0), 0, now + 0.3))


class ControlTests(TestCase):
    def setUp(self):
        self.now = 10.0
        with patch("console.live.reference", return_value=("official", [])):
            self.app = Live(
                "127.0.0.1", "mock", "127.0.0.1", "shared", lambda: self.now
            )
        self.app.renderer.source = "shared"
        self.app.renderer.picture = self.picture()
        self.app.accept(sample(), self.now)

    def picture(self, lag=0.0, seq=1):
        return Picture(
            seq, b"sample", self.now - lag, "shared", "map", 65, self.now - lag - 0.1
        )

    def send(self, action, **extra):
        return self.app.command(
            dict(action=action, revision=self.app.revision, **extra)
        )

    def arm(self):
        return self.send("arm", confirm="shared", handover=True)["token"]

    def test_passive(self):
        self.assertFalse(self.send("watch")["armed"])
        self.assertEqual(self.app.control(self.now), dict(manual=False, key=""))
        with self.assertRaises(ValueError):
            self.send("arm", confirm="team")
        self.app.manual = False
        with self.assertRaises(ValueError):
            self.arm()
        self.app.manual = True
        for f in (
            sample(conflict=True),
            sample(odom_age=0.55),
            sample(bridge=False),
            sample(v=0.1),
            sample(odom=None),
            sample(w=float("nan")),
        ):
            self.app.accept(f, self.now)
            with self.assertRaises(ValueError):
                self.arm()

    def test_token_sequence_timeout_and_old_browser(self):
        token = self.arm()
        self.assertFalse(self.app.control(self.now)["key"])
        with self.assertRaises(ValueError):
            self.arm()
        self.app.accept(sample(connected=True), self.now)

        def drive(key, n):
            return self.send("drive", token=token, key=key, frame=self.app.count, n=n)

        drive("wa", 1)
        self.assertEqual(self.app.control(self.now)["key"], "wa")
        drive("", 3)
        with self.assertRaises(ValueError):
            drive("s", 2)
        self.assertFalse(self.app.control(self.now)["key"])
        drive("w", 4)
        self.now += 0.25
        self.assertFalse(self.app.control(self.now)["manual"])
        with self.assertRaises(ValueError):
            drive("w", 5)

    def test_stop_and_disconnect(self):
        self.arm()
        self.send("stop")
        self.assertFalse(self.app.state()["armed"])
        self.arm()
        self.now += 1
        s = self.app.state()
        self.assertFalse(s["armed"])
        self.assertIsNone(s["sample"])
        self.assertIsNone(s["location"])

    def test_manual_channel_discards_stale_motion_without_dropping_owner(self):
        token = self.arm()
        self.app.accept(sample(connected=True), self.now)
        def key(n, value):
            return self.send("drive", token=token, key=value, frame=self.app.count, n=n)
        with patch.object(self.app, "state", side_effect=AssertionError("no map on manual channel")):
            self.assertTrue(self.send("manual_status", token=token)["owned"])
        self.assertTrue(key(1, "w")["ok"])
        self.now += .31
        self.assertTrue(self.send("manual_status", token=token)["paused"])
        self.assertEqual(self.app.control(self.now)["key"], "")
        self.app.accept(sample(connected=True), self.now)
        self.assertFalse(key(2, "w")["ok"])
        self.assertTrue(key(3, "")["paused"])
        self.assertFalse(key(4, "w")["ok"])
        self.assertEqual(self.app.outgoing(self.now)["key"], "")
        self.app.accept(sample(connected=True), self.now, neutral=True)
        self.assertFalse(key(5, "")["paused"])
        self.assertTrue(key(6, "s")["ok"])
        self.assertEqual(self.app.control(self.now)["key"], "s")
        self.app.accept(sample(connected=True, conflict=True), self.now)
        self.assertFalse(self.send("manual_status", token=token)["owned"])

    def test_manual_receipt_uses_age_and_session_instead_of_frame_count(self):
        token = self.arm()
        self.app.accept(sample(connected=True), self.now)
        first = self.send("manual_status", token=token)["frame"]
        for _ in range(5):
            self.now += .04
            self.app.accept(sample(connected=True), self.now)
        self.assertTrue(self.send("drive", token=token, n=1, key="w", frame=first)["ok"])
        self.now += .06
        self.app.accept(sample(connected=True), self.now)
        with self.assertLogs("console.live", level="WARNING") as output:
            self.assertFalse(self.send("drive", token=token, n=2, key="w", frame=first)["ok"])
        self.assertIn("按键引用的回执", output.output[0])
        self.assertNotIn(token, output.output[0])
        self.assertIn("回执", self.send("manual_status", token=token)["pauseReason"])
        self.assertEqual(self.send("manual_status", token="other")["pauseReason"], "")
        self.assertEqual(self.app.outgoing(self.now)["key"], "")
        last = self.app.count
        self.send("disarm", token=token)
        token = self.arm()
        self.app.accept(sample(connected=True), self.now)
        self.assertFalse(self.app.valid_manual_frame(last, self.now))
        self.assertFalse(self.app.valid_manual_frame(last + 2, self.now))
        self.assertTrue(self.app.valid_manual_frame(last + 1, self.now))

    def test_manual_status_cannot_renew_disconnected_car(self):
        token = self.arm()
        self.app.accept(sample(connected=True), self.now)
        self.assertTrue(self.send("manual_status", token=token)["owned"])
        self.now += .35
        self.assertTrue(self.send("manual_status", token=token)["paused"])
        self.now += 1
        self.assertFalse(self.send("manual_status", token=token)["owned"])

    def test_frame_and_source(self):
        self.assertEqual(self.app.state()["image"], 1)
        self.send("profile", profile="team")
        self.assertIsNone(self.app.state()["image"])
        with self.assertRaises(ValueError):
            self.app.command(dict(action="arm", revision=0, confirm="shared"))
        self.assertFalse(ready(sample(scan_age=0.85)))
        self.assertFalse(ready(sample(conflict=True)))
        self.assertGreater(stamp_age(12, 10), 1)

    def test_display_keeps_scan_without_renewing_motion(self):
        self.arm()
        self.app.renderer.picture = self.picture(0.1)
        self.now += 0.95
        self.app.accept(sample(scan=None, scan_age=1.05), self.now)
        s = self.app.state()
        self.assertEqual(s["display"]["status"], "delayed")
        self.assertEqual(s["display"]["scan"]["mm"], [1000])
        self.assertEqual(s["display"]["age"], 1.05)
        self.assertEqual(s["image"], 1)
        self.assertIsNone(s["sample"]["scan"])
        self.assertFalse(s["armed"])
        self.arm()  # Fresh odometry allows a new claim even during a lidar gap.
        self.now += 1.4
        self.assertEqual(self.app.state()["display"]["status"], "lost")
        self.now += 11
        self.assertIsNone(self.app.state()["display"])
        self.assertIsNone(self.app.state()["image"])

    def test_late_scan_only_blocks_automation(self):
        f = sample(scan_age=1.15)
        f["scan"].update(seq=13, mm=[1300])
        self.app.accept(f, self.now)
        self.assertFalse(ready(f))
        self.assertEqual(self.app.state()["display"]["scan"]["mm"], [1300])
        self.arm()
        self.now += 0.2
        f = sample()
        f["scan"]["seq"] = 14
        self.app.accept(f, self.now)
        self.assertEqual(self.app.state()["display"]["status"], "live")
        self.assertTrue(self.app.state()["armed"])

    def test_cached_images_tolerate_race_but_never_mix_profiles(self):
        r = self.app.renderer
        for i in range(1, r.recent.maxlen + 2):
            r.recent.append(self.picture(seq=i))
        self.assertIsNone(r.jpeg("1", "shared"))
        self.assertEqual(r.jpeg("6", "shared"), b"sample")
        self.assertIsNone(r.jpeg("6", "team"))
        self.app.reset(keep_view=True)
        self.assertEqual(self.app.state()["display"]["status"], "lost")
        self.send("profile", profile="team")
        self.assertIsNone(self.app.state()["display"])

    def test_desktop_or_browser_keeps_one_observer_running(self):
        self.assertFalse(self.app.active())
        with patch.object(self.app.renderer, "visible", True):
            self.assertTrue(self.app.active())
            self.assertFalse(self.app.control(self.now)["manual"])
        self.send("watch")
        self.assertTrue(self.app.active())
        self.now += 13
        self.assertFalse(self.app.active())

    def test_forward_reverse_steering(self):
        sent = []
        d = Manual(lambda v, w: sent.append((v, w)))
        for key in ["wa", "wd", "sa", "sd"]:
            d.update(key, True)
        self.assertEqual(sent, [(0.1, 0.24), (0.1, -0.24), (-0.1, -0.24), (-0.1, 0.24)])

    def test_manual_survives_missing_rviz_lidar_and_new_pose(self):
        self.app.renderer.picture = None
        self.app.accept(sample(scan=None, scan_age=99), self.now)
        token = self.arm()
        self.app.accept(sample(connected=True, scan=None, scan_age=99), self.now)
        self.send("drive", token=token, n=1, key="w", frame=self.app.count)
        for attempt in (1, 2):
            self.now += 0.09
            self.app.renderer.picture = self.picture(seq=24)._replace(
                scanned=self.now - 3, meta=dict(id=0, attempt=attempt)
            )
            self.app.accept(sample(connected=True, scan=None, scan_age=99), self.now)
            self.assertEqual(self.app.control(self.now)["key"], "w")
        self.assertEqual(self.app.state()["image"], 24)
        self.assertEqual(self.app.state()["scanAge"], 3)
        self.app.accept(sample(connected=True, odom_age=1), self.now)
        self.assertFalse(self.app.state()["armed"])

    def test_owner_only_renews_idle_not_motion(self):
        token = self.arm()
        for _ in range(80):
            self.now += 0.2
            self.app.accept(sample(connected=True), self.now)
            self.assertTrue(self.send("watch", token=token)["owned"])
        self.send("drive", token=token, key="wa", frame=self.app.count, n=1)
        self.now += 0.25
        self.app.accept(sample(connected=True), self.now)
        self.assertFalse(self.send("watch", token=token)["owned"])
        self.assertFalse(self.app.control(self.now)["key"])
        self.arm()
        for _ in range(76):
            self.now += 0.2
            self.app.accept(sample(connected=True), self.now)
            self.assertFalse(self.send("watch", token=token)["owned"])
        self.assertFalse(self.app.state()["armed"])

    def test_idle_disconnect_and_other_pages(self):
        old = self.arm()
        self.app.accept(sample(connected=True), self.now)
        self.app.accept(sample(), self.now)
        self.assertFalse(self.app.state()["armed"])
        token = self.arm()
        self.app.accept(sample(connected=True), self.now, current_session=False)
        self.assertFalse(self.send("watch", token=token)["sample"]["connected"])
        self.send("disarm", token=old)
        self.app.accept(sample(connected=True), self.now)
        self.assertTrue(self.send("watch", token=token)["owned"])
        self.app.accept(sample(connected=True, conflict=True), self.now)
        self.assertFalse(self.app.state()["armed"])

    def test_camera_is_local_and_validated(self):
        renderer = self.app.renderer
        self.send("camera", mode="zoom", a=1.25)
        self.assertEqual(
            renderer.actions.get_nowait(), ("shared", b"V", b"zoom 1.25 0")
        )
        self.assertFalse(self.app.state()["armed"])
        for mode, a in [
            ("goal", 1),
            ("zoom", 0),
            ("pan", float("nan")),
            ("pan", True),
            ("pan", 3),
        ]:
            with self.assertRaises(ValueError):
                self.send("camera", mode=mode, a=a)
        self.send("profile", profile="team")
        with self.assertRaises(ValueError):
            self.send("camera", mode="home")
        self.assertTrue(renderer.actions.empty())

    def test_map_epoch_and_initial_pose_cannot_invent_progress(self):
        r = self.app.renderer
        result = self.send("map", mode="blank")
        self.assertIsNone(result["image"])
        self.assertIsNone(result["location"])
        self.assertEqual(result["map"]["mode"], "blank")
        with self.assertRaises(ValueError):
            self.send("relocate", pose=[0, 0, 0])
        r.load_map(dict(mode="race"))
        data = dict(
            id=r.selected["id"],
            attempt=1,
            mode="race",
            state="weak",
            pose=[START.x, START.y, START.yaw],
        )
        for state in ("weak", "seeding", "matched", "matched"):
            self.now += 0.35
            r.picture = self.picture()._replace(meta=dict(data, state=state))
            self.app.accept(sample(grid="different", mapped=[9, 9, 0]), self.now)
            if state != "matched":
                self.assertIsNone(self.app.location["index"])
                self.assertIsNone(self.app.location["pose"])
        self.assertEqual(self.app.location["index"], 0)
        self.assertEqual(self.app.location["source"], "AMCL")
        self.send("relocate", pose=[0.3, 0.4, 0.5])
        self.assertEqual(r.actions.get_nowait()[1], b"P")
        self.send("profile", profile="team")
        self.assertEqual(r.selected["mode"], "live")

    def test_handover_needs_token_and_vehicle_connection(self):
        with self.assertRaises(ValueError):
            self.send("arm", confirm="shared")
        token = self.arm()
        self.assertTrue(self.app.control(self.now)["handover"])
        for action in ("map", "relocate"):
            with self.assertRaises(ValueError):
                self.send(action, mode="blank")
        self.app.accept(sample(route="shared", scan_age=1), self.now)
        self.assertTrue(self.app.state()["armed"])
        self.assertEqual(
            self.app.control(self.now), dict(manual=True, key="", handover=True)
        )
        with self.assertRaises(ValueError):
            self.send("drive", token=token, n=1, key="w", frame=self.app.count)
        self.assertFalse(self.app.state()["armed"])

    def test_vehicle_watchdog(self):
        sent = []
        d = Manual(lambda v, w: sent.append((v, w)), lambda: self.now)
        d.update()
        d.update("w", False)
        d.update("invalid", True)
        self.assertFalse(sent)
        d.update("sa", True)
        self.assertEqual(sent, [(-0.1, -0.24)])
        self.now += 0.30
        d.watchdog()
        d.watchdog()
        self.assertEqual(sent[1:], [(0, 0)])
        d.update("w", True)
        d.update("")
        self.assertEqual(sent[-1], (0.0, 0.0))


class NativeRvizTests(TestCase):
    def test_exports_follow_browser_heartbeat(self):
        renderer = Renderer(True)
        renderer.sent = 0
        stream = BytesIO()
        renderer.send_local(stream, "shared")
        self.assertEqual(stream.getvalue(), b"")
        for t in (1.0, 1.1, 1.2, 1.5):
            renderer.watch("shared", t)
        renderer.send_local(stream, "shared")
        self.assertEqual(stream.getvalue().count(b"watch"), 2)
        renderer.watch("shared", 2.0)
        renderer.send_local(stream, "team")
        self.assertEqual(stream.getvalue().count(b"watch"), 2)

    def test_gl_renderer_and_frame_protocol(self):
        r = Renderer(False)
        for gpu in (b"llvmpipe", b"Intel", b"NVIDIA GeForce TEST/PCIe"):
            stop = Event()
            src = BytesIO(b"4 1 854 0.17 " + gpu + b"\n\xff\xd8OK")
            r.read_images(SimpleNamespace(stdout=src), "team", stop)
            self.assertTrue(stop.is_set())
            if not gpu.startswith(b"NVIDIA"):
                self.assertIsNone(r.picture)
        self.assertEqual(r.gpu, "NVIDIA GeForce TEST")
        self.assertEqual(r.picture.beams, 854)
        self.assertAlmostEqual(r.picture.received - r.picture.scanned, 0.17)
        self.assertEqual(r.picture.frame, "map")
        self.assertEqual(r.jpeg("1", "team"), b"\xff\xd8OK")
        self.assertIsNone(r.jpeg("1", "shared"))

    def test_native_slam_displays(self):
        import yaml

        folder = Path(__file__).resolve().parents[1] / "console" / "rviz"
        manager = yaml.safe_load((folder / "cockpit.rviz").read_text())[
            "Visualization Manager"
        ]
        self.assertEqual(manager["Global Options"]["Fixed Frame"], "map")
        layers = {d["Class"]: d for d in manager["Displays"] if d["Enabled"]}
        self.assertIn("rviz/RobotModel", layers)
        self.assertEqual(layers["rviz/Map"]["Topic"], "/map")
        self.assertEqual(layers["rviz/Map"]["Color Scheme"], "map")
        scan = layers["rviz/LaserScan"]
        self.assertEqual(scan["Topic"], "/scan")
        self.assertTrue(scan["Use rainbow"])
        self.assertEqual(scan["Color Transformer"], "Intensity")
        self.assertEqual(scan["Decay Time"], 3)
