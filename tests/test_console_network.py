"""No NetworkManager, SSH, utilities or real sockets are invoked by these tests."""

from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch

from console import network


OLD = "11111111-2222-3333-4444-555555555555"
WIFI = "aaaaaaaa-bbbb-cccc-dddd-eeeeeeeeeeee"
ETH = "00000000-9999-8888-7777-666666666666"
CAR = "192.168.20.4"
AP = "10.42.0.1"
PIN = "ssh-ed25519 AAAAFakeDevicePublicKey"


class NetworkTests(TestCase):
    def setUp(self):
        self.active = OLD
        self.dev = "enp0"
        self.trusted = {CAR}
        self.host = CAR
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.store = Path(directory.name) / "hosts"
        self.store.write_text(f"{CAR} {PIN}\n")
        self.store.chmod(0o600)
        known = patch.object(network, "KNOWN", self.store)
        known.start()
        self.addCleanup(known.stop)
        self.response = "team-ready"
        self.activated = []
        self.secret = "private-demo"
        runner = patch("console.network.subprocess.run", side_effect=self.command)
        self.run = runner.start()
        self.addCleanup(runner.stop)
        settings = patch.object(network, "SETTINGS")
        settings.start().read_text.return_value = "SCORPIO_DRIVER_IP=" + CAR
        self.addCleanup(settings.stop)
        env = patch.dict(network.os.environ, {}, clear=True)
        env.start()
        self.addCleanup(env.stop)

    def command(self, argv, **kwargs):
        self.assertFalse(kwargs.get("shell"))
        self.assertNotIn(self.secret, " ".join(argv))
        def done(text="", rc=0):
            return SimpleNamespace(stdout=text, stderr="", returncode=rc)
        if argv[:2] == ["ssh-keygen", "-F"]:
            return (done(f"{argv[2]} {PIN}") if argv[2] in self.trusted else done("", 1))
        if argv[0] == "ssh":
            self.assertIn("StrictHostKeyChecking=yes", argv)
            self.assertIn("UpdateHostKeys=no", argv)
            self.assertEqual(argv[-2], "scorpio@" + self.host)
            if self.host == AP and AP not in self.trusted:
                self.assertIn("HostKeyAlias=" + CAR, argv)
                self.assertIn("HostKeyAlgorithms=ssh-ed25519", argv)
                self.assertIn("PreferredAuthentications=publickey", argv)
            else:
                self.assertFalse(any(v.startswith("HostKeyAlias=") for v in argv))
            self.assertIn("-b", argv)
            return done(self.response)
        if argv[0] == "ip":
            if argv[3] == "address":
                return done('[{"ifname":"enp0","addr_info":[{"family":"inet","local":"192.168.20.9"}]},'
                            '{"ifname":"wlp0","addr_info":[{"family":"inet","local":"10.42.0.99"}]}]')
            if argv[4] == "show":
                return done('[{"dev":"wlp0","gateway":"10.42.0.1"}]')
            return done('[{"dev":"' + self.dev + '"}]')
        self.assertEqual(argv[0], "nmcli")
        if argv[-2:] == ["device", "status"]:
            return done("wlp0:wifi:connected\nenp0:ethernet:connected\nlo:loopback:connected")
        if argv[-2:] == ["connection", "show"]:
            return done(f"{OLD}:old:802-11-wireless:{'wlp0' if self.active == OLD else ''}\n"
                        f"{WIFI}:race\\:test:802-11-wireless:{'wlp0' if self.active == WIFI else ''}\n"
                        f"{ETH}:lan:802-3-ethernet:enp0")
        if "--ask" in argv:
            self.assertEqual(kwargs["input"], self.secret + "\n")
            self.assertEqual(kwargs["stdout"], network.subprocess.DEVNULL)
            self.active = WIFI
        else:
            self.assertEqual(argv[-3], argv[argv.index("uuid") + 1])
            self.active = argv[-3]
        self.activated.append(self.active)
        return done()

    def test_inspection_has_no_side_effects(self):
        state = network.inspect(CAR)
        self.assertEqual([i["type"] for i in state["interfaces"]], ["wifi", "wired"])
        self.assertEqual(state["interfaces"][0]["profile"], OLD)
        self.assertEqual(state["profiles"][1]["name"], "race:test")
        self.assertEqual(state["interfaces"][0]["gateway"], "10.42.0.1")
        self.assertFalse(self.activated)
        self.assertFalse(any(c.args[0][0].startswith("ssh") for c in self.run.call_args_list))

    def test_active_wired_and_saved_wifi(self):
        self.assertEqual(network.connect("wired", "enp0", ETH, ""), CAR)
        self.assertFalse(self.activated)
        self.dev = "wlp0"
        self.assertEqual(network.connect("wifi", "wlp0", WIFI, CAR), CAR)
        self.assertEqual(self.activated, [WIFI])

    def test_wrong_route_or_untrusted_never_ssh(self):
        with self.assertRaisesRegex(ValueError, "路由"):
            network.connect("wifi", "wlp0", "", CAR)
        with self.assertRaisesRegex(ValueError, "信任"):
            network.connect("wifi", "wlp0", WIFI, "10.42.0.1")
        self.assertFalse(self.activated)
        self.assertFalse(any(c.args[0][0] == "ssh" for c in self.run.call_args_list))

    def test_new_wifi_stdin_and_restore_after_identity_failure(self):
        self.dev = "wlp0"
        self.response = self.secret
        with self.assertRaisesRegex(ValueError, "恢复") as cm:
            network.connect("wifi", "wlp0", "", CAR, "race", self.secret)
        self.assertNotIn(self.secret, str(cm.exception))
        self.assertEqual(self.activated, [WIFI, OLD])

    def test_confirmed_new_ip_reuses_exact_existing_key(self):
        self.dev, self.host = "wlp0", AP
        self.assertEqual(network.connect("wifi", "wlp0", WIFI, AP, current=CAR, confirm=True), AP)
        self.assertEqual(self.store.read_text(), f"{CAR} {PIN}\n{AP} {PIN}\n")

    def test_requires_confirmation_and_known_current_car(self):
        self.dev, self.host = "wlp0", AP
        for current, confirm in ((CAR, False), ("10.0.0.1", True), (AP, True)):
            with self.assertRaises(ValueError):
                network.connect("wifi", "wlp0", WIFI, AP, current=current, confirm=confirm)
        self.assertFalse(self.activated)
        self.assertEqual(self.store.read_text(), f"{CAR} {PIN}\n")

    def test_failed_login_or_workspace_probe_does_not_bind_or_replace(self):
        self.dev, self.host, self.response = "wlp0", AP, ""
        for known in (False, True):
            if known:
                self.trusted.add(AP)
                self.store.write_text(f"{CAR} {PIN}\n{AP} ssh-ed25519 DifferentKey\n")
            before = self.store.read_bytes()
            with self.assertRaisesRegex(ValueError, "恢复"):
                network.connect("wifi", "wlp0", WIFI, AP, current=CAR, confirm=True)
            self.assertEqual(self.store.read_bytes(), before)
            self.assertEqual(self.active, OLD)

    def test_concurrent_binding_cannot_be_overwritten(self):
        original = self.store.read_bytes()
        self.trusted.add(AP)
        with self.assertRaisesRegex(ValueError, "拒绝覆盖"):
            network._remember(AP, CAR, network._pin(self.store.read_text()))
        self.assertEqual(self.store.read_bytes(), original)

    def test_reject_invalid_selection(self):
        for args in (("wifi", "wlp0", ETH, CAR), ("wired", "wlp0", ETH, CAR),
                     ("wifi", "wlp0", "", CAR, "a\nb", self.secret),
                     ("wired", "enp0", "", "127.0.0.1"), ("wired", "enp0", "", "garbage")):
            with self.subTest(args=args[:3]), self.assertRaises(ValueError):
                network.connect(*args)
        self.assertFalse(self.activated)
