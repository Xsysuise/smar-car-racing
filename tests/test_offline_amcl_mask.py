"""Check the isolated AMCL capture mount without invoking Docker or ROS."""

import os
from pathlib import Path
import subprocess
import tempfile
from unittest import TestCase

SHELL = Path(__file__).resolve().parents[1] / "scripts/offline_amcl.sh"


class MaskMount(TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        stub = self.root / "docker"
        stub.write_text("#!/bin/bash\nprintf '%s\\0' \"$@\"\n")
        stub.chmod(0o700)
        self.raw = self.root / "sample file.raw"
        self.raw.write_bytes(b"test")

    def command(self, *args):
        return subprocess.run(["/bin/bash", str(SHELL), *args], capture_output=True, text=True,
                              env=dict(PATH=f"{self.root}:/usr/bin:/bin"))

    def test_single_readonly_capture_and_private_master(self):
        result = self.command("--repeats", "2", "--g6-mask", self.raw)
        self.assertEqual(result.returncode, 0)
        args = result.stdout.split("\0")[:-1]
        self.assertEqual(args[args.index("--network") + 1], "none")
        self.assertIn("ROS_MASTER_URI=http://127.0.0.1:11347", args)
        self.assertIn(f"type=bind,src={self.raw},dst=/g6.raw,readonly", args)
        self.assertEqual(args[-4:], ["--repeats", "2", "--g6-mask", "/g6.raw"])
        self.assertNotIn("/g6.raw", self.command().stdout)

    def test_no_character_device_directory_symlink_or_second_file(self):
        link = self.root / "link.raw"
        link.symlink_to(self.raw)
        for inputs in ([], [os.devnull], [link], [self.root], [self.raw, "--g6-mask", self.raw]):
            with self.subTest(inputs=inputs):
                result = self.command("--g6-mask", *inputs)
                self.assertEqual(result.returncode, 2)
                self.assertFalse(result.stdout)
