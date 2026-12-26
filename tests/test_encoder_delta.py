"""Standalone C++ checks, no serial devices, ROS master or OEM sources needed."""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from chassis.encoder.overlay import instrument

ROOT = Path(__file__).resolve().parents[1]


class EncoderProbe(unittest.TestCase):
    @unittest.skipUnless(shutil.which("g++"), "requires a C++14 compiler")
    def test_counter_and_callback_boundaries(self):
        with tempfile.TemporaryDirectory() as temp:
            binary = Path(temp) / "encoder_delta"
            subprocess.run([
                "g++", "-std=c++14", "-Wall", "-Wextra", "-Werror",
                "-I", str(ROOT / "chassis/encoder"),
                str(ROOT / "tests/test_encoder_delta.cpp"), "-o", str(binary),
            ], check=True)
            subprocess.run([str(binary)], cwd=temp, check=True)

    def test_unknown_driver_is_never_instrumented(self):
        with self.assertRaises(ValueError):
            instrument(b"unknown revision")
