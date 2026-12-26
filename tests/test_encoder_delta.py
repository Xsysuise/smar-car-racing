"""Standalone C++ checks, no serial devices, ROS master or OEM sources needed."""

import shutil
import subprocess
import tempfile
import unittest
from pathlib import Path

from chassis.encoder.overlay import instrument

ROOT = Path(__file__).resolve().parents[1]
OEM = ROOT.parent / "backup/scorpio_20261123/scorpio/src/scorpio_driver/base/scorpio_base/src/scorpio_base.cpp"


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

    @unittest.skipUnless(OEM.exists(), "local pinned platform source unavailable")
    def test_generated_probe_has_one_owner_and_no_odometry_publishers(self):
        code = instrument(OEM.read_bytes())
        main = code[code.index("int main("):]
        self.assertLess(main.index("owner.acquire()"), main.index("ros::init("))
        self.assertLess(main.index("valid_parameters"), main.index("stmcsn.startSerial("))
        self.assertEqual(main.count("stmcsn.startSerial("), 2)
        self.assertNotIn("/dev/ttyS3", main)
        self.assertIn("motor_type != MOTOR_TYPE_JZD", code)
        self.assertIn("hall_encoder = false;", code)
        self.assertNotIn('"/odom"', code)
        self.assertNotIn("tf_broadcaster", code)
        self.assertNotIn("pub_fback_cmd_vel.publish(", code)
        self.assertNotIn("system(cmd.c_str())", code)
        self.assertIn("recvbuf + 5, framelen - 6", code)
        imu = code[code.index("int baseFun("):code.index("int writeData(")]
        self.assertIn("len < 26", imu)
        self.assertIn("pub_imu.publish(car_imu);", imu)
        self.assertNotIn("Flag_Get_Motor", imu)
        self.assertEqual(code.count("encoder_tap.submit("), 1)
        self.assertEqual(code.count(".subscribe"), 1)
        self.assertRegex(code, r"if \(static_test\) \{[^}]*return;\s*\}\s*sub_acker_vel = n.subscribe")
        self.assertIn("if (static_test || tripped) speed = 0;", code)
        self.assertIn("if (tripped.exchange(true)) return;", code)
        self.assertIn('trip("Motor overcurrent");', code)
        self.assertIn('trip("JZD motor fault");', code)
        self.assertNotIn("write_Can_Clear_Stall();", code)
        self.assertNotIn("overCurrent", code)
        self.assertIn("if (tripped && (cmd != 0x06 || len != 2 || buf[1] != 0))", code)
        self.assertNotIn("while((Flag_Get_Motor", code)
        self.assertNotIn("s3_mutex.lock();", code)
        shutdown = code[code.index("~STM32ComSwitchNode()"):code.index("int checkMotorType(")]
        self.assertLess(shutdown.index("write_vel2motor(0.0)"), shutdown.index("startCloseCmd(0x01, 0)"))
        self.assertLess(shutdown.index("startCloseCmd(0x00, 0)"), shutdown.index("closeSerialPort("))
