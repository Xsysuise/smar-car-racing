"""Synthetic wire fixtures. No ROS, hardware, private logs or motor writes."""

import math
import operator
import struct
from collections import Counter
from functools import reduce
from unittest import TestCase
from unittest.mock import Mock, patch

from car_packages.scorpio_web_teleop.scripts import g6_partial as g6


def packet(first, span, values, marker=0):
    fields = (0x55AA, (len(values) << 8) | marker, first * 2 + 1,
              ((first + span) % g6.FULL) * 2 + 1)
    check = reduce(operator.xor, fields + values)
    return struct.pack(f"<{5 + len(values)}H", *fields, check, *values)


def revolution(turns, dt, n=80):
    # Two identical 350°→10° packets enclose exactly one physical turn.
    for k in range(19):
        first = ((350 + 20 * k) % 360) * 64
        data = [2000] * n
        if k == 5:
            data[:4] = [0, 199, 32001, 0]
        yield from turns.feed(first, 1264, data, k * dt / 18)


def port_for(setting):
    responses = [bytes([13, 2, 3, 3]) + bytes(16), bytes([6]),
                 bytes(4), struct.pack("<I", setting), bytes(3)]
    replies = []
    for response in responses:
        kind = 6 if len(response) == 3 else 4
        replies.extend((b"\xa5\x5a" + struct.pack("<IB", len(response), kind), response))
    replies.append(b"\xa5\x5a" + bytes(4) + b"\x81")
    port = Mock()
    port.read.side_effect = replies
    return port


class G6Readback(TestCase):
    def test_never_tune_motor_or_sampling_rate(self):
        with patch.object(g6.time, "sleep"):
            for setting in (1040, 740):
                port = port_for(setting)
                g6.start(port, Mock(), setting)
                self.assertEqual([call.args[0] for call in port.write.call_args_list],
                                 [bytes([0xa5, command]) for command in
                                  (0x65, 0x90, 0xd1, 0x93, 0x0d, 0x92, 0x60)])
                wrong = port_for(1780 - setting)
                with self.assertRaises(RuntimeError):
                    g6.start(wrong, Mock(), setting)
                self.assertNotIn(b"\xa5\x60", [c.args[0] for c in wrong.write.call_args_list])
            with self.assertRaises(RuntimeError):
                g6.start(port_for(740), Mock())  # default remains 1040

    def test_unknown_setting_rejected_before_serial_io(self):
        for value in (True, None, 740., "1040", 840, 940, -1):
            port = Mock()
            with self.assertRaises(ValueError):
                g6.start(port, Mock(), value)
            port.write.assert_not_called()
            with self.assertRaises(ValueError):
                g6.Turns(value)


class G6Unpack(TestCase):
    def test_each_byte_can_end_a_chunk(self):
        valid = packet(5, 13, (0, 2000))
        marker = packet(0, 0, (2001,), marker=1)
        same = packet(5, 0, (950, 10845))
        corrupt = bytearray(valid)
        corrupt[-1] ^= 4
        wire = b"junk" + corrupt + same + valid + marker + valid[:7]
        for chunk in (1, 9, 16, 256):
            stats = Counter()
            data, decoded = bytearray(), []
            for offset in range(0, len(wire), chunk):
                data.extend(wire[offset:offset + chunk])
                decoded.extend(g6.packets(data, stats))
            self.assertEqual(decoded, [(5, 13, (0, 2000)), (0, 0, (2001,))])
            self.assertEqual(data, valid[:7])
            self.assertEqual(stats["verified_packets"], 3)
            self.assertEqual(stats["ring_markers"], 1)
            self.assertEqual(stats["bad_xor"], 1)
            self.assertEqual(stats["bad_span"], 1)
            self.assertEqual(stats["bad_span_samples"], 2)
            self.assertEqual(stats["resync_bytes"], len(corrupt) + 4)

    def test_round_once_with_correct_direction_and_circular_seam(self):
        for distance in (200, 311, 2000, 32000):
            correction = math.atan(21.8 * (2 / distance - 1 / 155.3))
            for k in range(2400):
                angle = (k + .37) * g6.FULL / 2400
                slot = g6.project(angle, distance)
                self.assertTrue(0 <= slot < g6.BEAMS)
                actual = -math.pi + math.tau * slot / (g6.BEAMS - 1)
                exact = math.pi - math.tau * angle / g6.FULL - correction
                self.assertLessEqual(abs(math.remainder(actual - exact, math.tau)),
                                     math.pi / (g6.BEAMS - 1) + 1e-12)
            zero = -math.degrees(correction) * 64
            self.assertEqual(g6.project(zero-.01, distance), g6.BEAMS-1)
            self.assertEqual(g6.project(zero+.01, distance), g6.BEAMS-1)

    def test_closest_actual_measurement_wins_collision(self):
        for values in ((2001, 2000), (2000, 2001)):
            t = g6.Turns()
            self.assertEqual(g6.project(0, 2000), g6.project(1, 2001))
            self.assertFalse(list(t.feed(0, 1, values, 1)))
            self.assertEqual([d for d in t.ranges if d], [1.0])

    def test_time_and_density_checks_depend_on_verified_setting(self):
        for setting, dt in ((740, .15), (1040, .09)):
            t = g6.Turns(setting)
            frames = list(revolution(t, dt))
            self.assertEqual(len(frames), 1)
            ranges, duration, samples, _ = frames[0]
            self.assertAlmostEqual(duration, dt)
            self.assertEqual(len(ranges), 1818)
            self.assertEqual(samples, 18*80)
            self.assertEqual(t.stats["zeros"], 2)
            self.assertEqual(t.stats["outside"], 2)
            self.assertEqual(t.stats["bins"], sum(d > 0 for d in ranges))
            self.assertEqual(t.stats["bins"] + t.stats["collisions"], samples-4)
            self.assertFalse(list(revolution(g6.Turns(1780-setting), dt)))
        self.assertFalse(list(revolution(g6.Turns(740), .14, 48)))
        self.assertTrue(list(revolution(g6.Turns(740), .14, 50)))
        self.assertTrue(list(revolution(g6.Turns(), .1, 48)))
        self.assertFalse(list(revolution(g6.Turns(740), .19)))

    def test_stream_uses_previous_crossing_and_never_relabels_degraded_timing(self):
        for setting, dt in ((1040, .1), (740, .142)):
            batches = []
            for k in range(19):
                values = (2000,) * 80 if k < 18 else (2000,) * 40 + (4000,) * 40
                batches.append(packet(((k * 20 + 350) % 360) * 64, 1264, values))
            stamp = [10.]
            port, ros, scan = Mock(), Mock(), Mock()
            port.in_waiting = 0

            def read(_):
                stamp[0] = 10 + (19 - len(batches)) * dt / 18
                return batches.pop(0)

            port.read.side_effect = read
            ros.is_shutdown.side_effect = lambda: not batches
            ros.Time.now.side_effect = lambda: stamp[0]
            ros.Duration.from_sec.side_effect = float
            publish = Mock()
            with patch.object(g6.time, "monotonic", side_effect=lambda: stamp[0]):
                g6.stream(port, ros, publish, scan, setting)
            publish.assert_called_once_with(scan)
            self.assertEqual(scan.time_increment, 0.)
            self.assertAlmostEqual(scan.scan_time, dt)
            self.assertAlmostEqual(scan.header.stamp, 10 - 39/18000)
            self.assertEqual(max(scan.ranges), 1.)
