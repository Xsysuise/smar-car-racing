"""Synthetic single-echo packets only. No hardware or private capture needed."""

import operator
import struct
from functools import reduce
from unittest import TestCase

from scripts.g6_link_budget import analyze


def packet(first, final, *samples, marker=0):
    words = [0x55aa, marker | (len(samples) << 8), first * 128 + 1, final * 128 + 1]
    check = reduce(operator.xor, words + list(samples))
    return struct.pack(f"<{5+len(samples)}H", *words, check, *samples)


class LinkBudget(TestCase):
    def test_integrity_and_geometry_are_separate(self):
        marker = packet(0, 0, 0, marker=1)
        short = packet(3, 3, 400, 400)
        regular = packet(10, 26, *([1000] * 80))
        broken = bytearray(regular)
        broken[-1] ^= 1
        report = analyze(b"xx" + marker + short + broken + regular + regular[:13])
        wire = report["wire"]
        self.assertEqual(wire["markers"], 1)
        self.assertEqual(wire["packets"], 3)
        self.assertEqual(wire["samples"], 83)
        self.assertEqual(wire["bad_xor_candidates"], 1)
        self.assertEqual(wire["interior_unparsed_bytes"], len(broken))
        self.assertEqual(wire["prefix_bytes"], 2)
        self.assertEqual(wire["suffix_bytes"], 13)
        self.assertEqual(wire["driver_rejected_samples"], 2)
        self.assertEqual(report["geometrically_complete_turns"], 0)

    def test_wire_ceiling_includes_8n1_and_per_packet_header(self):
        data = packet(1, 17, *([500] * 80))
        b = analyze(data)["budget_8n1"]
        self.assertEqual(b["estimated_required_baud"], 382500)
        self.assertAlmostEqual(b["max_samples_per_second"], 23040 * 80 / 170)
        self.assertLess(b["max_delivery_fraction"], 0.61)
        slow = analyze(data, turn_hz=7.4)["budget_8n1"]
        self.assertEqual(slow["max_delivery_fraction"], b["max_delivery_fraction"])
        low = analyze(data, sample_rate=8000)["budget_8n1"]
        self.assertEqual(low["max_delivery_fraction"], 1)
        self.assertAlmostEqual(low["max_grid_fraction_at_full_echo"], 800 / 1818)
        self.assertEqual(analyze(data, baud=512000)["budget_8n1"]["max_delivery_fraction"], 1)

    def test_turns_discard_edges_and_count_hits_once(self):
        # 18 packets of 16 samples, 20 degrees from packet start to next start.
        frame = b"".join(packet(a, a + 1, 0, 50, 32001, *([400] * 13)) for a in range(0, 360, 20))
        report = analyze(frame * 3)
        self.assertEqual(report["geometrically_complete_turns"], 1)
        self.assertEqual(report["empty_raw_sectors_10deg"]["10-20"], 1)
        self.assertNotIn("0-10", report["empty_raw_sectors_10deg"])
        row = report["per_turn_mean"]
        self.assertEqual(row["received"], 18 * 16)
        self.assertEqual(row["zero"], 18)
        self.assertEqual(row["out_of_range"], 36)
        self.assertEqual(row["valid"], 18 * 13)
        self.assertGreater(row["collisions"], 0)
        self.assertEqual(row["valid"], row["collisions"] + row["occupied"])
        self.assertAlmostEqual(row["coverage"], row["occupied"] / 1818)
        self.assertEqual(row["valid"], row["legacy_collisions"] + row["legacy_occupied"])
        # No complete turn when a packet stream breaks between two zero crossings.
        broken = frame + frame[:84] + b"garbage" + frame[84:] + frame
        self.assertEqual(analyze(broken)["geometrically_complete_turns"], 0)

    def test_timing_and_estimated_rotation(self):
        frame = b"".join(packet(a, a + 1, 2000, 2000) for a in range(0, 360, 20))
        raw = frame * 3 + packet(0, 0, 0, marker=1)
        ticks = [[0.1, len(frame), 18], [0.3, len(raw), 4]]
        report = analyze(raw, timing=ticks)
        measured = report["measured"]
        self.assertEqual(measured["estimated_turn_hz"], 10)
        self.assertEqual(measured["max_pending_bytes"], 18)
        self.assertAlmostEqual(measured["checked_samples_per_s"], 109 / .3)
        self.assertAlmostEqual(measured["bytes_per_s"], len(raw) / .3)
        with self.assertRaises(ValueError):
            analyze(raw[:-1], timing=ticks)
        with self.assertRaises(ValueError):
            analyze(raw, timing=ticks[::-1])

    def test_invalid_input_and_rate_rejected(self):
        with self.assertRaises(ValueError):
            analyze(b"not a capture")
        for bad in (0, -1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                analyze(packet(0, 1, 800, 800), turn_hz=bad)
