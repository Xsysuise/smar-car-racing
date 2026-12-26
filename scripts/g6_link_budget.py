#!/usr/bin/env python3
"""Offline 8N1 link and echo accounting for non-intensity G6 captures.

Run from the project root with python3 -B scripts/g6_link_budget.py FILE.raw.
Pass --timing FILE.json for the bench log of [elapsed_s, bytes_read, pending].
Without it, a raw file supplies no timestamps. Link capacity is a theoretical
ceiling. Source sampling rate is an input, not inferred from UART goodput.
"""

import argparse
import json
import math
import operator
import statistics
import struct
import sys
from collections import Counter
from functools import reduce
from pathlib import Path

if __package__ in (None, ""):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from car_packages.scorpio_web_teleop.scripts import g6_partial as driver


def checked(raw, counts):
    """Separate integrity checks from the driver's angular acceptance rules."""
    pos = end = 0
    while (pos := raw.find(b"\xaa\x55", pos)) != -1 and pos + 10 <= len(raw):
        ct, n, a, b = struct.unpack_from("<BBHH", raw, pos + 2)
        if not (1 <= n <= 80 and a & b & 1 and max(a, b) <= 2 * driver.FULL + 1):
            counts["invalid_header_candidates"] += 1
            pos += 1
            continue
        size = 10 + 2 * n
        if pos + size > len(raw):
            pos += 1
            continue
        if reduce(operator.xor, struct.unpack_from(f"<{5+n}H", raw, pos)):
            counts["bad_xor_candidates"] += 1
            pos += 1
            continue
        gap = pos - end
        counts["interior_unparsed_bytes" if end else "prefix_bytes"] += gap
        counts["packets"] += 1
        counts["markers"] += ct & 1
        counts["samples"] += n
        counts["checked_bytes"] += size
        end = pos + size
        yield raw[pos:end], (a >> 1) % driver.FULL, (b >> 1) % driver.FULL, n, gap
        pos = end
    counts["suffix_bytes"] = len(raw) - end


def legacy_project(angle, value):
    """Reproduce the original 1818-bin truncation then ceiling for comparisons."""
    correction = int(64 * math.degrees(math.atan(21.8 * (2 / value - 1 / 155.3))))
    bearing = (int(angle) + correction) % driver.FULL
    return math.ceil((driver.FULL - bearing) * 1817 / driver.FULL)


def turns(raw, counts, jumps, missed):
    """Discard both edge turns. Never join across unparsed bytes or large jumps."""
    prev = last = None
    active = False
    for packet, first, final, n, gap in checked(raw, counts):
        if gap:
            prev = last = None
            active = False
        counts["azimuth_ticks"] += (final - first) % driver.FULL
        if last is not None:
            counts["azimuth_ticks"] += (first - last) % driver.FULL
            jumps.append(((first - last) % driver.FULL) / 64)
        last = final
        decoded = next(driver.packets(bytearray(packet)), None)
        if decoded is None:
            counts["driver_rejected_packets"] += 1
            counts["driver_rejected_samples"] += n
            continue
        first, span, values = decoded
        step = span / max(1, len(values) - 1)
        for i, value in enumerate(values):
            angle = (first + i * step) % driver.FULL
            if prev is not None:
                if (angle - prev) % driver.FULL > 90 * 64:
                    active = False
                elif angle < prev:
                    if active:
                        # Include zero returns here: angular delivery and optical
                        # returns are separate, before any distance correction.
                        missed.update(set(range(36)) - sectors)
                        yield dict(received=samples, zero=zeros, out_of_range=outside,
                                   valid=valid, collisions=valid - len(slots),
                                   occupied=len(slots), coverage=len(slots) / driver.BEAMS,
                                   legacy_collisions=valid - len(legacy),
                                   legacy_occupied=len(legacy), legacy_coverage=len(legacy) / 1818)
                    active = True
                    samples = zeros = outside = valid = 0
                    slots, legacy, sectors = set(), set(), set()
            prev = angle
            if active:
                sectors.add(int(angle // (10 * 64)))
                samples += 1
                if value == 0:
                    zeros += 1
                elif not 200 <= value <= 32000:
                    outside += 1
                else:
                    valid += 1
                    slots.add(driver.project(angle, value))
                    legacy.add(legacy_project(angle, value))


def timing_report(ticks, size, counts, jumps, baud):
    elapsed = offset = backlog = 0
    if not isinstance(ticks, list) or not ticks:
        raise ValueError("Missing read timing records")
    for row in ticks:
        if not (isinstance(row, list) and len(row) == 3
                and type(row[0]) in (int, float) and math.isfinite(row[0]) and row[0] > elapsed
                and type(row[1]) is int and row[1] > offset
                and type(row[2]) is int and row[2] >= 0):
            raise ValueError("Invalid read timing record")
        elapsed, offset, waiting = row
        backlog = max(backlog, waiting)
    if size != offset:
        raise ValueError("Timing byte count differs from capture")
    # Only unambiguous adjacent packet spans. The capture duration includes
    # edge fragments, so this small edge bias remains in the angular estimate.
    hz = None
    if (not counts["interior_unparsed_bytes"] and jumps and max(jumps) <= 90
            and counts["azimuth_ticks"] >= driver.FULL):
        hz = counts["azimuth_ticks"] / driver.FULL / elapsed
    return dict(elapsed_s=elapsed, bytes_per_s=size / elapsed,
                uart_utilization=10 * size / elapsed / baud,
                max_pending_bytes=backlog, checked_samples_per_s=counts["samples"] / elapsed,
                estimated_turn_hz=hz)


def analyze(raw, baud=230400, sample_rate=18000, turn_hz=None, timing=None):
    rates = [baud, sample_rate] + ([] if turn_hz is None else [turn_hz])
    if not all(math.isfinite(v) and v > 0 for v in rates):
        raise ValueError("Rates must be finite and positive")
    counts = Counter(packets=0, markers=0, bad_xor_candidates=0,
                     invalid_header_candidates=0, interior_unparsed_bytes=0,
                     driver_rejected_packets=0, driver_rejected_samples=0)
    jumps = []
    missed = Counter()
    frames = list(turns(raw, counts, jumps, missed))
    if not counts["samples"]:
        raise ValueError("No complete checksum-valid G6 packets")
    timed = timing_report(timing, len(raw), counts, jumps, baud) if timing is not None else {}
    if turn_hz is None:
        turn_hz = timed.get("estimated_turn_hz") or 10.0
    large = [d for d in jumps if d > 2]
    bps = counts["checked_bytes"] / counts["samples"]
    ceiling = baud / (10 * bps)
    budget = dict(baud=baud, sample_rate_hz=sample_rate, turn_hz=turn_hz,
                  observed_bytes_per_sample=bps,
                  payload_only_required_baud=sample_rate * 20,
                  estimated_required_baud=sample_rate * 10 * bps,
                  max_samples_per_second=ceiling,
                  max_delivery_fraction=min(1, ceiling / sample_rate),
                  grid_bins=driver.BEAMS,
                  max_grid_fraction_at_full_echo=min(1, min(sample_rate, ceiling) /
                                                     (turn_hz * driver.BEAMS)))
    return dict(capture_bytes=len(raw), wire=dict(counts), measured=timed, budget_8n1=budget,
                transitions=len(jumps), jumps_over_2deg=len(large),
                median_large_jump_deg=statistics.median(large) if large else None,
                geometrically_complete_turns=len(frames),
                empty_raw_sectors_10deg={f"{i*10}-{i*10+10}": n
                                         for i, n in missed.most_common() if n},
                per_turn_mean=aggregate(frames, statistics.mean),
                per_turn_median=aggregate(frames, statistics.median))


def aggregate(rows, func):
    return {key: func(r[key] for r in rows) for key in rows[0]} if rows else {}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--baud", type=int, default=230400)
    parser.add_argument("--sample-rate", type=int, default=18000, help="samples/s")
    parser.add_argument("--turn-hz", type=float, help="override measured turns/s or 10 Hz fallback")
    parser.add_argument("--timing", type=Path, help="optional capture timing JSON")
    args = parser.parse_args()
    if not args.capture.is_file() or (args.timing and not args.timing.is_file()):
        parser.error("Expected an existing regular capture file, not a serial device")
    try:
        ticks = json.loads(args.timing.read_text()) if args.timing else None
        if args.timing and ticks is None:
            parser.error("Missing read timing records")
        report = analyze(args.capture.read_bytes(), args.baud, args.sample_rate, args.turn_hz, ticks)
    except (OSError, ValueError) as error:
        parser.error(str(error))
    print(json.dumps(report, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
