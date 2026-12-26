#!/usr/bin/env python3
"""Observation-only G6 3.2 at 230400. No speed, motor tuning or rate writes."""

import fcntl
import math
import operator
import struct
import termios
import time
from collections import Counter
from functools import reduce

BEAMS = 1818
BAUD = 230400
FULL = 360 * 64  # uncorrected protocol angles, 1/64 degree
SYNC = b"\xaa\x55"


def packets(buffer, stats=None):
    """Retain truncated tails. Optional Counter tracks wire losses across reads."""
    if stats is None:
        stats = Counter()
    while len(buffer) >= 10:
        index = buffer.find(SYNC)
        if index == -1:
            stats["resync_bytes"] += len(buffer) - 1
            del buffer[:-1]
            break
        if index:
            stats["resync_bytes"] += index
            del buffer[:index]
            continue
        ct, count, first, last = struct.unpack_from("<BBHH", buffer, 2)
        if not (
            1 <= count <= 80 and first & last & 1 and max(first, last) <= 2 * FULL + 1
        ):
            stats["bad_header"] += 1
            stats["resync_bytes"] += 1
            del buffer[0]
            continue
        size = 10 + 2 * count
        if len(buffer) < size:
            break
        words = struct.unpack_from(f"<{5 + count}H", buffer)
        if reduce(operator.xor, words):
            stats["bad_xor"] += 1
            stats["resync_bytes"] += 1
            del buffer[0]
            continue
        del buffer[:size]
        stats["verified_packets"] += 1
        stats["ring_markers"] += ct & 1
        first, last = (first >> 1) % FULL, (last >> 1) % FULL
        span = (last - first) % FULL
        if (count == 1 and not span) or (count > 1 and 0 < span <= 24 * 64):
            yield first, span, words[5:]
        else:
            # E.g. two readings with identical first/last raw azimuth.
            stats["bad_span"] += 1
            stats["bad_span_samples"] += count


def bearing_ticks(angle, raw):
    """NX G6 geometry with reversion and inverted enabled and zero offset."""
    mm = raw * 0.5
    # Keep the fractional packet angle and distance correction until the final
    # grid operation. Rounding each term and taking ceil biased ROS angles.
    correction = 64 * math.degrees(math.atan(21.8 * (1 / mm - 1 / 155.3)))
    return (angle + correction) % FULL


def project(angle, raw):
    return grid_index(bearing_ticks(angle, raw))


def grid_index(bearing):
    # ROS angle = pi - bearing, ascending from -pi to +pi (both inclusive).
    # The two endpoints describe the same ray. Use +pi once at that seam.
    slot = round((FULL - bearing) * (BEAMS - 1) / FULL)
    return slot or BEAMS - 1


# Readback in hundredths of Hz. These are validation windows, not motor commands.
WINDOWS = {1040: (0.06, 0.14, 600), 740: (0.105, 0.18, 900)}


def check_setting(value):
    if type(value) is not int or value not in WINDOWS:
        raise ValueError("Expected integer G6 rotation_setting 1040 or 740")
    return value


class Turns:
    """Split on physical azimuth before range-dependent angular correction."""

    def __init__(self, rotation_setting=1040, stats=None):
        self.hz = check_setting(rotation_setting) / 100
        self.min_time, self.max_time, self.min_samples = WINDOWS[rotation_setting]
        self.stats = stats if stats is not None else Counter()
        self.previous = None
        self.reset(None)

    def reset(self, start):
        self.start = start
        self.ranges = [0.0] * BEAMS
        self.echoes = []
        self.samples = self.valid = self.gap = 0
        self.zeros = self.outside = 0

    def feed(self, first, span, values, received):
        # Do not interpolate across packet gaps. Split even a straddling packet.
        step = span / max(1, len(values) - 1)
        for i, value in enumerate(values):
            angle = (first + i * step) % FULL
            if self.previous is not None:
                jump = (angle - self.previous) % FULL
                if jump > 90 * 64:
                    self.stats["discontinuities"] += 1
                    self.reset(None)
                elif angle < self.previous:
                    edge = (
                        received - (len(values) - i - 1) / 18000 - angle / FULL / self.hz
                    )
                    if self.start is not None:
                        elapsed = edge - self.start
                        if (
                            self.min_time <= elapsed <= self.max_time
                            and self.samples >= self.min_samples
                            and self.valid >= 50
                        ):
                            # Only complete published turns contribute to this ledger.
                            self.stats.update(
                                turns=1, samples=self.samples, zeros=self.zeros,
                                outside=self.outside, bins=self.valid,
                                collisions=self.samples - self.zeros - self.outside - self.valid,
                            )
                            yield (
                                self.ranges,
                                elapsed,
                                self.samples,
                                max(self.gap, jump) / 64,
                            )
                        else:
                            self.stats["rejected_turns"] += 1
                    self.reset(edge)
                self.gap = max(self.gap, jump)
            self.previous = angle
            self.samples += 1
            if 200 <= value <= 32000:
                bearing = bearing_ticks(angle, value)
                slot = grid_index(bearing)
                distance = value / 2000
                self.echoes.append((bearing, distance))
                if not self.ranges[slot]:
                    self.valid += 1
                    self.ranges[slot] = distance
                elif distance < self.ranges[slot]:
                    # Two real echoes in one ray. Keep the closer obstacle.
                    self.ranges[slot] = distance
            elif value == 0:
                self.zeros += 1
            else:
                self.outside += 1


def query(port, command, size, kind=4):
    port.write(bytes((0xA5, command)))
    if port.read(7) != b"\xa5\x5a" + struct.pack("<IB", size, kind):
        raise RuntimeError(f"G6 query {command:02x} failed")
    reply = port.read(size)
    if len(reply) != size:
        raise RuntimeError("G6 reply truncated")
    return reply


def start(port, ros, rotation_setting=1040):
    if rotation_setting != "auto":
        check_setting(rotation_setting)
    port.dtr = False
    port.write(b"\xa5\x65")
    time.sleep(0.2)
    port.reset_input_buffer()
    if query(port, 0x90, 20)[:4] != bytes([13, 2, 3, 3]):
        raise RuntimeError("Expected G6 FW 3.2 HW 3")
    if query(port, 0xD1, 1) != b"\x06" or query(port, 0x93, 4) != bytes(4):
        raise RuntimeError("Expected D1=06 and zero angle offset")
    actual = int.from_bytes(query(port, 0x0D, 4), "little")
    if rotation_setting == "auto":
        if actual not in WINDOWS:
            raise RuntimeError(f"Unsupported G6 rotation readback {actual}. No rate change attempted.")
    elif actual != rotation_setting:
        raise RuntimeError(f"Expected G6 rotation setting {rotation_setting}, got {actual}")
    status = query(port, 0x92, 3, 6)
    # The SDK aborts on 02. This G6 has also reported 11/20 during stop/start.
    # Keep these flagged for observation only, reject unknown or fault replies.
    if status[0] not in (0, 1, 0x11, 0x20) or status[1:] != bytes(2):
        raise RuntimeError(f"G6 hardware error {status.hex()}")
    ros.logwarn(
        "G6 observation only. Setting %d. Health %s. Missing sectors are invalid.",
        actual, status.hex(),
    )
    port.write(b"\xa5\x60")
    header = port.read(7)
    if header[:2] != b"\xa5\x5a" or header[6:] != b"\x81":
        raise RuntimeError("G6 scan start failed")
    port.timeout = 0.04
    return actual


def points(echoes):
    """Same-turn, range-corrected ROS XYZ points in acquisition order, before binning."""
    for bearing, distance in echoes:
        angle = math.pi - math.tau * bearing / FULL
        yield distance * math.cos(angle), distance * math.sin(angle), 0.0


def stream(port, ros, publish, scan, rotation_setting=1040, publish_echoes=None):
    buffer = bytearray()
    stats = Counter()
    turns = Turns(rotation_setting, stats)
    last_good = time.monotonic()
    while not ros.is_shutdown():
        buffer.extend(port.read(256))
        received = time.monotonic()
        if received - last_good > 2.0:
            raise RuntimeError("G6: no usable turns for two seconds")
        if port.in_waiting > 2048:
            stats["backlog_resets"] += 1
            port.reset_input_buffer()
            buffer.clear()
            turns = Turns(rotation_setting, stats)
            continue
        for first, span, values in packets(buffer, stats):
            end = received - len(buffer) * 10 / BAUD
            for ranges, duration, samples, gap in turns.feed(first, span, values, end):
                last_good = time.monotonic()
                # Fixed ascending angle grid, clockwise acquisition, missing sectors.
                # No uniform per-ray timing. A zero increment also blocks race mode.
                scan.time_increment = 0.0
                scan.scan_time = duration
                # feed() yields before resetting: start is the previous zero
                # crossing, not the end of the packet that revealed this one.
                scan.header.stamp = ros.Time.now() - ros.Duration.from_sec(
                    last_good - turns.start
                )
                scan.ranges = ranges
                publish(scan)
                if publish_echoes is not None:
                    publish_echoes(scan.header, turns.echoes)
                ros.logwarn_throttle(
                    10,
                    f"Partial scan: {samples} samples, largest raw gap {gap:.1f} deg; "
                    f"cumulative {dict(stats)}",
                )


def main():
    import rosgraph
    import rospy
    import serial
    from sensor_msgs.msg import LaserScan, PointCloud2
    from sensor_msgs.point_cloud2 import create_cloud_xyz32

    # A second node with the same ROS name would evict the first at init.
    master = rosgraph.Master("/g6_partial_guard")
    publishers, _, _ = master.getSystemState()
    topics = {"/scan", "/g6/echoes"}
    if any(topic in topics and nodes for topic, nodes in publishers):
        raise RuntimeError("G6 scan or cloud already has a publisher")
    try:
        master.lookupNode("/ydlidar_lidar_publisher")
    except rosgraph.MasterError:
        pass
    else:
        raise RuntimeError("G6 node already registered")
    rospy.init_node("ydlidar_lidar_publisher")
    if rospy.get_param("~partial_scan", False) is not True:
        raise RuntimeError("Explicit observation mode required")
    if any(name in topics for name, _ in rospy.get_published_topics()):
        raise RuntimeError("G6 scan or cloud already has a publisher")
    setting = rospy.get_param("~rotation_setting", 1040)
    if setting != "auto":
        check_setting(setting)
    scan = LaserScan()
    scan.header.frame_id = "laser_frame"
    scan.angle_min, scan.angle_max = -math.pi, math.pi
    scan.angle_increment = math.tau / (BEAMS - 1)
    scan.range_min, scan.range_max = 0.1, 16.0
    with serial.Serial(
        "/dev/ydlidar", BAUD, timeout=0.6, write_timeout=0.5, exclusive=True
    ) as port:
        fcntl.ioctl(port.fileno(), termios.TIOCEXCL)
        try:
            setting = start(port, rospy, setting)
            pub = rospy.Publisher("/scan", LaserScan, queue_size=1)
            cloud = rospy.Publisher("/g6/echoes", PointCloud2, queue_size=1)

            def publish_echoes(header, echoes):
                if cloud.get_num_connections():
                    cloud.publish(create_cloud_xyz32(header, list(points(echoes))))

            stream(port, rospy, pub.publish, scan, setting, publish_echoes)
        finally:
            try:
                port.write(b"\xa5\x65")
            finally:
                fcntl.ioctl(port.fileno(), termios.TIOCNXCL)


if __name__ == "__main__":
    main()
