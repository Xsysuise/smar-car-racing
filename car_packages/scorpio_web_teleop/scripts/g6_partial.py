#!/usr/bin/env python3
"""Observation-only G6 3.2 at 230400. No speed, motor tuning or rate writes."""

import fcntl
import math
import operator
import struct
import termios
import time
from functools import reduce

BEAMS = 1818
BAUD = 230400
FULL = 360 * 64  # uncorrected protocol angles, 1/64 degree
SYNC = b"\xaa\x55"


def packets(buffer):
    """Consume whole non-intensity packets. Retain a truncated tail across reads."""
    while len(buffer) >= 10:
        index = buffer.find(SYNC)
        if index == -1:
            del buffer[:-1]
            break
        if index:
            del buffer[:index]
            continue
        _, count, first, last = struct.unpack_from("<BBHH", buffer, 2)
        if not (
            1 <= count <= 80 and first & last & 1 and max(first, last) <= 2 * FULL + 1
        ):
            del buffer[0]
            continue
        size = 10 + 2 * count
        if len(buffer) < size:
            break
        words = struct.unpack_from(f"<{5 + count}H", buffer)
        if reduce(operator.xor, words):
            del buffer[0]
            continue
        del buffer[:size]
        first, last = (first >> 1) % FULL, (last >> 1) % FULL
        span = (last - first) % FULL
        if (count == 1 and not span) or (count > 1 and 0 < span <= 24 * 64):
            yield first, span, words[5:]


def project(angle, raw):
    """NX G6 geometry with reversion and inverted enabled and zero offset."""
    mm = raw * 0.5
    correction = int(64 * math.degrees(math.atan(21.8 * (1 / mm - 1 / 155.3))))
    bearing = (int(angle) + correction) % FULL
    return math.ceil((FULL - bearing) * (BEAMS - 1) / FULL)


class Turns:
    """Split on physical azimuth before range-dependent angular correction."""

    def __init__(self):
        self.previous = None
        self.reset(None)

    def reset(self, start):
        self.start = start
        self.ranges = [0.0] * BEAMS
        self.samples = self.valid = self.gap = 0

    def feed(self, first, span, values, received):
        # Do not interpolate across packet gaps. Split even a straddling packet.
        step = span / max(1, len(values) - 1)
        for i, value in enumerate(values):
            angle = (first + i * step) % FULL
            if self.previous is not None:
                jump = (angle - self.previous) % FULL
                if jump > 90 * 64:
                    self.reset(None)
                elif angle < self.previous:
                    edge = (
                        received - (len(values) - i - 1) / 18000 - angle / FULL / 10.4
                    )
                    if self.start is not None:
                        elapsed = edge - self.start
                        if (
                            0.06 <= elapsed <= 0.14
                            and self.samples >= 600
                            and self.valid >= 50
                        ):
                            yield (
                                self.ranges,
                                elapsed,
                                self.samples,
                                max(self.gap, jump) / 64,
                            )
                    self.reset(edge)
                self.gap = max(self.gap, jump)
            self.previous = angle
            self.samples += 1
            if 200 <= value <= 32000:
                slot = project(angle, value)
                distance = value / 2000
                if not self.ranges[slot]:
                    self.valid += 1
                self.ranges[slot] = distance


def query(port, command, size, kind=4):
    port.write(bytes((0xA5, command)))
    if port.read(7) != b"\xa5\x5a" + struct.pack("<IB", size, kind):
        raise RuntimeError(f"G6 query {command:02x} failed")
    reply = port.read(size)
    if len(reply) != size:
        raise RuntimeError("G6 reply truncated")
    return reply


def start(port, ros):
    port.dtr = False
    port.write(b"\xa5\x65")
    time.sleep(0.2)
    port.reset_input_buffer()
    if query(port, 0x90, 20)[:4] != bytes([13, 2, 3, 3]):
        raise RuntimeError("Expected G6 FW 3.2 HW 3")
    if query(port, 0xD1, 1) != b"\x06" or query(port, 0x93, 4) != bytes(4):
        raise RuntimeError("Expected D1=06 and zero angle offset")
    if int.from_bytes(query(port, 0x0D, 4), "little") != 1040:
        raise RuntimeError("Unexpected G6 rotation setting")
    status = query(port, 0x92, 3, 6)
    ros.logwarn(
        "G6 observation only. Health %s. Missing sectors are invalid.", status.hex()
    )
    port.write(b"\xa5\x60")
    header = port.read(7)
    if header[:2] != b"\xa5\x5a" or header[6:] != b"\x81":
        raise RuntimeError("G6 scan start failed")
    port.timeout = 0.04


def stream(port, ros, publish, scan):
    buffer = bytearray()
    turns = Turns()
    last_good = time.monotonic()
    while not ros.is_shutdown():
        buffer.extend(port.read(256))
        received = time.monotonic()
        if received - last_good > 2.0:
            raise RuntimeError("G6: no usable turns for two seconds")
        if port.in_waiting > 2048:
            port.reset_input_buffer()
            buffer.clear()
            turns = Turns()
            continue
        for first, span, values in packets(buffer):
            end = received - len(buffer) * 10 / BAUD
            for ranges, duration, samples, gap in turns.feed(first, span, values, end):
                last_good = time.monotonic()
                # Fixed ascending angle grid, clockwise acquisition, missing sectors.
                # No uniform per-ray timing. A zero increment also blocks race mode.
                scan.time_increment = 0.0
                scan.scan_time = duration
                scan.header.stamp = ros.Time.now() - ros.Duration.from_sec(
                    last_good - end + duration
                )
                scan.ranges = ranges
                publish(scan)
                ros.logwarn_throttle(
                    10,
                    f"Partial scan: {samples} samples, largest raw gap {gap:.1f} deg",
                )


def main():
    import rosgraph
    import rospy
    import serial
    from sensor_msgs.msg import LaserScan

    # A second node with the same ROS name would evict the first at init.
    master = rosgraph.Master("/g6_partial_guard")
    publishers, _, _ = master.getSystemState()
    if any(topic == "/scan" and nodes for topic, nodes in publishers):
        raise RuntimeError("/scan already has a publisher")
    try:
        master.lookupNode("/ydlidar_lidar_publisher")
    except rosgraph.MasterError:
        pass
    else:
        raise RuntimeError("G6 node already registered")
    rospy.init_node("ydlidar_lidar_publisher")
    if rospy.get_param("~partial_scan", False) is not True:
        raise RuntimeError("Explicit observation mode required")
    if any(name == "/scan" for name, _ in rospy.get_published_topics()):
        raise RuntimeError("/scan already has a publisher")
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
            start(port, rospy)
            pub = rospy.Publisher("/scan", LaserScan, queue_size=1)
            stream(port, rospy, pub.publish, scan)
        finally:
            try:
                port.write(b"\xa5\x65")
            finally:
                fcntl.ioctl(port.fileno(), termios.TIOCNXCL)


if __name__ == "__main__":
    main()
