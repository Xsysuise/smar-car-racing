"""Synthetic offline odometry trials. Only 'truth' events are scoring references.

Angles are in radians, pitch is positive uphill, wheel speed is along the
surface, and laser poses are in the horizontal odometry frame. Noise and
drift are illustrative, not calibrated sensor specifications.
"""

import math
import random

from .kinematics import WHEELBASE, centered_track_pose


def _pulse(t, start, stop):
    """Unit trapezoid with a half-second rise and fall."""
    return max(0.0, min(1.0, 2 * (t - start), 2 * (stop - t)))


def _motion(name, t):
    if name == "stationary":
        return 0.0, 0.0, 0.0
    if name == "ramp":
        pitch = math.radians(11) * (_pulse(t, 5, 8) - _pulse(t, 11, 14))
        return 0.14 * _pulse(t, 2, 19), 0.0, pitch
    # Same path and noise in all three turn trials, including both faults.
    # Missing a two-second slowdown would overestimate travel by 6 cm.
    v = 0.14 * _pulse(t, 2, 12) - 0.04 * _pulse(t, 6, 8) - 0.10 * _pulse(t, 13, 17)
    w = math.pi / 10 * _pulse(t, 5, 10.5)
    if name == "encoder_turn" and v < 0:
        # Hold a fixed front-wheel angle while reversing on a 45 cm radius.
        steer = math.atan(WHEELBASE / 0.45)
        w = v * math.tan(steer) / WHEELBASE
    return v, w, 0.0


def _trial(name, seconds):
    # A common integer clock for independent 20, 21 and 10 Hz samples.
    hz = 420
    wheel, imu, laser = (random.Random(seed) for seed in (17, 23, 41))
    # Integrate the rear axle, report the actual centre trajectory separately.
    x = y = yaw = encoder_distance = 0.0
    last_mm = 0
    events = []
    for tick in range(seconds * hz + 1):
        t = tick / hz
        if tick:
            speed, rate, slope = _motion(name, (tick - 0.5) / hz)
            encoder_distance += speed / hz
            step = speed * math.cos(slope) / hz
            x += step * math.cos(yaw + rate / (2 * hz))
            y += step * math.sin(yaw + rate / (2 * hz))
            yaw += rate / hz
        v, w, pitch = _motion(name, t)
        if name == "encoder_turn":
            if tick and tick % (hz // 10) == 0:
                mm = round(1000 * 1.005 * encoder_distance)
                events.append({
                    "kind": "encoder", "t": t, "dt": 0.1,
                    "ds": (mm - last_mm) / 1000, "valid": True,
                })
                last_mm = mm
        elif tick % (hz // 20) == 0:
            measured = 1.005 * v + wheel.gauss(0, 0.002)
            if not (name == "wheel_dropout" and 6 <= t < 8):
                events.append({"t": t, "kind": "wheel", "v": measured})
        if tick % (hz // 21) == 0:
            events.append(
                {
                    "t": t,
                    "kind": "imu",
                    "w": w + 0.001 + imu.gauss(0, 0.0006),
                    "pitch": pitch + imu.gauss(0, 0.001),
                }
            )
        if tick % (hz // 10) == 0:
            cx, cy, _ = centered_track_pose((x, y, yaw))
            pose = [
                cx + t * 0.001 + laser.gauss(0, 0.002),
                cy + laser.gauss(0, 0.002),
                yaw + math.radians(0.01) * t + laser.gauss(0, 0.001),
            ]
            if name == "laser_fault" and t == 10:
                pose[1] += 0.8
                pose[2] -= 0.7
            if name != "encoder_turn" and not (name == "laser_fault" and 6 <= t < 8):
                events.append({"t": t, "kind": "laser", "pose": pose})
            events.append({"t": t, "kind": "truth", "pose": [cx, cy, yaw]})
    return events


def _delayed_twist():
    """Build a wheel pose only from noisy speed and gyro, never from truth."""
    events = []
    x = y = heading = previous_heading = previous_speed = 0.0
    distance = 0.0
    history = [0.0] * 25  # 1.25 s at 20 Hz
    for e in _trial("turn_reverse", 19):
        if e["kind"] == "laser":
            continue
        if e["kind"] == "imu":
            heading += e["w"] / 21
        if e["kind"] == "wheel":
            # Integrate noisy wheel speed and quantize cumulative travel to mm.
            last_mm = round(distance * 1000)
            distance += (e["v"] + previous_speed) / 40
            ds = (round(distance * 1000) - last_mm) / 1000
            x += ds * math.cos(previous_heading)
            y += ds * math.sin(previous_heading)
            previous_speed, previous_heading = e["v"], heading
            history.append(e["v"])
            e = {**e, "v": history.pop(0), "pose": [x, y, heading]}
        events.append(e)
    return events


def scenarios():
    """Return fresh, time-ordered event lists with two seconds at rest."""
    return {
        "stationary": _trial("stationary", 60),
        "turn_reverse": _trial("turn_reverse", 18),
        "encoder_turn": _trial("encoder_turn", 18),
        "ramp": _trial("ramp", 20),
        "speed_lag": _delayed_twist(),
        "laser_fault": _trial("laser_fault", 18),
        "wheel_dropout": _trial("wheel_dropout", 18),
    }
