"""Offline JZD command, steering and stopping model. SI units throughout."""

from dataclasses import dataclass
from math import atan, atan2, copysign, cos, degrees, isfinite, radians, sin, tan
from struct import pack, unpack

from fusion.kinematics import WHEELBASE

QUANTUM = 0.0212137559910961
PERIOD = 0.10


def _finite(*values):
    if not all(map(isfinite, values)):
        raise ValueError("非有限底盘输入")


def gear(v):
    """Match the float32 drive.speed and truncation used in write_vel2motor."""
    _finite(v)
    if abs(v) > 1:
        raise ValueError("速度超出台架模型的范围")
    return int(unpack("f", pack("f", v))[0] / QUANTUM)


@dataclass(frozen=True)
class Output:
    gear: int
    speed: float
    pwm: int
    steer: float
    yaw_rate: float


@dataclass(frozen=True)
class Chassis:
    trim: int = 10  # historical silver-car configuration, not a steering measurement
    left_gain: float = 1.0
    right_gain: float = 1.0
    acceleration: float = 0.35
    deceleration: float = 0.30
    latency: float = PERIOD
    # Optional measured (signed gear, signed m/s) pairs. Never interpolate a missing gear.
    measured: tuple = ()

    def __post_init__(self):
        _finite(self.left_gain, self.right_gain, self.acceleration, self.deceleration, self.latency)
        if (type(self.trim) is not int or abs(self.trim) > 100 or
                min(self.left_gain, self.right_gain, self.acceleration, self.deceleration) <= 0
                or self.latency < 0):
            raise ValueError("无效底盘标定")
        if len(dict(self.measured)) != len(self.measured):
            raise ValueError("重复档位")
        for g, v in self.measured:
            if type(g) is not int or not 1 <= abs(g) <= 47 or not 0 < abs(v) <= 1 or g * v <= 0:
                raise ValueError("档位或方向不符")

    def velocity(self, g):
        if not self.measured or g == 0:
            return QUANTUM * g
        if g not in dict(self.measured):
            raise ValueError("缺少该方向和档位的实测值")
        return dict(self.measured)[g]

    def predict(self, v, omega):
        """Simulate cmd_vel -> Ackermann -> signed JZD gear and steering PWM."""
        _finite(v, omega)
        g = gear(v)
        actual = self.velocity(g)
        angle = atan(WHEELBASE * omega / v) if v else 0.0
        middle = 1100 - self.trim
        pwm = max(800, min(1460, int(middle + degrees(min(1.0, angle)) * 6)))
        gain = self.left_gain if pwm >= middle else self.right_gain
        steer = radians((pwm - middle) / 6) * gain
        return Output(g, actual, pwm, steer, actual * tan(steer) / WHEELBASE)

    def compensate(self, v, omega):
        """Offline feed-forward candidate. Preserve curvature, never upshift to move.

        Return a Twist pair for simulation. A measured faster-than-requested gear
        must step down. A missing calibration is an error, not a nominal fallback.
        """
        _finite(v, omega)
        g = gear(v)
        while g and abs(self.velocity(g)) > abs(v) + 1e-9:
            g -= 1 if g > 0 else -1
        if not g:
            return 0.0, 0.0
        x = copysign(min(abs(v), (abs(g) + 0.5) * QUANTUM), v)
        steer = atan(WHEELBASE * omega / v)
        gain = self.left_gain if steer >= 0 else self.right_gain
        # The OEM casts the absolute PWM to int (floor). Offset by half a
        # count for round-to-nearest. Leave zero steering exactly centred.
        desired = max(-1.0, min(1.0, steer / gain + (radians(0.5 / 6) if steer else 0.0)))
        return x, x * tan(desired) / WHEELBASE

    def brake_distance(self, speed):
        _finite(speed)
        return abs(speed) * self.latency + speed * speed / (2 * self.deceleration)

    def seconds(self, metres, speed):
        """Rest-to-rest triangular/trapezoidal approximation, one start delay."""
        _finite(metres, speed)
        if metres <= 0 or not speed:
            raise ValueError("路程或可执行速度无效")
        inv = 1 / self.acceleration + 1 / self.deceleration
        peak = min(abs(speed), (2 * metres / inv) ** 0.5)
        return self.latency + metres / peak + 0.5 * peak * inv


def propagate(rear, velocity, steer, dt):
    """Exact circular arc of a rear-axle bicycle, including signed reverse."""
    x, y, yaw = rear
    _finite(x, y, yaw, velocity, steer, dt)
    if dt <= 0 or abs(steer) >= radians(89):
        raise ValueError("无效时间步或转角")
    ds = velocity * dt
    half = ds * tan(steer) / (2 * WHEELBASE)
    chord = ds * sin(half) / half if half else ds
    heading = yaw + 2 * half
    return (x + chord * cos(yaw + half), y + chord * sin(yaw + half),
            atan2(sin(heading), cos(heading)))
