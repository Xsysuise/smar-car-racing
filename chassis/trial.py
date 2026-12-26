"""Isolated 10 Hz rear-axle simulation using Mission and static map geometry.

No ROS. The reference tracker here uses the simulated pose and is not TEB.
No pose reset between segments. Integer motor gears and PWM are evaluated at
every tick, including braking and the transition into reverse.
"""

import argparse
import json
from bisect import bisect_right
from math import atan2, cos, sin, tan

from competition import course
from competition.check_map import read_map
from competition.mission import LIMIT, Mission, Reading, TERMINAL
from fusion.kinematics import WHEELBASE, rear_to_center
from .lab import rear, rear_curve, xyz
from .model import Chassis, PERIOD, propagate


def angle(x):
    return atan2(sin(x), cos(x))


class SimulatedBase:
    def __init__(self, model, feedback):
        self.model = model
        self.feedback = feedback
        self.rear = xyz(rear(course.START))
        self.speed = self.yaw_rate = self.metres = 0.
        self.state = "IDLE"
        self.legs = []
        self.leg = None

    @property
    def pose(self):
        return course.Pose(*rear_to_center(self.rear))

    def send(self, leg):
        if self.state == "ACTIVE" or self.speed:
            raise RuntimeError("仿真车未停稳")
        if self.leg == leg:
            # A retry cannot repair the final pose with this fixed reference.
            self.state = "ABORTED"
            return
        self.leg = leg
        self.path = rear_curve(leg.start, leg)
        self.arc = [0.]
        for a, b in zip(self.path, self.path[1:]):
            self.arc.append(self.arc[-1] + a.distance(b))
        self.index = 0
        self.state = "ACTIVE"
        self.legs.append(dict(key=leg.key, distance_m=0., steps=0))

    def cancel(self):
        self.state = "CANCELLED"

    def result(self):
        return self.state

    def command(self):
        if self.state != "ACTIVE":
            return 0., 0.
        leg = self.leg
        direction = -1 if leg.speed < 0 else 1
        x, y, yaw = self.rear
        # Progress is monotone even close to self-intersections. No teleporting
        # back to the nominal starting position at a stop or direction switch.
        stop = bisect_right(self.arc, self.arc[self.index] + 0.25)
        self.index = min(range(self.index, stop), key=lambda i:
                         (self.path[i].x - x)**2 + (self.path[i].y - y)**2)
        a = self.path[self.index]
        along = ((x - a.x) * cos(a.yaw) + (y - a.y) * sin(a.yaw)) * direction
        remaining = self.arc[-1] - self.arc[self.index] - along
        # Brake distance excludes the actuator delay here. Startup and decision
        # quantization are represented by the 10 Hz tick, no hidden extra travel.
        coast = self.speed**2 / (2 * self.model.deceleration)
        if remaining <= coast + max(0.004, abs(self.speed) * PERIOD / 2):
            if not self.speed:
                self.state = "SUCCEEDED"
            return 0., 0.
        if self.index + 1 >= len(self.path):
            return 0., 0.
        b = self.path[self.index + 1]
        curvature = direction * angle(b.yaw - a.yaw) / a.distance(b)
        if self.feedback:
            lateral = -(x - a.x) * sin(a.yaw) + (y - a.y) * cos(a.yaw)
            curvature -= 14 * lateral + direction * 7 * angle(yaw - a.yaw)
        curvature = max(-1 / course.MIN_TURNING_RADIUS, min(1 / course.MIN_TURNING_RADIUS, curvature))
        return self.model.compensate(leg.speed, leg.speed * curvature)

    def advance(self):
        v, w = self.command()
        out = self.model.predict(v, w)
        accel = self.model.acceleration if v else self.model.deceleration
        old = self.speed
        self.speed += max(-accel * PERIOD, min(accel * PERIOD, out.speed - old))
        average = (old + self.speed) / 2
        self.rear = propagate(self.rear, average, out.steer, PERIOD)
        self.metres += average * PERIOD
        self.yaw_rate = self.speed * tan(out.steer) / WHEELBASE
        if not self.legs:
            return
        row = self.legs[-1]
        row["steps"] += 1
        row["distance_m"] += average * PERIOD
        row["error_m"] = self.pose.distance(self.leg.target)
        row["yaw_error_rad"] = self.pose.error(self.leg.target)


def simulate(bay, free, *, feedback=True, model=None, fault=None):
    base = SimulatedBase(model or Chassis(), feedback)
    mission = Mission(bay, base)
    intersections = 0

    def reading(tick):
        nonlocal intersections
        hit = course.overlaps(base.pose, free)
        intersections += int(hit)
        rear_ok = not (fault == "rear" and mission.leg.key == "turn" and base.speed < 0)
        return Reading(base.pose, base.speed, base.yaw_rate, base.metres, 0.02, 0.08, 0.02,
                       True, True, True, rear_ok, blocked=hit, scan_seq=tick + 1)

    mission.start(0., reading(0))
    for i in range(1, int((LIMIT + 5) / PERIOD)):
        if mission.state in TERMINAL:
            break
        base.advance()
        mission.tick(i * PERIOD, reading(i))
    return dict(bay=bay, feedback=feedback, fault=fault, state=mission.state, detail=mission.reason,
                last=mission.leg.key, elapsed_s=round(mission.elapsed, 2),
                retries=[e["message"] for e in mission.events if e["state"] == "RETRY"],
                reverse_parking_m=mission.reverse, hits=intersections, final_speed=base.speed,
                legs=base.legs, autonomous_allowed=False)


def main():
    parser = argparse.ArgumentParser(description="在期末栅格上连续模拟，逐段交给实际比赛状态机验收")
    parser.add_argument("--bay", choices=("A", "B"))
    args = parser.parse_args()
    free = read_map()[3]
    rows = [simulate(bay, free, feedback=feedback, fault=fault)
            for bay in (args.bay or "AB")
            for feedback, fault in ((False, None), (True, None), (True, "rear"))]
    print(json.dumps(rows, indent=2, ensure_ascii=False, allow_nan=False))


if __name__ == "__main__":
    main()
