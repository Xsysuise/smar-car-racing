"""Deterministic navigation double. Never imports ROS or sends network traffic."""

import argparse
import json
from bisect import bisect_right
from dataclasses import replace
from math import atan2, cos, degrees, sin, sqrt

from .course import MIN_TURNING_RADIUS, START, Pose, traces, detour, inspect, check_detour
from .mission import LIMIT, Mission, Reading, TERMINAL

SCENARIOS = {
    "normal": "标准流程",
    "detour": "内场障碍重规划",
    "alignment": "坡前对正失败",
    "scan": "坡道断扫终止",
    "dropout": "普通路段断扫恢复",
    "takeover": "控制权被接管",
    "rear": "倒库后方受阻",
    "slip": "倒车里程不足",
    "timeout": "装货段超时",
}
STEP = 0.1


class VirtualCar:
    def __init__(self, bay, scenario):
        self.paths = traces(bay)
        self.scenario = scenario
        self.pose = START
        self.speed = self.turn = self.travel = 0.0
        self.status = "IDLE"
        self.calls = []
        self.time = 0.0
        self.cancel_count = 0
        self.frame = 1

    def send(self, leg):
        resume = self.status == "CANCELLED" and self.calls[-1:] == [leg.key]
        self.leg = leg
        self.time = 0.0
        if not resume:
            self.distance = 0.0
        index = self.mission.index
        self.path = self.paths[index]
        self.calls.append(leg.key)
        self.status = "ACTIVE"
        if self.scenario == "detour" and leg.key == "inner":
            if self.calls.count(leg.key) == 1:
                self.status = "ABORTED"
            else:
                self.path = detour()
        self.arc = [0.0]
        for a, b in zip(self.path, self.path[1:]):
            self.arc.append(self.arc[-1] + a.distance(b))

    def cancel(self):
        self.cancel_count += 1
        self.status = "CANCELLED"
        self.speed = self.turn = 0.0

    def result(self):
        return self.status

    def observe(self):
        key = getattr(getattr(self, "leg", None), "key", "")
        inject = self.time >= 2
        # Simulate a single missing interval. The observation clock advances
        # during cancellation even though the robot is stationary.
        missing = self.scenario == "dropout" and 12 < self.frame <= 24
        age = 0.08 + (self.frame - 12) * STEP if missing else 0.08
        return Reading(
            self.pose,
            self.speed,
            self.turn,
            self.travel,
            0.02,
            1.0 if self.scenario == "scan" and key == "cross" and inject else age,
            0.03,
            not (self.scenario == "takeover" and inject),
            True,
            True,
            not (self.scenario == "rear" and key == "park" and inject),
            scan_seq=12 if missing else self.frame,
        )

    def advance(self):
        self.frame += 1
        if self.status != "ACTIVE":
            return
        self.time += STEP
        if self.scenario == "timeout":
            return
        leg, path = self.leg, self.path
        if self.scenario == "alignment" and leg.key == "entry" and self.calls.count("entry") > 1:
            self.status = "SUCCEEDED"
            return
        remain = self.arc[-1] - self.distance
        limit = abs(leg.speed)
        speed = min(limit, abs(self.speed) + 0.35 * STEP, sqrt(0.6 * remain), remain / STEP)
        self.speed = speed if leg.speed > 0 else -speed
        self.distance += speed * STEP
        if not (self.scenario == "slip" and leg.key == "park"):
            self.travel += self.speed * STEP
        i = min(len(path) - 1, bisect_right(self.arc, self.distance))
        t = (self.distance - self.arc[i - 1]) / (self.arc[i] - self.arc[i - 1])
        a, b = path[i - 1], path[i]
        dyaw = atan2(sin(b.yaw - a.yaw), cos(b.yaw - a.yaw))
        p = Pose(a.x + (b.x - a.x) * t, a.y + (b.y - a.y) * t, a.yaw + dyaw * t)
        if self.scenario == "alignment" and leg.key == "entry":
            p = replace(p, y=p.y + 0.09 * self.distance / self.arc[-1])
        self.turn = atan2(sin(p.yaw - self.pose.yaw), cos(p.yaw - self.pose.yaw)) / STEP
        self.pose = p
        if self.arc[-1] - self.distance < 1e-8:
            self.status = "SUCCEEDED"
            self.speed = self.turn = 0.0


class Rehearsal:
    def __init__(self, bay, scenario="normal"):
        if scenario not in SCENARIOS:
            raise ValueError("未知演练情景")
        self.scenario = scenario
        self.car = VirtualCar(bay, scenario)
        self.mission = Mission(bay, self.car)
        self.car.mission = self.mission
        self.steps = 0
        self.mission.start(0.0, self.car.observe())

    def step(self, abort=False):
        if self.mission.state in TERMINAL:
            return
        self.steps += 1
        if not abort:
            self.car.advance()
        self.mission.tick(self.steps / 10, self.car.observe(), abort)

    def snapshot(self):
        m, c = self.mission, self.car
        p = c.pose
        return dict(
            time=round(m.elapsed, 2),
            index=m.index,
            state=m.state,
            attempt=m.attempt,
            bay=m.bay,
            scenario=self.scenario,
            reason=m.reason,
            speed=round(c.speed, 3),
            x=round(p.x, 3),
            y=round(p.y, 3),
            angle=round(degrees(p.yaw), 2),
            pixel=[round(z, 3) for z in p.pixel()],
            reverse=round(m.reverse, 3),
            error=round(p.distance(m.leg.target), 3),
            scan=c.observe().scan_age,
            done=m.state in TERMINAL,
            events=list(m.events),
        )

    def finish(self):
        while self.mission.state not in TERMINAL:
            if self.steps > (LIMIT + 5) * 10:
                raise RuntimeError("任务超出终止窗口")
            self.step()
        return self.snapshot()


def main():
    parser = argparse.ArgumentParser(description="期末赛静态演练，不连接 ROS")
    parser.add_argument("--bay", required=True, choices=["A", "B"])
    parser.add_argument("--scenario", choices=SCENARIOS, default="normal")
    parser.add_argument("--verify", action="store_true", help="强制校验本地原图和预演路径")
    args = parser.parse_args()
    report = {}
    if args.verify:
        rows = inspect(args.bay)
        if (
            any(
                r["conflicts"] or (r["radius"] is not None and r["radius"] < MIN_TURNING_RADIUS)
                for r in rows
            )
            or not check_detour()
        ):
            parser.error("预演路径未通过静态检查")
        report["geometry"] = rows
    report["result"] = Rehearsal(args.bay, args.scenario).finish()
    print(json.dumps(report, indent=2, ensure_ascii=False))
    return 0 if report["result"]["state"] == "FINISHED" else 1


if __name__ == "__main__":
    raise SystemExit(main())
