"""Audit both courses with an offline drive model. Never writes a race profile."""

import argparse
import json
from dataclasses import replace
from math import atan2, cos, sin
from pathlib import Path

from competition import course
from competition.check_map import read_map
from competition.mission import LIMIT
from competition.move_base import profile
from fusion.kinematics import center_to_rear, rear_to_center
from .model import Chassis, PERIOD, propagate


def xyz(p):
    return p.x, p.y, p.yaw


def rear(p):
    return course.Pose(*center_to_rear(xyz(p)))


def rear_curve(start, leg):
    """Fit the original endpoint tangents at the rear axle, preserving centre goals."""
    adjusted = replace(leg, target=rear(leg.target), via=tuple((rear(p), h) for p, h in leg.via))
    return course.preview_curve(rear(start), adjusted)


def commands(model, path, requested):
    """Open-loop steering test. Resample at the OEM motor period, no pose resets."""
    from bisect import bisect_right

    actual = model.predict(*model.compensate(requested, 0)).speed
    if not actual:
        raise ValueError("本段速度低于起步档")
    arc = [0.0]
    for a, b in zip(path, path[1:]):
        arc.append(arc[-1] + a.distance(b))
    progress = 0.0
    last = path[0].yaw
    while progress < arc[-1] - 1e-9:
        step = min(abs(actual) * PERIOD, arc[-1] - progress)
        progress += step
        j = min(len(path) - 1, bisect_right(arc, progress))
        a, b = path[j - 1:j + 1]
        t = (progress - arc[j - 1]) / (arc[j] - arc[j - 1])
        yaw = a.yaw + t * atan2(sin(b.yaw - a.yaw), cos(b.yaw - a.yaw))
        delta = atan2(sin(yaw - last), cos(yaw - last))
        last = yaw
        omega = delta * abs(requested) / step
        yield step / abs(actual), omega


def follow(model, path, requested, compensate=True):
    rear_pose = xyz(path[0])
    yield course.Pose(*rear_to_center(rear_pose))
    for dt, omega in commands(model, path, requested):
        cmd = model.compensate(requested, omega) if compensate else (requested, omega)
        out = model.predict(*cmd)
        rear_pose = propagate(rear_pose, out.speed, out.steer, dt)
        yield course.Pose(*rear_to_center(rear_pose))


def audit(bay, model, free):
    start = course.START
    results = []
    for leg, original in zip(course.course(bay), course.traces(bay)):
        path = rear_curve(start, leg)
        length = sum(a.distance(b) for a, b in zip(original, original[1:]))
        drive = model.predict(*model.compensate(leg.speed, 0))
        dwell = max(0.30, leg.dwell)
        elapsed = model.seconds(length, drive.speed) + dwell
        radius = course.minimum_radius(path)
        limit = profile(leg)["min_turning_radius"]
        trace = tuple(follow(model, path, leg.speed))
        uncorrected = tuple(follow(model, path, leg.speed, False))
        geometry = [course.Pose(*rear_to_center(xyz(p))) for p in path]
        results.append(dict(
            key=leg.key, metres=length, requested=leg.speed, gear=drive.gear,
            nominal_mps=drive.speed, ideal_s=length / abs(leg.speed),
            gear_s=length / abs(drive.speed), estimate_s=elapsed,
            margin_s=leg.timeout - elapsed, brake_m=model.brake_distance(drive.speed),
            rear_radius_m=radius, radius_limit_m=limit, tight=radius is not None and radius < limit,
            reference_hits=sum(course.overlaps(p, free) for p in geometry),
            open_loop_hits=sum(course.overlaps(p, free) for p in trace),
            stock_end_m=uncorrected[-1].distance(leg.target),
            end_m=trace[-1].distance(leg.target), end_rad=trace[-1].error(leg.target),
        ))
        start = leg.target
    totals = {key: sum(row[key] for row in results)
              for key in ("metres", "ideal_s", "gear_s", "estimate_s")}
    return dict(bay=bay, **totals, reserve_s=LIMIT - totals["estimate_s"], legs=results)


def main():
    parser = argparse.ArgumentParser(description="离线检查电机档位、后轴曲线、限时与车身扫掠")
    parser.add_argument("--calibration", type=Path, help="实测标定 JSON，不回写车辆")
    args = parser.parse_args()
    model = Chassis(**json.loads(args.calibration.read_text())) if args.calibration else Chassis()
    free = read_map()[3]
    print(json.dumps(dict(offline=True, model=vars(model),
                          routes=[audit(b, model, free) for b in "AB"]), allow_nan=False, indent=2))


if __name__ == "__main__":
    main()
