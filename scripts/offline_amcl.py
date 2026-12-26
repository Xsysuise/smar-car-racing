"""Run `bash scripts/offline_amcl.sh --repeats 2` in the project root.

Each line reports one simulated straight segment followed by a 10 s dwell.
Compare --candidate in a second run. The sensor noise seeds are fixed, but
AMCL sampling and ROS scheduling can vary. P95 is over individual moving
frames, not independent trials. axis_blocks counts the covariance rejections
that would have stopped the controller. The truth trajectory continues through
them to expose errors. No planner, actuation, wheel slip, roll or pitch is
simulated. Rays use the same 2D map as the estimator, with no motion distortion.

Optional --g6-mask FILE.raw reuses only observed angular availability, cycling
in acquisition order. All ranges, timestamps and odometry stay synthetic.
A private AMCL sees even rejected masks for diagnosis. These experimental
observations must never be sent to the vehicle or used to permit navigation.

--rviz runs the actual short-lived desktop matcher on a stationary robot
instead. Its direct /scan is private even when the angular mask has gaps.
--turns baseline or --turns trial compares the live odometry profiles on
identical synthetic centre trajectories, including a reversing tight turn.
"""

import argparse
from collections import Counter
from functools import lru_cache
import json
import math
import os
from pathlib import Path
import subprocess
import sys
import time
from types import SimpleNamespace

import numpy as np
from PIL import Image
import yaml

import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan

from competition import course, check_map
from fusion.coverage import ScanQuality
from fusion.kinematics import centered_track_pose, center_to_rear, rear_to_center
from telemetry.matching import RaceMatcher
from telemetry.navigation import GRID, at_start
from telemetry.quality import MATCH_MIN, axis_issue
from telemetry.relocalize import Amcl, Relocation
from telemetry.view import Reader, grid_id


BEAMS = 1818
STEP = 2 * math.pi / (BEAMS - 1)
MOUNT = -0.042  # Nominal laser x from the vehicle model, not a measurement.
PARAMS = Path("/repo/amcl.yaml")


def wait(predicate, what, timeout=4):
    limit = time.monotonic() + timeout
    while not predicate():
        if time.monotonic() > limit:
            raise RuntimeError("Timed out waiting for " + what)
        time.sleep(0.004)


def tf(parent, child, stamp, x, y, yaw):
    t = TransformStamped()
    t.header.frame_id, t.child_frame_id, t.header.stamp = parent, child, stamp
    t.transform.translation.x, t.transform.translation.y = x, y
    q = t.transform.rotation
    q.z, q.w = math.sin(yaw / 2), math.cos(yaw / 2)
    return t


class World:
    """Sample rays at 1 cm intervals. Unknown cells contribute no returns."""

    def __init__(self):
        check_map.read_map()
        with Image.open(check_map.MAP_DIR / "map.pgm") as im:
            self.wall = np.asarray(im)[::-1] == 0

    @lru_cache(maxsize=8)
    def ranges(self, p):
        a = np.arange(BEAMS) * STEP - math.pi + p.yaw
        d = np.arange(0.1, 6.001, 0.01)[:, None]
        x = p.x + MOUNT * math.cos(p.yaw) + d * np.cos(a)
        y = p.y + MOUNT * math.sin(p.yaw) + d * np.sin(a)
        i = np.floor((x + 10) / 0.05).astype(int)
        j = np.floor((y + 10) / 0.05).astype(int)
        valid = (i >= 0) & (i < 384) & (j >= 0) & (j < 384)
        hits = valid & self.wall[np.clip(j, 0, 383), np.clip(i, 0, 383)]
        return np.where(hits.any(axis=0), d[hits.argmax(axis=0), 0] - 0.005, np.inf)


def g6_masks(path):
    """Decode complete turns. Use UART serialization only for the splitter clock."""
    import g6_partial as g6

    if path != Path("/g6.raw") or not path.is_file() or path.is_symlink() or BEAMS != g6.BEAMS:
        raise ValueError("Expected the read-only /g6.raw capture and matching angular grid")
    raw = bytearray(path.read_bytes())
    size = len(raw)
    turns = g6.Turns()
    masks = []
    for first, span, values in g6.packets(raw):
        end = (size - len(raw)) * 10 / g6.BAUD
        for ranges, _, _, _ in turns.feed(first, span, values, end):
            masks.append(np.asarray(ranges) > 0)
    if not masks:
        raise ValueError("No complete G6 turns in mask capture")
    return np.stack(masks)


class Trial:
    def __init__(self, masks=None):
        self.masks = masks
        self.mask_count = 0
        self.reasons = Counter()
        self.world = World()
        self.seconds = 100.0
        self.clock = rospy.Publisher("/clock", Clock, queue_size=1, latch=True)
        self.scans = rospy.Publisher("/scan", LaserScan, queue_size=2)
        topic = "/offline/g6_mask/scan" if masks is not None else "/fusion/scan"
        self.usable = rospy.Publisher(topic, LaserScan, queue_size=2)
        self.quality = ScanQuality()
        self.odometry = rospy.Publisher("/odometry/filtered", Odometry, queue_size=2)
        self.initial = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1)
        self.tf = tf2_ros.TransformBroadcaster()
        self.mount = tf2_ros.StaticTransformBroadcaster()
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.r = Reader(rospy, self.buffer)
        self.r.tf_error = tf2_ros.TransformException
        self.r.run = SimpleNamespace(key="offline", busy=False, revoked=False)
        self.r.conflict_until = 0
        self.amcl = Amcl(self.r)
        self.loc = Relocation(self.r, self.amcl, RaceMatcher(check_map.MAP_DIR), lambda: self.seconds)
        self.r.localization_guard = self.loc.guard
        self.subscriptions = [
            rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.r.localize),
            rospy.Subscriber("/map", OccupancyGrid, self.map),
        ]
        self.tick()
        self.mount.sendTransform(tf("base_footprint", "laser_frame", rospy.Time.now(), MOUNT, 0, 0))
        for name, args in (("map_server", [str(check_map.MAP_DIR / "map.yaml")]), ("amcl", ["scan:=" + topic])):
            subprocess.Popen(
                ["stdbuf","-oL","-eL","/opt/ros/noetic/lib/" + name + "/" + name, "__name:=" + name, *args],
                stdout=open("/tmp/" + name + ".log", "w"), stderr=subprocess.STDOUT,
            )
        wait(lambda: self.r.grid == GRID and self.usable.get_num_connections()
             and self.initial.get_num_connections(), "verified map, scan and pose connections")
        rospy.wait_for_service("/request_nomotion_update", timeout=3)
        self.amcl.check()

    def map(self, msg):
        self.r.grid = grid_id(msg)

    def tick(self):
        self.seconds = round(self.seconds + 0.1, 3)
        now = rospy.Time.from_sec(self.seconds)
        self.clock.publish(Clock(now))
        wait(lambda: rospy.get_time() >= self.seconds - 1e-6, "clock")
        return now

    def scan(self, truth, odom_x, yaw, speed, *, force=False, odom_y=0.):
        ranges = self.world.ranges(truth) + self.rng.normal(0, 0.008, BEAMS)
        ranges[self.rng.rand(BEAMS) < 0.03] = np.inf
        if self.masks is not None:
            ranges[~self.masks[self.mask_count % len(self.masks)]] = np.inf
            self.mask_count += 1
        now = self.tick()
        base = tf("odom", "base_footprint", now, odom_x, odom_y, yaw)
        # Give the TF message filter both brackets of the acquisition stamp.
        extra = tf("odom", "base_footprint", now + rospy.Duration(0.02), odom_x, odom_y, yaw)
        self.tf.sendTransform([base, extra])
        odom = Odometry()
        odom.header, odom.child_frame_id = base.header, base.child_frame_id
        odom.pose.pose.position.x = odom_x
        odom.pose.pose.position.y = odom_y
        odom.pose.pose.orientation = base.transform.rotation
        odom.twist.twist.linear.x = speed
        self.odometry.publish(odom)
        self.r.odometry(odom)
        if force:
            self.amcl.update()
        scan = LaserScan()
        scan.header.frame_id, scan.header.stamp = "laser_frame", now
        scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, STEP
        scan.range_min, scan.range_max = 0.1, 6.0
        scan.scan_time, scan.time_increment = 0.1, 0.1 / (BEAMS - 1)
        scan.ranges = ranges.tolist()
        self.r.scan(scan)
        self.scans.publish(scan)
        decision = self.quality.observe(now.to_sec(), scan)
        if self.masks is not None:
            # Test the missing directions independently of packet timing. Even
            # with ideal ray timing, production coverage checks still run here.
            self.reasons[decision.reason or "accepted"] += 1
            self.usable.publish(scan)
        elif decision.allowed:
            self.usable.publish(scan)
        elif force or self.r.run.busy:
            raise RuntimeError(f"scan rejected: {decision}")
        if force:
            wait(lambda: self.r.amcl and self.r.amcl[0].stamp == now, "new AMCL pose")
        time.sleep(0.009)
        return self.r.snapshot()

    def seed(self, p):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id, msg.header.stamp = "map", rospy.Time.now()
        msg.pose.pose.position.x, msg.pose.pose.position.y = p.x, p.y
        q = msg.pose.pose.orientation
        q.z, q.w = math.sin(p.yaw / 2), math.cos(p.yaw / 2)
        msg.pose.covariance[0] = msg.pose.covariance[7] = 0.12**2
        msg.pose.covariance[35] = 0.14**2
        self.initial.publish(msg)
        time.sleep(0.05)

    def case(self, name, start, displacement, speed, index):
        self.rng = np.random.RandomState(20261227 + index)
        self.r.run.key = str(index)
        self.r.run.busy = False
        for _ in range(25):
            self.scan(start, 0, 0, 0)
        if index == 0:
            self.scan(start, 0, 0, 0, force=True)
            for _ in range(100):
                f = self.scan(start, 0, 0, 0)
            print(json.dumps(dict(case="no_refresh", amcl_age_s=f["amcl_age"],
                                  issue=f["localization_issue"]), ensure_ascii=False))
        # Perturb the seed rather than leaking the true base pose to AMCL.
        self.seed(course.Pose(start.x + 0.06, start.y - 0.04, start.yaw + 0.05))
        matches = 0
        first = None
        for n in range(1, 31):
            f = self.scan(start, 0, 0, 0, force=True)
            estimate = self.r.amcl[2]
            score = self.loc.matcher.score(estimate, f["scan"])
            valid = (score >= MATCH_MIN and not f["localization_issue"]
                     and (name != "start" or at_start(estimate)))
            matches = matches + 1 if valid else 0
            if matches >= 3:
                first = n
                break
        if first is None:
            return dict(case=name, error="no matching seed")
        fixed = error(start, self.r.amcl[2])
        axis = (course.course(name[-1])[10] if name.startswith("reverse") else
                course.course("B")[2] if name == "ramp" else None)
        axis_blocks = 0
        self.r.run.busy = True
        moving, held, issues, ages, updates = [], [], set(), [], 0
        distance = 0.0
        steps = round(abs(displacement) / speed * 10)
        for i in range(steps + 100):
            velocity = math.copysign(speed, displacement) if i < steps else 0
            distance += velocity / 10
            truth = course.Pose(start.x + distance * math.cos(start.yaw),
                                start.y + distance * math.sin(start.yaw), start.yaw)
            # Integrated odometry has a 2% scale error and 0.015 rad/m yaw drift.
            before = self.loc.refresh_worker
            f = self.scan(truth, 1.02 * distance, 0.015 * distance, velocity)
            if self.loc.refresh_worker is not before:
                updates += 1
                self.loc.refresh_worker.join(1)
            if f["localization_issue"]:
                issues.add(f["localization_issue"])
            if axis and i < steps and axis_issue(f["amcl_covariance"], axis):
                axis_blocks += 1
            if f["scan_issue"] or not f["mapped"]:
                raise RuntimeError("invalid synthetic frame")
            if i >= steps:
                ages.append(f["amcl_age"])
            (moving if i < steps else held).append(error(truth, f["mapped"]))
        return dict(case=name, first_three=first, seed=fixed, axis_blocks=axis_blocks,
                    motion_frames=steps,
                    moving_p95=np.percentile(moving, 95, axis=0).round(2).tolist(),
                    stop_final=held[-1], held_p95=np.percentile(held, 95, axis=0).round(2).tolist(),
                    max_amcl_age_s=max(ages), updates=updates,
                    issues=sorted(issues))


def turn_case(trial, tight, repeat):
    """Inject wheel scale and heading errors at the axle before changing frames."""
    start = course.START
    trial.rng = np.random.RandomState(20261227 + repeat)
    trial.mask_count = 0
    for _ in range(14):
        trial.scan(start, 0, 0, 0)
    trial.seed(start)
    for _ in range(14):
        trial.scan(start, 0, 0, 0, force=True)
    x, y, t = center_to_rear((start.x, start.y, start.yaw))
    u = v = w = 0.
    errors, issues = [], Counter()
    for i in range(526 if tight else 476):
        reverse = tight and i >= 263
        j = 525 - i if reverse else i
        ds = -.008 if reverse else .008
        if tight:
            da = (.019 if reverse else -.019) if 160 <= j < 242 else 0.
            ds_odo, da_odo = ds * .973, da * .967 - .00012
        else:
            da = -.0091 if 146 <= j < 315 else 0.
            ds_odo, da_odo = ds * 1.025, da * 1.028 + .00007
        x += ds * math.cos(t + da/2)
        y += ds * math.sin(t + da/2)
        t += da
        u += ds_odo * math.cos(w + da_odo/2)
        v += ds_odo * math.sin(w + da_odo/2)
        w += da_odo
        truth = course.Pose(*rear_to_center((x, y, t)))
        ox, oy, yaw = centered_track_pose((u, v, w))
        f = trial.scan(truth, ox, yaw, ds * 10, odom_y=oy)
        errors.append(error(truth, trial.r.amcl[2]))
        issues[f.get("localization_issue") or "ok"] += 1
    return dict(case="tight_reverse" if tight else "approach", frames=len(errors),
                issues=issues, p95=np.percentile(errors, 95, axis=0).round(2).tolist())


def error(truth, estimate):
    p = course.Pose(*estimate)
    lateral = -(p.x - truth.x) * math.sin(truth.yaw) + (p.y - truth.y) * math.cos(truth.yaw)
    return [round(truth.distance(p) * 100, 2), round(math.degrees(truth.error(p)), 2),
            round(abs(lateral) * 100, 2)]


def preview_trials(masks, repeats):
    """Exercise the RViz wrapper including seed, timestamp pairing, TF and exit."""
    sys.path.insert(0, "/repo/rviz")
    from localization import Localization, inverse
    from console.maps import selection

    world = World()
    clock = rospy.Publisher("/clock", Clock, queue_size=1, latch=True)
    scans = rospy.Publisher("/scan", LaserScan, queue_size=2)
    mount = tf2_ros.StaticTransformBroadcaster()
    odom = tf2_ros.TransformBroadcaster()
    view = Localization(rospy.Publisher("/offline/display", OccupancyGrid, queue_size=1))
    stamp = rospy.Time(100)
    clock.publish(Clock(stamp))
    wait(lambda: rospy.Time.now() >= stamp, "simulated time")
    mount.sendTransform(tf("base_footprint", "laser_frame", stamp, MOUNT, 0, 0))
    truth = course.START
    failed = False
    for i in range(repeats):
        cfg = selection({"mode": "race"})
        sign = 1 if i % 2 == 0 else -1
        cfg.update(id=i+1, seed=[truth.x + sign*0.06, truth.y - sign*0.04, truth.yaw + sign*0.05])
        rng = np.random.RandomState(1500 + i)
        view.load(cfg)
        n = 0
        while view.matcher.running and not rospy.is_shutdown():
            stamp += rospy.Duration(0.1)
            clock.publish(Clock(stamp))
            odom.sendTransform([tf("odom", "base_footprint", stamp + rospy.Duration(dt), 0, 0, 0)
                                for dt in (0, 0.02)])
            scan = LaserScan()
            scan.header.frame_id, scan.header.stamp = "laser_frame", stamp
            scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi, math.pi, STEP
            scan.range_min, scan.range_max = 0.1, 6.0
            scan.scan_time = 0.1
            scan.time_increment = 0.0 if masks is not None else 0.1 / (BEAMS - 1)
            ranges = world.ranges(truth) + rng.normal(0, 0.008, BEAMS)
            ranges[rng.rand(BEAMS) < 0.03] = np.inf
            if masks is not None:
                ranges[~masks[(i*17 + n) % len(masks)]] = np.inf
            scan.ranges = ranges.tolist()
            scans.publish(scan)
            n += 1
            time.sleep(0.1)
        with view.lock:
            ok = view.verified and view.matcher.state == "done"
            failed |= not ok
            # The simulated base is stationary at odom origin. The next UI
            # refresh may not yet have projected the final odom offset.
            print(json.dumps(dict(trial=i+1, mode="rviz", state=view.matcher.state, frames=n,
                                  masked=masks is not None, score=view.quality,
                                  error=error(truth, inverse(view.offset)) if ok else None,
                                  autonomous_allowed=False)))
    if failed:
        raise SystemExit("RViz did not verify every synthetic start")


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--repeats", type=int, default=1)
    parser.add_argument("--g6-mask", type=Path,
                        help="Offline diagnostic only. Replay observed return masks on synthetic ranges.")
    profile = parser.add_mutually_exclusive_group()
    profile.add_argument("--turns", choices=("baseline", "trial"))
    profile.add_argument("--rviz", action="store_true", help="Stationary private desktop matcher")
    profile.add_argument("--candidate", action="store_true",
                        help="Compare a narrower hit model with more particles, offline only")
    args = parser.parse_args()
    if args.repeats < 1:
        parser.error("--repeats must be positive")
    if (os.getenv("ROS_MASTER_URI") != "http://127.0.0.1:11347"
            or os.getenv("ROS_HOSTNAME") != "127.0.0.1" or set(os.listdir("/sys/class/net")) != {"lo"}
            or not Path("/.dockerenv").exists() or not rospy.get_param("/use_sim_time")):
        raise SystemExit("Use the private offline_amcl.sh container")
    rospy.init_node("offline_amcl", disable_rosout=True)
    if args.rviz:
        return preview_trials(g6_masks(args.g6_mask) if args.g6_mask else None, args.repeats)
    params = yaml.safe_load(PARAMS.read_text())
    if args.turns == "trial":
        params.update(yaml.safe_load(PARAMS.with_name("amcl_trial.yaml").read_text()))
    if args.candidate:
        params.update(laser_sigma_hit=0.065, laser_max_beams=120, min_particles=700)
    print(json.dumps(dict(candidate=args.candidate, metrics=["position_cm", "yaw_deg", "lateral_cm"])))
    rospy.set_param("/amcl", params)
    masks = g6_masks(args.g6_mask) if args.g6_mask else None
    if masks is not None:
        print(json.dumps(dict(mode="offline_mask_only", mask_turns=len(masks),
                              mask_coverage=float(masks.mean()), autonomous_allowed=False,
                              note="独立 AMCL 仅用于离线诊断。真实单圈扫描会被生产门限拦截。",
                              synthetic_timing=True, sequential_cycling=True), ensure_ascii=False))
    trial = Trial(masks)
    if args.turns:
        for i in range(args.repeats):
            for tight in (False, True):
                print(json.dumps(dict(profile=args.turns, repeat=i+1, **turn_case(trial, tight, i)),
                                 ensure_ascii=False))
        return
    ramp = course.course("B")[1].target
    cases = [("start", course.START, 0.60, 0.12), ("ramp", ramp, 1.26, 0.14)]
    for bay in ("A", "B"):
        cases.append(("reverse_" + bay, course.course(bay)[9].target, -1.19, 0.07))
    for i in range(args.repeats):
        for j, case in enumerate(cases):
            row = trial.case(*case, i * len(cases) + j)
            print(json.dumps(dict(trial=i + 1, **row), ensure_ascii=False))
    if masks is not None:
        print(json.dumps(dict(masked_frames=trial.mask_count,
                              scan_gate_with_synthetic_timing=dict(trial.reasons),
                              autonomous_allowed=False), ensure_ascii=False))


if __name__ == "__main__":
    main()
