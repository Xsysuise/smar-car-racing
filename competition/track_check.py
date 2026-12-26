"""Offline geometry audit. Run python3 -m competition.track_check --help.

All distances are metres. Wheel centres and tyre span are from the Scorpio
silver/red URDF and straight wheel meshes (92.8 + 23.74 mm on each side).
Replace them with measurements for the actual chassis. This tool never sets
CALIBRATED and never reads from a running robot.

Use --registration run/calibration/candidates.json for a prior local fit.
At each end of the ramp, supply --deck CORRIDOR BOARD GAP with measured
widths and the gap to the inner wall. --steer is the maximum equivalent
wheel angle, not servo travel. With the original local map, check with
python3 -B -c "import doctest, competition.track_check as t; doctest.testmod(t)".

>>> free = map_grid()
>>> a, b = [rear_budget(course.course(bay)[10], free) for bay in "AB"]
>>> round(a[0], 3), round(b[0], 3), min(a[1], b[1]) > 0
(0.425, 0.43, True)
>>> abs(deck_margin((0.85, 0.43, 0), 0.23308, 0.315)[0] - 0.21) < 1e-9
True
>>> deck_margin((0.85, 0.23, 0), 0.23308, 0.315)[1] < 0
True
"""

import argparse
import json
from hashlib import sha256
from math import atan2, cos, degrees, hypot, isfinite, radians, sin, tan
from pathlib import Path

import yaml
from PIL import Image

from telemetry.navigation import GRID

from . import check_map, course, move_base, register

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "car_packages/scorpio_web_teleop/config/race"


def map_grid():
    """Verify original hashes and the trinary, bottom-up ROS map used at launch."""
    resolution, size, _, free = check_map.read_map()
    with Image.open(check_map.MAP_DIR / "map.pgm") as image:
        # These are the only three pixel values in the hash-checked original.
        pixels = image.tobytes()
        lookup = {254: 0, 0: 100, 205: 255}
        raw = bytes(
            lookup[p]
            for y in reversed(range(size[1]))
            for p in pixels[y * size[0] : (y + 1) * size[0]]
        )
    if resolution != course.RESOLUTION or sha256(raw).hexdigest() != GRID:
        raise ValueError("当前期末图与车端放行要求不一致")
    return free


def rear_budget(leg, free):
    """Depth to first non-free cells across the nominal rear_clear corridor.

    Project the rear check rectangle onto the wall normal. Negative reserve
    means an accepted pose can still put the wall inside the rear stop zone.
    """
    p = leg.target
    if p.yaw != 0:
        raise ValueError("库位已旋转，须重新核对墙线")
    cell = course.RESOLUTION
    u, v = p.pixel()
    width = 0.17  # lateral half-width in telemetry.navigation.rear_clear
    rows = [j for j in range(course.HEIGHT) if abs(j - v) * cell < width + cell / 2]
    wall = max(next(i for i in range(round(u), -2, -1) if (i, j) not in free) for j in rows)
    depth = p.x - (course.ORIGIN + (wall + 1) * cell)
    zone = 0.36 * cos(leg.heading) + width * sin(leg.heading)
    radius = move_base.profile(leg)["xy_goal_tolerance"]
    return depth, depth - zone - leg.tolerance, depth - zone - radius


def mouth_budget(leg, free):
    """Estimate a +X-facing bay entrance from the nearer divider's end cell."""
    p = leg.target
    if p.yaw != 0:
        raise ValueError("库位已旋转，须重新核对库口")
    u, v = map(round, p.pixel())
    ends = []
    for step in (-1, 1):
        row = next(
            j for j in range(v, -2 if step < 0 else course.HEIGHT + 1, step) if (u, j) not in free
        )
        end = next((i for i in range(u + 1, course.HEIGHT) if (i, row) in free), None)
        if end is None:
            raise ValueError("无法从当前地图估算库口")
        ends.append(course.ORIGIN + end * course.RESOLUTION)
    front = (course.LENGTH * cos(leg.heading) + course.WIDTH * sin(leg.heading)) / 2
    return min(ends), min(ends) - p.x - leg.tolerance - front


def deck_margin(deck, tyres, wheelbase):
    """Worst side margin with the candidate offset, wheel centres at ±wb/2."""
    corridor, plank, gap = deck
    if plank <= 0 or gap < 0 or plank + gap > corridor:
        raise ValueError("请核对通道宽度、木板宽度与内墙间隙")
    target = (corridor - plank) / 2 - gap
    swing = wheelbase / 2 * sin(course.RAMP_HEADING_LIMIT)
    remaining = (
        (plank - tyres) / 2 - abs(target - course.RAMP_INWARD) - course.RAMP_LATERAL_LIMIT - swing
    )
    return target, remaining


def audit(args):
    free = map_grid()
    teb, maps, amcl = [
        yaml.safe_load((CONFIG / (n + ".yaml")).read_text()) for n in ("teb", "costmap", "amcl")
    ]
    print("期末原件和 ROS 栅格摘要一致。以下为静态模型，不能代替实测")
    start = course.START
    if [amcl["initial_pose_" + k] for k in ("x", "y", "a")] != [start.x, start.y, start.yaw]:
        print("警告  AMCL 初值与比赛起点不符")
    if args.registration:
        result = json.loads(args.registration.read_text())
        legs = course.course("A")
        points = (("START", start), ("LOAD", legs[0].target), ("UNLOAD", legs[3].target))
        for name, pos in points:
            p = result["points"][name]
            print(
                f"{name} 相对配准参考点偏移 {1000 * hypot(p['x'] - pos.x, p['y'] - pos.y):.1f} mm"
            )
    print(f"轴距 {args.wheelbase:g} m，轮心距 {args.track:g} m，轮胎外沿 {args.tyres:g} m")
    if abs(teb["wheelbase"] - args.wheelbase) > 1e-6:
        print("警告  TEB 轴距与输入不符，请同时核对转向转换节点")
    footprint = teb["footprint_model"]["vertices"]
    if footprint != maps["footprint"]:
        print("警告  TEB 与代价地图足迹不一致")
    x, y = ([point[i] for point in footprint] for i in range(2))
    print(
        f"TEB 足迹 {max(x) - min(x):g} × {max(y) - min(y):g} m，代价地图另加边距 {maps['footprint_padding']:g} m"
    )
    if min(-min(x), max(x)) < args.length / 2 or min(-min(y), max(y)) < args.width / 2:
        print("警告  当前足迹不能覆盖输入的居中车身包络")
    if (args.length, args.width) != (course.LENGTH, course.WIDTH):
        print("警告  以下墙格余量仍使用课程路径的原车身假设，尺寸变化需重做扫掠")
    radius = teb["min_turning_radius"]
    if radius != course.MIN_TURNING_RADIUS:
        print("警告  TEB 与离线最小转弯半径不一致，检查时取较严格者")
    print(
        f"TEB 最小半径 {radius:.3f} m，需要等效转角 {degrees(atan2(args.wheelbase, radius)):.2f}°"
    )
    radius = max(radius, course.MIN_TURNING_RADIUS)
    if args.steer:
        physical = args.wheelbase / tan(radians(args.steer))
        print(f"输入转角对应最小半径 {physical:.3f} m")
        if physical > radius:
            print("警告  TEB 允许比输入转角更紧的弯")
        radius = max(radius, physical)
    for bay in "AB":
        legs = course.course(bay)
        rows = {row["key"]: row for row in course.inspect(bay)}
        turns = [(rows[leg.key]["radius"], leg.name) for leg in legs if rows[leg.key]["radius"]]
        tight, name = min(turns)
        centre = degrees(atan2(args.wheelbase, tight))
        inner = degrees(atan2(args.wheelbase, tight - args.track / 2))
        print(f"{bay} 库最紧弯 {name} {tight:.3f} m，等效转角 {centre:.2f}°，理想内轮 {inner:.2f}°")
        for leg in legs:
            row = rows[leg.key]
            if row["conflicts"]:
                print(f"警告  {leg.name} 预演路径覆盖非空闲格")
            if row["radius"] and row["radius"] < radius:
                print(f"警告  {leg.name} 预演半径 {row['radius']:.3f} m 小于 {radius:.3f} m")
        for index in [2, 10] if bay == "A" else [10]:
            leg = legs[index]
            sides = register.margins(course.traces(bay)[index], free)
            if None in sides:
                print(f"警告  {leg.name} 中线已有冲突")
                continue
            remaining = min(sides) - leg.axis_limit - course.LENGTH / 2 * sin(leg.heading)
            print(
                f"{leg.name} 扣除横偏和车角摆幅后侧向余量约 {1000 * remaining:.1f} mm，未扣定位误差"
            )
        depth, fsm, planner = rear_budget(legs[10], free)
        print(
            f"{bay} 库后墙距目标中心 {depth:.3f} m，按最大允许航向投影，"
            f"FSM 和 TEB 位置容差下的后向余量分别为 {1000 * fsm:.1f} 和 {1000 * planner:.1f} mm"
        )
        if fsm < course.RESOLUTION:
            print("警告  后向余量不足一格，须实测后方扫描覆盖、停车误差及地贴边界")
        if bay == "B":
            x, front = mouth_budget(legs[10], free)
            print(
                f"B 库隔板推算库口 X {x:.3f} m，扣除位置与航向误差后车头余量 {1000 * front:.1f} mm"
            )
            if front <= 0:
                print("警告  B 库候选停点无法保证车头在推算库口以内")
    if args.deck:
        offset, margin = deck_margin(args.deck, args.tyres, args.wheelbase)
        print(f"理论向内偏移 {offset:.3f} m，现路线轮胎单侧余量约 {margin * 1000:.1f} mm")
        if margin <= 0:
            print("警告  现路线存在轮胎落板风险")
    else:
        print("坡板宽度未知。坡头、坡尾分别使用 --deck 通道宽 板宽 内墙间隙 复算")


def main():
    p = argparse.ArgumentParser(description="离线检查，尺寸均以米计。所有默认尺寸均为候选值")
    for key, default in (
        ("length", course.LENGTH),
        ("width", course.WIDTH),
        ("wheelbase", 0.315),
        ("track", 0.1856),
        ("tyres", 0.23308),
    ):
        p.add_argument("--" + key, type=float, default=default)
    p.add_argument("--registration", type=Path, help="competition.register 导出的对照 JSON")
    p.add_argument("--steer", type=float, help="实测最大等效前轮转角，单位度，取左右较小值")
    p.add_argument("--deck", nargs=3, type=float, metavar=("CORRIDOR", "BOARD", "GAP"))
    args = p.parse_args()
    if (
        not all(
            isfinite(v) and v > 0
            for v in (args.length, args.width, args.wheelbase, args.track, args.tyres)
        )
        or not args.track <= args.tyres <= args.width
        or args.wheelbase > args.length
        or (args.steer is not None and not 0 < args.steer < 90)
        or (args.deck and not all(map(isfinite, args.deck)))
    ):
        p.error("输入尺寸或转角无效")
    try:
        audit(args)
    except (OSError, ValueError, KeyError) as exc:
        p.error(str(exc))


if __name__ == "__main__":
    main()
