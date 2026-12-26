"""只读复核本机 V4 标定和刚体配准结果。运行 python3 -m competition.verify_reference。"""

import argparse
import json
import sys
from base64 import b64decode
from hashlib import sha256
from io import BytesIO
from math import cos, isfinite, remainder, sin, tau
from pathlib import Path

from PIL import Image

from . import baseline, check_map, course

PRIVATE = Path(__file__).resolve().parents[1] / "run/reference"
DATA = PRIVATE / "v4"
FIT = PRIVATE / "v4-fit.json"
HASHES = {
    "map.pgm": "22a802187387252a330f0ef442e184b8c564e18905e6252dd171d3f8ce8f41eb",
    "map.yaml": "964566f958dbee800d2e9961cb438476218526f4363b5fe550b9ea962efe584b",
    "route.json": "ff25abb2fb6059744662cebc562ad2a0be4da02badeb0254bcbe8c071180a485",
    "waypoints_12.json": "24c4aa464a6156f9750c32c650f714fab2d9e0406f2967862ab6632086012d8b",
}


def load_reference(folder, fit=FIT):
    params = json.loads(fit.read_text(encoding="utf-8"))
    dx, dy, angle = (float(params[key]) for key in ("dx_m", "dy_m", "yaw_rad"))
    if not all(map(isfinite, (dx, dy, angle))):
        raise ValueError("无效配准参数")
    c, s = cos(angle), sin(angle)

    def project(x, y, yaw):
        return baseline.Pose(dx + x*c - y*s, dy + x*s + y*c, remainder(yaw + angle, tau))

    files = {}
    for name, expected in HASHES.items():
        data = (folder / name).read_bytes()
        if sha256(data).hexdigest() != expected:
            raise ValueError(f"V4 文件校验失败 {name}")
        files[name] = data
    route = json.loads(files["route.json"])
    meta = json.loads(files["waypoints_12.json"])
    grid = b64decode(route["map"], validate=True)
    # 已锁定的 PGM 仅含三种灰度。ROS 栅格首行对应图片最下方。
    with Image.open(BytesIO(files["map.pgm"])) as image:
        pixels = image.tobytes()
        values = {0: 100, 205: 255, 254: 0}
        cells = bytes(
            values[p]
            for y in reversed(range(image.height))
            for p in pixels[y * image.width : (y + 1) * image.width]
        )
    digest = sha256(grid).hexdigest()
    if (
        grid != cells
        or len(grid) != 384**2
        or digest != route["hash"]
        or digest != meta["map_sha256_int8"]
        or meta["map_pgm_sha256"] != HASHES["map.pgm"]
    ):
        raise ValueError("V4 内嵌栅格与地图不一致")

    path, marks = route["path"], route["points"]
    if (
        len(path) != 4114
        or len(path) != meta["path_samples"]
        or len(marks) != 13
        or marks != sorted(set(marks))
        or marks != meta["point_indices"]
        or marks[0] != 0
        or marks[-1] >= len(path)
        or len(meta["points"]) != 13
        or set(baseline.REFERENCE) != set(range(1, 14))
    ):
        raise ValueError("V4 样点数、目标点数或索引不一致")
    poses = [project(*row[:3]) for row in path]
    if not all(isfinite(v) for p in poses for v in (p.x, p.y, p.yaw)):
        raise ValueError("配准后存在无效位姿")
    for number, index in enumerate(marks, 1):
        item = meta["points"][str(number)]
        sample = course.Pose(*path[index][:3])
        saved = course.Pose(*item["pose"])
        if (
            item["index"] != index
            or sample.distance(saved) > 1e-6
            or sample.error(saved) > 1e-6
            or path[index][2:] != [item["heading_unwrapped"], item["curvature"]]
        ):
            raise ValueError(f"V4 第 {number} 点与轨迹样点不一致")
        # 基准来自点表，轨迹则始终保留原始样点精度。
        p = project(*item["pose"])
        if (
            baseline.Pose(round(p.x, 6), round(p.y, 6), round(p.yaw, 6))
            != baseline.REFERENCE[number]
        ):
            raise ValueError(f"第 {number} 点配准后与本组基准不一致")
    return poses, marks


def report(folder, fit=FIT):
    resolution, size, _, free = check_map.read_map()
    if resolution != course.RESOLUTION or size != (384, course.HEIGHT):
        raise ValueError("期末地图规格与车身栅格检查不匹配")
    poses, marks = load_reference(folder, fit)
    print("期末地图、V4 四文件、内嵌栅格及 13 个配准点校验通过")
    print("区间     挡位    长度       车身与非空闲格重叠的样点数 / 总样点数")
    total = hits = 0
    # 每段含起点、不含终点，末段补回起点的闭合边，各样点仅统计一次。
    for n, (start, end) in enumerate(zip(marks, marks[1:] + [len(poses)]), 1):
        reverse = 9 <= n < 13
        length = count = 0
        for i in range(start, end):
            a, b = poses[i], poses[(i + 1) % len(poses)]
            length += a.distance(b)
            count += course.overlaps(a, free)
            along = (b.x - a.x) * cos(a.yaw) + (b.y - a.y) * sin(a.yaw)
            if along * (-1 if reverse else 1) < -1e-6:
                print(
                    f"  样点 {i}→{(i + 1) % len(poses)} 与挡位反向，纵向位移 {along * 100:.2f} cm"
                )
        total += length
        hits += count
        print(
            f"{n:02}→{n % 13 + 1:02}    {'倒车' if reverse else '前进'}    "
            f"{length:.3f} m    {count}/{end - start}"
        )
    print(
        f"闭环 {total:.3f} m，重叠 {hits}/{len(poses)} 个样点。"
        f"按 {course.LENGTH:.2f} × {course.WIDTH:.2f} m 车身静态检查，结果不代表实车放行。"
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--data", type=Path, default=DATA, help="本地 V4 data 目录")
    parser.add_argument("--fit", type=Path, default=FIT, help="本地刚体配准 JSON")
    args = parser.parse_args()
    try:
        report(args.data, args.fit)
    except (OSError, ValueError, KeyError, TypeError, IndexError) as exc:
        print(f"标定核验失败，{exc}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
