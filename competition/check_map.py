"""期末地图离线核验。只读本地文件，不导入 ROS，不生成导航目标。"""

from collections import Counter, deque
from hashlib import sha256
from math import ceil, hypot
from pathlib import Path

import yaml
from PIL import Image


MAP_DIR = Path(__file__).resolve().parent / "map"
PGM_HASH = "08c3f11ebeed3ee70abc01d60fba5d4293c0a5e5fad741ffd7e8dde6342a2d73"
YAML_HASH = "3fa53e36f127a6e8975ed9e0e65e406833ab06b33aab473440ea74e7e453df85"

# 根据本次 PGM 的墙体选取通道截面。像素从左上角计，非赛场标志中心。
PROBES = {
    "起始侧开阔区": (178, 75),
    "装货侧通道": (219, 126),
    "坡道侧通道": (175, 178),
    "卸货侧通道": (131, 146),
    "回程内场": (180, 141),
    "库前开阔区": (155, 79),
}


def read_map():
    path = MAP_DIR / "map.yaml"
    if sha256(path.read_bytes()).hexdigest() != YAML_HASH:
        raise ValueError("地图元数据与期末原件不符，请重新核对分辨率、原点和图像路径")
    info = yaml.safe_load(path.read_text(encoding="utf-8"))
    image_path = path.parent / info["image"]
    if sha256(image_path.read_bytes()).hexdigest() != PGM_HASH:
        raise ValueError("图像与期末原件不符，不能沿用本图的采样点")
    with Image.open(image_path) as image:
        counts = Counter(image.getdata())
        free = {(i % image.width, i // image.width)
                for i, value in enumerate(image.getdata())
                if 1 - value / 255 < info["free_thresh"]}
        return info["resolution"], image.size, counts, free


def erode(free, resolution, radius):
    """仅保留圆盘不侵入非空闲栅格的中心。距离算到格子边缘。"""
    margin = ceil(radius / resolution)
    offsets = [(i, j) for i in range(-margin, margin + 1)
               for j in range(-margin, margin + 1)
               if hypot(max(abs(i) - .5, 0), max(abs(j) - .5, 0)) * resolution < radius]
    return {(u, v) for u, v in free
            if all((u + i, v + j) in free for i, j in offsets)}


def connected(cells, start):
    if start not in cells:
        return set()
    seen = {start}
    queue = deque([start])
    while queue:
        u, v = queue.popleft()
        for p in ((u+1, v), (u-1, v), (u, v+1), (u, v-1)):
            if p in cells and p not in seen:
                seen.add(p)
                queue.append(p)
    return seen


def main():
    resolution, size, counts, free = read_map()
    print(f"原件校验通过，{size[0]} × {size[1]}，{resolution:g} m/格")
    print(f"空闲 {len(free)}，占用 {counts[0]}，未知 {counts[205]}")
    for name, (u, v) in PROBES.items():
        if (u, v) not in free:
            raise ValueError(f"{name}采样点异常")
        if "通道" in name:
            du, dv = (0, 1) if name == "坡道侧通道" else (1, 0)
            width = 1
            for sign in (-1, 1):
                step = 1
                while (u + sign * step * du, v + sign * step * dv) in free:
                    width += 1
                    step += 1
            print(f"{name} · 截面 ({u}, {v}) 空闲 {width} 格，{width * resolution:.2f} m")
    for radius in (0.34, 0.40, 0.45):
        cells = erode(free, resolution, radius)
        reached = connected(cells, PROBES["起始侧开阔区"])
        missing = [name for name, p in PROBES.items() if p not in reached]
        print(f"试算半径 {radius:.2f} m，连通采样区 {len(PROBES) - len(missing)}/{len(PROBES)}，"
              f"未连通区域 {'、'.join(missing) or '无'}")
    print("仅检验四邻域静态连通性。未检查转向约束、坡面、移动障碍及停车区。")


if __name__ == "__main__":
    main()
