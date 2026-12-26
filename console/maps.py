"""Parse a user-selected ROS trinary map in memory. Never open paths from YAML."""

import base64
from io import BytesIO
import math
from pathlib import Path

import yaml
from PIL import Image, UnidentifiedImageError

from competition import check_map
from competition.course import START

MAX_BYTES = 4 * 1024 * 1024
START_POSE = [round(START.x, 5), round(START.y, 5), START.yaw]


def number(x):
    if type(x) not in (int, float) or not -1e5 <= x <= 1e5 or not math.isfinite(x):
        raise ValueError("地图参数必须是有限数值")
    return float(x)


def read_grid(meta, raw):
    if not isinstance(meta, str) or len(meta) > 8192 or len(raw) > MAX_BYTES:
        raise ValueError("地图文件过大")
    try:
        cfg = yaml.safe_load(meta)
        if not isinstance(cfg, dict) or cfg.get("mode", "trinary") != "trinary":
            raise ValueError("仅支持 ROS trinary 地图")
        resolution = number(cfg["resolution"])
        origin = list(map(number, cfg["origin"]))
        negate = cfg.get("negate", 0)
        occupied, free = number(cfg["occupied_thresh"]), number(cfg["free_thresh"])
        if not (
            0 < resolution <= 10
            and len(origin) == 3
            and abs(origin[2]) < 1e-6
            and negate in (0, 1)
            and 0 <= free < occupied <= 1
        ):
            raise ValueError("请检查分辨率、阈值和原点，AMCL 需要原点角度为 0")
        # ROS Noetic on the vehicle ships a Pillow without open(formats=...).
        # Restrict by signature before dispatch, then verify the decoder.
        if not raw.startswith((b"P5", b"\x89PNG\r\n\x1a\n")):
            raise ValueError("请选择二进制 PGM 或 PNG")
        with Image.open(BytesIO(raw)) as im:
            if im.format not in ("PPM", "PNG"):
                raise ValueError("地图格式无效")
            w, h = im.size
            if not (2 <= w <= 4096 and 2 <= h <= 4096 and w * h <= MAX_BYTES):
                raise ValueError("地图边长最多 4096 像素、总计最多 4194304 个栅格")
            if im.mode not in ("L", "RGB", "1"):
                raise ValueError("请使用无透明通道的 8 位地图")
            # ROS grids start at the lower left. PGM rows start at the upper left.
            pixels = (
                im.convert("L")
                .transpose(
                    Image.Transpose.FLIP_TOP_BOTTOM
                    if hasattr(Image, "Transpose")
                    else Image.FLIP_TOP_BOTTOM
                )
                .tobytes()
            )
    except (
        TypeError,
        KeyError,
        IndexError,
        OSError,
        UnidentifiedImageError,
        Image.DecompressionBombError,
        RecursionError,
        yaml.YAMLError,
    ) as exc:
        raise ValueError(
            "无法读取 ROS 地图，请同时选择 YAML 和对应的 PGM 或 PNG"
        ) from exc

    def cell(p):
        q = (p if negate else 255 - p) / 255
        return 100 if q > occupied else 0 if q < free else 255

    cells = pixels.translate(bytes(map(cell, range(256))))
    if 0 not in cells or 100 not in cells:
        raise ValueError("定位地图需要同时含可行区与障碍，纯空白请选空白图")
    return dict(
        width=w,
        height=h,
        resolution=resolution,
        origin=origin[:2],
        cells=base64.b64encode(cells).decode(),
    )


def selection(payload):
    mode = payload.get("mode")
    if mode == "live":
        return dict(mode=mode)
    if mode == "blank":
        return dict(mode=mode, seed=[0.0, 0.0, 0.0])
    if mode == "race":
        try:
            check_map.read_map()
            root = check_map.MAP_DIR
            grid = read_grid(
                (root / "map.yaml").read_text(), (root / "map.pgm").read_bytes()
            )
        except (ValueError, OSError) as exc:
            raise ValueError("本地期末地图缺失或校验失败") from exc
        return dict(mode=mode, grid=grid, seed=START_POSE)
    if mode == "custom":
        data = payload.get("image")
        if not isinstance(data, str) or len(data) > 5600000:
            raise ValueError("请选择不超过 4 MiB 的栅格图")
        try:
            raw = base64.b64decode(data, validate=True)
        except ValueError as exc:
            raise ValueError("无法解码图像") from exc
        grid = read_grid(payload.get("yaml"), raw)
        # A renamed copy of the supplied PGM/YAML still gets the race seed.
        try:
            race = selection({"mode": "race"})
            if grid == race["grid"]:
                return race
        except ValueError:
            pass
        name = payload.get("name", "")
        if not isinstance(name, str):
            raise ValueError("文件名无效")
        return dict(mode=mode, grid=grid, name=Path(name).name[:48] or "自选地图")
    raise ValueError("未知地图")


def pose_request(payload):
    p = payload.get("pose")
    if p is None:
        return None
    if not isinstance(p, list) or len(p) != 3:
        raise ValueError("请在地图上指定位置和方向")
    x, y, yaw = map(number, p)
    if abs(yaw) > math.pi + 1e-6:
        raise ValueError("朝向超出范围")
    return [x, y, yaw]
