"""Archive the last complete GMapping grid in the desktop workspace."""

import json
import secrets
import tempfile
import time
from pathlib import Path

import yaml

from .maps import read_grid
from .recording import clock

ROOT = Path(__file__).resolve().parents[1] / "run" / "maps"


def begin():
    started = time.time()
    return dict(
        mode="mapping",
        seed=[0.0, 0.0, 0.0],
        started=started,
        session=clock(started) + "_" + secrets.token_hex(4),
    )


def finish(config, pose, root=ROOT):
    key = config["session"]
    path = root / ("." + key + ".grid")
    try:
        with path.open("rb") as src:
            meta = yaml.safe_dump(json.loads(src.readline(2048)), sort_keys=False)
            pgm = src.read(4194305)
        grid = read_grid(meta, pgm)
        name = clock(config["started"]) + "__" + clock(time.time()) + "_" + key[-8:]
        with tempfile.TemporaryDirectory(dir=root) as tmp:
            out = Path(tmp) / "complete"
            out.mkdir()
            (out / "map.yaml").write_text(meta)
            (out / "map.pgm").write_bytes(pgm)
            out.rename(root / name)
    except FileNotFoundError as exc:
        raise ValueError("还没有有效栅格，请等待首帧或取消建图") from exc
    except OSError as exc:
        raise ValueError("地图保存失败，请检查磁盘空间") from exc
    return dict(mode="custom", name=name, grid=grid, seed=pose)
