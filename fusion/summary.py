"""Build a standalone report and retain the per-case data alongside it."""

import json
import sys
from pathlib import Path

from .report import write_report


def build(folder, names):
    cases = [json.loads((folder / f"{name}.json").read_text()) for name in names]
    detail = ("tracks", "uncertainty_t_lateral_m_yaw_rad")
    brief = [{k: v for k, v in c.items() if k not in detail} for c in cases]
    (folder / "summary.json").write_text(
        json.dumps(brief, indent=2, ensure_ascii=False, allow_nan=False)
    )
    write_report(cases, folder / "index.html")
    print(folder / "index.html")


if __name__ == "__main__":
    build(Path(sys.argv[1]), sys.argv[2:])
