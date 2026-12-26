import gzip
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace as NS
import unittest

from telemetry.plan_archive import PlanArchive


def message(stamp):
    return NS(_connection_header={"callerid": "/move_base"},
              header=NS(frame_id="map", stamp=NS(to_nsec=lambda: stamp)),
              info=NS(width=2, height=2, resolution=.05, origin=NS(position=NS(x=-10, y=-10))),
              data=(0, -3, -2, -1))


class ArchiveTest(unittest.TestCase):
    def test_retries_and_failed_grid_are_separate(self):
        with tempfile.TemporaryDirectory() as root:
            archive = PlanArchive(Path(root))
            archive.transition(dict(id="team", index=1))
            for stamp, recovered in ((10, True), (11, False), (12, False)):
                msg = message(stamp)
                archive.grid(msg, "gradient")
                if not recovered:
                    archive.grid(msg, "grid")
                msg.data = json.dumps(dict(stamp_ns=stamp, start=[1, 2, 3],
                                           goal=[4, 5, 6], grid_success=recovered))
                archive.result(msg)
            archive.log(NS(name="/move_base", level=4, WARN=4, header=msg.header, msg="error"))
            archive.close()
            events = [json.loads(line) for line in (archive.folder / "events.jsonl").read_text().splitlines()]
            self.assertEqual([e["grid_success"] for e in events if e["kind"] == "result"],
                             [True, False, False])
            self.assertEqual(events[-1]["message"], "error")
            maps = [e for e in events if "map" in e]
            self.assertEqual(len({e["map"] for e in maps}), 5)
            for e in maps:
                with gzip.open(archive.folder / e["map"]) as f:
                    data = json.load(f)
                self.assertEqual(data["costs"], [0, 253, 254, 255])
                self.assertEqual(data["stamp_ns"], e["stamp_ns"])
                self.assertEqual(data["context"]["id"], "team")

    def test_no_clobber_and_reject_wrong_source(self):
        with tempfile.TemporaryDirectory() as root:
            archive = PlanArchive(Path(root))
            msg = message(20)
            archive.grid(msg, "gradient")
            archive.grid(msg, "gradient")
            msg._connection_header["callerid"] = "/other"
            archive.grid(msg, "grid")
            archive.close()
            self.assertEqual(len(list(archive.folder.glob("*.json.gz"))), 2)
