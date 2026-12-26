"""Vehicle-local evidence from the planner itself, independent of the operator link."""

from array import array
import gzip
import json
import os
from queue import Full, Queue
import sys
import threading
import time


TOPIC = "/move_base/GlobalPlanner/failures/"


class PlanArchive:
    """A fresh folder per supervisor process. Match results and maps by stamp_ns."""

    def __init__(self, root):
        self.folder = root / "plan-failures" / f"{time.time_ns()}-{os.getpid()}"
        self.context = {}
        self.queue = Queue(maxsize=128)
        self.worker = threading.Thread(target=self.write, name="race-plan-log", daemon=True)
        self.worker.start()

    def subscribe(self, rospy):
        from nav_msgs.msg import OccupancyGrid
        from rosgraph_msgs.msg import Log
        from std_msgs.msg import String

        return [
            rospy.Subscriber(TOPIC + kind, OccupancyGrid, self.grid, callback_args=kind,
                             queue_size=16, buff_size=4 * 1024**2)
            for kind in ("gradient", "grid")
        ] + [
            rospy.Subscriber(TOPIC + "result", String, self.result, queue_size=32),
            rospy.Subscriber("/rosout_agg", Log, self.log, queue_size=128),
        ]

    def push(self, kind, record, raw=None):
        try:
            self.queue.put_nowait((kind, time.time_ns(), self.context, record, raw))
        except Full:
            print("race-plan-archive overflow", kind, file=sys.stderr, flush=True)

    def transition(self, context):
        self.context = context
        self.push("transition", {})

    def grid(self, msg, kind):
        if (msg._connection_header.get("callerid") != "/move_base"
                or msg.header.frame_id != "map"
                or len(msg.data) != msg.info.width * msg.info.height
                or not 0 < len(msg.data) <= 1024**2):
            return
        p = msg.info.origin.position
        meta = dict(stamp_ns=msg.header.stamp.to_nsec(), width=msg.info.width,
                    height=msg.info.height, resolution=msg.info.resolution,
                    origin=[p.x, p.y], frame="map")
        # The plugin transports raw costmap_2d bytes through a signed int8 array.
        self.push(kind, meta, array("b", msg.data).tobytes())

    def result(self, msg):
        if msg._connection_header.get("callerid") == "/move_base":
            self.push("result", json.loads(msg.data))

    def log(self, msg):
        if msg.name == "/move_base" and msg.level >= msg.WARN:
            self.push("rosout", dict(stamp_ns=msg.header.stamp.to_nsec(),
                                     level=msg.level, message=msg.msg[:2048]))

    def write(self):
        serial = 0
        while True:
            item = self.queue.get()
            if item is None:
                return
            kind, received, context, record, raw = item
            serial += 1
            try:
                self.folder.mkdir(mode=0o700, parents=True, exist_ok=True)
                event = dict(kind=kind, received_ns=received, context=context, **record)
                if raw is not None:
                    name = f"{record['stamp_ns']}-{serial:06}-{kind}.json.gz"
                    event["map"] = name
                    temp = self.folder / (name + ".part")
                    data = dict(event, costs=list(raw))
                    with temp.open("xb") as out:
                        out.write(gzip.compress(json.dumps(data, separators=(",", ":")).encode(), 1))
                        out.flush()
                        os.fsync(out.fileno())
                    temp.rename(self.folder / name)
                with (self.folder / "events.jsonl").open("a", encoding="utf-8") as out:
                    print(json.dumps(event, ensure_ascii=False), file=out)
            except Exception as exc:
                print("race-plan-archive", kind, str(exc), file=sys.stderr, flush=True)

    def close(self):
        self.queue.put(None)
        self.worker.join(timeout=3)
