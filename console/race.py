"""Local, process-wide rehearsal desk. No imports from vehicle or teleop code."""

import threading
import time
from math import degrees

from competition import check_map, course
from competition.mission import LIMIT, TERMINAL
from competition.rehearsal import Rehearsal, SCENARIOS

RATES = (1, 2, 5, 10, 20)


def polyline(path):
    points = list(path[::5])
    if points[-1] != path[-1]:
        points.append(path[-1])
    return [[round(v, 2) for v in p.pixel()] for p in points]


def geometry():
    """Provide only a local display crop. Never substitute a different map."""
    data = dict(
        walls=[],
        floor=[],
        map="missing",
        verification={},
        start=course.START.pixel(),
        startHeading=degrees(course.START.yaw),
        grid=dict(origin=course.ORIGIN, resolution=course.RESOLUTION, height=course.HEIGHT),
        markers={},
        scenarios=SCENARIOS,
        rates=RATES,
        limit=LIMIT,
        stages=course.STAGES,
        routes={},
        detour=polyline(course.detour()),
        obstacle=course.OBSTACLE,
    )
    for bay in "AB":
        data["routes"][bay] = [
            dict(
                key=leg.key,
                name=leg.name,
                stage=leg.stage,
                dwell=leg.dwell,
                speed=leg.speed,
                timeout=leg.timeout,
                target=leg.target.pixel(),
                world=(leg.target.x, leg.target.y),
                heading=round(degrees(leg.target.yaw), 1),
                path=polyline(path),
            )
            for leg, path in zip(course.course(bay), course.traces(bay))
        ]
        # Both maps label the same goal centres, with the ramp labelled midway.
        goals = {leg["key"]: leg["target"] for leg in data["routes"][bay]}
        data["markers"][bay] = dict(
            load=goals["load"],
            ramp=tuple((a + b) / 2 for a, b in zip(goals["entry"], goals["cross"])),
            unload=goals["unload"],
            inner=goals["inner"],
            park=goals["park"],
        )
    try:
        _, _, _, free = check_map.read_map()
        from PIL import Image

        with Image.open(check_map.MAP_DIR / "map.pgm") as image:
            for u in range(115, 237):
                first = None
                for v in range(56, 194):
                    if image.getpixel((u, v)) == 0:
                        data["walls"].append((u, v))
                    if (u, v) in free and first is None:
                        first = v
                    if first is not None and ((u, v) not in free or v == 193):
                        data["floor"].append((u, first, v - first))
                        first = None
        detour_ok = course.check_detour()
        for bay in "AB":
            rows = course.inspect(bay)
            data["verification"][bay] = dict(
                samples=sum(r["samples"] for r in rows),
                length=round(sum(r["length"] for r in rows), 2),
                ok=detour_ok
                and all(
                    not r["conflicts"] and (r["radius"] is None or r["radius"] >= course.MIN_TURNING_RADIUS) for r in rows
                ),
            )
        data["map"] = "verified"
    except FileNotFoundError:
        pass
    except (ValueError, OSError):
        data["map"] = "mismatch"
    return data


class Desk:
    """Rebuild simulated elapsed time lazily. Only explicit POSTs change controls."""

    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.lock = threading.Lock()
        self.revision = 0
        self.number = 0
        self.run = None
        self.history = []
        self.paused = False
        self.rate = 5
        self.fraction = 0.0

    def _record(self):
        if self.run and self.run.mission.state in TERMINAL:
            self.paused = False
            if not self.history or self.history[0]["number"] != self.number:
                self.history.insert(0, dict(number=self.number, **self.run.snapshot()))
                del self.history[3:]

    def _advance(self, now):
        if self.run and not self.paused and self.run.mission.state not in TERMINAL:
            dt = max(0, now - self.last) * 10 * self.rate + self.fraction
            self.fraction = dt - int(dt)
            for _ in range(min(int(dt), (LIMIT + 6) * 10)):
                self.run.step()
                if self.run.mission.state in TERMINAL:
                    break
            self._record()
        self.last = now

    def _view(self):
        return dict(
            revision=self.revision,
            number=self.number,
            rate=self.rate,
            paused=self.paused,
            current=self.run.snapshot() if self.run else None,
            history=[{k: v for k, v in r.items() if k != "events"} for r in self.history],
        )

    def state(self):
        with self.lock:
            self._advance(self.clock())
            return self._view()

    def export(self):
        with self.lock:
            self._advance(self.clock())
            return dict(
                mode="offline",
                limit=LIMIT,
                rounds=list(self.history),
                active=self.run.snapshot()
                if self.run and self.run.mission.state not in TERMINAL
                else None,
            )

    def command(self, payload):
        with self.lock:
            action = payload.get("action")
            if type(payload.get("revision")) is not int or self.revision != payload["revision"]:
                raise ValueError("演练已在其他页面更新，请刷新状态")
            allowed = {"action", "revision"}
            if action == "start":
                allowed.update(("bay", "scenario", "rate"))
            if action == "rate":
                allowed.add("rate")
            if set(payload) != allowed:
                raise ValueError("请求参数不符")
            if "rate" in payload and (type(payload["rate"]) is not int or payload["rate"] not in RATES):
                raise ValueError("不支持的倍速")
            self._advance(self.clock())
            active = self.run is not None and self.run.mission.state not in TERMINAL
            if action == "start" and not active:
                if payload["bay"] not in ("A", "B") or payload["scenario"] not in tuple(SCENARIOS):
                    raise ValueError("请确认库位和演练情景")
                self.run = Rehearsal(payload["bay"], payload["scenario"])
                self.number += 1
                self.rate = payload["rate"]
                self.paused = False
                self.fraction = 0.0
            elif action == "reset" and not active:
                self.run = None
            elif action == "rate":
                self.rate = payload["rate"]
            elif active and action == "pause" and not self.paused:
                self.paused = True
            elif active and action == "resume" and self.paused:
                self.paused = False
            elif active and action == "next":
                self.paused = True
                index = self.run.mission.index
                while self.run.mission.index == index and self.run.mission.state not in TERMINAL:
                    self.run.step()
            elif active and action == "finish":
                self.run.finish()
            elif active and action == "abort":
                self.run.step(abort=True)
                self.run.finish()
            else:
                raise ValueError("当前状态不允许此操作")
            self.revision += 1
            self._record()
            return self._view()
