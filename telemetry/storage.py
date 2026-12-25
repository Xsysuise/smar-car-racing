"""Bounded journal and transactional mirror, shared by the two hosts."""

from contextlib import contextmanager
import json
import math
from pathlib import Path
import re
import sqlite3
import uuid

BATCH = 120
CAR_LIMIT = 28800
PC_LIMIT = 100000
PROFILES = {"team": 11321, "shared": 11311}
ID = re.compile(r"[a-f0-9]{32}")
FIELDS = (
    "ros",
    "cpu",
    "mem",
    "disk_gb",
    "temp",
    "scan_hz",
    "scan_age",
    "scan_gap",
    "scan_valid",
    "odom_hz",
    "odom_age",
    "odom_x",
    "odom_y",
    "odom_yaw",
    "speed",
    "turn",
    "imu_hz",
    "pitch",
    "roll",
    "cmd_v",
    "cmd_w",
    "cmd_age",
    "map_x",
    "map_y",
    "map_yaw",
    "nav",
    "flags",
)


def encode(payload):
    return json.dumps(payload, allow_nan=False, ensure_ascii=False, separators=(",", ":"))


def valid_id(value):
    return isinstance(value, str) and ID.fullmatch(value) is not None


def sample(row):
    if (
        not isinstance(row, dict)
        or set(row) != {"seq", "session", "time", "profile", "values"}
        or type(row["seq"]) is not int
        or not valid_id(row["session"])
        or row["profile"] not in PROFILES
        or type(row["time"]) not in (float, int)
        or not 0 < row["time"] < 1e11
        or not isinstance(row["values"], dict)
    ):
        raise ValueError("采样格式异常")
    for k, v in row["values"].items():
        if k not in FIELDS:
            raise ValueError("未知采样字段")
        if k in ("nav", "flags"):
            if not isinstance(v, str) or not re.fullmatch(r"[A-Z_0-9|]{0,220}", v):
                raise ValueError("状态码异常")
        elif v is not None and not (type(v) in (int, float, bool) and math.isfinite(v)):
            raise ValueError("采样数值异常")
    return encode(row["values"])


class Store:
    def __init__(self, directory, limit):
        directory = Path(directory)
        directory.mkdir(mode=0o700, parents=True, exist_ok=True)
        self.path = directory / "samples.sqlite3"
        self.limit = limit
        with self.db() as db:
            db.execute("PRAGMA journal_mode=WAL")
            db.executescript("""
                CREATE TABLE IF NOT EXISTS meta(k TEXT PRIMARY KEY, v TEXT);
                CREATE TABLE IF NOT EXISTS samples(
                    id INTEGER PRIMARY KEY AUTOINCREMENT, seq INTEGER, session TEXT,
                    ts REAL, profile TEXT, body TEXT);
                CREATE INDEX IF NOT EXISTS by_session ON samples(session,id);
            """)
            db.execute("INSERT OR IGNORE INTO meta VALUES ('identity',?)", (uuid.uuid4().hex,))
        self.path.chmod(0o600)

    @contextmanager
    def db(self):
        db = sqlite3.connect(str(self.path), timeout=4)
        try:
            with db:
                yield db
        finally:
            db.close()

    @staticmethod
    def put(db, key, value):
        db.execute("INSERT OR REPLACE INTO meta VALUES (?,?)", (key, str(value)))

    def meta(self):
        with self.db() as db:
            return dict(db.execute("SELECT k,v FROM meta"))

    def prune(self, db):
        db.execute("DELETE FROM samples WHERE id <= (SELECT max(id) FROM samples) - ?", (self.limit,))

    def append(self, session, stamp, profile, values):
        row = dict(seq=0, session=session, time=stamp, profile=profile, values=values)
        payload = sample(row)
        with self.db() as db:
            db.execute(
                "INSERT INTO samples(session,ts,profile,body) VALUES(?,?,?,?)",
                (session, stamp, profile, payload),
            )
            self.prune(db)

    @staticmethod
    def rows(records):
        return [
            dict(seq=k, session=s, time=t, profile=p, values=json.loads(b)) for k, s, t, p, b in records
        ]

    def batch(self, origin, cursor):
        with self.db() as db:
            db.execute("BEGIN")
            identity = db.execute("SELECT v FROM meta WHERE k='identity'").fetchone()[0]
            first, last = db.execute("SELECT min(id),max(id) FROM samples").fetchone()
            start = cursor if origin == identity else 0
            rows = self.rows(
                db.execute(
                    """SELECT id,session,ts,profile,body FROM samples
                                           WHERE id>? ORDER BY id LIMIT ?""",
                    (start, BATCH),
                )
            )
            return dict(version=1, origin=identity, first=first or 0, last=last or 0, rows=rows)

    def accept(self, page):
        """Move the cursor in the same transaction as the rows. Duplicate replies are harmless."""
        origin, first, last, rows = (page[k] for k in ("origin", "first", "last", "rows"))
        if (
            page.get("version") != 1
            or not valid_id(origin)
            or type(first) is not int
            or type(last) is not int
            or not 0 <= first <= last
            or (first == 0 and last != 0)
            or not isinstance(rows, list)
            or len(rows) > BATCH
        ):
            raise ValueError("批次格式异常")
        with self.db() as db:
            db.execute("BEGIN IMMEDIATE")
            meta = dict(db.execute("SELECT k,v FROM meta"))
            same = meta.get("origin") == origin
            cursor = int(meta.get("cursor", 0)) if same else 0
            missed = max(0, first - cursor - 1)
            expected = max(cursor + 1, first)
            for row in rows:
                payload = sample(row)
                seq = row["seq"]
                if not first <= seq <= last or seq <= 0:
                    raise ValueError("序号越界")
                if seq <= cursor:
                    continue
                if seq != expected:
                    raise ValueError("批次缺行")
                db.execute(
                    "INSERT INTO samples(seq,session,ts,profile,body) VALUES(?,?,?,?,?)",
                    (seq, row["session"], row["time"], row["profile"], payload),
                )
                cursor = seq
                expected += 1
            if cursor < last and len(rows) < BATCH:
                raise ValueError("批次不完整")
            self.put(db, "origin", origin)
            self.put(db, "cursor", cursor)
            self.put(db, "missed", int(meta.get("missed", 0)) + missed)
            self.prune(db)
            return max(0, last - cursor)

    def sessions(self):
        with self.db() as db:
            return [
                dict(session=s, profile=p, start=a, end=b, count=n)
                for s, p, a, b, n in db.execute("""SELECT session,profile,min(ts),max(ts),count(*)
                    FROM samples GROUP BY session,profile ORDER BY max(id) DESC LIMIT 60""")
            ]

    def recent(self, session=None, count=120):
        if session is not None and not valid_id(session):
            raise ValueError("轮次编号无效")
        with self.db() as db:
            if session is None:
                row = db.execute("SELECT session FROM samples ORDER BY id DESC LIMIT 1").fetchone()
                if not row:
                    return []
                session = row[0]
            return self.rows(
                db.execute(
                    """SELECT seq,session,ts,profile,body FROM samples
                                      WHERE session=? ORDER BY id DESC LIMIT ?""",
                    (session, count),
                )
            )[::-1]
