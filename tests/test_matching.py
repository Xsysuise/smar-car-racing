"""Synthetic walls exercise the vehicle matcher without shipping a private map."""

from hashlib import sha256
from math import inf, nan, pi
from pathlib import Path
from tempfile import TemporaryDirectory
from unittest import TestCase
from unittest.mock import patch

from PIL import Image

from competition import check_map
from telemetry.matching import RaceMatcher


class Matching(TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        meta = self.root / "map.yaml"
        pgm = self.root / "map.pgm"
        meta.write_text("image: map.pgm\nresolution: 0.05\norigin: [-2, -3, 0]\n"
                        "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n")
        image = Image.new("L", (120, 100), 254)
        # Vertical wall in the lower half only, plus one unknown cell.
        image.paste(0, (60, 50, 61, 100))
        image.putpixel((39, 59), 205)
        image.save(pgm)
        hashes = patch.multiple(
            check_map, YAML_HASH=sha256(meta.read_bytes()).hexdigest(),
            PGM_HASH=sha256(pgm.read_bytes()).hexdigest(),
        )
        hashes.start()
        self.addCleanup(hashes.stop)
        self.matcher = RaceMatcher(self.root)
        self.pose = (0.025, -0.975, pi / 2)
        # Rotating the mount places the scanner at (0.325, -0.775), facing +x.
        self.scan = dict(angle=-0.02, step=0.001, mm=[700] * 40,
                         mount=[0.2, -0.3, -pi / 2])

    def score(self, **fields):
        return self.matcher.score(self.pose, dict(self.scan, **fields))

    def test_mount_map_orientation_and_distance_threshold(self):
        self.assertEqual(self.score(), 1.0)
        self.assertEqual(self.score(angle=0.02, step=-0.001), 1.0)
        self.assertEqual(self.score(mount=[0, 0, 0]), 0.0)
        self.assertEqual(self.score(mm=[600] * 40), 1.0)
        self.assertEqual(self.score(mm=[550] * 40), 0.0)

    def test_missing_beams_and_off_map_denominator(self):
        self.assertEqual(self.score(mm=[0, 80, 8000] + [700] * 39), 0.0)
        self.assertEqual(self.score(mm=[0, 80, 8000] + [700] * 22 + [7000] * 18), 0.55)
        self.assertEqual(self.score(mm=[700, 7000] * 300, step=0.00005), 1.0)

    def test_pose_must_be_free_even_if_hits_match(self):
        for x in (-2.025, -0.025, 1.025):
            # Counter-shift the scanner so every endpoint still fits the wall.
            scan = dict(self.scan, mount=[0.325 - x, 0.2, 0])
            self.assertEqual(self.matcher.score((x, -0.975, 0), scan), 0.0)

    def test_malformed_data_fails_closed(self):
        for field in (dict(mount=None), dict(mount=[0, nan, 0]), dict(angle=inf),
                      dict(step=0), dict(step=True), dict(issue="invalid scan"),
                      dict(mm=[700] * 8193), dict(mm=[700] * 40 + ["bad"])):
            self.assertEqual(self.score(**field), 0.0)
        for pose in (None, [1, 2], [1, 2, nan], [10**500, 0, 0]):
            self.assertEqual(self.matcher.score(pose, self.scan), 0.0)
        self.assertEqual(self.matcher.score(self.pose, {}), 0.0)

    def test_missing_and_tampered_files(self):
        for name in ("map.yaml", "map.pgm"):
            path = self.root / name
            original = path.read_bytes()
            path.unlink()
            with self.assertRaises(OSError):
                RaceMatcher(self.root)
            path.write_bytes(original + b" ")
            with self.assertRaises(ValueError):
                RaceMatcher(self.root)
            path.write_bytes(original)
