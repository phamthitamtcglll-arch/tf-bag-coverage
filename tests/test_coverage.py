import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

from tfcoverage import Tree, analyze


class Coverage(unittest.TestCase):
    def setUp(self):
        self.tree = Tree()
        self.tree.add("base", "laser", 0, True)
        self.tree.add("base", "camera", 0, True)
        for t in (10, 20):
            self.tree.add("odom", "base", t)
        for t in (15, 25):
            self.tree.add("map", "odom", t)
        self.tree.prepare()

    def test_intersection(self):
        data = analyze(self.tree, [("laser", t) for t in [9, 14, 15, 17, 20, 21, 26]], "map")
        self.assertEqual(data["covered"], 3)
        self.assertEqual(data["reasons"], {"before_first": 2, "after_last": 2})
        self.assertEqual(len(data["examples"][0]["issues"]), 2)

    def test_inverse_path(self):
        self.assertFalse(self.tree.gaps("map", "camera", 16))
        self.assertEqual(self.tree.gaps("map", "laser", 23)[0]["delta_ns"], 3)

    def test_common_ancestor(self):
        self.assertFalse(self.tree.gaps("laser", "camera", 999))
        self.assertFalse(self.tree.gaps("laser", "laser", 999))

    def test_optional_gap(self):
        self.assertFalse(self.tree.gaps("laser", "odom", 15, 10))
        self.assertFalse(self.tree.gaps("laser", "odom", 20, 1))
        self.assertEqual(self.tree.gaps("laser", "odom", 15, 9)[0]["reason"], "wide_gap")

    def test_missing_and_zero(self):
        self.assertEqual(self.tree.gaps("a", "map", 1)[0]["reason"], "disconnected")
        self.assertEqual(self.tree.gaps("laser", "map", 0)[0]["reason"], "zero_stamp")

    def test_bad_graph(self):
        for args in [("another", "base", 21), ("odom", "base", 9), ("base", "laser", 3),
                     ("", "wrong", 2), ("/world", "map", 2)]:
            with self.assertRaises(ValueError):
                self.tree.add(*args)
        self.tree.add("laser", "map", 1)
        with self.assertRaises(ValueError):
            self.tree.prepare()

    def test_no_samples(self):
        with self.assertRaises(ValueError):
            analyze(self.tree, [], "base")

    def test_bounded_examples(self):
        result = analyze(self.tree, [("missing", t) for t in range(1, 100)], "map")
        self.assertEqual(result["uncovered"], 99)
        self.assertEqual(len(result["examples"]), 10)


class Command(unittest.TestCase):
    def cli(self, expected, *args):
        p = subprocess.run([sys.executable, "-m", "tfcoverage", *args],
                           capture_output=True, text=True)
        self.assertEqual(p.returncode, expected, p.stdout + p.stderr)
        self.assertNotIn("Traceback", p.stderr)
        return p.stdout

    def test_both_storages(self):
        with tempfile.TemporaryDirectory() as tmp:
            for storage in ("MCAP", "SQLITE3"):
                path = Path(tmp)/storage
                self.cli(0, "demo", path, "--gap", "--storage", storage)
                args = ("check", path, "--sensor", "/scan", "--target", "odom")
                report = json.loads(self.cli(0, *args))
                self.assertEqual(report["covered"], 11)
                report = json.loads(self.cli(1, *args, "--max-gap-ms", "150"))
                self.assertEqual(report["covered"], 8)
                self.assertEqual(report["reasons"], {"wide_gap": 3})
                self.assertEqual(report["examples"][0]["issues"][0]["delta_ns"], 400000000)
                self.cli(2, "demo", path)
                self.cli(2, *args, "--max-gap-ms", "nan")
                self.cli(2, *args, "--sensor", "/other")
