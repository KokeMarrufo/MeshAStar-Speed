#!/usr/bin/env python3
"""Phase 0 tests (Tester). Plain unittest, no installs needed.

Run from the project root:
    /usr/bin/python3 -m unittest -v tests/test_phase0_baseline.py
(pytest also collects these if it is installed: python3 -m pytest tests/)

Set SKIP_SLOW=1 to skip the README example run (about 11 s).
"""

import csv
import os
import random
import re
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
BIN = os.path.join(ROOT, "mesh_astar")
CSV = os.path.join(ROOT, "results", "baseline_2d.csv")
META = os.path.join(ROOT, "results", "baseline_2d_meta.txt")
RAW = os.path.join(ROOT, "results", "baseline_2d_raw")

PLANNERS = ["LazyLBA*", "LBA*", "MeshA*"]
COLS = ["map", "test_index", "start", "goal", "weight", "planner", "status", "solved",
        "total_time_s", "search_time_s", "path_cost", "path_length", "aol", "expansions",
        "checked_cells", "process_peak_rss_bytes", "process_wall_s",
        "upstream_solved", "upstream_steps", "upstream_cost", "upstream_checked_cells", "upstream_time_s"]

# Values recorded by the Student in docs/STATUS.md (Phase 0) for the README example at w = 8.
README_EXPECTED = {
    "LazyLBAstar": {"cost": 1501.56, "exp": 1177044, "checks": 25733101},
    "LBAstar": {"cost": 1501.56, "exp": 1177044, "checks": 250214345},
    "MeshAstar": {"cost": 1604.46, "exp": 4714515, "checks": 8334982},
}


def read_rows():
    with open(CSV, newline="") as f:
        return list(csv.DictReader(f))


def parse_upstream(map_name, w):
    """Independent parser of an upstream res file. Returns {index: dict}."""
    path = os.path.join(ROOT, "res", "%s_base_mesh_info_base_control_set_w%s_R0_A0.txt" % (map_name, w))
    with open(path) as f:
        txt = f.read()
    parts = re.split(r"=== Test (\d+) ===", txt)[1:]
    tests = {}
    pat = re.compile(r"Algorithm: (\S+)\nresult \(solved, steps, cost\): (\S+) (\S+) (\S+)\n"
                     r"metrics.*\nnumber of checked cells: (\S+)\ntime in working: (\S+)")
    for k in range(0, len(parts), 2):
        body = parts[k + 1]
        d = {"start": re.search(r"Start: (.*)", body).group(1).strip(),
             "goal": re.search(r"Goal: (.*)", body).group(1).strip()}
        for m in pat.finditer(body):
            d[m.group(1)] = m.groups()[1:]
        tests[int(parts[k])] = d
    return tests


def parse_result_file(path):
    with open(path) as f:
        txt = f.read()
    return {
        "solved": re.search(r"Solved:\s*(\w+)", txt).group(1) == "Yes",
        "exp": int(re.search(r"Expansions \(Steps\):\s*(\d+)", txt).group(1)),
        "checks": int(re.search(r"Collision Checks:\s*(\d+)", txt).group(1)),
        "cost": float(re.search(r"Path Cost:\s*(\S+)", txt).group(1)),
    }


class TestBinary(unittest.TestCase):
    def test_binary_exists(self):
        self.assertTrue(os.path.isfile(BIN), "mesh_astar not built")
        self.assertTrue(os.access(BIN, os.X_OK), "mesh_astar not executable")

    def test_help_runs(self):
        p = subprocess.run([BIN, "--help"], stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                           universal_newlines=True, cwd=ROOT, timeout=30)
        self.assertIn("single", p.stdout)

    @unittest.skipIf(os.environ.get("SKIP_SLOW") == "1", "SKIP_SLOW=1")
    def test_readme_example_matches_recorded(self):
        with tempfile.TemporaryDirectory() as d:
            cmd = [BIN, "--mode", "single", "--map", "maps/Labyrinth.map",
                   "--prim", "data/base_control_set.txt", "--mesh", "data/base_mesh_info.txt",
                   "--start", "124 180 4", "--goal", "631 742 0",
                   "--out-prefix", d + "/", "--weight", "8.0"]
            p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               universal_newlines=True, cwd=ROOT, timeout=300)
            self.assertEqual(p.returncode, 0, p.stdout)
            for name, exp in README_EXPECTED.items():
                r = parse_result_file(os.path.join(d, "result_%s.txt" % name))
                self.assertTrue(r["solved"], name)
                self.assertAlmostEqual(r["cost"], exp["cost"], places=2, msg=name)
                self.assertEqual(r["exp"], exp["exp"], name)
                self.assertEqual(r["checks"], exp["checks"], name)

    def test_recorded_readme_files_match_status(self):
        d = os.path.join(ROOT, "res", "phase0")
        for name, exp in README_EXPECTED.items():
            r = parse_result_file(os.path.join(d, "result_%s.txt" % name))
            self.assertAlmostEqual(r["cost"], exp["cost"], places=2, msg=name)
            self.assertEqual(r["exp"], exp["exp"], name)


class TestBaselineCSV(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = read_rows()

    def test_schema(self):
        with open(CSV, newline="") as f:
            header = next(csv.reader(f))
        self.assertEqual(header, COLS)

    def test_row_count_and_keys(self):
        self.assertEqual(len(self.rows), 240)
        keys = {(r["map"], r["test_index"], r["weight"], r["planner"]) for r in self.rows}
        self.assertEqual(len(keys), 240, "duplicate rows")
        self.assertEqual({r["planner"] for r in self.rows}, set(PLANNERS))
        self.assertEqual({r["weight"] for r in self.rows}, {"1", "2"})
        self.assertEqual({r["map"] for r in self.rows}, {"AR0304SR", "ht_0_hightown"})
        self.assertTrue(all(r["status"] == "ok" for r in self.rows))

    def test_solved_flag_equals_upstream(self):
        for r in self.rows:
            self.assertEqual(int(r["solved"]), int(r["upstream_solved"]), r)

    def test_cost_equals_upstream_on_solved(self):
        n = 0
        for r in self.rows:
            if r["solved"] == "1" and r["upstream_solved"] == "1":
                self.assertEqual(float(r["path_cost"]), float(r["upstream_cost"]), r)
                n += 1
        self.assertEqual(n, 180)

    def test_upstream_columns_match_upstream_files(self):
        cache = {}
        for r in self.rows:
            k = (r["map"], r["weight"])
            if k not in cache:
                cache[k] = parse_upstream(*k)
            u = cache[k][int(r["test_index"])]
            self.assertEqual((u["start"], u["goal"]), (r["start"], r["goal"]))
            s, st, c, ch, t = u[r["planner"]]
            self.assertEqual(int(s), int(r["upstream_solved"]))
            self.assertEqual(int(st), int(r["upstream_steps"]))
            self.assertEqual(float(c), float(r["upstream_cost"]))
            self.assertEqual(int(ch), int(r["upstream_checked_cells"]))
            self.assertEqual(float(t), float(r["upstream_time_s"]))

    def test_csv_matches_raw_files(self):
        for r in self.rows:
            f = os.path.join(RAW, "%s_t%s_w%s_result_%s.txt" % (
                r["map"], r["test_index"], r["weight"], r["planner"].replace("*", "star")))
            raw = parse_result_file(f)
            self.assertEqual(raw["solved"], r["solved"] == "1")
            self.assertEqual(raw["exp"], int(r["expansions"]))
            self.assertEqual(raw["checks"], int(r["checked_cells"]))
            self.assertEqual(raw["cost"], float(r["path_cost"]))

    def test_theorem4_equal_costs_at_w1(self):
        """Paper Theorem 4 (2D): at w = 1 MeshA*, LBA* and LazyLBA* all return optimal, equal costs."""
        by_inst = {}
        for r in self.rows:
            if r["weight"] == "1":
                by_inst.setdefault((r["map"], r["test_index"]), {})[r["planner"]] = r
        self.assertEqual(len(by_inst), 40)
        n_solved = 0
        for k, d in by_inst.items():
            solved = {p: d[p]["solved"] for p in PLANNERS}
            self.assertEqual(len(set(solved.values())), 1, "solved flags differ on %s" % (k,))
            if d["LBA*"]["solved"] == "1":
                costs = {p: float(d[p]["path_cost"]) for p in PLANNERS}
                self.assertEqual(len(set(costs.values())), 1, "costs differ on %s: %s" % (k, costs))
                n_solved += 1
        self.assertEqual(n_solved, 30)

    def test_meta_seed_regenerates_sample(self):
        with open(META) as f:
            meta = f.read()
        self.assertIn("seed: 8700", meta)
        rows = self.rows
        for m in ["AR0304SR", "ht_0_hightown"]:
            listed = [int(x) for x in re.search(r"sampled test indices %s:([\d ]+)" % m, meta).group(1).split()]
            n_tests = len(parse_upstream(m, "1"))
            regen = sorted(random.Random("8700:%s" % m).sample(range(n_tests), 20))
            self.assertEqual(listed, regen, m)
            in_csv = sorted({int(r["test_index"]) for r in rows if r["map"] == m})
            self.assertEqual(in_csv, regen, m)


class TestNoEmDash(unittest.TestCase):
    def test_no_em_dash(self):
        bad = []
        targets = ["docs", "results", "scripts", "tests", "CLAUDE.md"]
        for t in targets:
            p = os.path.join(ROOT, t)
            files = [p] if os.path.isfile(p) else [os.path.join(dp, fn) for dp, _, fns in os.walk(p) for fn in fns]
            for fp in files:
                if "/.venv/" in fp or "__pycache__" in fp:
                    continue
                with open(fp, "rb") as f:
                    if b"\xe2\x80\x94" in f.read():
                        bad.append(os.path.relpath(fp, ROOT))
        self.assertEqual(bad, [])


if __name__ == "__main__":
    unittest.main(verbosity=2)
