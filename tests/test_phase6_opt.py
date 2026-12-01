"""Phase 6 tests (Student draft, for the Tester to review): the opt-in --opt optimizations of the 4D mode.

The three Phase 6 optimizations (docs/ITERATIONS.md) are behind --opt and are off by default, so every
earlier test (T7b counter parity with the Python prototype included) sees the unchanged default search.
These tests check, on small instances of the four paper maps at K = 1..4, w = 1:
  - the default stats line has no Phase 6 keys (opt, corridor_skips, closed_set_bytes);
  - every --opt combination returns the same status and the same cost (float32 and float64) as the default;
  - --opt finals and --opt paged do not change the search at all (expansions, generated nodes, OPEN size,
    checked cells and closed counts are equal; finals also gives the same path);
  - --opt paged gives exactly the same counters as the default (only the CLOSED storage changes);
  - --opt corridor: every corridor skip is a cell closed without a push (closed_count goes up by the skips
    relative to its expansions) and the path cost is unchanged;
  - an unknown --opt name is refused (exit 2) and --opt without --speeds is refused (exit 2).
Standard library only. About 20 s.
"""

import json
import os
import subprocess
import tempfile
import unittest

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
BIN = os.path.join(ROOT, "mesh_astar")

# (map, start, goal): Phase 5 N1 instances that run in well under a second (results/phase5_timing.csv)
INSTANCES = [
    ("AR0304SR", "130 377 15 1", "213 371 5 0"),
    ("ht_0_hightown", "378 271 9 1", "383 241 12 0"),
    ("Moscow_0_512", "136 186 3 1", "209 209 0 0"),
    ("Labyrinth", "672 16 0 1", "707 62 11 0"),
]
OPTS = ("finals", "corridor", "paged", "finals,corridor", "finals,corridor,paged")
SAME_SEARCH = ("expansions", "generated_nodes", "peak_open_size", "checked_cells", "closed_count",
               "closed_count_initial", "closed_count_noninitial", "heuristic_calls_initial",
               "heuristic_calls_noninitial", "direct_jumps", "pruned_successors")


def run(K, m, start, goal, opt=None, planner="mesh", x="0.99"):
    fd, stats = tempfile.mkstemp(prefix="p6t_", suffix=".jsonl")
    os.close(fd)
    cmd = [BIN, "--mode", "single", "--speeds", str(K), "--map", os.path.join(ROOT, "maps", m + ".map"),
           "--start", start, "--goal", goal, "--planner", planner, "--weight", "1", "--h-scale", x,
           "--time-limit", "60", "--stats-out", stats, "--out-prefix", "-"]
    if opt is not None:
        cmd += ["--opt", opt]
    p = subprocess.run(cmd, cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, universal_newlines=True)
    with open(stats) as f:
        lines = [json.loads(l) for l in f if l.strip()]
    os.remove(stats)
    return p.returncode, lines


class Phase6Opt(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not os.path.exists(BIN):
            raise unittest.SkipTest("no ./mesh_astar; build it first")
        cls.res = {}
        for (m, s, g) in INSTANCES:
            for K in (1, 2, 3, 4):
                for opt in (None,) + OPTS:
                    rc, lines = run(K, m, s, g, opt)
                    cls.res[(m, K, opt)] = (rc, lines[0] if lines else None)

    def test_default_has_no_phase6_keys(self):
        for (m, K, opt), (rc, d) in self.res.items():
            if opt is None:
                self.assertEqual(rc, 0)
                for k in ("opt", "corridor_skips", "closed_set_bytes"):
                    self.assertNotIn(k, d, (m, K))

    def test_same_cost_every_opt(self):
        for (m, s, g) in INSTANCES:
            for K in (1, 2, 3, 4):
                rc0, d0 = self.res[(m, K, None)]
                self.assertEqual(d0["status"], "solved", (m, K))
                for opt in OPTS:
                    rc, d = self.res[(m, K, opt)]
                    self.assertEqual(rc, 0, (m, K, opt))
                    self.assertEqual(d["status"], d0["status"], (m, K, opt))
                    self.assertEqual(d["cost"], d0["cost"], (m, K, opt))
                    self.assertEqual(d["cost_f64"], d0["cost_f64"], (m, K, opt))
                    self.assertEqual(d["opt"], opt)

    def test_finals_and_paged_do_not_change_the_search(self):
        for (m, s, g) in INSTANCES:
            for K in (1, 2, 3, 4):
                d0 = self.res[(m, K, None)][1]
                for opt in ("finals", "paged"):
                    d = self.res[(m, K, opt)][1]
                    for c in SAME_SEARCH:
                        self.assertEqual(d[c], d0[c], (m, K, opt, c))
                    self.assertEqual(d["path_prims"], d0["path_prims"], (m, K, opt))
                    self.assertEqual(d["corridor_skips"], 0)

    def test_paged_counters_identical(self):
        for (m, s, g) in INSTANCES:
            for K in (1, 2, 3, 4):
                d0 = self.res[(m, K, None)][1]
                d = self.res[(m, K, "paged")][1]
                for c in ("finals_entries_scanned", "finals_entries_invalid", "prune_finals_scanned",
                          "jump_finals_scanned", "direct_jump_cells_checked"):
                    self.assertEqual(d[c], d0[c], (m, K, c))
                self.assertEqual(d["bitset_bytes"], 0)
                self.assertLess(d["closed_set_bytes"], d0["bitset_bytes"], (m, K))

    def test_finals_scans_fewer_rows(self):
        for (m, s, g) in INSTANCES:
            for K in (2, 3, 4):
                d0 = self.res[(m, K, None)][1]
                d = self.res[(m, K, "finals")][1]
                self.assertLessEqual(d["finals_entries_scanned"], d0["finals_entries_scanned"], (m, K))

    def test_corridor_closes_skipped_cells(self):
        for (m, s, g) in INSTANCES:
            for K in (1, 2, 3, 4):
                d = self.res[(m, K, "corridor")][1]
                # every expansion step but the last (goal) one closes its node; each skip closes one more cell
                self.assertEqual(d["closed_count"], d["expansions"] - 1 + d["corridor_skips"], (m, K))

    def test_lattice_planners_paged_identical(self):
        m, s, g = INSTANCES[0]
        for planner in ("lba", "lba_strong", "lazylba"):
            _, a = run(4, m, s, g, None, planner)
            _, b = run(4, m, s, g, "paged", planner)
            for c in SAME_SEARCH + ("cost_f64",):
                self.assertEqual(a[0][c], b[0][c], (planner, c))

    def test_bad_opt_refused(self):
        m, s, g = INSTANCES[0]
        rc, lines = run(2, m, s, g, "turbo")
        self.assertEqual(rc, 2)
        self.assertEqual(lines, [])
        p = subprocess.run([BIN, "--mode", "single", "--map", os.path.join(ROOT, "maps", m + ".map"),
                            "--prim", "data/base_control_set.txt", "--mesh", "data/base_mesh_info.txt",
                            "--start", "130 377 15", "--goal", "213 371 5", "--opt", "finals", "--out-prefix", "-"],
                           cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE, universal_newlines=True)
        self.assertEqual(p.returncode, 2)
        self.assertIn("--opt", p.stderr)


if __name__ == "__main__":
    unittest.main()
