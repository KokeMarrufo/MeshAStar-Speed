"""Phase 3 Tester: pass rules of T7 (DESIGN.md 10.1) on the result file of the slow runner.

Make the file first (about 10 to 20 minutes with 6 workers):
    /usr/bin/python3 tests/run_t7.py --workers 6 --time-limit 120
This test then reads results/tester_phase3_t7.csv (it fails if the file is missing) and checks:
  - at least 200 counted instances per K (all three planners finished; timeouts do not count);
  - the instance list in tests/data/tester_phase3_t7_instances.csv is what the generator makes (seed 8704);
  - w = 1, h-scale 0.99: same solved flag, MeshA* = LBA* = LBA*-strong cost (relative 1e-5), and the
    Tester's own Dijkstra gives the same cost on the 28 crops per K where it ran;
  - K = 1 paper instances: cost <= upstream res/ cost (1e-4) and >= upstream / 1.00672;
  - paper instances (start speed 1, goal any): cost does not grow with K (the K model is a sub-model of K + 1);
  - every returned path passes the Tester's checker, and the float32 sum of its costs is the reported cost;
  - w in {1.1, 2, 5} (h-scale 0.99) and w in {1, 2} (h-scale 1.0): cost <= w x max(1, x / 0.99333) x C*;
  - counters: present and >= 0, LBA*-strong checked cells <= LBA*, same expansions; the MeshA* direct jump
    fired on many K >= 2 instances (so the speed-copy case of the jump is really exercised).
"""

import csv
import os
import sys
import unittest
from collections import defaultdict

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tester4d_lib as L  # noqa: E402

CSV = os.path.join(L.ROOT, "results", "tester_phase3_t7.csv")
INST = os.path.join(HERE, "data", "tester_phase3_t7_instances.csv")
REL = 1e-5
PLANNERS = ("lba", "lba_strong", "mesh")
COUNTERS = ("expansions", "checked_cells", "generated_nodes", "heuristic_calls_initial", "heuristic_calls_noninitial",
            "finals_entries_scanned", "finals_entries_invalid", "direct_jumps", "direct_jump_cells_checked",
            "closed_count", "closed_count_initial", "closed_count_noninitial")


def rel_eq(a, b, tol=REL):
    return abs(a - b) <= tol * max(abs(a), abs(b), 1e-12)


class T7Results(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        if not os.path.exists(CSV):
            raise unittest.SkipTest  # replaced by the explicit failure in test_file_exists
        with open(CSV) as f:
            cls.rows = list(csv.DictReader(f))
        cls.runs = defaultdict(dict)   # (K, inst, w, x) -> planner -> row
        for r in cls.rows:
            cls.runs[(int(r["K"]), r["inst"], float(r["w"]), float(r["x"]))][r["planner"]] = r

    def finished(self, d):
        return all(p in d and d[p]["status"] in ("solved", "no_path") for p in PLANNERS)

    def main_runs(self, K=None):
        for (k, inst, w, x), d in self.runs.items():
            if (w, x) == (1.0, 0.99) and (K is None or k == K) and "tester_dijkstra" not in d:
                yield (k, inst), d

    def test_no_errors(self):
        bad = [r["inst"] + " " + r["path_errors"] for r in self.rows if r["status"] == "error" or r["rc"] not in ("0",)]
        self.assertEqual(bad, [])

    def test_200_counted_per_K(self):
        for K in (1, 2, 3, 4):
            runs = list(self.main_runs(K))
            counted = [i for i, d in runs if self.finished(d)]
            kinds = defaultdict(int)
            for (k, inst) in counted:
                kinds[inst.split("_")[1]] += 1
            self.assertGreaterEqual(len(counted), 200, "K=%d counted %d of %d" % (K, len(counted), len(runs)))
            self.assertGreaterEqual(kinds["crop"], 100, "K=%d" % K)
            self.assertGreaterEqual(kinds["paper"], 100, "K=%d" % K)

    def test_instances_file_matches_generator(self):
        with open(INST) as f:
            saved = [(int(r["K"]), r["inst"], r["start"], r["goal"]) for r in csv.DictReader(f)]
        made = [(i["K"], i["id"], L.state_text(i["start"]), L.state_text(i["goal"]))
                for K in (4, 3, 2, 1) for i in L.make_t7_instances(K)]
        self.assertEqual(sorted(saved), sorted(made))

    def test_w1_equal_costs_and_flags(self):
        n_solved = defaultdict(int)
        for (K, inst), d in self.main_runs():
            if not self.finished(d):
                continue
            flags = {d[p]["solved"] for p in PLANNERS}
            self.assertEqual(len(flags), 1, "K=%d %s solved flags %r" % (K, inst, flags))
            if d["lba"]["solved"] == "1":
                n_solved[K] += 1
                c = float(d["lba"]["cost"])
                for p in ("lba_strong", "mesh"):
                    self.assertTrue(rel_eq(float(d[p]["cost"]), c), "K=%d %s %s %s vs lba %r"
                                    % (K, inst, p, d[p]["cost"], c))
        for K in (1, 2, 3, 4):
            self.assertGreaterEqual(n_solved[K], 150, "K=%d: too few solved instances" % K)

    def test_tester_dijkstra_agrees(self):
        n = defaultdict(int)
        for (K, inst, w, x), d in self.runs.items():
            if "tester_dijkstra" not in d:
                continue
            m = self.runs[(K, inst, 1.0, 0.99)]
            dj = d["tester_dijkstra"]
            self.assertTrue(self.finished(m), inst)
            self.assertEqual(dj["solved"], m["mesh"]["solved"], "K=%d %s" % (K, inst))
            if dj["solved"] == "1":
                for p in PLANNERS:
                    self.assertTrue(rel_eq(float(m[p]["cost"]), float(dj["cost"])), "K=%d %s %s %s vs Dijkstra %s"
                                    % (K, inst, p, m[p]["cost"], dj["cost"]))
            n[K] += 1
        for K in (1, 2, 3, 4):
            self.assertGreaterEqual(n[K], 25, "K=%d" % K)

    def test_k1_paper_against_upstream(self):
        n = 0
        for (K, inst), d in self.main_runs(1):
            r = d.get("mesh")
            if r is None or r["kind"] != "paper" or not self.finished(d):
                continue
            ref = float(r["ref_cost"])
            self.assertEqual(r["solved"], "1", inst)
            c = float(r["cost"])
            self.assertLessEqual(c, ref * (1 + 1e-4), inst)
            self.assertGreaterEqual(c, ref / 1.00672 * (1 - 1e-4), inst)
            n += 1
        self.assertGreaterEqual(n, 100)

    def test_paper_cost_does_not_grow_with_K(self):
        cost = {}
        for (K, inst), d in self.main_runs():
            if inst.split("_")[1] == "paper" and self.finished(d) and d["mesh"]["solved"] == "1":
                cost[(K, inst.split("_", 1)[1])] = float(d["mesh"]["cost"])
        n = 0
        for (K, key), c in cost.items():
            if (K + 1, key) in cost:
                n += 1
                self.assertLessEqual(cost[(K + 1, key)], c * (1 + REL), "%s: K=%d %r -> K=%d %r"
                                     % (key, K, c, K + 1, cost[(K + 1, key)]))
        self.assertGreaterEqual(n, 300)

    def test_paths_valid(self):
        n = 0
        for r in self.rows:
            if r["planner"] in PLANNERS and r["solved"] == "1":
                n += 1
                self.assertEqual(r["path_ok"], "1", "%s w=%s x=%s %s: %s" % (r["inst"], r["w"], r["x"], r["planner"],
                                                                             r["path_errors"]))
                self.assertEqual(r["f32_sum_equal"], "1", "%s %s" % (r["inst"], r["planner"]))
        self.assertGreater(n, 2000)

    def test_weighted_bound(self):
        n = 0
        for (K, inst, w, x), d in self.runs.items():
            if (w, x) == (1.0, 0.99) or "tester_dijkstra" in d or not self.finished(d):
                continue
            m = self.runs[(K, inst, 1.0, 0.99)]
            if not self.finished(m):
                continue
            for p in PLANNERS:
                self.assertEqual(d[p]["solved"], m[p]["solved"], "%s w=%s x=%s %s" % (inst, w, x, p))
                if m[p]["solved"] != "1":
                    continue
                cstar = float(m["lba"]["cost"])
                bound = w * max(1.0, x / L.RHO) * cstar * (1 + REL)
                c = float(d[p]["cost"])
                self.assertLessEqual(c, bound, "%s w=%s x=%s %s: %r > %r" % (inst, w, x, p, c, bound))
                self.assertGreaterEqual(c, cstar * (1 - REL), "%s w=%s x=%s %s cheaper than C*" % (inst, w, x, p))
                n += 1
        self.assertGreaterEqual(n, 1500)

    def test_counters(self):
        jumps = defaultdict(int)
        for key, d in self.runs.items():
            if "tester_dijkstra" in d or not self.finished(d):
                continue
            for p in PLANNERS:
                for k in COUNTERS:
                    self.assertTrue(d[p][k].isdigit(), "%r %s %s = %r" % (key, p, k, d[p][k]))
                self.assertLessEqual(int(d[p]["finals_entries_invalid"]), int(d[p]["finals_entries_scanned"]))
                self.assertEqual(int(d[p]["closed_count"]),
                                 int(d[p]["closed_count_initial"]) + int(d[p]["closed_count_noninitial"]))
            a, b = d["lba"], d["lba_strong"]
            self.assertLessEqual(int(b["checked_cells"]), int(a["checked_cells"]), repr(key))
            self.assertEqual(a["expansions"], b["expansions"], repr(key))
            for k in ("heuristic_calls_noninitial", "finals_entries_scanned", "direct_jumps"):
                self.assertEqual(a[k], "0", repr(key))
            if key[0] >= 2 and (key[2], key[3]) == (1.0, 0.99) and int(d["mesh"]["direct_jumps"]) > 0:
                jumps[key[0]] += 1
        for K in (2, 3, 4):
            self.assertGreaterEqual(jumps[K], 50, "K=%d: direct jump fired on only %d instances" % (K, jumps[K]))


class T7FileExists(unittest.TestCase):
    def test_file_exists(self):
        self.assertTrue(os.path.exists(CSV), "missing %s: run /usr/bin/python3 tests/run_t7.py" % CSV)


if __name__ == "__main__":
    unittest.main()
