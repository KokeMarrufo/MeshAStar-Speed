#!/usr/bin/env python3
"""Phase 1 tests (Tester). Plain unittest, standard library only.

These tests check the numbers and claims in docs/RECON.md and docs/DESIGN.md that can be
checked now, before any 4D code exists. The loaders and counting code here are written by the
Tester on purpose (not imported from scripts/), so they are an independent check.

Run from the project root:
    /usr/bin/python3 -m unittest -v tests/test_phase1_design.py
"""

import csv
import math
import os
import re
import statistics
import struct
import unittest
from collections import defaultdict

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
CS = os.path.join(ROOT, "data", "base_control_set.txt")
MESH = os.path.join(ROOT, "data", "base_mesh_info.txt")
RES = os.path.join(ROOT, "res")
RESULTS = os.path.join(ROOT, "results")
NUM_HEADINGS = 16
PAPER_MAPS = ["AR0304SR", "ht_0_hightown", "Moscow_0_512", "Labyrinth"]


def read(path):
    with open(path) as f:
        return f.read()


def f32(x):
    """Round a Python float (double) to C float, like (float)x in the C++ code."""
    return struct.unpack("f", struct.pack("f", x))[0]


def load_prims():
    prims = []
    cur = None
    mode = None
    with open(CS) as f:
        for line in f:
            line = line.rstrip("\n")
            if line.startswith("===== prim description"):
                cur = {"pts": [], "trace": []}
            elif line.startswith("start heading (number):"):
                cur["st"] = int(line.split(":")[1])
            elif line.startswith("goal state (i, j, heading num):"):
                a, b, c = line.split(":")[1].split()
                cur["di"], cur["dj"], cur["ft"] = int(a), int(b), int(c)
            elif line.startswith("length is:"):
                cur["L_text"] = line.split(":")[1].strip()
                cur["L"] = float(cur["L_text"])
            elif line.startswith("prim ID is:"):
                cur["id"] = int(line.split(":")[1])
            elif line.startswith("trajectory is:"):
                mode = "pts"
            elif line.startswith("collision is:"):
                mode = "trace"
            elif line.startswith("---"):
                mode = None
            elif line.startswith("prim end"):
                prims.append(cur)
                cur = None
            elif mode == "pts":
                x, y = line.split()
                cur["pts"].append((float(x), float(y)))
            elif mode == "trace":
                i, j = line.split()
                cur["trace"].append((int(i), int(j)))
    return prims


def kappa_max(pts):
    """Largest curvature estimate from the sampled points (method stated in DESIGN.md 2.2):
    heading change between neighbour segments divided by their mean length."""
    best = 0.0
    for a in range(len(pts) - 2):
        (x0, y0), (x1, y1), (x2, y2) = pts[a], pts[a + 1], pts[a + 2]
        h1 = math.atan2(y1 - y0, x1 - x0)
        h2 = math.atan2(y2 - y1, x2 - x1)
        d = (h2 - h1 + math.pi) % (2 * math.pi) - math.pi
        seg = (math.hypot(x1 - x0, y1 - y0) + math.hypot(x2 - x1, y2 - y1)) / 2
        best = max(best, abs(d) / seg)
    return best


def load_mesh():
    init_of_theta, theta_of_init = {}, {}
    succ, finals = defaultdict(list), defaultdict(list)
    sec, cur = None, None
    with open(MESH) as f:
        for line in f:
            line = line.strip()
            if line.startswith("control-set-start with theta:"):
                m = re.match(r"control-set-start with theta: (\d+) has type: (\d+)", line)
                init_of_theta[int(m.group(1))] = int(m.group(2))
            elif line.startswith("in goal type:"):
                m = re.match(r"in goal type: (\d+) ends .* prims-in-theta: (\d+)", line)
                theta_of_init[int(m.group(1))] = int(m.group(2))
            elif line.startswith("start type is:"):
                sec, cur = "succ", int(line.split(":")[1])
                succ[cur]
            elif line.startswith("final_thetas_of_type:"):
                sec, cur = "fin", int(line.split()[1])
                finals[cur]
            elif line.startswith("---"):
                sec = None
            elif sec == "succ" and line:
                succ[cur].append(tuple(int(x) for x in line.split()))
            elif sec == "fin" and line:
                finals[cur].append(tuple(int(x) for x in line.split()))
    return init_of_theta, theta_of_init, succ, finals


PRIMS = load_prims()
for _p in PRIMS:
    _p["k"] = kappa_max(_p["pts"])
OMEGA = max(p["k"] for p in PRIMS)


def speed(v, step):
    return 1.0 + (v - 1) * step


def per_state_stats(K, step):
    """Return (mean primitives per state, per-level means, total) for the speed model of DESIGN.md 2."""
    by_h = defaultdict(list)
    for p in PRIMS:
        by_h[p["st"]].append(p["k"])
    total, per_v = 0, []
    for v in range(1, K + 1):
        s = 0
        for h in range(NUM_HEADINGS):
            for v2 in (v - 1, v, v + 1):
                if 1 <= v2 <= K:
                    lim = OMEGA / max(speed(v, step), speed(v2, step))
                    s += sum(1 for k in by_h[h] if k <= lim + 1e-12)
        per_v.append(s / NUM_HEADINGS)
        total += s
    return total / (NUM_HEADINGS * K), per_v, total


class ControlSetFormat(unittest.TestCase):
    """RECON.md section 2 claims about data/base_control_set.txt."""

    def test_count_ids_per_heading(self):
        self.assertEqual(len(PRIMS), 384)
        ids = sorted(p["id"] for p in PRIMS)
        self.assertEqual(ids, list(range(384, 768)))
        per_h = defaultdict(int)
        for p in PRIMS:
            per_h[p["st"]] += 1
        self.assertEqual(sorted(per_h), list(range(16)))
        self.assertTrue(all(c == 24 for c in per_h.values()))

    def test_keys_unique(self):
        keys = [(p["st"], p["di"], p["dj"], p["ft"]) for p in PRIMS]
        self.assertEqual(len(keys), len(set(keys)))

    def test_trace_shape(self):
        # first cell 0 0, last cell = end shift, 8-neighbour chain, >= 2 cells
        for p in PRIMS:
            t = p["trace"]
            self.assertGreaterEqual(len(t), 2, p["id"])
            self.assertEqual(t[0], (0, 0), p["id"])
            self.assertEqual(t[-1], (p["di"], p["dj"]), p["id"])
            for a, b in zip(t, t[1:]):
                self.assertLessEqual(max(abs(a[0] - b[0]), abs(a[1] - b[1])), 1, p["id"])
                self.assertNotEqual(a, b, p["id"])

    def test_min_length_positive(self):
        # DESIGN.md 1.1 and 5 (P5): shortest primitive has L = 1.0
        self.assertEqual(min(p["L"] for p in PRIMS), 1.0)


class LengthVsChord(unittest.TestCase):
    """DESIGN.md 1.4: 28 primitives shorter than the chord, min ratio 0.99333, shortfall 0.0097."""

    def test_short_primitives(self):
        short = [p for p in PRIMS if p["L"] < math.hypot(p["di"], p["dj"])]
        self.assertEqual(len(short), 28)
        ratio = min(p["L"] / math.hypot(p["di"], p["dj"]) for p in PRIMS)
        self.assertEqual("%.5f" % ratio, "0.99333")
        gap = min(p["L"] - math.hypot(p["di"], p["dj"]) for p in short)
        self.assertEqual("%.4f" % gap, "-0.0097")

    def test_short_primitives_are_straight(self):
        # Tester finding (B-006): all 28 are straight lines (curvature 0), so they are allowed
        # at every speed. With h = d / s_K only their v = v' = K copies break Fact B.
        short = [p for p in PRIMS if p["L"] < math.hypot(p["di"], p["dj"])]
        self.assertTrue(all(p["k"] < 1e-9 for p in short))

    def test_scaled_heuristic_consistent_on_all_4d_edges(self):
        # T6 now, on the planned 4D model: c >= 0.99333 * chord / s_K must hold for every primitive
        # copy, and with factor 1.0 exactly 28 copies fail per K (the v = v' = K copies).
        ratio = min(p["L"] / math.hypot(p["di"], p["dj"]) for p in PRIMS)
        for K in range(1, 5):
            sK = speed(K, 0.25)
            fails = 0
            for p in PRIMS:
                chord = math.hypot(p["di"], p["dj"])
                for v in range(1, K + 1):
                    for v2 in (v - 1, v, v + 1):
                        if not 1 <= v2 <= K:
                            continue
                        s1, s2 = speed(v, 0.25), speed(v2, 0.25)
                        if max(s1, s2) * p["k"] > OMEGA + 1e-12:
                            continue
                        c = 2 * p["L"] / (s1 + s2)
                        self.assertGreaterEqual(c, ratio * chord / sK - 1e-12)
                        if c < chord / sK:
                            fails += 1
                            self.assertEqual((v, v2), (K, K))
            self.assertEqual(fails, 28, K)


class KOneCostIdentity(unittest.TestCase):
    """DESIGN.md 2.3: with s_1 = 1, c = 2 L / (s_1 + s_1) equals L bit for bit."""

    def test_bit_exact_double_and_float(self):
        s1 = speed(1, 0.25)
        self.assertEqual(s1, 1.0)
        for p in PRIMS:
            c = 2 * p["L"] / (s1 + s1)
            self.assertEqual(struct.pack("d", c), struct.pack("d", p["L"]), p["id"])
            self.assertEqual(struct.pack("f", f32(c)), struct.pack("f", f32(p["L"])), p["id"])
            # round trip through repr (what a Phase 2 generator should write in `cost is:`)
            self.assertEqual(float(repr(c)), float(p["L_text"]), p["id"])

    def test_heuristic_divide_by_one(self):
        for d2 in range(0, 20000, 7):
            d = f32(math.sqrt(d2))
            self.assertEqual(f32(d / f32(1.0)), d)


class PrimitivesPerState(unittest.TestCase):
    """DESIGN.md 1.6 and 2.2 numbers, recomputed by the Tester's own code."""

    def test_omega(self):
        self.assertEqual("%.4f" % OMEGA, "0.5295")

    def test_step_025(self):
        exp = {1: ("24.00", ["24.00"], 384),
               2: ("44.25", ["45.50", "43.00"], 1416),
               3: ("50.00", ["45.50", "63.50", "41.00"], 2400),
               4: ("51.75", ["45.50", "63.50", "60.00", "38.00"], 3312)}
        for K, (mean, per_v, total) in exp.items():
            m, pv, t = per_state_stats(K, 0.25)
            self.assertEqual("%.2f" % m, mean, K)
            self.assertEqual(["%.2f" % x for x in pv], per_v, K)
            self.assertEqual(t, total, K)

    def test_other_steps(self):
        for step, exp in ((1.0, ["24.00", "36.75", "35.00", "30.00"]),
                          (0.5, ["24.00", "42.75", "45.00", "43.88"])):
            got = ["%.2f" % per_state_stats(K, step)[0] for K in range(1, 5)]
            self.assertEqual(got, exp, step)

    def test_results_file_matches(self):
        txt = read(os.path.join(RESULTS, "phase1_primitive_stats_step0.25.txt"))
        for K, mean, total in ((1, "24.00", 384), (2, "44.25", 1416), (3, "50.00", 2400), (4, "51.75", 3312)):
            self.assertIn("K=%d: mean per state %s" % (K, mean), txt)
            self.assertIn("primitives in control set %d" % total, txt)

    def test_heading_classes_symmetric(self):
        # DESIGN.md 2.2: the rule keeps the 16 headings symmetric (same count inside each class)
        for v in range(1, 5):
            lim = OMEGA / speed(v, 0.25)
            cnt = [sum(1 for p in PRIMS if p["st"] == h and p["k"] <= lim + 1e-12) for h in range(16)]
            for cls in ((0, 4, 8, 12), (2, 6, 10, 14), (1, 3, 5, 7, 9, 11, 13, 15)):
                self.assertEqual(len(set(cnt[h] for h in cls)), 1, (v, cnt))


class MeshInfoFormat(unittest.TestCase):
    """RECON.md sections 0, 2, 3 claims about data/base_mesh_info.txt."""

    @classmethod
    def setUpClass(cls):
        cls.init, cls.theta_of, cls.succ, cls.fin = load_mesh()
        cls.byid = {p["id"]: p for p in PRIMS}

    def test_counts(self):
        self.assertEqual(len(self.succ), 880)
        self.assertEqual(sorted(self.succ), list(range(880)))
        self.assertEqual(len(self.init), 16)
        self.assertEqual({v: k for k, v in self.init.items()}, self.theta_of)

    def test_tiny_example(self):
        self.assertEqual(self.init[0], 0)
        self.assertEqual(self.succ[0], [(0, 1, 0, 388), (0, 1, 1, -1)])
        self.assertEqual(self.succ[1], [(0, 1, 2, -1)])
        self.assertEqual(self.succ[2], [(0, 1, 3, -1), (1, 0, 876, -1), (-1, 0, 878, -1)])
        self.assertEqual(len(self.fin[1]), 23)
        self.assertEqual(len(self.fin[3]), 19)
        p = self.byid[388]
        self.assertEqual((p["st"], p["di"], p["dj"], p["ft"], p["L"]), (0, 0, 1, 0, 1.0))

    def test_transitions(self):
        initial = set(self.init.values())
        for c, rows in self.succ.items():
            for di, dj, nxt, pid in rows:
                self.assertIn(nxt, self.succ)
                self.assertLessEqual(max(abs(di), abs(dj)), 1)
                if pid >= 0:
                    p = self.byid[pid]
                    self.assertEqual(nxt, self.init[p["ft"]])
                    # pid really ends with this step: it is in Finals(c) at k = U - 2 with remaining shift (di, dj).
                    # An initial configuration has no real Finals block (one dummy line), so there
                    # the primitive must be a 2-cell one of that heading with this shift.
                    if c in initial:
                        self.assertEqual((p["st"], len(p["trace"]), p["di"], p["dj"]),
                                         (self.theta_of[c], 2, di, dj))
                    else:
                        self.assertIn((p["ft"], di, dj, len(p["trace"]) - 2, pid), self.fin[c])
                else:
                    self.assertNotIn(nxt, initial)

    def test_finals_match_traces(self):
        initial = set(self.init.values())
        for c, rows in self.fin.items():
            if c in initial:
                self.assertEqual(rows, [(self.theta_of[c], 0, 0, 0, -1)])
                continue
            ks = set()
            for ft, di, dj, k, pid in rows:
                p = self.byid[pid]
                ks.add(k)
                self.assertEqual(ft, p["ft"])
                ti, tj = p["trace"][k]
                self.assertEqual((ti + di, tj + dj), (p["di"], p["dj"]))
            self.assertEqual(len(ks), 1, c)  # one k per configuration (paper "The Search Space")

    def test_bundles(self):
        # RECON 3 and DESIGN 3.3: 52 / 45 / 78 per heading class, sum 880, none shared
        owner = defaultdict(set)
        sizes = {}
        for th, start in self.init.items():
            seen, stack = {start}, [start]
            while stack:
                c = stack.pop()
                for _, _, nxt, pid in self.succ[c]:
                    if pid < 0 and nxt not in seen:
                        seen.add(nxt)
                        stack.append(nxt)
            sizes[th] = len(seen)
            for c in seen:
                owner[c].add(th)
        for th, n in sizes.items():
            self.assertEqual(n, {0: 52, 2: 78, 1: 45}[0 if th % 4 == 0 else (2 if th % 2 == 0 else 1)], th)
        self.assertEqual(sum(sizes.values()), 880)
        self.assertTrue(all(len(o) == 1 for o in owner.values()))


class CodeClaims(unittest.TestCase):
    """RECON.md and DESIGN.md 8: tie-breaking and bitset size in the upstream code."""

    def test_nodecompare_only_f(self):
        lines = read(os.path.join(ROOT, "src", "KC_searching.cpp")).split("\n")
        self.assertIn("NodeCompare::operator()", lines[149])
        body = "\n".join(lines[149:157])
        self.assertIn("return n1->f > n2->f;", body)
        self.assertNotIn("->g", body)

    def test_bitset_size(self):
        hpp = read(os.path.join(ROOT, "include", "common.hpp"))
        vals = {k: int(re.search(r"#define %s (\d+)" % k, hpp).group(1))
                for k in ("MAX_MAP_WIDTH", "MAX_MAP_HEIGHT", "MAX_CONFIGS", "MAX_PRIM_ID")}
        self.assertEqual(vals["MAX_MAP_HEIGHT"] * vals["MAX_MAP_WIDTH"] * vals["MAX_CONFIGS"] // 8, 324000000)
        self.assertEqual(vals["MAX_PRIM_ID"], 1000)

    def test_cost_is_length(self):
        src = read(os.path.join(ROOT, "src", "KC_structs.cpp"))
        self.assertIn("return (float)list_all_prims[id]->length;", src)


class MemoryEstimate(unittest.TestCase):
    """DESIGN.md 6: bitset estimates from the real map sizes."""

    def test_numbers(self):
        sizes = {}
        for m in PAPER_MAPS:
            lines = read(os.path.join(ROOT, "maps", m + ".map")).split("\n")
            sizes[m] = (int(lines[1].split()[1]), int(lines[2].split()[1]))
        self.assertEqual(sizes, {"AR0304SR": (512, 512), "ht_0_hightown": (514, 514),
                                 "Moscow_0_512": (512, 512), "Labyrinth": (1024, 768)})
        h, w = sizes["Labyrinth"]
        self.assertEqual(h * w * 880 // 8, 86507520)
        self.assertEqual(h * w * 880 * 4 // 8, 346030080)
        self.assertEqual(h * w * 64 // 8, 6291456)
        self.assertEqual(512 * 512 * 3520 // 8, 115343360)
        self.assertEqual(1200 * 1200 * 3520 // 8, 633600000)
        txt = read(os.path.join(RESULTS, "phase1_memory_estimate.txt"))
        for n in ("86507520", "346030080", "115343360", "6291456", "633600000"):
            self.assertIn(n, txt)


class ExperimentCounts(unittest.TestCase):
    """DESIGN.md 7.1 and STATUS.md (B-002): test counts of the paper's res/ files."""

    def test_25710(self):
        tot = {}
        for m in PAPER_MAPS + ["AR0307SR"]:
            with open(os.path.join(RES, "%s_base_mesh_info_base_control_set_w1_R0_A0.txt" % m)) as f:
                tot[m] = int(f.readline().split()[1])
        self.assertEqual(tot, {"AR0304SR": 4020, "ht_0_hightown": 4200, "Moscow_0_512": 5490,
                               "Labyrinth": 12000, "AR0307SR": 10140})
        self.assertEqual(sum(tot[m] for m in PAPER_MAPS), 25710)

    def test_labyrinth_w1_incomplete_and_w2_same_instances(self):
        def tests(path):
            out, cur = [], None
            with open(path) as f:
                for line in f:
                    if line.startswith("=== Test"):
                        cur = {"algos": 0}
                        out.append(cur)
                    elif line.startswith("Start:"):
                        cur["s"] = line.split(":")[1].strip()
                    elif line.startswith("Goal:"):
                        cur["g"] = line.split(":")[1].strip()
                    elif line.startswith("Algorithm:"):
                        cur["algos"] += 1
            return out
        w1 = tests(os.path.join(RES, "Labyrinth_base_mesh_info_base_control_set_w1_R0_A0.txt"))
        w2 = tests(os.path.join(RES, "Labyrinth_base_mesh_info_base_control_set_w2_R0_A0.txt"))
        self.assertEqual(len(w1), 10144)
        self.assertEqual(sum(t["algos"] for t in w1), 30430)
        self.assertEqual(w1[-1]["algos"], 1)
        self.assertTrue(all(t["algos"] == 3 for t in w1[:-1]))
        self.assertEqual(len(w2), 12000)
        self.assertTrue(all(t["algos"] == 3 for t in w2))
        self.assertEqual([(t["s"], t["g"]) for t in w1[:10143]], [(t["s"], t["g"]) for t in w2[:10143]])


class ReadmeTask(unittest.TestCase):
    """DESIGN.md 11: README task costs (results/phase1_readme_task/)."""

    def get(self, w, planner):
        txt = read(os.path.join(RESULTS, "phase1_readme_task", w, "result_%s.txt" % planner))
        return float(re.search(r"Path Cost: ([\d.]+)", txt).group(1))

    def test_costs(self):
        for p in ("LBAstar", "LazyLBAstar", "MeshAstar"):
            self.assertEqual(self.get("w1", p), 1267.14)
        self.assertEqual(self.get("w8", "LBAstar"), 1501.56)
        self.assertEqual(self.get("w8", "LazyLBAstar"), 1501.56)
        self.assertEqual(self.get("w8", "MeshAstar"), 1604.46)
        self.assertEqual("%.1f" % (100 * 1501.56 / 1267.14), "118.5")
        self.assertEqual("%.1f" % (100 * 1604.46 / 1267.14), "126.6")
        self.assertAlmostEqual(8 * 1267.14, 10137.12, places=6)


class SolvedOnlyBaseline(unittest.TestCase):
    """B-004 fix: solved-only numbers in results/baseline_2d_summary_solved_only.txt."""

    def test_solved_only(self):
        with open(os.path.join(RESULTS, "baseline_2d.csv"), newline="") as f:
            rows = list(csv.DictReader(f))
        txt = read(os.path.join(RESULTS, "baseline_2d_summary_solved_only.txt"))
        for w in ("1", "2"):
            for p in ("LBA*", "LazyLBA*", "MeshA*"):
                r = [x for x in rows if x["weight"] == w and x["planner"] == p and x["solved"] == "1"]
                self.assertEqual(len(r), 30)
                line = "w=%s %-9s solved n=30 median_time=%.4fs" % (w, p, statistics.median(float(x["total_time_s"]) for x in r))
                self.assertIn(line.replace(" median", " mean_time=%.4fs median" % statistics.mean(float(x["total_time_s"]) for x in r)), txt)
        # B-004 correction: 3 unsolved instances search far (> 500000 LBA* expansions)
        far = {(x["map"], x["test_index"]) for x in rows
               if x["solved"] != "1" and x["planner"] == "LBA*" and int(x["expansions"]) > 500000}
        self.assertEqual(far, {("AR0304SR", "3438"), ("ht_0_hightown", "3207"), ("ht_0_hightown", "4179")})


class NoEmDash(unittest.TestCase):
    """CLAUDE.md rule 2 on the files we write (upstream README.md is tracked in BUGS.md B-008)."""

    def test_no_em_dash(self):
        bad = []
        for top in ("docs", "results", "scripts", "tests"):
            for dp, _, fs in os.walk(os.path.join(ROOT, top)):
                for fn in fs:
                    path = os.path.join(dp, fn)
                    with open(path, "rb") as f:
                        if b"\xe2\x80\x94" in f.read():
                            bad.append(os.path.relpath(path, ROOT))
        with open(os.path.join(ROOT, "CLAUDE.md"), "rb") as f:
            if b"\xe2\x80\x94" in f.read():
                bad.append("CLAUDE.md")
        self.assertEqual(bad, [])


if __name__ == "__main__":
    unittest.main()
