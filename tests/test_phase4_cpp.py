"""Tester's Phase 4 tests: the C++ 4D mode of ./mesh_astar (src/KC_speed4d.cpp). Standard library only.

Covered:
  T19 against the C++ loader (DESIGN.md 2.6 reader contract): the 5 cases (a) to (e) and their Phase 3 variants,
      plus new broken files: truncated control set and mesh file, wrong K in the header, duplicate primitive ID,
      wrong speed values, start speed line not matching the heading, unknown primitive and unknown next
      configuration in a mesh row, a cost that is not a number, an empty file, a missing file.
      Expected: exit 2, a message starting with "error:" on stderr, no result file and no --stats-out file.
  T11 CLI errors and edge cases: w < 1 refused in 4D (exit 2), 2D keeps the upstream weight rule, bad --h-scale,
      --time-limit and --speeds, 4D-only flags refused in 2D mode, --speeds outside single mode.
  T12 time limit: a timeout is reported cleanly (status timeout, solved 0, cost -1, empty path, exit 0).
  T13 bitset sizing on the largest map (Labyrinth, 1024 x 768) at K = 4, with a time limit.
  Goal speed 0 = any: cost(any) = min over v of cost(goal speed v), and fixed goal speeds are respected.
  Non-square maps (H != W, a check of the index formula layer x H x W + i x W + j): all four C++ planners
      against the Tester's Dijkstra, every path checked with the Tester's checker.
  T7b (fast part): C++ against the Python prototype on a small bounded subset of the T7 crops (3 per K), every
      common counter compared exactly; set SLOW_TESTS=1 for a larger subset (20 per K, a few minutes).
  The Tester's long runs (results/tester_phase4_2d.csv, results/tester_phase4_oracle_*.csv) are checked by
      reading their CSV files with the pass rules (no new runs).

Default suite: about 25 s for this file. SLOW_TESTS=1 adds the larger T7b subset.
"""

import csv
import json
import math
import os
import random
import shutil
import subprocess
import sys
import tempfile
import unittest
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tester4d_lib as L  # noqa: E402

ROOT = L.ROOT
BIN = os.path.join(ROOT, "mesh_astar")
DATA = os.path.join(ROOT, "data")
SLOW = os.environ.get("SLOW_TESTS") == "1"
POOL = ThreadPoolExecutor(int(os.environ.get("TEST_WORKERS", "4")))  # at most 4 C++ processes at once; TEST_WORKERS=2 when the laptop is in use
TMP = None


def setUpModule():
    global TMP
    TMP = tempfile.mkdtemp(prefix="tester_p4_")
    if not os.path.exists(BIN):
        raise unittest.SkipTest("no ./mesh_astar; build it first")


def tearDownModule():
    shutil.rmtree(TMP, ignore_errors=True)


def cs(K):
    return os.path.join(DATA, "speed_K%d_control_set.txt" % K)


def mi(K):
    return os.path.join(DATA, "speed_K%d_mesh_info.txt" % K)


def cpp(args, timeout=300):
    p = subprocess.run([BIN] + args, capture_output=True, text=True, cwd=ROOT, timeout=timeout)
    return p.returncode, p.stdout, p.stderr


def cpp4(map_path, K, start, goal, planner="all", w=1.0, x=0.99, extra=(), prim=None, mesh=None, timeout=300):
    """One 4D run with --stats-out; returns (exit code, list of JSON dicts, stderr)."""
    fd, stats = tempfile.mkstemp(suffix=".jsonl", dir=TMP)
    os.close(fd)
    os.remove(stats)
    args = ["--mode", "single", "--speeds", str(K), "--map", map_path, "--prim", prim or cs(K),
            "--mesh", mesh or mi(K), "--start", L.state_text(start), "--goal", L.state_text(goal),
            "--planner", planner, "--weight", repr(w), "--h-scale", repr(x), "--stats-out", stats,
            "--out-prefix", "-"] + list(extra)
    rc, out, err = cpp(args, timeout=timeout)
    js = []
    if os.path.exists(stats):
        with open(stats) as f:
            js = [json.loads(ln) for ln in f if ln.strip()]
        os.remove(stats)
    return rc, js, err


def read_csv(path):
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def read_text(path):
    with open(path) as f:
        return f.read()


def tmp_map(name, grid):
    p = os.path.join(TMP, name + ".map")
    L.write_map(p, grid)
    return p


# ==============================================================================================
# T19 against the C++ loader
# ==============================================================================================

class T19CppReaderReject(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.map = tmp_map("t19", L.empty_grid(12, 12))
        k2 = read_text(cs(2)).split("\n")
        base = read_text(os.path.join(DATA, "base_control_set.txt")).split("\n")
        m2 = read_text(mi(2)).split("\n")
        bm = read_text(os.path.join(DATA, "base_mesh_info.txt")).split("\n")

        def drop_nth(lines, prefix, n):
            idx = [i for i, ln in enumerate(lines) if ln.startswith(prefix)]
            return lines[:idx[n]] + lines[idx[n] + 1:]

        def replace_nth(lines, prefix, n, new):
            idx = [i for i, ln in enumerate(lines) if ln.startswith(prefix)]
            out = list(lines)
            out[idx[n]] = new
            return out

        def write(name, lines):
            p = os.path.join(TMP, name)
            with open(p, "w") as f:
                f.write("\n".join(lines))
            return p

        F = {}
        n_cost = sum(1 for ln in k2 if ln.startswith("cost is:"))
        # the 5 T19 cases and the Phase 3 variants
        F["a_first"] = write("a_first.txt", drop_nth(k2, "cost is:", 0))
        F["a_middle"] = write("a_middle.txt", drop_nth(k2, "cost is:", n_cost // 2))
        F["a_last"] = write("a_last.txt", drop_nth(k2, "cost is:", n_cost - 1))
        gi = [i for i, ln in enumerate(base) if ln.startswith("goal state")][100]
        F["b"] = write("b.txt", base[:gi + 1] + ["goal speed: 1"] + base[gi + 1:])
        gi = [i for i, ln in enumerate(base) if ln.startswith("length is")][7]
        F["b_cost"] = write("b_cost.txt", base[:gi + 1] + ["cost is: 1.0"] + base[gi + 1:])
        F["x_start_speed"] = write("x_ss.txt", drop_nth(k2, "start speed:", 700))
        F["x_goal_speed"] = write("x_gs.txt", drop_nth(k2, "goal speed:", 1))
        F["x_header"] = write("x_hdr.txt", drop_nth(k2, "speed values:", 0))
        F["e_init"] = write("e_init.txt", drop_nth(m2, "control-set-start with theta:", 17))
        F["e_goaltype"] = write("e_goaltype.txt", drop_nth(m2, "in goal type:", 5))
        F["e_init_2d"] = write("e_init_2d.txt", drop_nth(bm, "control-set-start with theta:", 3))
        # new broken files (Phase 4 Tester)
        F["f_trunc_cs"] = write("f_trunc_cs.txt", k2[:int(len(k2) * 0.6)])          # cut inside a block
        F["f_trunc_mesh"] = write("f_trunc_mesh.txt", m2[:int(len(m2) * 0.7)])
        F["f_trunc_cs_2d"] = write("f_trunc_cs_2d.txt", base[:int(len(base) * 0.6)])
        F["f_trunc_mesh_2d"] = write("f_trunc_mesh_2d.txt", bm[:int(len(bm) * 0.7)])
        last = [i for i, ln in enumerate(k2) if ln.startswith("===== prim description")][-1]
        F["f_last_block_k2"] = write("f_last_k2.txt", k2[:last])                  # cut at a block boundary
        last = [i for i, ln in enumerate(base) if ln.startswith("===== prim description")][-1]
        F["f_last_block_2d"] = write("f_last_2d.txt", base[:last])
        F["g_header_K3"] = write("g_hdr3.txt", replace_nth(k2, "speed levels:", 0, "speed levels: 3"))
        ids = [ln for ln in k2 if ln.startswith("prim ID is:")]
        F["h_dup_id"] = write("h_dup.txt", replace_nth(k2, "prim ID is:", 10, ids[9]))
        F["i_values_count"] = write("i_cnt.txt", replace_nth(k2, "speed values:", 0, "speed values: 1.0"))
        F["j_values_order"] = write("j_ord.txt", replace_nth(k2, "speed values:", 0, "speed values: 1.25 1.0"))
        F["k_speed_mismatch"] = write("k_mis.txt", replace_nth(k2, "start speed:", 3, "start speed: 2"))
        F["m_cost_text"] = write("m_cost.txt", replace_nth(k2, "cost is:", 5, "cost is: abc"))
        F["n_empty"] = write("n_empty.txt", [])
        row = [i for i, ln in enumerate(m2) if ln == "0 1 1 1388"][0]
        bad = list(m2)
        bad[row] = "0 1 1 99999"
        F["l_unknown_prim"] = write("l_prim.txt", bad)
        bad = list(m2)
        bad[row + 2] = "0 1 999999 -1"
        F["l_unknown_next"] = write("l_next.txt", bad)
        cls.F = F
        s4, g4, s3, g3 = "2 2 0 1", "9 9 0 0", "2 2 0", "9 9 0"
        K2, M2, M3 = cs(2), mi(2), mi(3)
        BC, BM = os.path.join(DATA, "base_control_set.txt"), os.path.join(DATA, "base_mesh_info.txt")

        def d4(K, prim, mesh):
            return ["--speeds", str(K), "--prim", prim, "--mesh", mesh, "--start", s4, "--goal", g4]

        def d2(prim, mesh):
            return ["--prim", prim, "--mesh", mesh, "--start", s3, "--goal", g3]

        cls.cases = {
            "a_first": d4(2, F["a_first"], M2), "a_middle": d4(2, F["a_middle"], M2),
            "a_last": d4(2, F["a_last"], M2),
            "b_2d": d2(F["b"], BM), "b_k1": d4(1, F["b"], BM), "b_cost_2d": d2(F["b_cost"], BM),
            "b_cost_k1": d4(1, F["b_cost"], BM),
            "c": d4(3, K2, M3), "c_mesh": d4(2, K2, M3),
            "d": d2(K2, M2),
            "e_init": d4(2, K2, F["e_init"]), "e_goaltype": d4(2, K2, F["e_goaltype"]),
            "e_init_2d": d2(BC, F["e_init_2d"]), "e_init_k1": d4(1, BC, F["e_init_2d"]),
            "x_start_speed": d4(2, F["x_start_speed"], M2), "x_goal_speed": d4(2, F["x_goal_speed"], M2),
            "x_header": d4(2, F["x_header"], M2),
            "f_trunc_cs": d4(2, F["f_trunc_cs"], M2), "f_trunc_mesh": d4(2, K2, F["f_trunc_mesh"]),
            "f_trunc_cs_2d": d2(F["f_trunc_cs_2d"], BM),
            "f_last_block_k2": d4(2, F["f_last_block_k2"], M2), "f_last_block_2d": d2(F["f_last_block_2d"], BM), "f_trunc_mesh_2d": d2(BC, F["f_trunc_mesh_2d"]),
            "g_header_K3_as_3": d4(3, F["g_header_K3"], M3), "g_header_K3_as_2": d4(2, F["g_header_K3"], M2),
            "h_dup_id": d4(2, F["h_dup_id"], M2),
            "i_values_count": d4(2, F["i_values_count"], M2), "j_values_order": d4(2, F["j_values_order"], M2),
            "k_speed_mismatch": d4(2, F["k_speed_mismatch"], M2), "m_cost_text": d4(2, F["m_cost_text"], M2),
            "n_empty_cs": d4(2, F["n_empty"], M2), "n_empty_mesh": d4(2, K2, F["n_empty"]),
            "n_empty_2d": d2(F["n_empty"], BM),
            "l_unknown_prim": d4(2, K2, F["l_unknown_prim"]), "l_unknown_next": d4(2, K2, F["l_unknown_next"]),
            "o_missing": d4(2, os.path.join(TMP, "no_such_file.txt"), M2),
            "o_missing_map": ["--speeds", "2", "--prim", K2, "--mesh", M2, "--start", s4, "--goal", g4,
                              "--map", os.path.join(TMP, "no_such.map")],
            "ok_k2": d4(2, K2, M2), "ok_k1": d4(1, BC, BM), "ok_2d": d2(BC, BM),
        }

        def one(item):
            name, args = item
            d = os.path.join(TMP, "out_" + name)
            os.makedirs(d)
            st = os.path.join(d, "stats.jsonl")
            extra = ["--stats-out", st] if "--speeds" in args else []
            r = cpp(["--mode", "single", "--map", cls.map] + args + ["--out-prefix", d + "/r_"] + extra)
            return name, r, sorted(os.listdir(d))

        cls.res = {n: (r, files) for n, r, files in POOL.map(one, cls.cases.items())}

    def assertRejected(self, case):
        (rc, out, err), files = self.res[case]
        self.assertEqual(rc, 2, "%s: exit %d, stderr %r" % (case, rc, err[-300:]))
        self.assertIn("error", err.lower(), "%s: no error message: %r" % (case, err[-300:]))
        self.assertEqual(files, [], "%s: result or stats files written for a broken input: %r" % (case, files))

    def test_a_k2_file_one_cost_line_removed(self):
        for c in ("a_first", "a_middle", "a_last"):
            self.assertRejected(c)

    def test_b_base_file_one_speed_line_added(self):
        for c in ("b_2d", "b_k1", "b_cost_2d", "b_cost_k1"):
            self.assertRejected(c)

    def test_c_k2_file_with_speeds_3(self):
        self.assertRejected("c")
        self.assertRejected("c_mesh")

    def test_d_header_file_without_speeds(self):
        self.assertRejected("d")

    def test_e_mesh_one_initial_configuration_line_removed(self):
        for c in ("e_init", "e_goaltype", "e_init_2d", "e_init_k1"):
            self.assertRejected(c)

    def test_more_missing_lines(self):
        for c in ("x_start_speed", "x_goal_speed", "x_header"):
            self.assertRejected(c)

    def test_new_truncated_files(self):
        for c in ("f_trunc_cs", "f_trunc_mesh", "f_trunc_cs_2d", "f_trunc_mesh_2d", "f_last_block_k2",
                  "f_last_block_2d"):
            self.assertRejected(c)

    def test_new_wrong_header_and_values(self):
        for c in ("g_header_K3_as_3", "g_header_K3_as_2", "i_values_count", "j_values_order", "k_speed_mismatch",
                  "m_cost_text"):
            self.assertRejected(c)

    def test_new_duplicate_primitive_id(self):
        self.assertRejected("h_dup_id")

    def test_new_bad_mesh_rows(self):
        for c in ("l_unknown_prim", "l_unknown_next"):
            self.assertRejected(c)

    def test_new_empty_and_missing_files(self):
        for c in ("n_empty_cs", "n_empty_mesh", "n_empty_2d", "o_missing", "o_missing_map"):
            self.assertRejected(c)

    def test_unbroken_files_are_accepted(self):
        for c, n in (("ok_k2", 5), ("ok_k1", 5), ("ok_2d", 3)):
            (rc, out, err), files = self.res[c]
            self.assertEqual(rc, 0, "%s: %s" % (c, err[-300:]))
            self.assertEqual(len([f for f in files if f.startswith("r_")]) + (1 if "stats.jsonl" in files else 0),
                             n, "%s: %r" % (c, files))


# ==============================================================================================
# T11 CLI errors and edge cases, T12 time limit, T13 large map
# ==============================================================================================

class T11CppCli(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.map = tmp_map("t11", L.empty_grid(16, 16))

    def run4(self, extra, start="1 1 0 1", goal="10 10 0 0", K="2"):
        return cpp(["--mode", "single", "--speeds", K, "--map", self.map, "--prim", cs(2), "--mesh", mi(2),
                    "--start", start, "--goal", goal, "--out-prefix", "-"] + extra)

    def run4_files(self, extra):
        """4D run with result files and --stats-out in a fresh directory; returns (rc, stderr, files, stats text)."""
        d = tempfile.mkdtemp(dir=TMP)
        st = os.path.join(d, "s.jsonl")
        rc, out, err = cpp(["--mode", "single", "--speeds", "2", "--map", self.map, "--prim", cs(2), "--mesh", mi(2),
                            "--start", "1 1 0 1", "--goal", "10 10 0 0", "--planner", "lba", "--stats-out", st,
                            "--out-prefix", d + "/r_"] + extra)
        files = sorted(os.listdir(d))
        text = read_text(st) if os.path.exists(st) else ""
        return rc, err, files, text

    def test_b011_unknown_options_and_extra_args_refused_in_4d(self):
        """B-011 regression: typos, unknown options, missing values and leftover arguments stop 4D mode."""
        for extra in (["--timelimit", "5"], ["--hscale", "0.5"], ["--bogus"], ["extra_arg"], ["--time-limit"],
                      ["--weight", "2", "leftover", "more"]):
            rc, err, files, text = self.run4_files(extra)
            self.assertEqual(rc, 2, "%r: exit %d %r" % (extra, rc, err[-200:]))
            self.assertEqual(files, [], "%r wrote files %r" % (extra, files))

    def test_b011_2d_mode_keeps_upstream_option_handling(self):
        d = tempfile.mkdtemp(dir=TMP)
        rc, out, err = cpp(["--mode", "single", "--map", self.map, "--prim", os.path.join(DATA, "base_control_set.txt"),
                            "--mesh", os.path.join(DATA, "base_mesh_info.txt"), "--start", "1 1 0",
                            "--goal", "10 10 0", "--out-prefix", d + "/", "--bogus"])
        self.assertEqual(rc, 0, err[-200:])
        self.assertIn("unrecognized option", err)
        self.assertEqual(len(os.listdir(d)), 3)

    def test_b012_non_finite_float_values_refused_and_json_strict(self):
        """B-012 regression: values that are not finite after the cast to float are refused; the stats JSON of a
        valid run parses with a strict parser (no inf, nan or Infinity)."""
        for extra in (["--weight", "1e40"], ["--weight", "inf"], ["--weight", "nan"], ["--weight", "-inf"],
                      ["--time-limit", "1e400"], ["--h-scale", "nan"]):
            rc, err, files, text = self.run4_files(extra)
            self.assertEqual(rc, 2, "%r: exit %d %r" % (extra, rc, err[-200:]))
            self.assertEqual(files, [], "%r wrote files %r" % (extra, files))

        def strict(c):
            raise ValueError("non-finite constant %s" % c)
        for extra in (["--weight", "3.4e38"], ["--weight", "1", "--h-scale", "1e-50"], ["--time-limit", "1e30"]):
            rc, err, files, text = self.run4_files(extra)
            self.assertEqual(rc, 0, "%r: %r" % (extra, err[-200:]))
            lines = [ln for ln in text.splitlines() if ln.strip()]
            self.assertEqual(len(lines), 1)
            j = json.loads(lines[0], parse_constant=strict)
            self.assertTrue(math.isfinite(j["weight"]), extra)

    def test_weight_below_one_refused_in_4d(self):
        futs = {w: POOL.submit(self.run4, ["--weight", w]) for w in ("0.5", "0.999", "0", "-1", "nan", "abc", "")}
        for w, f in futs.items():
            rc, out, err = f.result()
            self.assertEqual(rc, 2, "--weight %r: exit %d %r" % (w, rc, err[-200:]))
        for w in ("1", "1.0", "2.5"):
            rc, out, err = self.run4(["--weight", w])
            self.assertEqual(rc, 0, "--weight %r: %r" % (w, err[-200:]))

    def test_2d_keeps_upstream_weight_rule(self):
        # 2D mode is upstream: a weight below 1 is accepted there (only 4D refuses it).
        d = os.path.join(TMP, "w2d")
        os.makedirs(d, exist_ok=True)
        rc, out, err = cpp(["--mode", "single", "--map", self.map, "--prim", os.path.join(DATA, "base_control_set.txt"),
                            "--mesh", os.path.join(DATA, "base_mesh_info.txt"), "--start", "1 1 0",
                            "--goal", "10 10 0", "--out-prefix", d + "/", "--weight", "0.5"])
        self.assertEqual(rc, 0, err[-300:])
        self.assertEqual(len(os.listdir(d)), 3)

    def test_bad_values_refused(self):
        bad = [["--h-scale", "-0.1"], ["--h-scale", "1.5"], ["--h-scale", "x"], ["--time-limit", "-1"],
               ["--time-limit", "abc"], ["--planner", "dijkstra"]]
        futs = [POOL.submit(self.run4, b) for b in bad]
        futs += [POOL.submit(self.run4, [], K=k) for k in ("0", "5", "2x", "-1")]
        futs += [POOL.submit(self.run4, [], start=s) for s in ("1 1 0", "1 1 0 3", "1 1 0 0", "1 1 16 1",
                                                               "1 16 0 1", "1 1 0 1 1")]
        futs += [POOL.submit(self.run4, [], goal=g) for g in ("10 10 0", "10 10 0 3", "-1 10 0 0", "10 10 0 -1")]
        for f in futs:
            rc, out, err = f.result()
            self.assertEqual(rc, 2, err[-200:])
            self.assertIn("error", err.lower())

    def test_4d_flags_refused_in_2d_mode(self):
        base = ["--mode", "single", "--map", self.map, "--prim", os.path.join(DATA, "base_control_set.txt"),
                "--mesh", os.path.join(DATA, "base_mesh_info.txt"), "--start", "1 1 0", "--goal", "10 10 0",
                "--weight", "1"]
        for extra in (["--planner", "mesh"], ["--time-limit", "5"], ["--h-scale", "0.99"],
                      ["--stats-out", os.path.join(TMP, "never.jsonl")], ["--profile-heuristic"]):
            d = os.path.join(TMP, "f2d_" + extra[0].strip("-"))
            os.makedirs(d, exist_ok=True)
            rc, out, err = cpp(base + extra + ["--out-prefix", d + "/"])
            self.assertEqual(rc, 2, "%r: exit %d" % (extra, rc))
            self.assertEqual(os.listdir(d), [], "%r wrote result files" % extra)
        self.assertFalse(os.path.exists(os.path.join(TMP, "never.jsonl")))

    def test_speeds_needs_single_mode(self):
        rc, out, err = cpp(["--mode", "benchmark", "--speeds", "2"])
        self.assertEqual(rc, 2, err[-200:])

    def test_time_limit_reports_cleanly(self):
        """T12: README task on Labyrinth at K = 4 with a 0.05 s CPU limit."""
        rc, js, err = cpp4(L.map_path("Labyrinth"), 4, (124, 180, 4, 1), (631, 742, 0, 0), planner="all",
                           x=1.0, extra=["--time-limit", "0.05"])
        self.assertEqual(rc, 0, err[-300:])
        self.assertEqual(sorted(j["planner"] for j in js), ["lazylba", "lba", "lba_strong", "mesh"])
        for j in js:
            self.assertEqual((j["status"], j["solved"], j["timeout"], j["cost"], j["path_prims"], j["num_prims"]),
                             ("timeout", 0, 1, -1, [], 0), j["planner"])
            self.assertLess(j["search_time_s"], 2.0)

    def test_largest_map_bitset_sizing(self):
        """T13 on the largest map in maps/ (Labyrinth, 1024 x 768 cells) at K = 4, README task, CPU limit 1 s per
        planner (10 s with SLOW_TESTS=1)."""
        sizes = {}
        for name in os.listdir(os.path.join(ROOT, "maps")):
            if name.endswith(".map") and name != "my_map.map":
                g = L.read_map(os.path.join(ROOT, "maps", name))
                sizes[name[:-4]] = (g.H * g.W, g.H, g.W)
        big = max(sizes, key=lambda n: sizes[n][0])
        self.assertEqual(big, "Labyrinth")
        _, H, W = sizes[big]
        n_cfg = read_text(mi(4)).count("start type is:")
        tl = 10.0 if SLOW else 1.0
        rc, js, err = cpp4(L.map_path(big), 4, (124, 180, 4, 1), (631, 742, 0, 0), planner="all", x=1.0,
                           extra=["--time-limit", str(tl)], timeout=200)
        self.assertEqual(rc, 0, err[-300:])
        for j in js:
            L_ = n_cfg if j["planner"] == "mesh" else 64
            self.assertEqual(j["num_layers"], L_, j["planner"])
            self.assertEqual(j["bitset_bytes"], (H * W * L_ + 7) // 8, j["planner"])
            self.assertIn(j["status"], ("solved", "timeout"))
            if j["status"] == "timeout":
                self.assertLess(j["search_time_s"], tl * 1.2 + 1.0)


# ==============================================================================================
# Goal speed 0 = any, non-square maps against the Tester's Dijkstra
# ==============================================================================================

def ns_instances():
    """Non-square crops of AR0304SR and ht_0_hightown (24 x 80 and 80 x 24), seed 8706, K = 2 and 4.
    Default suite: the K = 2 ones (8 instances); SLOW_TESTS=1: also K = 4."""
    out = []
    rnd = random.Random("8706:nonsquare")
    for (name, h, w) in (("AR0304SR", 24, 80), ("AR0304SR", 80, 24), ("ht_0_hightown", 24, 80),
                         ("ht_0_hightown", 80, 24)):
        g = L.paper_map(name)
        for K in (2, 4):
            for _ in range(2):
                while True:
                    i0, j0 = rnd.randrange(0, g.H - h), rnd.randrange(0, g.W - w)
                    c = L.crop(g, i0, j0, h, w)
                    cells = [(i, j) for i in range(h) for j in range(w) if c.free[i][j]]
                    if len(cells) >= 0.5 * h * w:
                        break
                s, t = rnd.sample(cells, 2)
                out.append(dict(name="%s_%dx%d_%d_%d_K%d" % (name, h, w, i0, j0, K), grid=c, K=K,
                                start=(s[0], s[1], rnd.randrange(16), rnd.randint(1, K)),
                                goal=(t[0], t[1], rnd.randrange(16), rnd.choice([0, rnd.randint(1, K)]))))
    return [x for x in out if SLOW or x["K"] == 2]


class NonSquareAndGoalSpeed(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.inst = ns_instances()

        def one(x):
            mp = tmp_map(x["name"], x["grid"])
            rc, js, err = cpp4(mp, x["K"], x["start"], x["goal"], planner="all", x=0.99)
            _, by_a = L.load_prims(x["K"])
            d = L.dijkstra(x["grid"], by_a, x["K"], x["start"], x["goal"], deadline=None)[0]
            return x, rc, js, err, d

        cls.res = list(POOL.map(one, cls.inst))

    def test_nonsquare_equal_to_dijkstra_and_paths_valid(self):
        solved = 0
        for x, rc, js, err, d in self.res:
            self.assertEqual(rc, 0, err[-300:])
            self.assertEqual(len(js), 4)
            by_id, _ = L.load_prims(x["K"])
            for j in js:
                self.assertEqual(j["solved"], int(d is not None), "%s %s" % (x["name"], j["planner"]))
                if d is None:
                    continue
                solved += 1
                self.assertLessEqual(abs(j["cost"] - d), 1e-5 * d, "%s %s" % (x["name"], j["planner"]))
                e = L.check_path(x["grid"], by_id, x["K"], x["start"], x["goal"], j["path_prims"],
                                 reported_cost=j["cost"], cost_f64=j["cost_f64"])
                self.assertEqual(e, [], "%s %s" % (x["name"], j["planner"]))
        # solvable: 9 of the 16 instances (K = 2 and 4), 5 of the 8 K = 2 ones
        self.assertGreaterEqual(solved, 36 if SLOW else 20)

    def test_goal_speed_any_is_min_over_fixed_speeds(self):
        g = L.crop(L.paper_map("AR0304SR"), 300, 100, 48, 48)
        mp = tmp_map("goalany", g)
        cells = [(i, j) for i in range(48) for j in range(48) if g.free[i][j]]
        rnd = random.Random("8706:goalany")
        checked = 0
        for _ in range(3):
            s, t = rnd.sample(cells, 2)
            K = 3
            start = (s[0], s[1], rnd.randrange(16), 1)
            th = rnd.randrange(16)
            futs = {v: POOL.submit(cpp4, mp, K, start, (t[0], t[1], th, v), "all", 1.0, 0.99) for v in range(K + 1)}
            res = {v: f.result() for v, f in futs.items()}
            by_id, _ = L.load_prims(K)
            for pl in ("lazylba", "lba", "lba_strong", "mesh"):
                c = {}
                for v in range(K + 1):
                    rc, js, err = res[v]
                    self.assertEqual(rc, 0, err[-200:])
                    j = [q for q in js if q["planner"] == pl][0]
                    c[v] = j["cost"] if j["solved"] else math.inf
                    if j["solved"]:
                        e = L.check_path(g, by_id, K, start, (t[0], t[1], th, v), j["path_prims"],
                                         reported_cost=j["cost"])
                        self.assertEqual(e, [], "%s goal speed %d" % (pl, v))
                fixed = min(c[v] for v in range(1, K + 1))
                if math.isinf(fixed):
                    self.assertTrue(math.isinf(c[0]))
                else:
                    self.assertLessEqual(abs(c[0] - fixed), 1e-5 * fixed, "%s: any %r, fixed %r" % (pl, c[0], c))
                    checked += 1
        self.assertGreater(checked, 0)


# ==============================================================================================
# T7b (fast part): C++ against the Python prototype, every common counter
# ==============================================================================================

T7B_FIELDS = ("status", "solved", "cost", "num_prims", "path_prims", "expansions", "generated_nodes", "peak_open_size",
              "checked_cells", "closed_count", "closed_count_initial", "closed_count_noninitial",
              "heuristic_calls_initial", "heuristic_calls_noninitial", "finals_entries_scanned",
              "finals_entries_invalid", "direct_jumps", "direct_jump_cells_checked", "pruned_successors",
              "prune_finals_scanned", "jump_finals_scanned")


def t7b_subset(n_per_k):
    """Crop instances of the Phase 3 T7 run, picked by the Python wall time recorded in results/tester_phase3_t7.csv
    (from the 25% quantile upwards, so they are not trivial but stay fast)."""
    wall = {}
    for r in read_csv(os.path.join(ROOT, "results", "tester_phase3_t7.csv")):
        if r["kind"] == "crop" and r["w"] == "1.0" and r["x"] == "0.99":
            wall[r["inst"]] = max(wall.get(r["inst"], 0.0), float(r["wall_s"]))
    inst = {r["inst"]: r for r in read_csv(os.path.join(HERE, "data", "tester_phase3_t7_instances.csv"))}
    out = []
    for K in (1, 2, 3, 4):
        ids = sorted((t, i) for i, t in wall.items() if inst[i]["K"] == str(K))
        q = len(ids) // 4
        step = max(1, (len(ids) // 2 - q) // n_per_k) if not SLOW else 1
        out += [inst[i] for _, i in ids[q:q + step * n_per_k:step]]
    return out


class T7bCppVsPython(unittest.TestCase):
    """C++ ./mesh_astar --speeds K against tools/Search Visualization/run4d.py (LBA*, LBA*-strong, MeshA*) at
    w = 1, h-scale 0.99 on T7 crop instances: every common counter, the cost (float32, exact) and the path."""

    @classmethod
    def setUpClass(cls):
        cls.inst = t7b_subset(20 if SLOW else 3)

        def one(r):
            K = int(r["K"])
            st = tuple(int(v) for v in r["start"].split())
            gl = tuple(int(v) for v in r["goal"].split())
            x = dict(kind="crop", map=r["map"], i0=int(r["i0"]), j0=int(r["j0"]))
            mp = L.instance_map_file(x, TMP)
            rc_c, jc, err_c = cpp4(mp, K, st, gl, planner="all", x=0.99, extra=["--time-limit", "60"])
            rc_p, jp, err_p = L.run4d(mp, K, st, gl, planner="all", w=1.0, x=0.99, time_limit=120,
                                      extra=("--no-path",), timeout=600)
            return r, (rc_c, jc, err_c), (rc_p, jp, err_p)

        cls.res = list(POOL.map(one, cls.inst))

    def test_counters_equal(self):
        compared = 0
        for r, (rc_c, jc, err_c), (rc_p, jp, err_p) in self.res:
            self.assertEqual(rc_c, 0, err_c[-300:])
            self.assertEqual(rc_p, 0, err_p[-300:])
            byc = {j["planner"]: j for j in jc}
            for p in jp:
                c = byc[p["planner"]]
                if p["status"] == "timeout" or c["status"] == "timeout":
                    continue
                for k in T7B_FIELDS:
                    self.assertEqual(c[k], p[k], "%s %s %s" % (r["inst"], p["planner"], k))
                self.assertLessEqual(abs(c["cost_f64"] - p["cost_f64"]), 1e-12 * max(1.0, abs(p["cost_f64"])))
                compared += 1
        self.assertGreaterEqual(compared, 3 * len(self.res) - 2)

    def test_lazylba_equals_lba(self):
        for r, (rc_c, jc, err_c), _ in self.res:
            by = {j["planner"]: j for j in jc}
            self.assertEqual(by["lazylba"]["solved"], by["lba"]["solved"], r["inst"])
            if by["lba"]["solved"]:
                self.assertLessEqual(abs(by["lazylba"]["cost"] - by["lba"]["cost"]), 1e-5 * by["lba"]["cost"])


# ==============================================================================================
# The Tester's long Phase 4 runs, read from results/
# ==============================================================================================

class TesterLongRuns(unittest.TestCase):
    def test_2d_regression_and_k1(self):
        p = os.path.join(ROOT, "results", "tester_phase4_2d.csv")
        if not os.path.exists(p):
            self.skipTest("run tests/tester_phase4_2d.py first")
        rows = read_csv(p)
        for v in ("2d", "k1a", "k1b"):
            rv = [r for r in rows if r["variant"] == v]
            self.assertEqual(len(rv), 82, v)
            self.assertEqual([r["task"] for r in rv if r["status"] != "ok"], [], v)

    def test_oracle_dijkstra_vs_cpp(self):
        pc = os.path.join(ROOT, "results", "tester_phase4_oracle_cpp.csv")
        pd = os.path.join(ROOT, "results", "tester_phase4_oracle_dijkstra.csv")
        if not (os.path.exists(pc) and os.path.exists(pd)):
            self.skipTest("run tests/run_phase4_oracle.py first")
        dij = {r["inst"]: r for r in read_csv(pd)}
        cpp_rows = read_csv(pc)
        self.assertEqual(len(dij), 480)
        self.assertEqual(sum(r["status"] == "timeout" for r in dij.values()), 0)
        main = [r for r in cpp_rows if float(r["w"]) == 1.0 and float(r["x"]) == 0.99]
        self.assertEqual(len(main), 480 * 4)
        for r in cpp_rows:
            d = dij[r["inst"]]
            self.assertNotIn(r["status"], ("timeout", "killed", "missing_planner_lines"), r["task"])
            self.assertEqual(int(r["solved"]), int(d["status"] == "solved"), r["task"])
            self.assertEqual(r["path_ok"], "1", r["task"] + " " + r["path_errors"])
            if d["status"] != "solved":
                continue
            self.assertEqual(r["f32_equal"], "1", r["task"])
            c, dc, w, x = float(r["cost"]), float(d["cost"]), float(r["w"]), float(r["x"])
            if (w, x) == (1.0, 0.99):
                self.assertLessEqual(abs(c - dc), 1e-5 * dc, r["task"] + " " + r["planner"])
            self.assertLessEqual(c, w * max(1.0, x / L.RHO) * dc * (1 + 1e-5), r["task"] + " " + r["planner"])


if __name__ == "__main__":
    unittest.main()
