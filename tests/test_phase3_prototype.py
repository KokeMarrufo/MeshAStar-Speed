"""Phase 3 Tester tests: the Python 4D prototype (tools/Search Visualization/run4d.py and friends).

Default suite (plain unittest, about 1 to 2 minutes). The heavy T7 run is tests/run_t7.py; its result
file is checked by tests/test_phase3_t7.py.

Independent checks: maps with tests/tester4d_lib.read_map, control sets with tests/phase2_reader.py,
paths with tests/tester4d_lib.check_path, optimal costs with tests/tester4d_lib.dijkstra. The Student's
code is used only as the thing under test (the CLI, and for the attack tests its heap, reader and
path_check4d.py).

Covered: T19 (reader reject cases of DESIGN.md 2.6), T11 (CLI errors), K = 1 equals the 2D C++ baseline
(costs, expansions, checked cells, primitive sequence) plus our own ./mesh_astar runs, paths and
optimality on small 4D instances (T8 with the Tester's checker, Dijkstra), w > 1 bound (DESIGN.md 4.1),
fixed goal speed, unsolvable instances (T16 style, with the reachable set counted by the Tester's own
search), counters sanity (6.3, T17), determinism (T10), time limit (T12), and the Student's attack list
(libc++ heap copy against the real libc++, path_check4d.py on broken paths, odd inputs).
"""

import csv
import json
import os
import random
import shutil
import subprocess
import sys
import tempfile
import types
import unittest
from concurrent.futures import ThreadPoolExecutor

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import tester4d_lib as L  # noqa: E402

ROOT = L.ROOT
SV = os.path.join(ROOT, "tools", "Search Visualization")
DATA = os.path.join(ROOT, "data")
POOL = ThreadPoolExecutor(6)
REL = 1e-5
TMP = None


def setUpModule():
    global TMP
    TMP = tempfile.mkdtemp(prefix="tester_p3_")


def tearDownModule():
    shutil.rmtree(TMP, ignore_errors=True)


def rel_eq(a, b, tol=REL):
    return abs(a - b) <= tol * max(abs(a), abs(b), 1e-12)


def tmp_map(name, grid):
    p = os.path.join(TMP, name + ".map")
    L.write_map(p, grid)
    return p


def cli(args, timeout=300):
    p = subprocess.run([L.PY, L.RUN4D] + args, capture_output=True, text=True, cwd=ROOT, timeout=timeout)
    return p.returncode, p.stdout, p.stderr


def counters_problems(out):
    """Counters sanity (DESIGN.md 6.3, T17) on the three JSON lines of one run4d.py --planner all call."""
    P = []
    by = {r["planner"]: r for r in out}
    if sorted(by) != ["lba", "lba_strong", "mesh"]:
        return ["planners %r" % sorted(by)]
    keys = ("heuristic_calls_initial", "heuristic_calls_noninitial", "finals_entries_scanned",
            "finals_entries_invalid", "direct_jumps", "direct_jump_cells_checked", "expansions", "checked_cells",
            "generated_nodes", "closed_count", "closed_count_initial", "closed_count_noninitial")
    for r in out:
        for k in keys:
            if not isinstance(r.get(k), int) or r[k] < 0:
                P.append("%s: counter %s = %r" % (r["planner"], k, r.get(k)))
        if P:
            continue
        if r["finals_entries_invalid"] > r["finals_entries_scanned"]:
            P.append("%s: finals invalid > scanned" % r["planner"])
        if r["closed_count"] != r["closed_count_initial"] + r["closed_count_noninitial"]:
            P.append("%s: closed_count != initial + noninitial" % r["planner"])
        if r["heuristic_calls_initial"] + r["heuristic_calls_noninitial"] != r["generated_nodes"]:
            P.append("%s: heuristic calls != generated nodes" % r["planner"])
        if r["planner"] != "mesh":
            for k in ("heuristic_calls_noninitial", "finals_entries_scanned", "direct_jumps", "closed_count_noninitial"):
                if r[k] != 0:
                    P.append("%s: %s = %d, expected 0 for a lattice planner" % (r["planner"], k, r[k]))
        if r["direct_jump_cells_checked"] > r["checked_cells"]:
            P.append("%s: jump cells > checked cells" % r["planner"])
    if P:
        return P
    a, b = by["lba"], by["lba_strong"]
    if a["solved"] != b["solved"] or a["solved"] != by["mesh"]["solved"]:
        P.append("solved flags differ: %d %d %d" % (a["solved"], b["solved"], by["mesh"]["solved"]))
    if b["checked_cells"] > a["checked_cells"]:
        P.append("LBA*-strong checked cells %d > LBA* %d" % (b["checked_cells"], a["checked_cells"]))
    if a["status"] != "timeout" and b["status"] != "timeout" and \
            (a["expansions"] != b["expansions"] or a["generated_nodes"] != b["generated_nodes"]):
        P.append("LBA*-strong expansions/generated differ from LBA* (only the check order should differ)")
    return P


# ==============================================================================================
# T19 and T11: reader contract and CLI errors
# ==============================================================================================

class T19ReaderReject(unittest.TestCase):
    """DESIGN.md 2.6 reader contract, the 5 cases (a) to (e), plus a few more of the same kind."""

    @classmethod
    def setUpClass(cls):
        cls.map = tmp_map("t19_empty", L.empty_grid(12, 12))
        with open(os.path.join(DATA, "speed_K2_control_set.txt")) as f:
            k2 = f.read().split("\n")
        with open(os.path.join(DATA, "base_control_set.txt")) as f:
            base = f.read().split("\n")
        with open(os.path.join(DATA, "speed_K2_mesh_info.txt")) as f:
            mesh2 = f.read().split("\n")

        def drop_nth(lines, prefix, n):
            idx = [i for i, ln in enumerate(lines) if ln.startswith(prefix)]
            return lines[:idx[n]] + lines[idx[n] + 1:]

        def write(name, lines):
            p = os.path.join(TMP, name)
            with open(p, "w") as f:
                f.write("\n".join(lines))
            return p

        n_cost = sum(1 for ln in k2 if ln.startswith("cost is:"))
        cls.files = {}
        cls.files["a_first"] = write("a_first.txt", drop_nth(k2, "cost is:", 0))
        cls.files["a_middle"] = write("a_middle.txt", drop_nth(k2, "cost is:", n_cost // 2))
        cls.files["a_last"] = write("a_last.txt", drop_nth(k2, "cost is:", n_cost - 1))
        gi = [i for i, ln in enumerate(base) if ln.startswith("goal state")][100]
        cls.files["b"] = write("b.txt", base[:gi + 1] + ["goal speed: 1"] + base[gi + 1:])
        gi = [i for i, ln in enumerate(base) if ln.startswith("length is")][7]
        cls.files["b_cost"] = write("b_cost.txt", base[:gi + 1] + ["cost is: 1.0"] + base[gi + 1:])
        cls.files["x_start_speed"] = write("x_ss.txt", drop_nth(k2, "start speed:", 700))
        cls.files["x_goal_speed"] = write("x_gs.txt", drop_nth(k2, "goal speed:", 1))
        cls.files["x_header"] = write("x_hdr.txt", drop_nth(k2, "speed values:", 0))
        cls.files["e_init"] = write("e_init.txt", drop_nth(mesh2, "control-set-start with theta:", 17))
        cls.files["e_goaltype"] = write("e_goaltype.txt", drop_nth(mesh2, "in goal type:", 5))
        cls.k2 = os.path.join(DATA, "speed_K2_control_set.txt")
        cls.m2 = os.path.join(DATA, "speed_K2_mesh_info.txt")
        cls.k3m = os.path.join(DATA, "speed_K3_mesh_info.txt")
        cls.bm = os.path.join(DATA, "base_mesh_info.txt")
        s4, g4, s3, g3 = "2 2 0 1", "9 9 0 0", "2 2 0", "9 9 0"
        cases = {
            "a_first": ["--speeds", "2", "--prim", cls.files["a_first"], "--mesh", cls.m2, "--start", s4, "--goal", g4],
            "a_middle": ["--speeds", "2", "--prim", cls.files["a_middle"], "--mesh", cls.m2, "--start", s4, "--goal", g4],
            "a_last": ["--speeds", "2", "--prim", cls.files["a_last"], "--mesh", cls.m2, "--start", s4, "--goal", g4],
            "b_2d": ["--prim", cls.files["b"], "--mesh", cls.bm, "--start", s3, "--goal", g3],
            "b_k1": ["--speeds", "1", "--prim", cls.files["b"], "--mesh", cls.bm, "--start", s4, "--goal", g4],
            "b_cost": ["--prim", cls.files["b_cost"], "--mesh", cls.bm, "--start", s3, "--goal", g3],
            "c": ["--speeds", "3", "--prim", cls.k2, "--mesh", cls.k3m, "--start", s4, "--goal", g4],
            "c_mesh": ["--speeds", "2", "--prim", cls.k2, "--mesh", cls.k3m, "--start", s4, "--goal", g4],
            "d": ["--prim", cls.k2, "--mesh", cls.m2, "--start", s3, "--goal", g3],
            "e_init": ["--speeds", "2", "--prim", cls.k2, "--mesh", cls.files["e_init"], "--start", s4, "--goal", g4],
            "e_goaltype": ["--speeds", "2", "--prim", cls.k2, "--mesh", cls.files["e_goaltype"], "--start", s4,
                           "--goal", g4],
            "x_start_speed": ["--speeds", "2", "--prim", cls.files["x_start_speed"], "--mesh", cls.m2, "--start", s4,
                              "--goal", g4],
            "x_goal_speed": ["--speeds", "2", "--prim", cls.files["x_goal_speed"], "--mesh", cls.m2, "--start", s4,
                             "--goal", g4],
            "x_header": ["--speeds", "2", "--prim", cls.files["x_header"], "--mesh", cls.m2, "--start", s4, "--goal", g4],
            "ok_k2": ["--speeds", "2", "--prim", cls.k2, "--mesh", cls.m2, "--start", s4, "--goal", g4],
            "ok_2d": ["--start", s3, "--goal", g3],
        }
        futs = {k: POOL.submit(cli, ["--map", cls.map, "--planner", "all", "--no-path"] + v) for k, v in cases.items()}
        cls.res = {k: f.result() for k, f in futs.items()}

    def assertRejected(self, case):
        rc, out, err = self.res[case]
        self.assertEqual(rc, 2, "%s: exit %d, stderr %r" % (case, rc, err[-300:]))
        self.assertEqual(out.strip(), "", "%s: printed results although the input is broken" % case)
        self.assertTrue(err.startswith("error:"), "%s: stderr %r" % (case, err[-300:]))

    def test_a_k2_file_one_cost_line_removed(self):
        for c in ("a_first", "a_middle", "a_last"):
            self.assertRejected(c)

    def test_b_base_file_one_goal_speed_line_added(self):
        self.assertRejected("b_2d")
        self.assertRejected("b_k1")
        self.assertRejected("b_cost")

    def test_c_k2_file_with_speeds_3(self):
        self.assertRejected("c")
        self.assertRejected("c_mesh")   # K = 2 control set with the K = 3 mesh file

    def test_d_header_file_without_speeds(self):
        self.assertRejected("d")

    def test_e_mesh_one_initial_configuration_line_removed(self):
        self.assertRejected("e_init")
        self.assertRejected("e_goaltype")

    def test_more_missing_lines(self):
        for c in ("x_start_speed", "x_goal_speed", "x_header"):
            self.assertRejected(c)

    def test_unbroken_files_are_accepted(self):
        for c in ("ok_k2", "ok_2d"):
            rc, out, err = self.res[c]
            self.assertEqual(rc, 0, "%s: %s" % (c, err[-300:]))
            self.assertEqual(len(out.strip().splitlines()), 3)

    def test_reader_api_raises(self):
        sys.path.insert(0, SV)
        import speed4d_io as io
        for name, K in (("a_first", 2), ("a_middle", 2), ("b", None), ("b", 1), ("x_header", 2)):
            with self.assertRaises(io.SpeedFileError, msg=name):
                io.read_control_set(self.files[name], K)
        with self.assertRaises(io.SpeedFileError):
            io.read_control_set(self.k2, 3)
        with self.assertRaises(io.SpeedFileError):
            io.read_control_set(self.k2, None)
        cs = io.read_control_set(self.k2, 2)
        for name in ("e_init", "e_goaltype"):
            with self.assertRaises(io.SpeedFileError, msg=name):
                io.read_mesh_info(self.files[name], cs)


class T11CliErrors(unittest.TestCase):
    def test_bad_arguments_exit_2(self):
        mp = tmp_map("t11", L.empty_grid(10, 10))
        bad = [
            ["--speeds", "2", "--start", "1 1 0", "--goal", "5 5 0 0"],      # 3 integers with --speeds
            ["--speeds", "2", "--start", "1 1 0 3", "--goal", "5 5 0 0"],    # start speed > K
            ["--speeds", "2", "--start", "1 1 0 0", "--goal", "5 5 0 0"],    # start speed 0
            ["--speeds", "2", "--start", "1 1 0 1", "--goal", "5 5 0 3"],    # goal speed > K
            ["--speeds", "2", "--start", "1 1 16 1", "--goal", "5 5 0 0"],   # theta 16
            ["--speeds", "5", "--start", "1 1 0 1", "--goal", "5 5 0 0"],    # K = 5
            ["--speeds", "2", "--start", "1 10 0 1", "--goal", "5 5 0 0"],   # start outside the map
            ["--speeds", "2", "--start", "1 1 0 1", "--goal", "-1 5 0 0"],   # goal outside the map
            ["--start", "1 1 0 1", "--goal", "5 5 0"],                       # 4 integers in 2D mode
            ["--speeds", "2", "--start", "1 1 0 1", "--goal", "5 5 0 0", "--h-scale", "1.5"],
        ]
        futs = [POOL.submit(cli, ["--map", mp] + b) for b in bad]
        for b, f in zip(bad, futs):
            rc, out, err = f.result()
            self.assertEqual(rc, 2, "%r: exit %d %r" % (b, rc, err[-200:]))
            self.assertEqual(out.strip(), "")


# ==============================================================================================
# K = 1 equals the 2D C++ baseline
# ==============================================================================================

def baseline_rows():
    with open(os.path.join(ROOT, "results", "baseline_2d.csv")) as f:
        rows = list(csv.DictReader(f))
    by = {}
    for r in rows:
        by.setdefault((r["map"], r["test_index"], r["weight"]), {})[r["planner"]] = r
    return by


def raw_sequence(mapname, t, w, planner):
    fn = "%s_t%s_w%s_result_%s.txt" % (mapname, t, w, {"LBA*": "LBAstar", "MeshA*": "MeshAstar"}[planner])
    with open(os.path.join(ROOT, "results", "baseline_2d_raw", fn)) as f:
        lines = f.read().splitlines()
    k = lines.index("Primitive Sequence (IDs):")
    return [int(x) for x in " ".join(lines[k + 1:]).split()] if k + 1 < len(lines) else []


class K1EqualsBaseline(unittest.TestCase):
    """--speeds 1 (start speed 1, goal any) must give exactly the Phase 0 C++ numbers of results/baseline_2d.csv."""

    MAX_LBA_EXP = 8000
    MAX_MESH_EXP = 20000

    @classmethod
    def setUpClass(cls):
        by = baseline_rows()
        cls.cases = []
        for key, d in sorted(by.items()):
            if int(d["LBA*"]["expansions"]) <= cls.MAX_LBA_EXP and int(d["MeshA*"]["expansions"]) <= cls.MAX_MESH_EXP:
                cls.cases.append((key, d))

        def one(item):
            (m, t, w), d = item
            st = tuple(int(x) for x in d["LBA*"]["start"].split())
            gl = tuple(int(x) for x in d["LBA*"]["goal"].split())
            rc, out, err = L.run4d(L.map_path(m), 1, st + (1,), gl + (0,), "all", float(w), 1.0)
            return rc, out, err

        cls.out = list(POOL.map(one, cls.cases))

    def test_enough_rows(self):
        self.assertGreaterEqual(len(self.cases), 20)
        self.assertGreaterEqual(sum(1 for _, d in self.cases if d["LBA*"]["solved"] == "1"), 10)
        self.assertGreaterEqual(sum(1 for _, d in self.cases if d["LBA*"]["solved"] == "0"), 6)

    def test_costs_and_counters_equal_cpp(self):
        for ((m, t, w), d), (rc, out, err) in zip(self.cases, self.out):
            self.assertEqual(rc, 0, err)
            by = {r["planner"]: r for r in out}
            for py, cpp in (("lba", "LBA*"), ("mesh", "MeshA*"), ("lba_strong", "LBA*")):
                r, c = by[py], d[cpp]
                where = "%s t%s w%s %s" % (m, t, w, py)
                self.assertEqual(r["solved"], int(c["solved"]), where)
                if r["solved"]:
                    self.assertEqual("%g" % r["cost"], c["path_cost"], where)
                    self.assertEqual(raw_sequence(m, t, w, cpp), r["path_prims"], where + " primitive sequence")
                self.assertEqual(r["expansions"], int(c["expansions"]), where + " expansions")
                if py == "lba_strong":
                    self.assertLessEqual(r["checked_cells"], int(c["checked_cells"]), where)
                else:
                    self.assertEqual(r["checked_cells"], int(c["checked_cells"]), where + " checked cells")
            self.assertEqual(counters_problems(out), [], "%s t%s w%s" % (m, t, w))

    def test_paths_valid_with_tester_checker(self):
        by_id, _ = L.load_prims(1)
        for ((m, t, w), d), (rc, out, err) in zip(self.cases, self.out):
            g = L.paper_map(m)
            for r in out:
                if r["solved"]:
                    e = L.check_path(g, by_id, 1, r["start"], r["goal"], r["path"], r["cost"], r["cost_f64"])
                    self.assertEqual(e, [], "%s t%s w%s %s" % (m, t, w, r["planner"]))
                    self.assertEqual(L.f32_path_sum(by_id, r["path"]), r["cost"])

    def test_2d_mode_equals_speeds_1(self):
        """Without --speeds (2D mode, base files) the counters are the same as with --speeds 1."""
        picks = [c for c in self.cases if c[1]["LBA*"]["solved"] == "1"][:3]
        for (key, d) in picks:
            m, t, w = key
            st = d["LBA*"]["start"].split()
            gl = d["LBA*"]["goal"].split()
            rc, out2d, err = L.run4d(L.map_path(m), None, st, gl, "all", float(w), 1.0)
            self.assertEqual(rc, 0, err)
            out1 = self.out[self.cases.index((key, d))][1]
            for a, b in zip(out1, out2d):
                for k in ("cost", "expansions", "checked_cells", "path_prims", "generated_nodes"):
                    self.assertEqual(a[k], b[k], "%s %s %s" % (key, a["planner"], k))

    def test_own_cpp_runs(self):
        """Run ./mesh_astar myself on 4 rows: it must still print the baseline numbers, and so the prototype matches it."""
        exe = os.path.join(ROOT, "mesh_astar")
        if not os.path.exists(exe):
            self.skipTest("mesh_astar not built")
        picks = [("AR0304SR", "63", "1"), ("ht_0_hightown", "238", "2"), ("AR0304SR", "888", "2"),
                 ("ht_0_hightown", "1468", "1")]
        by = baseline_rows()
        for (m, t, w) in picks:
            d = by[(m, t, w)]
            pref = os.path.join(TMP, "cpp_%s_%s_%s_" % (m, t, w))
            p = subprocess.run([exe, "--mode", "single", "--map", "maps/%s.map" % m, "--prim", "data/base_control_set.txt",
                                "--mesh", "data/base_mesh_info.txt", "--start", d["LBA*"]["start"], "--goal",
                                d["LBA*"]["goal"], "--out-prefix", pref, "--weight", w],
                               capture_output=True, text=True, cwd=ROOT, timeout=120)
            self.assertEqual(p.returncode, 0, p.stderr)
            st = tuple(int(x) for x in d["LBA*"]["start"].split())
            gl = tuple(int(x) for x in d["LBA*"]["goal"].split())
            rc, out, err = L.run4d(L.map_path(m), 1, st + (1,), gl + (0,), "all", float(w), 1.0)
            py = {r["planner"]: r for r in out}
            for cpp, name in (("LBA*", "lba"), ("MeshA*", "mesh")):
                fn = pref + "result_%s.txt" % {"LBA*": "LBAstar", "MeshA*": "MeshAstar"}[cpp]
                with open(fn) as f:
                    txt = f.read().splitlines()
                val = {ln.split(":")[0].strip(): ln.split(":", 1)[1].strip() for ln in txt if ":" in ln}
                exp = int(val["Expansions (Steps)"])
                chk = int(val["Collision Checks"])
                k = txt.index("Primitive Sequence (IDs):")
                seq = [int(x) for x in " ".join(txt[k + 1:]).split()]
                where = "%s t%s w%s %s" % (m, t, w, cpp)
                self.assertEqual(exp, int(d[cpp]["expansions"]), where + " C++ vs baseline")
                self.assertEqual(chk, int(d[cpp]["checked_cells"]), where + " C++ vs baseline")
                self.assertEqual(py[name]["expansions"], exp, where + " Python vs my C++ run")
                self.assertEqual(py[name]["checked_cells"], chk, where + " Python vs my C++ run")
                self.assertEqual(py[name]["path_prims"], seq, where)
                self.assertEqual(py[name]["solved"], 1 if val["Solved"] == "Yes" else 0, where)


# ==============================================================================================
# Small 4D instances: optimality against the Tester's Dijkstra, paths, w > 1, fixed goal speed
# ==============================================================================================

def small_instances(K, n=3, size=32, seed="87041"):
    rnd = random.Random("%s:small:K%d" % (seed, K))
    out = []
    while len(out) < n:
        name = L.PAPER_MAPS[len(out) % 4]
        g = L.paper_map(name)
        i0, j0 = rnd.randrange(g.H - size), rnd.randrange(g.W - size)
        c = L.crop(g, i0, j0, size, size)
        cells = [(i, j) for i in range(size) for j in range(size) if c.free[i][j]]
        if len(cells) < 0.5 * size * size:
            continue
        s, t = rnd.sample(cells, 2)
        st = (s[0], s[1], rnd.randrange(16), rnd.randint(1, K))
        gl = (t[0], t[1], rnd.randrange(16), 0)
        _, by_a = L.load_prims(K)
        cost, _, _ = L.dijkstra(c, by_a, K, st, gl)
        if cost is None:
            continue  # keep solvable ones here; unsolvable ones have their own tests
        out.append(dict(name="%s_%d_%d" % (name, i0, j0), grid=c, start=st, goal=gl, cstar=cost))
    return out


class Small4D(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.inst = {K: small_instances(K) for K in (1, 2, 3, 4)}
        jobs = []
        for K, lst in cls.inst.items():
            for n, it in enumerate(lst):
                it["map"] = tmp_map("small_K%d_%d" % (K, n), it["grid"])
                for (w, x) in ((1.0, 0.99), (1.1, 0.99), (2.0, 0.99), (5.0, 0.99), (1.0, 1.0), (2.0, 1.0)):
                    jobs.append((K, n, w, x, it["goal"]))
                for v in range(1, K + 1):
                    jobs.append((K, n, 1.0, 0.99, it["goal"][:3] + (v,)))

        def one(job):
            K, n, w, x, goal = job
            it = cls.inst[K][n]
            return L.run4d(it["map"], K, it["start"], goal, "all", w, x)

        cls.jobs = jobs
        cls.res = dict(zip(jobs, POOL.map(one, jobs)))

    def runs(self):
        for job, (rc, out, err) in self.res.items():
            self.assertEqual(rc, 0, err)
            self.assertEqual(len(out), 3, err)
            yield job, out

    def test_w1_equal_costs_and_optimal(self):
        for (K, n, w, x, goal), out in self.runs():
            if (w, x) != (1.0, 0.99) or goal[3] != 0:
                continue
            cstar = self.inst[K][n]["cstar"]
            for r in out:
                self.assertEqual(r["status"], "solved")
                self.assertTrue(rel_eq(r["cost"], cstar), "K=%d %d %s cost %r, Dijkstra %r"
                                % (K, n, r["planner"], r["cost"], cstar))

    def test_all_paths_valid(self):
        n_paths = 0
        for (K, n, w, x, goal), out in self.runs():
            it = self.inst[K][n]
            by_id, _ = L.load_prims(K)
            for r in out:
                if r["solved"]:
                    n_paths += 1
                    e = L.check_path(it["grid"], by_id, K, it["start"], goal, r["path"], r["cost"], r["cost_f64"])
                    self.assertEqual(e, [], "K=%d %d w=%s x=%s goal=%r %s" % (K, n, w, x, goal, r["planner"]))
                    self.assertEqual(list(r["start"]), list(it["start"]))
                    self.assertEqual(list(r["goal"]), list(goal))
        self.assertGreater(n_paths, 100)

    def test_weighted_bound(self):
        """cost <= w x max(1, x / 0.99333) x C* (DESIGN.md 4.1), C* = Tester's Dijkstra cost."""
        for (K, n, w, x, goal), out in self.runs():
            if goal[3] != 0:
                continue
            cstar = self.inst[K][n]["cstar"]
            bound = w * max(1.0, x / L.RHO) * cstar * (1 + REL)
            for r in out:
                self.assertEqual(r["solved"], 1)
                self.assertLessEqual(r["cost"], bound, "K=%d %d w=%s x=%s %s" % (K, n, w, x, r["planner"]))
                self.assertGreaterEqual(r["cost"], cstar * (1 - REL), "cheaper than optimal!")

    def test_fixed_goal_speed(self):
        """Fixed goal speed: the path ends at that speed (checked above), cost >= any-speed cost, equal to the
        Tester's Dijkstra with the same fixed speed, and the minimum over v equals the any-speed cost."""
        for K, lst in self.inst.items():
            by_id, by_a = L.load_prims(K)
            for n, it in enumerate(lst):
                any_cost = it["cstar"]
                fixed = []
                for v in range(1, K + 1):
                    goal = it["goal"][:3] + (v,)
                    out = self.res[(K, n, 1.0, 0.99, goal)][1]
                    d, _, _ = L.dijkstra(it["grid"], by_a, K, it["start"], goal)
                    costs = set()
                    for r in out:
                        self.assertEqual(r["solved"], 1 if d is not None else 0, "K=%d %d v=%d" % (K, n, v))
                        if r["solved"]:
                            self.assertEqual(r["path"][-1]["to"][3], v)
                            self.assertGreaterEqual(r["cost"], any_cost * (1 - REL))
                            self.assertTrue(rel_eq(r["cost"], d), "K=%d %d v=%d %s %r vs %r"
                                            % (K, n, v, r["planner"], r["cost"], d))
                            costs.add(r["cost"])
                    if d is not None:
                        fixed.append(d)
                self.assertTrue(rel_eq(min(fixed), any_cost), "K=%d %d: min fixed %r != any %r"
                                % (K, n, min(fixed), any_cost))

    def test_counters(self):
        for job, out in self.runs():
            self.assertEqual(counters_problems(out), [], repr(job))


# ==============================================================================================
# Unsolvable instances (T16 style). The Tester's own search counts the reachable states.
# ==============================================================================================

def unsolvable_cases():
    cases = []
    # (a) walled goal: ring around the goal, start outside, facing open space
    for K, sv, th in ((1, 1, 0), (2, 1, 2), (2, 2, 4), (3, 1, 6), (3, 3, 0), (4, 1, 0)):
        g = L.ring(L.empty_grid(16, 16), 8, 8, 3)
        cases.append(("walled_goal_K%d_v%d" % (K, sv), K, g, (2, 2, th, sv), (8, 8, 0, 0), True))
    # (b) start pocket: ring around the start (inner side 5, so some moves are possible)
    for K, sv in ((1, 1), (2, 2), (3, 1), (4, 1)):
        g = L.ring(L.empty_grid(16, 16), 8, 8, 5)
        cases.append(("start_pocket_K%d" % K, K, g, (8, 8, 0, sv), (1, 1, 0, 0), False))
    # (c) goal cell blocked, map with some obstacles
    for K in (2, 3):
        rnd = random.Random("87042:blocked:%d" % K)
        g = L.empty_grid(14, 14)
        for _ in range(20):
            g.free[rnd.randrange(14)][rnd.randrange(14)] = False
        g.free[2][2] = True
        g.free[11][11] = False
        cases.append(("goal_blocked_K%d" % K, K, g, (2, 2, 0, 1), (11, 11, 4, 0), True))
    # (d) a full wall from top to bottom splits the map; start on the left at speed K
    for K in (2, 3):
        g = L.empty_grid(14, 18)
        for i in range(14):
            g.free[i][10] = False
        cases.append(("wall_split_K%d" % K, K, g, (7, 3, 0, K), (7, 14, 0, 0), True))
    # (e) fixed goal speed that the Tester's search says is unreachable is checked in a separate test
    return cases


class Unsolvable(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cases = unsolvable_cases()

        def one(c):
            name, K, g, st, gl, big = c
            mp = tmp_map(name, g)
            rc, out, err = L.run4d(mp, K, st, gl, "all", 1.0, 0.99)
            rc2, out2, err2 = L.run4d(mp, K, st, gl, "all", 2.0, 1.0)
            _, by_a = L.load_prims(K)
            d, n, closed = L.dijkstra(g, by_a, K, st, None)
            reach_goal = any(i == gl[0] and j == gl[1] and a % 16 == gl[2] for (i, j, a) in closed)
            return (rc, out, err), (rc2, out2, err2), n, reach_goal

        cls.res = list(POOL.map(one, cls.cases))

    def test_no_path_from_all_planners(self):
        for (name, K, g, st, gl, big), (r1, r2, n, reach) in zip(self.cases, self.res):
            self.assertFalse(reach, name + ": Tester's search reaches the goal, bad test case")
            for rc, out, err in (r1, r2):
                self.assertEqual(rc, 0, name + err)
                self.assertEqual(len(out), 3, name)
                for r in out:
                    self.assertEqual((r["status"], r["solved"], r["cost"], r["path_prims"]), ("no_path", 0, -1, []),
                                     name + " " + r["planner"])
                self.assertEqual(counters_problems(out), [], name)

    def test_whole_reachable_region_searched(self):
        """No path must mean 'searched everything': every planner closes exactly the reachable lattice states
        (LBA*) or reachable initial cells (MeshA*), as counted by the Tester's own search."""
        for (name, K, g, st, gl, big), (r1, r2, n, reach) in zip(self.cases, self.res):
            if big:
                self.assertGreater(n, 1000, name + ": the case is too easy (reachable %d)" % n)
            for rc, out, err in (r1, r2):
                for r in out:
                    self.assertEqual(r["closed_count_initial"], n, "%s %s w=%s" % (name, r["planner"], r["weight"]))

    def test_fixed_goal_speed_unreachable(self):
        """Goal reachable at speed K - 1 but not at speed K: a 1-cell corridor, goal too close to speed up to K."""
        for K in (3, 4):
            g = L.Grid(5, 9, [[False] * 9 for _ in range(5)])
            for j in range(9):
                g.free[2][j] = True
            mp = tmp_map("corridor_K%d" % K, g)
            _, by_a = L.load_prims(K)
            gj = K - 2   # speed K needs at least K - 1 moves of >= 1 cell, so it cannot be reached at j = K - 2
            for v in range(0, K + 1):
                d, _, _ = L.dijkstra(g, by_a, K, (2, 0, 0, 1), (2, gj, 0, v))
                rc, out, err = L.run4d(mp, K, (2, 0, 0, 1), (2, gj, 0, v), "all", 1.0, 0.99)
                self.assertEqual(rc, 0, err)
                for r in out:
                    self.assertEqual(r["solved"], 0 if d is None else 1, "K=%d v=%d %s" % (K, v, r["planner"]))
                    if d is not None:
                        self.assertTrue(rel_eq(r["cost"], d))
            # the case must really contain an unreachable fixed speed, otherwise it tests nothing
            self.assertIsNone(L.dijkstra(g, by_a, K, (2, 0, 0, 1), (2, gj, 0, K))[0])
            self.assertIsNotNone(L.dijkstra(g, by_a, K, (2, 0, 0, 1), (2, gj, 0, K - 1))[0])


# ==============================================================================================
# Odd inputs, determinism, time limit
# ==============================================================================================

class OddInputs(unittest.TestCase):
    def test_start_equals_goal(self):
        mp = tmp_map("odd_same", L.empty_grid(10, 10))
        for K in (1, 3):
            rc, out, err = L.run4d(mp, K, (5, 5, 3, 1), (5, 5, 3, 0))
            self.assertEqual(rc, 0, err)
            for r in out:
                self.assertEqual((r["solved"], r["cost"], r["path_prims"]), (1, 0.0, []), r["planner"])
            # fixed goal speed different from the start speed: must move, not return cost 0
            if K == 3:
                rc, out, err = L.run4d(mp, K, (5, 5, 3, 1), (5, 5, 3, 2))
                for r in out:
                    self.assertNotEqual(r["cost"], 0.0, r["planner"])

    def test_blocked_start_cell(self):
        """A blocked start cell is accepted (like C++). Every trace contains the start cell, so no move is
        collision-free and there must be no path."""
        g = L.empty_grid(10, 10)
        g.free[3][3] = False
        mp = tmp_map("odd_blocked_start", g)
        rc, out, err = L.run4d(mp, 2, (3, 3, 0, 1), (7, 7, 0, 0))
        self.assertEqual(rc, 0, err)
        for r in out:
            self.assertEqual(r["solved"], 0, r["planner"])

    def test_determinism(self):
        mp = tmp_map("det", L.crop(L.paper_map("Moscow_0_512"), 100, 100, 40, 40))
        args = (mp, 3, (5, 5, 0, 2), (30, 30, 8, 0))
        a = L.run4d(*args)[1]
        b = L.run4d(*args)[1]
        for x, y in zip(a, b):
            x.pop("search_time_s"), y.pop("search_time_s")
            self.assertEqual(x, y)

    def test_time_limit(self):
        """T12: AR0304SR 3438 (upstream unsolved, searches the whole map) with --time-limit 0.01."""
        d = baseline_rows()[("AR0304SR", "3438", "1")]["LBA*"]
        st = tuple(int(x) for x in d["start"].split())
        gl = tuple(int(x) for x in d["goal"].split())
        rc, out, err = L.run4d(L.map_path("AR0304SR"), 1, st + (1,), gl + (0,), "all", 1.0, 0.99, time_limit=0.01)
        self.assertEqual(rc, 0, err)
        for r in out:
            self.assertEqual((r["status"], r["solved"]), ("timeout", 0), r["planner"])


# ==============================================================================================
# Attack list
# ==============================================================================================

class AttackHeap(unittest.TestCase):
    """The prototype's LibcxxHeap must pop in the same order as the real libc++ std::priority_queue
    with the C++ comparator (n1->f > n2->f), including the order among equal f values."""

    def test_heap_matches_libcxx(self):
        cxx = shutil.which("clang++") or shutil.which("g++")
        if not cxx:
            self.skipTest("no C++ compiler")
        exe = os.path.join(TMP, "heap_order")
        p = subprocess.run([cxx, "-O2", "-std=c++17", "-o", exe, os.path.join(HERE, "data", "heap_order.cpp")],
                           capture_output=True, text=True)
        self.assertEqual(p.returncode, 0, p.stderr)
        sys.path.insert(0, SV)
        import search4d_core as core
        for trial in range(4):
            rnd = random.Random("87043:heap:%d" % trial)
            ops = []
            size = 0
            nid = 0
            for _ in range(30000):
                if size and rnd.random() < 0.45:
                    ops.append(("o",))
                    size -= 1
                else:
                    if trial < 2:
                        f = rnd.choice([1.0, 1.5, 2.0, 2.5, 3.0])          # many ties
                    else:
                        f = core.f32(rnd.uniform(0, 100) if trial == 2 else rnd.randint(0, 40) * 0.1)
                    ops.append(("p", nid, f))
                    nid += 1
                    size += 1
            txt = "\n".join("o" if o[0] == "o" else "p %d %s" % (o[1], repr(o[2])) for o in ops) + "\n"
            cpp = subprocess.run([exe], input=txt, capture_output=True, text=True).stdout.split()
            h = core.LibcxxHeap()
            py = []
            for o in ops:
                if o[0] == "o":
                    py.append(str(h.pop().id))
                else:
                    h.push(types.SimpleNamespace(id=o[1], f=o[2]))
            self.assertEqual(len(py), len(cpp))
            self.assertEqual(py, cpp, "trial %d: first difference at pop %d" %
                             (trial, next(i for i, (a, b) in enumerate(zip(py, cpp)) if a != b)
                              if py != cpp else -1))


class AttackPathCheck(unittest.TestCase):
    """path_check4d.py (and the Tester's checker) must reject broken paths."""

    @classmethod
    def setUpClass(cls):
        cls.grid = L.crop(L.paper_map("ht_0_hightown"), 200, 200, 48, 48)
        cls.map = tmp_map("pc", cls.grid)
        rnd = random.Random("87044:pc")
        cells = [(i, j) for i in range(48) for j in range(48) if cls.grid.free[i][j]]
        while True:
            s, t = rnd.sample(cells, 2)
            st, gl = (s[0], s[1], rnd.randrange(16), 1), (t[0], t[1], rnd.randrange(16), 0)
            rc, out, err = L.run4d(cls.map, 3, st, gl, "mesh")
            if out and out[0]["solved"] and out[0]["num_prims"] >= 6 and \
                    len(set(p["from"][3] for p in out[0]["path"])) > 1:
                break
        cls.r = out[0]
        cls.by_id, cls.by_a = L.load_prims(3)

    def check_cli(self, r, map_path=None):
        p = os.path.join(TMP, "pc_%d.jsonl" % random.randrange(10 ** 9))
        with open(p, "w") as f:
            f.write(json.dumps(r) + "\n")
        args = [L.PY, L.PATH_CHECK4D, p]
        if map_path:
            args += ["--map", map_path]
        q = subprocess.run(args, capture_output=True, text=True, cwd=ROOT)
        return q.returncode, q.stdout

    def corrupted(self):
        r0 = self.r
        path = r0["path"]
        out = []

        def mk(name, path=None, **kw):
            r = json.loads(json.dumps(r0))
            if path is not None:
                r["path"] = path
                r["path_prims"] = [p["prim_id"] for p in path]
            r.update(kw)
            out.append((name, r))

        # 1. other primitive at step 1, with a different start heading
        other = next(p for p in self.by_id.values() if p.a != path[1]["from"][2] + 16 * (path[1]["from"][3] - 1))
        bad = json.loads(json.dumps(path))
        bad[1]["prim_id"] = other.id
        mk("wrong_primitive", bad)
        mk("gap", path[:2] + path[3:])
        mk("last_dropped", path[:-1])
        mk("first_dropped", path[1:])
        mk("swapped", [path[1], path[0]] + path[2:])
        mk("unknown_id", path[:2] + [dict(path[2], prim_id=99999)] + path[3:])
        mk("cost_too_low", cost=r0["cost"] * 0.999)
        mk("cost_too_high", cost=r0["cost"] * 1.001)
        mk("start_speed", start=r0["start"][:3] + [2])
        end_v = path[-1]["to"][3]
        mk("goal_speed", goal=r0["goal"][:3] + [1 + end_v % 3])
        mk("goal_cell", goal=[r0["goal"][0] + 1] + r0["goal"][1:])
        bad = json.loads(json.dumps(path))
        bad[2]["to"] = [bad[2]["to"][0], bad[2]["to"][1], bad[2]["to"][2], 1 + bad[2]["to"][3] % 3]
        mk("listed_to_state", bad)
        # path without from/to (only IDs): must still be rejected when broken
        out.append(("ids_only_gap", dict(json.loads(json.dumps(r0)), path=None,
                                         path_prims=r0["path_prims"][:2] + r0["path_prims"][3:])))
        return out

    def test_valid_path_accepted(self):
        rc, so = self.check_cli(self.r)
        self.assertEqual(rc, 0, so)
        self.assertEqual(L.check_path(self.grid, self.by_id, 3, self.r["start"], self.r["goal"], self.r["path"],
                                      self.r["cost"], self.r["cost_f64"]), [])

    def test_corrupted_paths_rejected(self):
        for name, r in self.corrupted():
            rc, so = self.check_cli(r)
            self.assertEqual(rc, 1, "path_check4d.py accepted the broken path '%s': %s" % (name, so))
            self.assertIn("INVALID", so, name)
            path = r["path"] if r["path"] is not None else r["path_prims"]
            mine = L.check_path(self.grid, self.by_id, 3, r["start"], r["goal"], path, r["cost"])
            self.assertNotEqual(mine, [], "Tester's checker accepted '%s'" % name)

    def test_collision_rejected(self):
        """Block one trace cell of the path (not the start or goal cell): both checkers must reject it."""
        r = self.r
        p = r["path"][len(r["path"]) // 2]
        prim = self.by_id[p["prim_id"]]
        ti, tj = prim.trace[len(prim.trace) // 2]
        ci, cj = p["from"][0] + ti, p["from"][1] + tj
        g = L.Grid(self.grid.H, self.grid.W, [row[:] for row in self.grid.free])
        g.free[ci][cj] = False
        mp = tmp_map("pc_blocked", g)
        rc, so = self.check_cli(r, map_path=mp)
        self.assertEqual(rc, 1, so)
        self.assertNotEqual(L.check_path(g, self.by_id, 3, r["start"], r["goal"], r["path"], r["cost"]), [])

    def test_speed_jump_rejected_api(self):
        """No file primitive changes speed by 2, so give path_check4d.check_path a fake control set where
        the second primitive of the path is changed to end 2 speed levels higher."""
        sys.path.insert(0, SV)
        import speed4d_io as io
        import path_check4d as pc
        cs = io.read_control_set(os.path.join(DATA, "speed_K3_control_set.txt"), 3)
        grid = io.read_map(self.map)
        path = self.r["path"]
        # find a path step at speed 1 and fake its primitive to end at speed 3
        k = next((n for n, p in enumerate(path) if p["from"][3] == 1), None)
        if k is None:
            self.skipTest("no speed-1 step")
        real = cs.prims[path[k]["prim_id"]]
        fake = types.SimpleNamespace(**{s: getattr(real, s) for s in real.__slots__})
        fake.v2 = 3
        fake.a2 = real.a2 % 16 + 32
        fake_cs = types.SimpleNamespace(prims=dict(cs.prims), K=3)
        fake_cs.prims[real.id] = fake
        ids = [p["prim_id"] for p in path[:k + 1]]
        goal = list(path[k]["to"][:3]) + [3]
        errs = pc.check_path(grid, fake_cs, self.r["start"], goal, ids, None)
        self.assertTrue(any("more than 1" in e for e in errs), errs)


class T7bPythonVsCpp(unittest.TestCase):
    """T7b (DESIGN.md 10.1 and 13 item 2): Python prototype against the Phase 4 C++ 4D binary.
    Harness: for the T7 crop instances (tests/data/tester_phase3_t7_instances.csv) at w = 1, h-scale 0.99,
    run the C++ binary with --speeds K and the same start / goal, and compare solved flag (equal), cost
    (relative 1e-4), the C++ path cost recomputed by the Tester's checker (relative 1e-4), and, since both
    copy libc++ heap moves and float32 order, expansions and checked cells (equal)."""

    def test_python_vs_cpp_4d(self):
        exe = os.path.join(ROOT, "mesh_astar")
        p = subprocess.run([exe, "--help"], capture_output=True, text=True) if os.path.exists(exe) else None
        if p is None or "--speeds" not in (p.stdout + p.stderr):
            self.skipTest("Phase 4: the C++ binary has no --speeds option yet, so T7b cannot run in Phase 3")
        self.fail("T7b: C++ 4D exists now; implement the comparison described in the docstring")


if __name__ == "__main__":
    unittest.main()
