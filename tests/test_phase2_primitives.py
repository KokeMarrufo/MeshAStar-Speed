#!/usr/bin/env python3
"""Phase 2 tests (Tester). Plain unittest, standard library only (runs with /usr/bin/python3).

Independent checks of the speed-aware control sets and mesh info files (DESIGN.md 2, 3, 10.1 T3 to T6).
The reader and checker are in tests/phase2_reader.py, written by the Tester from the file format.
Nothing here imports tools/ or scripts/, so a mistake shared by the Student's generator and
validator (both use tools/Speed primitives/speed_model.py) is caught here.

Curvature method (independent of the Student's): Menger curvature, the inverse radius of the circle
through 3 consecutive trajectory samples, max over the primitive. omega = max over the 384 base
geometries (0.52947, the Student's estimate is 0.52953). Rule: max(s_v, s_v') x kappa <= omega x (1 + 1e-6).
No geometry is closer than 2.39% to the threshold in the main sets, so the tolerance choice cannot flip one.

Run from the project root:
    /usr/bin/python3 -m unittest -v tests/test_phase2_primitives.py
Full report by hand: /usr/bin/python3 tests/phase2_reader.py
"""

import copy
import csv
import hashlib
import math
import os
import shutil
import subprocess
import sys
import tempfile
import unittest
from collections import Counter

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import phase2_reader as r  # noqa: E402

ROOT = r.ROOT
DATA = r.DATA
CSV = os.path.join(ROOT, "results", "phase2_counts.csv")
KS = (1, 2, 3, 4)

# Expected numbers (DESIGN.md 1.6 and 3.3, results/phase2_counts.csv), written here on purpose.
EXP_PRIMS = {1: 384, 2: 1416, 3: 2400, 4: 3312}
EXP_MEAN = {1: 24.0, 2: 44.25, 3: 50.0, 4: 51.75}
EXP_LEVEL = {1: [24.0], 2: [45.5, 43.0], 3: [45.5, 63.5, 41.0], 4: [45.5, 63.5, 60.0, 38.0]}
EXP_CONFIGS = {1: 880, 2: 1728, 3: 2568, 4: 3384}
EXP_TRANS = {1: 1248, 2: 3112, 3: 4920, 4: 6632}
EXP_FINALS = {1: 2864, 2: 10968, 3: 18928, 4: 26360}
EXP_MAXFIN = {1: 24, 2: 45, 3: 63, 4: 63}

# Sweep sets (DESIGN.md 7.7 and 2.2): name -> (K, step, omega factor, speed change min length)
SWEEPS = {
    "speed_K4_omega0.75": (4, 0.25, 0.75, 0.0),
    "speed_K4_omega1.5": (4, 0.25, 1.5, 0.0),
    "speed_K4_changeL6.5": (4, 0.25, 1.0, 6.5),
    "speed_K4_changeL8": (4, 0.25, 1.0, 8.0),
    "speed_K2_step0.5": (2, 0.5, 1.0, 0.0),
    "speed_K3_step0.5": (3, 0.5, 1.0, 0.0),
    "speed_K4_step0.5": (4, 0.5, 1.0, 0.0),
}

_CACHE = {}


def have(K):
    return os.path.exists(r.cs_path(K)) and os.path.exists(r.mesh_path(K))


def base():
    if "base" not in _CACHE:
        _CACHE["base"] = r.base_data()
    return _CACHE["base"]


def cs(K):
    if K not in _CACHE:
        _CACHE[K] = r.read_control_set(r.cs_path(K))
    return _CACHE[K]


def csv_rows():
    with open(CSV) as f:
        return {row["set"]: row for row in csv.DictReader(f)}


def sha(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


class T0_FilesAndHashes(unittest.TestCase):
    """Reproducibility evidence: every data file matches the sha256 and size in results/phase2_counts.csv."""

    def test_sha256_and_size(self):
        rows = csv_rows()
        self.assertEqual(len(rows), 11)
        checked = 0
        for name, row in rows.items():
            for k in ("control_set", "mesh_info"):
                path = os.path.join(ROOT, row[k + "_file"])
                if not os.path.exists(path):
                    continue  # data/sweeps/ is git-ignored; regenerate with build_all.py
                self.assertEqual(os.path.getsize(path), int(row[k + "_bytes"]), path)
                self.assertEqual(sha(path), row[k + "_sha256"], path)
                checked += 1
        if checked < 8:
            self.skipTest("main data files missing")


class T2_KOneIdentity(unittest.TestCase):
    """K = 1 files are byte-identical to the upstream base files (DESIGN.md 2.6, Level B (a))."""

    def test_byte_identical(self):
        if not have(1):
            self.skipTest("K = 1 files missing")
        for a, b in (("speed_K1_control_set.txt", "base_control_set.txt"),
                     ("speed_K1_mesh_info.txt", "base_mesh_info.txt")):
            with open(os.path.join(DATA, a), "rb") as f1, open(os.path.join(DATA, b), "rb") as f2:
                self.assertTrue(f1.read() == f2.read(), a)

    def test_upstream_files_unchanged(self):
        """Upstream files equal the upstream commit 12574ff, except the changes Phase 4 intends (DESIGN.md 13
        item 9): src/KC_testing.cpp and the Makefile may change, and include/KC_speed4d.hpp and
        src/KC_speed4d.cpp are new. KC_testing.cpp may only add code: every upstream line is still there,
        except the weight parse that moved out of the option switch and one help line."""
        if shutil.which("git") is None or not os.path.isdir(os.path.join(ROOT, ".git")):
            self.skipTest("no git")
        up = "12574ff"
        if subprocess.run(["git", "cat-file", "-e", up + "^{commit}"], cwd=ROOT).returncode != 0:
            self.skipTest("upstream commit %s not in this clone" % up)
        paths = ["src", "include", "Makefile", "data/base_control_set.txt", "data/base_mesh_info.txt",
                 "data/add_control_set.txt", "data/add_mesh_info.txt", "tools/common",
                 "tools/Numbering configurations", "tools/Generating control set", "LICENSE.txt"]
        allowed = {"src/KC_testing.cpp", "Makefile", "src/KC_speed4d.cpp", "include/KC_speed4d.hpp"}
        changed = subprocess.run(["git", "diff", "--name-only", up, "--"] + paths, cwd=ROOT,
                                 capture_output=True, text=True).stdout.split()
        new = subprocess.run(["git", "ls-files", "--others", "--exclude-standard", "--"] + paths, cwd=ROOT,
                             capture_output=True, text=True).stdout.split()
        self.assertEqual(sorted(set(changed + new) - allowed), [], "upstream files changed")
        for f in ("src/KC_speed4d.cpp", "include/KC_speed4d.hpp"):
            self.assertTrue(os.path.exists(os.path.join(ROOT, f)), f)
        old = subprocess.run(["git", "show", up + ":src/KC_testing.cpp"], cwd=ROOT, capture_output=True,
                             text=True).stdout.splitlines()
        with open(os.path.join(ROOT, "src", "KC_testing.cpp")) as f:
            cur = set(ln.strip() for ln in f.read().splitlines())
        gone = set(ln.strip() for ln in old) - cur
        # allowed: the weight parse (moved after the option loop) and the last 2D help line (one more newline)
        help_line = [ln.strip() for ln in old if '--out-prefix \\"res/0_\\" --weight 1.5\\n";' in ln]
        self.assertEqual(len(help_line), 1)
        self.assertIn(help_line[0].replace('\\n";', '\\n\\n";'), cur)
        self.assertEqual(sorted(gone - set(help_line)), ["case 'w': w = stof(optarg); break;"],
                         "upstream lines removed from KC_testing.cpp")
        self.assertIn("w = stof(weight_str);", cur)
        mk = subprocess.run(["git", "diff", up, "--", "Makefile"], cwd=ROOT, capture_output=True,
                            text=True).stdout.splitlines()
        plus = [ln for ln in mk if ln.startswith("+") and not ln.startswith("+++")]
        minus = [ln for ln in mk if ln.startswith("-") and not ln.startswith("---")]
        self.assertEqual(len(plus), 2)
        self.assertEqual(len(minus), 2)
        for p_, m_ in zip(sorted(plus), sorted(minus)):
            self.assertEqual(p_[1:].replace(" obj/KC_speed4d.o", "").replace(" include/KC_speed4d.hpp", ""), m_[1:])

    def test_upstream_runpy_reproduces_mesh_files(self):
        """T3: the unchanged upstream run.py (needs numpy, so only with .venv) rebuilds both upstream mesh files."""
        py = os.path.join(ROOT, ".venv", "bin", "python")
        if not os.path.exists(py):
            self.skipTest("no .venv (numpy needed by upstream run.py)")
        with tempfile.TemporaryDirectory() as tmp:
            for d in ("common", "Numbering configurations"):
                shutil.copytree(os.path.join(ROOT, "tools", d), os.path.join(tmp, d))
            wd = os.path.join(tmp, "Numbering configurations")
            for fn in ("base_mesh_info.txt", "add_mesh_info.txt"):
                if os.path.exists(os.path.join(wd, fn)):
                    os.remove(os.path.join(wd, fn))
            res = subprocess.run([py, "run.py"], cwd=wd, capture_output=True, text=True, timeout=300)
            self.assertEqual(res.returncode, 0, res.stderr[-500:])
            for fn in ("base_mesh_info.txt", "add_mesh_info.txt"):
                with open(os.path.join(wd, fn), "rb") as f1, open(os.path.join(DATA, fn), "rb") as f2:
                    self.assertTrue(f1.read() == f2.read(), fn)


class T4_ControlSets(unittest.TestCase):
    """T4 for each K, full check of every primitive with the Tester's own parser and rules."""

    def test_all_K(self):
        _, base_by_id, kappa, omega = base()
        for K in KS:
            if not have(K):
                self.skipTest("speed_K%d files missing" % K)
            hdr, prims = cs(K)
            P, st = r.check_control_set(K, prims, hdr, base_by_id, kappa, omega)
            self.assertEqual(P, [], "K=%d" % K)
            self.assertEqual(st["primitives"], EXP_PRIMS[K])
            self.assertEqual(st["mean_per_state"], EXP_MEAN[K])
            self.assertEqual(st["per_level_mean"], EXP_LEVEL[K])
            self.assertEqual(st["missing"], 0)

    def test_header_matches_design(self):
        _, _, _, omega = base()
        for K in (2, 3, 4):
            hdr, _ = cs(K)
            self.assertEqual(r.file_K(hdr), K)
            self.assertEqual(hdr["speed values"], " ".join(repr(1.0 + 0.25 * v) for v in range(K)))
            self.assertEqual(float(hdr["speed change min length"]), 0.0)
            # Student's omega (heading-change estimator) vs Tester's (Menger): same to 2e-4 relative
            self.assertLess(abs(float(hdr["turning rule omega max"]) - omega) / omega, 2e-4)

    def test_K1_format_rule(self):
        """DESIGN 2.6 (Phase 2): K = 1 has no header and no new lines; cost = length; v = v' = 1.
        And for K >= 2 every block has all three new lines, so the K = 1 defaults never apply there."""
        hdr, prims = cs(1)
        self.assertEqual(hdr, {})
        for p in prims:
            self.assertNotIn("c", p)
            self.assertNotIn("v", p)
            self.assertNotIn("v2", p)
            self.assertLess(p["a"], 16)
            self.assertEqual(2.0 * p["L"] / (1.0 + 1.0), p["L"])
            self.assertEqual(r.prim_cost(p), p["L"])
            self.assertEqual(repr(float(p["L_text"])), p["L_text"])
        for K in (2, 3, 4):
            hdr, prims = cs(K)
            self.assertIn("speed levels", hdr)
            for p in prims:
                self.assertTrue("c" in p and "v" in p and "v2" in p, p["id"])
                # where v = v' = 1 the cost text is the length text (B-007 (1))
                if p["v"] == p["v2"] == 1:
                    self.assertEqual(p["c_text"], p["L_text"], p["id"])

    def test_counts_match_csv(self):
        rows = csv_rows()
        for K in KS:
            row = rows["speed_K%d" % K]
            hdr, prims = cs(K)
            per = Counter(p["a"] for p in prims)
            self.assertEqual(int(row["primitives"]), len(prims))
            self.assertEqual(float(row["prims_per_state_mean"]), EXP_MEAN[K])
            self.assertEqual([float(x) for x in row["prims_per_state_by_level"].split()], EXP_LEVEL[K])
            self.assertEqual(int(row["prims_per_state_min"]), min(per.values()))
            self.assertEqual(int(row["prims_per_state_max"]), max(per.values()))
            self.assertEqual(len(per), 16 * K)
            geo = Counter((p["a"], p["id"] % 1000) for p in prims)
            distinct = len(geo) / (16.0 * K)
            self.assertAlmostEqual(float(row["distinct_geometries_per_state_mean"]), distinct, places=4)

    def test_turning_rule_margin(self):
        _, _, kappa, omega = base()
        self.assertGreater(r.turning_rule_margin(kappa, omega), 0.02)


class T5_MeshInfo(unittest.TestCase):
    """T5 for each K: the Tester recomputes the whole mesh graph (Algorithms 1, 2, 4) from the control set
    and compares configurations (by content, rebuilt from Finals), every transition row, initial configs."""

    def test_all_K(self):
        rows = csv_rows()
        for K in KS:
            if not have(K):
                self.skipTest("speed_K%d files missing" % K)
            _, prims = cs(K)
            P, st = r.check_mesh(K, prims, r.mesh_path(K))
            self.assertEqual(P, [], "K=%d" % K)
            self.assertEqual(st["configurations"], EXP_CONFIGS[K])
            self.assertEqual(st["recomputed_configurations"], EXP_CONFIGS[K])
            self.assertEqual(st["initial"], 16 * K)
            self.assertEqual(st["transition_rows"], EXP_TRANS[K])
            self.assertEqual(st["transition_rows_initial"], EXP_PRIMS[K])
            self.assertEqual(st["finals_rows"], EXP_FINALS[K])
            self.assertEqual(st["max_finals"], EXP_MAXFIN[K])
            self.assertLessEqual(st["configurations"], 880 * K)
            row = rows["speed_K%d" % K]
            for k in ("configurations", "transition_rows", "finals_rows"):
                self.assertEqual(int(row[k]), st[k], (K, k))
            self.assertEqual(int(row["initial_configurations"]), 16 * K)
            self.assertEqual(int(row["max_finals_per_config"]), st["max_finals"])


class T6_Heuristic(unittest.TestCase):
    """T6: c >= 0.99333 x chord / s_K for every primitive; with factor 1.0 exactly 28 fail per K,
    and they are the v = v' = K copies (DESIGN.md 1.4)."""

    def test_28_per_K(self):
        for K in (2, 3, 4):
            hdr, prims = cs(K)
            s = r.speeds_of(hdr)
            sK = s[K]
            fail = []
            for p in prims:
                chord = math.hypot(p["di"], p["dj"])
                self.assertGreaterEqual(p["c"], 0.99333 * chord / sK, p["id"])
                if p["c"] < chord / sK:
                    fail.append(p)
            self.assertEqual(len(fail), 28, K)
            self.assertTrue(all(p["v"] == p["v2"] == K for p in fail), K)


class T4b_Sweeps(unittest.TestCase):
    """Same checks for the 7 sweep sets in data/sweeps/ (skipped if not regenerated)."""

    def test_sweeps(self):
        _, base_by_id, kappa, omega = base()
        rows = csv_rows()
        done = 0
        for name, (K, step, fac, minlen) in SWEEPS.items():
            c = os.path.join(DATA, "sweeps", name + "_control_set.txt")
            m = os.path.join(DATA, "sweeps", name + "_mesh_info.txt")
            if not (os.path.exists(c) and os.path.exists(m)):
                continue
            hdr, prims = r.read_control_set(c)
            P, st = r.check_control_set(K, prims, hdr, base_by_id, kappa, omega * fac, step=step, minlen=minlen)
            self.assertEqual(P, [], name)
            Q, mt = r.check_mesh(K, prims, m)
            self.assertEqual(Q, [], name)
            row = rows[name]
            self.assertEqual(int(row["primitives"]), st["primitives"], name)
            self.assertEqual(int(row["configurations"]), mt["configurations"], name)
            self.assertEqual(int(row["transition_rows"]), mt["transition_rows"], name)
            self.assertEqual(int(row["finals_rows"]), mt["finals_rows"], name)
            done += 1
        if done == 0:
            self.skipTest("data/sweeps/ not generated")


class T9_CheckerCatchesMistakes(unittest.TestCase):
    """Negative tests: the Tester's checker must fail on small, typical mistakes (K = 2, in memory)."""

    @classmethod
    def setUpClass(cls):
        _, cls.base_by_id, cls.kappa, cls.omega = base()
        cls.hdr, cls.prims = cs(2)

    def run_cs(self, prims):
        P, _ = r.check_control_set(2, prims, self.hdr, self.base_by_id, self.kappa, self.omega)
        return P

    def test_clean_passes(self):
        self.assertEqual(self.run_cs(self.prims), [])

    def test_wrong_cost(self):
        prims = copy.deepcopy(self.prims)
        p = next(p for p in prims if p["v"] != p["v2"])
        p["c"] = p["L"] / 1.25  # cost with the end speed only (a plausible mistake)
        self.assertTrue(any("cost" in x for x in self.run_cs(prims)))

    def test_missing_copy(self):
        prims = [p for p in self.prims if p["id"] != 1384]
        self.assertTrue(any("missing" in x for x in self.run_cs(prims)))

    def test_rule_broken(self):
        sharp = max(self.kappa, key=self.kappa.get)
        prims = copy.deepcopy(self.prims)
        p = next(p for p in prims if p["id"] % 1000 == sharp and p["v"] == 1 and p["v2"] == 1)
        q = copy.deepcopy(p)
        q.update(v=2, v2=2, a=p["a"] + 16, a2=p["a2"] + 16, id=p["id"] + 3000, c=p["L"] / 1.25)
        prims.append(q)
        self.assertTrue(any("turning rule" in x for x in self.run_cs(prims)))

    def test_speed_heading_mismatch(self):
        prims = copy.deepcopy(self.prims)
        prims[5]["v"] = 2
        self.assertTrue(any("does not match start speed" in x for x in self.run_cs(prims)))

    def test_trace_gap(self):
        prims = copy.deepcopy(self.prims)
        p = next(p for p in prims if len(p["trace"]) > 4)
        del p["trace"][2]
        P = self.run_cs(prims)
        self.assertTrue(any("8-neighbour" in x or "differs from base" in x for x in P))

    def test_mesh_wrong_row(self):
        with open(r.mesh_path(2)) as f:
            text = f.read()
        bad = text.replace("start type is: 0\n0 1 1 1388\n", "start type is: 0\n0 1 0 1388\n", 1)
        self.assertNotEqual(bad, text)
        with tempfile.NamedTemporaryFile("w", suffix=".txt", delete=False) as t:
            t.write(bad)
        try:
            P, _ = r.check_mesh(2, self.prims, t.name)
        finally:
            os.remove(t.name)
        self.assertTrue(any("transition" in x or "initial config" in x for x in P))


class T14_NoEmDashPhase2(unittest.TestCase):
    """CLAUDE.md rule 2 on the Phase 2 files (tools/Speed primitives, data/speed_*, requirements.txt)."""

    def test_no_em_dash(self):
        bad = []
        paths = [os.path.join(ROOT, "requirements.txt"), os.path.join(ROOT, ".gitignore")]
        for top in ("tools/Speed primitives", "scripts", "tests"):
            for dp, _, fs in os.walk(os.path.join(ROOT, top)):
                paths += [os.path.join(dp, fn) for fn in fs if not fn.endswith(".pyc")]
        paths += [r.cs_path(K) for K in KS] + [r.mesh_path(K) for K in KS]
        for path in paths:
            if os.path.exists(path):
                with open(path, "rb") as f:
                    if b"\xe2\x80\x94" in f.read():
                        bad.append(os.path.relpath(path, ROOT))
        self.assertEqual(bad, [])


if __name__ == "__main__":
    unittest.main()
