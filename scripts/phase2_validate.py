"""
Phase 2 validator: checks every generated control set and mesh info file against DESIGN.md sections 2 and 3.

For every set listed in tools/Speed primitives/build_all.py it checks:
  C0 reader rule of DESIGN.md 2.6 (per file): a file with a header has all three new lines in every block;
     a file without a header has none of them and only headings 0..15
  C1 header: 'speed levels', 'speed values', 'turning rule omega max', 'speed change min length' match the
     set's parameters (a K = 1 default file has no header and must be byte-identical to the base file)
  C2 speed lines: start speed = a // 16 + 1, goal speed = a' // 16 + 1, both in 1..K, |v' - v| <= 1
  C3 geometry: theta = a mod 16, (di, dj), theta' = a' mod 16, length, turning, heading change, trajectory and
     collision lines are text-identical to the base primitive with ID id mod 1000
  C4 IDs: id = id_2D + 1000 (3 (v - 1) + d); IDs unique; keys (a, di, dj, a') unique
  C5 turning rule, recomputed from the file's own trajectory: kappa_max <= omega / max(s_v, s_v') + 1e-12;
     and completeness: every (geometry, v, v') that passes the rules is in the file (nothing missing)
  C6 speed change only on primitives with L >= 'speed change min length'
  C7 cost: float(cost text) == 2 L / (s_v + s_v') exactly, and the text is repr of that float
     (K = 1 file: no cost line, and 2 L / (1 + 1) == L for every primitive)
  C8 continuity: trajectory starts at (0, 0) and ends at the goal cell centre (x = dj, y = di); the first and
     last trajectory segments point along the headings theta and theta' (the 16 paper angles, Theta in
     tools/common/KC_structs.py); largest errors are printed
  C9 collision trace: every line is exactly 2 integers (a 2D cell), first (0, 0), last (di, dj), at least 2
     cells, consecutive cells are 8-neighbours
  M1 mesh: 16 K initial configurations, one per abstract heading; the Finals line of an initial configuration
     is 'a 0 0 0 -1'; every next ID exists
  M2 mesh: a row with prim_id >= 0 goes to the initial configuration of that primitive's end heading a', its
     step is the last step of the primitive's trace, and every primitive ends in exactly one row
  M3 mesh: every Finals row (ft, di, dj, k, id) of a non-initial configuration has ft = a' of id,
     (di, dj) = trace end - trace cell k, 1 <= k <= U - 2
  M4 numbering does not depend on PYTHONHASHSEED (rerun with seeds 0 and 12345 gives the same bytes)
Plus, for K = 1: cmp against data/base_control_set.txt and data/base_mesh_info.txt.

Usage (from the project root): /usr/bin/python3 scripts/phase2_validate.py > results/phase2_validate.txt
Exit code 1 if any check fails. Standard library only.
"""

import filecmp
import hashlib
import math
import os
import subprocess
import sys
import tempfile
from collections import defaultdict

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
TOOL = os.path.join(ROOT, "tools", "Speed primitives")
sys.path.insert(0, TOOL)
import build_all  # noqa: E402
import speed_model as sm  # noqa: E402

NH = 16
PHASE1_PRIMS = {1: 384, 2: 1416, 3: 2400, 4: 3312}


def theta_angles():
    """The 16 paper headings (copy of tools/common/KC_structs.py Theta, without numpy)."""
    t = [0.0] * 16
    for i in range(0, 16, 2):
        t[i] = math.radians(i / 16 * 360)
    t[1] = math.atan(1 / 2)
    t[3] = math.atan(2)
    t[5] = t[1] + math.pi / 2
    t[7] = t[3] + math.pi / 2
    t[9] = t[1] + math.pi
    t[11] = t[3] + math.pi
    t[13] = t[5] + math.pi
    t[15] = t[7] + math.pi
    return t


ANG = theta_angles()


def ang_diff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


def parse_4d(path):
    """Return (header dict, list of prims). Each prim keeps its raw lines and parsed fields."""
    header = {}
    prims = []
    cur = None
    mode = None
    for line in open(path):
        s = line.rstrip("\n")
        if cur is None and not s.startswith("===== prim description"):
            if ": " in s:
                k, v = s.split(": ", 1)
                header[k] = v
            continue
        if s.startswith("===== prim description"):
            cur = {"lines": [line], "pts": [], "trace_lines": []}
            mode = None
            continue
        cur["lines"].append(line)
        if mode == "pts":
            if s.startswith("---"):
                mode = None
            else:
                x, y = s.split()
                cur["pts"].append((float(x), float(y)))
            continue
        if mode == "trace":
            if s.startswith("---"):
                mode = None
            else:
                cur["trace_lines"].append(s)
            continue
        if s.startswith("start heading (number):"):
            cur["a"] = int(s.split(": ")[1])
        elif s.startswith("start speed:"):
            cur["v"] = int(s.split(": ")[1])
        elif s.startswith("goal state (i, j, heading num):"):
            cur["di"], cur["dj"], cur["a2"] = map(int, s.split(": ")[1].split())
        elif s.startswith("goal speed:"):
            cur["v2"] = int(s.split(": ")[1])
        elif s.startswith("length is:"):
            cur["L_text"] = s.split(": ")[1]
        elif s.startswith("cost is:"):
            cur["cost_text"] = s.split(": ")[1]
        elif s.startswith("prim ID is:"):
            cur["id"] = int(s.split(": ")[1])
        elif s.startswith("trajectory is:"):
            mode = "pts"
        elif s.startswith("collision is:"):
            mode = "trace"
        elif s.startswith("prim end"):
            prims.append(cur)
            cur = None
    return header, prims


def read_mesh(path):
    init, inv = {}, {}
    succ, finals = defaultdict(list), defaultdict(list)
    sec = cur = None
    for line in open(path):
        s = line.rstrip("\n")
        if s.startswith("control-set-start with theta:"):
            p = s.split()
            init[int(p[3])] = int(p[6])
        elif s.startswith("in goal type:"):
            p = s.split()
            inv[int(p[3])] = int(p[-1])
        elif s.startswith("start type is:"):
            sec, cur = "succ", int(s.split(": ")[1])
            succ[cur]
        elif s.startswith("final_thetas_of_type:"):
            sec, cur = "fin", int(s.split()[1])
            finals[cur]
        elif s.startswith("---"):
            sec = None
        elif sec == "succ":
            succ[cur].append(tuple(map(int, s.split())))
        elif sec == "fin":
            finals[cur].append(tuple(map(int, s.split())))
    return init, inv, succ, finals


class Checker:
    def __init__(self):
        self.fails = []

    def check(self, cond, msg):
        if not cond:
            self.fails.append(msg)
        return cond


def non_geometry_lines(lines):
    """Lines of a block that must be equal to the base block (drop the lines the generator changes or adds)."""
    skip = ("start heading (number):", "start speed:", "goal state (i, j, heading num):", "goal speed:",
            "cost is:", "prim ID is:")
    return [l for l in lines if not l.startswith(skip)]


def validate_set(name, K, step, factor, minlen, folder, base, base_by_id, omega0):
    cs_path, mesh_path = build_all.paths(name, folder)
    ck = Checker()
    header, prims = parse_4d(cs_path)
    omega = factor * omega0
    plain = (K == 1 and factor >= 1.0)
    out = ["== %s (K=%d, step=%r, omega factor=%r, speed change min length=%r)" % (name, K, step, factor, minlen),
           "   files: %s, %s" % (os.path.relpath(cs_path, ROOT), os.path.relpath(mesh_path, ROOT)),
           "   primitives: %d" % len(prims)]

    # C1 header
    if plain:
        ck.check(header == {}, "C1 K=1 file has a header")
        same_cs = filecmp.cmp(cs_path, sm.BASE_CONTROL_SET, shallow=False)
        same_mesh = filecmp.cmp(mesh_path, sm.BASE_MESH_INFO, shallow=False)
        ck.check(same_cs and same_mesh, "K=1 files are not byte-identical to the base files")
        out.append("   K=1 identity: control set byte-identical to data/base_control_set.txt: %s; "
                   "mesh info byte-identical to data/base_mesh_info.txt: %s" % (same_cs, same_mesh))
    else:
        ck.check(header.get("speed levels") == str(K), "C1 speed levels")
        ck.check(header.get("speed values") == " ".join(repr(sm.speed(v, step)) for v in range(1, K + 1)),
                 "C1 speed values")
        ck.check(header.get("turning rule omega max") == repr(omega), "C1 omega")
        ck.check(header.get("speed change min length") == repr(float(minlen)), "C1 min length")

    max_end_err = max_head_err = 0.0
    ids, keys = set(), set()
    present = set()
    cut = defaultdict(int)
    has_header = bool(header)
    for p in prims:
        n_new = sum(1 for k in ("v", "v2", "cost_text") if k in p)
        if has_header:
            ck.check(n_new == 3, "C0 prim %d misses a new line in a header file" % p["id"])
        else:
            ck.check(n_new == 0 and p["a"] < NH and p["a2"] < NH, "C0 prim %d breaks the no-header rule" % p["id"])
    for p in prims:
        a, a2, pid = p["a"], p["a2"], p["id"]
        v = p.get("v", 1) if not plain else 1
        v2 = p.get("v2", 1) if not plain else 1
        tag = "prim %d" % pid
        # C2
        ck.check(0 <= a < NH * K and 0 <= a2 < NH * K, "C2 %s heading out of range" % tag)
        ck.check(v == a // NH + 1 and v2 == a2 // NH + 1, "C2 %s speed lines do not match abstract heading" % tag)
        ck.check(1 <= v <= K and 1 <= v2 <= K and abs(v2 - v) <= 1, "C2 %s speed change" % tag)
        # C3
        b = base_by_id.get(pid % sm.ID_STRIDE)
        if not ck.check(b is not None, "C3 %s no base primitive" % tag):
            continue
        ck.check(a % NH == b["theta"] and a2 % NH == b["theta2"] and (p["di"], p["dj"]) == (b["di"], b["dj"]),
                 "C3 %s start/goal differ from base" % tag)
        ck.check(non_geometry_lines(p["lines"]) == non_geometry_lines(b["lines"]), "C3 %s geometry text differs" % tag)
        # C4
        ck.check(pid == sm.prim_id_4d(b["id"], v, v2), "C4 %s ID formula" % tag)
        ck.check(pid not in ids, "C4 %s duplicate ID" % tag)
        key = (a, p["di"], p["dj"], a2)
        ck.check(key not in keys, "C4 %s duplicate key" % tag)
        ids.add(pid)
        keys.add(key)
        present.add((b["id"], v, v2))
        # C5 (kappa from the file's own trajectory points)
        kappa = sm.max_curvature(p["pts"])
        ck.check(sm.turning_ok(kappa, v, v2, step, omega), "C5 %s breaks the turning rule" % tag)
        # C6
        L = float(p["L_text"])
        ck.check(v2 == v or L >= minlen, "C6 %s speed change on a short primitive" % tag)
        # C7
        c = 2.0 * L / (sm.speed(v, step) + sm.speed(v2, step))
        if plain:
            ck.check("cost_text" not in p and c == L, "C7 %s K=1 cost" % tag)
        else:
            ck.check(float(p["cost_text"]) == c and p["cost_text"] == repr(c), "C7 %s cost" % tag)
        # C8
        pts = p["pts"]
        ck.check(pts[0] == (0.0, 0.0), "C8 %s trajectory does not start at (0, 0)" % tag)
        end_err = math.hypot(pts[-1][0] - p["dj"], pts[-1][1] - p["di"])
        h0 = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
        h1 = math.atan2(pts[-1][1] - pts[-2][1], pts[-1][0] - pts[-2][0])
        head_err = max(ang_diff(h0, ANG[a % NH]), ang_diff(h1, ANG[a2 % NH]))
        max_end_err = max(max_end_err, end_err)
        max_head_err = max(max_head_err, head_err)
        ck.check(end_err < 0.05, "C8 %s trajectory end is %.4f from the goal cell centre" % (tag, end_err))
        ck.check(head_err < 0.05, "C8 %s heading error %.4f rad" % (tag, head_err))
        # C9
        trace = []
        for tl in p["trace_lines"]:
            parts = tl.split()
            ok = len(parts) == 2 and all(x.lstrip("-").isdigit() for x in parts)
            ck.check(ok, "C9 %s trace line %r is not 2 integers" % (tag, tl))
            if ok:
                trace.append((int(parts[0]), int(parts[1])))
        ck.check(len(trace) >= 2 and trace[0] == (0, 0) and trace[-1] == (p["di"], p["dj"]),
                 "C9 %s trace ends" % tag)
        ck.check(all(max(abs(trace[t + 1][0] - trace[t][0]), abs(trace[t + 1][1] - trace[t][1])) == 1
                     for t in range(len(trace) - 1)), "C9 %s trace not 8-connected" % tag)
        p["trace"] = trace

    # C5 completeness: every allowed (geometry, v, v') is present; count what the rules removed
    for v in range(1, K + 1):
        for b in base:
            for v2 in (v, v + 1, v - 1):
                if not 1 <= v2 <= K:
                    continue
                allowed = sm.turning_ok(b["kappa"], v, v2, step, omega) and (v2 == v or b["L"] >= minlen)
                ck.check(allowed == ((b["id"], v, v2) in present), "C5 completeness %d %d %d" % (b["id"], v, v2))
                if not sm.turning_ok(b["kappa"], v, v2, step, omega):
                    cut[(v, v2)] += 1
    if not plain or K > 1:
        out.append("   removed by the turning rule, per (v, v'): " +
                   (", ".join("(%d,%d):%d" % (k[0], k[1], cut[k]) for k in sorted(cut)) or "none"))
    if name == "speed_K%d" % K:
        ck.check(len(prims) == PHASE1_PRIMS[K], "count differs from Phase 1 (%d)" % PHASE1_PRIMS[K])
    out.append("   largest trajectory end error %.4f cells, largest start/end heading error %.4f rad"
               % (max_end_err, max_head_err))

    # mesh checks
    init, inv, succ, finals = read_mesh(mesh_path)
    by_id = {p["id"]: p for p in prims}
    ck.check(sorted(init.keys()) == list(range(NH * K)), "M1 initial configurations do not cover 16 K headings")
    ck.check(len(set(init.values())) == NH * K, "M1 initial configuration IDs not distinct")
    ck.check(all(inv.get(c) == a for a, c in init.items()), "M1 goal section is not the inverse")
    for a, c in init.items():
        ck.check(finals[c] == [(a, 0, 0, 0, -1)], "M1 Finals of initial config %d" % c)
    ends = defaultdict(int)
    for c, rows in succ.items():
        for di, dj, nxt, pid in rows:
            ck.check(nxt in succ, "M1 config %d -> unknown %d" % (c, nxt))
            if pid >= 0:
                p = by_id.get(pid)
                if ck.check(p is not None, "M2 unknown prim %d" % pid):
                    ck.check(nxt == init[p["a2"]], "M2 prim %d does not go to the initial config of a'" % pid)
                    tr = p["trace"]
                    ck.check((di, dj) == (tr[-1][0] - tr[-2][0], tr[-1][1] - tr[-2][1]), "M2 prim %d last step" % pid)
                    ends[pid] += 1
            else:
                ck.check(nxt not in inv, "M2 regular row goes to an initial config (%d -> %d)" % (c, nxt))
    ck.check(set(ends) == set(by_id) and all(n == 1 for n in ends.values()),
             "M2 not every primitive ends in exactly one row")
    n_fin = 0
    for c, rows in finals.items():
        if c in inv:
            continue
        for ft, di, dj, k, pid in rows:
            n_fin += 1
            p = by_id.get(pid)
            if not ck.check(p is not None, "M3 unknown prim %d" % pid):
                continue
            tr = p["trace"]
            ck.check(ft == p["a2"] and 1 <= k <= len(tr) - 2 and (di, dj) == (tr[-1][0] - tr[k][0], tr[-1][1] - tr[k][1]),
                     "M3 Finals row %s of config %d" % ((ft, di, dj, k, pid), c))
    out.append("   mesh: %d configurations, %d initial, %d transition rows, %d non-initial Finals rows checked"
               % (len(succ), len(init), sum(len(r) for r in succ.values()), n_fin))
    out.append("   RESULT: %s" % ("PASS" if not ck.fails else "FAIL (%d problems)" % len(ck.fails)))
    for f in ck.fails[:20]:
        out.append("     " + f)
    return out, ck.fails


def hashseed_check(name, folder):
    cs_path, mesh_path = build_all.paths(name, folder)
    want = hashlib.sha256(open(mesh_path, "rb").read()).hexdigest()
    res = []
    for seed in ("0", "12345"):
        with tempfile.TemporaryDirectory() as d:
            outp = os.path.join(d, "m.txt")
            env = dict(os.environ, PYTHONHASHSEED=seed)
            subprocess.run([sys.executable, os.path.join(TOOL, "number_configurations.py"), cs_path, outp],
                           check=True, env=env, stdout=subprocess.DEVNULL)
            res.append(hashlib.sha256(open(outp, "rb").read()).hexdigest() == want)
    return all(res)


def main():
    base = sm.load_base_blocks()
    base_by_id = {b["id"]: b for b in base}
    omega0 = sm.omega_from_blocks(base)
    print("Phase 2 validator (scripts/phase2_validate.py), python %s" % sys.version.split()[0])
    print("omega_max (factor 1.0) = %r" % omega0)
    all_fails = 0
    for name, K, step, factor, minlen, folder in build_all.SETS:
        out, fails = validate_set(name, K, step, factor, minlen, folder, base, base_by_id, omega0)
        all_fails += len(fails)
        print("\n".join(out))
    for name in ("speed_K1", "speed_K4"):
        ok = hashseed_check(name, os.path.join(ROOT, "data"))
        print("M4 %s: numbering output identical with PYTHONHASHSEED=0 and 12345: %s" % (name, ok))
        all_fails += 0 if ok else 1
    print("OVERALL: %s" % ("PASS" if all_fails == 0 else "FAIL (%d problems)" % all_fails))
    return 0 if all_fails == 0 else 1


if __name__ == "__main__":
    sys.exit(main())
