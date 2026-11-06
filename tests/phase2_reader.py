"""Tester's own reader and checker for the Phase 2 files. Standard library only.

Written from the file format in docs/RECON.md section 2 and docs/DESIGN.md 2.5, 2.6, 3.2.
It does NOT import anything from tools/ or scripts/, so a mistake shared by the Student's
generator and validator (both use tools/Speed primitives/speed_model.py) can be caught here.

Used by tests/test_phase2_primitives.py. Can also be run by hand for the full check:
    /usr/bin/python3 tests/phase2_reader.py            (all K, prints a report)
"""

import math
import os
import sys
from collections import Counter, defaultdict

ROOT = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
DATA = os.path.join(ROOT, "data")

# The 16 paper headings (tools/common/KC_structs.py Theta, written again here):
# even headings are multiples of 45 degrees / 2, heading 1 = atan(1/2), 3 = atan(2), then 90 degree symmetry.
_OCT = [0.0, math.atan(0.5), math.pi / 4, math.atan(2.0)]
HEADING_ANGLE = [(_OCT[h % 4] + (h // 4) * math.pi / 2) for h in range(16)]

NEIGHBOURS_8 = {(a, b) for a in (-1, 0, 1) for b in (-1, 0, 1)} - {(0, 0)}


def cs_path(K):
    return os.path.join(DATA, "speed_K%d_control_set.txt" % K)


def mesh_path(K):
    return os.path.join(DATA, "speed_K%d_mesh_info.txt" % K)


def read_control_set(path):
    """Return (header, prims). header is {} for a file with no header lines (K = 1 rule, DESIGN 2.6).
    Each prim is a dict with the raw text of the copied lines, so they can be compared byte for byte."""
    header = {}
    prims = []
    cur = None
    mode = None
    with open(path) as f:
        for line in f:
            line = line.rstrip("\n")
            if cur is None and not line.startswith("====="):
                if ":" in line:
                    k, v = line.split(":", 1)
                    header[k.strip()] = v.strip()
                continue
            if line.startswith("===== prim description"):
                cur = {"pts": [], "trace": [], "raw": [], "order": []}
                mode = None
                continue
            cur["raw"].append(line)
            if mode == "pts" and not line.startswith("---"):
                x, y = line.split()
                cur["pts"].append((float(x), float(y)))
                continue
            if mode == "trace" and not line.startswith("---"):
                i, j = line.split()
                cur["trace"].append((int(i), int(j)))
                continue
            if line.startswith("start heading (number):"):
                cur["a"] = int(line.split(":")[1])
            elif line.startswith("start speed:"):
                cur["v"] = int(line.split(":")[1])
            elif line.startswith("goal state (i, j, heading num):"):
                a, b, c = line.split(":")[1].split()
                cur["di"], cur["dj"], cur["a2"] = int(a), int(b), int(c)
            elif line.startswith("goal speed:"):
                cur["v2"] = int(line.split(":")[1])
            elif line.startswith("length is:"):
                cur["L_text"] = line.split(":", 1)[1].strip()
                cur["L"] = float(cur["L_text"])
            elif line.startswith("cost is:"):
                cur["c_text"] = line.split(":", 1)[1].strip()
                cur["c"] = float(cur["c_text"])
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
    return header, prims


def file_K(header):
    """K = 1 when there is no `speed levels:` line (DESIGN 2.6 rule)."""
    return int(header["speed levels"]) if "speed levels" in header else 1


def speeds_of(header):
    if "speed values" in header:
        return [None] + [float(x) for x in header["speed values"].split()]
    return [None, 1.0]


def prim_speeds(p):
    """(v, v') with the K = 1 defaults (no speed lines means v = v' = 1)."""
    return p.get("v", 1), p.get("v2", 1)


def prim_cost(p):
    """Cost with the K = 1 default (no `cost is:` line means cost = length)."""
    return p["c"] if "c" in p else p["L"]


def geometry_lines(p):
    """The lines that must be copied byte for byte from the base block (DESIGN 2.6):
    everything except the start heading, the goal state line, the speed and cost lines, the ID."""
    out = []
    for line in p["raw"]:
        if line.startswith(("start heading", "start speed", "goal state", "goal speed", "cost is", "prim ID")):
            continue
        out.append(line)
    return out


def menger_kappa(pts):
    """Largest curvature from the stored trajectory points, Tester's method:
    the radius of the circle through 3 consecutive samples (Menger curvature,
    kappa = 4 x area / (a b c)). This is a different formula from the Student's
    (heading change / mean step), so it is an independent estimate of the same quantity."""
    best = 0.0
    for i in range(1, len(pts) - 1):
        (x0, y0), (x1, y1), (x2, y2) = pts[i - 1], pts[i], pts[i + 1]
        a = math.hypot(x1 - x0, y1 - y0)
        b = math.hypot(x2 - x1, y2 - y1)
        c = math.hypot(x2 - x0, y2 - y0)
        if a * b * c == 0.0:
            continue
        area2 = abs((x1 - x0) * (y2 - y0) - (y1 - y0) * (x2 - x0))  # 2 x area
        best = max(best, 2.0 * area2 / (a * b * c))
    return best


def angdiff(a, b):
    return abs((a - b + math.pi) % (2 * math.pi) - math.pi)


# ----------------------------------------------------------------------------------------------
# Control set checks
# ----------------------------------------------------------------------------------------------

def check_control_set(K, prims, header, base_by_id, kappa_by_base, omega_mine, tol_rel=1e-6, step=0.25, minlen=0.0):
    """Return (problems, stats). problems is a list of strings (empty = pass)."""
    P = []
    s = speeds_of(header)
    if K == 1:
        if header:
            P.append("K=1 file has header lines %r" % header)
    else:
        if file_K(header) != K:
            P.append("header K %r != %d" % (header.get("speed levels"), K))
        exp = [1.0 + step * (v - 1) for v in range(1, K + 1)]
        if s[1:] != exp:
            P.append("speed values %r != DESIGN 2.1 %r" % (s[1:], exp))
    seen_keys = set()
    seen_ids = set()
    per_state = Counter()
    present = set()  # (base_id, v, v')
    worst_rule = 0.0  # largest max(s) x kappa / omega among present primitives
    worst_cost = 0.0
    for p in prims:
        pid = p["id"]
        v, v2 = prim_speeds(p)
        if K == 1 and ("v" in p or "v2" in p or "c" in p):
            P.append("K=1 prim %d has speed or cost lines" % pid)
        if K > 1 and not ("v" in p and "v2" in p and "c" in p):
            P.append("prim %d misses speed or cost lines" % pid)
            continue
        # abstract heading = (v - 1) x 16 + theta (DESIGN 2.6: level*16 + heading with 0-based level)
        if p["a"] // 16 + 1 != v or not 0 <= p["a"] < 16 * K:
            P.append("prim %d start heading %d does not match start speed %d" % (pid, p["a"], v))
        if p["a2"] // 16 + 1 != v2 or not 0 <= p["a2"] < 16 * K:
            P.append("prim %d goal heading %d does not match goal speed %d" % (pid, p["a2"], v2))
        if not (1 <= v <= K and 1 <= v2 <= K):
            P.append("prim %d speed out of range" % pid)
        if abs(v2 - v) > 1:
            P.append("prim %d speed jump %d -> %d" % (pid, v, v2))
        # ID formula (DESIGN 2.5)
        base_id = pid % 1000
        d = {0: 0, 1: 1, -1: 2}.get(v2 - v)
        if d is None or pid != base_id + 1000 * (3 * (v - 1) + d):
            P.append("prim %d ID does not follow 2.5 for (v, v') = (%d, %d)" % (pid, v, v2))
        if pid in seen_ids:
            P.append("duplicate ID %d" % pid)
        seen_ids.add(pid)
        key = (p["a"], p["di"], p["dj"], p["a2"])
        if key in seen_keys:
            P.append("duplicate key %r" % (key,))
        seen_keys.add(key)
        # geometry copied from the base primitive
        b = base_by_id.get(base_id)
        if b is None:
            P.append("prim %d: no base primitive %d" % (pid, base_id))
            continue
        if (b["a"], b["di"], b["dj"], b["a2"]) != (p["a"] % 16, p["di"], p["dj"], p["a2"] % 16):
            P.append("prim %d: start/goal differ from base %d" % (pid, base_id))
        if geometry_lines(p) != geometry_lines(b):
            P.append("prim %d: length/trajectory/trace text differs from base %d" % (pid, base_id))
        # cost
        c_exp = 2.0 * p["L"] / (s[v] + s[v2])
        c = prim_cost(p)
        rel = abs(c - c_exp) / c_exp
        worst_cost = max(worst_cost, rel)
        if rel > 1e-15:
            P.append("prim %d cost %r != 2L/(s+s') %r" % (pid, c, c_exp))
        if "c_text" in p and repr(float(p["c_text"])) != p["c_text"]:
            P.append("prim %d cost text %r does not round-trip" % (pid, p["c_text"]))
        if K == 1 and 2.0 * p["L"] / 2.0 != p["L"]:
            P.append("prim %d: 2L/2 != L" % pid)
        # turning rule with the Tester's curvature estimate
        kap = kappa_by_base[base_id]
        r = max(s[v], s[v2]) * kap / omega_mine if omega_mine > 0 else 0.0
        worst_rule = max(worst_rule, r)
        if r > 1.0 + tol_rel:
            P.append("prim %d breaks turning rule: max(s) x kappa = %.6f > omega %.6f"
                     % (pid, max(s[v], s[v2]) * kap, omega_mine))
        # continuity: trajectory and trace
        pts, tr = p["pts"], p["trace"]
        if pts[0] != (0.0, 0.0):
            P.append("prim %d trajectory does not start at (0, 0)" % pid)
        ex, ey = pts[-1]
        if abs(ex - p["dj"]) > 0.05 or abs(ey - p["di"]) > 0.05:
            P.append("prim %d trajectory end (%.3f, %.3f) != (dj, di) = (%d, %d)" % (pid, ex, ey, p["dj"], p["di"]))
        h0 = math.atan2(pts[1][1] - pts[0][1], pts[1][0] - pts[0][0])
        h1 = math.atan2(pts[-1][1] - pts[-2][1], pts[-1][0] - pts[-2][0])
        if angdiff(h0, HEADING_ANGLE[p["a"] % 16]) > 0.02 or angdiff(h1, HEADING_ANGLE[p["a2"] % 16]) > 0.02:
            P.append("prim %d trajectory start/end heading does not match a, a'" % pid)
        if len(tr) < 2 or tr[0] != (0, 0) or tr[-1] != (p["di"], p["dj"]):
            P.append("prim %d trace must start at (0, 0) and end at (di, dj)" % pid)
        for t in range(len(tr) - 1):
            if (tr[t + 1][0] - tr[t][0], tr[t + 1][1] - tr[t][1]) not in NEIGHBOURS_8:
                P.append("prim %d trace step %d is not an 8-neighbour step" % (pid, t))
                break
        if len(set(tr)) != len(tr):
            P.append("prim %d trace repeats a cell" % pid)
        if v2 != v and p["L"] < minlen:
            P.append("prim %d changes speed but L < %r" % (pid, minlen))
        per_state[p["a"]] += 1
        present.add((base_id, v, v2))
    # completeness: every (geometry, v, v') allowed by the rule must be present
    missing = 0
    for base_id, kap in kappa_by_base.items():
        for v in range(1, K + 1):
            for v2 in (v, v + 1, v - 1):
                if not 1 <= v2 <= K:
                    continue
                allowed = max(s[v], s[v2]) * kap <= omega_mine * (1 + tol_rel)
                if v2 != v and base_by_id[base_id]["L"] < minlen:
                    allowed = False  # Sweep B rule: speed change only if L >= minlen
                if allowed and (base_id, v, v2) not in present:
                    missing += 1
                    P.append("missing primitive: base %d, v %d -> %d" % (base_id, v, v2))
    stats = {
        "primitives": len(prims),
        "per_state": per_state,
        "mean_per_state": len(prims) / (16.0 * K),
        "per_level_mean": [sum(per_state[(v - 1) * 16 + t] for t in range(16)) / 16.0 for v in range(1, K + 1)],
        "worst_rule_ratio": worst_rule,
        "worst_cost_rel": worst_cost,
        "missing": missing,
    }
    return P, stats


def turning_rule_margin(kappa_by_base, omega, step=0.25, K=4):
    """Closest distance of any (geometry, speed pair) to the rule threshold, as a ratio - 1."""
    best = float("inf")
    for kap in kappa_by_base.values():
        if kap == 0:
            continue
        for v in range(1, K + 1):
            for v2 in (v, v + 1):
                if v2 > K:
                    continue
                sm = 1.0 + step * (max(v, v2) - 1)
                r = sm * kap / omega
                if abs(r - 1.0) > 1e-9:  # skip the geometry that defines omega
                    best = min(best, abs(r - 1.0))
    return best


# ----------------------------------------------------------------------------------------------
# Mesh info: reader and an independent recomputation of the numbering (paper Algorithms 1, 2, 4)
# ----------------------------------------------------------------------------------------------

def read_mesh(path):
    init_of = {}      # abstract heading -> config id (section 1)
    theta_of = {}     # config id -> abstract heading (section 2)
    trans = {}        # config id -> list of (di, dj, next, prim)
    finals = {}       # config id -> list of (ft, di, dj, k, id)
    cur = None
    sec = None
    with open(path) as f:
        for line in f:
            line = line.strip()
            if line.startswith("control-set-start with theta:"):
                w = line.split()
                init_of[int(w[3])] = int(w[6])
            elif line.startswith("in goal type:"):
                w = line.split()
                theta_of[int(w[3])] = int(w[-1])
            elif line.startswith("start type is:"):
                cur = int(line.split(":")[1]); sec = "t"; trans[cur] = []
            elif line.startswith("final_thetas_of_type:"):
                cur = int(line.split()[1]); sec = "f"; finals[cur] = []
            elif line == "---":
                cur = None
            elif cur is not None and line:
                nums = tuple(int(x) for x in line.split())
                (trans if sec == "t" else finals)[cur].append(nums)
    return init_of, theta_of, trans, finals


def recompute_mesh(prims, K):
    """Breadth-first enumeration of every configuration reachable from the 16 K initial ones.
    Returns dict conf_key -> list of successors. Initial configs are keyed ('init', a)."""
    by_id = {p["id"]: p for p in prims}
    by_a = defaultdict(list)
    for p in prims:
        by_a[p["a"]].append(p["id"])
    init_members = {a: frozenset((pid, 0) for pid in by_a[a]) for a in range(16 * K)}

    def succ(key):
        members = init_members[key[1]] if key[0] == "init" else key[1]
        groups = defaultdict(set)
        out = []
        for pid, k in members:
            tr = by_id[pid]["trace"]
            di, dj = tr[k + 1][0] - tr[k][0], tr[k + 1][1] - tr[k][1]
            if k == len(tr) - 2:
                out.append((di, dj, ("init", by_id[pid]["a2"]), pid))
            else:
                groups[(di, dj)].add((pid, k + 1))
        for (di, dj), g in groups.items():
            out.append((di, dj, ("conf", frozenset(g)), -1))
        return out

    graph = {}
    todo = [("init", a) for a in range(16 * K)]
    while todo:
        key = todo.pop()
        if key in graph:
            continue
        graph[key] = succ(key)
        for _, _, nxt, _ in graph[key]:
            if nxt not in graph:
                todo.append(nxt)
    return graph, by_id


def file_conf_keys(finals, by_id):
    """Rebuild each file configuration from its Finals block: an initial config has one line
    (a, 0, 0, 0, -1); a non-initial one lists every (prim id, k). Also checks the remaining shift."""
    keys = {}
    problems = []
    for cid, rows in finals.items():
        if len(rows) == 1 and rows[0][4] == -1:
            keys[cid] = ("init", rows[0][0])
            continue
        mem = set()
        for ft, di, dj, k, pid in rows:
            p = by_id.get(pid)
            if p is None:
                problems.append("config %d: unknown prim %d in Finals" % (cid, pid)); continue
            tr = p["trace"]
            if not 1 <= k <= len(tr) - 2:
                problems.append("config %d: prim %d k=%d out of range" % (cid, pid, k))
                continue
            if ft != p["a2"] or (di, dj) != (tr[-1][0] - tr[k][0], tr[-1][1] - tr[k][1]):
                problems.append("config %d: Finals row %r does not match prim %d trace" % (cid, (ft, di, dj, k, pid), pid))
            mem.add((pid, k))
        keys[cid] = ("conf", frozenset(mem))
    return keys, problems


def check_mesh(K, prims, path):
    """Independent check of a mesh info file against the control set. Returns (problems, stats)."""
    P = []
    init_of, theta_of, trans, finals = read_mesh(path)
    graph, by_id = recompute_mesh(prims, K)
    keys, fp = file_conf_keys(finals, by_id)
    P += fp
    n = len(trans)
    if sorted(trans) != list(range(n)) or sorted(finals) != list(range(n)):
        P.append("config IDs are not 0..n-1 in both sections")
    if sorted(init_of) != list(range(16 * K)):
        P.append("section 1 does not list exactly the %d abstract headings" % (16 * K))
    for a, cid in init_of.items():
        if keys.get(cid) != ("init", a) or theta_of.get(cid) != a:
            P.append("initial config of heading %d is wrong" % a)
    if len(theta_of) != 16 * K:
        P.append("section 2 has %d lines, expected %d" % (len(theta_of), 16 * K))
    if len(set(keys.values())) != len(keys):
        P.append("two config IDs have the same content")
    id_of = {v: k for k, v in keys.items()}
    if set(id_of) != set(graph):
        P.append("file configs (%d) != recomputed reachable configs (%d), only in file %d, only recomputed %d"
                 % (len(id_of), len(graph), len(set(id_of) - set(graph)), len(set(graph) - set(id_of))))
    # transition table: every row must be exactly a recomputed successor and vice versa
    bad_rows = 0
    for cid, rows in trans.items():
        key = keys.get(cid)
        if key not in graph:
            continue
        exp = sorted((di, dj, id_of.get(nxt, -99), pid) for di, dj, nxt, pid in graph[key])
        got = sorted(rows)
        if exp != got:
            bad_rows += 1
            if bad_rows <= 5:
                P.append("config %d: transition rows %r != recomputed %r" % (cid, got, exp))
        for di, dj, nxt, pid in rows:
            if pid >= 0:
                p = by_id[pid]
                if keys.get(nxt) != ("init", p["a2"]):
                    P.append("config %d: row with prim %d does not go to initial config of its end heading" % (cid, pid))
    if bad_rows:
        P.append("%d configs with wrong transition rows" % bad_rows)
    stats = {
        "configurations": n,
        "initial": sum(1 for k in keys.values() if k[0] == "init"),
        "transition_rows": sum(len(r) for r in trans.values()),
        "transition_rows_initial": sum(1 for r in trans.values() for x in r if x[3] >= 0),
        "finals_rows": sum(len(r) for r in finals.values()),
        "max_finals": max(len(r) for r in finals.values()),
        "recomputed_configurations": len(graph),
        "recomputed_transition_rows": sum(len(s) for s in graph.values()),
    }
    return P, stats


# ----------------------------------------------------------------------------------------------

def base_data():
    hdr, base = read_control_set(os.path.join(DATA, "base_control_set.txt"))
    base_by_id = {p["id"]: p for p in base}
    kappa = {p["id"]: menger_kappa(p["pts"]) for p in base}
    return base, base_by_id, kappa, max(kappa.values())


def main():
    import time
    base, base_by_id, kappa, omega = base_data()
    print("Tester omega (Menger, max over 384 base geometries): %r" % omega)
    print("closest (geometry, speed pair) to the rule threshold, |ratio - 1|: %.4g" % turning_rule_margin(kappa, omega))
    for K in (1, 2, 3, 4):
        t0 = time.time()
        hdr, prims = read_control_set(cs_path(K))
        P, st = check_control_set(K, prims, hdr, base_by_id, kappa, omega)
        Q, mt = check_mesh(K, prims, mesh_path(K))
        print("K=%d prims=%d mean/state=%.4f per-level=%s min=%d max=%d worst rule ratio=%.6f worst cost rel=%.2g missing=%d"
              % (K, st["primitives"], st["mean_per_state"], ["%.2f" % x for x in st["per_level_mean"]],
                 min(st["per_state"].values()), max(st["per_state"].values()),
                 st["worst_rule_ratio"], st["worst_cost_rel"], st["missing"]))
        print("    mesh: %s" % mt)
        print("    problems: control set %d, mesh %d (%.1f s)" % (len(P), len(Q), time.time() - t0))
        for x in (P + Q)[:20]:
            print("     ", x)


if __name__ == "__main__":
    main()
