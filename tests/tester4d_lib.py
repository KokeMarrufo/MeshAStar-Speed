"""Tester's own helpers for the Phase 3 tests (4D search prototype). Standard library only.

Nothing here imports the Student's code in tools/ or scripts/. The control set is read with the
Tester's tests/phase2_reader.py, the map with read_map() below. So a bug shared by the Student's
planners and the Student's path_check4d.py cannot hide here.

Contents
  read_map / write_map / crop             MovingAI maps (own reader)
  load_prims(K)                           control set of data/speed_K{K}_control_set.txt, by ID and by heading
  check_path(...)                         own path checker (T8): start, continuity, speed rule, collisions,
                                          goal set, cost sum (double and the float32 sum like C++ g)
  dijkstra(...)                           own uniform-cost search on the 4D lattice (double costs)
  run4d(...)                              run the Student's CLI as a black box, return the JSON lines
  make_t7_instances(K)                    own instance generator for T7 (seed 8704, DESIGN.md 10.1 T7)
"""

import heapq
import json
import math
import os
import random
import struct
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, ".."))
sys.path.insert(0, HERE)
import phase2_reader as P2  # noqa: E402

RUN4D = os.path.join(ROOT, "tools", "Search Visualization", "run4d.py")
PATH_CHECK4D = os.path.join(ROOT, "tools", "Search Visualization", "path_check4d.py")
PY = sys.executable  # planners are standard library only
RHO = 0.99333
SEED = 8704          # DESIGN.md 10.1 T7 seed (the Student's self-check used 8710)
PAPER_MAPS = ("AR0304SR", "ht_0_hightown", "Moscow_0_512", "Labyrinth")

_F = struct.Struct("f")


def f32(x):
    return _F.unpack(_F.pack(x))[0]


# ----------------------------------------------------------------------------------------------
# Maps
# ----------------------------------------------------------------------------------------------

class Grid:
    def __init__(self, H, W, free):
        self.H, self.W, self.free = H, W, free   # free: list of lists of bool, free[i][j]

    def ok(self, i, j):
        return 0 <= i < self.H and 0 <= j < self.W and self.free[i][j]


def read_map(path):
    """Own MovingAI reader: header lines until 'map', then rows. '.', 'G', 'S' free (as the C++ loader)."""
    with open(path) as f:
        lines = f.read().splitlines()
    k = 0
    H = W = None
    while k < len(lines):
        t = lines[k].strip()
        k += 1
        if t.startswith("height"):
            H = int(t.split()[1])
        elif t.startswith("width"):
            W = int(t.split()[1])
        elif t == "map":
            break
    rows = [ln.rstrip("\r") for ln in lines[k:] if ln.strip() != ""]
    free = [[c in ".GS" for c in r] for r in rows]
    assert H is None or len(rows) == H, (path, len(rows), H)
    assert all(len(r) == len(rows[0]) for r in rows)
    return Grid(len(rows), len(rows[0]), free)


def write_map(path, grid):
    with open(path, "w") as f:
        f.write("type octile\nheight %d\nwidth %d\nmap\n" % (grid.H, grid.W))
        for r in grid.free:
            f.write("".join("." if c else "@" for c in r) + "\n")


def crop(grid, i0, j0, h, w):
    return Grid(h, w, [row[j0:j0 + w] for row in grid.free[i0:i0 + h]])


def empty_grid(H, W):
    return Grid(H, W, [[True] * W for _ in range(H)])


def ring(grid, ci, cj, inner):
    """Closed square ring of obstacles, 1 cell thick, inner side `inner` (odd), centred on (ci, cj)."""
    r = inner // 2 + 1
    for i in range(ci - r, ci + r + 1):
        for j in range(cj - r, cj + r + 1):
            if max(abs(i - ci), abs(j - cj)) == r and 0 <= i < grid.H and 0 <= j < grid.W:
                grid.free[i][j] = False
    return grid


# ----------------------------------------------------------------------------------------------
# Control sets (via the Tester's phase2_reader)
# ----------------------------------------------------------------------------------------------

_PRIM_CACHE = {}


class Prim:
    __slots__ = ("id", "a", "a2", "di", "dj", "v", "v2", "cost", "trace")


def load_prims(K, path=None):
    path = path or P2.cs_path(K)
    if path in _PRIM_CACHE:
        return _PRIM_CACHE[path]
    header, raw = P2.read_control_set(path)
    by_id = {}
    by_a = [[] for _ in range(16 * K)]
    for r in raw:
        p = Prim()
        p.id, p.a, p.a2, p.di, p.dj = r["id"], r["a"], r["a2"], r["di"], r["dj"]
        p.v, p.v2 = P2.prim_speeds(r)
        p.cost = P2.prim_cost(r)
        p.trace = list(r["trace"])
        by_id[p.id] = p
        by_a[p.a].append(p)
    _PRIM_CACHE[path] = (by_id, by_a)
    return by_id, by_a


# ----------------------------------------------------------------------------------------------
# Own path checker (T8)
# ----------------------------------------------------------------------------------------------

def check_path(grid, by_id, K, start, goal, path, reported_cost=None, cost_f64=None, rel_tol=1e-5):
    """start (i, j, theta, v), goal (i, j, theta, vg) with vg = 0 any speed. path: list of dicts
    (prim_id, from, to, cost) as printed by run4d.py, or a list of IDs. Returns a list of problems."""
    err = []
    i, j = start[0], start[1]
    a = (start[3] - 1) * 16 + start[2]
    if not (0 <= start[2] < 16 and 1 <= start[3] <= K):
        err.append("bad start state %r" % (start,))
    costs = []
    g32 = 0.0
    for s, item in enumerate(path):
        pid = item["prim_id"] if isinstance(item, dict) else item
        p = by_id.get(pid)
        if p is None:
            err.append("step %d: unknown primitive %r" % (s, pid))
            return err
        if p.a != a:
            err.append("step %d: primitive %d starts at heading %d, path is at %d (theta %d, v %d)"
                       % (s, pid, p.a, a, a % 16, a // 16 + 1))
        # speed rule, from the abstract headings and from the file's speed lines
        v_from, v_to = p.a // 16 + 1, p.a2 // 16 + 1
        if (v_from, v_to) != (p.v, p.v2):
            err.append("step %d: primitive %d speed lines (%d, %d) != headings (%d, %d)" % (s, pid, p.v, p.v2, v_from, v_to))
        if abs(v_to - v_from) > 1:
            err.append("step %d: primitive %d speed jump %d -> %d" % (s, pid, v_from, v_to))
        tr = p.trace
        if not tr or tr[0] != (0, 0) or tr[-1] != (p.di, p.dj):
            err.append("step %d: primitive %d trace does not go from (0,0) to its end shift" % (s, pid))
        for t in range(len(tr) - 1):
            if max(abs(tr[t + 1][0] - tr[t][0]), abs(tr[t + 1][1] - tr[t][1])) != 1:
                err.append("step %d: primitive %d trace is not 8-connected" % (s, pid))
                break
        for (ti, tj) in tr:
            if not grid.ok(i + ti, j + tj):
                err.append("step %d: primitive %d from (%d, %d) hits cell (%d, %d)" % (s, pid, i, j, i + ti, j + tj))
                break
        ni, nj, na = i + p.di, j + p.dj, p.a2
        if isinstance(item, dict):
            if "from" in item and list(item["from"]) != [i, j, a % 16, a // 16 + 1]:
                err.append("step %d: listed from %r != %r" % (s, item["from"], [i, j, a % 16, a // 16 + 1]))
            if "to" in item and list(item["to"]) != [ni, nj, na % 16, na // 16 + 1]:
                err.append("step %d: listed to %r != %r" % (s, item["to"], [ni, nj, na % 16, na // 16 + 1]))
            if "cost" in item and abs(item["cost"] - p.cost) > 1e-12 * p.cost:
                err.append("step %d: listed cost %r != file cost %r" % (s, item["cost"], p.cost))
        costs.append(p.cost)
        g32 = f32(g32 + f32(p.cost))
        i, j, a = ni, nj, na
    if (i, j, a % 16) != (goal[0], goal[1], goal[2]) or (goal[3] != 0 and a // 16 + 1 != goal[3]):
        err.append("end state (%d, %d, %d, %d) not in goal set %r" % (i, j, a % 16, a // 16 + 1, tuple(goal)))
    total = math.fsum(costs)
    if reported_cost is not None and abs(total - reported_cost) > rel_tol * max(total, 1e-12):
        err.append("sum of costs %r != reported %r" % (total, reported_cost))
    if cost_f64 is not None and abs(total - cost_f64) > 1e-12 * max(total, 1e-12):
        err.append("sum of costs %r != reported cost_f64 %r" % (total, cost_f64))
    return err


def f32_path_sum(by_id, path):
    """The float32 sum g = (float)(g + (float) c) along the path, the way the C++ code builds g."""
    g = 0.0
    for item in path:
        pid = item["prim_id"] if isinstance(item, dict) else item
        g = f32(g + f32(by_id[pid].cost))
    return g


# ----------------------------------------------------------------------------------------------
# Own Dijkstra on the 4D lattice
# ----------------------------------------------------------------------------------------------

def dijkstra(grid, by_a, K, start, goal=None, limit_states=None, deadline=None):
    """Uniform-cost search over states (i, j, a). Edge = primitive whose whole trace is free.
    Returns (cost or None, number of closed states, closed set if no goal given).
    deadline: time.time() value; past it the search stops and returns ("timeout", closed, None)."""
    H, W = grid.H, grid.W
    free = grid.free
    succ = []
    for a in range(16 * K):
        succ.append([(p.di, p.dj, p.a2, p.cost, p.trace) for p in by_a[a]])
    s = (start[0], start[1], (start[3] - 1) * 16 + start[2])
    dist = {s: 0.0}
    closed = set()
    pq = [(0.0, s)]
    while pq:
        d, st = heapq.heappop(pq)
        if st in closed:
            continue
        closed.add(st)
        i, j, a = st
        if goal is not None and i == goal[0] and j == goal[1] and a % 16 == goal[2] and \
                (goal[3] == 0 or a // 16 + 1 == goal[3]):
            return d, len(closed), None
        if limit_states and len(closed) > limit_states:
            return "limit", len(closed), None
        if deadline is not None and (len(closed) & 1023) == 0 and time.time() > deadline:
            return "timeout", len(closed), None
        for (di, dj, a2, c, tr) in succ[a]:
            nxt = (i + di, j + dj, a2)
            if nxt in closed:
                continue
            ok = True
            for (ti, tj) in tr:
                ii, jj = i + ti, j + tj
                if not (0 <= ii < H and 0 <= jj < W and free[ii][jj]):
                    ok = False
                    break
            if not ok:
                continue
            nd = d + c
            if nd < dist.get(nxt, float("inf")):
                dist[nxt] = nd
                heapq.heappush(pq, (nd, nxt))
    return None, len(closed), closed


# ----------------------------------------------------------------------------------------------
# Student's CLI as a black box
# ----------------------------------------------------------------------------------------------

def state_text(s):
    return " ".join(str(x) for x in s)


def run4d(map_path, K, start, goal, planner="all", w=1.0, x=0.99, time_limit=0.0, extra=(), timeout=None):
    """Returns (exit code, list of JSON dicts, stderr)."""
    cmd = [PY, RUN4D, "--map", map_path, "--start", state_text(start), "--goal", state_text(goal),
           "--planner", planner, "--weight", repr(w), "--h-scale", repr(x)]
    if K is not None:
        cmd += ["--speeds", str(K)]
    if time_limit:
        cmd += ["--time-limit", repr(time_limit)]
    cmd += list(extra)
    p = subprocess.run(cmd, capture_output=True, text=True, cwd=ROOT, timeout=timeout)
    out = [json.loads(ln) for ln in p.stdout.splitlines() if ln.strip().startswith("{")]
    return p.returncode, out, p.stderr


# ----------------------------------------------------------------------------------------------
# Own instance generator for T7 (DESIGN.md 10.1 T7, seed 8704)
# ----------------------------------------------------------------------------------------------

CROP = 64
CROPS_PER_MAP = 28     # 112 crop instances per K (100 needed, 12 spare in case of timeouts)
PAPER_PER_MAP = 30     # 120 paper instances, the same ones for every K (start speed 1, goal any)
PAPER_MAX_COST = 30.0  # short paper instances: upstream 2D cost <= 30


def map_path(name):
    return os.path.join(ROOT, "maps", name + ".map")


_MAPS = {}


def paper_map(name):
    if name not in _MAPS:
        _MAPS[name] = read_map(map_path(name))
    return _MAPS[name]


def res_instances(name):
    """(test index, start (i, j, th), goal (i, j, th), upstream MeshA* cost) of upstream-solved w = 1 tests."""
    path = os.path.join(ROOT, "res", "%s_base_mesh_info_base_control_set_w1_R0_A0.txt" % name)
    out = []
    t = st = gl = None
    solved = []
    cost = None
    with open(path) as f:
        for line in f:
            if line.startswith("=== Test"):
                if t is not None and len(solved) == 3 and all(solved):
                    out.append((t, st, gl, cost))
                t = int(line.split()[2])
                solved = []
                cost = None
            elif line.startswith("Start:"):
                st = tuple(int(x) for x in line.split()[1:4])
            elif line.startswith("Goal:"):
                gl = tuple(int(x) for x in line.split()[1:4])
            elif line.startswith("result (solved, steps, cost):"):
                w = line.split(":")[1].split()
                solved.append(w[0] == "1")
                if cost is None:
                    cost = float(w[2])
    if t is not None and len(solved) == 3 and all(solved):
        out.append((t, st, gl, cost))
    if name == "Labyrinth":
        out = [x for x in out if x[0] <= 10142]  # B-002: only complete tests
    return out


def make_t7_instances(K):
    """List of dicts: id, kind (crop / paper), map, crop corner, start (i j th v), goal (i j th v), ref_cost."""
    inst = []
    for name in PAPER_MAPS:
        g = paper_map(name)
        rnd = random.Random("%d:crop:K%d:%s" % (SEED, K, name))
        for n in range(CROPS_PER_MAP):
            while True:
                i0 = rnd.randrange(0, g.H - CROP + 1)
                j0 = rnd.randrange(0, g.W - CROP + 1)
                c = crop(g, i0, j0, CROP, CROP)
                cells = [(i, j) for i in range(CROP) for j in range(CROP) if c.free[i][j]]
                if len(cells) >= 0.3 * CROP * CROP:
                    break
            s, t = rnd.sample(cells, 2)
            sv = rnd.randint(1, K)
            gv = 0 if n % 2 == 0 else rnd.randint(1, K)
            inst.append(dict(id="K%d_crop_%s_%02d" % (K, name, n), K=K, kind="crop", map=name, i0=i0, j0=j0,
                             start=(s[0], s[1], rnd.randrange(16), sv), goal=(t[0], t[1], rnd.randrange(16), gv),
                             ref_cost=""))
    for name in PAPER_MAPS:
        rnd = random.Random("%d:paper:%s" % (SEED, name))  # same draw for every K
        pool = [x for x in res_instances(name) if x[3] <= PAPER_MAX_COST]
        for n, (t, st, gl, cost) in enumerate(sorted(rnd.sample(pool, PAPER_PER_MAP))):
            inst.append(dict(id="K%d_paper_%s_t%d" % (K, name, t), K=K, kind="paper", map=name, i0="", j0="",
                             start=st + (1,), goal=gl + (0,), ref_cost=cost))
    return inst


def instance_map_file(inst, tmpdir):
    """Path of the map to give run4d.py: the paper map, or a crop written to tmpdir."""
    if inst["kind"] == "paper":
        return map_path(inst["map"])
    p = os.path.join(tmpdir, "%s_%d_%d.map" % (inst["map"], inst["i0"], inst["j0"]))
    if not os.path.exists(p):
        write_map(p, crop(paper_map(inst["map"]), inst["i0"], inst["j0"], CROP, CROP))
    return p


def instance_grid(inst):
    g = paper_map(inst["map"])
    if inst["kind"] == "paper":
        return g
    return crop(g, inst["i0"], inst["j0"], CROP, CROP)
