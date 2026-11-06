"""
search4d_core.py: shared parts of the Phase 3 Python planners (Py_LBA4D.py, Py_Mesh4D.py).

Why this file exists: the Python prototype must later be compared with the C++ planner (T7b), and for
K = 1 with the Phase 0 C++ baseline. Costs can be compared with any A*, but expansions and checked cells
depend on the order in which nodes with equal f leave OPEN (DESIGN.md 8, tie-breaking). So this file
copies the two things that decide that order in the C++ code:

1. float32 arithmetic. The C++ code stores g, h and f as float (src/KC_searching.hpp:46) and computes
   h with sqrtf. Python floats are doubles, so every value is rounded to float32 with f32() after each
   operation, in the same order as the C++ expression. (Rounding the exact double result of +, *, / or
   sqrt of two float32 numbers to float32 gives the same answer as doing the operation in float32,
   because a double has more than 2 x 24 + 2 bits; this is a known result about double rounding.)

2. The heap of std::priority_queue in Apple's libc++ (our C++ build, results/env.txt). push = push_back
   + sift up; pop = "Floyd" sift down of the hole to a leaf, then move the last element into the hole
   and sift it up. The comparison is the C++ NodeCompare: a is "less" than b if a.f > b.f
   (src/KC_searching.cpp:150-157), so the smallest f is on top and there is no second key.
   Python's heapq uses a different sift order, so it would break ties differently.

If the counters match the C++ baseline exactly (results/phase3_k1_equivalence.csv), these two copies
are right. Costs do not depend on them.
"""

import math
import struct
import time

NUM_HEADINGS = 16
_F32 = struct.Struct("f")


def f32(x):
    """Round a Python float (double) to the nearest float32 value, like a C++ (float) cast."""
    return _F32.unpack(_F32.pack(x))[0]


class Node:
    """
    One search node, like the C++ SearchNode + Vertex.
      i, j      cell
      layer     abstract heading a (LBA*) or configuration ID (MeshA*)
      g, f      float32 values stored as Python floats
      parent    LBA*: the node it was generated from. MeshA*: the last INITIAL node (mesh_set_parent,
                src/KC_search_params.cpp:238-260), so the parent chain only holds initial cells.
      initial   MeshA*: True for an initial extended cell (always True for LBA*)
    """
    __slots__ = ("i", "j", "layer", "g", "f", "parent", "initial")

    def __init__(self, i, j, layer, g, f, parent, initial=True):
        self.i = i
        self.j = j
        self.layer = layer
        self.g = g
        self.f = f
        self.parent = parent
        self.initial = initial


class LibcxxHeap:
    """
    Binary heap with exactly the element moves of libc++ std::push_heap / std::pop_heap
    (libc++ __sift_up and __floyd_sift_down), for the comparator comp(a, b) = a.f > b.f.
    """

    def __init__(self):
        self.h = []

    def __len__(self):
        return len(self.h)

    def push(self, x):
        h = self.h
        h.append(x)
        last = len(h) - 1
        self._sift_up(last)

    def _sift_up(self, last):
        # libc++ __sift_up(first, first + last + 1, comp, len = last + 1)
        if last < 1:
            return
        h = self.h
        t = h[last]
        par = (last - 1) // 2
        if h[par].f > t.f:          # comp(*parent, *last)
            while True:
                h[last] = h[par]
                last = par
                if par == 0:
                    break
                par = (par - 1) // 2
                if not (h[par].f > t.f):
                    break
            h[last] = t

    def pop(self):
        h = self.h
        n = len(h)
        top = h[0]
        if n > 1:
            # __floyd_sift_down: move the hole from the root down to a leaf, always taking the child
            # that comp says is "larger" (the right child only if left.f > right.f).
            hole = 0
            child = 0
            limit = (n - 2) // 2
            while True:
                child = 2 * child + 1
                if child + 1 < n and h[child].f > h[child + 1].f:
                    child += 1
                h[hole] = h[child]
                hole = child
                if child > limit:
                    break
            last = n - 1
            if hole == last:
                h[hole] = top
            else:
                h[hole] = h[last]
                h[last] = top
                self._sift_up(hole)
        h.pop()
        return top


class Counters:
    """
    The counters of DESIGN.md 6.2 and 6.3 (names exactly as in the design), plus a few extra ones
    that are clearly marked as extra. All are plain integers; counting does not change the search.
    """
    FIELDS = (
        "expansions",                  # loop iterations of AstarSearch (include/KC_astar.hpp:104-131)
        "checked_cells",               # cells checked with the counter on (check_cell with stats_cnt)
        "generated_nodes",             # nodes pushed into OPEN, start included
        "peak_open_size",              # largest size of OPEN (duplicates included)
        "closed_count",                # add_to_closed calls
        "closed_count_initial",
        "closed_count_noninitial",
        "heuristic_calls_initial",     # heuristic on lattice states / initial cells
        "heuristic_calls_noninitial",  # heuristic on non-initial cells (MeshA* only)
        "finals_entries_scanned",      # sum of len(Finals(u)) over the non-initial heuristic calls
        "finals_entries_invalid",      # of those, entries that got the 1e9 value
        "direct_jumps",                # how often the direct jump fired (exactly one valid endpoint)
        "direct_jump_cells_checked",   # cells checked inside the direct jumps (also in checked_cells)
        "prune_finals_scanned",        # extra: Finals entries looked at by mesh_should_prune
        "jump_finals_scanned",         # extra: Finals entries looked at by the direct-jump count
        "pruned_successors",           # extra: successors dropped by mesh_should_prune
    )

    def __init__(self):
        for name in self.FIELDS:
            setattr(self, name, 0)

    def as_dict(self):
        return {name: getattr(self, name) for name in self.FIELDS}


class Problem:
    """
    Everything a planner needs for one search.
      grid   GridMap, cs ControlSet4D, mesh MeshInfo4D (MeshA* only)
      start  (i, j, theta, v), goal (i, j, theta, v_goal) with v_goal = 0 meaning any speed
      w      weight (f = g + w h); h_scale = x of DESIGN.md 1.4 (h_L = x d / s_K)
    """

    def __init__(self, grid, cs, start, goal, w=1.0, h_scale=1.0, mesh=None, time_limit=0.0, record=None):
        self.grid = grid
        self.cs = cs
        self.mesh = mesh
        self.start = start
        self.goal = goal
        self.w = f32(w)
        self.h_scale = f32(h_scale)
        self.s_max = f32(cs.s_max)
        self.time_limit = time_limit
        self.record = record   # optional list: astar() appends (i, j, layer, initial) of every expanded node
        for name, st in (("start", start), ("goal", goal)):
            if not grid.in_bounds(st[0], st[1]):
                raise ValueError(f"{name} cell ({st[0]}, {st[1]}) is outside the map {grid.height} x {grid.width}")
        if not (0 <= start[2] < NUM_HEADINGS and 1 <= start[3] <= cs.K):
            raise ValueError(f"start heading/speed {start[2]}, {start[3]} not valid for K = {cs.K}")
        if not (0 <= goal[2] < NUM_HEADINGS and 0 <= goal[3] <= cs.K):
            raise ValueError(f"goal heading/speed {goal[2]}, {goal[3]} not valid for K = {cs.K}")
        self.start_a = (start[3] - 1) * NUM_HEADINGS + start[2]
        # float32 cost of every primitive: the C++ ControlSet::cost returns (float) of the double.
        self.cost32 = {pid: f32(p.cost) for pid, p in cs.prims.items()}
        self._hcache = {}

    def h_lattice(self, i, j):
        """
        Lattice heuristic h_L = x * d / s_K in float32, before the weight (DESIGN.md 1.3, 1.4, 4.1).
        Evaluation order (fixed here for the Phase 4 C++ port, so T7b can compare counters):
            d = sqrtf((float) dist_sq);  h = (x * d) / s_K, each step rounded to float32.
        With x = 1 and K = 1 (s_K = 1) this is exactly the upstream sqrtf(dist_sq).
        The value is cached per cell (i, j). This is correct because h_L depends only on the cell: it does not
        use the heading or the speed (it assumes top speed s_K everywhere), and the goal cell is fixed.
        """
        key = (i, j)
        h = self._hcache.get(key)
        if h is None:
            di = i - self.goal[0]
            dj = j - self.goal[1]
            d = f32(math.sqrt(float(di * di + dj * dj)))
            h = f32(f32(self.h_scale * d) / self.s_max)
            self._hcache[key] = h
        return h

    def is_goal_heading(self, a):
        """Goal test on the abstract heading: theta = a mod 16; v = a // 16 + 1 only if the goal speed is fixed."""
        if a % NUM_HEADINGS != self.goal[2]:
            return False
        return self.goal[3] == 0 or a // NUM_HEADINGS + 1 == self.goal[3]


class SearchTree:
    """
    OPEN and CLOSED, like the C++ SearchTree (src/KC_searching.cpp:163-289).
    CLOSED is a Python set of integer keys key = layer x (H x W) + i x W + j, the index formula planned
    for the Phase 4 bitset (DESIGN.md 6.2 step 1). A set stores only the states we really closed.
    OPEN never loses a node except by pop (no decrease-key): duplicates are dropped when popped.
    """

    def __init__(self, grid, counters):
        self.W = grid.width
        self.HW = grid.height * grid.width
        self.open = LibcxxHeap()
        self.closed = set()
        self.c = counters

    def key(self, i, j, layer):
        return layer * self.HW + i * self.W + j

    def push(self, node):
        self.open.push(node)
        c = self.c
        c.generated_nodes += 1
        if len(self.open) > c.peak_open_size:
            c.peak_open_size = len(self.open)

    def pop_best(self):
        """get_best_node_from_open: pop until a node whose state is not closed; None if OPEN runs empty."""
        op = self.open
        closed = self.closed
        while len(op):
            n = op.pop()
            if n.layer * self.HW + n.i * self.W + n.j not in closed:
                return n
        return None

    def close(self, node):
        self.closed.add(node.layer * self.HW + node.i * self.W + node.j)
        c = self.c
        c.closed_count += 1
        if node.initial:
            c.closed_count_initial += 1
        else:
            c.closed_count_noninitial += 1


def astar(problem, tree, start_node, expand, is_goal):
    """
    The A* loop shared by all planners, a copy of include/KC_astar.hpp:23-131:
      - the start node gets f = w h(start) and goes into OPEN;
      - each loop iteration counts one expansion step, pops the best node that is not closed,
        tests the goal AT POP TIME, generates all successors, pushes them in order, and only then
        closes the popped node (add_to_closed comes after get_successors in StepAstar);
      - no reopening: a closed state is never expanded again.
    Returns (status, goal_node): status is "solved", "no_path" or "timeout" (wall-clock --time-limit,
    checked every 1024 iterations like the planned C++ limit, DESIGN.md 7.4).
    """
    c = tree.c
    t0 = time.perf_counter()
    tree.push(start_node)
    while len(tree.open):
        c.expansions += 1
        if problem.time_limit > 0 and (c.expansions & 1023) == 0 and time.perf_counter() - t0 > problem.time_limit:
            return "timeout", None
        cur = tree.pop_best()
        if cur is None:
            return "no_path", None
        if is_goal(cur):
            return "solved", cur
        if problem.record is not None:
            problem.record.append((cur.i, cur.j, cur.layer, cur.initial))
        expand(cur)
        tree.close(cur)
    return "no_path", None


def heading_to_state(i, j, a):
    """(i, j, a) -> (i, j, theta, v)."""
    return [i, j, a % NUM_HEADINGS, a // NUM_HEADINGS + 1]


def build_path(cs, chain):
    """
    chain: list of (i, j, a) lattice states from start to goal.
    Returns the path as a list of primitives with states, like Algorithm 3 of the paper: between two
    consecutive states there is at most one primitive (assumption P3), found with cs.between.
    """
    path = []
    for (i1, j1, a1), (i2, j2, a2) in zip(chain, chain[1:]):
        pid = cs.between.get((a1, i2 - i1, j2 - j1, a2))
        if pid is None:
            raise RuntimeError(f"path reconstruction: no primitive between {(i1, j1, a1)} and {(i2, j2, a2)}")
        path.append({"prim_id": pid, "from": heading_to_state(i1, j1, a1), "to": heading_to_state(i2, j2, a2),
                     "cost": cs.prims[pid].cost})
    return path


def make_result(planner, problem, counters, status, goal_node, chain, t0):
    """The result dictionary printed by run4d.py (one JSON object per planner)."""
    solved = status == "solved"
    path = build_path(problem.cs, chain) if solved else []
    return {
        "planner": planner,
        "K": problem.cs.K,
        "start": list(problem.start),
        "goal": list(problem.goal),
        "weight": problem.w,
        "h_scale": problem.h_scale,
        "status": status,                       # solved / no_path / timeout
        "solved": 1 if solved else 0,
        "cost": goal_node.g if solved else -1,  # float32 g of the goal node, like the C++ cost_path
        "cost_f64": math.fsum(p["cost"] for p in path) if solved else -1,  # same path summed in double
        "num_prims": len(path),
        "path_prims": [p["prim_id"] for p in path],
        "path": path,
        "search_time_s": round(time.perf_counter() - t0, 6),
        **counters.as_dict(),
    }
