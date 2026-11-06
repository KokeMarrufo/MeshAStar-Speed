"""
Py_LBA4D.py: lattice-based A* on states (i, j, theta, v), Phase 3 Python prototype.

Two planners:
  run_lba(problem)         upstream LBA*: the successor loop of StateLatticeParams::get_successors
                           (src/KC_search_params.cpp:107-143). For every primitive of the state's
                           abstract heading: FIRST check the whole collision trace (every checked cell
                           counts), then the end cell is inside the map, then the end state is not closed.
  run_lba_strong(problem)  LBA*-strong (DESIGN.md 7.6): (1) cheap checks first: end cell inside the map
                           and end state not closed, before any trace check; (2) the primitives of a
                           state are grouped by 2D geometry (id mod 1000, so the speed copies of one curve
                           are one group); the shared trace is checked once per group, and every copy
                           that passed (1) is pushed.

A state is stored as (i, j, a) with the abstract heading a = (v - 1) x 16 + theta (DESIGN.md 3), so with
K = 1 a = theta and this is the 2D planner. g, h, f are float32 (see search4d_core.py).
Both planners use the same A* loop, heuristic and costs, so at w = 1 they must return the same cost.

This file does not change the upstream Py_LBA.py; it is written next to it. Standard library only.
"""

import time

from search4d_core import Counters, Node, SearchTree, astar, f32, make_result


def _lattice_goal(problem):
    gi, gj = problem.goal[0], problem.goal[1]

    def is_goal(n):
        return n.i == gi and n.j == gj and problem.is_goal_heading(n.layer)
    return is_goal


def _start(problem, c):
    """Start node: g = 0, f = w h(start) (add_start_node_to_open, include/KC_astar.hpp:23-40)."""
    s = problem.start
    c.heuristic_calls_initial += 1
    return Node(s[0], s[1], problem.start_a, 0.0, f32(problem.w * problem.h_lattice(s[0], s[1])), None, True)


def _chain(goal_node):
    chain = []
    n = goal_node
    while n is not None:
        chain.append((n.i, n.j, n.layer))
        n = n.parent
    chain.reverse()
    return chain


def run_lba(problem):
    """Upstream LBA* (trace check first). Returns the result dictionary of search4d_core.make_result."""
    t0 = time.perf_counter()
    c = Counters()
    tree = SearchTree(problem.grid, c)
    grid = problem.grid
    H, W, free = grid.height, grid.width, grid.free
    HW = H * W
    closed = tree.closed
    w = problem.w
    hL = problem.h_lattice
    # Per abstract heading, the primitives in file order as plain tuples (faster than attributes).
    table = [[(p.trace, p.di, p.dj, p.a2, problem.cost32[p.id]) for p in lst] for lst in problem.cs.by_heading]

    def expand(cur):
        i, j, g = cur.i, cur.j, cur.g
        checked = 0
        for (trace, di, dj, a2, cost) in table[cur.layer]:
            # 1. collision trace (check_primitive from index 0): stop at the first blocked cell
            ok = True
            for (ti, tj) in trace:
                checked += 1
                ii = i + ti
                jj = j + tj
                if ii < 0 or ii >= H or jj < 0 or jj >= W or not free[ii * W + jj]:
                    ok = False
                    break
            if not ok:
                continue
            # 2. end cell inside the map, 3. end state not closed (was_expanded)
            ni = i + di
            nj = j + dj
            if not (0 <= ni < H and 0 <= nj < W):
                continue
            if a2 * HW + ni * W + nj in closed:
                continue
            ng = f32(g + cost)
            c.heuristic_calls_initial += 1
            nf = f32(ng + f32(w * hL(ni, nj)))
            tree.push(Node(ni, nj, a2, ng, nf, cur, True))
        c.checked_cells += checked

    status, goal_node = astar(problem, tree, _start(problem, c), expand, _lattice_goal(problem))
    return make_result("lba", problem, c, status, goal_node, _chain(goal_node) if goal_node else [], t0)


def geometry_groups(cs):
    """
    For LBA*-strong: per abstract heading, the primitives grouped by 2D geometry (id mod 1000),
    in the order of first appearance in the file. Copies of one geometry have the same trace
    (they differ only in end speed and cost), which is checked here once so the shortcut is safe.
    """
    groups = []
    for lst in cs.by_heading:
        order = []
        by_geo = {}
        for p in lst:
            if p.geometry_id not in by_geo:
                by_geo[p.geometry_id] = []
                order.append(p.geometry_id)
            elif by_geo[p.geometry_id][0].trace != p.trace:
                raise RuntimeError(f"primitives {by_geo[p.geometry_id][0].id} and {p.id} share a geometry ID "
                                   f"but have different traces")
            by_geo[p.geometry_id].append(p)
        groups.append([(by_geo[g][0].trace, by_geo[g]) for g in order])
    return groups


def run_lba_strong(problem):
    """LBA*-strong (DESIGN.md 7.6). Same A*, heuristic and costs as run_lba; only the successor loop differs."""
    t0 = time.perf_counter()
    c = Counters()
    tree = SearchTree(problem.grid, c)
    grid = problem.grid
    H, W, free = grid.height, grid.width, grid.free
    HW = H * W
    closed = tree.closed
    w = problem.w
    hL = problem.h_lattice
    cost32 = problem.cost32
    table = [[(trace, [(p.di, p.dj, p.a2, cost32[p.id]) for p in prims]) for (trace, prims) in grp]
             for grp in geometry_groups(problem.cs)]

    def expand(cur):
        i, j, g = cur.i, cur.j, cur.g
        checked = 0
        for (trace, copies) in table[cur.layer]:
            # Step 1: cheap checks for every copy, no trace check yet.
            cand = []
            for (di, dj, a2, cost) in copies:
                ni = i + di
                nj = j + dj
                if 0 <= ni < H and 0 <= nj < W and a2 * HW + ni * W + nj not in closed:
                    cand.append((ni, nj, a2, cost))
            if not cand:
                continue
            # Step 2: the shared trace, checked once for the whole group.
            ok = True
            for (ti, tj) in trace:
                checked += 1
                ii = i + ti
                jj = j + tj
                if ii < 0 or ii >= H or jj < 0 or jj >= W or not free[ii * W + jj]:
                    ok = False
                    break
            if not ok:
                continue
            for (ni, nj, a2, cost) in cand:
                ng = f32(g + cost)
                c.heuristic_calls_initial += 1
                nf = f32(ng + f32(w * hL(ni, nj)))
                tree.push(Node(ni, nj, a2, ng, nf, cur, True))
        c.checked_cells += checked

    status, goal_node = astar(problem, tree, _start(problem, c), expand, _lattice_goal(problem))
    return make_result("lba_strong", problem, c, status, goal_node, _chain(goal_node) if goal_node else [], t0)
