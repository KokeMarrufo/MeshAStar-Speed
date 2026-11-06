"""
Py_Mesh4D.py: MeshA* on extended cells for states (i, j, theta, v), Phase 3 Python prototype.

A node is an extended cell (i, j, config). Configurations come from the mesh info file; the initial
configuration of abstract heading a = (v - 1) x 16 + theta is Psi_(theta, v) (DESIGN.md 3.1), so the
speed lives inside the configuration and the search itself does not know about speed.

The logic copies the C++ MeshGraphParams (src/KC_search_params.cpp), which is what the DESIGN.md 4.1
proof is about, not the simpler upstream Py_Mesh.py (that one ignores CLOSED in h and has no direct jump):
  - start = (i, j, initial_config[a_start]); goal test at pop, only initial cells, theta = a mod 16,
    and v = a // 16 + 1 only for a fixed goal speed (DESIGN.md 9);
  - heuristic (base_heuristic, :508-564, Definition 7): initial cell -> h_L(i, j) = x d / s_K;
    non-initial cell -> min over Finals(u) of [cost(prim) + h_L(end cell)], where an end cell that is
    blocked or already closed gets 1e9 instead of h_L (the "1e9 rule"); the whole value is multiplied
    by w (:566-568);
  - successors (get_successors, :406-506):
      direct jump (non-initial cells only): count the Finals endpoints that are free and not closed;
      0 -> dead end; exactly 1 -> check the rest of that primitive's trace from step k (counted cells)
      and push its end initial cell with g + full primitive cost; 2 or more -> the table rows;
      table rows (Algorithm 2): for each (di, dj, next, prim): check the one cell (counted); skip the
      successor if mesh_should_prune says so; cost = cost(prim) if prim >= 0 else 0;
  - mesh_should_prune (:262-304): prune if the successor is closed; never prune another initial cell;
    prune a non-initial cell if every Finals endpoint is blocked or closed;
  - parent pointers skip non-initial cells (mesh_set_parent), so the path is rebuilt from initial cells
    only (Algorithm 3).
Counters: DESIGN.md 6.3 (heuristic calls, Finals entries scanned and invalid, direct jumps).

This file does not change the upstream Py_Mesh.py. Standard library only.
"""

import time

from search4d_core import Counters, Node, SearchTree, astar, f32, make_result

BIG_ENDPOINT = f32(1e9)   # value for a blocked or closed endpoint (src/KC_search_params.cpp:547)
BIG_MIN = f32(1e12)       # start value of the min (:527)


def run_mesh(problem):
    t0 = time.perf_counter()
    mesh = problem.mesh
    if mesh is None:
        raise ValueError("MeshA* needs a mesh info file")
    c = Counters()
    tree = SearchTree(problem.grid, c)
    grid = problem.grid
    H, W, free = grid.height, grid.width, grid.free
    HW = H * W
    closed = tree.closed
    w = problem.w
    hL = problem.h_lattice
    cost32 = problem.cost32
    init_cfg = mesh.initial_config
    heading_of = mesh.heading_of_config
    prims = problem.cs.prims

    # Pre-resolved tables (same content as the file, only faster to read):
    #   finals[c]: (end_config, di, dj, k, cost32, prim_id), end_config = initial config of the end heading
    #   succ[c]:   (di, dj, next_config, cost32 or 0.0, next_is_initial)
    finals = [[(init_cfg[ft], di, dj, k, cost32[pid], pid) for (ft, di, dj, k, pid) in rows] if heading_of[cfg] < 0 else []
              for cfg, rows in enumerate(mesh.finals)]
    succ = [[(di, dj, nxt, (cost32[pid] if pid >= 0 else 0.0), heading_of[nxt] >= 0) for (di, dj, nxt, pid) in rows]
            for rows in mesh.successors]

    def is_free(i, j):
        return 0 <= i < H and 0 <= j < W and free[i * W + j] == 1

    def heuristic(i, j, cfg, initial):
        """MeshGraphParams::heuristic = w x base_heuristic (float32, same order as the C++ code)."""
        if initial:
            c.heuristic_calls_initial += 1
            return f32(w * hL(i, j))
        c.heuristic_calls_noninitial += 1
        rows = finals[cfg]
        c.finals_entries_scanned += len(rows)
        min_h = BIG_MIN
        for (ecfg, di, dj, k, cost, pid) in rows:
            ei = i + di
            ej = j + dj
            if is_free(ei, ej) and ecfg * HW + ei * W + ej not in closed:
                eh = hL(ei, ej)
            else:
                eh = BIG_ENDPOINT
                c.finals_entries_invalid += 1
            val = f32(cost + eh)
            if val < min_h:
                min_h = val
        return f32(w * min_h)

    def should_prune(i, j, cfg):
        """mesh_should_prune: True if the successor (i, j, cfg) cannot be useful."""
        if cfg * HW + i * W + j in closed:
            return True
        if heading_of[cfg] >= 0:
            return False
        for (ecfg, di, dj, k, cost, pid) in finals[cfg]:
            c.prune_finals_scanned += 1
            ei = i + di
            ej = j + dj
            if is_free(ei, ej) and ecfg * HW + ei * W + ej not in closed:
                return False
        return True

    def push(i, j, cfg, initial, g, cur):
        # mesh_set_parent: the parent is the current node if it is initial, else the current node's parent.
        parent = cur if cur.initial else cur.parent
        tree.push(Node(i, j, cfg, g, f32(g + heuristic(i, j, cfg, initial)), parent, initial))

    def expand(cur):
        i, j, cfg = cur.i, cur.j, cur.layer
        if not cur.initial:
            # --- direct jump (src/KC_search_params.cpp:419-474) ---
            count = 0
            unique = None
            for row in finals[cfg]:
                c.jump_finals_scanned += 1
                ecfg, di, dj = row[0], row[1], row[2]
                ei = i + di
                ej = j + dj
                if is_free(ei, ej) and ecfg * HW + ei * W + ej not in closed:
                    count += 1
                    unique = (ei, ej, row)
                if count > 1:
                    break
            if count == 0:
                return                          # dead end, no successors
            if count == 1:
                c.direct_jumps += 1
                ei, ej, (ecfg, di, dj, k, cost, pid) = unique
                p = prims[pid]
                si = ei - p.di                  # start cell of the primitive
                sj = ej - p.dj
                ok = True
                trace = p.trace
                for t in range(k, len(trace)):  # check_primitive from index k (the current cell again)
                    c.checked_cells += 1
                    c.direct_jump_cells_checked += 1
                    if not is_free(si + trace[t][0], sj + trace[t][1]):
                        ok = False
                        break
                if ok:
                    push(ei, ej, ecfg, True, f32(cur.g + cost), cur)
                return
        # --- table rows (Algorithm 2) ---
        for (di, dj, nxt, cost, nxt_initial) in succ[cfg]:
            ni = i + di
            nj = j + dj
            c.checked_cells += 1
            if not is_free(ni, nj):
                continue
            if should_prune(ni, nj, nxt):
                c.pruned_successors += 1
                continue
            push(ni, nj, nxt, nxt_initial, f32(cur.g + cost), cur)

    gi, gj = problem.goal[0], problem.goal[1]

    def is_goal(n):
        if not n.initial:
            return False
        return n.i == gi and n.j == gj and problem.is_goal_heading(heading_of[n.layer])

    s = problem.start
    start_cfg = init_cfg[problem.start_a]
    c.heuristic_calls_initial += 1
    start = Node(s[0], s[1], start_cfg, 0.0, f32(w * hL(s[0], s[1])), None, True)
    status, goal_node = astar(problem, tree, start, expand, is_goal)

    chain = []
    if goal_node is not None:
        n = goal_node
        while n is not None:      # only initial cells are on the parent chain
            chain.append((n.i, n.j, heading_of[n.layer]))
            n = n.parent
        chain.reverse()
    return make_result("mesh", problem, c, status, goal_node, chain, t0)
