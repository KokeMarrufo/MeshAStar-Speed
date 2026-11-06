"""
Phase 1 recon script (read only). It does NOT plan anything and changes no data file.

What it prints (save the output to results/phase1_primitive_stats.txt):
  1. For data/base_control_set.txt: how many primitives have a stored length shorter than the
     straight line between their start and end cell centers (this matters for heuristic admissibility).
  2. An estimate of the maximum curvature of every primitive, from its sampled trajectory points
     (heading change between neighbour samples divided by the distance between them).
  3. For the proposed speed model (speed of level v is s_v = 1 + (v - 1) * step, yaw-rate rule s * kappa <= omega_max,
     omega_max = s_1 * max kappa over the control set), the number of primitives per state (theta, v)
     for every K in {1, 2, 3, 4}. This is the LBA* branching factor b(K).
  4. From data/base_mesh_info.txt: how many configurations each start heading's bundle reaches, and
     whether bundles share any configuration. Used for the configuration count estimate for K > 1.

Usage (from project root): /usr/bin/python3 scripts/phase1_primitive_stats.py [step] > results/phase1_primitive_stats_step<step>.txt
  step: speed gap between levels, s_v = 1 + (v - 1) * step (default 1.0, so s_v = v)
Only the Python standard library is used (numpy is not installed on this Mac).
"""

import math
import sys
from collections import defaultdict

CS_FILE = "data/base_control_set.txt"
MESH_FILE = "data/base_mesh_info.txt"
NUM_HEADINGS = 16


def load_control_set(path):
    prims = []
    cur = None
    mode = None
    for line in open(path):
        line = line.rstrip("\n")
        if line.startswith("===== prim description"):
            cur = {"pts": [], "coll": []}
            continue
        if line.startswith("start heading"):
            cur["st"] = int(line.split()[-1])
        elif line.startswith("goal state"):
            p = line.split()
            cur["goal"] = (int(p[-3]), int(p[-2]), int(p[-1]))
        elif line.startswith("length is"):
            cur["L"] = float(line.split()[-1])
        elif line.startswith("prim ID"):
            cur["id"] = int(line.split()[-1])
        elif line.startswith("trajectory is"):
            mode = "pts"
        elif line.startswith("collision is"):
            mode = "coll"
        elif line.startswith("---"):
            mode = None
        elif line.startswith("prim end"):
            prims.append(cur)
        elif mode is not None:
            a, b = line.split()
            cur[mode].append((float(a), float(b)))
    return prims


def max_curvature(pts):
    heads = [math.atan2(pts[i + 1][1] - pts[i][1], pts[i + 1][0] - pts[i][0]) for i in range(len(pts) - 1)]
    steps = [math.hypot(pts[i + 1][0] - pts[i][0], pts[i + 1][1] - pts[i][1]) for i in range(len(pts) - 1)]
    best = 0.0
    for i in range(len(heads) - 1):
        d = (heads[i + 1] - heads[i] + math.pi) % (2 * math.pi) - math.pi
        best = max(best, abs(d) / ((steps[i] + steps[i + 1]) / 2))
    return best


def speed(v, step):
    # speed value of level v (v = 1..K): s_v = 1 + (v - 1) * step
    return 1.0 + (v - 1) * step


def main():
    step = float(sys.argv[1]) if len(sys.argv) > 1 else 1.0
    prims = load_control_set(CS_FILE)
    print("control set:", CS_FILE, "primitives:", len(prims))

    # 1. length vs chord
    short = []
    ratios = []
    for p in prims:
        chord = math.hypot(p["goal"][0], p["goal"][1])
        ratios.append(p["L"] / chord)
        if p["L"] < chord:
            short.append((p["L"] - chord, p["id"]))
    print("primitives with stored length < chord (straight line between cell centers):", len(short))
    print("largest shortfall (length - chord): %.4f" % min(s[0] for s in short))
    print("min length/chord ratio: %.5f" % min(ratios))

    # 2. curvature
    for p in prims:
        p["k"] = max_curvature(p["pts"])
    kmax_all = max(p["k"] for p in prims)
    print("estimated max curvature over all primitives (1/cells): %.4f" % kmax_all)

    # per heading, the sorted curvature list (only 3 heading classes are distinct up to symmetry)
    by_heading = defaultdict(list)
    for p in prims:
        by_heading[p["st"]].append(p["k"])
    counts = sorted(set(len(v) for v in by_heading.values()))
    print("primitives per start heading (2D):", counts)

    # 3. speed model: s_v = 1 + (v - 1) * step, rule s * kappa <= omega_max, omega_max = s_1 * kmax_all
    omega = 1.0 * kmax_all
    print()
    print("speed model: s_v = 1 + (v - 1) * %.2f, allowed if max(s_v, s_v') * kappa <= omega_max = %.4f" % (step, omega))
    for v in range(1, 5):
        lim = omega / speed(v, step)
        allowed = [sum(1 for k in by_heading[h] if k <= lim + 1e-12) for h in range(NUM_HEADINGS)]
        print("  level %d (s = %.2f): curvature limit %.4f, geometries allowed per heading: min %d max %d mean %.2f"
              % (v, speed(v, step), lim, min(allowed), max(allowed), sum(allowed) / NUM_HEADINGS))

    def allowed_count(h, v):
        lim = omega / speed(v, step)
        return sum(1 for k in by_heading[h] if k <= lim + 1e-12)

    print()
    print("primitives per state (theta, v) = LBA* branching factor; v' in {v-1, v, v+1} inside [1, K]")
    for K in range(1, 5):
        per_v = []
        total = 0
        for v in range(1, K + 1):
            s = 0
            for h in range(NUM_HEADINGS):
                for v2 in (v - 1, v, v + 1):
                    if 1 <= v2 <= K:
                        s += allowed_count(h, max(v, v2))
            per_v.append(s / NUM_HEADINGS)
            total += s
        n_states = NUM_HEADINGS * K
        print("  K=%d: mean per state %.2f, per speed level %s, primitives in control set %d"
              % (K, total / n_states, ["%.2f" % x for x in per_v], total))

    # 4. configurations per bundle in the 2D mesh info
    succ = defaultdict(list)
    initial_of_theta = {}
    cur = None
    mode = None
    for line in open(MESH_FILE):
        if line.startswith("control-set-start with theta:"):
            p = line.split()
            initial_of_theta[int(p[3])] = int(p[6])
        elif line.startswith("start type is:"):
            cur = int(line.split()[-1])
            mode = "succ"
            succ[cur]
        elif line.startswith("final_thetas_of_type:"):
            mode = None
        elif line.startswith("---"):
            mode = None
        elif mode == "succ":
            di, dj, nxt, pid = map(int, line.split())
            succ[cur].append((di, dj, nxt, pid))
    initial_ids = set(initial_of_theta.values())
    owner = {}
    sizes = {}
    for theta, start in sorted(initial_of_theta.items()):
        seen = {start}
        stack = [start]
        while stack:
            c = stack.pop()
            for di, dj, nxt, pid in succ[c]:
                if pid == -1 and nxt not in seen:  # stay inside the bundle (regular successors only)
                    seen.add(nxt)
                    stack.append(nxt)
        sizes[theta] = len(seen)
        for c in seen:
            owner.setdefault(c, set()).add(theta)
    shared = sum(1 for c, o in owner.items() if len(o) > 1)
    print()
    print("mesh info:", MESH_FILE, "configurations:", len(succ), "initial:", len(initial_ids))
    print("configurations per bundle (theta: count):", " ".join("%d:%d" % (t, sizes[t]) for t in sorted(sizes)))
    print("sum over bundles:", sum(sizes.values()), " configurations in more than one bundle:", shared)
    print("upper bound for K speed levels (see DESIGN.md 3.4): K * %d" % len(succ))
    for K in range(1, 5):
        print("  K=%d: at most %d configurations" % (K, K * len(succ)))


if __name__ == "__main__":
    sys.exit(main())
