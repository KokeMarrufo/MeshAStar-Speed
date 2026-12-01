# DESIGN: MeshA* with speed, states (i, j, theta, v)

Author: Student. Phase 1, 2026-11-06. Status: accepted (review_2.md). Phase 2 (primitives and mesh files) is done;
the Phase 2 changes are listed in section 12 and marked "(Phase 2)" where they appear. Phase 3 (Python prototype)
added section 13; no earlier decision was changed by it. Phase 4 (C++ port) filled the C++ column of 13 item 8 and
lists its deviations in 13 item 9.

Sources: paper = media/2412.10320v2.pdf (arXiv v2 of the AAAI-26 paper, with Appendices A to D; I read the full text,
so I did not need the ojs.aaai.org page). Code map = docs/RECON.md. AIMA = Russell and Norvig, AIMA 4th edition
(the PDF is in ../Books/, I checked the section numbers below against its table of contents and text).
Every number in this file comes from a file in results/ (named next to it).

## Summary of design decisions and changes from the default spec

| Item | Default spec | My decision | Reason |
|---|---|---|---|
| Speed values | not fixed | s_v = 1 + 0.25 (v - 1): 1.00, 1.25, 1.50, 1.75 | With s_1 = 1 the K = 1 case is bit-identical to the paper. Step 0.25 is the only step I tried where primitives per state grow with every K (section 2.2). |
| Turning limit | larger radius at higher speed | yaw-rate rule: max(s_v, s_v') x kappa_max(g) <= omega_max, omega_max = 0.5295 | Simple physics (the robot cannot turn its heading faster than omega_max). R_min grows linearly with speed. |
| Geometry | not fixed | reuse the 384 paper geometries; speed changes do not change the curve | No new curve fitting: K = 1 is exactly the paper's set. (Phase 1 also gave "numpy is missing" as a reason; since Phase 2 numpy is installed in .venv/, and the reuse decision stays because it was accepted, see 2.4.) |
| State encoding | (i, j, theta, v) | inside the code, abstract heading a = (v - 1) x 16 + theta | This is the paper's own trick (Appendix D). With K = 1, a = theta, so all IDs stay the same. |
| Goal | any speed, or fixed speed | 4th goal integer: 0 = any speed, 1..K = fixed speed | One CLI shape for both. |
| Start speed in experiments | not fixed | v = 1 for all K | Makes the instances nested across K (same task, more options as K grows). |
| Heuristic | Euclidean / v_max | same, with `--h-scale x`: x = 0.99 for the correctness tests (provably consistent), x = 1.0 (the paper's h) for the speed experiments | Stored lengths are up to 0.67% shorter than the straight line for 28 straight primitives, so only x <= 0.99333 is provably consistent. At 1.0 the cost bound is w x 1.00672 x C* for both planners, proved in section 4.1 (review_2 change 2). |
| Closed bitset | 1200 x 1200 x MAX_CONFIGS | sized from the real map and the real number of layers | Fixes the 324 MB issue (B-001) and gives a real memory number. Does not change the search order. |
| New CLI flags | `--speeds K` | also `--planner`, `--time-limit`, `--h-scale`, `--stats-out` | Needed for Professor changes #1 and #2 (per-planner time limit and memory). |

## 1. AIMA framing

### 1.1 The problem as a search problem (AIMA 3.1.1 "Search problems and solutions")
- States: s = (i, j, theta, v). (i, j) is a free grid cell, theta in {0..15} is one of the paper's 16 headings, v in {1..K} is the speed level. The state space is finite: H x W x 16 x K states.
- Initial state: given by the user, (i_s, j_s, theta_s, v_s).
- Actions(s): every primitive of the 4D control set that starts at heading theta with speed v. A primitive p has a geometry (end shift (di, dj), end heading theta', collision trace, length L) and an end speed v' with |v' - v| <= 1.
- Transition model: Result((i, j, theta, v), p) = (i + di, j + dj, theta', v'). The action is only usable if every cell of the collision trace (shifted to (i, j)) is free and inside the map.
- Action cost: travel time c(p) = L / avg_speed = 2 L / (s_v + s_v') (section 2.3). Always > 0 (the shortest primitive has L = 1.0).
- Goal test: (i, j, theta) equals the goal cell and heading. Speed: any (default), or equal to a fixed goal speed.
- Solution: a sequence of primitives; its cost is the sum of travel times. We want the least-cost one.

### 1.2 A*, optimality, completeness (AIMA 3.5.2 "A* search", 3.3.3 "Redundant paths", 3.3.4 "Measuring problem-solving performance")
- A* is best-first search with f(n) = g(n) + h(n), where g is the cost so far and h estimates the cost to the goal.
- Admissible h: never overestimates the true cost to a goal. Consistent h: h(n) <= c(n, a, n') + h(n') for every edge (AIMA 3.5.2, the triangle inequality, Figure 3.19). Every consistent h is admissible.
- What each buys (AIMA 3.5.2): with admissible h, A* is cost-optimal. With consistent h, in addition, the first time a state is expanded its g is already optimal, so a graph search that never reopens a closed state is still optimal. Our code is exactly that kind of graph search: it keeps a CLOSED bitset and throws away duplicates without reopening (src/KC_searching.cpp:263-289). So for our code consistency is the property we really need.
- Completeness: AIMA 3.5.2 says A* is complete when all action costs are > epsilon > 0 and the state space has a solution or is finite. Both hold (finite grid, finite headings and speeds, min cost > 0). If there is no solution, A* empties OPEN and reports failure; we saw this in Phase 0 (3 unsolved instances search the whole reachable region, STATUS.md B-004 note).

### 1.3 The heuristic h(s) = d(s) / s_max is admissible and consistent
Let d(s) = Euclidean distance between the centre of cell (i, j) and the centre of the goal cell, and s_max = s_K, the speed of the highest level.

Fact A (time is at least length over top speed). For a primitive from speed v to v', avg = (s_v + s_v') / 2 <= s_K, because both speeds are <= s_K. So c(p) = L / avg >= L / s_K.

Fact B (an arc is at least as long as its chord). L >= |shift|, where |shift| = sqrt(di^2 + dj^2) is the straight line from start cell centre to end cell centre. For a real curve this is always true. For the stored numbers only the weaker form L >= rho x |shift| with rho = 0.99333 is true (section 1.4). So the clean proof below is for h_rho = rho x d / s_K; section 1.4 says exactly what this means for the h the code uses.

Consistency of h_rho = rho x d / s_K (rho <= 0.99333). Take any edge s -> s' with primitive p. By the triangle inequality on the plane, d(s) <= |shift| + d(s'). So
  h_rho(s) = rho d(s) / s_K <= rho |shift| / s_K + rho d(s') / s_K <= L / s_K + h_rho(s') <= c(p) + h_rho(s').
The second step uses Fact B in the weak form (rho |shift| <= L), the third uses Fact A. If the stored lengths were exact (rho = 1) the same lines prove it for d / s_K itself. This is exactly the AIMA consistency condition. At a goal state d = 0, so h = 0 there.

Admissibility follows (every consistent h with h(goal) = 0 is admissible), or directly: summing Facts A and B along any path and using the triangle inequality, the path cost is >= (sum of chords) / s_K >= d(start) / s_K.

With K = 1, s_K = 1, so h = d / s_K (scale 1.0) is exactly the paper's Euclidean heuristic.

Note: the speed part of the heuristic is weak on purpose. It assumes the robot drives at top speed all the time. A tighter admissible heuristic that knows the current speed is a Phase 6 idea (section 10.3), not part of the base design.

### 1.4 The stored lengths, and my decision on the heuristic scale (B-006 (3))
results/phase1_primitive_stats_step0.25.txt: 28 of the 384 base primitives have a stored length shorter than their chord, by at most 0.0097 cells; the smallest ratio length / chord is rho = 0.99333. Cause: the Newton fit stops at a tolerance of 0.01 (tools/Generating control set/trajectory_optimization.py:69). The Tester found (tests/test_phase1_design.py) that all 28 are straight lines (curvature 0), so the turning rule allows them at every speed. With h = d / s_K, Fact A and Fact B together fail only when both are tight, which is the copy with v = v' = K (average speed equals s_K). So exactly 28 edges per K break the unscaled proof, the top-speed copies. Every other edge has enough slack.

What this means, precisely:
- With h-scale x <= 0.99333 (code: h = x x d / s_K), h is consistent (section 1.3). Then A* and MeshA* are both provably optimal, and by Theorem 4 they return the same cost (section 5).
- With h-scale 1.0 (the paper's heuristic): for LBA*, h = (1 / rho) x h_rho with h_rho consistent, so LBA* is weighted A* with weight 1 / rho = 1.00672 on a consistent heuristic, and the no-reopening bound gives cost <= 1.00672 x C*. For MeshA* this short argument does NOT work (review_2, spec change 8): h_M is not (1 / rho) x a consistent heuristic, because the primitive cost c0 inside h_M is not scaled, and h_M can drop on a zero-cost edge from an initial cell to a non-initial cell (a top-speed straight copy pointing at the goal: d(u) / s_K > c_p + d(end) / s_K). A different proof that does not need h_M to be consistent is in section 4.1; it gives the same bound, cost <= 1.00672 x C*, for MeshA* too. Equal costs for LBA* and MeshA* are expected (Phase 0: 30/30 solved instances) but not proved at scale 1.0; T7 measures the worst ratio.
- Theorem 4 itself (equal optimal costs of the two graphs) does not depend on h at all.

Decision: two settings, each used for what it can support.
1. Correctness claims (RQ1, test T7) use h-scale 0.99. This is the setting where "MeshA* returns the optimal cost, same as LBA*" is a theorem. Every T7 instance is also run at 1.0 and at 0 (Dijkstra, AIMA 3.4.2).
2. Speed experiments (RQ2, RQ3, Phase 5) keep h-scale 1.0 as the default, because (a) it is the paper's heuristic, so our K = 1 numbers can be compared with the paper and with results/baseline_2d.csv (Level A and B of section 8 need bit-identical h), and (b) both planners get the same small relaxation, so the comparison is fair. The report will state the 1.00672 x C* bound (section 4.1) for these runs; how RQ1 is reported at h-scale 1.0 is pre-registered in 7.5. (Phase 3: the earlier text said "expected 0" non-optimal runs; a real counterexample exists, results/phase3_hscale_case.txt.)
What 0.99 would cost if made the default: a 1% weaker heuristic means somewhat more expansions for both planners, and it breaks the K = 1 identity with the 2D baseline. Phase 5 will measure the expansion difference on the T7 instances (both settings are run there anyway), so this cost is a measured number, not a guess.
Rejected alternative: correcting the 28 straight lengths to the exact chord (for a straight line the true length is known). This would fix the data, but it changes the paper's control set and so all 2D numbers; it can be an extra Phase 6 check.

### 1.5 Weighted A* (AIMA 3.5.4 "Satisficing search: Inadmissible heuristics and weighted A*")
- Weighted A* uses f = g + w x h with w > 1. AIMA 3.5.4: if the optimal cost is C*, the solution costs between C* and w x C*. It expands fewer nodes because it trusts h more ("somewhat-greedy search").
- What the code does: it never reopens. A popped node whose state is already closed is thrown away (src/KC_searching.cpp:263-289), and successors whose state is closed are not even pushed (LBA*: src/KC_search_params.cpp:132; MeshA*: mesh_should_prune, :278). So a state keeps the g of its first expansion.
- Without reopening, admissibility alone is not enough for the w x C* bound: a state could be closed with a bad g and never fixed. The bound does hold when h is consistent (the paper cites Chen and Sturtevant 2021, who give the exact conditions for best-first search without reopening). Correct statement for us: with a consistent h and weight w >= 1, cost <= w x C*.
- LBA*: h_rho is consistent (1.3), so with h-scale x <= rho the bound is w x C*. With h-scale 1.0, f = g + w x (1 / rho) x h_rho, so the bound is (w / rho) x C* = 1.00672 w x C*.
- MeshA* at w > 1 is weighted A* on the mesh graph with the Definition 7 heuristic h_M, f = g + w x h_M (src/KC_search_params.cpp:566-568). At h-scale <= rho, h_M is consistent (section 4), but the code's h also has the dynamic rules, so I do not rely on the textbook bound. Section 4.1 proves directly, with the dynamic rules included: cost <= w x max(1, x / rho) x C*, that is w x C* at h-scale x <= rho and 1.00672 w x C* at h-scale 1.0. The same proof covers LBA* (it is the special case with no corridor cells). See section 11 for why the two planners still return different costs.

### 1.6 Branching factor (AIMA 3.3.4; effective branching factor in AIMA 3.6.1)
The branching factor b of LBA* is the number of primitives per state. From results/phase1_primitive_stats_step0.25.txt (mean over all 16 x K states (theta, v), before collision checks):

| K | mean primitives per state b(K) | per speed level (v = 1, 2, 3, 4) | primitives in the control set |
|---|---|---|---|
| 1 | 24.00 | 24.00 | 384 |
| 2 | 44.25 | 45.50, 43.00 | 1416 |
| 3 | 50.00 | 45.50, 63.50, 41.00 | 2400 |
| 4 | 51.75 | 45.50, 63.50, 60.00, 38.00 | 3312 |

(Level 1 has 45.5 and not 72 because speed 1 can only stay or go up, and going up to speed 1.25 removes the sharpest geometries.)
LBA* pays for every primitive at every expansion (it checks every trace). MeshA* expands cells: each extended cell has at most 8 regular successors plus the initial successors of primitives that end there, and primitives that share cells are checked once. So the question of RQ2 is how the runtime ratio changes as b(K) grows from 24 to 51.75. The jump is big from K = 1 to 2 and small after that; I write this down now so that a flat curve for K = 3 to 4 is not a surprise.

### 1.7 Link to planning (AIMA 11 "Automated Planning", 26.5 "Planning and Control")
- This is a motion planning problem (AIMA 26.5.2) solved by search over a discretised configuration space (AIMA 26.5.1). The (i, j, theta, v) lattice is the discretisation; the primitives are the actions.
- MeshA* is a different problem formulation of the same problem (AIMA 3.1.2 "Formulating problems": an abstraction is valid if every abstract solution can be expanded into a real one; Theorem 3 and Algorithm 3 are exactly that check for the mesh graph). It changes the search graph, not the search algorithm (paper, section "On The Efficiency Of MeshA*": "MeshA* is not a new search algorithm, but the standard A* applied to a novel search space").
- As in classical planning (AIMA 11.2.1 "Forward state-space search for planning", 11.3 "Heuristics for planning"), the work is a forward state-space search guided by a heuristic, and adding a state variable (speed) multiplies the state space by K. The mesh graph precomputation (numbering, transition table) is like compiling the action model once before planning.

### 1.8 h as a relaxed-problem heuristic (AIMA 3.6.2) and the effective branching factor b* (AIMA 3.6.1)
- Relaxed problem: drop the obstacles, the turning limits, the 16 headings and the speed rules, and let the robot fly in a straight line at the top speed s_K. The exact cost of that easier problem is d / s_K, which is our h. AIMA 3.6.2: the optimal cost of a relaxed problem is an admissible heuristic for the real one (the real problem has fewer moves), and it is consistent because it is an exact cost in the relaxed problem. (Our 1.4 caveat is only about stored numbers, not about this idea.)
- Weakening with K: every instance starts at speed 1, but h assumes 1.75 at K = 4, so h is 1 / 1.75 = 0.571 of the K = 1 heuristic (about 43% weaker) for both planners. AIMA 3.6.1: a less accurate h gives a larger effective branching factor and more expansions. This effect is separated from the branching effect by the control run in section 7.7.
- Effective branching factor b* (AIMA 3.6.1): if a search generates N nodes and the solution has depth d, b* is the number that solves N + 1 = 1 + b* + (b*)^2 + ... + (b*)^d. I compute it by bisection on [1, N] to 1e-6. For each solved run: LBA*: N = generated (pushed) nodes, d = number of primitives in the solution. MeshA*: two values, b*_cell with N = generated extended cells and d = number of extended cells on the path, and b*_prim with the same N and d = number of primitives (the second one is comparable with LBA*). This needs a new counter, generated_nodes, in `--stats-out`.

## 2. Exact speed model

### 2.1 Speed levels
s_v = 1 + 0.25 (v - 1) cells per time unit, v = 1..K. So s = 1.00, 1.25, 1.50, 1.75. For a given K only levels 1..K exist; so the K = 2 model is a sub-model of K = 4, and the results across K are comparable.

### 2.2 Turning limit per speed (yaw-rate rule)
- For each 2D geometry g let kappa_max(g) be its largest curvature (1 / turning radius). The file has no curvature, so scripts/phase1_primitive_stats.py estimates it from the sampled trajectory points (heading change between neighbour samples divided by their distance). Estimated values go from 0 (straight lines) to 0.5295 (results/phase1_primitive_stats_step0.25.txt).
- Rule: a primitive from speed v to speed v' may use geometry g only if max(s_v, s_v') x kappa_max(g) <= omega_max, with omega_max = s_1 x (largest kappa_max) = 0.5295. In words: speed times curvature is the yaw rate (how fast the heading turns), and the robot has a top yaw rate. Using the larger of the two speeds is the safe choice, because we do not track exactly where on the curve the speed changes.
- So the minimum turning radius is R_min(v) = s_v / omega_max: it grows with speed, as the spec asks. At speed 1 every geometry is allowed, so K = 1 gives back all 24 primitives per heading.
- Allowed geometries per heading (results/phase1_primitive_stats_step0.25.txt): speed 1: 24; speed 1.25: 21 to 22; speed 1.50: 20 to 21; speed 1.75: 18 to 20.
- Why step 0.25. I ran the same script with s_v = v (step 1.0) and step 0.5 (results/phase1_primitive_stats_step1.0.txt, ..._step0.5.txt). Mean primitives per state for K = 1..4: step 1.0: 24, 36.75, 35.00, 30.00; step 0.5: 24, 42.75, 45.00, 43.88; step 0.25: 24, 44.25, 50.00, 51.75. With big steps the top speed allows almost only straight lines (speed 4 under step 1.0 keeps 4 to 8 of 24), so the number of primitives per state goes down again, which would make RQ2 meaningless. I did not try a lateral-acceleration rule (speed squared times curvature), because it cuts turning even faster than step 1.0; it can be a Phase 6 variant.
- Honest note (review_2, spec change 3): I chose the step by looking at b(K), which is part of the outcome I study. That is a researcher degree of freedom. To check that the RQ2 result does not depend on it, Phase 5 runs step 0.5 as a sensitivity check on AR0304SR (all K, w in {1, 2}, N = 100, same seeds). Step 1.0 is not rerun because at speed 4 it leaves only 4 to 8 geometries.
- Threat to validity (review_2, spec change 2): with reused geometries the speed dimension is "same curves, different cost, sharp curves removed at high speed". Most of the growth of b(K) is speed copies of identical traces; distinct geometries per state stay between 18 and 24. This is the case where MeshA* is strongest and upstream LBA* is weakest. The report will have a threat-to-validity paragraph saying this, and the LBA*-strong baseline (section 7.6) is the main answer to it.
- The rule depends only on |curvature|, which does not change under the 90 degree rotations and mirror copies used to build the set, so the 16 headings stay symmetric.

### 2.3 Average speed and cost
- Inside a primitive the speed changes linearly in time from s_v to s_v' (constant acceleration). Then the distance is average speed times time, with average speed = (s_v + s_v') / 2. So the travel time is c = L / ((s_v + s_v') / 2) = 2 L / (s_v + s_v'). For v = v' this is simply L / s_v.
- K = 1 gives exactly the paper's length cost, not just a scaled one: s_1 = 1, so c = 2 L / 2. In floating point, 2 L is exact (multiplying by 2 only changes the exponent) and dividing by 2.0 is exact, so c == L bit for bit. Also h = d / 1.0 == d. That is why I fixed s_1 = 1. With another s_1 all costs would be multiplied by 1 / s_1; the best path would not change, but rounding could change ties and so the counters.
- Simplification (risk R11): a speed change is allowed on every primitive, also the 1-cell ones, so the implied acceleration (s_v'^2 - s_v^2) / (2 L) is largest on short primitives. I keep the default spec here; a "no speed change on primitives shorter than X" rule is used as one sweep in section 7.7, and the report will name this simplification (review_2, spec change 4).

### 2.4 How primitives are generated (Phase 2)
- Input: data/base_control_set.txt, which is the output of tools/Generating control set (Newton fit of cubic curvature spirals, file format of create_prims_file.py). I reuse these 384 geometries as they are. I do not rerun the Newton fit: reusing the exact geometries makes K = 1 identical to the paper, and this is the accepted design (review_2 spec change 2). (Phase 2: numpy and scipy are now installed in a project venv, .venv/, so the fit could be rerun; I keep the reuse decision because it was accepted with conditions and nothing in Phase 2 argued against it.)
- Tool (Phase 2): `tools/Speed primitives/` (next to the upstream tool folders, because it is a data-generation tool like them): speed_model.py (the rules of 2.1 to 2.5 in one place; kappa_max is imported from scripts/phase1_primitive_stats.py so the numbers are the Phase 1 numbers), make_speed_control_set.py (one control set), number_configurations.py (section 3.2), build_all.py (all files of section 12). All of them use only the standard library.
- For each geometry g (start theta, shift (di, dj), end theta', trace, L) and each speed pair (v, v') with v, v' in 1..K and |v - v'| <= 1 that passes the turning rule, write one 4D primitive: start abstract heading a = (v - 1) x 16 + theta, goal (di, dj, a' = (v' - 1) x 16 + theta'), same length, same trajectory points, same collision trace, plus new lines `start speed: v`, `goal speed: v'`, `cost is: c`.
- Print format of `cost is:` (B-007 (1)): Python `repr(float)` (the shortest text that reads back to exactly the same double, up to 17 significant digits). The existing `length is:` lines are written the same way (f-string of a float, create_prims_file.py:66), and for K = 1 c == L as doubles, so the two lines have identical text. (Phase 2: replaced by 2.6. A K = 1 file has no `cost is:` line, so there is no text to compare for K = 1.) Test T4 checks that `float(text) == 2 L / (s_v + s_v')` for every primitive.
- The C++ loader ignores lines it does not know (src/KC_structs.cpp:99-167 only matches known prefixes), so the extra lines do not break the old parser. I will add a first line `speed levels: K` and check it against `--speeds`. The exact format is in 2.6 (Phase 2).

### 2.5 Primitive IDs
id_4D = id_2D + 1000 x p, where p is the index of the speed pair: p = 3 (v - 1) + d, with d = 0 if v' = v, 1 if v' = v + 1, 2 if v' = v - 1. The 2D IDs are 384..767 (< 1000), so IDs never collide, and for K = 1 (only (1, 1), p = 0) every ID is unchanged. Largest ID < 12 x 1000, so MAX_PRIM_ID becomes 12000. (Phase 2: the largest generated ID is 11767 at K = 4, results/phase2_counts_vs_phase1.txt.)

### 2.6 Control set file format for K >= 2 (Phase 2)
Same blocks as the upstream format (RECON.md section 2), with 4 header lines at the top and 3 new lines per block. Every other line (length, turning, heading change, trajectory, collision trace) is copied byte for byte from data/base_control_set.txt.
```
speed levels: 4                         K
speed values: 1.0 1.25 1.5 1.75         s_1 .. s_K (Python repr), the C++ heuristic needs s_K
turning rule omega max: 0.5295307592268444   omega used by the turning rule (provenance, checked by the validator)
speed change min length: 0.0            Sweep B parameter: v' != v only if L >= this (0.0 = all)
===== prim description: =====
start heading (number): <a>             abstract heading a = (v - 1) x 16 + theta
start speed: <v>                        NEW, 1..K (redundant with a, used for checks)
goal state (i, j, heading num): <di> <dj> <a'>
goal speed: <v'>                        NEW, 1..K
length is: <L>                          unchanged: the arc length
cost is: <c>                            NEW, travel time 2 L / (s_v + s_v'), Python repr
turning on: ...                         unchanged
total heading change: ...               unchanged
prim ID is: <id_4D>                     section 2.5
trajectory is: ... --- collision is: ... --- prim end   unchanged
```
Order of blocks: for v = 1..K, for each base primitive in file order, for v' = v, v + 1, v - 1. The new prefixes do not start with any prefix the C++ loader or tools/common/KC_structs.py looks for, so both old parsers still read these files (they just ignore the new lines).

Decision change (Phase 2): a K = 1 file has NO header and NO new lines. Reason: then the generated K = 1 control set is byte-identical to data/base_control_set.txt (the hard check of this phase). Reader rule (Phase 2, made precise for B-009). It is decided once per FILE, never per block:
  - File without header (no `speed levels:` line before the first block): a K = 1 file. No block may contain `start speed:`, `goal speed:` or `cost is:`, and every heading must be in 0..15. The reader then uses v = v' = 1 and cost = length for every primitive.
  - File with header: all four header lines are required, and every block must contain all three new lines (`start speed:`, `goal speed:`, `cost is:`), with start speed = a / 16 + 1 and goal speed = a' / 16 + 1.
  - Anything else (a header file with a missing line in one block, or a no-header file with one new line) is an error: the reader stops with a message. There is no default inside a header file, so a lost `cost is:` line can never silently become cost = length.
  - A header with `speed levels: 1` is allowed (build_all.py makes none, but make_speed_control_set.py writes one for K = 1 with omega factor < 1). It is read with the header rule (all three new lines in every block) and must give the same values as the no-header case: v = v' = 1 and cost == length.
  The C++ loader needs the no-header case anyway for the 2D files (Level B (a), section 8).
Reader contract for Phase 3 (Python) and Phase 4 (C++) (review_3 required change 4):
  1. `--speeds K` must equal the header's `speed levels`; a file without header is accepted only with K = 1. Without `--speeds` (2D mode) the control set must have no header, so the 2D path stays upstream.
  2. `speed values` must have K numbers; the reader uses them (s_K for the heuristic) and checks them against 1 + (v - 1) x step only in the validator.
  3. Mesh info: exactly 16 K initial configurations (sections 1 and 2), every next ID < number of configurations, every prim_id in a transition row is a primitive of the control set.
  4. Sizes are read from the files, not assumed: the number of configurations (largest set 3512, Sweep A x 1.5) and the largest primitive ID (11767; MAX_PRIM_ID 12000) are checked right after loading, with a clear error if a fixed-size array would be too small.
  5. Every violation stops the program with a message and a non-zero exit code. Nothing falls back to a default.
  Reject test (new T19, for the Tester to write against the Phase 3 reader, and again for the C++ loader in Phase 4): (a) a K = 2 file with one `cost is:` line removed; (b) a base file with one `goal speed:` line added; (c) a K = 2 file read with `--speeds 3`; (d) a header file read without `--speeds`; (e) a mesh file with one initial configuration line removed. Each must be rejected with a non-zero exit. number_configurations.py already rejects (a) and (b).
  Readers that follow this rule now: tools/Speed primitives/number_configurations.py and scripts/phase2_validate.py (check C0); the Phase 3 and Phase 4 readers must follow it too. Effect on T4: the old check "for K = 1 the `cost is:` text equals the `length is:` text" becomes "the K = 1 file has no `cost is:` line and 2 L / (1 + 1) == L for every primitive" (scripts/phase2_validate.py check C7).

## 3. Extended cell and configuration in 4D

### 3.1 Definitions (paper Definitions 1 to 5 with theta replaced by (theta, v))
- Configuration Psi: a set of pairs (p, k), p a 4D primitive, k a step index along its collision trace, all with the same k (paper, "The Search Space").
- Extended cell u = (i, j, Psi) (Definition 1). Its projection is still the 2D cell (i, j). Collision traces are still lists of 2D cells. Nothing about cells or collision checks changes.
- Initial configuration (Definition 2), now keyed by (theta, v): Psi_(theta, v) = {(p, 1) : p starts at heading theta with speed v}. In code it is keyed by the abstract heading a.
- Initial successor (Definition 3): when a primitive p in Psi takes its last step, the successor is the initial cell Psi_(theta', v') of p's end heading and end speed. Regular successor (Definition 4) and transition cost (Definition 5, now travel time) are unchanged.
- What is new in practice: copies. Geometry g started at (theta, v) can appear up to 3 times in a bundle, once per end speed v'. The copies have the same trace, so they always step to the same cell and stay in the same configuration. Only at the last step do they split into up to 3 initial successors at the same cell, with different end speeds and different costs. MeshA* checks their shared cells once; LBA* checks each copy's trace separately. The upstream README (section "Effective Branching Factor") says the same in general: primitives that share a collision trace are one "indistinguishable group" for MeshA*, so their number does not change MeshA*'s work along the trace. This is the main reason I expect the speedup to grow with K.

### 3.2 Mesh info file and numbering
- File format unchanged (RECON.md section 2). The "theta" fields now hold abstract headings: section 1 and 2 have 16 x K lines, and ft in the Finals lines is the end abstract heading a'.
- Numbering = Algorithm 4 with the loop over all 16 x K abstract headings (paper Theorem 5 still says every reachable configuration gets a number, its proof only uses regularity).
- Transition table: same rows (di, dj, next, prim). A cell where copies end gets up to 3 rows with the same (di, dj), different next (Psi_(theta', v')) and different prim IDs.
- Phase 2 tool: a standard-library-only copy of tools/Numbering configurations/run.py (numpy was missing in Phase 1), with sys.setrecursionlimit raised (the DFS also walks into initial successors, so it can go deep). Its first test: on data/base_control_set.txt it must reproduce data/base_mesh_info.txt.
- Result (Phase 2): `tools/Speed primitives/number_configurations.py` reproduces data/base_mesh_info.txt AND data/add_mesh_info.txt byte for byte (cmp), with /usr/bin/python3 and with .venv/bin/python. Why it can be byte-identical: the file order depends on the iteration order of Python sets of (primitive, k) pairs. My Primitive class has the same __eq__ and the same __hash__ as tools/common/KC_structs.py (a hash of 6 integers). Python's hash of integers and tuples of integers is fixed (it does not use PYTHONHASHSEED, which only changes str and bytes hashes), so with the same insertion order the sets iterate in the same order. Checked: rerunning with PYTHONHASHSEED = 0 and 12345 gives the same bytes for K = 1 and K = 4 (results/phase2_validate.txt, M4). I also ran the unchanged upstream run.py with the venv: it reproduces both upstream files (results/phase2_upstream_runpy_check.txt). The largest DFS depth is 293 for K = 4 and 507 and 524 for the two Sweep B sets (results/phase2_build.log), far below the limit of 20000.
- A 4D file uses 16 K abstract headings in sections 1 and 2; ft in Finals is the end abstract heading a'.

### 3.3 Expected configuration counts per K
Fact (results/phase1_primitive_stats_step0.25.txt): in 2D every non-initial configuration belongs to exactly one start heading's bundle; bundle sizes are 52, 45, 78 (by heading class); total 880.
Claim: for every K, the number of 4D configurations is at most 880 x K.
Reason: fix a 4D bundle (theta, v). Walk any sequence of steps from its initial cell, and walk the same steps in the 2D bundle theta. The 4D configuration you reach is "the 2D configuration you reach, keeping only geometries allowed at speed v, each with its 1 to 3 copies". So it is a function of the 2D configuration. Different 4D configurations come from different 2D ones, so the bundle has at most as many configurations as the 2D bundle theta. There are K bundles per theta, so at most K x 880 in total (K = 4: at most 3520). The real number will be smaller at higher speeds (fewer geometries). Real counts come in Phase 2 from the numbering script.
Consequence: MAX_CONFIGS = 1800 is too small for K >= 3. The plan is to size arrays from the file instead (RECON.md section 6, rows 1 and 2).

Real counts (Phase 2, results/phase2_counts.csv and results/phase2_counts_vs_phase1.txt):

| K | configurations (real) | bound 880 K | real / bound | per speed level v = 1..K | transition rows | Finals rows | largest Finals list |
|---|---|---|---|---|---|---|---|
| 1 | 880 | 880 | 1.0000 | 880 | 1248 | 2864 | 24 |
| 2 | 1728 | 1760 | 0.9818 | 880, 848 | 3112 | 10968 | 45 |
| 3 | 2568 | 2640 | 0.9727 | 880, 848, 840 | 4920 | 18928 | 63 |
| 4 | 3384 | 3520 | 0.9614 | 880, 848, 840, 816 | 6632 | 26360 | 63 |

What I got right and where I was wrong:
- The bound holds, every 4D bundle (theta, v) is no larger than the 2D bundle of theta, and no configuration is shared by two bundles (checked for all 11 sets).
- Primitive counts and primitives per state are exactly the Phase 1 numbers (384, 1416, 2400, 3312; 24.00, 44.25, 50.00, 51.75).
- I said "the real number will be smaller at higher speeds". True, but much less than I implied: the real count is 96% to 98% of the bound. Removing 2 to 4 sharp geometries per heading only removes a few small branches of each bundle tree. So the Phase 1 memory estimates (results/phase1_memory_estimate.txt, made with the bound) were only 4% too high at K = 4 (Labyrinth bitset: 332,660,736 real vs 346,030,080 bound bytes).
- Speed level 1 has the full 880 in all main sets (omega factor 1.0): from speed 1, the v' = 1 copies keep every geometry, and a configuration only depends on which geometries are in it (the copies travel together).
- I did not predict the Finals growth. Configurations grow 3.85 times from K = 1 to 4 (880 to 3384), but Finals rows grow 9.2 times (2864 to 26360) and the largest Finals list goes from 24 to 63 entries, because every speed copy is its own Finals entry. Finals is what the MeshA* heuristic loops over at every non-initial cell (section 4), so this is a real cost for MeshA* that grows faster than the configuration count. This makes the Phase 6 idea "group copies in Finals by end cell" (10.3) more important.
- Copies do not add configurations: Sweep B (fewer copies, same geometries) has exactly the same 3384 configurations as the main K = 4 set; only transition rows and Finals rows change.

## 4. The MeshA* heuristic in 4D (Definition 7)
- Initial cell u = (i, j, Psi_(theta, v)): h(u) = h_LBA(i, j, theta, v) = d(i, j) / s_K.
- Non-initial cell u: h(u) = min over (u0, c0) in Finals(u) of [h(u0) + c0] (Definitions 6 and 7). u0 is the initial cell where the primitive ends, c0 is its travel time. For copies of one geometry, h(u0) is the same (the heuristic does not depend on speed) and c0 differs, so the min picks the copy with the highest average speed.
- Consistency of h (my proof, it is short; the paper only states it):
  1. Initial u to non-initial successor u' (cost 0): every (u0, c0) in Finals(u') is a primitive that starts at u, so by consistency of h_LBA on that lattice edge, h(u) <= c0 + h(u0). Take the min: h(u) <= h(u').
  2. Non-initial u to non-initial u' (cost 0): Finals(u') is a subset of Finals(u) (u' keeps only some of u's primitives, with the same end cells). A min over a subset is >= the min over the whole set: h(u) <= h(u').
  3. Non-initial u to initial u' with primitive p (cost c_p): (u', c_p) is in Finals(u), so h(u) <= c_p + h(u').
  4. Initial u to initial u' (cost c_p). This happens for primitives with only 2 trace cells, for example primitive 388 (the row `0 1 0 388` of config 0 in data/base_mesh_info.txt: config 0 -> config 0, cost 1.0). Both ends are initial, so h = h_LBA at both, and this is just a lattice edge: h(u) <= c_p + h(u') by section 1.3.
  So h(u) <= cost(u, u') + h(u') on every edge, provided h_LBA is consistent (h-scale <= rho, section 1.4). Nothing here depends on 2D, so it holds in 4D.
- The heuristic the code really uses is not the static h above (B-006 (2)). Three code rules depend on CLOSED, which grows during the search:
  (R-a) in h, an end cell that is blocked or already closed gets distance 1e9 (src/KC_search_params.cpp:550-555), so that endpoint is effectively left out of the min;
  (R-b) mesh_should_prune drops a non-initial cell when all its endpoints are blocked or closed (:262-304);
  (R-c) the direct jump (:419-474): if exactly one endpoint is still valid, the code goes straight to it with the full primitive cost.
  So h of a cell can only grow over time, and f values already stored in OPEN can be older (smaller) than the current h. Also h_M can drop on a zero-cost edge at h-scale 1.0 (section 1.4). So I do not use "h_M is consistent". Section 4.1 gives a proof that needs only (i) consistency of the scaled lattice heuristic h_rho and (ii) what the code really does.

### 4.1 Bounded-cost theorem for the code (invariant proof; replaces the old "Key fact K", review_2 change 2)

Notation. x = h-scale, rho = 0.99333, lambda = x / rho, w >= 1 = weight, W = w x max(1, lambda). The lattice heuristic used by the code is h_L = lambda x h_rho, where h_rho = rho x d / s_K is consistent (section 1.3). For an initial cell the code's h is exactly h_L (no dynamic rule touches initial cells, src/KC_search_params.cpp:521-523). For a non-initial cell n the code's h is h_dyn(n) = min over the endpoints e of n that were free and not closed when n was generated, of [c_e + h_L(e)], where c_e is the FULL cost of that primitive (:545). Stored f = g + w x h. g*(y) = optimal cost to state y.

Two facts about the code that the proof uses:
- F1 (corridor g). Every non-initial node gets g = g of the initial node whose expansion started its bundle (all moves inside a primitive cost 0, and the direct jump adds the full primitive cost only when it lands on the end cell). An initial state is expanded at most once (duplicates are dropped at pop, src/KC_searching.cpp:263-289). So every non-initial node of a bundle that starts at an expanded initial cell b has g = g(b).
  Missing step, added after review_3: a non-initial extended cell u = (i, j, Psi) has exactly ONE possible start cell. Take any pair (p, k) in Psi (k >= 1). Primitive p is at step k of its trace, so its start cell is (i, j) minus the k-th trace offset of p, and its start heading is the start heading of p. All pairs in Psi lead to the same start state, because a configuration only holds primitives of one bundle (Phase 2 checked this on every file: no configuration is in two bundles, results/phase2_counts.csv column configs_in_more_than_one_bundle = 0). So u can only be pushed during the corridor walk of that one start state b, and b is expanded at most once, so every copy of u ever pushed has g = g(b). Why it matters: if two initial cells b1 and b2 could reach the same u, u could be pushed first from b2 with a larger g, be closed with that g, and the witness bound g(n) <= W g*(b1) would then be false.
- F2 (on-path successor survives). Let P be a collision-free path and b -> b' one primitive of P (b, b' initial cells), with corridor cells m_1 .. m_k. If b is closed and b' is not closed, then OPEN contains a node of this segment, namely either m_(t+1) with g = g(b) and with b' among its counted endpoints (t as chosen below), or b' itself with g = g(b) + c_p. Reason: take the last closed node m_t on the segment (m_0 = b). When it was expanded, the code pushed m_(t+1) unless (1) the cell is blocked (no, P is collision-free), (2) mesh_should_prune said so (no: m_(t+1) is not closed, and its endpoint b' is free and was not closed then, because CLOSED only grows), or (3) the direct jump fired; then the unique valid endpoint is b' (b' is valid) and b' was pushed with g = g(b) + c_p. A pushed node leaves OPEN only by being popped, and then its state would be closed, which contradicts the choice of t. And at the generation time of m_(t+1), b' was free and not closed, so b' is inside the min of h_dyn(m_(t+1)).

Invariant (I). At every pop, for every initial state y that is not yet closed and every optimal path P to y, OPEN contains a node n on P (a witness) with stored f(n) <= W x g*(y) + w x h_L(y), PROVIDED every initial cell closed so far satisfies g <= W x g*.
Claim (C). Every initial cell x, when it is popped and closed, has g(x) <= W x g*(x).

Proof by induction on the number of pops.
- Base case. The first pop is the start s, and OPEN = {s}. No cell is closed yet, so "the last closed initial cell on P" does not exist and part 1 below cannot be used; (I) is shown directly. For any initial y and optimal path P from s to y, the witness is n = s (it is on P): f(s) = 0 + w h_L(s) = w lambda h_rho(s) <= w lambda (cost_P(s -> y) + h_rho(y)) <= W g*(y) + w h_L(y), using consistency of h_rho along P and W >= w lambda. So (I) holds at the first pop. (C) holds for s because g(s) = 0 = g*(s).
- Step, part 1 (witness exists). Assume (C) for all initial cells closed before this pop. Take a not-closed initial y and an optimal path P to y. Let b be the last closed initial cell on P (the start is closed) and b' the next initial cell on P (not closed, since b was the last). By F2 there is a witness n in OPEN on the segment b -> b'.
  Case n = m_(t+1) (corridor cell): g(n) = g(b) <= W g*(b) (F1 and (C)). Its stored h is h_dyn(n) <= c_p + h_L(b') (b' is in the min, by F2; this covers the 1e9 rule and pruning, because they only remove endpoints that are blocked or already closed, and b' is neither). Consistency of h_rho along the lattice edges of P from b' to y gives h_rho(b') <= cost_P(b' -> y) + h_rho(y). So
  f(n) <= W g*(b) + w c_p + w lambda cost_P(b' -> y) + w lambda h_rho(y) <= W (g*(b) + c_p + cost_P(b' -> y)) + w h_L(y) = W g*(y) + w h_L(y),
  using W >= w (for the c_p term) and W >= w lambda (for the rest), and g*(y) = g*(b) + c_p + cost_P(b' -> y) because P is optimal.
  Case n = b' (pushed by the direct jump, or a 2-cell primitive, or the normal last step): g(n) <= W g*(b) + c_p and h(n) = h_L(b'); the same chain gives f(n) <= W g*(y) + w h_L(y).
  So (I) holds. The zero-cost drop of h_M does not matter here: the proof never compares h of a node with h of its successor; it only bounds the witness through its own on-path endpoint b'.
- Step, part 2 (claim C for the popped node). Let x be the popped initial cell. Its stored f(x) = g(x) + w h_L(x). A* pops the smallest stored f, so f(x) <= f(n) for the witness n of x: g(x) + w h_L(x) <= W g*(x) + w h_L(x), so g(x) <= W g*(x). If x is non-initial, (C) says nothing and the induction hypothesis is unchanged. Done.
- Goal. The goal test is at pop time (include/KC_astar.hpp:86). For the goal set G (any speed) take an optimal path to the nearest goal state y. A goal state that is already closed would have ended the search at its pop, so y is not closed and has a witness. h_L(y) = 0 because the goal test is "same cell and heading" (R = 0, A = 0, our only setting); with a goal radius R > 0 this step must be redone, so the witness has f <= W x C*(G), and the first goal popped has g = f <= W x C*(G).

Result: cost <= w x max(1, x / rho) x C*. With x <= rho (0.99): cost <= w x C*, so at w = 1 the cost is optimal for both planners and LBA* and MeshA* are equal (Theorem 4). With x = 1.0: cost <= 1.00672 w x C* for both. Exact conditions: h_rho consistent on the lattice (section 1.3), no dynamic rule on initial cells, and dynamic rules that only remove blocked or closed endpoints. If any of these changes in Phase 4 or 6 (for example a new pruning rule), this proof must be checked again.
The constant: rho = 0.99333 is the rounded-down value of the true min length / chord (0.9933301, review_3), so 1 / rho = 1.00672 is a safe (slightly too large) bound. Everywhere in this file the bound is written 1.00672.
Floating point: the proof is about real numbers. The code stores g and f in float32 (src/KC_searching.hpp:46), so the bound holds up to float32 rounding; in tests "cost <= B x C*" is checked as cost <= B x C* x (1 + 1e-5), the same relative tolerance as T7 (reason in T7).

Proof contract for Phase 4 (the code properties the proof uses; the Tester re-checks each one on the Phase 4 code, with the new line numbers):
1. No dynamic rule on initial cells: base_heuristic gives an initial cell the plain lattice h (src/KC_search_params.cpp:521-523), and mesh_should_prune never prunes an initial cell (:262-304).
2. Dynamic rules only remove endpoints that are blocked or closed: the 1e9 rule (:547-555), mesh_should_prune (:262-304), the direct jump (:419-474, decided at the expansion of a non-initial cell, it goes to the unique valid endpoint and checks the rest of the trace).
3. OPEN never drops a node except by pop: std::priority_queue with no decrease-key and no erase (include/KC_searching.hpp:73), duplicates removed only at pop (src/KC_searching.cpp:263-289).
4. No reopening, and CLOSED only grows (src/KC_searching.cpp:215-242 add_to_closed, nothing removes bits).
5. The goal test is at pop and only initial cells can be goals (include/KC_astar.hpp:86, src/KC_search_params.cpp:218-236), with R = 0.
6. g of a corridor cell is the g of its start cell, and the direct jump adds the full primitive cost c_p (:419-474); costs inside a primitive are 0 (transition rows with prim_id = -1).
7. The lattice heuristic is h_L = x x d / s_K with x <= 1 (the planned `--h-scale`), the same for LBA* and for MeshA* initial cells.
Why this is not the textbook argument: the textbook proof needs f to never decrease along an edge (consistency). That fails for h_M at x = 1.0 on zero-cost edges, so the standard bounded-suboptimality argument cannot be used directly. The proof above uses the mesh structure instead (F1 and F2), and needs consistency only at initial cells, where h is the plain lattice heuristic.

- Speed copies and the direct jump (B-007 (3)): rule R-c counts valid Finals entries, and speed copies of one geometry end in the same cell but in different end configurations, so they count as 2 or 3 entries. So for K > 1 the jump fires less often and MeshA* walks the corridor cell by cell instead. This is not a correctness issue, but it makes MeshA* slower at K > 1 and it will be visible in RQ2. Phase 6 idea: count distinct end cells instead; if only one end cell is valid, check the rest of the shared trace once and push all valid copies.
- Cost per node: Finals(u) is now up to 3 times longer (copies), so each heuristic call loops over more entries. This is one of the main things RQ2 will show, and an obvious Phase 6 target (group copies by end cell, sort by cost and stop early).

## 5. Optimality: extending Theorem 4 to (theta, v)

Claim. Let s_a = (i_a, j_a, theta_a, v_a) and a goal set G (one state (i_b, j_b, theta_b, v_b), or the K states (i_b, j_b, theta_b, any v)). The least travel time of a collision-free 4D lattice path from s_a to G is equal to the least cost of a collision-free mesh path from u_a = (i_a, j_a, Psi_(theta_a, v_a)) to the initial cells of G. Algorithm 3 turns such a mesh path into an optimal 4D trajectory. So MeshA* and LBA* (both A* with the same consistent h) return the same cost at w = 1.

Proof sketch, step by step:
0. Rename. Replace (theta, v) by the abstract heading a = (v - 1) x 16 + theta. The 4D problem becomes the paper's problem with a heading set of size 16 K. This is the reduction the paper itself proposes in Appendix D for (x, y, phi, kappa). Now check the assumptions of the paper's "Problem Statement" for the new set:
   - (P1) finite heading set: 16 K values. Holds.
   - (P2) primitives start and end at cell centres with headings in the set: same geometries as the paper. Holds.
   - (P3) at most one primitive between two discrete states: in the base set the 384 keys (theta, di, dj, theta') are all different (checked in Phase 1 with awk); v' is part of a', and for fixed (v, v') each geometry is written once. So the key (a, di, dj, a') is unique. Holds.
   - (P4) regularity: the cost 2 L / (s_v + s_v') depends only on the primitive, not on (i, j). Holds.
   - (P5) positive costs: L >= 1.0 and speeds > 0. Holds.
   - (P6) traces are chains of 8-neighbour cells with at least 2 cells: same traces as 2D (run.py:97-109 asserts this). Holds.
1. Lemma 1 (unique transition cost): unchanged. Its proof traces a primitive backwards and only needs (P3). Copies are distinct primitives with distinct end states, so they do not create a second primitive for the same pair of states.
2. Theorem 2 (lattice path -> mesh path, same cost, same cells): unchanged (induction on the number of primitives, uses only Definitions 3 to 5).
3. Theorem 3 (mesh path -> lattice path, Algorithm 3): unchanged.
4. Theorem 4 for one goal state: unchanged (the two inequalities c'_opt <= c* and c* <= c'_opt).
5. NEW: goal set. For "any speed", c*(G) = min over the K goal states of c*(g). Step 4 gives equality for each g, so the minima are equal. A* with a goal test that accepts any state of G finds the least cost to the set, as long as h does not overestimate the cost to the nearest goal; our h ignores speed, so this holds.
6. NEW: heuristic. The cost changed (travel time), so the heuristic must be checked again. Section 1.3: the lattice heuristic h_LBA is consistent for h-scale <= rho = 0.99333. Section 4: the static Definition 7 heuristic is consistent then too, but the code's MeshA* heuristic has dynamic rules, so I do NOT claim the code's h is consistent. Instead section 4.1 proves the cost bound directly for the code, using only consistency of the lattice heuristic at initial cells. With h-scale <= 0.99333 the bound is w x C*, so at w = 1 both planners return the optimal cost of their graph, and by steps 4 and 5 these are equal. Precise claim (section 4.1): proved optimal and equal for h-scale <= 0.99333; at h-scale 1.0 both costs are within 1.00672 x C* (proved), and equality is expected but not proved.
7. NEW (implementation): the code's extra rules only use Finals, the initial-configuration maps and CLOSED: terminal pruning (mesh_should_prune), the direct jump to a single valid endpoint, and the 1e9 rule. None of them uses the heading value itself, so they work the same with abstract headings. Numbering: Theorem 5 with 16 K start configurations.
8. Caveat: float32 g values (src/KC_searching.hpp:46). In tests, "equal cost" means relative difference <= 1e-5 (reason in T7).

## 6. Memory (B-001 and Professor change #2)

### 6.1 What uses memory today
- The closed bitset: 1200 x 1200 x 1800 / 8 = 324,000,000 bytes for every search of every planner (src/KC_searching.cpp:174-177). If MAX_CONFIGS were just raised to the K = 4 bound (3520), it would be 633,600,000 bytes (results/phase1_memory_estimate.txt), also for LBA*.
- Search nodes: MyHEAP pool (starts at 100000, doubles). LBA* keeps every expanded node; MeshA* deletes non-initial nodes after expansion but OPEN can hold many duplicates.
- Mesh info tables: transition rows and Finals rows per configuration (grows with K).

### 6.2 Plan
1. Size the bitset from the real map (height x width) and the real number of layers: 16 K for LBA* and LazyLBA*, number of configurations for MeshA*. The index formula must change with it (B-007 (2)): today index_in_closed uses the 1200 x 1200 strides and asserts layer < MAX_CONFIGS (src/KC_searching.cpp:193-204); with a smaller array that would go out of range. New: index = layer x (H x W) + i x W + j, computed in 64-bit, with the asserts i < H, j < W, layer < L (L = number of layers of this planner), and the same change in was_expanded (:250-255). The bitset just packs the same bits closer, so search order and counters do not change (test T1). Test T13 checks the bounds with a state in the last row, last column and last layer. Estimates with the 880 K upper bound (results/phase1_memory_estimate.txt): MeshA* on Labyrinth (1024 x 768) 86,507,520 bytes at K = 1 and at most 346,030,080 bytes at K = 4; on 512 x 512 maps at most 115,343,360 bytes at K = 4; LBA* at K = 4 on Labyrinth 6,291,456 bytes.
2. Per-planner memory, written by `--stats-out`, as three separate numbers (review_2 change 5). RQ3 conclusions use only (c); (a) and (b) are shown as the cost of this implementation.
   (a) fixed_table_bytes: memory of the precomputed tables, the same for every search with a given K. Computed by the program from counts: (number of transition rows) x sizeof(tuple of 4 ints) + (number of Finals rows) x sizeof(tuple of 5 ints) + (number of configurations) x 3 x sizeof(std::vector) for MeshInfo, plus (number of primitives) x (sizeof(Primitive) + 2 x 4 bytes x trace length) for the control set. Reported for LBA* (control set only) and MeshA* (both).
   (b) bitset_bytes: the dense closed bitset, exactly ceil(H x W x L / 8). This depends on the data structure (16 K layers for LBA*, the config count for MeshA*), not on the search, so it is not used for RQ3 claims.
   (c) search_memory_bytes = peak_live_nodes x bytes_per_node + closed_count x 8. peak_live_nodes = the maximum, over the search, of (nodes taken from MyHEAP and not yet returned), updated at every allocation; bytes_per_node = sizeof(SearchNode) + sizeof(Vertex), printed by the program; closed_count = number of add_to_closed calls (each state is closed once), reported split into initial and non-initial cells. 8 bytes is the size of one packed 64-bit key (layer, i, j) in an ideal hash set; this is the memory a CLOSED list needs if it stores only the states it has seen. Real hash sets need more per entry, but the same constant is used for all planners, so the comparison is fair. I also report closed_count_initial x 8 alone, because the paper's Memory section says only initial cells must be kept.
   Also reported: peak_open_size, generated_nodes, kept_expanded_nodes.
3. Cross check: run one planner per process (`--planner`) and record peak RSS with `/usr/bin/time -l`. After step 1 the RSS is no longer hidden behind a fixed 324 MB block, so it becomes a meaningful sanity check.

### 6.3 Heuristic work counters (review_3 required change 3; design now, code in Phase 3 and 4)
Phase 2 showed that Finals grows much faster than the configurations (3.3). To measure what MeshA* pays for this, both the Python prototype (Phase 3) and the C++ code (Phase 4) count, per search, and write to `--stats-out` with these exact names:
- heuristic_calls_initial: calls of the heuristic on initial cells (LBA*: every call, since all its states are lattice states).
- heuristic_calls_noninitial: calls on non-initial cells (MeshA* only).
- finals_entries_scanned: sum over the non-initial calls of the length of Finals(u) (the loop of src/KC_search_params.cpp:545-556).
- finals_entries_invalid: how many of those got the 1e9 value (blocked or closed end cell).
- direct_jumps: how often the direct jump (:419-474) fired, and direct_jump_cells_checked (cells it checked).
- heuristic_time_s: time inside the heuristic. Measuring it adds two clock reads per call, which would slow down the timed runs, so it is only measured with a separate flag `--profile-heuristic` and on a separate run of the same instance; the main Phase 5 runtimes are taken without it. (Phase 5 prep, review_5 change 3: it is steady_clock time, not CPU time; the Finals loops of should_prune and of the direct jump are timed too (prune_finals_time_s, jump_finals_time_s); the cost of an empty timer pair is measured and subtracted (*_corr_s); shares use wall_time_corr_s of the same run. Rule P4 in 7.8; result in 7.9.)
Main evidence (pre-registered in 7.8 rule P4): the counters; the timers are support. Use in RQ2: per instance, split the MeshA* versus LBA* difference into "collision checks saved" (checked cells of LBA* minus MeshA*) and "extra heuristic work" (finals_entries_scanned, and on a sample of instances heuristic_time_s / total time). If the speedup stops growing with K, these counters show whether the Finals cost is the reason. Counters are integers (64-bit), so they do not change the search. Tests: T18 extended (the counters exist; finals_entries_scanned equals the sum of the Finals lengths of the expanded non-initial cells on one tiny instance worked out by hand).

## 7. Experiment protocol (Professor changes #1 and #3)

### 7.1 Maps
The paper's 4 maps are AR0304SR, ht_0_hightown, Moscow_0_512 and Labyrinth. Evidence: (a) Table 2 of the paper lists exactly these four; (b) Appendix C says "The initial four maps were chosen for the main paper because they are representative of these different geometries (city, maze, mixed, etc.)"; (c) the paper says "over 25,000 instances in total", and the upstream res/ headers give 4020 + 4200 + 5490 + 12000 = 25710 for these four maps. AR0307SR also has res/ files but is not in the paper's tables, so I do not use it.
Sizes (maps/*.map): AR0304SR 512 x 512, ht_0_hightown 514 x 514, Moscow_0_512 512 x 512, Labyrinth 1024 x 768 (height x width).
Labyrinth (B-002): I sample only from Tests 0 to 10142 of the w = 1 file, the complete ones. Their start and goal states are identical to the first 10143 tests of the complete w = 2 file (checked with diff in Phase 1).

### 7.2 Instances
- Source: the paper's own instances, start and goal (i, j, theta) copied from res/<map>_..._w1_R0_A0.txt, as in Phase 0.
- Only instances that upstream solved at w = 1. Reason: solvability does not depend on K here. Any 2D path is also a 4D path at constant speed 1 (all geometries are allowed at speed 1, and v = 1 -> 1 is always allowed), and every 4D path projects to a 2D path with the same cells. So unsolvable instances would only waste the time budget (Phase 0: some of them search the whole map).
- Start speed v = 1, goal any speed. This gives the same task for every K.
- Sampling, stratified by path length (review_2 change 4): the scen file's first column is the MovingAI bucket (bucket = floor(optimal grid distance / 4)); test index t comes from scen line t // 3. Per map I split the solved instances into 4 strata by the quartiles of the bucket, and draw N / 4 from each with random.Random("8700:<map>:<stratum>").sample, then sort. Indices and strata are saved in results/. All ratios are also shown per stratum.
- N: target 200 per map (800 instances). Rule: Phase 5 starts with a pilot of 10 instances per map for every (K, w). If the projected full run takes more than 24 hours of wall time with 4 workers, N drops to 150, then 100 per map. The pilot numbers and the chosen N go into results/.
- Extra small set for correctness only (not for speedup): 20 instances per map with random start speed and fixed goal speed (seed 8702), w = 1.

### 7.3 Settings
- K in {1, 2, 3, 4}; w in {1, 2, 5} (w = 1 for RQ1 and optimal cost, two larger weights as the Professor asked; 10 is skipped to save time and because the paper's trends are already clear at 5).
- Planners: LBA*, LazyLBA*, MeshA* (same three as the paper), plus LBA*-strong (section 7.6, review_2 change 1).
- Seeds: 8700 instance sampling, 8701 bootstrap, 8702 extra correctness set. All saved in results/ with the data.

### 7.4 Time limit (the code has none today)
- 60 s of CPU time per planner per instance, measured like the existing search time (clock()). (Phase 5 prep: the limit applies in the 1-worker timing pass; the parallel counter pass uses 1.5 x the limit, 7.8 rule P6; the final choice of limit is in 7.9.)
- Implementation: `--time-limit S` in the C++ A* loop (check clock() every 1024 iterations; stop and report status "timeout"). Each planner runs in its own process (`--planner`), so a slow LazyLBA* can no longer take time from MeshA*. The Python driver also kills a process after 180 s of wall time as a safety net (status "killed").
- A timeout counts as "not solved by this planner". The timeout rate (timeouts / instances) is reported for every (map, K, w, planner) cell in the main text.
- Timeout-rate rule (review_2 change 4): if the pilot shows more than 10% timeouts in any cell, before the main run I first raise the limit to 180 s; if the projected total runtime then exceeds the budget, I lower N (200 -> 150 -> 100). The pilot results and the projected total runtime (number of planner runs x pilot mean time per run, per cell) are written to results/ before the main run starts. At N = 200 the main grid is 200 x 4 maps x 4 K x 3 w x 4 planners (LBA*, LBA*-strong, LazyLBA*, MeshA*) = 38,400 planner runs (28,800 with the original three planners).

### 7.5 Statistics
- Two views, both in the main text. (1) Solved by both: runtime ratios on instances solved by both planners of the pair (B-004). (2) Censored: every instance solved by at least one planner of the pair, with a timed-out run given time = limit. If the baseline timed out, the ratio t_MeshA* / limit is an upper bound on the true ratio (a lower bound on the speedup); if MeshA* timed out, the ratio is a lower bound. The counts of each kind are reported next to the medians. View (2) prevents dropping the hardest instances, where MeshA* may gain most.
- Per (map, K, w): solved count and timeouts per planner; median and IQR (25th to 75th percentile) of runtime per planner; per-instance ratio r = t_MeshA* / t_LBA* (the paper's "relative runtime", Figure 4) with its median, IQR and a bootstrap 95% interval of the median (10000 resamples, seed 8701). Speedup = 1 / median r.
- Same for MeshA* vs LazyLBA*, and checked cells MeshA* / LazyLBA* (paper Figure 5).
- Significance test: Wilcoxon signed-rank test on the paired values log t_LBA* - log t_MeshA*, two-sided, alpha = 0.05, Holm correction over the 4 x 4 x 3 = 48 (map, K, w) cells. Why Wilcoxon: the data are paired (same instance for both planners), runtimes are very skewed (Phase 0: means far above medians), so a paired t-test's normal assumption is not reasonable; Wilcoxon only uses the signs and ranks of the differences. Using log makes it a test about the ratio, which is what the paper reports. Zero differences are dropped; the normal approximation with tie correction is fine for n >= 25. scipy is not installed, so I will write it with the standard library and the Tester checks it on a textbook example (T15).
- RQ2 trend: pre-registered in section 7.7.
- RQ1 (pre-registered, Phase 3 update after review_4). At w = 1 the claim is split by h-scale:
  (1) h-scale 0.99: "MeshA* and LBA* (and LBA*-strong) return the same, optimal cost" is a theorem (4.1, 5). Reported:
      the number of instances where any two costs differ by more than 1e-5 relative (the theorem says 0; any
      non-zero count is a bug), with Dijkstra (h-scale 0) as an independent check where it is run.
  (2) h-scale 1.0 (the paper's h, used for the speed runs): no equality or optimality claim. Reported for every
      (map, K) cell: (a) the fraction of instances whose cost is above C* (C* = the h-scale 0.99 cost) by more than
      1e-5 relative, separately for LBA* and MeshA*; (b) the count of instances where LBA* and MeshA* return
      different costs; (c) the largest ratio cost / C* over all instances, next to the proved bound 1.00672.
      If (c) ever exceeds 1.00672 (1 + 1e-5), that is a bug, not a finding. Phase 3 already found one instance
      above C* (K = 1, Moscow_0_512, ratio 1.001443 for both planners, results/phase3_hscale_case.txt), so
      (a) is not expected to be 0.
- Costs at w > 1: median cost relative to the w = 1 cost (like paper Table 2).
- Timing noise: (replaced in the Phase 5 prep by 7.8 and 7.9: the calibration showed that 4 parallel workers make every planner about 1.45 times slower in CPU time and move the MeshA* / LBA* ratio by about 6%, so times come from a 1-worker timing pass with 3 repeats; counters from a parallel counter pass.)

### 7.6 LBA*-strong baseline (review_2 change 1)
A second LBA* that a careful implementer would write. Same A*, same OPEN, same heuristic, same costs, so the same optimal costs; only the successor loop changes:
1. Cheap checks first: for each primitive, check that the end cell is inside the map and the end state is not closed before checking its trace (upstream checks the trace first, src/KC_search_params.cpp:128-132).
2. Each geometry once per expansion: the primitives of a state are grouped by their 2D geometry (the 2D ID, id_4D mod 1000, section 2.5; copies of one geometry differ only in end speed). For each group, if at least one copy passes step 1, check the shared trace once; if it is free, push every copy whose end state is not closed.
checked_cells counts each trace check once. In 2D (K = 1) there are no copies, so only change 1 applies. Flag: `--planner lbastrong`. 2D mode and `--planner lba` stay exactly upstream (T1).
Phase 5 runs it in the main grid. Every speedup table and the RQ2 test are given against both LBA* and LBA*-strong. If the growth of the speedup with K disappears against LBA*-strong, I will report that as a main finding: it would mean that MeshA*'s extra gain with speed comes from sharing identical traces, which a smart lattice planner can also do, and not from the cell-by-cell search itself.
Tests: T17 (new): on the T7 instances, LBA*-strong cost equals LBA* cost (1e-5) and its solved flag is equal; its checked cells are <= LBA*'s.

### 7.7 RQ2 design: separating b from K and from heuristic strength (review_2 change 3)
K changes four things at once: primitives per state b, the number of states (16 K headings), the number of configurations, and the heuristic (d / s_K). To separate them:
- Sweep A, fixed K = 4, geometries change: omega_max in {0.75, 1.0, 1.5} x 0.5295. States, configurations bound and heuristic (s_K = 1.75) stay fixed; the number of distinct geometries per state changes.
- Sweep B, fixed K = 4, only copies change: speed change allowed on (all primitives) / (primitives with L >= 6.5) / (primitives with L >= 8). (The middle level was L >= 5 until review_3; changed in Phase 2, see below.) Distinct geometries per state and the heuristic stay fixed; the number of speed copies per state changes. (This is also the R11 check.)
- Control C, heuristic only: K = 1 with h-scale 1 / 1.75 = 0.5714. Same graph as K = 1, heuristic as weak as at K = 4. The change from K = 1 to Control C is the heuristic effect alone.
- Sweeps A, B and Control C run on AR0304SR and ht_0_hightown, w in {1, 2}, N = 100 per map (stratified, seed 8700), all four planners.
- For every run and planner I report: mean primitives per state b (from the control set file, as in section 1.6), mean distinct traces per state, and b* (section 1.8). The exact b values for sweeps A and B are computed in Phase 2 by scripts/phase1_primitive_stats.py extended with these two options (not guessed here).
- (Phase 2) Done differently: the sweep files are generated by tools/Speed primitives/build_all.py into data/sweeps/ and counted by scripts/phase2_counts.py (results/phase2_counts.csv), so the numbers come from the real files and not from a second formula. Mean primitives per state b, mean distinct geometries per state g, configurations:

| Set (all K = 4, step 0.25) | b | g | configurations |
|---|---|---|---|
| Sweep A, omega x 0.75 | 42.625 | 17.625 | 3104 |
| main (omega x 1.0, speed change on all) | 51.75 | 21.25 | 3384 |
| Sweep A, omega x 1.5 | 59.625 | 23.875 | 3512 |
| Sweep B, speed change only if L >= 6.5 | 43.25 | 21.25 | 3384 |
| Sweep B, speed change only if L >= 8 | 36.875 | 21.25 | 3384 |

  Sweep A changes b and g together (and the configurations); Sweep B changes only b, as designed (g and the configurations stay fixed). Note on Sweep A at 0.75: omega is then below the largest kappa, so even speed 1 loses sharp curves (840 configurations at level 1 instead of 880). Middle level of Sweep B (review_3 required change 5): the first choice, L >= 5, was a weak lever (b only dropped from 51.75 to 49.25, because most primitives are long), so the three levels were badly spread for Page's test. Before any search run I fixed a rule and let it pick the level: the threshold T in 5, 5.5, ..., 8 whose b is closest to the midpoint (51.75 + 36.875) / 2 = 44.3125. It picks T = 6.5 (b = 43.25; T = 7 gives the same b, ties go to the smaller T) (scripts/phase2_sweepB_levels.py, results/phase2_sweepB_levels.txt). The L >= 5 files were deleted and replaced by data/sweeps/speed_K4_changeL6.5_*. Now b = 51.75, 43.25, 36.875: steps of 8.5 and 6.375. The step 0.5 sensitivity sets (section 2.2) are in data/sweeps/ too: b = 42.75, 45.00, 43.875 for K = 2, 3, 4, the Phase 1 numbers.
- Turning-rule margin per set (review_3, column closest_turning_margin_pct of results/phase2_counts.csv): the smallest relative distance |max(s_v, s_v') x kappa - omega| / omega over all geometries and speed pairs, leaving out the speed-1 pairs when omega factor >= 1 (they pass by construction). Values: 2.3926% for the main K = 2, 3, 4 sets and both Sweep B sets; 0.3997% for Sweep A x 0.75; 0.0454% for step 0.5 K = 4 (the Tester measured 0.06% with a different curvature formula; both say the same thing: this set is fragile, one geometry is almost exactly on the limit); 0.0000% for Sweep A x 1.5, which is an exact tie by construction (omega = 1.5 x kappa_max and level 3 has s = 1.5, so the sharpest geometry is exactly on the limit at speed 1.5 and is kept only because of the 1e-12 tolerance). The report will give this margin next to every sweep result and say that the step 0.5 K = 4 and Sweep A x 1.5 sets depend on the rounding of kappa.
- C* change per sweep (review_3, plan for Phase 5): Sweep A removes geometries and Sweep B removes speed changes, so the optimal cost C* itself changes, and a speedup change could come from a different problem, not only a different b. For every sweep set and every instance, Phase 5 records C* (w = 1 cost) and reports the median of C*(set) / C*(main K = 4) per map, plus the number of instances where it differs by more than 1e-5 relative. Speedups are also shown on the subset of instances whose C* does not change.
- The plot of the main counts is images/phase2/counts_vs_K.png (with a third panel for Finals rows and the longest Finals list, review_3); the sweep sets are in images/phase2/sweeps_b_g.png; the pictures of which curves the rule cuts are images/phase2/primitives_heading{0,1}_K{1..4}.png.
Pre-registered hypothesis and test (fixed before Phase 5):
- H1: the median per-instance speedup of MeshA* over the baseline increases with b. Main grid: b(K) increases with K (24.00, 44.25, 50.00, 51.75), so H1 predicts a trend in K.
- Test: Page's trend test (Page's L) on per-instance log r over the ordered levels K = 1, 2, 3, 4 (blocks = instances solved by both planners at all four K, ranks within each block). One-sided (the alternative is "speedup increases with K"), alpha = 0.05, Holm correction over the 4 maps x 3 weights x 2 baselines = 24 tests. Normal approximation of L (fine for 100 or more blocks), written with the standard library and checked in T15 on a textbook example.
- Secondary (reported, not used for the decision): Spearman correlation between b and log r over all (instance, level) pairs; the same Page test on sweeps A and B (levels ordered by b) and the censored view of section 7.5.
- H1 counts as supported for a (map, w, baseline) cell only if the Page test rejects after Holm and the median speedup at K = 4 is larger than at K = 1.
- RQ2 endpoint (made explicit on 2026-11-08, review_5b blocker 1). The RQ2 decision is the Page test above on TIME
  (per-instance log(t_MeshA* / t_baseline) from the 1-worker timing pass), against LBA* and LBA*-strong, Holm over
  the 24 tests, with a permutation p-value next to the normal one (7.9). H1 is about speedup, as fixed in Phase 1.
  The counter tests on the N = 100 counter sample are mechanism evidence, reported in full: checked_cells
  (collision work saved), generated_nodes and expansions (heap work), and the Finals counters (extra heuristic
  work). They never decide H1. How a disagreement is read (fixed now): if the time trend is positive and the
  checked-cells trend is negative or flat (for example against LBA*-strong, which checks each shared trace once),
  the K effect comes from fewer generated nodes or heap operations, not from fewer collision checks; that is a
  finding, reported with the generated_nodes trend next to it. If the time trend is not shown but a counter trend
  is, the counter saving does not turn into time (for example it is eaten by the Finals scan), which is also
  reported, with the Finals counters. Openness note: this wording was fixed after the Professor looked at the pilot
  (10 instances per map, 4-worker times), where the time trend was positive in all 12 (map, w) cells against both
  baselines and the checked-cells trend against LBA*-strong was negative in 10 of 12 (review_5b). The reason for the
  wording is the Phase 1 H1 text, not the pilot, but because the pilot was seen, both the time tests and all counter
  tests are reported in full whichever way Phase 5 comes out.
- K = 1 anchor (review_5 change 2, rule P3 of 7.8; results/phase5prep_k1_anchor_summary.txt). Under equal load the
  4D code at K = 1 has exactly the upstream counters (738 of 738 runs) but not the upstream speed: new / upstream
  CPU time is 0.82 for LazyLBA*, 0.85 for LBA* and 0.70 for MeshA* (medians over 41 to 46 pairs), so the 4D
  MeshA* / LBA* ratio at K = 1 is 0.82 times the upstream ratio (95% interval 0.81 to 0.83). The 4D code is faster
  for all planners, and more so for MeshA*. The profile (results/phase5prep_k1_profile_summary.txt) shows the heap
  pop as the largest cost in both codes; upstream also calls small functions out of line (was_expanded,
  index_in_closed, ControlSet::cost, heuristic) and uses the fixed 324 MB bitset, and MeshA* does more closed-set
  lookups per expansion (the Finals scans), so it gains more from the smaller, map-sized bitset and the inlined
  checks. These are explanations from the profile, not separate experiments. Removing the difference would mean
  making the 4D code slower or changing the upstream code (rule 1), so I do neither. Decision: RQ2 compares K
  inside the 4D code only (all K, also K = 1, run with --speeds K). The report shows the 4D K = 1 speedup next to
  the upstream K = 1 speedup on the same 82 pairs and says that the 4D speedup starts about 1 / 0.82 = 1.2 times
  higher. The claim "the speedup grows with K" is about the 4D code; the upstream value is context.


### 7.8 How a time is measured, and the Phase 5 prep rules (review_5 changes 1 to 4; pre-registered)
Written on 2026-11-07 BEFORE any calibration, anchor or pilot run of this section was started. The rules below
decide what Phase 5 does; the results only fill in the numbers. Script: scripts/phase5prep.py; data:
results/phase5prep_* (and results/phase5_timing_calibration*, the name review_5 asks for).

What is recorded for every planner run (C++ --stats-out, one JSON line, Phase 5 prep build):
- search_time_s = CPU time of the search (clock(), user + system), the number that is limited and compared.
- wall_time_s (steady_clock), user_time_s and sys_time_s (getrusage), peak_rss_bytes (ru_maxrss, bytes on macOS;
  the process peak, so one planner per process), invol_ctx_switches, vol_ctx_switches, minor_faults, major_faults
  (differences over the search), setup_time_s (tree and table build, outside search_time_s, as upstream) and
  load_time_s (reading the three files). A run is flagged "loaded" if wall_time_s / search_time_s > 1.05.
- mem_estimate_end_bytes: node pool + free list (by capacity) + OPEN (by size) + bitset. --mem-limit-mb M stops
  a planner with status "memout" when this estimate passes M MiB (checked with the time limit, every 1024
  expansions). It is deterministic (no OS call). A memout is censored like a timeout.
- status: solved, no_path, timeout, memout, or error (any exception that is not a reader error, for example the
  LBA*-strong copy limit or std::bad_alloc; the stats line is still written and the exit code is 3).

Rule P1 (calibration, review_5 change 1). Instances: from the DESIGN 7.2 draw (scripts/phase4_lib.py
phase5_stratum_draw, seed "8700:<map>:<stratum>"), per map the first 4 of stratum 2 and the first 3 of strata 3 and
4 in draw order: 10 per map, 40 in all. K = 1 and K = 4, w = 1, h-scale 1.0 (the speed-run setting), all four
planners, one planner per process, the four planners of one (instance, K) back to back on the same worker
(LazyLBA*, LBA*, LBA*-strong, MeshA*). CPU limit 30 s per run (to keep the prep short). Condition A = 1 worker,
condition B = 4 workers. 3 repeats of each, in the order A, B, A, B, A, B, all under `caffeinate -i`, on power,
with no other job of mine running. Per planner run the median of its 3 times is used. Only runs that are solved in
all 6 repetitions and have a condition A median >= 20 ms enter the ratios.
Reported: per planner, the median over runs of (median B / median A); per (instance, K), r = t_MeshA* / t_LBA* in
A and in B, and the median over instances of r_B / r_A (the same for LBA*-strong and LazyLBA* as the baseline);
wall / CPU and peak RSS per planner and condition.
Decision (fixed now): if the median of r_B / r_A for the MeshA* / LBA* pair, or for the MeshA* / LBA*-strong pair,
is outside [0.97, 1.03], the Phase 5 timing pass uses 1 worker. Otherwise it may use 4 workers.

Rule P2 (Phase 5 structure). A counter pass and a timing pass.
- Counter pass: every run of the grid once, in parallel (4 workers; counters are deterministic, so load does not
  change them). It gives every counter, the path and the cost, and peak RSS.
- Timing pass: 3 repeats of every timed run, with the worker count of rule P1, the planners of one instance
  interleaved (ABAB order: repeat 1 of all four planners, then repeat 2, then repeat 3), median of 3 used.
  The solved / timeout status used for the timing tables is the one of the timing pass (timeout if 2 of the 3
  repeats time out); the counter tables use the counter pass.
- Short runs: a run whose median CPU time is below 20 ms is flagged "short". The RQ2 timing tables are given for all
  runs and for the runs where both planners of the pair are not short; short runs are not repeated more (budget),
  their RQ2 evidence is the counters.
- Memory budget: workers x the largest peak RSS of the pilot cell must stay below 24 GB. Each run gets
  --mem-limit-mb = 24 GB / workers (6144 MiB for 4 workers) as a safety stop.
- A "loaded" run (wall / CPU > 1.05) in the timing pass is repeated once more; the count is reported.

Rule P3 (K = 1 anchor, review_5 change 2). The 82 pairs of the T1 / T2 set (80 baseline pairs + README w = 1, 8).
One process at a time, alternating: new = --speeds 1 with the base files, one planner per process (LazyLBA*, LBA*,
MeshA*); ref = the upstream binary built from git commit 12574ff (same build command), which runs the three
planners in one process; 3 repeats each (README pairs too). Reported: per planner the median over pairs of
(median new / median ref), and per pair q = (MeshA* / LBA* in new) / (MeshA* / LBA* in ref), median, IQR and a
bootstrap 95% interval of the median (10000 resamples, seed 8701), pairs with all ref medians >= 20 ms only.
Decision: the K = 1 anchors "differ" if the 95% interval of the median q excludes 1 and |median q - 1| > 0.03.
Then two instances are profiled with macOS `sample` (new and ref) and either the cause is removed without
changing any counter (T2 must stay 82 of 82) or 7.7 says that RQ2 compares K inside the 4D code only, and the
report shows the 4D K = 1 anchor next to the upstream value.

Rule P4 (heuristic and Finals timers, review_5 change 3). With --profile-heuristic three regions are timed with
std::chrono::steady_clock: heuristic() (all calls), the Finals loop of should_prune, and the Finals loop of the
direct jump. Every start / stop pair is counted. Before the search the program measures an empty pair (median of
5 blocks of 200000 pairs): empty_pair (what an empty pair adds to an accumulator) and pair_cost (what one pair
costs the whole run). Reported: raw and corrected times (corrected = raw - pairs x empty_pair) and
wall_time_corr_s = wall_time_s - all pairs x pair_cost. One clock: shares are timed_total_corr_s /
wall_time_corr_s, both steady_clock, from the same profiled run; the profiled run is a separate run and its times
are never used as the search time. Cross-check: 3 MeshA* instances at K = 4 with a profiling build
(-DS4D_PROFILE_NOINLINE keeps the three loops as functions) under `sample` at 1 ms; the sample share of the three
functions is compared with the timer share of the same build.
Phase 5 profiled sample (fixed now): per map, the first 5 instances of each stratum of the draw (20 per map, 80 in
all), K = 1..4, w = 1, h-scale 1.0, LBA* and MeshA*, one profiled run each. (Reduced on 2026-11-08 to the first 3
per stratum, 48 instances, at 1 worker, by review_5b option C; 7.9.)
Main RQ2 evidence (fixed now): the counters (checked_cells, expansions, generated_nodes, finals_entries_scanned,
prune_finals_scanned, jump_finals_scanned, heuristic_calls_noninitial). The times, and the profiled shares even
more, are support, not the main evidence. (Narrowed on 2026-11-08, review_5b blocker 1: this is about the question
"is the Finals cost the reason"; the RQ2 decision itself is the timing Page test, see 7.7 "RQ2 endpoint".)

Rule P5 (pilot, review_5 change 4). DESIGN 7.2 pilot: per map 10 instances from the same draw: the first 2 of
strata 1 and 2 and the first 3 of strata 3 and 4 (more from the expensive strata, because they decide the budget).
All K = 1..4, w in {1, 2, 5}, h-scale 1.0, four planners, one planner per process, with the worker count of rule P1.
The pilot runs with a 180 s CPU limit, so one run answers both questions: a run is a timeout at 60 s if its CPU time
is above 60 s (or it timed out at 180 s), and a timeout at 180 s if it timed out. Reported per (map, K, w, planner):
timeout rate at 60 s and 180 s, median and max CPU time, peak RSS. Projected Phase 5 wall time (main grid, counter
pass + 3-repeat timing pass) at 60 s and 180 s = sum over cells and strata of (N / 4) x (mean pilot CPU time of the
stratum, with a timed-out run counted as the limit) x (1 + 3) / workers of each pass. (The 180 s projection uses
the 180 s times; the 60 s projection caps every time at 60 s.)
Decision (fixed now, replaces the old 7.4 rule only by adding the budget numbers): Phase 5 total budget 24 h of
wall time for the main grid. Limit: 60 s if no (map, K, w, planner) cell has more than 10% timeouts at 60 s;
otherwise 180 s if the 180 s projection at N = 200 fits the budget; otherwise the limit that has fewer cells above
10% at the largest N in (200, 150, 100) whose projection fits. Censored view for cells with many baseline timeouts
(Labyrinth, K = 4, stratum 4 is expected): the ratio t_MeshA* / limit is reported as an upper bound with the count
of such instances next to the median, exactly as in 7.5; the cell is marked in every table.

Rule P6 (added on 2026-11-07 at 22:16 local, after calibration repeats 1 and 2 of both conditions AND 70 of 80 runs of
repeat 3, condition A (wording corrected for B-013), and before the pilot started; it applies only if rule
P1 fires). What I saw at that point (results/phase5_timing_calibration.csv, not yet the decision): with 4 workers
every planner used about 1.4 times more CPU time than alone, and the per-instance MeshA* / LBA* ratio moved by
about 5%. A rough sizing from the same file says one pass of the full grid at 1 worker takes far more than 24 h at
N = 200, so "3 repeats at 1 worker for every run" cannot be done. Rules, fixed now:
- Counter pass: the full grid, 4 workers, CPU limit 1.5 x L (L = the Phase 5 limit). Its times are not used and its
  status is not used for timeout rates. (Corrected 2026-11-08, review_5b: "a run that ends within L alone ends
  within 1.5 L under 4-worker load" holds only at the median factor 1.45; the calibration maximum is 1.84 (MeshA*)
  and 1.77 (LBA*). So the cap is now 2 L, and a counter-pass timeout is run once more alone with limit L; 7.9.) It
  gives the counters, costs and paths of every run, and RQ1.
- Timing pass: 1 worker, limit L, 3 repeats, planners interleaved, median, on a stratified subsample: the first n
  instances of each stratum's draw (the same draw, so the subsample is nested in the counter sample), with n the
  largest value in (50, 25, 13) per stratum whose projected time fits the timing budget. The timing tables, the
  timeout rates at L and the RQ2 timing test use only this subsample; the RQ2 counter test uses the full sample.
- Budget split of the 24 h: counter pass at most 8 h (else N drops 200 -> 150 -> 100 as in 7.2), timing pass at most
  16 h.
- Pilot (deviation from rule P5, because a 1-worker pilot would take about 2.5 h): the pilot runs with 4 workers and
  a CPU limit of 260 s (about 180 s alone). Every pilot time is divided by the calibration factor B / A of its
  planner (median over the calibration runs, results/phase5_timing_calibration_summary.txt) to estimate the 1-worker
  time; timeouts at 60 s and 180 s are judged on the estimated time. The 4-worker numbers are kept in the CSV next to
  the estimate. This is an estimate and is called one in STATUS.

### 7.9 Phase 5 prep results and the final Phase 5 protocol (2026-11-08)
Results of the rules in 7.8 (files in results/, all from scripts/phase5prep.py):
- P1 calibration (results/phase5_timing_calibration_summary.txt): 320 planner runs x 6 repetitions, all 1920 rows.
  4 workers / 1 worker CPU time, median per planner: LazyLBA* 1.4275, LBA* 1.4515, LBA*-strong 1.4490, MeshA*
  1.4525; wall / CPU median 1.0000 (A) and 1.0001 (B). Median r_B / r_A: MeshA* / LBA* 0.9431 (95% interval 0.8825
  to 1.0523; K = 1: 0.8675, K = 4: 1.1555), MeshA* / LBA*-strong 0.9359. The rule fires: timing at 1 worker. The
  wall / CPU > 1.05 flag does not catch this kind of load (the slower core still runs the process all the time), so
  the protection is the 1-worker rule, not the flag. Run-to-run spread at 1 worker, (max - min) / median of 3
  repeats: median 0.012 to 0.017 per planner.
- P3 K = 1 anchor: see 7.7 (anchors differ; RQ2 inside the 4D code).
- P4 timers (results/phase5prep_heuristic_timer_summary.txt): empty pair 12.4 to 13.3 ns, full pair 30.2 to 32.4 ns;
  the profiled runs are 10.7% to 17.6% slower than plain runs. Corrected share of heuristic() + prune scan + jump
  scan in MeshA* at K = 4: 0.16 (Moscow 4262), 0.36 (AR0304SR review_5 instance), 0.33 (ht 3556); `sample` on the
  noinline build gives 0.28, 0.44, 0.41 for the same functions and 0.65, 0.41, 0.49 for the heap pop (pop_best). So
  the Finals loops are a real but not the largest cost of MeshA* at K = 4; the heap is. The timer shares are low by
  about 0.07 to 0.12 against the sampler, so they are reported as a lower bound, with the sampler share next to
  them, and only as support.
- P5 / P6 pilot (results/phase5prep_pilot_summary.txt, _breakdown.txt): 1920 of 1920 runs solved within the 260 s
  4-worker cap (about 180 s alone). Estimated 1-worker timeouts: more than 10% at 60 s in 6 of 192 cells (Labyrinth,
  K = 3 and 4, w = 1, LazyLBA*, LBA*, LBA*-strong; up to 0.50 for LazyLBA* at K = 4), 0 cells at 180 s. Largest peak
  RSS 1753.7 MiB (4 workers: 6.85 GiB, inside the 24 GiB budget). Projection at 180 s: counter pass 12.8 h at
  N = 200, 9.6 h at 150, 6.4 h at 100 (4 workers); timing pass (1 worker, 3 repeats, all four planners) 106.6 h at
  n = 50 per stratum, 53.3 h at 25, 27.7 h at 13. Labyrinth is 74.9% of the time, w = 1 66.5%, LazyLBA* 36.4%.

Decision by the pre-registered rules: the limit becomes 180 s (6 cells above 10% at 60 s, none at 180 s, and 180 s
costs only about 2% to 8% more than 60 s in the projection). The counter pass fits 8 h only at N = 100 per map. No
timing-pass size in (50, 25, 13) fits 16 h, so rule P6 has no answer inside the 24 h budget. I do not pick a way out
on my own; this is my recommendation for the Professor and the user to approve before Phase 5 starts:

Full Phase 5 protocol, option C (revised 2026-11-08 after review_5b). Kept for reference only: the user chose a
smaller budget on 2026-11-09, and the protocol that is run is the 14 h protocol at the end of this section.
- Instances: DESIGN 7.2 draw (seed 8700, strata by bucket quartiles), counter sample N = 100 per map (first 25 of each
  stratum's draw), 400 in all. Timing subsample: the first 13 of each stratum's draw (52 per map, 208 in all), nested
  in the counter sample. Profiled sample (rule P4, reduced): the first 3 of each stratum (12 per map, 48 in all).
  Extra correctness set of 7.2: 20 per map, K = 2..4, w = 1, h-scale 0.99.
- Settings: K in {1, 2, 3, 4}; w in {1, 2, 5}; h-scale 1.0 for the speed runs (RQ2, RQ3); RQ1 at h-scale 0.99, w = 1,
  for LBA*, LBA*-strong and MeshA* (counter pass; LazyLBA* is not needed for the theorem check); four planners in the
  main grid, one planner per process; start speed 1, goal any speed. Sweeps A, B and Control C (7.7) on AR0304SR and
  ht_0_hightown, w in {1, 2}, N = 100, all four planners, in the counter pass (part of the plan, not optional); sweep
  timing only if time is left.
- Limits: L = 180 s CPU per planner run in the timing pass and the profiled runs; 2 L = 360 s in the counter pass
  (the calibration's largest 4-worker factor is 1.84, below 2; a counter-pass timeout at 360 s is still run once
  more alone at 1 worker with the same cap of 360 s (2 L) before it counts as a timeout, so RQ1 and the counter tests cannot lose a run
  that ends within L alone); --mem-limit-mb 6144 in all passes (4 x 6 GiB = 24 GiB); a wall-clock kill at
  3 x the cap + 30 s; memout and error count as censored like a timeout.
- Workers: counter pass 4; timing pass and profiled sample 1, under `caffeinate -s -i`, on power, nothing else
  running.
- Load rule for the timing pass (review_5b): was "a timing run started at a 1-minute load average above 1.5 is run
  again". REPLACED on 2026-11-09 by the quiet-machine guard of the 14 h protocol below (B-015: the runner's own
  back-to-back runs keep the load average near 1.0, so 1.5 is not reachable on this Mac). The load average is still
  recorded in every timing row (loadavg_1m).
- Repeats (option C): timing pass 2 repeats for LBA*, LBA*-strong and MeshA*, interleaved (repeat 1 of all planners
  of an instance, then repeat 2); if the two differ by more than 5% of their mean, a third repeat is run at once and
  the median of 3 is used, otherwise the mean of 2. LazyLBA* 1 repeat (a reference planner, not in the RQ2 test).
  In the calibration 44 of 292 one-worker runs (15.07%) would have needed the third repeat.
- Budget (results/phase5prep_budget_summary.txt, scripts/phase5prep_budget.py; every planned run, proxies for the
  RQ1, sweep and correctness runs are stated in the script): option C 28.40 h. For comparison, with the same other
  parts: option A (3 repeats, profiled sample 5 per stratum) 33.80 h, option B (2 repeats, no third, 5 per stratum)
  27.92 h. Parts of C: counter pass main grid 6.41 h, RQ1 at 0.99 2.71 h, sweeps A and B 1.47 h, Control C 0.37 h,
  correctness set 0.82 h, profiled sample 0.61 h, timing pass 16.00 h. Not in the number: load-average reruns and the
  anchor --planner all control (minutes). Recommended budget: 30 h of wall time (two nights; the runner resumes).
- Order of cuts (pre-registered), applied one at a time only while the running projection or the real run is above
  30 h: (1) no sweep timing (already none); (2) profiled sample 3 -> 2 per stratum (28.19 h); (3) Control C at w = 1
  only (28.13 h). N = 100 per map and n = 13 per stratum are never cut. If the user wants fewer hours, option C
  without sweeps A, B and Control C is 26.56 h, and then the report must say that the "why" part of RQ2 is missing.
- Short runs (< 20 ms median): flagged, reported in a separate table.
- What is reported. RQ1 (counter pass): exactly 7.5 at h-scale 0.99 and 1.0 per (map, K). RQ2 (endpoint fixed in 7.7,
  see "RQ2 endpoint" there): (a) the DECISION: Page's test on per-instance log(t_MeshA* / t_baseline) over K = 1..4
  from the timing pass (52 blocks per map), against LBA* and LBA*-strong, one-sided, Holm over the 24 (map, w,
  baseline) tests, normal approximation plus a permutation p-value (random permutation of the K labels within each
  block, 100000 draws, seed 8701); both views of 7.5 (solved by both; censored with the 180 s bound); Wilcoxon per
  cell with Holm; a cell that does not reject is reported as "not shown at n = 52" with the median ratio per K and
  its bootstrap interval, not as "no effect". (b) mechanism evidence, counter pass, N = 100 per map, reported in full
  whatever (a) says: the same Page test on log ratios of checked_cells (collision work), generated_nodes and
  expansions (heap work), and finals_entries_scanned, prune_finals_scanned and jump_finals_scanned (extra heuristic
  work). (c) the 4D K = 1 anchor next to upstream (7.7). (d) the profiled sample of 7.8 P4: timer shares as a lower
  bound, with the sampler shares of the prep next to them. RQ3: search_memory_bytes (claim), peak RSS (check),
  bitset_bytes, fixed_table_bytes, setup_time_s and load_time_s per planner and K (review_5 change 5).
- Censored cells: the pilot had no timeout at 180 s (an estimate from scaled 4-worker times; the largest estimate is
  151.6 s, Labyrinth, K = 4, w = 1, LazyLBA*, and could be above 180 s alone with an unlucky factor), so few are
  expected; if a (map, K, w, planner) cell has more than 10% timeouts in the timing pass, its ratios are shown as
  bounds (t_MeshA* / 180 s), with the count next to the median, marked in every table (7.5).
- Deviation list for the report: rule P6 (added 2026-11-07 at 22:16 local, after calibration repeats 1 and 2 of both
  conditions and 70 of 80 runs of repeat 3, condition A (B-013), before the pilot, for feasibility), the RQ2 wording fix of review_5b (after the Professor saw the pilot), the 4-worker pilot scaled by
  a factor, the reduced profiled sample.
- Anchor control (review_5b, not a blocker): during Phase 5, about 10 anchor pairs with the 4D binary and
  `--planner all` (3 planners in one process, like upstream), 3 repeats; if q moves toward 1, the report says so.

#### The Phase 5 protocol that is run: 14 h (the user's decision, 2026-11-09)
The user's decision, in the user's words: "14 hours fits best i have to work and do homework on this laptop". Total
machine time about 14 h, hard cap 15 h. This was decided before any Phase 5 run, so it is a change of the
pre-registration, not a reaction to results. Everything not named here stays as in option C above (endpoint 7.7,
limits, censoring, short-run flag, reporting).
- Machine use. Counters are deterministic, so the counter work runs in the day while the user works: 2 workers by
  default (--workers), at low priority (`nice -n 10`, --nice). Check (results/phase5prep_nice_test.txt): `nice -n 19`
  leaves every counter and the cost identical in 12 of 12 runs, and CPU time stays in the normal range (LBA* 3.65 s
  against 3.35 to 3.66 s), so nice does not put runs on the efficiency cores (unlike `taskpolicy -c background`, 5 to 6
  times slower). Day times are never used. The timing pass needs an idle machine: it runs only unattended (night),
  1 worker, no nice, with the other-process CPU guard (more than 1.0 core used by other processes during the run: run again, B-015), in chunks of at most 6.5 h
  (--max-hours; the runner stops at a task boundary, the next night resumes).
- Timeouts in the day pass are not lost: the cap is 2 L = 360 s CPU (CPU time is not used up while a niced process
  waits, so waiting does not cause a timeout; only a slower core does, at most 1.84 times in the calibration), and
  every day-pass run that does not finish (timeout, memout, killed) is run again alone at night (part N0, 1 worker,
  no nice, cap 360 s) before it counts as a timeout. The same is done for the counters of a timing run that does not
  finish within L.
- Samples (DESIGN 7.2 draw, seed 8700, draw order, all nested):
  counter sample 12 per stratum (48 per map, 192 in all); timing sample its first 8 per stratum (32 per map, 128);
  RQ1 at h-scale 0.99 the first 5 (20 per map); sweeps the first 6 on AR0304SR and ht_0_hightown (24 per map);
  profiled sample the first 2 (8 per map); extra correctness set 5 per map (seed 8702, K = 2..4).
  The timing pass also gives the counters of LBA*, LBA*-strong and MeshA* on the timing sample, so the day pass runs
  all four planners only on the 4 counter-only instances per stratum, and LazyLBA* on the timing sample.
- Quiet-machine guard of the timing pass (B-015, 2026-11-09; replaces the review_5b rule "rerun a timing run that
  started at a 1-minute load average above 1.5"). Reason: the night pass runs planners back to back, so its own
  previous run keeps the load average near 1.0 and the Mac's background adds more; all 11 load averages logged at
  part starts after 1-worker runs were 1.37 or more, 9 above 1.5, so the old rule would rerun most runs and sleep for
  hours (docs/BUGS.md B-015). New rule (scripts/phase5_run.py Guard): after every timing and profiled run the runner
  takes a `ps -A -o pid=,ppid=,time=` snapshot (about 0.016 s) and computes the CPU used by OTHER processes (all
  processes except the runner and its descendants, that is its mesh_astar children and the ps calls; a process that
  appeared in the window counts with all its CPU time) over the last 1 s or more (a rolling window of snapshots, so a
  short run is judged on the last second, not on its own few milliseconds). If that is above 1.0 core, the run is
  run again: up to 3 starts, 10 s apart, no wait after the last start, and only while the session's guard budget
  (time of reruns plus waits, 540 s per night session) lasts. A run that never got a quiet window, or came after the
  budget was used up, is kept with load_flag = 1; the analysis gives every timing result with and without flagged
  runs. Every timing row records loadavg_1m (kept as a field), load_retries, load_flag, and in stats_json
  runner_other_cores, runner_window_s and runner_guard_wait_s. Why 1.0 core, without a night measurement: in the
  calibration 3 other busy cores (condition B) moved the MeshA* / LBA* ratio by 5.7% (median 0.9431); if the effect
  grows about linearly with the other load, the 3% bound of rule P1 is reached at about 3 x 3 / 5.7 = 1.6 other
  cores, and 1.0 leaves a margin of 1.6. (The linear scaling is an assumption.) For reference, with the user working
  in the day (browser, video), other processes used 0.41 to 0.63 cores, measured with the same probe while a
  mesh_astar child of the probe ran (it was left out as it should be). Cost: 0.016 s per run plus at most 2 x 540 s of
  guard time, 0.35 h in all (in the budget).
- Repeats: option C (2 interleaved repeats, a third at once when the two differ by more than 5% of their mean, median
  of 3 or mean of 2) for LBA*, LBA*-strong, MeshA*. On resume (B-016) a job whose repeats 1 and 2 differ by more than
  5% and that has no third repeat gets it; at the start of every night pass the runner reports and first finishes
  every incomplete job from an earlier stop. LazyLBA* is not timed (counters only; it is a reference planner,
  not in the RQ2 test).
- Parts and hours (results/phase5prep_budget_summary.txt, scripts/phase5prep_budget.py plan14):
  day: D1 main grid, 4 planners, 4 counter-only instances per stratum 2.05 h; D2 LazyLBA* on the timing sample 1.48 h;
  D3 RQ1 at h-scale 0.99, w = 1, 3 planners, 5 per stratum 1.09 h; D4 sweeps A, B and Control C at w = 1, 6 per
  stratum 0.72 h; D5 correctness set 0.41 h; sum 5.75 h (2 niced workers; the 4-worker slowdown factor is assumed,
  so if the user loads the laptop more the day pass takes longer, with the same results).
  night: N1 timing pass 7.78 h; N2 profiled sample 0.41 h; N3 reserve for N0 reruns 0.50 h; N4 quiet-machine guard
  0.35 h; sum 9.03 h, so two nights (6.5 h, then about 2.5 h).
  Total 14.78 h (was 14.44 h before the B-015 guard cost was added).
- What was cut against option C (28.40 h): counter sample 100 -> 48 per map; timing sample 52 -> 32 per map; RQ1 at
  0.99 100 -> 20 per map; sweeps 100 -> 24 per map and w = 2 dropped; correctness set 20 -> 5 per map; profiled
  sample 3 -> 2 per stratum; LazyLBA* timing 1 repeat -> none. Kept: all 4 maps, K = 1..4, w in {1, 2, 5}, both
  baselines, the sweeps, RQ1 at both h-scales, the 180 s limit, the repeat scheme.
- Order of cuts if the real run goes above 15 h (pre-registered): (1) D4 sweeps 6 -> 4 per stratum; (2) N2 profiled
  sample -> 1 per stratum; (3) D3 RQ1 at 0.99 5 -> 3 per stratum. The timing sample (8 per stratum) and the counter
  sample (12 per stratum) are never cut. If N1 cannot finish, the runner goes instance by instance (all K and w of
  one instance before the next), so at a stop at most one instance is incomplete; a resume finishes it, and the
  Page test uses complete blocks only.
- Power loss (estimate; results/phase5prep_budget_summary.txt, Page z on the pilot, 10 blocks per (map, w), 4-worker
  times, exploratory, scaled by sqrt(blocks / 10)). With 32 timing blocks per map, 21 of the 24 RQ2 cells have a
  projected z above 2.87 (the first Holm step); 3 are at risk of "not shown at n = 32": Moscow_0_512 w = 5 against
  LBA* (projected z 2.74), AR0304SR w = 2 against LBA*-strong (2.74) and Moscow_0_512 w = 5 against LBA*-strong
  (1.96). At 52 blocks (option C) only the last one was below 2.87 (2.50). So the cut costs about two weak cells at
  large w; the w = 1 cells (projected z 7.6 to 9.0) are not at risk. A cell that does not reject is reported as "not
  shown at n = 32" with the median ratio per K and its bootstrap interval (7.9 above). The counter tests have 48
  blocks per map.
- Commands (scripts/phase5_run.py; plain-English steps in docs/PHASE5_RUNBOOK.md). Nothing has been started.
  Day (laptop in use, plugged in): `caffeinate -s -i /usr/bin/python3 scripts/phase5_run.py --pass day --workers 2 --nice 10`
  Night chunk (unattended, plugged in, lid open): `caffeinate -s -i /usr/bin/python3 scripts/phase5_run.py --pass night --max-hours 6.5`
  Progress: `/usr/bin/python3 scripts/phase5_run.py --pass status`; pause: `touch results/phase5_STOP` (running
  planner runs finish, no new one starts); resume: `rm results/phase5_STOP` and the same command.
  Day and night passes must not run at the same time. --out-dir DIR puts all runner files in DIR (for tests and
  smoke runs; the default results/ is unchanged). Stopping: STOP file, Ctrl-C, or `kill <runner pid>` (SIGTERM also
  stops the running mesh_astar child; a run stopped that way writes no row and is simply run again on resume).
- No pooling with the prep data: the calibration and pilot instances are inside the timing sample (nested by design),
  but rows from results/phase5_timing_calibration.csv, results/phase5prep_pilot.csv or any other phase5prep_* file
  are never pooled with Phase 5 rows (results/phase5_counter.csv, _timing.csv, _profiled.csv). The Phase 5 analysis
  reads only the three Phase 5 files.
## 8. "Same as upstream" (Professor change #4)

Definition (three levels):
- Level A, required, automatic. New binary, 2D mode (no `--speeds`): for every row of results/baseline_2d.csv, the result file must equal the Phase 0 raw file in results/baseline_2d_raw/ in every line except the time lines: solved, expansions, collision checks, cost, length, AOL, primitive sequence. Also the README example (w = 8) must give the Phase 0 numbers.
- Level B, required, automatic. 4D mode with K = 1 (`--speeds 1`, start and goal with v = 1, goal speed 1): (a) with data/base_control_set.txt and data/base_mesh_info.txt, and (b) with the Phase 2 generated K = 1 files, the same costs, expansions and checked cells as Level A. For (b), the generated K = 1 mesh file should be identical to data/base_mesh_info.txt (cmp). If the generator numbers configurations in a different order, (b) may differ in counters but not in costs; then that is reported, and (a) stays the hard check.
- Level C, information only. Against the paper's res/ files: costs and solved flags equal; counters may differ.

Why counters differ from the paper's files (tie-breaking). OPEN is a std::priority_queue ordered only by f (NodeCompare, src/KC_searching.cpp:150-157: `return n1->f > n2->f;`). There is no second key. When several nodes have the same f, which one is popped first depends on how the library's heap moves elements around, and the C++ standard leaves this open. Our build uses libc++ (Apple clang 17, results/env.txt), the paper's build used GCC with libstdc++, so ties come out in a different order. Different order means different nodes get closed first, so expansions and checked cells change, but the optimal cost cannot change. Evidence from Phase 0: MeshA* has many more ties than LBA*, because all moves inside a primitive cost 0 and its f often stays constant along a bundle (the code says so at src/KC_search_params.cpp:312-320), and indeed MeshA* expansions match upstream on only 6/40 instances at w = 1, against 29/40 for LBA* (STATUS.md). A smaller possible source: float rounding can differ between compilers (for example fused multiply-add), which can turn a near-tie into a different order. I have not measured this one.

## 9. CLI design and "never break 2D mode"

New flags (all optional):
- `--speeds K` (1..4). Turns on 4D mode. Then `--start "i j theta v"` (v in 1..K) and `--goal "i j theta v"` (v = 0 means any speed, 1..K fixed). The control set file must say `speed levels: K`.
- `--planner all|lba|lbastrong|lazylba|mesh` (default all: the current three planners in the current order LazyLBA*, LBA*, MeshA*; lbastrong only when asked).
- The time limit is checked in the same AstarSearch loop (include/KC_astar.hpp:104-131) that all planners share, so it works the same for every planner (review_2, spec change 5).
- MeshA* goal test with goal speed "any": at pop time, config -> abstract heading a (theta_by_initial_config) -> theta = a mod 16 (and v = a / 16 + 1 only when the goal speed is fixed) (review_2, spec change 6).
- `--time-limit S` (default 0 = no limit, the current behaviour).
- `--h-scale x` (default 1.0; 0 gives Dijkstra; for tests).
- `--stats-out FILE` (default none): writes the memory and status metrics of section 6.2 to a separate file, so the normal result files keep their exact format.

Example: `./mesh_astar --mode single --speeds 4 --map maps/AR0304SR.map --prim data/speed_K4_control_set.txt --mesh data/speed_K4_mesh_info.txt --start "340 151 3 1" --goal "350 152 15 0" --planner mesh --time-limit 60 --stats-out res/x_stats.txt --out-prefix res/x_ --weight 1`

How 2D mode stays safe:
- Without new flags, every code path computes exactly what it computes today: number of layers = 16, cost() = length (no `cost is:` line in the 2D files), h divided by 1.0 (exact), same push order. The only change on this path is the smaller bitset (same bits, smaller array).
- Benchmark mode stays as it is.
- Tests T1 (Level A) and the Phase 0 tests run on every Tester gate from Phase 4 on. A failing T1 blocks the gate.

## 10. Test plan and risks

### 10.1 Tests the Tester can implement (tests/, plain unittest)
- T1 2D regression (Level A): rebuild, rerun all 80 (instance, weight) pairs of results/baseline_2d.csv and the README example; compare with the Phase 0 raw files, ignoring time lines.
- T2 K = 1 equivalence (Level B, both variants).
- T3 Numbering tool on the base set reproduces data/base_mesh_info.txt.
- T4 4D control set, for each K: number of primitives as in results/phase1_primitive_stats_step0.25.txt (384, 1416, 2400, 3312); every primitive has |v' - v| <= 1; turning rule holds; cost == 2 L / (s_v + s_v') (and == L for K = 1); keys (a, di, dj, a') unique; trace and length identical to the source geometry; ID formula of 2.5.
- T5 4D mesh info, for each K: 16 K initial configurations; config count <= 880 K; every next ID exists; prim_id >= 0 exactly when the successor is initial, and then the primitive really ends at that shift; Finals shifts match the traces.
- T6 Heuristic: for every 4D primitive, c >= 0.99333 x chord / s_K (consistency of the scaled h). With factor 1.0, exactly 28 primitives per K must fail, and they must be the v = v' = K copies of the 28 straight primitives (section 1.4).
- T7 RQ1, MeshA* cost == LBA* cost at w = 1, >= 200 random instances per K (K = 1, 2, 3, 4), seed 8704.
  Instances (written to tests/data/ with the seed, so they can be rerun): 100 per K on 64 x 64 crops of the 4 paper maps (25 per map): crop corner uniform over the map, start and goal cells uniform over the free cells of the crop, theta uniform in 0..15, start speed uniform in 1..K, goal speed "any" for half of them and uniform in 1..K for the other half. Plus 100 per K that are short paper instances: scen lines of the 4 maps with scen distance <= 30 (25 per map, uniform), headings from the upstream w = 1 file, start speed uniform in 1..K, goal any speed. Unsolvable ones are kept.
  Runs: LBA*, LazyLBA*, MeshA* at h-scale 0.99 and 1.0; Dijkstra (h-scale 0) on the 100 crop instances.
  (Phase 3, as run by the Tester: tests/run_t7.py, 232 instances per K, seed 8704, LBA*, LBA*-strong and MeshA* of the Python prototype, which has no LazyLBA*; paper instances were chosen by upstream cost <= 30, not scen distance <= 30; numbers in results/tester_phase3_t7_summary.txt. LazyLBA* joins T7 in Phase 4, in C++.)
  Pass rule: (a) the solved flag is the same for all planners and settings; (b) at h-scale 0.99, for every solved instance |c_MeshA* - c_LBA*| <= 1e-5 x c_LBA*, same for LazyLBA*, and the same against Dijkstra; (c) at h-scale 1.0, any instance that breaks (b) must pass (b) at 0.99 and must be within 1.00672 x the Dijkstra or 0.99 cost (section 4.1); the count of such instances and the worst measured ratio are reported (no expected value: Phase 3 found a real case, ratio 1.001443, results/phase3_hscale_case.txt; the pass rule is the 1.00672 bound). Why 1e-5: g is float32 (about 7 significant digits, relative step 6e-8); a path has at most a few hundred primitives, so two different equal-cost paths summed in float32 can differ by about 1e-5 relative in the worst case; a real difference in optimal cost is at least the difference between two primitive costs, which is far larger.
- T7b Python prototype vs C++ (Phase 3): the 100 crop instances of T7 for every K at w = 1 and h-scale 0.99, plus the 40 Phase 0 baseline instances for K = 1. Compared fields: solved flag (must be equal), path cost (relative difference <= 1e-4, because Python sums in double and C++ in float32), and the cost of the C++ path recomputed in Python from its primitive IDs (relative <= 1e-4). Also: the Python mesh numbering gives the same configuration count and the same transition table as the mesh file used by C++ (T3). (Phase 3 update: expansions, checked cells and the primitive sequence ARE compared too, exactly, because the prototype copies the libc++ heap and the float32 order, section 13 item 2; at K = 1 it matched the C++ baseline on 80 of 80 rows. Only the paper's GCC files keep the section 8 tie-breaking caveat. Plan for Phase 4 (review_4 change 4): run the expensive instances in C++ and Python only on a bounded subset with a time limit.)
- T8 Path check (all solved T7 and T16 instances and a Phase 5 sample): from the primitive IDs, rebuild the path; the first primitive starts at the start state including the start speed; consecutive primitives connect (end state = next start state, including speed); speed changes by at most 1 per primitive; all trace cells free and inside the map; sum of costs = reported cost (relative 1e-5); the last state is in the goal set (and has the goal speed when it is fixed).
- T9 Weighted bound: for w in {2, 5}, cost <= w x (w = 1 cost) on every instance.
- T10 Determinism: same command twice gives identical counters.
- T11 CLI errors: `--speeds` with a 3-integer state, v out of range, K not matching the file: clear error, non-zero exit.
- T12 Time limit: a hard instance with `--time-limit 0.01` gives status timeout, exit 0, and is not counted as solved.
- T13 Memory metric: bitset_bytes equals the formula; peak_live_nodes > 0.
- T14 No em dash (exists already).
- T15 The Wilcoxon, bootstrap, Page's L and b* (bisection) code give the textbook answer on small worked examples.
- T16 Unsolvable instances (B-005 (1)), for each K = 1..4 and w in {1, 2}, seed 8703:
  (a) walled goal: a 64 x 64 empty map with a closed square ring of obstacles (1 cell thick, inner side 9) around the goal cell; start outside the ring; 5 random starts and headings per K;
  (b) start pocket: the same ring around the start cell, goal outside; 5 per K;
  (c) real ones: the upstream-unsolved paper instances of Phase 0 (AR0304SR 1584 and 3438, ht_0_hightown 272, 874, 1468, 1469, 2064, 2152, 3207, 4179) with start speed 1 and goal any speed. They must stay unsolved for every K, because solvability does not depend on K (section 7.2).
  Expected for LBA*, LazyLBA* and MeshA* (and the Python prototype in Phase 3): `Solved: No`, `Path Cost: -1`, empty primitive sequence, exit code 0, no timeout (with no time limit). For (c), and for any instance where the ring makes the reachable region small, LBA* and MeshA* must agree on Solved: No.

- T17 LBA*-strong (section 7.6): on the T7 instances, same solved flag and same cost (relative 1e-5) as LBA*, checked cells <= LBA*'s; with K = 1 only the check order differs.
- T18 Memory metrics (section 6.2): fixed_table_bytes, bitset_bytes and search_memory_bytes are printed separately and match their formulas on one small instance; closed_count equals closed_count_initial + closed_count_noninitial.

### 10.2 Risks
- R1 numpy and scipy are not installed, so the upstream Python tools cannot run. Plan: standard-library-only scripts. (Phase 2: closed. numpy, scipy and matplotlib are installed in the project venv .venv/, versions in requirements.txt and results/env.txt. The Phase 2 tools still use only the standard library; only the plots need the venv.)
- R2 Python recursion depth in the numbering DFS (it walks into other bundles through initial successors). Plan: raise the limit or make it iterative, and test T3. (Phase 2: closed. Limit 20000, largest depth reached 524, results/phase2_build.log.)
- R3 Stored lengths slightly below the chord (section 1.4): tiny inadmissibility. Plan: T6, T7 with `--h-scale`.
- R4 float32 g values and ties: costs equal only up to rounding. Plan: relative tolerance 1e-5.
- R5 Runtime at K = 4 on Labyrinth (the upstream w = 1 median is already 5.485 s for LBA* on Labyrinth on the authors' machine, results/phase1_upstream_runtime_summary.txt). Plan: time limit, pilot, N rule.
- R6 Fairness: the copies share traces, which helps MeshA*. This is the real structure of the speed problem, not a trick, but I will say it clearly. Also, upstream LBA* checks the whole trace before it checks if the end state is closed (src/KC_search_params.cpp:128-132), which inflates its checked cells. I keep the upstream baseline for comparability with the paper and, since review_2, also run LBA*-strong (section 7.6) in the main Phase 5 grid, so the speedup is never reported only against a weak baseline.
- R7 kappa_max is a numerical estimate; a geometry near a threshold could flip. It is deterministic and recorded, and only the order matters.
- R8 Memory: MeshA* bitset up to about 346 MB on Labyrinth at K = 4 with 4 workers: fits in 36 GB (results/env.txt).
- R9 Timing noise from efficiency cores and parallel runs. Plan (Phase 5 prep, measured): 1-worker timing pass with 3 interleaved repeats, parallel counter pass, wall / CPU and getrusage fields per run (7.8, 7.9).
- R10 K = 1 identity of generated files may fail if numbering order differs. Plan: Level B (a) as the hard check. (Phase 2: closed. Both generated K = 1 files are byte-identical to the base files, so Level B (a) and (b) use the same bytes.)
- R11 Acceleration simplification (section 2.3).
- R12 b(K) grows only from 50.00 to 51.75 between K = 3 and 4, so the RQ2 signal may be flat there. Plan: report b(K) and per-level b next to the speedup.

### 10.3 Improvement ideas for Phase 6 (RQ3, not part of the base)
Group copies in Finals by end cell and sort by cost (cheaper heuristic per node); turn on the upstream "corridor skipping" successor version (src/KC_search_params.cpp:306-404); LBA* closed check before trace check; tie-breaking toward larger g in 4D mode only; a speed-aware admissible heuristic (time to the goal when you can only speed up one level per primitive); compact closed set (hash set) for MeshA* if the bitset grows too much.

## 11. Why LBA* and MeshA* costs differ at w = 8 but not at w = 1 (Professor change #5)

README task on Labyrinth, start (124, 180, 4), goal (631, 742, 0):
- w = 1: LBA*, LazyLBA* and MeshA* all cost 1267.14 (results/phase1_readme_task/w1/, run in Phase 1).
- w = 8: LBA* and LazyLBA* 1501.56, MeshA* 1604.46 (results/phase1_readme_task/w8/, copied from res/phase0/). That is 118.5% and 126.6% of the optimum, both far below the guarantee 8 x 1267.14 = 10137.12.

Plain explanation. Weighted A* only promises "at most w times the optimum" (AIMA 3.5.4). Inside that range, which path it returns depends on which nodes look best during the search, and that depends on the search graph and on h. At w = 1 both costs are within 1.00672 x C* (section 4.1), and with h-scale <= 0.99333 both are exactly optimal, so they must agree (Theorem 4). This README run uses the upstream h (h-scale 1.0), so here the equal costs are observed, not proved; T7 measures how often they differ (pre-registered reporting in 7.5; Phase 3 found one instance where both were above C*, but still equal to each other). At w = 8 they are two different searches:
- LBA* evaluates h only at the end of each primitive: f = g + 8 x d(end) / 1.
- MeshA* evaluates h at every cell, and its h for a cell inside a primitive is the primitive's own cost plus the distance from its end (Definition 7). The code multiplies that whole value by w (src/KC_search_params.cpp:566-568), so the remaining primitive cost is also multiplied by 8. So MeshA* judges partial primitives much more greedily and drops them earlier. That is why it is faster at w > 1, and also why its paths get worse faster as w grows. The paper says the same (section "Empirical Evaluation", and Table 2: for example on Labyrinth at w = 10, LBA* 112.3% and MeshA* 128.6% of optimal).

## 12. Phase 2 summary: files and what changed in this design

Files (all regenerated by `python3 "tools/Speed primitives/build_all.py"` in about 3 s, no random numbers; sha256 of each file in results/phase2_counts.csv):
- Main: data/speed_K{1,2,3,4}_control_set.txt and data/speed_K{1,2,3,4}_mesh_info.txt. The K = 1 pair is byte-identical to data/base_control_set.txt and data/base_mesh_info.txt.
- RQ2 sweeps and the step 0.5 sensitivity sets (section 7.7, 2.2): data/sweeps/speed_K4_omega{0.75,1.5}_*, speed_K4_changeL{6.5,8}_*, speed_K{2,3,4}_step0.5_*. Together they are 59,862,382 bytes (the 8 main files are 24,560,537 bytes), so data/sweeps/ is in .gitignore; Phase 5 regenerates them with the command above (the validator and the sha256 values show they are the same files).
- Checks: scripts/phase2_validate.py (results/phase2_validate.txt), counts: scripts/phase2_counts.py (results/phase2_counts.csv, results/phase2_counts_vs_phase1.txt), plots: scripts/phase2_plots.py (images/phase2/).

Design changes in Phase 2 (each one is also marked "(Phase 2)" in its section):
1. K = 1 files have no new lines (2.6), so the K = 1 identity is byte for byte. T4 expectation for K = 1 changed accordingly.
2. Exact file names: data/speed_K{K}_control_set.txt and data/speed_K{K}_mesh_info.txt (section 9 example updated; Phase 1 wrote data/speed/K4_...).
3. Four header lines instead of one (2.6): speed values are stored so the C++ code does not need to repeat the speed formula; omega and the Sweep B parameter are stored so a file can be checked on its own.
4. Real configuration counts replace the bound for planning (3.3). MAX_CONFIGS must hold 3512 (largest set, Sweep A omega x 1.5); reading the count from the file (RECON.md section 6 row 1) remains the plan.
5. The sweep b values come from the generated files, not from an extended Phase 1 script (7.7).
6. The tool lives in tools/Speed primitives/ (RECON.md section 6 row 13 said scripts/).

## Oral exam notes, Phase 0 (answers to review_1.md questions, in my own words)

Q1. Why equal costs at w = 1 but 1501.56 vs 1604.46 at w = 8?
At w = 1 both return a cost within 1.00672 x C* (section 4.1), and with h-scale <= 0.99333 (consistent lattice heuristic) both return exactly the optimal cost, and Theorem 4 says the optimal cost is the same in both graphs (1267.14 for this task). At w = 8 weighted A* only promises a cost between C* and 8 C*. Many paths are inside that range. Which one you get depends on the order in which nodes are expanded. LBA* looks at h once per primitive; MeshA* looks at h at every cell, and its h already includes the cost of the primitive it is in, times w. So the two searches are guided differently and stop at different good-enough paths. Both are well inside the bound.

Q2. What is an extended cell?
It is a grid cell plus a list of the primitives that pass through that cell and how far along each one is: u = (i, j, Psi), Psi = {(prim, k)}. A lattice state (i, j, theta) is a cell plus one heading, and expanding it means trying all 24 whole primitives. An extended cell is one step of a whole bundle of primitives that so far went through the same cells. If the cell is blocked, all those primitives die with one check. The special "initial" extended cells, where Psi holds all primitives that start with heading theta, are exactly the lattice states. Same optimal cost because every primitive path becomes a cell-by-cell mesh path with the same cost and the same cells, and back (Theorems 2 and 3); costs are only paid when a primitive ends, and Lemma 1 says that cost is well defined.

Q3. Why do counters differ from upstream while costs match?
The priority queue orders only by f; there is no tie-breaking rule. When many nodes have the same f, the standard library heap decides the order, and Apple's libc++ and GCC's libstdc++ do it differently. So different nodes are expanded first, which changes expansions and checked cells, but A* with a consistent heuristic always returns an optimal path, so the cost cannot change. MeshA* has many more ties (zero-cost moves inside primitives), which is why its counters match upstream much less often (6/40 vs 29/40).

Q4. MeshA* expands about 6 times more nodes but is faster. Why, and what changes with speed?
Total time is about (number of expansions) x (work per expansion). An LBA* expansion handles 24 whole primitives and checks all their cells (that is why LBA* checks about 26 million cells on average on the solved baseline instances, MeshA* about 1.6 million, results/baseline_2d_summary_solved_only.txt). A MeshA* expansion handles one cell: at most 8 neighbours, one cell check each, a table lookup. So MeshA* does many cheap steps instead of few expensive ones. With speed levels the number of primitives per state grows (24 to 51.75 mean, section 1.6), so the LBA* expansion gets about twice as expensive, and copies of the same curve are checked again and again. MeshA* still moves one cell at a time and checks shared cells once. But its heuristic loops over more primitives per cell, and there are more configurations. So I expect the speedup to grow with K, but not without limit; that is exactly RQ2.

Q5. Is the heuristic admissible and consistent? What does each buy? What about w > 1?
Yes (section 1.3): a primitive's length is at least the straight line between its ends, and the straight-line distance obeys the triangle inequality, so h(s) <= c(s, s') + h(s'), and at the goal h = 0. One honest caveat: 28 stored lengths are up to 0.67% shorter than the straight line because of the fitting tolerance, so strictly it is consistent only after scaling by 0.99333. Admissible buys optimality of A* when duplicates are handled by reopening; consistent buys more: the first time a state is expanded it already has its best cost, so a graph search that never reopens (our code) is still optimal (AIMA 3.5.2). With w > 1, w x h is no longer admissible, so optimality is lost, but the cost stays within w times the optimum (AIMA 3.5.4), also without reopening for a consistent h (Chen and Sturtevant 2021, cited by the paper). For our code the exact statement, including MeshA*'s dynamic heuristic, is section 4.1: cost <= w x max(1, x / 0.99333) x C* for h-scale x.

## Oral exam notes, Phase 1 (answers to review_2.md questions, in my own words)

Q1. A straight primitive with L slightly below its chord, at v = v' = K, pointing at the goal.
Say the chord is 8 and the stored length is L = 7.9903. Pointing at the goal means d(s) = 8 + d(s'). The edge cost is c = L / s_K, because both speeds are the top speed. Then h(s) - h(s') = 8 / s_K, but c = 7.9903 / s_K is smaller, so h(s) > c + h(s'): consistency breaks by 0.0097 / s_K. With h-scale 0.99 the drop in h is 0.99 x 8 / s_K = 7.92 / s_K, which is below c, because every stored length is at least 0.99333 times its chord. Every other speed pair of the same geometry is fine because its average speed is at most s_K - 0.125, so its cost is at least L / (s_K - 0.125). Since (s_K - 0.125) / s_K <= 0.93 < 0.99333 (for K >= 2), that cost is already bigger than chord / s_K. For K = 1 there is only the one pair, (1, 1).

Q2. LBA* at h-scale 1.0: cost <= 1.00672 x C*, without reopening. And why not the same short argument for MeshA*.
For LBA*, h = d / s_K = (1 / rho) x h_rho, and h_rho is consistent. So LBA* is weighted A* with weight 1 / rho on a consistent heuristic. Proof idea (section 4.1 with no corridor cells): by induction, every closed state has g <= (1 / rho) g*. For a not-closed state y on an optimal path, the first not-closed state n on that path has a closed parent with good g, so f(n) <= (1 / rho) g*(y) + h(y). The popped y has f(y) <= f(n), so g(y) <= (1 / rho) g*(y). This works because h only drops by at most (1 / rho) x the edge cost, and the edge cost is positive. MeshA* has zero-cost edges from an initial cell to its first corridor cell. On such an edge h_M can drop (the straight copy of Q1 inside h_M), and with c = 0 there is nothing to absorb the drop, so "f never drops more than (1 / rho) x c" fails. My proof avoids this: it never compares h along an edge. It picks a witness node on the optimal path and bounds its f through its own on-path endpoint, using that all corridor cells share the g of their start cell and that h at initial cells is the plain lattice heuristic. That gives the same bound, 1.00672 x C*, for MeshA*.

Q3. If LBA* checks each geometry once per expansion, what happens to the speedup?
I predict that the speedup still exists but grows much less with K, maybe not at all. Most of the growth of b from 24 to 51.75 is speed copies with the same trace. LBA*-strong checks such a trace once, so its collision work grows with distinct geometries (18 to 24 per state), not with copies. What LBA*-strong still pays per copy is the heap work (each copy is a separate state pushed into OPEN), and MeshA* pays that too at the end cells. So what is left of MeshA*'s advantage would come from its real idea: judging bundles cell by cell and dropping them before the whole primitive is checked (paper "On The Efficiency Of MeshA*"). If the growth disappears, the honest conclusion is: MeshA*'s extra gain with speed was trace sharing, which a lattice planner can copy.

Q4. Theorem 4 with a = (v - 1) x 16 + theta; duplicate keys; the goal test.
With a, the 4D problem is the paper's problem with 16 K headings; I check assumptions P1 to P6 (section 5). If two different speed pairs gave the same key (a, di, dj, a'), assumption P3 (at most one primitive between two states) would break. Then Lemma 1 fails: the cost of a transition into an initial cell is no longer unique, and the path rebuild (prim_between_states map) could return the wrong primitive, so the reported cost and the rebuilt path could disagree. With goal speed "any", the goal test takes the popped node, checks it is an initial cell, maps its configuration to a, then to theta = a mod 16, and checks the cell and theta; the speed is ignored. It must be done at pop time: when a node is generated its g may not be the best yet; A* only guarantees the bound for the node it pops with the smallest f. Testing at generation could return the first, more expensive, path that touches the goal.

Q5. K = 4 with h = d / 1.75, but every start is at speed 1.
The true cost from a slow start is larger than "fly at 1.75 the whole way", so h is further below the true cost than at K = 1 (0.571 times the K = 1 heuristic). A weaker heuristic lets more nodes have f below the optimal cost, so both planners expand more; in AIMA 3.6.1 terms the effective branching factor b* goes up. h comes from a relaxed problem (AIMA 3.6.2): no obstacles, no turning or speed rules, straight line at top speed; its exact cost is d / s_K, which is why it is admissible and consistent. To separate this from the branching effect I run Control C (K = 1 with h-scale 1 / 1.75: same graph, weak heuristic) and the fixed-K sweeps A and B (same heuristic, different b), and report b* for each (section 7.7).

## Oral exam notes, Phase 2 (answers to review_3.md questions, in my own words)

Q1. The witness proof on the board (MeshA*, w = 1, x = 1.0), and where reopening or decrease-key would break it.
Here lambda = 1 / rho, so W = 1.00672. Claim: every initial cell is closed with g <= W g*. Start: OPEN = {s}, and s is its own witness, f(s) = h_L(s) <= W g*(y) + h_L(y) by consistency of the scaled lattice heuristic. Step: for a goal-side state y not yet closed, walk its optimal path P from the start. Let b be the last closed initial cell on P and b' the next one. b was expanded with g(b) <= W g*(b). Its corridor towards b' was pushed cell by cell; the last closed corridor cell m_t pushed m_(t+1) (or the jump pushed b'), and that node is still in OPEN, because nodes only leave OPEN by being popped. That node is the witness: its g is g(b), and its h is at most c_p + h_L(b'), because b' is free and not closed so the 1e9 rule did not remove it. Adding up along P gives f(witness) <= W g*(y) + h_L(y). When y itself is popped, f(y) <= f(witness), so g(y) <= W g*(y). At the goal h = 0, so the goal cost is <= W C*.
With a decrease-key that can delete a node without popping it, the sentence "a pushed node leaves OPEN only by being popped" is false: the witness could disappear while its state is still not closed, and nothing else on P would be in OPEN. With reopening, the proof itself does not break (it never needs a closed state to stay closed), but F1 does: a reopened initial cell b would be expanded a second time with a new g, so corridor cells of b would exist with two different g values, and the code's "throw away closed duplicates at pop" would no longer match the proof's picture. So reopening would need F1 to be redone, and decrease-key would need F2 to be redone.

Q2. Why F1 needs one start cell per non-initial extended cell.
Take u = (i, j, Psi) and any pair (p, k) in Psi. Primitive p is at the k-th cell of its trace, so it started at (i, j) minus the k-th trace offset of p, with p's start heading. A configuration holds primitives of only one bundle (checked on all files in Phase 2), so every pair gives the same start state b. So u can only be generated while walking the corridor of b, and b is expanded once, so u always carries g(b). If two initial cells b1 and b2 could reach the same u, u might first be pushed from b2 with a larger g, popped and closed with that g; then the copy from b1 with the smaller g would be thrown away as a closed duplicate. The witness on b1's path would then have a larger g than g(b1), and the bound g(n) <= W g*(b1) in the proof would fail.

Q3. Finals rows grow 9.2 times, configurations 3.85 times. Where from, who pays, and the effect on RQ2.
A configuration has one Finals row per primitive inside it. Speed copies of one geometry travel together, so they do not make new configurations, but each copy is its own Finals row (different end speed, different cost). At K = 4 a middle speed level has up to 3 copies of every geometry, so the lists get about 3 times longer, on top of 3.85 times more configurations. MeshA* pays this in every heuristic call on a non-initial cell, because h is a minimum over the whole Finals list. LBA* never sees Finals: its heuristic is one distance per pushed state. My prediction: the speedup of MeshA* still grows from K = 1 to K = 2 (LBA* checks every copy's trace), but less than the growth of b suggests, and it may flatten or drop from K = 3 to K = 4, where b barely grows but Finals keeps growing. The counters of section 6.3 will show this directly.

Q4. Why a K = 1 file has no header, and what happens to a K = 2 file that lost one `cost is:` line.
No header so that the generated K = 1 file is the paper's file byte for byte; the 2D loader needs the no-header case anyway. A K = 2 file with one lost `cost is:` line is rejected: the rule is per file, and a header file must have all three new lines in every block (number_configurations.py stops with an error, and the Phase 3 and 4 readers must too). Defaulting to cost = length would be wrong for every speed pair except (1, 1): for example a primitive at speed 1.25 to 1.25 really costs L / 1.25, so its cost would be 25% too high. Then the search optimises a different cost function than the one in the proof: the C* we claim to reach is not the C* of the model, and an edge with a too-high cost can make A* skip the truly optimal path, so the "optimal" result would be wrong without any warning. Too-low costs would be worse: they would also break the consistency of the lattice heuristic, which the whole 4.1 proof rests on.

Q5. Sweep B: what changes with b, and what if LBA*-strong is flat.
In Sweep B the geometries and the configurations are fixed (21.25 and 3384); only the number of speed copies changes. For MeshA*, the corridor walk and its collision checks are the same (copies share their trace); what changes is the number of initial successors pushed at the end cells, the transition rows with prim_id >= 0, and the Finals length, so the heuristic work. For upstream LBA*, every copy's trace is checked again, so its work grows with b. For LBA*-strong, the trace of a geometry is checked once, so only the heap work for the copies grows. If LBA*-strong's runtime is flat across Sweep B, then the copies cost almost nothing for a careful lattice planner, and any MeshA* speedup trend across Sweep B against upstream LBA* comes from upstream LBA*'s repeated trace checks, not from the mesh idea. That would be an important, honest finding for RQ2.

## 13. Phase 3 notes: what the Python prototype fixed or added (Student, 2026-11-06)

1. Float32 order of the lattice heuristic (new detail, needed by Phase 4). The design says h_L = x d / s_K but did
   not fix the float32 evaluation order. The prototype uses d = sqrtf((float) dist_sq), then h_L = (x * d) / s_K with
   every step in float32, then f = g + w * h (float32). With x = 1 and K = 1 this is exactly the upstream sqrtf value.
   The Phase 4 C++ code must use the same order, so that T7b can compare counters and not only costs.
2. Counters can be compared with C++, not only costs (change to T7b). Section 8 says expansions differ because of
   tie-breaking in the heap. The prototype copies the libc++ heap moves (push_heap: sift up; pop_heap: Floyd sift
   down, then sift up) and the float32 rounding, and with K = 1 it reproduces the Phase 0 C++ baseline exactly:
   same expansions, same checked cells and the same primitive sequence (results/phase3_k1_equivalence_summary.txt).
   So T7b can also compare expansions and checked cells between Python and the Phase 4 C++ binary (both built with
   libc++). It still cannot compare with the paper's GCC files (section 8 stays true for those).
3. Reader checks beyond the 2.6 contract (all stop with an error, none fills in a default): speed values must be
   strictly increasing (so s_K is the top speed, which the heuristic proof uses); every collision trace starts at
   (0, 0), ends at the goal shift and is a chain of 8-neighbour cells (P6); no two primitives share a key
   (a, di, dj, a') (P3); every Finals row of a non-initial configuration matches its primitive (end heading, step k,
   remaining shift); every transition row with prim_id >= 0 leads to the initial configuration of that primitive's
   end heading, and prim_id = -1 never leads to an initial one. All 14 data files pass.
4. Scope of the prototype: LBA*, LBA*-strong and MeshA* only; no LazyLBA* (not needed for T7b, which compares with
   C++). Time limit in Python is wall time (`--time-limit`), the C++ one stays CPU time (7.4). Goal tolerance is
   R = 0, A = 0 only (the setting of section 4.1).
5. Python runtimes are never reported as results (review_4). They are used only to size test runs. In pure Python one
   heap push, one f32() call and one cell check cost about the same, while in C++ the heap and float math are cheap
   compared with memory access, so a Python time ratio says nothing about the C++ ratio. Counters (expansions,
   checked cells, finals_entries_scanned) do not depend on the language and may be discussed.
6. Profile (results/phase3_profile.txt, scripts/phase3_profile.py; AR0304SR, start 340 151 3 1, goal 350 152 15 any,
   w = 1, h-scale 0.99). Python is about 49 times slower than C++ on the slowest K = 1 row (AR0304SR 3438: Python MeshA*
   142.2 s, C++ 2.90 s): a constant factor of pure Python, not a complexity bug. At K = 4 MeshA* spends 61.7% of its
   profiled time inside heuristic(), the Finals scan (the Professor measured 64% on his own run); LBA* spends most of
   its time in the trace loop of expand() and about 30% in the heap (push and pop_best). This is an RQ2 hypothesis
   for the Phase 4 C++ counter heuristic_time_s and an input for Phase 6 (group copies in Finals), not a result.
   The prototype must not be sped up in a way that changes the float32 order or the heap order.
7. Weight. The 4.1 bound needs w >= 1, so run4d.py refuses --weight below 1 (exit 2); Dijkstra is --h-scale 0. The
   Phase 4 C++ CLI must refuse w < 1 in 4D mode too (2D mode keeps the upstream behaviour).
8. Proof contract mapping (review_4 change 5). Python column from Phase 3, C++ column filled in Phase 4 (the 4D
   C++ code is src/KC_speed4d.cpp; the 2D upstream code is unchanged and keeps the line numbers of 4.1). The Tester
   re-checks every row on both.

| # | Contract item (4.1) | Python (Phase 3) | C++ 4D mode (Phase 4, src/KC_speed4d.cpp) |
|---|---|---|---|
| 1 | No dynamic rule on initial cells | Py_Mesh4D.py:70-72 (initial cell: w h_L only); :94-95 (should_prune never prunes an open initial cell) | MeshPlanner::heuristic :1098-1102 (initial cell: w x h_L, no Finals scan); should_prune :1142-1144 (closed check first, then `return false` for an initial configuration) |
| 2 | Dynamic rules only remove blocked or closed endpoints | Py_Mesh4D.py:80-83 (1e9 rule), :100 (prune), :120 (jump count): all "is_free and not in closed" | valid_end :1094 (is_free and not closed), used by the 1e9 rule :1111-1115, the prune scan :1136 (called by should_prune :1146) and the jump count :1159 (jump_scan) |
| 3 | OPEN loses nodes only by pop | search4d_core.py:72-121 (LibcxxHeap: push and pop only), :239-247 (pop_best drops closed duplicates) | std::priority_queue :671 (push and pop only, comparator :662 = upstream NodeCompare); Tree::pop_best :711-720 drops closed duplicates |
| 4 | No reopening, CLOSED only grows | search4d_core.py:249-250 (close: set.add only; nothing removes) | Tree::close :729-740 (bits OR-ed in at :732; no code clears a bit) |
| 5 | Goal test at pop, initial cells only, R = 0 | search4d_core.py:280 (test right after pop); Py_Mesh4D.py:158-162; Py_LBA4D.py:30-31; is_goal_heading :207 | astar :846 (test right after pop, before expand); MeshPlanner::is_goal :1183-1187 (non-initial cells are never goals); LatticePlanner::is_goal :938-941; goal_heading :772-775 (same cell, theta = a mod 16, speed only if fixed) |
| 6 | Corridor g = g of start cell; jump adds full primitive cost | Py_Mesh4D.py:62 (rows with prim -1 cost 0.0), :142 (jump: g + cost32 of the primitive), :154 | table cost 0.0f for prim -1 :1087; jump :1215 (g + float cost of the whole primitive); table rows :1233 |
| 7 | Same h_L = x d / s_K for LBA* and MeshA* initial cells | search4d_core.py:188 (h_lattice); used by Py_LBA4D.py:90, :162 and Py_Mesh4D.py:72, :166 | h_lattice :764-770 (one function), used by LatticePlanner :933 and :957 and MeshPlanner :1100 and :1112 |

   (Line numbers updated in the Phase 5 prep (2026-11-07) after the timer, rusage, memout and error-catch edits;
   the code of every row is unchanged, only moved; the Finals loops of should_prune and of the direct jump are now
   the functions prune_scan and jump_scan with the same statements. If a later phase edits the file, the Tester
   re-reads them.)
9. Phase 4 deviations from this design (Student, Phase 4):
   - 2D mode keeps the upstream 1200 x 1200 x 1800 closed bitset (B-001 is still true for 2D). Only the new 4D code
     (any K, also --speeds 1) uses the bitset sized from the map and the layers (6.2 step 1). Reason: the hard rule
     that 2D mode stays upstream in results and timing; the K = 1 runs of Phase 5 go through --speeds 1 anyway.
   - The 4D code is a separate module (src/KC_speed4d.cpp, include/KC_speed4d.hpp), a port of the Python prototype,
     not a change of KC_search_params.cpp. Upstream files changed: src/KC_testing.cpp (new flags, dispatch to 4D,
     a reader-contract check before the 2D loaders) and the Makefile (one new object). So "--speeds 1 equals 2D"
     compares two separate implementations, which makes T2 a stronger check.
   - --planner all in 4D mode runs LazyLBA*, LBA*, LBA*-strong and MeshA* (section 9 said "lbastrong only when
     asked"). Names: lba, lba_strong (also lbastrong), lazylba, mesh. Phase 5 runs one planner per process.
   - In 2D mode the 4D-only flags (--planner, --time-limit, --h-scale, --stats-out, --profile-heuristic) are refused
     with exit 2, so 2D mode cannot drift from upstream. 2D mode accepts any weight, as upstream; 4D mode refuses
     w < 1 (item 7 above).
   - 2D mode now runs the 2.6 reader contract on the control set and mesh file before the upstream loaders (exit 2 on
     a header file, speed lines in a base file, or a broken mesh file). Valid upstream files load exactly as before.
   - LazyLBA* in 4D stores the primitive index in the node for its pop-time check instead of the upstream std::map
     lookup; same primitive, same checked cells, only faster.
   - heuristic_time_s is measured only with --profile-heuristic (wall clock around every heuristic call, 6.3);
     without the flag it is written as -1. (Phase 5 prep: also prune_finals_time_s, jump_finals_time_s, the timer
     overhead and corrected values, 7.8 rule P4. New fields in every stats line: user_time_s, sys_time_s,
     peak_rss_bytes, context switches, page faults, setup_time_s, load_time_s, mem_estimate_end_bytes. New flag
     --mem-limit-mb (status memout). Any planner exception other than a reader error now gives status "error",
     a stats line and exit code 3 instead of an abort.) The counter "pruned" of the task list is named pruned_successors (as in
     the prototype).
   - --out-prefix - writes no result files (batch runs use --stats-out only).

## Oral exam notes, Phase 3 (answers to review_4.md questions, in my own words)

Q1. astar() in search4d_core.py.
Each loop pass counts one step, pops the best node whose state is not closed, tests the goal, generates the
successors, pushes them, and only then closes the popped node. Goal test at pop, not at push: when a goal state is
first generated its g may not be the best yet; A* only promises the bound for the node with the smallest f, which is
the one it pops (with a consistent h, the first pop of a state has its best g). Testing at push could return the first,
more expensive path that touches the goal. Closing after the successors is a copy of the C++ StepAstar order; it
matters for the counters (during successor generation the current node is not yet closed, so the heuristic and the
pruning see the same CLOSED as in C++), not for the cost. pop_best throws away every popped node whose state is already
closed (a duplicate pushed earlier with a worse or equal g) and returns the next one; nothing is ever reopened. These
lines satisfy contract items 3 (nodes leave OPEN only by pop), 4 (no reopening, CLOSED only grows) and 5 (goal test at
pop).

Q2. Why the libc++ heap and float32 matter for expansions but not for costs.
With h-scale <= 0.99333 every correct A* run returns the optimal cost, whatever order it uses among nodes with equal
f. But which of the equal-f nodes is popped first decides which states get expanded, so the expansion count, the
checked cells and even the returned path can change. Schematic example (a made-up graph, not our control set): the
goal can be reached by A -> B -> G or by A -> C -> G, both with cost 2, and B and C get the same f. A heap that pops B
first returns the path through B and may never expand C; one that pops C first returns the path through C. Same cost,
different path, different expansion count. To get the same counters as C++ I
must break ties the same way: same f values (so float32, the C++ type) and the same heap moves (libc++ push = sift up;
pop = move the hole from the root down to a leaf by always taking the better child, put the last element into the
hole, sift it up). Double rounding: a double has 53 bits, a float 24. For +, -, *, / and sqrt of float32 inputs, the
exact result rounded to double and then to float equals the exact result rounded to float directly, because
53 >= 2 x 24 + 2 (a known theorem). So "compute in Python double, then f32()" gives exactly the float32 operation.

Q3. The Moscow case (36.8924 at h-scale 1.0 against 36.8393).
28 straight primitives have a stored length up to 0.67% shorter than their chord (Newton tolerance), so at the top
speed copy the edge cost is a bit smaller than the drop of h = d / s_K along it: h_L at scale 1.0 is not consistent
on those edges (at K = 1 the top speed is speed 1, so all 28 straight primitives count). Then A* can close a state
with a slightly too large g and never fix it (no reopening). The optimal path here uses eight copies of straight
primitive 485; the h-scale 1.0 search took a different route. It is still allowed: 4.1 proves cost <= 1.00672 C* at
h-scale 1.0 (h = (1 / rho) h_rho with h_rho consistent), and 1.001443 < 1.00672. At h-scale 0.99, 0.99 < rho =
0.99333, so h is consistent on every edge (Fact A and the weak Fact B, section 1.3), the first pop of every state has
its optimal g, and the cost is exactly C* (Dijkstra agrees: results/phase3_hscale_case.txt).

Q4. The direct jump with speed copies (K = 2).
At K = 1, near the end of a bundle often only one primitive is left, so Finals(u) has one valid endpoint and the jump
fires. At K = 2 the same geometry started at speed 1 exists as copies 1 -> 1 and 1 -> 2; they share the trace, so they
stay in the same configuration and both are Finals entries with the same end cell but different end configurations
(different end speed). The count of valid endpoints is then 2, not 1, so the jump does not fire and MeshA* walks the
corridor cell by cell with the table rows. The bound still holds because the proof never needs the jump: F2 says that
for the last closed corridor cell m_t on an optimal segment, the code pushed m_(t+1) (cell free, not pruned because its
endpoint b' is free and not closed) or the jump pushed b' directly. When the jump does not fire, the first case gives
the witness m_(t+1) with g = g(b) and h at most c_p + h_L(b'), and the chain of 4.1 part 1 goes through unchanged.

Q5. Why the Python MeshA* / LBA* time ratio is not RQ2 evidence.
The ratio 1.8 s / 3.3 s mixes the algorithm with the cost of Python operations. In Python a heap push, an f32() call
and a cell check all cost tens of nanoseconds of interpreter work, so the time follows the NUMBER of Python
operations. In C++ a cell check is a memory access that can miss the cache, while the heap and float math are cheap,
so the relative weights are different. My profile says Python MeshA* at K = 4 spends 61.7% in the Finals scan and
Python LBA* most of its time in the trace loop and about 30% in the heap; in C++ these shares will be different. The
honest C++ measures are the counters: checked_cells (collision work), expansions and generated_nodes (heap work),
finals_entries_scanned and heuristic_calls_noninitial (Finals work), heuristic_time_s from the separate
--profile-heuristic run, and C++ runtimes measured as in section 7.


## Oral exam notes, Phase 4 (answers to review_5.md questions, in my own words)

Q1. Why std::priority_queue with an f-only comparator gives the same pop order as Python and upstream.
All three use the same comparator (only f, no second key) and the same heap algorithm: the C++ 4D code and the
upstream 2D code both use libc++'s std::priority_queue (Apple clang), and the Python LibcxxHeap copies the libc++
moves (push: sift up; pop: Floyd sift down of the hole to a leaf, then sift up). A heap's pop order is a fixed
function of the sequence of pushes and pops and of the values compared. Python and C++ push the same nodes in the
same order with the same float32 f values, so every swap is the same and so is every pop, ties included. With GCC's
libstdc++ (the paper's build) the heap is also a binary heap, but its sift code chooses between equal children in
a different way, so nodes with equal f can come out in another order. Then expansions, checked cells,
generated nodes, peak OPEN and even the path can change. The cost cannot change at h-scale <= 0.99 (every order
gives the optimal cost, up to float32 rounding of equal-cost paths); at h-scale 1.0 it stays inside the 1.00672 C*
bound of 4.1.

Q2. Why `#pragma clang fp contract(off)`.
Without it the compiler may turn `a + b * c` into one fused multiply-add, which rounds once instead of twice, so
the float32 result can differ in the last bit from Python (which rounds after every operation, DESIGN 13 item 1).
Example: in LatticePlanner::push_succ, `const float wh = x.w * h;` then `const float nf = ng + wh;` (the same in
MeshPlanner::push, `g + h` after `x.w * min_h`). If they were fused, f would change in the last bit for some nodes,
which changes ties in the heap, so the first counter to differ from Python would be expansions (with
generated_nodes and checked_cells right after it); the cost at h-scale 0.99 would not change. At w = 1 a fused
`g + 1 * h` gives exactly g + h, so only the w > 1 rows of T7b would show it.

Q3. Tree::pop_best and Tree::close.
pop_best takes the top of OPEN; if that state is already closed (an older duplicate) it gives the node back to the
free list and takes the next one; the first node whose state is not closed is returned. close sets the bit of the
state (never cleared), counts it as initial or non-initial, and if the planner says the node is not needed any more
it goes back to the free list. MeshA* keeps only initial nodes, because a non-initial node is never a parent:
mesh_set_parent gives every new node the last INITIAL node on its way (the start cell of the primitive it is in).
So after a non-initial node is expanded nothing points to it. In LBA* every expanded node can be the parent of later
nodes, so all are kept. The path of MeshA* is the chain of initial nodes from the goal back to the start; between
two of them, (a1, di, dj, a2) is looked up in `between`, the map from (start heading, shift, end heading) to the one
primitive with that key (keys are unique, reader check P3), which gives the primitive IDs.

Q4. Why the same deterministic LBA* run took 600 s of CPU and then 144 s.
Facts (results/phase4_t7b_long.csv, _retry.csv, results/phase5prep_load_test_summary.txt): the first-pass timeouts
did 7.0 to 9.4 million expansions in 600 s of CPU (about 12,000 to 16,000 per s); the retry with 4 workers did the
same searches in 134.6 to 211.2 s; the longest one (Labyrinth 10025, K = 4, 11,569,909 expansions) alone took
160.7 s (72,005 expansions per s). Two possible causes. (a) The run sat on an efficiency core: with
`taskpolicy -c background` (which keeps a process on the efficiency cores) the same LBA* run used 5.3 times more CPU
time and MeshA* 6.6 times more, so part-time on efficiency cores can give 3 to 4 times. (b) Memory pressure: that
longest run needs 1435 MiB peak RSS alone and has 0 major page faults, so 5 C++ runs need about 7 GB of 36 GB;
from the C++ runs alone this is unlikely (the 2 Python workers' memory was not measured). How the calibration
separates them: with 4 workers CPU time grew by about 1.45 times but wall / CPU stayed 1.00 and there were no
major faults, so the slowdown is a slower core (shared caches, memory bandwidth, clock), not waiting or swapping;
swapping would show as major faults and wall > CPU. Both are still hypotheses for the Phase 4 run itself (I cannot
replay it), but (a) has the right size. Meaning for the 60 s limit: a CPU-time limit buys less work under load, so
timeout rates are only decided in the 1-worker timing pass. Meaning for the ratio: load does not slow the planners
equally (6.6 against 5.3 on efficiency cores; with 4 workers the MeshA* / LBA* ratio moved by 0.87 at K = 1 and by
1.16 at K = 4), so parallel timing would bend exactly the RQ2 trend.

Q5. What heuristic_time_s includes and excludes.
It is the steady_clock time inside MeshPlanner::heuristic() (or the h_lattice call of LBA*): initial calls (h_L
only) and non-initial calls (the whole Finals loop with its validity checks and counters). It excludes the Finals
loops of should_prune and of the direct jump (now timed on their own as prune_finals_time_s and
jump_finals_time_s), the heap, the table rows and the closing. Example (results/phase5prep_heuristic_timer_summary.txt,
Moscow_0_512 test 4262, MeshA*, K = 4): an empty timer pair adds 13.27 ns to the accumulator and costs 32.36 ns
in all; heuristic() has 25,856,134 pairs, raw 1.5251 s (59.0 ns per call), corrected 1.5251 - 25,856,134 x 13.27 ns
= 1.1819 s (45.7 ns per call). The correction is "raw - pairs x empty pair". It is measured in a separate run
because the timers themselves cost time: the 66 million pairs made that run 10.7% slower (13.51 s against
12.20 s), so a profiled run is never used as a search time. (In the search a pair costs less than in the tight
calibration loop: 66 million x 32.36 ns = 2.14 s, more than the 1.31 s the run really lost. That alone would make
the shares a little too large, but the sampler gives larger shares still (0.28 against 0.16), so the other error
wins: the empty-pair subtraction seems to remove real work too, because inside the search the timer overlaps with
the code around it. The corrected timer share is therefore a lower bound, and the sampler share is given next to it.) The `sample` cross-check gives a larger share for the
same three functions (0.28 against 0.16 of the search on that instance), so the corrected timer is a rough, low
estimate; the counters are the main RQ2 evidence.

Q6. Same counters, different relative speed at K = 1.
Counters count operations (pops, pushes, checked cells); time also depends on how each operation is done: memory
layout, inlining, the size of the closed bitset and cache misses. Under equal load (rule P3) the 4D code is faster
than upstream for every planner (0.85 of the upstream time for LBA*, 0.70 for MeshA*), and more for MeshA*, which
does more closed-set lookups per expansion in its Finals scans. So the 4D MeshA* / LBA* ratio at K = 1 is 0.82 of
the upstream ratio. (The review_5 warning, 4D LBA* 1.3 times slower, came from files timed under different load.)
For "the speedup grows with K" this means: the K = 1 level depends on the implementation, so the growth must be
measured inside one code. Comparing 4D at K = 4 with upstream at K = 1 would mix about 1.2 times of implementation
gain into the K effect. RQ2 therefore compares K inside the 4D code and shows the upstream K = 1 value as context.

Q7. bitset_bytes (332,660,736 for MeshA* on Labyrinth at K = 4 against 6,291,456 for LBA*).
It is H x W x L / 8 bytes, with L = 3384 configurations for MeshA* and L = 64 headings for LBA*. It measures the
data structure I chose (a dense bit per (layer, cell), most of it never touched), not the search, so it is not used
for RQ3 claims; RQ3 uses search_memory_bytes (nodes and closed states), with peak RSS as the check. The allocation
and zero fill are in the Tree constructor, outside search_time_s (as upstream). Since the Phase 5 prep it is
measured as setup_time_s (tree and table build) and load_time_s (files). It is a real cost of this MeshA*
implementation, so the report shows it next to the search time as a configuration cost, and says that a hash set
would remove most of it.
