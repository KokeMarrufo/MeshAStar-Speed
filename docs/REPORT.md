---
title: "MeshA* with Speed: Extending Mesh-Based Kinodynamic Search from (i, j, theta) to (i, j, theta, v)"
subtitle: "COMP 8700 Introduction to Artificial Intelligence, Final Project Report"
author: "Juan Jorge Marrufo Algarra"
date: "University of Windsor, Fall 2026"
---

# Abstract

MeshA\* (Agranovskiy and Yakovlev, AAAI-26) solves motion-primitive path planning by running standard A\* on a graph of
*extended cells* instead of on the state lattice, and it is reported to be 1.5 to 2 times faster than lattice-based A\*
(LBA\*) while staying optimal. This project adds a discrete speed level to the state, (i, j, theta) to (i, j, theta, v)
with K = 1 to 4 speed levels, a yaw-rate turning rule and travel-time costs, and asks whether MeshA\*'s speedup over
LBA\* grows as the number of primitives per state grows with K. I prove that the 4D problem reduces to the paper's
setting (its Appendix D trick), prove a bounded-cost theorem for the actual code (cost <= w x max(1, x / 0.99333) x C\*),
and implement the extension in the upstream C++ code without changing 2D mode. On the paper's four maps, a
pre-registered experiment (16,428 result rows, 0 timeouts, 0 errors) gives: (RQ1) 0 of 320 (instance, K) pairs differ
in cost at h-scale 0.99, and the largest cost / C\* at h-scale 1.0 is 1.000158, inside the proved 1.00672 bound;
(RQ2) H1 (speedup grows with K) is supported in 23 of 24 (map, weight, baseline) cells, with the w = 1 speedup over
LBA\* rising from 1.20 to 1.72 at K = 1 to 2.96 to 4.50 at K = 4, and almost as much over a stronger baseline
(LBA\*-strong); (RQ3) MeshA\*'s search memory falls from 0.583 to 0.273 of LBA\*'s. The mechanism is fewer generated
nodes (heap work), not fewer collision checks. Three measured improvement iterations (`--opt finals,corridor,paged`)
make MeshA\* 1.116 times faster at K = 4 and cut its peak RSS by 46%.

# 1. Introduction and original contributions

Planning for a car-like robot is a search problem in which the actions are *motion primitives*: short, kinematically
feasible curves that start and end at cell centres with one of a fixed set of headings (AIMA 26.5). The classical
approach, lattice-based A\* (LBA\*), treats every (cell, heading) pair as a state and every primitive as an edge. Its
weakness is the branching factor: at every expansion LBA\* collision-checks the whole trace of every primitive.

MeshA\* (Agranovskiy and Yakovlev, AAAI-26; code at `PathPlanning/MeshAStar`) keeps A\* and changes the search space.
A node is an extended cell: a grid cell plus a *configuration*, the set of primitives that pass through that cell at the
same step of their traces. MeshA\* walks bundles of primitives cell by cell, checks a shared cell once, and prunes a
whole bundle as soon as all of its endpoints are blocked or closed. The paper proves that the two graphs have the same
optimal cost (its Theorem 4), so MeshA\* is still optimal.

The upstream paper studies states (i, j, theta). The paper's own README notes that primitives sharing a collision trace
are one "indistinguishable group" for MeshA\*. Adding speed creates exactly that situation: each geometry can be driven
at several speed pairs, so the number of primitives per state grows quickly while the number of distinct traces does
not. This suggests the research questions of this project:

- **RQ1 (correctness).** Does MeshA\* stay optimal, and equal to LBA\*, when the state gains a speed dimension?
- **RQ2 (speed).** Does MeshA\*'s runtime speedup over LBA\* grow with the number of speed levels K (and so with the
  number of primitives per state)? Pre-registered hypothesis H1: yes.
- **RQ3 (memory).** How does MeshA\*'s search memory compare with LBA\*'s as K grows?

**Honest framing.** MeshA\*, its mesh graph, its numbering algorithm, the 2D control set and the 2D benchmarks are
upstream work. The contributions of this project are:

1. A 4D speed model (speed levels, a yaw-rate turning rule, travel-time costs) and a generator of speed-aware control
   sets and mesh files for K = 1 to 4, plus five sweep sets (Section 3.1, 3.2).
2. Proofs for the extension: the reduction of (theta, v) to an abstract heading (the paper's Appendix D idea, checked
   assumption by assumption), the extension of Theorem 4 to a goal set with any speed, and a new bounded-cost theorem
   for the *code's* dynamic MeshA\* heuristic, with a real counterexample showing why the paper's heuristic (h-scale 1.0)
   is not exactly optimal on the stored data (Section 3.3, 3.4).
3. A second, stronger lattice baseline (LBA\*-strong) that shares trace checks between speed copies, so that the RQ2
   comparison is not against a straw man (Section 3.5).
4. A C++ implementation inside the upstream code (`src/KC_speed4d.cpp`) that leaves 2D mode bit-identical to upstream,
   a Python prototype, and a 161-test suite.
5. A pre-registered, noise-controlled experiment on the paper's four maps (Sections 4, 5) and three measured improvement
   iterations (Section 6).

# 2. Background (AIMA framing)

The problem is a search problem in the AIMA sense (AIMA 3.1.1). A state is s = (i, j, theta, v): a free grid cell, one of
16 headings and one of K speed levels. The actions in s are the primitives that start at heading theta with speed v.
The action cost is the travel time of the primitive. The goal test is "same cell and heading as the goal, any speed"
(a fixed goal speed is also supported). The state space is finite (H x W x 16 x K states) and every action cost is
positive, so A\* is complete (AIMA 3.5.2).

The heuristic is h(s) = x * d(s) / s_K, where d is the Euclidean distance to the goal cell, s_K is the top speed and x is
the `--h-scale`. It is the exact cost of a relaxed problem (no obstacles, no turning limit, top speed all the time), so
it is admissible, and consistent when the stored lengths are exact (AIMA 3.6.2). Weighted A\* uses f = g + w * h with
w >= 1 (AIMA 3.5.4). The code never reopens a closed state, so the property that matters for optimality is consistency,
not only admissibility (AIMA 3.5.2). The effective branching factor b\* (AIMA 3.6.1) is used in Section 5.4 to link the
node counts to RQ2.

# 3. Method and theory

## 3.1 The 4D speed model

- **Speed levels.** s_v = 1 + 0.25 (v - 1) cells per time unit, so s = 1.00, 1.25, 1.50, 1.75 for v = 1..4. With
  s_1 = 1 the K = 1 case is bit-identical to the paper (cost 2L / 2 = L exactly in floating point).
- **Geometry.** The 384 paper geometries are reused unchanged (16 headings x 24 curves). A 4D primitive is a geometry
  plus a speed pair (v, v') with |v' - v| <= 1.
- **Yaw-rate turning rule.** A primitive from v to v' may use geometry g only if
  max(s_v, s_v') x kappa_max(g) <= omega_max, with omega_max = 0.5295 (the largest curvature in the base set, so every
  geometry is allowed at speed 1). Speed times curvature is the yaw rate, so the minimum turning radius grows linearly
  with speed. Using the larger of the two speeds is the safe choice.
- **Cost.** With constant acceleration inside a primitive, the travel time is c = 2L / (s_v + s_v'), always > 0.
- **Encoding.** Inside the code, (theta, v) becomes one abstract heading a = (v - 1) x 16 + theta (Section 3.3).

The step 0.25 was chosen because it is the only step tried for which the primitives per state grow with every K
(step 1.0 gives 24, 36.75, 35.00, 30.00; step 0.5 gives 24, 42.75, 45.00, 43.88; step 0.25 gives 24, 44.25, 50.00,
51.75). This is a researcher degree of freedom and is listed as a threat to validity (Section 7).

![The 24 geometries of heading 0 at each speed level for K = 4, and which curves the yaw-rate rule removes.](../images/phase2/primitives_heading0_K4.png)

## 3.2 Control sets, mesh files and the Finals-growth finding

A generator (`tools/Speed primitives/`) writes the 4D control sets and numbers the configurations with the paper's
Algorithm 4 over 16 K abstract headings. Its first test reproduces the upstream `base_mesh_info.txt` and
`add_mesh_info.txt` byte for byte, and the K = 1 files are byte-identical to the upstream base files.

| K | primitives in set | mean primitives per state b(K) | configurations | bound 880 K | Finals rows | longest Finals list |
|---|---|---|---|---|---|---|
| 1 | 384 | 24.00 | 880 | 880 | 2864 | 24 |
| 2 | 1416 | 44.25 | 1728 | 1760 | 10968 | 45 |
| 3 | 2400 | 50.00 | 2568 | 2640 | 18928 | 63 |
| 4 | 3312 | 51.75 | 3384 | 3520 | 26360 | 63 |

I proved that a 4D bundle can have no more configurations than its 2D bundle, so there are at most 880 K
configurations; the real count is 96% to 98% of that bound. The finding I did not predict: **configurations grow 3.85
times from K = 1 to 4, but Finals rows grow 9.2 times** (2864 to 26360), because every speed copy is its own Finals
entry. Finals is what the MeshA\* heuristic loops over at every non-initial cell, so this is a MeshA\* cost that grows
faster than the graph. Phase 6, Iteration 1 targets it directly.

![Phase 2 counts: primitives per state, configurations against the 880 K bound, and Finals rows per K.](../images/phase2/counts_vs_K.png)

## 3.3 Optimality: reduction to the paper (Appendix D) and Theorem 4 in 4D

**Claim.** For a start state and a goal set G (one state, or the K states of a cell and heading with any speed), the
least travel time of a collision-free 4D lattice path equals the least cost of a collision-free mesh path, so at w = 1
with a consistent heuristic MeshA\* and LBA\* return the same, optimal cost.

**Proof sketch.** Replace (theta, v) by the abstract heading a = (v - 1) x 16 + theta. This is the reduction the paper
itself proposes in Appendix D for (x, y, phi, kappa). The 4D problem then becomes the paper's problem with a heading set
of size 16 K, and the paper's assumptions can be checked one by one: a finite heading set (16 K values); primitives start
and end at cell centres with headings in the set (same geometries); at most one primitive between two discrete states
(the key (a, di, dj, a') is unique because v' is part of a'); regular costs (2L / (s_v + s_v') does not depend on the
cell); positive costs (L >= 1, speeds > 0); traces are chains of 8-neighbour cells (same traces as 2D). Lemma 1 and
Theorems 2 to 4 then hold unchanged. Two steps are new. (i) **Goal set:** c\*(G) is the minimum over the K goal states,
and equality holds for each, so the minima are equal; the heuristic ignores speed, so it does not overestimate the cost
to the nearest goal. (ii) **Heuristic:** the cost is now travel time, so the heuristic must be checked again (Section 3.4).

## 3.4 The heuristic, the bounded-cost theorem and a real counterexample

**Stored lengths.** 28 of the 384 stored primitive lengths are slightly shorter than their chord (smallest
length / chord rho = 0.99333; all 28 are straight lines). So h = x * d / s_K is provably consistent only for
x <= rho. At x = 1.0 (the paper's heuristic) exactly the 28 top-speed straight copies per K break the textbook proof.

**Why a new proof was needed.** For LBA\* at x = 1.0 the short argument works: h = (1 / rho) h_rho with h_rho consistent,
so LBA\* is weighted A\* with weight 1.00672 and cost <= 1.00672 C\*. For MeshA\* it does not. The code's MeshA\* heuristic is
*dynamic*: an endpoint that is blocked or closed gets distance 1e9 and drops out of the min, a non-initial cell is
pruned when all its endpoints are blocked or closed, and a corridor jumps directly to its only valid endpoint. So h of a
cell can grow during the search, and h can drop on a zero-cost edge at x = 1.0. The code's h is not consistent, and the
textbook argument cannot be used.

**Theorem (bounded cost for the code; DESIGN.md 4.1).** Let x be the h-scale, rho = 0.99333, w >= 1 the weight and
W = w x max(1, x / rho). Then the cost returned by MeshA\* (and LBA\*) satisfies

> cost <= w x max(1, x / rho) x C\*.

So with x <= rho (x = 0.99 in the experiments) the cost is <= w C\*, and at w = 1 both planners are optimal and equal
(Theorem 4). With x = 1.0 the cost is <= 1.00672 w C\* for both.

**Proof idea.** Induction on the number of pops, with the invariant: at every pop, for every not-yet-closed initial
state y and optimal path P to y, OPEN contains a node n on P with stored f(n) <= W g\*(y) + w h_L(y), provided every
initial cell closed so far has g <= W g\*. Two facts about the code make this work. **F1 (corridor g):** a non-initial
extended cell has exactly one possible start cell (every configuration belongs to one bundle, checked on every file), and
every move inside a primitive costs 0, so each non-initial node has g = g(start), and that start is expanded at most once.
**F2 (on-path successor survives):** along a collision-free path segment b to b', if b is closed and b' is not, OPEN holds
either the next corridor cell (with b' still inside its min, because the dynamic rules remove only blocked or closed
endpoints) or b' itself. The witness is then bounded through its own on-path endpoint b', so the proof never compares h
of a node with h of its successor, and the zero-cost drop of h_M does not matter. Consistency is needed only at initial
cells, where the code's h is the plain lattice heuristic. The constant 1 / rho = 1.00672 is a safe, slightly too large
bound (true rho = 0.9933301). Costs are float32 in the code, so tests use a relative tolerance of 1e-5.

**A real counterexample at h-scale 1.0.** The bound is not just theory. In the Phase 3 self-check (K = 1, Moscow_0_512,
start 112 417 1 1, goal 123 402 6 any speed) LBA\* returns cost 36.83929 with h-scale 0 (Dijkstra) and with h-scale 0.99,
but 36.89244 with h-scale 1.0, a ratio of **1.001443**, inside the proved bound 1.00672 (`results/phase3_hscale_case.txt`).
This is why correctness claims (RQ1) use h-scale 0.99, and why at h-scale 1.0 the report gives a bound and a measured
worst ratio, not an equality.

## 3.5 LBA\*-strong: a fair second baseline

Upstream LBA\* checks the full trace of every primitive, so with speed copies it checks the same trace up to 3 times.
A careful implementer would not. LBA\*-strong is the same A\* with the same heuristic and costs (so the same optimal
costs) and a smarter successor loop: (1) cheap checks first (end cell inside the map, end state not closed), and (2) each
geometry once per expansion: copies are grouped by their 2D geometry, the shared trace is checked once, and every valid
copy is pushed. It was pre-registered as the main answer to the threat that the speed dimension is "the same curves,
copied", which is where MeshA\* is strongest and upstream LBA\* weakest. If MeshA\*'s growth with K had disappeared
against LBA\*-strong, that would have been reported as the main finding.

## 3.6 Implementation and verification

- **C++.** A new module (`include/KC_speed4d.hpp`, `src/KC_speed4d.cpp`) adds 4D mode behind `--speeds K`, with
  `--planner`, `--h-scale`, `--time-limit`, `--mem-limit-mb`, `--stats-out` (one JSON line of counters per planner)
  and, in Phase 6, `--opt`. The closed bitset is sized from the real map and layer count (the upstream fixed
  1200 x 1200 x 1800 bitset was 324 MB for every search). Against upstream commit 12574ff only `src/KC_testing.cpp`
  and the Makefile changed, plus the two new files.
- **2D mode is untouched.** 246 of 246 planner results are identical to the Phase 0 upstream runs (all lines except the time lines), and
  `--speeds 1` with the base files gives the same counters as 2D mode.
- **Prototype and tests.** A Python prototype (`tools/Search Visualization/`) was the reference for the C++ port. The
  Tester's T7 check (232 instances per K) found MeshA\* = LBA\* = LBA\*-strong cost at w = 1, h-scale 0.99 on all, with an
  independent Dijkstra agreeing. The final suite has **161 tests, all passing** (`/usr/bin/python3 -m unittest discover -s tests`).

![Phase 3 prototype: one 4D search at K = 1 and K = 4 (Berlin_2_256 crop). Same path cost for LBA\* and MeshA\*; at K = 4 LBA\* checks far more cells.](../images/phase3/search_K1_K4.png){width=82%}

# 4. Experimental setup and protocol

## 4.1 Maps, instances and settings

- **Maps.** The paper's four maps (its Table 2): AR0304SR (512 x 512), ht_0_hightown (514 x 514), Moscow_0_512
  (512 x 512) and Labyrinth (1024 x 768).
- **Instances.** The paper's own start and goal states, only instances upstream solved at w = 1, stratified into 4
  strata by path length (quartiles of the MovingAI bucket), drawn with seed 8700. Start speed v = 1, goal any speed, so
  the task is the same for every K and the samples are nested across K.
- **Settings.** K in {1, 2, 3, 4}; w in {1, 2, 5}; h-scale 1.0 (the paper's heuristic) for RQ2 and RQ3, 0.99 for the RQ1
  theorem check. Planners: LBA\*, LBA\*-strong, MeshA\*, and LazyLBA\* (counters only). Seeds: 8700 (instances),
  8701 (bootstrap and permutation), 8702 (extra correctness set).

## 4.2 Counters and times are measured separately

A calibration before Phase 5 showed that 4 parallel workers make every planner about 1.45 times slower in CPU time and
move the MeshA\* / LBA\* ratio, exactly the quantity RQ2 studies. So the experiment was split into two passes that never
ran at the same time:

- **Day pass (counters only).** Deterministic counters (expansions, generated nodes, checked cells, costs, memory) for
  the 48-instance-per-map counter sample, run while the laptop was in use (2 workers, `nice -n 10`, cap 360 s CPU).
  **Day-pass times are never used anywhere in this report.**
- **Night pass (times).** RQ2 times come only from the night pass N1: 1 worker, no nice, an idle machine, a 180 s CPU
  limit, 2 interleaved repeats plus a third when the two differ by more than 5% (188 third repeats, exactly the ones the
  rule asked for). 32 instances per map (the first 8 per stratum of the counter sample). A profiled sample (N2) was run
  separately and is never used as a search time. Every time in Section 5 is night-pass CPU time (C++ `search_time_s`).

## 4.3 Budget: a pre-registered deviation

The original protocol (option C) needed 28.40 h of machine time. The user decided on 2026-11-09, **before any Phase 5
run**, that about 14 h was the budget ("14 hours fits best i have to work and do homework on this laptop"). This is a
change of the pre-registration, not a reaction to results. It cut: the counter sample 100 to 48 per map; the timing
sample 52 to 32 per map; RQ1 at h-scale 0.99 100 to 20 per map; sweeps 100 to 24 per map and w = 2 dropped; the
correctness set 20 to 5 per map; the profiled sample 3 to 2 per stratum; and LazyLBA\* timing entirely. All four maps,
K = 1..4, w in {1, 2, 5}, both baselines, the sweeps, RQ1 at both h-scales and the 180 s limit were kept. The final
plan was 14.78 h (day pass 5.75 h, night pass 9.03 h in two sessions).

## 4.4 Quiet-machine guard and the memory safety stop

- **Load guard.** After every timing run the runner takes a `ps` snapshot and computes the CPU used by *other*
  processes (the runner and its children excluded) over the last second or more. Above 1.0 core, the run is repeated
  (up to 3 starts, within a 540 s guard budget per night session); a run that never got a quiet window is kept with
  `load_flag = 1`, and every RQ2 result is given with and without flagged runs. The 1.0-core threshold comes from scaling
  the calibration linearly and is **an assumption, not a measured bound**.
- **Memory limit.** All passes used `--mem-limit-mb 6144`. This is a **soft safety stop**, not a bound on memory: the
  estimate counts vector capacity and is checked every 1024 expansions, so it can pass the limit by up to about 2x, and
  real RSS is not bounded by it (BUGS.md B-014). It never fired: **there are 0 error, 0 timeout, 0 memout and 0 killed
  rows** in all Phase 5 files, so the rule "leave error rows out of time and memory statistics" removes nothing.

## 4.5 Statistics (pre-registered)

- **RQ2 decision.** Page's trend test on per-instance log(t_MeshA\* / t_baseline) over K = 1, 2, 3, 4, one-sided,
  Holm correction over the 24 (map, w, baseline) tests, with a permutation p-value next to the normal one. H1 is
  supported for a cell only if Holm rejects **and** the median speedup at K = 4 is larger than at K = 1. A cell that
  does not meet this is "not shown at n = 32", never "no effect".
- **Speedup** = 1 / median per-instance ratio, with a 95% bootstrap interval.
- **Secondary** (not decisions): Wilcoxon tests per cell, Spearman correlations, per-stratum tables (descriptive only,
  8 instances per stratum, no test), sweeps and Control C (w = 1 only, 24 instances per map).

## 4.6 Other deviations from the pre-registration

- **Rule P6** (a nested timing subsample, a counter pass with a higher cap, a 4-worker pilot scaled by a factor) was
  added after the calibration had run its repeats 1 and 2 of both conditions *and* 70 of 80 runs of repeat 3,
  condition A (BUGS.md B-013 gives the exact timeline). It was triggered by feasibility (the 1-worker cost), written
  before the pilot and before any Phase 5 run, and cannot favour MeshA\* or a trend in K.
- The RQ2 wording fix of review_5b (made after the Professor saw the pilot), the 4-worker pilot scaled by a factor, and
  the reduced profiled sample.
- LazyLBA\* is reported with **counters only**; the planned runtime comparison with LazyLBA\* is replaced by its
  checked-cells comparison (as in the paper's Figure 5).
- The "21 of 24 cells" figure in the design was a **projection (an estimate)** from 10 pilot blocks timed at 4 workers,
  never a result. The measured count is in Section 5.3.
- The anchor control with `--planner all` (a review_5b suggestion, not a blocker) was not run.
- The step 0.5 sensitivity check of the design was not in the 14 h protocol and was not run.

# 5. Phase 5 results

## 5.1 Data integrity

| file | rows | solved or no_path | timeout | error | memout | killed | load_flag = 1 |
|---|---|---|---|---|---|---|---|
| phase5_counter.csv (day) | 6768 | 6768 | 0 | 0 | 0 | 0 | n/a |
| phase5_timing.csv (night N1) | 9404 | 9404 | 0 | 0 | 0 | 0 | 488 |
| phase5_profiled.csv (night N2) | 256 | 256 | 0 | 0 | 0 | 0 | 11 |

The 52 no_path rows are real and agree across all planners (Sweep A at omega x 0.75 removes sharp curves, so 9 of its
instances have no path; 4 of 60 correctness-set cases have no path). Counters, cost and search memory are identical
across the repeats of every timing run. With no timeouts, the censored view of the design equals the solved-by-both view.

## 5.2 RQ1: correctness

- **h-scale 0.99, w = 1 (theorem check):** 0 of 320 (instance, K) pairs differ, on 20 instances per map, across LBA\*,
  LBA\*-strong and MeshA\* (largest relative difference 1.87e-15 on the double-precision cost). This is a check of the
  theorem on a sample; the claim of optimality rests on the proof (Sections 3.3, 3.4), not on the sample size.
- **Extra correctness set** (random start and goal speed, h-scale 0.99, four planners including LazyLBA\*): 0 of 60
  cases differ in cost, 0 solved-flag mismatches.
- **h-scale 1.0, w = 1 (no equality claim; C\* = the h-scale 0.99 cost):** the largest cost / C\* over all planners and
  cells is **1.000158** (Moscow_0_512, test 4507, K = 2, LBA\*), **inside the proved bound 1.00672**.

| map | instances above C\* per K (each planner), K = 1 / 2 / 3 / 4 | max cost / C\* (any planner, any K) | LBA\* vs MeshA\* costs differ (48-instance sample) |
|---|---|---|---|
| AR0304SR | 0 / 1 / 1 / 1 of 20 | 1.000050 | 0 of 48 at every K |
| ht_0_hightown | 0 / 1 / 1 / 0 of 20 | 1.000017 | 0 of 48 at every K |
| Moscow_0_512 | 3 / 3 / 3 / 2 of 20 | 1.000158 | 1 of 48 at K = 2 and K = 3, else 0 |
| Labyrinth | 1 / 1 / 1 / 1 of 20 | 1.000105 | 0 of 48 at every K |

In every cell the four planners have the same number of instances above C\*, so the small suboptimality at h-scale 1.0
comes from the shared heuristic on the stored lengths, not from MeshA\*.

## 5.3 RQ2: speed (night pass only)

**Result: H1 is supported in 23 of 24 cells.** At w = 1 the speedup grows strongly with K on every map and against both
baselines (Page z 7.16 to 9.68, Holm p <= 6.62e-12).

**Table 1.** MeshA\* speedup at w = 1 (1 / median per-instance time ratio, [95% bootstrap interval]), 32 instances per map.

| baseline | map | K = 1 | K = 2 | K = 3 | K = 4 | Page z |
|---|---|---|---|---|---|---|
| LBA\* | AR0304SR | 1.43 [1.34, 1.50] | 2.89 [2.42, 3.27] | 3.39 [2.89, 4.16] | 3.74 [3.24, 4.45] | 9.61 |
| LBA\* | ht_0_hightown | 1.20 [1.16, 1.22] | 2.07 [1.95, 2.25] | 2.56 [2.41, 2.89] | 2.96 [2.72, 3.30] | 9.68 |
| LBA\* | Moscow_0_512 | 1.48 [1.31, 1.71] | 3.27 [2.19, 3.45] | 3.51 [2.56, 3.81] | 3.38 [2.61, 3.79] | 7.16 |
| LBA\* | Labyrinth | 1.72 [1.57, 1.88] | 3.99 [3.67, 4.20] | 4.57 [4.24, 4.70] | 4.50 [4.37, 4.60] | 8.82 |
| LBA\*-strong | AR0304SR | 1.39 [1.28, 1.46] | 2.68 [2.25, 3.05] | 3.18 [2.65, 3.93] | 3.45 [2.99, 4.21] | 9.31 |
| LBA\*-strong | ht_0_hightown | 1.18 [1.14, 1.19] | 1.93 [1.82, 2.09] | 2.40 [2.22, 2.73] | 2.79 [2.50, 3.12] | 9.61 |
| LBA\*-strong | Moscow_0_512 | 1.44 [1.33, 1.65] | 3.06 [1.95, 3.28] | 3.32 [2.16, 3.56] | 3.18 [2.33, 3.55] | 7.16 |
| LBA\*-strong | Labyrinth | 1.68 [1.53, 1.83] | 3.80 [3.44, 4.03] | 4.36 [4.02, 4.49] | 4.29 [4.17, 4.39] | 8.82 |

The growth survives against LBA\*-strong almost unchanged, so MeshA\*'s extra gain with speed is not just the sharing of
identical traces that a smart lattice planner can also do. The jump is largest from K = 1 to K = 2, as expected from
b(K) (24.00 to 44.25, then 50.00 and 51.75).

**Table 2.** All 24 cells (K = 1 and K = 4 speedups; full per-K table in `results/phase5_summary.md`).

| baseline | map | w | K = 1 | K = 4 | Page z | Holm p | H1 |
|---|---|---|---|---|---|---|---|
| LBA\* | AR0304SR | 1 | 1.43 | 3.74 | 9.61 | 8.01e-21 | supported |
| LBA\* | AR0304SR | 2 | 1.86 | 4.12 | 6.18 | 4.35e-09 | supported |
| LBA\* | AR0304SR | 5 | 1.99 | 4.79 | 4.47 | 3.12e-05 | supported |
| LBA\* | ht_0_hightown | 1 | 1.20 | 2.96 | 9.68 | 4.60e-21 | supported |
| LBA\* | ht_0_hightown | 2 | 1.40 | 2.26 | 6.06 | 8.04e-09 | supported |
| LBA\* | ht_0_hightown | 5 | 1.43 | 2.67 | 5.14 | 1.21e-06 | supported |
| LBA\* | Moscow_0_512 | 1 | 1.48 | 3.38 | 7.16 | 6.62e-12 | supported |
| LBA\* | Moscow_0_512 | 2 | 0.91 | 0.98 | 3.12 | 0.0027 | supported |
| LBA\* | Moscow_0_512 | 5 | 1.28 | 1.74 | 3.37 | 0.0015 | supported |
| LBA\* | Labyrinth | 1 | 1.72 | 4.50 | 8.82 | 1.16e-17 | supported |
| LBA\* | Labyrinth | 2 | 2.12 | 5.65 | 7.23 | 4.48e-12 | supported |
| LBA\* | Labyrinth | 5 | 2.37 | 5.93 | 6.18 | 4.35e-09 | supported |
| LBA\*-strong | AR0304SR | 1 | 1.39 | 3.45 | 9.31 | 1.37e-19 | supported |
| LBA\*-strong | AR0304SR | 2 | 1.79 | 3.70 | 4.29 | 5.44e-05 | supported |
| LBA\*-strong | AR0304SR | 5 | 1.93 | 4.48 | 4.23 | 5.96e-05 | supported |
| LBA\*-strong | ht_0_hightown | 1 | 1.18 | 2.79 | 9.61 | 8.01e-21 | supported |
| LBA\*-strong | ht_0_hightown | 2 | 1.40 | 1.93 | 5.33 | 4.97e-07 | supported |
| LBA\*-strong | ht_0_hightown | 5 | 1.40 | 2.29 | 4.35 | 4.81e-05 | supported |
| LBA\*-strong | Moscow_0_512 | 1 | 1.44 | 3.18 | 7.16 | 6.62e-12 | supported |
| LBA\*-strong | Moscow_0_512 | 2 | 0.96 | 0.79 | 1.96 | 0.0250 | not shown at n = 32 |
| LBA\*-strong | Moscow_0_512 | 5 | 1.29 | 1.43 | 2.27 | 0.0235 | supported |
| LBA\*-strong | Labyrinth | 1 | 1.68 | 4.29 | 8.82 | 1.16e-17 | supported |
| LBA\*-strong | Labyrinth | 2 | 2.05 | 5.31 | 7.16 | 6.62e-12 | supported |
| LBA\*-strong | Labyrinth | 5 | 2.29 | 5.54 | 5.94 | 1.57e-08 | supported |

**The one cell not supported** is LBA\*-strong, Moscow_0_512, w = 2: **not shown at n = 32**. Page rejects after Holm
(p = 0.0250), but the median speedup at K = 4 (0.79) is not larger than at K = 1 (0.96), so the pre-registered rule is
not met. Median ratio t_MeshA\* / t_LBA\*-strong per K: 1.045 [0.715, 2.145], 1.142 [0.595, 1.811], 0.778 [0.438, 1.555],
1.265 [0.449, 2.464]. The Moscow runs at w = 2 and w = 5 are very short (median times 0.5 to 5.2 ms; 27 to 30 of 32 pairs
per K are below 20 ms), so the time ratios there are dominated by noise and fixed costs. The intervals are wide; the
data neither show nor exclude a trend in this cell.

**load_flag sensitivity.** 488 of 9404 N1 rows (5.2%) have `load_flag = 1`; 329 planner runs have at least one flagged
repeat and 143 have all repeats flagged (these drop out of the clean view). Removing every flagged repeat changes **1 of
24 decisions**, so **H1 is supported in 22 of 24 cells in the clean view**. The changed cell is LBA\*, Moscow_0_512,
w = 2, which becomes "not shown at n = 28" (28 clean blocks): Holm p 0.0090, but the K = 1 speedup (1.059) is no longer
below the K = 4 speedup (0.981); median ratios per K 0.945 [0.616, 2.253], 1.025 [0.561, 2.463], 0.637 [0.349, 1.331],
1.020 [0.370, 2.038]. Every w = 1 cell keeps its decision, with K = 4 speedups that move by at most 0.07.

**Median night-pass CPU times at w = 1** (seconds, MeshA\* / LBA\* / LBA\*-strong):

| map | K = 1 | K = 4 |
|---|---|---|
| AR0304SR | 0.1011 / 0.1496 / 0.1442 | 0.7069 / 3.0097 / 2.8121 |
| ht_0_hightown | 0.1133 / 0.1369 / 0.1346 | 0.6532 / 2.1886 / 2.0670 |
| Moscow_0_512 | 0.1188 / 0.1689 / 0.1642 | 0.5067 / 2.0287 / 1.8798 |
| Labyrinth | 1.1259 / 2.1224 / 2.0734 | 7.8148 / 34.9300 / 33.2744 |

![RQ2: MeshA\* speedup against K for every (map, w), against LBA\* (blue) and LBA\*-strong (red), with 95% bootstrap intervals. Night pass N1 only.](../images/phase5/rq2_speedup_vs_K.png)

## 5.4 The effective branching factor b\* and its link to RQ2

b\* solves N + 1 = 1 + b\* + (b\*)^2 + ... + (b\*)^d (AIMA 3.6.1), with N = generated nodes and d = primitives on the
solution path (b\*_prim for MeshA\*, comparable with LBA\*). These are counters from the counter sample, w = 1, median.

| K | nominal b(K) | b\* LBA\* | b\* LBA\*-strong | b\* LazyLBA\* | b\*_prim MeshA\* | b\*_cell MeshA\* | b\* LBA\* / b\*_prim MeshA\* |
|---|---|---|---|---|---|---|---|
| 1 | 24.00 | 1.1625 | 1.1625 | 1.1667 | 1.1545 | 1.0283 | 1.007 |
| 2 | 44.25 | 1.1740 | 1.1740 | 1.1785 | 1.1587 | 1.0304 | 1.013 |
| 3 | 50.00 | 1.1958 | 1.1958 | 1.2002 | 1.1767 | 1.0316 | 1.016 |
| 4 | 51.75 | 1.1935 | 1.1935 | 1.1986 | 1.1718 | 1.0322 | 1.019 |

The nominal branching factor more than doubles, but A\* with a good heuristic keeps b\* close to 1. The useful signal is
the *gap*. Within instances (Page test, 192 blocks), b\*_LBA\* grows with K (z = 17.95) and the gap
log(b\*_LBA\* / b\*_prim MeshA\*) grows with K (**z = 21.70**), in the same direction as the time speedup of Section 5.3.
Because b\* is an exponent per depth level, a gap of 1.019 per level compounds over long paths into the large node-count
ratios of Section 5.5. Pooled correlations across instances are confounded by solution depth (short paths give a large
b\* and a small speedup), so the within-instance trend is the fair link. The node count inside b\* is moderately linked to
time: Spearman rho between log(generated nodes LBA\* / MeshA\*) and the log speedup is 0.416 (n = 512).

![Left: b\* against K for LBA\* and MeshA\* with the nominal b(K). Right: the b\* gap against the measured night-pass speedup per (map, K).](../images/phase5/bstar_vs_K.png)

## 5.5 Mechanism: where the gain comes from

All evidence in this section is **counters from the day pass** (or timer shares from the separate profiled sample N2),
never night-pass times. It supports the "why" of RQ2; it does not decide it.

**Counters (48 instances per map, w = 1).** Median ratio MeshA\* / baseline, K = 1 to K = 4:

| counter | baseline | AR0304SR | ht_0_hightown | Moscow_0_512 | Labyrinth |
|---|---|---|---|---|---|
| generated nodes | LBA\* (= LBA\*-strong) | 0.5412 to 0.2543 | 0.6776 to 0.3416 | 0.5086 to 0.2399 | 0.6399 to 0.3084 |
| checked cells | LBA\* | 0.0539 to 0.0243 | 0.0612 to 0.0281 | 0.0531 to 0.0235 | 0.0594 to 0.0273 |
| checked cells | LBA\*-strong | 0.0857 to 0.0851 | 0.0904 to 0.0948 | 0.0778 to 0.0744 | 0.1060 to 0.1102 |
| checked cells | LazyLBA\* | 0.6580 to 0.3966 | 0.3504 to 0.1681 | 0.8728 to 0.5766 | 0.6454 to 0.3407 |

The generated-nodes saving grows with K on every map (Page z 11.50 to 12.00). Against LBA\*-strong the checked-cells
ratio is flat or *rises* (z -5.50 to 1.50 at w = 1), because LBA\*-strong also checks each shared trace once. So, as
pre-registered, **the K effect comes from fewer generated nodes (heap work), not from fewer collision checks.**
MeshA\* expands *more* nodes than LBA\* (about 5.2 to 6.7 times), but each expansion is a cheap cell step, while each LBA\*
expansion pushes a whole bundle of primitives into the heap.

![Time ratio (night pass) next to the counter ratios (day pass) at w = 1. The time ratio follows generated nodes, not checked cells.](../images/phase5/rq2_time_vs_counters.png)

**Sweeps A and B and Control C** (w = 1 only, 24 instances per map, secondary; AR0304SR and ht_0_hightown). They
separate the four things K changes at once.

- **Sweep A** (K = 4, turning limit omega x 0.75 / 1.0 / 1.5, so b = 42.625 / 51.75 / 59.625 and distinct geometries
  17.625 / 21.25 / 23.875): the generated-nodes ratio falls as b grows (z = 6.32 and 6.16), for example 0.3132 to 0.2654
  to 0.2094 on AR0304SR.
- **Sweep B** (K = 4, only speed copies change: b = 36.875 / 43.25 / 51.75 with the same 21.25 geometries and the same
  3384 configurations): the ratio falls again (z = 6.93 on both maps; 0.3657 to 0.3309 to 0.2716 on AR0304SR). More
  copies of the *same* traces alone make MeshA\* relatively better.
- **Control C** (K = 1 graph with the K = 4 heuristic strength, h-scale 1 / 1.75 = 0.5714): the weaker heuristic alone
  multiplies generated nodes by about 2.2 to 2.6 for both planners, but leaves the MeshA\* / LBA\* ratio almost unchanged
  (0.5647 to 0.5892 on AR0304SR, 0.6999 to 0.6958 on ht_0_hightown, against 0.2716 and 0.3479 at K = 4). So the weaker
  heuristic at high K is not what drives the speedup.
- Caveat: sweeps change the problem, so C\* changes in almost every sweep instance (Sweep B: 24 of 24 per map). The
  "unchanged C\*" subsets are empty or 1 instance, so these trends compare slightly different problems.

![Sweeps A, B and Control C: generated-nodes (top) and checked-cells (bottom) ratios, w = 1, 24 instances per map.](../images/phase5/sweeps_mechanism.png)

**N2 profiling (w = 1, 8 instances per map; timer shares are a lower bound by about 0.07 to 0.12).** The three Finals
loops of MeshA\* (heuristic, prune scan, jump scan) take a median 0.269 of its time at K = 1 and 0.335, 0.351, 0.344 at
K = 2, 3, 4 (heuristic alone 0.119 to 0.209). The rest (heap, successors, collision checks) is 0.65 to 0.73. For LBA\*
the heuristic is at most 0.010. Finals entries scanned per MeshA\* expansion (counter sample) about double from K = 1 to K = 4
(for example 9.6 to 21.6 on AR0304SR), the cost predicted by the Finals-growth finding of Section 3.2. These numbers picked the Phase 6
targets.

![N2 profiled sample: share of MeshA\* and LBA\* time in the heuristic and Finals loops versus heap, successors and collision checks.](../images/phase5/n2_profile_breakdown.png){width=72%}

## 5.6 RQ3: memory

The memory claim uses `search_memory_bytes` = peak live search nodes x bytes per node + closed states x 8 bytes (the
memory an ideal CLOSED hash set would need). The dense bitset and fixed tables are reported separately as costs of this
implementation. Counter sample, w = 1, median:

| K | LBA\* | LBA\*-strong | LazyLBA\* | MeshA\* | MeshA\* / LBA\* median ratio [95% CI] |
|---|---|---|---|---|---|
| 1 | 17.67 MiB | 17.67 MiB | 21.23 MiB | 12.27 MiB | 0.583 [0.497, 0.689] |
| 2 | 52.10 MiB | 52.10 MiB | 68.98 MiB | 23.05 MiB | 0.338 [0.284, 0.408] |
| 3 | 89.79 MiB | 89.79 MiB | 120.35 MiB | 32.32 MiB | 0.289 [0.245, 0.347] |
| 4 | 132.89 MiB | 132.89 MiB | 170.16 MiB | 41.62 MiB | 0.273 [0.233, 0.323] |

MeshA\*'s search memory falls from **0.583 to 0.273** of LBA\*'s, and the saving grows with K on every map (Page z 11.75
to 12.00). One exception at K = 1: on Labyrinth MeshA\* uses more (ratio 1.259), falling to 0.657 at K = 4. At w = 2 and 5
the ratio falls from 0.638 and 0.657 at K = 1 to 0.359 and 0.334 at K = 4.

**RSS check.** Spearman rho between (search memory + bitset + fixed tables) and the measured process peak RSS is
**0.939** over 9216 runs, and peak RSS is at least that estimate in 99.7% of runs, so the estimate tracks reality. The
largest peak RSS is 3134.6 MiB (LBA\*, K = 4). **Caveat:** MeshA\*'s dense closed bitset has one bit per (configuration,
cell): 105.8 MiB on the 512 x 512 maps and **317.2 MiB on Labyrinth at K = 4** (6.0 MiB for LBA\*). This is an
implementation cost, not a need of MeshA\*, and Phase 6, Iteration 3 removes most of it.

![RQ3: search_memory_bytes per planner, the MeshA\* / baseline ratio per map, and process peak RSS as a check.](../images/phase5/rq3_memory_vs_K.png)

# 6. Phase 6: improvement iterations

Three changes from the design's list of ideas were chosen from the Phase 5 evidence. All are **opt-in** with a new 4D
flag `--opt LIST` and compiled as template switches, so the default search (and every Phase 5 number) is unchanged.
A regression check of the Phase 6 binary without `--opt` against the Phase 5 binary gives median speedups 0.986 to
1.019 with all counters equal.

**Method: an interleaved benchmark that defeats thermal and load drift.** The first sequential rounds ran each
configuration as its own block while the laptop was in use; the same baseline binary, rerun at the end, was 15 to 28%
slower than at the start, more than the effects being measured. The decision run therefore runs all configurations back
to back on the same instance and K inside each of 4 repeats (baseline, `none`, iter1, iter2, iter3; 768 rows), so drift
hits all of them alike. Slice: 8 instances (2 per map, from the Phase 5 timing sample), K = 1..4, w = 1, **h-scale 0.99**
(so MeshA\* must return exactly the LBA\* cost), C++ CPU time, median of repeats, then median over the 8 instances. The
machine was under load (load average up to 5.22), so absolute times are slower than in Phase 5; only within-run ratios
are used, and these Phase 6 times are never mixed with Phase 5 numbers.

**Table 3.** The three iterations. Speedups are medians over 8 instances; each iteration is measured against the
previous one and builds on it.

| iteration | K = 1 | K = 2 | K = 3 | K = 4 | decision |
|---|---|---|---|---|---|
| 1. `finals`: group Finals rows by end cell, sort by cost | 0.919 | 1.051 | 1.051 | 1.055 | keep for K >= 2 |
| 2. `corridor`: skip single-successor corridor cells | 1.038 | 1.028 | 1.056 | 1.065 | keep |
| 3. `paged`: lazy 32 x 32 paged CLOSED bitset | 0.968 | 0.989 | 0.988 | 0.997 | keep (memory option) |

**Table 3b.** What each iteration changed besides time.

| iteration | evidence that motivated it (Phase 5) | measured side effect (K = 1 / 2 / 3 / 4) |
|---|---|---|
| 1. `finals` | Finals loops take 0.27 to 0.35 of MeshA\* time (N2) | heuristic Finals rows scanned 1.000 / 0.713 / 0.686 / 0.680; search bit-identical |
| 2. `corridor` | heap, successors and collision checks take 0.65 to 0.73 (N2) | expansions 0.933 / 0.884 / 0.838 / 0.821; median 1,128,625 corridor skips at K = 4 |
| 3. `paged` | dense closed bitset 317.2 MiB on Labyrinth at K = 4 (RQ3) | peak RSS 56.1 to 30.9 / 118.6 to 68.7 / 169.3 to 91.8 / 217.2 to 117.4 MiB; CLOSED 9 to 12 times smaller |

- **Iteration 1** is bit-identical in search (in one group the heuristic term is the same, so the min is the cheapest
  valid cost plus h with the same float operations). It saves about 5% at K = 2..4, less than the Finals share
  suggested, because the saved work is mostly cheap `is_free` tests. At K = 1 there are no copies to group, so it only
  adds an indirection (8% slower).
- **Iteration 2** follows an idea that upstream left as commented-out code. Skipped cells are closed so later duplicates
  are dropped. Exactness is checked on the loaded mesh file (a skipped successor must have the same Finals set). It keeps
  the RQ1 result because every non-initial state belongs to one bundle, so its g is fixed (F1 of the Section 3.4 proof).
  20 of 32 paths differ but have the same cost; 2 float32 costs differ in the last bit, and the double cost is equal.
- **Iteration 3** stores only the 32 x 32 pages of each layer that are touched. Same bits, same answers. On Labyrinth
  at K = 4 the closed structure drops from **317.2 MiB to 13.9 MiB and 17.9 MiB** on the two instances.

**Table 4.** Cumulative effect of `--opt finals,corridor,paged` against the Phase 5 binary.

| K | t baseline (s) | t all three (s) | speedup | MeshA\* speedup over LBA\*-strong | peak RSS (MiB) |
|---|---|---|---|---|---|
| 1 | 0.264 | 0.285 | 0.937 | 1.66x to 1.56x | 55.7 to 30.9 |
| 2 | 0.739 | 0.692 | 1.074 | 2.83x to 3.04x | 117.9 to 68.7 |
| 3 | 1.203 | 1.071 | 1.082 | 3.11x to 3.24x | 168.3 to 91.8 |
| 4 | 1.715 | 1.512 | **1.116** | **3.13x to 3.46x** | **215.8 to 117.4 (-46%)** |

At K = 4 the combined options make MeshA\* 1.116 times faster and lift its speedup over LBA\*-strong from 3.13x to 3.46x,
with 46% less peak RSS. All 32 runs of every configuration have 0 double-precision cost differences against the baseline
MeshA\* and against LBA\*-strong. The test suite grew from 153 to **161 tests, all passing**. Recommended use:
`--opt finals,corridor,paged` for K >= 2, and `--opt corridor,paged` (or the default) for K = 1. None of this changes the
Phase 5 conclusions, which were made with the default code.

![Phase 6: MeshA\* speedup over the baseline MeshA\* (left) and over LBA\*-strong (right) per K, 4 interleaved repeats.](../images/phase6/phase6_speedup_vs_K.png)

![Phase 6: MeshA\* peak RSS, CLOSED structure size and generated nodes per K for each iteration.](../images/phase6/phase6_memory_counters_vs_K.png)

# 7. Threats to validity

- **Reused 2D geometries (construct validity).** The speed dimension reuses the 384 paper curves: "same curves, different
  cost, sharp curves removed at high speed". Most of the growth of b(K) is speed copies of identical traces, while
  distinct geometries per state stay between 18 and 24. This is the situation in which MeshA\* is strongest and upstream
  LBA\* is weakest. LBA\*-strong (Section 3.5) is the main answer, and Sweep B shows the copy effect directly, but a speed
  model with speed-dependent curves (for example new curve fitting per speed) could give a smaller gain.
- **Speed step chosen by looking at b(K).** Step 0.25 was picked because b(K) grows with every K, which is part of the
  outcome studied (a researcher degree of freedom). The step 0.5 sensitivity check planned in the design (its data
  files were built in Phase 2) was not run in the 14 h Phase 5 protocol, so this threat is stated, not tested.
- **Simplified dynamics.** Speed changes are allowed on every primitive, including 1-cell ones, so the implied
  acceleration is largest on short primitives. A lateral-acceleration rule (speed squared times curvature) was not tried.
- **Reduced samples.** The 14 h budget (Section 4.3) gives 32 timing instances per map and 8 per stratum. Per-stratum
  tables are descriptive only. The weak cells are at w = 2 and 5 on Moscow_0_512, where most runs take a few milliseconds.
- **Timing noise.** One laptop (Apple M3 Pro), one compiler. The load guard's 1.0-core threshold is an assumption;
  488 of 9404 N1 rows (5.2%) are flagged, and the clean view changes 1 of 24 decisions.
- **Implementation anchor.** At K = 1 the 4D code is faster than upstream (MeshA\* / LBA\* ratio q = 0.82 against the
  upstream binary), so RQ2 compares K values inside the 4D code; upstream is shown alongside, not mixed in.
- **Heuristic at h-scale 1.0.** RQ2 and RQ3 use the paper's heuristic, which is not exactly consistent on the stored data;
  costs are proved within 1.00672 C\* and measured within 1.000158 C\*.
- **Phase 6 slice.** 8 instances at h-scale 0.99 on a loaded machine; the ratios are robust to drift by design, but the
  slice is small.

# 8. Limitations and future work

- A **speed-aware admissible heuristic** (one that knows the current speed and the acceleration limit) would make both
  planners faster; Control C shows that the heuristic weakness multiplies generated nodes by 2.2 to 2.6. It was left out
  of Phase 6 because it changes both planners and therefore the RQ2 comparison.
- **New geometries per speed** (curves re-fitted for each speed) to remove the main threat to validity.
- **Larger samples** (the original 100 counter and 52 timing instances per map) and the step 0.5 sensitivity check.
- **Tie-breaking toward larger g** and a hashed CLOSED set for MeshA\* (the paper notes only initial cells must be kept).
- A **goal radius** R > 0 would need the goal step of the Section 3.4 proof to be redone.

# 9. Conclusion

MeshA\* extends cleanly from (i, j, theta) to (i, j, theta, v). The extension is a renaming of the heading set (the paper's
Appendix D idea), and a new invariant proof shows that the code, with its dynamic heuristic, returns cost at most
w x max(1, x / 0.99333) x C\*: exactly optimal at h-scale 0.99, within 1.00672 C\* at the paper's h-scale 1.0. The experiment
agrees: 0 of 320 pairs differ at h-scale 0.99, and the worst ratio at 1.0 is 1.000158. The main hypothesis holds: MeshA\*'s
speedup grows with the number of speed levels in 23 of 24 cells (22 of 24 without load-flagged runs), from 1.20 to 1.72
at K = 1 to 2.96 to 4.50 at K = 4 at w = 1, and nearly as much against a baseline that shares trace checks. The reason is
not collision checking but the heap: MeshA\* generates far fewer nodes as the number of primitives per state grows, which
the b\* gap, Sweeps A and B and Control C all confirm. MeshA\* also needs 0.273 of LBA\*'s search memory at K = 4. Three
measured optimizations add a further 1.116x at K = 4 and cut peak RSS by 46%, so the remaining weak spot of the method
(the dense closed bitset) is an implementation cost, not a property of MeshA\*.

# References

1. M. Agranovskiy and K. Yakovlev. MeshA\*: Efficient Path Planning with Motion Primitives. *Proceedings of the AAAI
   Conference on Artificial Intelligence*, 40(43):36785-36792, 2026. doi:10.1609/aaai.v40i43.41004. Extended version
   with Appendices A to D: arXiv:2412.10320v2.
2. PathPlanning/MeshAStar, official implementation (MIT license), https://github.com/PathPlanning/MeshAStar, commit 12574ff.
3. S. Russell and P. Norvig. *Artificial Intelligence: A Modern Approach*, 4th edition. Pearson, 2021 (Sections 3.1, 3.3,
   3.5, 3.6, 11, 26.5).
4. M. Pivtoraiko, R. A. Knepper and A. Kelly. Differentially constrained mobile robot motion planning in state lattices.
   *Journal of Field Robotics*, 26(3):308-333, 2009.
5. J. Chen and N. R. Sturtevant. Necessary and sufficient conditions for avoiding reopenings in best first suboptimal
   search with general bounding functions. *Proceedings of the AAAI Conference on Artificial Intelligence*, 35, 2021.
6. N. R. Sturtevant. Benchmarks for grid-based pathfinding. *IEEE Transactions on Computational Intelligence and AI in
   Games*, 4(2):144-148, 2012.
7. E. B. Page. Ordered hypotheses for multiple treatments: a significance test for linear ranks. *Journal of the
   American Statistical Association*, 58(301):216-230, 1963.
8. S. Holm. A simple sequentially rejective multiple test procedure. *Scandinavian Journal of Statistics*, 6(2):65-70, 1979.

# Appendix: where every number comes from

| report section | source files |
|---|---|
| 3.1, 3.2 | `results/phase1_primitive_stats_step*.txt`, `results/phase2_counts.csv`, `results/phase2_counts_vs_phase1.txt`, `docs/DESIGN.md` 2, 3 |
| 3.3, 3.4 | `docs/DESIGN.md` 1.3, 1.4, 4, 4.1, 5; `results/phase3_hscale_case.txt` |
| 3.6 | `results/phase4_2d_regression_summary.txt`, `results/phase5prep_k1_anchor_summary.txt`, `results/phase6_tests_after.log` |
| 4 | `docs/DESIGN.md` 7, 7.8, 7.9; `docs/PHASE5_RUNBOOK.md`; `docs/BUGS.md` B-013, B-014, B-015 |
| 5 | `results/phase5_summary.md` and `.json` (built by `scripts/phase5_analyze.py` from `results/phase5_counter.csv`, `phase5_timing.csv`, `phase5_profiled.csv`) |
| 6 | `docs/ITERATIONS.md`, `results/phase6_summary.md` and `.json`, `results/phase6_interleaved.csv` |

How to rebuild everything: `docs/HOW_TO_RUN.md`.
