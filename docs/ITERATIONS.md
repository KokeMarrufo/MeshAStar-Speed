# ITERATIONS

Each entry: hypothesis (with profiling evidence), change, tests pass, measurement, keep or revert (before and after numbers).

Phase 6 (Student, 2026-12-01). Three iterations from DESIGN.md 10.3, chosen from the Phase 5 evidence
(results/phase5_summary.md sections 5, 7 and 8). Every number below comes from results/phase6_summary.md,
which scripts/phase6_analyze.py builds from results/phase6_interleaved.csv.

## 0. Setup shared by the three iterations

### How the changes are switched on
All three changes are opt-in with a new 4D flag `--opt LIST` (comma separated: `finals`, `corridor`, `paged`, or `none`).
Without `--opt` the program runs the same search as before Phase 6, so:
- the T7b counter parity with the Python prototype and every other earlier test see the old default search;
- the default stats line is unchanged (the new keys `opt`, `corridor_skips`, `closed_set_bytes` are only written with `--opt`);
- 2D mode is untouched (`--opt` without `--speeds` is refused with exit code 2, like the other 4D flags).

The switches are template parameters, not run-time `if`s (`TreeT<PAGED>`, `MeshPlanner<Tree, FIN, COR>`, and
`run_mesh` / `run_lattice` in src/KC_speed4d.cpp pick one of the compiled versions). A first version used run-time flags;
in round 1 the binary without `--opt` was 4 to 6% slower than the Phase 5 binary (results/phase6_r1_summary.md, section 2,
"Final binary, no --opt"). With compile-time switches the default code is the same as before, and the interleaved
check below shows no slowdown.

Files changed: src/KC_speed4d.cpp, include/KC_speed4d.hpp (Options4D fields, parse_opt_list), src/KC_testing.cpp
(the `--opt` option, help text, 2D refusal message). New: scripts/phase6_bench.py, scripts/phase6_analyze.py,
tests/test_phase6_opt.py, results/phase6_*, images/phase6/.

### Benchmark slice (scripts/phase6_bench.py)
- 8 instances, 2 per paper map, taken from the Phase 5 N1 sample (no random numbers): AR0304SR #1604 and #2810,
  ht_0_hightown #1665 and #2614, Moscow_0_512 #2057 and #4956, Labyrinth #3061 and #4519 (start and goal states are in the script).
- K = 1, 2, 3, 4, w = 1, h-scale = 0.99 (the RQ1 setting where MeshA* must return exactly the LBA* cost).
- One planner per process, CPU time limit 120 s per run, memory limit 6144 MiB, a total time budget, one CSV row per run, resume.
- Time = C++ `search_time_s` (CPU seconds, CLAUDE.md rule 8). Per run: median of the repeats. Per K: median over the 8 instances.
  Speedup = t_before / t_after on the same instance, then the median over the 8 instances.

### Why the decision data is interleaved
I first ran each configuration as its own block, one after the other (rounds 1 and 2, results/phase6_r1_*.csv and
phase6_r2_*.csv). The laptop was in use (load average 3 to 6.6). In round 2 the same baseline binary, run again at the end,
was 15 to 28% slower than at the start (K = 4 median 1.374 s at the start, 1.755 s at the end; results/phase6_summary.md
section 5). That drift is bigger than the effects I want to measure, so blocks run one after the other cannot decide anything.

The decision run (results/phase6_interleaved.csv, 768 rows, 1288 s) runs all configurations back to back on the same
instance and K inside each of 4 repeats: baseline (the Phase 5 binary, kept as phase6_bins/mesh_astar_baseline, with
MeshA* and LBA*-strong), `none` (the Phase 6 binary without --opt), iter1, iter2, iter3. Drift then hits all of them alike.
Max load average during the run: 5.22, so absolute times are slower than in Phase 5; only the ratios are used.

### Regression check: Phase 6 binary without --opt against the Phase 5 binary
| K | median speedup [min, max] | counters |
|---|---|---|
| 1 | 0.991 [0.946, 1.015] | all equal |
| 2 | 1.019 [0.980, 1.043] | all equal |
| 3 | 0.986 [0.962, 1.037] | all equal |
| 4 | 1.001 [0.969, 1.033] | all equal |

So the default path did not get slower (all medians within 1.5% of 1) and its counters, costs and paths are identical.

## Iteration 1: Finals rows grouped by end cell and sorted by cost (`--opt finals`)

Hypothesis. Phase 5 N2 profiling: the three Finals loops (heuristic, prune scan, jump scan) take a median 0.269 of MeshA*'s
time at K = 1 and 0.335 to 0.351 at K = 2 to 4 (results/phase5_summary.md section 7). Speed copies of one geometry end in the
same cell, so most rows of a Finals list share an end cell and repeat the same `is_free` test and the same `sqrtf`.
Grouping the rows by end cell and sorting each group by cost should cut the rows scanned and make MeshA* faster at K >= 2.

Change (MeshPlanner::build_groups, heuristic_grouped, prune_scan_grouped, jump_scan_grouped). For each configuration the
Finals rows are put in groups with the same (di, dj), each group sorted by cost (stable sort). Per group: one `is_free` test
and at most one `h_L`. Inside a group the first row that is not closed is the cheapest valid one, so the loop stops there.
Why the result is bit for bit the same: in one group `h_L` is the same for every row, so the min over valid rows is
(cheapest valid cost) + h_L with the same float operations as before; when no row is valid the min is
(cheapest cost) + 1e9, because float rounding is monotone. The jump scan still stops at 2 valid rows, and when there is
exactly 1 valid row it is the same row. So the search is the same; only the scan counters change.

Optimality. 32 / 32 runs: same float32 cost, same cost_f64 and same path as the baseline; 0 cost_f64 differences against
LBA*-strong. Expansions, generated nodes, OPEN size and closed counts are equal to the baseline (counter ratios 1.000).

Measurement (interleaved, median over 8 instances):
| K | t baseline (s) | t iter1 (s) | speedup vs baseline [min, max] | finals_entries_scanned ratio | prune_finals_scanned ratio | jump_finals_scanned ratio |
|---|---|---|---|---|---|---|
| 1 | 0.264 | 0.287 | 0.919 [0.886, 0.973] | 1.000 | 1.000 | 1.000 |
| 2 | 0.739 | 0.697 | 1.051 [1.012, 1.091] | 0.713 | 1.093 | 0.927 |
| 3 | 1.203 | 1.167 | 1.051 [0.906, 1.178] | 0.686 | 1.134 | 0.943 |
| 4 | 1.715 | 1.569 | 1.055 [0.952, 1.156] | 0.680 | 1.134 | 0.950 |

(The prune and jump counters count one test per group plus one per extra row, so they are not the same unit as before;
the heuristic counter is the clean one.) At K = 1 every group has one row (no speed copies), so grouping only adds an
indirection and the run is 8% slower. At K = 2 to 4 the heuristic scans 29 to 32% fewer rows and MeshA* is about 5% faster.

Decision: KEEP, as an opt-in for K >= 2. It is a modest gain (about 5%), smaller than the Finals share suggested, because the
saved work is mostly cheap `is_free` tests and the heap still dominates. Not useful at K = 1 (8% slower), which is
explained by the data: no copies to group.

## Iteration 2: corridor skipping (`--opt corridor`, on top of iteration 1)

Hypothesis. Phase 5 N2: the part of MeshA*'s time outside the Finals loops (heap, successors, collision checks) is
0.656 to 0.731 (results/phase5_summary.md section 7). Many non-initial cells have exactly one successor, and that successor
is non-initial. Upstream already wrote this idea as a commented-out successor loop (src/KC_search_params.cpp:306-404):
the successor has the same Finals, g does not change (cost 0), so pushing it and popping it again is wasted heap work.
Skipping those cells should cut pushes and pops and make MeshA* faster.

Change (MeshPlanner::expand, check_corridor_rule, TreeT::close_cell). After the direct-jump test of a non-initial node
(so it has at least 2 valid endpoints), while the current cell has exactly one successor and that successor is non-initial:
check the cell (blocked: stop, no successor; already closed: stop, no successor, as the normal prune would do), close it,
count a corridor skip and go on from it. Then the normal successor loop runs from the last cell. I close the skipped cells
(upstream does not) so that a later duplicate is dropped like in the normal search. Exactness of the rule is checked once
on the loaded mesh file: for every such configuration the successor's Finals set (end configuration, end cell, primitive,
cost) must equal the cell's; otherwise the planner stops with status "error". It passed for K = 1 to 4.
Why it keeps the RQ1 result: each non-initial state belongs to one bundle (one initial cell), so its g is fixed (DESIGN.md 4.1 F1)
and closing it early cannot close a better copy; the skipped successor has the same h now and would not be pruned or jump.
The search order changes: a skipped cell is expanded right away, while the normal search may push it with a larger f
(its endpoints may have been closed since its parent was made) and expand it later or never.

Optimality. 32 / 32 runs solved with the same cost_f64 as the baseline and 0 cost_f64 differences against LBA*-strong.
20 of 32 paths differ (another path of the same cost) and 2 of 32 float32 costs differ in the last bits
(AR0304SR #2810 K = 3: 250.41542 against 250.41544; ht_0_hightown #1665 K = 2: 174.44084 against 174.44083) because
float32 g adds the same primitive costs in another order; cost_f64 is equal in both cases.

Measurement (interleaved, median over 8 instances; reference = iteration 1):
| K | t iter1 (s) | t iter2 (s) | speedup vs iter1 [min, max] | speedup vs baseline | expansions ratio | generated ratio | closed_count ratio | corridor skips (median) |
|---|---|---|---|---|---|---|---|---|
| 1 | 0.287 | 0.276 | 1.038 [0.968, 1.076] | 0.956 | 0.933 | 0.955 | 1.108 | 161209 |
| 2 | 0.697 | 0.680 | 1.028 [1.005, 1.073] | 1.078 | 0.884 | 0.932 | 1.160 | 487657 |
| 3 | 1.167 | 1.074 | 1.056 [1.000, 1.119] | 1.098 | 0.838 | 0.907 | 1.199 | 829031 |
| 4 | 1.569 | 1.469 | 1.065 [1.007, 1.106] | 1.111 | 0.821 | 0.897 | 1.209 | 1128625 |

The gain grows with K, like the number of skips. It is smaller than the drop in expansions (18% at K = 4) because the
skipped cells still cost a closed check and a bit write, and because some skipped cells are cells the normal search would never
have expanded (closed_count goes up 11 to 21%, and search_memory_bytes goes up from 53.4 to 58.6 MiB median at K = 4,
since each closed state counts 8 bytes).

Decision: KEEP (opt-in). 3 to 6.5% faster than iteration 1 at every K, and the cumulative gain over the baseline is
7.8 to 11.1% at K = 2 to 4.

## Iteration 3: paged CLOSED set (`--opt paged`, on top of iterations 1 and 2)

Hypothesis. RQ3 (results/phase5_summary.md section 8): MeshA*'s dense closed bitset has one bit per (configuration, cell),
317 MiB on Labyrinth at K = 4 (6 MiB for LBA*), and almost all of it is never touched. Storing only the parts that are used
should cut peak RSS a lot at a small time cost (one more memory load per closed test).

Change (TreeT<true>). The bitset is split into pages of 32 x 32 cells of one layer (1024 bits, 16 words). A directory with one
uint32 per page (0 = no page yet) points into a growing page array; a page is made the first time one of its states is closed.
Same bits, same answers, so the search and every counter are unchanged. `closed_set_bytes` reports directory + pages; the
dense `bitset_bytes` is 0 in this mode. It also works for the lattice planners (tested), but they do not need it.

Optimality. Same costs, paths and counters as iteration 2 (all counter ratios 1.000).

Measurement (interleaved, median over 8 instances; reference = iteration 2):
| K | t iter2 (s) | t iter3 (s) | speedup vs iter2 [min, max] | speedup vs baseline | peak RSS iter2 -> iter3 (MiB) | CLOSED bytes iter2 -> iter3 (MiB) |
|---|---|---|---|---|---|---|
| 1 | 0.276 | 0.285 | 0.968 [0.915, 1.015] | 0.937 | 56.1 -> 30.9 | 27.6 -> 2.4 |
| 2 | 0.680 | 0.692 | 0.989 [0.977, 1.018] | 1.074 | 118.6 -> 68.7 | 54.2 -> 5.7 |
| 3 | 1.074 | 1.071 | 0.988 [0.940, 1.051] | 1.082 | 169.3 -> 91.8 | 80.6 -> 6.5 |
| 4 | 1.469 | 1.512 | 0.997 [0.950, 1.045] | 1.116 | 217.2 -> 117.4 | 106.2 -> 11.3 |

Labyrinth at K = 4 (rep 1, results/phase6_interleaved.csv): closed structure 317.2 MiB -> 13.9 MiB (#3061) and 17.9 MiB (#4519);
peak RSS 430 -> 124 MiB and 485 -> 177 MiB.

Decision: KEEP (opt-in, as the memory option). Peak RSS drops 42 to 46% (median) and the CLOSED structure 9 to 12 times (medians),
for a time cost of 0.3 to 3% (medians 0.968 to 0.997; at K = 2 to 4 inside the instance spread). This answers the RQ3 caveat:
the 317 MiB bitset was an implementation cost, not a need of MeshA*.

## Cumulative effect (all three kept, `--opt finals,corridor,paged`, against the Phase 5 binary)

| K | t baseline (s) | t all three (s) | speedup | MeshA* / LBA*-strong: baseline -> all three | peak RSS (MiB) |
|---|---|---|---|---|---|
| 1 | 0.264 | 0.285 | 0.937 | 1.66x -> 1.56x | 55.7 -> 30.9 |
| 2 | 0.739 | 0.692 | 1.074 | 2.83x -> 3.04x | 117.9 -> 68.7 |
| 3 | 1.203 | 1.071 | 1.082 | 3.11x -> 3.24x | 168.3 -> 91.8 |
| 4 | 1.715 | 1.512 | 1.116 | 3.13x -> 3.46x | 215.8 -> 117.4 |

(The LBA*-strong times are from the same interleaved run and the same code as Phase 5.)

Summary: about 7 to 12% faster at K = 2 to 4 and 42 to 46% less peak RSS; at K = 1 6% slower, so for K = 1 the useful
setting is `--opt corridor,paged` or the default. None of this changes the Phase 5 conclusions: Phase 5 numbers were made with
the default code, and the speedup over LBA*-strong still grows with K (a little more with the changes). Recommended use:
`--opt finals,corridor,paged` for K >= 2.

Not tried (DESIGN.md 10.3, left for future work): the speed-aware admissible heuristic (would change both planners and
the RQ2 comparison), tie-breaking toward larger g, and the LBA* closed check before the trace check (that is LBA*-strong already).

## How to reproduce
```
make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"
cp mesh_astar phase6_bins/mesh_astar_phase6      # phase6_bins/mesh_astar_baseline is the Phase 5 binary
/usr/bin/python3 scripts/phase6_bench.py --out interleaved --reps 4 --budget-min 45 \
  --config "baseline|phase6_bins/mesh_astar_baseline||mesh,lba_strong" \
  --config "none|phase6_bins/mesh_astar_phase6||mesh" \
  --config "iter1|phase6_bins/mesh_astar_phase6|finals|mesh" \
  --config "iter2|phase6_bins/mesh_astar_phase6|finals,corridor|mesh" \
  --config "iter3|phase6_bins/mesh_astar_phase6|finals,corridor,paged|mesh"
.venv/bin/python scripts/phase6_analyze.py     # results/phase6_summary.md, .json, images/phase6/*.png
/usr/bin/python3 -m unittest discover -s tests
```
Figures: images/phase6/phase6_speedup_vs_K.png (speedup over the baseline MeshA* and over LBA*-strong, per K),
images/phase6/phase6_memory_counters_vs_K.png (peak RSS, CLOSED bytes and generated nodes per K).
