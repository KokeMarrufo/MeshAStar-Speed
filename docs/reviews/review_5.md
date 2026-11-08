# Review 5: Phase 4 (C++ port of the 4D planners), round 1

Reviewer: Professor (COMP 8700 Introduction to AI, University of Windsor, MAC, Fall 2026)
Date: 2026-11-07
Phase reviewed: Phase 4, C++ 4D mode of ./mesh_astar (LBA*, LBA*-strong, LazyLBA*, MeshA*). Review round for this phase: 1.

Files read: CLAUDE.md, docs/STATUS.md (Phase 4 evidence, Phase 4 follow-up, Gate log including the Tester line),
docs/DESIGN.md (6.2, 6.3, 7, 13 items 1 to 9), docs/RECON.md section 9, docs/FEEDBACK_LOG.md, docs/BUGS.md,
docs/reviews/review_1.md to review_4.md.
Code: include/KC_speed4d.hpp (all), src/KC_speed4d.cpp (search core, planners, run and output, lines 630 to 1474;
readers skimmed), `git diff 12574ff -- src/KC_testing.cpp Makefile`, scripts/phase4_lib.py (batch part),
tests/test_phase4_cpp.py (test list), tests/run_phase4_oracle.py (structure).
Results: results/phase4_t7b_summary.txt, phase4_t7b_long.csv, phase4_t7b_long_retry.csv, phase4_k1_equivalence.csv,
phase4_2d_regression.csv, tester_phase4_oracle_summary.txt, env.txt.

Checked myself (my runs are not saved in results/; the Student must not quote them as results):
- ./mesh_astar --help shows the 4D options; the binary is newer than both edited source files.
- 2D mode: the README example at w = 8 gives result files equal to res/phase0/ in every line except the time lines,
  for all three planners.
- B-011: `--timelimit 5` in 4D mode now exits 2 and names the bad option. B-012: `--weight 1e40` exits 2.
  `--time-limit=-1` exits 2. Both fixes hold. BUGS.md still lists both as Open; the Tester must close them.
- Proof contract: I read every C++ line named in DESIGN 13 item 8 (652, 661, 701 to 723, 742 to 753, 788, 866, 871,
  890, 1011, 1018, 1022 to 1026, 1036, 1056 to 1062, 1080, 1100, 1123, 1140). All are right and the code does what
  the row says. `#pragma clang fp contract(off)` at line 25 keeps the float32 order of DESIGN 13 item 1.
- One single 4D run, Labyrinth K = 4, LBA*, start 199 273 3 1, --time-limit 30, alone on the machine:
  timeout after 1,969,152 expansions in 30.0 s CPU (about 65,600 expansions per s), 30.16 s wall, peak RSS 507 MB.
- AR0304SR K = 4, start 402 292 0 1, goal 93 333 15 0 (a Part 3 long instance), alone, w = 1, h-scale 0.99:
  MeshA* 1.321 s, LBA* 4.713 s CPU. The same runs in results/phase4_t7b_long.csv (5 workers) took 2.220 s and
  7.505 s. So parallel load made both about 1.6 to 1.7 times slower.
- Same instance with --profile-heuristic: MeshA* 1.321 -> 1.397 s (+5.7%), heuristic_time_s 0.255 s (19% of search
  time) over 4.01 million calls; LBA* 4.713 -> 5.176 s (+9.8%), heuristic_time_s 0.214 s over 14.18 million calls.
  For LBA* the timer costs about 33 ns per call and the measured time is about 15 ns per call, so most of the LBA*
  heuristic_time_s is the timer itself, not the sqrtf. For MeshA*, finals_entries_scanned is 64.4 million, but the
  untimed Finals loops in should_prune and the jump scan another 35.6 million entries (prune_finals_scanned 13.6 M,
  jump_finals_scanned 22.0 M).
- From results/phase4_k1_equivalence.csv (4D --speeds 1, variant a) against the ref_median_s column of
  results/phase4_2d_regression.csv (upstream 2D binary), pairs with reference time above 0.05 s: median 4D / 2D
  time is 1.32 for LBA* (41 pairs), 1.35 for LazyLBA*, 0.90 for MeshA* (39 pairs). The per-pair MeshA* / LBA* time
  ratio in 4D is a median 0.68 times the same ratio in 2D (41 pairs, range 0.48 to 0.98). The two files were not
  timed under the same load (4 workers against one process at a time), so this is a warning, not a result.

## Previous required changes (review_4.md): honoured?

| Item | Verdict |
|---|---|
| 1. Stale text, RQ1 at h-scale 1.0 pre-registered, "Python runtimes are never results" | Done before Phase 4 (DESIGN 7.5, 13 item 5, CLAUDE.md rule 8). |
| 2. Runtime hygiene (limit, budget, incremental output, resume) | Done. scripts/phase4_lib.py run_batch has all four; summaries print timeouts and max time / limit. The 80th row is closed. |
| 3. Profile saved | Done (results/phase3_profile.txt, DESIGN 13 item 6). |
| 4. Independent oracle and longer instances for K >= 2 (Phase 4 gate) | Done, and well. Tester: own Dijkstra on all 120 short paper instances per K, 1920 of 1920 C++ rows agree (largest relative difference 2.88e-07), 3456 paths valid with the Tester's checker. Student: 20 top-quartile paper instances per map and K, up to 341 primitives and 11.6 million LBA* expansions, three planners equal in cost on 320 of 320 pairs. Python only on a bounded subset with a limit. This answers the "thin oracle" and "too short" concerns of review_4. |
| 5. Contract mapping with file:line, reject w < 1 (Phase 4 gate) | Done. 7-row table in DESIGN 13 item 8 with Python and C++ columns, re-checked by the Tester and by me. 4D mode refuses w < 1, nan, inf and 1e40; 2D mode keeps the upstream rule. |

## Phase 4 judgement

### Is the port correct and faithful?
Yes. This is a careful port. The C++ code reads like the Python prototype: the same names, the same order of
checks, comments that point to the upstream lines being copied. The evidence is strong and layered:
1. Counter-exact with Python on every one of the 5184 Tester T7 planner rows (expansions, checked cells, generated
   nodes, heuristic calls, Finals counters, closed counts), plus 213 of 213 fresh rows including peak OPEN size and
   the primitive sequence. This shows the float32 order and the libc++ tie-breaking survive the port.
2. Counter-exact with the upstream 2D planners at K = 1 (T2, 82 of 82 pairs, both file variants). Because the 4D
   code is a separate implementation, this is a real check of the port against upstream, not a self-check.
3. Independent of both: the Tester's Dijkstra (1920 rows), the Tester's path checker (3456 paths), the 4.1 bound at
   w = 2 and h-scale 1.0 (1536 rows), and three-planner agreement on 320 long instances.

The design choice to put all 4D code in a new module and leave KC_search_params.cpp alone is right: it protects rule
1 and makes T2 meaningful. The deviations in DESIGN 13 item 9 are reasonable and honestly listed. Small points:
- LBA*-strong throws std::runtime_error (not FileError) if a geometry has more than 8 copies. With K <= 4 this cannot
  happen, but an uncaught exception aborts the process with no stats line. Catch it like FileError.
- Tree construction (the bitset, 332,660,736 bytes for MeshA* on Labyrinth at K = 4) and the table build in the
  MeshPlanner constructor are outside search_time_s. That is the same convention as upstream (KC_algorithms.cpp
  starts the clock after the params object is built), so it is fair, but for RQ3 ("configuration cost") this setup
  time is part of what MeshA* pays. Report it (see required change 5).

### Is the proof contract really implemented?
Yes, all 7 items, and I checked them on the code, not only on the table:
1. Initial cells get w x h_L with no Finals scan (1022 to 1026); should_prune returns false for an open initial
   configuration (1057).
2. The 1e9 rule, the prune and the jump count all go through valid_end (1018): free and not closed. Nothing else.
3. OPEN is a std::priority_queue: only push and pop exist; pop_best drops closed duplicates (701 to 710).
4. close() only ORs a bit in (715). No code clears a bit.
5. Goal test right after pop, before expand (788); MeshA* non-initial cells are never goals (1080 to 1084).
6. Corridor rows cost 0.0f (1011), the jump adds the full float cost (1123).
7. One h_lattice (742 to 748) used by both families.
The contract is real, and the Tester checked it independently. Good.

### Is 2D mode really unbroken?
Yes. The diff of src/KC_testing.cpp only adds: new options, a dispatch when --speeds is given, the 4D-only flags
refused in 2D, the weight parse moved after the option loop (same stof), and check_2d_files before the upstream
loaders. The 2D search path is untouched. Evidence: 246 of 246 result files equal to Phase 0 (Student and Tester,
own runners), my own README w = 8 check, and an A/B timing against the upstream binary built from 12574ff with a
noise estimate (median ratio 0.9975 to 1.0126 per planner, inside an 8.65% run-to-run spread). The A/B timing is
exactly the right method. The only 2D behaviour change is that a broken control or mesh file now stops with exit 2
instead of loading garbage, which is an improvement and is documented.

### B-011, B-012 and the 8 timeouts
B-011 was a real Phase 5 risk (a typo silently removes the time limit) and it is fixed the right way: strict in 4D,
upstream behaviour in 2D, a test for each case. B-012 is fixed and the JSON can no longer hold inf or nan. Both are
verified by me; BUGS.md must be updated by the Tester.

The 8 first-pass timeouts are the most important finding of this phase, and STATUS explains them too quickly. The
facts from results/phase4_t7b_long.csv and _retry.csv: the timed-out runs had done 7.0 to 9.4 million expansions in
600 s CPU (about 12,000 to 16,000 per s); the same runs solved in 134.6 to 211.2 s CPU on retry (8.1 million
expansions in 144 s, about 56,000 per s); my lone run did about 65,600 per s. So the same deterministic search used
3 to 4 times more CPU time in the first pass. Wall time was 663 to 792 s for 600 s of CPU (the Mac also slept
during this run). STATUS says this was efficiency cores. That is a plausible hypothesis, but it is not shown, and
memory pressure is another one: these LBA* runs generate 170 to 280 million nodes, keep every expanded node, and
2 Python workers ran at the same time. Even the small AR0304SR instance above was 1.6 to 1.7 times slower in the
long run than alone. The lesson for Phase 5 is clear: CPU time on this M3 Pro is not a fixed property of the run.
It depends on the load, and the effect may not be the same for LBA* (memory heavy) and MeshA*. If LBA* suffers more
under load, parallel timing inflates the MeshA* speedup, which is exactly the RQ2 quantity. This must be measured
before Phase 5, not assumed (required change 1).

### Evidence quality
Every Phase 4 number in STATUS that I checked traces to results/ (T7b parts 1 to 3, the retry, the 2D A/B summary,
the K = 1 summary, the reader-reject file, bitset bytes, the Tester oracle summary). The text says clearly what is
and is not compared, and why Python is not an independent oracle. Two weak spots:
- STATUS still has the paragraph "Test suite after Phase 4 ... FAILED (failures=2)". It is history now (the
  follow-up shows 128 tests OK). Mark it as superseded so a reader does not think the suite fails.
- The cause of the 8 timeouts is stated as fact. Write it as a hypothesis until change 1 tests it.

### Phase 5 readiness: protocol and timing on this machine
The protocol in DESIGN 7 is good on statistics (stratified sample, two views for censoring, Wilcoxon with Holm, Page's
trend test pre-registered, LBA*-strong as a second baseline, sweeps A and B, Control C). It is weak on how a time is
measured, and Phase 4 has now shown why that matters. My concerns, in order:
1. Load. "At most 4 workers on 5 performance cores" is not enough. macOS gives no core pinning, so a worker can land
   on an efficiency core, and memory-heavy runs can slow each other. Counters are deterministic and can run with any
   number of workers; times cannot. Separate the two: a counter pass (parallel, all runs) and a timing pass (few
   workers, repeated, under a checked condition).
2. Repeats. "5% of runs repeated" measures noise but does not reduce it. With per-instance ratios, each timed run
   should be repeated (for example 3 times, median), with the planners of one instance interleaved (ABAB order) so a
   slow period hits both.
3. Short runs. Many paper instances finish in a few milliseconds (Tester oracle: max 0.116 s on the short set).
   clock() has microsecond steps on macOS but the run-to-run noise at that scale is large. Runs under a threshold
   (for example 20 ms) need repeats until the total is long enough, or they are flagged and analysed separately.
   Stratum 1 of DESIGN 7.2 will be mostly such runs.
4. CPU time against wall time. The limit and the reported time are CPU time (clock()). Keep that, but also record
   wall time, wall / CPU, peak RSS (getrusage ru_maxrss can go into the stats JSON) and involuntary context
   switches, and flag runs where wall / CPU > 1.05. Run under `caffeinate -i`, on power, with no Python jobs.
5. The 60 s limit. Part 3 shows LBA* and LBA*-strong on Labyrinth at K = 4 in the top stratum need 135 to 211 s CPU
   alone. So at 60 s most of that cell will time out for the baselines and not for MeshA*. The censored view handles
   this (the ratio becomes a bound), and the 10% rule in 7.4 will fire. That is fine, but the pilot must report it
   and the budget estimate must include the 180 s case.
6. K = 1 anchor. My quick look at the existing files says the 4D code changes the relative speed of the planners at
   K = 1 (4D LBA* about 1.3 times slower than upstream LBA*, 4D MeshA* about 0.9 times). If this holds under equal
   load, the K = 1 speedup of the 4D code is not the upstream speedup, and RQ2 ("grows with K") will start from a
   different level than the paper. RQ2 can still be answered inside the 4D code, but the report must show the K = 1
   anchor next to upstream and explain the constant factors.
7. heuristic_time_s. As built it cannot answer the RQ2 question "is the Finals cost the reason" honestly: (a) the
   timer overhead is larger than the LBA* heuristic itself and about 20 to 30% of the MeshA* per-call time, and it
   is not subtracted; (b) it times only heuristic(), while should_prune and the jump scan 55% as many Finals entries
   again without a timer; (c) it is wall time (steady_clock) divided by a CPU-time search_time_s. The counters
   (finals_entries_scanned, prune_finals_scanned, jump_finals_scanned, checked_cells) are exact and are the better
   main evidence; the timer needs calibration and a cross-check with a sampling profiler.
8. Memory for RQ3. search_memory_bytes, bitset_bytes and fixed_table_bytes exist, as DESIGN 6.2 asks. Peak RSS (6.2
   step 3) is not yet in the stats output; add it, because it is also what decides how many workers fit in 36 GB.

None of these is a flaw in the port. They are about whether Phase 5 numbers will mean what the report says they mean.

## Phase 4 decision: ACCEPTED

Reason: the port is correct, faithful to DESIGN and to the prototype, counter-exact with both the prototype and the
upstream 2D code, and checked against independent oracles on short and long instances for every K. All 7 contract
items are implemented and verified. 2D mode is unchanged in results and in timing. Review_4 changes 4 and 5 are met.
B-011 and B-012 are fixed (verified; BUGS.md to be closed by the Tester). The required changes below are about the
Phase 5 measurement method. Changes 1 to 4 must be done before Phase 5 starts (they are the pilot); change 5 at the
Phase 5 gate.

## Scores (projection of the whole project as it stands after Phase 4)

| Item | Points | Score | Justification |
|---|---|---|---|
| Link to AI course concepts | 15 | 12 | A* invariants (goal at pop, no reopening, consistency vs admissibility) are now enforced and checked in C++. b* (DESIGN 1.8) still not measured; no new concept this phase. |
| Technical correctness | 20 | 18 | Counter-exact port, contract verified line by line, independent Dijkstra on 1920 rows, long instances agree, 2D unchanged. Minus: heuristic_time_s design does not measure what RQ2 needs; K = 1 constant factors not examined. |
| Experimental rigor | 20 | 15 | A/B 2D timing with a noise estimate, long top-quartile instances, bounded runs with resume. Minus: Phase 4 itself shows a 3 to 4 times CPU-time swing under load, and the Phase 5 timing method has not been calibrated. |
| Iterations and improvement | 10 | 5 | Fast fix loops (B-011, B-012, the retry). Still no measured algorithmic iteration; this is Phase 6 work. |
| Report quality | 15 | 11 | STATUS evidence is clear and traceable, deviations listed, contract table. Minus: stale "FAILED" paragraph, a hypothesis stated as a cause, DESIGN is long and needs a short "how a time is measured" section. |
| Reproducibility | 10 | 9 | One build command, seeds, instance lists, resumable runners, upstream A/B binary from a commit. Peak RSS and run conditions not yet recorded per run. |
| Original contribution | 5 | 4 | Separate 4D module that makes T2 a real cross-implementation check; long-instance oracle by three-planner agreement. |
| Oral-exam readiness | 5 | 4 | Phase 3 answers are written and good. Phase 4 timing questions below are not yet answered. |
| Total | 100 | 78 | Up from 74. Below the final bar (>= 85, no item below 60%); Iterations (50%) is still below 60%. |

What is needed for >= 85 with no item below 60%: Iterations to at least 6 (better 8) with 3 or more Phase 6
iterations, each with a hypothesis, a measured before / after on the same instances and a kept-or-dropped decision;
Experimental rigor to 17 or more by a calibrated timing protocol and a Phase 5 that follows its pre-registration;
Report quality to 13 by a short, clean REPORT that separates counters from times; Link to AI to 13 by measuring b*
and tying the RQ2 result to branching factor. Those four together give about 87.

## Top 3 strengths

1. A port that is exact, not approximately right: the same counters as the prototype on 5184 rows and as upstream
   on 82 pairs, with float32 order and heap ties preserved on purpose (fp contract off, upstream comparator).
2. Independent evidence at scale: the Tester's Dijkstra on all 480 short paper instances, three-planner cost
   agreement on 320 long instances with paths up to 341 primitives, and the 4.1 bound checked at w = 2 and h-scale
   1.0. This closes the review_4 concern that Python agreeing with C++ is not independent.
3. Rule 1 respected and proven: new module, untouched 2D search code, 4D-only flags refused in 2D, 246 of 246 result
   files equal, and a real A/B timing against the upstream binary with a noise estimate.

## Top 3 weaknesses

1. Timing on this machine is not under control. The same run used 3 to 4 times more CPU time under load (Part 3
   first pass against retry), and a small run was 1.6 times slower in parallel than alone. The cause is not shown.
2. heuristic_time_s does not measure the Finals cost honestly: timer overhead not subtracted, the prune and jump
   Finals loops not timed, wall time mixed with CPU time.
3. The K = 1 anchor of RQ2 is unchecked: the existing files suggest the 4D code changes the MeshA* / LBA* time ratio
   at K = 1 compared with upstream (median factor 0.68, mixed load conditions).

## Required changes (numbered)

1. (Before Phase 5 starts) Timing calibration and a written timing protocol. Pick 40 instances (10 per map, strata 2
   to 4, K = 1 and K = 4, all four planners). Run them with 1 worker and with 4 workers, 3 repeats each, interleaved
   planners, under `caffeinate -i` and with no other jobs. Report per planner the median CPU time ratio (4 workers /
   1 worker), the change in the per-instance MeshA* / LBA* ratio, wall / CPU and peak RSS. Fix the rule before you
   look: if the median MeshA* / LBA* ratio moves by more than 3% between 1 and 4 workers, the timing pass uses fewer
   workers (down to 1). Then write DESIGN 7.4 / 7.5 as: counter pass (parallel) and timing pass (calibrated workers,
   3 repeats, median, interleaved), the short-run rule (runs under 20 ms repeated or flagged), wall / CPU and peak
   RSS in every stats line, flag at wall / CPU > 1.05, memory budget (workers x peak RSS below about 24 GB). Rewrite
   the STATUS explanation of the 8 timeouts as a hypothesis and give the result of this test. Save everything in
   results/phase5_timing_calibration*.
2. (Before Phase 5 starts) K = 1 anchor. Run --speeds 1 against upstream 2D on the 82 pairs with the T1 method (one
   process at a time, alternating, 3 repeats). Report per planner new / ref and the ratio of the MeshA* / LBA* ratios.
   If they differ by more than the noise, find out why with a sampling profiler (macOS `sample` or Instruments) on two
   instances, and either remove the constant-factor difference without changing any counter (T2 must stay 82 of 82)
   or state in DESIGN 7.7 that RQ2 compares K within the 4D code and that the report shows the K = 1 anchor next to
   the upstream value.
3. (Before Phase 5 starts) Make heuristic_time_s honest. Measure the cost of an empty timer pair and subtract it per
   call (report raw and corrected); time the Finals loops of should_prune and the direct jump too, as a separate
   finals_time_s (or one total); measure the timer and search_time_s on the same clock in the profiled run; check on
   3 instances against a sampling profiler and save that in results/. Pre-register in DESIGN 6.3 the sample of
   instances for the profiled runs and say that the counters are the main RQ2 evidence and the timer is support.
4. (Before Phase 5 starts) Pilot with realistic limits and memory. In the DESIGN 7.2 pilot, report per (map, K, w,
   planner) the timeout rate at 60 s, peak RSS and the projected total runtime at 60 s and at 180 s, using the
   calibrated worker count. Part 3 already predicts many LBA* timeouts on Labyrinth at K = 4 in the top stratum; say in
   advance how the censored view is reported for that cell. Catch the LBA*-strong runtime_error so a failed run still
   writes a stats line. The Tester closes B-011 and B-012 in BUGS.md, and the stale "FAILED (failures=2)" paragraph
   in STATUS is marked superseded.
5. (At the Phase 5 gate) RQ1 and RQ3 complete. Report RQ1 exactly as pre-registered in DESIGN 7.5 (0 differing costs
   at h-scale 0.99; at 1.0 the fraction above C*, the LBA* and MeshA* difference count and the worst ratio next to
   1.00672) per (map, K). For RQ3 report search_memory_bytes, peak RSS, bitset_bytes, fixed_table_bytes and the setup
   time (file load, table build, bitset allocation) per planner and K, and say which numbers carry the claim. Measure
   b* (DESIGN 1.8). Answer the Phase 4 oral questions below in DESIGN "Oral exam notes, Phase 4".

## Oral-exam questions (Phase 4)

1. The 4D code uses std::priority_queue with a comparator on f only. Why does that give the same pop order as the
   Python LibcxxHeap and as upstream? Would it give the same order with GCC's libstdc++ (the paper's build)? What
   changes in the counters and what cannot change in the cost?
2. Why is `#pragma clang fp contract(off)` in src/KC_speed4d.cpp? Name a line where a fused multiply-add could
   appear, and which counter would differ first from Python if it did.
3. Walk through Tree::pop_best and Tree::close. Why does MeshA* release a non-initial node after closing it while
   LBA* keeps every node? What does the MeshA* parent pointer point to, and how is the path rebuilt with `between`?
4. Show on the long-instance files why the same deterministic LBA* run took 600 s of CPU and then 144 s. Give two
   possible causes, how your calibration separates them, and what each means for the 60 s limit and for the
   MeshA* / LBA* ratio.
5. What exactly does heuristic_time_s include and exclude? On one instance, how large is the timer overhead per
   call, how do you correct it, and why is it measured in a separate run?
6. At K = 1 the 4D LBA* seems slower than upstream LBA* and the 4D MeshA* faster. Why could a port that has the same
   counters have different relative speed, and why does that matter for the claim "the speedup grows with K"?
7. bitset_bytes is 332,660,736 for MeshA* on Labyrinth at K = 4 and 6,291,456 for LBA*. Why is it not used for RQ3
   claims, is its allocation inside search_time_s, and should its setup time count as a cost of MeshA*?
