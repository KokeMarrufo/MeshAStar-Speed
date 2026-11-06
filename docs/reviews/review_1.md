# Review 1: Phase 0 (Setup)

Reviewer: Professor (COMP 8700 Introduction to AI, University of Windsor, MAC, Fall 2026)
Date: 2026-11-06
Phase reviewed: Phase 0, Setup (clone, build, original example, small benchmark slice, results/baseline_2d.csv, results/env.txt)

Files read: CLAUDE.md, docs/STATUS.md, docs/BUGS.md, results/env.txt, results/baseline_2d_meta.txt,
scripts/baseline_2d.py, tests/test_phase0_baseline.py, results/baseline_2d.csv (skimmed).
Verified myself: `/usr/bin/python3 -m unittest discover -s tests` ran 13 tests, all OK.

## Scores (projection of where the whole project stands today)

Most items cannot be judged yet, because the 4D extension does not exist. The numbers below are an honest
projection, not a grade of Phase 0 alone. Phase 0 is judged separately in the decision section.

| Item | Points | Score | Justification |
|---|---|---|---|
| Link to AI course concepts | 15 | 4 | The Tester checks "Theorem 4" (equal costs at w = 1) and the docs name weighted A*, but there is no written link yet to AIMA (admissibility, consistency, branching factor, optimality of A*). Mostly not yet assessable. |
| Technical correctness | 20 | 10 | Build fix is clean (Makefile, src/, include/ untouched), README example and a w = 5 upstream cross check reproduce, costs equal upstream on 40/40 instances. The extension itself is not yet assessable. |
| Experimental rigor | 20 | 6 | Fixed seed, paper instances, upstream columns side by side: good habits. But 40 instances on 2 maps, 2 weights, no per-planner time limit, means include unsolved rows (B-004), and memory is process-wide. |
| Iterations and improvement | 10 | 1 | Not yet assessable. The build fix and the move of outputs to res/phase0/ show a small fix-and-retry loop, nothing more. |
| Report quality | 15 | 5 | The Phase 0 evidence in STATUS.md is clear, plain, and traceable to files. No report exists yet, so most of this item is not yet assessable. |
| Reproducibility | 10 | 8 | env.txt has OS, CPU, compiler, upstream commit, exact build command; meta file has seed and sampled indices; tests regenerate the sample from the seed. Loses points for B-003 still being open in BUGS.md (CLAUDE.md now has the unittest command, so close it) and for the 330 MB explanation being wrong (B-001). |
| Original contribution | 5 | 0 | Not yet assessable. Phase 0 is setup only. |
| Oral-exam readiness | 5 | 2 | The student already explains tie breaking and single vs benchmark mode. Not yet shown: why costs differ at w = 8, what an extended cell is. |
| Total | 100 | 36 | Expected for Phase 0. Far from the final bar (>= 85, no item below 60%). |

## Phase 0 decision: ACCEPTED

Reason: everything in the Phase 0 scope is done and checked. The code is cloned at a recorded upstream commit, it
builds on this Mac with a documented, minimal, flag-only override, the original example runs, a seeded slice of
paper instances was run through all three planners, and results/baseline_2d.csv and results/env.txt exist and
trace to raw files. The Tester signed off, the 13 unit tests pass when I run them, and the four open bugs are all
Low and do not affect correctness of the baseline. The weaknesses below are about what Phase 1 must plan for, not
about Phase 0 being incomplete.

## Top 3 strengths

1. Instances are the paper's own. Start and goal headings are copied from the upstream w = 1 res files, and the
   upstream numbers sit in the same CSV row. This makes every comparison with the paper direct and honest.
2. The 2D build was not touched. The build fix is only an OPT1 override on the make command line, and "same as
   upstream" was checked numerically (costs, solved flags, w = 5 Labyrinth diff), with the differences reported
   instead of hidden.
3. Good traceability. Seed, command, sampled indices, raw result files, run log, and environment are all in
   results/, and a test regenerates the sample from the seed. This is the right base for "never invent numbers".

## Top 5 required changes (ranked)

1. Fix the experiment protocol before Phase 1 design is frozen. The slice is 40 instances on 2 maps and 2 weights.
   For Phase 5 write down now: which maps (see item 3), how many instances per map (aim for hundreds, sampled with
   the same seeded method), which weights (include w = 1 for optimal cost and at least two larger weights), and a
   per-planner time limit. Today there is only a 120 s limit on the whole process, which runs three planners, so a
   slow LazyLBA* can steal time from MeshA*. Decide how a timeout is counted (as failure, excluded from ratios) and
   report solved-only statistics (B-004).
2. Measure memory per planner, or drop memory as a claim. The 330 MB peak RSS is the same for tiny and large tasks,
   so it says nothing about RQ3. And per B-001 its cause is the SearchTree closed bitset sized by MAX_CONFIGS, not a
   MyHEAP pool. Fix the explanation in STATUS.md and baseline_2d_meta.txt, and plan a real metric (for example peak
   number of generated or stored nodes per planner, or a planner flag so each process runs one planner). Note that
   adding speed levels will multiply MAX_CONFIGS, so this bitset can grow by K times; check it still fits.
3. Settle "the paper's 4 maps". Upstream res/ has files for 5 maps (AR0304SR, AR0307SR, ht_0_hightown, Labyrinth,
   Moscow_0_512), and Labyrinth is capped at 12000 tests and cut off at Test 10143 (B-002). Read the paper, name the
   exact maps it reports, say in DESIGN.md which ones you will use and why, and handle the incomplete Labyrinth file
   explicitly.
4. Define what "same results as upstream" means and test it automatically. Counters (expansions, checked cells)
   already differ from upstream on many instances (MeshA* expansions equal on only 6/40 at w = 1) because of
   tie breaking. Make the regression reference our own 2D build (this CSV and raw files), as STATUS.md suggests,
   and add a Tester check that the 4D code with K = 1 (one speed) gives identical costs and counters to this
   baseline. Also write one paragraph explaining the tie-breaking cause, with evidence if you can (for example,
   the heap ordering of equal f values).
5. Close the Low bugs and the small doc debts before Phase 1 work grows on them: B-001 (wrong memory explanation),
   B-002 (Labyrinth count), B-003 (test command), B-004 (say which rows the means use). Also add a short plain
   English note on why the w = 8 README example gives different costs for LBA* and MeshA*; you will be asked.

## Oral-exam questions (Phase 0 and the base algorithm)

1. At w = 1, LBA* and MeshA* return the same cost on every solved instance, but at w = 8 on the README task LBA*
   finds 1501.56 and MeshA* 1604.46. Why? Explain using what weighted A* guarantees (cost at most w times optimal)
   and why two searches with the same w but different search spaces can stop at different suboptimal paths.
2. What is an extended cell in MeshA*? What does it store, how is it different from a lattice state (i, j, theta),
   and why does searching over extended cells give the same optimal cost as searching over primitives?
3. Why do expansion and checked-cell counters differ from the upstream res files while costs match? Which part of
   the search decides the order among nodes with equal f, and why can a different compiler or standard library
   change it?
4. MeshA* expands about 6 times more nodes than LBA* in the baseline (941736 vs 149030 mean at w = 1) but checks far
   fewer cells and is still slightly faster. Explain this trade-off in terms of branching factor and cost per
   expansion. Why should this trade-off change when you add speed levels and the number of primitives per state grows?
5. Is the heuristic used by these planners admissible and consistent for this motion model? What does each property
   buy you (AIMA: optimality of tree search vs graph search), and what happens to optimality when w > 1?
