# Review 2: Phase 1 (Recon and design), round 1

Reviewer: Professor (COMP 8700 Introduction to AI, University of Windsor, MAC, Fall 2026)
Date: 2026-11-06
Phase reviewed: Phase 1, Recon and design. Main object: docs/DESIGN.md. Review round for this phase: 1.

Files read: CLAUDE.md, docs/STATUS.md, docs/RECON.md, docs/DESIGN.md, docs/FEEDBACK_LOG.md, docs/BUGS.md,
docs/reviews/review_1.md, results/phase1_primitive_stats_step0.25.txt.
Checked myself:
- `/usr/bin/python3 -m unittest discover -s tests`: 41 tests, OK.
- Paper (media/2412.10320v2.pdf, pdftotext): Definition 7 says h(u) = h_LBA for initial cells and
  min over Finals(u) of h(u0) + c0 otherwise, and only claims (in one sentence) that this keeps admissibility and
  consistency. Theorem 4 is stated for one start state and one goal state. Table 2 (arXiv v2, Appendix C) is the cost
  table and lists exactly Labyrinth, ht_0_hightown, Moscow_0_512, AR0304SR. Appendix D gives the abstract heading
  trick and itself warns that practical efficiency in higher dimensions "remains an open question".
- Code: LBA* runs check_primitive on the whole trace before was_expanded on the end state
  (src/KC_search_params.cpp:128-132). The goal test is done when a node is popped, not when it is generated
  (include/KC_astar.hpp, StepAstar), which is what the optimality argument needs. The MeshA* heuristic gives 1e9 to
  blocked or closed endpoints (src/KC_search_params.cpp:546-555) and multiplies the whole value by w (:566-568).
- AIMA 4th ed. PDF: 3.5.4 "Satisficing search", 3.6.1 "The effect of heuristic accuracy" (effective branching
  factor b*), 3.6.2 "Generating heuristics from relaxed problems", Figure 3.19 "Triangle inequality". The section
  numbers cited in DESIGN.md are correct.

## Previous required changes (review_1.md): were they answered?

| # | Change | Verdict |
|---|---|---|
| 1 | Experiment protocol | Answered well (DESIGN 7): maps, N = 200 with a written pilot rule, w in {1, 2, 5}, 60 s per planner, one planner per process, solved-only stats, Wilcoxon with Holm. Remaining gaps are new (censoring, stratification), see required change 4. |
| 2 | Memory per planner | Answered (DESIGN 6, B-001 fixed). But the planned headline number is dominated by the dense bitset, see required change 5. |
| 3 | The paper's 4 maps | Answered with three pieces of evidence; I confirmed Table 2 and the 25710 count. Labyrinth cut-off handled. |
| 4 | "Same as upstream" | Answered well: Levels A, B, C and tests T1, T2. The tie-breaking paragraph is correct and points at NodeCompare. |
| 5 | Low bugs and the w = 8 note | Answered: B-001 to B-004 closed by the Tester, section 11 is clear and uses the measured optimum 1267.14. |

All five are closed. The feedback log is complete and honest (it even corrects the Tester on B-004 with data).

## Scores (projection of the whole project as it stands after Phase 1)

| Item | Points | Score | Justification |
|---|---|---|---|
| Link to AI course concepts | 15 | 10 | Correct and specific AIMA framing (3.1.1 formulation, 3.5.2 consistency vs admissibility with the no-reopening point, 3.5.4 weighted bound, 3.1.2 abstraction, 26.5). Missing: 3.6.2 (h is a relaxed-problem heuristic) and a plan to measure effective branching factor b* (3.6.1). |
| Technical correctness | 20 | 12 | Lattice consistency proof, Definition 7 proof (4 edge types) and the Theorem 4 reduction are sound. One real gap: the MeshA* 1.0067 bound at h-scale 1.0 does not follow from the argument given (required change 2). Key fact K is a sketch, not yet a proof. No code yet. |
| Experimental rigor | 20 | 11 | Good protocol and statistics plan. But RQ2 is confounded (copies, heuristic weakening, K itself), the LBA* baseline has a known waste, and timeouts are dropped from ratios (survivor bias). |
| Iterations and improvement | 10 | 3 | Every review and bug item has a written answer; Phase 6 ideas are concrete. No measured iteration yet. |
| Report quality | 15 | 8 | DESIGN.md is precise, traceable and plain. It is long; the report will need a shorter story line. |
| Reproducibility | 10 | 8 | Seeds per purpose (8700 to 8704), indices saved, scripts plus outputs in results/, tests regenerate facts. |
| Original contribution | 5 | 2 | The speed model, the 880 K config bound and the dynamic-rule argument are the student's own. Value depends on the fair baseline. |
| Oral-exam readiness | 5 | 3 | Phase 0 questions answered in own words and correctly. The dynamic h argument and the MeshA* bound need to be explainable on a whiteboard. |
| Total | 100 | 57 | Up from 36. Still far from the final bar (>= 85, no item below 60%). |

## Spec changes: ACCEPT or REJECT

1. Speed folded into an abstract heading a = (v - 1) x 16 + theta (Appendix D): ACCEPT. It is the paper's own
   reduction, the assumptions (P1) to (P6) are checked one by one, and K = 1 keeps every ID.
2. Reuse the 384 geometries at every speed with the yaw-rate rule max(s_v, s_v') x kappa_max <= 0.5295 instead of
   regenerating primitives per speed: ACCEPT WITH CONDITIONS. Reason accepted: numpy is missing and K = 1 stays exact.
   But this makes the speed dimension "same curves, different cost, sharp curves removed at speed". The growth in
   b(K) is almost entirely speed copies of identical traces (distinct geometries per state stay 18 to 24). That is
   exactly the case MeshA* is best at and LBA* is worst at, so it biases RQ2 toward MeshA*. Conditions: required
   change 1 (copy-aware LBA*) and a written threat-to-validity paragraph in the report.
3. Speed levels 1.00 / 1.25 / 1.50 / 1.75 (step 0.25), chosen because only this step makes b(K) grow with every K:
   ACCEPT WITH CONDITION. s_1 = 1 for bit-identity is a good reason. Choosing the step by looking at the outcome
   variable is a researcher degree of freedom; say so openly, and run step 0.5 as a sensitivity check on at least
   one map in Phase 5 or 6.
4. Travel-time cost 2L / (s_v + s_v'): ACCEPT. Correct for constant acceleration, positive, regular (P4), and
   exactly L at K = 1. The large implied acceleration on 1-cell primitives (R11) must be named in the report.
5. New CLI flags --planner, --time-limit, --h-scale, --stats-out: ACCEPT. Defaults keep the 2D path unchanged; T1
   must block any gate where it fails. --time-limit must be checked in the same loop for all three planners.
6. Goal speed 0 = any: ACCEPT. Step 5 of the Theorem 4 extension (min over the goal set) is correct, and h ignores
   speed so it stays admissible for both goal types. Make sure the MeshA* goal test maps config to abstract heading
   to theta (mod 16) at pop time.
7. Closed bitset sized from the real map and real layer count: ACCEPT. Same bits, smaller array, new strides in
   64-bit, guarded by T1 and T13.
8. Two heuristic settings (--h-scale 0.99 for provable-optimality tests, 1.0 for experiments, claimed cost <=
   1.0067 x optimal): ACCEPT the two settings; REJECT the claim as written for MeshA*. For LBA* the claim is right:
   h = (1 / rho) x h_rho with h_rho consistent is weighted A* with weight 1.0067, and the no-reopening bound holds.
   For MeshA* at scale 1.0, h_M is not (1 / rho) x a consistent heuristic (the c0 term is not scaled), and on a
   zero-cost initial to non-initial edge h can drop: for a top-speed straight copy pointing at the goal,
   h_LBA(u) = d(u) / s_K > c_p + h_LBA(end) = h_M(u'). The usual bounded-suboptimality-without-reopening argument
   needs h(u) <= epsilon x c + h(u'), which fails when c = 0. See required change 2.
9. Maps AR0304SR, ht_0_hightown, Moscow_0_512, Labyrinth: ACCEPT. Verified against Table 2 and the instance count.

## Phase 1 decision: ACCEPTED

Reason: the design is sound enough to start Phase 2 (primitives and mesh files). The state space, cost, turning
rule, ID scheme, file format, config bound and test plan are concrete and checkable, the Theorem 4 reduction is
correct, and the Tester signed off with 41/41 tests. None of the required changes below blocks Phase 2. Changes 1
to 3 must be written into DESIGN.md before the Phase 3 gate (together with B-005 and B-006, which the Tester
already set for that gate). Changes 4 and 5 must be in place before Phase 5 starts.

## Top 3 strengths

1. Honest, exact claims. The 28 short straight primitives, rho = 0.99333, "expected, not proved" at scale 1.0, and
   the exact list of edges that break the unscaled proof: this is how a correctness claim should be written.
2. The reduction to the paper. The abstract heading turns the 4D problem into the paper's problem, and each
   problem-statement assumption is checked, with K = 1 bit-identical by construction (s_1 = 1, IDs unchanged).
3. The code is read, not guessed. The design argues about what the code really does (no reopening, goal test at
   pop, 1e9 rule, terminal pruning, direct jump), not only about the textbook algorithm.

## Top 5 required changes (ranked)

1. Add a copy-aware LBA* baseline, and make the RQ2 claim depend on it. Under your model the K speed copies of one
   geometry have the same trace, so the growth of b(K) from 24 to 51.75 is mostly LBA* checking the same cells 2 or
   3 times. A competent LBA* implementer would check each geometry once per expansion and emit all valid copies
   (plus the closed check before the trace check, R6). Put "LBA*-strong" (both fixes) next to upstream LBA* in the
   Phase 5 runs (not only Phase 6). Report the speedup against both. If the growth with K disappears against
   LBA*-strong, that is a valid and important finding; do not hide it.
2. Fix the MeshA* bound at h-scale 1.0. Either (a) give a correct proof (for example: show the bound with the
   bounded-inconsistency results the paper cites, Chen and Sturtevant 2021, and state the exact condition), or
   (b) weaken the claim: for MeshA* at scale 1.0 say "no proved bound; cost compared with the h-scale 0.99 or
   Dijkstra cost on the T7 set" and report the measured worst ratio. Also rewrite Key fact K as a standard invariant
   (AIMA style: at every time OPEN holds a node on an optimal path whose g is optimal and whose stored f is <= C*),
   with the three dynamic rules handled as cases. Fix the same text in sections 1.5, 5 step 6 and Q5.
3. Make RQ2 answerable: separate b from K and from heuristic strength. Today b(K) = 24, 44.25, 50.00, 51.75 has
   only three useful points, and K also changes the state count, the config count, and the heuristic (d / s_K with
   s_K = 1.75 while the start speed is 1, so h is about 43% weaker at K = 4 for both planners). Add (a) one sweep at
   fixed K = 4 where only b changes (for example omega_max at 3 values, or allowed speed change |dv| <= 0 / 1), and
   (b) a K = 1 control run with h-scale 1 / 1.75 to show what heuristic weakening alone does. Report per planner the
   mean primitives per state, the distinct traces per state, and the effective branching factor b* (AIMA 3.6.1).
   State the RQ2 hypothesis and the test before Phase 5 (for example, Page's trend test or Spearman on paired
   log r over the K levels, instead of only K = 4 vs K = 1).
4. Handle timeouts and instance mix without bias. Dropping instances where one planner times out removes the hardest
   cases, which are where MeshA* gains most, and RQ2 on "solved by both for all K" shrinks to easy instances at
   K = 4. Do: report the timeout rate per cell; if the pilot shows more than 10% timeouts in any cell, raise the
   limit or change N before the main run; in the main text (not an appendix) also give ratios with timeouts as
   censored values (time = limit, so a speedup lower bound). Sample stratified by scen bucket (path length) as the
   paper's Figure 4 does, and show ratio by bucket. Write the pilot's expected total runtime (28,800 planner runs at
   N = 200) in results/ before starting.
5. Make the RQ3 memory metric fair between planners. search_memory_bytes = bitset_bytes + nodes is dominated by the
   dense bitset, which has 16 K layers for LBA* but up to 880 K layers for MeshA*. That is a data-structure choice,
   not a property of the search (the paper's Memory section says only initial cells need storing). Report three
   numbers per planner, separately: (a) fixed tables (mesh info rows), (b) dense bitset bytes, (c) search-dependent
   memory: peak_live_nodes x bytes_per_node plus closed_count x bytes of an equivalent hash entry. Base the RQ3
   claim on (c), with (a) and (b) shown as the cost of this implementation.

## Oral-exam questions on the design

1. Take a straight primitive with L slightly below its chord, used at v = v' = K, pointing straight at the goal.
   Show on the board that h = d / s_K breaks consistency on that edge, why h-scale 0.99 fixes it, and why
   every other speed pair of the same geometry is fine.
2. For LBA* at h-scale 1.0 you claim cost <= 1.0067 x C*. Prove it without reopening. Then explain why the same
   argument does not carry over to MeshA*, using a zero-cost edge from an initial to a non-initial cell.
3. Your speedup growth with K comes from speed copies that share one collision trace. If I give LBA* a cache so
   each geometry trace is checked once per expansion, what do you predict happens to the speedup, and what does
   that tell us about where MeshA*'s advantage really comes from?
4. Walk through Theorem 4 with the abstract heading a = (v - 1) x 16 + theta. Which problem-statement assumption
   would break if two different speed pairs produced the same key (a, di, dj, a')? With goal speed "any", what
   exactly does the goal test check, and why must it be done at pop time and not at generation time?
5. At K = 4 your heuristic is d / 1.75 but every instance starts at speed 1. Why does this alone increase expansions
   for both planners (AIMA 3.6.1, effective branching factor), how is h a relaxed-problem heuristic (AIMA 3.6.2),
   and how will you separate this effect from the branching factor effect in RQ2?
