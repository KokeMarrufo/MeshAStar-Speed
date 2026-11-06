# Review 4: Phase 3 (Python prototype, 4D LBA*, LBA*-strong and MeshA*), round 1

Reviewer: Professor (COMP 8700 Introduction to AI, University of Windsor, MAC, Fall 2026)
Date: 2026-11-06
Phase reviewed: Phase 3, Python prototype of 4D LBA*, LBA*-strong and MeshA*. Review round for this phase: 1.

Files read: CLAUDE.md, docs/STATUS.md (Phase 3 evidence, Gate log), docs/DESIGN.md (4, 4.1 with the proof contract,
6.3, 7.4, 7.5, 10.1, 13), docs/RECON.md section 8, docs/FEEDBACK_LOG.md, docs/BUGS.md, docs/reviews/review_3.md,
results/phase3_k1_equivalence_summary.txt, results/phase3_selfcheck_summary.txt, results/phase3_hscale_case.txt,
results/tester_phase3_t7_summary.txt (and the CSV behind it), images/phase3/search_K1_K4.png and .txt.
Code: tools/Search Visualization/search4d_core.py (all), Py_LBA4D.py (all), Py_Mesh4D.py (all), run4d.py (all),
speed4d_io.py and path_check4d.py (structure); tests/run_t7.py, tests/test_phase3_t7.py, tests/test_phase3_prototype.py
(test list).

Checked myself:
- `/usr/bin/python3 -m unittest discover -s tests`: Ran 104 tests in 138.9 s, OK (skipped = 1, T7b).
- From results/tester_phase3_t7.csv (w = 1, h-scale 0.99): paper instances are short. Median 7 primitives per
  solved path (max 16), LBA* median 320 expansions at K = 1 (max 3372) and 2937 at K = 4 (max 30042). Crops are
  harder: MeshA* up to 1174087 expansions at K = 4, LBA* up to 87.5 s at K = 4 (73% of the 120 s limit).
- Python against C++ on the slowest K = 1 row (AR0304SR 3438, w = 1, unsolved): Python MeshA* 142.2 s
  (results/phase3_k1_equivalence_summary.txt), C++ MeshA* 2.90 s (results/baseline_2d.csv), about 49 times slower.
- A quick cProfile run (my own, not saved in results/) of the STATUS example at K = 4 (AR0304SR, start 340 151 3 1):
  MeshA* spends 2.36 s of 3.70 s search time (64%) inside heuristic(), the Finals scan; f32() is called 2.8 million
  times. LBA* spends most of its time in the trace loop of expand() and in the heap (push and pop about 1.9 s of
  7.1 s). Nothing looks like a complexity bug; it is the normal per-operation cost of pure Python.

## Previous required changes (review_3.md): honoured?

| Item | Verdict |
|---|---|
| 1. Repair 4.1 (base case, F1 uniqueness, m_(t+1), 1.00672, float32 and R = 0, proof contract with file:line) | Done. DESIGN 4.1 has all of it, and the 7-item contract is written for the Phase 4 Tester. |
| 2. Remove contradicting "consistent" text, close B-009 and B-010 | Done. Section 5 step 6 and section 11 now match 4.1; B-009 and B-010 are closed. |
| 3. Finals cost measurable (design before this gate) | Done in design (6.3) and already in code: the prototype prints heuristic_calls_initial and _noninitial, finals_entries_scanned and _invalid, direct_jumps, direct_jump_cells_checked. heuristic_time_s is left for Phase 4, which is fine. |
| 4. Reader contract and reject test | Done. speed4d_io.py implements 2.6 plus extra checks (DESIGN 13 item 3); Tester T19 rejects all 5 cases with exit 2. |
| 5. Sweeps (before Phase 5) | Done early (L >= 6.5 level, margins in the CSV). |

## Phase 3 judgement

### Correctness and readability of the code
search4d_core.py is short (328 lines), every block names the C++ lines it copies, and the docstrings say why each
detail exists. I believe the Student can explain it line by line, with two places that need practice: the libc++ Floyd
sift-down in LibcxxHeap.pop (why the hole goes to a leaf first and the last element is then sifted up), and the
double-rounding argument in the f32 docstring (53 >= 2 x 24 + 2, so rounding the exact double result to float32 is
the same as doing the operation in float32). Both are oral-exam targets.

The A* loop is a faithful copy of include/KC_astar.hpp: goal test at pop, successors generated before the popped node
is closed, duplicates dropped at pop, no reopening. Py_Mesh4D.py reads like the C++ MeshGraphParams: Definition 7
heuristic with the 1e9 rule computed at generation time, mesh_should_prune that never prunes an open initial cell,
direct jump decided at the expansion of a non-initial cell, parent pointers that skip non-initial cells. Py_LBA4D.py
keeps the upstream "trace first" order for LBA* and does the two DESIGN 7.6 changes for LBA*-strong, and it refuses to
group copies whose traces differ. Small points: run4d.py accepts any weight >= 0, but 4.1 assumes w >= 1; either reject
w < 1 or say in the help text that the bound does not apply. `Problem.h_lattice` in search4d_core.py caches h per cell, which is correct because h does not depend on heading or speed; say so in the docstring.

### Does the prototype follow DESIGN and the 4.1 proof contract?
Yes. I checked the 7 contract items against the Python code:
1. No dynamic rule on initial cells: heuristic() returns w x h_L for initial cells; should_prune returns False for
   an initial cell unless it is closed. Holds.
2. Dynamic rules only remove blocked or closed endpoints: the 1e9 rule, should_prune and the jump count all use
   "is_free and not in closed". Holds.
3. OPEN loses nodes only by pop: LibcxxHeap has no erase or decrease-key. Holds.
4. No reopening, CLOSED only grows: a Python set that is only added to. Holds.
5. Goal test at pop, initial cells only, R = 0: astar() and is_goal(). Holds.
6. Corridor g and full cost at the jump: table rows with prim_id = -1 cost 0.0, the jump adds cost32 of the primitive.
   Holds.
7. Same h_L = x d / s_K for LBA* and MeshA* initial cells: both call problem.h_lattice. Holds.
This mapping is in my head, not in the docs. Write it down (required change 5).

### Is "follow the C++ logic, not upstream Py_Mesh" justified?
Yes. The proof in 4.1 is about the C++ rules (1e9 on closed endpoints, direct jump, prune the successor), the upstream
Py_Mesh.py does none of these, and Phase 4 extends the C++ code. Copying the libc++ heap is a clever step: it turns
T7b from a cost-only check into an exact counter check, and the K = 1 run shows it works (79 of 79 compared rows equal
in cost, expansions, checked cells and primitive sequence). The price is that Python and C++ are no longer independent:
a misreading of the C++ code would be copied into both, and T7b would happily say "equal". The independent oracles are
the Tester's own Dijkstra (only 28 crops per K) and the upstream Python planners (only 22 rows, K = 1, w = 1). For
K >= 2 the only fully independent cost check is those 28 Dijkstra crops per K. That is thin. Required change 4.

### Test strength (T7)
Good breadth: 232 instances per K, three planners, two h-scales, three weights, own path checker on 4395 paths, own
Dijkstra, unsolvable cases that check the number of closed states, heap compared with real libc++ on 120000 operations,
15 kinds of broken paths. This is the strongest test phase so far.

Weak spots:
- The paper instances are too short to stress the dynamic rules. With upstream cost <= 30 the median path has 7
  primitives and LBA* expands a few hundred states. The 1e9 rule and pruning matter most late in long searches, when
  many endpoints are already closed. The crops (up to about 1.2 million MeshA* expansions) cover this better, and the
  K = 1 baseline rows (up to 6.8 million expansions) cover it for K = 1 only. For K >= 2 there is no long full-map
  search in the evidence. This is acceptable for a Python prototype, but RQ1 at scale must be shown in C++ in Phase 4
  and 5 on the real Phase 5 instances.
- The 120 s limit is fine here (0 timeouts), but the slowest LBA* run used 73% of it. If the limit had been hit, the
  instance would silently leave the "counted" set and bias it towards easy instances. Report the max time / limit
  ratio next to the timeout count in every run summary.
- The h-scale 1.0 counterexample (Moscow, ratio 1.001443, inside 1.00672) came from the Student's self-check, not
  from T7 (T7: 0 of 270 non-optimal). So T7 at h-scale 1.0 is not sensitive enough to find this effect reliably; the
  "expected 0" text in DESIGN 7.5 and 10.1 is now wrong.

### Runtime numbers: are they over-read?
Not yet, but close. The STATUS table "Runtime per instance for sizing T7" is correctly labelled as sizing, and the
self-check is small (15 + 15 instances per K, 4 parallel workers). But the mean search times (K = 4: LBA* 3.3 s,
LBA*-strong 2.6 s, MeshA* 1.8 s) already read like an RQ2 answer, and they must not be used as one. In Python the cost
of one heap push, one f32() call and one collision check are all of the same order, while in C++ the heap and the
float math are almost free compared with memory access. My profile shows the Python MeshA* time is dominated by the
Finals scan and the Python LBA* time by the trace loop and the heap. The relative weights in C++ will be different, so
the Python MeshA* / LBA* ratio says nothing about the C++ ratio. Counters (expansions, checked cells,
finals_entries_scanned) are fine to discuss, because they do not depend on the language. Write a one-line rule in
DESIGN 13: "Python runtimes are never reported as results."

### The slowness: is it a problem?
For correctness, no. For the plan, only if it is not managed. Python at about 49 times the C++ time is normal for pure
Python with exact float32 and a hand-written heap; the profile shows no algorithmic waste. The prototype is an oracle,
and an oracle must be exact and readable, not fast. Do not optimise it at the cost of exactness (the f32 calls and the
libc++ heap are what make the counters match). The real risks are process risks:
- Unbounded runs. The K = 1 equivalence run had no per-run limit, ran about 100 minutes and was stopped with one row
  missing. The first self-check run also had to be stopped. Every comparison run must have a per-run time limit, a
  total wall budget, incremental output and resume.
- Planning Phase 4 T7b on top of slow Python. T7b should run the expensive instances in C++ and use Python only on a
  bounded subset (with limits), so it does not become a 2-hour gate.
- The default suite. 139 s is acceptable, but it should not grow with every phase. Slow tests belong behind a flag.
- What to learn from it: one saved profile (results/phase3_profile.txt) is cheap and useful. It shows, already in
  Python, that the Finals scan is the MeshA* hot spot. That is a hypothesis for RQ2 that the C++ counter
  heuristic_time_s (DESIGN 6.3) must confirm or reject, not a result.

### Figure
images/phase3/search_K1_K4.png is clear: same cost for both planners, the K = 4 path speeds up 1, 2, 3, 4, and the
checked-cell gap (3414552 vs 62350) is visible in the titles. The magenta "expanded initial cell" markers are hard to
see; make them larger or use a second panel before the report.

## Phase 3 decision: ACCEPTED

Reason: the prototype is correct, faithful to DESIGN and to all 7 items of the 4.1 proof contract, reproduces the C++
counters exactly at K = 1, and passes a strong independent T7. The h-scale 1.0 finding is inside the proved bound and
was reported honestly. The required changes below are documentation, process and test-coverage items. Changes 1 to 3
must be done before Phase 4 coding starts; 4 and 5 at the Phase 4 gate.

## Scores (projection of the whole project as it stands after Phase 3)

| Item | Points | Score | Justification |
|---|---|---|---|
| Link to AI course concepts | 15 | 12 | A* with goal test at pop and no reopening, weighted bound and admissibility (h-scale 1.0 case) shown on real runs. b* still not measured. |
| Technical correctness | 20 | 17 | Exact counter match with C++ at K = 1, all contract items hold, equal costs at w = 1. Minus: K >= 2 independent oracle is thin, w < 1 accepted. |
| Experimental rigor | 20 | 14 | Broad T7, own Dijkstra, path checker, unsolvable cases. Minus: short paper instances, 79 of 80 rows, Python runtimes at risk of being read as results. |
| Iterations and improvement | 10 | 5 | Self-check rerun after a failed run, T7b strengthened, counterexample written up. Still no measured algorithmic iteration. |
| Report quality | 15 | 10 | STATUS evidence is clear and honest. DESIGN now has stale text (10.1 T7b "not compared", "expected 0" in 7.5 and T7) and is long. |
| Reproducibility | 10 | 9 | Seeds, instance files, one-command runners, standard-library planners. Long runs without resume. |
| Original contribution | 5 | 4 | The libc++ heap copy that makes counters comparable, and the real h-scale 1.0 counterexample, are the Student's own. |
| Oral-exam readiness | 5 | 3 | Phase 2 answers are good. The heap, the f32 rounding and the counterexample must be explained without notes. |
| Total | 100 | 74 | Up from 67. Below the final bar (>= 85, no item below 60%); Iterations (50%) is still the weakest item. |

## Top 3 strengths

1. Exact equivalence with C++ at K = 1: same cost, expansions, checked cells and primitive sequence on 79 of 79
   compared rows, with a clear reason (libc++ heap moves and float32 order). This makes T7b much stronger.
2. Honesty: the h-scale 1.0 non-optimal case is documented with a command file and compared with the bound, the
   79 / 80 limit and the stopped runs are stated, and the runtime table is labelled as sizing.
3. Independent testing: the Tester's own reader, path checker, Dijkstra, real-libc++ heap check and unsolvable
   cases with exact closed counts give real confidence, not just "the planners agree with each other".

## Top 5 required changes (ranked)

1. (Before Phase 4 starts) Remove stale and now-wrong text, and pre-register RQ1 at h-scale 1.0. DESIGN 10.1 T7b
   still says "expansions are not compared"; 7.5 and the T7 rule (c) say "expected 0" non-optimal at h-scale 1.0;
   10.1 T7 lists LazyLBA* and "scen distance <= 30" while the prototype has no LazyLBA* and T7 used upstream cost
   <= 30. Write how Phase 5 reports RQ1: equality claim at h-scale 0.99 (proved), and at 1.0 the count of
   non-optimal runs, the count where LBA* and MeshA* differ, and the worst ratio. Add the rule "Python runtimes are
   never reported as results" to DESIGN 13 and next to the STATUS runtime table.
2. (Before Phase 4 starts) Runtime hygiene for every comparison run. scripts/phase3_k1_equivalence.py,
   scripts/phase3_selfcheck.py, tests/run_t7.py and the coming T7b runner must all use a per-run time limit, a total
   wall budget, incremental output and resume; summaries print timeouts and the max time / limit ratio. Close the
   80th row (ht_0_hightown 4179, w = 2) once with a limit, or mark it in the summary as moved to T7b in C++.
   Keep the default suite near its current 140 s: slow tests only behind an environment flag.
3. (Before Phase 4 starts) Profile once and save it. cProfile one K = 1 and one K = 4 instance per planner, save the
   top lines to results/phase3_profile.txt, and write three lines in DESIGN 13: Python is about 49 times slower than
   C++ on AR0304SR 3438 (constant factor, not a bug); the MeshA* hot spot is the Finals scan; this is an RQ2
   hypothesis for the C++ heuristic_time_s counter, not a result. Do not optimise the prototype in ways that change
   float32 order or heap order.
4. (At the Phase 4 gate) Strengthen the independent oracle and the instance length for K >= 2. Run the Tester's
   Dijkstra on all 120 short paper instances per K (cheap, since they are short), and in T7b run C++ LBA*, LBA*-strong
   and MeshA* at w = 1, h-scale 0.99 on longer paper instances (for example the top bucket quartile of the Phase 5
   sample, at least 20 per map and K), with Python on a bounded subset. Python agreeing with C++ is not independent,
   because Python copies C++.
5. (At the Phase 4 gate) Write the proof contract mapping. In DESIGN 13 add a 7-row table: contract item, Python
   file:line, Phase 4 C++ file:line, and the Tester re-checks it. Reject w < 1 in run4d.py (and the C++ CLI) or state
   that the 4.1 bound needs w >= 1. Answer the oral-exam questions below in DESIGN "Oral exam notes, Phase 3".

## Oral-exam questions

1. Walk through astar() in search4d_core.py. Why is the goal test at pop and not at push? Why is the popped node
   closed only after its successors are pushed? What does pop_best do with duplicates, and which of the 7 proof
   contract items do these lines satisfy?
2. Why do you need the libc++ heap copy and float32 rounding to match expansions, but not to match costs? Give a
   small example where two tie-breaking orders return different paths with the same cost. Explain the
   double-rounding argument behind f32().
3. Explain the Moscow case (36.8924 at h-scale 1.0 against 36.8393). Which primitives make h_L inadmissible, why
   is the result still allowed by the 1.00672 bound, and why can this not happen at h-scale 0.99?
4. In Py_Mesh4D.py the direct jump counts speed copies as separate endpoints. On a K = 2 example, show why the jump
   fires less often than at K = 1, and which step of the 4.1 proof (F2 case 3) still guarantees the bound when it
   does not fire.
5. Python MeshA* at K = 4 had mean 1.8 s against 3.3 s for LBA*. Why can this ratio not be used as evidence for
   RQ2? What does your profile say about where the time goes, and which C++ counters will answer the same question
   honestly?
