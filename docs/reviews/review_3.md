# Review 3: Phase 2 (Primitives), round 1

Reviewer: Professor (COMP 8700 Introduction to AI, University of Windsor, MAC, Fall 2026)
Date: 2026-11-06
Phase reviewed: Phase 2, Primitives (speed-aware control sets and mesh info for K = 1 to 4, RQ2 sweep sets), plus the
new bounded-cost proof in docs/DESIGN.md section 4.1. Review round for this phase: 1.

Files read: CLAUDE.md, docs/STATUS.md (Phase 2 evidence and Gate log), docs/DESIGN.md (all, closely 1.4, 1.5, 2, 2.6,
3, 4, 4.1, 5, 7.6, 7.7, 12), docs/FEEDBACK_LOG.md, docs/BUGS.md, docs/reviews/review_2.md, results/phase2_counts.csv,
results/phase2_counts_vs_phase1.txt, results/phase2_validate.txt, images/phase2/counts_vs_K.png,
primitives_heading0_K4.png, primitives_heading1_K2.png. Code: src/KC_search_params.cpp (LBA* successors :108-140,
mesh_should_prune :262-304, MeshA* get_successors :406-505, base_heuristic :508-568), src/KC_searching.cpp
(SearchTree, lazy duplicate removal at pop :263-289), include/KC_astar.hpp (StepAstar: goal test at pop, successors
pushed, then the current node is closed). Paper: Definition 7, Theorem 4, Algorithms 1 and 2 (as already checked in
review_2).

Checked myself:
- `/usr/bin/python3 -m unittest discover -s tests`: Ran 61 tests, OK.
- `cmp data/speed_K1_control_set.txt data/base_control_set.txt` and the same for the mesh info: identical.
- Ratios from results/phase2_counts.csv: Finals rows 26360 / 2864 = 9.20, configurations 3384 / 880 = 3.85, largest
  Finals list 24 to 63. Primitives 384 / 1416 / 2400 / 3312, per state 24.00 / 44.25 / 50.00 / 51.75, configurations
  880 / 1728 / 2568 / 3384. All match the claims.
- Exact rho from data/base_control_set.txt (min length / chord): 0.9933301312, so 1 / rho = 1.0067147. Using the
  rounded rho = 0.99333 is safe (it is slightly below the true value), but then 1 / 0.99333 = 1.00672, not 1.0067
  (see required change 1).
- The OPEN list is a plain std::priority_queue with no decrease-key and no deletion except by pop. This matters for
  the proof (a pushed witness can only leave OPEN by being popped).

## Previous conditions and required changes (review_2.md): honoured?

| Item | Verdict |
|---|---|
| Spec change 2 (reuse of the 384 geometries), conditions: LBA*-strong and a threat-to-validity paragraph | Met at design level. DESIGN 7.6 defines LBA*-strong (cheap checks first, one trace check per geometry, all valid copies pushed), puts it in the main Phase 5 grid, and commits to reporting a vanishing trend as a main finding. DESIGN 2.2 has the threat paragraph, and Phase 2 now gives the data for it: distinct geometries per state fall 24.00 to 21.25 while b grows 24.00 to 51.75. The condition is fully met only when LBA*-strong runs in Phase 5. |
| Spec change 3 (step 0.25), condition: say it openly, run step 0.5 | Met. DESIGN 2.2 names it a researcher degree of freedom; step 0.5 sets for K = 2, 3, 4 are built and validated (b = 42.75, 45.00, 43.875, same as Phase 1). Note: the Tester found the closest turning-rule margin is only 0.06% in speed_K4_step0.5, so that set is fragile to the rule tolerance; say so when you report it. |
| Required change 1 (LBA*-strong) | Done (design). |
| Required change 2 (MeshA* bound, Key fact K) | Done by a new proof. Verdict below: accepted with fixes. |
| Required change 3 (make RQ2 answerable) | Done (design and data): Sweep A, Sweep B, Control C, b and g per set, pre-registered H1 with Page's trend test. Sweep B does what it should (g fixed at 21.25, configurations fixed at 3384, only b moves). |
| Required change 4 (timeouts, strata) | Done (design); runs in Phase 5. |
| Required change 5 (fair memory) | Done (design); runs in Phase 4 and 5. |

## Verdict on the DESIGN.md 4.1 proof: ACCEPTED WITH FIXES

I checked it step by step against the code and against the paper. The core argument is correct. It is a sound
version of the classic bounded-suboptimality argument for weighted A* without reopening: instead of asking f to never
drop along an edge (which fails for h_M on zero-cost edges at h-scale 1.0), it keeps a witness on an optimal path and
bounds the witness through its own on-path endpoint b'. This is the right idea, and it is the student's own.

Line by line:
- Notation and h_dyn: correct for the code. base_heuristic gives initial cells the plain distance, with no 1e9 rule
  (:521-523); non-initial cells take the min over Finals of full primitive cost plus endpoint h, with 1e9 for an
  endpoint that is blocked or closed (:547-555); the whole value is multiplied by w (:566-568). Definition 7 of the
  paper is the static version of this. Caveat: today's code has no h-scale x and no 1 / s_K; the proof is about the
  Phase 4 code, so it is a contract that the Phase 4 code must meet.
- F1 (corridor g): correct, but one step is missing. "Every non-initial node of the bundle of b has g = g(b)" needs
  that a non-initial extended cell (i, j, Psi) can be reached from ONE start cell only. Otherwise a corridor cell could
  be pushed earlier from another initial cell with a larger g, and the witness would carry the wrong g. It is true
  (each pair (p, k) in Psi fixes the start cell as (i, j) minus the k-th trace offset of p, and Phase 2 confirmed no
  configuration is in two bundles), but it must be written. Add it.
- F2 (on-path successor survives): correct. I checked the three cases against the code. (1) check_cell on the
  successor: free, since P is collision-free. (2) mesh_should_prune: the successor is not closed and b' is in its
  Finals (the pair (p, t + 1) is in its configuration) and was free and not closed then, because CLOSED only grows.
  (3) The direct jump is decided at the EXPANSION of m_t (`!current->mem_after_closed`, :419), counting valid
  endpoints of Finals(m_t); b' is valid, so if the count is 1 the jump target is b', and check_primitive on the rest
  of the trace passes. Initial cells never jump. By P3 the endpoint (b', p) is unique, so the cost pushed is c_p. Small
  notation slip: the text says "some m_t" for the witness; with your choice of t it is m_(t + 1).
- Invariant (I) and claim (C): the algebra is right. f(n) <= W g*(b) + w (c_p + lambda h_rho(b')) <= W g*(b) +
  w c_p + w lambda cost_P(b' -> y) + w lambda h_rho(y) <= W g*(y) + w h_L(y), using W >= w and W >= w lambda, and
  g*(y) = g*(b) + c_p + cost_P(b' -> y) because sub-paths of an optimal path are optimal. Part 2 then gives
  g(x) <= W g*(x) for the popped initial cell. The lazy duplicate removal at pop does not hurt: a discarded node was
  already closed.
- Base case: incomplete. It only shows (C) for the start. It must also show (I) at the first pop, where OPEN = {s}
  and "the last closed initial cell on P" does not exist yet: take n = s, f(s) = w lambda h_rho(s) <= w lambda
  (cost_P(s -> y) + h_rho(y)) <= W g*(y) + w h_L(y). One line, but it is the base case.
- Goal: correct. The goal test is at pop (include/KC_astar.hpp, StepAstar) and only initial cells can be goals
  (MeshGraphParams::is_goal, :218-229). An optimal goal y not yet closed still has a witness, because a closed goal
  would have ended the search at its pop. h_L = 0 at the goal cell needs R = 0, which is our setting; say so.
- The constant: max(1, x / rho) with rho = 0.99333 gives 1.00672 at x = 1.0, not 1.0067. "1.0067" rounds the bound
  DOWN, which is the wrong direction for a bound. Write 1.00672 (or 1 / 0.99333) everywhere, including T7 pass rule (c).
- Floating point: the proof is in real numbers, but g and h are float32. State that the bound holds up to float32
  rounding and give the tolerance T7 uses (you already argue 1e-5 relative in T7; reuse it here).
- Stale text that now contradicts 4.1: section 5 step 6 still says "Definition 7 stays consistent, including ... the
  dynamic rules of the code" and "With consistent h, A* without reopening is optimal on both graphs". Section 4 itself
  says you do NOT use "h_M is consistent" with the dynamic rules. Section 11 says "At w = 1 both are A* with a
  consistent heuristic", which is only true for x <= rho. Fix these so the document says one thing.

Summary: no step is broken in a way that changes the result. After the fixes above, the claim "cost <= w x max(1,
x / 0.99333) x C* for both planners, at w = 1 and x <= 0.99333 optimal and equal" is proved for the code as written
plus the planned h-scale. The proof depends on three code properties; list them in 4.1 with file:line, and make the
Tester re-check them on the Phase 4 code: (a) no dynamic rule on initial cells, (b) dynamic rules only remove
endpoints that are blocked or closed, (c) OPEN never drops a node except by pop.

## Phase 2 judgement

K = 1 identity: verified (cmp) and stable after a fresh rebuild and under a different PYTHONHASHSEED (Tester). This is
the most important fact of the phase, and it is solid.

Counts: correct and well explained. The bound 880 K holds with real / bound 0.96 to 1.00. Copies add no
configurations (Sweep B keeps 3384) but add Finals entries. The Finals finding (9.2x rows vs 3.85x configurations,
longest list 24 to 63) is the most useful surprise of the phase, because MeshA* pays for it in every heuristic call on
a non-initial cell. It cuts against your own hypothesis (MeshA* gains more with K), and you wrote it down anyway.
Good science.

K = 1 file format decision (no header means K = 1 defaults): sound. It is needed for the byte identity and the C++
loader needs the no-header case anyway for the 2D files. The per-file rule after B-009 is strict (header means every
block has all three new lines, anything mixed is an error, never a silent default), and validator check C0 enforces it.
Two things to add: (1) say whether a header file with `speed levels: 1` is allowed (I suggest: allowed, read the same
as no header), and (2) the Phase 3 and 4 readers must check `--speeds K` against the header (and no header means K
must be 1). B-009 is still marked Open in BUGS.md; the Tester must close it.

Independent checking: the Tester's own reader (own parser, Menger curvature, own mesh numbering) finding 0 problems in
all 11 sets is exactly what review_2 asked for when generator and validator share speed_model.py. This raises my
confidence in the data a lot.

Plots: clear enough for a report. counts_vs_K.png shows the key contrast (b grows, distinct geometries fall) and the
bound vs real configurations. The per-heading figures show which curves the turning rule cuts and the panel counts are
right (K = 4 heading 0: 46, 64, 60, 40). Improvements before Phase 7: (1) add a third panel to counts_vs_K.png with
Finals rows and the longest Finals list per K, because that is your main surprise and it is not in any figure; (2) the
legend "allowed for every end speed" is not exact at v = K (there is no speeding up); say "allowed for every end speed
that exists"; (3) one figure for the sweeps (b and g per set) would make 7.7 readable at a glance.

## Phase 2 decision: ACCEPTED

Reason: the data files are correct, reproducible, independently checked and exactly as designed; the review_2
conditions are met at the design level; the new proof is correct in substance. The fixes below are text fixes and
small additions. None blocks Phase 3, but changes 1 and 2 must be done before the Phase 3 gate.

## Scores (projection of the whole project as it stands after Phase 2)

| Item | Points | Score | Justification |
|---|---|---|---|
| Link to AI course concepts | 15 | 11 | 1.8 adds the relaxed-problem view (AIMA 3.6.2) and b* (3.6.1); 4.1 is a real invariant proof in AIMA style. Still to show: b* and heuristic accuracy measured, not only defined. |
| Technical correctness | 20 | 15 | Data exact and independently verified; the 4.1 proof is correct in substance. Minus: base case gap, missing F1 uniqueness step, bound rounded down, stale contradicting text, no search code yet. |
| Experimental rigor | 20 | 13 | Sweeps built from real files, Sweep B isolates copies, pre-registered H1 with Page's test. Nothing has run yet; Finals cost is not yet a measured quantity; Sweep B's L >= 5 level barely moves b. |
| Iterations and improvement | 10 | 4 | Every review and bug item answered (B-009, B-010 fixed in one round). No measured algorithmic iteration yet. |
| Report quality | 15 | 9 | Tables and plots are clear and traceable. DESIGN.md is long and now has places that contradict each other (section 5 step 6, section 11). |
| Reproducibility | 10 | 9 | Deterministic build, sha256 per file, hash-seed independent, requirements.txt and venv, sweeps regenerated by one command. |
| Original contribution | 5 | 3 | Speed model, the witness proof, and the Finals-growth finding are the student's own. |
| Oral-exam readiness | 5 | 3 | Phase 1 questions answered well in writing. The 4.1 proof must be done on a whiteboard without notes. |
| Total | 100 | 67 | Up from 57. Still below the final bar (>= 85, no item below 60%); Iterations (40%) is the weakest item. |

## Top 3 strengths

1. Exact K = 1 identity, byte for byte, with an honest explanation of why it can be byte-identical (integer hashing,
   insertion order) and a check that it does not depend on PYTHONHASHSEED.
2. A real proof instead of a weakened claim. The witness argument handles the 1e9 rule, pruning and the direct jump
   by reading what the code does, and it avoids the zero-cost-edge trap I pointed at in review_2.
3. Reporting results against your own hypothesis: the Finals growth and the "distinct geometries fall" data both
   weaken the MeshA* story, and both are in the design with numbers.

## Top 5 required changes (ranked)

1. (Before the Phase 3 gate) Repair 4.1: add (I) at the first pop to the base case; add the uniqueness step to F1 (a
   non-initial extended cell has exactly one start cell); fix "some m_t" to m_(t + 1); write the bound as 1.00672 (or
   1 / 0.99333) everywhere, including the summary table, 1.4, 1.5, Q2, Q5 and the T7 pass rule (c); state the float32
   tolerance and R = 0; list the three code properties the proof needs, with file:line, as a Phase 4 contract.
2. (Before the Phase 3 gate) Remove the contradictions: section 5 step 6 and section 11 must not say "consistent" for
   the code's dynamic h or for x = 1.0. Update the STATUS header line. The Tester should close B-009 and B-010 or say
   why not.
3. (Design before the Phase 3 gate, code in Phase 4) Make the Finals cost measurable. Add counters for heuristic calls
   on non-initial cells and Finals entries scanned (and time inside the heuristic) to `--stats-out`, so RQ2 can split
   MeshA* time into "saved collision checks" and "extra heuristic work". Add the Finals panel to counts_vs_K.png.
4. (Before the Phase 3 gate) Pin the reader contract for Phase 3 and 4: header with `speed levels: 1` allowed or not;
   `--speeds K` must match the header; MAX_CONFIGS (>= 3512) and MAX_PRIM_ID (>= 12000) read or checked from the file;
   a test that the Phase 3 Python reader rejects both malformed cases, like number_configurations.py does.
5. (Before Phase 5) Strengthen the sweeps as experiments. Sweep B at L >= 5 moves b only from 51.75 to 49.25, so the
   three levels are not well spread for Page's test; add a level near the middle (for example L >= 6 or 7, chosen by
   the b it gives, written before any run). For every sweep set also report how C* changes on the instances (Sweep A
   removes geometries and Sweep B removes speed changes, so the optimal paths change too) and the turning-rule margin
   (0.06% in speed_K4_step0.5).

## Oral-exam questions

1. Draw the witness proof of 4.1 on the board for MeshA* at w = 1, x = 1.0. Where exactly would it break if the code
   reopened closed nodes, or if OPEN had a decrease-key that could remove a node without popping it?
2. Why does F1 need that a non-initial extended cell has a single start cell? Give the (p, k) argument, and say what
   could go wrong in the bound if two initial cells could reach the same (i, j, Psi).
3. Your files show Finals rows growing 9.2 times while configurations grow 3.85 times. Explain where the extra rows
   come from, why MeshA* pays for them but LBA* does not, and predict the effect on the RQ2 speedup trend.
4. Why does a K = 1 file have no header, and what does the reader do with a K = 2 file that lost one `cost is:` line?
   Why is "default to cost = length" dangerous there, in terms of the optimality proof?
5. Sweep B keeps distinct geometries per state at 21.25 and configurations at 3384 but changes b. Which part of
   MeshA*'s work changes with b in Sweep B and which does not? What would you conclude if LBA*-strong's runtime is
   flat across Sweep B?
