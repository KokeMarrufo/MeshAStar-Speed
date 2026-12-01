# Review 5b: Phase 5 prep (review_5 changes 1 to 4) and the proposed Phase 5 protocol

Reviewer: Professor (COMP 8700 Introduction to AI, University of Windsor, MAC, Fall 2026)
Date: 2026-11-08
Reviewed: the Phase 5 prep work asked for in review_5.md (changes 1 to 4) and the protocol in DESIGN 7.9.
Review round for this step: 1 (follows review_5.md, round 1 of Phase 4).

Files read: docs/reviews/review_5.md, docs/STATUS.md (Phase 5 prep subsection, Gate log), docs/DESIGN.md 6.3 and 7
(all, mainly 7.7, 7.8 rules P1 to P6, 7.9), DESIGN "Oral exam notes, Phase 4", docs/FEEDBACK_LOG.md, docs/BUGS.md
(B-011, B-012). Results: phase5_timing_calibration_summary.txt and .csv, phase5prep_k1_anchor_summary.txt,
phase5prep_k1_profile_summary.txt, phase5prep_heuristic_timer_summary.txt, phase5prep_load_test_summary.txt,
phase5prep_pilot_summary.txt, phase5prep_pilot_breakdown.txt, phase5prep_pilot.csv. Code: scripts/phase5prep.py
(projection part, lines 740 to 790), src/KC_speed4d.cpp (HClock, calibrate_timer, astar, run_planner, stats_json,
the planner loop with the new catch). Tester files present so far: results/tester_phase5prep_oracle_summary.txt,
tester_phase5prep_2d_run.log (in progress; I did not wait for it).

Checked myself (read-only, short scripts on the saved CSVs; my numbers are not results and must not be quoted as
results):
- Calibration CSV, condition A (1 worker), runs with median >= 20 ms: 292 triples. 66 have a spread
  (max - min) / median above 5%, 19 above 10%. The mean of repeats 1 and 2 differs from the median of 3 by a median
  of 0.34%, 95th percentile 4.4%, maximum 52%. Repeats 1 and 2 differ by more than 5% in 45 of 292 triples (15%).
  So noise is small in the typical case but outliers do happen, even at 1 worker.
- Pilot CSV (10 instances per map, 4-worker times, so exploratory only): Page's trend statistic over K = 1..4 on
  per-instance log(t_MeshA* / t_baseline). Against LBA* the z value is positive in all 12 (map, w) cells (4.3 to
  4.8 at w = 1). Against LBA*-strong it is also positive in all 12 cells (1.1 to 5.0). But the same test on
  log(checked_cells MeshA* / LBA*-strong) is negative in 10 of 12 cells (down to -4.05): LBA*-strong checks each
  shared trace once, so MeshA*'s collision-check saving shrinks with K, while its time saving grows. On
  generated_nodes the trend is positive in all 12 cells and follows the time trend closely; on expansions it is weak.
  This fits the Student's profile (the heap, not collision checking, is the main cost).
- scripts/phase5prep.py projection: it covers only the main grid at h-scale 1.0 (4 maps x 4 K x 3 w x 4 planners).
  It does not include the RQ1 runs at h-scale 0.99 (w = 1), sweeps A and B, Control C, the profiled sample of rule
  P4 (80 instances x 4 K x 2 planners), or the extra correctness set of DESIGN 7.2.
- src/KC_speed4d.cpp: the getrusage fields are differences over the search (peak RSS is the process peak, correct
  with one planner per process); the timer corrects raw time by pairs x empty_pair and uses steady_clock for both
  the timers and wall_time_s; any non-reader exception now writes a stats line with status "error" and exit 3. The
  limit check (CPU time and memory estimate every 1024 expansions) is right.
- BUGS.md: B-011 and B-012 are Closed by the Tester. No em dash in DESIGN, STATUS or FEEDBACK_LOG.

## Required changes of review_5.md: met?

| Item | Verdict |
|---|---|
| 1. Timing calibration and written protocol | Met. Rule P1 fixed before the run, 40 instances, K = 1 and 4, all four planners, 1 vs 4 workers, 3 interleaved repeats, all 1920 rows. The result is clear and important: 4 workers cost about 1.45x CPU time for every planner and move MeshA* / LBA* by 0.87 at K = 1 and 1.16 at K = 4, so parallel timing would bend exactly the RQ2 trend. The rule fired and timing goes to 1 worker. The protocol (counter pass and timing pass, short-run flag, wall / CPU, peak RSS, memory budget) is written in 7.8 P2. The 8 timeouts are now a hypothesis with two cheap tests, and the first start disturbed by an OS scan was thrown away and said so. Good practice. One honest finding to keep: the wall / CPU flag does not detect this kind of load. |
| 2. K = 1 anchor | Met. T1 method, 82 pairs, 3 repeats, counters equal on 738 of 738 runs. q = 0.82 (95% interval 0.81 to 0.83), so the anchors differ, and in the direction opposite to my warning (mine came from mixed load files; the Student was right to test it rather than accept it). Profiled with `sample`, not removed, and DESIGN 7.7 now states that RQ2 compares K inside the 4D code with upstream shown alongside. |
| 3. Honest heuristic_time_s | Met as asked. Empty-pair cost measured and subtracted, Finals loops of prune and jump timed, one clock, sampler cross-check on 3 instances saved, profiled sample and "counters main, timers support" pre-registered. The timer still reads 0.07 to 0.12 below the sampler share; that is now known and stated. |
| 4. Pilot with realistic limits and memory | Met, with a documented deviation (rule P6: pilot at 4 workers, times divided by the calibration factor). Timeout rates at 60 s and 180 s per cell, peak RSS, projections at both limits, the censored view for the Labyrinth cell said in advance, the LBA*-strong exception caught and tested, the stale paragraph marked. |

All four changes are met.

## Is rule P6 acceptable as a documented post-hoc rule?

Yes, with two conditions. P6 was written after calibration repeats 1 and 2, but before the pilot, before any
Phase 5 run, and its trigger was feasibility (the 1-worker cost), not any RQ outcome. What it changes (a nested
timing subsample, a counter pass with a higher cap, a 4-worker pilot scaled by a factor) cannot favour MeshA* or a
trend in K. The Student wrote down what was seen when P6 was added. That is how a post-hoc rule should be handled.
Conditions:
1. The report lists P6 as a deviation from the pre-registration, with its date and what was known at the time.
2. One sentence in P6 is wrong: "a run that ends within L alone ends within 1.5 L under 4-worker load". That holds at
   the median factor (1.45), not at the tail: the calibration maximum is 1.84 (MeshA*) and 1.77 (LBA*). So a
   counter-pass run can time out at 1.5 L although it would end within L alone, and RQ1 and the counter test would
   lose exactly the hardest instances. Fix in blocker 3.

Note: the 1-worker timeout rates of the pilot are estimates from a single per-planner factor whose IQR is wide (1.24
to 1.65 for MeshA*). The largest estimated time, 151.6 s (Labyrinth, K = 4, w = 1, LazyLBA*), could be above 180 s
alone with an unlucky factor. That is fine because the timing pass measures the real 1-worker rate and the censored
view is ready. It does not change the 180 s decision.

## Is the K = 1 anchor handling acceptable?

Yes. Comparing K = 4 in the 4D code with K = 1 in upstream would mix about 1.2x of implementation gain into the K
effect, so the growth must be measured inside one code, and showing the upstream value next to it is the honest way.
The Student's oral answer Q6 says this well. Two small points for the report (not blockers):
- The ref binary runs LazyLBA*, LBA*, MeshA* in one process; the new binary one planner per process. Process order
  (heap and memory reuse after two big searches) could explain part of q. A cheap control during Phase 5: about 10
  pairs with the new binary and `--planner all`, 3 repeats. If q moves toward 1, say so.
- The profile explains the gap only as a hypothesis (the ref profile mixes three planners in one process). Write it
  that way. Also, results/phase5prep_k1_profile_summary.txt prints "total samples in the main thread: 203" for
  readme_w1_ref while the per-function counts add up to about 21,000; fix that parsing line.

## Is the protocol in DESIGN 7.9 sound enough to answer RQ1 to RQ3 honestly?

The structure is right: a deterministic counter pass in parallel, a 1-worker interleaved timing pass, a nested
stratified subsample, the 180 s limit chosen by the written rule, memory-limited runs, censored view. Three things
must change before it can answer the questions honestly. They are all edits to DESIGN and the projection script; no
new run is needed.

### RQ2: the main test must be on time, not on checked cells

DESIGN 7.7 pre-registered H1 in Phase 1 as "the median per-instance SPEEDUP of MeshA* increases with b", and the
paper's speedup is runtime. 7.9 now calls the Page test on log(checked_cells ratio) the "main evidence" and the
timing test "secondary". That changes the question. In review_5 change 3 I asked for counters as the main evidence
for the narrower question "is the Finals cost the reason", not for the RQ2 decision itself. And the Student's own
profile shows why checked cells are a poor stand-in for time here: the heap pop dominates, not collision checks.

I have to be open about what I saw: on the pilot, the checked-cells trend against LBA*-strong goes the other way
(negative in 10 of 12 cells) while the time trend is positive in all 12. So the two endpoints can give opposite
answers. My reason for this change is the H1 wording fixed in Phase 1, not the pilot result. But because I have
seen the pilot, both tests must be reported in full whichever way Phase 5 comes out, and the report must say that
the pilot was looked at.

Required wording: the RQ2 decision (H1 supported or not, per map, w, baseline) is the Page test on time from the
timing pass, as in 7.7. The counter tests on the 100-per-map counter sample are the mechanism evidence: checked_cells
(collision work saved), generated_nodes and expansions (heap work), and the Finals counters (extra heuristic work).
Pre-register how a disagreement is read. For example: "time trend positive, checked-cells trend negative against
LBA*-strong" means the K effect against a smart lattice planner comes from fewer generated nodes or heap operations,
not from fewer collision checks. That is a finding to report, not a contradiction.

### Statistical power of 52 timing instances per map

Enough for the main question. From the pilot (10 blocks, exploratory, 4-worker times), the Page z for time is 4.3 to
5.0 at w = 1 for both baselines. Scaled to 52 blocks that is about 10, far above the Holm threshold for 24 tests
(one-sided z of about 2.9 at the first step). The weakest cells are Moscow_0_512 at w = 2 and 5 (z of 1.1 to 1.8
with 10 blocks, about 2.5 to 4 with 52), where the K = 4 median ratio was not even better than at K = 1. A test there
may not reject; then the report says "not shown at n = 52", with the median ratio per K and its bootstrap interval,
and not "no effect". Wilcoxon per cell with n = 52 is fine with the normal approximation. For Page's L with 52
blocks the normal approximation is also fine at k = 4. Instead of "the exact p-value where it can be computed",
pre-register a permutation p-value (random permutation within blocks, 100000 draws, seed 8701) next to it; that is
simple to write with the standard library.

Power comes from instances, not from repeats. The between-instance spread of log r is far larger than the run-to-run
noise (median 1.2% to 1.7%). This matters for the budget choice below.

### The projection does not include all the runs the RQs need

The 6.4 h counter pass is the h-scale 1.0 grid only. RQ1 needs h-scale 0.99 at w = 1 (DESIGN 7.5, part 1, the
theorem check). w = 1 is 66.5% of the pilot time, so this adds roughly 4 h at N = 100 with four planners, about
2.8 h if LazyLBA* is left out (RQ1 at 0.99 is about MeshA*, LBA* and LBA*-strong; LazyLBA* is not needed). Sweeps A,
B and Control C (the review_2 design that separates b, copies and heuristic strength) are "only if the budget
allows". Without them RQ2 can say whether the speedup grows with K but not why, which is half of RQ2. On AR0304SR
and ht_0_hightown they are cheap in the counter pass (my rough estimate is under 2 h). The profiled sample of P4 (80
instances x 4 K x 2 planners) is about 3.5 h at 1 worker and is also not in the budget. So option A is really about
32 to 35 h and option B about 26 to 28 h. Neither is the number the user would be approving.

## Budget: option A, option B, or another one

Recommendation: option C. Budget 30 h of wall time (as in option A), but spent differently:
- Timing pass: 2 repeats for LBA*, LBA*-strong and MeshA*, interleaved. A third repeat is run at once if the first
  two differ by more than 5% of their mean, and then the median of 3 is used (otherwise the mean of 2). Pre-register
  this. In the calibration about 15% of runs would need the third repeat. LazyLBA*: 1 repeat, as proposed. About
  12.7 h + 3.4 h.
- Counter pass: the main grid at N = 100 per map (6.4 h), plus RQ1 at h-scale 0.99, w = 1, for MeshA*, LBA* and
  LBA*-strong (about 2.8 h), plus sweeps A, B and Control C in the counter pass (about 1.7 h). Sweep timing only if
  time is left.
- Profiled sample: reduce P4 to the first 3 per stratum (12 per map, 48 instances), at 1 worker (the shares come from
  one run, but load does not slow the heap and the Finals loops equally, so 1 worker), about 2.4 h.
- Total by my rough estimate: about 29.5 h. The Student must recompute it with the script (blocker 2).

Why not option A as written: the third repeat for every run buys almost nothing. The mean of 2 is within 0.34% of the
median of 3 in the typical case. The real risk is the outlier repeat (15% of pairs differ by more than 5%, the worst
by 52%), and the adaptive third repeat handles exactly that for about 1 h instead of 5.9 h. The hours saved are
needed for RQ1 and the sweeps, which A leaves out. Why not option B: inside 24 h the RQ1 theorem check and the sweeps
do not fit, and plain 2 repeats with no tie-break leave outliers in the data unguarded.

Order of cuts if the recomputed total is above 30 h (pre-register it): first sweep timing (already none), then the
profiled sample down to 2 per stratum, then Control C to w = 1 only. N = 100 and n = 13 per stratum are never cut.
If the user prefers fewer hours: option C without the sweeps is about 27.8 h; it must then be said in the report
that the "why" part of RQ2 is missing. The final budget is the user's decision.

## Required changes before Phase 5 starts (blockers)

1. RQ2 endpoint (DESIGN 7.7 and 7.9, wording only). The RQ2 decision is the Page test on time from the timing pass
   (as in 7.7 since Phase 1), against LBA* and LBA*-strong, Holm over 24, plus a permutation p-value. The counter
   tests (checked_cells, generated_nodes, expansions, Finals counters, on N = 100) are the mechanism evidence,
   reported in full. Pre-register how a disagreement between time and checked cells is read. Say in DESIGN that
   the pilot was seen when this wording was fixed.
2. Full budget projection (scripts/phase5prep.py summary and DESIGN 7.9). Include every planned run: main grid,
   RQ1 at h-scale 0.99 (three planners), sweeps A, B, Control C (counter pass), the reduced profiled sample, the
   correctness set of 7.2, and the adaptive third repeat at the 15% rate from the calibration. Give totals for
   option C and for option A as the alternative, with the order of cuts. The user approves one number.
3. Two protocol lines (DESIGN 7.8 P6, 7.9). Counter-pass cap 2 L = 360 s (the calibration maximum factor is 1.84,
   not 1.5), or say that every counter-pass timeout is run again alone at 1 worker with limit L. Fix the wrong
   sentence in P6. Also pre-register what happens to a timing run started while the 1-minute load average is above
   1.5: it is run again (the log already records the load average; wall / CPU cannot detect this load).

No new experiment is needed for these. When they are done and the Tester confirms the edits against this list,
Phase 5 may start as soon as the user approves the budget. I do not need another review round for this.

Not blockers (do them during Phase 5 or in the report): the `--planner all` control for the anchor; the profile
summary sample count; call the timer share a lower bound in the report and give the sampler share next to it; in
oral answer Q5 the remark that the corrected shares are "if anything a little too large" contradicts the sampler
result, so rewrite it.

## Decision: PROTOCOL NOT YET APPROVED

Reason: changes 1 to 4 of review_5 are met, and the measurement method is now calibrated and sound. But as written,
7.9 (a) makes checked cells, which the Student's own profile shows are not the main cost, the deciding RQ2 test in
place of the pre-registered speedup, and (b) asks the user to approve a budget that leaves out the RQ1 theorem runs,
the sweeps and the profiled sample. Both are fixed by editing documents, with no new runs.

## Scores (projection of the whole project after the Phase 5 prep)

| Item | Points | Score | Justification |
|---|---|---|---|
| Link to AI course concepts | 15 | 12 | Unchanged. b* still not measured; the heap-versus-collision finding is a good hook for AIMA 3.3.4 (cost per node against node count). |
| Technical correctness | 20 | 18 | Error status, memout, run conditions, honest timers, T1 and T2 still exact after the changes. Timer still low against the sampler. |
| Experimental rigor | 20 | 16 | Up 1: rules written before the runs, calibration that changed the design, anchor tested under equal load, real pilot and projections. Not 17 yet: endpoint drift in 7.9 and an incomplete projection. |
| Iterations and improvement | 10 | 5 | Unchanged; Phase 6 work. |
| Report quality | 15 | 12 | Up 1: hypotheses written as hypotheses, deviations dated, clear STATUS. DESIGN 7 is long; 7.9 needs the endpoint fix. |
| Reproducibility | 10 | 9 | Per-run conditions recorded, resumable runner, seeds. |
| Original contribution | 5 | 4 | The load and anchor studies are careful and useful; still the same contribution items. |
| Oral-exam readiness | 5 | 4 | Phase 4 answers written and mostly strong (Q4, Q6, Q7); Q5 has one wrong remark. |
| Total | 100 | 80 | Up from 78. Still below 85; Iterations at 50%. |

Path to 85 or more is as in review_5: 3 or more measured Phase 6 iterations (Iterations to 8), a Phase 5 that
follows the approved protocol (Rigor to 17 or 18), b* measured and tied to the RQ2 result (Link to 13), and a short
REPORT that keeps counters and times apart (Report to 13).

## Oral-exam questions (Phase 5 prep)

1. Why does a slower core under 4-worker load leave wall / CPU at 1.00, and why does it change MeshA* / LBA* in
   opposite directions at K = 1 and K = 4?
2. Your profile says the heap pop dominates. Then why does MeshA*'s time advantage over LBA*-strong grow with K
   while its checked-cells advantage shrinks? Which counter predicts time better, and why?
3. Rule P6 was added after you had seen part of the calibration. Why can it not bias RQ2, and what in it was wrong?
4. With 52 timing instances per map, what decides the power of Page's test: repeats or instances? Use your
   calibration noise to answer.
5. q = 0.82 at K = 1. If a reader compared your 4D K = 4 speedup with the paper's K = 1 speedup, how much of the gain
   would be implementation and not K?

## Addendum: reduced protocol (2026-11-09)

The user set the Phase 5 budget at about 14 h (hard cap 15 h) before any Phase 5 run. That is the user's decision
and I do not question it. I reviewed the redesigned protocol against it.

Files read: DESIGN 7.7 (RQ2 endpoint) and 7.9 (option C kept as reference; "The Phase 5 protocol that is run: 14 h"),
results/phase5prep_budget_summary.txt, results/phase5prep_nice_test.txt, scripts/phase5_run.py (samples, day and
night passes, guarded(), the N1 repeat logic), docs/PHASE5_RUNBOOK.md (outline). Read-only; no runs.

### Blockers of review_5b: done
1. RQ2 endpoint: done (DESIGN 7.7). Time decides; counters are mechanism evidence; how a disagreement is read is
   fixed; the openness note about the pilot is there.
2. Full projection: done (results/phase5prep_budget_summary.txt). Every part is listed. Option C comes to 28.40 h,
   so the user decided with a complete number.
3. Protocol lines: done. Counter cap 2 L = 360 s, the wrong P6 sentence corrected, and the load-average guard is in
   the runner (up to 3 starts, then the row is flagged). The adaptive third repeat is coded as written.

### Is the 14 h protocol still sound for RQ1 to RQ3?
Yes. The structure that makes the numbers honest is kept: counters are deterministic and run while the user works,
and times come only from an idle 1-worker night pass with interleaved repeats and the load guard. The nice test
shows identical counters and costs in 12 of 12 runs and no move to efficiency cores, so the day pass is safe.
Day-pass runs that do not finish are run again alone at night before they count as timeouts, so the hardest
instances are not lost to load. The samples are nested and taken in the fixed draw order, the cuts are fixed in
advance, and no part of a question is silently dropped.
- RQ1: 20 per map at h-scale 0.99 (80 instance and K pairs per map) is enough for a bug check of a theorem. Any
  non-zero count is a bug whatever the n. The h-scale 1.0 part uses the full 48-per-map counter sample.
- RQ2: 32 timing blocks per map is enough for every w = 1 cell (projected z 7.6 to 9.0). The 3 cells at risk are
  at w = 2 or 5, where the effect was weak already in the pilot. The mechanism tests have 48 blocks per map.
- RQ3: memory and setup numbers come from the counter runs and do not need many instances.
The real costs are fewer instances per stratum and fewer sweep levels of w. Both are reported as limits below.

### Blockers
None.

### Wording the report must use
1. A timing cell that does not reject after Holm: "not shown at n = 32", with the median ratio per K and its
   bootstrap interval. Never "no effect". The "21 of 24 cells" figure is a projection from 10 pilot blocks timed at
   4 workers and must be called an estimate, never a result.
2. RQ1 at h-scale 0.99: "0 of N (instance, K) pairs differ, on 20 instances per map", as a check of the theorem on
   a sample. The claim of optimality rests on the proof (DESIGN 4.1, 5), not on the sample size.
3. Sweeps A, B and Control C: "w = 1 only, 24 instances per map, secondary". They support the "why" of RQ2; they
   do not decide it.
4. Per-stratum tables: descriptive only (8 timing instances per stratum). No per-stratum test.
5. LazyLBA*: counters only, no runtime claim. The DESIGN 7.5 line "same for MeshA* vs LazyLBA*" on runtime is
   replaced by the checked-cells comparison (paper Figure 5). Say this in the deviation list.
6. Day-pass times are never shown. Every time in the report is from the night pass.
7. Deviation list: add the user's 14 h budget decision (dated 2026-11-09, before any Phase 5 run) and the cuts it
   caused against option C, next to P6, the RQ2 wording fix and the reduced profiled sample.

Not blockers: the load guard compares the 1-minute load average with 1.5 while the runner's own previous run keeps
it near 1.0, so the guard catches about half a core of extra load and not less. Write that sentence in the report.
The anchor `--planner all` control stays as planned.

### Decision on the reduced protocol: APPROVED
Phase 5 may start as the runbook says, day pass and night pass never at the same time.

### Score
Unchanged at a projected 80/100 (same table as above). The review_5b blockers are resolved, which keeps
Experimental rigor at 16 for now. The smaller samples lower the ceiling for that item a little: with a clean Phase 5
I would now expect 17, not 18. The path to 85 or more is still Phase 6 iterations (Iterations to 8), b* measured
(Link to 13), and a REPORT that keeps counters and times apart (Report to 13).

Addendum note (B-015, later on 2026-11-09): accepted. The Tester showed that the 1.5 load-average guard almost never fires, so my "about half a core" sentence above is superseded. The new guard takes a ps snapshot of the CPU used by other processes during the run (the runner and its children excluded) and reruns the timing run if that load is above 1.0 core. It allows up to 3 starts, keeps load_flag and has a 540 s cap per session. It measures the right thing and is acceptable. Budget is now 14.78 h, inside the cap.
Report wording: the 1.0-core threshold comes from scaling the calibration linearly and is an assumption, not a measured bound. The report gives the number of flagged runs and the RQ2 timing results with and without them.
