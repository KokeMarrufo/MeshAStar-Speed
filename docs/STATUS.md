# STATUS

Current phase: Phase 9 (Final defense) is the only phase left. Phases 7 and 8 written 2026-12-01: docs/REPORT.md and docs/REPORT.pdf (report), docs/HOW_TO_RUN.md and README.md (how-to-run guide and project README). Phase 5, 6, 7 and 8 gates wait for the Tester sign-off and the Professor review
Current owner: Tester (Phase 5 to 8 gate checks), then Professor; then the user (Phase 9 oral defense)
Open high-severity bugs: none
Latest Professor score: 80/100 projected (review_5b.md, Phase 5 protocol approved once blockers fixed and Tester confirms: both done 2026-11-08)

## Phase checklist
- [x] Phase 0: Setup (gate passed 2026-11-06, review round 1) (clone, build, original example, small benchmark slice, results/baseline_2d.csv, results/env.txt)
- [x] Phase 1: Recon and design (docs/RECON.md, docs/DESIGN.md) (gate passed 2026-11-06)
- [x] Phase 2: Primitives (speed-aware control sets and mesh info, K = 1 to 4) (gate passed 2026-11-06)
- [x] Phase 3: Python prototype (4D LBA* and MeshA*) (gate passed 2026-11-06: Tester SIGN-OFF, Professor ACCEPTED, review round 1)
- [x] Phase 4: C++ port (gate passed 2026-11-07: Tester SIGN-OFF, Professor ACCEPTED, review round 1)
- [ ] Phase 5: Experiments (runs and analysis done 2026-12-01; gate waits for Tester sign-off and Professor review)
- [ ] Phase 6: Improvement iterations (3 to 6) (3 iterations done 2026-12-01: --opt finals, corridor, paged, all kept as opt-in; gate waits for Tester sign-off and Professor review)
- [x] Phase 7: Report (docs/REPORT.md, docs/REPORT.pdf) (written 2026-12-01; gate waits for Tester sign-off and Professor review)
- [x] Phase 8: How-to-run guide (docs/HOW_TO_RUN.md) and project README.md (written 2026-12-01; gate waits for Tester sign-off and Professor review)
- [ ] Phase 9: Final defense

## Gate log
(Each gate: Tester sign-off, Professor acceptance, review round count.)
- Phase 0, Tester: SIGN-OFF (2026-11-06). Clean build OK, src/ include/ Makefile unchanged, README example and baseline reproduce exactly (costs, solved, expansions, checked cells all deterministic), tests/test_phase0_baseline.py 13/13 pass. Open low bugs: B-001, B-002, B-003, B-004 (none block the gate).
- Phase 0, Professor: ACCEPTED (review_1.md)
- Phase 1, Tester: SIGN-OFF (2026-11-06). 25 RECON file:line claims checked (all correct, at most 1 line off), data formats and tie-breaking rule confirmed, all Phase 1 scripts rerun with identical output, README w = 1 rerun (1267.14 for all three, counters identical), paper citations (Def. 7, Thm 4, Table 2, App. C and D) match. Suite 41/41 pass (13 Phase 0 + 28 Phase 1). B-001 to B-004 closed (B-004 with a correction to my own text). New: B-005 Medium, B-006 Medium (test plan gaps and proof gaps, fix in DESIGN.md before the Phase 3 gate), B-007 Low, B-008 Low (upstream README em dashes, final gate).
- Phase 1, Professor: ACCEPTED (review_2.md, review round 1, projected 57/100). Gate passed 2026-11-06. Required changes 1 to 5 answered in DESIGN.md (FEEDBACK_LOG.md).
- Phase 2, Tester: SIGN-OFF (2026-11-06). Fresh build_all.py in a scratch copy (also with PYTHONHASHSEED=999): all 22 data files byte-identical to the repo and to the sha256 column of results/phase2_counts.csv; counts CSV, counts_vs_phase1 and validator output identical; all 9 plots identical; requirements.txt installs in a fresh venv. K = 1 files equal the base files; upstream run.py rebuilds base and add mesh files; upstream files unchanged (git diff). Independent checker (tests/phase2_reader.py, own parser, Menger curvature, own mesh numbering) finds 0 problems in all 11 sets: speed step, turning rule (closest geometry 2.4% from the threshold in the main sets, 0.06% in speed_K4_step0.5), exact cost, IDs, headings, traces, no missing copy, every transition row and Finals row recomputed. Suite 61/61 pass (41 + 20 Phase 2). B-005, B-006, B-007 closed. New: B-009 Low (K = 1 reader rule wording, stale DESIGN lines), B-010 Low (plot title and legend clipped or overlapping). Open: B-008 Low.
- Phase 2, Professor: ACCEPTED (review_3.md, review round 1, projected 67/100). Gate passed 2026-11-06. 4.1 proof accepted with fixes; required changes answered in DESIGN.md (FEEDBACK_LOG.md).
- Phase 2, Tester: final recheck OK (2026-11-06). B-009 and B-010 closed (reader rule per file, number_configurations.py rejects both bad files, validator C0; all 10 PNGs correct and byte-identical on regeneration). Fresh rebuild: all 22 files match phase2_counts.csv sha256; new speed_K4_changeL6.5 (2768 primitives, b = 43.25, 3384 configs) passes my independent checker with 0 problems; closest_turning_margin_pct agrees with my estimate (2.39 vs 2.39, 0.40 vs 0.39, 0.045 vs 0.056, 3.44 vs 3.44; x1.5 is the documented exact tie, kept by both estimators). Suite 61/61 OK, em dash grep clean. T19 reader reject tests listed in BUGS.md as open for the Phase 3 gate.
- Phase 3, Tester: SIGN-OFF (2026-11-06). Own tests (tests/tester4d_lib.py: own map reader, path checker, 4D Dijkstra, generator seed 8704). T7 (tests/run_t7.py, 6 workers, 1594 s wall): 232 instances per K (112 crops, 120 short paper), 0 timeouts, MeshA* = LBA* = LBA*-strong cost at w = 1, h-scale 0.99 on all, same solved flags; own Dijkstra agrees on 28 crops per K; 4395 paths valid with my checker; w = 1.1, 2, 5 and h-scale 1.0 bound holds (h-scale 1.0, w = 1: 0 of 270 non-optimal); paper cost never grows with K. K = 1 equals results/baseline_2d.csv (cost, expansions, checked cells, primitive sequence) on 30 (instance, w) rows and my own ./mesh_astar runs; libc++ heap copy pops in the same order as real libc++ on 120000 ops with ties. Unsolvable (walled goal, start pocket, blocked goal, wall split, K = 2 and 3 included): no path from all planners, each closing exactly the reachable states counted by my search. path_check4d.py rejects 15 kinds of broken paths. T19 5/5 rejected, exit 2. Suite 104 tests OK (1 skip: T7b waits for Phase 4 C++), 138 s; em dash grep clean. No new bugs. Open: B-008 Low.
- Phase 3, Professor: ACCEPTED (review_4.md, review round 1, projected 74/100). Gate passed 2026-11-06. Required changes 1 to 3 done before Phase 4 coding (FEEDBACK_LOG.md).
- Phase 4, Tester: SIGN-OFF (2026-11-07), with B-011 to be fixed before Phase 5 runs start. Fresh clean build: exit 0, no warnings (results/tester_phase4_build.log); against upstream commit 12574ff only src/KC_testing.cpp and the Makefile changed, plus the new include/KC_speed4d.hpp and src/KC_speed4d.cpp; KC_search_params, KC_searching, KC_astar and the other 2D files untouched; KC_testing.cpp only adds code (the weight parse moved after the option loop). Own runner (tests/tester_phase4_2d.py, results/tester_phase4_2d_summary.txt): 2D mode equals the Phase 0 raw files in every non-time line on all 82 pairs (80 baseline pairs + README w = 1 and w = 8); --speeds 1 equals 2D (Solved, expansions, checked cells, cost, length, AOL, primitive sequence) on 82 of 82 pairs with the base files and 82 of 82 with the speed_K1 files, LBA*-strong same cost and checked cells <= LBA*. Proof contract (DESIGN 13 item 8): all 7 rows checked on src/KC_speed4d.cpp and on Py_Mesh4D.py, search4d_core.py, Py_LBA4D.py; every file:line is right and the code does what the row says. Review_4 change 4 (Tester part, tests/run_phase4_oracle.py, results/tester_phase4_oracle_summary.txt): own Dijkstra on all 120 short paper instances per K = 1..4 (480 runs, 0 timeouts, up to 173541 closed states); C++ LazyLBA*, LBA*, LBA*-strong and MeshA* at w = 1, h-scale 0.99: same solved flag and cost within 1e-5 on 1920 of 1920 planner rows (largest relative difference 2.88e-07); on 32 instances per K at (w, x) = (2, 0.99), (1, 1.0), (2, 1.0) the 4.1 bound holds on 1536 of 1536 rows (h-scale 1.0, w = 1: worst ratio 1.000000); all 3456 C++ paths valid with my checker, float32 sum equal to the reported cost. T19 against the C++ loader: 37 of 37 broken inputs (my 5 cases and their 17 variants in 4D, K = 1 and 2D, plus 20 new ones: truncated files, wrong K header, duplicate primitive ID, bad speed values, bad mesh rows, empty or missing files) exit 2 with no output files (results/tester_phase4_t19_cli.txt). CLI: w < 1, nan, inf refused in 4D (exit 2), 2D keeps the upstream weight rule, goal speed 0 equals the minimum over fixed goal speeds, timeout reported cleanly, 4D-only flags refused in 2D, Labyrinth (largest map) at K = 4 bitset = H x W x L / 8, non-square crops equal my Dijkstra. Suite: Ran 128 tests in 151.1 s, OK (new tests/test_phase4_cpp.py with T7b C++ vs Python counters on a small subset; test_upstream_files_unchanged now allows only the intended changes; SLOW_TESTS=1 adds the larger T7b subset and the K = 4 non-square cases, 25 tests in 74 s). Em dash grep clean. New: B-011 Medium (4D mode ignores unknown or mistyped options, for example --timelimit, so a run can lose its time limit), B-012 Low (--weight 1e40 overflows to inf, JSON line not valid). Open: B-008 Low.
- Phase 4, Tester recheck (2026-11-07): condition met, SIGN-OFF stands. B-011 and B-012 fixed and closed, checked with my own commands on a fresh clean build (no warnings; upstream diff still only KC_testing.cpp and the Makefile plus the two new files). 4D mode refuses unknown options, leftover arguments, missing values and non-finite floats (exit 2, no files); 2D mode still warns and runs as upstream. My T1/T2 runner rerun on the fixed binary: 82 of 82 pairs pass for 2D, --speeds 1 base files and --speeds 1 speed_K1 files (results/tester_phase4_2d_summary.txt). New regression tests in tests/test_phase4_cpp.py; suite: Ran 131 tests in 153.4 s, OK. Open: B-008 Low.
- Phase 4, Professor: ACCEPTED (review_5.md, review round 1, projected 78/100). Gate passed 2026-11-07. Required changes 1 to 4 (timing calibration, K = 1 anchor, heuristic_time_s fix, pilot with realistic limits) before Phase 5 runs start; change 5 at the Phase 5 gate.
- Phase 5 prep, Tester: SIGN-OFF (2026-11-08), including the review_5b follow-up. Fresh clean build, no warnings; against 12574ff still only the Makefile, KC_testing.cpp (since Phase 4 only --mem-limit-mb) and the two new 4D files; 2D search files untouched. My T1/T2 runner on the new binary: 82 of 82 pairs for 2D, --speeds 1 base and speed_K1 files; my oracle rerun against my Dijkstra: 1920 of 1920 rows (largest relative difference 2.88e-07), 1536 of 1536 bound rows, 3456 paths valid. Contract table: all C++ line refs right (row 6 table rows 1 line off). New features: status error (S4D_TEST_MAX_COPIES, exit 3, stats line, strict JSON), memout (stops at the first check, deterministic, large limit changes no counter), new fields present and plausible (user + sys = CPU time), --profile-heuristic leaves every counter equal; no-profile path not slowed (new / Phase 4 binary 0.994 to 1.012, alternating, 5 repeats). Recomputed from the raw CSVs with my own script (results/tester_phase5prep_recompute.txt): B / A 1.4275 to 1.4525, MeshA* / LBA* shift 0.9431 (CI 0.8825 to 1.0523), q = 0.8236 with counters 738 of 738 (also equal to the Phase 0 files), 6 cells above 10% at 60 s and 0 at 180 s, peak RSS 1753.7 MiB, 27.40 h; review_5b budget: C 28.40 h, A 33.80 h, B 27.92 h and the 44 of 292 third-repeat rate recompute exactly. All three review_5b blockers are answered in DESIGN 7.7, 7.8 P6 and 7.9; load_guarded_run unit-tested. P1 to P5 were written before the calibration and are unchanged; P6 is post-hoc (written after about 5 of 6 calibration blocks, B-013). Caveat: long lattice runs have a calibration factor of about 1.36, so the 1-worker estimates of the hardest cells are about 7% low (largest about 159 s, still below 180 s). New: B-013 Low (P6 wording, stale STATUS line), B-014 Low (error rows write zeros for unmeasured times and RSS; --mem-limit-mb is a soft stop). Suite: Ran 142 tests in 156.7 s, OK (new tests/test_phase5prep.py, 11 tests). Em dash grep clean. Open: B-008 Low, B-013 Low, B-014 Low (none block).
- Phase 5 runner, Tester: VETO (2026-11-09) for the night pass; the day pass may start. Checked in a scratch directory (no Phase 5 run, nothing written to results/; results/tester_phase5_runner_check.txt). Dry-run counts equal DESIGN 7.9 (D1 3072, D2 1536, D3 960, D4 960, D5 240, N1 9216, N2 256); samples are prefixes of the seed 8700 draw, D1 + N1 = the counter sample, disjoint. Day pass: 2 workers, nice 10, SIGKILL then resume gives 146 of 146 rows with no duplicate; STOP and --max-hours stop at a task boundary; day timeouts are rerun alone at night (87 of 87, once). Night pass: interleaved repeats, the option C third-repeat rule holds, profiled rows complete, load guard logic right. Budget recomputed by my own code: day 5.75 h (2.05 + 1.48 + 1.09 + 0.72 + 0.41), night 8.69 h (N1 7.78 = 3.62 x (2 + 44/292), N2 0.41, reserve 0.50), total 14.44 h. Reason for the veto: B-015 High, the 1.5 load-average threshold is not reachable with back-to-back runs on this Mac (logged 1-minute loads at part starts after 1-worker runs: 1.37 to 1.99), so a large share of the about 10,600 N1 runs would be repeated and sleep 30 s each, far outside the 14 h budget, and the guard would flag rows instead of protecting them. Also B-016 Medium (third repeat lost on resume after a stop between repeats 2 and 3; test written as an expected failure) and B-017 Low (no output-dir option, `kill` leaves an orphan run, N0 cap wording). Lift: calibrate the guard at night (or exclude the runner's own load), fix B-016, then I recheck (about 15 min). Runbook commands work at smoke level. Suite: Ran 150 tests in 254.5 s with TEST_WORKERS=2 under nice (laptop in use; about 160 s with the default 4 workers), OK (expected failures=1). Em dash grep clean.
- Phase 5 runner recheck, Tester: SIGN-OFF (2026-11-09); the veto is lifted for day and night passes. No day pass was running; my runs used 1 worker, nice 10 and --out-dir in a scratch folder (nothing in results/phase5_*). B-015 closed: the new guard leaves out the runner and its mesh_astar children (a 3.1 s LBA* child gave 0.32 other cores with the user working, a foreign busy loop gave 1.42), unit tests cover rerun, flag, waits, budget and other_cores. B-016 closed: the third repeat is run on resume (test passes without expectedFailure). B-017 closed: --out-dir works from the command line (72 rows, resume counts right); SIGTERM stops the runner and its child with no row for the stopped run. Day pass code path, FIELDS and KEY unchanged. Budget recomputed: guard 10166 runs x 0.016 s + 2 x 540 s = 0.35 h, night 9.03 h, total 14.78 h (equal). Suite: Ran 153 tests in 378.0 s with TEST_WORKERS=1 under nice, OK (about 160 s with the default workers). Em dash grep clean. Notes, not blocking: DESIGN 7.9 'Machine use' still says 'load-average guard (start above 1.5)', fix the wording; the 1.0-core threshold rests on a linear-scaling assumption, so check the logged runner_other_cores after the first night. Open: B-008, B-013, B-014 (all Low).
- Phase 5 prep, Professor: review_5b.md (2026-11-08): review_5 changes 1 to 4 met; 3 document blockers fixed by the Student and confirmed by the Tester, so no further round is needed. Phase 5 runs start only after the user approves the budget (option C 28.40 h, 30 h cap, results/phase5prep_budget_summary.txt).

## Phase evidence
(Student pastes real command output here, per phase.)

### Phase 0: Setup (Student, 2026-11-06)

#### Build
Plain `make mesh_astar` fails on this Mac (g++ is Apple clang 17):
```
g++   -Wall -Werror -Wextra -O3 -flto -fuse-linker-plugin   -I include -c  src/KC_heap.cpp -o obj/KC_heap.o
clang++: error: optimization flag '-fuse-linker-plugin' is not supported [-Werror,-Wignored-optimization-argument]
```
After dropping that flag (`make mesh_astar OPT1="-O3 -flto"`) a second error appears:
```
src/KC_algorithms.cpp:77:20: error: unused function 'validate_primitive_transition' [-Werror,-Wunused-function]
```
(clang warns about an unused `static inline` function in a .cpp file, GCC does not.)

Fix used: override OPT1 on the make command line. No change to the Makefile, src/ or include/.
`-Werror -Wall -Wextra` stay on; only this one warning is turned off.
```
make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"
...
g++   -Wall -Werror -Wextra -O3 -flto -Wno-unused-function  -I include -c  src/KC_algorithms.cpp -o obj/KC_algorithms.o
g++   -Wall -Werror -Wextra -O3 -flto -Wno-unused-function  -I include -o mesh_astar obj/KC_heap.o obj/KC_searching.o obj/KC_structs.o obj/KC_testing.o obj/KC_search_params.o obj/KC_algorithms.o
EXIT 0
```
Everyone should build with this exact command on macOS. Environment details: results/env.txt.

#### Help and README single example
`./mesh_astar --help` prints the two modes (benchmark with hardcoded config, and single).
Single example, output files written to res/phase0/ (not the repo root):
```
./mesh_astar --mode single --map maps/Labyrinth.map --prim data/base_control_set.txt --mesh data/base_mesh_info.txt --start "124 180 4" --goal "631 742 0" --out-prefix "res/phase0/" --weight 8.0
Loading data...
Motion Primitives loaded successfully from data/base_control_set.txt
Mesh Configurations loaded successfully from data/base_mesh_info.txt
Task: 124,180,4 -> 631,742,0
Heuristic Weight: 8
Running LazyLBA*... Done. Solved: 1, Time: 4.5403s
Running LBA*... Done. Solved: 1, Time: 3.94811s
Running MeshA*... Done. Solved: 1, Time: 1.64707s
```
From res/phase0/result_*.txt (w = 8): LBA* and LazyLBA* cost 1501.56 with 1177044 expansions;
MeshA* cost 1604.46 with 4714515 expansions. Collision checks: LBA* 250214345, LazyLBA* 25733101, MeshA* 8334982.

Cross check with upstream: res/nb_lab_result_*.txt is the same task at w = 5. I reran it
(`--weight 5.0 --out-prefix "res/phase0/w5_check/"`) and diffed against upstream, ignoring time lines:
- LBA*: all metrics identical (expansions 1257649, checks 266831027, cost 1480.78). Only the order of some equal-cost primitives in the path differs.
- LazyLBA*: expansions and cost identical; collision checks 28071014 (ours) vs 28043076 (upstream).
- MeshA*: cost identical (1497.46); expansions 5002890 vs 5001436, checks 8924514 vs 8925441.
Reading: same optimal costs, small differences in counts, most likely from tie breaking between equal f values (different compiler and standard library). Not investigated further in Phase 0.

#### How single and benchmark modes work (src/KC_testing.cpp)
- `--mode single` always runs all three planners in this order: LazyLBA*, LBA*, MeshA*. There is no flag to pick one planner. It writes `<out-prefix>result_LazyLBAstar.txt`, `result_LBAstar.txt`, `result_MeshAstar.txt`.
- `--mode benchmark` uses the hardcoded lists at the top of KC_testing.cpp (now: Moscow_0_512, base_control_set, w = 1.0). It forks one child per map x control set x weight. Each child reads `maps/<map>.map.scen` and makes 3 instances per scen line: same (i, j) start and goal, headings drawn from std::mt19937 seeded with 12345. It runs at most MAX_TESTS instances (include/common.hpp, now 10) and writes `res/<map>_<mesh>_<cs>_w<w>_R0_A0.txt`.
- There is no time limit and no memory measure in the code. Goal tolerance is R = 0, A = 0.

#### Upstream res/ files (paper results, not overwritten)
- `res/<map>_base_mesh_info_base_control_set_w<w>_R0_A0.txt` for AR0304SR, AR0307SR, ht_0_hightown, Labyrinth, Moscow_0_512 and w in {1, 1.1, 2, 5, 10}. Format: `TOTAL_TESTS: N`, then per test `=== Test k ===`, `Start: i j theta`, `Goal: i j theta`, then one block per planner (MeshA*, LBA*, LazyLBA*): `result (solved, steps, cost)`, `metrics (length, AOL)`, `number of checked cells`, `time in working`.
- N is 3 x (scen lines) for AR0304SR (1340 scen lines, N = 4020), AR0307SR, ht_0_hightown and Moscow_0_512. So the paper ran with MAX_TESTS much larger than the current 10. [Corrected in Phase 1, B-002:] Labyrinth is the exception: it has 4440 scen entries, 3 x 4440 = 13320, but every Labyrinth file says `TOTAL_TESTS: 12000`, so the paper capped Labyrinth at MAX_TESTS = 12000.
- Labyrinth w = 1 is incomplete: header says 12000, the file has 10144 `=== Test` headers, and the last one (Test 10143) has only the MeshA* block (30430 `Algorithm:` blocks = 3 x 10143 + 1). So only Tests 0 to 10142 (10143 tests) are complete. The w = 1.1, 2, 5, 10 Labyrinth files are complete (12000 tests, 36000 blocks), and their first 10143 start/goal pairs are identical to the w = 1 file.
- `res/nb_*_result_*.txt` are single mode dumps (format of SearchAlgorithm::dump_result_of_search), probably made for the notebooks in tools/.

#### 2D baseline slice
Script: scripts/baseline_2d.py. It does not edit KC_testing.cpp. It takes the start and goal (with headings) of
sampled tests straight from the upstream w = 1 res files, so our instances are exactly the paper instances, and it
calls `--mode single` once per instance and weight. Upstream numbers for the same test are copied into extra columns.
Memory: `/usr/bin/time -l` peak RSS per process (all three planners together), about 330 MB even for tiny tasks,
so it is not useful per planner. [Corrected in Phase 1, B-001: the cause is not MyHEAP (it starts with only
100000 vertices and nodes, src/KC_heap.cpp:57). The cause is the closed bitset that every search allocates in
SearchTree (src/KC_searching.cpp:174-177): 1200 x 1200 x 1800 / 8 = 324,000,000 bytes, sized by MAX_MAP_HEIGHT,
MAX_MAP_WIDTH and MAX_CONFIGS from include/common.hpp. The plan for a real per-planner memory metric is in
docs/DESIGN.md section 6.]
```
/usr/bin/python3 scripts/baseline_2d.py
(defaults: --maps AR0304SR ht_0_hightown --weights 1 2 --per-map 20 --seed 8700 --timeout 120)
...
ht_0_hightown test 4179 w=2 status=ok wall=4.54s
rows=240 total_wall=94.6s seed=8700
```
Outputs: results/baseline_2d.csv (240 rows = 40 instances x 2 weights x 3 planners, plus header),
results/baseline_2d_meta.txt (seed, command, sampled indices), results/baseline_2d_run.log, results/baseline_2d_raw/ (240 raw result files).

Summary (computed from results/baseline_2d.csv):
```
rows 240 status {'ok': 240}
w=1 LBA*      n=40 solved=30 mean_time=0.4423s median_time=0.1334s mean_exp=149030 mean_checked=30565038
w=1 LazyLBA*  n=40 solved=30 mean_time=0.6840s median_time=0.1547s mean_exp=149031 mean_checked=4302962
w=1 MeshA*    n=40 solved=30 mean_time=0.3544s median_time=0.1200s mean_exp=941736 mean_checked=1872262
w=2 LBA*      n=40 solved=30 mean_time=0.1985s median_time=0.0042s mean_exp=79435 mean_checked=16009486
w=2 LazyLBA*  n=40 solved=30 mean_time=0.3162s median_time=0.0099s mean_exp=79435 mean_checked=2750634
w=2 MeshA*    n=40 solved=30 mean_time=0.1237s median_time=0.0064s mean_exp=347757 mean_checked=652492
w=1 median LBA*/MeshA* time ratio 1.12
w=2 median LBA*/MeshA* time ratio 1.19
```
[Added in Phase 1, B-004:] every number in the block above is over all 40 instances per planner and weight,
so it includes the 10 unsolved instances. These unsolved rows are not all tiny: 7 of them stop after 1 to 1420
expansions, but 3 of them (AR0304SR 3438, ht_0_hightown 3207 and 4179) search the whole reachable region
(up to 990461 LBA* expansions and several seconds) before the planner reports "no path". Solved-only numbers
(script scripts/baseline_2d_solved_only.py, output results/baseline_2d_summary_solved_only.txt):
```
w=1 LBA*      solved n=30 mean_time=0.3621s median_time=0.1783s mean_exp=127419 mean_checked=26338685
w=1 LazyLBA*  solved n=30 mean_time=0.5190s median_time=0.2284s mean_exp=127419 mean_checked=3256976
w=1 MeshA*    solved n=30 mean_time=0.2860s median_time=0.1538s mean_exp=780320 mean_checked=1554558
w=1 solved by both n=30, median of per-instance LBA*/MeshA* time ratio 1.11
w=2 LBA*      solved n=30 mean_time=0.0602s median_time=0.0118s mean_exp=34624 mean_checked=6931282
w=2 LazyLBA*  solved n=30 mean_time=0.0981s median_time=0.0197s mean_exp=34624 mean_checked=1185030
w=2 MeshA*    solved n=30 mean_time=0.0414s median_time=0.0129s mean_exp=134043 mean_checked=261466
w=2 solved by both n=30, median of per-instance LBA*/MeshA* time ratio 1.18
```
From Phase 1 on, all runtime and speedup statistics use solved rows only (see docs/DESIGN.md section 7).

Against upstream: path cost equal on 40/40 rows for every planner and weight, and solved flag equal on all 240 rows.
Expansions equal: w = 1: LBA* 29/40, LazyLBA* 29/40, MeshA* 6/40; w = 2: LBA* 39/40, LazyLBA* 39/40, MeshA* 12/40.
The 10 unsolved instances per planner and weight (2 on AR0304SR, 8 on ht_0_hightown) are also unsolved upstream.
Note for later phases: "same results as upstream" (CLAUDE.md rule 1) should be checked against our own 2D build
(this CSV and these raw files), not against the paper res/ files, because counts already differ slightly there.

### Phase 1: Recon and design (Student, 2026-11-06)

#### What I read
- All of src/ and include/ (line references in docs/RECON.md), Makefile, data/ file formats.
- tools/: common/KC_structs.py, Numbering configurations/run.py, Generating control set/*.py and the notebooks (code cells), Search Visualization, Playground, Experiment Process (outline).
- The paper: media/2412.10320v2.pdf (arXiv v2, the extended version with Appendices A to D), converted with pdftotext. I did not need the ojs.aaai.org page. Used: Definitions 1 to 7, Lemma 1, Theorems 2 to 5, Algorithms 1 to 4, Appendix B (numbering, transition table, memory), Appendix C (Tables 2 and 3), Appendix D (abstract heading for extra state variables). Also the poster and slides PDFs in media/.
- AIMA 4th edition PDF (../Books/) table of contents and Chapter 3 text, to check section numbers (3.1.1, 3.1.2, 3.3.3, 3.3.4, 3.4.2, 3.5.2, 3.5.4, 3.6.1, 11.2.1, 11.3, 26.5.1, 26.5.2).

#### Outputs
docs/RECON.md (code map), docs/DESIGN.md (4D design, waiting for Professor approval), docs/FEEDBACK_LOG.md (one row per review_1 change and per bug).
New read-only scripts and their outputs: scripts/phase1_primitive_stats.py -> results/phase1_primitive_stats_step{1.0,0.5,0.25}.txt;
scripts/phase1_memory_estimate.py -> results/phase1_memory_estimate.txt; scripts/phase1_upstream_runtime_summary.py -> results/phase1_upstream_runtime_summary.txt;
scripts/baseline_2d_solved_only.py -> results/baseline_2d_summary_solved_only.txt; README task at w = 1 -> results/phase1_readme_task/w1/ (w = 8 files copied from res/phase0/ to results/phase1_readme_task/w8/).
No change to src/, include/, Makefile, data/ or tools/.

#### Commands run (real output, shortened)
Python tools need numpy (they cannot run here):
```
$ /usr/bin/python3 -c "import numpy"
ModuleNotFoundError: No module named 'numpy'
$ /opt/homebrew/bin/python3.13 -c "import numpy, scipy"
ModuleNotFoundError: No module named 'numpy'
```
Primitive statistics for the chosen speed model (step 0.25):
```
$ /usr/bin/python3 scripts/phase1_primitive_stats.py 0.25 > results/phase1_primitive_stats_step0.25.txt
primitives with stored length < chord (straight line between cell centers): 28
min length/chord ratio: 0.99333
estimated max curvature over all primitives (1/cells): 0.5295
  K=1: mean per state 24.00, ... primitives in control set 384
  K=2: mean per state 44.25, ... primitives in control set 1416
  K=3: mean per state 50.00, ... primitives in control set 2400
  K=4: mean per state 51.75, ... primitives in control set 3312
configurations per bundle (theta: count): 0:52 1:45 2:78 3:45 4:52 ...
sum over bundles: 880  configurations in more than one bundle: 0
```
(step 1.0 gives 24.00, 36.75, 35.00, 30.00 and step 0.5 gives 24.00, 42.75, 45.00, 43.88: see DESIGN.md 2.2 for why I chose 0.25.)
Uniqueness of primitive keys and ID range in the base set:
```
$ awk '/start heading/{h=$4} /goal state/{g=$7" "$8" "$9} /prim end/{print h" "g}' data/base_control_set.txt | sort | uniq -d | wc -l
       0
$ awk '/prim ID/{print $4}' data/base_control_set.txt | sort -n | sed -n '1p;$p'
384
767
```
README task at w = 1 (optimal cost, for DESIGN.md section 11):
```
$ ./mesh_astar --mode single --map maps/Labyrinth.map --prim data/base_control_set.txt --mesh data/base_mesh_info.txt --start "124 180 4" --goal "631 742 0" --out-prefix "res/phase1/readme_w1/" --weight 1.0
Running LazyLBA*... Done. Solved: 1, Time: 12.9073s
Running LBA*... Done. Solved: 1, Time: 10.4869s
Running MeshA*... Done. Solved: 1, Time: 7.02668s
Path Cost: 1267.14 (all three planners); expansions LBA* 2434424, MeshA* 16727404
```
(files then moved to results/phase1_readme_task/w1/)
Labyrinth file check (B-002) and instance identity across weights:
```
$ grep -c "Algorithm:" res/Labyrinth_base_mesh_info_base_control_set_w1_R0_A0.txt
30430
w=1.1, 2, 5, 10: TOTAL_TESTS: 12000 tests=12000 algos=36000
Labyrinth w1/w2 instances identical (first 10143)
```
Upstream test counts (paper map choice): AR0304SR 4020, ht_0_hightown 4200, Moscow_0_512 5490, Labyrinth 12000 (sum 25710), AR0307SR 10140.
Phase 0 tests still pass after the doc fixes:
```
$ /usr/bin/python3 -m unittest discover -s tests
Ran 13 tests in 10.311s
OK
```
Em dash check (`grep -rn $'\xe2\x80\x94' docs/ CLAUDE.md scripts/ results/`): no output.

#### Open questions for the Professor (decisions in DESIGN.md that need approval)
1. Speed values 1.00 / 1.25 / 1.50 / 1.75 with the yaw-rate turning rule (DESIGN.md 2.1, 2.2).
2. Reusing the paper's 384 geometries for every speed (no new curve fitting) (2.4).
3. Start speed 1 and goal "any speed" for the main experiments; 200 instances per map with the pilot rule; w in {1, 2, 5} (7.2, 7.3).
4. The small changes on the 2D code path (right-sized bitset, new optional flags), guarded by test T1 (9).
5. numpy and scipy are missing: plan is standard-library-only scripts; the user may prefer to install them (R1).

### Phase 2: Primitives (Student, 2026-11-06)

Files: tools/Speed primitives/ (speed_model.py, make_speed_control_set.py, number_configurations.py, build_all.py),
scripts/phase2_counts.py, scripts/phase2_validate.py, scripts/phase2_plots.py, data/speed_K{1..4}_control_set.txt,
data/speed_K{1..4}_mesh_info.txt, data/sweeps/ (git-ignored, regenerated by build_all.py), images/phase2/,
results/phase2_*.txt, results/phase2_counts.csv, requirements.txt. Format and decisions: DESIGN.md 2.6, 3.2, 3.3, 7.7, 12.
Nothing in src/, include/, Makefile, data/base_*, data/add_* or the upstream tools/ folders was changed.

#### Python environment
```
$ /usr/bin/python3 -m venv .venv && .venv/bin/pip install numpy scipy matplotlib
Successfully installed ... matplotlib-3.9.4 numpy-2.0.2 ... scipy-1.13.1 ...
$ .venv/bin/pip install typing_extensions     (tools/common/KC_structs.py needs it on Python 3.9)
```
Pins: requirements.txt; versions also appended to results/env.txt. .venv/ is in .gitignore.

#### Build all control sets and mesh files
```
$ /usr/bin/python3 "tools/Speed primitives/build_all.py"      (log: results/phase2_build.log)
speed_K1             K=1 step=0.25 omega=0.5295 minlen=0.0 primitives= 384 configurations= 880 max_dfs_depth= 121
speed_K2             K=2 step=0.25 omega=0.5295 minlen=0.0 primitives=1416 configurations=1728 max_dfs_depth= 157
speed_K3             K=3 step=0.25 omega=0.5295 minlen=0.0 primitives=2400 configurations=2568 max_dfs_depth= 199
speed_K4             K=4 step=0.25 omega=0.5295 minlen=0.0 primitives=3312 configurations=3384 max_dfs_depth= 293
... (7 sweep sets, see the log)
```

#### K = 1 identity (the main check)
```
$ cmp data/speed_K1_control_set.txt data/base_control_set.txt && cmp data/speed_K1_mesh_info.txt data/base_mesh_info.txt && echo K1_IDENTICAL
K1_IDENTICAL
$ /usr/bin/python3 "tools/Speed primitives/number_configurations.py" data/add_control_set.txt /tmp/a.txt && cmp /tmp/a.txt data/add_mesh_info.txt
(no output from cmp: identical; same with .venv/bin/python)
```
The unchanged upstream run.py (with .venv) also reproduces both upstream mesh files: results/phase2_upstream_runpy_check.txt.

#### Counts (results/phase2_counts.csv, results/phase2_counts_vs_phase1.txt)
```
$ /usr/bin/python3 scripts/phase2_counts.py
K  primitives(P1 -> P2)  prims/state(P1 -> P2)  configs(bound 880K -> real, real/bound)
1    384 ->   384          24.00 -> 24.0000           880 ->  880  (1.0000)
2   1416 ->  1416          44.25 -> 44.2500          1760 -> 1728  (0.9818)
3   2400 ->  2400          50.00 -> 50.0000          2640 -> 2568  (0.9727)
4   3312 ->  3312          51.75 -> 51.7500          3520 -> 3384  (0.9614)
```
Transition rows 1248 / 3112 / 4920 / 6632, Finals rows 2864 / 10968 / 18928 / 26360, initial configurations
16 / 32 / 48 / 64, control set bytes 1095231 / 4250225 / 7309840 / 10162743,
mesh info bytes 121583 / 332890 / 543082 / 744943. Surprise: Finals rows grow 9.2x while configurations grow 3.85x (DESIGN.md 3.3).

#### Validator (results/phase2_validate.txt)
```
$ /usr/bin/python3 scripts/phase2_validate.py > results/phase2_validate.txt; echo EXIT $?
EXIT 0
$ grep -c "RESULT: PASS" results/phase2_validate.txt; tail -3 results/phase2_validate.txt
11
M4 speed_K1: numbering output identical with PYTHONHASHSEED=0 and 12345: True
M4 speed_K4: numbering output identical with PYTHONHASHSEED=0 and 12345: True
OVERALL: PASS
```
Negative test (by hand, not saved): a K = 2 copy with one cost text changed and one start speed changed gives
"RESULT: FAIL (4 problems)" (C2, C4, C7, C5 completeness).

#### Plots
```
$ .venv/bin/python scripts/phase2_plots.py
images/phase2/primitives_heading0_K1.png ... primitives_heading1_K4.png, images/phase2/counts_vs_K.png
```

#### Tests and em dash check
```
$ /usr/bin/python3 -m unittest discover -s tests
Ran 41 tests in 12.628s
OK
$ .venv/bin/python -m unittest discover -s tests
Ran 41 tests in 11.818s
OK
$ grep -rn $'\xe2\x80\x94' docs/ results/ scripts/ tools/ data/ CLAUDE.md requirements.txt .gitignore
(no output)
```

#### For the Tester: please check hard
1. K = 1 identity with your own cmp, and that it holds after a fresh `build_all.py` run (deterministic, PYTHONHASHSEED-independent).
2. The K = 1 format decision (DESIGN.md 2.6): K = 1 files have no `cost is:` / speed lines; T4 for K = 1 changes.
3. Turning rule tolerance: the rule is `kappa <= omega / max(s_v, s_v') + 1e-12`, the Phase 1 expression. A geometry near a threshold would flip with a different tolerance (R7).
4. Finals growth (26360 rows, lists up to 63 entries at K = 4) and the MAX_CONFIGS need (3512 for the largest sweep set) before Phase 4.
5. The validator itself (scripts/phase2_validate.py): an independent T4/T5 in tests/ would catch a shared mistake between generator and validator, since both use tools/Speed primitives/speed_model.py for the rules.

#### Phase 2 bug-fix round (B-009, B-010), Student, 2026-11-06
```
$ /usr/bin/python3 "tools/Speed primitives/build_all.py" > results/phase2_build.log   (same files: phase2_counts.csv byte-identical)
$ /usr/bin/python3 scripts/phase2_validate.py > results/phase2_validate.txt; echo EXIT $?
EXIT 0        (new check C0, reader rule of DESIGN.md 2.6; OVERALL: PASS)
$ .venv/bin/python scripts/phase2_plots.py     (9 PNGs regenerated, each viewed)
```
Details in FEEDBACK_LOG.md (B-009, B-010).

#### Phase 2 closing step (review_3 answers), Student, 2026-11-06
Data change: Sweep B middle level L >= 5 replaced by L >= 6.5 (rule fixed first, results/phase2_sweepB_levels.txt).
Removed: data/sweeps/speed_K4_changeL5_control_set.txt, data/sweeps/speed_K4_changeL5_mesh_info.txt.
Added: data/sweeps/speed_K4_changeL6.5_control_set.txt, data/sweeps/speed_K4_changeL6.5_mesh_info.txt.
All other data files unchanged (same sha256 in results/phase2_counts.csv). New csv column closest_turning_margin_pct.
```
$ /usr/bin/python3 scripts/phase2_sweepB_levels.py > results/phase2_sweepB_levels.txt
chosen middle level: T = 6.5 (b = 43.2500)
$ /usr/bin/python3 "tools/Speed primitives/build_all.py" > results/phase2_build.log
speed_K4_changeL6.5  K=4 step=0.25 omega=0.5295 minlen=6.5 primitives=2768 configurations=3384 ...
$ /usr/bin/python3 scripts/phase2_counts.py; /usr/bin/python3 scripts/phase2_validate.py > results/phase2_validate.txt
OVERALL: PASS
$ .venv/bin/python scripts/phase2_plots.py      (counts_vs_K.png now has a Finals panel; new sweeps_b_g.png)
```
Note for the Tester: tests/test_phase2_primitives.py SWEEPS still lists speed_K4_changeL5 (now skipped because the
files are gone) and does not list speed_K4_changeL6.5 (4, 0.25, 1.0, 6.5).

### Phase 3: Python prototype (Student, 2026-11-06)

Files (all new; upstream Py_LBA.py, Py_Mesh.py, visualize.py, tools/common/, src/, include/ unchanged, `git status` shows only new files):
tools/Search Visualization/speed4d_io.py (readers, DESIGN.md 2.6 contract), search4d_core.py (float32, libc++ heap, A* loop,
counters), Py_LBA4D.py (LBA*, LBA*-strong), Py_Mesh4D.py (MeshA*), run4d.py (CLI), path_check4d.py (path validator);
scripts/phase3_k1_equivalence.py, scripts/phase3_selfcheck.py, scripts/phase3_visualize.py; results/phase3_*; images/phase3/.
Planners and readers use only the standard library (run with /usr/bin/python3 or .venv/bin/python); the equivalence script
(upstream Py_LBA/Py_Mesh need numpy) and the plot need .venv/bin/python. Design notes: DESIGN.md 13, RECON.md 8.

#### How to run
```
$ .venv/bin/python "tools/Search Visualization/run4d.py" --map maps/AR0304SR.map --speeds 4 --start "340 151 3 1" --goal "350 152 15 0" --planner all --h-scale 0.99 --no-path
{"K": 4, "checked_cells": 10984395, "cost": 24.085067749023438, "expansions": 21349, ..., "planner": "lba", "solved": 1, "status": "solved", ...}
{"K": 4, "checked_cells": 3988867, "cost": 24.085067749023438, "expansions": 21349, ..., "planner": "lba_strong", ...}
{"K": 4, "checked_cells": 190611, "cost": 24.085067749023438, "expansions": 87856, "finals_entries_scanned": 2407935, ..., "planner": "mesh", ...}
(about 12 s wall for the three planners)
$ ... run4d.py ... > out.jsonl; .venv/bin/python "tools/Search Visualization/path_check4d.py" out.jsonl
checked 3 paths, invalid 0
```
One JSON line per planner: status (solved / no_path / timeout), solved, cost (float32 g, like C++), cost_f64, path_prims, path
(primitive ID with from/to states (i, j, theta, v) and cost), and the counters of DESIGN.md 6.2 / 6.3 (expansions, checked_cells,
generated_nodes, peak_open_size, closed_count[_initial/_noninitial], heuristic_calls_initial/_noninitial, finals_entries_scanned,
finals_entries_invalid, direct_jumps, direct_jump_cells_checked, plus extra prune_/jump_finals_scanned, pruned_successors).
Without --speeds: 2D mode (3-integer states, file must have no header). Bad file or argument: message on stderr, exit 2.
Flags: --weight w, --h-scale x, --time-limit S (wall seconds), --prim / --mesh (default data/speed_K{K}_*).

#### K = 1 equivalence (results/phase3_k1_equivalence_summary.txt, .csv, raw log results/phase3_k1_equivalence_run.log)
```
$ .venv/bin/python scripts/phase3_k1_equivalence.py      (stopped early on a time budget, 79 of 80 rows complete)
lba vs C++ LBA*: rows 79, solved equal 79, cost equal (6 digits) 79, expansions equal 79, checked cells equal 79, path equal 79, 2D mode identical 55 of 55 run
  upstream Python (Py_LBA, w = 1): rows 22, solved and cost (rel 1e-5) equal 22
lba_strong vs C++ LBA*: rows 79, ... expansions equal 79, checked cells <= LBA* 79, path equal 79
mesh vs C++ MeshA*: rows 79, solved equal 79, cost equal (6 digits) 79, expansions equal 79, checked cells equal 79, path equal 79, 2D mode identical 55 of 55 run
  upstream Python (Py_Mesh, w = 1): rows 22, solved and cost (rel 1e-5) equal 22
```
Instances: the rows of results/baseline_2d.csv (Phase 0, seed 8700), w = 1 and 2, with --speeds 1, start speed 1, goal speed any.
Limit, stated honestly: the full run took about 100 minutes and was stopped during its last row, ht_0_hightown 4179 at w = 2
(upstream unsolved, C++ LBA* 573922 expansions), so 79 of 80 rows are compared. The 2D-mode repeat (check B) ran only on rows with
C++ LBA* expansions <= 100000 (55 rows), and the upstream Python planners only at w = 1 on rows with <= 70000 (22 rows, they are slow).
The prototype reproduces the C++ counters exactly because it copies the libc++ heap moves and float32 rounding (DESIGN.md 13).
Largest row: AR0304SR 3438 (unsolved, C++ MeshA* 6809367 expansions), Python MeshA* 142 s.

#### Self-check, T7 style (results/phase3_selfcheck_summary.txt, .csv, instances in results/phase3_selfcheck_instances.csv)
```
$ .venv/bin/python scripts/phase3_selfcheck.py --workers 4 --per-kind 15       (seed 8710, 257 s wall)
K = 1: w = 1, h-scale 0.99: LBA* = LBA*-strong = MeshA* cost 24 / 24 solved; same solved flag 32 / 32; w > 1 bound 30 / 30; rings 2 / 2 unsolved; invalid paths 0
K = 2: equal 25 / 25; same flag 32 / 32; w > 1 bound 35 / 35; rings 2 / 2; invalid paths 0
K = 3: equal 25 / 25; same flag 32 / 32; w > 1 bound 45 / 45; rings 2 / 2; invalid paths 0
K = 4: equal 27 / 27; same flag 32 / 32; w > 1 bound 45 / 45; rings 2 / 2; invalid paths 0
```
Per K: 15 crops (64 x 64 of the 4 paper maps), 15 short paper instances (scen distance <= 30, upstream-solved only), 2 rings.
Bound checked: cost <= w C* (h-scale 0.99) and <= 1.00672 w C* (h-scale 1.0), C* = w = 1, h-scale 0.99 cost, tolerance 1e-5.
Finding: at h-scale 1.0 (the paper's h), 2 of 48 K = 1 runs are NOT optimal: Moscow_0_512, start 112 417 1 1, goal 123 402 6,
LBA* and MeshA* both 36.8924 against 36.8393 (Dijkstra and h-scale 0.99 agree), ratio 1.001443, inside the proved 1.00672
(results/phase3_hscale_case.txt). This is the 1.4 caveat seen on a real instance (DESIGN said "expected 0"). Both planners return
the same non-optimal cost, so RQ1 equality still held here; at K = 2, 3, 4 all h-scale 1.0 costs were equal to C*.
Weak spot: the walled-goal ring at K = 2 and K = 3 ended after 2 to 5 expansions (the start faces the map edge and no primitive fits),
so it tests little; K = 1 and K = 4 rings searched the whole region (LBA* 12681 / 47511, MeshA* 83552 / 316172 expansions).
A first self-check run that also drew upstream-unsolved paper instances did not finish in 30 minutes with 4 workers and was stopped
(FEEDBACK_LOG.md); the rerun above uses upstream-solved paper instances and a 120 s limit per run (0 timeouts).

#### Runtime per instance for sizing T7 (search time, s, w = 1, h-scale 0.99, crop + paper, 4 parallel workers; median / mean / max)
Rule (DESIGN.md 13 item 5): Python runtimes are never reported as results. This table is only for sizing test runs.
| K | LBA* | LBA*-strong | MeshA* |
|---|---|---|---|
| 1 | 0.029 / 0.185 / 2.112 | 0.030 / 0.172 / 1.782 | 0.028 / 0.193 / 2.385 |
| 2 | 0.123 / 0.739 / 6.708 | 0.104 / 0.613 / 5.508 | 0.066 / 0.585 / 7.269 |
| 3 | 0.735 / 2.507 / 17.084 | 0.608 / 2.031 / 13.597 | 0.422 / 1.612 / 11.648 |
| 4 | 1.817 / 3.286 / 19.469 | 1.320 / 2.644 / 16.106 | 1.011 / 1.847 / 11.466 |

For the 200-per-K T7: with the means above, three planners at one h-scale cost about 0.55 s (K = 1) to 7.8 s (K = 4) per
instance, so 200 K = 4 instances at h-scale 0.99 and 1.0 are roughly 200 x 2 x 7.8 s = 52 minutes on one process (about 13 minutes
with 4 workers). Unsolvable instances on full paper maps are the danger: they search the whole map (AR0304SR 3438 at K = 1 took
142 s for MeshA* alone and grows with K). Give the Python runs --time-limit and count timeouts, or use crops for unsolvable cases.

#### Reader contract (T19 cases, my own quick run through run4d.py, not the Tester's T19)
(a) K = 2 file without one `cost is:` line, (b) base file with one `goal speed:` line added, (c) K = 2 file with --speeds 3,
(d) header file without --speeds, (e) K = 2 mesh file without one initial configuration line, plus a 3-integer start with --speeds 2
and goal speed 3 with K = 2: all exit 2 with a message, for example
`error: ...: expected exactly 32 initial configuration lines (one per abstract heading 0..31, K = 2), found 31`.
All 14 real files (base, add, speed_K1..4, 7 sweeps) load without error.

#### Visualization
`.venv/bin/python scripts/phase3_visualize.py` -> images/phase3/search_K1_K4.png (numbers in images/phase3/search_K1_K4.txt):
upstream demo instance (Berlin_2_256 crop), K = 1 cost 61.259 and K = 4 cost 35.980 for both planners; the K = 4 path speeds up
1, 2, 3, 4 and stays at 4; LBA* checks 3414552 cells against MeshA* 62350 at K = 4.

#### Tests and em dash check
```
$ /usr/bin/python3 -m unittest discover -s tests
Ran 61 tests in 21.540s
OK
$ grep -rn $'\xe2\x80\x94' docs/ results/ scripts/ tools/ CLAUDE.md
(no output)
```

#### For the Tester: please attack
1. The libc++ heap copy (search4d_core.LibcxxHeap) and the float32 order: they are why counters match C++; T7b can now compare
   expansions (DESIGN.md 13). Phase 4 must use the same h_L order.
2. MeshA* details copied from C++: direct jump counts speed copies as separate endpoints; closing happens after successor generation;
   the start node is never pruned. A reading mistake here would still give equal costs but different counters in Phase 4.
3. Reader extra checks (DESIGN.md 13 item 3) and T19 against speed4d_io.py; also odd inputs: blocked start cell (accepted, like C++),
   start equal to goal, goal speed fixed and unreachable.
4. LBA*-strong grouping by id mod 1000 (it raises an error if two copies have different traces).
5. path_check4d.py on hand-broken paths (it is meant for T8).

#### Phase 3 closing step (review_4 answers), Student, 2026-11-06
```
$ .venv/bin/python scripts/phase3_k1_equivalence.py --run-limit 600 --budget 1800     (resume: only the 80th row ran, 156.7 s)
(instance, weight) pairs in the csv: 80 of 80
lba vs C++ LBA*: rows 80, timeouts 0, max time / limit 0.092; compared 80: solved equal 80, cost equal (6 digits) 80, expansions equal 80, checked cells equal 80, path equal 80, 2D mode identical 55 of 55 run
mesh vs C++ MeshA*: rows 80, timeouts 0, max time / limit 0.080; compared 80: ... all 80 equal
$ .venv/bin/python scripts/phase3_selfcheck.py --workers 4 --per-kind 15     (resume: all 128 instances already in the csv, csv unchanged)
K = 4: max search time / limit 0.162   (K = 1..3: 0.020, 0.062, 0.145)
$ .venv/bin/python scripts/phase3_profile.py      (results/phase3_profile.txt)
=== K = 4, mesh: ... total profiled time 4.275 s; heuristic (Py_Mesh4D.py:68) 61.7% of total
=== K = 4, lba: ... total profiled time 6.970 s; expand 82.2%, push 26.5%, pop_best 17.3%
$ /usr/bin/python3 "tools/Search Visualization/run4d.py" --map maps/AR0304SR.map --speeds 1 --start "340 151 3 1" --goal "350 152 15 0" --weight 0.5
error: --weight must be >= 1 (DESIGN.md 4.1 needs w >= 1) and --h-scale must be in [0, 1]      (exit 2)
```
The 80th row (ht_0_hightown 4179, w = 2, upstream unsolved) finished inside its 600 s limit and matches C++ in every field,
so the K = 1 equivalence is now complete (80 of 80). "max time / limit" counts only rows run with a limit (the 79 older rows
ran without one, column time_limit_s = none). Both comparison scripts now have a per-run limit, a total budget, incremental
output and resume (a 0.3 s / 15 s test on a scratch file showed timeouts, the budget stop and resume working).
DESIGN.md: stale text fixed (7.5, 10.1 T7 and T7b, 1.4, 11), RQ1 reporting pre-registered (7.5), section 13 items 5 to 8
(Python runtimes rule, profile, w >= 1, proof contract mapping with the Python column), "Oral exam notes, Phase 3".
images/phase3/search_K1_K4.png regenerated with clearer magenta markers. Asked the Tester (FEEDBACK_LOG.md) to add the same
runtime hygiene to tests/run_t7.py and to keep slow tests behind a flag.
Phase 4 next: C++ port following DESIGN 6, 9, 13; fill the C++ column of the contract table; LazyLBA* in T7.


#### Demo tools: run4d.py --pretty and --plot (Student, 2026-11-06)
Two optional flags for the class demo. Without them run4d.py prints the same JSON as before (checked: byte-identical
output apart from search_time_s, with and without --no-path, against the previous version).
- `--pretty`: a readable report instead of JSON: header (map, K, start, goal, w, h-scale), one table column per planner
  (solved, cost, primitives, expansions, generated nodes, checked cells, peak OPEN, Python search time marked "not a result"),
  a verdict line (costs equal? checked cells LBA* / MeshA* and LBA*-strong / MeshA*) and the path step by step
  (at most 30 lines). Standard library only, works with /usr/bin/python3.
- `--plot FILE.png`: map crop around start, goal and paths, one panel per planner, path coloured by speed level,
  explored cells grey, MeshA* initial cells magenta, cost and checked cells in each title. Needs matplotlib
  (.venv/bin/python); without it the CLI prints a clear error and exits with code 2 before searching. The drawing code is
  draw_search() in scripts/phase3_visualize.py (factored out; images/phase3/search_K1_K4.png regenerates byte-identical).
```
$ .venv/bin/python "tools/Search Visualization/run4d.py" --map maps/Moscow_0_512.map --speeds 4 --start "112 417 1 1" \
    --goal "123 402 6 0" --planner all --h-scale 0.99 --time-limit 60 --pretty --plot images/demo/moscow_K4.png
Verdict: all costs are equal; checked cells LBA* / MeshA* = 84.21x; checked cells LBA*-strong / MeshA* = 33.83x.
```
This is one demo instance from the Python prototype, not an RQ result. Test suite after the change: 104 tests, OK (1 skipped).


### Phase 4: C++ port (Student, 2026-11-06 to 2026-11-07)

What was built: a 4D mode of ./mesh_astar, reached only with `--speeds K`. All 4D code is in the new files
include/KC_speed4d.hpp and src/KC_speed4d.cpp (a port of the Phase 3 prototype: same readers and contract checks, same
float32 order, std::priority_queue with the upstream comparator, so the same libc++ tie-breaking). Upstream files changed:
src/KC_testing.cpp (new flags, dispatch, 2D reader-contract check) and the Makefile (one object). The 2D search code is
not touched. Flags: --speeds K, --planner {lba, lba_strong, lazylba, mesh, all}, --weight (w < 1 refused in 4D mode),
--h-scale, --time-limit (CPU s per planner, status "timeout"), --stats-out (one JSON line per planner with every counter
of DESIGN 6.2 and 6.3), --profile-heuristic (heuristic_time_s), goal speed 0 = any. Closed bitset sized H x W x layers;
configurations, prim IDs (< 12000) and map size come from the files. Deviations from DESIGN: DESIGN 13 item 9.
Proof contract table with Python and C++ file:line: DESIGN 13 item 8. Code map: RECON.md section 9.

#### Build (results/phase4_build.log)
```
$ make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"
g++   -Wall -Werror -Wextra -O3 -flto -Wno-unused-function  -I include -c  src/KC_speed4d.cpp -o obj/KC_speed4d.o
g++   -Wall -Werror -Wextra -O3 -flto -Wno-unused-function  -I include -o mesh_astar obj/KC_heap.o ... obj/KC_speed4d.o
exit code: 0          (no warnings with -Wall -Werror -Wextra)
```

#### T1: 2D mode against Phase 0, and 2D timing (results/phase4_2d_regression_summary.txt)
```
$ /usr/bin/python3 scripts/phase4_2d_regression.py --repeats 3 --budget 3600
pairs done: 82 of 82 (each pair = 3 planner rows)
result files identical to Phase 0 (all lines except the time lines): 246 of 246 planner rows
processes with a non-zero exit code: 0
  LazyLBA*  n = 51  new / ref: median 0.9975 (IQR 0.9712 to 1.0126, min 0.8571, max 1.1361)
  LBA*      n = 47  new / ref: median 1.0126 (IQR 0.9906 to 1.0234, min 0.8976, max 1.3843)
  MeshA*    n = 47  new / ref: median 1.0069 (IQR 0.9838 to 1.0518, min 0.8822, max 1.2703)
  noise: (max - min) / median of the reference repeats, median over rows 0.0865, max 0.6103
```
82 pairs = the 80 baseline (instance, weight) pairs plus the README example at w = 1 and w = 8. "ref" is the unchanged
upstream code (git commit 12574ff) built with the same command; new and ref ran alternately, one process at a time,
3 times each per pair (README pairs once). The median ratio per planner is between 0.9975 and 1.0126, inside the
run-to-run noise of the reference binary itself (median spread 8.65%), so 2D timing is unchanged within noise. (The
"sum new / sum ref" line in the summary file is dominated by the two single-run README pairs and is not used.)
2D peak memory is unchanged by design (the upstream 324 MB bitset is kept in 2D mode, DESIGN 13 item 9).

#### T2: --speeds 1 equals 2D (results/phase4_k1_equivalence_summary.txt)
```
$ /usr/bin/python3 scripts/phase4_k1_equivalence.py --workers 4 --time-limit 120 --budget 3600
variant a = data/base_* files, variant b = data/speed_K1_* files (byte-identical to a: True)
(pair, variant) runs done: 164 of 164
  variant a lazylba     82 of  82 rows: all lines equal to 2D
  variant a lba         82 of  82 rows: all lines equal to 2D
  variant a mesh        82 of  82 rows: all lines equal to 2D
  variant a lba_strong  82 of  82 rows: equal to 2D LBA* (checked cells <=)
  (variant b: the same four lines, 82 of 82 each)
timeouts: 0; max search time / limit = 0.1597
LBA*-strong checked cells / LBA* checked cells, summed over variant a rows: 0.5754
```
Compared text: Solved, Expansions, Collision Checks, Path Cost, Path Length, AOL and the primitive sequence. The 4D code
is a separate implementation, so this also checks the port against the upstream planners.

#### Reader contract and CLI errors (results/phase4_reader_reject.txt)
```
$ /usr/bin/python3 scripts/phase4_reader_reject.py
24 of 24 cases give the expected exit code
```
The 5 T19 cases (a) to (e) and their variants exit 2 in the C++ loader, in 4D and (for b and d) in 2D mode; also
--weight 0.5, --h-scale 2, 3-integer states in 4D, speed out of range, goal outside the map, bad planner, --speeds 5,
4D-only flags in 2D mode (all exit 2); one valid 4D and one valid 2D run (exit 0).
Small checks (results/phase4_misc_checks.txt): --time-limit 0.05 on the README task at K = 4 gives status timeout,
solved 0, cost -1, exit 0 for all four planners (T12); two identical K = 3 runs give identical counters (T10);
bitset_bytes = H x W x L / 8 exactly, 332,660,736 bytes for MeshA* on Labyrinth at K = 4 (3384 layers) and 6,291,456
for LBA* (64 layers) (T13).

#### T7b: C++ against the Python prototype, and long paper instances (results/phase4_t7b_summary.txt)
```
$ /usr/bin/python3 scripts/phase4_t7b.py --part tester --workers 4 --time-limit 60 --budget 3600
  w = 1.0, x = 0.99, K = 1..4:  696 of 696 planner rows equal in every compared field (each K)
  w = 1.0 / 2.0 at x = 1.0, and w = 1.1 / 2.0 / 5.0 at x = 0.99, K = 1..4:  120 of 120 each
  C++ cost against the Tester's Dijkstra (w = 1, x = 0.99, rel 1e-5): 336 of 336 planner rows agree
  C++ LazyLBA* solved flag and cost equal to C++ LBA* (rel 1e-5): 1728 of 1728 instances
  C++ timeouts: 0; max C++ search time / limit = 0.0335 (limit 60 s CPU)
$ /usr/bin/python3 scripts/phase4_t7b.py --part fresh --workers 2 --time-limit 60 --py-limit 300 --budget 7200
  set t7   K = 1..4: 48 planner rows each, 48 compared, 48 equal in everything; Python timeouts 0
  set long K = 1: 12 rows, 9 compared, 9 equal; Python timeouts 3
  set long K = 2: 12 rows, 6 compared, 6 equal; Python timeouts 6
  set long K = 3: 12 rows, 3 compared, 3 equal; Python timeouts 9
  set long K = 4: 12 rows, 3 compared, 3 equal; Python timeouts 9
$ /usr/bin/python3 scripts/phase4_t7b.py --part long --workers 5 --time-limit 600 --budget 14400   (resumed twice, see below)
$ /usr/bin/python3 scripts/phase4_t7b.py --part long_retry --workers 4 --time-limit 1800 --budget 7200
  Part 3b (retry): the 8 planner runs of part 3 that hit the limit were run once more with a CPU limit of 1800 s:
  8 solved, 0 timeouts again; max search time / retry limit = 0.1173
  K = 1, 2, 3, 4, all maps: instances 80, same solved flag 80, solved 80, all three costs equal 80 (each K)
  cost(K) <= cost(K - 1) (LBA* cost, both solved): 240 of 240 pairs hold
  first pass (limit 600 s): timeouts or kills 8 of 960 planner runs, max search time / limit = 1.0001
  after the retry: timeouts or kills 0 of 960 planner runs
  K = 4, LBA* solved runs: median 1375141 expansions (max 11569909), median 156 primitives per path (max 330)
```
What this shows:
- Part 1: on every planner row of the Tester's Phase 3 T7 CSV (5184 rows: 232 instances per K at w = 1, h-scale 0.99,
  plus the 40-instance subset at five other settings) the C++ binary gives exactly the prototype's status, float32
  cost, number of primitives, expansions, checked cells, generated nodes, heuristic calls, Finals entries scanned and
  invalid, direct jumps and closed counts. So the port keeps the float32 order and the libc++ tie-breaking.
- Part 2: 64 T7 instances and 16 long ones run fresh in both languages; every field is compared, also peak OPEN size,
  the primitive sequence and the extra Finals counters: 213 of 213 compared planner rows equal. 27 Python planner runs
  hit the 300 s wall limit on long instances and are not compared (9 of them also hit the 60 s C++ limit of this part).
  Python is not an independent oracle (it copies the C++ rules, review_4); the independent checks are the Tester's
  Dijkstra (Part 1) and the three-planner agreement on long instances (Part 3).
- Part 3 (review_4 change 4): 20 long paper instances per map and K (top bucket quartile of the DESIGN 7.2 draw,
  results/phase4_t7b_long_instances.csv; up to 341 primitives per path, up to 11.6 million LBA* expansions). At w = 1,
  h-scale 0.99, LBA*, LBA*-strong and MeshA* agree on the solved flag and the cost (1e-5) on all 320 (instance, K)
  pairs, after the retry. The largest search time of any solved first-pass run was 565.2 s (0.94 of the 600 s limit).
- Process notes (rule 9): the long part was restarted once with more workers (resume kept 478 finished rows; the 3
  runs in flight were rerun), and the Mac slept during the run, so its budget clock passed 14400 s and 3 tasks were left;
  a resume finished them. The 8 first-pass timeouts were all LBA* or LBA*-strong on Labyrinth at K = 4, during the
  time when 5 C++ workers and 2 Python workers shared the 5 performance and 6 efficiency cores; the same 8 runs took
  134.6 s to 211.2 s of CPU in the retry with 4 workers. (Rewritten in the Phase 5 prep, review_5: the cause is a
  hypothesis, not a fact.) Hypothesis (a): some runs sat on efficiency cores while more runs than performance cores
  were active. Hypothesis (b): memory pressure. Tests (Phase 5 prep, results/phase5prep_load_test_summary.txt): on
  efficiency cores (`taskpolicy -c background`) the same LBA* run used 5.3 times more CPU time, MeshA* 6.6 times, so
  (a) has the right size; the longest of the 8 runs alone needs 160.7 s CPU and 1435 MiB peak RSS with 0 major page
  faults, so 5 C++ runs fit easily in 36 GB and (b) is unlikely from the C++ runs (the Python workers' memory was
  not measured). The calibration also shows that even 4 workers on an idle machine make every planner about 1.45
  times slower in CPU time. Neither cause can be proven for the Phase 4 run itself. Consequence: Phase 5 times and
  timeout rates come from a 1-worker timing pass (DESIGN 7.8, 7.9).
Timing in this section is only for the limits; no RQ2 timing claim is made from these parallel runs.

Open for the Tester at this gate: re-check the 7 contract rows (DESIGN 13 item 8) on the C++ code; T19 against the C++
loader with the Tester's own files; T1 and T2 with the Tester's own runner; the Dijkstra run on all 120 short paper
instances per K (review_4 change 4, Tester part).
(Superseded: the Tester has since updated these tests; see the Phase 4 Tester recheck line in the Gate log, 131 tests OK.) Test suite after Phase 4 (`/usr/bin/python3 -m unittest discover -s tests`): Ran 104 tests in 135.866s, FAILED
(failures=2). Both are expected at this point and belong to the Tester: test_phase2_primitives
T2_KOneIdentity.test_upstream_files_unchanged ("upstream files changed": src/KC_testing.cpp and the Makefile changed
on purpose, two files added) and test_phase3_prototype T7bPythonVsCpp.test_python_vs_cpp_4d (a placeholder that fails
"C++ 4D exists now; implement the comparison"). All other 102 tests pass.

#### Phase 4 follow-up: B-011 and B-012 fixed (Student, 2026-11-07)
B-011: in 4D mode an unknown option, an option without its value, or a leftover argument now stops the run with exit 2
before any file is opened (src/KC_testing.cpp main()). 2D mode is unchanged (getopt warns and goes on, as upstream).
B-012: --weight and --h-scale must be finite after the cast to float, --time-limit must be finite (exit 2 otherwise),
and the stats JSON writes null for any non-finite number (src/KC_speed4d.cpp). Details: FEEDBACK_LOG.md.
```
$ make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"      (results/phase4_build.log)
exit code: 0          (no warnings)
$ /usr/bin/python3 scripts/phase4_reader_reject.py                          (results/phase4_reader_reject.txt)
OK   B-011 typo --timelimit                     rc 2 [2]
OK   B-011 typo --hscale                        rc 2 [2]
OK   B-011 unknown --bogus                      rc 2 [2]
OK   B-011 leftover argument                    rc 2 [2]  error: 4D mode stops on unknown options or extra arguments: extra argument(s) 'extra'
OK   B-011 option without argument              rc 2 [2]
OK   B-012 --weight 1e40                        rc 2 [2]  error: --weight 1e40 is too large for a float (not finite after the cast)
OK   B-012 --weight inf / nan, --time-limit 1e400   rc 2 [2] each
OK   2D unknown option (upstream: warn, go on)  rc 0 [0]
OK   B-012 stats JSON                           strict JSON parse (no inf or nan) of a valid 4-planner stats file: True
35 of 35 cases give the expected result     (every refused 4D case also checked: no stats file written)
$ /usr/bin/python3 scripts/phase4_2d_regression.py --repeats 1 --budget 400 --out results/phase4_2d_regression_recheck.csv ...
result files identical to Phase 0 (all lines except the time lines): 246 of 246 planner rows
$ /usr/bin/python3 -m unittest discover -s tests
Ran 128 tests in 166.848s
OK
```
The 2D re-check covers all 82 pairs (not only a few rows); its times are not used (it ran next to the test suite).
The proof-contract line numbers in DESIGN 13 item 8 are unchanged (the edits in src/KC_speed4d.cpp are below them).

### Phase 5 prep: review_5 changes 1 to 4 (Student, 2026-11-07 to 2026-11-08)
No Phase 5 experiment was run. Rules written before the runs: DESIGN 7.8 (P1 to P5, and P6 added after calibration
repeats 1 and 2, before the pilot). Results and the recommended protocol: DESIGN 7.9. Script: scripts/phase5prep.py
(parts calib, anchor, load, hcheck, pilot, summary; per-run CPU limit, wall-clock kill, --budget, one CSV row per
run, resume). Timing parts ran under `caffeinate -i` on AC power with nothing else of mine running.

#### C++ changes (src/KC_speed4d.cpp, include/KC_speed4d.hpp, src/KC_testing.cpp; 4D mode only)
- Every stats line: user_time_s, sys_time_s, peak_rss_bytes, invol_ctx_switches, vol_ctx_switches, minor_faults,
  major_faults (getrusage over the search), setup_time_s, load_time_s, mem_estimate_end_bytes, mem_limit_mb, error.
- --mem-limit-mb M: status "memout" when the deterministic search-memory estimate passes M MiB.
- --profile-heuristic: also prune_finals_time_s and jump_finals_time_s, timer pair counts, timer_empty_pair_ns,
  timer_pair_cost_ns, *_corr_s and wall_time_corr_s; one clock (steady_clock).
- Any planner exception that is not a reader error (the LBA*-strong copy limit, bad_alloc) gives status "error", a
  stats line and exit code 3 (was: abort with no stats line). Test hook S4D_TEST_MAX_COPIES (read once):
```
$ S4D_TEST_MAX_COPIES=1 ./mesh_astar --mode single --speeds 4 --map maps/AR0304SR.map --start "402 292 0 1" --goal "93 333 15 0" --planner all --h-scale 0.99 --time-limit 60 --mem-limit-mb 50 --stats-out b.jsonl --out-prefix -
Running LazyLBA*... Done. Status: memout, Solved: 0, Time: 0.404869s
Running LBA*... Done. Status: memout, Solved: 0, Time: 0.420556s
Running LBA*-strong...error in LBA*-strong: LBA*-strong: more than 1 copies of one geometry
 Done. Status: error, Solved: 0, Time: 0s
Running MeshA*... Done. Status: memout, Solved: 0, Time: 0.000362s
rc=3          (4 stats lines written: memout, memout, error, memout)
```
- The proof-contract line numbers in DESIGN 13 item 8 are updated (code unchanged, only moved; the prune and jump
  Finals loops are now the functions prune_scan and jump_scan).

#### 2D mode, K = 1 equivalence, tests (results/phase5prep_regression_run.log)
```
$ make clean && make mesh_astar OPT1="-O3 -flto -Wno-unused-function"     exit 0, no warnings
$ /usr/bin/python3 scripts/phase4_2d_regression.py --repeats 1 --out results/phase5prep_2d_regression.csv ...
result files identical to Phase 0 (all lines except the time lines): 246 of 246 planner rows
$ /usr/bin/python3 scripts/phase4_k1_equivalence.py --workers 4 --time-limit 120 --budget 3600 --out results/phase5prep_k1_equivalence.csv ...
  variant a lazylba / lba / mesh   82 of 82 rows each: all lines equal to 2D   (variant b the same)
  variant a lba_strong  82 of  82 rows: equal to 2D LBA* (checked cells <=)
$ /usr/bin/python3 -m unittest discover -s tests
Ran 131 tests in 176.891s
OK                                   (includes T7b, C++ against Python counters, tests/test_phase4_cpp.py)
```

#### Change 1: timing calibration (results/phase5_timing_calibration_summary.txt, _calibration.csv)
```
$ caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part calib --budget 5400      (then resumed once, budget stop)
planner runs (instance, K, planner): 320; rows: 1920 (expected 1920)
  LazyLBA*    n = 69  B / A median 1.4275 ...; wall / CPU median A 1.0000, B 1.0001
  LBA*        n = 70  B / A median 1.4515 ...
  LBA*-strong n = 71  B / A median 1.4490 ...
  MeshA*      n = 75  B / A median 1.4525 ...
  MeshA* / LBA*        n = 69  median r_B / r_A 0.9431 (IQR 0.8321 to 1.1781), bootstrap 95% CI 0.8825 to 1.0523
      K = 1: n = 37  median 0.8675
      K = 4: n = 32  median 1.1555
  MeshA* / LBA*-strong n = 70  median r_B / r_A 0.9359
  MeshA* / LBA*, LBA*-strong 0.9359 -> rule FIRES: timing pass with 1 worker
```
A = 1 worker, B = 4 workers, 3 repeats each in the order A B A B A B, planners back to back. With 4 workers every
planner needs about 1.45 times more CPU time, and the MeshA* / LBA* ratio moves in opposite directions at K = 1 and
K = 4, so parallel timing would bend the RQ2 trend. wall / CPU stays 1.00, so the wall / CPU flag cannot detect this
load; only the worker count protects against it. Run notes: the first start was stopped and its 28 rows deleted
because an OS storage scan (TrashStorageExtension, StorageManagementService, Spotlight) was using about 6 cores; the
run started again when the 1-minute load average was below 2.5. Chrome briefly used one core during repeat 1.

#### The 8 Phase 4 timeouts: hypothesis tests (results/phase5prep_load_test_summary.txt)
```
$ caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part load
ar_lba_k4   AR0304SR lba   alone           CPU    3.857 s  wall/CPU 1.000  expansions per CPU s   139627  peak RSS 470.0 MiB
ar_lba_k4   AR0304SR lba   background_qos  CPU   20.537 s  wall/CPU 1.985  expansions per CPU s    26225
ar_mesh_k4  AR0304SR mesh  alone           CPU    0.982 s                  expansions per CPU s  3253502  peak RSS 213.0 MiB
ar_mesh_k4  AR0304SR mesh  background_qos  CPU    6.509 s  wall/CPU 1.005  expansions per CPU s   490720
long_retry  Labyrinth lba  alone           CPU  160.681 s  wall 2871.205 s expansions 11569909  peak RSS 1435.2 MiB  major faults 0
```
On efficiency cores (`taskpolicy -c background`) the same runs need 5.3 (LBA*) and 6.6 (MeshA*) times more CPU time,
so the efficiency-core hypothesis has the right size. The longest of the 8 runs alone needs 1435 MiB and has no major
faults, so 5 C++ runs fit easily in 36 GB (memory pressure unlikely from C++; Python memory not measured). The
long run's wall time is not valid: the Mac went to sleep at 22:36:49 (pmset log, "Maintenance Sleep", not blocked by
`caffeinate -i`); its CPU time is still valid. Later runs used `caffeinate -s -i` (no system sleep on AC). The STATUS
Phase 4 text now states the cause as a hypothesis.

#### Change 2: K = 1 anchor (results/phase5prep_k1_anchor_summary.txt, results/phase5prep_k1_profile_summary.txt)
```
$ caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part anchor
pairs with all 3 + 3 runs: 82; new rows with the same expansions and checked cells as ref: 738 of 738
  LazyLBA*  n = 46  new / ref median 0.8199, bootstrap 95% CI 0.7976 to 0.8345; ref noise median 0.0135
  LBA*      n = 44  new / ref median 0.8493, bootstrap 95% CI 0.8426 to 0.8597; ref noise median 0.0229
  MeshA*    n = 41  new / ref median 0.7017, bootstrap 95% CI 0.6978 to 0.7057; ref noise median 0.0214
q = (MeshA* / LBA* in new) / (same in ref): n = 41, median 0.8236, bootstrap 95% CI 0.8129 to 0.8344 -> anchors DIFFER (rule P3)
```
Under equal load the 4D code is faster than upstream for all planners, and the 4D K = 1 MeshA* / LBA* ratio is 0.82
of the upstream one (review_5's "4D LBA* 1.3 times slower" came from files timed under different load). Profile
(`sample`, readme w = 1 and AR0304SR 3438 w = 1): the heap pop is the largest cost in both codes (4D LBA*: 5166 of
6011 samples on readme w = 1); upstream also has out-of-line was_expanded, index_in_closed, ControlSet::cost and
heuristic calls on the fixed 324 MB bitset. The difference is not removed (it would mean slowing the 4D code or
editing upstream); DESIGN 7.7 now says RQ2 compares K inside the 4D code and the report shows the anchor.

#### Change 3: heuristic and Finals timers (results/phase5prep_heuristic_timer_summary.txt)
```
$ S4D_PROF_BIN=<scratch build with -DS4D_PROFILE_NOINLINE -g> caffeinate -i /usr/bin/python3 scripts/phase5prep.py --part hcheck --cases ...
case Moscow_0_512_t4262: normal plain median 12.1964 s; profiled 13.5073 s; empty pair 13.27 ns, pair cost 32.36 ns
      heuristic()  pairs 25856134  raw 1.5251 s  corrected 1.1819 s;  all three corrected share 0.1585
  noinline, sampled: 9626 samples; heuristic 0.1487, prune_scan 0.0488, jump_scan 0.0780, all three 0.2755; pop_best 0.6473
case ar_review5: normal plain median 0.8438 s; all three corrected share 0.3559; sampled all three 0.4427; pop_best 0.4122
case ht_0_hightown_t3556: normal plain median 2.6554 s; all three corrected share 0.3305; sampled all three 0.4145; pop_best 0.4883
```
The corrected timer share is 0.07 to 0.12 below the sampler share, so it is a rough, low estimate. The heap, not
the Finals scan, is the largest MeshA* cost at K = 4 on these 3 instances. Counters stay the main RQ2 evidence.

#### Change 4: pilot (results/phase5prep_pilot_summary.txt, results/phase5prep_pilot_breakdown.txt)
```
$ caffeinate -s -i /usr/bin/python3 scripts/phase5prep.py --part pilot --workers 4 --limit 260 --mem-mb 6144 --budget 5400
batch: finished 480, left 0, 2651 s
planner runs: 1920 (expected 1920); statuses: solved 1920
Labyrinth       4  1.0 LazyLBA*     10    0.50   0.00     44.153   151.607   1391.7 MiB      (to@60, to@180, median, max est s)
Labyrinth       4  1.0 LBA*         10    0.30   0.00     34.841   117.798   1309.4 MiB
Labyrinth       4  1.0 MeshA*       10    0.00   0.00      9.620    34.945   1136.3 MiB
cells with more than 10% timeouts: at 60 s 6, at 180 s 0 (of 192 cells)     (all 6: Labyrinth, K = 3 and 4, w = 1, lattice planners)
largest peak RSS of any pilot run: 1753.7 MiB; 4 workers x this = 6.85 GiB (budget 24 GiB)
  limit 180 s: counter pass N = 100 per map: 6.4 h  (fits 8 h)      (N = 200: 12.8 h)
  limit 180 s: timing pass n = 13 per stratum ( 52 per map): 27.7 h  (n = 50: 106.6 h)
  timing pass, n = 13 per stratum, 3 repeat(s): without LazyLBA* 17.6 h;  2 repeat(s): without LazyLBA* 11.8 h
```
The pilot ran with 4 workers (rule P6) and every time is divided by the calibration factor of its planner, so the
1-worker timeout rates and the projection are estimates. Recommendation (DESIGN 7.9, needs approval): limit 180 s;
counter pass N = 100 per map at 4 workers (about 6.4 h); timing pass 1 worker on 13 per stratum (52 per map),
3 repeats for LBA*, LBA*-strong and MeshA* and 1 for LazyLBA* (about 21 h), so about 27.4 h, with the budget raised
to 30 h (option A), or 2 repeats inside 24 h (option B, about 21.6 h).

Wall time of the runs: about 3 h 50 min (results/phase5prep_regression_run.log starts 20:31:52, results/phase5prep_pilot_run.log
ends 00:22:05), most of it the calibration (20:43:48 to about 22:35) and the pilot (2651 s).

Open (updated 2026-12-01): the budget decision was made (14 h, 2026-11-09) and B-011 and B-012 were closed by the Tester on
2026-11-07, so they are no longer open (B-013). The Tester may want new tests for status error / memout, --mem-limit-mb
and the new stats fields; review_5 change 5 is for the Phase 5 gate.

#### Phase 5 prep follow-up: review_5b blockers (Student, 2026-11-08; documents and scripts only, no new search run)
- Blocker 1: DESIGN 7.7 "RQ2 endpoint": the RQ2 decision is the Page test on time from the 1-worker timing pass
  (LBA* and LBA*-strong, Holm over 24, plus a permutation p-value, 100000 draws, seed 8701); the counter tests are
  mechanism evidence, reported in full; how a time / checked-cells disagreement is read is written down; DESIGN says
  the Professor had seen the pilot. (The earlier line in this STATUS, "Counters stay the main RQ2 evidence", is
  about the narrower Finals question only.)
- Blocker 2: full budget of every planned run (results/phase5prep_budget_summary.txt):
```
$ /usr/bin/python3 scripts/phase5prep_budget.py
third-repeat rate (1 worker, runs >= 20 ms, repeats 1 and 2 differ by > 5% of their mean): 44 of 292 = 0.1507
  1 main grid, counter pass (N = 100 per map, 4 workers, cap 360 s)    6.41 h
  2 RQ1 h-scale 0.99, w = 1, 3 planners (counter pass)                 2.71 h
  3a sweeps A and B, 4 sets, w = 1, 2 (counter pass)                   1.47 h
  3b Control C, w = 1, 2 (counter pass)                                0.37 h
  4 extra correctness set, 20 per map, K = 2..4 (counter pass)         0.82 h
  option A: timing 3 repeats (LazyLBA* 1), profiled sample 5 per stratum: ... = 33.80 h
  option B: timing 2 repeats (LazyLBA* 1), profiled sample 5 per stratum: ... = 27.92 h
  option C: timing 2 repeats + adaptive third (rate 0.1507), LazyLBA* 1, profiled sample 3 per stratum: timing 16.00 h + profiled 0.61 h + other parts 11.78 h = 28.40 h
```
  The RQ1, sweep and correctness runs use pilot times as proxies (stated in the script); load-average reruns are not
  in the number. Order of cuts above 30 h is in DESIGN 7.9.
- Blocker 3: counter-pass cap 2 L = 360 s, and a counter-pass timeout is run again alone with limit L; the wrong
  1.5 L sentence in rule P6 is corrected (it holds only at the median factor; calibration maximum 1.84). Timing runs
  that start at a 1-minute load average above 1.5 are run again; the load average is recorded in every timing row
  (scripts/phase5prep.py load_guarded_run, for the Phase 5 runner).
- Quick fixes: results/phase5prep_k1_profile_summary.txt now sums both call-graph root lines of the main thread
  (readme_w1_ref: 21099 samples, not 203) and says the ref-profile explanation is a hypothesis; the timer share is
  called a lower bound with the sampler share next to it (DESIGN 7.9); oral answer Q5 rewritten.

#### Phase 5 protocol for the user's 14 h budget (Student, 2026-11-09; no Phase 5 run started)
The user chose about 14 h of machine time (hard cap 15 h). DESIGN 7.9 now has the 14 h protocol (option C stays as
the full protocol for reference). New runner scripts/phase5_run.py (day counter pass, night timing chunks, --max-hours,
STOP file, resume, load-average guard) and docs/PHASE5_RUNBOOK.md for the user.
```
$ /usr/bin/python3 scripts/phase5prep_budget.py        (results/phase5prep_budget_summary.txt, old option numbers kept)
  day (user at work, laptop in use): D1 2.05 h, D2 1.48 h, D3 1.09 h, D4 0.72 h, D5 0.41 h, sum 5.75 h
  night (unattended, idle machine): N1 timing 7.78 h, N2 profiled 0.41 h, N3 reserve 0.50 h, sum 8.69 h
  total: 14.44 h (day 5.75 h + night 8.69 h); target about 14 h, hard cap 15 h
$ /usr/bin/python3 scripts/phase5_run.py --pass day --dry-run      (counts only, no file written)
  progress D1: 0 of 3072, D2: 0 of 1536, D3: 0 of 960, D4: 0 of 960, D5: 0 of 240, N1: 0 of 9216, N2: 0 of 256 planner runs
```
nice check (results/phase5prep_nice_test.txt): counters and cost identical with `nice -n 19` in 12 of 12 runs, CPU
time in the normal range, so no move to the efficiency cores. A runner smoke test (one sweep job, one Control C job,
one correctness job, MeshA*, nothing saved) ran with status solved.

#### Runner fixes for B-015 to B-017 (Student, 2026-11-09; no Phase 5 run started, day pass unchanged)
Night-pass guard replaced (B-015): rerun a timing run if other processes used more than 1.0 core over the last >= 1 s
(ps snapshots, runner and children left out), up to 3 starts, 540 s guard budget per night session, flagged otherwise.
Third repeat on resume and an incomplete-job report (B-016); --out-dir, SIGTERM stops the child, N0 cap wording, no
pooling of prep rows (B-017). Details: DESIGN 7.9, FEEDBACK_LOG.
```
$ nice -n 10 /usr/bin/python3 -m unittest tests.test_phase5_runner
Ran 8 tests in 20.608s
FAILED (failures=1, unexpected successes=1)   (test_load_guard checks the replaced 1.5 rule; test_b016 now passes)
$ /usr/bin/python3 scripts/phase5prep_budget.py
    N4 quiet-machine guard: ps snapshots (10166 runs x 0.016 s) + rerun/wait cap 2 x 540 s  0.35 h
  total: 14.78 h (day 5.75 h + night 9.03 h); target about 14 h, hard cap 15 h
```
Both test results need the Tester (rewrite test_load_guard for the new rule, remove the B-016 expectedFailure line).

### Phase 5: runs and analysis (Student, 2026-11-30 to 2026-12-01)
14 h protocol of DESIGN 7.9, run with scripts/phase5_run.py as in docs/PHASE5_RUNBOOK.md. Day pass (D1 to D5, 2 workers,
nice 10) ended 2026-11-30 22:07; night pass 1 stopped at its 6.5 h cap at 2026-12-01 06:21; night pass 2 finished N1 and
N2 at 08:55 (all times local). Analysis: one script that reads only the three Phase 5 files (no pooling with any
phase5prep file); day-pass times are never used.
```
$ .venv/bin/python scripts/phase5_analyze.py
wrote results/phase5_summary.json, results/phase5_summary.md and 6 figures in images/phase5/
```
(results/phase5_summary.md has every table; the numbers below are copied from it.)
- Data: phase5_counter.csv 6768 rows (6716 solved, 52 no_path), phase5_timing.csv 9404 rows (all solved),
  phase5_profiled.csv 256 rows (all solved); 0 timeout, 0 error, 0 memout, 0 killed in all three; 0 N0 reruns. The
  no_path rows are real and agree across all planners (Sweep A omega x 0.75: 9 instances; correctness set: 4 cases).
  B-014: no error rows, so excluding them changes nothing (the script applies the rule anyway). N1: 4608 planner runs,
  188 third repeats, exactly the ones the 5% rule asks for; counters and costs identical across repeats in every run.
  load_flag = 1: 488 of 9404 N1 rows (5.2%; 329 planner runs have at least one flagged repeat, 143 have all repeats
  flagged), 11 of 256 N2 rows.
- RQ1: h-scale 0.99, w = 1: 0 of 320 (instance, K) pairs differ across LBA*, LBA*-strong and MeshA*, on 20 instances
  per map (largest relative difference 1.87e-15); correctness set 0 of 60 differ. h-scale 1.0, w = 1: largest
  cost / C* = 1.000158 (Moscow_0_512 test 4507, K = 2), inside the proved bound 1.00672.
- RQ2 (night pass N1, Page test on time, Holm over 24): H1 supported in 23 of 24 cells. Not supported:
  LBA*-strong, Moscow_0_512, w = 2: Page rejects after Holm (p 0.025) but the K = 4 median speedup (0.79) is not larger
  than at K = 1 (0.96), so "not shown at n = 32". w = 1 speedup K = 1 to K = 4 against LBA*: AR0304SR 1.43 to 3.74,
  ht_0_hightown 1.20 to 2.96, Moscow_0_512 1.48 to 3.38, Labyrinth 1.72 to 4.50; against LBA*-strong 1.39 to 3.45,
  1.18 to 2.79, 1.44 to 3.18, 1.68 to 4.29 (Page z 7.16 to 9.68). Without flagged repeats: 22 of 24 (LBA*,
  Moscow_0_512, w = 2 also becomes "not shown at n = 32": K = 1 speedup 1.059 against 0.981 at K = 4). Moscow w = 2
  and w = 5 runs are mostly short (median times 0.5 to 5.2 ms; 27 to 30 of 32 pairs short per K).
- b* (counters, w = 1): LBA* 1.1625, 1.1740, 1.1958, 1.1935 for K = 1..4; MeshA* (d = primitives) 1.1545, 1.1587,
  1.1767, 1.1718. Within instances b*_LBA* grows with K (Page z 17.95) and the gap b*_LBA* / b*_MeshA* grows with K
  (1.007 to 1.019, Page z 21.70), in the same direction as the time speedup.
- Mechanism (counter sample, 48 per map): generated_nodes MeshA* / LBA* falls with K (w = 1, Page z 11.50 to 12.00),
  checked_cells against LBA*-strong is flat or rises (z -6.55 to 1.50 over all w). Read as pre-registered in DESIGN 7.7: the K
  effect comes from fewer generated nodes (heap work), not from fewer collision checks. Finals entries scanned per
  MeshA* expansion about double from K = 1 to K = 4 (for example 9.6 to 21.6 on AR0304SR, w = 1).
- Sweeps (w = 1 only, 24 instances per map, secondary): the generated_nodes ratio falls as b grows in Sweep A (z 6.32,
  6.16) and Sweep B (z 6.93 on both maps). Control C: the weaker heuristic alone multiplies generated nodes by about 2.2
  to 2.6 for both planners but leaves the MeshA* / LBA* ratio almost unchanged (0.565 to 0.589 on AR0304SR, 0.700 to
  0.696 on ht_0_hightown, against 0.272 and 0.348 at K = 4). C* changes in almost every sweep instance (Sweep B: 24 of
  24 per map), so the "unchanged C*" subset is empty or 1 instance.
- N2 (timer shares, a lower bound): MeshA* heuristic + prune + jump share 0.269, 0.335, 0.351, 0.344 for K = 1..4
  (heuristic alone 0.119 to 0.209); LBA* at most 0.010. The rest (heap, successors, collision checks) is 0.65 to 0.73
  of MeshA* time.
- RQ3: search_memory_bytes MeshA* / LBA* median at w = 1: 0.583, 0.338, 0.289, 0.273 for K = 1..4 (Labyrinth K = 1:
  1.259, MeshA* uses more). Peak RSS check: Spearman 0.939 with search memory + bitset + tables; largest peak RSS
  3134.6 MiB (LBA*, K = 4). The MeshA* closed bitset is 105.8 MiB (512 x 512 maps) and 317.2 MiB (Labyrinth) at K = 4.
- Not done here: the anchor control with --planner all (review_5b, not a blocker); the Tester may want a recompute of
  the summary from the CSVs.

### Phase 6: improvement iterations (Student, 2026-12-01)

Full write-up: docs/ITERATIONS.md. Numbers: results/phase6_summary.md and .json (scripts/phase6_analyze.py), raw rows
results/phase6_interleaved.csv (decision run) and results/phase6_baseline.csv, phase6_r1_*.csv, phase6_r2_*.csv (earlier
sequential rounds, kept as evidence of machine drift). Figures: images/phase6/phase6_speedup_vs_K.png,
images/phase6/phase6_memory_counters_vs_K.png.

- Code: new 4D flag `--opt finals,corridor,paged` (src/KC_speed4d.cpp, include/KC_speed4d.hpp, src/KC_testing.cpp). Off by
  default and compiled as template switches, so the default search, its counters and its stats line are unchanged
  (interleaved check: median speedup of the new binary without --opt against the Phase 5 binary 0.986 to 1.019, all counters equal).
- Slice: 8 instances (2 per paper map), K = 1..4, w = 1, h-scale = 0.99, 4 interleaved repeats.
- Iter 1 finals (Finals grouped by end cell, sorted by cost): KEEP opt-in. K = 2..4 1.051 to 1.055x, K = 1 0.919x; heuristic Finals rows scanned 0.68 to 0.71x; search unchanged.
- Iter 2 corridor (upstream corridor skipping, skipped cells closed): KEEP opt-in. 1.028 to 1.065x over iter 1; expansions 0.82 to 0.93x.
- Iter 3 paged (paged CLOSED bitset): KEEP opt-in as the memory option. Time 0.968 to 0.997x of iter 2; median peak RSS 42 to 46% lower; Labyrinth K = 4 closed structure 317.2 MiB to 13.9 and 17.9 MiB.
- Cumulative (all three vs Phase 5 binary): K = 1 0.937x, K = 2 1.074x, K = 3 1.082x, K = 4 1.116x; MeshA* / LBA*-strong at K = 4 3.13x to 3.46x.
- RQ1: 0 cost_f64 differences against the baseline MeshA* and against LBA*-strong on all 32 runs of every configuration
  (corridor gives 20 other paths of equal cost and 2 float32 last-bit differences, explained in ITERATIONS.md).
- Tests: `/usr/bin/python3 -m unittest discover -s tests`: Ran 161 tests, OK (153 before Phase 6, results/phase6_tests_before.log,
  plus 8 new in tests/test_phase6_opt.py, a Student draft for the Tester to review; results/phase6_tests_after.log).
- Binaries: phase6_bins/mesh_astar_baseline (the Phase 5 binary, sha256 58651d00...ead891) and phase6_bins/mesh_astar_phase6
  (the Phase 6 build, same as ./mesh_astar). Both are only needed to rerun the interleaved benchmark.
- Not committed (CLAUDE.md rule 6).

### Phases 7 and 8: report, how-to-run guide and README (Student, 2026-12-01)

Documents only: no code, data, script or test changed, and no new search run. Every number in the report is copied from
results/phase5_summary.md and .json, docs/ITERATIONS.md (results/phase6_summary.md) and docs/DESIGN.md; the report's
appendix maps each section to its source files.

- docs/REPORT.md: the final report (abstract; introduction and the five contributions, framed against upstream MeshA*;
  AIMA framing; speed model, Phase 2 counts and the Finals-growth finding (9.2x Finals rows against 3.85x configurations);
  the Appendix D reduction and Theorem 4 in 4D; the 4.1 bounded-cost theorem and the h-scale 1.0 counterexample
  (ratio 1.001443); LBA*-strong; setup and protocol; Phase 5 RQ1, RQ2 (23 of 24, 22 of 24 without flagged repeats),
  b*, mechanism (counters, Sweeps A and B, Control C, N2) and RQ3; Phase 6; threats to validity; limitations; conclusion;
  references). Wording rules of review_5b.md followed: "not shown at n = 32" (never "no effect"); every time is from the
  night pass and day-pass times never appear; counters (day pass) and times (night pass) are in separate paragraphs and
  tables; LazyLBA* is counters only; the 14 h budget is listed as a pre-registered deviation (with P6 and the B-013
  timeline); reused 2D geometries are a named threat to validity; the load_flag = 1 sensitivity and the 1.0-core
  assumption are stated; --mem-limit-mb is described as a soft safety stop (B-014) and the 0 error and 0 timeout rows are
  stated. The Phase 6 times are labelled as their own interleaved benchmark (h-scale 0.99, loaded machine, ratios only).
- docs/REPORT.pdf: rendered from REPORT.md with pandoc 3.13 (`-f commonmark_x+implicit_figures`, docs/report.css, images
  embedded) and headless Google Chrome (US Letter). All 11 figures (images/phase2, phase3, phase5, phase6) are embedded.
- docs/HOW_TO_RUN.md: prerequisites, the Apple clang OPT1 build, 2D and 4D single runs (--speeds, --planner, --h-scale,
  --opt), the 161-test suite, regenerating control sets, mesh files and Phase 2 figures, the Phase 5 day and night passes
  and analysis, the Phase 6 interleaved benchmark and analysis, and the PDF build.
- README.md: replaced by a project-facing README (overview, headline Phase 5 and 6 results, quick start, repository
  structure, links to the docs, upstream attribution and citation, MIT license). The original upstream README is kept in
  docs/UPSTREAM_README.md with its 4 em dashes replaced by commas, colons or parentheses and image paths changed to
  ../images/ (nothing else changed). This fixes B-008; the Tester may close it.
- Em dash check (CLAUDE.md rule 2): `grep -rn $'\xe2\x80\x94' docs/ README.md CLAUDE.md` prints nothing.
- Not committed (CLAUDE.md rule 6).

