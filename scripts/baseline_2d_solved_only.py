# Phase 1 (B-004): solved-only summary of results/baseline_2d.csv. Run from project root:
#   /usr/bin/python3 scripts/baseline_2d_solved_only.py > results/baseline_2d_summary_solved_only.txt
import csv, statistics as s
R = list(csv.DictReader(open('results/baseline_2d.csv')))
print("source: results/baseline_2d.csv (Phase 0). Solved-only rows (solved == 1). Computed in Phase 1 for B-004.")
for w in ('1', '2'):
    for p in ('LBA*', 'LazyLBA*', 'MeshA*'):
        r = [x for x in R if x['weight'] == w and x['planner'] == p and x['solved'] == '1']
        t = [float(x['total_time_s']) for x in r]; e = [int(x['expansions']) for x in r]; c = [int(x['checked_cells']) for x in r]
        print('w=%s %-9s solved n=%d mean_time=%.4fs median_time=%.4fs mean_exp=%d mean_checked=%d' % (w, p, len(r), s.mean(t), s.median(t), s.mean(e), s.mean(c)))
    key = lambda x: (x['map'], x['test_index'])
    L = {key(x): float(x['total_time_s']) for x in R if x['weight'] == w and x['planner'] == 'LBA*' and x['solved'] == '1'}
    M = {key(x): float(x['total_time_s']) for x in R if x['weight'] == w and x['planner'] == 'MeshA*' and x['solved'] == '1'}
    q = [L[k] / M[k] for k in L if k in M]
    print('w=%s solved by both n=%d, median of per-instance LBA*/MeshA* time ratio %.2f' % (w, len(q), s.median(q)))
print("unsolved rows at w=1 (map test planner expansions):")
for x in R:
    if x['solved'] != '1' and x['weight'] == '1':
        print("  ", x['map'], x['test_index'], x['planner'], x['expansions'])
