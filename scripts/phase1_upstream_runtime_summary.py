"""
Phase 1: runtime summary of the upstream (paper) res/ files, per planner: n, solved, median, 90th percentile, max, sum of "time in working" (seconds, measured by the authors on AMD EPYC 7742).
Run from project root: /usr/bin/python3 scripts/phase1_upstream_runtime_summary.py res/{AR0304SR,ht_0_hightown,Moscow_0_512,Labyrinth}_base_mesh_info_base_control_set_w{1,2}_R0_A0.txt > results/phase1_upstream_runtime_summary.txt
"""
import sys, statistics as st
for f in sys.argv[1:]:
    t = {}; algo=None; solved={}
    for line in open(f):
        if line.startswith("Algorithm:"): algo=line.split(":",1)[1].strip()
        elif line.startswith("result"): s=int(line.split(":")[1].split()[0]); solved.setdefault(algo,[]).append(s)
        elif line.startswith("time in working"): t.setdefault(algo,[]).append(float(line.split(":")[1]))
    out=[]
    for a in ("LBA*","LazyLBA*","MeshA*"):
        x=sorted(t[a]); n=len(x)
        out.append("%s n=%d solved=%d med=%.3f p90=%.3f max=%.1f sum=%.0f" % (a,n,sum(solved[a]),x[n//2],x[int(n*0.9)],x[-1],sum(x)))
    print(f.split("/")[-1]); print("   "+"\n   ".join(out))
