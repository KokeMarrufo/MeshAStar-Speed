"""
Phase 1: closed-bitset size estimate (arithmetic only, no search is run).
bytes = height * width * layers / 8 (one bit per (i, j, layer)), see src/KC_searching.cpp:174-177.
MeshA* layers = number of configurations (upper bound K * 880, from results/phase1_primitive_stats_step0.25.txt).
LBA* layers = 16 * K (one layer per abstract heading (theta, v)).
Run from project root: /usr/bin/python3 scripts/phase1_memory_estimate.py > results/phase1_memory_estimate.txt
"""
maps = {}
for m in ["AR0304SR", "ht_0_hightown", "Moscow_0_512", "Labyrinth"]:
    lines = open("maps/%s.map" % m).read().split("\n")
    h = int(lines[1].split()[1]); w = int(lines[2].split()[1])
    maps[m] = (h, w)
print("current code (any map, any planner): 1200 * 1200 * 1800 / 8 = %d bytes" % (1200 * 1200 * 1800 // 8))
print("current code with MAX_CONFIGS raised to 3520 (K = 4 bound): %d bytes" % (1200 * 1200 * 3520 // 8))
print("planned right-sized bitset, bytes (MeshA* uses the K * 880 upper bound):")
print("map            HxW        K  MeshA*_layers  MeshA*_bytes  LBA*_layers  LBA*_bytes")
for m, (h, w) in maps.items():
    for K in range(1, 5):
        lm, ll = 880 * K, 16 * K
        print("%-14s %4dx%-4d  %d  %13d  %12d  %11d  %10d" % (m, h, w, K, lm, (h * w * lm + 7) // 8, ll, (h * w * ll + 7) // 8))
