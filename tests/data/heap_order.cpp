// Tester helper (Phase 3): pop order of std::priority_queue with the C++ planner's comparator
// (n1->f > n2->f, src/KC_searching.cpp:150) on the host C++ library (libc++ with Apple clang).
// Input on stdin: lines "p <id> <f>" (push, f read as float) or "o" (pop). Output: popped ids, one per line.
#include <cstdio>
#include <queue>
#include <vector>
struct N { int id; float f; };
struct Cmp { bool operator()(const N* a, const N* b) const { return a->f > b->f; } };
int main() {
    std::priority_queue<N*, std::vector<N*>, Cmp> q;
    char op[4];
    while (std::scanf("%3s", op) == 1) {
        if (op[0] == 'p') { N* n = new N; std::scanf("%d %f", &n->id, &n->f); q.push(n); }
        else { std::printf("%d\n", q.top()->id); q.pop(); }
    }
    return 0;
}
