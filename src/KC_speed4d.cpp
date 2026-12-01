// -----------------------------------------------------------------------------
// KC_speed4d.cpp: 4D mode (states (i, j, theta, v)) of the MeshA* planner.
//
// Part of the COMP 8700 (UWindsor, Fall 2026) extension of MeshA*
// (M. Agranovskiy and K. Yakovlev, AAAI-26, https://github.com/PathPlanning/MeshAStar).
// The upstream code is MIT licensed (LICENSE.txt, Copyright (c) 2026 Marat Agranovskiy);
// this file is released under the same license.
//
// What is here (DESIGN.md sections in brackets):
//   1. Readers with the reader contract (2.6): map, control set for any K, mesh info.
//   2. Search core: node pool, OPEN = std::priority_queue ordered only by f (same comparator as
//      upstream NodeCompare, src/KC_searching.cpp:150-157), CLOSED = a bitset sized from the real map
//      and the real number of layers (6.2 step 1), the A* loop of include/KC_astar.hpp with a CPU
//      time limit checked every 1024 iterations (7.4), and the counters of 6.2 and 6.3.
//   3. Planners: LBA* (upstream successor loop), LBA*-strong (7.6), LazyLBA*, MeshA* (the upstream
//      MeshGraphParams logic: Definition 7 heuristic with the 1e9 rule, mesh_should_prune, direct jump).
//   4. Output: result files in the upstream format, and --stats-out (one JSON object per planner).
//
// Float32 order (DESIGN.md 13 item 1, must equal the Python prototype):
//   d = sqrtf((float) dist_sq);  h_L = (x * d) / s_K;  f = g + (w * h).
// Every product and sum is written as its own statement and FP contraction is switched off below,
// so the compiler can never fuse "g + w * h" into one fused multiply-add (a different rounding).
// -----------------------------------------------------------------------------

#pragma clang fp contract(off)

#include "KC_speed4d.hpp"

#include <algorithm>
#include <chrono>
#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>
#include <fstream>
#include <iostream>
#include <queue>
#include <set>
#include <sstream>
#include <sys/resource.h>

// Profiling build only (review_5 change 3): `make ... OPT1="... -DS4D_PROFILE_NOINLINE"` keeps the three
// Finals loops (heuristic, prune scan, jump scan) as real functions, so a sampling profiler (macOS `sample`)
// can see them. In the normal build the macro is empty and the compiler inlines them as before.
#ifdef S4D_PROFILE_NOINLINE
#define S4D_NOINLINE __attribute__((noinline))
#else
#define S4D_NOINLINE
#endif

namespace s4d {

// =============================================================================
// 1. Small text helpers (same meaning as the Python str methods used by speed4d_io.py)
// =============================================================================

static std::vector<std::string> read_lines(const std::string& path, const char* what) {
    // Python: open(path).read().split("\n")
    std::ifstream f(path, std::ios::binary);
    if (!f.is_open()) throw FileError(std::string("cannot open ") + what + " file " + path);
    std::stringstream ss;
    ss << f.rdbuf();
    const std::string text = ss.str();
    std::vector<std::string> lines;
    size_t s = 0;
    while (true) {
        size_t e = text.find('\n', s);
        if (e == std::string::npos) {
            lines.push_back(text.substr(s));
            break;
        }
        lines.push_back(text.substr(s, e - s));
        s = e + 1;
    }
    return lines;
}

static inline bool starts_with(const std::string& s, const char* p) { return s.compare(0, std::strlen(p), p) == 0; }

static inline std::string rstrip_cr(const std::string& s) {
    size_t n = s.size();
    while (n > 0 && s[n - 1] == '\r') n--;
    return s.substr(0, n);
}

static inline bool is_space(char c) { return std::isspace((unsigned char)c) != 0; }

static std::string strip(const std::string& s) {
    size_t b = 0, e = s.size();
    while (b < e && is_space(s[b])) b++;
    while (e > b && is_space(s[e - 1])) e--;
    return s.substr(b, e - b);
}

static inline bool is_blank(const std::string& s) {
    for (char c : s)
        if (!is_space(c)) return false;
    return true;
}

static std::vector<std::string> split_ws(const std::string& s) {
    std::vector<std::string> out;
    size_t i = 0, n = s.size();
    while (i < n) {
        while (i < n && is_space(s[i])) i++;
        if (i >= n) break;
        size_t b = i;
        while (i < n && !is_space(s[i])) i++;
        out.push_back(s.substr(b, i - b));
    }
    return out;
}

static inline std::string after_colon(const std::string& s) {
    size_t p = s.find(':');
    return p == std::string::npos ? std::string() : s.substr(p + 1);
}

static bool to_int(const std::string& tok, long& out) {
    if (tok.empty()) return false;
    errno = 0;
    char* end = nullptr;
    long v = std::strtol(tok.c_str(), &end, 10);
    if (errno != 0 || end == tok.c_str() || *end != '\0') return false;
    out = v;
    return true;
}

static std::vector<int> parse_int_list(const std::string& text, size_t n, const std::string& where) {
    std::vector<std::string> parts = split_ws(text);
    if (parts.size() != n)
        throw FileError(where + ": expected " + std::to_string(n) + " integers, got '" + text + "'");
    std::vector<int> out;
    for (const std::string& p : parts) {
        long v;
        if (!to_int(p, v)) throw FileError(where + ": not an integer in '" + text + "'");
        out.push_back((int)v);
    }
    return out;
}

static double parse_float(const std::string& text_in, const std::string& where) {
    std::string text = strip(text_in);
    errno = 0;
    char* end = nullptr;
    double x = text.empty() ? 0.0 : std::strtod(text.c_str(), &end);
    if (text.empty() || end == text.c_str() || *end != '\0')
        throw FileError(where + ": not a number: '" + text_in + "'");
    if (!std::isfinite(x)) throw FileError(where + ": not a finite number: '" + text_in + "'");
    return x;
}

double parse_double_strict(const std::string& text, const std::string& what) {
    return parse_float(text, what);
}

int parse_int_strict(const std::string& text, const std::string& what) {
    long v;
    if (!to_int(strip(text), v)) throw FileError(what + ": not an integer: '" + text + "'");
    return (int)v;
}

// Phase 6 (docs/ITERATIONS.md): --opt LIST, comma separated names, or "none".
void parse_opt_list(const std::string& text, Options4D& opt) {
    opt.opt = text;
    size_t p = 0;
    while (p <= text.size()) {
        size_t q = text.find(',', p);
        if (q == std::string::npos) q = text.size();
        const std::string name = strip(text.substr(p, q - p));
        if (name == "finals")
            opt.opt_finals = true;
        else if (name == "corridor")
            opt.opt_corridor = true;
        else if (name == "paged")
            opt.opt_paged = true;
        else if (name == "none" || name.empty())
            ;
        else
            throw FileError("--opt: unknown optimization '" + name + "' (use finals, corridor, paged or none)");
        p = q + 1;
    }
}

static inline std::string line_where(const std::string& path, size_t idx) {
    return path + ": line " + std::to_string(idx);
}

// =============================================================================
// 1a. Map reader (same header rule and characters as src/KC_searching.cpp:24-113)
// =============================================================================

Grid read_map(const std::string& path) {
    std::vector<std::string> lines = read_lines(path, "map");
    size_t idx = 0;
    while (idx < lines.size()) {
        const std::string& line = lines[idx];
        idx++;
        if (line.find("height") != std::string::npos || line.find("width") != std::string::npos ||
            line.find("type") != std::string::npos)
            continue;
        if (line.find("map") != std::string::npos) break;
    }
    std::vector<std::vector<uint8_t>> rows;
    for (; idx < lines.size(); idx++) {
        const std::string& line = lines[idx];
        if (line.empty()) continue;
        std::vector<uint8_t> row;
        row.reserve(line.size());
        for (char c : line) {
            if (c == '.' || c == 'G' || c == 'S')
                row.push_back(1);
            else if (c == '@' || c == 'O' || c == 'T' || c == 'W' || c == '#')
                row.push_back(0);
            else if (c == '\r' || c == '\n')
                continue;
            else
                throw FileError(path + ": unknown map symbol '" + std::string(1, c) + "'");
        }
        if (!rows.empty() && row.size() != rows[0].size())
            throw FileError(path + ": map is not rectangular (row " + std::to_string(rows.size()) + ")");
        rows.push_back(row);
    }
    if (rows.empty() || rows[0].empty()) throw FileError(path + ": map has no cells");
    Grid g;
    g.path = path;
    g.H = (int)rows.size();
    g.W = (int)rows[0].size();
    g.free.resize((size_t)g.H * g.W);
    for (int i = 0; i < g.H; i++)
        for (int j = 0; j < g.W; j++) g.free[(size_t)i * g.W + j] = rows[i][j];
    return g;
}

// =============================================================================
// 1b. Control set reader (DESIGN.md 2.6 contract, copy of speed4d_io.read_control_set)
// =============================================================================

static const char* BLOCK_START = "===== prim description: =====";
static const char* HEADER_KEYS[4] = {"speed levels:", "speed values:", "turning rule omega max:",
                                     "speed change min length:"};

struct Block {
    bool has_a = false, has_v = false, has_goal = false, has_v2 = false, has_length = false, has_cost = false,
         has_turning = false, has_hc = false, has_id = false, has_traj = false, has_trace = false;
    int a = 0, v = 0, v2 = 0, id = 0;
    std::vector<int> goal;
    double length = 0, cost = 0, hc = 0;
    std::vector<int> ti, tj;
};

static void finish_block(ControlSet4D& cs, Block& b, const std::string& where) {
    const char* req_names[7] = {"a", "goal", "length", "heading_change", "id", "traj", "trace"};
    bool req[7] = {b.has_a, b.has_goal, b.has_length, b.has_hc, b.has_id, b.has_traj, b.has_trace};
    for (int k = 0; k < 7; k++)
        if (!req[k]) throw FileError(where + ": missing field '" + req_names[k] + "'");
    int n_new = (int)b.has_v + (int)b.has_v2 + (int)b.has_cost;
    const int L = cs.num_layers();
    Prim4D p;
    p.id = b.id;
    p.a = b.a;
    p.di = b.goal[0];
    p.dj = b.goal[1];
    p.a2 = b.goal[2];
    p.length = b.length;
    if (cs.has_header) {
        if (n_new != 3) {
            std::string miss;
            if (!b.has_v) miss += " 'start speed:'";
            if (!b.has_v2) miss += " 'goal speed:'";
            if (!b.has_cost) miss += " 'cost is:'";
            throw FileError(where + ": header file, but the block misses" + miss +
                            " (every block needs all three new lines)");
        }
        p.v = b.v;
        p.v2 = b.v2;
        p.cost = b.cost;
    } else {
        if (n_new != 0)
            throw FileError(where + ": file without header, but the block has new speed lines "
                                    "(start speed:, goal speed: or cost is:)");
        p.v = 1;
        p.v2 = 1;
        p.cost = p.length;
    }
    if (!(0 <= p.a && p.a < L && 0 <= p.a2 && p.a2 < L))
        throw FileError(where + ": heading " + std::to_string(p.a) + " -> " + std::to_string(p.a2) + " not in 0.." +
                        std::to_string(L - 1) + " (K = " + std::to_string(cs.K) + ")");
    if (p.v != p.a / NUM_H + 1 || p.v2 != p.a2 / NUM_H + 1)
        throw FileError(where + ": speed lines do not match the abstract headings");
    if (!(0 <= p.id && p.id < MAX_PRIM_ID_4D))
        throw FileError(where + ": primitive ID " + std::to_string(p.id) + " not in 0.." +
                        std::to_string(MAX_PRIM_ID_4D - 1));
    if (cs.index_of_id[p.id] >= 0) throw FileError(where + ": primitive ID " + std::to_string(p.id) + " appears twice");
    if (!(p.length > 0 && p.cost > 0)) throw FileError(where + ": length and cost must be > 0");
    const size_t n = b.ti.size();
    if (n < 2 || b.ti[0] != 0 || b.tj[0] != 0 || b.ti[n - 1] != p.di || b.tj[n - 1] != p.dj)
        throw FileError(where + ": collision trace must have >= 2 cells, start at (0, 0) and end at the goal shift");
    for (size_t k = 0; k + 1 < n; k++) {
        int d = std::max(std::abs(b.ti[k + 1] - b.ti[k]), std::abs(b.tj[k + 1] - b.tj[k]));
        if (d != 1) throw FileError(where + ": collision trace is not a chain of 8-neighbour cells");
    }
    auto key = std::make_tuple(p.a, p.di, p.dj, p.a2);
    if (cs.between.count(key)) throw FileError(where + ": two primitives between the same states");
    p.ti = b.ti;
    p.tj = b.tj;
    p.heading_change = b.hc;
    p.geometry_id = p.id % 1000;
    int index = (int)cs.prims.size();
    cs.prims.push_back(p);
    cs.index_of_id[p.id] = index;
    cs.by_heading[p.a].push_back(index);
    cs.between[key] = index;
}

ControlSet4D read_control_set(const std::string& path, int speeds) {
    std::vector<std::string> lines = read_lines(path, "control set");
    ControlSet4D cs;
    cs.path = path;

    // ---- header: everything before the first block ----
    size_t idx = 0;
    std::map<std::string, std::string> header;
    while (idx < lines.size() && !starts_with(lines[idx], BLOCK_START)) {
        std::string line = rstrip_cr(lines[idx]);
        idx++;
        if (is_blank(line)) continue;
        const char* key = nullptr;
        for (const char* k : HEADER_KEYS)
            if (starts_with(line, k)) {
                key = k;
                break;
            }
        if (key == nullptr)
            throw FileError(line_where(path, idx) + ": unknown text before the first primitive: '" + line + "'");
        if (header.count(key)) throw FileError(line_where(path, idx) + ": header line '" + key + "' appears twice");
        header[key] = strip(line.substr(std::strlen(key)));
    }
    if (!header.empty()) {
        for (const char* k : HEADER_KEYS)
            if (!header.count(k))
                throw FileError(path + ": header is incomplete, missing '" + k + "' (all four lines are required)");
        cs.has_header = true;
        cs.K = parse_int_list(header["speed levels:"], 1, path + ": speed levels")[0];
        if (!(1 <= cs.K && cs.K <= MAX_K))
            throw FileError(path + ": speed levels " + std::to_string(cs.K) + " is not in 1.." + std::to_string(MAX_K));
        std::vector<std::string> vals = split_ws(header["speed values:"]);
        if ((int)vals.size() != cs.K) throw FileError(path + ": speed values must have K numbers");
        cs.speeds.clear();
        for (const std::string& v : vals) cs.speeds.push_back(parse_float(v, path + ": speed values"));
        for (size_t k = 0; k + 1 < cs.speeds.size(); k++)
            if (!(cs.speeds[k + 1] > cs.speeds[k]))
                throw FileError(path + ": speed values must be strictly increasing (s_K is the top speed)");
        if (cs.speeds[0] <= 0) throw FileError(path + ": speed values must be > 0");
        cs.s_max = cs.speeds.back();
        parse_float(header["turning rule omega max:"], path + ": omega max");
        parse_float(header["speed change min length:"], path + ": speed change min length");
    }

    // ---- contract item 1: --speeds must match the file ----
    if (speeds == 0) {
        if (cs.has_header)
            throw FileError(path + ": file has a speed header (speed levels: " + std::to_string(cs.K) +
                            ") but --speeds was not given (2D mode needs a file without header)");
    } else {
        if (cs.has_header && speeds != cs.K)
            throw FileError(path + ": --speeds " + std::to_string(speeds) +
                            " does not match the file header 'speed levels: " + std::to_string(cs.K) + "'");
        if (!cs.has_header && speeds != 1)
            throw FileError(path + ": file has no speed header, so it is a K = 1 file, but --speeds " +
                            std::to_string(speeds) + " was given");
    }

    const int L = cs.num_layers();
    cs.by_heading.assign(L, {});
    cs.index_of_id.assign(MAX_PRIM_ID_4D, -1);

    // ---- blocks ----
    Block cur;
    bool in_block = false;
    size_t block_line = 0;
    while (idx < lines.size()) {
        std::string raw = rstrip_cr(lines[idx]);
        idx++;
        const std::string where = line_where(path, idx);
        if (starts_with(raw, BLOCK_START)) {
            if (in_block)
                throw FileError(where + ": new block starts before 'prim end' of the block at line " +
                                std::to_string(block_line));
            cur = Block();
            in_block = true;
            block_line = idx;
            continue;
        }
        if (is_blank(raw)) continue;
        if (!in_block) throw FileError(where + ": text outside a primitive block: '" + raw + "'");
        auto dup = [&](bool& flag, const char* name) {
            if (flag)
                throw FileError(where + ": field '" + name + "' appears twice in the block at line " +
                                std::to_string(block_line));
            flag = true;
        };
        if (starts_with(raw, "start heading (number):")) {
            dup(cur.has_a, "a");
            cur.a = parse_int_list(after_colon(raw), 1, where)[0];
        } else if (starts_with(raw, "start speed:")) {
            dup(cur.has_v, "v");
            cur.v = parse_int_list(after_colon(raw), 1, where)[0];
        } else if (starts_with(raw, "goal state (i, j, heading num):")) {
            dup(cur.has_goal, "goal");
            cur.goal = parse_int_list(after_colon(raw), 3, where);
        } else if (starts_with(raw, "goal speed:")) {
            dup(cur.has_v2, "v2");
            cur.v2 = parse_int_list(after_colon(raw), 1, where)[0];
        } else if (starts_with(raw, "length is:")) {
            dup(cur.has_length, "length");
            cur.length = parse_float(after_colon(raw), where);
        } else if (starts_with(raw, "cost is:")) {
            dup(cur.has_cost, "cost");
            cur.cost = parse_float(after_colon(raw), where);
        } else if (starts_with(raw, "turning on:")) {
            dup(cur.has_turning, "turning");
        } else if (starts_with(raw, "total heading change:")) {
            dup(cur.has_hc, "heading_change");
            cur.hc = parse_float(after_colon(raw), where);
        } else if (starts_with(raw, "prim ID is:")) {
            dup(cur.has_id, "id");
            cur.id = parse_int_list(after_colon(raw), 1, where)[0];
        } else if (starts_with(raw, "trajectory is:") || starts_with(raw, "collision is:")) {
            const bool traj = starts_with(raw, "trajectory");
            if (traj)
                dup(cur.has_traj, "traj");
            else
                dup(cur.has_trace, "trace");
            if (!traj) {
                cur.ti.clear();
                cur.tj.clear();
            }
            while (true) {
                if (idx >= lines.size()) throw FileError(where + ": file ends inside a point list");
                std::string row = rstrip_cr(lines[idx]);
                idx++;
                if (starts_with(row, "---")) break;
                std::vector<std::string> parts = split_ws(row);
                if (parts.size() != 2)
                    throw FileError(line_where(path, idx) + ": expected 2 numbers, got '" + row + "'");
                if (traj) {
                    parse_float(parts[0], where);
                    parse_float(parts[1], where);
                } else {
                    std::vector<int> ij = parse_int_list(row, 2, line_where(path, idx));
                    cur.ti.push_back(ij[0]);
                    cur.tj.push_back(ij[1]);
                }
            }
        } else if (starts_with(raw, "prim end")) {
            finish_block(cs, cur, path + ": block at line " + std::to_string(block_line));
            in_block = false;
        } else {
            throw FileError(where + ": unknown line '" + raw + "'");
        }
    }
    if (in_block)
        throw FileError(path + ": file ends inside the block at line " + std::to_string(block_line) +
                        " (no 'prim end')");
    if (cs.prims.empty()) throw FileError(path + ": no primitives");
    for (int a = 0; a < L; a++)
        if (cs.by_heading[a].empty())
            throw FileError(path + ": no primitive starts at abstract heading " + std::to_string(a));
    return cs;
}

// =============================================================================
// 1c. Mesh info reader (copy of speed4d_io.read_mesh_info, contract item 3)
// =============================================================================

MeshInfo4D read_mesh_info(const std::string& path, const ControlSet4D& cs) {
    std::vector<std::string> lines = read_lines(path, "mesh info");
    for (std::string& l : lines) l = rstrip_cr(l);
    const int L = cs.num_layers();
    std::map<int, int> sec1, sec2;
    std::map<int, std::vector<std::tuple<int, int, int, int>>> succ;
    std::map<int, std::vector<std::tuple<int, int, int, int, int>>> fin;
    size_t idx = 0;
    auto int_of = [&](const std::string& tok, const std::string& where) {
        long v;
        if (!to_int(strip(tok), v)) throw FileError(where + ": not an integer: '" + tok + "'");
        return (int)v;
    };
    while (idx < lines.size()) {
        const std::string line = lines[idx];
        idx++;
        const std::string where = line_where(path, idx);
        if (is_blank(line)) continue;
        std::vector<std::string> p = split_ws(line);
        if (starts_with(line, "control-set-start with theta:")) {
            if (p.size() != 7) throw FileError(where + ": bad initial configuration line '" + line + "'");
            int a = int_of(p[3], where), c = int_of(p[6], where);
            if (sec1.count(a)) throw FileError(where + ": heading " + std::to_string(a) + " has two initial lines");
            sec1[a] = c;
        } else if (starts_with(line, "in goal type:")) {
            if (p.size() != 10) throw FileError(where + ": bad inverse map line '" + line + "'");
            int c = int_of(p[3], where), a = int_of(p[9], where);
            if (sec2.count(c)) throw FileError(where + ": configuration " + std::to_string(c) + " has two inverse lines");
            sec2[c] = a;
        } else if (starts_with(line, "start type is:")) {
            int c = int_of(after_colon(line), where);
            if (succ.count(c)) throw FileError(where + ": transition block of configuration " + std::to_string(c) + " appears twice");
            std::vector<std::tuple<int, int, int, int>> rows;
            while (true) {
                if (idx >= lines.size()) throw FileError(where + ": file ends inside a transition block");
                const std::string row = lines[idx];
                idx++;
                if (starts_with(row, "---")) break;
                std::vector<int> v = parse_int_list(row, 4, line_where(path, idx));
                rows.emplace_back(v[0], v[1], v[2], v[3]);
            }
            succ[c] = rows;
        } else if (starts_with(line, "final_thetas_of_type:")) {
            if (p.size() < 2) throw FileError(where + ": bad Finals header '" + line + "'");
            int c = int_of(p[1], where);
            if (fin.count(c)) throw FileError(where + ": Finals block of configuration " + std::to_string(c) + " appears twice");
            std::vector<std::tuple<int, int, int, int, int>> rows;
            while (true) {
                if (idx >= lines.size()) throw FileError(where + ": file ends inside a Finals block");
                const std::string row = lines[idx];
                idx++;
                if (starts_with(row, "---")) break;
                std::vector<int> v = parse_int_list(row, 5, line_where(path, idx));
                rows.emplace_back(v[0], v[1], v[2], v[3], v[4]);
            }
            fin[c] = rows;
        } else {
            throw FileError(where + ": unknown line '" + line + "'");
        }
    }

    // ---- sections 1 and 2: exactly 16 K initial configurations ----
    bool ok1 = (int)sec1.size() == L;
    if (ok1) {
        int a = 0;
        for (auto& kv : sec1)
            if (kv.first != a++) ok1 = false;
    }
    if (!ok1)
        throw FileError(path + ": expected exactly " + std::to_string(L) +
                        " initial configuration lines (one per abstract heading 0.." + std::to_string(L - 1) +
                        ", K = " + std::to_string(cs.K) + "), found " + std::to_string(sec1.size()));
    bool ok2 = (int)sec2.size() == L;
    for (auto& kv : sec2) {
        auto it = sec1.find(kv.second);
        if (it == sec1.end() || it->second != kv.first) ok2 = false;
    }
    if (!ok2) throw FileError(path + ": the inverse map (section 2) does not match section 1");
    {
        std::set<int> vals;
        for (auto& kv : sec1) vals.insert(kv.second);
        if ((int)vals.size() != L) throw FileError(path + ": two headings share one initial configuration");
    }

    // ---- configuration IDs 0..N-1 in both tables ----
    const int n = (int)succ.size();
    bool ok3 = (int)fin.size() == n;
    {
        int c = 0;
        for (auto& kv : succ)
            if (kv.first != c++) ok3 = false;
        c = 0;
        for (auto& kv : fin)
            if (kv.first != c++) ok3 = false;
    }
    if (!ok3)
        throw FileError(path + ": configuration IDs must be 0..N-1 with one transition block and one Finals block each");

    MeshInfo4D mi;
    mi.path = path;
    mi.num_configs = n;
    mi.initial_config.resize(L);
    for (int a = 0; a < L; a++) mi.initial_config[a] = sec1[a];
    mi.heading_of_config.assign(n, -1);
    for (auto& kv : sec1) {
        if (!(0 <= kv.second && kv.second < n))
            throw FileError(path + ": initial configuration " + std::to_string(kv.second) + " of heading " +
                            std::to_string(kv.first) + " is not < " + std::to_string(n));
        mi.heading_of_config[kv.second] = kv.first;
    }

    // ---- transition rows ----
    mi.successors.resize(n);
    for (int c = 0; c < n; c++) {
        for (auto& r : succ[c]) {
            int di, dj, nxt, pid;
            std::tie(di, dj, nxt, pid) = r;
            const std::string where = path + ": configuration " + std::to_string(c) + ", row " + std::to_string(di) +
                                      " " + std::to_string(dj) + " " + std::to_string(nxt) + " " + std::to_string(pid);
            if (std::max(std::abs(di), std::abs(dj)) != 1) throw FileError(where + ": step is not to an 8-neighbour cell");
            if (!(0 <= nxt && nxt < n)) throw FileError(where + ": next configuration is not < " + std::to_string(n));
            if (pid == -1) {
                if (mi.heading_of_config[nxt] >= 0)
                    throw FileError(where + ": prim_id -1 but the successor is an initial configuration");
            } else {
                if (!(0 <= pid && pid < MAX_PRIM_ID_4D) || cs.index_of_id[pid] < 0)
                    throw FileError(where + ": primitive " + std::to_string(pid) + " is not in the control set");
                if (mi.initial_config[cs.prims[cs.index_of_id[pid]].a2] != nxt)
                    throw FileError(where + ": next configuration is not the initial configuration of the end heading");
            }
        }
        mi.transition_rows += succ[c].size();
        mi.successors[c] = succ[c];
    }

    // ---- Finals rows ----
    mi.finals.resize(n);
    for (int c = 0; c < n; c++) {
        const auto& rows = fin[c];
        const int a = mi.heading_of_config[c];
        const std::string where = path + ": Finals of configuration " + std::to_string(c);
        if (a >= 0) {
            if (rows.size() != 1 || rows[0] != std::make_tuple(a, 0, 0, 0, -1))
                throw FileError(where + ": an initial configuration must have the one row '" + std::to_string(a) +
                                " 0 0 0 -1'");
        } else {
            if (rows.empty()) throw FileError(where + ": empty Finals list for a non-initial configuration");
            for (auto& r : rows) {
                int ft, di, dj, k, pid;
                std::tie(ft, di, dj, k, pid) = r;
                if (!(0 <= pid && pid < MAX_PRIM_ID_4D) || cs.index_of_id[pid] < 0)
                    throw FileError(where + ": primitive " + std::to_string(pid) + " is not in the control set");
                const Prim4D& pr = cs.prims[cs.index_of_id[pid]];
                if (ft != pr.a2 || !(1 <= k && k <= (int)pr.ti.size() - 2))
                    throw FileError(where + ": a row does not match primitive " + std::to_string(pid));
                if (di != pr.di - pr.ti[k] || dj != pr.dj - pr.tj[k])
                    throw FileError(where + ": a row shift does not match the trace of primitive " + std::to_string(pid));
            }
        }
        mi.finals_rows += rows.size();
        mi.finals[c] = rows;
    }
    return mi;
}

int check_2d_files(const std::string& prim_file, const std::string& mesh_file) {
    try {
        ControlSet4D cs = read_control_set(prim_file, 0);
        read_mesh_info(mesh_file, cs);
    } catch (const FileError& e) {
        std::cerr << "error: " << e.what() << std::endl;
        return 2;
    }
    return 0;
}

// =============================================================================
// 2. Search core
// =============================================================================

struct Counters {
    // DESIGN.md 6.2 and 6.3 (names exactly as in the design and in search4d_core.Counters)
    uint64_t expansions = 0, checked_cells = 0, generated_nodes = 0, peak_open_size = 0;
    uint64_t closed_count = 0, closed_count_initial = 0, closed_count_noninitial = 0;
    uint64_t heuristic_calls_initial = 0, heuristic_calls_noninitial = 0;
    uint64_t finals_entries_scanned = 0, finals_entries_invalid = 0;
    uint64_t direct_jumps = 0, direct_jump_cells_checked = 0;
    uint64_t prune_finals_scanned = 0, jump_finals_scanned = 0, pruned_successors = 0;  // extra (as in Python)
    uint64_t lazy_rejected = 0;  // LazyLBA* only: popped nodes whose primitive collides
    uint64_t corridor_skips = 0; // Phase 6 --opt corridor: cells passed without a push (closed directly)
};

// One search node (SearchNode + Vertex of upstream in one struct).
struct Node {
    int i, j, layer;   // layer = abstract heading (lattice) or configuration ID (MeshA*)
    float g, f;        // float32, as upstream SearchNode (include/KC_searching.hpp:46)
    int parent;        // lattice: node it was generated from; MeshA*: last INITIAL node (mesh_set_parent)
    int prim;          // lattice: prim index that reached this node (LazyLBA* check); -1 otherwise
    bool initial;      // MeshA*: initial extended cell; always true for lattice nodes
};

// Phase 6: PAGED is a template parameter (not a run-time flag), so the default build of the search loop
// (dense bitset) is the same machine code as before Phase 6 and --opt paged costs nothing when it is off.
template <bool PAGED>
struct TreeT {
    struct Cmp {
        const std::vector<Node>* pool;
        // Same as upstream NodeCompare (src/KC_searching.cpp:156): only f, no second key.
        bool operator()(int a, int b) const { return (*pool)[a].f > (*pool)[b].f; }
    };
    int H, W, L;
    uint64_t HW;
    std::vector<uint64_t> bits;  // CLOSED: one bit per (layer, i, j), index layer x H x W + i x W + j
    uint64_t bitset_bytes;
    std::vector<Node> pool;
    std::vector<int> freelist;
    uint64_t live = 0, peak_live = 0;
    std::priority_queue<int, std::vector<int>, Cmp> open;
    Counters* c;
    // Phase 6 iteration 3 (--opt paged): CLOSED as a paged bitset. A page holds the 32 x 32 cells of one block
    // of one layer (1024 bits = 16 words) and is made the first time one of its states is closed.
    // dir[(layer x PH + i / 32) x PW + j / 32] = page number + 1, 0 = no page yet (no state closed there).
    // Same bits as the dense bitset, only stored where they are used; search order and counters do not change.
    static constexpr bool paged = PAGED;
    int PH = 0, PW = 0;
    std::vector<uint32_t> dir;
    std::vector<uint64_t> pages;

    TreeT(int H_, int W_, int L_, Counters* c_)
        : H(H_), W(W_), L(L_), HW((uint64_t)H_ * W_), open(Cmp{&pool}), c(c_) {
        const uint64_t nbits = HW * (uint64_t)L;
        if (!paged) {
            bitset_bytes = (nbits + 7) / 8;
            bits.assign((nbits + 63) / 64, 0);
        } else {
            PH = (H + 31) >> 5;
            PW = (W + 31) >> 5;
            dir.assign((size_t)L * (size_t)PH * (size_t)PW, 0u);
            pages.reserve(16u * 4096u);
            bitset_bytes = 0;  // no dense bitset; see closed_set_bytes()
        }
        pool.reserve(1 << 16);
    }
    inline uint64_t key(int i, int j, int layer) const { return (uint64_t)layer * HW + (uint64_t)i * W + (uint64_t)j; }
    inline size_t dir_index(int i, int j, int layer) const {
        return ((size_t)layer * (size_t)PH + (size_t)(i >> 5)) * (size_t)PW + (size_t)(j >> 5);
    }
    inline bool is_closed(int i, int j, int layer) const {
        if (paged) {
            const uint32_t d = dir[dir_index(i, j, layer)];
            if (d == 0) return false;
            const unsigned b = ((unsigned)(i & 31) << 5) | (unsigned)(j & 31);
            return (pages[(size_t)(d - 1) * 16 + (b >> 6)] >> (b & 63)) & 1ULL;
        }
        const uint64_t k = key(i, j, layer);
        return (bits[k >> 6] >> (k & 63)) & 1ULL;
    }
    inline void set_closed_bit(int i, int j, int layer) {
        if (paged) {
            uint32_t& d = dir[dir_index(i, j, layer)];
            if (d == 0) {
                pages.resize(pages.size() + 16, 0ULL);
                d = (uint32_t)(pages.size() / 16);
            }
            const unsigned b = ((unsigned)(i & 31) << 5) | (unsigned)(j & 31);
            pages[(size_t)(d - 1) * 16 + (b >> 6)] |= (1ULL << (b & 63));
            return;
        }
        const uint64_t k = key(i, j, layer);
        bits[k >> 6] |= (1ULL << (k & 63));
    }
    // Bytes held by the CLOSED structure (dense: the bitset; paged: directory + pages, by capacity).
    inline uint64_t closed_set_bytes() const {
        if (paged) return (uint64_t)dir.capacity() * sizeof(uint32_t) + (uint64_t)pages.capacity() * sizeof(uint64_t);
        return (uint64_t)bits.size() * sizeof(uint64_t);
    }
    // Phase 6 --opt corridor: close a non-initial cell that was passed without a push (counted as closed).
    inline void close_cell(int i, int j, int layer) {
        set_closed_bit(i, j, layer);
        c->closed_count++;
        c->closed_count_noninitial++;
    }
    inline int alloc(int i, int j, int layer, float g, float f, int parent, int prim, bool initial) {
        int idx;
        if (!freelist.empty()) {
            idx = freelist.back();
            freelist.pop_back();
            pool[idx] = Node{i, j, layer, g, f, parent, prim, initial};
        } else {
            idx = (int)pool.size();
            pool.push_back(Node{i, j, layer, g, f, parent, prim, initial});
        }
        live++;
        if (live > peak_live) peak_live = live;
        return idx;
    }
    inline void release(int idx) {
        freelist.push_back(idx);
        live--;
    }
    inline void push(int idx) {
        open.push(idx);
        c->generated_nodes++;
        if (open.size() > c->peak_open_size) c->peak_open_size = open.size();
    }
    // get_best_node_from_open (src/KC_searching.cpp:263-289): pop until a node whose state is not
    // closed; duplicates are thrown away. Nothing leaves OPEN except by this pop (contract item 3).
    inline int pop_best() {
        while (!open.empty()) {
            const int n = open.top();
            open.pop();
            const Node& nd = pool[n];
            if (!is_closed(nd.i, nd.j, nd.layer)) return n;
            release(n);
        }
        return -1;
    }
    // Memory held by this search (review_5 change 1, --mem-limit-mb): node pool and free list by capacity,
    // OPEN by size (one int per entry), the closed bitset. Deterministic (no OS call), so a "memout" run
    // stops at the same expansion every time.
    inline uint64_t mem_estimate() const {
        return (uint64_t)pool.capacity() * sizeof(Node) + (uint64_t)freelist.capacity() * sizeof(int) +
               (uint64_t)open.size() * sizeof(int) + closed_set_bytes();
    }
    // add_to_closed: set the bit; nothing ever clears a bit (contract item 4).
    inline void close(int idx, bool keep) {
        const Node& nd = pool[idx];
        set_closed_bit(nd.i, nd.j, nd.layer);
        c->closed_count++;
        if (nd.initial)
            c->closed_count_initial++;
        else
            c->closed_count_noninitial++;
        if (!keep) release(idx);
    }
};

enum Status { ST_SOLVED = 0, ST_NO_PATH = 1, ST_TIMEOUT = 2, ST_MEMOUT = 3 };

// Shared problem data of one search.
struct Ctx {
    const Grid* g;
    const ControlSet4D* cs;
    const MeshInfo4D* mesh;
    int si, sj, st, sv, gi, gj, gt, gv;
    int start_a;
    float w, x, s_max;
    double time_limit;
    double load_time = 0.0;  // wall seconds to read the map, control set and mesh files (once per process)
    double mem_limit_bytes;  // --mem-limit-mb x 2^20, 0 = none (review_5 change 1: memory budget)
    bool profile;
    bool opt_finals = false, opt_corridor = false, opt_paged = false;  // Phase 6 --opt (docs/ITERATIONS.md)
    // --profile-heuristic (DESIGN.md 6.3, review_5 change 3). One clock for all of these and for wall_time_s:
    // std::chrono::steady_clock. *_pairs = number of timer start/stop pairs, used to subtract the overhead.
    double htime = 0.0, prune_time = 0.0, jump_time = 0.0;
    uint64_t h_pairs = 0, prune_pairs = 0, jump_pairs = 0;
    std::vector<float> cost32;  // (float) cost of every prim index, like upstream ControlSet::cost
};

// Lattice heuristic h_L = x d / s_K, before the weight (DESIGN.md 1.3, 1.4; 13 item 1).
static inline float h_lattice(const Ctx& c, int i, int j) {
    const int di = i - c.gi;
    const int dj = j - c.gj;
    const float d = sqrtf((float)(di * di + dj * dj));
    const float t = c.x * d;
    return t / c.s_max;
}

static inline bool goal_heading(const Ctx& c, int a) {
    if (a % NUM_H != c.gt) return false;
    return c.gv == 0 || a / NUM_H + 1 == c.gv;
}

struct HClock {
    // steady_clock around one timed region, only when --profile-heuristic is given (DESIGN.md 6.3).
    // Every start/stop pair is counted, so the measured cost of an empty pair can be subtracted later.
    bool on = false;
    std::chrono::steady_clock::time_point t0;
    double* acc = nullptr;
    uint64_t* pairs = nullptr;
    inline void start() {
        if (on) t0 = std::chrono::steady_clock::now();
    }
    inline void stop() {
        if (on) {
            *acc += std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
            (*pairs)++;
        }
    }
};

// Timer calibration (review_5 change 3), done once per profiled planner run before the search:
//   empty_pair_s = time an empty start/stop pair adds to the accumulator (this is subtracted per pair);
//   pair_cost_s  = full cost of one pair seen from outside (how much the timers slow the whole run).
// Median of 5 blocks of 200000 pairs each.
static void calibrate_timer(double& empty_pair_s, double& pair_cost_s) {
    const int N = 200000, B = 5;
    std::vector<double> e, c;
    for (int b = 0; b < B; b++) {
        double acc = 0.0;
        uint64_t pairs = 0;
        HClock hc;
        hc.on = true;
        hc.acc = &acc;
        hc.pairs = &pairs;
        const auto o0 = std::chrono::steady_clock::now();
        for (int q = 0; q < N; q++) {
            hc.start();
            hc.stop();
        }
        const double outer = std::chrono::duration<double>(std::chrono::steady_clock::now() - o0).count();
        e.push_back(acc / N);
        c.push_back(outer / N);
    }
    std::sort(e.begin(), e.end());
    std::sort(c.begin(), c.end());
    empty_pair_s = e[B / 2];
    pair_cost_s = c[B / 2];
}

// The A* loop of include/KC_astar.hpp:104-131 (and search4d_core.astar):
//   one loop pass = one expansion step; time limit every 1024 steps; pop the best node that is not
//   closed (LazyLBA*: and whose primitive is collision free); goal test AT POP (contract item 5);
//   generate and push successors; only then close the popped node. No reopening.
template <class P, class Tree>
static Status astar(P& p, Tree& t, Counters& c, double time_limit, double mem_limit, int& goal_idx) {
    const clock_t t0 = clock();
    t.push(p.start_node());
    while (!t.open.empty()) {
        c.expansions++;
        if ((c.expansions & 1023) == 0) {
            if (time_limit > 0 && (double)(clock() - t0) / CLOCKS_PER_SEC > time_limit) return ST_TIMEOUT;
            if (mem_limit > 0 && (double)t.mem_estimate() > mem_limit) return ST_MEMOUT;
        }
        int cur;
        while (true) {
            cur = t.pop_best();
            if (cur < 0) return ST_NO_PATH;
            if (!P::LAZY || p.lazy_check(cur)) break;
            t.release(cur);
            c.lazy_rejected++;
        }
        if (p.is_goal(cur)) {
            goal_idx = cur;
            return ST_SOLVED;
        }
        p.expand(cur);
        t.close(cur, p.keep_after_close(cur));
    }
    return ST_NO_PATH;
}

// =============================================================================
// 3a. Lattice planners: LBA* (upstream), LBA*-strong (DESIGN.md 7.6), LazyLBA*
// =============================================================================

enum LatMode { M_LBA = 0, M_STRONG = 1, M_LAZY = 2 };

struct LatEntry {
    int di, dj, a2;
    float cost;
    int prim;       // index into cs.prims
    int toff, tlen; // trace in the flat arrays
};
struct LatGroup {
    int toff, tlen;
    std::vector<LatEntry> copies;
};

template <int MODE, class Tree>
struct LatticePlanner {
    static constexpr bool LAZY = (MODE == M_LAZY);
    Ctx& x;
    Tree& t;
    Counters& c;
    HClock hc;
    std::vector<int> TI, TJ;                        // flat traces
    std::vector<int> ptoff;                         // prim index -> offset of its trace in TI, TJ
    std::vector<std::vector<LatEntry>> by_a;        // LBA*, LazyLBA*: per heading, file order
    std::vector<std::vector<LatGroup>> groups;      // LBA*-strong: per heading, groups by geometry
    int max_copies = 8;                             // size of cand[] in expand(); see S4D_TEST_MAX_COPIES

    LatticePlanner(Ctx& x_, Tree& t_, Counters& c_) : x(x_), t(t_), c(c_) {
        hc.on = x.profile;
        hc.acc = &x.htime;
        hc.pairs = &x.h_pairs;
        const ControlSet4D& cs = *x.cs;
        std::vector<int>& toff = ptoff;
        toff.resize(cs.prims.size());
        for (size_t k = 0; k < cs.prims.size(); k++) {
            toff[k] = (int)TI.size();
            TI.insert(TI.end(), cs.prims[k].ti.begin(), cs.prims[k].ti.end());
            TJ.insert(TJ.end(), cs.prims[k].tj.begin(), cs.prims[k].tj.end());
        }
        if (MODE == M_STRONG) {
            const char* hook = std::getenv("S4D_TEST_MAX_COPIES");  // test hook only, read once here
            if (hook) {
                const int v = std::atoi(hook);
                if (v >= 0 && v < 8) max_copies = v;
            }
        }
        const int L = cs.num_layers();
        by_a.resize(L);
        groups.resize(L);
        for (int a = 0; a < L; a++) {
            std::map<int, int> group_of_geo;  // geometry id -> group index (order of first appearance)
            for (int k : cs.by_heading[a]) {
                const Prim4D& p = cs.prims[k];
                LatEntry e{p.di, p.dj, p.a2, x.cost32[k], k, toff[k], (int)p.ti.size()};
                by_a[a].push_back(e);
                auto it = group_of_geo.find(p.geometry_id);
                if (it == group_of_geo.end()) {
                    group_of_geo[p.geometry_id] = (int)groups[a].size();
                    groups[a].push_back(LatGroup{e.toff, e.tlen, {e}});
                } else {
                    LatGroup& gr = groups[a][it->second];
                    const Prim4D& first = cs.prims[gr.copies[0].prim];
                    if (first.ti != p.ti || first.tj != p.tj)
                        throw FileError("primitives " + std::to_string(first.id) + " and " + std::to_string(p.id) +
                                        " share a geometry ID but have different traces");
                    gr.copies.push_back(e);
                }
            }
        }
    }

    int start_node() {
        c.heuristic_calls_initial++;
        hc.start();
        const float h = h_lattice(x, x.si, x.sj);
        hc.stop();
        const float f = x.w * h;
        return t.alloc(x.si, x.sj, x.start_a, 0.0f, f, -1, -1, true);
    }
    inline bool is_goal(int idx) const {
        const Node& n = t.pool[idx];
        return n.i == x.gi && n.j == x.gj && goal_heading(x, n.layer);
    }
    inline bool keep_after_close(int) const { return true; }

    inline bool trace_free(int i, int j, int toff, int tlen, uint64_t& checked) const {
        const Grid& g = *x.g;
        for (int q = 0; q < tlen; q++) {
            checked++;  // check_cell with stats_cnt: counted before the test, also the blocked cell
            if (!g.is_free(i + TI[toff + q], j + TJ[toff + q])) return false;
        }
        return true;
    }

    inline void push_succ(const Node& n, int cur, const LatEntry& e, int ni, int nj) {
        const float ng = n.g + e.cost;
        c.heuristic_calls_initial++;
        hc.start();
        const float h = h_lattice(x, ni, nj);
        hc.stop();
        const float wh = x.w * h;
        const float nf = ng + wh;
        t.push(t.alloc(ni, nj, e.a2, ng, nf, cur, e.prim, true));
    }

    void expand(int cur) {
        const Node n = t.pool[cur];  // copy: alloc() may move the pool
        const Grid& g = *x.g;
        uint64_t checked = 0;
        if (MODE == M_STRONG) {
            for (const LatGroup& gr : groups[n.layer]) {
                // Step 1: cheap checks for every copy (end cell inside the map, end state not closed).
                const LatEntry* cand[8];
                int nc = 0;
                for (const LatEntry& e : gr.copies) {
                    const int ni = n.i + e.di, nj = n.j + e.dj;
                    if (g.in_bounds(ni, nj) && !t.is_closed(ni, nj, e.a2)) {
                        if (nc < 8) cand[nc] = &e;
                        nc++;
                    }
                }
                if (nc == 0) continue;
                // Cannot happen for K <= 4 (at most K copies). run_single_4d catches it and still writes a
                // stats line with status "error" (review_5 change 4). max_copies is 8 unless the test hook
                // S4D_TEST_MAX_COPIES lowers it (used only to test that error path).
                if (nc > max_copies) throw std::runtime_error("LBA*-strong: more than " + std::to_string(max_copies) +
                                                              " copies of one geometry");
                // Step 2: the shared trace, once per group.
                if (!trace_free(n.i, n.j, gr.toff, gr.tlen, checked)) continue;
                for (int q = 0; q < nc; q++) push_succ(n, cur, *cand[q], n.i + cand[q]->di, n.j + cand[q]->dj);
            }
        } else {
            // StateLatticeParams::get_successors (src/KC_search_params.cpp:107-143): trace first
            // (skipped in lazy mode), then end cell inside the map, then end state not closed.
            for (const LatEntry& e : by_a[n.layer]) {
                if (!LAZY && !trace_free(n.i, n.j, e.toff, e.tlen, checked)) continue;
                const int ni = n.i + e.di, nj = n.j + e.dj;
                if (!g.in_bounds(ni, nj)) continue;
                if (t.is_closed(ni, nj, e.a2)) continue;
                push_succ(n, cur, e, ni, nj);
            }
        }
        c.checked_cells += checked;
    }

    // lazy_check_collision (src/KC_search_params.cpp:153-179): check the trace of the primitive
    // from the parent to this node when the node is popped. Upstream finds the primitive with a
    // std::map lookup; here it is stored in the node (same primitive, same counted cells).
    bool lazy_check(int idx) {
        const Node& n = t.pool[idx];
        if (n.parent < 0) return true;
        const Node& p = t.pool[n.parent];
        uint64_t checked = 0;
        const bool ok = trace_free(p.i, p.j, ptoff[n.prim], (int)x.cs->prims[n.prim].ti.size(), checked);
        c.checked_cells += checked;
        return ok;
    }

    // Path: chain of lattice states (i, j, a) from start to goal.
    std::vector<std::tuple<int, int, int>> chain(int goal) const {
        std::vector<std::tuple<int, int, int>> ch;
        for (int k = goal; k >= 0; k = t.pool[k].parent) ch.emplace_back(t.pool[k].i, t.pool[k].j, t.pool[k].layer);
        std::reverse(ch.begin(), ch.end());
        return ch;
    }
};

// =============================================================================
// 3b. MeshA* (copy of upstream MeshGraphParams and Py_Mesh4D.run_mesh)
// =============================================================================

struct FinEntry {
    int ecfg, di, dj, k;
    float cost;
    int prim;  // index into cs.prims
};
// Phase 6 iteration 1 (--opt finals): the Finals rows of one configuration that end in the same cell (di, dj).
// Speed copies of one geometry end in the same cell with a different end configuration and cost.
// Rows [off, off + len) of gfins, sorted by cost (stable), so the first row that is not closed is the cheapest valid one.
struct FinGroup {
    int di, dj, off, len;
};
struct SuccEntry {
    int di, dj, nxt;
    float cost;  // (float) cost of the primitive if it ends here, else 0
    bool nxt_initial;
};

static const float BIG_ENDPOINT = 1e9f;  // blocked or closed endpoint (src/KC_search_params.cpp:547)
static const float BIG_MIN = 1e12f;      // start value of the min (:527)

// Phase 6: FIN = --opt finals (iteration 1), COR = --opt corridor (iteration 2), compile-time switches so the
// default MeshA* (both false) is the same code as before Phase 6.
template <class Tree, bool FIN, bool COR>
struct MeshPlanner {
    static constexpr bool LAZY = false;
    Ctx& x;
    Tree& t;
    Counters& c;
    HClock hc, pc, jc;  // timers (only with --profile-heuristic): heuristic(), prune Finals scan, jump Finals scan
    std::vector<int> fin_off, fin_len, suc_off, suc_len;
    std::vector<FinEntry> fins;
    std::vector<SuccEntry> sucs;
    std::vector<int> heading_of;
    std::vector<int> grp_off, grp_len;  // Phase 6 --opt finals: groups of each configuration
    std::vector<FinGroup> grps;
    std::vector<FinEntry> gfins;

    MeshPlanner(Ctx& x_, Tree& t_, Counters& c_) : x(x_), t(t_), c(c_) {
        hc.on = pc.on = jc.on = x.profile;
        hc.acc = &x.htime;
        hc.pairs = &x.h_pairs;
        pc.acc = &x.prune_time;
        pc.pairs = &x.prune_pairs;
        jc.acc = &x.jump_time;
        jc.pairs = &x.jump_pairs;
        const MeshInfo4D& m = *x.mesh;
        const ControlSet4D& cs = *x.cs;
        const int n = m.num_configs;
        heading_of = m.heading_of_config;
        fin_off.resize(n);
        fin_len.resize(n);
        suc_off.resize(n);
        suc_len.resize(n);
        for (int cfg = 0; cfg < n; cfg++) {
            // Finals are only used for non-initial cells (initial cells: plain h_L, never pruned, no jump).
            fin_off[cfg] = (int)fins.size();
            if (heading_of[cfg] < 0) {
                for (auto& r : m.finals[cfg]) {
                    int ft, di, dj, k, pid;
                    std::tie(ft, di, dj, k, pid) = r;
                    const int pk = cs.index_of_id[pid];
                    fins.push_back(FinEntry{m.initial_config[ft], di, dj, k, x.cost32[pk], pk});
                }
            }
            fin_len[cfg] = (int)fins.size() - fin_off[cfg];
            suc_off[cfg] = (int)sucs.size();
            for (auto& r : m.successors[cfg]) {
                int di, dj, nxt, pid;
                std::tie(di, dj, nxt, pid) = r;
                const float cost = pid >= 0 ? x.cost32[cs.index_of_id[pid]] : 0.0f;
                sucs.push_back(SuccEntry{di, dj, nxt, cost, heading_of[nxt] >= 0});
            }
            suc_len[cfg] = (int)sucs.size() - suc_off[cfg];
        }
        if (FIN) build_groups();
        if (COR) check_corridor_rule();
    }

    // Phase 6 iteration 1: group the Finals rows of every configuration by end cell, sort each group by cost.
    void build_groups() {
        const int n = (int)fin_off.size();
        grp_off.assign(n, 0);
        grp_len.assign(n, 0);
        for (int cfg = 0; cfg < n; cfg++) {
            grp_off[cfg] = (int)grps.size();
            std::vector<std::pair<int, int>> cells;     // end cells in order of first appearance
            std::vector<std::vector<FinEntry>> rows;
            for (int q = 0; q < fin_len[cfg]; q++) {
                const FinEntry& e = fins[fin_off[cfg] + q];
                size_t k = 0;
                while (k < cells.size() && !(cells[k].first == e.di && cells[k].second == e.dj)) k++;
                if (k == cells.size()) {
                    cells.emplace_back(e.di, e.dj);
                    rows.emplace_back();
                }
                rows[k].push_back(e);
            }
            for (size_t k = 0; k < cells.size(); k++) {
                std::stable_sort(rows[k].begin(), rows[k].end(),
                                 [](const FinEntry& a, const FinEntry& b) { return a.cost < b.cost; });
                grps.push_back(FinGroup{cells[k].first, cells[k].second, (int)gfins.size(), (int)rows[k].size()});
                gfins.insert(gfins.end(), rows[k].begin(), rows[k].end());
            }
            grp_len[cfg] = (int)grps.size() - grp_off[cfg];
        }
    }

    // Phase 6 iteration 2: corridor skipping is only exact if a non-initial cell with exactly one successor,
    // and that successor non-initial, has the same Finals set (same end cells, end configurations, primitives
    // and costs). Then g, h, the prune test and the direct-jump test of the successor are those of the cell.
    // Checked once on the loaded mesh file; a violation stops the planner with status "error".
    void check_corridor_rule() const {
        const int n = (int)fin_off.size();
        for (int cfg = 0; cfg < n; cfg++) {
            if (heading_of[cfg] >= 0 || suc_len[cfg] != 1) continue;
            const SuccEntry& e = sucs[suc_off[cfg]];
            if (e.nxt_initial) continue;
            std::vector<std::tuple<int, int, int, int, float>> a, b;
            for (int q = 0; q < fin_len[cfg]; q++) {
                const FinEntry& f = fins[fin_off[cfg] + q];
                a.emplace_back(f.ecfg, f.di, f.dj, f.prim, f.cost);
            }
            for (int q = 0; q < fin_len[e.nxt]; q++) {
                const FinEntry& f = fins[fin_off[e.nxt] + q];
                b.emplace_back(f.ecfg, f.di + e.di, f.dj + e.dj, f.prim, f.cost);
            }
            std::sort(a.begin(), a.end());
            std::sort(b.begin(), b.end());
            if (a != b)
                throw std::runtime_error("--opt corridor: configuration " + std::to_string(cfg) +
                                         " has one successor with a different Finals set");
        }
    }

    inline bool valid_end(int ei, int ej, int ecfg) const { return x.g->is_free(ei, ej) && !t.is_closed(ei, ej, ecfg); }

    // MeshGraphParams::heuristic = w x base_heuristic (Definition 7 with the 1e9 rule).
    S4D_NOINLINE inline float heuristic(int i, int j, int cfg, bool initial) {
        if (initial) {
            c.heuristic_calls_initial++;
            const float h = h_lattice(x, i, j);   // contract item 1 and 7: plain h_L at initial cells
            return x.w * h;
        }
        c.heuristic_calls_noninitial++;
        if (FIN) return x.w * heuristic_grouped(i, j, cfg);
        const int off = fin_off[cfg], len = fin_len[cfg];
        c.finals_entries_scanned += (uint64_t)len;
        float min_h = BIG_MIN;
        for (int q = 0; q < len; q++) {
            const FinEntry& e = fins[off + q];
            const int ei = i + e.di, ej = j + e.dj;
            float eh;
            if (valid_end(ei, ej, e.ecfg)) {
                eh = h_lattice(x, ei, ej);
            } else {
                eh = BIG_ENDPOINT;  // contract item 2: only blocked or closed endpoints are left out
                c.finals_entries_invalid++;
            }
            const float val = e.cost + eh;
            if (val < min_h) min_h = val;
        }
        return x.w * min_h;
    }

    // Phase 6 iteration 1: the same min as heuristic(), bit for bit. Inside one group the end cell, so is_free
    // and h_L, are the same for every row; only the closed bit (end configuration) and the cost differ.
    // Valid rows give cost + h_L, so the smallest is the cheapest row that is not closed (the first one in
    // cost order). If no row of a group is valid, the smallest value is cost_min + 1e9 (float rounding is
    // monotone, so min(c + B) = min(c) + B). finals_entries_scanned counts the rows really looked at here.
    inline float heuristic_grouped(int i, int j, int cfg) {
        const int off = grp_off[cfg], len = grp_len[cfg];
        float min_h = BIG_MIN;
        for (int q = 0; q < len; q++) {
            const FinGroup& gr = grps[off + q];
            const int ei = i + gr.di, ej = j + gr.dj;
            const FinEntry* rows = &gfins[gr.off];
            float val;
            if (!x.g->is_free(ei, ej)) {
                c.finals_entries_scanned++;
                c.finals_entries_invalid++;
                val = rows[0].cost + BIG_ENDPOINT;
            } else {
                int r = 0;
                while (r < gr.len) {
                    c.finals_entries_scanned++;
                    if (!t.is_closed(ei, ej, rows[r].ecfg)) break;
                    c.finals_entries_invalid++;
                    r++;
                }
                if (r < gr.len) {
                    const float eh = h_lattice(x, ei, ej);
                    val = rows[r].cost + eh;
                } else {
                    val = rows[0].cost + BIG_ENDPOINT;
                }
            }
            if (val < min_h) min_h = val;
        }
        return min_h;
    }

    // Phase 6 iteration 1: grouped prune scan (true if some row is free and not closed).
    inline bool prune_scan_grouped(int i, int j, int cfg) {
        const int off = grp_off[cfg], len = grp_len[cfg];
        for (int q = 0; q < len; q++) {
            const FinGroup& gr = grps[off + q];
            const int ei = i + gr.di, ej = j + gr.dj;
            c.prune_finals_scanned++;
            if (!x.g->is_free(ei, ej)) continue;
            for (int r = 0; r < gr.len; r++) {
                if (r > 0) c.prune_finals_scanned++;
                if (!t.is_closed(ei, ej, gfins[gr.off + r].ecfg)) return true;
            }
        }
        return false;
    }

    // Phase 6 iteration 1: grouped jump scan (count valid rows, stop at 2). The unique row, when count is 1,
    // is the same row as in jump_scan, because there is only one.
    inline int jump_scan_grouped(const Node& n, const FinEntry*& uniq, int& ui, int& uj) {
        int count = 0;
        const int off = grp_off[n.layer], len = grp_len[n.layer];
        for (int q = 0; q < len; q++) {
            const FinGroup& gr = grps[off + q];
            const int ei = n.i + gr.di, ej = n.j + gr.dj;
            c.jump_finals_scanned++;
            if (!x.g->is_free(ei, ej)) continue;
            for (int r = 0; r < gr.len; r++) {
                if (r > 0) c.jump_finals_scanned++;
                const FinEntry& e = gfins[gr.off + r];
                if (!t.is_closed(ei, ej, e.ecfg)) {
                    count++;
                    uniq = &e;
                    ui = ei;
                    uj = ej;
                    if (count > 1) return count;
                }
            }
        }
        return count;
    }

    inline float heuristic_timed(int i, int j, int cfg, bool initial) {
        hc.start();
        const float h = heuristic(i, j, cfg, initial);
        hc.stop();
        return h;
    }

    // The Finals loop of mesh_should_prune: true if some endpoint is free and not closed.
    S4D_NOINLINE inline bool prune_scan(int i, int j, int cfg) {
        const int off = fin_off[cfg], len = fin_len[cfg];
        for (int q = 0; q < len; q++) {
            c.prune_finals_scanned++;
            const FinEntry& e = fins[off + q];
            if (valid_end(i + e.di, j + e.dj, e.ecfg)) return true;
        }
        return false;
    }

    // mesh_should_prune (src/KC_search_params.cpp:262-304).
    inline bool should_prune(int i, int j, int cfg) {
        if (t.is_closed(i, j, cfg)) return true;
        if (heading_of[cfg] >= 0) return false;  // never prune an initial cell that is not closed
        pc.start();
        const bool any_valid = FIN ? prune_scan_grouped(i, j, cfg) : prune_scan(i, j, cfg);
        pc.stop();
        return !any_valid;
    }

    // The Finals loop of the direct jump: count valid endpoints (stops at 2), remember the last one.
    S4D_NOINLINE inline int jump_scan(const Node& n, const FinEntry*& uniq, int& ui, int& uj) {
        int count = 0;
        const int off = fin_off[n.layer], len = fin_len[n.layer];
        for (int q = 0; q < len; q++) {
            c.jump_finals_scanned++;
            const FinEntry& e = fins[off + q];
            const int ei = n.i + e.di, ej = n.j + e.dj;
            if (valid_end(ei, ej, e.ecfg)) {
                count++;
                uniq = &e;
                ui = ei;
                uj = ej;
            }
            if (count > 1) break;
        }
        return count;
    }

    inline void push(int i, int j, int cfg, bool initial, float g, const Node& cur, int cur_idx) {
        // mesh_set_parent: parent = current node if it is initial, else the current node's parent.
        const int parent = cur.initial ? cur_idx : cur.parent;
        const float h = heuristic_timed(i, j, cfg, initial);
        const float f = g + h;
        t.push(t.alloc(i, j, cfg, g, f, parent, -1, initial));
    }

    int start_node() {
        const int cfg = x.mesh->initial_config[x.start_a];
        const float f = heuristic_timed(x.si, x.sj, cfg, true);
        return t.alloc(x.si, x.sj, cfg, 0.0f, f, -1, -1, true);
    }
    inline bool is_goal(int idx) const {
        const Node& n = t.pool[idx];
        if (!n.initial) return false;  // only initial cells can be goals (contract item 5)
        return n.i == x.gi && n.j == x.gj && goal_heading(x, heading_of[n.layer]);
    }
    inline bool keep_after_close(int idx) const { return t.pool[idx].initial; }

    void expand(int cur_idx) {
        const Node n = t.pool[cur_idx];  // copy: alloc() may move the pool
        const Grid& g = *x.g;
        if (!n.initial) {
            // --- direct jump (src/KC_search_params.cpp:419-474) ---
            const FinEntry* uniq = nullptr;
            int ui = 0, uj = 0;
            jc.start();
            const int count = FIN ? jump_scan_grouped(n, uniq, ui, uj) : jump_scan(n, uniq, ui, uj);
            jc.stop();
            if (count == 0) return;  // dead end
            if (count == 1) {
                c.direct_jumps++;
                const Prim4D& p = x.cs->prims[uniq->prim];
                const int si = ui - p.di, sj = uj - p.dj;  // start cell of the primitive
                bool ok = true;
                for (size_t q = (size_t)uniq->k; q < p.ti.size(); q++) {  // check_primitive from index k
                    c.checked_cells++;
                    c.direct_jump_cells_checked++;
                    if (!g.is_free(si + p.ti[q], sj + p.tj[q])) {
                        ok = false;
                        break;
                    }
                }
                if (ok) {
                    const float ng = n.g + uniq->cost;  // contract item 6: full primitive cost
                    push(ui, uj, uniq->ecfg, true, ng, n, cur_idx);
                }
                return;
            }
        }
        // --- Phase 6 iteration 2 (--opt corridor): corridor skipping (upstream idea, src/KC_search_params.cpp:306-404).
        // Here n is non-initial and has at least 2 valid endpoints (count >= 2 above). While the cell has exactly one
        // successor and it is non-initial, that successor has the same Finals (check_corridor_rule), so the same g,
        // the same h now, it is not pruned (>= 2 valid endpoints) and it would not jump. Instead of pushing it and
        // popping it again, it is closed here and the loop goes on from it. Like the normal search: a blocked cell or
        // an already closed state ends the corridor with no successor.
        int ci = n.i, cj = n.j, cl = n.layer;
        if (COR && !n.initial) {
            while (suc_len[cl] == 1) {
                const SuccEntry& e = sucs[suc_off[cl]];
                if (e.nxt_initial) break;
                const int ni = ci + e.di, nj = cj + e.dj;
                c.checked_cells++;
                if (!g.is_free(ni, nj)) return;
                if (t.is_closed(ni, nj, e.nxt)) return;
                t.close_cell(ni, nj, e.nxt);
                c.corridor_skips++;
                ci = ni;
                cj = nj;
                cl = e.nxt;
            }
        }
        // --- table rows (Algorithm 2) ---
        const int off = suc_off[cl], len = suc_len[cl];
        for (int q = 0; q < len; q++) {
            const SuccEntry& e = sucs[off + q];
            const int ni = ci + e.di, nj = cj + e.dj;
            c.checked_cells++;
            if (!g.is_free(ni, nj)) continue;
            if (should_prune(ni, nj, e.nxt)) {
                c.pruned_successors++;
                continue;
            }
            const float ng = n.g + e.cost;  // contract item 6: 0 inside a primitive
            push(ni, nj, e.nxt, e.nxt_initial, ng, n, cur_idx);
        }
    }

    bool lazy_check(int) { return true; }

    std::vector<std::tuple<int, int, int>> chain(int goal) const {
        std::vector<std::tuple<int, int, int>> ch;
        for (int k = goal; k >= 0; k = t.pool[k].parent)
            ch.emplace_back(t.pool[k].i, t.pool[k].j, heading_of[t.pool[k].layer]);
        std::reverse(ch.begin(), ch.end());
        return ch;
    }
};

// =============================================================================
// 4. One planner run, output
// =============================================================================

struct RunResult {
    std::string planner, label, file_name;
    std::string status;
    bool solved = false;
    float cost = -1.0f;
    double cost_f64 = -1.0, length = 0.0, aol = 0.0;
    std::vector<int> path_ids;
    Counters c;
    double search_time = 0.0, recon_time = 0.0, wall_time = 0.0, heuristic_time = -1.0;
    uint64_t peak_live = 0, bitset_bytes = 0, num_layers = 0, fixed_table_bytes = 0;
    uint64_t closed_set_bytes = 0;  // Phase 6: bytes of the CLOSED structure (printed only with --opt)
    std::string error;  // status "error": the message of the exception
    // review_5 change 1: run conditions from getrusage(RUSAGE_SELF), differences over the search only
    // (peak RSS is the process peak so far, so it is per planner only with one planner per process).
    double user_time = 0.0, sys_time = 0.0, setup_time = 0.0;
    int64_t peak_rss = 0, invol_cs = 0, vol_cs = 0, minor_faults = 0, major_faults = 0;
    uint64_t mem_estimate_end = 0;
    // review_5 change 3: profile timers (only with --profile-heuristic)
    double prune_time = -1.0, jump_time = -1.0, empty_pair = -1.0, pair_cost = -1.0;
    uint64_t h_pairs = 0, prune_pairs = 0, jump_pairs = 0;
};

static double tv_s(const timeval& t) { return (double)t.tv_sec + 1e-6 * (double)t.tv_usec; }

static uint64_t control_set_bytes(const ControlSet4D& cs) {
    // DESIGN.md 6.2 (a): primitives x (sizeof(Primitive) + 2 x 4 bytes x trace length)
    uint64_t b = 0;
    for (const Prim4D& p : cs.prims) b += sizeof(Prim4D) + 2ULL * sizeof(int) * p.ti.size();
    return b;
}

static uint64_t mesh_bytes(const MeshInfo4D& m) {
    // DESIGN.md 6.2 (a): transition rows x 4 ints + Finals rows x 5 ints + configurations x 3 vectors
    return m.transition_rows * 4ULL * sizeof(int) + m.finals_rows * 5ULL * sizeof(int) +
           (uint64_t)m.num_configs * 3ULL * sizeof(std::vector<int>);
}

template <class P, class Tree>
static void run_planner(P& p, Ctx& x, Tree& t, RunResult& r) {
    int goal = -1;
    if (x.profile) calibrate_timer(r.empty_pair, r.pair_cost);  // before the search, not timed
    struct rusage u0, u1;
    getrusage(RUSAGE_SELF, &u0);
    const auto w0 = std::chrono::steady_clock::now();
    const clock_t c0 = clock();
    Status st = astar(p, t, r.c, x.time_limit, x.mem_limit_bytes, goal);
    r.search_time = (double)(clock() - c0) / CLOCKS_PER_SEC;
    r.wall_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
    getrusage(RUSAGE_SELF, &u1);
    r.user_time = tv_s(u1.ru_utime) - tv_s(u0.ru_utime);
    r.sys_time = tv_s(u1.ru_stime) - tv_s(u0.ru_stime);
    r.peak_rss = (int64_t)u1.ru_maxrss;  // bytes on macOS (kilobytes on Linux)
    r.invol_cs = (int64_t)(u1.ru_nivcsw - u0.ru_nivcsw);
    r.vol_cs = (int64_t)(u1.ru_nvcsw - u0.ru_nvcsw);
    r.minor_faults = (int64_t)(u1.ru_minflt - u0.ru_minflt);
    r.major_faults = (int64_t)(u1.ru_majflt - u0.ru_majflt);
    r.mem_estimate_end = t.mem_estimate();
    const clock_t c1 = clock();
    r.status = st == ST_SOLVED ? "solved" : (st == ST_TIMEOUT ? "timeout" : (st == ST_MEMOUT ? "memout" : "no_path"));
    if (st == ST_SOLVED) {
        auto ch = p.chain(goal);
        for (size_t k = 0; k + 1 < ch.size(); k++) {
            int i1, j1, a1, i2, j2, a2;
            std::tie(i1, j1, a1) = ch[k];
            std::tie(i2, j2, a2) = ch[k + 1];
            auto it = x.cs->between.find(std::make_tuple(a1, i2 - i1, j2 - j1, a2));
            if (it == x.cs->between.end()) throw std::runtime_error("path reconstruction: no primitive between states");
            r.path_ids.push_back(it->second);
        }
        r.solved = true;
        r.cost = t.pool[goal].g;
        double s = 0.0, len = 0.0, hcg = 0.0;
        for (int k : r.path_ids) {
            s += x.cs->prims[k].cost;
            len += x.cs->prims[k].length;
            hcg += x.cs->prims[k].heading_change;
        }
        r.cost_f64 = s;
        r.length = len;
        r.aol = r.path_ids.empty() ? 0.0 : hcg / len;
    }
    r.recon_time = (double)(clock() - c1) / CLOCKS_PER_SEC;
    r.peak_live = t.peak_live;
    r.bitset_bytes = t.bitset_bytes;
    r.closed_set_bytes = t.closed_set_bytes();
    r.num_layers = (uint64_t)t.L;
    r.heuristic_time = x.profile ? x.htime : -1.0;
    if (x.profile) {
        r.prune_time = x.prune_time;
        r.jump_time = x.jump_time;
        r.h_pairs = x.h_pairs;
        r.prune_pairs = x.prune_pairs;
        r.jump_pairs = x.jump_pairs;
    }
}

static std::string json_str(const std::string& s) {
    std::string o = "\"";
    for (char ch : s) {
        if (ch == '"' || ch == '\\') {
            o += '\\';
            o += ch;
        } else if ((unsigned char)ch < 0x20) {
            char buf[8];
            std::snprintf(buf, sizeof(buf), "\\u%04x", (unsigned char)ch);
            o += buf;
        } else {
            o += ch;
        }
    }
    return o + "\"";
}

static std::string num17(double v) {
    // B-012: JSON has no inf or nan; a non-finite value is written as null (cannot happen for checked inputs).
    if (!std::isfinite(v)) return "null";
    char buf[64];
    std::snprintf(buf, sizeof(buf), "%.17g", v);
    return buf;
}

static std::string stats_json(const RunResult& r, const Ctx& x, const Options4D& opt, const ControlSet4D& cs) {
    const Counters& c = r.c;
    std::ostringstream o;
    auto u = [&](const char* k, uint64_t v) { o << ",\"" << k << "\":" << v; };
    o << "{\"planner\":" << json_str(r.planner);
    o << ",\"K\":" << cs.K;
    o << ",\"map\":" << json_str(opt.map_file) << ",\"control_set\":" << json_str(cs.path);
    o << ",\"start\":[" << x.si << "," << x.sj << "," << x.st << "," << x.sv << "]";
    o << ",\"goal\":[" << x.gi << "," << x.gj << "," << x.gt << "," << x.gv << "]";
    o << ",\"weight\":" << num17(x.w) << ",\"h_scale\":" << num17(x.x) << ",\"time_limit\":" << num17(opt.time_limit);
    o << ",\"status\":" << json_str(r.status) << ",\"solved\":" << (r.solved ? 1 : 0)
      << ",\"timeout\":" << (r.status == "timeout" ? 1 : 0);
    o << ",\"cost\":" << (r.solved ? num17((double)r.cost) : std::string("-1"));
    o << ",\"cost_f64\":" << (r.solved ? num17(r.cost_f64) : std::string("-1"));
    o << ",\"num_prims\":" << r.path_ids.size();
    o << ",\"path_prims\":[";
    for (size_t k = 0; k < r.path_ids.size(); k++) o << (k ? "," : "") << cs.prims[r.path_ids[k]].id;
    o << "]";
    u("expansions", c.expansions);
    u("generated_nodes", c.generated_nodes);
    u("peak_open_size", c.peak_open_size);
    u("checked_cells", c.checked_cells);
    u("closed_count", c.closed_count);
    u("closed_count_initial", c.closed_count_initial);
    u("closed_count_noninitial", c.closed_count_noninitial);
    u("heuristic_calls_initial", c.heuristic_calls_initial);
    u("heuristic_calls_noninitial", c.heuristic_calls_noninitial);
    u("finals_entries_scanned", c.finals_entries_scanned);
    u("finals_entries_invalid", c.finals_entries_invalid);
    u("direct_jumps", c.direct_jumps);
    u("direct_jump_cells_checked", c.direct_jump_cells_checked);
    u("pruned_successors", c.pruned_successors);
    u("prune_finals_scanned", c.prune_finals_scanned);
    u("jump_finals_scanned", c.jump_finals_scanned);
    u("lazy_rejected", c.lazy_rejected);
    o << ",\"heuristic_time_s\":" << num17(r.heuristic_time);
    if (x.profile) {
        // review_5 change 3: raw and corrected (minus pairs x empty_pair) times, one clock (steady_clock)
        auto corr = [&](double raw, uint64_t n) { return std::max(0.0, raw - (double)n * r.empty_pair); };
        const double hc = corr(r.heuristic_time, r.h_pairs), pc = corr(r.prune_time, r.prune_pairs),
                     jc = corr(r.jump_time, r.jump_pairs);
        const uint64_t pairs = r.h_pairs + r.prune_pairs + r.jump_pairs;
        o << ",\"profile_clock\":\"steady_clock\"";
        o << ",\"timer_empty_pair_ns\":" << num17(1e9 * r.empty_pair) << ",\"timer_pair_cost_ns\":" << num17(1e9 * r.pair_cost);
        u("heuristic_timer_pairs", r.h_pairs);
        u("prune_timer_pairs", r.prune_pairs);
        u("jump_timer_pairs", r.jump_pairs);
        o << ",\"prune_finals_time_s\":" << num17(r.prune_time) << ",\"jump_finals_time_s\":" << num17(r.jump_time);
        o << ",\"heuristic_time_corr_s\":" << num17(hc) << ",\"prune_finals_time_corr_s\":" << num17(pc)
          << ",\"jump_finals_time_corr_s\":" << num17(jc) << ",\"timed_total_corr_s\":" << num17(hc + pc + jc);
        // wall time of this profiled search minus the full cost of all timer pairs: the denominator for shares
        o << ",\"wall_time_corr_s\":" << num17(std::max(0.0, r.wall_time - (double)pairs * r.pair_cost));
    }
    o << ",\"search_time_s\":" << num17(r.search_time) << ",\"reconstruction_time_s\":" << num17(r.recon_time)
      << ",\"wall_time_s\":" << num17(r.wall_time);
    // review_5 change 1: run conditions (getrusage over the search), memory, setup and load time (change 5)
    o << ",\"user_time_s\":" << num17(r.user_time) << ",\"sys_time_s\":" << num17(r.sys_time);
    o << ",\"peak_rss_bytes\":" << r.peak_rss << ",\"invol_ctx_switches\":" << r.invol_cs
      << ",\"vol_ctx_switches\":" << r.vol_cs << ",\"minor_faults\":" << r.minor_faults
      << ",\"major_faults\":" << r.major_faults;
    o << ",\"mem_limit_mb\":" << num17(opt.mem_limit_mb);
    u("mem_estimate_end_bytes", r.mem_estimate_end);
    o << ",\"setup_time_s\":" << num17(r.setup_time) << ",\"load_time_s\":" << num17(x.load_time);
    o << ",\"error\":" << json_str(r.error);
    const uint64_t bpn = sizeof(Node);
    u("num_layers", r.num_layers);
    u("bitset_bytes", r.bitset_bytes);
    u("peak_live_nodes", r.peak_live);
    u("bytes_per_node", bpn);
    u("search_memory_bytes", r.peak_live * bpn + c.closed_count * 8ULL);
    u("fixed_table_bytes", r.fixed_table_bytes);
    if (!opt.opt.empty()) {  // Phase 6 keys, only with --opt, so the default stats line is unchanged
        o << ",\"opt\":" << json_str(opt.opt);
        u("corridor_skips", c.corridor_skips);
        u("closed_set_bytes", r.closed_set_bytes);
    }
    o << "}";
    return o.str();
}

static void write_result_file(const RunResult& r, const Ctx& x, const Options4D& opt, const ControlSet4D& cs,
                              const std::string& filename) {
    // Same layout as SearchAlgorithm::dump_result_of_search (src/KC_algorithms.cpp:261-304), with
    // 4D states (i, j, theta, v) and the travel-time cost. Goal speed 0 means any speed.
    std::ofstream file(filename);
    file << "=== Results: " << r.label << " (4D, K = " << cs.K << ") ===" << std::endl;
    file << "Algorithm Instance: " << r.label << std::endl;
    file << "Parameters:" << std::endl;
    file << "  Control Set: " << cs.path << std::endl;
    file << "  Map: " << opt.map_file << std::endl;
    file << "  Goal Tolerance: R = 0, A = 0 (discrete headings)" << std::endl;
    file << "  Heuristic Weight (w): " << x.w << std::endl;
    file << "  Heuristic Scale (x): " << x.x << std::endl;
    file << "  Speed Levels (K): " << cs.K << ", top speed " << cs.s_max << std::endl;
    file << "  Lazy Evaluation: " << (r.planner == "lazylba" ? "Enabled" : "Disabled") << std::endl;
    file << "  Time Limit (s): " << opt.time_limit << std::endl;
    file << "Problem Instance:" << std::endl;
    file << "  Start:  (" << x.si << ", " << x.sj << ", " << x.st << ", " << x.sv << ")" << std::endl;
    file << "  Finish: (" << x.gi << ", " << x.gj << ", " << x.gt << ", " << x.gv << ")" << std::endl;
    file << "Metrics:" << std::endl;
    file << "  Status: " << r.status << std::endl;
    file << "  Solved: " << (r.solved ? "Yes" : "No") << std::endl;
    file << "  Expansions (Steps): " << r.c.expansions << std::endl;
    file << "  Collision Checks: " << r.c.checked_cells << std::endl;
    file << "  Search Time (s): " << r.search_time << std::endl;
    file << "  Reconstruction Time (s): " << r.recon_time << std::endl;
    file << "  Total Time (s): " << r.search_time + r.recon_time << std::endl;
    file << "  Path Cost: " << (r.solved ? (double)r.cost : -1.0) << std::endl;
    file << "  Path Length (m): " << r.length << std::endl;
    file << "  AOL Metric: " << r.aol << std::endl;
    file << "--------------------" << std::endl;
    file << "Primitive Sequence (IDs):" << std::endl;
    for (int k : r.path_ids) file << cs.prims[k].id << " ";
    file << std::endl;
}

static void parse_state4(const std::string& text, int K, bool is_start, int out[4]) {
    const char* kind = is_start ? "start" : "goal";
    std::vector<std::string> parts = split_ws(text);
    if (parts.size() != 4)
        throw FileError(std::string("--") + kind + " needs 4 integers (i j theta v) in 4D mode, got '" + text + "'");
    for (int k = 0; k < 4; k++) {
        long v;
        if (!to_int(parts[k], v)) throw FileError(std::string("--") + kind + ": not an integer in '" + text + "'");
        out[k] = (int)v;
    }
    if (!(0 <= out[2] && out[2] < NUM_H)) throw FileError(std::string("--") + kind + ": theta not in 0..15");
    const int low = is_start ? 1 : 0;
    if (!(low <= out[3] && out[3] <= K))
        throw FileError(std::string("--") + kind + ": speed " + std::to_string(out[3]) + " not in " +
                        std::to_string(low) + ".." + std::to_string(K));
}

// One planner run with the Phase 6 compile-time switches (all false = the default code).
template <bool PAGED, bool FIN, bool COR, class F>
static void run_mesh(Ctx& x, const Grid& grid, const MeshInfo4D& mesh, RunResult& r, F& setup_done) {
    TreeT<PAGED> t(grid.H, grid.W, mesh.num_configs, &r.c);
    MeshPlanner<TreeT<PAGED>, FIN, COR> p(x, t, r.c);
    setup_done();
    run_planner(p, x, t, r);
}

template <int MODE, bool PAGED, class F>
static void run_lattice(Ctx& x, const Grid& grid, const ControlSet4D& cs, RunResult& r, F& setup_done) {
    TreeT<PAGED> t(grid.H, grid.W, cs.num_layers(), &r.c);
    LatticePlanner<MODE, TreeT<PAGED>> p(x, t, r.c);
    setup_done();
    run_planner(p, x, t, r);
}

int run_single_4d(const Options4D& opt) {
    Grid grid;
    ControlSet4D cs;
    MeshInfo4D mesh;
    Ctx x{};
    std::vector<std::string> planners;
    try {
        const int K = opt.speeds;
        if (!(1 <= K && K <= MAX_K)) throw FileError("--speeds " + std::to_string(K) + " is not in 1..4");
        const double w = parse_double_strict(opt.weight_str, "--weight");
        // DESIGN.md 4.1 needs w >= 1 (cost <= w max(1, x / rho) C*). Dijkstra is --h-scale 0, not --weight 0.
        if (!(w >= 1.0)) throw FileError("--weight must be >= 1 in 4D mode (the DESIGN.md 4.1 bound needs w >= 1)");
        if (!(opt.h_scale >= 0.0 && opt.h_scale <= 1.0)) throw FileError("--h-scale must be in [0, 1]");
        if (!(opt.time_limit >= 0.0)) throw FileError("--time-limit must be >= 0");
        const std::string& pl = opt.planner;
        if (pl == "all")
            planners = {"lazylba", "lba", "lba_strong", "mesh"};
        else if (pl == "lba" || pl == "mesh" || pl == "lazylba")
            planners = {pl};
        else if (pl == "lba_strong" || pl == "lbastrong")
            planners = {"lba_strong"};
        else
            throw FileError("--planner must be one of lba, lba_strong, lazylba, mesh, all (got '" + pl + "')");
        const bool need_mesh = std::find(planners.begin(), planners.end(), "mesh") != planners.end();
        const std::string prim = opt.prim_file.empty() ? "data/speed_K" + std::to_string(K) + "_control_set.txt" : opt.prim_file;
        const std::string meshf = opt.mesh_file.empty() ? "data/speed_K" + std::to_string(K) + "_mesh_info.txt" : opt.mesh_file;
        if (opt.map_file.empty()) throw FileError("--map is required");
        if (!(opt.mem_limit_mb >= 0.0) || !std::isfinite(opt.mem_limit_mb)) throw FileError("--mem-limit-mb must be >= 0 and finite");
        const auto l0 = std::chrono::steady_clock::now();
        grid = read_map(opt.map_file);
        cs = read_control_set(prim, K);
        if (need_mesh) mesh = read_mesh_info(meshf, cs);
        x.load_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - l0).count();
        int s[4], gl[4];
        parse_state4(opt.start_str, cs.K, true, s);
        parse_state4(opt.goal_str, cs.K, false, gl);
        if (!grid.in_bounds(s[0], s[1])) throw FileError("start cell is outside the map");
        if (!grid.in_bounds(gl[0], gl[1])) throw FileError("goal cell is outside the map");
        x.g = &grid;
        x.cs = &cs;
        x.mesh = need_mesh ? &mesh : nullptr;
        x.si = s[0]; x.sj = s[1]; x.st = s[2]; x.sv = s[3];
        x.gi = gl[0]; x.gj = gl[1]; x.gt = gl[2]; x.gv = gl[3];
        x.start_a = (x.sv - 1) * NUM_H + x.st;
        x.w = (float)w;
        x.x = (float)opt.h_scale;
        // B-012: a finite double such as 1e40 becomes inf as a float; refuse it after the cast.
        if (!std::isfinite(x.w)) throw FileError("--weight " + opt.weight_str + " is too large for a float (not finite after the cast)");
        if (!std::isfinite(x.x)) throw FileError("--h-scale is not finite after the cast to float");
        if (!std::isfinite(opt.time_limit)) throw FileError("--time-limit must be finite");
        x.s_max = (float)cs.s_max;
        x.time_limit = opt.time_limit;
        x.mem_limit_bytes = opt.mem_limit_mb * 1048576.0;
        x.profile = opt.profile_heuristic;
        x.opt_finals = opt.opt_finals;
        x.opt_corridor = opt.opt_corridor;
        x.opt_paged = opt.opt_paged;
        x.cost32.resize(cs.prims.size());
        for (size_t k = 0; k < cs.prims.size(); k++) x.cost32[k] = (float)cs.prims[k].cost;
    } catch (const FileError& e) {
        std::cerr << "error: " << e.what() << std::endl;
        return 2;
    }

    std::ofstream stats;
    if (!opt.stats_out.empty()) {
        stats.open(opt.stats_out, std::ios::trunc);
        if (!stats.is_open()) {
            std::cerr << "error: cannot write --stats-out file " << opt.stats_out << std::endl;
            return 2;
        }
    }
    std::cout << "4D mode: K = " << cs.K << ", map " << grid.H << " x " << grid.W << ", " << cs.prims.size()
              << " primitives" << (x.mesh ? ", " + std::to_string(mesh.num_configs) + " configurations" : std::string())
              << std::endl;
    std::cout << "Task: " << x.si << "," << x.sj << "," << x.st << "," << x.sv << " -> " << x.gi << "," << x.gj << ","
              << x.gt << "," << x.gv << " (goal speed 0 = any)" << std::endl;

    int exit_code = 0;
    for (const std::string& name : planners) {
        RunResult r;
        r.planner = name;
        x.htime = x.prune_time = x.jump_time = 0.0;
        x.h_pairs = x.prune_pairs = x.jump_pairs = 0;
        const uint64_t cs_bytes = control_set_bytes(cs);
        std::cout << "Running ";
        // review_5 change 4: any exception other than a FileError (std::runtime_error of LBA*-strong, path
        // reconstruction, std::bad_alloc) ends this planner with status "error"; the stats line is still written.
        try {
            const auto s0 = std::chrono::steady_clock::now();
            auto setup_done = [&]() { r.setup_time = std::chrono::duration<double>(std::chrono::steady_clock::now() - s0).count(); };
            if (name == "mesh") {
                r.label = "MeshA*";
                r.file_name = "MeshAstar";
                r.fixed_table_bytes = cs_bytes + mesh_bytes(mesh);
                std::cout << r.label << "..." << std::flush;
                const int code = (x.opt_paged ? 4 : 0) + (x.opt_finals ? 2 : 0) + (x.opt_corridor ? 1 : 0);
                switch (code) {
                    case 0: run_mesh<false, false, false>(x, grid, mesh, r, setup_done); break;
                    case 1: run_mesh<false, false, true>(x, grid, mesh, r, setup_done); break;
                    case 2: run_mesh<false, true, false>(x, grid, mesh, r, setup_done); break;
                    case 3: run_mesh<false, true, true>(x, grid, mesh, r, setup_done); break;
                    case 4: run_mesh<true, false, false>(x, grid, mesh, r, setup_done); break;
                    case 5: run_mesh<true, false, true>(x, grid, mesh, r, setup_done); break;
                    case 6: run_mesh<true, true, false>(x, grid, mesh, r, setup_done); break;
                    default: run_mesh<true, true, true>(x, grid, mesh, r, setup_done); break;
                }
            } else {
                r.fixed_table_bytes = cs_bytes;
                if (name == "lba") {
                    r.label = "LBA*";
                    r.file_name = "LBAstar";
                } else if (name == "lba_strong") {
                    r.label = "LBA*-strong";
                    r.file_name = "LBAstrong";
                } else {
                    r.label = "LazyLBA*";
                    r.file_name = "LazyLBAstar";
                }
                std::cout << r.label << "..." << std::flush;
                const int mode = name == "lba" ? M_LBA : (name == "lba_strong" ? M_STRONG : M_LAZY);
                if (x.opt_paged) {
                    if (mode == M_LBA) run_lattice<M_LBA, true>(x, grid, cs, r, setup_done);
                    else if (mode == M_STRONG) run_lattice<M_STRONG, true>(x, grid, cs, r, setup_done);
                    else run_lattice<M_LAZY, true>(x, grid, cs, r, setup_done);
                } else {
                    if (mode == M_LBA) run_lattice<M_LBA, false>(x, grid, cs, r, setup_done);
                    else if (mode == M_STRONG) run_lattice<M_STRONG, false>(x, grid, cs, r, setup_done);
                    else run_lattice<M_LAZY, false>(x, grid, cs, r, setup_done);
                }
            }
        } catch (const FileError& e) {
            std::cerr << "error: " << e.what() << std::endl;
            return 2;
        } catch (const std::exception& e) {
            std::cerr << "error in " << r.label << ": " << e.what() << std::endl;
            r.status = "error";
            r.error = e.what();
            r.solved = false;
            r.path_ids.clear();
            exit_code = 3;
        }
        std::cout << " Done. Status: " << r.status << ", Solved: " << r.solved << ", Time: " << r.search_time + r.recon_time
                  << "s" << std::endl;
        if (opt.out_prefix != "-") write_result_file(r, x, opt, cs, opt.out_prefix + "result_" + r.file_name + ".txt");
        if (stats.is_open()) {
            stats << stats_json(r, x, opt, cs) << std::endl;  // one line per planner, flushed at once
        }
    }
    return exit_code;
}

}  // namespace s4d
