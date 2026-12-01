#pragma once

// -----------------------------------------------------------------------------
// KC_speed4d.hpp: 4D mode (states (i, j, theta, v)) of the MeshA* planner.
//
// Part of the COMP 8700 (UWindsor, Fall 2026) extension of MeshA*
// (M. Agranovskiy and K. Yakovlev, AAAI-26, https://github.com/PathPlanning/MeshAStar).
// The upstream code is MIT licensed (LICENSE.txt, Copyright (c) 2026 Marat Agranovskiy);
// this file is released under the same license.
//
// Why a separate module: the 2D path of ./mesh_astar (no --speeds flag) must stay
// exactly upstream. All 4D code lives here and is only reached with --speeds K.
// The logic is a line-by-line port of the Phase 3 Python prototype
// (tools/Search Visualization/speed4d_io.py, search4d_core.py, Py_LBA4D.py, Py_Mesh4D.py),
// which itself copies the upstream C++ planners (src/KC_search_params.cpp).
// Same float32 operation order and the same std::priority_queue (libc++) as the
// prototype, so the counters of the two must be equal (T7b).
// -----------------------------------------------------------------------------

#include <cstdint>
#include <map>
#include <stdexcept>
#include <string>
#include <tuple>
#include <vector>

namespace s4d {

constexpr int NUM_H = 16;           // geometric headings (paper)
constexpr int MAX_K = 4;            // DESIGN.md 9: --speeds K, K in 1..4
constexpr int MAX_PRIM_ID_4D = 12000;  // DESIGN.md 2.5: every 4D ID is < 12 x 1000 (largest real ID 11767)

// Any violation of the reader contract (DESIGN.md 2.6) or a bad argument. main() turns it into exit code 2.
struct FileError : public std::runtime_error {
    explicit FileError(const std::string& m) : std::runtime_error(m) {}
};

// Occupancy grid, sized from the map file (no 1200 x 1200 limit in 4D mode).
struct Grid {
    std::string path;
    int H = 0, W = 0;
    std::vector<uint8_t> free;  // free[i * W + j] = 1 for a traversable cell
    inline bool in_bounds(int i, int j) const { return i >= 0 && i < H && j >= 0 && j < W; }
    inline bool is_free(int i, int j) const { return in_bounds(i, j) && free[(size_t)i * W + j]; }
};

struct Prim4D {
    int id = -1;
    int a = 0, a2 = 0;          // start and end abstract heading, a = (v - 1) x 16 + theta
    int di = 0, dj = 0;         // end cell relative to the start cell
    int v = 1, v2 = 1;          // start and end speed level
    double length = 0.0;        // "length is:"
    double cost = 0.0;          // "cost is:" (travel time); = length for a K = 1 file without header
    double heading_change = 0.0;
    std::vector<int> ti, tj;    // collision trace, offsets from the start cell, in order of travel
    int geometry_id = 0;        // id mod 1000 (DESIGN.md 2.5): speed copies of one curve share it
};

struct ControlSet4D {
    std::string path;
    int K = 1;
    std::vector<double> speeds{1.0};
    double s_max = 1.0;                       // s_K, the top speed (heuristic d / s_K)
    bool has_header = false;
    std::vector<Prim4D> prims;                // in file order
    std::vector<int> index_of_id;             // prim ID -> index in prims, -1 if none (size MAX_PRIM_ID_4D)
    std::vector<std::vector<int>> by_heading; // 16 K lists of indices into prims, file order
    std::map<std::tuple<int, int, int, int>, int> between;  // (a, di, dj, a2) -> prim index
    int num_layers() const { return NUM_H * K; }
};

struct MeshInfo4D {
    std::string path;
    int num_configs = 0;
    std::vector<int> initial_config;     // 16 K: abstract heading -> configuration ID of Psi_a
    std::vector<int> heading_of_config;  // configuration -> a for initial ones, -1 otherwise
    std::vector<std::vector<std::tuple<int, int, int, int>>> successors;   // (di, dj, next, prim_id)
    std::vector<std::vector<std::tuple<int, int, int, int, int>>> finals;  // (ft, di, dj, k, prim_id)
    uint64_t transition_rows = 0, finals_rows = 0;
};

Grid read_map(const std::string& path);
// speeds = 0 means 2D mode (no --speeds): the file must have no speed header (contract item 1).
ControlSet4D read_control_set(const std::string& path, int speeds);
MeshInfo4D read_mesh_info(const std::string& path, const ControlSet4D& cs);

// Options of one 4D single run (filled by main() in src/KC_testing.cpp).
struct Options4D {
    std::string map_file, prim_file, mesh_file;
    std::string start_str, goal_str;
    std::string out_prefix = "res/";   // "-" = do not write result files
    std::string weight_str = "1";
    std::string planner = "all";
    std::string stats_out;             // empty = none
    int speeds = 0;
    double time_limit = 0.0;           // CPU seconds per planner, 0 = none
    double h_scale = 1.0;
    double mem_limit_mb = 0.0;         // search memory estimate limit per planner, 0 = none (status memout)
    bool profile_heuristic = false;
    // Phase 6 (docs/ITERATIONS.md): opt-in optimizations, --opt LIST (comma separated). All are off by default,
    // so the default search, its counters and the T7b parity with the Python prototype do not change.
    //   finals   : MeshA* Finals rows grouped by end cell and sorted by cost (iteration 1)
    //   corridor : MeshA* corridor skipping through cells with one non-initial successor (iteration 2)
    //   paged    : CLOSED as a paged bitset, pages of 32 x 32 cells made on first use (iteration 3)
    std::string opt;                   // the text given to --opt ("" = none)
    bool opt_finals = false, opt_corridor = false, opt_paged = false;
};

// Runs the 4D single mode. Returns the process exit code (0 after a search, solved or not,
// also on a timeout or memout; 2 for a bad file or a bad argument; 3 if a planner stopped with
// status "error", whose stats line is still written).
int run_single_4d(const Options4D& opt);

// 2D mode (no --speeds): check the DESIGN.md 2.6 contract on the control set and the mesh file
// before the upstream loaders run. Returns 0 if both are fine, else prints the reason and returns 2.
int check_2d_files(const std::string& prim_file, const std::string& mesh_file);

// Strict number parsing for the CLI (whole token must be a number).
double parse_double_strict(const std::string& text, const std::string& what);
int parse_int_strict(const std::string& text, const std::string& what);
// Phase 6: parse the --opt list into opt (throws FileError for an unknown name).
void parse_opt_list(const std::string& text, Options4D& opt);

}  // namespace s4d
