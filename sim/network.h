// Static road network, shared (read-only) by the engine and by the simulation.
#pragma once
#include <cstdint>
#include <string>
#include <vector>
#include "config.h"

struct Network {
    int n_nodes = 0, n_edges = 0, n_cells = 0;
    std::vector<float> x, y;                 // node coordinates [m]
    std::vector<int> node_cell;

    std::vector<int> from, to, lanes, cell;  // per edge; cell = cell of `from`
    std::vector<float> length, vmax, t0;     // [m], [m/s], free-flow time [s]
    std::vector<int> nmax;                   // vehicles that fit on the segment
    std::vector<uint8_t> diverges;           // more than one way on at its end
    std::vector<uint8_t> connected;          // per node: in the largest strongly connected part

    std::vector<int> out_begin, out_edges;   // CSR by source node
    std::vector<int> in_begin, in_edges;     // CSR by target node
    std::vector<std::vector<int>> cell_edges;

    int add_node(float px, float py, int c);
    int add_edge(int a, int b, float len, int n_lanes, float speed);
    // Builds CSR and derived fields. Keeps nmax if the map already gave capacities.
    void finish(const Params& p);
    void balance_cells(int cells);           // split into areas with equal node counts
};

// Synthetic city: w*h junctions, two-way streets, every 4th street is an arterial.
Network make_grid(int w, int h, int cells_per_side, uint64_t seed, const Params& p);
// Real map in the format of graph_load: <prefix>.nodes and <prefix>.roads.
// Throws std::runtime_error if the files are not valid.
Network load_map(const std::string& prefix, int cells, const Params& p);
// S -> A -> {road 1 | road 2} -> B -> T. Test network with two parallel roads.
Network make_two_roads(int lanes1, int lanes2, float len1, float len2, const Params& p);

inline double bpr_time(double t0, double rho, const Params& p) {
    double r = rho / p.bpr_cap_ratio, q = 1;
    for (int i = 0; i < p.beta; i++) q *= r;
    return t0 * (1 + p.alpha * q);
}
// Delay that one more vehicle causes to all the others: t0*alpha*beta*(x/u)^beta
inline double bpr_marginal(double t0, double rho, const Params& p) {
    return (bpr_time(t0, rho, p) - t0) * p.beta;
}
