#include "network.h"
#include <algorithm>
#include <cmath>
#include <numeric>
#include <random>
#include <stdexcept>
#include "routing.h"

int Network::add_node(float px, float py, int c) {
    x.push_back(px); y.push_back(py); node_cell.push_back(c);
    n_cells = std::max(n_cells, c + 1);
    return n_nodes++;
}

int Network::add_edge(int a, int b, float len, int n_lanes, float speed) {
    from.push_back(a); to.push_back(b); length.push_back(len);
    lanes.push_back(n_lanes); vmax.push_back(speed);
    return n_edges++;
}

static void build_csr(const std::vector<int>& key, int n, std::vector<int>& begin,
                      std::vector<int>& items) {
    begin.assign(n + 1, 0);
    items.resize(key.size());
    for (int k : key) begin[k + 1]++;
    for (int i = 0; i < n; i++) begin[i + 1] += begin[i];
    std::vector<int> pos(begin.begin(), begin.end() - 1);
    for (int e = 0; e < (int)key.size(); e++) items[pos[key[e]]++] = e;
}

// Largest strongly connected component (Kosaraju, iterative). On a real map some streets
// lead out of the extract; trips that start or end there may have no route at all.
static void mark_connected(Network& g) {
    std::vector<int> order, stack, comp(g.n_nodes, -1), pos(g.out_begin.begin(), g.out_begin.end() - 1);
    std::vector<uint8_t> seen(g.n_nodes, 0);
    for (int s = 0; s < g.n_nodes; s++) {
        if (seen[s]) continue;
        seen[s] = 1; stack.push_back(s);
        while (!stack.empty()) {
            int v = stack.back();
            if (pos[v] == g.out_begin[v + 1]) { order.push_back(v); stack.pop_back(); continue; }
            int u = g.to[g.out_edges[pos[v]++]];
            if (!seen[u]) { seen[u] = 1; stack.push_back(u); }
        }
    }
    std::vector<int> size;
    for (int i = g.n_nodes - 1; i >= 0; i--) {
        if (comp[order[i]] >= 0) continue;
        int c = (int)size.size();
        size.push_back(0);
        comp[order[i]] = c; stack.push_back(order[i]);
        while (!stack.empty()) {
            int v = stack.back(); stack.pop_back();
            size[c]++;
            for (int k = g.in_begin[v]; k < g.in_begin[v + 1]; k++) {
                int u = g.from[g.in_edges[k]];
                if (comp[u] < 0) { comp[u] = c; stack.push_back(u); }
            }
        }
    }
    int best = (int)(std::max_element(size.begin(), size.end()) - size.begin());
    g.connected.resize(g.n_nodes);
    for (int v = 0; v < g.n_nodes; v++) g.connected[v] = comp[v] == best;
}

// Recursive median cut along the longer side: compact areas, equal numbers of junctions.
void Network::balance_cells(int cells) {
    std::vector<int> ids(n_nodes);
    std::iota(ids.begin(), ids.end(), 0);
    n_cells = std::max(1, std::min(cells, n_nodes));
    struct Part { int lo, hi, first, count; };
    std::vector<Part> todo = {{0, n_nodes, 0, n_cells}};
    while (!todo.empty()) {
        Part q = todo.back(); todo.pop_back();
        if (q.count == 1) {
            for (int i = q.lo; i < q.hi; i++) node_cell[ids[i]] = q.first;
            continue;
        }
        auto spread = [&](const std::vector<float>& c) {
            auto mm = std::minmax_element(ids.begin() + q.lo, ids.begin() + q.hi,
                                          [&](int a, int b) { return c[a] < c[b]; });
            return c[*mm.second] - c[*mm.first];
        };
        const std::vector<float>& c = spread(x) >= spread(y) ? x : y;
        int half = q.count / 2, mid = q.lo + (int)((long)(q.hi - q.lo) * half / q.count);
        std::nth_element(ids.begin() + q.lo, ids.begin() + mid, ids.begin() + q.hi,
                         [&](int a, int b) { return c[a] != c[b] ? c[a] < c[b] : a < b; });
        todo.push_back({q.lo, mid, q.first, half});
        todo.push_back({mid, q.hi, q.first + half, q.count - half});
    }
}

void Network::finish(const Params& p) {
    build_csr(from, n_nodes, out_begin, out_edges);
    build_csr(to, n_nodes, in_begin, in_edges);
    cell.resize(n_edges); t0.resize(n_edges); diverges.resize(n_edges);
    cell_edges.assign(n_cells, {});
    const bool given = (int)nmax.size() == n_edges;
    nmax.resize(n_edges);
    for (int e = 0; e < n_edges; e++) {
        cell[e] = node_cell[from[e]];
        cell_edges[cell[e]].push_back(e);
        t0[e] = length[e] / vmax[e];
        if (!given) nmax[e] = lanes[e] * std::max(1, (int)(length[e] / (p.car_len + p.min_gap)));
        int exits = 0;  // a U-turn does not count as a choice
        for (int i = out_begin[to[e]]; i < out_begin[to[e] + 1]; i++)
            exits += to[out_edges[i]] != from[e];
        diverges[e] = exits > 1;
    }
    mark_connected(*this);
}

Network make_grid(int w, int h, int side, uint64_t seed, const Params& p) {
    Network g;
    std::mt19937_64 rng(seed);
    auto jitter = [&] { return (double)(rng() >> 11) / 9007199254740992.0 * 60 - 30; };
    side = std::max(1, std::min(side, std::min(w, h)));
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            double px = i * 250 + jitter(), py = j * 250 + jitter();
            g.add_node((float)px, (float)py, (j * side / h) * side + i * side / w);
        }
    auto street = [&](int a, int b, bool arterial) {
        float len = std::hypot(g.x[a] - g.x[b], g.y[a] - g.y[b]);
        int lanes = arterial ? 2 : 1;
        float speed = arterial ? 70 / 3.6f : 50 / 3.6f;
        g.add_edge(a, b, len, lanes, speed);
        g.add_edge(b, a, len, lanes, speed);
    };
    for (int j = 0; j < h; j++)
        for (int i = 0; i < w; i++) {
            int a = j * w + i;
            if (i + 1 < w) street(a, a + 1, j % 4 == 2);
            if (j + 1 < h) street(a, a + w, i % 4 == 2);
        }
    g.finish(p);
    return g;
}

Network make_two_roads(int l1, int l2, float len1, float len2, const Params& p) {
    Network g;
    int s = g.add_node(0, 0, 0), a = g.add_node(1000, 0, 0);
    int m1 = g.add_node(1500, 300, 1), m2 = g.add_node(1500, -300, 2);
    int b = g.add_node(3000, 0, 3), t = g.add_node(4000, 0, 3);
    float v = 50 / 3.6f;
    g.add_edge(s, a, 1000, 3, v);      // 0: common approach
    g.add_edge(a, m1, 100, l1, v);     // 1: entry to road 1
    g.add_edge(m1, b, len1, l1, v);    // 2: road 1
    g.add_edge(a, m2, 100, l2, v);     // 3: entry to road 2
    g.add_edge(m2, b, len2, l2, v);    // 4: road 2
    g.add_edge(b, t, 1000, 4, v);      // 5: common exit
    g.finish(p);
    return g;
}

Network load_map(const std::string& prefix, int cells, const Params& p) {
    RoadGraph* map = graph_load((prefix + ".nodes").c_str(), (prefix + ".roads").c_str());
    if (!map) throw std::runtime_error("cannot read " + prefix + ".nodes / .roads");
    Network g;
    const Junction* first = graph_node(map, 0);
    const double deg = 111320, shrink = std::cos(first->lat * 3.14159265358979 / 180);
    for (size_t v = 0; v < graph_node_count(map); v++) {
        const Junction* j = graph_node(map, (NodeId)v);
        g.add_node((float)((j->lon - first->lon) * deg * shrink), (float)((j->lat - first->lat) * deg), 0);
    }
    for (size_t e = 0; e < graph_edge_count(map); e++) {
        const Road* r = graph_edge(map, (EdgeId)e);
        // The file has a capacity (one car per 7.5 m and lane) but no lane count.
        int cap = (int)std::min<uint32_t>(r->capacity_vehicles, 1u << 20);
        int lanes = cap == 1 ? 1 : std::max(1, std::min(8, (int)std::lround(cap * 7.5 / r->length_m)));
        g.add_edge((int)r->from, (int)r->to, (float)r->length_m, lanes,
                   (float)(r->length_m * 1000.0 / (double)r->free_flow_ms));
        g.nmax.push_back(std::max(cap, lanes));
    }
    graph_destroy(map);
    g.balance_cells(cells);
    g.finish(p);
    return g;
}
