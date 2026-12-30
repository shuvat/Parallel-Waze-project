// Mock engine: plain Dijkstra. Alternatives come from the penalty method: edges of
// routes already found are made 1.4x dearer and we search again. A candidate is kept
// if it is at most 25% longer than the best and shares at most 80% with each earlier one.
#include "engine.h"
#include <algorithm>
#include <functional>
#include <limits>

namespace {
constexpr float INF = std::numeric_limits<float>::infinity();
constexpr float CLOSED_W = 1e7f;   // finite, so a trapped car still gets some route

struct MockWs : EngineWorkspace {
    std::vector<float> dist, penalty;
    std::vector<int> parent, touched, penalised;
    std::vector<std::pair<float, int>> heap;
};

class MockEngine : public RouteEngine {
    const Network& g;
    Params p;
    std::vector<float> w[2];       // double buffer: queries read w[active]
    int active = 0, ver = 0;

    bool search(int s, int t, MockWs& ws, std::vector<int>& path) const {
        const auto& wt = w[active];
        for (int v : ws.touched) ws.dist[v] = INF;   // reset only what was touched
        ws.touched.clear(); ws.heap.clear();
        auto cmp = std::greater<std::pair<float, int>>();
        ws.dist[s] = 0; ws.parent[s] = -1; ws.touched.push_back(s);
        ws.heap.push_back({0.f, s});
        while (!ws.heap.empty()) {
            std::pop_heap(ws.heap.begin(), ws.heap.end(), cmp);
            auto [d, u] = ws.heap.back(); ws.heap.pop_back();
            if (d > ws.dist[u]) continue;
            if (u == t) break;
            for (int i = g.out_begin[u]; i < g.out_begin[u + 1]; i++) {
                int e = g.out_edges[i], v = g.to[e];
                float nd = d + wt[e] * ws.penalty[e];
                if (nd < ws.dist[v]) {
                    if (ws.dist[v] == INF) ws.touched.push_back(v);
                    ws.dist[v] = nd; ws.parent[v] = e;
                    ws.heap.push_back({nd, v});
                    std::push_heap(ws.heap.begin(), ws.heap.end(), cmp);
                }
            }
        }
        path.clear();
        if (ws.dist[t] == INF) return false;
        for (int v = t; v != s; v = g.from[ws.parent[v]]) path.push_back(ws.parent[v]);
        std::reverse(path.begin(), path.end());
        return true;
    }

public:
    MockEngine(const Network& net, const Params& pp) : g(net), p(pp) { w[0] = w[1] = g.t0; }

    std::unique_ptr<EngineWorkspace> make_workspace() const override {
        auto ws = std::make_unique<MockWs>();
        ws->dist.assign(g.n_nodes, INF); ws->parent.assign(g.n_nodes, -1);
        ws->penalty.assign(g.n_edges, 1.f);
        return ws;
    }

    void route(int s, int t, int max_routes, EngineWorkspace& base, RouteResult& out) const override {
        auto& ws = static_cast<MockWs&>(base);
        const auto& wt = w[active];
        out.count = 0; out.version = ver;
        double best = 0;
        for (int attempt = 0; attempt < 4 && out.count < max_routes; attempt++) {
            Route& r = out.routes[out.count];
            if (!search(s, t, ws, r.edges)) break;
            double len = 0;
            for (int e : r.edges) len += wt[e];
            bool ok = true;
            if (attempt == 0) best = len;
            else {
                ok = len <= 1.25 * best;
                for (int k = 0; k < out.count && ok; k++) {
                    double shared = 0;
                    const auto& o = out.routes[k].edges;
                    for (int e : r.edges)
                        if (std::find(o.begin(), o.end(), e) != o.end()) shared += wt[e];
                    ok = shared <= 0.8 * best;
                }
            }
            for (int e : r.edges) { ws.penalty[e] *= 1.4f; ws.penalised.push_back(e); }
            if (ok) {
                r.times.clear();
                for (int e : r.edges) r.times.push_back(wt[e]);
                out.count++;
            }
        }
        for (int e : ws.penalised) ws.penalty[e] = 1.f;
        ws.penalised.clear();
    }

    void update_weights(const std::vector<int>& cnt, const std::vector<uint8_t>& closed) override {
        auto& next = w[1 - active];
        #pragma omp parallel for schedule(static)
        for (int e = 0; e < g.n_edges; e++)
            next[e] = closed[e] ? CLOSED_W
                                : (float)bpr_time(g.t0[e], (double)cnt[e] / g.nmax[e], p);
        active = 1 - active; ver++;
    }
    int version() const override { return ver; }
};
}  // namespace

std::unique_ptr<RouteEngine> make_mock_engine(const Network& net, const Params& p) {
    return std::make_unique<MockEngine>(net, p);
}
