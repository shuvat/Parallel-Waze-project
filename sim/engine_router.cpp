// Connects the simulation to the C routing library.
//   - every thread queries with its own router worker (router_query);
//   - at the end of a round, only roads whose travel time changed are sent, so that the
//     library can refresh a part of its CCH.
#include "engine.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>
#include "routing.h"

namespace {
struct Worker : EngineWorkspace { int id = 0; };

class RouterEngine : public RouteEngine {
    const Network& g;
    Params p;
    RoadGraph* graph = nullptr;
    Router* router = nullptr;
    std::vector<TimeMs> free_flow, sent, now;
    std::vector<Update> changes;
    int workers, ver = 0;
    mutable int next_worker = 0;

public:
    RouterEngine(const Network& net, const Params& pp, bool cch, int threads)
        : g(net), p(pp), workers(threads) {
        std::vector<Junction> nodes(g.n_nodes);
        std::vector<Road> roads(g.n_edges);
        for (int v = 0; v < g.n_nodes; v++) nodes[v] = {g.y[v] / 111320.0, g.x[v] / 111320.0};
        for (int e = 0; e < g.n_edges; e++) {
            free_flow.push_back((TimeMs)std::max(1L, std::lround(g.t0[e] * 1000.0)));
            roads[e] = {(NodeId)g.from[e], (NodeId)g.to[e], g.length[e], (uint32_t)g.nmax[e], free_flow[e]};
        }
        graph = graph_create(nodes.data(), nodes.size(), roads.data(), roads.size());
        router = graph ? router_create(graph, workers) : nullptr;
        if (!router || (cch && router_enable_cch(router))) {
            router_destroy(router);
            graph_destroy(graph);
            throw std::runtime_error("cannot create the router");
        }
        sent = now = free_flow;
    }
    ~RouterEngine() override { router_destroy(router); graph_destroy(graph); }
    RouterEngine(const RouterEngine&) = delete;
    RouterEngine& operator=(const RouterEngine&) = delete;

    std::unique_ptr<EngineWorkspace> make_workspace() const override {
        if (next_worker >= workers) throw std::runtime_error("more threads than router workers");
        auto w = std::make_unique<Worker>();
        w->id = next_worker++;
        return w;
    }

    void route(int s, int t, int max_routes, EngineWorkspace& ws, RouteResult& out) const override {
        Result r;
        if (router_query(router, static_cast<Worker&>(ws).id, {(NodeId)s, (NodeId)t}, (size_t)max_routes, &r) ||
            r.status == NO_MEMORY || r.status == BAD_NODE) {
            fprintf(stderr, "routing library failed for %d -> %d\n", s, t);
            abort();
        }
        out.version = ver;
        out.count = (int)r.count;           // 0 when closures leave no way through
        for (int k = 0; k < out.count; k++) {
            const Path& path = r.paths[k];
            out.routes[k].edges.assign(path.edges, path.edges + path.count);
            out.routes[k].times.clear();
            for (size_t i = 0; i < path.count; i++)
                out.routes[k].times.push_back((float)(sent[path.edges[i]] / 1000.0));
        }
        result_destroy(&r);
    }

    void update_weights(const std::vector<int>& cnt, const std::vector<uint8_t>& closed) override {
        #pragma omp parallel for schedule(static) num_threads(workers)
        for (int e = 0; e < g.n_edges; e++)
            now[e] = closed[e] ? UINT64_MAX : (TimeMs)std::llround(
                bpr_time((double)free_flow[e], (double)cnt[e] / g.nmax[e], p));
        changes.clear();
        for (int e = 0; e < g.n_edges; e++)
            if (now[e] != sent[e]) changes.push_back({(EdgeId)e, now[e]});
        if (router_update(router, changes.data(), changes.size())) {
            fprintf(stderr, "routing library rejected an update\n");
            abort();
        }
        sent = now;
        ver++;                              // one version per round, even without changes
    }
    int version() const override { return ver; }
};
}  // namespace

std::unique_ptr<RouteEngine> make_router_engine(const Network& net, const Params& p, bool cch, int workers) {
    return std::make_unique<RouterEngine>(net, p, cch, workers);
}
