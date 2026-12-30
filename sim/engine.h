// The interface between the two halves of the project.
// The simulation only ever talks to RouteEngine. engine_router.cpp connects it to the C
// routing library (include/routing.h).
#pragma once
#include <cstdint>
#include <memory>
#include <vector>
#include "network.h"

struct Route {
    std::vector<int> edges;
    std::vector<float> times;    // estimated time per edge, current weights
};

struct RouteResult {
    int count = 0;               // 0..3: shortest route, then admissible alternatives
    Route routes[3];
    int version = 0;             // weights version used
};

// Private per-thread scratch memory. Each engine derives its own.
struct EngineWorkspace { virtual ~EngineWorkspace() = default; };

class RouteEngine {
public:
    virtual ~RouteEngine() = default;
    virtual std::unique_ptr<EngineWorkspace> make_workspace() const = 0;
    // Must be callable from many threads at once, each with its own workspace.
    // max_routes = 1 skips the search for alternatives, which costs most of the time.
    virtual void route(int src, int dst, int max_routes, EngineWorkspace& ws, RouteResult& out) const = 0;
    // Called once at the end of a routing round, never at the same time as route().
    virtual void update_weights(const std::vector<int>& vehicles_on_edge,
                                const std::vector<uint8_t>& closed) = 0;
    virtual int version() const = 0;
};

// The routing library, with its CCH or its Dijkstra. `workers` = most threads that will query.
std::unique_ptr<RouteEngine> make_router_engine(const Network& net, const Params& p, bool cch, int workers);
// Small independent engine, kept to cross-check the real one: Dijkstra + penalty alternatives.
std::unique_ptr<RouteEngine> make_mock_engine(const Network& net, const Params& p);
