#include "trips.h"

#include <assert.h>
#include <stdio.h>

static TimeMs cost_at(EdgeId id, TimeMs entry, void *context)
{
    const TimeMs *closure = context;
    if (id == 1 && entry >= *closure)
        return UINT64_MAX;
    return 5000;
}

int main(void)
{
    RoadGraph *g = graph_load("data/trips.nodes", "data/trips.roads");
    Router *r = router_create(g, 2);
    assert(r);
    Request q;
    assert(request_after_edge(g, 5, 3, &q) == -1);
    assert(request_after_edge(g, 4, 5, &q) == -1);
    assert(!request_after_edge(g, 4, 3, &q) && q.from == 0 && q.to == 3);
    Result options;
    assert(!router_batch(r, &q, 1, 3, &options) && options.count == 2);
    Path chosen;
    assert(result_take_path(&options, 2, &chosen) == -1);
    assert(!result_take_path(&options, 0, &chosen));
    assert(options.count == 1 && options.paths[0].edges[0] == 2);
    result_destroy(&options);
    TimeMs closure = 8000;
    assert(path_arrival_ms(&chosen, 2999, cost_at, &closure) == 12999);
    assert(path_arrival_ms(&chosen, 3000, cost_at, &closure) == UINT64_MAX);
    assert(path_arrival_ms(&chosen, UINT64_MAX - 2, cost_at, &closure) == UINT64_MAX);
    path_destroy(&chosen);
    assert(!request_after_edge(g, 1, 3, &q));
    assert(!router_batch(r, &q, 1, 1, &options));
    assert(!result_take_path(&options, 0, &chosen));
    assert(result_take_path(&options, 0, &chosen) == -1);
    assert(!chosen.count && path_arrival_ms(&chosen, 2000, cost_at, &closure) == 2000);
    result_destroy(&options);
    path_destroy(&chosen);
    router_destroy(r);
    graph_destroy(g);
    puts("Trip handoff tests passed");
}
