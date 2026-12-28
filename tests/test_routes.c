#include "routing.h"

#include <assert.h>
#include <stdio.h>

static void check_path(const Result *result, uint64_t version, TimeMs cost,
                       EdgeId first, EdgeId second)
{
    assert(result->status == ROUTE_OK && result->version == version);
    assert(result->count == 1);
    Path path = result->paths[0];
    assert(path.count == 2 && path.cost_ms == cost);
    assert(path.edges[0] == first && path.edges[1] == second);
}

static void check_round(Router *r, uint64_t version, TimeMs cost, EdgeId a, EdgeId b)
{
    Request requests[] = {{0, 3}, {3, 0}, {1, 1}, {0, 4}};
    Result out[4];
    assert(!router_batch(r, requests, 4, 1, out));
    check_path(&out[0], version, cost, a, b);
    assert(out[1].status == UNREACHABLE && !out[1].count);
    assert(out[2].status == ROUTE_OK && out[2].count == 1);
    assert(!out[2].paths[0].count && !out[2].paths[0].cost_ms);
    assert(out[3].status == BAD_NODE && !out[3].count);
    for (int i = 0; i < 4; i++) {
        assert(out[i].version == version);
        result_destroy(&out[i]);
    }
}

int main(void)
{
    RoadGraph *g = graph_load("data/diamond.nodes", "data/diamond.roads");
    Router *r = router_create(g, 1);
    assert(r);
    check_round(r, 0, 10000, 0, 1);
    assert(!router_update(r, &(Update){1, 20000}, 1));
    check_round(r, 1, 12000, 2, 3);
    assert(!router_update(r, &(Update){1, 5000}, 1));
    check_round(r, 2, 10000, 0, 1);

    assert(!router_update(r, NULL, 0));
    assert(router_update(r, (Update[]){{0, 1}, {0, 2}}, 2) == -1);
    assert(router_update(r, (Update[]){{0, 1}, {4, 2}}, 2) == -1);
    assert(router_update(r, &(Update){0, 0}, 1) == -1);
    check_round(r, 2, 10000, 0, 1);

    assert(!router_update(r, &(Update){1, UINT64_MAX}, 1));
    check_round(r, 3, 12000, 2, 3);
    assert(!router_update(r, &(Update){2, UINT64_MAX - 1}, 1));
    Request q = {0, 3};
    Result out;
    assert(!router_batch(r, &q, 1, 1, &out) && out.status == UNREACHABLE);
    result_destroy(&out);
    router_destroy(r);
    graph_destroy(g);

    g = graph_load("data/diamond.nodes", "data/parallel.roads");
    r = router_create(g, 1);
    assert(r);
    check_round(r, 0, 10000, 2, 0);
    assert(!router_update(r, &(Update){2, UINT64_MAX}, 1));
    check_round(r, 1, 10000, 3, 4);
    router_destroy(r);
    graph_destroy(g);
    puts("Routing tests passed");
}
