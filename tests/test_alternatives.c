#include "routing.h"

#include <assert.h>
#include <stdio.h>

static void test_diamond(int use_cch)
{
    RoadGraph *g = graph_load("data/diamond.nodes", "data/diamond.roads");
    Router *r = router_create(g, 1);
    Request q = {0, 3};
    if (use_cch)
        assert(!router_enable_cch(r));
    Result before, after;
    assert(!router_batch(r, &q, 1, 3, &before));
    assert(before.count == 2 && before.paths[1].cost_ms == 12000);
    assert(before.paths[1].edges[0] == 2 && before.paths[1].edges[1] == 3);
    assert(!router_update(r, &(Update){1, 20000}, 1));
    assert(!router_batch(r, &q, 1, 3, &after));
    assert(after.count == 1 && after.paths[0].cost_ms == 12000);
    assert(before.version == 0 && before.paths[0].cost_ms == 10000);
    assert(before.paths[0].edges[0] == 0 && before.paths[0].edges[1] == 1);
    result_destroy(&before);
    result_destroy(&after);
    assert(router_batch(r, &q, 1, 4, &before) == -1);
    assert(router_batch(r, &q, 1, 0, &before) == -1);
    router_destroy(r);
    graph_destroy(g);
}

static void test_choices(const char *roads, size_t expected)
{
    FILE *file = fopen("build/choices.roads", "w");
    assert(file);
    fputs(roads, file);
    fclose(file);
    RoadGraph *g = graph_load("data/diamond.nodes", "build/choices.roads");
    Router *r = router_create(g, 1);
    Request q = {0, 3};
    for (size_t limit = 1; limit <= 3; limit++) {
        Result result;
        assert(!router_batch(r, &q, 1, limit, &result));
        assert(result.count == (expected < limit ? expected : limit));
        for (size_t i = 0; i < result.count; i++) {
            Path path = result.paths[i];
            NodeId v = 0;
            TimeMs cost = 0;
            for (size_t j = 0; j < path.count; j++) {
                const Road *road = graph_edge(g, path.edges[j]);
                assert(road && road->from == v);
                cost += road->free_flow_ms;
                v = road->to;
            }
            assert(v == 3 && cost == path.cost_ms);
        }
        result_destroy(&result);
    }
    router_destroy(r);
    graph_destroy(g);
}

int main(void)
{
    test_diamond(0);
    test_diamond(1);
    // Two distinct alternatives, one exactly at the 25% detour limit.
    test_choices("0 3 100 36 1\n0 1 50 36 1\n1 3 60 36 1\n"
                 "0 2 60 36 1\n2 3 65 36 1\n", 3);
    // Returning to a previously visited node creates a loop.
    test_choices("0 1 40 36 1\n1 3 60 36 1\n1 2 2 36 1\n2 1 2 36 1\n", 1);
    // More than 80% shared travel time.
    test_choices("0 1 90 36 1\n1 3 10 36 1\n1 2 5 36 1\n2 3 6 36 1\n", 1);
    puts("Alternative route tests passed");
}
