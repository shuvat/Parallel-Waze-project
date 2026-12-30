#include "cch.h"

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

static void test_local_segment(void)
{
    FILE *nodes = fopen("build/local.nodes", "w");
    FILE *roads = fopen("build/local.roads", "w");
    assert(nodes && roads);
    fputs("0 0\n0 1\n0 2\n0 3\n0 4\n", nodes);
    // Via 1 is considered first. Both 5 m roads fit in the local window.
    fputs("0 3 100 36 1\n0 2 45 36 1\n2 1 5 36 1\n"
          "1 4 5 36 1\n4 3 50 36 1\n", roads);
    fclose(nodes);
    fclose(roads);
    RoadGraph *g = graph_load("build/local.nodes", "build/local.roads");
    assert(g);
    Cch *hierarchy = cch_build(g);
    assert(hierarchy);
    TimeMs times[] = {10000, 4500, 500, 500, 5000};
    Label labels[10];
    cch_customize(hierarchy, g, times, 1);
    assert(cch_distance(hierarchy, labels, (Request){2, 4}, NULL) == 1000);
    assert(cch_distance(hierarchy, labels, (Request){4, 2}, NULL) == UINT64_MAX);
    cch_destroy(hierarchy);
    Router *r = router_create(g, 1);
    assert(r);
    Request q = {0, 3};
    for (int i = 0; i < 2; i++) {
        if (i)
            assert(!router_enable_cch(r));
        Result out;
        assert(!router_batch(r, &q, 1, 3, &out));
        assert(out.count == 2 && out.paths[1].cost_ms == 10500);
        result_destroy(&out);
    }
    router_destroy(r);
    graph_destroy(g);
}

// Forty junctions on one side street all give the same second path. They must not
// use up the candidate limit before the third path is found.
static void test_bends(void)
{
    enum { BENDS = 40 };
    Junction nodes[BENDS + 3] = {0};
    Road roads[BENDS + 4];
    size_t n = 0;
    roads[n++] = (Road){0, 1, 100, 1, 10000};
    for (NodeId i = 0; i <= BENDS; i++)
        roads[n++] = (Road){i ? i + 1 : 0, i < BENDS ? i + 2 : 1, 2.5, 1, 250};
    roads[n++] = (Road){0, BENDS + 2, 60, 1, 6000};
    roads[n++] = (Road){BENDS + 2, 1, 62, 1, 6200};
    assert(!graph_create(nodes, 1, roads, n) && !graph_create(nodes, 0, roads, 0));
    RoadGraph *g = graph_create(nodes, BENDS + 3, roads, n);
    assert(g);
    for (int use_cch = 0; use_cch < 2; use_cch++) {
        Router *r = router_create(g, 1);
        assert(r && (!use_cch || !router_enable_cch(r)));
        Result out;
        assert(!router_batch(r, &(Request){0, 1}, 1, 3, &out));
        assert(out.count == 3 && out.paths[0].cost_ms == 10000);
        assert(out.paths[1].cost_ms == 10250 && out.paths[2].cost_ms == 12200);
        result_destroy(&out);
        router_destroy(r);
    }
    graph_destroy(g);
}

int main(void)
{
    test_bends();
    test_local_segment();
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
