#include "cch.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

enum { N = 24, M = 80, PAIRS = N * N };

static RoadGraph *make_map(void)
{
    FILE *nodes = fopen("build/cch.nodes", "w");
    FILE *roads = fopen("build/cch.roads", "w");
    assert(nodes && roads);
    for (int i = 0; i < N; i++)
        fprintf(nodes, "%d 0\n", i);
    // Leave the last node isolated. Allow parallel roads and self-loops.
    for (int i = 0; i < M; i++)
        fprintf(roads, "%d %d 50 36 10\n", rand() % (N - 1), rand() % (N - 1));
    fclose(nodes);
    fclose(roads);
    return graph_load("build/cch.nodes", "build/cch.roads");
}

static void compare_all(const RoadGraph *g, Router *ref, Router *fast, const TimeMs *times)
{
    Request requests[PAIRS];
    Result a[PAIRS], b[PAIRS];
    for (int i = 0; i < PAIRS; i++)
        requests[i] = (Request){i / N, i % N};
    assert(!router_batch(ref, requests, PAIRS, 1, a));
    assert(!router_batch(fast, requests, PAIRS, 1, b));
    for (int i = 0; i < PAIRS; i++) {
        assert(a[i].status == b[i].status && a[i].version == b[i].version);
        assert(a[i].count == b[i].count);
        if (a[i].status == ROUTE_OK) {
            Path p = b[i].paths[0];
            assert(p.cost_ms == a[i].paths[0].cost_ms && p.count < N);
            NodeId v = requests[i].from;
            TimeMs cost = 0;
            for (size_t j = 0; j < p.count; j++) {
                const Road *edge = graph_edge(g, p.edges[j]);
                assert(edge && edge->from == v && times[p.edges[j]] < UINT64_MAX - cost);
                v = edge->to;
                cost += times[p.edges[j]];
            }
            assert(v == requests[i].to && cost == p.cost_ms);
        }
        result_destroy(&a[i]);
        result_destroy(&b[i]);
    }
}

static void check_partial(void)
{
    // Three disconnected pairs make the affected subtree unambiguous.
    FILE *nodes = fopen("build/pairs.nodes", "w");
    FILE *roads = fopen("build/pairs.roads", "w");
    assert(nodes && roads);
    for (int i = 0; i < 6; i++)
        fprintf(nodes, "%d 0\n", i);
    for (int i = 0; i < 6; i += 2)
        fprintf(roads, "%d %d 50 36 10\n", i, i + 1);
    fclose(nodes);
    fclose(roads);
    RoadGraph *g = graph_load("build/pairs.nodes", "build/pairs.roads");
    assert(g);
    Cch *cch = cch_build(g);
    assert(cch);
    TimeMs times[] = {5000, 5000, 5000};
    cch_customize(cch, g, times, 2);
    Update change = {1, UINT64_MAX};
    times[1] = change.time_ms;
    assert(cch_update(cch, g, times, &change, 1, 2) == 2);
    assert(cch->direct[1]->cost == UINT64_MAX && cch->direct[0]->cost == 5000);
    times[1] = change.time_ms = 4000;
    assert(cch_update(cch, g, times, &change, 1, 2) == 2);
    assert(cch->direct[1]->cost == 4000);
    cch_destroy(cch);
    graph_destroy(g);
}

int main(void)
{
    check_partial();
    srand(42);
    for (int map = 0; map < 8; map++) {
        RoadGraph *g = make_map();
        Router *ref = router_create(g, 1);
        Router *fast = router_create(g, 4);
        assert(ref && fast && !router_enable_cch(fast));
        TimeMs times[M];
        for (int i = 0; i < M; i++)
            times[i] = graph_edge(g, i)->free_flow_ms;
        compare_all(g, ref, fast, times);
        for (int round = 0; round < 20; round++) {
            int count = round < 10 ? M : 1;
            Update updates[M];
            for (int i = 0; i < count; i++) {
                int id = count == M ? i : (round / 2) % M;
                times[id] = rand() % 5 == 0 ? UINT64_MAX : (TimeMs)(rand() % 10000 + 1);
                updates[i] = (Update){id, times[id]};
            }
            assert(!router_update(ref, updates, count));
            assert(!router_update(fast, updates, count));
            compare_all(g, ref, fast, times);
        }
        router_destroy(ref);
        router_destroy(fast);
        graph_destroy(g);
    }
    puts("CCH matches Dijkstra on all 96,768 requests");
}
