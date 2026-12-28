#include "compare.h"
#include "search.h"

#include <assert.h>
#include <stdio.h>
#include <stdlib.h>

enum { N = 20, M = 80 };

int main(void)
{
    FILE *nodes = fopen("build/compare.nodes", "w");
    FILE *roads = fopen("build/compare.roads", "w");
    assert(nodes && roads);
    srand(37);
    for (int i = 0; i < N; i++)
        fprintf(nodes, "%d %d\n", i / 5, i % 5);
    for (int i = 0; i < M; i++) {
        int a = rand() % (N - 1), b = rand() % (N - 1);
        fprintf(roads, "%d %d 10 30 1\n", a, b);
    }
    fclose(nodes);
    fclose(roads);
    RoadGraph *g = graph_load("build/compare.nodes", "build/compare.roads");
    Search ref = {0};
    assert(g && !search_init(&ref, g));
    TimeMs times[M], dist[N];
    assert(delta_distances(g, times, 0, 0, 1, dist) == -1);
    Crp *crp = crp_create(g, 3, 4);
    assert(crp);
    TimeMs deltas[] = {1, 15, 100, UINT64_MAX};
    for (int round = 0; round < 8; round++) {
        if (round == 0) {
            for (int i = 0; i < M; i++)
                times[i] = rand() % 6 ? (TimeMs)(rand() % 50 + 1) : UINT64_MAX;
            times[0] = UINT64_MAX - 2;
            assert(crp_distance(crp, times, (Request){0, 0}) == UINT64_MAX);
            Update first = {0, times[0]};
            crp_customize(crp, times, &first, 1);
        } else {
            Update changes[12];
            for (int i = 0; i < 12; i++) {
                EdgeId id = (round * 11 + i) % M;
                times[id] = i % 3 ? (TimeMs)(rand() % 50 + 1) : UINT64_MAX;
                changes[i] = (Update){id, times[id]};
            }
            crp_customize(crp, times, changes, 12);
        }
        for (NodeId from = 0; from < N; from++) {
            dijkstra(&ref, g, times, (Request){from, UINT32_MAX}, false, UINT64_MAX);
            for (NodeId to = 0; to < N; to++)
                assert(crp_distance(crp, times, (Request){from, to}) == ref.dist[to]);
            for (int k = 0; k < 4; k++) {
                assert(!delta_distances(g, times, from, deltas[k], round % 2 ? 4 : 1, dist));
                for (int i = 0; i < N; i++)
                    assert(ref.dist[i] == dist[i]);
            }
        }
    }
    crp_destroy(crp);
    search_destroy(&ref);
    graph_destroy(g);
    puts("Delta-stepping and CRP distances match Dijkstra");
}
