#include "graph.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

static RoadGraph *load_roads(const char *text)
{
    FILE *file = fopen("build/test.roads", "w");
    assert(file);
    fputs(text, file);
    fclose(file);
    return graph_load("data/diamond.nodes", "build/test.roads");
}

int main(void)
{
    RoadGraph *g = graph_load("data/diamond.nodes", "data/diamond.roads");
    assert(g && graph_node_count(g) == 4 && graph_edge_count(g) == 4);
    assert(graph_node(g, 0)->lat == 32 && !graph_node(g, 4));
    assert(graph_edge(g, 0)->free_flow_ms == 5000);
    assert(graph_edge(g, 2)->free_flow_ms == 6000);
    assert(graph_edge(g, 2)->capacity_vehicles == 12 && !graph_edge(g, 4));

    size_t out[] = {0, 2, 3, 4, 4}, in[] = {0, 0, 1, 2, 4};
    EdgeId ids[] = {0, 2, 1, 3};
    assert(!memcmp(g->outgoing.offset, out, sizeof(out)));
    assert(!memcmp(g->incoming.offset, in, sizeof(in)));
    assert(!memcmp(g->outgoing.ids, ids, sizeof(ids)));
    assert(!memcmp(g->incoming.ids, ids, sizeof(ids)));
    graph_destroy(g);

    g = graph_load("data/diamond.nodes", "data/parallel.roads");
    EdgeId out_ids[] = {1, 2, 3, 0, 4, 5}, in_ids[] = {1, 2, 5, 3, 0, 4};
    assert(g && !memcmp(g->outgoing.ids, out_ids, sizeof(out_ids)));
    assert(!memcmp(g->incoming.ids, in_ids, sizeof(in_ids)));
    graph_destroy(g);

    g = load_roads("0 1 1 7 1\n0 1 2 7 2");
    assert(g && graph_edge(g, 0)->free_flow_ms == 515);
    assert(g->outgoing.ids[1] == 1 && g->incoming.ids[1] == 1);
    graph_destroy(g);
    g = load_roads("");
    assert(g && graph_edge_count(g) == 0);
    graph_destroy(g);

    assert(!load_roads("0 4 1 1 1"));
    assert(!load_roads("0 1 1 0 1"));
    assert(!load_roads("0 1 1 1 -2"));
    assert(!load_roads("0 1 nan 2 3"));
    assert(!load_roads("0 1 1\n2 3 4"));
    assert(!load_roads("0 1 1 1 1 extra"));
    assert(!graph_load("build/missing.nodes", "data/diamond.roads"));
    puts("Graph tests passed");
}
