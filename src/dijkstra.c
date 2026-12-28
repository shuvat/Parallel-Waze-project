#include "search.h"

#include <stdlib.h>

int search_init(Search *s, const RoadGraph *g)
{
    s->dist = malloc(g->node_count * sizeof(TimeMs));
    s->parent = malloc(g->node_count * sizeof(EdgeId));
    s->touched = malloc(g->node_count * sizeof(NodeId));
    // One push for the source and at most one per relaxed road.
    s->heap.items = malloc((g->edge_count + 1) * sizeof(Entry));
    if (!s->dist || !s->parent || !s->touched || !s->heap.items)
        return -1;
    for (size_t i = 0; i < g->node_count; i++)
        s->dist[i] = UINT64_MAX;
    return 0;
}

void search_destroy(Search *s)
{
    free(s->dist);
    free(s->parent);
    free(s->touched);
    free(s->heap.items);
}

void dijkstra(Search *s, const RoadGraph *g, const TimeMs *times,
              Request request, bool reverse, TimeMs limit)
{
    // Clear only the nodes visited by the previous query.
    for (size_t i = 0; i < s->count; i++)
        s->dist[s->touched[i]] = UINT64_MAX;
    s->count = 0;
    s->heap.size = 0;
    s->dist[request.from] = 0;
    s->touched[s->count++] = request.from;
    heap_push(&s->heap, (Entry){request.from, 0});

    const Adjacency *adj = reverse ? &g->incoming : &g->outgoing;
    while (s->heap.size) {
        Entry current = heap_pop(&s->heap);
        NodeId u = current.node;
        if (current.cost != s->dist[u])
            continue;
        if (u == request.to)
            break;

        for (size_t i = adj->offset[u]; i < adj->offset[u + 1]; i++) {
            EdgeId edge = adj->ids[i];
            NodeId v = reverse ? g->roads[edge].from : g->roads[edge].to;
            if (times[edge] >= UINT64_MAX - current.cost)
                continue; // Closed road or an unrepresentable path cost.
            TimeMs cost = current.cost + times[edge];
            if (cost <= limit && cost < s->dist[v]) {
                if (s->dist[v] == UINT64_MAX)
                    s->touched[s->count++] = v;
                s->dist[v] = cost;
                s->parent[v] = edge;
                heap_push(&s->heap, (Entry){v, cost});
            }
        }
    }
}

RouteStatus build_path(const Search *s, const RoadGraph *g, Request request, Path *path)
{
    if (s->dist[request.to] == UINT64_MAX)
        return UNREACHABLE;
    if (request.from == request.to)
        return ROUTE_OK;

    size_t count = 0;
    for (NodeId v = request.to; v != request.from; v = g->roads[s->parent[v]].from)
        count++;
    EdgeId *edges = malloc(count * sizeof(EdgeId));
    if (!edges)
        return NO_MEMORY;
    *path = (Path){edges, count, s->dist[request.to]};
    for (NodeId v = request.to; v != request.from; v = g->roads[s->parent[v]].from)
        edges[--count] = s->parent[v];
    return ROUTE_OK;
}
