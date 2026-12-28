#include "search.h"

#include <stdlib.h>
#include <string.h>

struct Router {
    const RoadGraph *graph;
    TimeMs *times, *next;
    uint64_t version;
    Worker worker;
};

Router *router_create(const RoadGraph *graph, int workers)
{
    if (!graph || workers != 1)
        return NULL;
    Router *r = calloc(1, sizeof(Router));
    if (!r)
        return NULL;
    r->graph = graph;
    r->times = malloc(graph->edge_count * sizeof(TimeMs));
    r->next = malloc(graph->edge_count * sizeof(TimeMs));
    if ((graph->edge_count && (!r->times || !r->next)) ||
        search_init(&r->worker.forward, graph) != 0) {
        router_destroy(r);
        return NULL;
    }
    for (size_t i = 0; i < graph->edge_count; i++)
        r->times[i] = graph->roads[i].free_flow_ms;
    return r;
}

void router_destroy(Router *r)
{
    if (!r)
        return;
    search_destroy(&r->worker.forward);
    search_destroy(&r->worker.backward);
    search_destroy(&r->worker.local);
    free(r->times);
    free(r->next);
    free(r);
}

int router_update(Router *r, const Update *changes, size_t n)
{
    if (!r || n > r->graph->edge_count || (n && !changes))
        return -1;
    if (!n)
        return 0;

    memcpy(r->next, r->times, r->graph->edge_count * sizeof(TimeMs));
    // Zero is not a valid time. Use it to detect repeated IDs in this update.
    for (size_t i = 0; i < n; i++) {
        EdgeId id = changes[i].edge;
        if (id >= r->graph->edge_count || !changes[i].time_ms || !r->next[id])
            return -1;
        r->next[id] = 0;
    }
    for (size_t i = 0; i < n; i++)
        r->next[changes[i].edge] = changes[i].time_ms;

    TimeMs *old = r->times;
    r->times = r->next;
    r->next = old;
    r->version++;
    return 0;
}

int router_batch(Router *r, const Request *requests, size_t n,
                 size_t max_paths, Result *out)
{
    if (!r || max_paths < 1 || max_paths > 3 || (n && (!requests || !out)))
        return -1;
    const RoadGraph *g = r->graph;
    for (size_t i = 0; i < n; i++) {
        Request q = requests[i];
        out[i] = (Result){.version = r->version};
        if (q.from >= g->node_count || q.to >= g->node_count) {
            out[i].status = BAD_NODE;
            continue;
        }
        dijkstra(&r->worker.forward, g, r->times, q, false, UINT64_MAX);
        out[i].status = build_path(&r->worker.forward, g, q, &out[i].paths[0]);
        if (out[i].status != ROUTE_OK)
            continue;
        out[i].count = 1;
        if (max_paths > 1 && q.from != q.to) {
            out[i].status = alternatives(&r->worker, g, r->times, q, max_paths, &out[i]);
            if (out[i].status == NO_MEMORY) {
                result_destroy(&out[i]);
                out[i] = (Result){.version = r->version, .status = NO_MEMORY};
            }
        }
    }
    return 0;
}

void result_destroy(Result *result)
{
    for (size_t i = 0; i < result->count; i++)
        free(result->paths[i].edges);
    *result = (Result){0};
}
