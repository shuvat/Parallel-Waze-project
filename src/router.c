#include "search.h"

#include <omp.h>
#include <stdlib.h>
#include <string.h>

struct Router {
    const RoadGraph *graph;
    TimeMs *times, *next;
    uint64_t version;
    int worker_count;
    Worker *workers;
    Cch *cch;
};

Router *router_create(const RoadGraph *graph, int workers)
{
    if (!graph || workers < 1)
        return NULL;
    Router *r = calloc(1, sizeof(Router));
    if (!r)
        return NULL;
    r->graph = graph;
    r->times = malloc(graph->edge_count * sizeof(TimeMs));
    r->next = malloc(graph->edge_count * sizeof(TimeMs));
    r->workers = calloc(workers, sizeof(Worker));
    if ((graph->edge_count && (!r->times || !r->next)) || !r->workers) {
        router_destroy(r);
        return NULL;
    }
    r->worker_count = workers;
    for (int i = 0; i < workers; i++) {
        if (search_init(&r->workers[i].forward, graph)) {
            router_destroy(r);
            return NULL;
        }
    }
    for (size_t i = 0; i < graph->edge_count; i++)
        r->times[i] = graph->roads[i].free_flow_ms;
    return r;
}

int router_enable_cch(Router *r)
{
    if (!r)
        return -1;
    if (r->cch)
        return 0;
    Cch *cch = cch_build(r->graph);
    if (!cch)
        return -1;
    for (int i = 0; i < r->worker_count; i++) {
        r->workers[i].labels = malloc(2 * cch->count * sizeof(Label));
        if (!r->workers[i].labels) {
            for (int j = 0; j < i; j++) {
                free(r->workers[j].labels);
                r->workers[j].labels = NULL;
            }
            cch_destroy(cch);
            return -1;
        }
    }
    cch_customize(cch, r->graph, r->times, r->worker_count);
    r->cch = cch;
    for (int i = 0; i < r->worker_count; i++)
        r->workers[i].cch = cch;
    return 0;
}

void router_destroy(Router *r)
{
    if (!r)
        return;
    for (int i = 0; i < r->worker_count; i++) {
        search_destroy(&r->workers[i].forward);
        search_destroy(&r->workers[i].backward);
        search_destroy(&r->workers[i].local);
        free(r->workers[i].labels);
        free(r->workers[i].on_fastest);
    }
    cch_destroy(r->cch);
    free(r->workers);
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

    if (r->cch)
        cch_update(r->cch, r->graph, r->next, changes, n, r->worker_count);
    TimeMs *old = r->times;
    r->times = r->next;
    r->next = old;
    r->version++;
    return 0;
}

static Result route_one(const Router *r, Worker *worker, Request q, size_t max_paths)
{
    const RoadGraph *g = r->graph;
    Result result = {.version = r->version};
    if (q.from >= g->node_count || q.to >= g->node_count) {
        result.status = BAD_NODE;
        return result;
    }
    if (r->cch) {
        result.status = cch_query(r->cch, worker->labels, q, &result.paths[0]);
    } else {
        dijkstra(&worker->forward, g, r->times, q, false, UINT64_MAX);
        result.status = build_path(&worker->forward, g, q, &result.paths[0]);
    }
    if (result.status != ROUTE_OK)
        return result;

    result.count = 1;
    if (max_paths > 1 && q.from != q.to) {
        result.status = alternatives(worker, g, r->times, q, max_paths, &result);
        if (result.status == NO_MEMORY) {
            result_destroy(&result);
            return (Result){.version = r->version, .status = NO_MEMORY};
        }
    }
    return result;
}

int router_batch(Router *r, const Request *requests, size_t n,
                 size_t max_paths, Result *out)
{
    if (!r || max_paths < 1 || max_paths > 3 || (n && (!requests || !out)))
        return -1;
    if (r->worker_count == 1 || n < 2) {
        for (size_t i = 0; i < n; i++)
            out[i] = route_one(r, &r->workers[0], requests[i], max_paths);
        return 0;
    }

    // Each thread owns its search data. Only the graph and costs are shared.
    #pragma omp parallel for num_threads(r->worker_count) schedule(runtime)
    for (size_t i = 0; i < n; i++) {
        Worker *worker = &r->workers[omp_get_thread_num()];
        out[i] = route_one(r, worker, requests[i], max_paths);
    }
    return 0;
}

int router_query(Router *r, int worker, Request request, size_t max_paths, Result *out)
{
    if (!r || worker < 0 || worker >= r->worker_count || max_paths < 1 || max_paths > 3 || !out)
        return -1;
    *out = route_one(r, &r->workers[worker], request, max_paths);
    return 0;
}

void result_destroy(Result *result)
{
    for (size_t i = 0; i < result->count; i++)
        free(result->paths[i].edges);
    *result = (Result){0};
}
