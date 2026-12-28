#include "search.h"

#include <stdlib.h>

enum { MAX_VIAS = 32 };

// A search to every node in range produces two trees. Join their paths at via.
static bool join_paths(const Worker *w, const RoadGraph *g, Request q, Entry via,
                       Path *path, size_t *split)
{
    const EdgeId *left = w->forward.parent, *right = w->backward.parent;
    size_t count = 0;
    for (NodeId v = via.node; v != q.from; v = g->roads[left[v]].from)
        count++;
    *split = count;
    for (NodeId v = via.node; v != q.to; v = g->roads[right[v]].to)
        count++;

    EdgeId *edges = malloc(count * sizeof(EdgeId));
    if (!edges)
        return false;
    size_t i = *split;
    for (NodeId v = via.node; v != q.from; v = g->roads[left[v]].from)
        edges[--i] = left[v];
    i = *split;
    for (NodeId v = via.node; v != q.to; v = g->roads[right[v]].to)
        edges[i++] = right[v];
    *path = (Path){edges, count, via.cost};
    return true;
}

static bool on_path(const RoadGraph *g, const Path *p, NodeId node)
{
    for (size_t i = 0; i < p->count; i++)
        if (g->roads[p->edges[i]].to == node)
            return true;
    return false;
}

// Each half is already simple. A loop must cross the join.
static bool has_loop(const RoadGraph *g, const Path *p, size_t split)
{
    for (size_t i = 0; i < split; i++)
        for (size_t j = split; j < p->count; j++)
            if (g->roads[p->edges[i]].from == g->roads[p->edges[j]].to)
                return true;
    return false;
}

static bool too_similar(const Path *p, const Result *result, const TimeMs *times)
{
    for (size_t k = 0; k < result->count; k++) {
        const Path *other = &result->paths[k];
        TimeMs shared = 0;
        for (size_t i = 0; i < p->count; i++)
            for (size_t j = 0; j < other->count; j++)
                if (p->edges[i] == other->edges[j])
                    shared += times[p->edges[i]];
        // Previously accepted paths are no more expensive than this one.
        if (shared > other->cost_ms * 0.8L)
            return true;
    }
    return false;
}

// Check the largest whole-road segment within 10% of the best cost on each side.
static bool local_shortest(Worker *w, const RoadGraph *g, const TimeMs *times,
                           const Path *path, size_t split, TimeMs budget)
{
    size_t i = split, j = split;
    TimeMs left = 0, right = 0;
    while (i > 0 && times[path->edges[i - 1]] <= budget - left)
        left += times[path->edges[--i]];
    while (j < path->count && times[path->edges[j]] <= budget - right)
        right += times[path->edges[j++]];
    if (!left || !right)
        return true;

    Request segment = {g->roads[path->edges[i]].from, g->roads[path->edges[j - 1]].to};
    if (w->cch)
        return cch_distance(w->cch, w->labels, segment, NULL) == left + right;
    dijkstra(&w->local, g, times, segment, false, left + right);
    return w->local.dist[segment.to] == left + right;
}

RouteStatus alternatives(Worker *w, const RoadGraph *g, const TimeMs *times,
                         Request q, size_t max_paths, Result *result)
{
    // Allocate the extra trees only for workers that need alternatives.
    if (!w->backward.dist) {
        if (search_init(&w->backward, g) || (!w->cch && search_init(&w->local, g))) {
            search_destroy(&w->backward);
            search_destroy(&w->local);
            w->backward = (Search){0};
            w->local = (Search){0};
            return NO_MEMORY;
        }
    }

    TimeMs best = result->paths[0].cost_ms;
    TimeMs limit = best / 4 >= UINT64_MAX - best ? UINT64_MAX - 1 : best + best / 4;
    // UINT32_MAX is outside the node range, so neither search stops early.
    dijkstra(&w->forward, g, times, (Request){q.from, UINT32_MAX}, false, limit);
    dijkstra(&w->backward, g, times, (Request){q.to, UINT32_MAX}, true, limit);

    // Reuse the finished forward search's heap to rank reachable via nodes.
    Heap *vias = &w->forward.heap;
    for (size_t i = 0; i < w->forward.count; i++) {
        NodeId v = w->forward.touched[i];
        TimeMs left = w->forward.dist[v], right = w->backward.dist[v];
        if (v != q.from && right <= limit - left && !on_path(g, &result->paths[0], v))
            heap_push(vias, (Entry){v, left + right});
    }

    for (int i = 0; i < MAX_VIAS && vias->size && result->count < max_paths; i++) {
        Path path;
        size_t split;
        if (!join_paths(w, g, q, heap_pop(vias), &path, &split))
            return NO_MEMORY;
        if (has_loop(g, &path, split) || too_similar(&path, result, times) ||
            !local_shortest(w, g, times, &path, split, best / 10)) {
            free(path.edges);
            continue;
        }
        result->paths[result->count++] = path;
    }
    return ROUTE_OK;
}
