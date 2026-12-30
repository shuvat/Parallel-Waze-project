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

static void mark_path(const RoadGraph *g, const Path *p, bool *marks, bool value)
{
    marks[g->roads[p->edges[0]].from] = value;
    for (size_t i = 0; i < p->count; i++)
        marks[g->roads[p->edges[i]].to] = value;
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
        TimeMs shorter = other->cost_ms < p->cost_ms ? other->cost_ms : p->cost_ms;
        if (shared > shorter * 0.8L)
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

// Both trees use the same road out of v, so the next junction gives the same path.
// Such a chain is the "plateau" of Abraham et al. Its last junction represents it.
static bool same_path_as_next(const Worker *w, const RoadGraph *g, NodeId v, NodeId target)
{
    if (v == target)
        return false;
    EdgeId road = w->backward.parent[v];
    NodeId next = g->roads[road].to;
    return next != target && w->forward.dist[next] != UINT64_MAX &&
           w->forward.parent[next] == road;
}

// Time that the path through v spends on the fastest path. In each tree, v's branch
// follows the fastest path up to one junction and then leaves it. The marked
// origin and destination end the two walks.
static TimeMs shared_time(const Worker *w, const RoadGraph *g, NodeId v)
{
    NodeId a = v, b = v;
    while (!w->on_fastest[a])
        a = g->roads[w->forward.parent[a]].from;
    while (!w->on_fastest[b])
        b = g->roads[w->backward.parent[b]].to;
    return w->forward.dist[a] + w->backward.dist[b];
}

RouteStatus alternatives(Worker *w, const RoadGraph *g, const TimeMs *times,
                         Request q, size_t max_paths, Result *result)
{
    // Allocate the extra trees only for workers that need alternatives.
    if (!w->backward.dist) {
        w->on_fastest = calloc(g->node_count, sizeof(bool));
        if (!w->on_fastest || search_init(&w->backward, g) ||
            (!w->cch && search_init(&w->local, g))) {
            free(w->on_fastest);
            w->on_fastest = NULL;
            search_destroy(&w->backward);
            search_destroy(&w->local);
            w->backward = (Search){0};
            w->local = (Search){0};
            return NO_MEMORY;
        }
    }

    TimeMs best = result->paths[0].cost_ms;
    if (best > UINT64_MAX / 8)
        return ROUTE_OK; // The ranking below would overflow.
    TimeMs limit = best + best / 4;
    // UINT32_MAX is outside the node range, so neither search stops early.
    dijkstra(&w->forward, g, times, (Request){q.from, UINT32_MAX}, false, limit);
    dijkstra(&w->backward, g, times, (Request){q.to, UINT32_MAX}, true, limit);

    // Reuse the finished forward search's heap to rank reachable via nodes.
    Heap *vias = &w->forward.heap;
    mark_path(g, &result->paths[0], w->on_fastest, true);
    for (size_t i = 0; i < w->forward.count; i++) {
        NodeId v = w->forward.touched[i];
        TimeMs left = w->forward.dist[v], right = w->backward.dist[v];
        if (w->on_fastest[v] || right > limit - left || same_path_as_next(w, g, v, q.to))
            continue;
        // Prefer short paths that also leave the fastest path early.
        TimeMs shared = shared_time(w, g, v);
        if (shared <= best * 0.8L)
            heap_push(vias, (Entry){v, 2 * (left + right) + shared});
    }
    mark_path(g, &result->paths[0], w->on_fastest, false);

    for (int i = 0; i < MAX_VIAS && vias->size && result->count < max_paths; i++) {
        Path path;
        size_t split;
        NodeId via = heap_pop(vias).node;
        Entry joined = {via, w->forward.dist[via] + w->backward.dist[via]};
        if (!join_paths(w, g, q, joined, &path, &split))
            return NO_MEMORY;
        if (has_loop(g, &path, split) || too_similar(&path, result, times) ||
            !local_shortest(w, g, times, &path, split, best / 10)) {
            free(path.edges);
            continue;
        }
        result->paths[result->count++] = path;
    }
    if (result->count == 3 && result->paths[2].cost_ms < result->paths[1].cost_ms) {
        Path swap = result->paths[1];
        result->paths[1] = result->paths[2];
        result->paths[2] = swap;
    }
    return ROUTE_OK;
}
