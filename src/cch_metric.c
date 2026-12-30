#include "cch.h"

#include <stdlib.h>

static Arc *find_arc(CchNode *node, NodeId to)
{
    for (size_t i = 0; i < node->count; i++)
        if (node->arcs[i].to == to)
            return &node->arcs[i];
    return NULL;
}

// The graph is fixed. Map each input road and each possible two-hop
// improvement to its output arc once, before changing any costs.
int cch_prepare(Cch *cch, const RoadGraph *g)
{
    CchNode *nodes = cch->nodes;
    cch->direct = calloc(g->edge_count, sizeof(Segment *));
    cch->offset = calloc(cch->count + 1, sizeof(size_t));
    if ((!cch->direct && g->edge_count) || !cch->offset)
        return -1;
    for (size_t i = 0; i < g->edge_count; i++) {
        NodeId a = g->roads[i].from, b = g->roads[i].to;
        if (a == b)
            continue;
        int up = nodes[a].rank < nodes[b].rank;
        Arc *arc = up ? find_arc(&nodes[a], b) : find_arc(&nodes[b], a);
        if (!arc)
            return -1;
        cch->direct[i] = up ? &arc->up : &arc->down;
    }

    for (size_t rank = 0; rank < cch->count; rank++) {
        CchNode *via = &nodes[cch->order[rank]];
        for (size_t i = 0; i < via->count; i++) {
            Arc *a = &via->arcs[i];
            CchNode *owner = &nodes[a->to];
            if (owner->level <= via->level)
                owner->level = via->level + 1;
            for (size_t j = 0; j < via->count; j++) {
                Arc *b = &via->arcs[j];
                if (owner->rank >= nodes[b->to].rank)
                    continue;
                Arc *target = find_arc(owner, b->to);
                if (!target)
                    return -1;
                size_t n = owner->triangle_count;
                Triangle *list = realloc(owner->triangles, (n + 1) * sizeof(Triangle));
                if (!list)
                    return -1;
                owner->triangles = list;
                list[owner->triangle_count++] = (Triangle){a, b, target};
            }
        }
        if (via->level >= cch->levels)
            cch->levels = via->level + 1;
        cch->offset[via->level]++;
    }

    // Group vertices by level. Filling backwards restores each start offset.
    for (size_t i = 1; i <= cch->levels; i++)
        cch->offset[i] += cch->offset[i - 1];
    for (size_t v = 0; v < cch->count; v++)
        cch->order[--cch->offset[nodes[v].level]] = v;
    return 0;
}

static void relax(Segment *target, const Segment *left, const Segment *right)
{
    if (left->cost < target->cost && right->cost < target->cost - left->cost)
        *target = (Segment){.cost = left->cost + right->cost, .left = left, .right = right};
}

static void customize_node(Cch *cch, const RoadGraph *g, const TimeMs *times, NodeId v)
{
    CchNode *node = &cch->nodes[v];
    for (size_t i = 0; i < node->count; i++) {
        node->arcs[i].up = (Segment){.cost = UINT64_MAX};
        node->arcs[i].down = (Segment){.cost = UINT64_MAX};
    }

    // The lower endpoint owns both directions, including parallel roads.
    const Adjacency *adj[] = {&g->outgoing, &g->incoming};
    for (int d = 0; d < 2; d++) {
        for (size_t i = adj[d]->offset[v]; i < adj[d]->offset[v + 1]; i++) {
            EdgeId id = adj[d]->ids[i];
            NodeId other = d ? g->roads[id].from : g->roads[id].to;
            if (node->rank >= cch->nodes[other].rank)
                continue;
            Segment *s = cch->direct[id];
            if (times[id] < s->cost)
                *s = (Segment){.cost = times[id], .edge = id};
        }
    }
    for (size_t i = 0; i < node->triangle_count; i++) {
        Triangle t = node->triangles[i];
        relax(&t.target->up, &t.first->down, &t.second->up);
        relax(&t.target->down, &t.second->down, &t.first->up);
    }
}

void cch_customize(Cch *cch, const RoadGraph *g, const TimeMs *times, int workers)
{
    // Each level reads only earlier levels. The implicit barrier is required.
    #pragma omp parallel num_threads(workers) if(workers > 1)
    {
        for (size_t l = 0; l < cch->levels; l++) {
            #pragma omp for schedule(static)
            for (size_t i = cch->offset[l]; i < cch->offset[l + 1]; i++)
                customize_node(cch, g, times, cch->order[i]);
        }
    }
}

size_t cch_update(Cch *cch, const RoadGraph *g, const TimeMs *times,
                  const Update *changes, size_t n, int workers)
{
    // A shortcut can only feed higher neighbors, all of which are ancestors.
    // Mark the entire chain, even when the changed road was not a previous winner.
    size_t marked = 0;
    for (size_t i = 0; i < n; i++) {
        Road road = g->roads[changes[i].edge];
        if (road.from == road.to)
            continue;
        NodeId v = road.from;
        if (cch->nodes[road.to].rank < cch->nodes[v].rank)
            v = road.to;
        while (v != UINT32_MAX && !cch->nodes[v].dirty) {
            cch->nodes[v].dirty = 1;
            marked++;
            v = cch->nodes[v].parent;
        }
    }

    // For small sets, avoid starting a parallel team and waiting at every level.
    int full = marked * 2 >= cch->count;
    for (size_t i = 0; i < cch->count; i++) {
        NodeId v = cch->order[i];
        if (!cch->nodes[v].dirty)
            continue;
        if (!full)
            customize_node(cch, g, times, v);
        cch->nodes[v].dirty = 0;
    }
    if (full)
        cch_customize(cch, g, times, workers);
    return full ? cch->count : marked;
}
