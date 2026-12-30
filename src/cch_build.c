#include "cch.h"

#include <stdlib.h>

static int add_neighbor(CchNode *node, NodeId to)
{
    for (size_t i = 0; i < node->count; i++)
        if (node->arcs[i].to == to)
            return 0;
    Arc *arcs = realloc(node->arcs, (node->count + 1) * sizeof(Arc));
    if (!arcs)
        return -1;
    node->arcs = arcs;
    node->arcs[node->count++] = (Arc){.to = to};
    return 0;
}

static int connect(Cch *cch, NodeId a, NodeId b)
{
    return add_neighbor(&cch->nodes[a], b) || add_neighbor(&cch->nodes[b], a);
}

// Retain v's outgoing list, but remove v from its remaining neighbors.
// Connecting those neighbors preserves possible paths through v for any costs.
static int eliminate(Cch *cch, NodeId v)
{
    CchNode *node = &cch->nodes[v];
    for (size_t i = 0; i < node->count; i++) {
        NodeId a = node->arcs[i].to;
        CchNode *other = &cch->nodes[a];
        for (size_t j = 0; j < other->count; j++) {
            if (other->arcs[j].to == v) {
                other->arcs[j] = other->arcs[--other->count];
                break;
            }
        }
        for (size_t j = 0; j < i; j++)
            if (connect(cch, a, node->arcs[j].to))
                return -1;
    }
    return 0;
}

Cch *cch_build(const RoadGraph *g)
{
    Cch *cch = calloc(1, sizeof(Cch));
    if (!cch)
        return NULL;
    size_t n = g->node_count;
    cch->nodes = calloc(n, sizeof(CchNode));
    cch->order = malloc(n * sizeof(NodeId));
    if (!cch->nodes || !cch->order)
        goto error;
    cch->count = n;
    for (size_t i = 0; i < n; i++)
        cch->nodes[i].rank = UINT32_MAX;
    for (size_t i = 0; i < g->edge_count; i++) {
        Road road = g->roads[i];
        if (road.from != road.to && connect(cch, road.from, road.to))
            goto error;
    }

    // Simple greedy minimum-degree ordering for small maps.
    for (size_t rank = 0; rank < n; rank++) {
        NodeId best = UINT32_MAX;
        for (size_t v = 0; v < n; v++) {
            if (cch->nodes[v].rank != UINT32_MAX)
                continue;
            if (best == UINT32_MAX || cch->nodes[v].count < cch->nodes[best].count)
                best = v;
        }
        cch->order[rank] = best;
        cch->nodes[best].rank = rank;
        if (eliminate(cch, best))
            goto error;
    }

    // All higher neighbors lie on the chain through the lowest-ranked one.
    for (size_t v = 0; v < n; v++) {
        CchNode *node = &cch->nodes[v];
        node->parent = UINT32_MAX;
        for (size_t i = 0; i < node->count; i++) {
            NodeId u = node->arcs[i].to;
            if (node->parent == UINT32_MAX || cch->nodes[u].rank < cch->nodes[node->parent].rank)
                node->parent = u;
        }
    }
    if (cch_prepare(cch, g))
        goto error;
    return cch;

error:
    cch_destroy(cch);
    return NULL;
}

void cch_destroy(Cch *cch)
{
    if (!cch)
        return;
    for (size_t i = 0; i < cch->count; i++) {
        free(cch->nodes[i].arcs);
        free(cch->nodes[i].triangles);
    }
    free(cch->direct);
    free(cch->offset);
    free(cch->nodes);
    free(cch->order);
    free(cch);
}
