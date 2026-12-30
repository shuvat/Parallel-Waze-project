#include "cch.h"

#include <stdbool.h>
#include <stdlib.h>

static void upward(const Cch *cch, Label *labels, NodeId start, bool reverse)
{
    const CchNode *nodes = cch->nodes;
    for (NodeId v = start; v != UINT32_MAX; v = nodes[v].parent)
        labels[v].cost = UINT64_MAX;
    labels[start].cost = 0;
    for (NodeId v = start; v != UINT32_MAX; v = nodes[v].parent) {
        const CchNode *node = &nodes[v];
        for (size_t i = 0; i < node->count; i++) {
            const Arc *arc = &node->arcs[i];
            const Segment *s = reverse ? &arc->down : &arc->up;
            if (s->cost >= UINT64_MAX - labels[v].cost)
                continue;
            TimeMs cost = labels[v].cost + s->cost;
            if (cost < labels[arc->to].cost)
                labels[arc->to] = (Label){cost, v, s};
        }
    }
}

// The first pass counts original roads. The second fills the exact-sized array.
static void unpack(const Segment *s, EdgeId *edges, size_t *count)
{
    if (s->left) {
        unpack(s->left, edges, count);
        unpack(s->right, edges, count);
    } else {
        if (edges)
            edges[*count] = s->edge;
        (*count)++;
    }
}

static void prefix(const Label *labels, NodeId start, NodeId v, EdgeId *edges, size_t *count)
{
    if (v == start)
        return;
    prefix(labels, start, labels[v].previous, edges, count);
    unpack(labels[v].segment, edges, count);
}

TimeMs cch_distance(const Cch *cch, Label *labels, Request q, NodeId *meeting)
{
    Label *forward = labels, *backward = labels + cch->count;
    upward(cch, forward, q.from, false);
    upward(cch, backward, q.to, true);

    // Merge the two increasing ancestor chains. Only common nodes can meet.
    const CchNode *nodes = cch->nodes;
    NodeId a = q.from, b = q.to, meet = UINT32_MAX;
    TimeMs best = UINT64_MAX;
    while (a != UINT32_MAX && b != UINT32_MAX) {
        if (nodes[a].rank < nodes[b].rank) {
            a = nodes[a].parent;
        } else if (nodes[b].rank < nodes[a].rank) {
            b = nodes[b].parent;
        } else {
            if (forward[a].cost < best && backward[b].cost < best - forward[a].cost) {
                best = forward[a].cost + backward[b].cost;
                meet = a;
            }
            a = b = nodes[a].parent;
        }
    }
    if (meeting)
        *meeting = meet;
    return best;
}

RouteStatus cch_query(const Cch *cch, Label *labels, Request q, Path *path)
{
    if (q.from == q.to)
        return ROUTE_OK;
    NodeId meet;
    TimeMs best = cch_distance(cch, labels, q, &meet);
    if (meet == UINT32_MAX)
        return UNREACHABLE;

    Label *forward = labels, *backward = labels + cch->count;
    EdgeId *edges = NULL;
    size_t count = 0;
    for (int pass = 0; pass < 2; pass++) {
        count = 0;
        prefix(forward, q.from, meet, edges, &count);
        for (NodeId v = meet; v != q.to; v = backward[v].previous)
            unpack(backward[v].segment, edges, &count);
        if (!pass) {
            edges = malloc(count * sizeof(EdgeId));
            if (!edges)
                return NO_MEMORY;
        }
    }
    *path = (Path){edges, count, best};
    return ROUTE_OK;
}
