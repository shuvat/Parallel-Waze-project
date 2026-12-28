#include "cch.h"

#include <stdbool.h>
#include <stdlib.h>

// Each pair is stored once at its lower-ranked endpoint, with two costs.
static Segment *segment(Cch *cch, NodeId a, NodeId b)
{
    bool up = cch->nodes[a].rank < cch->nodes[b].rank;
    CchNode *node = &cch->nodes[up ? a : b];
    NodeId high = up ? b : a;
    for (size_t i = 0; i < node->count; i++) {
        Arc *arc = &node->arcs[i];
        if (arc->to == high)
            return up ? &arc->up : &arc->down;
    }
    abort(); // A missing pair violates the elimination invariant.
}

void cch_customize(Cch *cch, const RoadGraph *g, const TimeMs *times)
{
    for (size_t v = 0; v < cch->count; v++) {
        CchNode *node = &cch->nodes[v];
        for (size_t i = 0; i < node->count; i++) {
            node->arcs[i].up = (Segment){.cost = UINT64_MAX};
            node->arcs[i].down = (Segment){.cost = UINT64_MAX};
        }
    }
    for (size_t i = 0; i < g->edge_count; i++) {
        Road road = g->roads[i];
        if (road.from == road.to)
            continue;
        Segment *s = segment(cch, road.from, road.to);
        if (times[i] < s->cost)
            *s = (Segment){.cost = times[i], .edge = i};
    }

    // In ascending rank, try each directed detour a -> v -> b.
    // Both child costs are final when v is reached.
    for (size_t rank = 0; rank < cch->count; rank++) {
        CchNode *v = &cch->nodes[cch->order[rank]];
        for (size_t i = 0; i < v->count; i++) {
            Segment *left = &v->arcs[i].down;
            for (size_t j = 0; j < v->count; j++) {
                Segment *right = &v->arcs[j].up;
                if (i == j || right->cost >= UINT64_MAX - left->cost)
                    continue;
                Segment *s = segment(cch, v->arcs[i].to, v->arcs[j].to);
                TimeMs cost = left->cost + right->cost;
                if (cost < s->cost)
                    *s = (Segment){.cost = cost, .left = left, .right = right};
            }
        }
    }
}
