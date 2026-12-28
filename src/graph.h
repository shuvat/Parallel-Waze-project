#ifndef GRAPH_H
#define GRAPH_H

#include "routing.h"

// Edges of node v occupy ids[offset[v] .. offset[v + 1]).
typedef struct {
    size_t *offset;
    EdgeId *ids;
} Adjacency;

struct RoadGraph {
    size_t node_count, edge_count;
    Junction *nodes;
    Road *roads;
    Adjacency outgoing, incoming;
};

#endif
