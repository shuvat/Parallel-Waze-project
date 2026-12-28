#ifndef ROUTING_H
#define ROUTING_H

#include <stddef.h>
#include <stdint.h>

typedef uint32_t NodeId;
typedef uint32_t EdgeId;
typedef uint64_t TimeMs;
typedef struct RoadGraph RoadGraph;

typedef struct {
    double lat, lon;
} Junction;

typedef struct {
    NodeId from, to;
    double length_m;
    uint32_t capacity_vehicles;
    TimeMs free_flow_ms;
} Road;

// Files use zero-based row numbers as IDs. Returns NULL on invalid input.
RoadGraph *graph_load(const char *nodes_file, const char *roads_file);
size_t graph_node_count(const RoadGraph *g);
size_t graph_edge_count(const RoadGraph *g);

// Borrowed pointers valid until graph_destroy. Invalid IDs return NULL.
const Junction *graph_node(const RoadGraph *g, NodeId id);
const Road *graph_edge(const RoadGraph *g, EdgeId id);
void graph_destroy(RoadGraph *g);

#endif
