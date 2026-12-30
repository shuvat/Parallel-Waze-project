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

typedef struct Router Router;
typedef struct { NodeId from, to; } Request;
typedef struct { EdgeId edge; TimeMs time_ms; } Update;
typedef struct { EdgeId *edges; size_t count; TimeMs cost_ms; } Path;
typedef enum { ROUTE_OK, UNREACHABLE, BAD_NODE, NO_MEMORY } RouteStatus;
typedef struct {
    RouteStatus status;
    uint64_t version;
    size_t count;
    Path paths[3];
} Result;

// The graph must outlive its router. Call update and batch synchronously.
Router *router_create(const RoadGraph *graph, int workers);
// Optional minimum-degree CCH for small maps. Failure keeps Dijkstra active.
int router_enable_cch(Router *r);
void router_destroy(Router *r);

// A nonempty, valid update advances the version once. UINT64_MAX closes a road.
// Returns -1 for invalid changes, leaving the previous version intact.
int router_update(Router *r, const Update *changes, size_t n);

// Supply n unused result slots. Request 1 to 3 paths, fastest first.
// Returns -1 on invalid arguments. Otherwise check each result's status.
// Release each result before reusing its slot. Paths survive later updates.
int router_batch(Router *r, const Request *requests, size_t n,
                 size_t max_paths, Result *out);
void result_destroy(Result *result);

#endif
