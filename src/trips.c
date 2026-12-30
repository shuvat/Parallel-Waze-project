#include "trips.h"

#include <stdlib.h>

int request_after_edge(const RoadGraph *g, EdgeId occupied, NodeId destination,
                       Request *out)
{
    if (!g || !out || !graph_node(g, destination))
        return -1;
    const Road *road = graph_edge(g, occupied);
    if (!road)
        return -1;
    *out = (Request){road->to, destination};
    return 0;
}

TimeMs path_arrival_ms(const Path *path, TimeMs start_ms, TravelTime duration,
                       void *context)
{
    if (!path || !duration || start_ms == UINT64_MAX)
        return UINT64_MAX;
    TimeMs entry = start_ms;
    for (size_t i = 0; i < path->count; i++) {
        TimeMs cost = duration(path->edges[i], entry, context);
        if (!cost || cost >= UINT64_MAX - entry)
            return UINT64_MAX;
        entry += cost;
    }
    return entry;
}

int result_take_path(Result *result, size_t index, Path *out)
{
    if (!result || !out || result->status != ROUTE_OK || index >= result->count)
        return -1;
    *out = result->paths[index];
    for (size_t i = index + 1; i < result->count; i++)
        result->paths[i - 1] = result->paths[i];
    result->paths[--result->count] = (Path){0};
    return 0;
}

void path_destroy(Path *path)
{
    free(path->edges);
    *path = (Path){0};
}
