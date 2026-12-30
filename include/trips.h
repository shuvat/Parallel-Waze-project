#ifndef TRIPS_H
#define TRIPS_H

#include "routing.h"

#ifdef __cplusplus
extern "C" {
#endif

// Keep the occupied edge. The replacement starts at its end junction.
// For a new vehicle, just use (Request){origin, destination}.
int request_after_edge(const RoadGraph *g, EdgeId occupied, NodeId destination,
                       Request *out);

// Return a travel duration in ms at the supplied absolute entry time.
// UINT64_MAX indicates closure. The simulation owns the context.
typedef TimeMs (*TravelTime)(EdgeId edge, TimeMs entry_ms, void *context);
TimeMs path_arrival_ms(const Path *path, TimeMs start_ms, TravelTime duration,
                       void *context);

// Move one path into an unused vehicle slot before releasing the other results.
// An empty, zero-cost path means the vehicle has already reached its destination.
int result_take_path(Result *result, size_t index, Path *out);
void path_destroy(Path *path);

#ifdef __cplusplus
}
#endif

#endif
