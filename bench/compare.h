#ifndef COMPARE_H
#define COMPARE_H

#include "routing.h"

// Comparison algorithms return distances from one source to every node.
// UINT64_MAX means unreachable, as in the main router.
int delta_distances(const RoadGraph *g, const TimeMs *times, NodeId source,
                    TimeMs delta, int workers, TimeMs *out);

typedef struct Crp Crp;

// One-level overlay. Supply the same cost snapshot to refresh and query.
// Customize before querying. The first refresh or a NULL list rebuilds every
// cell. Later lists must contain valid edge IDs. Queries share one workspace.
Crp *crp_create(const RoadGraph *graph, int side, int workers);
void crp_customize(Crp *crp, const TimeMs *times, const Update *changes, size_t n);
TimeMs crp_distance(Crp *crp, const TimeMs *times, Request q);
void crp_destroy(Crp *crp);

#endif
