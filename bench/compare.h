#ifndef COMPARE_H
#define COMPARE_H

#include "routing.h"

// Comparison algorithms return distances from one source to every node.
// UINT64_MAX means unreachable, as in the main router.
int delta_distances(const RoadGraph *g, const TimeMs *times, NodeId source,
                    TimeMs delta, int workers, TimeMs *out);

#endif
