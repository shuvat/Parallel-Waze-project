#include "compare.h"
#include "graph.h"

#include <stdatomic.h>
#include <stdlib.h>

// An edge is light if its cost is at most delta. Only light edges can
// improve another vertex in the same bucket.
static void relax_edges(const RoadGraph *g, const TimeMs *times, TimeMs delta,
                        _Atomic TimeMs *dist, const NodeId *frontier, size_t n,
                        int light, int workers)
{
    #pragma omp parallel for num_threads(workers) if(workers > 1 && n > 1)
    for (size_t i = 0; i < n; i++) {
        NodeId u = frontier[i];
        TimeMs start = atomic_load(&dist[u]);
        const Adjacency *adj = &g->outgoing;
        for (size_t j = adj->offset[u]; j < adj->offset[u + 1]; j++) {
            EdgeId id = adj->ids[j];
            TimeMs cost = times[id];
            if ((cost <= delta) != light || cost >= UINT64_MAX - start)
                continue;
            NodeId v = g->roads[id].to;
            TimeMs candidate = start + cost;
            TimeMs old = atomic_load(&dist[v]);
            // Another thread may have reached v first. Keep the smallest time.
            while (candidate < old && !atomic_compare_exchange_weak(&dist[v], &old, candidate))
                ;
        }
    }
}

int delta_distances(const RoadGraph *g, const TimeMs *times, NodeId source,
                    TimeMs delta, int workers, TimeMs *out)
{
    if (!g || source >= g->node_count || !delta || workers < 1 || !out ||
        (g->edge_count && !times))
        return -1;
    size_t n = g->node_count;
    _Atomic TimeMs *dist = malloc(n * sizeof(*dist));
    NodeId *frontier = malloc(n * sizeof(NodeId));
    if (!dist || !frontier) {
        free(dist);
        free(frontier);
        return -1;
    }
    // out records the last distance expanded at each vertex. Scanning the
    // labels avoids allocating empty buckets for very large travel times.
    for (size_t i = 0; i < n; i++) {
        atomic_init(&dist[i], i == source ? 0 : UINT64_MAX);
        out[i] = UINT64_MAX;
    }
    for (;;) {
        TimeMs next = UINT64_MAX;
        for (size_t i = 0; i < n; i++)
            if (dist[i] < out[i] && dist[i] < next)
                next = dist[i];
        if (next == UINT64_MAX)
            break;
        TimeMs bucket = next / delta;
        for (;;) {
            size_t count = 0;
            for (size_t i = 0; i < n; i++) {
                if (dist[i] < out[i] && dist[i] / delta == bucket) {
                    frontier[count++] = i;
                    out[i] = dist[i];
                }
            }
            if (!count)
                break;
            relax_edges(g, times, delta, dist, frontier, count, 1, workers);
        }
        // The bucket is now final. Process its heavy edges exactly once.
        size_t count = 0;
        for (size_t i = 0; i < n; i++)
            if (out[i] != UINT64_MAX && out[i] / delta == bucket)
                frontier[count++] = i;
        relax_edges(g, times, delta, dist, frontier, count, 0, workers);
    }
    free(frontier);
    free(dist);
    return 0;
}
