// One process per configuration, so peak RSS is independent of earlier runs.
#include "compare.h"
#include "search.h"

#include <inttypes.h>
#include <omp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/resource.h>

enum { BATCH = 256, RUNS = 9 };

static void check(int ok)
{
    if (!ok) {
        fputs("Map benchmark failed. Check map paths and configuration.\n", stderr);
        exit(1);
    }
}

static double peak_mib(void)
{
    struct rusage usage;
    check(getrusage(RUSAGE_SELF, &usage) == 0);
#ifdef __APPLE__
    return usage.ru_maxrss / 1048576.0;
#else
    return usage.ru_maxrss / 1024.0; // Linux reports KiB.
#endif
}

static double median(double values[RUNS])
{
    for (int i = 0; i < RUNS; i++)
        for (int j = i + 1; j < RUNS; j++)
            if (values[j] < values[i]) {
                double tmp = values[i];
                values[i] = values[j];
                values[j] = tmp;
            }
    return values[RUNS / 2];
}

static double now(void) { return 1000 * omp_get_wtime(); }

int main(int argc, char **argv)
{
    check(argc == 6);
    RoadGraph *g = graph_load(argv[1], argv[2]);
    check(g && g->edge_count);
    const char *name = argv[3];
    int workers = atoi(argv[4]), percent = atoi(argv[5]);
    check(workers > 0 && percent >= 0 && percent <= 100);
    int delta = !strcmp(name, "delta"), sssp = !strcmp(name, "sssp");
    int cch = !strcmp(name, "cch"), cells = !strcmp(name, "crp");
    check(delta || sssp || cells || cch || !strcmp(name, "dijkstra"));
    omp_set_dynamic(0);
    int actual = 0;
    #pragma omp parallel num_threads(workers)
    {
        #pragma omp single
        actual = omp_get_num_threads();
    }
    check(actual == workers);

    size_t n = g->node_count, m = g->edge_count;
    size_t count = m * percent / 100;
    if (percent && !count)
        count = 1;
    TimeMs *times = malloc(m * sizeof(TimeMs));
    TimeMs *costs = malloc((n > BATCH ? n : BATCH) * sizeof(TimeMs));
    Update *changes = malloc(m * sizeof(Update));
    check(times && costs && changes);
    for (size_t i = 0; i < m; i++)
        times[i] = g->roads[i].free_flow_ms;

    Request queries[BATCH];
    Result results[BATCH];
    unsigned seed = 42;
    for (int i = 0; i < BATCH; i++) {
        seed = seed * 1664525u + 1013904223u;
        queries[i].from = (seed >> 8) % n;
        seed = seed * 1664525u + 1013904223u;
        queries[i].to = (seed >> 8) % n;
    }

    Router *router = NULL;
    Crp *crp = NULL;
    Search ref = {0};
    double start = now();
    if (cells) {
        crp = crp_create(g, 8, workers);
        check(crp != NULL);
        crp_customize(crp, times, NULL, 0);
    } else if (sssp) {
        check(!search_init(&ref, g));
    } else if (!delta) {
        router = router_create(g, workers);
        check(router && (!cch || !router_enable_cch(router)));
    }
    double setup = now() - start;
    double updates[RUNS], batches[RUNS], totals[RUNS];
    size_t destinations = sssp || delta ? n : BATCH;
    size_t reachable = 0;
    uint64_t checksum = 0;
    for (int run = -1; run < RUNS; run++) {
        for (size_t i = 0; i < count; i++) {
            EdgeId id = i * m / count;
            TimeMs base = g->roads[id].free_flow_ms;
            times[id] = run % 2 ? 2 * base : base;
            changes[i] = (Update){id, times[id]};
        }
        start = now();
        if (router)
            check(!router_update(router, changes, count));
        if (crp && count)
            crp_customize(crp, times, changes, count);
        double middle = now();
        if (delta) {
            check(!delta_distances(g, times, queries[0].from, 10000, workers, costs));
        } else if (sssp) {
            Request q = {queries[0].from, UINT32_MAX};
            dijkstra(&ref, g, times, q, false, UINT64_MAX);
            memcpy(costs, ref.dist, n * sizeof(TimeMs));
        } else if (crp) {
            for (int i = 0; i < BATCH; i++)
                costs[i] = crp_distance(crp, times, queries[i]);
        } else {
            check(!router_batch(router, queries, BATCH, 1, results));
        }
        double end = now();
        if (run >= 0) {
            updates[run] = middle - start;
            batches[run] = end - middle;
            totals[run] = end - start;
        }
        if (router) {
            for (int i = 0; i < BATCH; i++) {
                Result *r = &results[i];
                check(r->status == ROUTE_OK || r->status == UNREACHABLE);
                costs[i] = r->count ? r->paths[0].cost_ms : UINT64_MAX;
                result_destroy(r);
            }
        }
        reachable = 0;
        for (size_t i = 0; i < destinations; i++) {
            checksum = checksum * 31 + costs[i];
            reachable += costs[i] != UINT64_MAX;
        }
    }
    printf("%zu,%zu,%zu,%zu,%zu,%.4f,%.4f,%.4f,%.4f,%.2f,%" PRIu64 "\n",
           n, m, count, destinations, reachable, setup, median(updates), median(batches),
           median(totals), peak_mib(), checksum);
    search_destroy(&ref);
    crp_destroy(crp);
    router_destroy(router);
    free(changes);
    free(times);
    free(costs);
    graph_destroy(g);
}
