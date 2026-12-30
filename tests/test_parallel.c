#include "routing.h"

#include <assert.h>
#include <omp.h>
#include <stdio.h>

enum { N = 129 };

static void compare(const Result *a, const Result *b)
{
    assert(a->version == b->version && a->status == b->status && a->count == b->count);
    for (size_t i = 0; i < a->count; i++) {
        Path x = a->paths[i], y = b->paths[i];
        assert(x.cost_ms == y.cost_ms && x.count == y.count);
        for (size_t j = 0; j < x.count; j++)
            assert(x.edges[j] == y.edges[j]);
    }
}

int main(void)
{
    RoadGraph *g = graph_load("data/diamond.nodes", "data/parallel.roads");
    assert(g && !router_create(g, 0));
    Router *serial = router_create(g, 1);
    Router *parallel = router_create(g, 4);
    assert(serial && parallel);
    Request requests[N];
    Result a[N], b[N];
    for (int i = 0; i < N; i++)
        requests[i] = (Request){i % 4, (i / 4) % 5};

    for (int round = 0; round < 12; round++) {
        Update update = {2, round % 2 ? UINT64_MAX : 5000};
        assert(!router_update(serial, &update, 1));
        assert(!router_update(parallel, &update, 1));
        size_t limit = 1 + round % 3;
        assert(!router_batch(serial, requests, N, limit, a));
        assert(!router_batch(parallel, requests, N, limit, b));
        for (int i = 0; i < N; i++) {
            compare(&a[i], &b[i]);
            result_destroy(&b[i]);
        }
        // The same requests from the caller's own threads.
        #pragma omp parallel for num_threads(4)
        for (int i = 0; i < N; i++) {
            int status = router_query(parallel, omp_get_thread_num(), requests[i], limit, &b[i]);
            assert(!status);
        }
        for (int i = 0; i < N; i++) {
            compare(&a[i], &b[i]);
            result_destroy(&a[i]);
            result_destroy(&b[i]);
        }
    }
    assert(router_query(parallel, 4, requests[0], 1, &a[0]) == -1);
    assert(router_query(parallel, 0, requests[0], 4, &a[0]) == -1);
    router_destroy(serial);
    router_destroy(parallel);
    graph_destroy(g);
    puts("Parallel routing tests passed");
}
