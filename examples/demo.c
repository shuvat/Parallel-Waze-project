#include "routing.h"

#include <inttypes.h>
#include <stdio.h>

int main(void)
{
    RoadGraph *g = graph_load("data/diamond.nodes", "data/diamond.roads");
    Router *router = router_create(g, 2);
    if (!router) {
        graph_destroy(g);
        return 1;
    }
    Request requests[] = {{0, 3}, {1, 3}};
    const char *labels[] = {"Free flow", "Road 1 slows down", "Road 1 clears"};
    int status = 0;
    for (int round = 0; round < 3; round++) {
        Update change = {1, round == 1 ? 20000 : 5000};
        Result results[2];
        if ((round && router_update(router, &change, 1)) ||
            router_batch(router, requests, 2, 3, results)) {
            status = 1;
            break;
        }
        puts(labels[round]);
        for (int i = 0; i < 2; i++) {
            printf("  %u -> %u", requests[i].from, requests[i].to);
            if (results[i].status != ROUTE_OK)
                status = 1;
            for (size_t j = 0; j < results[i].count; j++) {
                Path p = results[i].paths[j];
                printf("   %s", j ? "alternative" : "fastest");
                for (size_t k = 0; k < p.count; k++)
                    printf(" %u", p.edges[k]);
                printf(" (%" PRIu64 " ms)", p.cost_ms);
            }
            puts("");
            result_destroy(&results[i]);
        }
    }
    router_destroy(router);
    graph_destroy(g);
    return status;
}
