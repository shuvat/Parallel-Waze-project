// Standalone handoff example. A known slowdown stands in for traffic predictions.
#include "trips.h"

#include <stdio.h>
#include <stdlib.h>

enum Policy { ORIGINAL, CURRENT, FORECAST };
enum { VEHICLES = 3, APPROACH = 4, DESTINATION = 3 };

static void check(int ok)
{
    if (!ok) {
        fputs("Trip replay failed\n", stderr);
        exit(1);
    }
}

static TimeMs travel(EdgeId edge, TimeMs entry, void *context)
{
    if (edge == 1 && entry >= 6000 && entry < 19000)
        return 20000;
    return graph_edge(context, edge)->free_flow_ms;
}

static void replay(RoadGraph *g, enum Policy policy)
{
    const char *name[] = {"Original", "Current", "Forecast"};
    const TimeMs departure[] = {0, 6000, 18000};
    Router *r = router_create(g, 2);
    check(r && !router_enable_cch(r));

    // All drivers plan at time zero. Their common approach takes three seconds.
    Request initial[VEHICLES];
    Result plans[VEHICLES];
    for (int i = 0; i < VEHICLES; i++)
        initial[i] = (Request){4, DESTINATION};
    check(!router_batch(r, initial, VEHICLES, 1, plans));

    int completed = 0, reroutes = 0;
    TimeMs total = 0;
    for (int i = 0; i < VEHICLES; i++) {
        Path *original = &plans[i].paths[0];
        check(plans[i].count && original->count == 3 && original->edges[0] == APPROACH);
        // Reconsider the remaining route one second into the approach.
        TimeMs now = departure[i] + 1000;
        TimeMs ready = departure[i] + travel(APPROACH, departure[i], g);
        Update update = {1, travel(1, now, g)};
        check(!router_update(r, &update, 1));
        TimeMs arrival;
        if (policy == ORIGINAL) {
            arrival = path_arrival_ms(original, departure[i], travel, g);
        } else {
            Request q;
            Result options;
            check(!request_after_edge(g, APPROACH, DESTINATION, &q));
            check(!router_batch(r, &q, 1, 3, &options) && options.count);
            size_t chosen = 0;
            if (policy == FORECAST) {
                TimeMs best = UINT64_MAX;
                for (size_t j = 0; j < options.count; j++) {
                    TimeMs eta = path_arrival_ms(&options.paths[j], ready, travel, g);
                    if (eta < best) {
                        best = eta;
                        chosen = j;
                    }
                }
            }
            Path suffix;
            check(!result_take_path(&options, chosen, &suffix));
            result_destroy(&options);
            check(suffix.count && graph_edge(g, suffix.edges[0])->from == q.from);
            reroutes += suffix.edges[0] != original->edges[1];
            arrival = path_arrival_ms(&suffix, ready, travel, g);
            path_destroy(&suffix);
        }
        result_destroy(&plans[i]);
        if (arrival != UINT64_MAX) {
            total += arrival - departure[i];
            completed++;
        }
    }
    router_destroy(r);
    TimeMs expected[] = {69000, 56000, 43000};
    check(completed == VEHICLES && total == expected[policy] && reroutes == (int)policy);
    printf("%-9s %d/%d complete, %.2f s mean trip, %.2f reroutes per driver\n",
           name[policy], completed, VEHICLES, total / (1000.0 * completed),
           (double)reroutes / VEHICLES);
}

int main(void)
{
    RoadGraph *g = graph_load("data/trips.nodes", "data/trips.roads");
    check(g != NULL);
    replay(g, ORIGINAL);
    replay(g, CURRENT);
    replay(g, FORECAST);
    graph_destroy(g);
}
