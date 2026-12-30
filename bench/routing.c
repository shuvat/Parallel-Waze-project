#include "routing.h"

#include <omp.h>
#include <stdio.h>
#include <stdlib.h>

enum { SIDE = 24, MAX_BATCH = 1000, RUNS = 5 };

static void require(int success)
{
    if (!success) {
        fputs("Benchmark setup or routing failed\n", stderr);
        exit(1);
    }
}

static void connect(FILE *roads, int a, int b)
{
    int length = 50 + (a * 17 + b * 31) % 51;
    fprintf(roads, "%d %d %d 36 10\n%d %d %d 36 10\n", a, b, length, b, a, length);
}

// A bidirectional grid with one bridge across the middle.
static RoadGraph *make_grid(void)
{
    FILE *nodes = fopen("build/grid.nodes", "w");
    FILE *roads = fopen("build/grid.roads", "w");
    require(nodes && roads);
    for (int y = 0; y < SIDE; y++) {
        for (int x = 0; x < SIDE; x++) {
            fprintf(nodes, "%f %f\n", 32 + y * 0.001, 34 + x * 0.001);
            int v = y * SIDE + x;
            if (x && (x != SIDE / 2 || y == SIDE / 2))
                connect(roads, v - 1, v);
            if (y)
                connect(roads, v - SIDE, v);
        }
    }
    require(fclose(nodes) == 0 && fclose(roads) == 0);
    return graph_load("build/grid.nodes", "build/grid.roads");
}

static double median(double *values)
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

static double measure(const RoadGraph *g, const Request *requests, int n,
                      int paths, int percent, int workers, double baseline, int use_cch)
{
    double start_setup = omp_get_wtime();
    Router *r = router_create(g, workers);
    require(r != NULL);
    if (use_cch)
        require(!router_enable_cch(r));
    double setup_ms = (omp_get_wtime() - start_setup) * 1000;
    size_t count = graph_edge_count(g) * percent / 100;
    Update *updates = calloc(count, sizeof(Update));
    require(!count || updates != NULL);
    Result out[MAX_BATCH];
    double update_ms[RUNS], batch_ms[RUNS], total_ms[RUNS];
    int with_alternative = 0;
    for (int run = -1; run < RUNS; run++) {
        for (size_t i = 0; i < count; i++) {
            EdgeId id = i * graph_edge_count(g) / count;
            TimeMs base = graph_edge(g, id)->free_flow_ms;
            updates[i] = (Update){id, run % 2 ? base * 2 : base};
        }
        double start = omp_get_wtime();
        require(!router_update(r, updates, count));
        double middle = omp_get_wtime();
        require(!router_batch(r, requests, n, paths, out));
        double end = omp_get_wtime();
        if (run >= 0) {
            update_ms[run] = (middle - start) * 1000;
            batch_ms[run] = (end - middle) * 1000;
            total_ms[run] = (end - start) * 1000;
        }
        for (int i = 0; i < n; i++) {
            require(out[i].status == ROUTE_OK);
            if (run >= 0 && out[i].count > 1)
                with_alternative++;
            result_destroy(&out[i]);
        }
    }
    double total = median(total_ms), batch = median(batch_ms);
    printf("%s,%d,%d,%d,%d,%.4f,%.4f,%.4f,%.4f,%.2f,%.1f,%.1f\n",
           use_cch ? "cch" : "dijkstra", n, paths, percent, workers,
           setup_ms, median(update_ms), batch, total,
           workers == 1 ? 1.0 : baseline / total, batch > 0 ? n * 1000 / batch : 0,
           100.0 * with_alternative / (n * RUNS));
    free(updates);
    router_destroy(r);
    return total;
}

int main(void)
{
    omp_set_dynamic(0);
    RoadGraph *g = make_grid();
    require(g != NULL);
    int max_workers = omp_get_num_procs();
    if (max_workers > omp_get_thread_limit())
        max_workers = omp_get_thread_limit();
    Request requests[MAX_BATCH];
    unsigned seed = 42;
    for (int i = 0; i < MAX_BATCH; i++) {
        seed = seed * 1664525u + 1013904223u;
        requests[i].from = (seed >> 8) % graph_node_count(g);
        seed = seed * 1664525u + 1013904223u;
        requests[i].to = (seed >> 8) % graph_node_count(g);
    }
    fprintf(stderr, "%zu nodes, %zu roads, median of %d runs\n",
            graph_node_count(g), graph_edge_count(g), RUNS);
    puts("backend,requests,paths,changed_pct,workers,setup_ms,update_ms,batch_ms,"
         "total_ms,speedup,routes_s,alternatives_pct");
    int sizes[] = {1, 100, 1000}, percentages[] = {0, 1, 10};
    for (int i = 0; i < 3; i++) {
        for (int paths = 1; paths <= 3; paths += 2) {
            for (int j = 0; j < 3; j++) {
                for (int cch = 0; cch <= 1; cch++) {
                    int n = sizes[i], pct = percentages[j];
                    double base = measure(g, requests, n, paths, pct, 1, 0, cch);
                    for (int w = 2; w <= 8 && w <= n && w <= max_workers; w *= 2)
                        measure(g, requests, n, paths, pct, w, base, cch);
                }
            }
        }
    }
    graph_destroy(g);
}
