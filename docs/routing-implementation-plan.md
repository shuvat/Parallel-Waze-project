# Graph and routing implementation plan

**Target for January 10, 2027** — Show a vehicle taking a different route after a road slows down, then measure the same routing workload with one and multiple OpenMP threads. Build this in C17. Keep the public interface fixed while replacing Dijkstra with Customizable Contraction Hierarchies (CCH).

## First handoff to the simulation

Agree on **directed edge IDs, travel times in milliseconds and one version per routing round** before either side writes its main loop. The simulation needs the exact road segments for motion, congestion and reservations. A list of junctions is ambiguous when two roads connect the same pair of junctions.

| Your routing layer | Simulation and prediction layer |
|---|---|
| Load the road network and expose endpoints, coordinates, length, free-flow time and capacity. | Track positions, vehicle counts and future reservations by edge ID. |
| Apply a batch of current travel times and publish one consistent routing version. | Compute current times from occupancy using the team's cost model. Send changed edges, including roads that cleared. |
| Return the fastest current path and up to two distinct alternatives, all priced on that version. | Select affected vehicles, score candidates against predicted arrival windows, apply cooldown and commit choices in priority order. |

For a vehicle already on edge `u → v`, request a route **from v**. The simulation keeps the occupied edge and replaces only the suffix. It includes the remaining time on that edge when scoring future arrivals. For a newly spawned vehicle, start at its origin.

### First integration test

Use four junctions and the following one-way roads. Freeze the IDs in the fixture so both team members can test independently.

| Edge ID | Road | Version 0 | Version 1 |
|---:|---|---:|---:|
| 0 | S → A | 5,000 ms | 5,000 ms |
| 1 | A → T | 5,000 ms | 20,000 ms |
| 2 | S → B | 6,000 ms | 6,000 ms |
| 3 | B → T | 6,000 ms | 6,000 ms |

1. Query S → T. Expect `[0,1]` at 10,000 ms. Once alternatives work, expect `[2,3]` at 12,000 ms as well.
2. Send only the update for edge 1. The fastest route becomes `[2,3]` at 12,000 ms. A vehicle already on edge 0 must still continue from A.
3. Restore edge 1 to 5,000 ms. Expect `[0,1]` again. T → S remains unreachable throughout.

## Proposed C interface

Start with `include/routing.h`. Keep heap, CSR and CCH internals private. The simulation should be able to compile against this header while the first backend is under construction.

```c
#include <stddef.h>
#include <stdint.h>

typedef uint32_t NodeId;
typedef uint32_t EdgeId;
typedef uint64_t TimeMs;
typedef struct RoadGraph RoadGraph;
typedef struct Router Router;

typedef struct { double lat, lon; } Junction;
typedef struct {
    NodeId from, to;
    double length_m;
    uint32_t capacity_vehicles;
    TimeMs free_flow_ms;
} Road;
typedef struct { NodeId from, to; } Request;
typedef struct { EdgeId edge; TimeMs time_ms; } Update;
typedef struct { EdgeId *edges; size_t count; TimeMs cost_ms; } Path;
typedef enum { ROUTE_OK, UNREACHABLE, BAD_NODE, NO_MEMORY } RouteStatus;
typedef struct {
    RouteStatus status;
    uint64_t version;
    size_t count;
    Path paths[3];
} Result;

RoadGraph *graph_load(const char *nodes_file, const char *roads_file);
size_t graph_node_count(const RoadGraph *g);
size_t graph_edge_count(const RoadGraph *g);
const Junction *graph_node(const RoadGraph *g, NodeId id);
const Road *graph_edge(const RoadGraph *g, EdgeId id);
void graph_destroy(RoadGraph *g);

Router *router_create(const RoadGraph *graph, int workers);
int router_update(Router *r, const Update *changes, size_t n);
int router_batch(Router *r, const Request *requests, size_t n,
                 size_t max_paths, Result *out);
void result_destroy(Result *result);
void router_destroy(Router *r);
```

- The graph outlives the router. Graph lookups return borrowed pointers valid until graph destruction, or `NULL` for invalid IDs. The caller supplies `n` result slots. Each successful path owns its edge array, independent of worker scratch space. The caller copies or moves the chosen path before freeing the results. Zero moved fields to prevent double frees.
- Batch calls are synchronous. Return zero on call success and use each result's status for individual failures. Validate `max_paths` in 1–3. For equal endpoints return one empty path at zero cost. An unreachable pair returns zero paths. Keep result order identical to request order.
- Start at version 0 with free-flow costs. Reject invalid edge IDs, duplicate updates and zero times before publishing. Use `UINT64_MAX` for a closed road or infinity and guard additions against overflow. A failed update leaves the prior version usable.

## Build order and acceptance tests

Dates are suggested work blocks leading up to the course's code and benchmark milestone. Each step leaves a runnable version.

| When | Files to build | Ready when |
|---|---|---|
| Dec 28–29 | `Makefile`, `graph.c`, `routing.h`, `tests/diamond.c` | Load the fixture and look up every road by ID in both directions of the adjacency index. |
| Dec 30–31 | `heap.c`, `dijkstra.c`, `router.c` | Pass the three-round test, hand off `router_batch(..., 1, ...)` and demonstrate an unreachable destination. |
| Jan 1–2 | `alternatives.c`, `tests/routes.c` | Return up to three valid paths. Reject loops, duplicates and excessive detours. Return one path when only one exists. |
| Jan 3–4 | `batch.c`, `bench/routing.c`, map converter | Replay a fixed request and update trace with 1, 2 and 4 workers. Record a baseline on a real map or seeded grid. |
| Jan 5–7 | `cch_build.c`, `cch_metric.c`, `cch_query.c` | Match Dijkstra on directed fixtures and randomized updates, including the cost of unpacked paths. |
| Jan 8–9 | Integration, benchmark runs and README | Run one simulation trace end to end, produce timing tables and record the exact build and run commands. |

### 1. Build the graph once

Use two text files with one record per line. Nodes contain `lat lon` and roads contain `from to length_m speed_kmh capacity_vehicles`. Zero-based row numbers define IDs. For the diamond, number S, A, B and T in that order and use 50, 50, 60 and 60 metres at 36 km/h. Define free-flow time as `ceil(3600 × length_m / speed_kmh)` milliseconds. Reject invalid endpoints and nonpositive lengths, speeds or capacities.

Convert an OpenStreetMap extract offline to the same format. Map external node IDs to dense integers and express two-way roads as two directed edges. Preserve parallel roads. Document defaults for missing speeds and capacity. Keep a generated grid with a bottleneck as a reproducible fallback.

Store road metadata by stable input edge ID. Build forward and reverse compressed sparse row (CSR) indexes with degree counts, prefix sums and a fill pass. Each index stores offsets and **original edge IDs**. The reverse index supports searches toward the destination without making one-way roads traversable backward. Keep changing costs in a separate array.

### 2. Make Dijkstra the reference implementation

Use a binary min-heap, 64-bit distances and a predecessor **edge** per node. Skip stale heap entries, stop when the destination is settled and reconstruct in reverse. Visit edges in stable order and break heap ties by node ID. Test a cheaper parallel road, a closed road, a disconnected pair and a tie. Verify continuity and recompute every returned cost from its edges.

At a round boundary, copy the active costs to the inactive buffer, apply the validated changes, rebuild any corresponding CCH metric, then swap the complete version. Finish the previous batch before reusing its buffer. Test two successive updates to different roads to catch lost changes. Skip rebuilding for an empty update.

### 3. Generate alternatives separately from route selection

Implement a bounded version of the [single-via approach by Abraham and colleagues](https://www.microsoft.com/en-us/research/publication/alternative-routes-in-road-networks-2/). Start with the fastest path and cost `D`. The following thresholds are initial experiment settings.

1. Run forward Dijkstra from the source and reverse Dijkstra from the target, each bounded by `1.25 × D`. Save both trees. For a one-path request, skip these extra searches.
2. Consider off-path junctions reachable in both trees with combined cost at most `1.25 × D`. Rank by combined cost, then node ID. Initially examine up to 32. Join the two paths at each via junction and reject repeated vertices.
3. Reject a candidate if it shares more than 80% of the shorter path's travel time in directed edges with any accepted path. For a local detour check, walk about `0.1 × D` each way from the via point to junctions and verify that the intervening segment is shortest between them.
4. Keep at most two alternatives. Return fewer if necessary. The bounded search and local check are heuristics. Record how often they find an alternative and how much time they cost.

When CCH is available, use it for the best route and local checks first. Keep the two bounded searches for via discovery until benchmarks justify replacing them. Measure one-path and three-path calls separately so a faster best-path query cannot hide the cost of alternatives.

### 4. Parallelize independent requests with OpenMP

Use one `omp parallel for` over request indices. Each worker reuses its own heap, distance arrays, parent edges and visited markers. Reset only touched entries. Workers read the same graph and weight version and write only `out[i]`. Do not update reservations inside this loop. Start with static scheduling, then compare dynamic scheduling for mixed route lengths. Let the simulation call the batch once outside any existing parallel region.

First compare the serial loop and OpenMP loop using identical queries. Check every status, cost, version and edge sequence for the same backend. Different backends can return different equal-cost routes. Verify their costs and path validity. Track scratch memory per worker before increasing the thread count.

### 5. Add CCH behind the same interface

Follow [Dibbelt, Strasser and Wagner](https://arxiv.org/abs/1402.0402) in three stages.

1. **Topology once.** Start with a deterministic low-degree elimination order on small graphs. Connect each eliminated node's higher-ranked neighbors into a clique. Store upward adjacency and the mapping from original roads to hierarchy arcs. Measure fill before moving to the city map. Use a separator-based order if fill is excessive.
2. **Weights per version.** Initialize each direction separately from its cheapest open original road or infinity. For each arc, consider two-hop paths through lower-ranked common neighbors in dependency order. Store the winning original edge or pair of child arcs for each direction. Start with full serial customization. Parallelize by dependency level with a barrier between levels and a single writer per arc.
3. **Query and unpack.** Search upward from both endpoints, using reverse-direction costs from the target. Find the cheapest meeting point, then expand shortcuts into original directed edges. Compare every pair on small graphs with Dijkstra after cost increases, decreases, closures and reopenings.

Keep Dijkstra selectable for the demo until CCH passes these checks. The December design also proposes partial customization, Δ-stepping and a CRP comparison. Defer those experiments until the integrated baseline and full CCH measurements are reproducible. If the team has committed to all three comparisons, agree on that scope change before dropping any from the final report.

## Evidence for January 10

Use a C17 release build with `-O3 -fopenmp` and a separate debug build with warnings and sanitizers. On this Mac, use `gcc-15`. Provide `make test`, `make demo` and `make bench` targets. These are planned targets.

- Replay identical seeded batches of 1, 100 and 1,000 requests on an unchanged map and after changing 1% and 10% of edges. Time the serial loop and 1, 2, 4 and 8 OpenMP workers where available. Warm up, repeat at least five times and report medians.
- Record graph size, compiler flags, hardware, actual worker count, preprocessing time, update time, batch time including unpacking, routes per second and peak memory. Compute speedup as serial time divided by parallel time for the **same algorithm and workload**.
- Compare Dijkstra and CCH using total round time, including customization. Report when the faster queries repay the update cost. Separately compare one versus three requested paths and the fraction with usable alternatives.
- With the simulation, replay the same demand under no rerouting, current-cost routing and predictive routing. Report mean travel time, completed trips and reroutes per driver. Keep these traffic outcomes separate from CPU speedup.
