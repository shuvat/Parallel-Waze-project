# Parallel Waze

The routing library uses C17. Run `make test` from the repository root with
GCC with OpenMP and Make. The Makefile defaults to `gcc-15` on macOS and `gcc` on Linux.
Override with `make CC=your-compiler test`.

## Road graph

See [the routing plan](docs/routing-implementation-plan.md) and the
[public C interface](include/routing.h). Load a pair of text files with
`graph_load` and release the graph with `graph_destroy`.

- [Nodes](data/diamond.nodes) contain `latitude longitude`.
- [Roads](data/diamond.roads) contain `from to length_m speed_kmh capacity_vehicles`.

Use one record per line without a header. Line numbers starting at zero are the
IDs. Each road represents one direction. List both directions for a two-way
street. Parallel roads keep distinct IDs. Free-flow time is rounded up to
whole milliseconds. Empty road files are valid. At least one node is required.

## Routing

Create a router with `router_create(graph, workers)`. One worker uses the
serial loop. With more workers, OpenMP splits a batch across threads. Each
thread has its own search arrays and writes only its assigned results.
Call the router from one thread and wait for each batch to finish. Call `router_batch` with
`max_paths = 1` to get the fastest path for each request. Check each status,
then call `result_destroy` for each returned result. See
[the routing test](tests/test_routes.c) for the full call sequence.

Between batches, pass changed travel times in milliseconds to `router_update`.
Use `UINT64_MAX` for a closure. To reopen a road, send a positive travel time.
Updates apply together or fail together. Destroy the router before its graph.

Request two or three paths to look for alternatives through intermediate
junctions. The router checks up to 32 candidates within 25% of the fastest
time. It rejects loops, routes sharing over 80% of an accepted route's time,
and avoidable local detours around the intermediate junction. Fewer paths
may qualify. The simulation chooses among them using predicted traffic.

## Demo and measurements

- `make demo` shows two requests before, during and after a slowdown.
- `make bench` generates a deterministic 24 by 24 grid with a single bridge.
  Use `make -s bench > results.csv` for CSV output. To limit the sweep, set
  `OMP_THREAD_LIMIT=4`, for example.

The benchmark replays identical requests for each worker count, with one
warm-up and five timed rounds. It alternates between doubled and normal
costs on the selected roads. Times are independent medians in milliseconds.
Speedup uses the median combined update and batch time relative to the
serial run with the same workload. Throughput counts requests per second
during the batch. The last column counts requests with at least two paths
as a percentage of all timed requests. Setup and result destruction are excluded.

## Optional CCH routing

Dijkstra is the default. Call `router_enable_cch(router)` between batches to
build a Customizable Contraction Hierarchy. Check for a zero return value.
The same batch API now uses CCH for the fastest path. Alternatives still
use bounded Dijkstra searches. Equal-cost paths may use different roads.

This first version targets small graphs. It chooses the lowest-degree
remaining junction with a linear scan at each elimination, so ordering
alone takes quadratic time. A nonempty update refreshes all shortcut
weights serially before the next parallel batch. The graph topology stays
fixed. The router expands shortcuts back to the original road IDs.
