# Parallel Waze

The routing library uses C17. Run `make test` from the repository root with
GCC and Make. The Makefile defaults to `gcc-15` on macOS and `gcc` on Linux.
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

Create a router with `router_create(graph, 1)`. Call `router_batch` with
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
