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
