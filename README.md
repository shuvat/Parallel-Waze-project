# Parallel Waze

The routing library uses C17. Run `make test` from the repository root.
You need Make and GCC with OpenMP. The Makefile defaults to `gcc-15` on macOS and `gcc` on Linux.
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

The benchmark replays identical requests for Dijkstra and CCH at each worker count, with one
warm-up and five timed rounds. It alternates between doubled and normal
costs on the selected roads. The setup column measures router creation
and optional CCH preprocessing once per configuration. Other times are
independent medians in milliseconds.
Speedup uses the median combined update and batch time relative to the
serial run with the same backend and workload. Throughput counts requests per second
during the batch. The last column counts requests with at least two paths
as a percentage of all timed requests. Total time excludes setup and result destruction.

## Optional CCH routing

Dijkstra is the default. Call `router_enable_cch(router)` between batches to
build a Customizable Contraction Hierarchy. Check for a zero return value.
The same batch API now uses CCH for the fastest path. Alternatives still
use bounded Dijkstra searches. Equal-cost paths may use different roads.

This first version targets small graphs. It chooses the lowest-degree
remaining junction with a linear scan at each elimination, so ordering
alone takes quadratic time. Full updates refresh shortcut
weights in parallel by dependency level before the next batch. The lower-ranked
endpoint owns both directions of each shortcut. A barrier separates levels.
The graph topology stays
fixed. The router expands shortcuts back to the original road IDs.

### Sample grid results

This historical [benchmark run](docs/grid-benchmark.csv) used an eight-core Apple M2,
GCC 15.2.0, `-O3 -fopenmp`, serial CCH refreshes, 576 junctions and 2,162 directed roads. Each
round changed 21 road costs (about 1%). These are median milliseconds for
the update and all requests together, excluding one-time setup.

| Requests | Paths requested | Workers | Dijkstra | CCH |
|---:|---:|---:|---:|---:|
| 100 | 1 | 8 | 0.339 | 0.633 |
| 1,000 | 1 | 1 | 13.396 | 2.358 |
| 1,000 | 1 | 8 | 3.048 | 1.029 |
| 1,000 | 3 | 1 | 56.892 | 50.783 |
| 1,000 | 3 | 8 | 12.293 | 10.768 |

On this grid, refreshing CCH costs took about 0.54 ms for eight workers.
That outweighed the query savings at 100 fastest-path requests. At 1,000
requests CCH finished sooner. Asking for alternatives reduced the advantage
because both backends use the same searches to find them. The crossover
will depend on the map and hardware.

## Import a real map

The offline converter uses Python and osmium. The C router has no Python
dependency. From the repository root, download an extract such as
[Monaco from Geofabrik](https://download.geofabrik.de/europe/monaco.html)
and run the following, adjusting the source path if needed.

```sh
mkdir -p build
python3.14 -m venv build/osm-env
build/osm-env/bin/python -m pip install osmium==4.4.0
build/osm-env/bin/python tests/test_import.py
build/osm-env/bin/python tools/import_osm.py build/monaco.osm.pbf build/monaco
```

The converter writes `build/monaco.nodes` and `build/monaco.roads`.
Keep source extracts outside `build` if you want to keep them across
`make clean`. Use another compatible Python version if needed.

Each consecutive pair of road points becomes a segment. The converter
retains parallel roads and handles one-way streets, reverse one-ways,
roundabouts and car access tags set to `no` or `private`. It skips missing
coordinates and excludes footpaths and private roads. Numeric speed limits
use km/h unless marked mph. Missing speeds use the road-class defaults in
[the converter](tools/import_osm.py). Capacity assumes one vehicle per
7.5 metres per direction, rounded down with a minimum of one. This is a
simulation model without turn restrictions or conditional traffic rules.

Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright),
available under the Open Database License.

### Updating shortcuts

A changed road marks its lower-ranked endpoint and that node's ancestors.
The router scans the level order and recalculates only marked nodes, using
all direct roads and lower triangles again. This handles cost increases,
closures and cheaper alternatives. If at least half of the nodes are marked,
the router switches to a full parallel refresh. The halfway threshold is a
starting heuristic. The input cost buffer is still copied on every update.

### Single-source comparison

[Δ-stepping](https://ae.iti.kit.edu/documents/people/sanders/papers/wmain.pdf)
in `bench/delta.c` groups distances into intervals of width Δ. It repeats
light-edge relaxations within the current interval, then handles heavy edges
once. OpenMP threads share distances using atomic minimum updates. This
simple version scans vertex labels to find the next interval. It is a
distance-only experiment, separate from the live route selection API.

### Cell-based comparison

The [Customizable Route Planning](https://www.microsoft.com/en-us/research/wp-content/uploads/2011/05/crp-sea.pdf)
comparison in `bench/crp.c` uses one level of geographic grid cells. Each
cell stores directed travel times between boundary nodes. The first refresh
builds every table. After that, only cells containing changed internal roads
need work. Crossing roads use current costs directly. OpenMP assigns each
dirty cell to one worker. A distance query uses normal roads in its start
and destination cells, and boundary shortcuts in intermediate cells.
