# Parallel Waze

The project has two parts that build together:

- **Routing library** (C17, `include/`, `src/`): road graph, Dijkstra, CCH, alternatives.
- **Traffic simulation** (C++17, `sim/`): vehicles, booking boards, congestion and
  rerouting. See the [simulation guide (Hebrew)](sim/README.md).

```sh
make                    # builds build/waze
make test               # tests of both parts
./build/waze --vehicles 35000 --mode booking --threads 4
./build/waze --map data/monaco --vehicles 9000
./build/waze --help
make bench-sim          # simulation benchmarks, a few minutes
```

The rest of this file describes the routing library.

Start with the [routing walkthrough](docs/routing-walkthrough.md) for a
worked trip and the synchronization decisions. For integration, see the
[simulation handoff](#simulation-handoff).

The routing library uses C17. Run `make test-routing` from the repository root.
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
time. Junctions that give the same path count once. Candidates are ranked by
twice their time plus the time they share with the fastest path, so that short
routes that leave it early come first. It rejects loops, routes sharing over 80% of an accepted route's time,
and avoidable local detours around the intermediate junction. Fewer paths
may qualify. The simulation chooses among them using predicted traffic.

The batch call must come from one thread. A caller that already runs a parallel
region uses `router_query(router, worker, request, max_paths, &result)` instead.
Each thread passes its own worker number. `graph_create` builds a graph from
arrays instead of files.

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
The same batch API uses CCH for the fastest path and for local detour
checks. Two bounded Dijkstra searches identify candidate junctions. Equal-cost paths may use different roads.

This first version targets small graphs. It chooses the lowest-degree
remaining junction with a linear scan at each elimination, so ordering
alone takes quadratic time. Full updates refresh shortcut
weights in parallel by dependency level before the next batch. The lower-ranked
endpoint owns both directions of each shortcut. A barrier separates levels.
The graph topology stays
fixed. The router expands shortcuts back to the original road IDs.

### Sample grid results

This historical [benchmark run](docs/grid-benchmark.csv) predates the current ranking of
alternatives. It used an eight-core Apple M2,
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
7.5 metres per lane, rounded down with a minimum of one. The lane count comes from
the `lanes` tag, or a default by road class. This is a
simulation model without turn restrictions or conditional traffic rules.

For the simulation add `--junctions-only`. It joins the points that only draw a
bend, so a road runs from junction to junction. Otherwise most segments are
shorter than a car. `data/monaco` was made this way from an old (2012) extract in the
[GraphHopper test files](https://github.com/graphhopper/graphhopper/tree/master/core/files):
446 junctions and 865 directed roads.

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

## Real-map experiments

After import, run `make -s bench-map MAP=build/monaco > build/results.csv`.
The runner starts one process per configuration and checks each workload's
distance checksum against Dijkstra. It reports process peak resident memory
in MiB (macOS or Linux), including graph storage and runtime overhead. It
uses one warm-up and nine measured rounds. Each timing column has its own
median. Setup includes preprocessing and excludes file loading. The speedup
baseline is one worker for the same algorithm, schedule and update percentage.

- The batch has 256 deterministic origin/destination pairs. Unreachable
  requests remain in the timing. Travel times alternate between normal and
  doubled on the selected roads. `OMP_SCHEDULE` controls the live batch loop.
  The sweep compares static and dynamic scheduling.
- CCH and Dijkstra return full paths. CRP returns distances only, using an
  8 by 8 grid. Its workers parallelize cell updates, and queries run serially.
  Compare update times separately. CRP reads the prepared cost array directly,
  while live routers also validate changes and copy the cost buffer.
- `sssp` is single-source Dijkstra. Compare it only with `delta`, which uses
  a 10,000 ms bucket width. Each query covers every destination from one
  source. Δ-stepping includes scratch allocation per call. Dijkstra reuses
  its search arrays. The `fixed` schedule label means no batch scheduling
  sweep applies.

### Monaco results

The [recorded run](docs/monaco-benchmark.csv) used GCC 15.2.0 with
`-O3 -fopenmp` on an eight-core Apple M2. The Geofabrik extract had SHA-256
`e43e2a4d0cddb9bf21794cb8f27e12bcc0941a3fa4d57d507b3dfd555cf10f80`.
It produced 6,899 nodes and 10,440 roads. Later extracts can differ.
Of 256 requests, 223 were reachable. With 104 roads updated per round,
the following measurements include updates and queries, excluding setup.

| Algorithm | Schedule | 1 worker (ms) | 8 workers (ms) | 8-worker peak (MiB) |
|---|---|---:|---:|---:|
| Dijkstra | Dynamic | 35.230 | 5.720 | 4.09 |
| CCH | Static | 0.747 | 0.300 | 8.14 |
| CRP distances | Fixed | 11.411 | 11.098 | 3.59 |

CCH took 41.036 ms to set up with eight workers and static scheduling.
Its 0.107 ms update time was slightly higher than the one-worker 0.085 ms.
CRP update time fell from 0.640 to 0.341 ms, while its serial queries
dominated total time. For the separate single-source workload, Dijkstra
took 0.235 ms and Δ-stepping took 2.581 ms with one worker and 29.613 ms
with eight. Small frontiers and repeated thread synchronization may make
this a poor workload for this implementation of Δ-stepping.

## Simulation handoff

Run `make library` to produce `build/librouting.a` and include `routing.h`
and `trips.h` in the simulation. The example below uses the public headers
and library alone. Replace `examples/trips.c` with the simulation sources
when available. Use `gcc` on Linux.

```sh
make library
gcc-15 -std=c17 -fopenmp -Iinclude examples/trips.c build/librouting.a -lm -o build/replay
./build/replay
```

Run `make trips` for the [standalone replay](examples/trips.c). The
[trip helpers](include/trips.h) keep vehicle positions and reservations in
the simulation. Call them in this order each round.

1. Apply all current travel-time changes in one `router_update`. On failure,
   keep the previous version or retry with corrected inputs.
2. For new trips use origin and destination. For a moving vehicle call
   `request_after_edge` and keep the occupied road. Submit only affected
   vehicles in one `router_batch`. The result order matches the request order.
3. Check each status. If no path exists, the simulation decides whether to
   wait or retry. For each valid option, call `path_arrival_ms` with the
   absolute time the vehicle will finish its current road. The callback
   returns a **duration** at each predicted entry time. Reject an arrival
   of `UINT64_MAX`. Apply reservation and switching rules in vehicle
   priority order.
4. Move the chosen suffix into a separate, unused `Path` with
   `result_take_path`. This removes the option and shifts later indices.
   Destroy the remaining options with `result_destroy`. Release the old
   suffix with `path_destroy` before replacing it. Never free a pointer
   into the middle of the original path.

The replay plans three departures before a scripted slowdown, reconsiders
each vehicle on the approach road and reports completion, travel time and
reroutes. Its forecast knows the exact future slowdown. The example checks
the API and time arithmetic. Measuring prediction quality requires the
team's traffic simulation and reservation model.
