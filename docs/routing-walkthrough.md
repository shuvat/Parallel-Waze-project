# How a routing round works

The simulation decides which vehicles need a route and supplies current travel
times. The router returns up to three paths per request. The simulation then
scores those options using its forecast and decides which reservations to make.

## Follow one driver

Run `make demo` to see the current-cost choices. The road numbers in the
output are zero-based row IDs from [the road file](../data/diamond.roads).

| Path from 0 to 3 | Edge IDs | Normal | During the slowdown |
|---|---|---:|---:|
| 0 → 1 → 3 | 0, 1 | 5 + 5 = 10 s | 5 + 20 = 25 s |
| 0 → 2 → 3 | 2, 3 | 6 + 6 = 12 s | 6 + 6 = 12 s |

The 12-second option qualifies as an alternative when the best time is 10
seconds. During the slowdown, the 25-second option exceeds the detour limit
of 1.25 × 12 = 15 seconds. When road 1 clears, the original route wins again.

Now run `make trips`. The [replay](../examples/trips.c) adds an approach road
from 4 to 0. The first driver leaves at second 0. At second 1 the driver is
still on the approach, so the replacement starts at junction 0 at second 3.
Taking road 0 would put the driver on road 1 at second 8. The scripted
slowdown begins at second 6, so the driver would arrive at second 28.
The other route arrives at second 15. The replay knows the future exactly.
Real predictions must come from the simulation.

## How the router finds the options

1. [Graph storage](../src/graph.c) groups the IDs of outgoing and incoming
   roads into contiguous arrays called compressed sparse row indexes. The
   outgoing roads of vertex `v` occupy the slice from `offset[v]` up to,
   but excluding, `offset[v + 1]`. Parallel roads keep distinct IDs.
2. [Dijkstra](../src/dijkstra.c) expands the junction with the smallest
   known travel time. A cheaper way to reach a neighbor replaces its distance
   and predecessor road. Positive durations let the search stop when the
   destination is removed from the heap with its current best distance.
3. [Customizable Contraction Hierarchies](../src/cch_build.c) are optional.
   A fixed elimination order determines potential shortcuts. If removing B
   connects A and C, the shortcut A → C can represent A → B → C. Updating
   costs can change whether a direct road or that detour wins. A
   [query](../src/cch_query.c) searches upward from both endpoints, chooses
   the cheapest meeting junction and expands shortcuts into original roads.
4. [Alternatives](../src/alternatives.c) use bounded searches from the origin
   and back from the destination. The router joins paths through up to 32
   intermediate junctions, one for each distinct path, preferring short paths
   that leave the fastest one early. It rejects loops, excessive shared travel time
   and local detours. This heuristic can return fewer than three paths.

## Where synchronization matters

**One caller controls a router.** Finish the previous batch, call
`router_update`, wait for it to return, then call `router_batch`. Calls on
the same router must never overlap, including two batches. An update uses a
second cost array for validation, but refreshes the CCH in place. Concurrent
queries could read a partially refreshed hierarchy. Two batches could also
overwrite the same worker's search arrays.

| Phase | What is shared | How work is coordinated |
|---|---|---|
| [Cost update](../src/router.c) | Current costs, next costs, hierarchy and version | One caller validates changes, refreshes the hierarchy, swaps the cost arrays and increments the version. Invalid changes leave the previous version usable. |
| [Full CCH refresh](../src/cch_metric.c) | Shortcut costs | The lower-ranked endpoint owns both directions of a shortcut. One worker writes them. The implicit barrier after each OpenMP loop finishes a level before the next level reads it. |
| Partial CCH refresh | Marked endpoints and their ancestors | Fewer than half the nodes marked triggers a serial pass in dependency order. This avoids starting a team and waiting at every level for a small amount of work. The threshold is a heuristic. |
| [Route batch](../src/router.c) | Read-only graph, costs and hierarchy | Worker threads reuse private heaps, distances and predecessor arrays. Request i writes only result i. The function returns after the parallel loop finishes. |
| Reservation decisions | Future road occupancy | The simulation should process competing choices in priority order so later vehicles see earlier reservations. This part is outside the router. |

**Why does Δ-stepping need atomics?** In the [comparison experiment](../bench/delta.c),
two threads in one search might find costs 12 and 9 for the same junction.
Both could read the old value 20, then the slower write of 12 could erase
the better 9. Compare-and-exchange retries against the latest value and
keeps the minimum. Independent vehicle searches have separate distance arrays.

**What does CRP parallelize?** The [one-level CRP experiment](../bench/crp.c)
recomputes boundary-to-boundary distances in changed geographic cells. Each
cell has one writer. Its distance queries run serially. Both CRP and
Δ-stepping are experiments. The live router uses Dijkstra or CCH.

## Explaining the measurements

In the [Monaco run](monaco-benchmark.csv), 256 requests with 104 changed
roads took 35.230 ms with one Dijkstra worker and 5.720 ms with eight using
dynamic scheduling. That is 35.230 ÷ 5.720 ≈ 6.16× speedup. CCH with static
scheduling took 0.747 ms and 0.300 ms respectively, or 2.49×. CCH still
finished sooner. Its eight-worker setup took another 41.036 ms once, so
the number of rounds sharing that setup matters.

For the exact API and ownership rules, see the
[simulation handoff](../README.md#simulation-handoff).
