# Parallel Waze: notes for Claude Code

University project (parallel computing), two students. Deadline for code and benchmarks:
10 January 2027. Report: 21 January 2027.

## Rules
- **Never push, open a pull request, or change anything on GitHub without explicit
  permission.** Commit only when asked.
- Answer in simple, clear Hebrew. Do not start a line with an English term. Code and comments
  are in English.
- The students present and defend this code. Prefer simple code, and explain design choices.

## Layout
- `include/`, `src/`, `bench/`: routing library in C17, written by Yuval. Change its public
  interface only when needed, and say so clearly.
- `sim/`: traffic simulation in C++17, the other student's part. Start from `sim/sim.h`; the
  guide is `sim/README.md` (what each file does, deviations from the design, results, what is missing).
- `sim/engine_router.cpp`: the only place where the two parts meet.
- `tests/`, `data/` (small fixtures and the Monaco map), `docs/` (plans, benchmark CSV files).

## Commands
- `make`, `make test`, `make test-routing`, `make test-sim`, `make bench-sim`
- `./build/waze --help`; add `--check 1` to verify all invariants after every step.
- After changing `tools/import_osm.py`: `python3 tests/test_import.py` (needs `pip install osmium`).

## Invariants to keep
- In one parallel phase a cell is processed by one thread, and only it writes that cell's
  segments, boards and vehicles. No locks and no atomics in `sim/`.
- Cells communicate only through `Mailbox`, which sorts. Results must be identical for every
  number of threads (tested).
- `router_update` never overlaps `router_query`. Each thread uses its own router worker.
- All thresholds live in `sim/config.h`.
