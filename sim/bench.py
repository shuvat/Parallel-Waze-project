#!/usr/bin/env python3
"""Simulation benchmarks. Usage: python3 sim/bench.py build/waze [quality|scaling|engines|all]
Needs only the standard library. Raw rows go to docs/simulation-*.csv."""
import csv, os, statistics as st, subprocess, sys

EXE = os.path.abspath(sys.argv[1]) if len(sys.argv) > 1 else "build/waze"
WHAT = sys.argv[2] if len(sys.argv) > 2 else "all"
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "docs")
MONACO = os.path.join(OUT, "..", "data", "monaco")
COLS = ("mode threads trips finished mean median p95 reroutes sacrifice queries wall "
        "ms_step ms_round ms_boards ms_segments ms_decide ms_engine hash").split()

def run(**opt):
    args = [EXE, "--csv", "1"]
    for k, v in opt.items():
        args += ["--" + k.replace("_", "-"), str(v)]
    line = subprocess.run(args, check=True, capture_output=True, text=True).stdout.strip()
    return dict(zip(COLS, line.split(",")))

def save(name, rows):
    os.makedirs(OUT, exist_ok=True)
    with open(os.path.join(OUT, name), "w", newline="") as f:
        w = csv.DictWriter(f, rows[0].keys()); w.writeheader(); w.writerows(rows)

def quality(seeds=3):
    variants = [
        ("no rerouting", dict(mode="none")),
        ("current density", dict(mode="current")),
        ("booking (full)", dict(mode="booking")),
        ("booking, no road protocol", dict(mode="booking", road=0)),
        ("booking, no stability rules", dict(mode="booking", stability=0)),
        ("booking, BPR u=Nmax", dict(mode="booking", bpr_cap=1.0)),
    ]
    rows = []
    for name_of_map, base, demand in (("grid 24x24", {}, (15000, 25000, 35000)),
                                      ("Monaco", dict(map=MONACO), (6000, 9000))):
        for n in demand:
            print(f"\n{name_of_map}, {n} vehicles requested, {seeds} seeds: mean (min..max)")
            print(f"{'variant':30}{'mean trip [s]':>24}{'p95 [s]':>9}{'reroutes':>10}{'queries':>10}{'unfinished':>11}")
            for name, opt in variants:
                rs = [run(vehicles=n, seed=s, **base, **opt) for s in range(1, seeds + 1)]
                rows += [dict(map=name_of_map, variant=name, vehicles=n, seed=s + 1, **r) for s, r in enumerate(rs)]
                f = lambda k: [float(r[k]) for r in rs]
                m = f("mean"); lost = sum(int(r["trips"]) - int(r["finished"]) for r in rs)
                print(f"{name:30}{st.mean(m):>9.0f} ({min(m):.0f}..{max(m):.0f})".ljust(54) +
                      f"{st.mean(f('p95')):>9.0f}{st.mean(f('reroutes')):>10.2f}{st.mean(f('queries')):>10.0f}{lost:>11}",
                      flush=True)
    save("simulation-quality.csv", rows)

def engines():
    rows = []
    print("\nsame traffic with each engine")
    print(f"{'map':14}{'engine':12}{'mean trip [s]':>14}{'queries':>10}{'decide [ms]':>13}{'update [ms]':>13}{'round [ms]':>12}")
    for name, opt in (("grid 24x24", dict(vehicles=35000)), ("Monaco", dict(map=MONACO, vehicles=9000))):
        for e in ("mock", "dijkstra", "cch"):
            r = run(engine=e, **opt)
            rows.append(dict(map=name, engine=e, **r))
            print(f"{name:14}{e:12}{float(r['mean']):>14.0f}{r['queries']:>10}{r['ms_decide']:>13}{r['ms_engine']:>13}{r['ms_round']:>12}")
    save("simulation-engines.csv", rows)

def scaling(repeats=2):
    cores = os.cpu_count() or 1
    threads = [t for t in (1, 2, 4, 8, 16, 32) if t <= cores]
    if cores not in threads: threads.append(cores)
    rows = []
    # The big map is cut at 900 s to keep the benchmark short.
    for grid, n, cells, until in ((24, 30000, 8, 7200), (60, 120000, 12, 900)):
        print(f"\nmap {grid}x{grid}, {n} vehicles: best of {repeats}, milliseconds")
        print(f"{'threads':>8}{'step':>10}{'round':>10}{'boards':>10}{'segments':>10}{'decide':>10}{'engine':>10}"
              f"{'speedup step':>14}{'speedup round':>15}")
        base = None; hashes = set()
        for t in threads:
            rs = [run(grid=grid, vehicles=n, threads=t, cells=cells, max_time=until) for _ in range(repeats)]
            for r in rs: hashes.add(r["hash"])
            b = {k: min(float(r[k]) for r in rs) for k in COLS if k.startswith("ms_")}
            base = base or b
            rows.append(dict(grid=grid, vehicles=n, threads=t, **b))
            print(f"{t:>8}" + "".join(f"{b[k]:>10.3f}" for k in
                  ("ms_step", "ms_round", "ms_boards", "ms_segments", "ms_decide", "ms_engine")) +
                  f"{base['ms_step'] / b['ms_step']:>14.2f}{base['ms_round'] / b['ms_round']:>15.2f}")
        print("identical results for all thread counts:", len(hashes) == 1)
    save("simulation-scaling.csv", rows)

if WHAT in ("quality", "all"): quality()
if WHAT in ("scaling", "all"): scaling()
if WHAT in ("engines", "all"): engines()
