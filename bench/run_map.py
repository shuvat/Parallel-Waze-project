"""Run matched workloads and check all distance checksums before reporting."""

import os
import subprocess
import sys

prefix = sys.argv[1]
limit = min(os.cpu_count() or 1, int(os.getenv("OMP_THREAD_LIMIT", "8")))
threads = [w for w in (1, 2, 4, 8) if w <= limit]


def measure(name, workers, percent, schedule):
    cmd = ["./build/map", prefix + ".nodes", prefix + ".roads", name,
           str(workers), str(percent)]
    env = dict(os.environ, OMP_SCHEDULE=schedule)
    return subprocess.check_output(cmd, env=env, text=True).strip().split(",")


print("backend,workers,schedule,change_pct,nodes,roads,changes,destinations,reachable,"
      "setup_ms,update_ms,query_ms,total_ms,peak_mib,checksum,speedup,queries_s")
for percent in (0, 1, 10):
    reference = None
    for name in ("dijkstra", "cch", "crp", "sssp", "delta"):
        if name in ("sssp", "delta") and percent:
            continue
        for schedule in (["static", "dynamic"] if name in ("dijkstra", "cch") else ["fixed"]):
            for workers in ([1] if name == "sssp" else threads):
                row = measure(name, workers, percent, "static" if schedule == "fixed" else schedule)
                if name in ("dijkstra", "sssp") and workers == 1 and schedule != "dynamic":
                    reference = row[-1]
                if row[-1] != reference:
                    raise RuntimeError(f"{name} disagrees with Dijkstra")
                total = float(row[8])
                if workers == 1:
                    baseline = total
                queries = 1 if name in ("sssp", "delta") else int(row[3])
                rate = 1000 * queries / float(row[7]) if float(row[7]) else 0
                speedup = baseline / total if total else 0
                print(name, workers, schedule, percent, *row, f"{speedup:.2f}", f"{rate:.1f}", sep=",")
