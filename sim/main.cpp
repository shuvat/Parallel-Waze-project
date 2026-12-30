// Command line runner. `./waze --help` lists the options.
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <exception>
#include <map>
#include <string>
#include "sim.h"

int main(int argc, char** argv) {
    std::map<std::string, std::string> opt = {
        {"map", ""}, {"engine", "cch"}, {"grid", "24"}, {"cells", "8"}, {"vehicles", "6000"}, {"duration", "1800"}, {"max-time", "7200"},
        {"mode", "booking"}, {"threads", std::to_string(omp_get_max_threads())}, {"seed", "1"},
        {"stability", "1"}, {"road", "1"}, {"bpr-cap", "0.5"}, {"disobey", "0"}, {"min-trip", "1000"}, {"check", "0"}, {"csv", "0"}};
    for (int i = 1; i < argc; i++) {
        std::string a = argv[i];
        if (a.rfind("--", 0) != 0 || !opt.count(a.substr(2)) || i + 1 >= argc) {
            printf("options (with defaults):\n");
            for (auto& o : opt) printf("  --%s %s\n", o.first.c_str(), o.second.c_str());
            printf("map: prefix of a real map, e.g. data/monaco. Without it: a synthetic grid.\n"
                   "engine: cch | dijkstra (routing library) | mock.\n"
                   "mode: none | current | booking.  grid: side of the city in junctions.\n"
                   "cells: cells per side (the map has cells^2 cells).\n");
            return a == "--help" ? 0 : 1;
        }
        opt[a.substr(2)] = argv[++i];
    }
    auto num = [&](const char* k) { return atof(opt[k].c_str()); };

    Params p;
    const std::string& m = opt["mode"];
    if (m != "none" && m != "current" && m != "booking") { fprintf(stderr, "unknown mode\n"); return 1; }
    p.mode = m == "none" ? Mode::None : m == "current" ? Mode::Current : Mode::Booking;
    p.bpr_cap_ratio = num("bpr-cap");
    p.p_disobey = num("disobey");
    p.road_protocol = num("road") != 0;
    if (num("stability") == 0) p.disable_stability();

    const int side = (int)num("grid"), threads = (int)num("threads");
    if (side < 2 || threads < 1) { fprintf(stderr, "bad grid or threads\n"); return 1; }
    omp_set_num_threads(threads);
    const int per_side = (int)num("cells");
    const std::string& en = opt["engine"];
    if (en != "cch" && en != "dijkstra" && en != "mock") { fprintf(stderr, "unknown engine\n"); return 1; }
    Network net;
    std::unique_ptr<RouteEngine> engine;
    double prep = omp_get_wtime();
    try {
        net = opt["map"].empty() ? make_grid(side, side, per_side, (uint64_t)num("seed"), p)
                                 : load_map(opt["map"], per_side * per_side, p);
        engine = en == "mock" ? make_mock_engine(net, p) : make_router_engine(net, p, en == "cch", threads);
    } catch (const std::exception& e) { fprintf(stderr, "%s\n", e.what()); return 1; }
    prep = omp_get_wtime() - prep;
    Sim sim(net, p, *engine, threads);
    sim.set_demand(make_rush_hour(net, 6, num("vehicles"), num("duration"), (uint64_t)num("seed") + 100,
                                  num("min-trip")));

    const bool check = num("check") != 0;
    double t0 = omp_get_wtime();
    if (check) {
        while (sim.now < num("max-time")) {
            sim.step();
            std::string err = sim.check();
            if (!err.empty()) { fprintf(stderr, "t=%.1f: %s\n", sim.now, err.c_str()); return 2; }
        }
    } else sim.run(num("max-time"));
    double wall = omp_get_wtime() - t0;
    Summary s = sim.summary();
    const Counters& c = s.c;
    double ms_step = 1e3 * s.wall.move / s.steps;
    double ms_round = 1e3 * (s.wall.boards + s.wall.segments + s.wall.decide + s.wall.engine) / s.rounds;

    if (num("csv") != 0) {
        // mode,threads,trips,finished,mean,median,p95,reroutes,sacrifice,queries,wall,ms_step,
        // ms_round,ms_boards,ms_segments,ms_decide,ms_engine,hash
        printf("%s,%d,%d,%d,%.1f,%.1f,%.1f,%.3f,%.2f,%ld,%.3f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%016llx\n",
               m.c_str(), threads, s.trips, s.finished, s.mean, s.median, s.p95, s.reroutes, s.sacrifice,
               c.queries, wall, ms_step, ms_round, 1e3 * s.wall.boards / s.rounds,
               1e3 * s.wall.segments / s.rounds, 1e3 * s.wall.decide / s.rounds,
               1e3 * s.wall.engine / s.rounds, (unsigned long long)s.hash);
        return 0;
    }
    printf("map: %d junctions, %d segments, %d cells | mode %s, engine %s (ready in %.2f s), %d threads\n", net.n_nodes, net.n_edges,
           net.n_cells, m.c_str(), en.c_str(), prep, threads);
    printf("trips: %d, finished %d, simulated %.0f s\n", s.trips, s.finished, s.sim_time);
    printf("travel time [s]: mean %.1f, median %.1f, p95 %.1f\n", s.mean, s.median, s.p95);
    printf("per driver: %.3f reroutes, %.2f s sacrificed\n", s.reroutes, s.sacrifice);
    printf("funnel: %ld in | stopped by rules %ld, by small delay %ld | saved route used %ld | to engine %ld\n",
           c.funnel_in, c.stop_rules, c.stop_delay, c.hit_saved, c.to_engine);
    printf("reroutes: self %ld, moved by road %ld, recruited %ld, disobeyed %ld | gridlocks released %ld\n",
           c.self_reroutes, c.moves, c.recruits, c.disobeyed, c.rotations);
    printf("protocol: %ld asked, %ld bids, %ld approved, %ld alerts\n", c.asks, c.bids, c.approvals, c.alerts);
    printf("engine queries: %ld | booking messages %ld (%ld records)\n", c.queries, c.booking_msgs, c.bookings);
    printf("wall %.2f s | movement step %.3f ms | routing round %.3f ms\n", wall, ms_step, ms_round);
    printf("fingerprint %016llx\n", (unsigned long long)s.hash);
}
