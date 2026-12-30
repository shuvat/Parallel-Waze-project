// Construction, main loop, results and invariants.
#include "sim.h"
#include <algorithm>
#include <cmath>
#include <cstring>

void Counters::add(const Counters& o) {
    static_assert(sizeof(Counters) % sizeof(long) == 0, "only longs");
    long* a = reinterpret_cast<long*>(this);
    const long* b = reinterpret_cast<const long*>(&o);
    for (size_t i = 0; i < sizeof(Counters) / sizeof(long); i++) a[i] += b[i];
}

Sim::Sim(const Network& net, const Params& pp, RouteEngine& eng, int thr)
    : g(net), p(pp), engine(eng), threads(std::max(1, thr)) {
    const int E = g.n_edges, C = g.n_cells;
    seg.resize(E); count.assign(E, 0); closed.assign(E, 0); entered.assign(E, 0);
    snap.assign((size_t)E * WINDOWS, 0.f);
    pending.resize(C); bid_in.resize(C);

    lane_begin.assign(1, 0);
    int off = 0;
    for (int e = 0; e < E; e++) {
        // By physical length: with several lanes, one may hold more than nmax / lanes.
        int cap = (int)(g.length[e] / (p.car_len + p.min_gap)) + 2;
        for (int k = 0; k < g.lanes[e]; k++) {
            ring_off.push_back(off); ring_cap.push_back(cap);
            off += cap;
        }
        lane_begin.push_back((int)ring_off.size());
    }
    ring.assign(off, -1);
    ring_head.assign(ring_off.size(), 0); ring_len.assign(ring_off.size(), 0);
    ring_mark.assign(E, -1);
    lane_used.assign(ring_off.size(), -1);

    req_box.init(threads, C); dep_box.init(threads, C); grant_box.init(threads, C);
    book_box.init(threads, C); event_box.init(threads, C); bid_box.init(threads, C);
    td.resize(threads);
    for (auto& t : td) {
        t.ws = engine.make_workspace();
        t.delta.assign((size_t)E * WINDOWS, 0.f);
        t.delta_mark.assign(E, 0);
    }
}

void Sim::set_demand(std::vector<Trip> trips) {
    std::stable_sort(trips.begin(), trips.end(), [](const Trip& a, const Trip& b) { return a.t < b.t; });
    size_t n = trips.size();
    veh.assign(n, {}); state.assign(n, V_FUTURE);
    x_old.assign(n, 0); x_new.assign(n, 0); speed.assign(n, 0);
    edge.assign(n, -1); lane.assign(n, -1); owner.assign(n, -1);
    for (size_t v = 0; v < n; v++) {
        veh[v].src = trips[v].src; veh[v].dst = trips[v].dst; veh[v].t_spawn = trips[v].t;
    }
    next_spawn = 0;
}

void Sim::run(double max_time) {
    while (now < max_time) {
        step();
        if (step_no % 200 == 0 &&
            std::all_of(state.begin(), state.end(), [](VState s) { return s == V_DONE; })) break;
    }
}

Summary Sim::summary() const {
    Summary s;
    std::vector<double> times;
    double reroutes = 0, sacrifice = 0;
    uint64_t h = 1469598103934665603ull;
    auto feed = [&](const void* ptr, size_t len) {
        auto b = static_cast<const unsigned char*>(ptr);
        for (size_t i = 0; i < len; i++) h = (h ^ b[i]) * 1099511628211ull;
    };
    for (size_t v = 0; v < veh.size(); v++) {
        const Vehicle& r = veh[v];
        feed(&r.t_done, 4); feed(&r.reroutes, 4); feed(&r.sacrificed, 4); feed(&x_old[v], 4);
        s.trips++;
        reroutes += r.reroutes; sacrifice += r.sacrificed;
        if (r.t_done >= 0) { s.finished++; times.push_back(r.t_done - r.t_spawn); }
        else if (r.t_spawn < now) times.push_back(now - r.t_spawn);   // unfinished: a lower bound
    }
    if (!times.empty()) {
        std::sort(times.begin(), times.end());
        for (double x : times) s.mean += x;
        s.mean /= times.size();
        s.median = times[times.size() / 2];
        s.p95 = times[(size_t)(times.size() * 0.95)];
        s.reroutes = reroutes / s.trips; s.sacrifice = sacrifice / s.trips;
    }
    for (auto& t : td) s.c.add(t.c);       // reduction of the private counters
    s.sim_time = now; s.wall = wall; s.steps = step_no; s.rounds = round_no;
    s.vehicle_steps = vehicle_steps; s.hash = h;
    return s;
}

std::string Sim::check() const {
    std::vector<uint8_t> seen(veh.size(), 0);
    for (int e = 0; e < g.n_edges; e++) {
        int n = 0;
        for (int l = lane_begin[e]; l < lane_begin[e + 1]; l++) {
            n += ring_len[l];
            for (int i = 0; i < ring_len[l]; i++) {
                int v = at(l, i);
                if (seen[v]++) return "vehicle appears twice";
                if (state[v] != V_DRIVING || edge[v] != e || lane[v] != l) return "record does not match lane";
                if (owner[v] != g.cell[e]) return "wrong owner";
                if (veh[v].route[veh[v].idx] != e) return "route does not match position";
                if (x_old[v] < 0 || x_old[v] > g.length[e]) return "position outside segment";
                if (i > 0 && x_old[at(l, i - 1)] - p.car_len - x_old[v] < p.min_gap - 0.01) return "collision";
            }
        }
        if (n != count[e]) return "count does not match lanes";
        if (n > g.nmax[e]) return "segment over capacity";
    }
    for (size_t v = 0; v < veh.size(); v++) {
        if ((state[v] == V_DRIVING) != (seen[v] == 1)) return "vehicle lost";
        const auto& r = veh[v].route;
        for (size_t i = 1; i < r.size(); i++)
            if (g.to[r[i - 1]] != g.from[r[i]]) return "route is not connected";
    }
    return "";
}
