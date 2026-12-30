// The test scenarios from the architecture document. Invariants (no collisions, nobody
// lost, capacity, route matches position) are checked after every single step.
#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include "sim.h"

static int failures = 0;
#define CHECK(cond, ...) do { if (!(cond)) { failures++; printf("  FAILED %s: ", #cond); \
    printf(__VA_ARGS__); printf("\n"); } } while (0)

struct World {
    Params p; Network net; std::unique_ptr<RouteEngine> eng; std::unique_ptr<Sim> sim;
    World(Params pp, std::function<Network(const Params&)> build, std::vector<Trip> trips, int threads = 4)
        : p(pp), net(build(pp)) {
        eng = make_router_engine(net, p, true, threads);
        sim = std::make_unique<Sim>(net, p, *eng, threads);
        sim->set_demand(std::move(trips));
    }
    bool run(double until, std::function<void()> each = {}) {
        while (sim->now < until) {
            sim->step();
            std::string e = sim->check();
            if (!e.empty()) { CHECK(false, "t=%.1f %s", sim->now, e.c_str()); return false; }
            if (each) each();
        }
        return true;
    }
};
static bool valid(const Network& g, const Route& r, int s, int t) {
    for (int e : r.edges) { if (g.from[e] != s) return false; s = g.to[e]; }
    return s == t;
}
static double cost(const Route& r) { double c = 0; for (float x : r.times) c += x; return c; }

static Network equal_roads(const Params& p) { return make_two_roads(1, 1, 1500, 1500, p); }
static Network city(const Params& p) { return make_grid(12, 12, 4, 3, p); }
static std::vector<Trip> city_trips(double n, const Params& p) {
    Network g = city(p); return make_rush_hour(g, 4, n, 900, 5);
}

static void two_equal_roads() {
    printf("two equal parallel roads split evenly\n");
    World w({}, equal_roads, make_flow(0, 5, 0.6, 1200, 1));
    if (!w.run(2400)) return;
    double a = w.sim->entered[2], b = w.sim->entered[4];
    printf("  road 1: %.0f, road 2: %.0f\n", a, b);
    CHECK(a / (a + b) > 0.4 && a / (a + b) < 0.6, "share %.2f", a / (a + b));
    CHECK(w.sim->summary().finished == (int)w.sim->veh.size(), "not all arrived");
}

static void two_unequal_roads() {
    printf("a 2-lane road gets more traffic than a parallel 1-lane road\n");
    World w({}, [](const Params& p) { return make_two_roads(2, 1, 1500, 1500, p); }, make_flow(0, 5, 0.9, 1200, 1));
    if (!w.run(2400)) return;
    double a = w.sim->entered[2], b = w.sim->entered[4];
    printf("  2 lanes: %.0f, 1 lane: %.0f\n", a, b);
    CHECK(a > 1.4 * b && a < 2.6 * b, "ratio %.2f", a / b);
}

static void bottleneck() {
    printf("overload: vehicles are moved, and only a part of them\n");
    // Road 2 is longer, so everybody prefers road 1; but one lane passes only ~0.35 veh/s.
    World w({}, [](const Params& p) { return make_two_roads(1, 1, 1500, 2000, p); }, make_flow(0, 5, 0.5, 1200, 1));
    double peak = 0;
    if (!w.run(3000, [&] { peak = std::max(peak, (double)w.sim->count[2] / w.net.nmax[2]); })) return;
    printf("  road 1: %ld, road 2: %ld, highest real density of road 1: %.2f\n", w.sim->entered[2], w.sim->entered[4], peak);
    CHECK(w.sim->entered[4] > 0 && w.sim->entered[2] > w.sim->entered[4], "no sensible split");
    CHECK(peak < 0.85, "road 1 became hard congested: %.2f", peak);
}

static void road_moves_vehicles() {
    printf("road protocol in a loaded city: budget and reroute limit are kept\n");
    Params p;
    World w(p, city, city_trips(9000, p));
    if (!w.run(3000)) return;
    Summary s = w.sim->summary();
    printf("  %ld asked, %ld bids, %ld moved, %ld recruited\n", s.c.asks, s.c.bids, s.c.moves, s.c.recruits);
    CHECK(s.c.moves > 0, "nobody was moved");
    for (auto& v : w.sim->veh) {
        CHECK(v.sacrificed <= p.budget_sec + 0.01, "budget exceeded: %.1f", v.sacrificed);
        CHECK(v.reroutes <= p.max_reroutes, "too many reroutes: %d", v.reroutes);
    }
}

static void accident() {
    printf("accident: road 1 closes, everybody who can still turn does so, then it reopens\n");
    World w({}, equal_roads, make_flow(0, 5, 0.5, 1200, 1));
    w.sim->add_closure(1, 300, 900);
    long at_close = -1, at_open = -1;
    int still = -1;
    if (!w.run(3000, [&] {
            Sim& s = *w.sim;
            if (s.now == 300) at_close = s.entered[1];
            if (s.now == 310) {        // one round later
                still = 0;
                for (size_t v = 0; v < s.veh.size(); v++)
                    if (s.state[v] == V_DRIVING)
                        for (size_t i = s.veh[v].idx + 1; i < s.veh[v].route.size(); i++) still += s.veh[v].route[i] == 1;
            }
            if (s.now == 900) at_open = s.entered[1];
        })) return;
    printf("  entries while closed: %ld, vehicles still planning to use it one round later: %d\n", at_open - at_close, still);
    CHECK(at_open == at_close, "vehicles entered a closed road");
    CHECK(still == 0, "%d not rerouted", still);
    CHECK(w.sim->entered[1] > at_open, "road is not used after reopening");
    CHECK(w.sim->summary().finished == (int)w.sim->veh.size(), "not all arrived");
}

static void no_oscillation() {
    printf("stability: the split between equal roads does not swing\n");
    World w({}, equal_roads, make_flow(0, 5, 0.6, 1800, 2));
    long a0 = 0, b0 = 0; double lo = 1, hi = 0;
    if (!w.run(1800, [&] {
            Sim& s = *w.sim;
            if (s.step_no % 600 || s.now < 600) return;     // share in every 5 minutes
            double a = s.entered[2] - a0, b = s.entered[4] - b0;
            if (a0 + b0 > 0) { lo = std::min(lo, a / (a + b)); hi = std::max(hi, a / (a + b)); }
            a0 = s.entered[2]; b0 = s.entered[4];
        })) return;
    printf("  share of road 1 per 5 minutes: between %.2f and %.2f\n", lo, hi);
    CHECK(lo > 0.3 && hi < 0.7, "swinging");
}

static void disobedient() {
    printf("drivers who ignore instructions still arrive\n");
    Params p; p.p_disobey = 0.05;
    World w(p, city, city_trips(2000, p));
    if (!w.run(3000)) return;
    Summary s = w.sim->summary();
    printf("  %ld wrong turns, %d of %d arrived\n", s.c.disobeyed, s.finished, s.trips);
    CHECK(s.c.disobeyed > 0 && s.finished == s.trips, "lost drivers");
}

static void deterministic() {
    printf("same result for every number of threads\n");
    for (Mode m : {Mode::None, Mode::Current, Mode::Booking}) {
        uint64_t first = 0;
        for (int threads : {1, 2, 3, 8}) {
            Params p; p.mode = m; p.p_disobey = 0.01;
            World w(p, city, city_trips(8000, p), threads);
            w.sim->add_closure(100, 400, 800);
            w.sim->run(1500);
            uint64_t h = w.sim->summary().hash;
            if (threads == 1) first = h;
            CHECK(h == first, "mode %d differs with %d threads", (int)m, threads);
        }
    }
}

static void engines_agree() {
    printf("CCH, the library's Dijkstra and the independent mock find equally fast routes\n");
    Params p;
    Network g = city(p);
    std::unique_ptr<RouteEngine> en[3] = {make_mock_engine(g, p), make_router_engine(g, p, false, 1),
                                          make_router_engine(g, p, true, 1)};
    std::unique_ptr<EngineWorkspace> ws[3];
    for (int k = 0; k < 3; k++) ws[k] = en[k]->make_workspace();
    std::vector<int> cars(g.n_edges);
    std::vector<uint8_t> shut(g.n_edges, 0);
    int bad = 0;
    for (int round = 0; round < 6; round++) {
        // Few changes, then many: both update paths of the CCH. One road closes and reopens.
        for (int e = 0; e < g.n_edges; e++)
            if (round % 2 || e % 100 == 0) cars[e] = (int)(mix(e * 31ull + round) % (g.nmax[e] + 1));
        shut[7] = round == 2 || round == 3;
        for (auto& x : en) x->update_weights(cars, shut);
        for (int i = 0; i < 300; i++) {
            int s = (int)(mix(i) % g.n_nodes), t = (int)(mix(i + 999) % g.n_nodes);
            if (s == t) continue;
            RouteResult r[3];
            for (int k = 0; k < 3; k++) {
                en[k]->route(s, t, 3, *ws[k], r[k]);
                if (r[k].count < 1) { bad++; continue; }
                for (int j = 0; j < r[k].count; j++) bad += !valid(g, r[k].routes[j], s, t);
                if (k) for (int e : r[k].routes[0].edges) bad += shut[e];
            }
            double c = cost(r[0].routes[0]);
            for (int k = 1; k < 3; k++) bad += std::fabs(cost(r[k].routes[0]) - c) > 0.05;
        }
    }
    CHECK(bad == 0, "%d mismatches", bad);
}

static void unreachable_waits() {
    printf("a trip whose only road is closed waits, and leaves when it opens\n");
    World w({}, equal_roads, {{100, 0, 5}});
    w.sim->add_closure(5, 0, 600);
    if (!w.run(500)) return;
    CHECK(w.sim->state[0] == V_PENDING, "state %d", (int)w.sim->state[0]);
    if (!w.run(1500)) return;
    CHECK(w.sim->state[0] == V_DONE && w.sim->veh[0].t_done > 600, "did not arrive");
}

static void full_ring() {
    printf("a full one-way ring, where every car waits for the next road, does not freeze\n");
    auto ring = [](const Params& p) {
        Network g;
        for (int i = 0; i < 4; i++) g.add_node(35.f * (i == 1 || i == 2), 35.f * (i / 2), i);
        for (int i = 0; i < 4; i++) g.add_edge(i, (i + 1) % 4, 35, 1, 10);
        g.finish(p);
        return g;
    };
    std::vector<Trip> trips;
    for (int i = 0; i < 80; i++) trips.push_back({0, i % 4, (i + 3) % 4});
    World w({}, ring, trips);
    if (!w.run(3000)) return;
    Summary s = w.sim->summary();
    printf("  %d of %d arrived, %ld gridlocks released\n", s.finished, s.trips, s.c.rotations);
    CHECK(s.finished == s.trips && s.c.rotations > 0, "frozen");
}

static void real_map(const char* prefix) {
    printf("real map %s: everybody arrives, also with several threads\n", prefix);
    uint64_t first = 0;
    for (int threads : {1, 4}) {
        Params p;
        auto load = [&](const Params& q) { return load_map(prefix, 36, q); };
        Network g = load(p);
        World w(p, load, make_rush_hour(g, 6, 3000, 1200, 7), threads);
        if (!w.run(4000)) return;
        Summary s = w.sim->summary();
        if (threads == 1) { first = s.hash; printf("  %d trips, mean %.0f s\n", s.trips, s.mean); }
        CHECK(s.finished == s.trips && s.trips > 500, "%d of %d arrived", s.finished, s.trips);
        CHECK(s.hash == first, "differs with %d threads", threads);
    }
}

int main() {
    engines_agree(); unreachable_waits(); full_ring(); real_map("data/monaco");
    two_equal_roads(); two_unequal_roads(); bottleneck(); road_moves_vehicles();
    accident(); no_oscillation(); disobedient(); deterministic();
    printf(failures ? "\n%d checks failed\n" : "\nall tests passed\n", failures);
    return failures != 0;
}
