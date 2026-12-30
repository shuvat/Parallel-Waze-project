// Phase E: all routing decisions of the vehicles of one cell, and the routing round.
//
// A candidate route is always the full list of edges AFTER the current segment. If the
// next edge is locked, every candidate starts with it, so an instruction that was given
// to the driver never contradicts the stored route.
#include <algorithm>
#include <cmath>
#include "walk.h"

void Sim::remaining(int v, std::vector<int>& out) const {
    const Vehicle& r = veh[v];
    out.assign(r.route.begin() + (r.idx + 1), r.route.end());
}

// ---------- filter 1: constant-time rules ----------
bool Sim::blocked_by_rules(int v) const {
    const Vehicle& r = veh[v];
    double here = (1 - x_old[v] / g.length[edge[v]]) * g.t0[edge[v]];
    return round_no - r.last_reroute < p.cooldown || r.reroutes >= p.max_reroutes ||
           r.ff_left + here < p.near_dest;
}

// Is there a junction where v can still choose another way before reaching `target`?
bool Sim::has_exit_before(int v, const std::vector<int>& rem, int target) const {
    if (veh[v].locked < 0 && g.diverges[edge[v]]) return true;
    for (size_t i = 0; i + 1 < rem.size() && rem[i] != target; i++)
        if (g.diverges[rem[i]]) return true;
    return false;
}

// No loops, no U-turn right away, no return to a segment that asked us to leave.
bool Sim::usable(int v, const std::vector<int>& cand) const {
    const Vehicle& r = veh[v];
    if (cand.empty()) return false;
    size_t first = r.locked >= 0 ? 1 : 0;
    int anchor = first ? cand[0] : edge[v];
    if (cand.size() > first && g.to[cand[first]] == g.from[anchor]) return false;
    for (size_t i = first; i < cand.size(); i++) {
        if (first && cand[i] == cand[0]) return false;
        if (cand[i] == r.moved_from && seg[cand[i]].state != S_OPEN) return false;
        for (int k = 0; k <= r.idx; k++) if (r.route[k] == cand[i]) return false;
    }
    return true;
}

// ---------- candidates ----------
// Saved alternatives, cut to start where v can still turn. Returns how many fit.
int Sim::load_saved(int v, ThreadData& t) {
    const Vehicle& r = veh[v];
    if (engine.version() - r.alt_version > p.alt_max_age) return 0;
    int node = g.to[r.locked >= 0 ? r.locked : edge[v]], n = 0;
    for (const auto& alt : r.alt)
        for (size_t i = 0; i < alt.size(); i++)
            if (g.from[alt[i]] == node) {
                auto& c = t.cand[n++];
                c.clear();
                if (r.locked >= 0) c.push_back(r.locked);
                c.insert(c.end(), alt.begin() + i, alt.end());
                break;
            }
    return n;
}

int Sim::query(int v, int max_routes, ThreadData& t) {
    const Vehicle& r = veh[v];
    int node = r.locked >= 0 ? g.to[r.locked] : state[v] == V_PENDING ? r.src : g.to[edge[v]];
    if (node == r.dst) return 0;
    t.c.queries++;
    engine.route(node, r.dst, max_routes, *t.ws, t.result);
    for (int k = 0; k < t.result.count; k++) {
        t.cand[k].clear();
        if (r.locked >= 0) t.cand[k].push_back(r.locked);
        const auto& e = t.result.routes[k].edges;
        t.cand[k].insert(t.cand[k].end(), e.begin(), e.end());
    }
    return t.result.count;
}

void Sim::save_others(int v, ThreadData& t, int n, int chosen) {
    Vehicle& r = veh[v];
    r.alt[0].clear(); r.alt[1].clear();
    r.alt_version = t.result.version;
    if (chosen < 0) chosen = 0;
    for (int k = 0, j = 0; k < n && j < 2; k++)
        if (k != chosen) r.alt[j++] = t.cand[k];
}

// Cheapest candidate by future cost. Near ties are broken by: free capacity at the
// tightest segment (as a share, so that a wide road fills in proportion to its lanes),
// then fewer segments, then a hash of the vehicle id.
int Sim::choose(int v, ThreadData& t, int n, double start, int avoid, bool forced, double& cost) {
    Walk w[3];
    int ok[3], m = 0;
    double best = 1e18;
    for (int k = 0; k < n; k++) {
        const auto& c = t.cand[k];
        if (!forced) {
            if (!usable(v, c)) continue;
            if (avoid >= 0 && std::find(c.begin(), c.end(), avoid) != c.end()) continue;
        }
        w[k] = price(c, start, t);
        if (!forced && w[k].closed) continue;
        ok[m++] = k;
        best = std::min(best, w[k].time);
    }
    if (m == 0) return -1;
    auto keep = [&](auto pred) {
        int j = 0;
        for (int i = 0; i < m; i++) if (pred(ok[i])) ok[j++] = ok[i];
        m = j;
    };
    keep([&](int k) { return w[k].time <= best || w[k].time - best < std::max(p.tie_frac * best, p.tie_sec); });
    double room = -1e18;
    for (int i = 0; i < m; i++) room = std::max(room, w[ok[i]].min_free);
    keep([&](int k) { return w[k].min_free > room - 0.01; });
    size_t shortest = 1u << 30;
    for (int i = 0; i < m; i++) shortest = std::min(shortest, t.cand[ok[i]].size());
    keep([&](int k) { return t.cand[k].size() == shortest; });
    int k = ok[mix(v) % m];
    cost = w[k].time;
    return k;
}

// ---------- applying a decision ----------
void Sim::apply(int v, const std::vector<int>& rem) {
    Vehicle& r = veh[v];
    r.route.resize(r.idx + 1);
    r.route.insert(r.route.end(), rem.begin(), rem.end());
    r.ff_left = 0;
    for (int e : rem) r.ff_left += g.t0[e];
}

void Sim::change_route(int v, const std::vector<int>& rem, ThreadData& t) {
    Vehicle& r = veh[v];
    double start = current_edge_time(v);
    remaining(v, t.cur);
    local_change(t.cur, start, -1, t);
    apply(v, rem);
    local_change(rem, start, +1, t);
    r.last_reroute = round_no;
    r.reroutes++;
    book(v, t);
}

// False if the destination cannot be reached now (closures): try again next round.
bool Sim::first_route(int v, ThreadData& t) {
    Vehicle& r = veh[v];
    int n = query(v, p.mode == Mode::None ? 1 : 3, t);
    double cost;
    int k = choose(v, t, n, 0, -1, true, cost);
    if (k < 0) return false;                                  // no way there at the moment
    save_others(v, t, n, k);
    apply(v, t.cand[k]);
    local_change(t.cand[k], 0, +1, t);
    state[v] = V_WAITING;
    r.locked = r.route[0];                                    // stands in this queue
    book(v, t);
    dep_box.send(g.cell[r.route[0]], {r.route[0], -1, 0, v, 0});
    return true;
}

// Closed road ahead, or the driver left the route. None of the damping rules apply.
void Sim::forced_reroute(int v, ThreadData& t) {
    Vehicle& r = veh[v];
    r.acted = round_no;
    if (state[v] == V_DRIVING && r.locked >= 0 && closed[r.locked]) r.locked = -1;
    int n = query(v, 3, t);
    double cost;
    int k = choose(v, t, n, current_edge_time(v), -1, true, cost);
    if (k < 0) {                                              // arrived, or no way through now
        r.need_route = r.need_route && g.to[edge[v]] != r.dst;
        return;
    }
    r.need_route = false;
    save_others(v, t, n, k);
    t.best = t.cand[k];
    change_route(v, t.best, t);
}

// ---------- vehicle-initiated: filters 3 and 4 ----------
void Sim::improve(int v, ThreadData& t) {
    Vehicle& r = veh[v];
    r.acted = round_no;
    double start = current_edge_time(v);
    remaining(v, t.cur);
    double cur = price(t.cur, start, t).time, cost = 0;
    double need = std::max(p.min_gain_sec, p.min_gain_frac * (start + cur));

    int n = load_saved(v, t);
    int k = choose(v, t, n, start, -1, false, cost);
    if (k >= 0 && cur - cost >= need) {
        t.c.hit_saved++;
    } else {
        t.c.to_engine++;
        n = query(v, 3, t);
        k = choose(v, t, n, start, -1, false, cost);
        save_others(v, t, n, k);
        if (k < 0 || cur - cost < need) return;
    }
    t.best = t.cand[k];
    change_route(v, t.best, t);
    t.c.self_reroutes++;
}

// ---------- road-initiated: offers ----------
void Sim::answer_move(int v, int e, double harm, ThreadData& t) {
    Vehicle& r = veh[v];
    r.acted = round_no;
    remaining(v, t.cur);
    if (std::find(t.cur.begin(), t.cur.end(), e) == t.cur.end()) return;
    if (blocked_by_rules(v) || !has_exit_before(v, t.cur, e)) return;
    double start = current_edge_time(v), cost = 0;
    double cur = price(t.cur, start, t).time;
    // The extra time must be smaller than the delay v causes to the others, and fit in
    // the personal budget.
    double limit = std::min({harm, p.budget_frac * (start + cur), p.budget_sec - r.sacrificed});
    if (limit < 0) return;
    int n = load_saved(v, t);
    int k = choose(v, t, n, start, e, false, cost);
    if (k < 0 || cost - cur > limit) {
        n = query(v, 3, t);
        k = choose(v, t, n, start, e, false, cost);
        save_others(v, t, n, k);
        if (k < 0 || cost - cur > limit) return;
    }
    r.bid = t.cand[k];
    r.bid_cost = (float)std::max(0.0, cost - cur);
    bid_box.send(g.cell[e], {e, r.bid_cost, r.sacrificed, v, 0});
    t.c.bids++;
}

// A via route: shortest to the segment, the segment itself, shortest to the destination.
void Sim::answer_recruit(int v, int e, ThreadData& t) {
    Vehicle& r = veh[v];
    r.acted = round_no;
    remaining(v, t.cur);
    if (blocked_by_rules(v) || std::find(t.cur.begin(), t.cur.end(), e) != t.cur.end()) return;
    double start = current_edge_time(v);
    double cur = price(t.cur, start, t).time;
    double need = std::max(p.min_gain_sec, p.min_gain_frac * (start + cur));
    if (cur + start - r.ff_left < need) return;       // even an empty road would not pay off

    auto& c = t.cand[3];
    c.clear();
    if (r.locked >= 0) c.push_back(r.locked);
    auto leg = [&](int a, int b) {
        if (a == b) return true;
        t.c.queries++;
        engine.route(a, b, 1, *t.ws, t.result);
        if (t.result.count == 0) return false;
        const auto& q = t.result.routes[0].edges;
        c.insert(c.end(), q.begin(), q.end());
        return true;
    };
    int node = g.to[r.locked >= 0 ? r.locked : edge[v]];
    if (r.locked != e) {
        if (!leg(node, g.from[e])) return;
        c.push_back(e);
        node = g.to[e];
    }
    if (!leg(node, r.dst) || !usable(v, c)) return;
    t.tmp.clear();                                    // the two legs must not cross
    for (int q : c) t.tmp.push_back(g.to[q]);
    std::sort(t.tmp.begin(), t.tmp.end());
    if (std::adjacent_find(t.tmp.begin(), t.tmp.end()) != t.tmp.end()) return;
    Walk w = price(c, start, t);
    if (w.closed || cur - w.time < need) return;
    r.bid = c;
    r.bid_cost = (float)(w.time - cur);               // negative: a saving
    bid_box.send(g.cell[e], {e, r.bid_cost, r.sacrificed, v, 1});
    t.c.bids++;
}

// The offer was made a round ago; v may have advanced along it since.
void Sim::approved(int v, int e, bool recruit, ThreadData& t) {
    Vehicle& r = veh[v];
    if (state[v] != V_DRIVING || r.bid.empty()) return;
    r.acted = round_no;
    t.best.swap(r.bid);
    r.bid.clear();
    // Segments passed since the offer must be a prefix of it.
    int skip = 0;
    while (r.idx - skip >= 0 && r.route[r.idx - skip] != r.bid_edge) skip++;
    if (r.idx - skip < 0 || skip >= (int)t.best.size()) return;
    for (int i = 0; i < skip; i++)
        if (r.route[r.idx - skip + 1 + i] != t.best[i]) return;
    t.best.erase(t.best.begin(), t.best.begin() + skip);
    if (r.locked >= 0 && r.locked != t.best[0]) return;       // too late, already committed
    for (int q : t.best) if (closed[q]) return;
    change_route(v, t.best, t);
    if (recruit) {
        t.c.recruits++;
    } else {
        r.sacrificed += r.bid_cost;
        r.moved_from = e;
        t.c.moves++;
    }
}

// ---------- phase E ----------
void Sim::decide_cell(int c) {
    ThreadData& t = td[omp_get_thread_num()];
    event_box.collect(c, t.events);
    std::vector<std::pair<double, int>> queue;                // (minus delay, vehicle)

    auto consider = [&](int v) {                              // filters 1 and 2
        if (veh[v].acted == round_no || state[v] != V_DRIVING) return;
        t.c.funnel_in++;
        remaining(v, t.cur);
        if (blocked_by_rules(v) || !has_exit_before(v, t.cur, -1)) { t.c.stop_rules++; return; }
        double start = current_edge_time(v);
        double free = veh[v].ff_left + (1 - x_old[v] / g.length[edge[v]]) * g.t0[edge[v]];
        double delay = start + price(t.cur, start, t).time - free;
        if (delay < p.min_gain_frac * free || delay < p.min_gain_sec) { t.c.stop_delay++; return; }
        veh[v].acted = round_no;
        queue.push_back({-delay, v});
    };
    auto route_is_closed = [&](int v) {
        const Vehicle& r = veh[v];
        for (size_t i = r.idx + 1; i < r.route.size(); i++)
            if (closed[r.route[i]] && !(state[v] == V_WAITING && i == 0)) return true;
        return false;
    };

    for (const Event& ev : t.events) {
        if (state[ev.veh] == V_DONE) continue;
        if (ev.type == E_APPROVE) { approved(ev.veh, ev.edge, ev.value > 0, t); continue; }
        if (veh[ev.veh].acted == round_no) continue;          // one action per round
        if (ev.type == E_CLOSED) { if (route_is_closed(ev.veh)) forced_reroute(ev.veh, t); }
        else if (ev.type == E_ASK_MOVE) {
            veh[ev.veh].bid_edge = edge[ev.veh];
            answer_move(ev.veh, ev.edge, ev.value, t);
        } else if (ev.type == E_ASK_RECRUIT) {
            veh[ev.veh].bid_edge = edge[ev.veh];
            answer_recruit(ev.veh, ev.edge, t);
        } else consider(ev.veh);
    }

    const bool reroutes_on = p.mode != Mode::None;
    auto routine = [&](int v) {
        Vehicle& r = veh[v];
        const bool due = v % p.renew_rounds == round_no % p.renew_rounds;
        if (r.acted != round_no && (r.need_route || (reroutes_on && due && route_is_closed(v))))
            forced_reroute(v, t);
        if (reroutes_on && v % p.background_mod == round_no % p.background_mod) consider(v);
    };
    auto for_all = [&](auto f) {
        for (int e : g.cell_edges[c]) {
            for (int l = lane_begin[e]; l < lane_begin[e + 1]; l++)
                for (int i = 0; i < ring_len[l]; i++) f(at(l, i));
            for (int v : seg[e].depq) f(v);
        }
    };
    for_all(routine);

    // Sequential on purpose: every vehicle sees what the more urgent ones have chosen.
    std::sort(queue.begin(), queue.end());
    for (auto& q : queue) improve(q.second, t);

    auto& wait = pending[c];
    wait.erase(std::remove_if(wait.begin(), wait.end(), [&](int v) { return first_route(v, t); }), wait.end());

    for_all([&](int v) {                                      // renewal, a third per round
        if (v % p.renew_rounds == round_no % p.renew_rounds && veh[v].renewed != round_no)
            book(v, t);
    });
    clear_local(t);
}

// ---------- the routing round ----------
void Sim::routing_round() {
    const int n = g.n_cells;
    double t0 = omp_get_wtime();
    auto lap = [&](double& acc) { double t1 = omp_get_wtime(); acc += t1 - t0; t0 = t1; };

    std::fill(closed.begin(), closed.end(), 0);
    for (auto& k : closures) if (now >= k.from && now < k.to) closed[k.edge] = 1;

    #pragma omp parallel for schedule(dynamic) num_threads(threads)
    for (int c = 0; c < n; c++) boards_cell(c);               // A + B
    lap(wall.boards);
    if (p.mode == Mode::Booking) {
        #pragma omp parallel for schedule(dynamic) num_threads(threads)
        for (int c = 0; c < n; c++) states_cell(c);           // C
        #pragma omp parallel for schedule(dynamic) num_threads(threads)
        for (int c = 0; c < n; c++) events_cell(c);           // D
    }
    lap(wall.segments);
    #pragma omp parallel for schedule(dynamic) num_threads(threads)
    for (int c = 0; c < n; c++) decide_cell(c);               // E + F
    lap(wall.decide);
    if (p.mode != Mode::None) engine.update_weights(count, closed);   // G
    lap(wall.engine);

    for (int c : count) vehicle_steps += (long)c * p.steps_per_round;
    round_no++;
}
