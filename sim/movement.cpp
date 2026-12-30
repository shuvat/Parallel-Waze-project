// Movement step. Three parallel phases over the cells, with a barrier after each:
//   1. move_cell      cars advance (read x_old, write x_new); heads ask to enter
//   2. admit_cell     the owner of the TARGET segment decides who enters
//   3. transfer_cell  the owner of the SOURCE segment hands the vehicle over
// Then a short serial step, rotate_rings, releases gridlocks.
#include <algorithm>
#include <cmath>
#include "sim.h"

void Sim::push_lane(int l, int v) {
    ring[ring_off[l] + (ring_head[l] + ring_len[l]) % ring_cap[l]] = v;
    ring_len[l]++;
}
void Sim::pop_lane(int l) {
    ring_head[l] = (ring_head[l] + 1) % ring_cap[l];
    ring_len[l]--;
}

void Sim::spawn() {
    while (next_spawn < (int)veh.size() && veh[next_spawn].t_spawn <= now) {
        int v = next_spawn++, c = g.node_cell[veh[v].src];
        state[v] = V_PENDING;
        owner[v] = c;
        pending[c].push_back(v);
    }
}

void Sim::move_cell(int c) {
    const float dt = (float)p.dt;
    for (int e : g.cell_edges[c]) {
        if (count[e] == 0) continue;
        const float len = g.length[e];
        const float rho = (float)(count[e] - 1) / g.nmax[e];   // the others on the road
        const float v_dens = std::max((float)p.v_floor, g.vmax[e] * (1 - rho));  // Greenshields
        for (int l = lane_begin[e]; l < lane_begin[e + 1]; l++) {
            for (int i = 0; i < ring_len[l]; i++) {
                int v = at(l, i);
                float x = x_old[v];
                if (closed[e]) { x_new[v] = x; speed[v] = 0; continue; }
                float s = std::min(speed[v] + (float)p.accel * dt, v_dens);
                if (i > 0) {     // the car ahead is simply the previous one in the queue
                    float gap = x_old[at(l, i - 1)] - (float)p.car_len - x;
                    s = std::min(s, std::max(0.f, (gap - (float)p.min_gap) / (float)p.headway));
                }
                x_new[v] = std::min(x + s * dt, len);
                speed[v] = s;
                Vehicle& r = veh[v];
                if (r.locked < 0 && r.idx + 1 < (int)r.route.size() &&
                    (x_new[v] >= len || len - x_new[v] <= p.lock_time * s))
                    r.locked = r.route[r.idx + 1];
            }
            if (ring_len[l] == 0 || closed[e]) continue;

            int v = at(l, 0);    // only the head of the lane can leave
            if (x_new[v] < len) continue;
            Vehicle& r = veh[v];
            if (r.locked >= 0) {
                int target = r.locked;
                if (p.p_disobey > 0 && mix(v * 1000003ull + r.idx * 101ull + e) % 100000 < p.p_disobey * 100000) {
                    int n0 = g.out_begin[g.to[e]], n = g.out_begin[g.to[e] + 1] - n0;
                    int other = g.out_edges[n0 + mix(v * 7919ull + r.idx * 103ull + e) % n];
                    if (g.to[other] != g.from[e] && !closed[other] && g.connected[g.to[other]]) target = other;
                }
                req_box.send(g.cell[target], {target, e, l, v, speed[v]});
                speed[v] = 0;    // stands still unless the request is granted
            } else if (g.to[e] == r.dst) {
                pop_lane(l);
                count[e]--;
                state[v] = V_DONE;
                r.t_done = (float)(now + p.dt);
            } else {
                speed[v] = 0;    // no route yet (just disobeyed): wait for the next round
            }
        }
    }
}

void Sim::admit_cell(int c) {
    ThreadData& t = td[omp_get_thread_num()];
    dep_box.collect(c, t.reqs);
    for (auto& m : t.reqs) seg[m.target].depq.push_back(m.veh);
    req_box.collect(c, t.reqs);

    size_t i = 0;
    for (int e : g.cell_edges[c]) {
        size_t begin = i;
        while (i < t.reqs.size() && t.reqs[i].target == e) i++;
        size_t end = i;
        Segment& s = seg[e];
        size_t dep = 0;          // departures admitted now
        if ((begin == end && s.depq.empty()) || closed[e]) continue;

        // Round robin over the sources; -1 is the departure queue. Requests are sorted
        // by source, so each group of equal source is one contestant.
        size_t left = end - begin;
        while (count[e] < g.nmax[e]) {
            int l = -1;          // least loaded lane whose entrance is free
            for (int k = lane_begin[e]; k < lane_begin[e + 1]; k++) {
                bool free = lane_used[k] != step_no &&
                    (ring_len[k] == 0 ||
                     x_old[at(k, ring_len[k] - 1)] >= p.car_len + p.min_gap - 0.005);
                if (free && (l < 0 || ring_len[k] < ring_len[l])) l = k;
            }
            if (l < 0) break;
            // next source after s.rr in cyclic order
            int pick = -1, wrap = -1;
            bool dep_waits = dep < s.depq.size();
            for (size_t j = begin; j < end; j++) {
                if (t.reqs[j].veh < 0) continue;       // already granted
                if (wrap < 0) wrap = (int)j;
                if (pick < 0 && t.reqs[j].source > s.rr) pick = (int)j;
            }
            bool take_dep = dep_waits && (s.rr < -1 || pick < 0);
            if (pick < 0 && !take_dep) pick = wrap;
            if (!take_dep && pick < 0) break;

            lane_used[l] = step_no;
            count[e]++;
            entered[e]++;
            if (take_dep) {
                int v = s.depq[dep++];
                push_lane(l, v);
                state[v] = V_DRIVING;
                edge[v] = e; lane[v] = l; x_old[v] = 0; speed[v] = 0;
                veh[v].idx = 0; veh[v].locked = -1;
                veh[v].ff_left -= g.t0[e];
                s.rr = -1;
            } else {
                EnterReq& m = t.reqs[pick];
                push_lane(l, m.veh);
                grant_box.send(g.cell[m.source], {m.source, m.lane, m.veh, e, l, m.v});
                s.rr = m.source;
                m.veh = -1;
                left--;
            }
            if (left == 0 && dep >= s.depq.size()) break;
        }
        s.depq.erase(s.depq.begin(), s.depq.begin() + dep);
    }
}

// v leaves its segment (already popped from its lane) and starts `target`.
void Sim::enter(int v, int target, int target_lane, float v0) {
    Vehicle& r = veh[v];
    edge[v] = target; lane[v] = target_lane;
    x_old[v] = 0; speed[v] = v0;
    r.idx++;
    r.locked = -1;
    if (r.route[r.idx] == target) {
        r.ff_left -= g.t0[target];
    } else {                     // took another turn: cut the route here, ask for a new one
        r.route.resize(r.idx);
        r.route.push_back(target);
        r.ff_left = 0;
        r.need_route = true;
        td[omp_get_thread_num()].c.disobeyed++;
    }
    owner[v] = g.cell[target];   // last write of the old owner
}

void Sim::transfer_cell(int c) {
    ThreadData& t = td[omp_get_thread_num()];
    grant_box.collect(c, t.grants);
    for (const Grant& m : t.grants) {
        pop_lane(m.lane);
        count[m.source]--;
        enter(m.veh, m.target, m.target_lane, m.v);
    }
}

// Gridlock: a ring of full segments in which every first car waits for the next segment.
// Nobody can be admitted, although all of them could move forward together, as cars in a
// full roundabout do. Find such rings and advance each by one car.
// Follow "first car -> segment it waits for" from any full segment: the walk ends at a
// segment that is not blocked, or closes a ring. So if everything is stuck there is a
// ring, and the traffic can never stop for good. Serial: it looks at full segments only.
void Sim::rotate_rings() {
    auto blocked_lane = [&](int e) {     // lane whose first car waits for a full segment
        if (count[e] < g.nmax[e] || closed[e]) return -1;
        for (int l = lane_begin[e]; l < lane_begin[e + 1]; l++) {
            if (ring_len[l] == 0) continue;
            int v = at(l, 0), next = veh[v].locked;
            if (x_old[v] >= g.length[e] && next >= 0 && !closed[next] && count[next] >= g.nmax[next]) return l;
        }
        return -1;
    };
    std::vector<int>& path = ring_path;
    for (int s = 0; s < g.n_edges; s++) {
        if (count[s] < g.nmax[s] || ring_mark[s] == step_no + 1) continue;
        path.clear();
        int e = s, l;
        while (ring_mark[e] != step_no + 1 && (l = blocked_lane(e)) >= 0) {
            ring_mark[e] = step_no + 1;
            path.push_back(l);
            e = veh[at(l, 0)].locked;
        }
        // Closed a ring only if e is on this very path (not on an earlier one).
        size_t first = 0;
        while (first < path.size() && edge[at(path[first], 0)] != e) first++;
        if (first == path.size()) continue;
        path.erase(path.begin(), path.begin() + first);
        const float room = (float)(p.car_len + p.min_gap) - 0.005f;
        bool fits = std::all_of(path.begin(), path.end(), [&](int k) {
            return ring_len[k] == 1 || x_old[at(k, ring_len[k] - 1)] >= room;
        });
        if (!fits) continue;             // the queue is still closing up
        std::vector<int> cars;
        for (int k : path) { cars.push_back(at(k, 0)); pop_lane(k); }
        for (size_t i = 0; i < path.size(); i++) {
            int k = path[(i + 1) % path.size()], target = veh[cars[i]].locked;
            push_lane(k, cars[i]);
            entered[target]++;
            enter(cars[i], target, k, 0);
        }
        td[0].c.rotations++;
    }
}

void Sim::step() {
    double t0 = omp_get_wtime();
    const int n = g.n_cells;
    spawn();
    #pragma omp parallel for schedule(dynamic) num_threads(threads)
    for (int c = 0; c < n; c++) move_cell(c);
    std::swap(x_old, x_new);
    #pragma omp parallel for schedule(dynamic) num_threads(threads)
    for (int c = 0; c < n; c++) admit_cell(c);
    #pragma omp parallel for schedule(dynamic) num_threads(threads)
    for (int c = 0; c < n; c++) transfer_cell(c);
    rotate_rings();
    now += p.dt;
    step_no++;
    wall.move += omp_get_wtime() - t0;
    if (step_no % p.steps_per_round == 0) routing_round();
}
