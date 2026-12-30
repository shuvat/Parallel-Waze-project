// Segment state machine, and the messages that segments start.
#include <algorithm>
#include <cmath>
#include "walk.h"

// Highest expected density in the next few windows.
double Sim::peak(int e, int* window) const {
    int best = 0;
    for (int k = 1; k < p.look_windows; k++)
        if (seg[e].sum[k] > seg[e].sum[best]) best = k;
    if (window) *window = best;
    return seg[e].sum[best] / g.nmax[e];
}

// Phase C. Local to each segment.
void Sim::states_cell(int c) {
    for (int e : g.cell_edges[c]) {
        Segment& s = seg[e];
        if (closed[e]) { s.state = S_CLOSED; s.low_rounds = 0; s.recruiting = 0; continue; }
        double r = g.nmax[e] < p.min_state_cap ? 0 : peak(e);   // one car would "fill" it
        if (s.state == S_CLOSED) {                   // reopened: gradual filling
            s.state = S_OPEN; s.recruiting = p.recruit_rounds;
        } else if (s.state == S_OPEN) {
            if (r >= p.hard) { s.state = S_HARD; s.fresh = true; }
            else if (r >= p.soft) s.state = S_SOFT;
            if (s.state != S_OPEN) { s.low_rounds = 0; s.recruiting = 0; }
        } else {
            if (r >= p.hard && s.state == S_SOFT) { s.state = S_HARD; s.fresh = true; }
            s.low_rounds = r < p.release ? s.low_rounds + 1 : 0;
            if (s.low_rounds >= p.release_rounds) {
                // Only a segment that pushed vehicles away has someone to call back.
                s.recruiting = s.state == S_HARD ? p.recruit_rounds : 0;
                s.state = S_OPEN;
            }
        }
    }
}

// Phase D. Segments read the bids of the previous round and send requests.
void Sim::events_cell(int c) {
    ThreadData& t = td[omp_get_thread_num()];
    const auto& bids = bid_in[c];                    // sorted by edge, then cheapest first
    size_t i = 0;
    for (int e : g.cell_edges[c]) {
        size_t begin = i;
        while (i < bids.size() && bids[i].edge == e) i++;
        Segment& s = seg[e];
        const int want = s.asked;
        s.asked = 0;

        if (closed[e]) {                             // urgent: tell everybody who booked
            t.tmp.clear();
            for (auto& w : s.board) for (auto& b : w) t.tmp.push_back(b.veh);
            std::sort(t.tmp.begin(), t.tmp.end());
            t.tmp.erase(std::unique(t.tmp.begin(), t.tmp.end()), t.tmp.end());
            for (int v : t.tmp)
                if (edge[v] != e) event_box.send(owner[v], {E_CLOSED, v, e, 0});
            continue;
        }
        // Second half of the protocol: accept the cheapest offers.
        int left = want;
        for (size_t j = begin; j < i && left > 0; j++) {
            const Bid& b = bids[j];
            if (b.recruit ? s.state != S_OPEN : s.state == S_OPEN) continue;  // out of date
            event_box.send(owner[b.veh], {E_APPROVE, b.veh, e, (float)b.recruit});
            t.c.approvals++;
            if (!b.recruit) s.debtors.push_back(b.veh);
            left--;
        }
        // First half: ask for new offers.
        if (!p.road_protocol) continue;
        if (s.state == S_HARD) ask_to_leave(e, t);
        else if (s.state == S_OPEN && s.recruiting > 0) { s.recruiting--; recruit(e, t); }
    }
}

void Sim::ask_to_leave(int e, ThreadData& t) {
    Segment& s = seg[e];
    int k;
    double rho = peak(e, &k);
    if (rho < p.soft) return;
    const auto& win = s.board[(window_now() + k) % WINDOWS];
    if (win.empty()) return;
    int excess = (int)std::ceil(s.sum[k] - p.soft * g.nmax[e]);
    int need = std::min(excess, (int)std::ceil(p.move_cap * win.size()));
    if (need <= 0) return;
    s.asked = need;
    const bool alert = s.fresh;                      // once, when the segment turns hard
    s.fresh = false;
    float harm = (float)bpr_marginal(g.t0[e], std::min(rho, p.rho_cap), p);
    // Ask twice as many as needed. Start at another place every round, so that vehicles
    // that refused do not block the list.
    int sent = 0, n = (int)win.size(), first = (int)(mix(round_no * 31ull + e) % n);
    for (int j = 0; j < n && (alert || sent < 2 * need); j++) {
        int v = win[(first + j) % n].veh;
        if (state[v] != V_DRIVING || edge[v] == e || veh[v].locked == e) continue;
        if (sent < 2 * need) {
            event_box.send(owner[v], {E_ASK_MOVE, v, e, harm});
            t.c.asks++; sent++;
        } else {                                     // the rest may look after themselves
            event_box.send(owner[v], {E_ALERT, v, e, 0});
            t.c.alerts++;
        }
    }
}

void Sim::recruit(int e, ThreadData& t) {
    Segment& s = seg[e];
    int room = (int)(p.fill * g.nmax[e] - peak(e) * g.nmax[e]);
    if (room <= 0) return;
    s.asked = room;
    int sent = 0;
    auto ask = [&](int v) {
        if (state[v] != V_DRIVING || edge[v] == e || sent >= 2 * room) return;
        event_box.send(owner[v], {E_ASK_RECRUIT, v, e, 0});
        t.c.asks++; sent++;
    };
    auto& d = s.debtors;                             // they gave way: they come first
    d.erase(std::remove_if(d.begin(), d.end(), [&](int v) { return state[v] == V_DONE; }), d.end());
    for (int v : d) ask(v);
    if (s.recruiting == 0) d.clear();
    // Backward BFS over the incoming segments, as in Pan et al.
    t.tmp.assign(1, e);
    size_t begin = 0;
    for (int d = 0; d < p.bfs_depth; d++) {
        size_t end = t.tmp.size();
        for (size_t j = begin; j < end; j++) {
            int node = g.from[t.tmp[j]];
            for (int q = g.in_begin[node]; q < g.in_begin[node + 1]; q++) {
                int f = g.in_edges[q];
                if (std::find(t.tmp.begin(), t.tmp.end(), f) != t.tmp.end()) continue;
                t.tmp.push_back(f);
                for (int l = lane_begin[f]; l < lane_begin[f + 1]; l++)
                    for (int m = 0; m < ring_len[l]; m++) ask(at(l, m));
            }
        }
        begin = end;
    }
}
