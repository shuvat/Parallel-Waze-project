// Booking boards: every segment knows who is expected on it, and when.
#include <algorithm>
#include "walk.h"

Walk Sim::price(const std::vector<int>& edges, double start, const ThreadData& t) const {
    return walk(edges.data(), (int)edges.size(), start, t, [](int, double, double) {});
}

// Remaining part of the current segment * its BPR time for the current vehicle count.
double Sim::current_edge_time(int v) const {
    if (state[v] != V_DRIVING) return 0;
    int e = edge[v];
    double rest = 1 - x_old[v] / g.length[e];
    return rest * bpr_time(g.t0[e], (double)count[e] / g.nmax[e], p);
}

// Publish the intention of v: a new generation, one message per cell on the way.
void Sim::book(int v, ThreadData& t) {
    if (p.mode != Mode::Booking) return;
    Vehicle& r = veh[v];
    r.epoch++;                   // all older bookings are now void (lazy deletion)
    r.renewed = round_no;
    const int w0 = window_now();
    t.tmp.clear();
    auto reserve = [&](int e, double t_in, double t_out) {
        int c = g.cell[e];
        if (std::find(t.tmp.begin(), t.tmp.end(), c) == t.tmp.end()) t.tmp.push_back(c);
        split_windows(now, p.window, w0, t_in, t_out, [&](int k, float w) {
            book_box.send(c, {e, w0 + k, v, r.epoch, w});
            t.c.bookings++;
        });
    };
    double start = current_edge_time(v);
    if (state[v] == V_DRIVING) reserve(edge[v], 0, start);
    int first = r.idx + 1;
    walk(r.route.data() + first, (int)r.route.size() - first, start, t, reserve);
    t.c.booking_msgs += (long)t.tmp.size();
}

// A decision inside a cell is visible at once to the next vehicles of the same cell.
void Sim::local_change(const std::vector<int>& edges, double start, float sign, ThreadData& t) {
    if (p.mode != Mode::Booking) return;
    const int w0 = window_now();
    walk(edges.data(), (int)edges.size(), start, t, [&](int e, double a, double b) {
        if (!t.delta_mark[e]) { t.delta_mark[e] = 1; t.delta_edges.push_back(e); }
        split_windows(now, p.window, w0, a, b, [&](int k, float w) {
            t.delta[(size_t)e * WINDOWS + k] += sign * w / g.nmax[e];
        });
    });
}

void Sim::clear_local(ThreadData& t) {
    for (int e : t.delta_edges) {
        std::fill_n(t.delta.begin() + (size_t)e * WINDOWS, WINDOWS, 0.f);
        t.delta_mark[e] = 0;
    }
    t.delta_edges.clear();
}

// Phases A+B for one cell: collect messages, update boards, publish the snapshot.
void Sim::boards_cell(int c) {
    ThreadData& t = td[omp_get_thread_num()];
    bid_box.collect(c, bid_in[c]);
    book_box.collect(c, t.books);
    const int w0 = window_now();
    const int before = (int)((now - p.dt * p.steps_per_round) / p.window + 1e-9);

    auto valid = [&](int v, int epoch) { return state[v] != V_DONE && veh[v].epoch == epoch; };

    size_t i = 0;
    for (int e : g.cell_edges[c]) {
        Segment& s = seg[e];
        if (p.mode == Mode::Booking) {
            for (int w = before; w < w0; w++) s.board[w % WINDOWS].clear();   // window passed
            for (auto& win : s.board)                                         // lazy deletion
                win.erase(std::remove_if(win.begin(), win.end(), [&](const Booking& b) {
                    return !valid(b.veh, b.epoch) || round_no - b.round > 2 * p.renew_rounds;
                }), win.end());
            for (; i < t.books.size() && t.books[i].edge == e; i++) {
                const BookMsg& m = t.books[i];
                if (m.window >= w0 && valid(m.veh, m.epoch))
                    s.board[m.window % WINDOWS].push_back({m.veh, m.epoch, round_no, m.weight});
            }
        }
        const float real = (float)count[e];
        for (int k = 0; k < WINDOWS; k++) {
            float sum = real;                       // Mode::Current: today's density for ever
            if (p.mode == Mode::Booking) {
                sum = 0;                            // recomputed, so rounding never piles up
                for (const Booking& b : s.board[(w0 + k) % WINDOWS]) sum += b.weight;
                if (k == 0) sum = std::max(sum, real);   // the present is known exactly
            }
            s.sum[k] = sum;
            snap[(size_t)e * WINDOWS + k] = sum / g.nmax[e];
        }
    }
}
