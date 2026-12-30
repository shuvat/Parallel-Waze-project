// The "virtual walk": follow a route through the expected densities, without any graph
// search. Used both to price a route and to know which windows to book.
#pragma once
#include <algorithm>
#include "sim.h"

inline double Sim::rho_at(int e, int k, const ThreadData& t) const {
    size_t i = (size_t)e * WINDOWS + k;
    return std::max(0.0, (double)snap[i] + t.delta[i]);
}

// `start`: seconds from now until the first edge is entered.
// on_edge(e, t_in, t_out) is called for edges entered inside the horizon.
template <class F>
Walk Sim::walk(const int* edges, int n, double start, const ThreadData& t, F on_edge) const {
    Walk w;
    const int w0 = window_now();
    double at = start;
    for (int i = 0; i < n; i++) {
        int e = edges[i];
        int k = (int)((now + at) / p.window) - w0;
        double dur = g.t0[e];                    // beyond the horizon: free flow
        if (closed[e]) { w.closed = true; dur = 1e5; }
        if (k < WINDOWS) {
            double rho = rho_at(e, k, t);
            w.min_free = std::min(w.min_free, 1 - rho);
            if (!closed[e]) dur = bpr_time(g.t0[e], std::min(rho, p.rho_cap), p);
            on_edge(e, at, at + dur);
        }
        at += dur;
    }
    w.time = at - start;
    return w;
}

// Split the stay [t_in, t_out] of one vehicle into windows: f(k, weight). The weight is
// the part of the window spent on the edge (of the window's remaining part, for k = 0).
template <class F>
void split_windows(double now, double window, int w0, double t_in, double t_out, F f) {
    double a = now + t_in, b = now + t_out;
    for (int k = std::max(0, (int)(a / window) - w0); k < WINDOWS; k++) {
        double lo = (w0 + k) * window, hi = lo + window;
        if (lo >= b) break;
        lo = std::max(lo, now);
        double part = (std::min(b, hi) - std::max(a, lo)) / (hi - lo);
        if (part > 0.01) f(k, (float)part);
    }
}
