// Trip generation. Everything is drawn up front from a fixed seed, so all modes and all
// thread counts are compared on exactly the same trips.
#include <algorithm>
#include <cmath>
#include <random>
#include "sim.h"

namespace {
struct Rng {       // own uniform/Poisson: the std distributions differ between compilers
    std::mt19937_64 gen;
    double uniform() { return (double)(gen() >> 11) / 9007199254740992.0; }
    int below(int n) { return (int)(uniform() * n); }
    int poisson(double mean) {
        double limit = std::exp(-mean), prod = uniform();
        int k = 0;
        while (prod > limit) { prod *= uniform(); k++; }
        return k;
    }
};
}  // namespace

// Demand matrix between zones: everybody prefers the central zones. The rate over time is
// a triangle (rush hour) that peaks in the middle of `duration`.
std::vector<Trip> make_rush_hour(const Network& g, int side, double vehicles, double duration,
                                 uint64_t seed, double min_distance) {
    Rng rng{std::mt19937_64(seed)};
    float mx = *std::max_element(g.x.begin(), g.x.end()) + 1, my = *std::max_element(g.y.begin(), g.y.end()) + 1;
    float nx = *std::min_element(g.x.begin(), g.x.end()), ny = *std::min_element(g.y.begin(), g.y.end());
    const int Z = side * side;
    std::vector<std::vector<int>> nodes(Z);
    for (int v = 0; v < g.n_nodes; v++)
        if (g.connected[v]) nodes[(int)((g.y[v] - ny) / (my - ny) * side) * side + (int)((g.x[v] - nx) / (mx - nx) * side)].push_back(v);

    std::vector<double> to_zone(Z);
    double total = 0;
    int used = 0;
    for (int z = 0; z < Z; z++) {
        double dx = z % side - (side - 1) / 2.0, dy = z / side - (side - 1) / 2.0;
        to_zone[z] = nodes[z].empty() ? 0 : std::exp(-(dx * dx + dy * dy) / (0.1 * Z));
        total += to_zone[z];
        used += !nodes[z].empty();
    }
    std::vector<Trip> trips;
    const double dt = 1.0;
    for (double t = 0; t < duration; t += dt) {
        double shape = 2 * (1 - std::fabs(2 * t / duration - 1));    // mean 1
        double rate = vehicles / duration * shape * dt / used;
        for (int a = 0; a < Z; a++) {
            if (nodes[a].empty()) continue;
            for (int k = rng.poisson(rate); k > 0; k--) {
                double r = rng.uniform() * total;
                int b = 0;
                while (b < Z - 1 && r >= to_zone[b]) r -= to_zone[b++];
                int s = nodes[a][rng.below((int)nodes[a].size())];
                int d = nodes[b][rng.below((int)nodes[b].size())];
                if (std::hypot(g.x[s] - g.x[d], g.y[s] - g.y[d]) < min_distance) continue;  // too short
                trips.push_back({(float)(t + rng.uniform() * dt), s, d});
            }
        }
    }
    return trips;
}

std::vector<Trip> make_flow(int src, int dst, double per_second, double duration, uint64_t seed) {
    Rng rng{std::mt19937_64(seed)};
    std::vector<Trip> trips;
    for (double t = 0; t < duration; t += 1)
        for (int k = rng.poisson(per_second); k > 0; k--)
            trips.push_back({(float)(t + rng.uniform()), src, dst});
    return trips;
}
