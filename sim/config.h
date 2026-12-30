// All tunable thresholds in one place. Values are the starting values from the
// design documents; anything that differs from them is marked "NOTE".
#pragma once

enum class Mode {
    None,     // free-flow shortest path at departure, never rerouted
    Current,  // funnel runs, but prices routes by the CURRENT density only
    Booking   // full system: booking boards, future density, road-initiated moves
};

struct Params {
    // --- clocks ---
    double dt = 0.5;             // movement step [s]
    int steps_per_round = 20;    // routing round = 20 steps = 10 s

    // --- movement ---
    double car_len = 5.0, min_gap = 2.0, headway = 1.5, accel = 2.0;
    double v_floor = 1.5;        // floor for the Greenshields speed [m/s]
    double lock_time = 10.0;     // next edge is locked this long before segment end
    double p_disobey = 0.0;      // chance that a driver takes another turn

    // --- BPR ---
    double alpha = 0.15;
    int beta = 4;
    // NOTE: u = bpr_cap_ratio * Nmax. With u = Nmax (ratio 1.0) even a full road is
    // only 15% slower than an empty one. 0.5 is the density of maximum flow in the
    // Greenshields model that the cars drive by. See README.
    double bpr_cap_ratio = 0.5;
    double rho_cap = 1.5;        // over-booked windows are priced at most as this density

    // --- booking board ---
    double window = 30.0;        // [s]; there are WINDOWS of them (sim.h)
    int renew_rounds = 3;        // renew every 3 rounds, evaporate after 2 periods

    // --- segment states ---
    double soft = 0.70, hard = 0.85, release = 0.50, fill = 0.60;
    int release_rounds = 2;
    int look_windows = 4;
    int min_state_cap = 6;       // shorter segments (< ~40 m) have no congestion state

    // --- vehicle-initiated rerouting (the funnel) ---
    int background_mod = 20;     // 5% of the vehicles per round
    int cooldown = 3, max_reroutes = 3;
    double near_dest = 120.0;    // [s]
    double min_gain_frac = 0.10, min_gain_sec = 60.0;
    double tie_frac = 0.03, tie_sec = 15.0;
    int alt_max_age = 6;         // saved alternatives usable for this many weight versions

    // --- road-initiated rerouting ---
    bool road_protocol = true;
    double move_cap = 0.20;
    double budget_frac = 0.15, budget_sec = 180.0;
    int bfs_depth = 3;
    int recruit_rounds = 6;      // how long a released segment keeps recruiting

    Mode mode = Mode::Booking;

    // Experiment switch: remove the damping rules.
    void disable_stability() {
        cooldown = 0; max_reroutes = 1 << 30;
        min_gain_frac = 0; min_gain_sec = 1;
        release = soft; release_rounds = 1; move_cap = 1.0; fill = soft;
    }
};
