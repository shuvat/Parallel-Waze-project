// Part B: traffic simulation and coordination.
// Ownership rule used everywhere: during one parallel phase a cell is processed by one
// thread, and only the owner of a cell writes to its segments, boards and vehicles.
#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include <tuple>
#include <vector>
#include "config.h"
#include "engine.h"
#include "mailbox.h"
#include "network.h"

constexpr int WINDOWS = 20;      // 20 windows of 30 s = 10 minutes ahead

// ---------- vehicles ----------
enum VState : uint8_t { V_FUTURE, V_PENDING, V_WAITING, V_DRIVING, V_DONE };
// FUTURE: not spawned yet. PENDING: waits for its first route.
// WAITING: has a route, stands in the virtual departure queue. Then DRIVING, DONE.

struct Vehicle {                 // cold data: touched by routing, not by the movement loop
    int src = 0, dst = 0;
    std::vector<int> route;      // edges; route[idx] is the current one
    int idx = -1;                // -1 while still in the departure queue
    int locked = -1;             // next edge, once it can no longer change
    float ff_left = 0;           // free-flow time of the edges after the current one
    std::vector<int> alt[2];     // saved alternatives
    int alt_version = -1000;
    int epoch = 0;               // generation of its bookings
    int renewed = -1000;         // round of the last booking
    int acted = -1;              // last round in which its route was examined for a change
    int last_reroute = -1000, reroutes = 0;
    float sacrificed = 0;        // seconds given up for the benefit of others
    int moved_from = -1;         // segment that asked it to leave
    bool need_route = false;     // left its route (disobeyed)
    std::vector<int> bid;        // remaining route it offered to take
    int bid_edge = -1;           // its position when it offered
    float bid_cost = 0;
    float t_spawn = 0, t_done = -1;
};

// ---------- segments ----------
enum SegState : uint8_t { S_OPEN, S_SOFT, S_HARD, S_CLOSED };

struct Booking { int veh, epoch, round; float weight; };

struct Segment {
    SegState state = S_OPEN;
    int low_rounds = 0;          // hysteresis counter
    bool fresh = false;          // has just turned hard
    int recruiting = 0;          // rounds left of gradual reopening
    int asked = 0;               // vehicles we asked for in the previous round
    int rr = -2;                 // round-robin pointer over incoming segments
    std::vector<int> debtors;    // vehicles that were moved away from here
    std::vector<int> depq;       // virtual departure queue
    std::vector<Booking> board[WINDOWS];  // ring, slot = absolute window % WINDOWS
    float sum[WINDOWS] = {};
};

struct Closure { int edge; double from, to; };

// ---------- messages ----------
struct EnterReq {                // movement: may I enter `target`? / departure
    int target, source, lane, veh; float v;
    bool operator<(const EnterReq& o) const {
        return std::tie(target, source, lane, veh) < std::tie(o.target, o.source, o.lane, o.veh);
    }
};
struct Grant {                   // movement: yes, into this lane
    int source, lane, veh, target, target_lane; float v;
    bool operator<(const Grant& o) const {
        return std::tie(source, lane, veh) < std::tie(o.source, o.lane, o.veh);
    }
};
struct BookMsg {                 // reservation of one window of one segment
    int edge, window, veh, epoch; float weight;
    bool operator<(const BookMsg& o) const {
        return std::tie(edge, window, veh, epoch) < std::tie(o.edge, o.window, o.veh, o.epoch);
    }
};
enum EvType : int { E_APPROVE, E_CLOSED, E_ASK_MOVE, E_ASK_RECRUIT, E_ALERT };
struct Event {                   // segment -> vehicle's cell, same round (phase D to E)
    int type, veh, edge; float value;
    bool operator<(const Event& o) const {
        return std::tie(type, veh, edge) < std::tie(o.type, o.veh, o.edge);
    }
};
struct Bid {                     // vehicle's cell -> segment, read in the next round
    int edge; float cost, sacrificed; int veh; int recruit;
    bool operator<(const Bid& o) const {
        return std::tie(edge, recruit, cost, sacrificed, veh) <
               std::tie(o.edge, o.recruit, o.cost, o.sacrificed, o.veh);
    }
};

// ---------- counters ----------
struct Counters {
    long funnel_in = 0, stop_rules = 0, stop_delay = 0, hit_saved = 0, to_engine = 0;
    long queries = 0, bookings = 0, booking_msgs = 0, asks = 0, bids = 0, approvals = 0;
    long recruits = 0, alerts = 0, self_reroutes = 0, moves = 0, disobeyed = 0;
    long rotations = 0;
    void add(const Counters& o);
};

struct alignas(64) ThreadData {  // private to one thread; aligned against false sharing
    std::unique_ptr<EngineWorkspace> ws;
    RouteResult result;
    Counters c;
    std::vector<float> delta;    // edge*WINDOWS: changes made by the current cell this round
    std::vector<int> delta_edges;
    std::vector<uint8_t> delta_mark;
    std::vector<EnterReq> reqs;
    std::vector<Grant> grants;
    std::vector<BookMsg> books;
    std::vector<Event> events;
    std::vector<int> cur, best, cand[4], tmp;
};

struct Walk { double time = 0; double min_free = 1e9; bool closed = false; };

struct PhaseTimes { double move = 0, boards = 0, segments = 0, decide = 0, engine = 0; };  // [s]

struct Summary {
    int trips = 0, finished = 0;
    double mean = 0, median = 0, p95 = 0, reroutes = 0, sacrifice = 0, sim_time = 0;
    Counters c;
    PhaseTimes wall;
    long steps = 0, rounds = 0, vehicle_steps = 0;
    uint64_t hash = 0;           // fingerprint of the full outcome
};

struct Trip { float t; int src, dst; };

class Sim {
public:
    Sim(const Network& net, const Params& p, RouteEngine& engine, int threads);

    void set_demand(std::vector<Trip> trips);        // vehicle id = index after sorting by time
    void add_closure(int edge, double from, double to) { closures.push_back({edge, from, to}); }
    void step();                                     // one movement step (+ round when due)
    void run(double max_time);
    Summary summary() const;
    std::string check() const;                       // invariants; empty string if all hold

    // --- state, public so that tests and later the display can read it ---
    const Network& g;
    Params p;
    double now = 0;
    long step_no = 0;
    int round_no = 0;
    std::vector<Vehicle> veh;
    std::vector<VState> state;
    // hot data, one array per field
    std::vector<float> x_old, x_new, speed;
    std::vector<int> edge, lane, owner;
    std::vector<Segment> seg;
    std::vector<int> count;                          // vehicles on each edge
    std::vector<uint8_t> closed;
    std::vector<float> snap;                         // edge*WINDOWS expected density, read-only in E
    std::vector<long> entered;                       // total entries per edge

    // lanes: ring buffers in one contiguous array
    std::vector<int> lane_begin;                     // first lane of each edge
    std::vector<int> ring_off, ring_cap, ring_head, ring_len, ring;
    int at(int l, int i) const { return ring[ring_off[l] + (ring_head[l] + i) % ring_cap[l]]; }

private:
    RouteEngine& engine;
    int threads;
    std::vector<ThreadData> td;
    std::vector<Closure> closures;
    std::vector<std::vector<int>> pending;           // per cell: vehicles without a route
    std::vector<std::vector<Bid>> bid_in;            // per cell, collected in phase A
    std::vector<long> lane_used;                     // step in which the lane entrance was used
    std::vector<long> ring_mark;                     // rotate_rings: step in which it was visited
    std::vector<int> ring_path;
    int next_spawn = 0;
    long vehicle_steps = 0;
    PhaseTimes wall;

    Mailbox<EnterReq> req_box, dep_box;
    Mailbox<Grant> grant_box;
    Mailbox<BookMsg> book_box;
    Mailbox<Event> event_box;
    Mailbox<Bid> bid_box;

    // movement.cpp
    void spawn();
    void move_cell(int c);
    void admit_cell(int c);
    void transfer_cell(int c);
    void enter(int v, int target, int target_lane, float v0);
    void rotate_rings();
    void push_lane(int l, int v);
    void pop_lane(int l);

    // booking.cpp
    int window_now() const { return (int)(now / p.window + 1e-9); }
    double rho_at(int e, int k, const ThreadData& t) const;
    template <class F> Walk walk(const int* edges, int n, double start, const ThreadData& t, F on_edge) const;
    Walk price(const std::vector<int>& edges, double start, const ThreadData& t) const;
    double current_edge_time(int v) const;
    void book(int v, ThreadData& t);
    void local_change(const std::vector<int>& edges, double start, float sign, ThreadData& t);
    void clear_local(ThreadData& t);
    void boards_cell(int c);

    // segstate.cpp
    void states_cell(int c);
    void events_cell(int c);
    void ask_to_leave(int e, ThreadData& t);
    void recruit(int e, ThreadData& t);
    double peak(int e, int* window = nullptr) const;

    // reroute.cpp
    void routing_round();
    void decide_cell(int c);
    void remaining(int v, std::vector<int>& out) const;
    bool blocked_by_rules(int v) const;
    bool has_exit_before(int v, const std::vector<int>& rem, int target) const;
    bool usable(int v, const std::vector<int>& cand) const;
    int load_saved(int v, ThreadData& t);
    int query(int v, int max_routes, ThreadData& t);
    void save_others(int v, ThreadData& t, int n, int chosen);
    int choose(int v, ThreadData& t, int n, double start, int avoid, bool forced, double& cost);
    void apply(int v, const std::vector<int>& rem);
    void change_route(int v, const std::vector<int>& rem, ThreadData& t);
    bool first_route(int v, ThreadData& t);
    void forced_reroute(int v, ThreadData& t);
    void improve(int v, ThreadData& t);
    void answer_move(int v, int e, double harm, ThreadData& t);
    void answer_recruit(int v, int e, ThreadData& t);
    void approved(int v, int e, bool recruit, ThreadData& t);
};

// demand.cpp
std::vector<Trip> make_rush_hour(const Network& net, int zones_per_side, double vehicles,
                                 double duration, uint64_t seed, double min_distance = 1000);
std::vector<Trip> make_flow(int src, int dst, double per_second, double duration, uint64_t seed);

inline uint64_t mix(uint64_t z) {   // splitmix64: cheap deterministic hash
    z += 0x9e3779b97f4a7c15ull;
    z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9ull;
    z = (z ^ (z >> 27)) * 0x94d049bb133111ebull;
    return z ^ (z >> 31);
}
