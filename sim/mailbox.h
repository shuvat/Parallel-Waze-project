// Message passing between cells without locks.
// Every thread has a private outbox per destination cell, so two threads never write
// to the same vector. After the barrier, the destination cell reads all outboxes
// addressed to it, and sorts: the result does not depend on thread timing.
#pragma once
#include <algorithm>
#include <omp.h>
#include <vector>

template <class Msg>
class Mailbox {
    struct alignas(64) Outbox { std::vector<std::vector<Msg>> to; };  // no false sharing
    std::vector<Outbox> out;
public:
    void init(int threads, int cells) {
        out.resize(threads);
        for (auto& o : out) o.to.resize(cells);
    }
    void send(int cell, const Msg& m) { out[omp_get_thread_num()].to[cell].push_back(m); }

    // Move everything addressed to `cell` into `in`, sorted. Msg needs a total order.
    void collect(int cell, std::vector<Msg>& in) {
        in.clear();
        for (auto& o : out) {
            in.insert(in.end(), o.to[cell].begin(), o.to[cell].end());
            o.to[cell].clear();
        }
        std::sort(in.begin(), in.end());
    }
};
