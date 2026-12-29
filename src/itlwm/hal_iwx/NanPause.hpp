// SPDX-License-Identifier: GPL-2.0
// Pauses on the outbound data path, as monotonic host intervals, separate from GP2 return
// times. Gaps and Clock count the intervals between events and those above 50 and 100 ms.
// Closed counts the offers dropped while the intake is closed, by reason. Demand projects a
// wait before a publication onto the slot classes of the peer. Meter gathers these per bulk
// run in the Record for the reader. Used by NanIntake.hpp and through it by the data
// transmit path of ItlIwx.
#pragma once
#include <stdint.h>

namespace nan_pause {
struct Gaps {
    uint64_t count = 0, peak = 0, over50 = 0, over100 = 0;
    void add(uint64_t delta) {
        ++count;
        if (delta>peak) peak = delta;
        over50 += delta>50000000;
        over100 += delta>100000000;
    }
    void merge(const Gaps &g) {
        count += g.count;
        if (g.peak>peak) peak = g.peak;
        over50 += g.over50;
        over100 += g.over100;
    }
};
struct Clock {
    uint64_t last = 0;
    Gaps gaps{};
    void tick(uint64_t ns) {
        if (last && ns>=last) gaps.add(ns-last);
        if (ns>last) last = ns;
    }
};
enum Closure { BeforeArm, Retired, Runaway };
struct Closed {
    uint64_t count[3]{}, first = 0, last = 0, opened = 0;
    void drop(Closure why, uint64_t ns) {
        ++count[why];
        if (!first) first = ns;
        last = ns;
    }
};
// Project only the closed interval for
// which the next published packet was already waiting. The peer grid
// at publication is an estimate, never a claim of continuous coverage.
struct Demand {
    uint64_t waits = 0, ns[4]{}, over100 = 0, reachable = 0, uncertain = 0;
    template<class ClassAt>
    void project(uint64_t delta, unsigned index, unsigned intoUs, ClassAt at) {
        if (delta<20000000) return;
        ++waits;
        const bool large = delta>100000000;
        over100 += large;
        bool seen = false, missing = false;
        uint64_t span = uint64_t(intoUs)*1000;
        while (delta) {
            const unsigned k = index<16 ? at(index) : 3;
            const auto part = span<delta ? span : delta;
            ns[k] += part;
            seen |= part && k<2;
            missing |= part && k==3;
            delta -= part;
            if (index<16) index = (index+15)%16;
            span = 65536000;
        }
        reachable += large && seen;
        uncertain += large && !seen && missing;
    }
};
struct Record {
    uint64_t version = 2, run = 0;
    Closed closed{};
    Gaps intake{};
    Clock flow{}, tx{}, ack[2]{};
    // Boot totals by requested VHT level on station 9.
    uint64_t given[5]{}, matched = 0, other = 0;
    Demand demand{};
    // Boot MPDU outcomes by X time left at the first doorbell of the unit.
    uint64_t outcomes[3][4]{};
};
static_assert(sizeof(Record)==59*8,"run pause reader ABI");

struct Meter {
    Record log{};
    unsigned band = 0;
    void startX(unsigned left) { band = left<16384 ? 0 : left<32768 ? 1 : 2; }
    Gaps calls{};
    Clock ack[2]{};
    // The consumer visits every admitted item in FIFO order. Each item
    // also carries intervals of refused calls since its predecessor.
    // Commit through the last matching bulk offer, never into idle time.
    void arrive(uint64_t run, uint64_t ns) {
        if (!run) return;
        if (log.run!=run) {
            log.run = run;
            calls = {};
            log.demand = {};
            log.flow = log.tx = {};
            for (unsigned i=0; i<2; ++i) log.ack[i] = ack[i] = {};
        }
        log.intake = calls;
        log.flow.tick(ns);
    }
    void published(uint64_t run, uint64_t ns) {
        if (!run || run!=log.run || ns<=log.tx.last) return;
        log.tx.tick(ns);
        for (unsigned i=0; i<2; ++i) log.ack[i] = ack[i];
    }
    // Successful device reports for the declared peer, classified at TX.
    // Exclude the open tail after the final bulk publication.
    void success(unsigned kind, uint64_t ns) {
        if (kind<2 && log.tx.last && ns>=log.tx.last) ack[kind].tick(ns);
    }
};
}
