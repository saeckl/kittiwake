// SPDX-License-Identifier: GPL-2.0
// Proof of each advertised EAW on the borrowed primary X, one by one. Gate notes when a
// narrow frame of the peer was last heard in each independent run of slots and gives the
// proven plan only while every run is inside its lease. LinkRates swaps the rate histories
// of the two links. Meter, FixedMeter and Wait fill the rows and wait histograms of a bulk
// run for the reader. Used by ItlIwxBz.inc, ItlIwxNanService.inc and ItlIwx.hpp.
#pragma once
#include "NanService.hpp"
#include "NanBlock.hpp"

namespace nan_return {
using nan_service::cycle;
using nan_service::Plan;
// The lease covers an entire reduced interval (7-11 s)
// plus several opportunities to hear each independent run again.
constexpr unsigned lease = 16*cycle;
constexpr unsigned windows = 128, classes = 4, bins = 128;
constexpr bool eligible(unsigned ch, bool wide) {
    // Link 3 borrows the joined station PHY, including the upper band.
    return wide && nan_probe::primary(ch);
}
// Preserve the social openings, including their 512 TU aliases.
// With `social` the openings are candidates too. A Mac with Apple's own hardware and
// Sidecar running names the station's channel in the slots 0, 1, 8 and 9 and 44 in 2, 3,
// 10 and 11 only, and so does the iPad; with the openings kept on 44 this driver and the
// iPad are apart for one slot in eight.
constexpr unsigned candidates(unsigned ch, unsigned mask, bool social = false) {
    return eligible(ch,true) ? (social ? mask : mask & 0xfefe) : 0;
}
// Switch the entire history, including a pending
// probe. Keep the two histories for the peer across short map renewals.
struct LinkRates {
    kgp_bz::NanRouteLadder inactive{};
    bool x = false, start = true;
    bool select(bool next, kgp_bz::NanRouteLadder &active, bool &due) {
        if (x==next) return false;
        const auto old = active;
        active = inactive;
        inactive = old;
        const bool previous = due;
        due = start;
        start = previous;
        x = next;
        return true;
    }
    unsigned allowed(unsigned mask) const { return x ? mask & ~3u : mask; }
    // A changed VHT map must not strand X waiting for a completion at
    // a forbidden rate. A missing VHT capability still prevents TX.
    bool refresh(kgp_bz::NanRouteLadder &active, unsigned mask) const {
        if (!x || !mask || (mask & (1u<<active.pos))) return false;
        active.pos = uint8_t(kgp_bz::nanRouteStartPos(mask));
        active.fresh();
        return true;
    }
};
struct Gate {
    uint64_t since = 0, last = 0, retry = 0, heard[16]{};
    unsigned misses = 0;
    uint32_t start = 0;
    void begin(uint64_t us, uint32_t gp2) {
        since = last = us;
        start = gp2;
        for (auto &t : heard) t = 0;
    }
    void lose(uint64_t us) {
        since = 0;
        retry = us+(uint64_t(cycle)<<misses);
        if (misses<4) ++misses;
    }
    bool expired(uint64_t us) const {
        return since && (us<last || us-last>=lease);
    }
    // Join neighbours only across a
    // programmed seam. The social openings separate both 512 TU
    // aliases, even when the device bitmap wraps through bit zero.
    static unsigned run(const nan_service::Service &x, unsigned i) {
        unsigned mask = 1u<<i;
        auto connected = [&](unsigned right) {
            const unsigned edge = x.clock.phase+right*nan_service::eaw;
            return x.plan.remaining(edge-1)>1;
        };
        for (unsigned j=i; j && (x.plan.mask & (1u<<(j-1))) && connected(j); --j)
            mask |= 1u<<(j-1);
        for (unsigned j=i+1; j<16 && (x.plan.mask & (1u<<j)) && connected(j); ++j)
            mask |= 1u<<j;
        return mask;
    }
    // A wide PPDU may be heard on 44. Only an unambiguous 20 MHz
    // reception can establish or renew a primary.
    bool receive(const nan_service::Service &x, unsigned i, uint32_t gp2, uint64_t us, bool narrow) {
        if (lost(x,us)) return false;
        if (!since || expired(us) || !x.serving(us) || i>=16 || !(x.plan.mask & (1u<<i)) ||
            uint32_t(gp2-start)>=0x80000000u || uint32_t(gp2-x.peerGp2)>=nan_service::fresh ||
            (gp2-x.peerOpening)%cycle/nan_service::eaw!=i ||
            (gp2-x.clock.opening)%cycle/nan_service::eaw!=i ||
            !x.plan.remaining(x.clock.at(gp2))) return false;
        if (!narrow) return true;
        // One lease and one quiet cycle per independent run.
        auto &stamp = heard[__builtin_ctz(run(x,i))];
        if (!stamp || (us>=stamp && (us-stamp<lease || us-stamp>=lease+cycle))) {
            last = stamp = us;
            misses = 0;
        }
        return true;
    }
    bool lost(const nan_service::Service &x, uint64_t us) const {
        if (!since || expired(us)) return true;
        for (unsigned bits=x.plan.mask; bits;) {
            const unsigned i = __builtin_ctz(bits);
            const auto t = heard[i] ? heard[i] : since;
            if (us<t || us-t>=lease) return true;
            bits &= ~run(x,i);
        }
        return false;
    }
    Plan proven(const nan_service::Service &x, uint64_t us) const {
        auto plan = x.plan;
        plan.mask = 0;
        if (since && !expired(us) && x.serving(us))
            for (unsigned i=0; i<16; ++i)
                if ((x.plan.mask & (1u<<i)) && heard[i] && us>=heard[i] && us-heard[i]<lease)
                    plan.mask |= run(x,i);
        // Never announce an intermediate half-map.
        if (plan.mask!=x.plan.mask) plan.mask = 0;
        return plan;
    }
};

// Only TX commits a row. A late RX or idle sync cannot extend the bulk record.
// Gaps start at the first unanswered bulk handoff per class. An admitted
// reverse datagram ends each outstanding wait, regardless of its RX class.
struct Row {
    uint64_t number, endUs, bitmap, served, proof, advertised, syncs, opens, withdraws,
             losses, retryUs, legacy, data, narrowData, beacons, apData, refused, reason,
             legacyMask, dataMask, provedMask, namedMask;
    uint8_t phone[16], ours[16];
    uint64_t udp[classes], tx[classes], gaps[classes], sumUs[classes], maxUs[classes];
};
static_assert(sizeof(Row)==46*8,"return row");
struct Record {
    uint64_t version, run, startUs, primary, count;
    Row rows[windows];
    uint64_t histogram[classes][bins];
};
struct Wait {
    uint32_t first = 0;
    bool pending = false;
    unsigned bin = bins;
    void sent(uint32_t gp2) {
        if (!pending) first = gp2;
        pending = true;
    }
    void end(Row &row, unsigned i, uint32_t gp2) {
        const unsigned delta = gp2-first;
        if (!pending || delta>=0x80000000u) return;
        pending = false;
        ++row.gaps[i];
        row.sumUs[i] += delta;
        if (delta>row.maxUs[i]) row.maxUs[i] = delta;
        // 100 us bins to 10 ms, 10 ms bins thereafter, overflow at 280 ms.
        bin = delta<10000 ? delta/100 : delta<280000 ? 99+delta/10000 : bins-1;
    }
};
// Commit through the last bulk handoff only. Count changes after the
// first complete announcement, including withdrawals and restorations.
struct FixedRecord {
    uint64_t run, startUs, lastUs, syncs, changes, adds, served, absent, preSyncNs;
};
struct FixedMeter {
    FixedRecord log{}, live{};
    uint64_t firstAdd = 0, filled = 0, absent = 0, idle = 0;
    uint8_t prior[16]{};
    void sync(const nan_service::Service &x, const uint8_t *entries, unsigned mask, uint64_t us) {
        if (!live.startUs) {
            if (!mask || mask!=x.plan.mask) return;
            live.startUs = us;
            filled = x.log.load.filled;
            absent = x.absent;
        }
        bool change = false;
        for (unsigned i=0; i<16; ++i) {
            if (prior[i]!=entries[2*i]) change = true;
            prior[i] = entries[2*i];
        }
        if (live.syncs++ && change) ++live.changes;
    }
    void commit(const nan_service::Service &x, uint64_t run, uint64_t us, uint64_t guardNs) {
        if (live.run!=run) {
            live = {};
            live.run = run;
            idle = guardNs;
            // Exclude the initial installation, count even a re-add
            // during acquisition before the first full advertisement.
            firstAdd = x.linkAdds + !x.running();
        }
        live.adds = x.linkAdds>firstAdd ? x.linkAdds-firstAdd : 0;
        if (live.startUs) {
            live.served = x.log.load.filled-filled;
            live.absent = x.absent>=absent ? x.absent-absent : 0;
        }
        live.lastUs = us;
        live.preSyncNs = guardNs-idle;
        log = live;
    }
};
struct Meter {
    FixedMeter fixed{};
    Gate gate{};
    Record log{};
    Row live{};
    Wait wait[classes]{};
    unsigned named = 0;
    uint64_t lastTx = 0;
    bool active(uint64_t us) const {
        // Include short application pauses. Only sent() commits the tail.
        return lastTx && us>=lastTx && us-lastTx<3*cycle;
    }
    void sent(uint64_t run, unsigned ch, unsigned k, uint32_t gp2, uint64_t us) {
        if (!run || k>=classes) return;
        if (run!=log.run) {
            memset(&log,0,sizeof(log));
            log.version = 1;
            log.run = run;
            log.primary = ch;
            log.startUs = us;
            for (auto &w : wait) w = {};
            named = 0;
            live = {};
        }
        if (us<log.startUs || us<lastTx) return;
        const auto n = 1+(us-log.startUs)/cycle;
        if (n!=live.number) {
            // Close the preceding TX interval with intervening RX only
            // once another bulk publication proves it was not the tail.
            if (live.number) log.rows[(log.count-1)%windows] = live;
            live = {};
            live.number = n;
            ++log.count;
        }
        lastTx = live.endUs = us;
        ++live.tx[k];
        wait[k].sent(gp2);
        // Each wait can end at most once between consecutive TX events.
        for (unsigned i=0; i<classes; ++i) if (wait[i].bin<bins) {
            ++log.histogram[i][wait[i].bin];
            wait[i].bin = bins;
        }
        log.rows[(log.count-1)%windows] = live;
    }
    void udp(unsigned k, uint32_t gp2, uint64_t us) {
        if (!active(us) || k>=classes) return;
        ++live.udp[k];
        for (unsigned i=0; i<classes; ++i) wait[i].end(live,i,gp2);
    }
    void sync(const nan_service::Service &x, const uint8_t *peer, const uint8_t *entries,
              unsigned mask, uint64_t us) {
        if (!active(us)) return;
        fixed.sync(x,entries,mask,us);
        ++live.syncs;
        live.opens += !!(mask & ~named);
        live.withdraws += !!(named & ~mask);
        live.advertised = named = mask;
        live.served = x.serving(us) ? x.plan.mask : 0;
        live.bitmap = x.serving(us) ? x.plan.bitmap : 0;
        live.proof = gate.proven(x,us).mask;
        live.provedMask |= live.proof;
        live.namedMask |= mask;
        live.retryUs = gate.retry>us ? gate.retry-us : 0;
        for (unsigned i=0; i<16; ++i) {
            live.phone[i] = peer ? peer[i] : 0;
            live.ours[i] = entries[2*i];
        }
    }
};
}
