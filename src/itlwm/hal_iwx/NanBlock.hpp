// SPDX-License-Identifier: GPL-2.0
// Use of a second primary channel inside our 80 MHz block. Holds the channel group and
// operating class helpers, the Plan that sorts the sixteen slots of a peer into own primary,
// other primary of the block and outside, the Gate that compares the acknowledgement rates
// of the two and holds the other primary back when it does worse, and Visits, which counts
// one outcome per slot opening. The counters carry no addresses. Used by the data transmit
// path (ItlIwxArm.inc, ItlIwxAwdlSession.inc), AwdlAirElection.hpp, NanBulk.hpp and NanReturn.hpp.
#pragma once
#include <stdint.h>

namespace nan_block {
// Lowest 20 MHz primary of each complete 5 GHz 80 MHz group. The upper
// band has a different raster. Never infer a group from frequency distance.
constexpr unsigned base(unsigned ch) {
    constexpr unsigned groups[] = {36,52,100,116,132,149,165};
    for (unsigned first : groups)
        if (ch >= first && ch-first < 16 && (ch-first)%4 == 0) return first;
    return 0;
}
constexpr bool covers(unsigned primary, unsigned width, unsigned other) {
    return width == 80 && base(primary) && base(primary) == base(other);
}
// TLV 18 carries primaries, including for the wide operating classes.
// A narrower entry needs its own primary covered by the outgoing PPDU.
constexpr unsigned width(unsigned ch, unsigned op) {
    if (!base(ch)) return 0;
    if (op == 128 || op == 130) return 80;
    if (op == 129) return 160;
    const unsigned narrow = ch < 52 ? 115 : ch < 100 ? 118 : ch < 149 ? 121 : 125;
    if (op == narrow || (op == 124 && ch >= 149 && ch <= 161)) return 20;
    return op == narrow+1+((ch-base(ch))/4)%2 ? 40 : 0;
}
enum Kind : unsigned { Own, Other, Outside };
constexpr Kind classify(unsigned primary, unsigned mhz, unsigned ch, unsigned op) {
    return !width(ch,op) ? Outside : ch == primary ? Own :
        covers(primary,mhz,ch) ? Other : Outside;
}
struct Plan {
    uint16_t own = 0, other = 0;
    Kind at(unsigned i) const {
        return i >= 16 ? Outside : (own>>i & 1) ? Own : (other>>i & 1) ? Other : Outside;
    }
    uint16_t allowed(unsigned i, bool wide, bool open) const {
        // Keep the existing run/fence margin at each change of class.
        return at(i)==Own ? own : at(i)==Other && wide && open ? other : 0;
    }
};

enum Decision : unsigned { Peer, Hold, Retry, Recover, Keep, Insufficient };
struct Sample { uint64_t ended = 0, ack = 0; };
struct Event {
    uint64_t us, action, resume, epoch;
    Sample sample[2];
};
enum Result : unsigned { TimerLate, Fence, Empty, Coverage, Late, Gated, Narrow, Admission, Sync, Station, Lease, Publish, Filled, Results };
struct Counters {
    uint64_t slots = 0, visited = 0, result[Results]{};
    uint64_t handed = 0, ack = 0, failed = 0, unknown = 0, untried = 0, ba = 0, bytes = 0, unitUs = 0;
};
constexpr unsigned depth = 32;
struct Log {
    uint64_t version = 1, now = 0, epoch = 0, outside = 0, unmatchedBa = 0, events = 0;
    uint64_t phone[2][17]{};
    Counters route[2]{};
    Event trail[depth]{};
};
struct Gate {
    static constexpr uint64_t interval = 10000000;
    uint64_t begin = 0, resume = 0;
    unsigned shift = 0;
    Sample sample[2]{};
    void record(Log &log, uint64_t us, Decision what) {
        log.trail[log.events++%depth] = {us,what,resume,log.epoch,{sample[0],sample[1]}};
        sample[0] = sample[1] = {};
        begin = 0;
    }
    void tick(Log &log, uint64_t us) {
        if (resume && us >= resume) {
            resume = 0;
            record(log,us,Retry);
        }
        if (!begin || us < begin+interval) return;
        const auto &a = sample[Own], &b = sample[Other];
        if (a.ended < 64 || b.ended < 64 || !a.ack) return record(log,us,Insufficient);
        // Compare ratios without floating point. A retry must reach 85%
        // before clearing its history, including in the hysteresis band.
        const auto actual = 100*b.ack*a.ended, reference = a.ack*b.ended;
        if (actual < (shift ? 85 : 70)*reference) {
            resume = us+(interval<<shift);
            if (shift < 3) ++shift;
            record(log,us,Hold);
        } else {
            record(log,us,shift ? Recover : Keep);
            shift = 0;
        }
    }
    void end(Log &log, uint64_t us, Kind kind, bool ack) {
        tick(log,us);
        if (resume) return;
        if (!begin) begin = us;
        ++sample[kind].ended;
        sample[kind].ack += ack;
    }
};

// One physical EAW per opening, even across GP2 wrap, repeated worker
// entries and small RX re-anchors. Backfill only under the last fresh map.
constexpr unsigned slotUs = 64*1024;
struct Visits {
    Plan last{};
    uint32_t edge = 0;
    uint64_t expiry = 0;
    unsigned index = 0;
    Kind kind = Outside;
    Result result = TimerLate;
    void start(Log &log, Kind k) {
        kind = k;
        result = TimerLate;
        if (k == Outside) ++log.outside;
        else {
            ++log.route[k].slots;
            ++log.route[k].result[result];
        }
    }
    void observe(Log &log, Plan plan, unsigned i, uint32_t opening, uint64_t us, uint64_t until) {
        const unsigned delta = opening-edge;
        const bool same = expiry && us < expiry && index == i &&
            (delta < slotUs/2 || edge-opening < slotUs/2);
        if (!same) {
            if (expiry && delta < 0x80000000u) {
                // A three-second track can span at most 46 further openings.
                for (unsigned n=1; n<=46 && n*slotUs+slotUs/2 < delta; ++n) {
                    const unsigned ago = delta-n*slotUs;
                    if (us >= ago && us-ago < expiry) start(log,last.at((index+n)%16));
                }
            }
            start(log,plan.at(i));
        } else if (kind != plan.at(i) && result != Filled) {
            // A correction before the first handoff replaces the provisional bin.
            if (kind == Outside) --log.outside;
            else {
                auto &c = log.route[kind];
                --c.slots;
                --c.result[result];
                c.visited -= result != TimerLate;
            }
            start(log,plan.at(i));
        }
        last = plan;
        index = i;
        edge = opening;
        expiry = until;
    }
    // Refine a pending admission with the first concrete TX refusal.
    // A later handoff wins. Do not assign a stop from the next slot.
    void stop(Log &log, uint32_t raw, Result why, bool demand = true) {
        if (raw-edge < slotUs && (result==Admission || (demand && result==Empty))) visit(log,why);
    }
    void visit(Log &log, Result why) {
        if (kind == Outside || result == Filled) return;
        auto &c = log.route[kind];
        if (result == TimerLate) ++c.visited;
        --c.result[result];
        ++c.result[result = why];
    }
};

struct Service {
    Log log{};
    Gate gate{};
    Visits visits{};
    uint64_t announcement = 0, unitEpoch = 0;
    Kind unit = Outside;
    void peer(uint64_t us) {
        gate = {};
        visits = {};
        announcement = 0;
        ++log.epoch;
        gate.record(log,us,Peer);
    }
    void advertised(uint64_t seen, Plan plan) {
        if (seen == announcement) return;
        announcement = seen;
        ++log.phone[Own][__builtin_popcount(plan.own)];
        ++log.phone[Other][__builtin_popcount(plan.other)];
    }
    template<class Track>
    void observe(const Track &t, uint32_t raw, uint64_t host, bool wide) {
        const unsigned i = t.timelineSlot(raw,host);
        if (i < 16) visits.observe(log,t.routePlan(wide),i,raw-t.intoSlot(raw),host/1000,
                                    t.expiryUs());
    }
    void given(Kind k) {
        unit = k;
        unitEpoch = log.epoch;
        ++log.route[k].handed;
        visits.visit(log,Filled);
    }
    void note() {
        if (unit < Outside && unitEpoch == log.epoch) ++log.route[unit].ba;
        else ++log.unmatchedBa;
    }
    void done(uint64_t us, bool ack, bool failed, bool unknown, unsigned bytes, bool last, uint64_t duration) {
        if (unit == Outside) return;
        auto &c = log.route[unit];
        if (ack) { ++c.ack; c.bytes += bytes; }
        else if (failed) ++c.failed;
        else if (unknown) ++c.unknown;
        else ++c.untried;
        if (unitEpoch == log.epoch) gate.end(log,us,unit,ack);
        if (last) { c.unitUs += duration; unit = Outside; }
    }
};
}
