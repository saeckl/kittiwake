// SPDX-License-Identifier: GPL-2.0
// An idle NAN link on a second primary channel X of the station's existing PHY. Holds the
// choice of the peer's slot that names X, the admission checks, the idle schedule of the
// link, and Probe, which sends the command steps in order (add, activate, schedule), undoes
// them in reverse, and tests the 512 TU cadence of the window-end notes for drift. Used by
// ItlIwxNanService.inc, ItlIwxBz.inc, ItlIwxArm.inc, ItlIwxPrivateRx.inc and NanService.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "ItlIwxBzContracts.hpp"

namespace nan_probe {
constexpr unsigned link = 3, tu = 1024, period = 512*tu;
constexpr uint64_t freshNs = 1024ull*tu*1000, retryNs = 30000000000ull;
// The station channels a second primary may be asked for, by the link's channel (awdl_link).
inline bool primary(unsigned ch) {
    return awdl_link::second(awdl_link::channel(),ch);
}
// A single candidate in the peer's clock, never a promise in our own clock.
// Prefer slots named in both halves, then the first slot that names X.
inline unsigned candidate(const uint8_t *channels, unsigned ch) {
    if (!channels || !primary(ch)) return 16;
    for (unsigned i=0; i<8; ++i)
        if (channels[i] == ch && channels[i+8] == ch) return i;
    for (unsigned i=0; i<16; ++i) if (channels[i] == ch) return i;
    return 16;
}
enum Reason : unsigned { Keep, Command, Fault, Station, Peer, Stale, Plan, Clock, Drift, Cluster, NoAnchor, Stop, Reasons };
enum Step : unsigned { Add, Activate, Schedule, Restore, Deactivate, Remove, Steps };
// Keep the first failing admission check separate
// from teardown reasons. A peer can be declared without a decoded plan.
enum Decision : unsigned {
    Untested, Cooldown, Undeclared, Inactive, NotRoot, Busy, Swap, Unavailable,
    NoStation, Unsupported, Unhealthy, Profile, NoClock, NoTrack, UnknownPlan,
    Expired, NoSlot, Capacity, Eligible, Decisions
};
struct Input {
    bool joined, peer, root;
    unsigned channel, phy, slot;
    uint64_t seen, now;
    Decision blocked = NoStation;
    Reason check(unsigned prior) const {
        if (!joined || phy != 0 || !primary(channel) || (prior && prior != channel)) return Station;
        if (!peer) return Peer;
        if (!root) return Clock;
        if (!seen || now < seen || now-seen >= freshNs) return Stale;
        return slot < 16 ? Keep : Plan;
    }
    Decision decision(unsigned links) const {
        switch (check(0)) {
            case Station: return joined ? Unsupported : blocked;
            case Peer: return blocked;
            case Clock: return NoClock;
            case Stale: return Expired;
            case Plan: return NoSlot;
            case Keep: return links && links <= link ? Capacity : Eligible;
            default: return Unavailable;
        }
    }
};
// The local schedule is a list. The peer schedule is indexed by PHY and
// remains untouched. There is no peer station, queue or availability on X.
inline void idleSchedule(uint8_t *out, unsigned channel) {
    kgp_bz::nanSchedule(out);
    kgp_bz::nanChannelEntry(out+16,channel);
    out[22] = link;
}
struct Record {
    uint64_t version = 1, links = 0, channel = 0, phy = 0, slot = 16, depth = 0;
    uint64_t calls[Steps]{}, errors[Steps]{}, lastError[Steps]{}, ended[Reasons]{};
    uint64_t phase[32]{}, residual[7]{}, ackPhase[32]{};
    uint64_t samples = 0, steady = 0, given44 = 0, ack44 = 0, beacons = 0, departures = 0;
    uint64_t lastPhaseUs = 0, appliedNotes = 0, attempts = 0, missingClock = 0;
};
static_assert(sizeof(Record) == 117*8, "N5e-0 record");
struct Admission : Record {
    uint64_t lastDecision = Untested, counts[Decisions]{};
    uint64_t checkedPrimary = 0, checkedSlot = 16, ageNs = 0;
    Admission() { version = 2; }
    void note(Decision d) {
        lastDecision = d;
        ++counts[d];
    }
    bool admit(const Input &in) {
        checkedPrimary = in.channel;
        checkedSlot = in.slot;
        ageNs = in.seen && in.now >= in.seen ? in.now-in.seen : 0;
        note(in.decision(unsigned(links)));
        return lastDecision == Eligible;
    }
};
static_assert(sizeof(Admission) == (117+4+Decisions)*8, "N5e-0b record");
struct Probe {
    Admission log{};
    Reason pending = Keep;
    uint64_t nextNs = 0, first = 0, last = 0, noteNs = 0, startNs = 0;
    uint64_t fenceSample = 0;
    unsigned count = 0;
    bool running() const { return startNs != 0; }
    void cancel(Reason why) {
        if (running() && (pending == Keep || why == Fault)) pending = why;
    }
    void begin(const Input &in) {
        startNs = noteNs = in.now;
        log.channel = in.channel;
        log.phy = in.phy;
        log.slot = in.slot;
        ++log.attempts;
        first = last = count = 0;
    }
    // A window-end v1 carries the band only. A GP2 read dates its delivery.
    // Test the 512-TU cadence against the FIRST read, so slow drift accumulates.
    // Neither regular arrivals nor a TX v9 ACK bound the fixed delivery lag.
    void sample(uint64_t stamp, uint64_t rootUs, uint64_t host) {
        if (!running() || pending != Keep || log.depth != 3) return;
        noteNs = host;
        ++log.samples;
        log.lastPhaseUs = rootUs%period;
        ++log.phase[log.lastPhaseUs/(16*tu)];
        if (!count) first = stamp;
        else {
            const uint64_t expect = first+count*uint64_t(period);
            const uint64_t error = stamp < expect ? expect-stamp : stamp-expect;
            const unsigned bin = error <= 256 ? 0 : error <= 512 ? 1 : error <= tu ? 2 :
                                 error <= 2*tu ? 3 : error <= 4*tu ? 4 : error <= 8*tu ? 5 : 6;
            ++log.residual[bin];
            if (error > 2*tu) { cancel(Drift); return; }
        }
        last = stamp;
        if (++count == 8) { ++log.steady; cancel(NoAnchor); }
    }
    void ack(uint64_t givenNs, uint64_t stamp, bool gp2) {
        if (!running() || givenNs < startNs) return;
        ++log.ack44;
        if (gp2 && count && stamp >= last && stamp-last < period)
            ++log.ackPhase[(stamp-last)/(16*tu)];
    }
    void finish(uint64_t now) {
        if (!running()) return;
        ++log.ended[pending];
        pending = Keep;
        startNs = log.depth = 0;
        nextNs = now+retryNs;
    }
    // Revalidate after every sleeping command. A failed undo stays owned
    // until it succeeds or this device generation is gone.
    template<class Check, class Send>
    void service(Check check, Send send) {
        while (running()) {
            cancel(check());
            if (pending == Fault) return;
            const unsigned depth = unsigned(log.depth);
            const bool undo = pending != Keep;
            if (undo ? !depth : depth == 3) return;
            const unsigned step = undo ? Steps-depth : depth;
            ++log.calls[step];
            const int error = send(Step(step));
            if (error) {
                ++log.errors[step];
                log.lastError[step] = unsigned(error < 0 ? -error : error);
                cancel(Command);
                if (undo) return;
            } else if (running()) log.depth = undo ? depth-1 : depth+1;
        }
    }
};
}
