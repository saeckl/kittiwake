// SPDX-License-Identifier: GPL-2.0
// Rest of the NAN link, in host microseconds. Rest follows the demand of the address
// family: when the demand is off for a quiet interval the link is stopped, and it is
// started again when the demand returns; many stops in a short time lengthen the quiet
// interval. Beacons counts the beacons heard over the last ten complete seconds. Used by the
// link task in ItlIwxBz.inc, by ItlIwxPrivateRx.inc and by NanPlan.hpp.
#pragma once
#include <stdint.h>

namespace nan_rest {
struct Rest {
    enum Do : uint8_t { Nothing, Stop, Start };
    static constexpr uint64_t quietUs = 10000000, retryUs = 1000000, stormUs = 600000000;
    static constexpr unsigned stormMost = 6;
    static constexpr uint64_t stormQuietUs = 60000000;
    struct Record {
        uint64_t version = 1, stops = 0, starts = 0, notFree = 0, cancelled = 0,
            stopErrors = 0, storm = 0, restingUs = 0, lastStopUs = 0, lastStartUs = 0,
            lastOffUs = 0, resting = 0;
        // The family owns demand across device lives.
        uint64_t heldStarts=0, emptyRefused=0, lastStopCommands=0, faultAfterStop=0;
    } log;
    bool stopping=false;
    void fault(uint64_t us) {
        if (stopping || (log.stops && us>=log.lastStopUs && us-log.lastStopUs<=30000000))
            ++log.faultAfterStop;
    }
    bool wants = false, resting = false, off = false;
    bool counted = false;
    uint64_t retry = 0, history[stormMost] = {};

    // Only the seventh stop and later need the longer quiet interval.
    uint64_t deadline() const {
        uint64_t end = log.lastOffUs + quietUs;
        if (log.stops >= stormMost) {
            const auto rolls = history[log.stops % stormMost] + stormUs;
            const auto longer = log.lastOffUs + stormQuietUs;
            if (rolls > end) end = rolls < longer ? rolls : longer;
        }
        return end;
    }
    void family(bool on, uint64_t us) {
        wants = on;
        if (on) {
            if (off && !resting && us < deadline()) ++log.cancelled;
            off = false;
            retry = 0;
        } else if (!off) {
            off = true;
            log.lastOffUs = us;
            retry = 0;
            counted = false;
        }
    }
    Do next(uint64_t us, bool linkUp, bool free) {
        if (us < retry) return Nothing;
        if (wants && resting && !linkUp) {
            retry = us + retryUs;
            return Start;
        }
        if (!off || resting || !linkUp || us < log.lastOffUs + quietUs) return Nothing;
        if (us < deadline()) {
            if (!counted) ++log.storm;
            counted = true;
            return Nothing;
        }
        if (free) return Stop;
        ++log.notFree;
        retry = us + retryUs;
        return Nothing;
    }
    // A delay of one means ready now. Only zero disarms the timer.
    uint64_t due(uint64_t us) const {
        if (resting) return wants ? (retry > us ? retry-us : 1) : 0;
        if (!off) return 0;
        const auto end = counted ? deadline() : log.lastOffUs + quietUs;
        const auto at = retry > end ? retry : end;
        return at > us ? at-us : 1;
    }
    void stopped(uint64_t us, bool ok) {
        if (!ok) ++log.stopErrors;
        history[log.stops % stormMost] = us;
        ++log.stops;
        log.lastStopUs = us;
        resting = true;
        log.resting = 1;
        retry = 0;
    }
    void started(uint64_t us) {
        if (!resting) return;
        ++log.starts;
        log.lastStartUs = us;
        log.restingUs += us-log.lastStopUs;
        resting = false;
        log.resting = retry = 0;
    }
    void gone(uint64_t us) {
        if (log.resting) log.restingUs += us-log.lastStopUs;
        gone();
    }
    void gone() {
        resting = off = counted = false;
        log.resting = retry = 0;
    }
};

// Ten complete seconds ending at the last second boundary. A gap needs no ticks.
struct Beacons {
    struct Bucket { uint64_t second = 0, count = 0; } bins[11];
    void heard(uint64_t us) {
        const auto s = us/1000000;
        auto &b = bins[s%11];
        if (b.second != s) { b.second = s; b.count = 0; }
        ++b.count;
    }
    uint64_t total(uint64_t us) const {
        const auto s = us/1000000;
        uint64_t n = 0;
        for (const auto &b : bins) if (s > b.second && s-b.second <= 10) n += b.count;
        return n;
    }
    static uint64_t expected(uint64_t interval) {
        return interval ? (10000000 + interval/2)/interval : 0;
    }
};
}
