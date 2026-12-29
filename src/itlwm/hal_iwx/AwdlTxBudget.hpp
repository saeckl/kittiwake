// SPDX-License-Identifier: GPL-2.0
// Airtime budget for the management frames the AWDL path sends itself.
// Holds AddressedFrames, which allows at most eight addressed frames per second on the air
// clock, the airtime of a frame at OFDM 6 Mbit/s with its retries, and Budget: one
// outstanding reservation at a time and a history of 60 seconds, limited to 20 tries and
// 10 ms of airtime per second and to 1,200 tries and 600 ms per minute.
// Included by AwdlTxOwner.hpp.
#pragma once
#include <stdint.h>

namespace awdl_tx {
// Keep control headroom even before the first addressed frame.
constexpr unsigned ackLimit = 8, ackUs = 44;
// ACKs have a separate rolling ledger.
constexpr unsigned psfSecondUs = 10000, psfMinuteUs = 600000;

class AddressedFrames {
    uint64_t recent[ackLimit]{};
    uint64_t airClock = 0;
    unsigned head = 0;
public:
    uint64_t seen = 0;
    bool observe(uint32_t raw) {
        const uint32_t delta = raw - uint32_t(airClock);
        const bool ordered = !seen || delta < (uint32_t(1) << 31);
        if (ordered) airClock += delta;
        const uint64_t now = airClock;
        const bool allowed = ordered && (seen < ackLimit || now-recent[head] >= 1000000);
        recent[head] = now;
        head = (head+1)%ackLimit;
        if (seen != UINT64_MAX) ++seen;
        return allowed;
    }
};

struct Charge { unsigned tries, us; };
inline Charge ofdm6(unsigned mpduBytes, unsigned retries) {
    if (!mpduBytes || mpduBytes > 2304 || retries >= 20) return {};
    const unsigned bits = 16 + 8*(mpduBytes+4) + 6; // SERVICE, FCS, tail
    return {1+retries, (1+retries)*(20+4*((bits+23)/24))};
}
enum class Debit { Ok, Limit, Clock, Invalid };
class Budget {
    struct Entry { uint64_t end; Charge cost; };
    Entry history[1200]{};
    unsigned head = 0, count = 0;
    Charge pending{};
    uint64_t clock = 0;

public:
    // Carry spent airtime into a new GP2 domain after ownership drains.
    void reanchor(uint64_t baseline, uint64_t idleUs) {
        while (count && (idleUs >= 60000000 || clock-history[head].end >= 60000000-idleUs)) {
            head = (head+1)%1200;
            --count;
        }
        for (unsigned i=0; i<count; ++i) {
            auto &entry = history[(head+i)%1200];
            entry.end = baseline-(clock-entry.end+idleUs);
        }
        clock = baseline;
    }
    // Inspect headroom for MIF priority without creating a reservation.
    Debit available(uint64_t now, Charge cost) {
        if (now < clock) return Debit::Clock;
        clock = now;
        if (pending.tries || !cost.tries || !cost.us) return Debit::Invalid;
        while (count && now-history[head].end >= 60000000) {
            head = (head+1)%1200;
            --count;
        }
        // Reject oversized inputs before summing. Accepted histories are bounded.
        if (cost.tries > 20 || cost.us > psfSecondUs) return Debit::Limit;
        unsigned secTries = cost.tries, minTries = cost.tries;
        uint64_t secUs = cost.us, minUs = cost.us;
        for (unsigned i = 0; i < count; ++i) {
            const auto &entry = history[(head+i)%1200];
            minTries += entry.cost.tries;
            minUs += entry.cost.us;
            if (now-entry.end < 1000000) {
                secTries += entry.cost.tries;
                secUs += entry.cost.us;
            }
        }
        if (secTries > 20 || minTries > 1200 || secUs > psfSecondUs || minUs > psfMinuteUs)
            return Debit::Limit;
        return Debit::Ok;
    }
    Debit reserve(uint64_t now, Charge cost) {
        const auto result = available(now,cost);
        if (result == Debit::Ok) pending = cost;
        return result;
    }
    // Call cancel only with proof the reservation never reached the doorbell.
    void cancel() { pending = {}; }
    Charge reserved() const { return pending; }
    bool finish(uint64_t now, Charge used, bool measured = false) {
        if (!pending.tries || now < clock || !used.tries ||
            (!measured && (used.tries > pending.tries || used.us > pending.us))) return false;
        // The newest possible on-air timestamp conservatively ages the entire charge.
        history[(head+count)%1200] = {now,used};
        ++count;
        clock = now;
        pending = {};
        return true;
    }
};
}
