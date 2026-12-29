// SPDX-License-Identifier: GPL-2.0
// A bound on how often something may happen in a stretch of time, in place of a bound for
// one load of the kext. A total bound ends a feature for the boot once it is used up, and
// says nothing; a rate keeps a loop from asking the device without end, which is all such
// a bound is for. The newest `Most` times are kept in a ring; the oldest of them leaves
// the count by itself when it is a stretch old.
//
// Users: the arms of the transmit path (ArmWindow.hpp) and the multicast filter of the
// NAN MAC (ItlIwx::nanMcastWindow).
#ifndef COUNT_PER_STRETCH_HPP
#define COUNT_PER_STRETCH_HPP
#include <stdint.h>
namespace count_per_stretch {
template<unsigned Most, uint64_t StretchUs> struct Counter {
    uint64_t takenAtUs[Most] = {}; // the newest ones, a ring
    uint64_t total = 0, refusedAtCap = 0, capsReached = 0;
    // The time from which the next one is taken; 0: it is taken now.
    uint64_t opensUs(uint64_t nowUs) const {
        if (total < Most) return 0;
        const uint64_t oldest = takenAtUs[total % Most];
        return nowUs >= oldest + StretchUs ? 0 : oldest + StretchUs;
    }
    bool full(uint64_t nowUs) const { return opensUs(nowUs) != 0; }
    unsigned inStretch(uint64_t nowUs) const {
        unsigned count = 0;
        for (unsigned i = 0; i < Most && i < total; ++i) count += nowUs < takenAtUs[i] + StretchUs;
        return count;
    }
    void taken(uint64_t nowUs) {
        takenAtUs[total++ % Most] = nowUs;
        if (full(nowUs)) ++capsReached;
    }
    // One that was refused for the cap alone is counted, so the reader can say so.
    void refused() { ++refusedAtCap; }
    // The published record: how many in the stretch, the most, when the next is taken
    // (0: now), how many in all, refusals at the cap, how often the cap was reached, the
    // time now.
    static constexpr unsigned Words = 7;
    void record(uint64_t nowUs, uint64_t *out) const {
        out[0] = inStretch(nowUs); out[1] = Most; out[2] = opensUs(nowUs); out[3] = total;
        out[4] = refusedAtCap; out[5] = capsReached; out[6] = nowUs;
    }
};
}
#endif
