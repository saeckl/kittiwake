// SPDX-License-Identifier: GPL-2.0
// The Block Ack agreements AWDL peers make with us for receiving, on link 1, and the
// reorder window of each.
// Holds PeerHealth, which tells from repeated ADDBAs that a negotiation is failing and
// bounds declines; Session, one private agreement with the BAID the firmware gave it; the
// check of a frame released after its coverage session was renewed; HoldStats; and Window,
// a reorder window of 64 sequence numbers that keeps split descriptors, bounds the bytes
// it holds and releases in order on a BAR, the firmware's NSSN or a timeout of 100 ms.
// Included by AwdlPeerInput.hpp.
#pragma once
#include <stdint.h>
#include <string.h>
#include "AwdlParts.hpp"

namespace awdl_ba {
enum Failure { PeerUnknown, Parameters, Station, Allocation, Status, Lifetime, Generation, Busy, Publication,
               Removal, Capability, Capacity,
               RetainedReset, // Unused; kept for the published layout.
               FailureCount };
constexpr unsigned station = 4, link = 1, invalid = 0xff;

// Arm-scoped health of immediate 802.11 Block Ack agreements.
constexpr uint64_t secondNs = 1000000000ULL;
enum Fallback { ReAddba, BarBurst, NoRelease, Teardown, FallbackCount };
// Back off within the current peer incarnation and bound consecutive declines by TID.
enum FailedClear { TimeoutClear, ClockClear, GenerationClear, ReinstallClear, FreshClear, ClearCount };
struct PeerHealth {
    uint64_t arm = 0, token = 0, lastProbe = 0;
    uint64_t acceptedNs[8]{}; // One timestamp per supported QoS TID.
    bool failed = false, ownRemoval = false;
    unsigned failureMask = 0;
    uint8_t removedRoot[6]{};
    static constexpr unsigned maxDeclines = 3;
    uint64_t failureNs = 0, removalNs = 0, generation = 0;
    uint8_t declineRun[8]{};
    // Repeated ADDBAs per TID within the window of the first accepted one.
    static constexpr unsigned failingRepeats = 3;
    uint8_t repeatRun[8]{};
    uint64_t repeatSince[8]{};
    bool blocks(unsigned tid) const { return failed && (tid >= 8 || declineRun[tid] < maxDeclines); }
    void clear(FailedClear why,uint64_t (&counts)[ClearCount]) {
        if (!failed) return;
        ++counts[why];
        failed = false;
        failureMask = 0;
        memset(acceptedNs,0,sizeof(acceptedNs));
        memset(repeatRun,0,sizeof(repeatRun));
    }
    // Count one repeated ADDBA. True only on the third repeat within 10 s: the peer keeps
    // asking although we accepted, so the negotiation itself is failing.
    bool noteRepeat(unsigned tid, uint64_t now) {
        if (tid >= 8) return false;
        if (!repeatRun[tid] || now < repeatSince[tid] || now-repeatSince[tid] > 10*secondNs) {
            repeatRun[tid] = 0;
            repeatSince[tid] = now;
        }
        return ++repeatRun[tid] >= failingRepeats;
    }
    // Retry STA_CONFIG on a different tree only for an isolated repeated ADDBA.
    bool canReinstall(const uint8_t *root) const {
        return ownRemoval && failureMask == (1u<<ReAddba) && memcmp(removedRoot,root,6);
    }

    // A repeated ADDBA for the same TID shortly after status zero signals failed negotiation.
    bool repeated(unsigned tid, uint64_t now) const {
        return tid < 8 && acceptedNs[tid] && now >= acceptedNs[tid] &&
            now-acceptedNs[tid] <= 10*secondNs;
    }
};

// RX window precedence is shared by the four addressed 802.11 frame histograms.
enum RxFrame { Rts, Bar, AggregateFirst, SingleQos, RxFrames };
enum RxWindow { Served, RootAw, ReplySlot, Outside, RxWindows };
// Prefer the local advertisement, then the root common AW, then the peer reply slot.
inline RxWindow classify(bool served, bool rootAw, bool replySlot) {
    if (served) return Served;
    if (rootAw) return RootAw;
    return replySlot ? ReplySlot : Outside;
}

// One private agreement. The firmware allocates its BAID globally. No entry
// in the infrastructure reorder table belongs to this object.
enum class Evict { None, Silent, Delba, ArmEnd, Firmware, Left, Rollback, Other, Idle, Count };
struct Session {
    uint64_t timeoutNs = 0, lastRx = 0, request = 0;
    uint64_t completionNs = 0;
    bool stuck = false;
    bool releaseSampled = false;
    unsigned baid = invalid, window = 0, ssn = 0;
    // Preserve the wire request independently of the advancing reorder head.
    unsigned dialogToken = 0, parameters = 0;
    uint64_t clockStart = 0, addTimeUs = 0;
    bool clockDetached = false;
    unsigned previousHead = 0;
    unsigned lastBar[2]{4096,4096};
    uint64_t barTimes[2][2]{};
    template<class Dialog> bool matches(const Dialog &d) const {
        return ssn == d.ssn && dialogToken == d.token && parameters == d.parameter() &&
            timeoutNs == uint64_t(d.timeout)*1024000;
    }
    uint64_t delbaDueNs = 0;
    bool skipNoWindow = false;
    bool allocationOwned = false, retiring = false, published = false, delbaSent = false;
    // One BAID and reorder window across both data links. Zero retains the single owner
    // for ordinary agreements. Set when the session is made and never changed afterwards.
    uint32_t stationMask = 0;
    static constexpr uint32_t mask(unsigned owner, bool dual) {
        return (1u<<owner) | (owner==10 && dual ? 1u<<9 : 0);
    }
    uint32_t stations(unsigned owner) const { return stationMask ? stationMask : mask(owner,false); }
    bool accepts(unsigned owner, unsigned source) const {
        return source<32 && (stations(owner) & (1u<<source));
    }
    bool routed(unsigned id) const { return allocationOwned && baid != invalid && id == baid; }
    bool expired(uint64_t now) const {
        return timeoutNs && now >= lastRx && now-lastRx >= timeoutNs;
    }

};

// A frame released from a reorder window after its coverage session was renewed. It is
// taken only from the session directly before the current one, from the same peer station
// under the root it arrived under, and no older than two reorder timeouts.
enum class Prior { Accept, Other, Root, Old, Count };
constexpr uint64_t priorSessionAgeNs = 200000000;
inline Prior priorSession(uint64_t grant, uint64_t previousRequest, uint64_t arrivedNs, uint64_t nowNs,
                          uint64_t rootSinceNs) {
    if (!previousRequest || grant != previousRequest) return Prior::Other;
    if (arrivedNs < rootSinceNs) return Prior::Root;
    if (nowNs < arrivedNs || nowNs-arrivedNs > priorSessionAgeNs) return Prior::Old;
    return Prior::Accept;
}

// How long sequence numbers waited in a reorder window, and how the waits that no frame
// ended were ended. One instance serves every window of the driver.
struct HoldStats {
    static constexpr unsigned ageBins = 6;
    uint64_t ages[ageBins]{}; // Released after less than 1, 10, 50, 100, 200 ms, or later.
    uint64_t longestNs = 0;
    uint64_t timeouts = 0, timeoutFrames = 0, holes = 0;
    uint64_t refusedPassed = 0, lateBelowHead = 0;
    // At a timeout: the window was detached from the firmware cursor, the firmware NSSN
    // was not past the head, or it was past the head and had not been applied.
    uint64_t nssn[3]{};
    void held(uint64_t ns) {
        ++ages[ns < 1000000 ? 0 : ns < 10000000 ? 1 : ns < 50000000 ? 2 : ns < 100000000 ? 3 :
               ns < 200000000 ? 4 : 5];
        if (ns > longestNs) longestNs = ns;
    }
};

// An 802.11 reorder entry owns every split RX descriptor of one SN.
// The firmware supplies a trustworthy NSSN only on a plain MPDU or the final subframe.
enum class Insert { Accepted, Duplicate, SubBounds, SubIndex, HeldBytes, PerWindow, Global, Alloc };
template<class Frame> struct Window {
    static constexpr unsigned slotsCount = 64, sequenceMask = 4095, halfSpace = 2048;
    static constexpr unsigned maxParts = 128, rxBufferBytes = 4096;
    // Charge actual copies. Allow one RX buffer and all split headers per SN.
    static constexpr unsigned slotBytes = rxBufferBytes+maxParts*sizeof(*Frame{});
    static constexpr unsigned globalLimit = 2*slotsCount*slotBytes;
    static constexpr uint64_t reorderTimeoutNs = 100000000; // Same 100 ms as the station reorder timer.
    struct Entry {
        Frame first{};
        uint64_t since = 0, healthSince = 0;
        unsigned sn = 0;
        bool last = false;
    } slots[slotsCount]{};
    // Remember discarded SNs until the receive cursor passes them, including a distant non-last SN.
    uint64_t discarded[64]{};
    unsigned head = 0, size = 0, heldBytes = 0, memory = 0;
    unsigned peakHeldMemory = 0;
    unsigned releasedBytes = 0, releasedMemory = 0;
    // Set by the owner: shared hold accounting, the time of the current call, the NSSN of
    // the last descriptor and whether the firmware cursor is in use.
    HoldStats *holds = nullptr;
    uint64_t clock = 0, lastTimeout = 0;
    unsigned firmwareNssn = 0;
    bool detached = false;

    // Age only descriptors still held behind the reorder cursor.
    uint64_t releasingSince = 0;
    uint64_t oldestHeld() const {
        uint64_t oldest = releasingSince;
        if (heldBytes > releasedBytes)
            for (const auto &e : slots)
                if (e.first && (!oldest || e.healthSince < oldest)) oldest = e.healthSince;
        return oldest;
    }
    void resumeHealth(uint64_t since,uint64_t now) {
        for (auto &e : slots) {
            const auto start = e.healthSince > since ? e.healthSince : since;
            if (e.first && start < now) e.healthSince += now-start;
        }
    }
    Frame waiting{}, tail{};

    // A released batch can exceed the 64-packet ifnet FIFO. Keep its remainder charged to this BAID.
    void defer(Frame frame) {
        frame->next = nullptr;
        if (tail) tail->next = frame;
        else waiting = frame;
        tail = frame;
        releasedBytes += frame->size;
        releasedMemory += sizeof(*frame)+frame->size;
        heldBytes += frame->size;
        memory += sizeof(*frame)+frame->size;
    }

    // Return one released descriptor to the consumer as soon as its FIFO has space.
    Frame pop() {
        Frame frame = waiting;
        waiting = frame->next;
        if (!waiting) tail = {};
        releasedBytes -= frame->size;
        releasedMemory -= sizeof(*frame)+frame->size;
        heldBytes -= frame->size;
        memory -= sizeof(*frame)+frame->size;
        return frame;
    }

    // Locate the SN independently of array position so a distant non-last part cannot evict the head.
    Entry *find(unsigned sn) {
        auto &direct = slots[sn%slotsCount];
        if (direct.first && direct.sn == sn) return &direct;
        for (auto &entry : slots) if (entry.first && entry.sn == sn) return &entry;
        return nullptr;
    }

    // Unlink before calling the consumer, balancing byte ownership also on teardown.
    template<class Consume> void drain(Entry &entry, Consume consume, bool released = true) {
        auto *frame = entry.first;
        const bool incomplete = frame && frame->sub.split && !entry.last;
        if (frame && released && holds && clock >= entry.since) holds->held(clock-entry.since);
        releasingSince = entry.healthSince;
        entry = {};
        while (frame) {
            auto *next = frame->next;
            heldBytes -= frame->size;
            memory -= sizeof(*frame)+frame->size;
            consume(frame,incomplete && !next);
            frame = next;
        }
        releasingSince = 0;
    }

    // Retire exactly the modular half-open range authorized by BAR, NSSN or timeout.
    template<class Emit> void advance(unsigned next, Emit emit) {
        unsigned count = (next-head)&sequenceMask;
        if (count >= halfSpace) return;
        while (count--) {
            if (auto *entry = find(head)) drain(*entry,emit);
            discarded[head/64] &= ~(uint64_t(1)<<(head%64));
            head = (head+1)&sequenceMask;
        }
    }

    // Release contiguous completed MPDUs after the cursor moves past a hole. A sequence
    // number this driver discarded was acknowledged by the device and will not come again,
    // so it is passed like a released one.
    template<class Emit> void ready(Emit emit) {
        for (;;) {
            if (auto *entry = find(head)) {
                if (!entry->last) break;
            } else if (AWDL_PART_REFUSED_PASSED && (discarded[head/64] & (uint64_t(1)<<(head%64)))) {
                if (holds) ++holds->refusedPassed;
            } else break;
            advance((head+1)&sequenceMask,emit);
        }
    }

    // A frame the device acknowledged and the driver refused before the window leaves no
    // hole behind: its sequence number is passed, at once at the head and otherwise when
    // the cursor reaches it.
    template<class Emit, class Free> void refuse(unsigned sn, Emit emit, Free freeFrame) {
        // A frame already held for this number is the one that counts: its refused
        // retransmission neither frees it nor passes it.
        if (!size || find(sn)) return;
        discard(sn,freeFrame);
        ready(emit);
    }

    // The time the oldest held sequence number is due, or zero when nothing is held.
    uint64_t nextTimeout() const {
        uint64_t oldest = 0;
        for (const auto &entry : slots)
            if (entry.first && (AWDL_PART_REORDER_TIMEOUT || entry.first->sub.split) &&
                (!oldest || entry.since < oldest)) oldest = entry.since;
        return oldest ? oldest+reorderTimeoutNs : 0;
    }

    // Age from the first descriptor. Later parts cannot postpone a missing final subframe.
    // Every held sequence number leaves one reorder timeout after it arrived, in order and
    // with the holes before it counted as passed, whether it is a split MPDU or an ordinary
    // frame behind a hole. One pass scans the 64 slots once and then walks the cursor.
    template<class Emit> void expire(uint64_t now, Emit emit) {
        clock = now;
        unsigned distance = 0;
        for (const auto &entry : slots) {
            if (!entry.first || (!AWDL_PART_REORDER_TIMEOUT && !entry.first->sub.split) || now < entry.since ||
                now-entry.since < reorderTimeoutNs) continue;
            const unsigned end = ((entry.sn-head)&sequenceMask)+1;
            if (end > distance) distance = end;
        }
        if (distance) {
            if (holds) {
                unsigned frames = 0;
                for (const auto &entry : slots)
                    if (entry.first && ((entry.sn-head)&sequenceMask) < distance) ++frames;
                ++holds->timeouts;
                holds->timeoutFrames += frames;
                holds->holes += distance-frames;
                const unsigned ahead = (firmwareNssn-head)&sequenceMask;
                ++holds->nssn[detached ? 0 : ahead && ahead < halfSpace ? 2 : 1];
            }
            lastTimeout = now;
            const unsigned last = (head+distance-1)&sequenceMask;
            advance(last,emit);
            advance((last+1)&sequenceMask,emit);
            ready(emit);
        }
    }

    // Discard only this sequence on a storage or metadata bound. Suppress its remaining fragments.
    template<class Free> void discard(unsigned sn, Free freeFrame) {
        if (((sn-head)&sequenceMask) >= halfSpace) return;
        if (auto *entry = find(sn))
            drain(*entry,[&](Frame frame,bool) { freeFrame(frame); },false);
        discarded[sn/64] |= uint64_t(1)<<(sn%64);
    }

    // Admit in subframe-index order. Allocate only after checking both retained-storage limits.
    template<class Sub, class Make, class Emit, class Free>
    Insert insert(unsigned sn,unsigned nssn,Sub sub,unsigned bytes,uint64_t now,
                  Make make,Emit emit,Free freeFrame,bool &first,unsigned otherMemory = 0) {
        const unsigned distance = (sn-head)&sequenceMask;
        const bool canAdvance = !sub.split || sub.last;
        clock = now;
        // The missing frame of a hole that a timeout passed arrived after all.
        if (holds && size && distance >= halfSpace && lastTimeout && now >= lastTimeout &&
            now-lastTimeout < secondNs && ((head-sn)&sequenceMask) <= slotsCount) ++holds->lateBelowHead;
        if (!size || distance >= halfSpace || (discarded[sn/64] & (uint64_t(1)<<(sn%64)))) {
            if (canAdvance) { advance(nssn,emit); ready(emit); }
            return Insert::Duplicate;
        }
        if (distance >= size && canAdvance) advance((sn-size+1)&sequenceMask,emit);
        auto *entry = find(sn);
        first = !entry;
        if (!entry) {
            auto &direct = slots[sn%slotsCount];
            if (!direct.first) entry = &direct;
            else for (auto &slot : slots) if (!slot.first) { entry = &slot; break; }
        }
        Insert failure = Insert::Accepted;
        Frame *position = entry ? &entry->first : nullptr;
        if (sub.index >= maxParts) failure = Insert::SubIndex;
        else if (!entry) failure = Insert::PerWindow;
        else {
            while (*position && (*position)->sub.index < sub.index) position = &(*position)->next;
            if (*position && (*position)->sub.index == sub.index) {
                if (canAdvance) { advance(nssn,emit); ready(emit); }
                return Insert::Duplicate;
            }
            if ((!first && sub.split != entry->first->sub.split) ||
                (sub.last && *position) || (entry->last && !*position)) failure = Insert::SubBounds;
            // Bound copied payload separately from allocation overhead for many small split descriptors.
            else if (heldBytes-releasedBytes+bytes > size*rxBufferBytes) failure = Insert::HeldBytes;
            else if (memory-releasedMemory+bytes+sizeof(**position) > size*slotBytes)
                failure = Insert::PerWindow;
            else if (otherMemory+memory+bytes+sizeof(**position) > globalLimit)
                failure = Insert::Global;
        }
        Frame frame{};
        if (failure == Insert::Accepted && !(frame = make())) failure = Insert::Alloc;
        if (failure != Insert::Accepted) {
            discard(sn,freeFrame);
            if (canAdvance) { advance(nssn,emit); ready(emit); }
            return failure;
        }
        frame->next = *position;
        *position = frame;
        heldBytes += bytes;
        memory += bytes+sizeof(*frame);
        if (memory-releasedMemory > peakHeldMemory) peakHeldMemory = memory-releasedMemory;
        if (first) { entry->sn = sn; entry->since = entry->healthSince = now; }
        entry->last |= canAdvance;
        if (canAdvance) { advance(nssn,emit); ready(emit); }
        return Insert::Accepted;
    }

    // Skip holes but preserve modular SN order and subframe order on replacement.
    template<class Emit> void flushOrdered(Emit emit) {
        while (heldBytes > releasedBytes) {
            Entry *next = nullptr;
            unsigned nearest = sequenceMask+1;
            for (auto &entry : slots) {
                const auto distance = (entry.sn-head)&sequenceMask;
                if (entry.first && distance < nearest) { nearest = distance; next = &entry; }
            }
            if (!next) break;
            head = (next->sn+1)&sequenceMask;
            drain(*next,emit);
        }
    }

    // BAID REMOVE releases all outstanding RX copies without delivery to the retired interface.
    template<class Free> void clear(Free freeFrame) {
        for (auto &entry : slots) drain(entry,[&](Frame frame,bool) { freeFrame(frame); },false);
        while (waiting) freeFrame(pop());
        memset(discarded,0,sizeof(discarded));
        head = size = 0;
        lastTimeout = 0;
    }
};

struct Activity {
    uint64_t token = 0, last = 0, since = 0, elapsed = 0, entered = 0, exited = 0;
    void close(uint64_t now) {
        if (since) {
            const auto end = now >= last && now-last >= 1000000000ULL ? last+1000000000ULL : now;
            if (end >= since) elapsed += end-since;
            ++exited;
        }
        since = last = token = 0;
    }
    void update(uint64_t now, uint64_t current, bool data) {
        if (since && now < last) return;
        if (since && (current != token || now-last >= 1000000000ULL))
            close(current == token ? last+1000000000ULL : now);
        if (data && current) {
            token = current;
            last = now;
            if (!since) { since = now; ++entered; }
        }
    }
    uint64_t duration(uint64_t now) const {
        return elapsed+(since && now >= since ? (now >= last && now-last >= 1000000000ULL ? last+1000000000ULL : now)-since : 0);
    }
};
}
