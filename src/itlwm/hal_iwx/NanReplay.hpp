// SPDX-License-Identifier: GPL-2.0
// Replay evidence for the two data routes that share TID 0 (stations 10 and 9). Holds the
// tests that say which descriptors a flush or a block acknowledgement covers, the
// classification of a transmit end, and the Counts that decide whether a frame that ended
// without acknowledgement is selected for a replay. Batch and Origin account for replays
// per route. Used by the transmit completion in ItlIwxArm.inc and by ItlIwxAwdlSession.inc.
#pragma once
#include "ItlIwxBzContracts.hpp"

namespace nan_replay {
using kgp_bz::NanTxAcked;
using kgp_bz::NanTxFailed;
using kgp_bz::NanTxUntried;
using kgp_bz::NanTxUnknown;

// Gen3 queue positions are 16 bits. Only the contiguous suffix consumed
// by this exact flush is eligible. A read pointer outside the live train
// or a zero movement proves nothing about transmission.
constexpr bool flushed(unsigned before, unsigned after, unsigned producer,
                       unsigned outstanding, unsigned position) {
    const unsigned span = uint16_t(after-before), left = uint16_t(after-position);
    return after==producer && span && span<=outstanding && left && left<=span;
}

// BA v7 has no per-SN bitmap here. Only an all-ACKed, single-queue
// prefix with an exact TFD advance identifies individual descriptors.
// Neither a partial count nor a BA starting SN identifies a hole.
struct BlockAck {
    unsigned station, queue, tid, next, sent, done;
    constexpr unsigned prefix(unsigned expected, unsigned qid, unsigned tail, unsigned live) const {
        return station==expected && queue==qid && !tid && sent==done && sent<=live &&
               (next==uint16_t(tail+sent) || next==((tail+sent)&4095)) ? sent : 0;
    }
};

struct Evidence {
    bool reclaimed = false, returned = false, acknowledged = false;
    constexpr unsigned classify(bool ack, bool answerOnly, bool retryLimit,
                                unsigned failures, bool fifoDrop) const {
        return ack ? NanTxAcked : answerOnly || reclaimed ? NanTxUnknown :
               retryLimit || failures ? NanTxFailed : fifoDrop && !acknowledged ? NanTxUntried : NanTxUnknown;
    }
};

struct Counts {
    uint64_t ends[kgp_bz::NanTxOutcomes]{};
    uint64_t returned = 0, delivered = 0, ambiguous = 0, passed = 0, failedBa = 0;
    uint64_t selected = 0, replays = 0, returnedReplays = 0, crossed = 0, duplicates = 0;
    uint64_t baWindows = 0, missed = 0;
    bool decide(unsigned outcome, Evidence e) {
        ++ends[outcome];
        if (outcome==NanTxAcked) return false;
        if (outcome==NanTxUnknown) {
            passed += e.reclaimed;
            if (e.acknowledged) { ++delivered; return false; }
            // A flush return does not say whether this frame aired.
            if (e.returned) ++returned;
            else ++ambiguous;
        }
        if (outcome==NanTxFailed && e.acknowledged) { ++failedBa; return false; }
        ++selected;
        return true;
    }
};

struct Record {
    uint64_t version = 2;
    Counts by[2]{};
    uint64_t otherRx = 0;
    void receive(unsigned station, uint64_t drops) {
        if (station==10 || station==9) by[station==9].duplicates += drops;
        else otherRx += drops;
    }
};
static_assert(sizeof(Record)==34*8,"replay snapshot");

// Origin is accounting only. Mixed bundles
// keep all their packet counts, including when a train changes station.
struct Origin {
    uint8_t station = 0;
    bool returned = false;
};
struct Batch {
    uint8_t packets[2]{}, returned[2]{};
    void add(Origin o) {
        if (!o.station) return;
        ++packets[o.station==9];
        returned[o.station==9] += o.returned;
    }
    void published(Record &log, bool x) const {
        for (unsigned i=0; i<2; ++i) {
            auto &c = log.by[i];
            c.replays += packets[i];
            c.returnedReplays += returned[i];
            if (i!=x) c.crossed += packets[i];
        }
    }
};
}
