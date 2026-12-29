// SPDX-License-Identifier: GPL-2.0
// Find a master again after the lock on it is lost, within a grace of three seconds, and
// keep the outcomes of one arm without any address.
// Holds BootstrapReason, why a pulse did not lead to an opening; RootBeacons, which scores
// the entries of the root's plan in which a frame was due and none was heard, three in a
// row meaning the root is lost; and Relock, the state and counters of the search: its
// start, the grace deadline, flaps and the candidate root.
// Included by AwdlCoverage.hpp and AwdlPeerInput.hpp.
#pragma once
#include "AwdlRootClock.hpp"
#include "AwdlShadow.hpp"


namespace awdl_session {
constexpr unsigned relockGraceMs = AWDL_RELOCK_GRACE_MS;
static_assert(relockGraceMs == 3000, "operator grace");
// One sample per pulse. The two ranges reuse the production planner and
// opening gate enums so the reader can identify the exact failing predicate.
enum BootstrapReason : unsigned {
    OpeningAttempt, Preparing, Busy, Paused, Withdrawal, Announced, PeerTrip,
    ReportTrip, LocalRoot, Acquiring, NoProfile, NoCommonSlot, WaitingPlan,
    WaitingSession, WaitingOpening, ShadowBlock, ReportGate = ShadowBlock + awdl_shadow::Blockers,
    RetryLimit = ReportGate + unsigned(awdl_shadow::ReportGate::Count), BootstrapReasons
};

// Score completed root-plan entries on the current direct timeline.
// A sequence entry spans four AWs. Repeated ticks or MIFs in one entry count once.
struct RootBeacons {
    uint64_t edgeNs = 0, lastNs = 0;
    uint32_t expected = 0, neutral = 0, streak = 0, maximum = 0;
    uint16_t nextAw = 0, mask = 0;
    bool heard = false;
    static constexpr uint64_t slotNs = 64ULL*1024*1000;
    void detach() { edgeNs = lastNs = streak = 0; }
    void advance(uint64_t now) {
        // Beyond G the silence verdict is already final. Bound work after a stall.
        for (unsigned i=0; edgeNs && now>=edgeNs && i<=relockGraceMs*1000000ULL/slotNs; ++i) {
            if (!heard) {
                if (mask & (1u << ((uint16_t(nextAw-4)/4)%16))) {
                    ++expected;
                    if (++streak > maximum) maximum = streak;
                } else ++neutral;
            }
            heard = false;
            nextAw += 4;
            edgeNs += slotNs;
            if (streak >= 3) break;
        }
    }
    bool lost(uint64_t now) const {
        return streak >= 3 || (lastNs && now >= lastNs + relockGraceMs*1000000ULL);
    }
    void start(const awdl_prediction::Prediction &p, uint64_t now) {
        direct(p);
        if (now >= edgeNs) {
            const auto past = 1+(now-edgeNs)/slotNs;
            nextAw += uint16_t(4*past);
            edgeNs += past*slotNs;
            // The announcement did not cover the beginning of this entry.
            heard = true;
        }
    }
    void direct(const awdl_prediction::Prediction &p) {
        const auto &last = p.last;
        lastNs = p.observedNs;
        edgeNs = lastNs + uint64_t(last.until)*1000;
        nextAw = last.target;
        const bool plan = last.channelsKnown && last.entries == 16 && last.step == 3 &&
            last.period == 16 && last.presence == 4;
        mask = plan ? uint16_t(last.channelMask) : 0;
        heard = true;
        streak = 0;
    }
};

struct Relock {
    uint64_t since = 0, successNs = 0, flapNs[3]{}, lifetime = 0, epoch = 0;
    uint32_t entered = 0, succeeded = 0, expired = 0, rootChanged = 0, awReset = 0;
    uint32_t flaps = 0, lastMs = 0, retiredLock = 0;
    // Measure only the direct anchors on the current acquisition.
    uint64_t firstDirectNs = 0, reacquireNs = 0;
    // GP2 of the first accepted direct frame that contributed to this lock.
    uint32_t firstGp2 = 0, directLock = 0;
    uint32_t returnedRoot = 0, revision = 0;
    uint8_t declarer[6]{};
    uint8_t candidate[6]{}; // Private comparison only. Never serialized.
    void observeRoot(const uint8_t *root) {
        if (!memcmp(candidate,root,sizeof(candidate))) return;
        ++rootChanged;
        firstDirectNs = 0;
        memcpy(candidate,root,sizeof(candidate));
    }
    // Fence an unannounced producer without starting the grace clock.
    awdl_tx::Mode serving = awdl_tx::Mode::Idle;
    uint32_t bootstrapLock = 0, skippedUnannounced = 0;
    bool skipPending = false, fresh151 = false, flapLimit = false, heldReport = false;
    awdl_tx::ModeCause cause = awdl_tx::ModeCause::LostFollowing;
    // Keep the G-from-last-direct deadline while the root is silent.
    // A timely direct candidate can use the remaining G-from-lock-loss period.
    uint64_t silenceNs = 0;
    uint64_t holdStart(uint64_t pause) const {
        const auto loss = silenceNs ? silenceNs : since;
        return loss && loss < pause ? loss : pause;
    }
    bool due(uint64_t now) const {
        return since && now-holdStart(since) >= relockGraceMs*1000000ULL;
    }
    void start(uint64_t now) {
        since = now;
        silenceNs = 0;
        directLock = 0;
        firstDirectNs = 0;
        memset(declarer,0,sizeof(declarer));
        ++revision;
        ++entered;
        if (successNs && now-successNs <= 5000000000ULL) {
            flapNs[flaps++ % 3] = now;
            flapLimit = flaps >= 3 && now-flapNs[flaps % 3] <= 30000000000ULL;
        }
    }
    void finish(uint64_t now, bool success) {
        if (!since) return;
        lastMs = uint32_t((now-since)/1000000);
        since = silenceNs = 0;
        if (success) { ++succeeded; successNs = now; }
    }
};
}
