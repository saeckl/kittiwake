// SPDX-License-Identifier: GPL-2.0
// Why none of our sync frames goes out: a record for the reader. Watch counts where sync
// frames stop, publish() lays the counts out as words. ItlIwx keeps one Watch; the sync path
// (ItlIwxArm.inc, AwdlPeerInput.hpp) and the plan worker (ItlIwxBz.inc) count into it and
// ItlIwxPrivateRx.inc exports it.
//
// On hardware the driver sent no sync frame for 140 s while it still heard its master and
// still sent data. The other counters that name a stopped sync frame count only outside
// the full plan shape, and the plan was full, so nothing said where the frames stopped.
// This record names it in any shape:
//   - the place in the publication gate where the last sync frame stopped,
//   - the reason the last window was refused before a frame was built,
//   - how the service passes ended since the last sync frame went out,
//   - what kept the plan worker from taking its step,
//   - every refused window by its reason, also those of the window check itself,
//   - every choice of the idle mode by the parts that were missing for a role.
// The last two are there because on hardware the host sent one sync frame in 85 s after
// its master went quiet, and the passes ended in the window check for a follower and in
// the idle mode.
// The running counts are cleared with every sync frame of ours. On hardware two gaps of
// 3 s came and went between two snapshots, so the record also keeps the counts of the
// longest gap since boot as they stood when it ended. A station scan stops our frames
// for ten seconds and more and would hide a shorter gap of a follower, so the longest gap
// with a pass as follower in it has a place of its own.
// It only observes. Nothing here decides whether a frame is sent.
//
// Troubleshooting with the reader's lines:
//   "no sync frame of ours for N s"       the silence is running now;
//   "stopped at the publication gate: X"  a frame was built and X refused it;
//   "no frame reached the gate"           look at the window refusal and the pass ends;
//   "the plan worker last stepped N s ago" the plan shape is frozen; the hold names why;
//   "windows refused by reason"           the reason with the highest count holds the frames;
//   "longest gap N s at T"                the same counts, for the longest silence since
//                                         boot. T is the time since boot at which a sync
//                                         frame ended it; match it to a capture by that;
//   "longest gap while following"         the same, for gaps in which the service ran as
//                                         follower at least once;
//   "idle chosen N times"                 we were neither root nor follower. A part listed
//                                         under following AND one under the root role must
//                                         both clear before a sync frame can go out.
#pragma once
#include <stdint.h>
#include <string.h>

namespace nan_silence {

// The checks of the publication gate a sync frame of ours can stop at, in their order.
enum class Gate : uint8_t {
    None, FrameSize, ArmEnded, Paused, ReceiveUnhealthy, NoReceiveSession, QueueOrToken,
    DeviceRing, Antennas, Memory, BodyArea, DescriptorNotReady,
    MifTemplate, SyncDisabled, TreeTransition, RootElection, NoSyncSource, NoDeviceClock,
    XSlotRunning, XPending, XChannelEntry, XNotProven,
    CoverageLease, ModeChanged, MasterLost, RootRefused, GrantChanged, NoGrant,
    LateAdmission, LateClock, PlanCannotBuild, PlanRoom, PlanSlot, PlanEntries, Count
};

// What keeps the plan worker from taking its step, first cause first.
enum class PlanHold : uint8_t {
    None, NanNotRunning, LinkNotUp, Generation, Fault, TimerRemoved, CommandUnderWay,
    Scan, FillChanging, ReceiveBusy, ReceiveClosing, ArmPreparing, XRunning, XPending,
    PeerTaskBusy, RouteQueueHolds, Count
};

// The parts the mode choice needs for a role. A set bit is a part that was missing when it
// chose idle. The first eight belong to following a master, the next four to being root.
enum class IdleTerm : uint8_t {
    NoTransmitTrial, NotFollowing, TransmitPaused, RetryLimited, NotArmed, DemandTrip,
    ReportWithdrawn, MasterBelowFamily,
    FamilyRootSilent, FamilyElectsOther, SyncSwitchedOff, ReportAnnounced,
    ArmPausedOrEnding, Count
};
constexpr unsigned idleBit(IdleTerm term) { return 1u << unsigned(term); }

// The sending mode and the plan's shape, as the driver numbers them.
struct Standing {
    uint8_t role = 0, shape = 0;
};

struct Watch {
    static constexpr unsigned ServiceExits = 16, WindowRefusals = 48, IdleTerms = 16;

    // Since boot.
    uint64_t gateStops[unsigned(Gate::Count)]{};
    uint64_t planHolds[unsigned(PlanHold::Count)]{};

    // Since the last sync frame of ours went to the device.
    struct Running {
        uint64_t gateStops = 0, windowRefusals = 0, passes = 0;
        uint64_t passEnds[ServiceExits]{};
        uint64_t windowRefusalsBy[WindowRefusals]{};
        uint64_t idleChoices = 0, idleTermsMissing[IdleTerms]{};
        uint64_t gateStopsBy[unsigned(Gate::Count)]{};
        uint64_t planHoldsBy[unsigned(PlanHold::Count)]{};
        uint64_t passesAsFollower = 0;
    } running;

    // The longest time between two sync frames of ours since boot, with what was counted in it.
    struct LongestGap {
        uint64_t lengthNs = 0, endedNs = 0;
        Standing before, after;
        Running counts;
        // Takes the gap that just ended if it is longer than the one kept.
        void offer(uint64_t gapNs, uint64_t endNs, Standing was, Standing now, const Running &counted) {
            if (gapNs <= lengthNs) return;
            lengthNs = gapNs;
            endedNs = endNs;
            before = was;
            after = now;
            counts = counted;
        }
    } longest, longestFollowing;
    Standing atLastFrame;

    uint64_t handedNs = 0;
    uint64_t gateStopNs = 0, windowRefusalNs = 0;
    uint64_t planStepUs = 0, planHoldUs = 0;
    Gate lastGate = Gate::None;
    PlanHold lastPlanHold = PlanHold::None;
    uint8_t lastWindowRefusal = 0;
    uint16_t lastIdleTerms = 0;

    // A sync frame of ours went to the device, sent in this role and plan shape.
    void handed(uint64_t ns, Standing now = {}) {
        if (handedNs) {
            longest.offer(ns - handedNs,ns,atLastFrame,now,running);
            if (running.passesAsFollower) longestFollowing.offer(ns - handedNs,ns,atLastFrame,now,running);
        }
        handedNs = ns;
        atLastFrame = now;
        // Cleared in place: the counts are too large to build anew on the kernel stack.
        memset(&running,0,sizeof(running));
    }
    constexpr void stoppedAtGate(Gate gate, uint64_t ns) {
        const unsigned listed = unsigned(gate) < unsigned(Gate::Count) ? unsigned(gate) : 0;
        ++gateStops[listed];
        ++running.gateStopsBy[listed];
        ++running.gateStops;
        lastGate = gate;
        gateStopNs = ns;
    }
    constexpr void windowRefused(unsigned reason, uint64_t ns) {
        ++running.windowRefusals;
        lastWindowRefusal = uint8_t(reason < WindowRefusals ? reason : WindowRefusals-1);
        ++running.windowRefusalsBy[lastWindowRefusal];
        windowRefusalNs = ns;
    }
    constexpr void passEnded(unsigned exit, bool asFollower = false) {
        ++running.passes;
        if (asFollower) ++running.passesAsFollower;
        ++running.passEnds[exit < ServiceExits ? exit : ServiceExits-1];
    }
    // `missingTerms` holds one idleBit() for each part that kept us out of a role.
    constexpr void idleChosen(unsigned missingTerms) {
        ++running.idleChoices;
        lastIdleTerms = uint16_t(missingTerms);
        for (unsigned term = 0; term < IdleTerms; ++term)
            if (missingTerms >> term & 1) ++running.idleTermsMissing[term];
    }
    constexpr void planStepped(uint64_t us) { planStepUs = us; }
    constexpr void planHeld(PlanHold hold, uint64_t us) {
        const unsigned listed = unsigned(hold) < unsigned(PlanHold::Count) ? unsigned(hold) : 0;
        ++planHolds[listed];
        ++running.planHoldsBy[listed];
        lastPlanHold = hold;
        planHoldUs = us;
    }
};

// What the plan thinks of X and of its map command, read at the time of the snapshot.
struct PlanView {
    bool xOpen = false, xRunning = false, xPending = false, mapCommandOpen = false;
    uint64_t mapCommandSinceUs = 0;
};

// The words the reader gets, in one fixed order.
constexpr unsigned HeadWords = 16;
constexpr unsigned LongestHeadWords = 8;
constexpr unsigned LongestWords = LongestHeadWords + Watch::ServiceExits + unsigned(Gate::Count) +
    unsigned(PlanHold::Count) + Watch::WindowRefusals + Watch::IdleTerms;
constexpr unsigned Words = HeadWords + Watch::ServiceExits + unsigned(Gate::Count) + unsigned(PlanHold::Count) +
    Watch::WindowRefusals + Watch::IdleTerms + 2*LongestWords;

// One kept gap, its tables in the same order as the running ones. Returns the next free word.
inline unsigned publishGap(const Watch::LongestGap &gap, uint64_t *out, unsigned at) {
    out[at++] = gap.lengthNs;
    out[at++] = gap.endedNs;
    out[at++] = gap.before.role | gap.before.shape << 8 | gap.after.role << 16 | gap.after.shape << 24;
    out[at++] = gap.counts.gateStops;
    out[at++] = gap.counts.windowRefusals;
    out[at++] = gap.counts.passes;
    out[at++] = gap.counts.idleChoices;
    out[at++] = gap.counts.passesAsFollower;
    for (auto ends : gap.counts.passEnds) out[at++] = ends;
    for (auto stops : gap.counts.gateStopsBy) out[at++] = stops;
    for (auto holds : gap.counts.planHoldsBy) out[at++] = holds;
    for (auto refusals : gap.counts.windowRefusalsBy) out[at++] = refusals;
    for (auto missing : gap.counts.idleTermsMissing) out[at++] = missing;
    return at;
}

inline void publish(const Watch &w, const PlanView &plan, uint64_t nowNs, uint64_t out[Words]) {
    unsigned at = 0;
    out[at++] = nowNs;
    out[at++] = w.handedNs;
    out[at++] = w.gateStopNs;
    out[at++] = unsigned(w.lastGate);
    out[at++] = w.running.gateStops;
    out[at++] = w.windowRefusalNs;
    out[at++] = w.lastWindowRefusal;
    out[at++] = w.running.windowRefusals;
    out[at++] = w.running.passes;
    out[at++] = w.planStepUs;
    out[at++] = w.planHoldUs;
    out[at++] = unsigned(w.lastPlanHold);
    out[at++] = unsigned(plan.xOpen) | unsigned(plan.xRunning) << 1 | unsigned(plan.xPending) << 2;
    out[at++] = plan.mapCommandOpen;
    out[at++] = plan.mapCommandSinceUs;
    out[at++] = uint64_t(w.lastIdleTerms) << 32 | (w.running.idleChoices & 0xffffffffu);
    for (auto ends : w.running.passEnds) out[at++] = ends;
    for (auto stops : w.gateStops) out[at++] = stops;
    for (auto holds : w.planHolds) out[at++] = holds;
    for (auto refusals : w.running.windowRefusalsBy) out[at++] = refusals;
    for (auto missing : w.running.idleTermsMissing) out[at++] = missing;

    // The longest gap of all, then the longest while following.
    at = publishGap(w.longest,out,at);
    publishGap(w.longestFollowing,out,at);
}

} // namespace nan_silence
