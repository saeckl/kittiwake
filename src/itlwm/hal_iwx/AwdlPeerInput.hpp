// SPDX-License-Identifier: GPL-2.0
// The shared AWDL peer state of one device, awdl_peer::Input, and the small types around it.
// It holds the received action frames queued for the family's native parser, the air
// election and the root role, the window reports to the family, the family's templates and
// requests, the re-arm budget and the breakers that end an arm. The HAL (ItlIwx) holds one
// Input and reaches it under its peer lock (withPeer); the AirportItlwm controller uses the
// same object for the family's requests on the AWDL interface.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlReport.hpp"
#include "AwdlMif.hpp"
#include "AwdlRelock.hpp"
#include "AwdlDataInput.hpp"
#include "AwdlRxBa.hpp" // Transfer activity belongs to the confirmed peer context.
#include "AwdlAirElection.hpp"
#include "NanContinuity.hpp"
#include "NanSilence.hpp"
#include "AwdlWindowReject.hpp"
#include "AwdlRx.hpp"
#include "AwdlDataTx.hpp"
#include "AwdlTemplateCensus.hpp"
#include "AwdlRootPsf.hpp"
#include "AwdlTxOwner.hpp"
#include "AwdlCapability.hpp"
#include "AwdlRealTimePeer.hpp"
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace awdl_peer {
// On hardware the smallest missed first-check bin begins at 256 us.
constexpr uint64_t retryStepNs = 256000;
constexpr uint64_t maxSpinNs = 200000;
inline bool nearOpening(uint64_t entry, uint64_t edge) {
    return entry < edge && edge - entry <= maxSpinNs;
}
template<class Hal> void armOpening(Hal &hal, uint64_t edge, uint64_t deadline) {
    if (hal.openingTimer && hal.armOpeningAt(deadline)) {
        hal.openingEdgeNs = edge;
        hal.openingDeadlineNs = deadline;
    } else {
        hal.withPeer([](auto &p) { awdl_prediction::increment(p.report.evidence.wake.armErrors); });
    }
}
template<class Hal> void scheduleOpening(Hal &hal, uint64_t now, uint64_t edge, bool followerOpening = true) {
    uint64_t leadNs = 0;
    hal.withPeer([&](auto &p) {
        leadNs = p.report.evidence.wake.leadNs();
        if (followerOpening) p.shadow.reportGates.openingScheduled = true;
    });
    const auto lead = edge > leadNs ? edge - leadNs : 0;
    armOpening(hal, edge, lead > now ? lead : now);
}
// A late callback still has to pass the live dispatch and return bounds.
inline uint64_t openingRetry(uint64_t now, uint64_t edge, uint64_t requested) {
    const auto limit = edge + uint64_t(awdl_report::openingBudgetUs)*1000;
    if (now >= limit || requested > limit) return 0;
    return requested > now + retryStepNs ? now + retryStepNs : requested;
}
// RTC-independent uptime deadlines. Shared requests can only program peerTimer.
template<class Hal> void wakePeer(Hal &hal, uint64_t nowNs, unsigned delayUs) {
    if (!hal.peerTimer) return;
    const uint64_t deadline = nowNs + uint64_t(delayUs)*1000;
    if (hal.peerWakeNs && hal.peerWakeNs <= deadline) return;
    if (hal.peerTimer->setTimeoutUS(delayUs) == 0) {
        hal.peerWakeNs = deadline;
        if (hal.openingDeadlineNs) hal.withPeer([&](auto &p) {
            p.report.evidence.wake.sharedArm.sample(int64_t(deadline) - int64_t(hal.openingEdgeNs));
        });
    }
}
constexpr unsigned capacity = 16, drainBudget = 4, scanLimit = 4;
// Data frames handed to the interface in one pass, still bounded by the slice. Four a pass
// left frames waiting behind the 64-entry queue until their session was two renewals old.
constexpr unsigned dataDrainBudget = 16;
// On hardware the busiest checkpoint interval saw 214 attempts per minute.
constexpr unsigned txLimit = 512;
constexpr uint64_t windowNs = 60000000000ULL, callLimitNs = 50000000, sliceNs = 2000000;
// Include the menu refresh in its burst and bound recoverable storms.
constexpr uint64_t scanGapNs = 10000000000ULL, scanSpanNs = 15000000000ULL;
constexpr unsigned scanTripLimit = 3;
enum ScanPause { NoPause, WaitQuiet, WaitRoot, BootLatched };
enum Reason { Armed, ScanRate, StationChange, DfsOrRoamRequest, CalleeTime, TxPressure, Reasons };
enum Output { Vif, Push, Pull, Kick, Raw, Typed, BpfRaw, BpfRadio, BpfOther,
              Immediate, Automatic, Secondary, Mode, Template, BeaconOffload,
              Advertisers, RangingStart, RangingAuthenticate, SoftApCsa, Outputs };
constexpr int requests[] = {2,4,10,12,116,117,118,122,125,126,129,130,132,134,135,
    136,143,149,151,155,164,167,189,205,208,213,216,225,229,241,242,243,262,263,342,344,349,360};
constexpr unsigned requestBins = sizeof(requests)/sizeof(*requests) + 1;

struct Metadata {
    uint8_t sender[6], reserved[6];
    uint32_t version, channel, band, unused[4], rate;
    int32_t rssi;
    uint32_t gp2, tail[5];
};
static_assert(sizeof(Metadata) == 72 && offsetof(Metadata, rssi) == 44 &&
              offsetof(Metadata, gp2) == 48, "matched Tahoe action header");
struct Frame {
    Metadata meta;
    uint64_t generation;
    unsigned length;
    // Offset of the held TLV 24 root, for the final native-entry check.
    unsigned treeOffset;
    bool ambiguousTree, wasHeld;
    uint64_t receivedNs;
    uint8_t body[2304];
};

inline void count(uint32_t &value, unsigned add = 1) {
    value += add > UINT32_MAX - value ? UINT32_MAX - value : add;
}

template<unsigned Limit> struct Window {
    uint64_t times[Limit] = {};
    unsigned used = 0, next = 0;
    bool exceeds(uint64_t now) {
        const bool over = used == Limit && now - times[next] < windowNs;
        times[next] = now;
        next = (next + 1) % Limit;
        if (used < Limit) ++used;
        return over;
    }
};

// Samples taken at native entry on the pinned Tahoe family.
struct GateSample {
    uint32_t state;
    uint8_t flags;
};

struct GateEvidence {
    uint32_t open = 0, closed = 0, enableObserved = 0;
    GateSample last = {}, before = {}, after = {};
    uint64_t firstChangeCall = 0;

    void record(GateSample sample) {
        const uint64_t previousCalls = uint64_t(open) + closed;
        if (previousCalls && !firstChangeCall &&
            (last.state != sample.state || last.flags != sample.flags)) {
            before = last;
            after = sample;
            firstChangeCall = previousCalls + 1;
        }
        if (sample.flags & 2) count(enableObserved);
        last = sample;
        count(sample.state && (sample.flags & 2) ? open : closed);
    }
};

struct Evidence {
    GateEvidence gate;
    uint32_t tlv[33] = {}, trips[Reasons] = {}, tx[Outputs] = {};
    uint32_t ioctl[4][requestBins] = {}; // GET ok/error, SET ok/error
    uint32_t mif = 0, psf = 0, full = 0, epochEnd = 0, noManager = 0, metadata = 0;
    // Frames not handed to the family at the last step, by the first term that failed.
    enum Refused { RefusedChannel, RefusedNotLive, RefusedNotArmed, RefusedGeneration, RefusedKinds };
    uint32_t refused[RefusedKinds] = {};
    uint32_t allocation = 0, unicast = 0, steering = 0, disabled = 0;
    uint32_t high = 0, yes = 0, no = 0, scans = 0, scanBursts = 0;
    // Oldest to newest, with no synthetic gap for the first request.
    uint64_t scanGapsNs[16] = {};
    unsigned scanGapCount = 0;
    uint64_t maxCallNs = 0;
};

// The adapter serializes these short operations. Neither owner calls the family
// or allocates an mbuf with the lock held.
// One boot budget shared by both station-only latches.
enum class RearmRefusal : uint32_t {
    None, Fenced, NotRun, WrongPrimary, Country, Profile, ScanOrRoam,
    Stability, Spacing, Budget, Withdrawal, OtherTrip
};
// Read at registry publication under the VIF gate, independent of re-arm.
struct FamilySnapshot {
    bool valid = false;
    uint32_t flags = 0, sync = 0, selfMaster = 0, hops = 0;
    static FamilySnapshot read(const uint8_t *manager) {
        if (!manager) return {};
        return {true, manager[0x8528], awdl_prediction::u32(manager+0xcd4),
                manager[0x293c], awdl_prediction::u32(manager+0x280b)};
    }
};
// Sampled on the validated current VIF. Times use the same uptime clock as the family.
struct Redraw {
    uint32_t self = 0, overrideMetric = 0, enabled = 0, schedule = 0, thresholdMs = 0, capable = 0;
    uint64_t elapsedMs = 0, sampleNs = 0, firstChangeNs = 0;
    bool valid = false, haveBaseline = false;
    uint32_t baseline = 0;
    void sample(const uint8_t *manager, uint64_t now, uint64_t elapsed, bool rearmed) {
        if (rearmed) { firstChangeNs = 0; haveBaseline = false; }
        sampleNs = now;
        valid = manager != nullptr;
        if (!valid) return;
        self = awdl_prediction::u32(manager + 0x2813);
        overrideMetric = manager[0x28eb];
        enabled = (manager[0x8528] >> 1) & 1;
        schedule = awdl_prediction::u32(manager + 0x6f2c);
        thresholdMs = awdl_prediction::u32(manager + 0x848c);
        capable = manager[0x85f9];
        elapsedMs = elapsed;
        if (!haveBaseline) { baseline = self; haveBaseline = true; }
        else if (!firstChangeNs && self != baseline) firstChangeNs = now;
    }
};
struct Rearm {
    // A refilling token bucket, not a budget per boot.
    // It holds 6 recoveries and earns one back every 60 s. It is never persisted
    // across attachment. The in-arm rate limit (3 per 60 s, retryLimited) still applies.
    static constexpr unsigned capacity = 6;
    static constexpr uint64_t refillNs = 60000000000ULL;
    uint32_t tokens = capacity;
    uint64_t refilledNs = 0; // Start of the current refill period; only meaningful below capacity.
    // `used` counts recoveries over the attachment. It is a diagnostic and a change
    // witness only; it never limits anything.
    uint32_t used = 0, rx = 0, reports = 0, lastReason = 0;
    uint32_t templatesKept = 0; // Lifetime-qualified SET 151 retained at re-arm.
    uint64_t lastNs = 0, stableSince = 0, stableMs = 0, profile = 0;
    bool tracking = false, timing = false;
    bool stationAfterFamilyTrip = false; // TX pressure alone cannot release a local election.
    RearmRefusal refused = RearmRefusal::None;
    // Tokens available at `now`, without changing state. The result is never negative.
    unsigned left(uint64_t now) const {
        if (tokens >= capacity || !refilledNs || now < refilledNs) return tokens < capacity ? tokens : capacity;
        const uint64_t earned = (now-refilledNs)/refillNs;
        return earned >= capacity-tokens ? capacity : unsigned(tokens+earned);
    }
    void refill(uint64_t now) {
        const auto before = tokens;
        tokens = left(now);
        if (tokens >= capacity) refilledNs = now;
        else if (tokens != before) refilledNs += uint64_t(tokens-before)*refillNs;
    }
    bool available(uint64_t now) {
        refill(now);
        return tokens != 0;
    }
    // Station recovery and an armed successor share one budget and clock.
    RearmRefusal admission(RearmRefusal station, uint64_t currentProfile, uint64_t now, bool withdrawing) {
        if (station != RearmRefusal::None) { interrupt(station); return station; }
        if (!timing || currentProfile != profile) {
            stableSince = now;
            profile = currentProfile;
            timing = true;
        }
        stableMs = (now-stableSince)/1000000;
        if (!available(now)) return RearmRefusal::Budget;
        if (withdrawing) return RearmRefusal::Withdrawal;
        if (stableMs < 5000) return RearmRefusal::Stability;
        if (used && now-lastNs < 10000000000ULL) return RearmRefusal::Spacing;
        return RearmRefusal::None;
    }
    void commit(uint64_t now) {
        // Spend one token if one is left. A completion without a token (an
        // in-arm recovery admitted by its own rate limit) never drives the count negative.
        refill(now);
        if (tokens) {
            if (tokens == capacity) refilledNs = now;
            --tokens;
        }
        ++used;
        lastNs = now;
        stationAfterFamilyTrip = tracking = false;
    }
    void interrupt(RearmRefusal why) {
        timing = false;
        stableMs = 0;
        if (tracking) refused = why;
    }
};

struct Input {
    // Borrowed frames never escape the owning peer lock.
    // Current-tree evidence from validated action frames only.
    awdl_data::PeerTable dataPeers;
    awdl_data::Output dataOutput;
    awdl_air::Election air;
    // The root role. Apple's family elects the Mac itself when our self metric is above every
    // root it hears. The family then posts no follower state for us to confirm, so the driver
    // must not follow a lower root and must not treat the family's silence as a fault.
    //
    // Two facts are kept apart:
    //  - familyElectsSelf(): the family's current sync template names us as root. It is read
    //    from that template every time it is needed. The template counts as current only for
    //    the generation and sync epoch it was accepted in, so it cannot outlive either.
    //  - familyRoot.transmitting: we also send as root. This additionally needs the family's
    //    sync to be enabled, some family activity within familyQuietLimitNs, and no heard
    //    device that could be our sync master and whose root outranks us.
    //    refreshRootRole() recomputes it on every service pass.
    struct FamilyRootRole {
        enum Exit { NotNamedRoot, FamilyQuiet, HigherRootHeard, ArmEnded, ServiceRetired,
                    FamilySyncOff, TemplateNotCurrent, Newer151Dropped, ScanHold, TxPaused, NoServiceOffer,
                    NoMasterIndication, ExitCauses };
        enum Frame { SyncFrame, MasterIndication, UnicastData, GroupData, FrameKinds };
        bool transmitting = false;
        uint8_t local[6]{};             // Our AWDL address, set when the arm goes live.
        uint32_t selfMetric = 0;
        uint64_t sinceNs = 0;
        uint64_t familyActivityNs = 0;  // Latest sign of a running family: see noteFamilyActivity().
        // The latest sign of each kind, and the seconds of root TX by the strongest kind
        // that was fresh in that second: a family request or template, a peer frame handed
        // to a family in a sync state, or output of the network stack alone.
        enum Sign { RequestSign, FrameSign, StackSign, Signs };
        uint64_t signNs[Signs]{}, heldBy[Signs]{};
        uint64_t entries = 0, exits[ExitCauses]{};
        uint64_t txFrames[FrameKinds]{}; // Frames published while transmitting as root.
        uint64_t followingBlocked = 0;  // Service pulses that refused to follow a lower root.
        uint64_t silentAvoided = 0;     // Reports withdrawn instead of a FamilySilent trip.
        uint64_t besideRecovery = 0;    // Service passes as root with a follower's report recovery open.
        uint64_t durationMs[5]{};       // Completed role spans: <1 s, <10 s, <60 s, <600 s, longer.
        uint64_t weakVetoes = 0;        // Times only devices below the RSSI floor outranked us. Not acted on.
        uint64_t framesRefused = 0;     // Root sync frames dropped at the doorbell: election entry not ours.
        uint64_t mastersReleased = 0;   // Lower sync masters dropped on entering the role.
        uint64_t noSlotVetoes = 0;      // Times only devices with no 44 slot outranked us. Not acted on.
        uint64_t fewSlotsReleased = 0;  // Sync masters let go for naming 44 in too few slots.
        uint64_t unprovenVetoes = 0;    // Times only devices without the votes of an acquisition outranked us. Not acted on.
        uint64_t vetoesUnfollowed = 0;  // Role spans that began after a higher root ended the last one and was not followed.
        uint64_t buildsWithoutTemplate = 0; // Root builds that found no family template to build from.
        // Master indications whose top-master counter was set to the family's self counter.
        uint64_t mifCounterProjected = 0;
        // loneStart(): frames built with the lone entry; slots that took the frame; slots that did not.
        uint64_t loneStarts[3]{};
        // For those frames, whom the family's entry named: the real-time peer as
        // root, as master only, or another device. Counts only, no address leaves the driver.
        uint64_t loneNamed[3]{};
        // A root advances its own counter: a measured root did so about every 3 s, and a
        // follower left us when ours stood still. From the first root frame of an arm the
        // counter starts at the family's self counter and rises by one per period of 48
        // EAWs. A real root never steps back, so it keeps running across a role exit and
        // re-entry inside the arm, such as a scan hold. It exists only in the frames we
        // send: nothing is written back to the family. The arm end and a retired service
        // drop it, and the next arm starts from the family's value again.
        struct Counter {
            bool running = false;
            uint32_t value = 0;         // Compared and advanced modulo 2^32, like the field.
            uint64_t anchorUs = 0, steps = 0;
            uint64_t advances = 0, familyAdopted = 0;
        } counter;
        // Host time between two consecutive root sync frames of either kind, within one
        // role span: below 250 ms, 500 ms, 1 s, 1.5 s, and longer. A follower gives up its
        // sync master after about 1.5 s without its frames.
        uint64_t syncGapMs[5]{}, syncGapMaxMs = 0, lastSyncFrameNs = 0;
        void noteSyncFrame(uint64_t now) {
            if (lastSyncFrameNs && now >= lastSyncFrameNs) {
                const auto ms = (now-lastSyncFrameNs)/1000000;
                ++syncGapMs[ms < 250 ? 0 : ms < 500 ? 1 : ms < 1000 ? 2 : ms < 1500 ? 3 : 4];
                if (ms > syncGapMaxMs) syncGapMaxMs = ms;
            }
            lastSyncFrameNs = now;
        }
        bool weakVetoSeen = false, noSlotVetoSeen = false, unprovenVetoSeen = false;
        // A higher root ended the last role span. If the role begins again with nothing
        // followed, the next such root needs the votes of an acquisition.
        bool endedByHigherRoot = false, vetoNeedsVotes = false;
        // The family set a sync template that we did not store. Until the next stored one,
        // the template we hold does not speak for the family. Only a stored template clears
        // this mark: it survives the end of the arm, a retired service and a new arm. The
        // role therefore stays off after a drop until the family sets its next template.
        bool newer151Dropped = false;
        // Times the stored template named us but was not current only because the arm
        // start had retired its generation.
        uint64_t generationDeferred = 0, deferredGeneration = 0;
        // A root that has no master-indication template cannot advertise its services, so
        // nobody can discover it. If the family supplies none within the deadline, the role
        // yields for a bounded time. The yield ends by itself, at once when a master
        // indication is accepted or a new sync template is stored, and otherwise at its time.
        //  - A family that has already supplied a current master indication for this
        //    election is expected to supply the next one. Such a yield is silent: no lower
        //    root is followed, so no report is opened that the next indication would close.
        //  - Otherwise the Mac may follow another root like any follower, which gives the
        //    family a report to answer. A report opened this way is withdrawn when the
        //    yield ends with the family still electing the Mac: at most one per yield.
        uint64_t advertiseWaitNs = 0;   // Since when we transmit as root without a master indication.
        uint64_t advertiseSerial = 0;   // The master-indication serial at the last role pass.
        uint64_t yieldUntilNs = 0;
        uint64_t yields = 0;
        uint64_t silentYields = 0;      // Yields that followed nobody.
        uint64_t deadlinesKept = 0;     // Advertise deadlines passed with the role and its sync frames kept.
        uint64_t yieldReportsWithdrawn = 0; // Reports opened in a yield and withdrawn at its end.
        uint64_t yieldEnds[3]{};        // By master indication, by time, by a family change.
        bool yielding = false;
        bool yieldFollows = false;      // This yield may follow a lower root.
        bool indicationSupplied = false; // A current master indication was held for this election.
        bool yieldOpenedReport = false; // A report was opened while this yield followed a root.
        // The pending withdrawal was made for the role, so it spends no rearm budget.
        bool withdrawalExempt = false;
        uint64_t totalExits() const {
            uint64_t sum = 0;
            for (auto n : exits) sum += n;
            return sum;
        }
    } familyRoot;
    // A safety net only: with no family template or schedule request for this long, root TX
    // stops. Age alone is otherwise not staleness.
    static constexpr uint64_t familyQuietLimitNs = 30000000000ULL;
    // How long the role may transmit without a master indication, and how long it then yields.
    // As root the family sets a master indication only every 7 to 9 s, and the first one of
    // an arm was measured 8 s after the arm start. The deadline must exceed the longest such
    // gap with a margin for one service pass and scheduling jitter, or an ordinary gap would
    // end the role. 12 s is the longest measured gap plus a third. It stays well below the
    // family quiet limit, so a family that never supplies one is still noticed first here.
    static constexpr uint64_t rootAdvertiseDeadlineNs = 12000000000ULL;
    static constexpr uint64_t rootYieldNs = 30000000000ULL;

    // The family's sync template is tied to the generation it was stored in. Starting an
    // arm retires that generation although the family has said nothing new. When the
    // template named us before the arm start and nothing was stored since, in the same sync
    // epoch, it stays the root template for the generation of the new arm.
    struct RootTemplateCarry {
        uint64_t storedGeneration = 0, armGeneration = 0, epoch = 0;
        unsigned size = 0;
        bool noted = false, valid = false;
    } rootCarry;
    // The stored template names `local` as root, whatever generation it belongs to.
    bool storedTemplateNames(const uint8_t *local) const {
        if (!templates.summary[0].lastValid || !supplementSize || !awdl_air::individual(local)) return false;
        const auto *election = mi.election151({supplement,supplementSize,{generation,syncEpoch,txRevision}});
        return election && awdl_air::same(election,local);
    }
    // Called before the arm start retires the generation. The generation is our own count
    // of receive lifetimes: a station scan or an earlier arm retires it without the family
    // saying anything. The stored template is the family's latest statement as long as it
    // was stored in the current sync epoch and no newer one was dropped, whichever of our
    // generations it was stored in.
    void noteRootTemplateBeforeArm(const uint8_t *local) {
        rootCarry = {};
        const bool latestOfEpoch = templates.summary[0].lastValid && templateEpoch && templateEpoch == syncEpoch;
        if (familyRoot.newer151Dropped || !latestOfEpoch || !storedTemplateNames(local)) return;
        rootCarry.noted = true;
        rootCarry.storedGeneration = templateGeneration;
        rootCarry.epoch = syncEpoch;
        rootCarry.size = supplementSize;
    }
    // Called when the arm goes live: adopt the noted template for this arm's generation.
    void adoptRootTemplateForArm() {
        rootCarry.valid = rootCarry.noted && templateGeneration == rootCarry.storedGeneration &&
            syncEpoch == rootCarry.epoch && supplementSize == rootCarry.size;
        rootCarry.armGeneration = rootCarry.valid ? generation : 0;
    }
    // The template the root role reads: the current one, or the one carried into this arm.
    awdl_tx::Template151 rootCandidate151() const {
        auto t = current151();
        if (t.size) return t;
        const bool carried = rootCarry.valid && generation == rootCarry.armGeneration &&
            templateGeneration == rootCarry.storedGeneration && templateEpoch && templateEpoch == syncEpoch &&
            syncEpoch == rootCarry.epoch && supplementSize == rootCarry.size && templates.summary[0].lastValid
            && (!relock.since || relock.fresh151)
            ;
        if (carried) t.size = supplementSize;
        return t;
    }
    // The election entry of the family's sync template when it names us as root.
    const uint8_t *selfElection() const {
        const auto *election = mi.election151(rootCandidate151());
        return txTrial && !familyRoot.newer151Dropped && election && awdl_air::individual(familyRoot.local) &&
            awdl_air::same(election,familyRoot.local) ? election : nullptr;
    }
    bool familyElectsSelf() const { return selfElection() != nullptr; }
    // The Mac stands alone for the family's real-time peer, the family's frame
    // for that peer waits, and the family's template still names the root it followed until
    // now. The family keeps that root for seconds; no frame of ours can be built meanwhile,
    // the frame is dropped after 2.5 s and the session ends. In that state
    // the one frame is built from the family's template as it is, with an election entry
    // that says what the radio does: the Mac alone, root and master of itself, with the
    // self metric and the self counter of the family's entry. Nothing else is sent so.
    bool loneStart(uint64_t now) const {
        if (!air.standAlone || !realTime.startWanted(now) || !txTrial || familyRoot.newer151Dropped ||
            !awdl_air::individual(familyRoot.local) || selfElection() || !syncTxEnabled() || !rootServiceOffered()) return false;
        // A root's frame needs a self metric and a self counter (AwdlRootPsf.hpp, rootElection).
        const auto *family = mi.election151(rootCandidate151());
        return family && awdl_prediction::u32(family+24) && awdl_prediction::u32(family+36);
    }
    static void loneEntry(uint8_t *made, const uint8_t *family, const uint8_t *local) {
        memcpy(made,family,40);
        memcpy(made,local,6);
        memcpy(made+6,local,6);
        memcpy(made+12,family+36,4);
        memset(made+16,0,4);
        memcpy(made+20,family+24,4);
    }
    // The election entry of a frame we send as root: the family's when it names us, the
    // lone one (in `made`) for the waiting frame, or none.
    const uint8_t *rootTxElection(uint64_t now, uint8_t *made) const {
        if (const auto *own = selfElection()) return own;
        if (!loneStart(now)) return nullptr;
        loneEntry(made,mi.election151(rootCandidate151()),familyRoot.local);
        return made;
    }
    // Recorded whether or not an arm is live: the template is superseded either way.
    void noteNewer151Dropped() { familyRoot.newer151Dropped = true; }
    // The family still offers at least one service in its template.
    bool rootServiceOffered() const {
        const auto t = rootCandidate151();
        return awdl_tx::serviceOffer(t.bytes,t.size) == awdl_tx::ServiceOffer::Offered;
    }
    // The template a root frame is built from: the family's sync template, used as it is,
    // while it names us, still offers a service and the family's sync is enabled. It does
    // not depend on the arm in which the family set it. Without a service offer there is
    // nothing to announce, and root frames stop.
    awdl_tx::Template151 root151() const {
        auto t = rootCandidate151();
        if (!selfElection() || !syncTxEnabled() || !rootServiceOffered()) t.size = 0;
        return t;
    }
    // Also for the one frame of loneStart().
    awdl_tx::Template151 rootTx151(uint64_t now) const {
        return selfElection() || !loneStart(now) ? root151() : rootCandidate151();
    }
    // The template that frame is built from: a copy of the family's in `copy` (as large as
    // `supplement`), with the lone entry in the place of the family's. The builder of a
    // root's frame takes no other root's entry.
    awdl_tx::Template151 rootTxBuilt(uint64_t now, uint8_t *copy) const {
        if (selfElection() || !loneStart(now)) return root151();
        auto t = rootCandidate151();
        const auto *family = mi.election151(t);
        if (!t.bytes || !t.size || t.size > sizeof(supplement) || family < t.bytes || family+40 > t.bytes+t.size) { t.size = 0; return t; }
        memcpy(copy,t.bytes,t.size);
        loneEntry(copy+(family-t.bytes),family,familyRoot.local);
        t.bytes = copy;
        return t;
    }
    // The arm start retires the family's enable together with the generation, although the
    // family did not change it. Take it again from the family's manager when the arm goes
    // live, instead of waiting for the first natively delivered peer frame.
    void adoptManagerEnable(bool enabled) {
        nativeEnabled = enabled;
        if (enabled) withdrawnEnable = false;
    }
    // The family spoke: a template or a schedule request arrived, or the arm went live.
    // Signs of a running family: an accepted template, any request on the AWDL interface,
    // any output call of the stack or the family, a peer frame the family took in with its
    // sync enabled, and the arm start. Silence alone does not show that AWDL is off: the
    // family has nothing to request while nothing changes. The quiet limit is only a
    // backstop against a family that stopped running without disabling its sync, and the
    // role comes back with the first new sign.
    void noteFamilyActivity(uint64_t now, FamilyRootRole::Sign sign = FamilyRootRole::RequestSign) {
        if (now > familyRoot.signNs[sign]) familyRoot.signNs[sign] = now;
        if (now > familyRoot.familyActivityNs) familyRoot.familyActivityNs = now;
    }
    // Once a second: which kind of sign holds the quiet limit open while we send as root.
    // The limit itself counts every kind. Stack output alone does not show a running
    // family, so the seconds it alone accounts for are counted here for the next decision.
    void sampleRootSigns(uint64_t now) {
        if (!familyRoot.transmitting) return;
        for (unsigned sign=0; sign<FamilyRootRole::Signs; ++sign) {
            const auto at = familyRoot.signNs[sign];
            if (!at || (now > at && now-at >= familyQuietLimitNs)) continue;
            ++familyRoot.heldBy[sign];
            return;
        }
    }

    // The family accepts peers only in sync state 2, and it enters that state when the
    // driver reports the start and the end of an availability window on its sync master.
    // A follower reports a window of the root it follows. A root is its own sync master,
    // so it reports one window of its own clock: a real EAW of its own timeline, with its
    // own address, the AW counter and the opening and closing times of that window.
    // Nothing here is latched: every field is cleared by the role or the arm, and the
    // attempts of one role span are bounded.
    struct RootReport {
        enum Phase { None, Scheduled, Opened };
        Phase phase = None;
        uint64_t opening = 0, closing = 0;      // Our own window on the extended device clock, in us.
        uint32_t aw = 0;                        // Our AW counter at that opening.
        uint64_t openingHostNs = 0, lastAttemptNs = 0;
        unsigned attempts = 0, misses = 0;      // Within the current role span.
        // The family's latest report is one of ours: opened, closed, and not replaced by a
        // follower report or ended with the arm.
        bool current = false;
        // The family interface the open window or the current report was posted to, and
        // the family's sync lifetime it was scheduled in.
        const void *owner = nullptr;
        uint64_t epoch = 0;
        uint64_t posted41 = 0, posted43 = 0, withdrawn46 = 0, missedOpening = 0, canceled = 0;
        uint64_t lateReturn = 0, unanswered = 0, lastReturnUs = 0;
        // The scheduled or open window is reported for a real-time peer (AwdlRealTimePeer.hpp):
        // it does not count as an attempt of the usual report.
        bool realTime = false;
        // A report whose family interface is gone, and a refused address: see below.
        uint64_t orphaned = 0, addressMismatch = 0;
        // The scheduled or open window is reported while the Mac has no role (see
        // noRoleState()): it does not count as an attempt of the usual report either.
        bool noRole = false;
        uint64_t noRoleSinceNs = 0;     // host time the state began; 0: not in it
        bool noRoleDue = false;         // it has lasted noRoleAfterNs
        uint64_t noRoleLastNs = 0;      // peer time of the last such window opened
        // Passes with it due, by what they met: 0 went on, 1 no family, 2 no clock, 3 the arm
        // not live; then 4 address refused, 5 no window, 6 scheduled, 7 opened.
        uint64_t noRoleWhy[8]{};
        // Passes without a role that were not in the state, by the first term against it:
        // 0 no trial, 1 a trip, 2 demand, 3 scan, 4 paused, 5 announced, 6 outstanding,
        // 7 awaiting, 8 withdrawal, 9 relock.
        uint64_t noRoleBlocked[10]{};
        // Slots met while the family's frame for its real-time peer waited, by
        // what they did with it: 0 slots seen, 1 a measured sync frame went first, 2 the
        // indication's template was not current, 3 the slot was used already, 4 the
        // indication could not be shaped, 5 the planner skipped, 6 the sync frame won,
        // 7 the indication yielded, 8 taken for the frame; 9.. the planner's own skips
        // (window, grant, budget, spacing, sync frame, template).
        uint64_t startSlots[16]{};
    } rootReport;
    // The Mac has no role: it follows no master on the air and does not send as root, and
    // no follower report exists or is being withdrawn. The family elects only at the end of
    // a window the driver reports (message 43). If no window is reported without a role,
    // the family keeps the master it elected last, the driver keeps waiting for a frame
    // of that master, and nothing is sent for as long as that master stays silent: tens of
    // seconds during a Sidecar session, minutes afterwards.
    // In this state windows of our own clock are reported, as the root's report builds
    // them, so that the family runs its election and names the root it then finds.
    static constexpr uint64_t noRoleAfterNs = 600000000ULL, noRoleEveryNs = 250000000ULL;
    bool noRoleState() const {
        return txTrial && reason == Armed && !demandTrip && !scanHold && !txPaused && !familyRoot.transmitting &&
            !air.following() && !report.announced && !report.outstanding && !report.awaiting && !report.withdraw &&
            !report.postingWithdrawal && !relock.heldReport && !relock.since;
    }
    // Called by every pass that chooses the arm's mode. True: the state stands.
    bool sampleNoRole(uint64_t host) {
        auto &r = rootReport;
        if (!noRoleState()) {
            // Without a role and yet not in the state: the first term that stands against it.
            if (!familyRoot.transmitting && !air.following())
                ++r.noRoleBlocked[!txTrial ? 0 : reason != Armed ? 1 : demandTrip ? 2 : scanHold ? 3 : txPaused ? 4 :
                    report.announced ? 5 : report.outstanding ? 6 : report.awaiting ? 7 :
                    (report.withdraw || report.postingWithdrawal) ? 8 : 9];
            r.noRoleSinceNs = 0; r.noRoleDue = false; return false;
        }
        if (!r.noRoleSinceNs) r.noRoleSinceNs = host;
        // A real-time peer being set up does not wait: every window counts (AwdlRealTimePeer.hpp).
        r.noRoleDue = realTime.windowsWanted(host) || (host >= r.noRoleSinceNs && host-r.noRoleSinceNs >= noRoleAfterNs);
        return true;
    }
    // The next window of ours is reported without a role. A real-time peer the family sets
    // up needs every window (AwdlRealTimePeer.hpp); otherwise four a second are enough.
    bool noRoleWindowDue(uint64_t now) const {
        const auto &r = rootReport;
        return r.phase == RootReport::None && r.noRoleDue && noRoleState() &&
            (realTime.windowsWanted(now) || !r.noRoleLastNs || now < r.noRoleLastNs || now-r.noRoleLastNs >= noRoleEveryNs);
    }
    static constexpr uint64_t rootReportRetryNs = 5000000000ULL;
    static constexpr unsigned rootReportAttempts = 5, rootReportMisses = 8;
    static constexpr uint32_t rootReportLeadUs = 3000;
    // A root window may be reported now: we transmit as root, no follower report exists or
    // is being withdrawn, and the family is not in a sync state yet.
    // For a real-time peer the family's sync state does not matter: it needs every window.
    bool rootReportWanted(uint32_t familySync, bool forRealTime = false) const {
        return txTrial && reason == Armed && !demandTrip && !scanHold && !txPaused && familyRoot.transmitting &&
            !report.announced && !report.outstanding && !report.awaiting && !report.withdraw &&
            !report.postingWithdrawal && !relock.heldReport && !relock.since && (familySync == 0 || forRealTime);
    }
    // The next window of ours is reported for a real-time peer: no limit of attempts and no
    // spacing, for the few seconds AwdlRealTimePeer.hpp asks for.
    bool realTimeWindowDue(uint64_t now, uint32_t familySync) const {
        return rootReport.phase == RootReport::None && realTime.windowsWanted(now) && rootReportWanted(familySync, true);
    }
    bool rootReportDue(uint64_t now, uint32_t familySync) const {
        const auto &report = rootReport;
        return report.phase == RootReport::None && rootReportWanted(familySync) && report.attempts < rootReportAttempts &&
            (!report.lastAttemptNs || (now >= report.lastAttemptNs && now-report.lastAttemptNs >= rootReportRetryNs));
    }
    void scheduleRootReport(uint64_t opening, uint32_t aw, uint64_t openingHostNs, bool forRealTime = false,
                            bool withoutRole = false) {
        auto &report = rootReport;
        report.realTime = forRealTime;
        report.noRole = withoutRole;
        // An earlier pair of this span was posted and the family is still not in sync.
        if (report.attempts && !forRealTime && !withoutRole) ++report.unanswered;
        report.phase = RootReport::Scheduled;
        report.epoch = syncEpoch;
        report.opening = opening;
        report.closing = opening+16*1024;
        report.aw = aw;
        report.openingHostNs = openingHostNs;
    }
    // The scheduled opening passed without a post inside its budget. Nothing reached the
    // family. After several misses in a row the next try waits like a posted attempt.
    void missRootReport(uint64_t now) {
        auto &report = rootReport;
        report.phase = RootReport::None;
        ++report.missedOpening;
        if (report.realTime || report.noRole) return;
        if (++report.misses >= rootReportMisses) {
            report.misses = 0;
            report.lastAttemptNs = now;
            ++report.attempts;
        }
    }
    // The family turned its sync off and on again since the report was scheduled: the
    // window and the report belong to a sync lifetime that has ended.
    bool rootReportOutlived() const {
        const auto &report = rootReport;
        return (report.phase != RootReport::None || report.current) && report.epoch != syncEpoch;
    }
    // The family interface the report was posted to is gone, its sync lifetime ended, or a
    // new arm begins: nothing of the old report may reach a later family lifetime. Nothing
    // is posted for it.
    void dropRootReport() {
        auto &report = rootReport;
        if (report.phase == RootReport::Opened || report.current) ++report.orphaned;
        if (report.phase == RootReport::Scheduled) ++report.canceled;
        report.phase = RootReport::None;
        report.current = false;
        report.owner = nullptr;
    }
    // The master address of the report must be the address our own frames carry.
    bool rootReportAddress(const uint8_t *address) {
        if (address && !memcmp(address,familyRoot.local,6)) return true;
        ++rootReport.addressMismatch;
        return false;
    }
    void cancelRootReport() {
        if (rootReport.phase != RootReport::Scheduled) return;
        rootReport.phase = RootReport::None;
        ++rootReport.canceled;
    }
    void openedRootReport(uint64_t now, const void *owner) {
        auto &report = rootReport;
        report.owner = owner;
        report.phase = RootReport::Opened;
        if (report.noRole) report.noRoleLastNs = now;
        if (!report.realTime && !report.noRole) {
            report.lastAttemptNs = now;
            report.misses = 0;
            ++report.attempts;
        }
        ++report.posted41;
    }
    // The 43 that closes the reported window. It is owed whatever happened to the role in
    // between, so that no opened window is ever left without its end.
    // The report stays the family's latest until a follower report replaces it or the arm
    // ends, also when the role ended in between: the arm end then still withdraws it.
    void closedRootReport() {
        auto &r = rootReport;
        r.phase = RootReport::None;
        r.current = !report.announced;
        ++r.posted43;
    }
    static constexpr uint64_t rootCounterPeriodUs = 48ULL*64*1024;
    // The counter for a root frame of the EAW that opened at `eawOpeningUs`. Every frame
    // of one EAW gets the same value. It never goes backwards within an arm: a higher
    // self counter in the family's template is adopted, a lower one is ignored.
    uint32_t rootCounter(uint32_t familySelfCounter, uint64_t eawOpeningUs) {
        auto &counter = familyRoot.counter;
        if (!counter.running) {
            counter.running = true;
            counter.value = familySelfCounter;
            counter.anchorUs = eawOpeningUs;
            counter.steps = 0;
            return counter.value;
        }
        if (eawOpeningUs > counter.anchorUs) {
            const auto steps = (eawOpeningUs-counter.anchorUs)/rootCounterPeriodUs;
            if (steps > counter.steps) {
                counter.value += uint32_t(steps-counter.steps);
                counter.advances += steps-counter.steps;
                counter.steps = steps;
            }
        }
        if (int32_t(familySelfCounter-counter.value) > 0) {
            counter.value = familySelfCounter;
            ++counter.familyAdopted;
        }
        return counter.value;
    }
    // A report can own a withdrawal but cannot
    // reserve the radio indefinitely. No report confirmation is manufactured.
    bool syncDue = false;
    nan_continuity::Evidence syncEvidence(uint64_t now) const {
        const auto &master = air.master;
        return {master.seen,master.a.metric,master.streak,familyRoot.selfMetric,rootTxRefusal(now),report.evidence.reason};
    }
    bool recoverSync(uint64_t now) {
        if (!syncDue || !syncTxEnabled() || air.localHold || reason!=Armed || demandTrip) return false;
        // Preserve the full sparse-master grace when normal follower
        // service is available. RX data never renews a missing sync.
        if (air.following() && !report.liveTripNs && !report.familyWaitDue(now) &&
            txMode()==awdl_tx::Mode::Follower && !txTransition(now)) return false;
        // Keep urgent publication and measuredSync strict.
        const auto stale = air.syncLoss(now);
        air.countSyncLoss(stale);
        if (stale) {
            noteRootLoss(air.master.a.root,now);
            air.releaseMaster(now);
            forgetLostMaster(now);
        }
        if (!air.following() && now>=nan_continuity::wait) air.retiredVoteNs = now-nan_continuity::wait;
        if (!air.following() && report.announced && !report.withdraw && !report.postingWithdrawal) {
            if (familyElectsSelf()) withdrawForRootRole();
            else {
                report.requestWithdrawal(awdl_report::WithdrawCause::FailedGrant);
                report.trip(awdl_report::Verification);
            }
        }
        return stale;
    }
    // PSF only. Use the actual current family metric and the measured
    // parent, including during report recovery on a newly acquired clock.
    bool measuredSync(uint64_t now) const {
        const auto &last = prediction.last;
        if (!syncDue || txMode()!=awdl_tx::Mode::Follower || !txTransition(now) || mayBridge(now) ||
            report.takeoverPending || clockProbeSince || relock.since || familyRoot.newer151Dropped ||
            !nan_continuity::fresh(now,air.master.seen) || !prediction.airManaged ||
            prediction.anchors!=3 || strongAnchors<3 || prediction.rejectStreak ||
            !awdl_air::same(last.sender,air.master.a.sender) || !awdl_air::same(last.root,air.master.a.root) ||
            last.metric!=air.master.a.metric || profileCheck(now,last.root)!=awdl_report::Evidence::ProfileChecks)
            return false;
        const auto offer = sync151(now);
        const auto *election = mi.election151(offer);
        return election && awdl_prediction::u32(election+24) &&
            awdl_tx::serviceOffer(offer.bytes,offer.size)==awdl_tx::ServiceOffer::Offered;
    }
    // The first reason root TX is not allowed now, or ExitCauses when it is allowed.
    // The same question for the one frame of loneStart(). The family's template
    // names another root there, by definition, so rootTxRefusal() says NotNamedRoot and
    // would stop the frame at the publication gate every time.
    // loneStart() holds the arm's trial, the family's sync, the service offer and
    // that the Mac follows nobody; what else stops a root's frame is asked here.
    FamilyRootRole::Exit startTxRefusal(uint64_t now) const {
        using Role = FamilyRootRole;
        if (selfElection() || !loneStart(now)) return rootTxRefusal(now);
        if (reason != Armed || demandTrip) return Role::ArmEnded;
        if (scanHold) return Role::ScanHold;
        if (txPaused) return Role::TxPaused;
        return Role::ExitCauses;
    }
    FamilyRootRole::Exit rootTxRefusal(uint64_t now) const {
        using Role = FamilyRootRole;
        if (!txTrial || reason != Armed || demandTrip) return Role::ArmEnded;
        if (familyRoot.newer151Dropped) return Role::Newer151Dropped;
        const auto *election = selfElection();
        // No current template (generation or epoch moved on), or one that names another root.
        if (!election) return rootCandidate151().size ? Role::NotNamedRoot : Role::TemplateNotCurrent;
        if (!rootServiceOffered()) return Role::NoServiceOffer;
        // Sync frames need no master indication. A yield ends them only once a lower root
        // is in fact followed, so the peers that follow the Mac never lose their root to it.
        if (familyRoot.yielding && familyRoot.yieldFollows && air.following()) return Role::NoMasterIndication;
        if (scanHold) return Role::ScanHold;
        if (txPaused) return Role::TxPaused;
        if (!syncTxEnabled()) return Role::FamilySyncOff;
        // The caller may have sampled the clock just before the family spoke: that is age 0.
        const auto quietNs = now > familyRoot.familyActivityNs ? now-familyRoot.familyActivityNs : 0;
        if (!familyRoot.familyActivityNs || quietNs >= familyQuietLimitNs) return Role::FamilyQuiet;
        if (air.rootVeto(awdl_prediction::u32(election+24),familyRoot.local,now,familyRoot.vetoNeedsVotes).eligible)
            return Role::HigherRootHeard;
        return Role::ExitCauses;
    }
    void leaveRootRole(FamilyRootRole::Exit cause, uint64_t now) {
        if (!familyRoot.transmitting) return;
        familyRoot.transmitting = false;
        familyRoot.endedByHigherRoot = cause == FamilyRootRole::HigherRootHeard;
        cancelRootReport(); // A window not yet opened is not reported. An opened one still gets its end.
        ++familyRoot.exits[cause];
        const auto ms = now >= familyRoot.sinceNs ? (now-familyRoot.sinceNs)/1000000 : 0;
        ++familyRoot.durationMs[ms < 1000 ? 0 : ms < 10000 ? 1 : ms < 60000 ? 2 : ms < 600000 ? 3 : 4];
    }
    // The family elects the Mac, so a sync master whose root does not outrank us is no
    // longer ours to follow. Withdraw its report and drop it, so that nothing we build
    // afterwards is projected onto its tree.
    // Returns whether an open report was withdrawn for it.
    bool releaseLowerMaster(uint64_t now) {
        if (!followingBelowFamilySelf()) return false;
        const bool withdrawn = withdrawForRootRole();
        if (air.declinesMaster(air.master,air.master.seen) && !air.belowFamilySelf(air.master.a)) {
            ++familyRoot.fewSlotsReleased;
            air.countDeclined(air.master,air.master.seen);
        }
        air.releaseMaster(now);
        ++familyRoot.mastersReleased;
        forgetLostMaster(now);
        strongAnchors = 0;
        return withdrawn;
    }
    // What a master loss leaves behind, whether the master fell silent or we stopped
    // following it for the root role.
    // Our sync master follows us: each would wait for the other's clock. An iPad that
    // Sidecar has set up for real-time traffic takes the Mac as its master whatever the
    // metrics say, and a Mac with Apple's own hardware that followed it is the root again
    // within two seconds. The master is given up at once, as one that expired, instead of
    // after the silence of a master with no slot left. The Mac then has no role, and the
    // family elects at the next window reported to it (noRoleState()).
    uint64_t followingMasterReleased = 0;
    void releaseFollowingMaster(uint64_t now) {
        if (!air.following() || takeoverHold.takeoverHoldNs || scanHold) return;
        const auto heard = air.lastHeard();
        const bool reportRoot = awdl_air::same(air.master.a.root,report.root);
        noteRootLoss(air.master.a.root,now);
        air.releaseMaster(now);
        forgetLostMaster(now);
        ++followingMasterReleased;
        if (report.announced && !report.withdraw) {
            ++verificationWithdraw[0];
            expiredRootHeardNs = reportRoot ? heard : 0;
            report.requestWithdrawal(awdl_report::WithdrawCause::FailedGrant);
            report.trip(awdl_report::Verification);
        }
    }
    void forgetLostMaster(uint64_t now) {
        takeoverHold.clear(now);
        clearDeferredMi(Dropped);
        shadow.timeFollowing(nullptr,now);
        stale = {};
        opening151FloorNs = now;
        nativeDataGate = false;
        invalidateProfile(now);
        prediction.lose(awdl_prediction::Silence,now);
        shadow.revoke();
    }
    // Recompute the role from the current evidence. Called on every service pass, at each
    // accepted family template, when the arm goes live and when it ends.
    void refreshRootRole(uint64_t now) {
        // A master that is followed has shown its votes: the next higher root counts at once.
        if (air.following()) familyRoot.vetoNeedsVotes = familyRoot.endedByHigherRoot = false;
        const auto *election = selfElection();
        // A current master indication, or the end of the yield time, ends a yield.
        const bool advertising = election && mi.length && mi.current(root151(),miLock(now));
        const bool timeUp = familyRoot.yieldUntilNs && now >= familyRoot.yieldUntilNs;
        const bool yieldEnded = familyRoot.yielding && (advertising || !election || timeUp);
        const bool followingYieldEnded = yieldEnded && familyRoot.yieldFollows;
        if (yieldEnded) ++familyRoot.yieldEnds[advertising ? 0 : election ? 1 : 2];
        if (advertising || !election || timeUp) familyRoot.yieldUntilNs = 0;
        if (advertising || !election) familyRoot.advertiseWaitNs = 0;
        if (advertising) familyRoot.indicationSupplied = true;
        else if (!election) familyRoot.indicationSupplied = false;
        // A master indication dropped since the last pass (pause, scan, relock) restarts the
        // wait: the family needs its full cadence again to supply the next one.
        if (!advertising && !mi.length && mi.serial != familyRoot.advertiseSerial && familyRoot.advertiseWaitNs)
            familyRoot.advertiseWaitNs = now;
        familyRoot.advertiseSerial = mi.serial;
        familyRoot.yielding = familyRoot.yieldUntilNs != 0;
        if (!familyRoot.yielding) familyRoot.yieldFollows = false;
        // Only a following yield lets the election treat the Mac like any follower.
        air.familyElectsSelf = election != nullptr && !familyRoot.yieldFollows;
        // The root the family itself elected, when that is not us. The family decides the
        // election, so a sender on that tree is a candidate whatever its signal.
        // During a relock no template is current. The root the family last named stays its
        // election until its next template says otherwise, or the arm ends.
        if (!txTrial || election) air.familyNamesOther = false; // The family names us: no other root is elected.
        else if (const auto *named = mi.election151(current151())) {
            air.familyNamesOther = awdl_air::individual(named) && !awdl_air::same(named,familyRoot.local);
            if (air.familyNamesOther) memcpy(air.familyNamedRoot,named,6);
        }
        air.familySelfMetric = familyRoot.selfMetric = election ? awdl_prediction::u32(election+24) : 0;
        memcpy(air.familyLocal,familyRoot.local,sizeof(air.familyLocal));
        if (election) {
            // The one report a following yield may have opened is withdrawn here.
            if (releaseLowerMaster(now) && (familyRoot.yieldOpenedReport || followingYieldEnded))
                ++familyRoot.yieldReportsWithdrawn;
            // A device below the RSSI floor, or one that is never on 44, cannot become our
            // master, so it cannot stop us.
            const auto veto = air.rootVeto(familyRoot.selfMetric,familyRoot.local,now,familyRoot.vetoNeedsVotes);
            if (veto.weakOnly && !familyRoot.weakVetoSeen) ++familyRoot.weakVetoes;
            if (veto.noSlot && !familyRoot.noSlotVetoSeen) ++familyRoot.noSlotVetoes;
            const bool unproven = veto.unproven && !veto.eligible;
            if (unproven && !familyRoot.unprovenVetoSeen) ++familyRoot.unprovenVetoes;
            familyRoot.weakVetoSeen = veto.weakOnly;
            familyRoot.noSlotVetoSeen = veto.noSlot;
            familyRoot.unprovenVetoSeen = unproven;
        } else {
            familyRoot.weakVetoSeen = familyRoot.noSlotVetoSeen = familyRoot.unprovenVetoSeen = false;
            // Visible when only the generation stands between the stored template and the role.
            if (txTrial && !familyRoot.newer151Dropped && templateGeneration != generation &&
                templateEpoch && templateEpoch == syncEpoch && storedTemplateNames(familyRoot.local) &&
                familyRoot.deferredGeneration != generation) {
                familyRoot.deferredGeneration = generation;
                ++familyRoot.generationDeferred;
            }
        }
        // Outside a yield, a report it opened is either withdrawn above or an ordinary one.
        familyRoot.yieldOpenedReport = familyRoot.yieldFollows && report.announced && !report.withdraw &&
            air.following();
        const auto refusal = rootTxRefusal(now);
        if (refusal != FamilyRootRole::ExitCauses) {
            // Time in which the role may not transmit does not count against the family.
            familyRoot.advertiseWaitNs = 0;
            return leaveRootRole(refusal,now);
        }
        if (!familyRoot.transmitting) {
            // The higher root that ended the last span is gone or was never followed.
            if (familyRoot.endedByHigherRoot && !air.following() && !familyRoot.vetoNeedsVotes) {
                familyRoot.vetoNeedsVotes = AWDL_PART_VETO_NEEDS_VOTES;
                ++familyRoot.vetoesUnfollowed;
            }
            familyRoot.endedByHigherRoot = false;
            familyRoot.transmitting = true;
            familyRoot.sinceNs = now;
            // A new role span has its own attempts. The spacing between two reports holds
            // across role spans.
            rootReport.attempts = rootReport.misses = 0;
            familyRoot.lastSyncFrameNs = 0; // Gaps are measured inside one role span.
            ++familyRoot.entries;
        }
        // Transmitting as root, but with nothing to advertise: bounded, then yield.
        if (advertising) return;
        // A yield runs its own time. A wait started inside it would end in the next yield
        // before this one is over, and the permission to follow would never lapse.
        if (familyRoot.yielding) return;
        if (!familyRoot.advertiseWaitNs) familyRoot.advertiseWaitNs = now;
        else if (now >= familyRoot.advertiseWaitNs &&
                 now-familyRoot.advertiseWaitNs >= rootAdvertiseDeadlineNs) {
            familyRoot.advertiseWaitNs = 0;
            // The family supplied a master indication for this election before, so the next
            // one is expected and nobody else is to be followed: the role and its sync
            // frames stay. Each passed deadline is counted. What still ends the role is the
            // family's own word, its silence, a pause or a higher root.
            if (familyRoot.indicationSupplied) {
                ++familyRoot.deadlinesKept;
                return;
            }
            familyRoot.yieldUntilNs = now+rootYieldNs;
            familyRoot.yielding = true;
            familyRoot.yieldFollows = !familyRoot.indicationSupplied;
            ++familyRoot.yields;
            if (!familyRoot.yieldFollows) ++familyRoot.silentYields;
            air.familyElectsSelf = !familyRoot.yieldFollows;
        }
    }
    // A family template was accepted.
    void observeFamilyElection(uint64_t now) {
        noteFamilyActivity(now);
        refreshRootRole(now);
    }
    // The arm ended or the family retired its service: nothing of the role may survive.
    void clearRootRole(FamilyRootRole::Exit cause, uint64_t now) {
        leaveRootRole(cause,now);
        familyRoot.familyActivityNs = 0;
        memset(familyRoot.signNs,0,sizeof(familyRoot.signNs));
        familyRoot.selfMetric = 0;
        familyRoot.weakVetoSeen = familyRoot.noSlotVetoSeen = familyRoot.withdrawalExempt = false;
        familyRoot.unprovenVetoSeen = familyRoot.endedByHigherRoot = familyRoot.vetoNeedsVotes = false;
        familyRoot.advertiseWaitNs = familyRoot.yieldUntilNs = 0;
        familyRoot.yielding = familyRoot.yieldFollows = familyRoot.indicationSupplied = false;
        familyRoot.counter.running = false;
        air.familyElectsSelf = false;
        air.familySelfMetric = 0;
    }
    // We follow a sync master whose root does not outrank the family's own election.
    bool followingBelowFamilySelf() const {
        // Nor a master that names 44 in too few slots (declinesMaster).
        return familyElectsSelf() && !familyRoot.yieldFollows && air.following() &&
            (air.belowFamilySelf(air.master.a) || air.declinesMaster(air.master,air.master.seen));
    }
    // The role owns the open report only while we transmit as root or still follow a root
    // that does not outrank us. A report on an equal or higher root is an ordinary report.
    bool rootRoleOwnsReport() const {
        return familyElectsSelf() && (familyRoot.transmitting || followingBelowFamilySelf());
    }
    // A family that elects itself does not answer our report. End the wait and withdraw
    // the report exactly once. Later calls for the same report change and count nothing.
    bool withdrawForRootRole() {
        if (!report.announced || report.withdraw) return false;
        ++familyRoot.silentAvoided;
        familyRoot.withdrawalExempt = true;
        report.awaiting = false;
        report.evidence.confirmed = false;
        report.requestWithdrawal(awdl_report::WithdrawCause::FamilyRole);
        return true;
    }
    // True while the report is already being withdrawn for the role.
    bool rootRoleWithdrawing() const {
        return report.withdraw && report.pendingCause == awdl_report::WithdrawCause::FamilyRole &&
            familyRoot.withdrawalExempt;
    }
    void familySilent(uint64_t now) {
        if (rootRoleWithdrawing()) return;
        if (rootRoleOwnsReport()) {
            withdrawForRootRole();
            return;
        }
        report.trip(awdl_report::FamilySilent,now);
    }
    // At each family SET 116/129, the family role, its self and
    // root metrics, and whether data traffic was active. Counts and bins only.
    struct FamilySetDiagnostics {
        enum Role { RoleSelf, RoleOther, RoleNone, Roles };
        enum Relation { SelfAbove, SelfEqual, SelfBelow, Unknown, Relations };
        // [116 or 129][role][self vs root][traffic idle or active]
        uint64_t sets[2][Roles][Relations][2]{};
        uint64_t selfMetric[2][6]{}, rootMetric[2][6]{};
        uint64_t afChanges = 0, afChangesActive = 0; // SET 116 AF value changes.
        uint32_t lastAf = 0;
        static unsigned metricBin(uint32_t metric) {
            return !metric ? 0 : metric < 100 ? 1 : metric < 300 ? 2 : metric < 500 ? 3 : metric < 600 ? 4 : 5;
        }
    } familySets;
    void observeFamilySet(int request, const void *descriptor, const uint8_t *local, uint64_t now) {
        using D = FamilySetDiagnostics;
        if (request != 116 && request != 129) return;
        noteFamilyActivity(now);
        const unsigned which = request == 129;
        const auto *e = mi.election151(rootCandidate151());
        const unsigned role = !e ? D::RoleNone : local && awdl_air::same(e,local) ? D::RoleSelf : D::RoleOther;
        const uint32_t self = e ? awdl_prediction::u32(e+24) : 0, root = e ? awdl_prediction::u32(e+20) : 0;
        const unsigned relation = !e || !self || !root ? D::Unknown :
            self > root ? D::SelfAbove : self == root ? D::SelfEqual : D::SelfBelow;
        bool traffic = wide.since != 0;
        for (const auto &peer : dataPeers.peers)
            if (peer.token && peer.lastDataNs && (now < peer.lastDataNs || now-peer.lastDataNs < 2000000000ULL))
                traffic = true;
        ++familySets.sets[which][role][relation][traffic];
        ++familySets.selfMetric[which][D::metricBin(self)];
        ++familySets.rootMetric[which][D::metricBin(root)];
        if (request == 116 && descriptor) {
            const auto af = awdl_prediction::u32(static_cast<const uint8_t *>(descriptor)+16);
            if (familySets.lastAf && af != familySets.lastAf) {
                ++familySets.afChanges;
                if (traffic) ++familySets.afChangesActive;
            }
            familySets.lastAf = af;
        }
    }
    uint64_t peerChangedCause[awdl_air::Election::RevisionCauses]{};
    awdl_ba::Activity wide;
    // Count accepted family plan changes during confirmed unicast activity.
    uint32_t planTransfer44[17]{};
    uint8_t widePeer[6]{};
    uint64_t transferPeer(const uint8_t *addr, uint64_t now) const {
        if (!confirmedContext() || !dataReady() || report.withdraw || scanHold || !syncRequested)
            return 0;
        return dataPeers.known(addr,generation,now);
    }
    // Record RX or queued TX activity of a live 802.11 unicast peer.
    void noteUnicast(const uint8_t *addr, uint64_t now) {
        const auto token = transferPeer(addr,now);
        if (!token) return;
        const auto *track = air.transmitter(addr);
        if (track) air.peers[track-air.peers].lastDataActivity = now;
        memcpy(widePeer,addr,6);
        wide.update(now,token,true);
    }
    bool wideNow(uint64_t now) {
        wide.update(now,wide.since ? transferPeer(widePeer,now) : 0,false);
        return wide.since != 0;
    }
    // Boot-local diagnostics contain only durations and counts.
    struct Profile {
        enum Origin { Scan, Local, Rearm, Origins };
        enum Skip { Paused, ScanHeld, Breaker, Demand, Withdrawal, Decode, Election, Skips };
        uint64_t skips[Skips]{}, latency[Origins][6]{}, invalidSince = 0, longest = 0;
        uint64_t invalidDurations[6]{}, waiting[Origins]{}, watchdog = 0, lastReset = 0;
        uint64_t attemptSince = 0, longestAttemptGap = 0;
        void attemptInterval(uint64_t now, bool valid) {
            if (attemptSince && now >= attemptSince && now-attemptSince > longestAttemptGap)
                longestAttemptGap = now-attemptSince;
            attemptSince = valid ? now : 0;
        }
        uint64_t age(uint64_t now) const { return invalidSince && now >= invalidSince ? now-invalidSince : 0; }
        void invalid(uint64_t now) { if (!invalidSince) invalidSince = now; }
        static unsigned bin(uint64_t ns) {
            const auto ms = ns/1000000;
            return ms < 65 ? 0 : ms < 150 ? 1 : ms < 500 ? 2 : ms < 1000 ? 3 : ms < 2000 ? 4 : 5;
        }
        void recovered(uint64_t now) {
            endInterval(now);
            for (unsigned origin=0; origin<Origins; ++origin) {
                if (!waiting[origin]) continue;
                ++latency[origin][bin(now-waiting[origin])];
                waiting[origin] = 0;
            }
        }
        void endInterval(uint64_t now) {
            if (invalidSince) ++invalidDurations[bin(age(now))];
            if (age(now) > longest) longest = age(now);
            invalidSince = lastReset = 0;
        }
    } profile;
    // Invalidate any successor TX lease along with its covered PSF/MIF profile.
    void invalidateProfile(uint64_t now) {
        stopDriverTx(awdl_report::Evidence::Profile,now);
        rootProfileValid = false;
        profile.attemptInterval(now,false);
        profile.invalid(now);
    }
    // A verified opening binds a schedule to an election lock.
    enum PlanDecision { Refresh, Disjoint, ChangedLock, ChangedPeriod, Coalesced, ReportRecovery, PlanDecisions };
    uint64_t planDecisions[PlanDecisions]{}, lastPlanOpenNs = 0, lastPlanLock = 0;
    uint16_t retainedSlots = UINT16_MAX, removedSlots = 0;
    // Only TX evaluations on this confirmed lock can qualify a new 41.
    struct StaleWindows {
        uint64_t lock = 0, firstNs = 0, sampledNs = 0, audibleNs = 0;
        bool due = false, planRejected = false;
    } stale;
    uint64_t staleReopens = 0, staleMs[5]{}, rearmStartNs = 0, rearmTo41Ms[5]{};
    // Bind deferred input and the phase timer to the admitted arm.
    uint64_t armEpoch = 0;
    uint64_t (*armClock)() = nullptr;
    uint64_t scanWithout46 = 0, silentInArm = 0, verificationWithout46 = 0;
    uint64_t verificationWithdraw[2]{}, verificationRootAgeMs[5]{}; // <100ms, <1s, <G, >=G, unknown
    uint64_t expiredRootHeardNs = 0; // Saved only for the pending FailedGrant.
    enum MiDisposition { Held, Accepted, Expired, Replaced, Dropped };
    uint64_t miDeferred[5]{}, miDeferredMs[5]{};
    struct DeferredMi {
        awdl_mif::Descriptor descriptor{nullptr};
        uint8_t bytes[awdl_tx::maxMpdu]{};
        uint64_t arm = 0, generation = 0, epoch = 0, lock = 0, received = 0;
    } deferredMi;
    // Keep the original successful family SET, independently of the live TX template.
    struct RetainedMi {
        awdl_mif::Descriptor descriptor{nullptr};
        uint8_t bytes[awdl_tx::maxMpdu]{}, service[3+awdl_tx::maxServiceLength]{};
        unsigned serviceSize = 0;
        uint64_t epoch = 0, acceptedArm = 0, triedArm = 0, serial = 0;
        bool matches(const uint8_t *offer, size_t size) const {
            return serviceSize && size >= serviceSize && offer && !memcmp(service,offer,serviceSize);
        }
    } retainedMi;
    // A good master indication the family set during a transmit pause. It is the family's
    // own descriptor, kept as it came and installed at the resume through the same checks
    // as a set outside a pause. Nothing is sent from it while the pause lasts.
    enum PausedMiDisposition { PausedHeld, PausedReplaced, PausedInstalled, PausedDropped, PausedExpired,
                               PausedBadLayout, PausedMiDispositions };
    uint64_t pausedMiCounts[PausedMiDispositions]{}, pausedMiWaitMs[5]{};
    struct PausedMi {
        awdl_mif::Descriptor descriptor{nullptr};
        uint8_t bytes[awdl_tx::maxMpdu]{};
        uint64_t arm = 0, epoch = 0, received = 0, resumed = 0;
    } pausedMi;
    void clearPausedMi(PausedMiDisposition cause) {
        if (!pausedMi.descriptor.length) return;
        ++pausedMiCounts[cause];
        pausedMi.descriptor = awdl_mif::Descriptor(nullptr);
    }
    uint64_t retainedMifTx = 0, miWaitStart = 0, miWaitMs[5]{};
    void finishMiWait(uint64_t now) {
        if (miWaitStart && now >= miWaitStart) ++miWaitMs[awdl_report::State::waitBin(now-miWaitStart)];
        miWaitStart = 0;
    }
    void clearDeferredMi(MiDisposition cause) {
        if (!deferredMi.descriptor.length) return;
        ++miDeferred[cause];
        deferredMi.descriptor = awdl_mif::Descriptor(nullptr);
    }
    enum MifBlock { ReportCoverage, Service151, Missing225, Changed225, MifBlocks };
    uint64_t mifBlocked[MifBlocks]{};
    // What the sync frame builder made of each template the family set, without sending.
    awdl_tx::TemplateDryRun templateDryRun{};
    // When the family read the HT and VHT capability replies of the AWDL interface.
    awdl_cap::Requests capabilityRequests{};
    void sampleStaleTime(uint64_t now) {
        if (!stale.firstNs || now <= stale.sampledNs) return;
        const auto heard = air.lastHeard();
        const uint64_t audibleUntil = heard + awdl_air::rootAudibleNs;
        const uint64_t end = now < audibleUntil ? now : audibleUntil;
        if (txTrial && air.following() && !air.localHold && !txPaused && !scanHold &&
            end > stale.sampledNs && now >= heard)
            stale.audibleNs += end-stale.sampledNs;
        stale.sampledNs = now;
    }
    void holdAir(awdl_air::Election::Hold why, bool held, uint64_t now) {
        sampleStaleTime(now);
        air.hold(why,held,now);
    }
    void observeConfirmedWindow(bool usable, uint64_t now) {
        const auto lock = prediction.series.locks;
        if (usable || stale.lock != lock || !report.evidence.confirmed) stale = {};
        if (usable || !txTrial || !follows() || !report.evidence.confirmed || report.withdraw ||
            !air.following() || txPaused || scanHold || air.localHold ||
            now < air.lastHeard() || now-air.lastHeard() >= awdl_air::rootAudibleNs) return;
        if (!stale.firstNs) stale = {lock,now,now,0,false};
        sampleStaleTime(now);
        stale.due = stale.audibleNs >= awdl_air::graceNs;
    }
    bool staleOpening(uint64_t lock, uint64_t now) const {
        return stale.due && stale.lock == lock && follows() && report.evidence.confirmed &&
            !txPaused && !scanHold && !air.localHold && air.following() &&
            now >= air.lastHeard() && now-air.lastHeard() < awdl_air::rootAudibleNs;
    }
    // A confirmed close authorizes private TX on one air lock.
    struct ConfirmedPlan {
        awdl_prediction::NativePlan plan;
        uint64_t arm = 0, generation = 0, epoch = 0, withdrawals = 0;
        uint32_t lock = 0, selfMetric = 0;
        bool transferable = false, adopted = false, measured = false, parentCarried = false;
        bool fromLatest151 = false;
        uint8_t root[6]{};
    } confirmed;
    // The covered TLV 24 observations are kept solely for diagnostics.
    awdl_air::TreeView treeView;
    enum ParkingEvent { Entered, Reopened151, Reopened117, ReopenedBackoff, ParkingEvents };
    uint64_t silentParking[ParkingEvents]{};
    uint64_t silentSuccessorNs = 0, lostRootHeardNs = 0, takeoverOfferNs = 0;

    // Bound family-led takeover by the first covered challenger PSF/MIF.
    struct TakeoverHold {
        enum Event { Entered, Released151, ReleasedTimeout, Cleared, ReleasedEndorsed, ReleasedParent, EventCount };
        enum Path { Family151, TimeoutPath, Endorsed, Fallback, Plain, PathCount };
        enum class Admission { Wait, Family, Air };
        enum Duration { Under500ms, Under1s, Under2s, Under3s, Timeout, DurationCount };
        // Export only counts of native admissions and measured takeover outcomes.
        struct Counts {
            uint64_t events[EventCount]{}, duration[DurationCount]{}, no46[PathCount]{};
            uint64_t delivered = 0, endorsed = 0, endorsedSwitches = 0, fallbackRelocks = 0;
        } counts;
        uint64_t endorsedNs = 0, releasedNs = 0, selfBeaconNs = 0;
        uint64_t takeoverHoldNs = 0, lastSeenNs = 0;
        uint8_t root[6]{};
        Event state = Entered;
        awdl_air::Track votes[awdl_air::Election::peerCount]{};

        // Count one end and duration per hold. A silent challenger expires at its one-second deadline.
        void finish(Event cause, uint64_t now) {
            if (!takeoverHoldNs || state != Entered) return;
            const auto elapsed = now >= takeoverHoldNs ? now-takeoverHoldNs : 0;
            constexpr uint64_t second = awdl_air::secondNs;
            const auto bin = elapsed < second/2 ? Under500ms : elapsed < second ? Under1s :
                elapsed < 2*second ? Under2s : elapsed < awdl_air::graceNs ? Under3s : Timeout;
            ++counts.events[cause];
            ++counts.duration[bin];
            state = cause;
        }

        // A committed change of incumbent clock or metric also resets the challenger's PSF/MIF streak.
        void discardVotes() {
            memset(votes,0,sizeof(votes));
        }

        // Forget all pending PSF/MIF votes so another arm or challenger starts its own clock.
        void clear(uint64_t now) {
            if (!takeoverHoldNs) return;
            finish(Cleared,now);
            takeoverHoldNs = lastSeenNs = endorsedNs = releasedNs = selfBeaconNs = 0;
            discardVotes();
        }

        // Expire a challenger that stopped announcing its TLV 24 root, even if our root is audible.
        void expire(uint64_t now) {
            if (takeoverHoldNs && now >= lastSeenNs && now-lastSeenNs >= awdl_air::rootAudibleNs)
                clear(lastSeenNs+awdl_air::rootAudibleNs);
        }

        // Match the held TLV 24 tree for native input, including the air-led release interval.
        bool names(const uint8_t *candidate) const {
            return takeoverHoldNs && awdl_air::same(root,candidate);
        }

        // Only a covered defection by our measured first hop can authorize an equal-metric vote.
        const uint8_t *endorsement(uint64_t now) const {
            return endorsedNs && now >= endorsedNs && now-endorsedNs < awdl_air::secondNs ? root : nullptr;
        }

        // A covered self-root PSF/MIF still heard within one second keeps the incumbent clock.
        bool fallbackDue(uint64_t now) const {
            if (!releasedNs || now < releasedNs || now-releasedNs < awdl_air::secondNs) return false;
            return !selfBeaconNs || (now >= selfBeaconNs && now-selfBeaconNs >= awdl_air::secondNs);
        }

        // A different advertised root or an invalid channel plan breaks this sender's PSF/MIF streak.
        void forgetSender(const uint8_t *sender) {
            if (!takeoverHoldNs) return;
            auto &track = awdl_air::Election::trackFor(votes,sender);
            if (track.seen && awdl_air::same(track.a.sender,sender)) track = {};
        }

        // A lower-metric direct PSF may already have established this sender's clock.
        // Reuse its measured origin for an equal-metric hold, starting its votes at zero.
        void start(awdl_air::Election &election, const awdl_air::Beacon &beacon, uint64_t now) {
            memcpy(root,beacon.a.root,sizeof(root));
            takeoverHoldNs = now;
            state = Entered;
            ++counts.events[Entered];
            if (!election.following() || election.master.a.metric != beacon.a.metric) return;
            const auto &prior = election.trackFor(election.peers,root);
            if (prior.seen && awdl_air::same(prior.a.sender,root) && awdl_air::same(prior.a.root,root)) {
                auto &direct = election.trackFor(votes,root);
                direct = prior;
                direct.streak = 0;
            }
        }

        // Release on SET 151, G, or a direct PSF/MIF after three endorsed-tree votes.
        // Import the previous sender track so the live election scores this beacon exactly once.
        Admission admission(awdl_air::Election &election, const awdl_air::Beacon &beacon, uint32_t gp2,
                            uint64_t now, uint64_t matching151Ns) {
            if (takeoverHoldNs && !awdl_air::same(root,beacon.a.root)) clear(now);
            if (!takeoverHoldNs) {
                if (matching151Ns) return Admission::Family;
                start(election,beacon,now);
            }
            lastSeenNs = now;
            if (election.following() && awdl_air::same(election.master.a.sender,beacon.a.sender)) {
                if (!endorsedNs) ++counts.endorsed;
                endorsedNs = now;
            }
            const auto deadline = takeoverHoldNs+awdl_air::graceNs;
            // A timely family response gets the first live vote. A response that cannot
            // qualify its candidate does not renew the original deadline on every beacon.
            if (matching151Ns && !releasedNs && matching151Ns <= deadline &&
                (state == Entered || now < deadline)) {
                finish(Released151,matching151Ns);
                return Admission::Family;
            }

            auto &sender = election.trackFor(votes,beacon.a.sender);
            constexpr unsigned requiredVotes = awdl_air::acquireVotes;
            const bool early = !releasedNs && now < deadline;
            if (early) {
                const auto previous = sender;
                const auto *endorsed = endorsement(now);
                const bool qualified = election.observeTrack(beacon,gp2,now,sender,true,endorsed);
                const bool direct = !beacon.distance && awdl_air::same(beacon.a.sender,root);
                if (!endorsed || !direct || !qualified || previous.streak < requiredVotes ||
                    !awdl_air::same(previous.a.sender,root)) return Admission::Wait;
                sender = previous; // The release beacon still belongs to Election::observe.
            }
            if (!releasedNs) {
                releasedNs = now;
                const auto release = early ? ReleasedEndorsed : ReleasedTimeout;
                if (state == Released151) ++counts.events[release];
                else finish(release,now);
                state = release;
            }
            if (sender.seen && awdl_air::same(sender.a.sender,beacon.a.sender)) {
                auto &live = election.trackFor(election.peers,beacon.a.sender);
                if (sender.seen > live.seen || !awdl_air::same(live.a.sender,beacon.a.sender))
                    live = sender;
                sender = {};
            }
            return Admission::Air;
        }
    } takeoverHold;

    // Sample the advertised TLV 24 decision across window probes and publication.
    struct TreeCounters {
        static constexpr unsigned threeOrMore = 3;
        uint64_t gate[awdl_air::TreeView::Decisions]{}, voters[threeOrMore+1]{};
        uint64_t lastSample = 0;
        awdl_air::TreeView::Decision previous = awdl_air::TreeView::AllowedNoEvidence;

        // Record each hypothetical PSF/MIF veto on its edge and sample the vote population once a second.
        void record(awdl_air::TreeView::Assessment assessment, uint64_t now) {
            if (assessment.wouldRefuse() && assessment.decision != previous) ++gate[assessment.decision];
            previous = assessment.decision;
            if (lastSample && (now < lastSample || now-lastSample < awdl_air::TreeView::audibleNs)) return;
            lastSample = now;
            ++voters[assessment.voters < threeOrMore ? assessment.voters : threeOrMore];
            if (!assessment.wouldRefuse()) ++gate[assessment.decision];
        }
    };
    mutable TreeCounters treeCounters; // Diagnostics under the same peer lock as the vote table.

    // Sample the retired TLV 24 veto without granting or refusing any operation.
    void sampleTree(uint64_t now) const {
        treeCounters.record(treeView.assess(air.master.a.root,now),now);
    }

    uint64_t currentTreeRearmNs = 0; // Completed recovery on the followed tree.
    uint64_t silentResetEpoch = 0, silentResetGeneration = 0;
    uint64_t parentRelockNs = 0; // Vote one of the same transmitter's new tree.
    uint64_t driverSilencePost = 0; // First genuinely unanswered successor opening in this episode.
    // Park after G when the successor lacks TX evidence and the old-root rule holds.
    void parkSilentSuccessor(uint64_t now) {
        const bool oldRootAudible = lostRootHeardNs && now >= lostRootHeardNs &&
            now-lostRootHeardNs < awdl_air::rootAudibleNs;
        const auto &reply = report.currentReply();
        const auto posted = driverSilencePost ? driverSilencePost : reply.posted;
        if (!successorLossNs || silentSuccessorNs || !posted || reply.mask ||
            posted < successorLossNs || now < posted || now-posted < awdl_air::graceNs ||
            awdl_air::same(reply.inputs.root,lostRoot) ||
            (oldRootAudible && !takeoverSuccessor)) return;
        driverSilencePost = 0;
        silentSuccessorNs = report.lastSilentNs;
        ++silentParking[Entered];
        // The silence charge already doubled the delay. Only successor rounds cap at 30 s.
        constexpr unsigned capSeconds = 30;
        if (report.backoffSeconds > capSeconds) {
            report.backoffSeconds = capSeconds;
            report.backoffUntilNs = silentSuccessorNs+capSeconds*1000000000ULL;
        }
    }

    // Resume normal 41 admission on the first new family SET or the retry deadline.
    bool waitingForSuccessor(uint64_t now) {
        if (!silentSuccessorNs) return false;
        const auto offer = report.last151EntryNs;
        const auto sync = report.last117EntryNs;
        const bool newOffer = offer > silentSuccessorNs;
        const bool newSync = sync > silentSuccessorNs;
        if (!newOffer && !newSync && now < report.backoffUntilNs) return true;
        ParkingEvent cause = ReopenedBackoff;
        if (newOffer && (!newSync || offer <= sync) && offer <= report.backoffUntilNs) cause = Reopened151;
        else if (newSync && sync <= report.backoffUntilNs) cause = Reopened117;
        ++silentParking[cause];
        silentSuccessorNs = 0;
        report.backoffUntilNs = 0;
        return false;
    }
    uint64_t successorLossNs = 0, serviceEntryNs = 0;
    // Retain the suffix needed to distinguish 0, under 64 KiB and at least
    // 64 KiB of successful ifnet handoffs. Every delivered Ethernet frame includes its header.
    struct RecentDelivery {
        static constexpr unsigned threshold = 64*1024, capacity = threshold/14+1;
        uint64_t times[capacity]{};
        uint16_t sizes[capacity]{};
        unsigned head = 0, count = 0, bytes = 0;

        // Remove one timestamped Ethernet handoff from the oldest end of the suffix.
        void pop() {
            bytes -= sizes[head];
            head = (head+1)%capacity;
            --count;
        }
        // Record successful delivery only; later deliveries dominate any discarded prefix.
        void add(uint64_t now, unsigned length) {
            if (count == capacity) pop();
            const auto tail = (head+count)%capacity;
            times[tail] = now;
            sizes[tail] = uint16_t(length); // AWDL MSDUs are bounded below UINT16_MAX.
            bytes += sizes[tail];
            ++count;
        }
        // Classify the half-open trailing two-second interval at the actual election edge.
        unsigned bin(uint64_t now) {
            constexpr uint64_t intervalNs = 2000000000;
            while (count && now-times[head] >= intervalNs) pop();
            return bytes >= threshold ? 2 : unsigned(bytes != 0);
        }
    } recentDelivery;
    // Reset per-arm root aliases and RX history without copying the backing buffers.
    // Eight timestamps suffice for the saturated recent-change histogram.
    uint64_t rootTimes[8]{};
    unsigned nextRootTime = 0;
    // Report the most recent elected-root edge on the host uptime clock.
    uint64_t lastRootChange() const { return rootTimes[(nextRootTime+7)%8]; }
    // Count observed root edges in the trailing five seconds (saturating at eight).
    unsigned recentRoots(uint64_t now) const {
        unsigned count = 0;
        for (const auto stamp : rootTimes)
            if (stamp && now >= stamp && now-stamp < 5000000000ULL) ++count;
        return count;
    }
    void beginRootHistory() {
        report.dataEdges = {};
        memset(peerChangedCause,0,sizeof(peerChangedCause));
        memset(rootTimes,0,sizeof(rootTimes));
        nextRootTime = 0;
        report.aliasCount = report.selectedToken = 0;
        recentDelivery.head = recentDelivery.count = recentDelivery.bytes = 0;
        parentRelockNs = silentResetEpoch = 0;
        silence.boundary = silence.seconds = 0;
        silence.pendingPlan = silence.observedPlan = PlanTerm::Ok;
        driverSilencePost = 0;
        takeoverSuccessor = false;
    }
    // Record changes at election time, including reacquisition after the incumbent vanished.
    void selectedRoot(const uint8_t *root, bool takeover, uint64_t now) {
        if (report.selectedToken && awdl_air::same(report.selectedAddress,root)) return;
        const auto previousCount = report.aliasCount;
        const auto token = report.rootToken(root);
        if (!token) return;
        memcpy(report.selectedAddress,root,sizeof(report.selectedAddress));
        if (report.selectedToken && token != report.selectedToken) {
            const auto path = token <= previousCount ? awdl_report::Evidence::ReturningRoot :
                takeover ? awdl_report::Evidence::TakeoverRoot : awdl_report::Evidence::AfterLoss;
            // Attribute missing native templates to the actual elected-root edge.
            if (txTrial) report.evidence.wait151.begin(awdl_report::Wait151::RootChange, now);
            report.dataEdges.record(now,false);
            rootTimes[nextRootTime++%8] = now;
            ++report.evidence.rootChanges[path];
            ++report.evidence.dataAtChange[recentDelivery.bin(now)];
        }
        report.selectedToken = token;
    }
    bool takeoverSuccessor = false; // The displaced root may remain audible as a follower.
    uint8_t lostRoot[6]{};
    uint64_t passiveGeneration = 0, passiveEpoch = 0;
    uint8_t passiveRoot[6]{};
    // Bind successor SET 151 admission and direct transmitter evidence to this loss.
    void noteRootLoss(const uint8_t *root, uint64_t now) {
        stopDriverTx(awdl_report::Evidence::RootChange,now);
        if (successorLossNs && awdl_air::same(root,lostRoot)) return;
        report.dataEdges.record(now,false);
        memcpy(lostRoot,root,sizeof(lostRoot));
        successorLossNs = now;
        takeoverSuccessor = false;
        driverSilencePost = 0;
        takeoverOfferNs = 0;
        lostRootHeardNs = awdl_air::same(root,directRoot) ? directRootNs : 0;
        silentSuccessorNs = 0;
    }
    // Preserve proof of an owed 43 before the new PSF/MIF clock retires the planner.
    // The report owner posts it on the original VIF. An already closed grant has no further 43.
    void startTakeover(const uint8_t *previousRoot, uint64_t now, TakeoverHold::Path path) {
        noteRootLoss(previousRoot,now);
        takeoverSuccessor = true;
        ++takeoverHold.counts.no46[path];
        if (!report.announced || report.takeoverPending) return;
        report.takeoverPending = true;
        if (report.outstanding && shadow.finished && report.coveredClose(shadow.terminal))
            report.takeoverClose = shadow.terminal;
    }
    // Settle the original AW on its retained VIF before admitting a measured 41 on the successor.
    bool retireTakeoverReport(uint64_t now, uint32_t selfMetric, awdl_shadow::Payloads &payload) {
        const auto &window = report.takeoverClose;
        const bool close = report.coveredClose(window);
        if (close) {
            payload.build(window.target,uint32_t(window.opening),uint32_t(window.closing),window.beacons,report.root);
            report.close(window,now,selfMetric,awdl_report::CloseCause::Takeover);
        }
        if (report.announced && !close) report.dataEdges.record(now,true);
        report.retirePending41();
        report.announced = report.outstanding = false;
        report.resetAttempt(false);
        rootBeacons.detach();
        adoptService(now);
        return close;
    }
    // Bind presence recovery to the transmitter that earned this confirmed lock.
    const void *familyIfnet = nullptr; // Only the current AWDL ifnet can report peer departure.
    uint8_t confirmedSender[6]{};
    uint64_t presenceReset = 0, presenceLock = 0;
    bool recoveringPresence() const {
        return report.lastSilentNs && !report.evidence.confirmed &&
            (report.evidence.reason == awdl_report::FamilySilent ||
             (presenceReset == report.lastSilentNs && !report.evidence.reason));
    }
    bool silentPresence(uint64_t now) const {
        if (measuredSync(now)) return true;
        return recoveringPresence() && presenceLock && presenceLock == prediction.series.locks &&
            confirmed.arm == armEpoch && confirmed.generation == generation && confirmed.epoch == syncEpoch &&
            confirmed.withdrawals == report.evidence.withdrawals && awdl_air::same(confirmed.root,prediction.last.root) &&
            report.armOwned && !txPaused &&
            !clockProbeSince && !report.takeoverPending && !report.postingWithdrawal &&
            !relock.since && !prediction.rejectStreak && prediction.anchors == 3 &&
            awdl_air::same(confirmedSender,air.master.a.sender) &&
            profileCheck(now,confirmed.root,true) == awdl_report::Evidence::ProfileChecks;
    }
    void bindConfirmedPlan(uint32_t metric, const uint8_t *root, bool adopted) {
        memcpy(confirmedSender,air.master.a.sender,sizeof(confirmedSender));
        presenceReset = 0;
        presenceLock = prediction.series.locks;
        confirmed.plan = prediction.series.nativePlan;
        confirmed.transferable = true;
        confirmed.adopted = adopted;
        confirmed.fromLatest151 = false;
        confirmed.parentCarried = false;
        confirmed.measured = false;
        confirmed.arm = armEpoch;
        confirmed.generation = generation;
        confirmed.epoch = syncEpoch;
        confirmed.withdrawals = report.evidence.withdrawals;
        confirmed.lock = prediction.series.locks;
        confirmed.selfMetric = metric;
        memcpy(confirmed.root,root,sizeof(confirmed.root));
    }
    // Compare the accepted SET 151 election TLV with the measured PSF/MIF candidate.
    static awdl_report::Evidence::Adoption matchOffer(const uint8_t *tree, const awdl_prediction::Anchor &anchor,
                                                       uint32_t distance) {
        using Evidence = awdl_report::Evidence;
        if (!tree) return Evidence::No151;
        if (!awdl_air::same(tree,anchor.root) || !awdl_air::same(tree+6,anchor.sender) ||
            awdl_prediction::u32(tree+16) != distance+1) return Evidence::RootMismatch;
        if (awdl_prediction::u32(tree+20) != anchor.metric) return Evidence::Metric;
        const auto counter = awdl_prediction::u32(tree+12);
        constexpr unsigned counterTolerance = 8; // Maximum native lead in election-counter units.
        if (counter > anchor.counter && counter-anchor.counter > counterTolerance) return Evidence::Counter;
        return Evidence::Applied;
    }

    // Bind the native SET 151 to proved air timing. Only the report owner can retire its old VIF lease.
    bool adoptService(uint64_t now) {
        // A run ends at the first poll with a different result, even at an early gate.
        auto &wait = report.evidence.wait151;
        const auto previous = report.evidence.adoption[awdl_report::Evidence::No151];
        const bool applied = tryAdoptService(now);
        if (wait.runLength && report.evidence.adoption[awdl_report::Evidence::No151] == previous) {
            // An intervening profile gate ends the refusal run while the native offer is outstanding.
            if (serviceEntryNs < wait.since || (!resumeCounted && resumedOpening151(now)))
                wait.runLength = 0;
            else wait.finish(now);
        }
        return applied;
    }
    // Check successor service against the measured parent and the native offer for this opening.
    bool tryAdoptService(uint64_t now) {
        const auto &last = prediction.last;
        const bool passive = passiveGeneration && passiveGeneration+1 == generation &&
            passiveEpoch == syncEpoch && awdl_air::same(passiveRoot,last.root);
        const bool resumed = !resumeCounted && resumedOpening151(now);
        const bool successor = resumed || (successorLossNs && !awdl_air::same(lostRoot,last.root));
        if ((!passive && !successor) || !air.following() || !prediction.airManaged ||
            !rootProfileValid || prediction.anchors != 3 || !awdl_air::same(last.root,air.master.a.root)) return false;
        using E = awdl_report::Evidence;
        auto &bins = report.evidence.adoption;
        const bool settledLoss = successor && !report.announced && !report.outstanding &&
            report.evidence.withdrawn && report.evidence.reason == awdl_report::LockLost &&
            report.evidence.withdrawCause == awdl_report::WithdrawCause::Follows;
        sampleTree(now);
        const bool takeover = successor && takeoverSuccessor;
        if (takeover && (report.takeoverPending || confirmedContext() ||
            (report.lastSilentNs >= successorLossNs && serviceEntryNs <= report.lastSilentNs))) return false;
        if (waitingForSuccessor(now) || !reportRootAudible(last.root,now) ||
            report.withdraw || report.postingWithdrawal || (report.evidence.reason && !settledLoss) ||
            scanHold || air.localHold || !syncTxEnabled() || !nativeTiming || !nativePresence ||
            !awdl_tx::rootPlanHeader(prediction.series.nativePlan)) {
            if (successor) ++bins[E::Other];
            return false;
        }
        const auto *tree = mi.election151(sync151(now));
        const bool staleOffer = successor && serviceEntryNs <= successorLossNs &&
            (!takeoverOfferNs || serviceEntryNs != takeoverOfferNs);
        auto match = staleOffer ? E::No151 : matchOffer(tree,last,air.master.distance);
        if (resumed) match = E::Applied; // Root-dependent fields come from the checked air lock.
        auto &wait = report.evidence.wait151;
        bool retained = false;
        if (successor && match == E::No151 && wait.runLength && wait.runRoot == report.selectedToken &&
            wait.runOpen == report.evidence.opens && savedOpen == wait.runOpen &&
            savedLock == prediction.series.locks && savedArm == armEpoch && savedGeneration == generation &&
            savedEpoch == syncEpoch && savedEntryNs > successorLossNs &&
            savedEntryNs >= report.currentReply().posted) {
            const auto offer = dispatch151(now);
            if (offer.bytes == saved151 && offer.size) {
                const auto *savedTree = mi.election151(offer);
                if (matchOffer(savedTree,last,air.master.distance) == E::Applied) {
                    tree = savedTree;
                    match = E::Applied;
                    retained = true;
                }
            }
        }
        if (match != E::Applied) {
            if (successor && match == E::No151)
                wait.refused(report.selectedToken,report.evidence.opens,now,staleOffer ? 0 : !sync151(now).size ? 1 : 2);
            if (successor) ++bins[match];
            return false;
        }
        // A native offer confirms private service. No synthetic opening, close,
        // response, historical grant or native data gate is created here.
        if (report.announced && !awdl_air::same(report.root,last.root)) {
            if (successor) ++bins[E::Other];
            return false;
        }
        if (settledLoss) {
            ++reportResets[report.evidence.reason];
            report.resetAttempt(false);
            report.evidence.reason = awdl_report::Armed;
        }
        bindConfirmedPlan(awdl_prediction::u32(tree+24),last.root,true);
        confirmed.fromLatest151 = resumed;
        planPending = (takeover || resumed) && !report.announced;
        report.finishLiveTrips(now,true);
        if (!retained) remember151(now);
        if (!resumed) report.evidence.wait151.finish(now);
        if (successor && !resumed) ++bins[retained ? E::Retained : E::Applied];
        silentSuccessorNs = 0;
        passiveGeneration = 0;
        if (!takeover && !resumed) successorLossNs = 0;
        if (!resumed) {
            report.resetBackoff();
            report.usableElection();
        }
        return true;
    }
    uint64_t gapStart = 0, bridgeStart = 0, lastBridgeWindow = 0;
    uint16_t lastBridgeAw = 0;
    // Bound use of the old clock while three new votes accumulate.
    uint64_t clockProbeSince = 0;
    bool servedClock(const awdl_prediction::Anchor &next, uint64_t now) const {
        return confirmed.transferable && confirmedContext() && !report.withdraw &&
            !report.postingWithdrawal && !report.evidence.reason && rootAudible(now) && !air.localHold && sync151(now).size && layoutNs &&
            awdl_air::same(confirmed.root,next.root);
    }
    uint64_t dueSince = 0, phaseSince = 0;
    unsigned duePhase = awdl_shadow::Idle;
    bool reachedListen = false, stuckCounted = false;
    // Tests of "heard" use awdl_air::rootAudibleNs, one cycle.
    // Timers and bins of a second use awdl_air::secondNs.
    bool rootAudible(uint64_t now) const {
        const auto heard = air.lastHeard();
        return air.following() && heard && now >= heard && now-heard < awdl_air::rootAudibleNs;
    }
    // Retire the parent lock only on measured silence. RX can be newer than a queued pulse.
    bool rootSilenceEstablished(uint64_t now) const {
        return now >= air.lastHeard() && !rootAudible(now);
    }
    // Disarmed prediction and active election have different RX owners.
    uint64_t directRootNs = 0;
    uint8_t directRoot[6]{};
    bool reportRootAudible(const uint8_t *root, uint64_t now) const {
        if (txTrial) {
            if (!rootAudible(now) || !awdl_air::same(root,air.master.a.root)) return false;
            return awdl_air::same(root,air.master.a.sender) ||
                (air.master.streak >= awdl_air::acquireVotes && air.master.a.channelMask && now >= air.master.seen &&
                 now-air.master.seen < awdl_air::rootAudibleNs);
        }
        return prediction.anchors == 3 && !prediction.rejectStreak && prediction.observedNs &&
            now >= prediction.observedNs && now-prediction.observedNs < awdl_air::rootAudibleNs &&
            awdl_air::same(root,prediction.last.sender) && awdl_air::same(root,prediction.last.root);
    }
    enum class PlanTerm { ChannelsUnknown, Entries, Step, ParentSlot, NativeCount, NativeStep, NativeBlocker, ShadowBlocker, Ok };
    // Time completed PSF/MIF gaps independently of the report lifecycle.
    struct PresenceSilence {
        // Build is a refusal by the frame builder after the window was reserved.
        // ParentSleep is a second in which the parent was off 44 in every EAW: not a block.
        // RootRole is a second in which the family elected the Mac and we sent no sync frame.
        // New causes are appended so earlier bins keep their published index.
        enum Cause { Relock, Hold, Profile, Report, Plan, Shadow, Slot, Budget, Fence, Scan, Firmware, Other,
                     Build, ParentSleep, RootRole, Causes };
        // Attribution priority, independent of the published index. Lower ranks win a second.
        static unsigned rank(Cause cause) {
            switch (cause) {
            case Build: return 0;           // The exact refusing predicate after every gate passed.
            case ParentSleep: return Causes; // Only when nothing else refused in that second.
            case Other: return Causes+1;
            default: return 1+unsigned(cause);
            }
        }
        uint64_t blocked[Causes]{}, runs[Causes][4]{};
        uint64_t boundary = 0, seconds = 0;
        Cause observed = Other, running = Other;
        uint64_t planSeconds[unsigned(PlanTerm::Ok)]{};
        PlanTerm pendingPlan = PlanTerm::Ok, observedPlan = PlanTerm::Ok;
        // Seconds blocked by each build refusal. The prefix details come first;
        // the last bin is the root-role builder.
        static constexpr unsigned buildBins = unsigned(awdl_tx::Detail::Count)+1;
        static constexpr unsigned rootBuildBin = buildBins-1;
        uint64_t buildSeconds[buildBins]{};
        unsigned pendingBuild = buildBins, observedBuild = buildBins;
        // Seconds of the root role by the furthest step its sync frame reached. Their sum
        // is the RootRole bin.
        using RootBlock = awdl_tx::RootBlock;
        uint64_t rootSeconds[unsigned(RootBlock::Count)]{};
        RootBlock observedRoot = RootBlock::Unnamed;
        void noteBuildRefusal(unsigned bin) {
            if (bin < buildBins) pendingBuild = bin;
        }
        // Prefer a refusal on a served EAW to the ordinary sleep slots between sends.
        static void remember(PlanTerm &term, PlanTerm failure) {
            if (failure != PlanTerm::Ok && (term == PlanTerm::Ok || term == PlanTerm::ParentSlot))
                term = failure;
        }
        // Keep the active run in exactly one length bin, including in intermediate snapshots.
        static unsigned bin(uint64_t length) {
            return length < 2 ? 0 : length < 5 ? 1 : length < 15 ? 2 : 3;
        }
        // Account complete seconds since the last completion; a changed gate begins a new run.
        void sample(uint64_t now, bool active, bool completed, Cause cause,
                    RootBlock rootStep = RootBlock::Unnamed) {
            const auto plan = cause == Plan ? pendingPlan : PlanTerm::Ok;
            const auto build = cause == Build ? pendingBuild : buildBins;
            const auto root = cause == RootRole ? rootStep : RootBlock::Unnamed;
            pendingPlan = PlanTerm::Ok;
            pendingBuild = buildBins;
            if (!active || !boundary || now < boundary) {
                observedPlan = plan;
                observedBuild = build;
                observedRoot = root;
                boundary = active ? now : 0;
                seconds = 0;
                observed = cause;
                return;
            }
            const auto elapsed = (now-boundary)/awdl_air::secondNs;
            if (elapsed) {
                blocked[observed] += elapsed;
                if (observed == Plan && observedPlan != PlanTerm::Ok)
                    planSeconds[unsigned(observedPlan)] += elapsed;
                if (observed == Build && observedBuild < buildBins)
                    buildSeconds[observedBuild] += elapsed;
                if (observed == RootRole) rootSeconds[unsigned(observedRoot)] += elapsed;
                observedPlan = plan;
                observedBuild = build;
                observedRoot = root;
                if (seconds && running == observed) --runs[running][bin(seconds)];
                else seconds = 0;
                running = observed;
                seconds += elapsed;
                ++runs[running][bin(seconds)];
                boundary += elapsed*awdl_air::secondNs;
                observed = cause;
            }
            remember(observedPlan,plan);
            if (build < buildBins) observedBuild = build;
            if (awdl_tx::furtherRootBlock(root,observedRoot)) observedRoot = root;
            if (rank(cause) < rank(observed)) observed = cause;
            if (completed) {
                boundary = now; seconds = 0; observed = Other;
                observedPlan = PlanTerm::Ok; observedBuild = buildBins;
                observedRoot = RootBlock::Unnamed;
            }
        }
    } silence;
    // Use the first failed private presence admission predicate, in diagnostic priority order.
    PresenceSilence::Cause blocker(uint64_t now, uint64_t rejects, bool budget,
                                  bool fence, bool scanning, bool firmware, bool buildRefused = false) const {
        using Cause = PresenceSilence;
        using Reject = awdl_session::WindowReject;
        const auto refused = [rejects](Reject why) { return (rejects & (uint64_t(1)<<unsigned(why))) != 0; };
        // A reserved window refused by the builder names its own predicate.
        if (buildRefused) return Cause::Build;
        if (relock.since || parentRelockNs || clockProbeSince) return Cause::Relock;
        if (scanning) return Cause::Scan;
        if (firmware || refused(Reject::ClockRead) || refused(Reject::ClockEpoch)) return Cause::Firmware;
        // While the family elects the Mac there is no parent. A silent second that no
        // relock, scan or firmware condition explains is the root role's own.
        if (familyElectsSelf()) return Cause::RootRole;
        if (takeoverHold.takeoverHoldNs && !rootProfileValid) return Cause::Hold;
        if (!rootProfileValid || refused(Reject::RootProfile)) return Cause::Profile;
        if ((!report.evidence.confirmed && !mayBridge(now)) || refused(Reject::ReportEvidence) ||
            refused(Reject::TemplateInvalid) || refused(Reject::FollowLock)) return Cause::Report;
        if (refused(Reject::ReportPlan)) return Cause::Plan;
        if (refused(Reject::OpeningGuard)) return Cause::Shadow;
        if (refused(Reject::UnservedSlot) || refused(Reject::Session) || refused(Reject::PlanWait) ||
            refused(Reject::PlanSkip) || refused(Reject::AdvertisedRepeat)) return Cause::Slot;
        if (budget && refused(Reject::Reserve)) return Cause::Budget;
        if (fence) return Cause::Fence;
        if (scanning) return Cause::Scan;
        if (firmware || refused(Reject::ClockRead) || refused(Reject::ClockEpoch)) return Cause::Firmware;
        // EAWs in which the parent was off 44 are ordinary sleep, not a block.
        if (refused(Reject::ParentSleep)) return Cause::ParentSleep;
        return Cause::Other;
    }
    // Keep the original audible-root histogram alongside the arm-wide silence accounting.
    void sampleGap(uint64_t now, bool sent) {
        if (sent) silence.sample(now,txTrial && (air.following() || familyElectsSelf()),true,PresenceSilence::Other);
        report.sampleFamilyStall(now,txTrial && rootAudible(now),air.master.a.root);
        if (!txTrial || !rootAudible(now)) { gapStart = 0; return; }
        if (!gapStart || now < gapStart) gapStart = now;
        const auto elapsed = now-gapStart;
        auto &evidence = report.evidence;
        if (elapsed/1000000 > evidence.txGapMax) evidence.txGapMax = elapsed/1000000;
        if (sent) {
            ++evidence.txGapMs[elapsed < 250000000 ? 0 : elapsed < 1000000000 ? 1 :
                elapsed < awdl_air::graceNs ? 2 : elapsed < 10000000000ULL ? 3 : 4];
            gapStart = now;
        }
    }
    void sampleDue(bool due, uint64_t now, bool listening = false) {
        if (!due) { dueSince = 0; return; }
        if (!dueSince || duePhase != unsigned(shadow.phase)) {
            phaseSince = now;
            duePhase = shadow.phase;
            stuckCounted = false;
        }
        if (!dueSince) { dueSince = now; reachedListen = false; }
        if (listening && !reachedListen) {
            const uint64_t elapsed = now-dueSince;
            const uint64_t aw = awdl_tx::LocalTimeline::awUs*1000;
            ++report.evidence.dueToListenMs[elapsed < aw ? 0 : elapsed <= 2*aw ? 1 :
                elapsed < 100000000 ? 2 : elapsed < 1000000000 ? 3 : 4];
            reachedListen = true;
        }
        if (!stuckCounted && duePhase <= awdl_shadow::Planned && now-phaseSince > 1000000000ULL) {
            ++report.evidence.plannerStuck[duePhase];
            stuckCounted = true;
        }
    }
    // Identify the first stale binding of a confirmed AWDL report.
    enum class ContextTerm { NoLock, Arm, Generation, SyncEpoch, Withdrawals, SeriesLock, AirRoot, PredictionRoot, Ok };
    struct PresenceDiagnostics {
        uint64_t context[unsigned(ContextTerm::Ok)]{}, source[3]{}, duringReset = 0;
    } presenceDiagnostics;
    // Compare each private cache witness to its live arm, report and air clock.
    ContextTerm contextTerm() const {
        if (!confirmed.lock) return ContextTerm::NoLock;
        if (confirmed.arm != armEpoch) return ContextTerm::Arm;
        if (confirmed.generation != generation) return ContextTerm::Generation;
        if (confirmed.epoch != syncEpoch) return ContextTerm::SyncEpoch;
        if (confirmed.withdrawals != report.evidence.withdrawals) return ContextTerm::Withdrawals;
        if (confirmed.lock != prediction.series.locks) return ContextTerm::SeriesLock;
        if (!awdl_air::same(confirmed.root,air.master.a.root)) return ContextTerm::AirRoot;
        if (!awdl_air::same(confirmed.root,prediction.last.root)) return ContextTerm::PredictionRoot;
        return ContextTerm::Ok;
    }
    bool confirmedContext() const {
        return contextTerm() == ContextTerm::Ok;
    }
    // Native adoption supplies service confirmation only. The first measured
    // window still runs every bridge, slot, beacon and publication check.
    bool adoptedService(uint64_t now) const {
        return confirmed.adopted && (!confirmed.fromLatest151 || resumeCounted) && confirmedContext() && !report.withdraw && !report.evidence.reason &&
            !report.postingWithdrawal && !scanHold && !air.localHold && rootProfileValid &&
            prediction.anchors == 3 && !prediction.rejectStreak && sync151(now).size && layoutNs &&
            reportRootAudible(confirmed.root,now);
    }
    bool txTransition(uint64_t now) const {
        if (report.driverConfirmed && !driverProfile(now)) return true;
        const bool regular = report.evidence.confirmed || (confirmed.measured && adoptedService(now));
        return clockProbeSince || !regular || report.outstanding || report.awaiting || planPending ||
            report.liveTripNs || report.familyWaitDue(now) || !layoutNs || !sync151(now).size;
    }
    bool mayBridge(uint64_t now) const {
        return (!report.driverConfirmed || driverProfile(now)) &&
            txMode() == awdl_tx::Mode::Follower && rootAudible(now) && confirmedContext() &&
            (!confirmed.adopted || adoptedService(now)) &&
            (!clockProbeSince || (now >= clockProbeSince && now-clockProbeSince < awdl_air::graceNs)) &&
            nativeEnabled && syncRequested && rootProfileValid && !scanHold && !air.localHold &&
            !report.postingWithdrawal && !report.evidence.reason && prediction.anchors == 3 &&
            !prediction.rejectStreak && (confirmed.adopted || mi.current(dispatch151(now),miLock(now)));
    }
    const awdl_prediction::NativePlan &txPlan(uint64_t now) const {
        return txTransition(now) ? confirmed.plan : prediction.series.nativePlan;
    }
    uint16_t txSlots(uint32_t target, uint64_t now) const {
        if (recoveringPresence()) return 0;
        if (!txTransition(now)) return (follows() || adoptedService(now)) && reportPlan(target) ? followerGrantSlots(target) : 0;
        if (!mayBridge(now) || shadowBlockers(target,true) || !prediction.last.channelsKnown ||
            prediction.last.entries != 16 || prediction.last.step != 3) return 0;
        const uint16_t slots = awdl_tx::servedSlots(confirmed.plan) & prediction.last.channelMask;
        return slots & (1u << ((target/4)%16)) ? slots : 0;
    }
    // Only PSF/MIF may use the measured root EAW beyond the family slot map.
    enum PresenceFailure { Context, ProfileMissing, Probe, TripPending, Takeover, ReportMissing,
                           InvalidPlan, Mask, Shadow, PresenceFailures };
    uint64_t presenceFailures[PresenceFailures]{};
    // Count the first failed admission term for the measured 802.11 presence slot.
    uint16_t refusePresence(PresenceFailure failure) {
        ++presenceFailures[failure];
        return 0;
    }
    // A verified live 41/43 on this lock supplies its own presence witness after the cache was retired.
    bool announcedPresence() const {
        const auto &reply = report.currentReply();
        const auto &opening = report.evidence.posts[report.openIndex%64];
        return report.armOwned && report.announced && report.evidence.confirmed && !report.evidence.reason &&
            !report.withdraw && !report.postingWithdrawal && !report.outstanding && !report.awaiting &&
            reply.posted && reply.generation == generation && reply.epoch == syncEpoch &&
            opening.verdict == awdl_report::Verified && opening.returnBoundUs < awdl_shadow::guard &&
            follows() && awdl_air::same(report.root,air.master.a.root);
    }
    // Admit a covered PSF/MIF on the parent's current plan, including a carried service.
    uint16_t presenceSlots(uint32_t target, uint64_t now) {
        const bool silent = silentPresence(now);
        const auto normal = silent ? 0 : txSlots(target,now);
        if (normal) return normal;
        const bool replacingPlan = (planPending && planReopenLock == confirmed.lock) ||
            (report.currentReply().planReplacement && report.currentReply().inputs.lock == confirmed.lock);
        const auto context = contextTerm();
        if (!silent && context != ContextTerm::Ok && !announcedPresence()) {
            ++presenceDiagnostics.context[unsigned(context)];
            return refusePresence(Context);
        }
        const bool carried = confirmed.parentCarried && mayBridge(now);
        const auto *checkedRoot = silent || carried ? confirmed.root : nullptr;
        if (silent && measuredSync(now)) checkedRoot = prediction.last.root;
        if (profileCheck(now,checkedRoot,silent) != awdl_report::Evidence::ProfileChecks)
            return refusePresence(ProfileMissing);
        if (clockProbeSince) return refusePresence(Probe);
        if (report.liveTripNs && !silent) return refusePresence(TripPending);
        if (report.takeoverPending && !carried) return refusePresence(Takeover);
        if (!silent && ((!report.evidence.confirmed && !replacingPlan && !carried && !report.driverConfirmed) ||
            (txTransition(now) && !mayBridge(now)))) return refusePresence(ReportMissing);
        const auto &anchor = prediction.last;
        const auto mask = air.master.a.channelMask;
        if (!anchor.channelsKnown || anchor.entries != 16 || anchor.step != 3) return refusePresence(InvalidPlan);
        // Only disagreement is a plan failure. Off-channel slots grant no presence.
        if (anchor.channelMask != mask || !mask) return refusePresence(Mask);
        if (!(mask & (1u << ((target/4)%16)))) return 0;
        if (shadowBlockers(target,true)) return refusePresence(Shadow);
        return mask;
    }
    void sampleBridge(uint64_t now, bool active) {
        if (active && !bridgeStart) bridgeStart = now;
        if (!active && bridgeStart) {
            ++report.evidence.bridgeMs[awdl_report::State::waitBin(now-bridgeStart)];
            bridgeStart = lastBridgeWindow = 0;
        }
    }
    bool planPending = false, reopeningStaleReport = false;
    // Permission is tied to the posted 41 and its original confirmed lock.
    uint64_t planReopenLock = 0;
    void replaceReportPlan(PlanDecision cause) {
        planReopenLock = cause == Disjoint && confirmedContext() &&
            (report.evidence.confirmed || (planPending && planReopenLock == confirmed.lock) ||
             (report.currentReply().planReplacement && report.currentReply().inputs.lock == confirmed.lock))
            ? confirmed.lock : 0;
        if (report.driverConfirmed && !planReopenLock)
            stopDriverTx(awdl_report::Evidence::Profile,armClock ? armClock() : report.driverConfirmed);
        stale = {};
        ++planDecisions[cause];
        if (planPending) ++planDecisions[Coalesced];
        planPending = true;
        skipDriverOpening();
        report.evidence.confirmed = report.driverConfirmed != 0;
    }
    // Distinguish both reasons for retaining the current opening.
    bool planOpeningGrace(uint64_t lock, uint64_t now) const {
        return lastPlanLock == lock && lastPlanOpenNs &&
            (now < lastPlanOpenNs || now-lastPlanOpenNs < awdl_air::graceNs);
    }
    void sampleOpeningFollow(uint64_t now) {
        const uint64_t following = (txTrial || AWDL_T1_REPORT_ONLY) && air.following() ? air.since : 0;
        auto &opening = report.evidence.opening;
        if (following != opening.followSince) opening.restart(following,now);
    }
    uint32_t bootstrapReasons[awdl_session::BootstrapReasons]{}; // Across arm replacements.
    uint8_t reportSender[6]{}; // Private witness for comparing report and air locks.
    // The first term that keeps the follow lock closed, in the order follows() and the
    // relation test them. Equal serials with another failed term have no ordering.
    enum FollowLockTerm { LockNotFollowing, LockLifetime, LockNoReport, LockAnchors, LockRejectStreak,
                          LockAirManaged, LockSender, LockRoot, LockOlder, LockNewer, LockOther, FollowLockTerms };
    FollowLockTerm followLockTerm() const {
        if (!air.following()) return LockNotFollowing;
        if (!report.window.lock) return LockNoReport;
        if (generation != report.lifetime) return LockLifetime;
        if (prediction.anchors != 3) return LockAnchors;
        if (prediction.rejectStreak) return LockRejectStreak;
        if (!prediction.airManaged) return LockAirManaged;
        if (!awdl_air::same(reportSender,air.master.a.sender)) return LockSender;
        if (!awdl_air::same(report.root,air.master.a.root) || memcmp(prediction.last.root,report.root,6)) return LockRoot;
        if (report.window.lock < prediction.series.locks) return LockOlder;
        if (report.window.lock > prediction.series.locks) return LockNewer;
        return LockOther;
    }
    unsigned followLockRelation() const {
        if (!air.following() || generation != report.lifetime || !report.window.lock ||
            prediction.anchors != 3 || !prediction.airManaged ||
            !awdl_air::same(reportSender,air.master.a.sender) ||
            !awdl_air::same(report.root,air.master.a.root)) return 2;
        if (report.window.lock < prediction.series.locks) return 0;
        if (report.window.lock > prediction.series.locks) return 1;
        return 2; // Equal serials with a failed follows() predicate have no ordering.
    }
    bool needsPlanOpening(uint64_t lock, uint64_t now) const {
        if (report.driverConfirmed) return now >= report.nextDriver41;
        if (adoptedService(now) && !planPending &&
            (awdl_tx::servedSlots(confirmed.plan) & prediction.last.channelMask) && !report.announced) return false;
        if (lastPlanLock != lock || !lastPlanOpenNs) return true;
        if (planOpeningGrace(lock,now)) return false;
        return planPending || !report.announced || !report.evidence.confirmed || staleOpening(lock,now);
    }
    bool localProfileProbe = false;
    void pauseProfile(uint64_t now, awdl_report::Evidence::DriverEnd reason = awdl_report::Evidence::Profile) {
        stopDriverTx(reason,now);
        confirmed.lock = 0;
        silentSuccessorNs = 0;
        successorLossNs = passiveGeneration = 0;
        air.pauseBegan = now;
        air.resumed = 0;
        air.resumeTrack = rootProfileValid && air.following();
        if (!air.resumeTrack && air.following()) air.resetMasterTrack();
        invalidateProfile(now);
    }
    void resumeProfile(Profile::Origin origin, uint64_t now) {
        if (origin == Profile::Local && !localProfileProbe && air.following()) {
            // RX continued through the held-frame quarantine. Preserve a fresh
            // incumbent clock for the next beacon without discounting any silence.
            air.pauseBegan = now;
            air.resumeTrack = now >= air.master.seen && now-air.master.seen < awdl_air::graceNs;
            air.resumed = air.resumeTrack ? now : 0;
            air.awaitingRelock = true;
        } else if (origin == Profile::Scan || localProfileProbe) {
            air.endProfilePause(now);
            // Keep the total invalid-age metric. Only runnable acquisition time
            // counts towards resetting an incumbent after a supervised scan.
            if (air.resumeTrack && !rootProfileValid) profile.lastReset = now;
        }
        profile.waiting[origin] = now;
        if (rootProfileValid) profile.recovered(now);
    }
    // A covered close may still be confirmed across a same-root clock reset.
    // An unfinished grant loses its proof and cannot supply a 43.
    void retireLock(uint64_t now) {
        clockProbeSince = 0;
        confirmed.lock = 0;
        clearDeferredMi(Dropped);
        stale = {};
        const auto &reply = report.currentReply();
        if (report.evidence.confirmed && !planPending && reply.mask == 3 && now < reply.deadline)
            report.awaiting = true;
        if (!report.awaiting || report.outstanding) skipDriverOpening();
        report.evidence.confirmed = nativeDataGate = false;
        shadow.revoke();
    }
    void checkProfile(uint64_t now) {
        if (rootProfileValid) return;
        profile.invalid(now);
        if (txPaused || scanHold || air.localHold || reason != Armed || demandTrip || report.withdraw ||
            !air.following() || now < air.lastHeard() || now-air.lastHeard() >= awdl_air::rootAudibleNs ||
            profile.age(now) <= 2000000000ULL ||
            (profile.lastReset && now-profile.lastReset <= 2000000000ULL)) return;
        ++profile.watchdog;
        profile.lastReset = now;
        nonRootFloorNs = now;
        opening151FloorNs = now;
        air.resetMasterTrack();
        retireLock(now);
        prediction.lose(awdl_prediction::Lifetime,now,awdl_prediction::ProfileReset);
        strongAnchors = 0;
    }
    bool nativeDataGate = false, missingView = false;
    // Keep accepted native inputs distinct from the manager's RX/data gate.
    uint64_t roleGeneration = 0, roleEpoch = 0, roleNs = 0, layoutNs = 0;
    uint8_t familyRole[24]{};
    uint64_t confirmDriver = 0, confirmFamilyAgrees = 0;
    void acceptedRole(const uint8_t *d, uint64_t now, uint64_t entryNs = 0) {
        report.observeReply(now,generation,syncEpoch,1,entryNs);
        report.nativeResponse(now,false);
        if (!roleNs || roleGeneration != generation || roleEpoch != syncEpoch) roleNs = now;
        memcpy(familyRole,d,sizeof(familyRole));
        roleGeneration = generation;
        roleEpoch = syncEpoch;
    }
    bool driverSyncRequested() const {
        return txMode() == awdl_tx::Mode::Follower && syncRequested && syncEpoch &&
            !report.evidence.reason && !report.postingWithdrawal;
    }
    void invalidateDriverEvidence(uint64_t now) {
        stopDriverTx(awdl_report::Evidence::Profile,now);
        if (txTrial && report.announced && !report.withdraw && report.evidence.confirmed) {
            report.evidence.confirmed = false;
            report.awaiting = true;
            report.closedNs = now;
            report.latestReplyLate = false;
        }
    }
    // Check the selected PSF/MIF sender and its tree before using its clock for private TX.
    awdl_report::Evidence::ProfileCheck profileCheck(uint64_t now, const uint8_t *openingRoot = nullptr, bool silent = false) const {
        using Check = awdl_report::Evidence;
        const auto &parent = air.master;
        constexpr unsigned requiredVotes = awdl_air::acquireVotes;
        if (!air.following()) return Check::NoMaster;
        if (now < parent.seen || now-parent.seen >= awdl_air::rootAudibleNs) return Check::StaleParent;
        if (parent.streak < requiredVotes) return Check::ParentVotes;
        if (!parent.a.channelMask) return Check::ParentMask;
        if (!awdl_air::same(openingRoot ? openingRoot : report.root,parent.a.root)) return Check::ParentRoot;
        if (!syncTxEnabled() || !nativeTiming || !nativePresence) return Check::NativeProfile;
        if (!rootProfileValid || !prediction.airManaged ||
            !awdl_tx::rootPlanHeader(prediction.series.nativePlan)) return Check::PlanProfile;
        if ((report.withdraw && !(silent && report.pendingCause == awdl_report::WithdrawCause::FamilySilent)) ||
            report.postingWithdrawal || (!openingRoot && (!report.announced || !follows())))
            return Check::ReportProfile;
        if (air.localHold || reason != Armed || demandTrip || !layoutNs || !sync151(now).size)
            return Check::OtherProfile;
        return Check::ProfileChecks;
    }
    // Keep all private confirmation and publication gates on the same checked parent.
    bool driverProfile(uint64_t now) const {
        return profileCheck(now) == awdl_report::Evidence::ProfileChecks;
    }
    // End private confirmation without withdrawing the native VIF. A lost witness retires silently.
    void stopDriverTx(awdl_report::Evidence::DriverEnd cause, uint64_t now) {
        if (!report.driverConfirmed) return;
        report.endDriver(cause,now);
        confirmed.lock = 0;
        report.evidence.confirmed = false;
        if ((cause == awdl_report::Evidence::Profile || cause == awdl_report::Evidence::NativeOff) &&
            report.announced && !report.withdraw && !report.takeoverPending)
            familySilent(now);
    }
    // After G, a covered successor 41 can run on air timing while awaiting a native SET.
    bool serviceFamilyWait(uint64_t now, bool healthy, bool managerSynced = false) {
        auto &r = report;
        if (r.driverConfirmed) {
            if (!managerSynced) stopDriverTx(awdl_report::Evidence::NativeOff,now);
            else if (!healthy || !driverProfile(now)) stopDriverTx(awdl_report::Evidence::Profile,now);
            return false;
        }
        if (!r.familyWaitDue(now)) return false;
        const auto &reply = r.currentReply();
        const bool successor = successorLossNs && reply.posted >= successorLossNs &&
            !awdl_air::same(r.root,lostRoot);
        const bool samePlanRoot = reply.planReplacement && confirmedContext() && reply.inputs.lock == confirmed.lock;
        const bool unanswered = !reply.mask && reply.generation == generation && reply.epoch == syncEpoch &&
            !r.evidence.reason && !r.takeoverPending && now >= reply.posted && now-reply.posted >= awdl_air::graceNs;
        const bool parentSuccessor = reply.parentSuccessor && awdl_air::same(reply.inputs.root,air.master.a.root);
        if ((successor || parentSuccessor || samePlanRoot || reply.currentTreeRecovery) && unanswered) {
            const auto &post = r.evidence.posts[r.openIndex%64];
            auto check = profileCheck(now);
            if (!managerSynced && check == awdl_report::Evidence::ProfileChecks)
                check = awdl_report::Evidence::NativeProfile;
            if (check != awdl_report::Evidence::ProfileChecks) ++r.evidence.profileFail[check];
            if (healthy && check == awdl_report::Evidence::ProfileChecks &&
                post.returnBoundUs < awdl_shadow::guard) {
                if (!samePlanRoot) driverSilencePost = reply.posted;
                r.driverConfirmed = now;
                if (samePlanRoot) ++r.evidence.planDriverConfirmed;
                else ++r.evidence.driverEntries;
                r.scheduleDriver41(now);
                r.awaiting = false;
                r.evidence.confirmed = r.evidence.syncConsistent = true;
                bindConfirmedPlan(post.metrics.self41,r.root,false);
                remember151(now);
                return false;
            }
            ++r.familySilentAtG;
            familySilent(now);
            return false;
        }
        const bool audible = air.following() && now >= air.lastHeard() &&
            now-air.lastHeard() < awdl_air::rootAudibleNs;
        // Existing scan, loss and station owners retain their withdrawal policy.
        if (!healthy || !audible || txPaused || scanHold || air.localHold) return false;
        if (now-r.pending41[0] < awdl_air::graceNs) return true;
        ++r.familySilentAtG;
        familySilent(now);
        return false;
    }
    void saveConfirmedPlan(uint64_t now) {
        const auto &post = report.evidence.posts[report.openIndex%64];
        if (report.outstanding || report.awaiting || !report.evidence.confirmed ||
            !follows() || post.verdict != awdl_report::Verified || post.returnBoundUs >= awdl_shadow::guard) return;
        sampleBridge(now,false);
        bindConfirmedPlan(post.metrics.self41,report.root,false);
        if (successorLossNs && !awdl_air::same(report.root,lostRoot) && report.currentReply().mask) {
            successorLossNs = 0;
            takeoverSuccessor = false;
        }
        savedSize = 0;
        remember151(now);
    }
    void confirmDriverReport(uint64_t now, unsigned firmware, unsigned syncState) {
        auto &r = report;
        using E = awdl_report::Evidence;
        auto &evidence = r.evidence;
        if (r.driverConfirmed && (!nativeEnabled || syncState != 2)) {
            stopDriverTx(E::NativeOff,now);
            return;
        }
        if (!r.awaiting && !evidence.confirmed) return;
        const auto &reply = r.currentReply();
        const auto deadline = r.latestReplyLate ? reply.posted+awdl_air::graceNs :
            r.closedNs+awdl_report::responseNs;
        const bool follower = txMode() == awdl_tx::Mode::Follower;
        const bool sync = syncRequested && syncEpoch && nativeTiming && nativePresence &&
            (syncState == 0 || syncState == 2);
        const bool plan = awdl_tx::rootPlanHeader(prediction.series.nativePlan);
        const bool session = r.lifetime == generation && reply.epoch == syncEpoch;
        const bool root = awdl_air::same(r.root,air.master.a.root);
        const bool sameLock = follows();
        if (r.awaiting && confirmed.adopted && confirmedContext() && root && sameLock && follower &&
            session && sync && plan && firmware == r.window.generation && !r.outstanding &&
            r.announced && !r.withdraw && !evidence.reason && sync151(now).size) {
            r.awaiting = false;
            evidence.syncConsistent = evidence.confirmed = true;
            ++evidence.confirmedOpenings;
            saveConfirmedPlan(now);
            return;
        }
        if (!r.awaiting) {
            if (!r.announced || r.withdraw || evidence.reason || !root || !sameLock ||
                !follower || firmware != r.window.generation) return;
            // A real answer may follow the cached confirmation of the successor's covered 43.
            if (successorLossNs && reply.mask && !awdl_air::same(r.root,lostRoot)) {
                successorLossNs = 0;
                takeoverSuccessor = false;
            }
            evidence.syncConsistent = sync;
            if (!sync || !plan) r.trip(!sync ? awdl_report::FamilySync : awdl_report::FamilyPlan);
            return;
        }
        const auto *tree = mi.election151(reopeningStaleReport ? sync151(now) : current151());
        const bool treeRoot = tree && awdl_air::same(tree,r.root);
        const bool seenRole = roleNs && roleGeneration == generation && roleEpoch == syncEpoch;
        const bool pair = reply.mask == 3;
        // Only a real, root-matched answer can cross a lock revision.
        // Cached evidence still uses the original lock and the family-view policy.
        const bool bridged = !r.outstanding && pair && treeRoot && reply.matchingTree;
        uint32_t failed = 0;
        auto term = [&](E::Term which, bool bad) { if (bad) failed |= 1u << which; };
        term(E::Follows,!sameLock);
        term(E::Firmware,firmware != r.window.generation);
        term(E::Mode,!follower);
        term(E::MasterRoot,!root);
        term(E::Sync,!sync);
        term(E::Plan,!plan);
        term(E::Seen134,!seenRole);
        term(E::NoRole,!roleNs);
        term(E::RoleGeneration,roleGeneration != generation);
        term(E::RoleEpoch,roleEpoch != syncEpoch);
        term(E::Tree,!tree);
        term(E::RoleDeadline,roleNs >= deadline);
        term(E::LayoutDeadline,layoutNs >= deadline);
        term(E::Session,!session);
        term(E::OpeningPair,!sameLock && !pair);
        term(E::TreeRoot,!sameLock && !(treeRoot && reply.matchingTree));
        auto count = [&](auto &bins) {
            for (unsigned i = 0; i < sizeof(bins)/sizeof(bins[0]); ++i)
                if (failed & (1u << i)) ++bins[i];
        };
        if (!r.announced || r.withdraw || evidence.reason) {
            term(E::Announcement,!r.announced);
            term(E::Withdrawal,r.withdraw);
            term(E::Reason,evidence.reason);
            count(evidence.confirmEarly);
            return;
        }
        const bool bound = session && root && follower && firmware == r.window.generation &&
            (sameLock || bridged);
        if (bound) {
            evidence.syncConsistent = sync;
            if (!sync || !plan) {
                count(evidence.confirmEarly);
                count(evidence.confirmFail);
                return r.trip(!sync ? awdl_report::FamilySync : awdl_report::FamilyPlan);
            }
        }
        r.seen134 = seenRole;
        r.seen151 = tree != nullptr;
        evidence.first151 = tree && (!seenRole || layoutNs < roleNs);
        if (now < air.resumeMissUntil && !rootProfileValid && (!seenRole || !tree)) {
            term(E::Resume,true);
            count(evidence.confirmEarly);
            return;
        }
        if (!bound || !seenRole || !tree || roleNs >= deadline || layoutNs >= deadline) {
            if (now < deadline) { count(evidence.confirmEarly); return; }
            count(evidence.confirmFail);
            return familySilent(now);
        }
        evidence.parent134 = awdl_shadow::accept134(familyRole,sizeof(familyRole),air.master.a.sender,true);
        evidence.root151 = treeRoot;
        evidence.parent151 = awdl_air::same(tree+6,air.master.a.sender);
        evidence.hops151 = awdl_prediction::u32(tree+16) == air.master.distance+1;
        evidence.metric151 = awdl_prediction::u32(tree+20) == air.master.a.metric;
        if (bridged && !sameLock && prediction.anchors == 3 && !prediction.rejectStreak &&
            awdl_air::same(prediction.last.root,r.root)) r.confirmedLock = prediction.series.locks;
        ++confirmDriver;
        if (evidence.parent134 && evidence.root151 && evidence.parent151 && evidence.hops151 && evidence.metric151)
            ++confirmFamilyAgrees;
        r.awaiting = false;
        evidence.confirmed = true;
        ++evidence.confirmedOpenings;
        saveConfirmedPlan(now);
        r.finishLiveTrips(now,true);
    }
    void sampleFamilyView() {
        const bool missing = txTrial && air.following() && (templates.latest != 0 ||
            !mi.election151(current151()));
        if (missing && !missingView) ++air.familyMissing;
        missingView = missing;
    }
    void skipDriverOpening() {
        if (report.outstanding && !(report.takeoverPending && report.coveredClose(report.takeoverClose))) {
            auto &post = report.evidence.posts[report.openIndex%64];
            post.verdict = awdl_report::Failed;
            post.reason = awdl_report::Verification;
        }
        report.outstanding = report.awaiting = shadow.watch = shadow.finished = false;
    }
    bool dataReady() const {
        return !recoveringPresence() && txMode() == awdl_tx::Mode::Follower && nativeDataGate && nativeEnabled;
    }
    // Group data as root goes out in our own advertised slots while we transmit as root.
    bool rootGroupDataReady() const {
        return txMode() == awdl_tx::Mode::Root && nativeEnabled;
    }
    // Unicast data and replies need only that the family has AWDL enabled. The family
    // handed us the packet, so it wants it sent. The conditions of our own sync frame
    // (mode, family sync state, presence recovery, advertised plan) play no part.
    bool unicastGateOpen() const { return nativeEnabled; }
    // At raw MPDU ingress, a PSF/MIF naming another tree cannot prove
    // presence on the old tree. Other transmitter-bearing frames retain the presence rule.
    bool namesOtherTree(const uint8_t *frame, unsigned size, const uint8_t *root) const {
        if (size < 40 || frame[0] != 0xd0 || !(frame[4]&1)) return false; // Multicast management action.
        if (awdl_rx::classify(frame,size,nullptr,root,false,false,false).path != awdl_rx::Action ||
            !awdl_air::same(frame+16,configBssid)) return false;
        for (size_t offset = 40, limit = awdl_rx::actionHeaderLimit(frame,size); offset < limit;) { // classify validated every TLV extent.
            const auto length = awdl_prediction::u16(frame+offset+1);
            const auto *value = frame+offset+3;
            if ((frame[offset] == 24 && length == 40 && !awdl_air::same(value,root)) ||
                (frame[offset] == 5 && length == 21 && !awdl_air::same(value+5,root))) return true;
            offset += 3+length;
        }
        return false;
    }

    // Score the preceding silence before accepting a new presence sample.
    void observeMasterFrame(const uint8_t *frame, unsigned size, uint32_t gp2, uint64_t now) {
        if (!txTrial) return;
        if (successorLossNs && awdl_air::Election::transmittedBy(frame,size,lostRoot) &&
            !namesOtherTree(frame,size,lostRoot)) {
            lostRootHeardNs = now;
            if (!takeoverSuccessor) silentSuccessorNs = 0;
        }
        if (!air.fromMaster(frame,size,gp2,now) || namesOtherTree(frame,size,air.master.a.root)) return;
        if (rootSilenceEstablished(now)) { confirmed.lock = 0; gapStart = 0; }
        // The following covered RX step settles a pending hold after checking the PSF's tree.
        if (!takeoverHold.takeoverHoldNs) checkRootBeacons(now);
        if (air.following()) {
            air.heard(gp2,now);
            if (awdl_air::same(frame+10,air.master.a.root)) {
                directRootNs = now;
                memcpy(directRoot,frame+10,sizeof(directRoot));
            }
        }
    }
    // Retire the previous VIF opening and carry only private service across this parent's relock.
    void beginParentRelock(const awdl_air::Beacon &beacon, uint32_t gp2, uint64_t now) {
        const bool carry = confirmedContext() && confirmed.transferable && rootProfileValid &&
            syncTxEnabled() && layoutNs && sync151(now).size && !report.evidence.reason;
        const auto previousLock = confirmed.lock;
        if (takeoverHold.names(beacon.a.root)) {
            if (takeoverHold.state == TakeoverHold::Entered) takeoverHold.finish(TakeoverHold::ReleasedParent,now);
            else ++takeoverHold.counts.events[TakeoverHold::ReleasedParent];
        }
        startTakeover(air.master.a.root,now,TakeoverHold::Plain);
        takeoverHold.clear(now);
        air.observe(beacon,gp2,now);
        selectedRoot(beacon.a.root,true,now);
        clearDeferredMi(Dropped);
        shadow.revoke();
        prediction.endLock(awdl_prediction::RootChange,now);
        prediction.anchors = strongAnchors = 0;
        invalidateProfile(now);
        stale = {};
        parentRelockNs = now;
        if (carry) {
            // Ending the flap hold on the old root invalidated its lock. Carry its proved service only.
            confirmed.lock = previousLock;
            memcpy(confirmed.root,beacon.a.root,sizeof(confirmed.root));
        }
        else confirmed.lock = 0;
    }

    // Measure covered PSF/MIF election votes while the incumbent still owns TLV 24.
    void observeAir(const uint8_t *frame, size_t size, uint32_t gp2, uint64_t now,
                    const uint8_t *local) {
        if (rootSilenceEstablished(now)) { confirmed.lock = 0; gapStart = 0; }
        const bool checkHeld = takeoverHold.takeoverHoldNs != 0;
        if (!checkHeld) checkRootBeacons(now);
        // A local lock probe can receive while its producer is paused. A scan
        // only releases RX acquisition after the new covered session starts.
        if (scanHold) { ++profile.skips[Profile::ScanHeld]; return; }
        if (txPaused && !localProfileProbe) { ++profile.skips[Profile::Paused]; return; }
        if (reason != Armed) { ++profile.skips[Profile::Breaker]; return; }
        if (demandTrip) { ++profile.skips[Profile::Demand]; return; }
        if (report.withdraw || report.postingWithdrawal) { ++profile.skips[Profile::Withdrawal]; return; }
        awdl_air::Beacon b{};
        const bool decoded = b.decode(frame,size,local,configBssid,true);
        if (decoded && b.follower) {
            // Our own sync master now names us as its root. It can no longer be followed:
            // close its service at once, as for any frame of it that cannot be used.
            if (air.following() && awdl_air::same(b.a.sender,air.master.a.sender)) {
                takeoverHold.forgetSender(frame+10);
                air.invalidatePlan(frame+10,gp2);
                if (air.following() && !air.master.a.channelMask) invalidateProfile(now);
                releaseFollowingMaster(now);
            }
            // One of our own followers. It gives us its clock and plan, so that we can
            // answer it. Nothing below may see it: no vote, no master, no veto, no relock.
            air.observeFollower(b,gp2,now);
            return;
        }
        if (!decoded) {
            ++profile.skips[Profile::Decode];
            if (size >= 40 && !(frame[1]&8) && (frame[4]&1) && !memcmp(frame+16,configBssid,6) &&
                (frame[30] == 0 || frame[30] == 3)) {
                takeoverHold.forgetSender(frame+10);
                air.invalidatePlan(frame+10,gp2);
                if (air.following() && !air.master.a.channelMask) invalidateProfile(now);
            }
            return;
        }
        if (air.parentChangesTree(b,gp2,now)) {
            beginParentRelock(b,gp2,now);
            return;
        }
        if (checkHeld) {
            const auto *incumbent = report.announced ? report.root : air.master.a.root;
            if (!b.distance && awdl_air::same(b.a.sender,incumbent)) takeoverHold.selfBeaconNs = now;
            checkRootBeacons(now);
            if (report.withdraw || report.postingWithdrawal) return;
        }
        const bool hadMaster = air.following();
        const unsigned anchorSource = !hadMaster || awdl_air::same(b.a.sender,air.master.a.sender) ? 0 :
            awdl_air::same(b.a.root,air.master.a.root) ? 1 : 2;
        uint8_t incumbentRoot[6];
        memcpy(incumbentRoot,air.master.a.root,sizeof(incumbentRoot));
        const auto previous = air.revision;
        const auto previousMetric = air.master.a.metric;
        const bool served = servedClock(b.a,now);
        treeView.observe(b.a,now);
        const bool replacing = hadMaster && !awdl_air::same(incumbentRoot,b.a.root);
        bool offeredTakeover = false;
        if (replacing && awdl_air::same(b.a.sender,air.master.a.sender)) return;
        if (replacing) {
            sampleTree(now);
            if (takeoverHold.names(b.a.root) || (rootAudible(now) && b.a.metric >= previousMetric)) {
                const auto *offer = mi.election151(sync151(now));
                const bool matches = matchOffer(offer,b.a,b.distance) == awdl_report::Evidence::Applied;
                const auto admission = takeoverHold.admission(air,b,gp2,now,matches ? serviceEntryNs : 0);
                if (admission == TakeoverHold::Admission::Wait) return;
                offeredTakeover = admission == TakeoverHold::Admission::Family;
            }
        }
        if (!replacing) takeoverHold.forgetSender(b.a.sender);
        const auto *endorsedRoot = takeoverHold.endorsement(now);
        if (!air.observe(b,gp2,now,endorsedRoot)) {
            ++profile.skips[Profile::Election];
            if (!replacing && air.following() && awdl_air::same(b.a.sender,air.master.a.sender)) {
                const auto *track = air.peer(b.a.sender);
                // Only a served root may use its confirmed slots during the three votes.
                if (served && track && track->a.channelMask && track->clockStart != air.master.clockStart) {
                    if (!clockProbeSince) clockProbeSince = now;
                    return;
                }
                if (!track || track->clockStart != air.master.clockStart || track->streak < awdl_air::acquireVotes ||
                    track->planSince != air.master.planSince || !track->a.channelMask)
                    invalidateProfile(now);
            }
            return;
        }
        selectedRoot(b.a.root,replacing || takeoverSuccessor,now);
        if (takeoverHold.takeoverHoldNs && !replacing &&
            (previous != air.revision || previousMetric != air.master.a.metric)) takeoverHold.discardVotes();
        const bool endorsedSwitch = replacing && endorsedRoot && takeoverHold.names(b.a.root) &&
            previousMetric == b.a.metric;
        if (previous != air.revision) {
            // The endorsed sender may already have a measured continuous AW clock.
            // Use its actual origin for report re-arm stability on the successor.
            continuousLockNs = endorsedSwitch ? air.master.clockStart : now;
            if (!served && hadMaster && air.master.clockStart > opening151FloorNs) {
                opening151FloorNs = air.master.clockStart;
                if (!replacing && !parentRelockNs) nonRootFloorNs = opening151FloorNs;
            }
        }
        if (replacing) {
            if (endorsedSwitch) ++takeoverHold.counts.endorsedSwitches;
            auto path = TakeoverHold::Plain;
            if (offeredTakeover) path = TakeoverHold::Family151;
            else if (takeoverHold.names(b.a.root))
                path = takeoverHold.state == TakeoverHold::ReleasedEndorsed ? TakeoverHold::Endorsed : TakeoverHold::TimeoutPath;
            startTakeover(incumbentRoot,now,path);
            takeoverHold.clear(now);
            if (offeredTakeover) takeoverOfferNs = serviceEntryNs;
        }
        bridge151(b.a,gp2,now);
        if (previous != air.revision || prediction.anchors != 3) {
            if (report.announced && !awdl_air::same(report.root,b.a.root)) {
                if (!replacing && !report.takeoverPending) startTakeover(report.root,now,TakeoverHold::Plain);
                replaceReportPlan(ChangedLock);
            }
            const bool parentCarry = parentRelockNs && now >= parentRelockNs &&
                now-parentRelockNs < awdl_air::secondNs && !replacing && confirmed.lock &&
                confirmed.arm == armEpoch && confirmed.generation == generation && confirmed.epoch == syncEpoch &&
                confirmed.withdrawals == report.evidence.withdrawals && awdl_air::same(confirmed.root,b.a.root) &&
                syncTxEnabled() && layoutNs && sync151(now).size && !report.evidence.reason;
            if (parentCarry) {
                confirmed.lock = prediction.series.locks+1;
                confirmed.adopted = false;
                confirmed.parentCarried = true;
                planPending = true;
            } else if (served) {
                // The 43 in the historical opening already closed its proven grant.
                // Move only private admission. Keep its posted window immutable.
                clearDeferredMi(Dropped);
                stale = {};
                shadow.revoke();
                confirmed.lock = prediction.series.locks+1;
                lastPlanLock = confirmed.lock;
                if (report.evidence.confirmed) report.confirmedLock = confirmed.lock;
                if (report.outstanding) skipDriverOpening();
            } else retireLock(now);
            const auto cause = prediction.airManaged ? awdl_prediction::AirClockChange : awdl_prediction::AirAdoption;
            prediction.endLock(prediction.replacementCause(b.a,cause),now);
            prediction.lockedNs = now;
            ++prediction.series.locks;
            // The live air path bypasses observeRoot's legacy direct-lock recorder.
            // Bind only a direct, three-vote master to the newly proved clock.
            relock.directLock = awdl_air::same(b.a.sender,b.a.root) ? prediction.series.locks : 0;
            relock.firstGp2 = relock.directLock ? air.master.firstVoteGp2 : 0;
        }
        parentRelockNs = clockProbeSince = 0;
        prediction.airManaged = true;
        prediction.anchors = strongAnchors = 3;
        prediction.rejectStreak = 0;
        // Classify the accepted 802.11 anchor against the selected parent before replacing the prediction.
        ++presenceDiagnostics.source[anchorSource];
        prediction.last = b.a;
        prediction.maxAF = b.a.af;
        prediction.gp2 = gp2;
        prediction.observedNs = now;
        prediction.boundary = gp2+b.a.until;
        memcpy(syncProfile,b.sync.p,sizeof(syncProfile));
        memcpy(sequenceProfile,b.channels.p,sizeof(sequenceProfile));
        memcpy(rootBssid,frame+16,6);
        if (!rootProfileValid) profile.attemptInterval(now,true);
        rootProfileValid = true;
        profile.recovered(now);
        shadow.timeFollowing(armClock,now);
        report.observeAnchor(b.a);
        adoptService(now);
    }
    void countOutput(const uint8_t *header, size_t copied, size_t size) {
        if (txTrial) dataOutput.record(header,copied,size);
    }
    // Apple's RX model. A frame's transmitter is a data peer when it
    // is individual, not ours, and was recently heard in this VIF generation while the arm
    // is live. The followed tree, relock, txPaused and the TX mode play no part.
    // The caller checks the AWDL BSSID and the live arm of the private RX session.
    uint64_t knownDataPeer(const uint8_t *ta, const uint8_t *vif, uint64_t now) const {
        if (!txTrial || demandTrip || !ta || (ta[0]&1) || (vif && !memcmp(ta,vif,6))) return 0;
        return dataPeers.known(ta,generation,now);
    }
    bool txTrial = false, demandTrip = false, rootProfileValid = false;
    // Keep the family payload private and its diagnostics independently copyable.
    awdl_session::Relock relock;
    // Arm-scoped supervision, independent of the AP beacon audit.
    awdl_session::RootBeacons rootBeacons;
    uint64_t retryTimes[3]{};
    unsigned reportRetries = 0;
    bool retryPending = false, retryLimited = false;
    // Retire the vanished incumbent for successor acquisition on three covered PSF/MIF votes.
    void fallbackTakeover(uint64_t now) {
        startTakeover(air.master.a.root,now,TakeoverHold::Fallback);
        beginRelock(now,awdl_tx::ModeCause::LostFollowing);
        relock.finish(now,false);
        relock.heldReport = relock.skipPending = false;
        air.retire(now);
        retireLock(now);
        opening151FloorNs = now;
        invalidateProfile(now);
        prediction.lose(awdl_prediction::Silence,now);
        strongAnchors = 0;
        shadow.timeFollowing(nullptr,now);
        ++takeoverHold.counts.fallbackRelocks;
        takeoverHold.clear(now);
    }
    void checkRootBeacons(uint64_t now) {
        if (txTrial) {
            if (takeoverHold.fallbackDue(now) && air.following() && !relock.since && !relock.heldReport &&
                !relock.skipPending && !txPaused && !scanHold && !air.localHold && !report.withdraw &&
                !report.postingWithdrawal && !report.evidence.reason && reason == Armed && !demandTrip) {
                fallbackTakeover(now);
                return;
            }
            takeoverHold.expire(now);
            sampleStaleTime(now);
            refreshRetryLimit(now);
            checkProfile(now);
            // The bounded takeover owns loss until the switch, disappearance, or fallback.
            if (takeoverHold.takeoverHoldNs) return;
            const auto heard = air.lastHeard();
            const bool reportRoot = air.following() && awdl_air::same(air.master.a.root,report.root);
            if (!scanHold && air.lossCause(now)) noteRootLoss(air.master.a.root,now);
            if (!scanHold && air.expire(now)) {
                forgetLostMaster(now);
                if (report.announced && !report.withdraw) {
                    ++verificationWithdraw[0];
                    expiredRootHeardNs = reportRoot ? heard : 0;
                    report.requestWithdrawal(awdl_report::WithdrawCause::FailedGrant);
                    report.trip(awdl_report::Verification);
                }
            }
            return;
        }
        if (!txTrial || !report.announced || report.withdraw || scanHold || (relock.heldReport && !rootBeacons.edgeNs)) return;
        if (!rootBeacons.edgeNs && follows()) rootBeacons.start(prediction,now);
        rootBeacons.advance(now);
        if (rootBeacons.lost(now)) {
            ++verificationWithdraw[1];
            report.requestWithdrawal(awdl_report::WithdrawCause::FailedGrant);
            report.trip(awdl_report::Verification);
            auto &grants = shadow.grants;
            grants.withdrawal = {unsigned(awdl_shadow::GrantReason::MissingBeacon),UINT32_MAX,UINT32_MAX,1,
                                 uint16_t(rootBeacons.nextAw-8)};
            awdl_prediction::increment(grants.withdrawals[1][grants.withdrawal.reason]);
        }
    }
    bool verificationWithdrawal() const {
        return txTrial && report.withdraw && report.evidence.reason == awdl_report::Verification &&
            (report.pendingCause == awdl_report::WithdrawCause::FailedGrant ||
             report.pendingCause == awdl_report::WithdrawCause::Verification);
    }
    bool audibleVerification(uint64_t now) {
        if (!verificationWithdrawal()) return false;
        auto heard = expiredRootHeardNs;
        if (air.following() && awdl_air::same(air.master.a.root,report.root) && air.lastHeard() > heard)
            heard = air.lastHeard();
        if (!heard || now < heard) {
            ++verificationRootAgeMs[4];
            return false;
        }
        const auto age = now-heard;
        ++verificationRootAgeMs[age < 100000000 ? 0 : age < 1000000000 ? 1 : age < awdl_air::graceNs ? 2 : 3];
        return age < awdl_air::graceNs;
    }
    // Retire only the report. TX still waits for confirmation and normal retry admission.
    void retrySilentReport(uint64_t now) {
        if (report.evidence.reason == awdl_report::FamilySilent) {
            presenceReset = report.lastSilentNs;
            silentResetEpoch = syncEpoch;
            silentResetGeneration = generation;
        }
        ++reportResets[report.evidence.reason];
        ++rearm.reports;
        rearm.lastReason = 128; // Same in-arm recovery classification as tryRearm.
        rearm.refused = RearmRefusal::None;
        rearm.commit(now);
        report.resetAttempt(false);
        report.evidence.reason = awdl_report::Armed;
        retryPending = true;
        replaceReportPlan(ReportRecovery);
    }
    void retryAfterVerification(uint64_t now, bool silent = false) {
        if (silent) {
            retrySilentReport(now);
            return;
        }
        if (!txTrial || report.announced || report.withdraw || report.postingWithdrawal ||
            reason != Armed || demandTrip || report.evidence.reason != awdl_report::Verification ||
            (report.evidence.withdrawCause != awdl_report::WithdrawCause::FailedGrant &&
             report.evidence.withdrawCause != awdl_report::WithdrawCause::Verification)) return;
        ++reportResets[report.evidence.reason];
        report.resetAttempt(false);
        report.evidence.reason = awdl_report::Armed;
        retryPending = true;
        templates.latest = -1;
        withdrawnEnable = false;
        relock.serving = awdl_tx::Mode::Idle;
        relock.bootstrapLock = 0;
        roles = {};
        if (!successorLossNs)
            mi.invalidate();
        shadow.revoke();
        rootBeacons.detach();
        prediction.lose(awdl_prediction::Lifetime,now);
        strongAnchors = 0;
        rootProfileValid = false;
    }
    void refreshRetryLimit(uint64_t now) {
        if (retryLimited && now-retryTimes[reportRetries%3] >= windowNs) retryLimited = false;
    }
    bool admitRetry(uint64_t now) {
        if (retryLimited) return false;
        if (!retryPending) return true;
        // A quick retry after a silence is bounded by its own count and by the rearm bucket.
        if (report.takeQuickRetry(now)) {
            retryPending = false;
            return true;
        }
        auto &oldest = retryTimes[reportRetries%3];
        if (reportRetries >= 3 && now-oldest < 60000000000ULL) {
            retryLimited = true;
            return false;
        }
        oldest = now;
        ++reportRetries;
        retryPending = false;
        return true;
    }
    // A scan cancels a window but preserves its real announcement.
    bool scanHold = false, syncRequested = false;
    unsigned openingResult = awdl_session::BootstrapReasons;
    unsigned bootstrapReason(bool live, bool busy, bool paused, bool session) {
        using namespace awdl_session;
        const auto result = openingResult;
        openingResult = BootstrapReasons;
        if (result != BootstrapReasons) return result;
        if (!live || !txTrial) return Preparing;
        if (busy) return Busy;
        if (paused || txPaused) return Paused;
        if (report.withdraw || report.postingWithdrawal) return Withdrawal;
        if (reportAnnounced()) return Announced;
        if (reason != Armed || demandTrip) return PeerTrip;
        if (retryLimited) return RetryLimit;
        if (report.evidence.reason) return ReportTrip;
        if (txMode() == awdl_tx::Mode::Root) return LocalRoot;
        if (prediction.anchors != 3) return Acquiring;
        if (!rootProfileValid) return NoProfile;
        const auto blockers = shadowBlockers(prediction.last.target,true);
        if (blockers) return ShadowBlock + unsigned(__builtin_ctz(blockers));
        if (!awdl_tx::followerSlots(prediction)) return NoCommonSlot;
        if (shadow.phase == awdl_shadow::Idle) return WaitingPlan;
        if (!session || shadow.phase == awdl_shadow::Planned) return WaitingSession;
        return WaitingOpening;
    }
    bool coldBootstrap() const {
        return
            air.following() &&
            txTrial && !txPaused && !retryLimited && syncRequested && syncEpoch && !demandTrip && reason == Armed &&
            !reportAnnounced() && !report.withdraw && !report.postingWithdrawal &&
            !report.evidence.reason && !report.switchNs && !relock.skipPending;
    }
    // Called after arm admission has checked the retirement and outstanding obligations.
    void resetCleanAttempt(bool continuing = false) {
        if (report.evidence.reason) ++reportResets[report.evidence.reason];
        report.resetAttempt(false);
        report.evidence.reason = awdl_report::Armed;
        roles = {};
        relock = {};
        rootBeacons = {};
        if (!continuing) reportRetries = 0;
        retryPending = continuing;
        retryLimited = false;
        openingResult = awdl_session::BootstrapReasons;
        lostNs = 0;
    }
    bool dischargedLockLoss() const {
        return reason == Armed && report.evidence.reason == awdl_report::LockLost &&
            report.evidence.withdrawn && !reportAnnounced() && !report.withdraw &&
            !report.outstanding && !report.postingWithdrawal;
    }
    void pauseScan() {
        clearDeferredMi(Dropped);
        rootBeacons.detach();
        txPaused = scanHold = true;
        lostNs = 0;
        // A close proved before the scan still belongs to the retained VIF.
        const bool covered = report.outstanding && shadow.finished && report.coveredClose(shadow.terminal);
        if (report.outstanding && !covered) {
            auto &post = report.evidence.posts[report.openIndex%64];
            post.verdict = awdl_report::Failed;
            post.reason = awdl_report::Scan;
        }
        report.awaiting = false;
        report.outstanding = covered;
        shadow.watch = false;
        shadow.revoke();
        shadow.finished = covered;
        count(stats.disabled,depth);
        discardFrames();
    }
    void expireScanReport(uint64_t now) {
        if (!scanHold || !reportAnnounced()) return;
        relock.finish(now,false); // The scan now owns the withdrawal.
        relock.heldReport = false;
        roles = {};
        mi.invalidate();
        report.requestWithdrawal(awdl_report::WithdrawCause::Scan);
    }
    // A real open or retained report is the sole reporting obligation.
    bool reportAnnounced() const { return report.announced || relock.heldReport; }
    void beginRelock(uint64_t now, awdl_tx::ModeCause cause) {
        if (!txTrial || txPaused || relock.since || relock.skipPending || report.withdraw || report.evidence.reason ||
            reason != Armed || demandTrip) return;
        auto &r = relock;
        const auto prior = r.serving;
        r.serving = awdl_tx::Mode::Idle;
        r.bootstrapLock = 0;
        r.cause = cause;
        if (!reportAnnounced()) {
            ++r.skippedUnannounced;
            r.skipPending = true;
            roles = {}; // A fresh self-election can win again after idle.
            report.evidence.confirmed = false;
            return;
        }
        r.start(now);
        // Silence can retire the predictor before G. Keep the last real deadline.
        if (cause == awdl_tx::ModeCause::LostFollowing && rootBeacons.lastNs &&
            !prediction.anchors && now >= rootBeacons.lastNs)
            r.silenceNs = rootBeacons.lastNs;
        else rootBeacons.detach();
        r.fresh151 = false;
        r.lifetime = generation;
        r.epoch = syncEpoch;
        r.retiredLock = prior == awdl_tx::Mode::Root || r.heldReport ? 0 : report.window.lock;
        memcpy(r.candidate,report.root,sizeof(r.candidate));
        r.heldReport = true;
        // Keep the real announcement and its coordinates for a possible terminal 46.
        // A lost opening cannot receive a verified close on the successor's clock.
        if (report.outstanding
            && !(report.takeoverPending && report.coveredClose(report.takeoverClose))
            ) {
            auto &post = report.evidence.posts[report.openIndex%64];
            post.verdict = awdl_report::Failed;
            post.reason = awdl_report::LockLost;
        }
        report.outstanding = report.awaiting = report.evidence.confirmed = false;
        report.reannouncing = report.liveReannouncing = false;
        report.forgetFollower();
        report.responseFloor = report.evidence.written;
        shadow.finish(awdl_shadow::LockLost);
        shadow.rotate = false; // Start at the first common slot on the new AW sequence.
        shadow.watch = shadow.finished = false;
        roles = {};
        mi.invalidate();
        // Queued PSF/MIF are rechecked against both relock trees at native entry.
    }
    void checkRelock(uint64_t now) {
        if (txTrial) return;
        using C = awdl_tx::ModeCause;
        if (!txTrial || relock.since || relock.skipPending || txPaused) return;
        // A qualified local root retains its old report even if a new 151
        // temporarily makes its producer idle before the foreign anchor arrives.
        const bool local = relock.serving == awdl_tx::Mode::Root || relock.heldReport;
        if (local || reportAnnounced()) relock.bootstrapLock = 0;
        if (local && prediction.anchors && !prediction.rejectStreak &&
            prediction.last.metric > templates.summary[0].selfMetric) {
            beginRelock(now,C::ForeignMetric);
            if (relock.since) relock.observeRoot(prediction.last.root);
        } else if (!relock.heldReport &&
                   (report.announced || relock.serving == awdl_tx::Mode::Follower) && !follows()) {
            beginRelock(now,C::LostFollowing);
        } else if (!local && !reportAnnounced()) {
            // An idle bootstrap can also lose its three-anchor lock before its first 41.
            if (relock.bootstrapLock && (prediction.anchors != 3 || prediction.series.locks != relock.bootstrapLock))
                beginRelock(now,C::LostFollowing);
            else if (prediction.anchors == 3) relock.bootstrapLock = prediction.series.locks;
        }
    }
    awdl_mif::Census miCensus;
    awdl_mif::Template mi;
    // A pending recovery belongs to a real 46, its VIF generation and the lost lock.
    uint64_t lostNs = 0, lostGeneration = 0;
    uint32_t lostLock = 0;
    bool postLoss151 = false;
    uint8_t previousRoot[6]{};
    void recordLockedRoot() {
        if (!txTrial || prediction.anchors != 3 || prediction.rejectStreak) return;
        const auto *root = prediction.last.root;
        const uint8_t zero[6]{};
        if (memcmp(root,previousRoot,6) && memcmp(previousRoot,zero,6)) ++miCensus.rootChanges;
        memcpy(previousRoot,root,6);
    }
    // Preserve the live radio timeline and charge the same report budget as station recovery.
    void finishHandover(uint64_t now) {
        report.resetAttempt(false);
        rearm.lastReason = 64;
        ++rearm.reports;
        rearm.commit(now);
        miCensus.rearmUs = (now-lostNs)/1000;
        lostNs = 0;
        txPaused = false;
    }
    awdl_mif::ElectionLock miLock(uint64_t now) const {
        if (!txTrial || txPaused || txMode() != awdl_tx::Mode::Follower ||
            prediction.rejectStreak || prediction.anchors != 3 ||
            now-prediction.observedNs >= uint64_t(prediction.silenceTimeoutUs())*1000) return {};
        return {&prediction.last,prediction.series.locks};
    }
    bool successorReady(bool ownerReady, uint64_t now) {
        using Cause = awdl_mif::Recovery;
        auto refuse = [&](Cause why) { count(miCensus.recovery[unsigned(why)]); return false; };
        if (!ownerReady) return refuse(Cause::Owner);
        if (generation != lostGeneration) return refuse(Cause::Generation);
        if (demandTrip) return refuse(Cause::Demand);
        if (!scanQuiet(now)) return refuse(Cause::Scan);
        if (prediction.conflictUntilNs > now) return refuse(Cause::Conflict);
        if (prediction.anchors != 3 || !freshPauseLock() || prediction.series.locks == lostLock)
            return refuse(Cause::Lock);
        if (!nativeEnabled) return refuse(Cause::Enable);
        const auto *e = mi.election151(current151());
        if (!postLoss151 || !e) return refuse(Cause::Missing151);
        if (memcmp(e,prediction.last.root,6)) return refuse(Cause::Root151);
        if (memcmp(e+6,prediction.last.root,6)) return refuse(Cause::Parent151);
        if (!awdl_mif::directElection(e,prediction.last)) return refuse(Cause::Election151);
        return true;
    }
    awdl_tx::Template151 txMi151(uint64_t now) const {
        if (txMode() == awdl_tx::Mode::Root) return rootTx151(now);
        if (txTransition(now)) return dispatch151(now);
        return current151();
    }
    awdl_tx::Template151 current151() const {
        const bool fresh =
            templates.summary[0].lastValid &&
            templateGeneration == generation && templateEpoch && templateEpoch == syncEpoch
            && (!relock.since || relock.fresh151)
            ;
        return {supplement,fresh ? supplementSize : 0,{generation,syncEpoch,txRevision}};
    }
    // Date the accepted replacement, independently of later config revisions.
    uint64_t service151Ns = 0, service151Arm = 0, opening151FloorNs = 0;
    // A manager sync sample can qualify only the native offer and air lock it saw.
    uint64_t resumedRootNs = 0, resumedLock = 0, resumedOfferNs = 0;
    // Bind the sample to its wait even when the selected root stays the same.
    awdl_report::Wait151::Cause resumedCause = awdl_report::Wait151::Other;
    uint64_t resumedWaitNs = 0, resumedFloorNs = 0;
    uint64_t nonRootFloorNs = 0, last151RequestNs = 0;
    bool resumeCounted = false;

    // Recheck the original native bytes, current arm, profile and selected transmitter.
    bool latestWaitOffer(uint64_t now) const {
        return serviceEntryNs && serviceEntryNs == last151RequestNs && serviceEntryNs >= nonRootFloorNs &&
            !relock.since && !prediction.rejectStreak && prediction.anchors == 3 &&
            awdl_air::same(report.selectedAddress,prediction.last.root) &&
            awdl_air::same(prediction.last.sender,air.master.a.sender) &&
            profileCheck(now,prediction.last.root) == awdl_report::Evidence::ProfileChecks &&
            mi.election151(sync151(now));
    }
    // An opening can use this private witness only on the lock and SET sampled after G.
    bool resumedOpening151(uint64_t now) const {
        const auto &wait = report.evidence.wait151;
        const bool sameWait = wait.since ? wait.since == resumedWaitNs && wait.cause == resumedCause :
            resumeCounted && !report.liveTripNs;
        return sameWait && resumedOfferNs && resumedOfferNs == service151Ns &&
            resumedFloorNs == opening151FloorNs && resumedRootNs == lastRootChange() &&
            resumedLock == prediction.series.locks && latestWaitOffer(now);
    }
    // Bind the latest valid SET without updating its receipt, revision or native reply history.
    void sampleWaitOffer(uint64_t now) {
        const auto &wait = report.evidence.wait151;
        // A completion racing the unlocked manager read needs its own sample.
        if (!wait.waiting() || service151Ns > wait.lastReadNs ||
            !latestWaitOffer(now) || resumedOpening151(now)) return;
        resumedCause = wait.cause;
        resumedWaitNs = wait.since;
        resumedFloorNs = opening151FloorNs;
        resumedRootNs = lastRootChange();
        resumedOfferNs = service151Ns;
        resumedLock = prediction.series.locks;
        resumeCounted = false;
    }
    // Revoke private adoption if its manager sample or the corresponding offer is superseded.
    void forgetWaitOffer() {
        resumedOfferNs = 0;
        if (confirmed.fromLatest151) {
            confirmed.lock = 0;
            confirmed.fromLatest151 = false;
        }
    }
    // A newer native SET entry fences reuse even if its callback has yet to finish.
    void enter151(uint64_t entry) {
        if (entry > last151RequestNs) last151RequestNs = entry;
        forgetWaitOffer();
    }
    // Count the first committed 41 for this witness against the actual dispatch projection.
    void countResumedOpening(uint64_t now) {
        if (resumeCounted || !resumedOpening151(now)) return;
        uint8_t copy[sizeof(supplement)];
        const auto projected = projected151(now,copy,true);
        if (!projected.size) return;
        ++report.evidence.resumeLatest151[resumedCause][memcmp(copy,supplement,projected.size) == 0];
        resumeCounted = true;
    }
    // A same-generation clock reset also retires the opening witness.
    bool hasOpening151() const {
        return report.lastNative151Ns && report.lastNative151Ns >= opening151FloorNs &&
            mi.election151(current151());
    }
    // The old RX lock witnesses continuity only. A new lock is
    // still earned from the air, and the original 151's age is never renewed.
    awdl_air::Track priorLock{};
    uint64_t continuousLockNs = 0, generationNs = 0, templateBridges = 0, templateWaitMs[5]{};
    void startTemplateWait(uint64_t now) {
        generationNs = now;
        priorLock = {};
        if (now && prediction.anchors == 3 && !prediction.rejectStreak && nativeEnabled && !disabledSince &&
            syncRequested && service151Ns && hasOpening151()) {
            priorLock.a = prediction.last;
            priorLock.gp2 = prediction.gp2;
            priorLock.seen = prediction.observedNs;
        }
    }
    void finishTemplateWait(uint64_t now) {
        if (generationNs && now >= generationNs)
            ++templateWaitMs[awdl_report::State::waitBin(now-generationNs)];
        priorLock.seen = generationNs = 0;
    }
    void bridge151(const awdl_prediction::Anchor &next, uint32_t gp2, uint64_t now) {
        if (!priorLock.seen) { passiveGeneration = 0; return; }
        const bool continuous = now >= priorLock.seen && now-priorLock.seen <= awdl_air::graceNs &&
            awdl_air::same(priorLock.a.sender,next.sender) && awdl_air::same(priorLock.a.root,next.root) &&
            next.channelMask && int32_t(gp2-priorLock.gp2) > 0 && next.phy != priorLock.a.phy &&
            priorLock.advance(next,gp2,true) >= 0;
        priorLock.seen = 0;
        if (!continuous || !nativeEnabled || disabledSince || !syncRequested || !syncEpoch || templateEpoch != syncEpoch ||
            templateGeneration+1 != generation || !templates.summary[0].lastValid || !service151Ns ||
            now < service151Ns || (service151Arm && service151Arm != armEpoch)) {
            passiveGeneration = 0;
            return;
        }
        // A proved passive-to-live handoff binds the offer to this arm.
        service151Arm = armEpoch;
        templateGeneration = generation;
        nonRootFloorNs = opening151FloorNs = 0;
        ++templateBridges;
        finishTemplateWait(now);
    }
    // Classify only observed falling edges, using the latest preceding event.
    enum DisableEvent : unsigned {
        NoEvent, ScanEvent, WithdrawEvent, ArmEndEvent = WithdrawEvent + unsigned(awdl_report::WithdrawCause::Count),
        SilentNo46 = ArmEndEvent + unsigned(awdl_tx::Trip::Count), ScanNo46, DisableEvents
    };
    uint64_t disableAfter[DisableEvents]{}, reenableMs[5]{}, reenables = 0;
    uint64_t lastDisableEventNs = 0;
    unsigned lastDisableEvent = NoEvent;
    bool observedEnabled = false, observedDisableEdge = false;
    void noteDisableEvent(unsigned event, uint64_t now) {
        lastDisableEvent = event;
        lastDisableEventNs = now;
    }
    uint64_t disabledSince = 0, disabledIntervals = 0, longestDisabledNs = 0;
    void sampleNativeEnable(bool enabled, uint64_t now) {
        if (!enabled) {
            stopDriverTx(awdl_report::Evidence::NativeOff,now);
            confirmed.lock = 0;
            priorLock.seen = 0;
            if (observedEnabled) {
                retainedMi.descriptor.length = 0;
                retireService151();
                const bool silent = report.lastSilentNs && report.lastSilentNs > lastDisableEventNs;
                const auto stamp = silent ? report.lastSilentNs : lastDisableEventNs;
                const auto event = now >= stamp && now-stamp <= 50000000ULL ?
                    (silent ? unsigned(SilentNo46) : lastDisableEvent) : unsigned(NoEvent);
                ++disableAfter[event];
                observedDisableEdge = true;
            }
            if (!disabledSince) { disabledSince = now; ++disabledIntervals; }
        }
        if (disabledSince && now >= disabledSince && now-disabledSince > longestDisabledNs)
            longestDisabledNs = now-disabledSince;
        if (enabled) {
            if (observedDisableEdge) {
                ++reenables;
                ++reenableMs[awdl_report::State::waitBin(now-disabledSince)];
                observedDisableEdge = false;
            }
            disabledSince = 0;
        }
        observedEnabled = enabled;
    }
    // SET 225 may be staged before enable. Publication needs the live arm.
    uint64_t liveServiceArm() const { return txTrial ? armEpoch : 0; }
    void retireService151() {
        clearRootRole(FamilyRootRole::ServiceRetired,armClock ? armClock() : 0);
        forgetWaitOffer();
        service151Ns = 0;
        savedSize = 0;
        priorLock.seen = 0;
        confirmed.lock = 0;
        silentSuccessorNs = 0;
        successorLossNs = passiveGeneration = 0;
    }
    awdl_tx::Template151 offered151(uint64_t now) const {
        auto t = current151();
        if (!syncRequested || service151Arm != armEpoch || !service151Ns || now < service151Ns)
            t.size = 0;
        return t;
    }
    bool syncTxEnabled() const {
        return txTrial && nativeEnabled && !disabledSince && syncRequested && !scanHold && !txPaused;
    }
    awdl_tx::Template151 sync151(uint64_t now) const {
        auto t = offered151(now);
        if (!syncTxEnabled()) t.size = 0;
        return t;
    }
    // Count follower data callbacks separately from family controls.
    uint64_t followerOutput[Kick+1]{};
    awdl_tx::FamilyDemand activeDemand;
    uint8_t syncProfile[73]{}, sequenceProfile[41]{}, rootBssid[6]{};
    uint32_t presenceWords[2]{};
    uint8_t configBssid[6]{};
    // 156 bytes in the old longest follower template, including a 15-byte tag 6 and a
    // five-octet tag 7. Both may be as long as the family can make them.
    uint8_t supplement[156-15+awdl_tx::maxServiceLength-awdl_tx::minHtValue+awdl_tx::maxHtValue]{};
    // Bound invalid-layout fallback to the original lock and first failure.
    uint8_t saved151[sizeof(supplement)]{};
    unsigned savedSize = 0;
    uint64_t savedOpen = 0, savedLock = 0, savedArm = 0, savedGeneration = 0, savedEpoch = 0;
    uint64_t savedAt = 0, savedEntryNs = 0, invalid151At = 0;
    void remember151(uint64_t now) {
        const auto t = offered151(now);
        if (!confirmedContext() || !mi.election151(t)) return;
        memcpy(saved151,t.bytes,t.size);
        savedSize = unsigned(t.size);
        savedAt = service151Ns;
        savedEntryNs = serviceEntryNs;
        savedOpen = report.evidence.opens;
        savedLock = prediction.series.locks;
        savedArm = armEpoch;
        savedGeneration = generation;
        savedEpoch = syncEpoch;
        invalid151At = 0;
    }
    awdl_tx::Template151 dispatch151(uint64_t now) const {
        auto t = sync151(now);
        if (layoutNs && t.size) return t;
        t.size = 0;
        if (syncTxEnabled() && confirmedContext() && templateEpoch == syncEpoch &&
            savedSize && now >= savedAt && invalid151At && now >= invalid151At &&
            now-invalid151At < awdl_air::graceNs) {
            t.bytes = saved151;
            t.size = savedSize;
        }
        return t;
    }
    // Share the projected PSF source and its revision with SET 225.
    awdl_tx::Template151 projected151(uint64_t now, uint8_t (&copy)[sizeof(supplement)], bool dispatch = false) const {
        auto t = dispatch ? dispatch151(now) : offered151(now);
        const auto *tree = mi.election151(t);
        if (!tree || !air.following()) { t.size = 0; return t; }
        memcpy(copy,t.bytes,t.size);
        const auto metric = report.announced && follows() ?
            report.evidence.posts[report.openIndex%64].metrics.self41 : awdl_prediction::u32(tree+24);
        if (dispatch && measuredSync(now)) air.project(copy+(tree-t.bytes),awdl_prediction::u32(tree+24));
        else
        air.project(copy+(tree-t.bytes),dispatch && (txTransition(now) || adoptedService(now)) ? confirmed.selfMetric : metric);
        t.bytes = copy;
        return t;
    }
    bool installMi(const awdl_mif::Descriptor &d, bool live, bool paused, uint64_t now,
                   const awdl_tx::Template151 &expected, awdl_mif::Accept *refusal = nullptr, bool nativeSet = true) {
        if (!mi.accept(d,live,paused,expected,miCensus,miLock(now),refusal,nativeSet)) return false;
        if (air.following() && !familyElectsSelf())
            air.project(mi.payload+mi.electionIndex,awdl_prediction::u32(mi.election151(expected)+24));
        return true;
    }
    void reuseAcceptedMi(uint64_t now) {
        auto &saved = retainedMi;
        if (mi.length || !saved.descriptor.length || saved.acceptedArm == armEpoch || saved.triedArm == armEpoch ||
            saved.epoch != syncEpoch || !syncTxEnabled() || reason != Armed || demandTrip || deferredMi.descriptor.length)
            return;
        uint8_t copy[sizeof(supplement)];
        // As root the family's template is the reference as it is. The election entry of
        // the reused tail is rewritten from that template when a root frame is built.
        const auto expected = familyElectsSelf() ? root151() : projected151(now,copy);
        if (!saved.matches(expected.bytes,expected.size)) return;
        saved.triedArm = armEpoch;
        if (installMi(saved.descriptor,true,false,now,expected,nullptr,false)) {
            saved.serial = mi.serial;
            finishMiWait(now);
        }
    }
    // The sync template a master-indication request is checked against. While the family
    // elects the Mac, that is the family's own template as it is: never projected onto a
    // followed tree, and also when it was set before this arm and carried into it. The
    // family keeps setting master indications as root without setting a new sync template,
    // so requiring one set in this arm would refuse every one of them.
    awdl_tx::Template151 miReference151(uint64_t now, uint8_t (&copy)[sizeof(supplement)]) const {
        if (selfElection()) return rootCandidate151();
        return air.following() ? projected151(now,copy) : offered151(now);
    }
    // Keep the original successful family set beside the live template.
    void retainAcceptedMi(const awdl_mif::Descriptor &d, const awdl_tx::Template151 &expected, uint64_t now) {
        auto &saved = retainedMi;
        saved.descriptor.length = 0;
        saved.serial = 0;
        if (expected.size >= 3 && expected.bytes[0] == 6 && mi.current(expected,miLock(now))) {
            const unsigned length = 3+awdl_prediction::u16(expected.bytes+1);
            if (length <= expected.size && length <= sizeof(saved.service)) {
                memcpy(saved.service,expected.bytes,length);
                saved.serviceSize = length;
                memmove(saved.bytes,d.bytes,d.length);
                saved.descriptor = d;
                saved.descriptor.bytes = saved.bytes;
                saved.acceptedArm = armEpoch;
                saved.epoch = syncEpoch;
            }
        }
    }
    void holdPausedMi(const awdl_mif::Descriptor &d, uint64_t now) {
        clearPausedMi(PausedReplaced);
        auto &held = pausedMi;
        memcpy(held.bytes,d.bytes,d.length);
        held.descriptor = d;
        held.descriptor.bytes = held.bytes;
        held.arm = armEpoch;
        held.epoch = syncEpoch;
        held.received = now;
        held.resumed = 0;
        ++pausedMiCounts[PausedHeld];
        // The set is a family statement at the time it was made.
        noteFamilyActivity(now);
    }
    // Called on every service pass. While the pause lasts the kept descriptor only waits:
    // age alone is not staleness. After the resume it is installed against the sync
    // template of that moment, which also decides whether it is current. A new arm, a new
    // sync lifetime or a trip drops it.
    void installPausedMi(uint64_t now) {
        auto &held = pausedMi;
        if (!held.descriptor.length) return;
        if (!txTrial || demandTrip || reason != Armed || held.arm != armEpoch || held.epoch != syncEpoch)
            return clearPausedMi(PausedDropped);
        if (txPaused || scanHold) {
            held.resumed = 0;
            return;
        }
        if (!held.resumed) held.resumed = now;
        uint8_t copy[sizeof(supplement)];
        const auto expected = miReference151(now,copy);
        if (!mi.election151(expected) || !expected.revision.generation || !expected.revision.epoch) {
            if (now >= held.resumed && now-held.resumed >= awdl_report::responseNs) clearPausedMi(PausedExpired);
            return;
        }
        if (!installMi(held.descriptor,true,false,now,expected)) return clearPausedMi(PausedDropped);
        retainAcceptedMi(held.descriptor,expected,now);
        if (now >= held.received) ++pausedMiWaitMs[awdl_report::State::waitBin(now-held.received)];
        clearPausedMi(PausedInstalled);
        finishMiWait(now);
        refreshRootRole(now);
    }
    bool acceptMi(const awdl_mif::Descriptor &d, bool live, bool paused, uint64_t now) {
        // The layout is asked of every master indication the family sets, armed or not.
        {
            unsigned election = 0, service = 0;
            awdl_prediction::increment(miCensus.layoutDryRun[unsigned(awdl_mif::Template::descriptorLayout(d,election,service))]);
        }
        if (live && deferredMi.descriptor.length && now >= deferredMi.received &&
            now-deferredMi.received >= awdl_report::responseNs) clearDeferredMi(Expired);
        else clearDeferredMi(Replaced);
        uint8_t copy[sizeof(supplement)];
        const auto expected = miReference151(now,copy);
        awdl_mif::Accept refusal;
        if (live) retainedMi.triedArm = armEpoch;
        // A transmit pause of a live, armed trial is no fault of the descriptor. A good one
        // is kept for the resume and the set succeeds: an error here made the family stop
        // setting it. A tripped or disarmed trial is refused, and so is a bad
        // descriptor, which also replaces the kept one.
        if (live && paused && txPaused && !demandTrip && reason == Armed) {
            unsigned election = 0, service = 0;
            const auto layout = awdl_mif::Template::descriptorLayout(d,election,service);
            if (layout == awdl_mif::Accept::Count) {
                holdPausedMi(d,now);
                return true;
            }
            clearPausedMi(PausedBadLayout);
            // The descriptor is refused for what is wrong with it, as outside a pause: the
            // count names its layout fault, and the live template it meant to replace goes.
            mi.refuseLayout(layout,miCensus);
            return false;
        } else clearPausedMi(PausedReplaced);
        if (installMi(d,live,paused,now,expected,&refusal)) {
            retainAcceptedMi(d,expected,now);
            finishMiWait(now);
            // An accepted master-indication template is a fresh family statement too.
            if (live) observeFamilyElection(now);
            return true;
        }
        unsigned election = 0, service = 0;
        if (refusal == awdl_mif::Accept::Stale151 && !scanHold &&
            mi.descriptorLayout(d,election,service) == awdl_mif::Accept::Count) {
            auto &held = deferredMi;
            memcpy(held.bytes,d.bytes,d.length);
            held.descriptor = d;
            held.descriptor.bytes = held.bytes;
            held.arm = armEpoch;
            held.generation = generation;
            held.epoch = syncEpoch;
            held.lock = prediction.series.locks;
            held.received = now;
            ++miDeferred[Held];
        }
        return false;
    }
    void retryDeferredMi(uint64_t now) {
        const auto &held = deferredMi;
        if (!held.descriptor.length) return;
        if (!txTrial || txPaused || scanHold || demandTrip || reason != Armed ||
            held.arm != armEpoch || held.generation != generation || held.epoch != syncEpoch ||
            held.lock != prediction.series.locks) return clearDeferredMi(Dropped);
        if (now < held.received || now-held.received >= awdl_report::responseNs)
            return clearDeferredMi(Expired);
        uint8_t copy[sizeof(supplement)];
        const auto expected = miReference151(now,copy);
        if (!mi.election151(expected) || !expected.revision.generation || !expected.revision.epoch) return;
        if (!installMi(held.descriptor,true,false,now,expected)) return clearDeferredMi(Dropped);
        ++miDeferredMs[awdl_report::State::waitBin(now-held.received)];
        clearDeferredMi(Accepted);
        finishMiWait(now);
    }
    unsigned supplementSize = 0;
    uint64_t templateGeneration = 0, txRevision = 0;
    // Count consecutive accepted elections within one VIF enable epoch.
    awdl_tx::RoleSelection roles;
    uint64_t electionEpoch = 0;
    // Keep demand and RX evidence live while the PSF producer is paused.
    bool txPaused = false, recoverRoam = false;
    uint64_t timingRevision = 0;
    bool operatorPeerReady() {
        using E = awdl_report::Evidence;
        if (reason != Armed || (txTrial && demandTrip)) { ++report.evidence.peerRefusals[E::Breaker]; return false; }
        if (report.armOwned && report.postingWithdrawal) {
            ++report.evidence.peerRefusals[E::PostingWithdrawal];
            return false;
        }
        return true;
    }
    bool txPeerReady(bool resume, bool clean = false) const {
        // Admission checks the old latch; only an admitted arm clears it.
        if (clean && !resume && (!report.evidence.reason || awdl_report::familyClean(report.evidence.reason)))
            return reason == Armed && !reportAnnounced() && !report.outstanding &&
                !report.withdraw && !report.postingWithdrawal;
        return reason == Armed && !report.announced && !report.withdraw && !report.evidence.reason &&
            (!resume || (txPaused && !report.postingWithdrawal && !report.outstanding));
    }
    bool freshPauseLock() const {
        return (prediction.anchors == 3 && !prediction.rejectStreak && strongAnchors == 3 &&
                rootProfileValid) || (!prediction.anchors && txMode() == awdl_tx::Mode::Root);
    }
    void pauseTransmission(awdl_tx::Trip why, uint64_t now = 0) {
        if (now && why == awdl_tx::Trip::LockLost && report.announced &&
            (!report.withdraw || report.pendingCause == awdl_report::WithdrawCause::Follows)) {
            lostNs = now;
            lostGeneration = generation;
            lostLock = report.window.lock;
            postLoss151 = false;
            rearm.timing = false;
        }
        clearDeferredMi(Dropped);
        sampleStaleTime(now);
        pauseProfile(now);
        localProfileProbe = true;
        txPaused = true;
        mi.invalidate();
        roles = {};
        rootProfileValid = false;
        strongAnchors = 0;
        if (prediction.anchors) report.observeAnchor(prediction.last);
        prediction.lose(awdl_prediction::Lifetime,now);
        shadow.revoke();
        shadow.watch = shadow.finished = false;
        report.reannouncing = report.liveReannouncing = false;
        report.forgetFollower();
        using Cause = awdl_report::WithdrawCause;
        const auto cause = why == awdl_tx::Trip::Scan ? Cause::Scan :
            why == awdl_tx::Trip::LockLost ? Cause::Follows : Cause::Station;
        report.requestWithdrawal(cause);
        report.invalidate(cause);
    }
    // Bind TX coverage to the upcoming discovery grant on its requested slot.
    uint16_t followerGrantSlots(uint32_t target) const {
        if (!txTrial || txPaused || !rootProfileValid) return 0;
        const uint16_t mask = awdl_tx::followerSlots(prediction);
        return mask & (1u << ((target / 4) % 16)) ? mask : 0;
    }
    // Record comparable masks only, at a failed search or before ADD.
    void recordFollowerSlotRefusal(awdl_tx::PrefixCounts &counts, uint16_t mask) const {
        const auto &plan = prediction.series.nativePlan;
        const auto &last = prediction.last;
        if (!rootProfileValid || !last.channelsKnown || last.entries != 16 || last.step != 3 ||
            !awdl_tx::rootPlanHeader(plan)) return;
        const auto reason = mask ? awdl_tx::SlotRefusal::TargetOutside : awdl_tx::SlotRefusal::EmptyIntersection;
        counts.recordSlotRefusal(plan,sequenceProfile,reason,shadow.plannedSearchMask,plan.slot(shadow.w.target));
        awdl_prediction::increment(counts.byResult[unsigned(awdl_tx::Prefix::Plan)]);
    }
    uint16_t followerSearchMask(awdl_tx::PrefixCounts &counts, bool busy) {
        const auto mask = awdl_tx::followerSlots(prediction);
        // An unissued target may predate a SET 129, a root sequence, or follower confirmation.
        const unsigned slot = (shadow.w.target / 4) % 16;
        if (shadow.phase == awdl_shadow::Planned && !(mask & (1u << slot))) {
            recordFollowerSlotRefusal(counts,mask);
            shadow.disqualify(awdl_shadow::blockedBy(awdl_shadow::NativeSlot));
        } else if (!mask && !busy && shadow.phase == awdl_shadow::Idle) {
            recordFollowerSlotRefusal(counts,mask);
        }
        return mask;
    }
    bool followerCanPublish(uint16_t grantMask, uint16_t frameAw) const {
        return report.outstanding && shadow.phase == awdl_shadow::Listening && !shadow.planReplaced &&
            uint16_t(shadow.w.target) == frameAw && reportPlan(shadow.w.target) &&
            grantMask && grantMask == followerGrantSlots(shadow.w.target);
    }
    awdl_tx::Mode txMode(awdl_tx::RootBlocks *blocks = nullptr,
                          awdl_tx::ModeCause *cause = nullptr) const {
        using Cause = awdl_tx::ModeCause;
        (void)blocks;
        // Report admission gates TX separately from the air election.
        // The retry budget meters new reports. A retained coverage witness
        // has independent slot, template and publication checks.
        // Never follow a root below our self metric while the family elects itself.
        const bool follow = txTrial && air.following() && !txPaused && (!retryLimited || confirmedContext()) &&
            reason == Armed && !demandTrip && !report.withdraw && !followingBelowFamilySelf();
        if (follow) {
            if (cause) *cause = Cause::Confirmed;
            return awdl_tx::Mode::Follower;
        }
        // The family elects the Mac and its statement is recent: transmit as root. The
        // template is read again here, so a replaced template ends the role at once.
        if (familyRoot.transmitting && familyElectsSelf() && syncTxEnabled() && reason == Armed &&
            !demandTrip && !report.announced) {
            if (cause) *cause = Cause::SelfElection;
            return awdl_tx::Mode::Root;
        }
        // The Mac stands alone while the family sets its real-time peer up: it follows
        // nobody and reports its own windows. It serves those windows too, before the
        // family's election has caught up, or the family's first frame for that peer,
        // asked within a window or two, finds no window of ours.
        if (air.standAlone && syncTxEnabled() && reason == Armed && !demandTrip) {
            if (cause) *cause = Cause::SelfElection;
            return awdl_tx::Mode::Root;
        }
        if (cause) *cause = Cause::LostFollowing;
        return awdl_tx::Mode::Idle;
    }
    // The parts txMode() found missing when it gave idle, one bit each.
    // Observe only. Keep it in step with the two conditions of txMode() above.
    unsigned idleTermsMissing() const {
        using Term = nan_silence::IdleTerm;
        const auto missing = [](bool isMissing, Term term) { return isMissing ? nan_silence::idleBit(term) : 0u; };
        return missing(!txTrial,Term::NoTransmitTrial) | missing(!air.following(),Term::NotFollowing) |
            missing(txPaused,Term::TransmitPaused) | missing(retryLimited && !confirmedContext(),Term::RetryLimited) |
            missing(reason != Armed,Term::NotArmed) | missing(demandTrip,Term::DemandTrip) |
            missing(report.withdraw,Term::ReportWithdrawn) | missing(followingBelowFamilySelf(),Term::MasterBelowFamily) |
            missing(!familyRoot.transmitting,Term::FamilyRootSilent) | missing(!familyElectsSelf(),Term::FamilyElectsOther) |
            missing(!syncTxEnabled(),Term::SyncSwitchedOff) | missing(report.announced,Term::ReportAnnounced);
    }
    void store151(const uint8_t *bytes, size_t size, uint64_t now = 0, uint64_t entryNs = 0) {
        (void)entryNs;
        (void)now;
        if (lostNs && report.evidence.withdrawn && !report.postingWithdrawal) postLoss151 = true;
        supplementSize = bytes && size <= sizeof(supplement) ? unsigned(size) : 0;
        if (supplementSize) memcpy(supplement,bytes,size);
        // Ask the frame builder about every template the family sets, armed or not. A
        // template that cannot be kept counts as too long.
        if (bytes && size && !supplementSize) {
            awdl_prediction::increment(templateDryRun.results[unsigned(awdl_tx::TemplateCheck::Size)]);
            templateDryRun.lastResult = unsigned(awdl_tx::TemplateCheck::Size);
        } else {
            constexpr uint8_t twoStreams[4]{255,255,0,0};
            awdl_tx::dryRun(templateDryRun,{supplement,supplementSize,{}},{2,2,twoStreams});
        }
        familyRoot.newer151Dropped = false; // This stored template is the family's latest again.
        rootCarry = {};                     // A stored template speaks for its own generation.
        // The family spoke: start afresh.
        if (familyRoot.yielding) ++familyRoot.yieldEnds[2];
        familyRoot.yieldUntilNs = familyRoot.advertiseWaitNs = 0;
        familyRoot.yielding = familyRoot.yieldFollows = familyRoot.indicationSupplied = false;
        if (templateGeneration != generation || electionEpoch != templateEpoch) {
            roles = {};
            layoutNs = 0;
        }
        electionEpoch = templateEpoch;
        templateGeneration = generation;
        ++txRevision;
        enter151(entryNs ? entryNs : now);
        report.observeReply(now,generation,templateEpoch,2,entryNs);
        auto &reply = report.currentReply();
        if (report.announced && !report.withdraw && now >= reply.posted &&
            (!entryNs || entryNs >= reply.posted) && now < reply.deadline &&
            reply.generation == generation && reply.epoch == templateEpoch) {
            const auto *tree = mi.election151(current151());
            reply.matchingTree = tree && awdl_air::same(tree,report.root);
        }
        report.nativeResponse(now,true);
        serviceEntryNs = entryNs ? entryNs : now;
        if (serviceEntryNs > report.last151EntryNs) report.last151EntryNs = serviceEntryNs;
        finishTemplateWait(now);
        service151Arm = liveServiceArm();
        const auto offer = awdl_tx::serviceOffer(bytes,size);
        service151Ns = supplementSize && offer == awdl_tx::ServiceOffer::Offered ? now : 0;
        // Only the latest valid service can settle a held wait; keep pre-wait arm bookkeeping.
        auto &wait = report.evidence.wait151;
        if (!wait.runLength && serviceEntryNs >= wait.since && serviceEntryNs == last151RequestNs &&
            (!wait.waiting() || service151Ns) && mi.election151(current151()))
            wait.finish(now);
        if (retainedMi.descriptor.length && (offer == awdl_tx::ServiceOffer::Withdrawn ||
            (offer == awdl_tx::ServiceOffer::Offered && !retainedMi.matches(bytes,size)) || !size)) {
            if (retainedMi.serial && retainedMi.serial == mi.serial) mi.invalidate();
            retainedMi.descriptor.length = 0;
        }
        if (!size || offer == awdl_tx::ServiceOffer::Withdrawn) {
            stopDriverTx(awdl_report::Evidence::Profile,now);
            successorLossNs = passiveGeneration = 0;
            if (confirmed.adopted) confirmed.lock = 0;
            confirmed.transferable = false;
            savedSize = 0; // Explicit withdrawal of services.
            mi.invalidate();
        } else if (mi.election151(offered151(now))) remember151(now);
        else if (!invalid151At) invalid151At = now;
        waitingForSuccessor(now);
        if (!successorLossNs && now > opening151FloorNs && hasOpening151()) {
            report.resetBackoff();
            report.usableElection();
        }
        retryDeferredMi(now);
        if (mi.election151(current151())) {
            if (!layoutNs) layoutNs = now;
        } else {
            layoutNs = 0;
            invalidateDriverEvidence(now);
        }
        if (txTrial) adoptService(now);
    }
    awdl_tx::TemplateCensus census; // Diagnostics across accepted 151 replacements.
    Rearm rearm;
    Redraw redraw;
    Frame queue[capacity] = {};
    Evidence stats;
    // T0 evidence shares the port lock and generation fence.
    awdl_prediction::Prediction prediction;
    awdl_shadow::Planner shadow;
    // Report state survives scan, station, VIF and firmware generations.
    awdl_report::State report;
    // Retire an announcement at the RX edge, before the owner sees a new lock.
    void observeRoot(const uint8_t *frame, size_t size, uint32_t gp2, uint64_t now,
                     const uint8_t *local = nullptr) {
        if (txTrial) {
            if (local) observeAir(frame,size,gp2,now,local);
            return;
        }
        awdl_air::Beacon passiveBeacon{};
        if (local && passiveBeacon.decode(frame,size,local,configBssid))
            treeView.observe(passiveBeacon.a,now);
        (void)local;
        const auto previousObservation = prediction.observedNs;
        uint8_t successor[6]{};
        const bool bound = txTrial && report.announced && !report.withdraw && follows();
        bool reset = false;
        // Follow the announced tree across same-address restarts. Only a direct
        // declaration by its incumbent root can change the acquisition address.
        const uint8_t *tree = nullptr;
        if (txTrial && !txPaused) {
            if (relock.since) tree = relock.candidate;
            else if (report.announced && !relock.heldReport) tree = report.root;
        }
        // Consume the previous plan before a new direct frame can replace it.
        if (rootBeacons.edgeNs) checkRootBeacons(now);
        prediction.observe(frame,size,gp2,now,successor,&reset,tree,
            relock.since ? report.root : nullptr, relock.since ? relock.declarer : nullptr);
        const uint8_t empty[6]{};
        if (rootBeacons.edgeNs && !report.withdraw && prediction.observedNs != previousObservation &&
            follows()) rootBeacons.direct(prediction);
        const bool merged = tree && memcmp(successor,empty,6);
        if (txTrial && (bound || relock.since || merged)) {
            if (reset) ++relock.awReset;
            if ((bound && !follows()) || merged)
                beginRelock(now,merged ? awdl_tx::ModeCause::RootChanged :
                    reset ? awdl_tx::ModeCause::AwReset : awdl_tx::ModeCause::LostFollowing);
            const bool accepted = prediction.observedNs != previousObservation && prediction.anchors;
            if (relock.since && accepted && prediction.anchors == 1) {
                if (!memcmp(prediction.last.root,report.root,6) ||
                    !memcmp(prediction.last.root,relock.declarer,6)) ++relock.returnedRoot;
                memset(relock.declarer,0,sizeof(relock.declarer));
                relock.observeRoot(prediction.last.root);
                if (!relock.due(now)) relock.silenceNs = 0;
                relock.firstDirectNs = now;
                relock.firstGp2 = gp2;
            }
            if (relock.since && accepted && prediction.anchors == 3 && relock.firstDirectNs) {
                relock.directLock = prediction.series.locks;
                relock.reacquireNs = now-relock.firstDirectNs;
                relock.firstDirectNs = 0;
            }
            if (relock.since && (merged || (accepted && prediction.anchors == 1))) {
                rootBeacons.detach();
                if (merged) {
                    memcpy(relock.declarer,frame+10,sizeof(relock.declarer));
                    relock.firstDirectNs = 0;
                    if (!local || memcmp(successor,local,6)) relock.observeRoot(successor);
                }
                relock.directLock = 0;
                ++relock.revision;
                relock.fresh151 = false;
                roles = {};
                mi.invalidate();
                rootProfileValid = false;
                strongAnchors = 0;
            }
        }
        recordLockedRoot();
        if (txTrial && prediction.observedNs != previousObservation) {
            bool sync = false, sequence = false;
            for (size_t i = 40, limit = awdl_rx::actionHeaderLimit(frame,size); i < limit && i+3 <= size;) {
                const size_t length = awdl_prediction::u16(frame+i+1);
                if (length > size-i-3) break;
                if (frame[i] == 4 && length == sizeof(syncProfile)) {
                    memcpy(syncProfile,frame+i+3,length);
                    sync = true;
                }
                if (frame[i] == 18 && length == sizeof(sequenceProfile)) {
                    memcpy(sequenceProfile,frame+i+3,length);
                    sequence = true;
                }
                i += 3+length;
            }
            if (size >= 24) memcpy(rootBssid,frame+16,6);
            rootProfileValid = sync && sequence && prediction.gp2 == gp2;
        }
        // Preserve the observed counter if a subsequent RX fence clears the predictor before 46.
        if (prediction.anchors) report.observeAnchor(prediction.last);
        // Fence a pending 41 even if RX reacquires before the owner runs.
        checkRelock(now);
        if (scanHold || relock.since || relock.heldReport) return;
        if (report.switchNs) return;
        if ((report.outstanding && prediction.anchors < 3) ||
            (report.announced && prediction.anchors == 1 &&
             memcmp(prediction.last.root, report.root, sizeof(report.root))))
            report.invalidate(awdl_report::WithdrawCause::Follows);
    }
    bool follows() const {
        return generation == report.lifetime && prediction.anchors == 3 && !prediction.rejectStreak &&
            (prediction.series.locks == report.window.lock
             || (report.evidence.confirmed && report.confirmedLock && prediction.series.locks == report.confirmedLock)
            ) && !memcmp(prediction.last.root, report.root, 6);
    }
    // Evaluate the target EAW against both measured and native schedules in gate order.
    PlanTerm reportPlanTerm(uint32_t target, bool bridge = false) const {
        const auto &anchor = prediction.last;
        const auto &native = bridge ? confirmed.plan : prediction.series.nativePlan;
        if (!anchor.channelsKnown) return PlanTerm::ChannelsUnknown;
        if (anchor.entries != 16) return PlanTerm::Entries;
        if (anchor.step != 3) return PlanTerm::Step;
        if (!(anchor.channelMask & (1u << ((target/4)%16)))) return PlanTerm::ParentSlot;
        if (native.count() != 16) return PlanTerm::NativeCount;
        if (native.bytes[7] != 3) return PlanTerm::NativeStep;
        if (bridge ? native.channel(native.bytes,native.slot(target)) != awdl_link::channel() : reportNativeBlockers(target) != 0)
            return PlanTerm::NativeBlocker;
        if (shadowBlockers(target,true)) return PlanTerm::ShadowBlocker;
        return PlanTerm::Ok;
    }
    bool reportPlan(uint32_t target) const {
        return reportPlanTerm(target) == PlanTerm::Ok;
    }
    unsigned strongAnchors = 0;
    // Successful family SETs belong to this HAL attachment, across VIF cycles.
    bool nativeEnabled = false;
    // Only our own 46 can preserve a previous enable for passive scoring.
    bool withdrawnEnable = false;
    // A successful current-VIF SET 117 fences borrowed SET 151 callbacks,
    // independently of the RX generation (scans can restart RX while AWDL stays enabled).
    uint64_t syncEpoch = 0, templateEpoch = 0;
    void acceptedSyncSet(uint64_t now = 0, uint64_t entryNs = 0) {
        (void)entryNs;
        retainedMi.descriptor.length = 0;
        passiveGeneration = 0;
        if (!silentSuccessorNs && !takeoverSuccessor) successorLossNs = 0;
        const auto entry = entryNs ? entryNs : now;
        if (entry > report.last117EntryNs) report.last117EntryNs = entry;
        report.last117Ns = now;
        waitingForSuccessor(now);
        clearDeferredMi(Dropped);
        layoutNs = 0;
        invalidateDriverEvidence(now);
        report.forgetFollower(); // Retire both post-46 witnesses.
        ++syncEpoch;
        templates.latest = -1;
        templates.previousAW[0] = awdl_prediction::unavailable;
    }
    void disableNative() {
        report.forgetFollower();
        if (nativeEnabled || !syncRequested) retireService151();
        // A manager sample can close native gates between two SETs.
        // Only the actual enable epoch identifies the stored TX service offer.
        if (!txTrial || !syncRequested)
            templateEpoch = 0;
        withdrawnEnable = nativeEnabled = false;
        shadow.disqualify(awdl_shadow::blockedBy(awdl_shadow::NativeDisabled));
    }
    bool nativeTiming = false, nativePresence = false;
    void recordGate(GateSample sample, uint64_t lifetime) {
        stats.gate.record(sample);
        if (lifetime != generation) return;
        if (sample.state != 2 || !(sample.flags & 2)) forgetWaitOffer();
        if (report.driverConfirmed && (sample.state != 2 || !(sample.flags & 2)))
            stopDriverTx(awdl_report::Evidence::NativeOff,armClock ? armClock() : report.driverConfirmed);
        nativeDataGate = sample.state && (sample.flags & 2);
        nativeEnabled = (sample.flags & 2) != 0;
        if (nativeEnabled) withdrawnEnable = false;
        else if (!withdrawnEnable
                 && !coldBootstrap()
                 && !(report.announced && driverSyncRequested())
                 ) disableNative();
    }
    void acceptedConfig(int request, const void *descriptor, uint64_t now = 0) {
        const auto *d = static_cast<const uint8_t *>(descriptor);
        if (request == 116)
            nativeTiming = awdl_prediction::u32(d)==0 && awdl_prediction::u32(d+4)==16 &&
                awdl_prediction::u32(d+8)==16 && awdl_prediction::u32(d+12)==16 && awdl_prediction::u32(d+16)!=0;
        ++txRevision;
        if (request == 136) memcpy(presenceWords,d,sizeof(presenceWords));
        if (request == 136) nativePresence = awdl_prediction::u32(d+4)==4;
        if (request == 129) {
            auto &plan = prediction.series.nativePlan;
            auto old = plan;
            plan.accept(d);
            bool replaced = true;
            // Only a posted 41 commits us to a slot in the previous plan.
            const bool planChanged = old.size() != plan.size() || memcmp(old.bytes, plan.bytes, plan.size()) ||
                old.paddingOmitted != plan.paddingOmitted;
            const bool changed = planChanged || memcmp(old.bytes, d, plan.header);
            const auto oldMask = old.mask44(), newMask = plan.mask44();
            bool compatible = report.announced && !report.withdraw && nativeTiming &&
                old.observed && plan.count() == 16 && plan.bytes[7] == 3 &&
                !old.paddingOmitted && !plan.paddingOmitted &&
                !memcmp(old.bytes, plan.bytes, plan.header) &&
                (!report.outstanding || (newMask & (1u << plan.slot(report.window.target))));
            if (txTrial) {
                const auto served = awdl_tx::servedSlots(plan);
                if ((!old.observed || planChanged) && wideNow(now))
                    count(planTransfer44[__builtin_popcount(served)]);
                retainedSlots &= served;
                removedSlots = (removedSlots | awdl_tx::servedSlots(old)) & ~served;
            }
            if (txTrial && changed && confirmed.adopted && confirmedContext()) {
                if (!awdl_tx::rootPlanHeader(plan) || !nativeTiming ||
                    !(awdl_tx::servedSlots(confirmed.plan) & awdl_tx::servedSlots(plan) & prediction.last.channelMask))
                    confirmed.lock = 0;
                else confirmed.plan = plan;
            }
            if (txTrial && changed && report.announced && !report.withdraw &&
                nativeTiming && awdl_tx::rootPlanHeader(old) && awdl_tx::rootPlanHeader(plan) &&
                !memcmp(old.bytes,plan.bytes,plan.header)) {
                const auto shared = prediction.last.channelMask & awdl_tx::servedSlots(old) &
                    awdl_tx::servedSlots(plan);
                if (!follows() && !(report.awaiting && shared && awdl_air::same(report.root,air.master.a.root)))
                    replaceReportPlan(ChangedLock);
                else if (!shared) replaceReportPlan(Disjoint);
                else {
                    ++planDecisions[Refresh];
                    if (confirmedContext()) {
                        // Explicit slot removals also apply to retained coverage.
                        const auto allowed = awdl_tx::servedSlots(plan);
                        for (unsigned i=0; i<16; ++i)
                            if (!(allowed & (1u<<i)))
                                confirmed.plan.bytes[plan.header+i*plan.stride] = 0;
                    }
                    if (report.outstanding && !(shared & (1u << plan.slot(report.window.target))))
                        skipDriverOpening();
                }
                compatible = true;
            }
            replaced = !compatible;
            if (changed && compatible) {
                auto &evidence = report.evidence;
                auto &post = evidence.posts[(evidence.written - 1) % 64];
                count(evidence.planAdopted);
                count(post.planAdopted);
                const unsigned added = __builtin_popcount(newMask & ~oldMask);
                const unsigned removed = __builtin_popcount(oldMask & ~newMask);
                count(evidence.planSlotsAdded, added);
                count(evidence.planSlotsRemoved, removed);
                count(post.planSlotsAdded, added);
                count(post.planSlotsRemoved, removed);
                post.old44Mask = oldMask;
                post.adopted44Mask = newMask;
            }
            report.config(request, d, changed, now, compatible);
            if (replaced) shadow.planReplaced = true;
        }
        if (request == 116) {
            if (memcmp(d,report.sync,sizeof(report.sync))) ++timingRevision;
            if (!memcmp(d,report.sync,16) && report.scheduledPeriod(report.sync[4]) &&
                report.sync[4] != awdl_prediction::u32(d+16) && report.scheduledPeriod(awdl_prediction::u32(d+16)))
                air.lastPeriodChange = now;
            report.config(request, d, memcmp(d, report.sync, sizeof(report.sync)), now);
            memcpy(report.sync, d, sizeof(report.sync));
        } else if (request == 136) report.config(request, d, !nativePresence, now);
        // Re-evaluate all native grant gates after a successful SET.
        if (shadow.phase != awdl_shadow::Idle) {
            const auto blockers = nativeShadowBlockers(shadow.w.target);
            if (blockers) shadow.disqualify(blockers);
        }
    }
    awdl_prediction::SetHistory sets, preDeliverySets;
    awdl_prediction::TemplateHistory templates; // Accepted SET evidence
    unsigned head = 0, depth = 0;
    uint64_t generation = 1;
    bool started = false;
    Reason reason = Armed;
    Window<scanLimit> scanWindow;
    uint64_t burstStartNs = 0, lastRequestNs = 0;
    bool awaitingScanLock = false;
    Window<txLimit> txWindow;

    const awdl_prediction::TemplateSummary *familyTemplate() const {
        return templates.latest < 0 ? nullptr : &templates.summary[templates.latest];
    }
    uint32_t nativeBlockers(uint32_t target) const {
        using namespace awdl_shadow;
        uint32_t mask = 0;
        if (!nativeEnabled) mask |= blockedBy(NativeDisabled);
        if (!nativeTiming) mask |= blockedBy(Timing);
        if (!nativePresence) mask |= blockedBy(Presence);
        const auto &plan = prediction.series.nativePlan;
        if (!plan.count()) mask |= blockedBy(No129);
        else if (plan.channel(plan.bytes, plan.slot(target)) != awdl_link::channel())
            mask |= blockedBy(NativeSlot);
        return mask;
    }
    uint32_t reportNativeBlockers(uint32_t target) const {
        auto mask = nativeBlockers(target);
        if (coldBootstrap()
            || (report.announced && driverSyncRequested())
            ) mask &= ~awdl_shadow::blockedBy(awdl_shadow::NativeDisabled);
        return mask;
    }
    uint32_t nativeShadowBlockers(uint32_t target) const {
        auto mask = reportNativeBlockers(target) & ~awdl_shadow::blockedBy(awdl_shadow::NativeSlot);
        if (withdrawnEnable) mask &= ~awdl_shadow::blockedBy(awdl_shadow::NativeDisabled);
        return mask;
    }
    uint32_t shadowBlockers(uint32_t target, bool channelOK) const {
        using namespace awdl_shadow;
        uint32_t mask = nativeShadowBlockers(target);
        const auto &last = prediction.last;
        if (last.period != 16 || last.common < last.period) mask |= blockedBy(Timing);
        if (last.presence != 4) mask |= blockedBy(Presence);
        if (strongAnchors < 3) mask |= blockedBy(WeakAnchors);
        if (prediction.rejectStreak) mask |= blockedBy(RejectStreak);
        if (!channelOK) mask |= blockedBy(ChannelDFS);
        if (reason != Armed) mask |= blockedBy(Breaker);
        return mask;
    }
    // What a family template request saw when it entered the driver.
    struct TemplateEntry {
        int request = 0;
        uint64_t generation = 0, syncEpoch = 0, relockRevision = 0, arm = 0, withdrawals = 0;
        bool awdlInterface = false;
    };
    // Whether an accepted template request still belongs to the state it entered in. One
    // that does not is not stored. A sync template dropped this way is newer than the one
    // we hold, so the held one is marked as superseded.
    bool admitEnteredTemplate(const TemplateEntry &entry) {
        bool current = entry.generation == generation && entry.syncEpoch == syncEpoch;
        current = current && entry.relockRevision == relock.revision;
        current = current && !(entry.request == 151 && entry.arm != liveServiceArm()) &&
            !(txTrial && (report.postingWithdrawal || entry.withdrawals != report.evidence.withdrawals));
        if (!current && entry.request == 151 && entry.awdlInterface) noteNewer151Dropped();
        return current;
    }
    void revoke(uint64_t now = 0) {
        (void)now;
        stopDriverTx(awdl_report::Evidence::Profile,now);
        takeoverSuccessor = false;
        takeoverHold.clear(now);
        directRootNs = successorLossNs = silentSuccessorNs = 0;
        const auto priorSplits = treeView.splits;
        awdl_tx::resetInPlace(treeView); // No stack temporary for the vote table.
        treeView.splits = priorSplits;
        treeCounters.previous = awdl_air::TreeView::AllowedNoEvidence;
        clearDeferredMi(Dropped);
        shadow.timeFollowing(nullptr,now);
        stale = {};
        forgetWaitOffer();
        startTemplateWait(now);
        // Epoch retirement invalidates the witness even when the
        // first election of the next arm has no incumbent to replace.
        if (now > opening151FloorNs) opening151FloorNs = now;
        nonRootFloorNs = opening151FloorNs;
        prediction.airManaged = nativeDataGate = rootProfileValid = false;
        if (air.following()) air.retire(air.lastHeard() > air.since ? air.lastHeard() : air.since);
        // A retired lifetime's manager cannot qualify another opening.
        redraw.valid = false;
        if (prediction.anchors) report.observeAnchor(prediction.last);
        report.forgetFollower();
        // Retiring the epoch also retires its election responses.
        if (report.awaiting || report.evidence.confirmed) report.trip(awdl_report::FamilyRole);
        // Keep the initiating cause across deferred withdrawal.
        report.invalidate(reason == Armed ? awdl_report::WithdrawCause::Follows :
                          awdl_report::WithdrawCause::PeerBreaker);
        shadow.revoke();
        strongAnchors = 0;
        withdrawnEnable = nativeEnabled = false;
        templates.latest = -1;
        prediction.lose(awdl_prediction::Lifetime,now);
        templates.previousAW[0] = templates.previousAW[1] = awdl_prediction::unavailable;
        ++generation;
        count(stats.epochEnd, depth);
        discardFrames();
    }
    void discardFrames() {
        while (depth) {
            memset(&queue[head], 0, sizeof(Frame));
            head = (head + 1) % capacity;
            --depth;
        }
    }
    // A quiet deadline belongs to the event, even if a different
    // breaker takes precedence before it expires. All deadlines use host ns.
    uint64_t breakerSince = 0, quietUntil = 0, selfResets[Reasons]{}, rejectedRoam[3]{};
    uint64_t reportResets[awdl_report::LockLost+1]{};
    uint32_t sampledReportTrips = 0;
    bool needsRecovery() const {
        return rearm.tracking || reason != Armed || report.evidence.reason;
    }
    uint64_t quietLeft(uint64_t now) const {
        return quietUntil > now ? quietUntil-now : 0;
    }
    void extendQuiet(uint64_t now, uint64_t duration) {
        if (quietUntil < now+duration) quietUntil = now+duration;
    }
    bool recoverableRx() const {
        return reason > Armed && reason < Reasons;
    }
    void tryRearm(RearmRefusal station, uint64_t profile, uint64_t now) {
        if (!needsRecovery()) return;
        rearm.tracking = true;
        const bool rx = recoverableRx();
        const auto trip = report.evidence.reason;
        const bool inArm = txTrial && report.liveTripNs && !rx;
        const bool reporting = trip > awdl_report::Armed && trip <= awdl_report::LockLost;
        // The live owner must finish the trip and its outstanding report first.
        if (txTrial && !inArm) return;
        if (!inArm && reporting && sampledReportTrips != report.evidence.trips) {
            sampledReportTrips = report.evidence.trips;
            rearm.interrupt(RearmRefusal::Stability);
        }
        if (!rx && !reporting) { rearm.refused = RearmRefusal::OtherTrip; return; }
        if (inArm) {
            if (!reporting) return;
            if (txPaused || scanHold) station = RearmRefusal::ScanOrRoam;
            if (!air.following() || !rootProfileValid || !continuousLockNs || now < continuousLockNs) {
                if (station == RearmRefusal::None) station = RearmRefusal::Stability;
            } else {
                rearm.stableSince = continuousLockNs;
                rearm.profile = profile;
                rearm.timing = true;
            }
        }
        auto refusal = rearm.admission(station, profile, now,
            report.announced || report.withdraw || report.postingWithdrawal
            || report.outstanding
            );
        if (quietLeft(now)) { rearm.refused = RearmRefusal::Stability; return; }
        // Exhausted authorization still bars automatic arms. It must not pin
        // a peer or report reason forever, or spend a nonexistent budget slot.
        const bool budgetFull = !rearm.available(now);
        if (!inArm && refusal == RearmRefusal::Budget && rearm.stableMs >= 5000 &&
            !reportAnnounced() && !report.withdraw && !report.postingWithdrawal && !report.outstanding)
            refusal = RearmRefusal::None;
        if (inArm && refusal == RearmRefusal::None) {
            // The report owner retired the announcement. Retain the air lock and TX templates.
            if (trip == awdl_report::FamilySilent) {
                presenceReset = report.lastSilentNs;
                silentResetEpoch = syncEpoch;
                silentResetGeneration = generation;
            }
            report.resetAttempt(false);
            report.evidence.reason = awdl_report::Armed;
            currentTreeRearmNs = now;
            ++reportResets[trip];
            ++rearm.reports;
            rearm.lastReason = 128; // In-arm report recovery.
            rearm.refused = RearmRefusal::None;
            rearm.commit(now);
            retryPending = true;
            nativeDataGate = false;
            replaceReportPlan(ReportRecovery);
            return;
        }
        if (refusal != RearmRefusal::None) rearm.refused = refusal;
        else {
            // A recoverable RX trip revokes latest before 46. Only a
            // direct follower matched to this withdrawal may reuse that older 151.
            const bool withdrawn151 = reporting && report.evidence.withdrawn && report.last151NamesRoot &&
                report.withdrawalEpoch == syncEpoch && templates.summary[0].hasElection &&
                !templates.summary[0].topIsLocal && templates.summary[0].hops == 1;
            const bool keep151 = (templates.latest == 0 || withdrawn151) && templates.summary[0].lastValid &&
                templateEpoch && templateEpoch == syncEpoch;
            const auto previousAW = templates.previousAW[0];
            revoke(now);
            shadow.watch = shadow.finished = false;
            if (keep151) {
                templates.latest = 0;
                templates.previousAW[0] = previousAW;
                count(rearm.templatesKept);
            }
            for (auto &summary : templates.summary) {
                if (keep151 && &summary == &templates.summary[0]) continue;
                const auto valid = summary.valid, invalid = summary.invalid;
                summary = {};
                summary.valid = valid;
                summary.invalid = invalid;
            }
            // A lost lock requires fresh role evidence after the station fence.
            report.resetAttempt(keep151 && trip != awdl_report::LockLost);
            rearm.lastReason = rx ? (reason == TxPressure ? 4u : 1u) : 0u;
            if (rx && reason != StationChange && reason != TxPressure) rearm.lastReason = 0;
            if (reporting) {
                if (trip == awdl_report::LockLost) rearm.lastReason |= 64u; // Fenced following loss.
                else if (trip == awdl_report::FamilyPlan) rearm.lastReason |= 32u;
                else if (trip == awdl_report::FamilyDeclined) rearm.lastReason |= 16u;
                else if (trip == awdl_report::TxPressure) rearm.lastReason |= 8u;
                else if (trip == awdl_report::Station) rearm.lastReason |= 2u;
            }
            if (reason == TxPressure) txWindow.next = txWindow.used = 0;
            if (rx) ++selfResets[reason];
            if (reporting) ++reportResets[trip];
            if (reason == ScanRate) { scanWindow.next = scanWindow.used = 0; }
            demandTrip = false;
            quietUntil = breakerSince = 0;
            if (rx) { reason = Armed; ++rearm.rx; }
            if (reporting) { report.evidence.reason = awdl_report::Armed; ++rearm.reports; }
            if (budgetFull) { rearm.tracking = rearm.stationAfterFamilyTrip = false; return; }
            rearm.commit(now);
        }
    }
    bool scanPaused() const {
        // Both report trial pins keep even the first scan-rate trip for the boot.
        return false;
    }
    bool monitoring() const {
        return started && (reason == Armed || scanPaused());
    }
    ScanPause scanPause(uint64_t now) const {
        if (reason != ScanRate) return NoPause;
        return WaitQuiet; // tryRearm owns release after quiet and station stability.
        if (!scanPaused()) return BootLatched;
        return now - lastRequestNs < windowNs ? WaitQuiet : WaitRoot;
    }
    void trip(Reason why, bool rejectedRequest = false, uint64_t now = 0) {
        if (!started && !txTrial && why != StationChange && why != DfsOrRoamRequest) return;
        uint64_t duration = 5000000000ULL;
        if (why == DfsOrRoamRequest) duration = rejectedRequest ? 30000000000ULL : scanGapNs;
        if (why == ScanRate) duration = windowNs;
        extendQuiet(now,duration);
        rearm.tracking = true;
        rearm.interrupt(RearmRefusal::Stability);
        if (reason != why) breakerSince = now;
        // A forbidden DFS/forced-roam request keeps the existing peer breaker.
        if (why == DfsOrRoamRequest && rejectedRequest) recoverRoam = false;
        if (why == DfsOrRoamRequest) rearm.interrupt(RearmRefusal::ScanOrRoam);
        if (reason == why) return;
        if (why == TxPressure) {
            rearm.tracking = true;
            report.trip(awdl_report::TxPressure);
        }
        if (txTrial && why == DfsOrRoamRequest && !rejectedRequest) {
            recoverRoam = true;
            report.requestWithdrawal(awdl_report::WithdrawCause::Scan);
            report.invalidate(report.pendingCause);
            rearm.tracking = true;
        }
        reason = why;
        count(stats.trips[why]);
        shadow.disqualify(awdl_shadow::blockedBy(awdl_shadow::Breaker));
        revoke(now);
    }
    bool acquireRoot(uint64_t now) const {
        if (txTrial) return true; // observeAir owns the live pause and breaker checks.
        return reason == Armed ? scanQuiet(now) : scanPause(now) == WaitRoot;
    }
    bool scanQuiet(uint64_t now) const {
        return !stats.scanBursts || now - lastRequestNs >= scanGapNs;
    }
    // Census at origin survives a clean trip inside the same request.
    bool recordScanRequest(uint64_t now) {
        rearm.interrupt(RearmRefusal::ScanOrRoam);
        if (reason != Armed) extendQuiet(now,reason == ScanRate ? windowNs : scanGapNs);
        const bool newBurst = scanQuiet(now);
        if (stats.scans) {
            const unsigned capacity = sizeof(stats.scanGapsNs) / sizeof(stats.scanGapsNs[0]);
            if (stats.scanGapCount == capacity) {
                memmove(stats.scanGapsNs, stats.scanGapsNs + 1, (capacity - 1) * sizeof(uint64_t));
                --stats.scanGapCount;
            }
            stats.scanGapsNs[stats.scanGapCount++] = now - lastRequestNs;
        }
        lastRequestNs = now;
        count(stats.scans);
        return newBurst;
    }
    void scan(uint64_t now) {
        const bool newBurst = recordScanRequest(now);
        if (!txPaused)
        if (report.outstanding) report.trip(awdl_report::Scan);
        if (scanPaused()) {
            // A new origin during reacquisition invalidates even a partial root lock.
            revoke(now);
            return;
        }
        if (!started || reason != Armed) return;
        awaitingScanLock = true;
        if (newBurst) {
            burstStartNs = now;
            count(stats.scanBursts);
            if (scanWindow.exceeds(now)) { trip(ScanRate,false,now); return; }
        } else if (now - burstStartNs >= scanSpanNs) {
            trip(ScanRate,false,now);
            return;
        }
        revoke(now); // Every origin invalidates queued handoffs, the lock and the current grant.
    }
    // Output calls per path in the current second, their per-second peaks, and the counts
    // of the second in which the demand limit ended the arm.
    struct OutputLoad {
        uint64_t second = 0;
        uint32_t current[Outputs]{}, peak[Outputs]{}, atTrip[Outputs]{};
        // Accept deferred stack counts in one operation.
        void note(Output path, uint64_t nowUs, unsigned calls = 1) {
            const auto s = nowUs/1000000;
            if (s != second) { second = s; memset(current,0,sizeof(current)); }
            count(current[path],calls);
            if (current[path] > peak[path]) peak[path] = current[path];
        }
    } outputLoad;
    awdl_tx::CallRate stackCalls;
    // Packets plus kicks per second. The reference Mac peaked at 6.36 MB in one second,
    // about 4400 full packets and at most as many kicks. A call costs one short section
    // under the peer lock; a packet beyond the data queue is dropped there.
    static constexpr uint32_t stackCallLimit = 32768;
    void demandRunaway(uint64_t now) {
        memcpy(outputLoad.atTrip,outputLoad.current,sizeof(outputLoad.atTrip));
        demandTrip = true; // synchronous producer veto under this lock
        trip(TxPressure,false,now);
    }
    void output(Output path, uint64_t now, unsigned calls = 1) {
        static_assert(Outputs == 19, "report response histogram");
        report.responses(now, [&](awdl_report::Post &post) { count(post.tx[path],calls); });
        count(stats.tx[path],calls);
        if (txTrial) {
            // The stack is alive and uses the interface. The paths after the output calls
            // stand for requests, which the station interface can issue as well: on the
            // AWDL interface its own entry has already noted them.
            if (path < Immediate) noteFamilyActivity(now,FamilyRootRole::StackSign);
            outputLoad.note(path,now/1000,calls);
            if (path <= Kick && txMode() == awdl_tx::Mode::Follower) followerOutput[path] += calls;
            // A packet handed to the VIF is bounded by the data queue, which drops when it
            // is full. A queue kick accompanies such packets and owns none. In every role
            // these two are limited only against a true runaway, far above any transfer.
            if (path == Vif || path == Push || path == Kick) {
                return;
            }
            if (!activeDemand.record(now/1000,path <= BpfOther)) demandRunaway(now);
            return;
        }
        if ((monitoring() || recoverableRx()) && txWindow.exceeds(now)) {
            rearm.interrupt(RearmRefusal::Stability);
            trip(TxPressure,false,now);
        }
    }
    // Requests the family makes to send, to time the radio or to change channel, refused
    // as a SET at every time. 164, real-time traffic to a peer, is not on this list:
    // it is accepted so that Sidecar's session does not end at it, and it
    // is noted, not served (AwdlTrafficRegistration.hpp).
    // 143 stays on it. The controller accepts the one 143 that names the family's
    // real-time peer, after this list refused it (AwdlRealTimePeer.hpp).
    static bool bootDenied(int n) {
        switch (n) {
        case 2: case 216: case 143: case 149: case 155: case 189: case 208: case 225: case 229:
        case 241: case 242: case 243: case 342: case 344: case 349: return true;
        }
        return false;
    }
    // Any request on the AWDL interface shows a family that is running. The request policy
    // below is also reached from the station interface, which says nothing about it, so
    // only the AWDL interface's own entry calls this.
    void noteAwdlRequest(uint64_t now) { if (txTrial) noteFamilyActivity(now); }
    bool deny(int n, bool set, uint64_t now) {
        // Once input has run, later native timers must receive terminal errors
        // even across a scan, breaker trip, or VIF removal.
        if (set) {
            switch (n) {
            case 149: output(Immediate, now); break;
            case 225: output(Automatic, now); break;
            case 342: output(Secondary, now); break;
            case 151: output(Template, now); break; // stored for GET only
            case 208: output(Mode, now); break;
            // Offloads can schedule frames without going through outputPacket.
            case 189: output(BeaconOffload, now); break;
            case 229: output(Advertisers, now); break;
            case 242: output(RangingStart, now); break;
            case 243: output(RangingAuthenticate, now); break;
            case 349: output(SoftApCsa, now); break;
            }
        }
        if (set && bootDenied(n)) return true;
        if (!started) return false;
        switch (n) {
        case 167: case 262: case 263:
            ++rejectedRoam[n == 167 ? 0 : n == 262 ? 1 : 2];
            trip(DfsOrRoamRequest,true,now);
            return true;
        case 2: case 216: return set && monitoring();
        case 143: case 149: case 155: case 189: case 225: case 229:
        case 241: case 242: case 243: case 342: case 344: case 349: return true;
        default: return false;
        }
    }
    void request(int n, bool set, bool ok) {
        unsigned i = 0;
        while (i + 1 < requestBins && requests[i] != n) ++i;
        count(stats.ioctl[(set ? 2 : 0) + !ok][i]);
        requestLedger.note(n,set,ok,armClock ? armClock() : 0);
    }
    // Every request the family or its daemons dispatch on the AWDL interface since the arm
    // start, by its number, including numbers the fixed histogram does not name: how often
    // it succeeded and failed as GET and as SET, and the host time of its first and last
    // call. Numbers, counts and times only.
    struct RequestLedger {
        static constexpr unsigned rows = 48;
        struct Row { uint64_t number, getOk, getError, setOk, setError, firstNs, lastNs; } row[rows]{};
        uint64_t overflow = 0;
        void note(int number, bool set, bool ok, uint64_t now) {
            Row *slot = nullptr;
            for (auto &r : row) {
                if (r.number == uint64_t(number)+1) { slot = &r; break; }
                if (!r.number && !slot) slot = &r;
            }
            if (!slot) { ++overflow; return; }
            if (!slot->number) { slot->number = uint64_t(number)+1; slot->firstNs = now; }
            ++(set ? (ok ? slot->setOk : slot->setError) : (ok ? slot->getOk : slot->getError));
            slot->lastNs = now;
        }
    } requestLedger;
    // The peer the family sets up for real-time traffic, and what it asks of the driver
    // for it (AwdlRealTimePeer.hpp). It outlives an arm: the family's entry does too.
    awdl_realtime::Setup realTime;
    // The election restarts with the arm. Its settings do not: the candidate floor keeps
    // the family's value, or the default. A zeroed floor of 0 dBm would call every sender
    // weak, however strong its signal.
    void restartElectionForArm() {
        const int floor = air.rssiThreshold;
        const bool fromFamily = air.familyRssiThreshold;
        const auto sets = air.rssiThresholdSets;
        awdl_tx::resetInPlace(air);
        if (fromFamily) {
            air.rssiThreshold = floor;
            air.familyRssiThreshold = true;
        }
        air.rssiThresholdSets = sets;
        // In place as well: an assigned temporary of this table would be 2.7 KB of kernel stack.
        awdl_tx::resetInPlace(requestLedger);
    }
    // Recheck the same TLV 24 policy at queue admission and native entry.
    enum FamilyRoute { ForeignHigher, Relocking, Ambiguous, HoldExpired, Selected, HeldTree, Foreign };
    // Peer frames withheld from the family only because a scan lock was pending.
    uint64_t scanLockWithheld = 0;
    uint64_t familyFiltered[4]{}, foreignDelivered = 0;
    // Only a strictly losing foreign tree may reach the native election outside a hold.
    FamilyRoute familyRoute(const uint8_t *tree, bool ambiguous) const {
        const bool moving = relock.since || parentRelockNs || relock.heldReport;
        if (!txTrial || (!report.announced && !moving && !air.following())) return Selected;
        if (ambiguous) return Ambiguous;
        if (!tree) return moving ? Relocking : Selected;
        const auto &master = air.master.a;
        if ((reportAnnounced() && awdl_air::same(tree,report.root)) ||
            (air.following() && awdl_air::same(tree,master.root)) ||
            (relock.since && awdl_air::same(tree,relock.candidate)) ||
            (moving && takeoverSuccessor && awdl_air::same(tree,lostRoot))) return Selected;
        if (takeoverHold.names(tree)) return HeldTree;
        const auto *selected = air.following() ? master.root : report.root;
        const auto metric = air.following() ? master.metric : report.currentReply().inputs.metric;
        const auto rank = awdl_prediction::u32(tree+20);
        if (rank && metric && (rank < metric || (rank == metric && memcmp(tree,selected,6) < 0)))
            return Foreign;
        return moving && !metric ? Relocking : ForeignHigher;
    }
    // Remember actual native PSF/MIF handoffs without publishing transmitter addresses.
    void noteFamilyPeer(const uint8_t *sender, uint64_t now) {
        auto *slot = report.handoffSlot(sender,now);
        if (!slot) return; // A diagnostic allocation failure cannot block native delivery.
        memcpy(slot->sender,sender,sizeof(slot->sender));
        slot->seen = now;
    }
    // Count distinct native senders observed within the trailing five seconds.
    unsigned familyPeerCount(uint64_t now) const {
        unsigned peers = 0;
        for (auto *page = &report.aliases; page; page = page->next)
            for (const auto &peer : page->delivered)
                if (peer.seen && now >= peer.seen && now-peer.seen < 5*awdl_air::secondNs) ++peers;
        return peers;
    }
    // The production classifier has already validated every TLV extent.
    bool observe(const uint8_t *mpdu, unsigned length, unsigned channel,
                 unsigned freq, int rssi, uint32_t gp2, bool ready, uint64_t nowNs = 0) {
        (void)nowNs;
        const bool actionEligible = ready;
        const uint8_t *announced = nullptr;
        bool ambiguous = false;
        const uint8_t *legacy = nullptr;
        bool legacyAmbiguous = false;
        awdl_prediction::Slice arpa{};
        bool repeatedArpa = false;
        uint64_t seen = 0;
        // Hand the native parser the action through its last complete TLV.
        const auto limit = awdl_rx::actionHeaderLimit(mpdu,length);
        unsigned offset = 40;
        while (offset < limit) {
            unsigned type = mpdu[offset];
            if (type == 16) {
                repeatedArpa |= arpa.p != nullptr;
                arpa = {mpdu+offset+3,awdl_prediction::u16(mpdu+offset+1)};
            }
            if (type == 5) {
                if (legacy || awdl_prediction::u16(mpdu+offset+1) != 21) legacyAmbiguous = true;
                else legacy = mpdu+offset+3;
            }
            if (type == 24 && awdl_prediction::u16(mpdu+offset+1) != 40) ambiguous = true;
            if (type == 24 && awdl_prediction::u16(mpdu+offset+1) == 40) {
                ambiguous |= announced != nullptr;
                announced = mpdu+offset+3;
            }
            seen |= uint64_t(1) << (type < 32 ? type : 32);
            offset += 3 + mpdu[offset+1] + (unsigned(mpdu[offset+2]) << 8);
        }
        if (announced && (legacyAmbiguous || !awdl_air::individual(announced) ||
            (legacy && (!awdl_air::same(legacy+5,announced) ||
                        awdl_prediction::u32(legacy+11) != awdl_prediction::u32(announced+20))))) ambiguous = true;
        // An unusual or missing election TLV does not hide the transmitter from RX.
        if (actionEligible && txTrial && channel == awdl_link::channel() && nowNs &&
            (mpdu[4]&1) && !(seen & (uint64_t(1)<<29)) &&
            (mpdu[30] == 0 || mpdu[30] == 3) && !memcmp(mpdu+16,configBssid,6)) {
            // Any valid PSF/MIF refreshes its transmitter, whichever tree it announces.
            dataPeers.observe(mpdu+10,ambiguous ? nullptr : announced,generation,nowNs);
            if (arpa.p && !repeatedArpa) {
                if (auto *peer = dataPeers.observed(mpdu+10,generation))
                    dataPeers.observeHost(*peer,arpa.p,arpa.n,air.following() &&
                        awdl_air::same(peer->ta,air.master.a.sender));
            }
        }
        for (unsigned i = 0; i < 33; ++i)
            if (seen & (uint64_t(1) << i)) count(stats.tlv[i]);
        if (!(mpdu[4] & 1)) { count(stats.unicast); return false; }
        if (seen & (uint64_t(1) << 29)) { count(stats.steering); return false; }
        const auto route = familyRoute(announced,ambiguous);
        if (ready && route < Selected) { ++familyFiltered[route]; ready = false; }
        // After a scan, peer frames wait for a fresh lock on the root we follow. While the
        // family elects us we are the root and follow nobody: there is no such lock to wait
        // for, and the family must keep hearing its peers. It elects from these frames and
        // accepts data only from peers it knows.
        // The family's latest template may name us without being current for our generation,
        // which a scan retires. It is still the family's statement until its next one.
        const bool lockPending = awaitingScanLock && prediction.anchors != 3
            && !(txTrial && !air.following() && (familyElectsSelf() ||
                 (!familyRoot.newer151Dropped && templateEpoch && templateEpoch == syncEpoch &&
                  storedTemplateNames(familyRoot.local))))
            ;
        if (!ready || reason != Armed || lockPending) {
            count(stats.disabled);
            if (ready && reason == Armed) ++scanLockWithheld;
            return false;
        }
        // Only a real lock settles the request. As root it stays pending, for the time we
        // follow a sync master again.
        if (prediction.anchors == 3) awaitingScanLock = false;
        if (rssi == -256 || !((channel == 6 && freq == 2437) ||
            (channel == 44 && freq == 5220) || (channel == 149 && freq == 5745))) {
            count(stats.metadata); return false;
        }
        if (depth == capacity) { count(stats.full); return false; }
        Frame &f = queue[(head + depth) % capacity];
        memcpy(f.meta.sender, mpdu + 10, 6);
        f.meta.version = 1;
        f.meta.channel = channel;
        f.meta.band = channel == 6 ? 8 : 16;
        f.meta.rssi = rssi;
        f.meta.gp2 = gp2;
        f.generation = generation;
        f.length = offset - 24;
        memcpy(f.body, mpdu + 24, f.length);
        f.treeOffset = announced ? unsigned(announced-(mpdu+24)) : 0;
        f.ambiguousTree = ambiguous;
        f.receivedNs = nowNs;
        f.wasHeld = route == HeldTree;
        ++depth;
        if (depth > stats.high) stats.high = depth;
        return depth == 1;
    }
    bool pop(Frame &f) {
        if (!depth) return false;
        f = queue[head];
        memset(&queue[head], 0, sizeof(Frame));
        head = (head + 1) % capacity;
        --depth;
        return true;
    }
    bool enter(const Frame &f, bool live, bool channel = true) {
        if (!channel || !live || reason != Armed || generation != f.generation) {
            count(stats.refused[!channel ? Evidence::RefusedChannel : !live ? Evidence::RefusedNotLive :
                                reason != Armed ? Evidence::RefusedNotArmed : Evidence::RefusedGeneration]);
            count(stats.epochEnd); return false;
        }
        const auto route = familyRoute(f.treeOffset ? f.body+f.treeOffset : nullptr,f.ambiguousTree);
        if (route < Selected) {
            ++familyFiltered[f.wasHeld && route == ForeignHigher ? HoldExpired : route];
            count(stats.disabled);
            return false;
        }
        if (route == HeldTree) ++takeoverHold.counts.delivered;
        if (route == Foreign) ++foreignDelivered;
        noteFamilyPeer(f.meta.sender,armClock ? armClock() : f.receivedNs);
        started = true;
        count(f.body[6] == 3 ? stats.mif : stats.psf);
        return true;
    }
    void returned(bool result, uint64_t ns) {
        count(result ? stats.yes : stats.no);
        if (ns > stats.maxCallNs) stats.maxCallNs = ns;
    }
};
}
