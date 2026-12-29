// SPDX-License-Identifier: GPL-2.0
// The reports that tell the family of a master we follow: one native indication pair per
// verified receive-only grant.
// Holds the reasons a report trips or is withdrawn, the timing evidence of the opening
// callback, OpenGates (why an opening was not posted), Wait151 (the waits for the family's
// SET 151), Evidence (the address-free numbers that enter the registry snapshot) and
// State, which follows each posted opening to the family's answer, bounds renewals and
// quick retries after a silence and keeps the withdrawal that is owed. openingGuard() at
// the end checks the proof a window needs. Included by AwdlPeerInput.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlShadow.hpp"
#include "AwdlAirElection.hpp"

namespace awdl_report {
static_assert(AWDL_T1_REJECT_225 == 1, "both report trial pins require boot TX rejection");
static_assert(AWDL_T1_REPORT_ONLY == 0 || AWDL_T1_REPORT_ONLY == 1, "invalid report policy");

enum Trip : uint32_t { Armed, Verification, FamilyRole, FamilyPlan, FamilySync, Station, Scan, FamilySilent, TxPressure, FamilyDeclined, LockLost };
// A report interrupted by the peer flood guard shares the station recovery checks.
// A lost following lock also needs a subsequent station transition.
inline bool needsStationFence(uint32_t reason) { return reason == FamilyDeclined || reason == FamilyPlan || reason == LockLost; }
// Clean family latches can be discharged after the genuine withdrawal.
inline bool familyClean(uint32_t reason) {
    return reason == Station || reason == Scan || reason == FamilySilent;
}
inline bool recoverable(uint32_t reason) {
    if (familyClean(reason)) return true;
    return reason == Station || reason == TxPressure || needsStationFence(reason);
}
// Preserve the first trigger separately from the boot trip latch.
enum class WithdrawCause : uint32_t {
    None, Concurrent, Vif, Follows, NativeEnable, FailedGrant, ChannelsUnknown,
    NativeTiming, NativePresence, PeerBreaker, Stale,
    Verification, FamilyRole, FamilyPlan, FamilySync, Station, Scan, FamilySilent, FamilyDeclined, Count
};
// On hardware covered openings were up to 3.6 s apart.
constexpr uint64_t staleNs = 5000000000ULL;
constexpr uint64_t responseNs = 2000000000ULL;
enum Verdict : uint32_t { Pending, Verified, Withdrawn, Failed };
constexpr uint32_t openingBudgetUs = 256;
// Capture each opening before entering the family, through its one 46.
struct PostMetrics {
    enum : uint32_t { HasTemplate = 1, HasClose = 2 };
    uint32_t valid, root, self41, self43, templateSelf;
};
// Fixed-size, address-free evidence for the opening callback.
struct WakeTiming {
    int64_t lastNs = 0;
    uint32_t bins[8] = {};
    void sample(int64_t ns) {
        lastNs = ns;
        const int64_t limits[] = {0, 1000, 16000, 64000, 256000, 1000000, 10000000};
        unsigned i = 0;
        while (i < 7 && ns >= limits[i]) ++i;
        awdl_prediction::increment(bins[i]);
    }
};
enum class WakeResult : unsigned { Serviced, OwnerInFamily, OutsideGate, WorkLoopThread, Stopping, Count };
struct OpeningAudit {
    WakeTiming timer, edge, sharedArm, peerClock, rxClock, shadowClock;
    // Use the conservative upper edge of the boot delivery p90 bin.
    uint64_t leadNs() const {
        uint64_t total = 0;
        for (auto n : timer.bins) total += n;
        const uint64_t rank = total - total / 10;
        uint64_t cumulative = 0;
        constexpr uint64_t leads[] = {256000, 256000, 256000, 256000, 256000, 1000000, 2000000, 2000000};
        for (unsigned i = 0; i < 8; ++i) {
            cumulative += timer.bins[i];
            if (cumulative >= rank) return leads[i];
        }
        return leads[7];
    }
    uint32_t results[unsigned(WakeResult::Count)] = {};
    WakeResult lastResult = WakeResult::Count;
    uint32_t armErrors = 0;
};
struct Post {
    uint64_t timeNs, opening, closing, lifetime;
    uint32_t message, firmware, lock, target, verdict, reason, beacons, openingLateUs;
    uint32_t roles, lastRole, matches, plans, planChanges, syncSets, sync[5], enables, lastEnable;
    uint32_t tx[19];
    uint32_t plan44Mask, presenceSets, lastPresence, returnBoundUs;
    WithdrawCause withdrawCause;
    PostMetrics metrics;
    uint32_t refusedDispatch, refusedGuard;
    // Count individual 44 slots across accepted changes on this post.
    uint32_t planAdopted, old44Mask, adopted44Mask, planSlotsAdded, planSlotsRemoved;
};
static_assert(sizeof(Post) == 4*8 + 58*4, "address-free post evidence");
// One terminal opening decision per service call, independent of
// the covered-grant evidence. The first range uses the existing ReportGate ABI.
struct OpenGates {
    enum Extra : unsigned {
        EvidenceReason = unsigned(awdl_shadow::ReportGate::Count), Outstanding, RootMode,
        PlanGrace, PlanConfirmed, AdmitRetry, NotFollowing, RootMismatch, NoSyncRequest,
        NoSyncEpoch, Withdrawal, ShadowPhase, Paused, FamilyFence, RelockStation,
        RelockWait, SwitchFence, SwitchLock, FollowerMode, ScanHold, RootProfile,
        ReportVif, RearmPolicy, No151, BootstrapBackoff, Count
    };
    // Count subtypes at the same scope as their parent refusal.
    uint64_t guardFail[unsigned(awdl_shadow::GuardFailure::Count)]{};
    uint64_t shadowPhaseGate[awdl_shadow::Accounting+3]{}; // Five phases, then watch and finished.
    uint32_t counts[Count]{}, last = Count, syncValue = 0;
    uint64_t lastNs = 0, episodes = 0;
    unsigned dominant = Count;

    // Count once per continuous followed interval without a new 41. Keep the
    // winning gate current through the end of the episode (first leader wins ties).
    uint64_t followSince = 0, startNs = 0;
    uint32_t votes[Count]{};
    unsigned leader = Count;
    bool reported = false;
    void restart(uint64_t following, uint64_t now) {
        followSince = following;
        startNs = now;
        memset(votes, 0, sizeof(votes));
        leader = Count;
        reported = false;
    }
    void blocked(unsigned gate, uint64_t now, uint32_t value = 0) {
        awdl_prediction::increment(counts[gate]);
        last = gate;
        lastNs = now;
        if (gate == unsigned(awdl_shadow::ReportGate::SyncState)) syncValue = value;
        if (!followSince) return;
        awdl_prediction::increment(votes[gate]);
        if (leader == Count || votes[gate] > votes[leader]) leader = gate;
        if (now >= startNs && now-startNs > 3000000000ULL) {
            if (!reported) ++episodes;
            reported = true;
            dominant = leader;
        }
    }
};
// Attribute a real covered close to the owner that posted it.
enum class CloseCause { Passive, Follower, Switch, Scan, Verification, FamilySilent, Takeover, Count };
// Measure SET 151 waits on uptime, independently of report authorization.
struct Wait151 {
    enum Cause { Arm, RootChange, Other, Causes };
    enum Gate { Opening, Adoption, Service, Gates };
    uint64_t durations[Causes][5]{}, gates[Causes][Gates][5]{};
    uint64_t reads = 0, unavailable = 0, lastSync = 0;
    uint64_t since = 0;
    Cause cause = Other;
    Gate gate = Gates;
    uint64_t lastReadNs = 0; // Pace validated sync samples for the entire wait.
    // Count each adoption poll once, grouped by root and native opening.
    uint64_t runs = 0, runLength = 0, runBins[5]{}, refusalCause[3]{};
    uint64_t runRoot = 0, runOpen = 0;

    // Pair a follower 43 with its next held wait, at most once per close.
    uint64_t followerCloseNs = 0, heldSince = 0, closeThenWait = 0;
    void observeCloseWait(uint64_t now) {
        if (followerCloseNs && heldSince >= followerCloseNs &&
            now >= heldSince && now-heldSince > awdl_air::graceNs) {
            ++closeThenWait;
            followerCloseNs = 0;
        }
    }

    // Track an open run in its current bucket, including the final snapshot before disarm.
    static unsigned lengthBin(uint64_t length) {
        return length == 1 ? 0 : length < 5 ? 1 : length < 16 ? 2 : length < 64 ? 3 : 4;
    }
    // Bind all no151 decisions to a timed interval, including refusals between report posts.
    void refused(uint64_t root, uint64_t opening, uint64_t now, unsigned why) {
        if (runLength && (root != runRoot || opening != runOpen)) finish(now);
        held(Adoption,now);
        if (!runLength) {
            ++runs;
            runRoot = root;
            runOpen = opening;
        } else --runBins[lengthBin(runLength)];
        ++runBins[lengthBin(++runLength)];
        ++refusalCause[why];
    }


    // Charge one elapsed interval to the first predicate that actually required a template.
    void finish(uint64_t now) {
        observeCloseWait(now);
        if (gate != Gates && now >= since) {
            if (heldSince >= followerCloseNs) followerCloseNs = 0;
            const uint64_t ms = (now - since) / 1000000;
            const unsigned bucket = ms < 250 ? 0 : ms < 1000 ? 1 : ms < 3000 ? 2 : ms < 10000 ? 3 : 4;
            ++durations[cause][bucket];
            ++gates[cause][gate][bucket];
        }
        runLength = 0;
        since = 0;
        cause = Other;
        gate = Gates;
        heldSince = lastReadNs = 0;
    }
    // Arm and selected-root edges establish the time origin even before the first opening.
    void begin(Cause origin, uint64_t now) {
        finish(now);
        if (origin == Arm) followerCloseNs = 0;
        cause = origin;
        since = now;
    }
    // Multiple timer and report observations belong to the same outstanding 151.
    void held(Gate blocker, uint64_t now) {
        if (gate != Gates) return;
        if (!since) begin(Other, now);
        gate = blocker;
        heldSince = now;
    }
    // A selected-root edge can reach the sync gate before the opening reaches No151.
    bool waiting() const { return since && (gate != Gates || cause == RootChange); }
    // Sample once per G for the duration of this wait.
    bool takeRead(uint64_t now) {
        observeCloseWait(now);
        const auto origin = lastReadNs ? lastReadNs : since;
        if (!waiting() || now < origin || now-origin < awdl_air::graceNs) return false;
        lastReadNs = now;
        ++reads;
        return true;
    }
};
struct Evidence {
    Wait151 wait151;
    uint64_t resumeLatest151[Wait151::Causes][2]{}; // Changed / identical private election on a resumed opening.
    // Boot totals for real bootstrap indications and answered reopenings.
    // Count all failed predicates for each confirmation decision.
    enum Term { Follows, Firmware, Mode, MasterRoot, Sync, Plan, Seen134, NoRole,
        RoleGeneration, RoleEpoch, Tree, RoleDeadline, LayoutDeadline, Session,
        OpeningPair, TreeRoot, Announcement, Withdrawal, Reason, Resume, Terms };
    uint64_t confirmFail[Announcement]{}, confirmEarly[Terms]{}, openingAnswered[4]{};
    // Only these numeric fields enter the registry snapshot.
    struct OpeningRecord {
        uint64_t ordinal, postedNs, answer, latencyMs, native151Age, answeredAge, closeAge;
        uint64_t differs, flags, syncState, audible, bootstrap, sameRootCloseAge, previousCloseSameRoot, closeCause, rootToken;
    } records[64]{};
    // Driver-only successor intervals never count as native replies.
    enum DriverEnd { DriverAnswered, NativeOff, Profile, Scan, RootChange, DriverEnds };
    // Private same-root plan confirmations and additional presence publications.
    uint64_t planDriverConfirmed = 0, presenceCurrentPlan = 0;
    // First failed parent/profile condition at a successor 41 deadline.
    enum ProfileCheck { NoMaster, StaleParent, ParentVotes, ParentMask, ParentRoot, NativeProfile,
                        PlanProfile, ReportProfile, OtherProfile, ProfileChecks };
    uint64_t profileFail[ProfileChecks]{}, rearmCurrentTree = 0;
    uint64_t driverEntries = 0, driverMs[5]{}, driverEnded[DriverEnds]{};
    enum ChangePath { TakeoverRoot, AfterLoss, ReturningRoot, ChangePaths };
    uint64_t rootChanges[ChangePaths]{}, dataAtChange[3]{};
    // Count continuous audible stalls and repeat openings per served root.
    uint64_t closeCauses[unsigned(CloseCause::Count)]{}, churnBlocked = 0;
    enum PeerRefusal { Breaker, Announced, Outstanding, Withdraw, PostingWithdrawal, RefusalCount };
    uint64_t peerRefusals[RefusalCount]{};
    enum Adoption { Applied, No151, RootMismatch, Metric, Counter, Other, Retained, AdoptionCount };
    uint64_t adoption[AdoptionCount]{};
    uint64_t servedRootRepeat41 = 0, familyStall = 0, stallDuration[3]{};
    uint64_t bridgeWindows = 0, bridgeMs[5]{}, txGapMs[5]{}, txGapMax = 0;
    uint64_t dueToListenMs[5]{}, plannerStuck[2]{}, peerBreaker[8]{};
    uint64_t silentWithout46 = 0;
    awdl_prediction::ArmRate rate41;
    enum BootstrapResult { Posted, Answered, SilentAtG };
    uint64_t bootstrap41[3]{}, bootstrapBackoffMs[5]{}, quickRetries = 0, quickPastClose = 0;
    uint64_t bootstrapRenewals[4]{}; // By the number of renewals already spent without a confirmation.
    uint64_t withdrawToAnsweredMs[unsigned(WithdrawCause::Count)][5]{};
    OpenGates opening;
    OpeningAudit wake;
    uint32_t planAdopted = 0, planSlotsAdded = 0, planSlotsRemoved = 0;
    uint64_t written = 0;
    uint32_t bootstrapLive = 0; // Committed 41s using the live self-root witness.
    uint32_t reannounceLive = 0; // 41s authorized by the live election.
    uint32_t reannounceFollowing = 0; // Count committed 41s using post-withdrawal evidence.
    uint32_t syncPeriodChanges = 0; // Count each accepted cadence transition once.
    uint32_t opens = 0, closes = 0, withdrawals = 0, trips = 0, reason = Armed;
    // Retain the last election measurements across withdrawal.
    uint32_t parent134 = 0, root151 = 0, parent151 = 0, hops151 = 0, metric151 = 0, counter151 = 0;
    int64_t counter151Delta = 0; // Last observed SET 151 counter minus its opening anchor.
    uint32_t first151 = 0, syncConsistent = 0, confirmed = 0, confirmedOpenings = 0, withdrawn = 0;
    WithdrawCause withdrawCause = WithdrawCause::None;
    uint32_t withdrawCounts[unsigned(WithdrawCause::Count)] = {};
    uint64_t skippedOpenings = 0;
    Post posts[64] = {};
};

struct State {
    // Timestamp the actual trip under the peer lock. A real
    // withdrawal may clear the evidence reason before the TX worker wakes.
    uint64_t (*liveClock)() = nullptr;
    uint64_t liveTripNs = 0, liveTrips[LockLost+1]{}, tripEndMs[5]{};
    // Measure native callbacks independently of confirmation from cached evidence.
    uint64_t inArmRecoveries = 0, reconfirmedNs = 0, lastNative151Ns = 0;
    uint64_t familyResponseMs[5]{}, silentPrior151[2]{}, unanswered41 = 0;
    uint64_t pending41[64]{};
    unsigned pendingCount = 0;
    bool recent151At41 = false;
    static unsigned waitBin(uint64_t ns) {
        const auto ms = ns/1000000;
        return ms < 100 ? 0 : ms < 1000 ? 1 : ms < 5000 ? 2 : ms < 30000 ? 3 : 4;
    }
    // Use the real opening clock even when a cached role confirms its close.
    uint64_t lateFamilyResponses = 0, familySilentAtG = 0;
    bool latestReplyLate = false;
    // Timestamp the driver confirmation independently of each truthful 41.
    uint64_t driverConfirmed = 0, nextDriver41 = 0;
    unsigned driverDelay = 0;
    // Each subsequent real AW opening doubles the retry interval up to the successor cap.
    void scheduleDriver41(uint64_t now) {
        constexpr unsigned firstSeconds = 10, capSeconds = 30;
        driverDelay = driverDelay ? driverDelay*2 : firstSeconds;
        if (driverDelay > capSeconds) driverDelay = capSeconds;
        nextDriver41 = now+uint64_t(driverDelay)*1000000000;
    }
    // Close this measured interval exactly once, including a late native SET response.
    void endDriver(Evidence::DriverEnd cause, uint64_t now) {
        if (!driverConfirmed) return;
        ++evidence.driverEnded[cause];
        ++evidence.driverMs[waitBin(now >= driverConfirmed ? now-driverConfirmed : 0)];
        driverConfirmed = nextDriver41 = driverDelay = 0;
    }
    // Private per-arm aliases; never export stored TLV 24 addresses.
    struct AliasPage {
        static constexpr unsigned capacity = 64;
        uint8_t roots[capacity][6]{};
        struct Handoff { uint8_t sender[6]{}; uint64_t seen = 0; };
        Handoff delivered[capacity]{}; // Private five-second native handoff census.
        AliasPage *next = nullptr;
    } aliases;
    uint32_t aliasCount = 0, aliasCapacity = AliasPage::capacity, selectedToken = 0;
    uint8_t selectedAddress[6]{};

    // An AWDL root keeps its first ordinal across any number of intervening roots in this arm.
    uint32_t rootToken(const uint8_t *root) {
        auto *page = &aliases;
        unsigned index = 0;
        for (unsigned ordinal = 0; ordinal < aliasCount; ++ordinal) {
            if (awdl_air::same(root,page->roots[index])) return ordinal+1;
            if (++index == AliasPage::capacity) { page = page->next; index = 0; }
        }
        if (!page) return 0; // Allocation failed. Never give another root this identity.
        memcpy(page->roots[index],root,sizeof(page->roots[index]));
        return ++aliasCount;
    }
    // Find the existing sender or an expired census slot without evicting a fresh native handoff.
    AliasPage::Handoff *handoffSlot(const uint8_t *sender, uint64_t now) {
        AliasPage::Handoff *available = nullptr;
        for (auto *page = &aliases; page; page = page->next) {
            for (auto &peer : page->delivered) {
                if (peer.seen && awdl_air::same(peer.sender,sender)) return &peer;
                // Five seconds, named apart from the audible horizon.
                const bool expired = now >= peer.seen && now-peer.seen >= 5*awdl_air::secondNs;
                if (!available && (!peer.seen || expired))
                    available = &peer;
            }
        }
        return available;
    }
    // Reserve space outside the IRQ-disabled peer lock before either a covered beacon or a 41.
    // The first 64 distinct roots require no allocation. Diagnostics cannot refuse an operation.
    template<class Hal> static void reserveRootAlias(Hal &hal, const uint8_t *sender = nullptr, uint64_t now = 0) {
        bool full = false;
        hal.withPeer([&](auto &peer) {
            full = sender ? !peer.report.handoffSlot(sender,now) : peer.report.aliasCount == peer.report.aliasCapacity;
        });
        if (!full) return;
        auto *spare = new AliasPage;
        if (!spare) return;
        hal.withPeer([&](auto &peer) {
            auto &state = peer.report;
            if (sender ? state.handoffSlot(sender,now) != nullptr : state.aliasCount != state.aliasCapacity) return;
            auto *tail = &state.aliases;
            while (tail->next) tail = tail->next;
            tail->next = spare;
            state.aliasCapacity += AliasPage::capacity;
            spare = nullptr;
        });
        delete spare;
    }
    // Release any additional diagnostic pages after the peer port has stopped using them.
    void releaseRootAliases() {
        while (aliases.next) {
            auto *page = aliases.next;
            aliases.next = page->next;
            delete page;
        }
        aliasCapacity = AliasPage::capacity;
        aliasCount = selectedToken = 0;
    }
    bool familyWaitDue(uint64_t now) const {
        return !driverConfirmed && announced && !withdraw && pendingCount && now >= pending41[0] &&
            now-pending41[0] >= responseNs;
    }
    // Keep the committed opening time across answers and withdrawals.
    // Only a silent retirement earns a retry against the same witness floor.
    enum class BootstrapOutcome { Closed, Pending, Silent };
    BootstrapOutcome bootstrapOutcome = BootstrapOutcome::Closed;
    uint64_t bootstrap41Ns = 0, backoffUntilNs = 0;
    unsigned backoffSeconds = 0;
    bool bootstrapAvailable(uint64_t floorNs) const {
        return !bootstrap41Ns || bootstrap41Ns < floorNs || bootstrapOutcome == BootstrapOutcome::Silent;
    }
    // An answered bootstrap that confirmed nothing must not spend the allowance for good.
    // The family rebuilds its election when a 41 reaches it, so another genuine 41 for the
    // master's real window is the truthful way to ask again. The first renewal waits G after
    // the spent bootstrap; each further one doubles the wait up to eight times G.
    static constexpr unsigned renewalDoublings = 3;
    unsigned unusedBootstraps = 0;
    uint64_t renewalWaitNs() const {
        return awdl_air::graceNs << (unusedBootstraps < renewalDoublings ? unusedBootstraps : renewalDoublings);
    }
    bool bootstrapRenewable(uint64_t now) const {
        return bootstrap41Ns && bootstrapOutcome == BootstrapOutcome::Closed && now >= bootstrap41Ns &&
            now-bootstrap41Ns >= renewalWaitNs();
    }
    void renewBootstrap() {
        ++evidence.bootstrapRenewals[unusedBootstraps < renewalDoublings ? unusedBootstraps : renewalDoublings];
        if (unusedBootstraps < renewalDoublings) ++unusedBootstraps;
    }
    void resetBackoff() {
        backoffSeconds = 0;
        backoffUntilNs = 0;
    }
    // The renewal wait and the quick retries start again only when the election is usable:
    // a confirmation, a usable opening 151 or a new lock. An answer alone does not prove that.
    static constexpr unsigned quickSilenceLimit = 2, quickPerSpan = 4;
    static constexpr uint64_t quickSpanNs = 60000000000ULL, quickValidNs = 10000000000ULL;
    unsigned quickSilences = 0, quickCursor = 0;
    bool quickRetry = false;
    // The silence a quick retry answers: its time and the master its report named.
    uint64_t quickSinceNs = 0, quickTimes[quickPerSpan]{};
    uint8_t quickRoot[6]{};
    void usableElection() {
        unusedBootstraps = quickSilences = 0;
        quickRetry = false;
    }
    // A quick retry belongs to one silence. It lapses when the recent-close wait it may pass
    // would have ended anyway, so a retry that never started cannot serve a later, unrelated one.
    bool quickRetryDue(uint64_t now) const {
        return quickRetry && now >= quickSinceNs && now-quickSinceNs < quickValidNs;
    }
    // A quick retry belongs to the arm whose report fell silent. A report opened after that
    // arm ended must not pass the recent-close wait with it.
    void armEnded() { quickRetry = quickPassing = false; }
    // Set by the opening gate when a quick retry passed a recent close, counted at the post.
    bool quickPassing = false;
    void notePosted() {
        if (quickPassing) ++evidence.quickPastClose;
        quickPassing = false;
    }
    bool takeQuickRetry(uint64_t now) {
        const bool due = quickRetryDue(now);
        quickRetry = false;
        return due;
    }
    void chargeSilence(uint64_t now) {
        if (bootstrapOutcome == BootstrapOutcome::Pending && now >= bootstrap41Ns &&
            now-bootstrap41Ns >= awdl_air::graceNs) ++evidence.bootstrap41[Evidence::SilentAtG];
        // A silent close also permits a bounded retry if a partial answer spent the bootstrap.
        bootstrapOutcome = BootstrapOutcome::Silent;
        // The first silences since the election was last usable cost no further wait. Each
        // took G to detect, so these attempts are G apart. The growing wait follows them.
        // Only a report of a live arm retries quickly, and no more than four times a minute
        // whatever resets the count in between.
        auto &oldest = quickTimes[quickCursor%quickPerSpan];
        if (armOwned && quickSilences < quickSilenceLimit && (!oldest || now-oldest >= quickSpanNs)) {
            oldest = now ? now : 1;
            ++quickCursor;
            ++quickSilences;
            ++evidence.quickRetries;
            quickRetry = true;
            quickSinceNs = now;
            memcpy(quickRoot,root,6);
            backoffUntilNs = 0;
            return;
        }
        quickRetry = false;
        if (!backoffSeconds) backoffSeconds = 10;
        else if (backoffSeconds < 40) backoffSeconds *= 2;
        else backoffSeconds = 60;
        const uint64_t duration = backoffSeconds*1000000000ULL;
        ++evidence.bootstrapBackoffMs[waitBin(duration)];
        backoffUntilNs = now+duration;
    }

    // Keep each unresolved 46 across withdrawals and arm boundaries. Reopening
    // is rate-limited (three retries/minute). Retain the latest 64 withdrawals
    // separately from the much busier post ring. Older ones share the >=30 s bin.
    struct Gap { uint64_t ns; WithdrawCause cause; };
    Gap gaps[64]{};
    unsigned gapHead = 0, gapCount = 0;
    uint64_t olderGaps[unsigned(WithdrawCause::Count)]{};
    void startGap(uint64_t now) {
        if (gapCount == 64) {
            ++olderGaps[unsigned(gaps[gapHead].cause)];
            gapHead = (gapHead+1)%64;
            --gapCount;
        }
        gaps[(gapHead+gapCount++)%64] = {now,pendingCause};
    }
    void answeredOpening(uint64_t postedNs) {
        resetBackoff();
        while (gapCount) {
            const auto &gap = gaps[gapHead];
            ++evidence.withdrawToAnsweredMs[unsigned(gap.cause)][waitBin(postedNs-gap.ns)];
            gapHead = (gapHead+1)%64;
            --gapCount;
        }
        for (unsigned i = 0; i < unsigned(WithdrawCause::Count); ++i) {
            evidence.withdrawToAnsweredMs[i][4] += olderGaps[i];
            olderGaps[i] = 0;
        }
    }
    // Keep each real 41's response interval, including overlapping openings.
    // Ring slots count only 41s, independently of the 43/46 history.
    // Private comparison inputs. Never export an identity or native descriptor.
    struct OpeningInputs {
        uint8_t root[6];
        uint32_t lock, metric, sync[5];
    } lastAnswered{};
    uint64_t lastAnsweredPost = 0, lastCloseNs = 0;
    uint64_t lastAnswerNs = 0; // First accepted family reply to a post, on the host clock.
    // A packet records the event cursor at enqueue, before a root loss or presence close.
    struct DataEdges {
        static constexpr unsigned capacity = 8;
        uint64_t times[capacity]{}, cursor = 0, presenceNs = 0;
        // Timestamp a real transition; a retirement without an owed 43 still closes presence.
        void record(uint64_t now,bool presence) {
            times[cursor++%capacity] = now;
            if (presence) presenceNs = now;
        }
        // Overflow conservatively uses enqueue time so repeated edges cannot prolong the wait.
        uint64_t firstSince(uint64_t saved,uint64_t enqueue) const {
            if (saved == cursor) return 0;
            return cursor-saved <= capacity ? times[saved%capacity] : enqueue;
        }
    } dataEdges;
    struct RootHistory {
        uint8_t root[6]{};
        uint64_t answered = 0, closed = 0;
    } rootHistory[64]{};
    RootHistory &historyFor(const uint8_t *id) {
        auto *oldest = rootHistory;
        for (auto &row : rootHistory) {
            if (awdl_air::same(id,row.root)) return row;
            if ((row.answered > row.closed ? row.answered : row.closed) <
                (oldest->answered > oldest->closed ? oldest->answered : oldest->closed)) oldest = &row;
        }
        *oldest = {};
        memcpy(oldest->root,id,6);
        return *oldest;
    }
    bool permitsOpening(const uint8_t *master, uint64_t now, bool audible, bool switching) {
        uint64_t closed = 0;
        for (const auto &row : rootHistory)
            if (awdl_air::same(master,row.root)) { closed = row.closed; break; }
        const bool recentClose = closed && now >= closed && now-closed < 10000000000ULL &&
            last151EntryNs <= closed && last117EntryNs <= closed;
        const auto &previous = currentReply();
        const bool successor = evidence.opens && (switching || !awdl_air::same(master,previous.inputs.root));
        const bool replyWindow = successor && now < previous.deadline;
        // The close of a report the family left silent is not churn. Its quick retry for the
        // same master may follow once the reply window of that report has ended.
        const bool quick = recentClose && quickRetryDue(now) && awdl_air::same(master,quickRoot) &&
            now >= previous.deadline;
        const bool permitted = audible && now >= backoffUntilNs && (!recentClose || quick) && !replyWindow;
        // Later gates may still refuse this opening, so the count waits for the post.
        quickPassing = permitted && quick;
        if (permitted) return true;
        ++evidence.churnBlocked;
        return false;
    }
    uint64_t last151EntryNs = 0, last117EntryNs = 0;
    uint64_t last117Ns = 0, unansweredSince = 0, stallSince = 0, stallLast = 0;
    uint8_t unansweredRoot[6]{};
    bool stallCounted = false;
    void endStall() {
        if (stallCounted) {
            const auto duration = stallLast-stallSince;
            ++evidence.stallDuration[duration < 120000000000ULL ? 0 : duration < 300000000000ULL ? 1 : 2];
        }
        stallSince = stallLast = 0;
        stallCounted = false;
    }
    void sampleFamilyStall(uint64_t now, bool audible, const uint8_t *master) {
        if (!unansweredSince || !audible || !awdl_air::same(master,unansweredRoot)) {
            endStall();
            return;
        }
        const auto contact = last117Ns > lastNative151Ns ? last117Ns : lastNative151Ns;
        if (contact > stallSince) endStall();
        if (!stallSince) stallSince = now;
        stallLast = now;
        if (!stallCounted && now-stallSince > 60000000000ULL) {
            ++evidence.familyStall;
            stallCounted = true;
        }
    }
    static uint64_t ageMs(uint64_t now, uint64_t stamp) {
        return stamp && now >= stamp ? (now-stamp)/1000000 : UINT64_MAX;
    }
    struct Reply {
        uint64_t posted, deadline, generation, epoch;
        unsigned mask;
        bool counted, matchingTree;
        OpeningInputs inputs;
        bool parentSuccessor = false; // Immutable origin of this successor 41.
        bool currentTreeRecovery = false; // Post-reset opening on the live parent clock.
        bool planReplacement = false; // The posted 41 replaced a plan on its confirmed lock.
    } replies[64]{};
    // Read the latest real 41 under the peer lock while deciding private PSF/MIF admission.
    const Reply &currentReply() const { return replies[(evidence.opens-1u)%64]; }
    Reply &currentReply() { return replies[(evidence.opens-1u)%64]; }
    void describeOpening(uint32_t flags, uint32_t syncState, bool audible, bool bootstrap) {
        auto &record = evidence.records[(evidence.opens-1u)%64];
        record.flags = flags;
        record.syncState = syncState;
        record.audible = audible;
        record.bootstrap = bootstrap;
    }
    void countReply(Reply &reply) {
        if (reply.posted && !reply.counted) {
            ++evidence.openingAnswered[reply.mask];
            reply.counted = true;
        }
    }
    void finishReplies(uint64_t now) {
        for (auto &reply : replies)
            if (!(driverConfirmed && &reply == &currentReply() && now != UINT64_MAX) && now >= reply.deadline &&
                (reply.mask || !liveClock || now-reply.posted >= awdl_air::graceNs)) countReply(reply);
    }
    void observeReply(uint64_t now, uint64_t gen, uint64_t epoch, unsigned bit, uint64_t entryNs = 0) {
        if (!announced || withdraw) return;
        for (auto &reply : replies) {
            const bool driverReply = driverConfirmed && &reply == &currentReply();
            if (!reply.posted || (reply.counted && !driverReply) || reply.generation != gen || reply.epoch != epoch ||
                now < reply.posted || (entryNs && entryNs < reply.posted)) continue;
            // Admit the first late callback strictly before G.
            if (!reply.mask && liveClock && now-reply.posted >= responseNs)
                reply.deadline = reply.posted+awdl_air::graceNs;
            if (!driverReply && now >= reply.deadline) { countReply(reply); continue; }
            if (driverReply && reply.counted && !reply.mask) {
                --evidence.openingAnswered[0];
                reply.counted = false;
            }
            // Attribute a paired 134/151 arriving after G to the same real 41.
            if (driverReply && !reply.mask && now >= reply.deadline) reply.deadline = now+responseNs;
            auto &record = evidence.records[&reply-replies];
            if (!reply.mask) {
                lastAnswerNs = now;
                historyFor(reply.inputs.root).answered = now;
                if (awdl_air::same(unansweredRoot,reply.inputs.root)) {
                    unansweredSince = 0;
                    endStall();
                }
                record.latencyMs = ageMs(now,reply.posted);
                if (reply.posted >= lastAnsweredPost) {
                    lastAnswered = reply.inputs;
                    lastAnsweredPost = reply.posted;
                }
            }
            reply.mask |= bit;
            record.answer = reply.mask;
            if (reply.mask == 3) countReply(reply);
        }
    }
    // The old VIF owns only its proved close during a live root change.
    bool takeoverPending = false;
    awdl_shadow::Window takeoverClose{};
    bool armOwned = false, passiveRetirement = false;
    enum EndClose { DisarmClose, ArmEndClose, FirmwareClose, EndCloseCauses };
    EndClose owedEndClose = EndCloseCauses;
    uint64_t skippedEndClose[EndCloseCauses]{};
    uint64_t infraGraceDeadline = 0; // Owned by the retiring report and VIF.
    bool allowEndWithdrawal = false; // Scoped to the retained announcement.
    uint32_t confirmedLock = 0; // Same-root revalidation of a covered close.
    uint64_t passive41Ns = 0, lastSilentNs = 0;
    void retirePending41() {
        finishReplies(UINT64_MAX);
        passive41Ns = 0;
        if (bootstrapOutcome == BootstrapOutcome::Pending) bootstrapOutcome = BootstrapOutcome::Closed;
        unanswered41 += pendingCount;
        pendingCount = 0;
    }
    void nativeResponse(uint64_t now, bool template151) {
        if (template151) lastNative151Ns = now;
        if (withdraw) return;
        if (!liveClock) {
            if (passive41Ns && (gapCount || backoffSeconds)) {
                uint64_t first = 0;
                responses(now,[&](const Post &post) {
                    if (post.message == 41 && post.timeNs >= passive41Ns) first = post.timeNs;
                });
                if (first) answeredOpening(first);
            }
            passive41Ns = 0;
            return;
        }
        if (!pendingCount) return;
        // The service owner still owes the withdrawal when a callback races G.
        if (driverConfirmed ? !currentReply().mask : now-pending41[0] >= awdl_air::graceNs) return;
        endDriver(Evidence::DriverAnswered,now);
        answeredOpening(pending41[0]);
        if (bootstrapOutcome == BootstrapOutcome::Pending) {
            ++evidence.bootstrap41[Evidence::Answered];
            bootstrapOutcome = BootstrapOutcome::Closed;
        }
        for (unsigned i = 0; i < pendingCount; ++i) {
            const auto elapsed = now-pending41[i];
            ++familyResponseMs[waitBin(elapsed)];
            latestReplyLate = elapsed >= responseNs;
            if (latestReplyLate) ++lateFamilyResponses;
        }
        pendingCount = 0;
    }
    void finishLiveTrips(uint64_t now, bool confirmed = false) {
        if (!confirmed) {
            liveClock = nullptr;
            retirePending41();
        }
        if (!liveTripNs) return;
        const auto ms = (now-liveTripNs)/1000000;
        ++tripEndMs[ms < 1 ? 0 : ms < 20 ? 1 : ms < 100 ? 2 : ms < 1000 ? 3 : 4];
        liveTripNs = 0;
        if (confirmed) {
            ++inArmRecoveries;
            reconfirmedNs = now;
        }
    }
    Evidence evidence;
    bool announced = false, outstanding = false, withdraw = false;
    uint64_t openIndex = 0, failedAtOpen = 0;
    awdl_shadow::Window window = {};
    uint64_t lifetime = 0;
    // Keep the announced root through the withdrawal response window.
    uint8_t root[6] = {};
    uint32_t sync[5] = {};
    bool awaiting = false, seen134 = false, seen151 = false;
    uint64_t closedNs = 0, freshNs = 0, firstOpenNs = 0;
    uint32_t dispatchAtFresh = 0, guardAtFresh = 0;
    void markRefusalCounts(const awdl_shadow::ReportGates &gates) {
        dispatchAtFresh = gates.counts[unsigned(awdl_shadow::ReportGate::DispatchBudget)];
        guardAtFresh = gates.counts[unsigned(awdl_shadow::ReportGate::Guarded)];
    }
    bool hasSkippedTarget = false;
    uint32_t skippedTarget = 0;
    WithdrawCause pendingCause = WithdrawCause::None;
    uint32_t openingCounter = 0;
    uint32_t lastAcceptedCounter = 0;

    // Both accepted descriptors must identify the withdrawn root again.
    bool freshRole = false, freshTopology = false, topologyFirst = false;
    bool reannouncing = false;
    // The last accepted 151 was compared with root while its bytes were borrowed.
    bool last151NamesRoot = false, liveReannouncing = false;
    uint64_t withdrawalEpoch = 0;
    uint32_t withdrawnAnchor = 0, withdrawnManagerCounter = 0;
    void observeAnchor(const awdl_prediction::Anchor &a) {
        if (announced && a.counter > withdrawnAnchor && !memcmp(a.root, root, sizeof(root)))
            withdrawnAnchor = a.counter;
    }
    // The ordinary no-winner branch installs both local identities and zero hops.
    static bool liveSelfRoot(const uint8_t *manager, const uint8_t *local, uint32_t rootMetric) {
        const uint32_t self = awdl_prediction::u32(manager+0x2813);
        const uint8_t zero[6] = {};
        return manager[0x293c] == 1 && memcmp(local, zero, 6) && !(local[0] & 1) &&
            !memcmp(manager+0x27fb, local, 6) && !memcmp(manager+0x2801, local, 6) &&
            !awdl_prediction::u32(manager+0x280b) && self && self < rootMetric;
    }
    bool liveParent(const uint8_t *manager) const {
        return manager && !manager[0x293c] && !memcmp(manager+0x2801, root, sizeof(root)) &&
            !memcmp(manager+0x27fb, root, sizeof(root)) && awdl_prediction::u32(manager+0x280b) == 1;
    }
    bool canReannounceLive(const uint8_t *manager, uint64_t epoch, const awdl_prediction::Anchor &a,
                           const awdl_prediction::TemplateSummary &t) const {
        return withdrawalEpoch && epoch == withdrawalEpoch && last151NamesRoot &&
            !memcmp(a.root, root, sizeof(root)) && liveParent(manager) &&
            t.lastValid && t.hasElection && !t.topIsLocal && t.hops == 1 && t.topMetric == a.metric &&
            a.metric > awdl_prediction::u32(manager+0x2813) && t.topCounter >= lastAcceptedCounter &&
            a.counter >= withdrawnAnchor && (t.topCounter <= a.counter || t.topCounter - a.counter <= 8) &&
            awdl_prediction::u32(manager+0x2807) >= t.topCounter &&
            awdl_prediction::u32(manager+0x2807) >= withdrawnManagerCounter;
    }
    void forgetFollower() {
        freshRole = freshTopology = topologyFirst = false;
        if (reannouncing) trip(FamilySync);
    }
    void followerTopology(const awdl_prediction::TemplateSummary &t, awdl_prediction::TemplateMatch match) {
        freshTopology = t.lastValid && t.hasElection && match.root && match.parent &&
            t.topIsLocal == 0 && t.hops == 1 && t.topCounter >= lastAcceptedCounter;
        if (freshTopology) {
            lastAcceptedCounter = t.topCounter;
            if (!freshRole) topologyFirst = true;
        }
    }
    bool canReannounce(const awdl_prediction::Anchor &a, const awdl_prediction::TemplateSummary &t) const {
        return evidence.withdrawn && freshRole && freshTopology && !memcmp(a.root, root, 6) &&
            t.topMetric == a.metric && a.counter >= openingCounter &&
            (t.topCounter <= a.counter || t.topCounter - a.counter <= 8);
    }

    // Preserve the boot post ring, fence its response intervals on re-arm.
    uint64_t responseFloor = 0;
    bool postingWithdrawal = false;
    // Retain the VIF withdrawal obligation while acquiring the successor.
    uint64_t switchNs = 0, switchLifetime = 0, switchEpoch = 0;
    uint32_t oldLock = 0;
    uint8_t successor[6]{};
    bool successor151 = false;
    struct SwitchStats {
        uint64_t superseded, vanished, relayRefused, avoided, posted, pending46Ns;
        uint64_t enables, lastEnableUs, maxEnableUs, fromLock, toLock, lifetime;
    } switches{};
    bool coveredClose(const awdl_shadow::Window &w) const {
        return w.outcome == awdl_shadow::Covered && w.complete && w.uninterrupted &&
            w.target == window.target && w.opening == window.opening && w.closing == window.closing &&
            w.generation == window.generation && w.lock == window.lock &&
            w.lead >= awdl_shadow::guard && w.trail >= awdl_shadow::guard;
    }
    void rebind() {
        auto previous = window;
        resetAttempt(false);
        // Keep the old report coordinates for a withdrawal before a new 41.
        window = previous;
        lifetime = switchLifetime;
        memcpy(root,successor,sizeof(root));
    }
    bool beginSwitch(const uint8_t *next, uint64_t now, uint64_t epoch, const awdl_shadow::Planner &s) {
        if (switchNs || withdraw || evidence.reason || !announced) return false;
        ++switches.superseded;
        if (outstanding && !(s.finished && coveredClose(s.terminal))) return false;
        switchNs = now;
        switchEpoch = epoch;
        switches.lifetime = switchLifetime = lifetime;
        switches.fromLock = oldLock = window.lock;
        memcpy(successor,next,sizeof(successor));
        successor151 = awaiting = evidence.confirmed = false;
        if (!outstanding) rebind();
        return true;
    }
    void nativeEnable(uint64_t now) {
        if (!switches.pending46Ns || now < switches.pending46Ns) return;
        switches.lastEnableUs = (now-switches.pending46Ns)/1000;
        if (switches.lastEnableUs > switches.maxEnableUs) switches.maxEnableUs = switches.lastEnableUs;
        ++switches.enables;
        switches.pending46Ns = 0;
    }
    void resetAttempt(bool keep151) {
        takeoverPending = false;
        takeoverClose = {};
        reannouncing = liveReannouncing = false;
        forgetFollower();
        responseFloor = evidence.written;
        window = {};
        freshNs = 0;
        pendingCause = WithdrawCause::None;
        lifetime = openIndex = failedAtOpen = closedNs = 0;
        if (!keep151 || !withdrawalEpoch) {
            withdrawalEpoch = openingCounter = lastAcceptedCounter = 0;
            last151NamesRoot = false;
            memset(root, 0, sizeof(root));
        }
        awaiting = seen134 = seen151 = false;
        evidence.parent134 = evidence.root151 = evidence.parent151 = evidence.hops151 = 0;
        evidence.metric151 = evidence.counter151 = evidence.first151 = evidence.syncConsistent = 0;
        evidence.counter151Delta = 0;
        evidence.confirmed = evidence.confirmedOpenings = evidence.withdrawn = 0;
    }
    template<class F> bool responses(uint64_t now, F record) {
        for (uint64_t i = evidence.written; i > responseFloor && evidence.written-i < 64; --i) {
            auto &post = evidence.posts[(i-1)%64];
            if (now - post.timeNs >= responseNs) break;
            record(post);
        }
        return evidence.written > responseFloor && now - evidence.posts[(evidence.written-1)%64].timeNs < responseNs;
    }
    void requestWithdrawal(WithdrawCause cause) {
        if (announced && !withdraw) {
            pendingCause = cause;
            withdraw = true;
        }
    }
    void trip(Trip why, uint64_t now = 0) {
        (void)now;
        awaiting = false;
        evidence.confirmed = false;
        // A station or flood trip predating an incompatible plan cannot release it.
        const auto previous = evidence.reason;
        if (!previous || (recoverable(previous) && !recoverable(why)) ||
            (needsStationFence(why) && (previous == Station || previous == TxPressure))) {
            evidence.reason = why;
            ++evidence.trips;
            if (liveClock) {
                ++liveTrips[why];
                if (why == FamilySilent) ++silentPrior151[recent151At41];
                if (!liveTripNs) liveTripNs = liveClock();
            }
        }
        if (why == FamilySilent && announced && !withdraw) {
            ++evidence.silentWithout46;
            lastSilentNs = now ? now : (liveClock ? liveClock() : 0);
            chargeSilence(lastSilentNs);
        }
        if (outstanding) {
            auto &open = evidence.posts[openIndex%64];
            open.verdict = Failed;
            open.reason = evidence.reason;
        }
        const WithdrawCause causes[] = {WithdrawCause::None, WithdrawCause::Verification,
            WithdrawCause::FamilyRole, WithdrawCause::FamilyPlan, WithdrawCause::FamilySync,
            WithdrawCause::Station, WithdrawCause::Scan, WithdrawCause::FamilySilent, WithdrawCause::PeerBreaker,
            WithdrawCause::FamilyDeclined, WithdrawCause::Follows};
        if (why > Armed && why <= LockLost) requestWithdrawal(causes[why]);
    }
    void invalidate(WithdrawCause cause) {
        awaiting = false;
        evidence.confirmed = false;
        if (withdraw) return;
        requestWithdrawal(cause);
        if (outstanding) trip(cause == WithdrawCause::Follows ? LockLost : Verification);
    }
    // Pinned schedule policy at the required presence mode 4.
    static bool scheduledPeriod(uint32_t tu) {
        return tu == 110 || tu == 220 || tu == 440;
    }
    void config(unsigned n, const uint8_t *d, bool changed, uint64_t now, bool compatible = false) {
        const bool observed = responses(now, [&](Post &p) {
            if (n == 129) {
                ++p.plans;
                p.planChanges += changed;
                p.plan44Mask = 0;
                if (d[5] <= awdl_prediction::NativePlan::capacity)
                    for (unsigned i = 0; i < d[5]; ++i)
                        if (awdl_prediction::NativePlan::channel(d, i) == awdl_link::channel()) p.plan44Mask |= 1u << i;
            }
            if (n == 136) { ++p.presenceSets; p.lastPresence = awdl_prediction::u32(d+4); }
            if (n == 116) { ++p.syncSets; memcpy(p.sync, d, sizeof(p.sync)); }
            if (n == 117) { ++p.enables; p.lastEnable = awdl_prediction::u32(d+8); }
        });
        if (!changed || (!announced && !observed)) return;
        if (n == 129 && compatible) return;
        if (n == 116) {
            // The family also adjusts cadence between confirmed windows.
            constexpr uint32_t bootTiming[] = {0, 16, 16, 16};
            const uint32_t next = awdl_prediction::u32(d+16);
            if (!memcmp(sync, bootTiming, sizeof(bootTiming)) &&
                !memcmp(d, bootTiming, sizeof(bootTiming)) &&
                scheduledPeriod(sync[4]) && scheduledPeriod(next)) {
                ++evidence.syncPeriodChanges;
                return;
            }
        }
        trip(n == 129 ? FamilyPlan : FamilySync);
    }
    void expire(uint64_t now) {
        if (awaiting && now - closedNs >= responseNs)
            trip(seen134 || seen151 ? FamilyRole : FamilySilent, now);
    }
    void checkConfirmation(bool sync) {
        evidence.syncConsistent = sync;
        if (!sync) trip(FamilySync);
        else if (awaiting && !liveReannouncing && seen134 && seen151) {
            awaiting = false;
            evidence.confirmed = true;
            ++evidence.confirmedOpenings;
            usableElection();
        }
    }
    void role(const uint8_t *d, size_t length, bool sameLock, bool sync, uint64_t now, bool selfRoot = false) {
        bool match = awdl_shadow::accept134(d, length, root, true);
        bool observed = responses(now, [&](Post &p) {
            ++p.roles;
            p.lastRole = d && length >= 20 ? awdl_prediction::u32(d+16) : UINT32_MAX;
            p.matches += match;
        });
        expire(now);
        if (!announced && !observed) return;
        if (announced) {
            evidence.parent134 = d && length >= 14 && !memcmp(d+8, root, 6);
            evidence.syncConsistent = sync;
        }
        if (!match || (announced && !sameLock)) {
            const bool decline = sameLock && selfRoot &&
                (announced || (evidence.withdrawn && needsStationFence(evidence.reason)));
            trip(decline ? FamilyDeclined : FamilyRole);
        }
        else if (!withdraw && (awaiting || reannouncing || evidence.confirmed)) {
            seen134 = true;
            checkConfirmation(sync);
        }
    }
    void topology(const awdl_prediction::TemplateSummary &t, awdl_prediction::TemplateMatch match,
                  bool sameLock, bool sync, uint64_t now) {
        expire(now);
        if (!announced || withdraw || (!awaiting && !reannouncing && !evidence.confirmed)) return;
        evidence.syncConsistent = sync;
        evidence.root151 = match.root && t.topIsLocal == 0;
        evidence.parent151 = match.parent;
        evidence.hops151 = t.lastValid && t.hasElection && t.hops == 1;
        evidence.metric151 = match.metric;
        // On hardware the counter advanced about once every few seconds. Allow up to
        // eight steps from the opening in the two-second election response window.
        const bool hasCounter = t.lastValid && t.hasElection;
        if (hasCounter) evidence.counter151Delta = int64_t(t.topCounter) - openingCounter;
        evidence.counter151 = hasCounter && evidence.counter151Delta >= 0 &&
            evidence.counter151Delta <= 8 && t.topCounter >= lastAcceptedCounter;
        if (!seen151 && awaiting) evidence.first151 = !seen134;
        seen151 = true;
        if (!sameLock || !evidence.root151 || !evidence.parent151 || !evidence.hops151 ||
            !match.metric || !evidence.counter151) trip(FamilyRole);
        else {
            lastAcceptedCounter = t.topCounter;
            checkConfirmation(sync);
        }
    }
    Post &record(unsigned message, uint64_t now) {
        auto &p = evidence.posts[evidence.written++ % 64];
        p = {};
        p.timeNs = now;
        p.opening = window.opening;
        p.closing = window.closing;
        p.lifetime = lifetime;
        p.message = message;
        p.firmware = window.generation;
        p.lock = window.lock;
        p.target = window.target;
        return p;
    }
    void open(const awdl_shadow::Window &w, const uint8_t *master, uint64_t epoch, uint64_t now, unsigned late, uint32_t counter, const PostMetrics &metrics, bool following = false, bool live = false, uint64_t setEpoch = 0) {
        (void)setEpoch;
        window = w;
        lifetime = epoch;
        openingCounter = counter;
        if (!announced || counter > withdrawnAnchor) withdrawnAnchor = counter;
        if (!announced && !following && !live) last151NamesRoot = false;
        memcpy(root, master, sizeof(root));
        evidence.withdrawn = false;
        if (!announced) {
            firstOpenNs = now;
            freshNs = 0;
            if (following || live) evidence.counter151Delta = int64_t(lastAcceptedCounter) - counter;
            if (!live && (!following || counter > lastAcceptedCounter)) lastAcceptedCounter = counter;
        }
        if (live) {
            reannouncing = liveReannouncing = true;
            ++evidence.reannounceLive;
            seen134 = seen151 = false;
        }
        if (following) {
            reannouncing = true;
            ++evidence.reannounceFollowing;
            evidence.parent134 = evidence.root151 = evidence.parent151 = evidence.hops151 = 1;
            evidence.metric151 = evidence.counter151 = 1;
            evidence.first151 = topologyFirst;
            seen134 = seen151 = true;
        }
        hasSkippedTarget = false;
        announced = outstanding = true;
        openIndex = evidence.written;
        evidence.wait151.followerCloseNs = 0;
        armOwned = liveClock != nullptr;
        owedEndClose = EndCloseCauses;
        infraGraceDeadline = 0;
        allowEndWithdrawal = false;
        if (driverConfirmed) scheduleDriver41(now);
        auto &reply = replies[evidence.opens%64];
        countReply(reply);
        reply = {now,now+awdl_air::graceNs,epoch,setEpoch,0,false,false,{}};
        auto &inputs = reply.inputs;
        memcpy(inputs.root,master,sizeof(inputs.root));
        inputs.lock = w.lock;
        inputs.metric = metrics.root;
        memcpy(inputs.sync,sync,sizeof(inputs.sync));
        const unsigned differs = (memcmp(master,lastAnswered.root,6) != 0) |
            ((inputs.lock != lastAnswered.lock) << 1) | ((inputs.metric != lastAnswered.metric) << 2) |
            ((sync[4] != lastAnswered.sync[4]) << 3) | ((memcmp(sync,lastAnswered.sync,4*sizeof(*sync)) != 0) << 4);
        auto &history = historyFor(master);
        if (history.answered && now >= history.answered && now-history.answered < 600000000000ULL)
            ++evidence.servedRootRepeat41;
        if (liveClock && (!unansweredSince || !awdl_air::same(master,unansweredRoot))) {
            endStall();
            unansweredSince = now;
            memcpy(unansweredRoot,master,6);
        }
        evidence.records[evidence.opens%64] = {uint64_t(evidence.opens)+1,now,0,UINT64_MAX,
            ageMs(now,lastNative151Ns),ageMs(now,lastAnsweredPost),ageMs(now,lastCloseNs),
            lastAnsweredPost ? differs : UINT64_MAX,0,0,0,0,ageMs(now,history.closed),
            history.closed && history.closed == lastCloseNs,UINT64_MAX,rootToken(master)};
        confirmedLock = 0;
        evidence.rate41.event(now);
        if (liveClock) {
            passive41Ns = 0;
            recent151At41 = lastNative151Ns && now >= lastNative151Ns &&
                now-lastNative151Ns <= 5000000000ULL;
            if (pendingCount == 64) {
                // Account for a superseded sample if even the diagnostic ring fills.
                ++unanswered41;
                memmove(pending41,pending41+1,63*sizeof(*pending41));
                --pendingCount;
            }
            latestReplyLate = false;
            pending41[pendingCount++] = now;
        } else if (!passive41Ns) passive41Ns = now;
        auto &open = record(41, now);
        open.openingLateUs = late;
        open.metrics = metrics;
        ++evidence.opens;
    }
    void close(const awdl_shadow::Window &w, uint64_t now, uint32_t self43, CloseCause cause = CloseCause::Passive) {
        (void)cause;
        auto &open = evidence.posts[openIndex%64];
        open.verdict = Verified;
        open.beacons = w.beacons;
        outstanding = false;
        open.metrics.valid |= PostMetrics::HasClose;
        open.metrics.self43 = self43;
        auto &end = record(43, now);
        end.metrics = open.metrics;
        end.verdict = Verified;
        end.beacons = w.beacons;
        freshNs = now;
        evidence.records[(evidence.opens-1u)%64].closeCause = unsigned(cause);
        ++evidence.closeCauses[unsigned(cause)];
        evidence.wait151.followerCloseNs = cause == CloseCause::Follower ? now : 0;
        historyFor(root).closed = now;
        lastCloseNs = now;
        dataEdges.record(now,true);
        auto &reply = currentReply();
        closedNs = now;
        if (!latestReplyLate) reply.deadline = now+responseNs;
        ++evidence.closes;
        if (evidence.confirmed) ++evidence.confirmedOpenings;
        else {
            closedNs = now;
            awaiting = true;
            if (liveReannouncing) return; // Confirm only after the natural 43 returns.
            if (reannouncing) {
                reannouncing = false;
                checkConfirmation(evidence.syncConsistent);
            } else seen134 = seen151 = false;
        }
    }
    void confirmLiveClose(bool parent, bool sync) {
        if (!sync) trip(FamilySync);
        else if (!parent) trip(FamilyRole);
        else if (awaiting && !withdraw) {
            evidence.syncConsistent = true;
            awaiting = reannouncing = liveReannouncing = false;
            evidence.confirmed = true;
            ++evidence.confirmedOpenings;
            usableElection();
        }
    }
    void withdrawal(uint64_t now, uint64_t epoch = 0) {
        switchNs = 0;
        withdrawalEpoch = epoch;
        evidence.wait151.observeCloseWait(now);
        evidence.wait151.followerCloseNs = 0;
        if (announced) dataEdges.record(now,true);
        retirePending41();
        startGap(now);
        auto &p = record(46, now);
        p.metrics = evidence.posts[openIndex%64].metrics;
        p.verdict = Withdrawn;
        p.reason = evidence.reason;
        evidence.withdrawCause = p.withdrawCause = pendingCause;
        ++evidence.withdrawCounts[unsigned(pendingCause)];
        pendingCause = WithdrawCause::None;
        reannouncing = liveReannouncing = false;
        forgetFollower();
        evidence.withdrawn = true;
        ++evidence.withdrawals;
        announced = outstanding = withdraw = false;
    }
};

// Preserve the first failed opening predicate as the guarded raw value.
using awdl_shadow::GuardFailure;
// The same START, grant and beacon proof applies to local root windows.
template<class Grant>
// Use the duration of the ADD that actually owns this window.
inline GuardFailure openingGuard(const Grant &s, uint64_t protectedUs = awdl_shadow::duration, bool trimFrame = false) {
    using namespace awdl_shadow;
    const auto &w = s.w;
    if (s.phase != Listening) return GuardFailure::Phase;
    if (s.planReplaced) return GuardFailure::PlanReplaced;
    if (w.nativeChannel != awdl_link::channel()) return GuardFailure::NativeChannel;
    if (w.closing != w.opening + 16*tu) return GuardFailure::WindowLength;
    if (w.start < w.request) return GuardFailure::StartBeforeRequest;
    if (!trimFrame && w.start + guard > w.opening) return GuardFailure::Lead;
    if (!trimFrame && w.request + protectedUs < w.closing + guard) return GuardFailure::Trail;
    if (!s.audit.stride) return GuardFailure::Stride;
    if (!s.audit.intervalTU) return GuardFailure::Interval;
    if (s.audit.overflow) return GuardFailure::Overflow;
    for (unsigned i = 0; i < s.audit.used; ++i) {
        const auto &b = s.audit.samples[i];
        const uint32_t lead = uint32_t(w.opening) - b.gp2;
        if (b.intervalTU == s.audit.intervalTU && lead && lead <= b.intervalTU*tu + guard)
            return GuardFailure::None;
    }
    return GuardFailure::BeforeBeacon;
}
// Beside 44 the station's channel is not on the air of a session, so no beacon of the
// station bounds an opening there. Every other part of the guard stands.
inline GuardFailure guardBeside44(GuardFailure failure, bool beside) {
    using F = GuardFailure;
    return beside && (failure == F::Stride || failure == F::Interval || failure == F::Overflow ||
                      failure == F::BeforeBeacon) ? F::None : failure;
}
}
