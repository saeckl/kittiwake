// SPDX-License-Identifier: GPL-2.0
// Who owns the private transmit queues, and the proof that a frame has left the device.
// TxOwner is a host model of a serialized queue: one frame at a time is reserved under the
// airtime budget, submitted and completed, on the route of the sync queue or of the peer
// queue. After every submission a WindowFence stays up until the frame's completion and
// the answer to a flush, or the matched completion alone, prove that the device holds
// nothing of it. Also holds PauseHistory, ArmSession (what outlives one arm, with the
// causes an arm ends for), FamilyDemand and CallRate. Nothing here touches the device: the
// adapter does. Included by AwdlCoverage.hpp, AwdlPeerInput.hpp and ItlIwx.hpp.
#pragma once
#include "AwdlParts.hpp"
#include "AwdlTxBudget.hpp"
#include "AwdlPsfPlanner.hpp"
#include "AwdlChannelSwitch.hpp"
#include "AwdlCommandTiming.hpp"
#include "ArmWindow.hpp"

namespace awdl_tx {
// The queue of our sync frames. On the NAN link it is on the multicast data station (12)
// with TID 0, the TID that station's queue is added with. That a flush of it is answered
// with TID 0, as the peer queue's is, is an assumption.
constexpr unsigned syncTid = 0, syncFlushMask = 1u, syncAnswerTid = 0, syncStation = 12;
enum class OwnerState { Free, Reserved, Submitted, Completed, TimedOut, Fenced };
// Origin of the request that actually retired the arm.
enum class ScanSource { None, Host, Firmware, Roam, Internal };
enum class Trip { None, Failures, Timeout, UnknownOwner, Budget, LockLost, Station,
                  Scan, Roam, Channel, Sleep, End, Demand, Disarm, Flush, Addressed, Capacity, Reactive, StationStarved, Firmware, Count };
// Only the operator can consume a boot-bound challenge.
inline bool cleanTrip(Trip reason) {
    return reason == Trip::Scan || reason == Trip::Station || reason == Trip::Disarm ||
        reason == Trip::Roam || reason == Trip::LockLost;
}
// Pauses belong to one arm and use the continuous host clock.
struct PauseHistory {
    Trip cause = Trip::None;
    unsigned total = 0, resumes = 0;
    uint32_t causes[4]{}, escalations[2]{};
    uint64_t since = 0, longestUs = 0;
    unsigned requestsAtPause = 0;
    bool grantCompleted = false;
    // Count distinct pause entries in a rolling minute.
    uint64_t scanEntries[6]{}, scanClearNs = 0, lastUs = 0, resumeUs = 0;
    static constexpr uint64_t settleNs = 300000000ULL;
    uint64_t lastRequestNs = 0;
    // First blocked resume stage on the paused tick.
    enum Block : unsigned { Ready, Command, TickBusy, RxBusy, Fence, Remove,
        Deferred, ScanCall, Management, FirmwareScan, NetScan, Hold, Quarantine,
        LastRequest, Station, Channel, Add, Start, Withdrawal, Breaker, Owner };
    Block resumeBlock = Ready;
    unsigned scans = 0;
    uint32_t coalesced[6]{}; // Same ordinal and ring index as scanEntries.
    void extendScan(uint64_t now) {
        ++coalesced[(scans-1)%6];
        lastRequestNs = now;
        scanClearNs = 0;
        restarting = false;
    }
    bool restarting = false;
    bool scanning() const { return cause == Trip::Scan || cause == Trip::Roam; }
    // A confirmed scan owner gets one continuous 15 s interval,
    // including its final settle and ADD. Coalescing never restarts it.
    bool extended = false, countedLong = false;
    uint64_t longScans = 0, longestScanUs = 0;
    void observeScan(Block block, uint64_t now) {
        extended |= block == ScanCall || block == FirmwareScan || block == NetScan;
        const auto us = (now-since)/1000;
        if (us > longestScanUs) longestScanUs = us;
        if (extended && !countedLong && us >= 5000000) { ++longScans; countedLong = true; }
    }
    uint64_t limitNs() const { return extended ? 15000000000ULL : 5000000000ULL; }
    bool expired(uint64_t now) const { return now-since >= limitNs(); }
    bool active() const { return cause != Trip::None; }
    static int bin(Trip why) {
        switch (why) {
        case Trip::Scan: return 0;
        case Trip::LockLost: return 1;
        case Trip::Roam: return 2;
        case Trip::Station: return 3;
        default: return -1;
        }
    }
    bool begin(Trip why, uint64_t now, unsigned requests) {
        if (why == Trip::Scan || why == Trip::Roam) {
            auto &oldest = scanEntries[scans%6];
            if (scans >= 6 && now-oldest < 60000000000ULL) { ++escalations[0]; return false; }
            extended = countedLong = false;
            resumeBlock = Ready;
            coalesced[scans%6] = 0;
            oldest = lastRequestNs = now;
            ++scans;
            scanClearNs = 0;
            restarting = false;
        } else
        if (total >= 32) { ++escalations[0]; return false; }
        ++total;
        ++causes[bin(why)];
        cause = why;
        since = now;
        requestsAtPause = requests;
        grantCompleted = false;
        return true;
    }
    uint64_t durationUs(uint64_t now) const {
        const uint64_t current = active() ? (now-since)/1000 : 0;
        return current > longestUs ? current : longestUs;
    }
    void finish(uint64_t now) {
        if (scanning()) {
            lastUs = (now-since)/1000;
            observeScan(resumeBlock,now);
        }
        longestUs = durationUs(now);
        cause = Trip::None;
    }
};
struct ArmSession {
    // One operator can wait for a passive SESSION_PROTECTION_END under the gate.
    bool waitingPassiveEnd = false;
    uint64_t armSessionWaits = 0, armSessionWaitMs[4]{};
    // A consumed ticket authorizes clean continuations until it is withdrawn (a fault, a
    // lifted latch, the interface going down).
    bool authorized = false, awaitFamilyEnable = false;
    void familyEnable(bool enabled, bool fresh) {
        if (enabled && fresh) awaitFamilyEnable = false;
    }
    uint64_t causeNs = 0, autoRearms = 0, lastAutoMs = 0;
    unsigned budgetAtTrip = 0;
    // Boot totals survive the automatic replacement arm.
    uint64_t watchdogResets[2]{}, armEnds[unsigned(Trip::Count)]{}; // Boot totals by retirement cause.
    uint64_t windowWatchdog[3]{}; // AW target, deadline and observed host ns.
    Trip softTrip = Trip::None;
    // Only the passive owner may establish a new interface clock.
    enum Restart { NoRestart, VifRestart, StationRejoin, FirmwareRestart };
    Restart restart = NoRestart;
    uint64_t retiredChallenge = 0;
    enum StationEnd { InterfaceChange, AnchorMismatch, Rejoin, OtherStationEnd, StationConditions };
    // Only a proved teardown can end the arm as Station.
    enum StationSite { VifRemoved, IdentityReplaced, InfraMacRemoved, FirmwareChanged, PrivateMacRemoved, StationSites };
    uint64_t stationSites[StationSites]{};
    StationEnd stationCondition = OtherStationEnd;
    uint64_t reanchors[3]{}, stationEnds[StationConditions]{};
    void interfaceDown(Restart reason) {
        if (reason > restart) restart = reason;
        authorized = false;
        if (challenge) retiredChallenge = challenge;
        challenge = 0;
    }
    template<class Active>
    bool reanchor(Active &a, bool pending, uint32_t raw, uint16_t seed, uint64_t host) {
        if (!restart || terminal || needsEnd || a.live || a.preparing || a.identity ||
            a.qid >= 0 || pending || (arms && !a.removalUs) || a.owner.airtimeHistory().reserved().tries) return false;
        // Leave room below the baseline for up to one minute of historical airtime.
        const uint64_t baseline = (1ULL << 32)+raw;
        // tripNs is set before teardown. The last charge can arrive during REMOVE.
        const uint64_t removed = a.tripNs + a.removalUs*1000;
        const auto last = removed > a.clockSampleNs ? removed : a.clockSampleNs;
        const auto idle = a.removalUs && host >= last ? (host-last)/1000 : 0;
        a.owner.airtimeHistory().reanchor(baseline,idle);
        a.timeline = {};
        a.timeline.start(baseline,seed);
        a.lastClock = baseline;
        a.clockSampleNs = host;
        ++reanchors[restart-1];
        restart = NoRestart;
        return true;
    }
    enum AutoBlock { Quiet = 16, Disabled, Pending, Budget, Spacing, StartFailed, AutoBlocks };
    uint64_t refused[AutoBlocks]{};
    bool waiting(Trip last) const {
        return authorized && !terminal && clean(last) && last != Trip::Disarm;
    }
    // Tickets: every arm and every disarm uses one up. The newest sixteen are kept, so that
    // a new one never repeats one of them.
    static constexpr unsigned TicketsKept = 16;
    unsigned arms = 0, consumed = 0;
    uint64_t challenge = 0, used[TicketsKept]{};
    arm_window::Window armWindow; // how many arms a stretch of time may see
    bool terminal = false, needsEnd = false;
    // Holds the time sharing beside 44 while an arm is rebuilt, off the stack.
    awdl_switch::State switchKept;
    bool clean(Trip last) const {
        if (last != Trip::None && last == softTrip) return true;
        return cleanTrip(last);
    }
    bool issue(uint64_t value) {
        if (restart || value == retiredChallenge) return false;
        if (!value || challenge) return false;
        for (unsigned i = 0; i < consumed && i < TicketsKept; ++i) if (used[i] == value) return false;
        challenge = value;
        return true;
    }
    bool accepts(bool arm, uint64_t value, uint64_t sequence, bool live, Trip last,
                 bool pending, uint64_t nowUs) const {
        if (!challenge || value != challenge) return false;
        if (!arm) return live && arms && sequence == arms;
        // The terminal latch bars future arms; a live producer can always stop.
        return armIsDue(sequence, live, last, pending) && !armWindow.full(nowUs);
    }
    // Everything an arm needs but room in the stretch of time (ArmWindow.hpp).
    bool armIsDue(uint64_t sequence, bool live, Trip last, bool pending) const {
        return !terminal && sequence == arms+1 && !live && !pending && !needsEnd && (!arms || clean(last));
    }
    void consume(bool arm, uint64_t nowUs) {
        used[consumed++ % TicketsKept] = challenge;
        challenge = 0;
        if (arm) { ++arms; armWindow.taken(nowUs); }
        authorized = arm;
    }
};
enum class Completion { Success, DefiniteFailure, Unknown };
enum class Reply { Matched, Duplicate, Retired, Fault };
// Attribute the first fence failure and measure every sampled request.
enum class FlushCause { Gp2Read, Publish, Issue, Reply, TickLatest, TickEnd,
                        WakeAtStart, NextTimer, PauseTimer, FlushCmd, Count };
constexpr unsigned flushFallbackUs = 4096, flushGraceUs = 2000;
struct FlushStats {
    uint32_t causes[unsigned(FlushCause::Count)]{}, late = 0, leadUs[6]{};
    void recordLead(uint64_t latest, uint64_t request) {
        if (request > latest) {
            ++leadUs[request-latest > flushGraceUs ? 0 : 1];
            return;
        }
        const auto lead = latest-request;
        const unsigned bin = lead < 1024 ? 2 : lead < flushFallbackUs ? 3 : lead < 8192 ? 4 : 5;
        ++leadUs[bin];
    }
};
struct Token {
    uint64_t epoch; unsigned queue, index;
    bool matches(const Token &t) const {
        return epoch == t.epoch && queue == t.queue && index == t.index;
    }
};

// Independent TX v7 and station-3/TID-15 flush acknowledgements.
// Keep the last timestamps, including a late or failed fence, for the scorer.
struct WindowFence {
    Token owner{};
    uint64_t latest = 0, end = 0, dispatch = 0, request = 0, published = 0, response = 0, completed = 0;
    // Bound private descriptor disposal independently of the air window.
    uint64_t proofEnd = 0;
    // The end of the window the frame was sent in, when that lies after the fence end.
    uint64_t windowEnd = 0;
    uint64_t due = 0, lastProofStamp = 0;
    bool hostClock = false;
    // The first late success owns this descriptor's airtime observation.
    bool lateSuccess = false;
    uint64_t proofTime(uint64_t elapsedUs, uint64_t sampled) {
        uint64_t now = hostClock ? dispatch+elapsedUs : sampled;
        if (elapsedUs >= proofEnd-dispatch) return dispatch+elapsedUs;
        if (now >= proofEnd) now = proofEnd-1;
        if (now > lastProofStamp) lastProofStamp = now;
        return lastProofStamp;
    }
    bool transportReply = false; // A malformed response still shows a responsive device.
    bool recovering = false;
    // The flush was asked while the device still held the frame, with the radio off 44.
    bool heldFlush = false;
    uint16_t status = 0;
    bool pending = false, requested = false, doorbell = false, answered = false, matched = false;
    // The station and TID of the queue the frame is on, which the flush names.
    unsigned routeStation = 3, routeTid = syncAnswerTid;
    void begin(Token t, const DispatchWindow &w, uint64_t now, unsigned station = 3, unsigned tid = syncAnswerTid) {
        *this = {};
        owner = t;
        routeStation = station;
        routeTid = tid;
        latest = w.flushBy;
        proofEnd = end = w.trimmedEnd;
        dispatch = now;
        pending = true;
    }
    bool withinRequestTime(uint64_t now) const {
        // Held data extends only the cancellation proof interval.
        return now < proofEnd;
    }
    bool issue(Token t, uint64_t now, FlushStats &stats) {
        if (!pending || requested || !owner.matches(t)) return false;
        request = now;
        requested = true;
        stats.recordLead(latest,request);
        return now >= dispatch && (!matched || now >= completed) && withinRequestTime(now);
    }
    bool publish(Token t, uint64_t now) {
        if (!pending || !requested || doorbell || !owner.matches(t)) return false;
        published = now;
        // Only a request already admitted as late may also publish in its grace interval.
        doorbell = now >= request && now < proofEnd;
        return doorbell;
    }
    bool reply(Token t, unsigned station, unsigned tid, unsigned queue, uint64_t now) {
        if (!pending || !doorbell || answered || !owner.matches(t)) return false;
        response = now;
        answered = station == routeStation && tid == routeTid && queue == t.queue &&
            now >= published && now < proofEnd;
        pending = !(answered && matched);
        return answered;
    }
    // The matched completion of the only frame of its queue is the
    // proof: no flush was asked, and the times of the request, its publication and its
    // answer are this one clock read, after the completion and inside the proof time.
    bool provedByCompletion(Token t, uint64_t now) {
        if (recovering || heldFlush) return false;
        if (!pending || !matched || requested || doorbell || answered ||
            !owner.matches(t) || now < completed || now >= proofEnd) return false;
        request = published = response = now;
        requested = doorbell = answered = true;
        pending = false;
        return true;
    }
    void completion(uint64_t now, uint16_t rawStatus) {
        completed = now;
        status = rawStatus;
        matched = true;
        pending = !answered;
    }
};

// A logical index may restart only after a second, empty-queue
// flush. The ordinary per-frame deadline, debit and completion remain intact.
class TxOwner {
    Budget ledger;
    // Responses share the descriptor/fence, with a separate airtime owner.
    Charge reactive{};
    void cancelDebit() {
        reactive = {};
        ledger.cancel();
    }
    bool finishDebit(uint64_t now, Charge used) {
        if (reactive.tries) { reactive = {}; return true; }
        return ledger.finish(now,used,true);
    }
    DispatchWindow window{};
    uint64_t epoch = 0, deadline = 0, reservedAt = 0;
    unsigned queue = 0, capacity = 0, nextIndex = 0, failures = 0;
    // The peer queue, when open: a second route for unicast data to the data peer. One
    // frame is at the device over both routes; tokens share one index.
    unsigned peerQueue = ~0u, peerStation = 0;
    // One fence over two independent TID 0 queues.
    unsigned xQueue = ~0u, xStation = 0;
    bool paused = false, armed = false, heldByDevice = false, withdrawal = false, drained = true;
    OwnerState state = OwnerState::Free;
    Trip cause = Trip::None;

public:
    static constexpr unsigned noRoute = ~0u;
    bool peerData(unsigned q) const { return q != noRoute && (q == peerQueue || q == xQueue); }
    bool routes(unsigned q) const { return q == queue || peerData(q); }
    bool openX(unsigned q, unsigned station) {
        if (!armed || q == noRoute || routes(q) || xQueue != noRoute ||
            peerQueue == noRoute || station == peerStation || station == syncStation) return false;
        xQueue = q;
        xStation = station;
        return true;
    }
    bool xBusy() const {
        return xQueue != noRoute && ((state == OwnerState::Reserved && reservedQueue == xQueue) ||
            ((heldByDevice || fence.pending) && fence.owner.queue == xQueue));
    }
    bool closeX() {
        if (xBusy()) return false;
        xQueue = noRoute;
        xStation = 0;
        return true;
    }
    unsigned syncQueue() const { return queue; }
    unsigned peerRoute() const { return peerQueue; }
    // The route of a token: the station and TID of its queue.
    unsigned stationOf(unsigned q) const { return peerData(q) ? (q == xQueue ? xStation : peerStation) : syncStation; }
    // The TID the device names in a flush answer for the queue, and the mask a flush names.
    unsigned tidOf(unsigned q) const { return peerData(q) ? 0 : syncAnswerTid; }
    unsigned flushMaskOf(unsigned q) const { return peerData(q) ? 1u : syncFlushMask; }
    // Anything of the peer queue reserved, at the device or under its fence.
    bool peerBusy() const {
        return peerQueue != noRoute && ((state == OwnerState::Reserved && reservedQueue == peerQueue) ||
            ((heldByDevice || fence.pending) && fence.owner.queue == peerQueue));
    }
    bool openPeer(unsigned q, unsigned station) {
        if (!armed || q == queue || q == noRoute || peerQueue != noRoute) return false;
        peerQueue = q;
        peerStation = station;
        return true;
    }
    // The device stopped: the peer queue is gone with everything it held.
    void dropPeer() {
        peerQueue = xQueue = noRoute;
        peerStation = xStation = 0;
    }
    // Only with nothing of the peer queue reserved or at the device.
    bool closePeer() {
        if (peerBusy() || xQueue != noRoute) return false;
        peerQueue = xQueue = noRoute;
        peerStation = xStation = 0;
        return true;
    }
    // The window of the frame reserved next ends here. It never moves the fence; zero forgets it.
    uint64_t reservedWindowEnd = 0;
    void noteWindowEnd(uint64_t end) { reservedWindowEnd = end; }
    // Record each skipped sync opportunity once.
    uint64_t syncUsage[4]{}, syncSkips[2]{}, skippedOpening[2]{};
    uint64_t budgetPsfFrom = 0, longestBudgetPsfUs = 0;
    bool budgetLimited = false;
    void skipSync(bool mif, uint64_t opening, uint64_t now, uint64_t lastPsf) {
        if (skippedOpening[mif] != opening) {
            ++syncSkips[mif];
            skippedOpening[mif] = opening;
        }
        if (!mif && !budgetPsfFrom) budgetPsfFrom = lastPsf ? lastPsf : now;
    }
    Budget &airtimeHistory() { return ledger; }
    uint64_t drainSinceNs = 0, rotations = 0, drainMaxUs = 0, drainUs[5]{};
    // TX-only quarantine leaves RX, the report and scan ownership intact.
    uint64_t settleUntilUs = 0;
    // The flush answer released the frame at the device untried; settles not paid for such
    // a frame of the peer queue.
    bool releasedUntried = false, settleSkipCounted = false;
    uint64_t peerSettleSkipped = 0;
    uint64_t linkSettleSkipped = 0; // Settles not paid on the NAN link, see finish of the fence.
    static constexpr unsigned heldLimitUs = awdl_session::CommandTiming::limit/1000;
    // How long a frame may stay at the device before the arm ends for it. On the P2P path
    // the radio leaves the channel, and 100 ms is the end. On the NAN link the firmware
    // keeps a frame while it serves the station or a discovery window: with a limit of
    // 100 ms there an arm ended, and the device was restarted, for a group frame 100 ms
    // old. There the frame gets two seconds; after the first 100 ms a flush is asked for it
    // inside the session (heldFlushDue). The airtime budget keeps heldLimitUs.
    static constexpr unsigned heldDeadlineUs = 2000000;
    static constexpr uint64_t heldDeadlineNs = uint64_t(heldDeadlineUs)*1000;
    static constexpr bool heldFlushInSession = heldDeadlineUs > heldLimitUs;
    // True when a held frame still at the device is due for a flush though its session runs.
    static constexpr bool heldFlushDue(bool inSession, bool held, bool completed, bool asked, bool withDevice,
                                       uint64_t now, uint64_t dispatch) {
        return heldFlushInSession && inSession && held && !completed && !asked && withDevice &&
            now >= dispatch+heldLimitUs;
    }
    uint64_t held = 0, recoveries = 0, quarantines = 0, proofMaxUs = 0, proofUs[5]{};
    enum Kind : unsigned { Psf, Mif, Decline, Reactive, Data, Kinds };
    static constexpr unsigned minLeadUs = 4096;
    static_assert(awdl_tx::Planner::lateRoomUs == flushFallbackUs+512, "the planner offers what the gate admits");
    Kind kind = Psf;
    uint64_t byHeld[Kinds]{}, byRecovery[Kinds]{}, shortLead[Kinds]{}, dispatchLead[Kinds][5]{};
    uint64_t lateOnAir[Kinds]{};
    uint64_t publishedAt = 0;
    bool shortPublication = false;
    uint64_t publicationLead() const { return window.trimmedEnd-publishedAt; }
    uint64_t windowEnd() const { return window.trimmedEnd; }
    bool enoughLead(Kind type, uint64_t end, uint64_t now) {
        if (now < end && end-now >= minLeadUs) return true;
        ++shortLead[type];
        return false;
    }
    // The fallback flush is requested flushFallbackUs before the flush deadline. A frame
    // published with less room than that is due at once: it counts as held and costs the
    // full settle although it completes like any other. Such a frame waits for a later
    // window. A frame whose uncut window never offers the room is not refused for it.
    // The allowance is above the median completion measured for data and below one TU, so
    // that the usual place for data behind a sync frame in the same window stays usable.
    static constexpr unsigned minCompletionUs = 512;
    uint64_t shortFence[Kinds]{};
    bool completionRoom(Kind type, uint64_t flushBy, uint64_t now, uint64_t uncutRoomUs = UINT64_MAX) {
        uint64_t need = flushFallbackUs+minCompletionUs;
        if (uncutRoomUs < need) need = uncutRoomUs;
        if (flushBy > now ? flushBy-now >= need : !need) return true;
        ++shortFence[type];
        return false;
    }
    bool admitPublication(Kind type, uint64_t now) {
        // Data is checked where its fence is cut. Replies keep their own short lifetime.
        shortPublication = !enoughLead(type,window.trimmedEnd,now) ||
            ((type == Psf || type == Mif) && !completionRoom(type,window.flushBy,now));
        if (shortPublication) return false;
        kind = type;
        publishedAt = now;
        return true;
    }
    void setDeadline() {
        deadline = fence.proofEnd = fence.dispatch+heldDeadlineUs;
        const auto lead = fence.latest-fence.dispatch;
        fence.due = fence.dispatch+(lead > flushFallbackUs ? lead-flushFallbackUs : 1);
    }
    bool beginHeld(uint64_t now, bool closing = false) {
        if (!heldByDevice || !fence.due || fence.recovering || (!closing && now < fence.due))
            return false;
        // A session end declares the hold before the frame's own due time.
        heldAtClose = now < fence.due;
        if (now < fence.due) fence.due = now;
        fence.recovering = true;
        // Absolute from dispatch. Neither an ACK nor a watchdog retry restarts the clock.
        deadline = fence.proofEnd = fence.dispatch+heldDeadlineUs;
        ++held;
        ++byHeld[kind];
        return true;
    }
    // Held frames whose own success and flush proof both lay inside the fence.
    uint64_t heldInFence[Kinds]{};
    bool completedSuccess = false, heldAtClose = false;
    // The session of this frame's window ended while its fence was open.
    bool windowClosed = false;
    void noteClosing() { if (fence.pending) windowClosed = true; }
    // Settles by frame kind: paid, and avoided because the proof lay inside the open window.
    uint64_t settlePaid[Kinds]{}, settleAvoided[Kinds]{};
    // Settles not paid for a frame acknowledged after its fence and inside its window.
    uint64_t settleInWindow[Kinds]{};
    void settleLateFence(uint64_t proof) {
        if (!fence.pending && (fence.recovering || (cause == Trip::None && proof > fence.latest))) {
            const bool succeeded = cause == Trip::None && completedSuccess && !(fence.recovering && heldAtClose);
            if (fence.recovering) {
                ++recoveries;
                ++byRecovery[kind];
                const auto us = proof-fence.due;
                if (us > proofMaxUs) proofMaxUs = us;
                ++proofUs[us < 1000 ? 0 : us < 5000 ? 1 : us < 20000 ? 2 : us < 50000 ? 3 : 4];
                // The hold is declared ahead of the fence end so that the flush can be asked in
                // time. A frame that then succeeds on its own, with its queue proved empty before
                // the flush deadline, did not outlast its window. There is nothing to settle.
                // A frame still open when its session ended keeps the settle.
                if (succeeded && proof <= fence.latest) {
                    ++heldInFence[kind];
                    return;
                }
            }
            // The flush deadline leaves room for a flush that still has to remove the frame.
            // Here nothing was left to remove: the frame was acknowledged and the queue was
            // proved empty, both before the end of its window, and the session of that window
            // was still open. The later of the two events is the proof time, so neither lay
            // outside. A proof after the window end, a failed frame, or a session that ended
            // meanwhile keeps the settle.
            if (succeeded && !windowClosed && proof <= fence.end) {
                ++settleAvoided[kind];
                if (proof > fence.latest) ++flushStats.late;
                return;
            }
            // The fence of a data frame is cut short of its window. Acknowledged inside the
            // window, with the session still open and without a flush, the frame was on
            // the air where it was allowed to be.
            if (AWDL_PART_SETTLE_BY_WINDOW && succeeded && !windowClosed && !fence.heldFlush &&
                fence.windowEnd && proof <= fence.windowEnd) {
                ++settleInWindow[kind];
                if (proof > fence.latest) ++flushStats.late;
                return;
            }
            // A frame of the peer queue that the flush answer released untried was never on
            // the air: there is nothing to settle.
            if (AWDL_PART_PEER_QUEUE_NO_SETTLE && releasedUntried && fence.heldFlush && peerData(fence.owner.queue)) {
                if (!settleSkipCounted) ++peerSettleSkipped;
                settleSkipCounted = true;
                return;
            }
            // On the NAN link the answer of the flush shows the queue empty and the radio
            // stays on the link. The settle of 300 ms is for a radio that has left 44 with
            // a frame that can still be in the air. Nothing to settle; counted.
            if (AWDL_PART_NAN_AWDL) { ++linkSettleSkipped; return; }
            settleUntilUs = proof + PauseHistory::settleNs/1000;
            ++quarantines;
            ++settlePaid[kind];
            if (proof > fence.latest) ++flushStats.late;
        }
    }
    // Keep all disagreeing fields when rejecting a submission.
    uint64_t tokenMismatch[4]{};
    uint64_t retiredIndices = 0;
    enum class Barrier { Idle, Waiting, Requested, Published, Acknowledged };
    Barrier barrier = Barrier::Idle;
    bool rotationUnproved() const {
        return barrier != Barrier::Idle && barrier != Barrier::Acknowledged;
    }
    // The device is proven stopped after the arm ended. The queue
    // of an unproved rotation went with it, so nothing is left to prove; else the lift of
    // the latch would be refused for a pending frame until the next boot.
    uint64_t rotationsRetiredByStop = 0;
    bool stopRetiresRotation() {
        if (armed || !rotationUnproved()) return false;
        barrier = Barrier::Idle;
        ++rotationsRetiredByStop;
        return true;
    }
    void rotationDoorbell(Token token, bool published) {
        if (!fence.owner.matches(token)) return;
        if (!published && barrier == Barrier::Waiting) barrier = Barrier::Requested;
        if (published && barrier == Barrier::Requested) barrier = Barrier::Published;
    }

    void beginDrain(uint64_t ns, bool dataWaiting) {
        // The doorbell callback runs just before submit marks the DMA held.
        const unsigned used = nextIndex + unsigned(heldByDevice || state == OwnerState::Reserved);
        if (active() && !drainSinceNs && used && (used == capacity ||
            (dataWaiting && capacity-used < 64))) drainSinceNs = ns;
    }
    bool rotationReady(Token token) const {
        return armed && drainSinceNs && !heldByDevice && state == OwnerState::Completed &&
            !fence.pending && fence.matched && fence.answered && fence.owner.matches(token) &&
            token.epoch == epoch && token.index+1 == nextIndex;
    }
    bool rotationResponse(Token token, unsigned station, unsigned tid, unsigned q) {
        // The station of the sync queue, not the number 3: on the NAN link it is station 12,
        // and compared with 3 the answer to the barrier's flush is refused.
        if (barrier != Barrier::Published || !fence.owner.matches(token) ||
            station != syncStation || tid != syncAnswerTid || q != queue) return false;
        barrier = Barrier::Acknowledged;
        return true;
    }
    void endDrain(uint64_t ns) {
        if (!drainSinceNs) return;
        const uint64_t us = (ns-drainSinceNs)/1000;
        if (us > drainMaxUs) drainMaxUs = us;
        ++drainUs[us < 1000 ? 0 : us < 5000 ? 1 : us < 20000 ? 2 : us < 100000 ? 3 : 4];
        drainSinceNs = 0;
    }
    bool rotate(Token token, uint64_t ns) {
        if (barrier != Barrier::Acknowledged || !rotationReady(token) || epoch == UINT64_MAX) return false;
        endDrain(ns);
        ++rotations;
        ++epoch;
        // The ring retains its previous producer interval on rotation.
        retiredIndices += nextIndex;
        nextIndex = 0;
        state = OwnerState::Free;
        barrier = Barrier::Idle;
        fence = {};
        return true;
    }
    FlushStats flushStats;
    WindowFence fence; // Every successful submission starts a fence.
    uint64_t lateSubmissions = 0;
    // The furthest step a root sync frame reached since the last pulse, and one count for
    // each refusal from the reservation on. The window and the planner count their own.
    RootBlock rootBlock = RootBlock::Unnamed;
    uint64_t rootRefusals[unsigned(RootBlock::Count)]{};
    void noteRootBlock(RootBlock step) {
        if (step >= RootBlock::Lead) ++rootRefusals[unsigned(step)];
        if (step > rootBlock) rootBlock = step;
    }
    RootBlock takeRootBlock() {
        const auto step = rootBlock;
        rootBlock = RootBlock::Unnamed;
        return step;
    }
    // Set by the publication gate when it refuses a sync frame, for the caller to name.
    RootBlock publicationRefusal = RootBlock::Count;
    // A sync frame type that was refused after its reservation yields the next opening to
    // the other type, so that neither can hold every opening while it cannot be sent. The
    // yield lasts for that one opening, whether or not the other type could use it.
    enum class Sync { None, Psf, Mif };
    struct SyncYield {
        Sync kind = Sync::None;
        uint64_t refusedOpening = 0, yieldedOpening = 0, yields[2]{};
        void refused(bool mif, uint64_t opening) {
            kind = mif ? Sync::Mif : Sync::Psf;
            refusedOpening = opening;
            yieldedOpening = 0;
        }
        void sent() { kind = Sync::None; }
        bool applies(bool mif, uint64_t opening) {
            if (kind == Sync::None || opening <= refusedOpening) return false;
            if (!yieldedOpening) {
                yieldedOpening = opening;
                ++yields[kind == Sync::Mif];
            }
            if (opening != yieldedOpening) {
                kind = Sync::None;
                return false;
            }
            return kind == (mif ? Sync::Mif : Sync::Psf);
        }
    } syncYield;
    Charge reserved() const {
        if (reactive.tries) return reactive;
        return ledger.reserved();
    }
    bool active() const { return armed && !paused; }
    // Retire an unposted frame while a submitted frame keeps its fence.
    void cancelReservation() {
        reservedWindowEnd = 0;
        if (state == OwnerState::Reserved) {
            cancelDebit();
            // An unposted reservation cannot erase the last matched v7.
            state = nextIndex ? OwnerState::Completed : OwnerState::Free;
        }
    }
    void pause() {
        paused = true;
        cancelReservation();
    }
    bool resume() {
        if (!armed || !paused || cause != Trip::None || heldByDevice || fence.pending) return false;
        paused = false;
        return true;
    }
    bool dmaOutstanding() const { return heldByDevice; }
    OwnerState position() const { return state; }
    Trip reason() const { return cause; }
    /* An arm that ended for a flush with a fence still pending, where the
     * frame's own completion has come. The device reported the end of that frame, so it holds nothing
     * of it; what is missing is only the answer to the flush. The caller has checked that no private
     * queue holds a frame and that no body area is in use. Then the fence ends here, as proved by the
     * completion, and the arm's end goes on as one with nothing outstanding. Anything else: false, and
     * nothing changes. */
    bool flushEndProvenEmpty() const { return cause == Trip::Flush && !heldByDevice && fence.pending && fence.matched; }
    bool endFenceProvenEmpty() {
        if (!flushEndProvenEmpty()) return false;
        fence.pending = false;
        return true;
    }
    bool takeWithdrawal() {
        const bool pending = withdrawal;
        withdrawal = false;
        return pending;
    }
    // A new epoch certifies acknowledged removal + drained notifications.
    // The modeled active ring starts at index zero; fence before reusing an index.
    bool arm(uint64_t generation, unsigned q, unsigned slots) {
        if (cause != Trip::None || !slots || !drained || withdrawal || heldByDevice ||
            generation <= epoch) return false;
        epoch = generation;
        queue = q;
        peerQueue = xQueue = noRoute;
        peerStation = xStation = 0;
        capacity = slots;
        nextIndex = 0;
        state = OwnerState::Free;
        armed = true;
        drained = false;
        return true;
    }
    void revoke(Trip why, bool endArm = false) {
        if (!epoch || cause != Trip::None || why == Trip::None) return;
        if (!endArm && why == Trip::LockLost && !paused && !heldByDevice && !fence.pending && state != OwnerState::Reserved) return;
        armed = false; // close submission before making 46 available
        if (state == OwnerState::Reserved) cancelDebit();
        cause = why;
        state = why == Trip::Timeout ? OwnerState::TimedOut : OwnerState::Fenced;
        withdrawal = true;
    }
    // Retiring a queue never clears a boot-local disarm or trip.
    void disarm() {
        if (epoch) revoke(Trip::Disarm);
        else if (cause == Trip::None) cause = Trip::Disarm;
    }
    unsigned reservedQueue = noRoute;
    bool reserve(DispatchWindow admitted, uint64_t now, Charge cost, Token &token, bool skipBudget = false, bool response = false,
                 unsigned onQueue = noRoute) {
        const unsigned target = onQueue == noRoute ? queue : onQueue;
        budgetLimited = false;
        // A window end is noted after its reservation. One noted earlier is of another frame.
        if (state != OwnerState::Reserved) reservedWindowEnd = 0;
        if (!active() || heldByDevice || fence.pending || state == OwnerState::Reserved || !routes(target)) return false;
        if (drainSinceNs || now < settleUntilUs) return false;
        if (nextIndex == capacity) return false; // rotate only after the acknowledged fence
        if (!admitted.maxLaunchDelayUs || now < admitted.tick || admitted.tick > admitted.dispatchEnd ||
            admitted.flushBy <= admitted.tick || admitted.trimmedEnd <= admitted.flushBy ||
            admitted.flushBy-admitted.tick < uint64_t(admitted.maxLaunchDelayUs)+cost.us ||
            admitted.trimmedEnd-admitted.flushBy < uint64_t(flushMarginUs)+cost.us)
            return false;
        if (now-admitted.tick > admitted.slack()) {
            if (lateSubmissions != UINT64_MAX) ++lateSubmissions;
            return false;
        }
        if (response) reactive = cost;
        const auto debit = response ? Debit::Ok : ledger.reserve(now,cost);
        if (debit != Debit::Ok) {
            // An optional MIF slot can be skipped before submission.
            (void)skipBudget;
            if (debit == Debit::Limit) { budgetLimited = true; return false; }
            ++syncUsage[3];
            revoke(Trip::Budget);
            return false;
        }
        window = admitted;
        reservedAt = now;
        token = {epoch,target,nextIndex};
        reservedQueue = target;
        state = OwnerState::Reserved;
        return true;
    }
    // The adapter samples GP2 at dispatch and constructs the frame
    // synchronously under its gate before handing the descriptor to the device.
    template<class BuildAt>
    bool submit(Token t, uint64_t now, BuildAt buildAt) {
        publishedAt = 0;
        shortPublication = false;
        // The window end noted for this reservation is taken by the fence or forgotten here.
        if (!active() || state != OwnerState::Reserved) { reservedWindowEnd = 0; return false; }
        if (t.epoch != epoch || t.queue != reservedQueue || !routes(t.queue) || t.index != nextIndex || now < reservedAt) {
            reservedWindowEnd = 0;
            tokenMismatch[0] += t.epoch != epoch;
            tokenMismatch[1] += t.queue != reservedQueue || !routes(t.queue);
            tokenMismatch[2] += t.index != nextIndex;
            tokenMismatch[3] += now < reservedAt;
            revoke(Trip::UnknownOwner);
            return false;
        }
        if (now-window.tick > window.slack()) {
            if (lateSubmissions != UINT64_MAX) ++lateSubmissions;
            cancelReservation();
            return false;
        }
        if (!buildAt(now)) {
            cancelReservation();
            return false;
        }
        if (publishedAt) {
            now = publishedAt;
            const auto lead = window.trimmedEnd-now;
            ++dispatchLead[kind][lead < 4096 ? 0 : lead < 8192 ? 1 : lead < 16384 ? 2 : lead < 32768 ? 3 : 4];
        }
        fence.begin(t,window,now,stationOf(t.queue),tidOf(t.queue));
        windowClosed = heldAtClose = false;
        releasedUntried = settleSkipCounted = false;
        if (AWDL_PART_SETTLE_BY_WINDOW && reservedWindowEnd > fence.end) fence.windowEnd = reservedWindowEnd;
        reservedWindowEnd = 0;
        setDeadline();
        reservedAt = now;
        state = OwnerState::Submitted;
        heldByDevice = true;
        return true;
    }
    Trip failFlush(FlushCause site) {
        if (cause == Trip::None) ++flushStats.causes[unsigned(site)];
        revoke(Trip::Flush);
        return Trip::Flush;
    }
    bool flushRequest(Token t, uint64_t gp2) {
        if (fence.issue(t,gp2,flushStats)) return true;
        failFlush(FlushCause::Issue);
        return false;
    }
    // The proof without a flush. Nothing fails when it is refused: the flush follows.
    bool completionProves(Token t, uint64_t gp2) {
        if (cause != Trip::None || heldByDevice || !fence.provedByCompletion(t,gp2)) return false;
        releasedUntried = false;
        settleLateFence(gp2);
        return true;
    }
    // releases: the answer alone proves the held frame gone, with no completion.
    bool flushResponse(Token t, unsigned station, unsigned tid, unsigned q, uint64_t gp2, bool releases = false) {
        if (fence.reply(t,station,tid,q,gp2)) {
            releasedUntried = releases;
            settleLateFence(gp2);
            return true;
        }
        failFlush(FlushCause::Reply);
        return false;
    }
    void tick(uint64_t now) {
        if (armed) beginHeld(now);
        if (armed && fence.pending) {
            if (now >= fence.proofEnd && (!fence.answered
                || heldByDevice
                )) failFlush(FlushCause::TickEnd);
            else if (!fence.requested && !fence.withinRequestTime(now)) failFlush(FlushCause::TickLatest);
        }
    }
    // A bad device reply differs from a refused host reservation.
    bool dmaFault = false;
    Reply complete(Token t, Completion status, uint64_t now, Charge used, uint16_t rawStatus = 0, bool countFailures = true) {
        const bool exactHeld = heldByDevice && fence.owner.matches(t);
        // A genuine v7 can still dispose of DMA after the hard limit. tick()
        // retires the arm independently and a late ACK cannot prove recovery.
        const bool draining = exactHeld && (now >= deadline || fence.recovering ||
            (cause != Trip::Timeout && cause != Trip::UnknownOwner && cause != Trip::Flush));
        if (t.epoch < epoch || (t.epoch == epoch && !armed && !draining)) return Reply::Retired;
        if (t.epoch != epoch || !routes(t.queue)) {
            dmaFault = true;
            revoke(Trip::UnknownOwner);
            return Reply::Fault;
        }
        tick(now);
        if (!armed && !draining) return Reply::Fault;
        if (t.index < nextIndex) return Reply::Duplicate;
        // A matched response can omit media time. Keep the worst-case charge
        // when usage is unavailable or a successful PPDU reports zero airtime.
        const bool missingUsage = !used.tries && !used.us;
        const bool missingMediaTime = status == Completion::Success && !used.us &&
            used.tries <= reserved().tries;
        if (missingUsage || missingMediaTime) used = reserved();
        // An index on the other live queue cannot release the current unit, even in the
        // same epoch.
        if (t.index != nextIndex || !exactHeld || now < reservedAt ||
            status == Completion::Unknown || !finishDebit(now,used)) {
            dmaFault = true;
            revoke(Trip::UnknownOwner);
            return Reply::Fault;
        }
        fence.completion(now,rawStatus);
        completedSuccess = status == Completion::Success;
        settleLateFence(now);
        heldByDevice = false;
        state = OwnerState::Completed;
        ++nextIndex;
        if (countFailures) failures = status == Completion::Success ? 0 : failures+1;
        if (failures == 2) revoke(Trip::Failures);
        return Reply::Matched;
    }
    // Only the adapter's proved device-stop/DMA-and-notification fence may call this.
    bool confirmFence(uint64_t now) {
        if (armed) {
            if (heldByDevice || fence.pending || nextIndex != capacity) return false;
            armed = false; // healthy full ring, rotate only on the adapter's proved fence
        }
        if (heldByDevice && (now < reservedAt || !finishDebit(now,reserved()))) return false;
        heldByDevice = false;
        // The proved stop of the device ends the fence of a frame it never returned.
        fence.pending = false;
        drained = true;
        state = OwnerState::Fenced;
        return true;
    }
    // The device is proved stopped with the arm ended. It holds nothing any more, so the
    // frame and its fence end here even when the confirmation refuses: its charge may be
    // settled or cancelled already, and then the confirmation has nothing to finish. True
    // when the confirmation alone would have left the frame with the device.
    bool deviceStopped() {
        if (confirmFence(UINT64_MAX)) return false;
        if (!AWDL_PART_STOP_RELEASES_OWNER || armed || (!heldByDevice && !fence.pending)) return false;
        cancelDebit();
        heldByDevice = false;
        fence.pending = false;
        drained = true;
        state = OwnerState::Fenced;
        return true;
    }
};

// Active-only CPU/demand breaker. Kick/VIF disposal cannot consume radio budget.
class FamilyDemand {
    uint64_t times[64]{};
    unsigned index = 0, count = 0;
    uint64_t last = 0;
public:
    uint64_t disposed = 0;
    bool record(uint64_t now, bool discardedOutput) {
        if (discardedOutput && disposed != UINT64_MAX) ++disposed;
        if (now < last) return false;
        last = now;
        const bool runaway = count == 64 && now-times[index] < 1000000;
        times[index] = now;
        index = (index+1)%64;
        if (count < 64) ++count;
        return !runaway;
    }
};
// Calls per whole second, for a path whose single call is cheap and whose load is bounded
// elsewhere. Two adjacent seconds can together hold up to twice the limit.
class CallRate {
    uint64_t second = 0;
    uint32_t count = 0;
public:
    uint32_t peak = 0;
    bool record(uint64_t nowUs, uint32_t limit) {
        const auto s = nowUs/1000000;
        if (s != second) { second = s; count = 0; }
        if (count != UINT32_MAX) ++count;
        if (count > peak) peak = count;
        return count <= limit;
    }
};
}
