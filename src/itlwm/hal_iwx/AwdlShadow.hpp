// SPDX-License-Identifier: GPL-2.0
// Receive-only planning of windows on 44, and bounded evidence of what each one covered.
// Holds the outcomes and blockers of one planned window, the record of what the device
// granted, the audit of the station's beacons around a window, the gates that decide
// whether a report may open, and Planner, which forecasts windows from the prediction in
// AwdlPrediction.hpp, follows each one through its phases and scores what it covered.
// Included by AwdlCoverage.hpp, AwdlMif.hpp, AwdlRelock.hpp and AwdlReport.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlPrediction.hpp"
#include "AwdlParts.hpp"

namespace awdl_shadow {
// Compile the SET 225 policy into each shadow trial executable.
static_assert(AWDL_T1_REJECT_225 == 0 || AWDL_T1_REJECT_225 == 1, "invalid shadow policy");
constexpr bool reject225 = AWDL_T1_REJECT_225;

constexpr uint32_t tu = 1024, guard = 2 * tu, duration = 100 * tu;
enum Outcome { Covered, LateStart, ShortGrant, Interrupted, LockLost, Non44,
               Budget, ClockUnknown, BeaconIncomplete, Ineligible, Outcomes };
// Each distinct ineligible target counts every observed blocker once.
enum Blocker { NativeDisabled, Timing, Presence, No129, NativeSlot, WeakAnchors,
               RejectStreak, ChannelDFS, Breaker, Blockers };
constexpr uint32_t blockedBy(Blocker reason) { return uint32_t(1) << reason; }

enum Phase { Idle, Planned, Requested, Listening, Accounting };

// Record facts at ADD, failure and withdrawal on the peer lock.
// Keep non-firmware outcomes distinct from a refused or absent notification.
enum class GrantReason : uint32_t {
    None, StartRefused, EndRefused, MissingStart, MissingEnd, EarlyEnd, ShortCoverage,
    LateStart, MissingBeacon, Clock, Lock, Interrupted, Command, InvalidNotification, Count
};
struct GrantRecord {
    uint32_t reason = 0, status = UINT32_MAX, start = UINT32_MAX, armed = 0, target = 0;
};
struct GrantEvidence {
    GrantRecord current, failed, withdrawal;
    static constexpr unsigned reasons = unsigned(GrantReason::Count);
    uint32_t failures[2][reasons]{}, withdrawals[2][reasons]{};
    uint32_t lastStatus = UINT32_MAX, lastStart = UINT32_MAX;
    void begin(unsigned target, bool armed) {
        current = {};
        current.armed = armed;
        current.target = target;
    }
    void hint(GrantReason reason) {
        if (!current.reason) current.reason = unsigned(reason);
    }
    void notification(unsigned start, unsigned status, Phase phase) {
        lastStart = start;
        lastStatus = status;
        if (phase != Requested && phase != Listening) return;
        current.start = start;
        current.status = status;
        if (start > 1) hint(GrantReason::InvalidNotification);
        else if (!start && phase == Requested) hint(GrantReason::MissingStart);
        else if (status != 1) hint(start ? GrantReason::StartRefused : GrantReason::EndRefused);
    }
    void fail(Outcome outcome, bool endedBeforeDuration) {
        switch (outcome) {
        case ShortGrant: hint(endedBeforeDuration ? GrantReason::EarlyEnd : GrantReason::ShortCoverage); break;
        case LateStart: hint(GrantReason::LateStart); break;
        case BeaconIncomplete: hint(GrantReason::MissingBeacon); break;
        case ClockUnknown: hint(GrantReason::Clock); break;
        case LockLost: hint(GrantReason::Lock); break;
        default: hint(GrantReason::Interrupted);
        }
        failed = current;
        awdl_prediction::increment(failures[failed.armed][failed.reason]);
    }
    void withdraw() {
        withdrawal = failed;
        awdl_prediction::increment(withdrawals[failed.armed][failed.reason]);
    }
};

struct Election {
    uint32_t rootCounter, rootMetric, familyCounter, familyMetric, familyValid, role;
};
inline Election election(const awdl_prediction::Anchor &a, const awdl_prediction::TemplateSummary *s) {
    Election e = {a.counter, a.metric, 0, 0, 0, 0};
    if (!s || !s->lastValid || !s->hasElection || s->sameMaster != 1 ||
        s->topIsLocal != 1 || s->hops || s->selfMetric != s->topMetric) return e;
    e.familyValid = 1;
    e.familyCounter = s->topCounter;
    e.familyMetric = s->topMetric;
    if (a.counter != e.familyCounter) e.role = a.counter > e.familyCounter ? 2 : 1;
    else if (a.metric != e.familyMetric) e.role = a.metric > e.familyMetric ? 2 : 1;
    return e;
}

// Ordinary internal programming, optionally adopting the parent's AW.
inline bool accept134(const uint8_t *d, size_t n, const uint8_t *root, bool following) {
    return following && root && d && n == 24 && awdl_prediction::u32(d) == 0 &&
        awdl_prediction::u32(d+4) == 1 && !memcmp(d+8, root, 6) && !awdl_prediction::u16(d+14) &&
        awdl_prediction::u32(d+16) == 1 && (awdl_prediction::u32(d+20) == 0 || awdl_prediction::u32(d+20) == 0x20);
}

struct Payloads {
    uint8_t open[36], close[40];
    void build(uint32_t aw, uint32_t start, uint32_t end, uint32_t beacons, const uint8_t *root) {
        memset(this, 0, sizeof(*this));
        memcpy(open, &aw, 4); // native x86-64 words except the two clock fields
        open[4] = 2;
        memcpy(open+8, root, 6);
        memcpy(open+14, root, 6);
        for (unsigned i = 0; i < 4; ++i) {
            open[23-i] = uint8_t(start >> (8*i));
            close[7-i] = uint8_t(end >> (8*i));
        }
        open[24] = 1;
        open[28] = uint8_t(awdl_link::channel());
        open[32] = 16;
        memcpy(close+12, &beacons, 4);
    }
};
static_assert(sizeof(Payloads) == 76 && offsetof(Payloads, close) == 36, "private event layouts");

struct Window {
    uint64_t opening, closing, request, start, end, expiry;
    int64_t lead, trail;
    uint32_t generation, lock, target, ahead, outcome, beacons, complete, uninterrupted;
    uint32_t completeAtEnd, reserved;
    uint32_t startBound, endBound, maxReadUs, anchorGP2, anchorAW, anchorSequence;
    Election election;
    uint32_t nativeSlot, nativeChannel;
};
static_assert(sizeof(Window) == 8*8 + 24*4, "address-free window layout");
struct Series {
    Window rows[512] = {};
    uint64_t written = 0;
    uint32_t counts[Outcomes] = {}, pairs = 0;
    uint32_t ineligibleReasons[Blockers] = {};
    // Snapshot the native plan at first forecast, including pending targets.
    struct Target { uint32_t generation, lock, target, slot, channel; };
    Target targets[32] = {};
    uint64_t targetsWritten = 0;
    uint32_t nativeMatch = 0, nativeMismatch = 0, coveredMatch = 0, coveredMismatch = 0;
    // Count actual grant STARTs independently of scored forecasts.
    uint32_t nativeZero = 0, coveredZero = 0, startsBySlot[awdl_prediction::NativePlan::capacity] = {};
    uint32_t beaconStride = 0, beaconIntervalTU = 0;
    void sampleNative(Window &w, const awdl_prediction::NativePlan &plan) {
        w.nativeSlot = plan.slot(w.target);
        if (w.nativeSlot != UINT32_MAX) w.nativeChannel = plan.channel(plan.bytes, w.nativeSlot);
        targets[targetsWritten++ % 32] = {w.generation, w.lock, w.target, w.nativeSlot, w.nativeChannel};
    }
    void ineligible(Window w, uint32_t blockers) {
        for (unsigned i = 0; i < Blockers; ++i)
            if (blockers & (uint32_t(1) << i)) awdl_prediction::increment(ineligibleReasons[i]);
        add(w, Ineligible);
    }
    void add(Window w, Outcome why) {
        if (why != Non44 && w.nativeSlot != UINT32_MAX) {
            if (!w.nativeChannel) {
                awdl_prediction::increment(nativeZero);
                if (why == Covered) awdl_prediction::increment(coveredZero);
            } else {
                const bool match = w.nativeChannel == awdl_link::channel();
                awdl_prediction::increment(match ? nativeMatch : nativeMismatch);
                if (why == Covered) awdl_prediction::increment(match ? coveredMatch : coveredMismatch);
            }
        }
        w.outcome = why;
        rows[written++ % 512] = w;
        awdl_prediction::increment(counts[why]);
    }
};

// The AP's TSF supplies the TBTT grid. GP2 supplies the RX edges.
struct Beacon {
    uint64_t tsf;
    uint32_t gp2;
    uint16_t sequence, intervalTU;
    unsigned strideFrom(const Beacon &b) const { return (sequence - b.sequence) & 4095; }
    bool adjacentTo(const Beacon &b) const {
        if (!intervalTU || intervalTU != b.intervalTU || tsf <= b.tsf) return false;
        const unsigned period = intervalTU * tu;
        const unsigned tolerance = period / 8 < 2*tu ? period / 8 : 2*tu;
        const uint64_t delta = tsf - b.tsf;
        const uint32_t elapsed = gp2 - b.gp2;
        return delta >= period - tolerance && delta <= period + tolerance &&
            tsf / period - b.tsf / period == 1 &&
            elapsed + uint64_t(tolerance) >= delta && elapsed <= delta + tolerance;
    }
};

struct StrideLearner {
    // A strict majority of the last eight adjacent phase-A pairs, at least three votes.
    uint16_t votes[8] = {};
    unsigned used = 0, cursor = 0;
    unsigned add(unsigned stride) {
        votes[cursor] = stride;
        cursor = (cursor+1) % 8;
        if (used < 8) ++used;
        for (unsigned i = 0; i < used; ++i) {
            unsigned count = 0;
            for (unsigned j = 0; j < used; ++j) count += votes[j] == votes[i];
            if (count >= 3 && count * 2 > used) return votes[i];
        }
        return 0;
    }
};
struct BeaconAudit {
    Beacon samples[12] = {};
    unsigned used = 0;
    bool overflow = false;
    unsigned stride = 0, intervalTU = 0;
    void add(Beacon b, uint32_t opening, uint32_t closing) {
        for (unsigned i = 0; i < used; ++i) {
            auto &old = samples[i];
            if (old.gp2 == b.gp2) {
                if (old.sequence != b.sequence || old.tsf != b.tsf || old.intervalTU != b.intervalTU)
                    overflow = true;
                return;
            }
            // Keep just the nearest exterior witnesses, even with late RX delivery.
            if (int32_t(old.gp2-opening) < 0 && int32_t(b.gp2-opening) < 0) {
                if (int32_t(b.gp2-old.gp2) > 0) old = b;
                return;
            }
            if (int32_t(old.gp2-closing) >= 0 && int32_t(b.gp2-closing) >= 0) {
                if (int32_t(b.gp2-old.gp2) < 0) old = b;
                return;
            }
        }
        if (used == 12) overflow = true;
        else samples[used++] = b;
    }
    void inspect(Window &w) const {
        w.beacons = w.complete = 0;
        int before = -1, after = -1;
        const int32_t width = int32_t(w.closing-w.opening);
        for (unsigned i = 0; i < used; ++i) {
            int32_t offset = int32_t(samples[i].gp2-uint32_t(w.opening));
            if (offset >= 0 && offset < width) ++w.beacons;
            if (offset < 0 && (before < 0 || int32_t(samples[i].gp2-samples[before].gp2) > 0))
                before = i;
            if (offset >= width && (after < 0 || int32_t(samples[i].gp2-samples[after].gp2) < 0))
                after = i;
        }
        if (overflow || !stride || !intervalTU || before < 0 || after < 0 ||
            samples[before].intervalTU != intervalTU) return;
        // Project AP TBTTs into GP2 relative to the last air-rise before opening.
        const unsigned period = intervalTU * tu;
        const uint32_t toOpen = uint32_t(w.opening) - samples[before].gp2;
        const uint64_t gridOpen = toOpen + samples[before].tsf % period;
        const uint64_t expected = (gridOpen + width + period - 1) / period -
                                  (gridOpen + period - 1) / period;
        if (expected != w.beacons) return;
        unsigned previous = before;
        for (unsigned step = 0; step <= w.beacons; ++step) {
            int next = -1;
            for (unsigned j = 0; j < used; ++j)
                if (int32_t(samples[j].gp2-samples[previous].gp2) > 0 &&
                    (next < 0 || int32_t(samples[j].gp2-samples[next].gp2) < 0)) next = j;
            if (next < 0 || !samples[next].adjacentTo(samples[previous]) ||
                samples[next].strideFrom(samples[previous]) != stride) return;
            previous = unsigned(next);
        }
        w.complete = previous == unsigned(after);
    }
};

// Keep the first opening refusal private until natural END proves coverage.
enum class ReportGate : uint32_t {
    ClockOK, HasReportPlan, HasReportPresence, HasSyncParams, Enable, AwLength, PlanStep,
    FamilySlot44, Guarded, ReportPlan, Anchors, Generation, Lock, Root, Bootstrap,
    SyncState, ClockRead, BeforeOpening, DispatchBudget, Awaiting, SkippedTarget, Concurrent,
    UndrawnSelf, Count // The root must beat every pending ordinary draw.
};
// Preserve every covered guarded refusal across later grants.
enum class GuardFailure : uint32_t {
    None, Phase, PlanReplaced, NativeChannel, WindowLength, StartBeforeRequest,
    Lead, Trail, Stride, Interval, Overflow, BeforeBeacon, Count
};
struct ReportGates {
    uint32_t guards[unsigned(GuardFailure::Count)] = {};
    GuardFailure lastGuard = GuardFailure::None;
    uint32_t counts[unsigned(ReportGate::Count)] = {};
    ReportGate last = ReportGate::Count, pending = ReportGate::Count;
    uint32_t raw = 0, pendingRaw = 0;
    uint64_t dispatchBound = 0;
    // Bin the first eligible dispatch check per grant, including successful posts.
    uint32_t latency[4] = {};
    bool measured = false, waited = false, posted = false;
    // Charge at most one busy wait per scheduled grant, including zero at END.
    bool openingScheduled = false;
    uint64_t spinNs = 0;
    uint32_t spinUs[6] = {};
    void dispatch(uint64_t bound) {
        dispatchBound = bound;
        if (!measured) {
            const unsigned bin = bound < 256 ? 0 : bound < 1000 ? 1 : bound < 10000 ? 2 : 3;
            awdl_prediction::increment(latency[bin]);
            measured = true;
        }
    }

    void observe(ReportGate gate, uint32_t value) {
        if (gate == ReportGate::BeforeOpening) waited = true;
        else if (pending == ReportGate::Count) { pending = gate; pendingRaw = value; }
    }
    void finish(Outcome outcome) {
        if (openingScheduled) {
            const unsigned bin = !spinNs ? 0 : spinNs <= 50000 ? 1 : spinNs <= 100000 ? 2 :
                                 spinNs <= 150000 ? 3 : spinNs <= 200000 ? 4 : 5;
            awdl_prediction::increment(spinUs[bin]);
            openingScheduled = false;
            spinNs = 0;
        }
        if (outcome == Covered) {
            if (waited) awdl_prediction::increment(counts[unsigned(ReportGate::BeforeOpening)]);
            if (!posted && pending != ReportGate::Count) {
                awdl_prediction::increment(counts[unsigned(pending)]);
                if (pending == ReportGate::Guarded && pendingRaw < unsigned(GuardFailure::Count)) {
                    lastGuard = GuardFailure(pendingRaw);
                    awdl_prediction::increment(guards[pendingRaw]);
                }
                last = pending;
                raw = pendingRaw;
            }
        }
        measured = waited = posted = false;
        pending = ReportGate::Count;
    }
};

struct Planner {
    ReportGates reportGates;
    Series series;
    Window w = {};
    // Measured ADD/START times can cover a later report window.
    uint64_t protectedUs = duration;
    bool deferred = false; // Count each retained forecast once.
    Phase phase = Idle;
    // Charge only followed time, at the actual planner transition.
    uint64_t phaseNs[Accounting+1]{}, phaseSince = 0;
    uint64_t (*phaseClock)() = nullptr;
    void timeFollowing(uint64_t (*clock)(), uint64_t now) {
        if (phaseClock && now >= phaseSince) phaseNs[phase] += now-phaseSince;
        phaseClock = clock;
        phaseSince = now;
    }
    void setPhase(Phase next) {
        if (phaseClock) timeFollowing(phaseClock,phaseClock());
        phase = next;
    }
    Payloads privatePair = {};
    // Set while the radio shares its time between the station's channel and 44. No beacon
    // of the station is on the air of 44 then, so the session that contained the opening,
    // started and ended by the device with the guard on both sides, is the proof.
    // The proof belongs to one session: the request of the window it was armed for. It is
    // armed only by the tick that requested that session beside 44 and ends with the window,
    // so no later window, and none with the station on 44, can borrow it.
    uint64_t proofRequest = 0;
    bool heardOff44 = false, proofCounted = false;
    uint32_t sessionProven = 0;
    // The device may leave 44 inside a session to hear the station's beacon. Nothing
    // reports that, so a window is proven only if no beacon of the station is due near it,
    // and nothing at all was received on another channel inside it.
    enum ProofRefusal { ProofStands, HeardOff44, BeaconDue, NoBeaconReference, ProofRefusals };
    uint32_t proofRefused[ProofRefusals] = {};
    // The device's absence for a beacon: the change of channel before the beacon's due time,
    // the beacon itself and the change back after it. Its length is not measured. A start
    // of a session beside 44, which is a change of channel with its command and its
    // notification, took less than 8 ms in seven of ten cases in a trial, and the slower
    // ones are taken to be waits for the air. Ten TU on each side cover that change and a
    // beacon sent 2 ms late. The margin is a choice; what is received off 44 is the measure.
    static constexpr uint32_t beaconAbsence = 10*tu;
    // A beacon's due time read this long ago still places the next ones within microseconds.
    static constexpr uint32_t referenceMaxAge = 1000000;
    struct StationBeacons {
        uint32_t due = 0, heard = 0, period = 0; // device time of a due time and of its beacon
        bool known = false;
    } station;
    // A beacon of the station on its own channel: the reference for the due times.
    void stationBeacon(const uint8_t *f, size_t n, unsigned channel, const uint8_t *ap, uint32_t gp2) {
        if (!ap || n < 36 || channel == awdl_link::channel() || f[0] != 0x80 || (f[1] & 0x4f) ||
            memcmp(f+10, ap, 6) || memcmp(f+16, ap, 6)) return;
        const uint32_t period = uint32_t(awdl_prediction::u16(f+32))*tu;
        if (!period) return;
        const uint64_t tsf = awdl_prediction::u32(f+24) | (uint64_t(awdl_prediction::u32(f+28)) << 32);
        station = {gp2-uint32_t(tsf%period), gp2, period, true};
    }
    // Anything received on another channel inside the guarded window disproves it.
    void heardElsewhere(unsigned channel, uint32_t gp2) {
        if (channel == awdl_link::channel() || phase < Requested || !proofRequest) return;
        const int32_t offset = int32_t(gp2-uint32_t(w.opening-guard));
        if (offset >= 0 && offset <= int32_t(w.closing-w.opening+2*guard)) heardOff44 = true;
    }
    void armProof(uint64_t request) {
        proofRequest = request;
        heardOff44 = proofCounted = false;
    }
    ProofRefusal proofRefusal() const {
        if (heardOff44) return HeardOff44;
        const int32_t age = int32_t(uint32_t(w.opening)-station.heard);
        if (!station.known || !station.period || age > int32_t(referenceMaxAge) || age < -int32_t(referenceMaxAge))
            return NoBeaconReference;
        // No due time may lie in the window with its guards and the absence on both sides.
        const uint32_t from = uint32_t(w.opening)-guard-beaconAbsence;
        const uint32_t width = uint32_t(w.closing-w.opening)+2*guard+2*beaconAbsence;
        const int64_t since = int64_t(int32_t(from-station.due));
        const uint32_t sinceDue = uint32_t(((since%station.period)+station.period)%station.period);
        return !sinceDue || station.period-sinceDue <= width ? BeaconDue : ProofStands;
    }
    // Enough to open a report at the opening: the window's own session, and no refusal so far.
    bool sessionOpens() const {
        return AWDL_PART_SESSION_PROOF && proofRequest && proofRequest == w.request &&
            proofRefusal() == ProofStands;
    }
    bool sessionProves() const {
        return sessionOpens() && w.uninterrupted && w.lead >= int64_t(guard) && w.trail >= int64_t(guard);
    }
    BeaconAudit audit;
    Beacon previous = {};
    StrideLearner learner;
    bool havePrevious = false, previousPhaseA = false;
    unsigned nextSlot = 0;
    // Retain the search mask for a later target refusal, including discovery plans.
    uint32_t plannedSearchMask = UINT32_MAX;
    bool rotate = false;
    uint8_t root[6] = {};
    uint64_t rx = 0, aw = 0, newest = 0, seen = 0;
    uint32_t lock = 0, generation = 0;
    Election current = {};

    // Keep the watched grant's terminal evidence across later forecasts.
    bool planReplaced = false, watch = false, finished = false;
    uint64_t failedGrants = 0;
    GrantEvidence grants;
    // Name the missed opening even if the owner sees a newer grant.
    uint32_t lastFailedTarget = 0;
    Window terminal = {};
    void finish(Outcome outcome) {
        if (phase == Idle) return;
        reportGates.finish(outcome);
        audit.inspect(w);
        if (outcome == Covered && sessionProves()) w.complete = 1;
        if (phase >= Requested && outcome != Covered) {
            const auto expected = protectedUs;
            grants.fail(outcome,w.end >= w.request && w.end-w.request < expected);
            ++failedGrants;
            lastFailedTarget = w.target;
        }
        if (watch) {
            terminal = w;
            terminal.outcome = outcome;
            finished = true;
            watch = false;
        }
        series.add(w, outcome);
        setPhase(Idle);
        proofRequest = 0;
    }
    // Before ADD we can still attribute the target to its eligibility gates.
    // After ADD, retain the original grant-interruption or lock-loss outcome.
    void disqualify(uint32_t blockers, Outcome ongoing = Interrupted) {
        if (phase == Planned) {
            series.ineligible(w, blockers);
            setPhase(Idle);
        } else finish(ongoing);
    }
    void revoke() {
        finish(Interrupted);
        havePrevious = previousPhaseA = false;
        learner = {};
        series.beaconIntervalTU = series.beaconStride = 0;
        lock = 0;
        current = {};
        memset(root, 0, sizeof(root));
        memset(&privatePair, 0, sizeof(privatePair));
    }
    void check(const awdl_prediction::Prediction &p) {
        if (p.anchors != 3 || p.series.locks != lock || p.rejectStreak) {
            if (p.rejectStreak) disqualify(blockedBy(RejectStreak), LockLost);
            else finish(LockLost);
            if (p.anchors != 3) { lock = 0; current = {}; }
        }
    }
    template<class BlockersFor>
    void observe(const awdl_prediction::Prediction &p, unsigned fw, BlockersFor blockersFor,
                 bool busy, const awdl_prediction::TemplateSummary *family, uint32_t searchMask = UINT32_MAX, uint32_t earliestUs = 0, bool openingDue = false) {
        check(p);
        if (p.anchors != 3 || p.rejectStreak) return;
        const auto &last = p.last;
        if (fw != generation || p.series.locks != lock) {
            finish(LockLost);
            if (fw != generation) rotate = false;
            generation = fw;
            lock = p.series.locks;
            rx = p.gp2;
            aw = last.aw;
            seen = 0;
            memcpy(root, last.root, 6);
        } else {
            rx += uint32_t(p.gp2 - uint32_t(rx));
            aw += uint16_t(last.aw - uint16_t(aw));
        }
        current = election(last, family);
        if (!last.channelsKnown) { finish(Interrupted); return; }
        auto on44 = [&](uint16_t target, uint32_t allowed) {
            return (last.channelMask & allowed) & (uint32_t(1) << ((target/(last.step+1u)) % last.entries));
        };
        if (phase != Idle) {
            // Recheck this target with the fresh anchor. A later countdown
            // cannot move the original evidence edges or authorize backdating.
            int32_t offset = int16_t(uint16_t(w.target)-last.target);
            int64_t revised = int64_t(rx+last.until) + int64_t(offset)*last.period*tu;
            int64_t drift = revised-int64_t(w.opening);
            const uint32_t blockers = blockersFor(w.target);
            if (blockers) disqualify(blockers);
            else if (!on44(uint16_t(w.target),UINT32_MAX) || drift <= -int64_t(guard) ||
                drift >= int64_t(guard)) finish(Interrupted);
        }
        uint64_t target = aw + uint16_t(last.target-last.aw);
        // After START, prefer the next reachable native slot in cyclic order.
        // Only peer-44 forecasts in the existing 16-EAW horizon may compete.
        const auto &native = p.series.nativePlan;
        unsigned preferred = UINT32_MAX;
        if (!earliestUs && rotate && !busy && phase == Idle && native.count()) {
            unsigned best = native.count();
            for (unsigned i = 0; i < 16; ++i) {
                const uint32_t candidate = uint32_t(target + i*last.presence);
                // Rotate active follower requests only among mutually served slots.
                if (!on44(uint16_t(candidate),searchMask)) continue;
                const unsigned slot = native.slot(candidate);
                const unsigned distance = (slot + native.count() - nextSlot % native.count()) % native.count();
                if (distance < best) { best = distance; preferred = slot; }
            }
        }
        for (unsigned ahead = 0; ahead < 16; ++ahead, target += last.presence) {
            // Select the earliest mutually eligible opening after the START cooldown.
            // A busy owner must not consume future forecasts while waiting for END.
            if (earliestUs && (busy || phase != Idle)) return;
            if (earliestUs && last.until + uint64_t(ahead)*last.presence*last.period*tu < earliestUs) continue;
            const bool eligible = on44(uint16_t(target),searchMask);
            // Only record the observed next non-44 EAW. Intermediate entries
            // inspected in the search are not additional independent forecasts.
            if (!eligible && ahead) continue;
            // Track the full search horizon, including targets that move closer
            // when a new channel mask arrives. Each extended AW is sampled once.
            if (!seen || target > newest) {
                uint64_t shift = target-newest;
                seen = shift >= 64 ? 0 : seen << shift;
                newest = target;
            }
            uint64_t age = newest-target;
            // Rotation or a busy owner can have scored a future
            // forecast without requesting it. A due opening may select it while
            // its edge is still ahead. Never replay a committed report.
            if (!openingDue && (age >= 64 || (seen & (uint64_t(1) << age)))) {
                if (eligible && (preferred == UINT32_MAX || native.slot(uint32_t(target)) == preferred)) break;
                continue;
            }
            if (age < 64) seen |= uint64_t(1) << age;
            Window next = {};
            next.nativeSlot = next.nativeChannel = UINT32_MAX;
            next.generation = fw;
            next.lock = lock;
            next.target = uint32_t(target);
            next.ahead = ahead;
            next.anchorGP2 = p.gp2;
            next.anchorAW = last.aw;
            next.anchorSequence = last.sequence;
            next.opening = rx + last.until + uint64_t(ahead)*last.presence*last.period*tu;
            next.closing = next.opening + uint64_t(last.period)*tu;
            next.election = current;
            if (!eligible) { series.add(next, Non44); continue; }
            series.sampleNative(next, p.series.nativePlan);
            const uint32_t blockers = blockersFor(next.target);
            if (preferred != UINT32_MAX && next.nativeSlot != preferred) {
                if (blockers) series.ineligible(next, blockers);
                else series.add(next, Budget);
                continue;
            }
            if (blockers) series.ineligible(next, blockers);
            else if (busy || phase != Idle) series.add(next, Budget);
            else {
                planReplaced = false;
                plannedSearchMask = searchMask;
                deferred = false;
                w = next;
                audit = {};
                audit.stride = series.beaconStride;
                audit.intervalTU = series.beaconIntervalTU;
                if (havePrevious && uint32_t(w.opening-previous.gp2) < 2000000)
                    audit.add(previous, uint32_t(w.opening), uint32_t(w.closing));
                setPhase(Planned);
            }
            break;
        }
    }
    // Within this lock a relative GP2 is unique (forecast horizon < 2^31 us).
    bool clock(uint32_t raw, uint64_t &extended) const {
        const uint32_t delta = raw-uint32_t(rx);
        if (delta > 2000000) return false;
        extended = rx + delta;
        return true;
    }
    void beacon(const uint8_t *f, size_t n, unsigned channel, const uint8_t *ap, uint32_t gp2, bool phaseA) {
        if (!ap || n < 36 || channel != awdl_link::channel() || f[0] != 0x80 || (f[1] & 0x4f) ||
            (f[22] & 15) || memcmp(f+10, ap, 6) || memcmp(f+16, ap, 6)) return;
        Beacon b = {awdl_prediction::u32(f+24) | (uint64_t(awdl_prediction::u32(f+28)) << 32), gp2,
                    uint16_t(awdl_prediction::u16(f+22) >> 4), awdl_prediction::u16(f+32)};
        if (phaseA) {
            if (series.beaconIntervalTU != b.intervalTU) {
                series.beaconIntervalTU = b.intervalTU;
                series.beaconStride = 0;
                learner = {};
            }
            if (previousPhaseA && b.adjacentTo(previous))
                series.beaconStride = learner.add(b.strideFrom(previous));
        }
        previousPhaseA = phaseA;
        if (phase != Idle) audit.add(b, uint32_t(w.opening), uint32_t(w.closing));
        previous = b;
        havePrevious = true;
    }
    void notification(bool start, uint64_t stamp, unsigned readUs) {
        if (readUs > w.maxReadUs) w.maxReadUs = readUs;
        if (start && phase == Requested && stamp >= w.request) {
            if (w.nativeSlot < awdl_prediction::NativePlan::capacity) {
                awdl_prediction::increment(series.startsBySlot[w.nativeSlot]);
                nextSlot = w.nativeSlot + 1;
                rotate = true;
            }
            w.start = stamp;
            w.startBound = uint32_t(stamp-w.request);
            w.lead = int64_t(w.opening)-int64_t(stamp);
            setPhase(Listening);
        } else if (!start && phase == Listening && stamp >= w.start) {
            audit.inspect(w);
            w.completeAtEnd = w.complete;
            w.end = stamp;
            // Successful natural END of an uninterrupted 100 TU session.
            // ADD cannot take effect before the pre-command device clock read.
            const auto expectedEnd = w.request+protectedUs;
            w.expiry = stamp < expectedEnd ? stamp : expectedEnd;
            w.trail = int64_t(w.expiry)-int64_t(w.closing);
            if (stamp < expectedEnd) { finish(ShortGrant); return; }
            w.endBound = uint32_t(stamp-w.expiry);
            w.uninterrupted = 1;
            if (w.lead < guard) finish(LateStart);
            else if (w.trail < guard) finish(ShortGrant);
            else setPhase(Accounting);
        } else finish(ClockUnknown);
    }
    void closeAccounting(bool timeout) {
        if (phase != Accounting) return;
        audit.inspect(w);
        if (!w.complete && sessionProves()) {
            w.complete = 1;
            awdl_prediction::increment(sessionProven);
        } else if (!w.complete && AWDL_PART_SESSION_PROOF && proofRequest && proofRequest == w.request &&
                   !proofCounted && proofRefusal() != ProofStands) {
            proofCounted = true;
            awdl_prediction::increment(proofRefused[proofRefusal()]);
        }
        if (w.complete) {
            privatePair.build(w.target, uint32_t(w.opening), uint32_t(w.closing), w.beacons, root);
            awdl_prediction::increment(series.pairs);
            finish(Covered);
        } else if (timeout) finish(BeaconIncomplete);
    }
};
}
