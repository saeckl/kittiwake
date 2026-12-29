// SPDX-License-Identifier: GPL-2.0
// The state of one coverage arm: the sessions that hold the radio on channel 44, and a
// bound on the airtime we spend in reply to peers.
// Holds Coverage, the session of the current request with its edges and the place of a
// frame relative to the sessions; Reactive, a ring of charged control airtime that closes
// admission at 30 ms; the ADDBA dialog with its decline and response frames; Declines;
// the advertised slot sequence; the station's beacons; and State, which gathers these
// with the command timing and the channel switch. Used by the driver class in ItlIwx.hpp.
#pragma once
#include "AwdlCommandTiming.hpp"
#include "AwdlRelock.hpp"
#include "AwdlMif.hpp"
#include "AwdlShadow.hpp"
#include "AwdlWindowReject.hpp"
#include "AwdlTxOwner.hpp"
#include "AwdlChannelSwitch.hpp"

namespace awdl_session {
constexpr unsigned durationTU = AWDL_SESSION_DURATION_TU;
static_assert(durationTU == 256 || durationTU == 512 || durationTU == 1024, "reviewed discovery duration");
constexpr unsigned durationUs = durationTU*1024, second = 1000000;
enum Edge { Start, End, Retire };
struct Coverage {
    struct Transition { uint64_t gp2, edge, cause; } history[64]{};
    uint64_t written = 0, request = 0, start = 0, lastEnd = 0;
    uint64_t firstRequest = 0, seconds = 0;
    uint32_t secondsUs[128]{};
    uint32_t gapMin = 0, gapMax = 0, gaps[6]{};
    bool pending = false, up = false, probe = false;
    uint64_t probeEnd = 0;
    // The length of the session of the current request.
    uint32_t sessionUs = durationUs;
    // A start taken later than the session is long moves the session by its delay: the
    // device ends a session one length after its start.
    uint32_t startShiftUs = 0;
    uint64_t expiry() const { return request+startShiftUs+sessionUs; }
    // No window of ours for sending reaches the last milliseconds of a session. Frames whose
    // window ended with the session were the ones the device still held when their
    // completion was due: 324 of 367 held frames of one measured arm, nearly all of them
    // dispatched less than 10 ms before the session ended.
    static constexpr unsigned txEndGuardUs = 6*1024;
    uint64_t txExpiry() const { return expiry()-txEndGuardUs; }
    bool canRequest(uint64_t now) const {
        return !pending && !up && (!request || now >= expiry());
    }
    // The session directly before the current request, if it was up and ended by itself.
    // A retired session has no successor in this sense.
    uint64_t previousRequest = 0, currentEnd = 0, previousEnd = 0;
    void begin(uint64_t now, uint32_t us = durationUs) {
        if (!firstRequest) firstRequest = now;
        sessionUs = us;
        startShiftUs = 0;
        previousRequest = currentEnd ? request : 0;
        previousEnd = currentEnd;
        currentEnd = 0;
        request = now;
        pending = true;
    }
    bool live(uint64_t now) const { return up && now >= start && now < expiry(); }
    // The device ends a session one duration after its start, which is later than one
    // duration after the request, and the next session starts some hundred microseconds
    // after that end. A frame on the air in this stretch belongs to the session that was
    // accepted: at or after its nominal end, no more than tailLimitUs later, and before the
    // start of a session that followed.
    static constexpr unsigned tailLimitUs = 2048;
    bool tail(uint64_t air) const {
        if (currentEnd && air >= currentEnd) return air-currentEnd <= tailLimitUs;
        return previousEnd && air >= previousEnd && air-previousEnd <= tailLimitUs && (!up || air < start);
    }
    // Where a frame was on the air relative to the sessions that opened, for diagnosis only.
    // The spans of the last two opened sessions are kept whatever closed them, so that this
    // answer does not depend on the receive state. The first that applies:
    //   inside the last opened session, which is still up;
    //   inside it at or after the moment it was closed before its nominal end;
    //   inside it, and it is no longer up (a frame released after its session);
    //   at or after its nominal end, by how long;
    //   inside the session opened before it;
    //   between the two, by how long after the earlier nominal end;
    //   before the start of the only session that has opened;
    //   unknown: no session has opened, or the frame is older than the session before.
    enum Late { LateInSession, LateInEndedSession, LateInSessionBefore, LateEndLt4ms, LateEndLt8ms,
                LateEndLt16ms, LateEndLt64ms, LateEndLater, LateAfterEarlyEnd, LateBeforeStart,
                LateUnknown, LateBins };
    uint64_t openedEnd = 0, openedStartBefore = 0, openedEndBefore = 0, closedEarly = 0;
    static unsigned lateAfter(uint64_t us) {
        return us < 4000 ? LateEndLt4ms : us < 8000 ? LateEndLt8ms : us < 16000 ? LateEndLt16ms :
               us < 64000 ? LateEndLt64ms : LateEndLater;
    }
    unsigned late(uint64_t air) const {
        if (!openedEnd) return LateUnknown;
        if (air >= openedEnd) return lateAfter(air-openedEnd);
        if (air >= start) return up ? LateInSession : closedEarly && air >= closedEarly ? LateAfterEarlyEnd : LateInEndedSession;
        if (!openedEndBefore) return LateBeforeStart;
        if (air >= openedEndBefore) return lateAfter(air-openedEndBefore);
        return air >= openedStartBefore ? LateInSessionBefore : LateUnknown;
    }
    // A frame taken in such a tail is handed on while its session is the current request or
    // the one directly before it, and no later after that session's nominal end than a
    // frame of the session before may wait.
    static constexpr unsigned tailHandoffUs = 200000;
    bool tailHandoff(uint64_t session, uint64_t now) const {
        const uint64_t end = !session ? 0 : session == request ? (currentEnd ? currentEnd : previousEnd) :
            session == previousRequest ? previousEnd : 0;
        return end && now >= end && now-end <= tailHandoffUs;
    }
    bool timedOut(uint64_t now) const {
        return (pending && now >= request+50000) || (up && now >= expiry()+50000);
    }
    // With a start limit the start is taken up to that limit after the request, otherwise
    // only before the session would have ended.
    bool opened(uint64_t now, uint32_t startLimitUs = 0) {
        if (!pending || up || now < request || now >= (startLimitUs ? request+startLimitUs : expiry())) return false;
        if (now >= expiry()) startShiftUs = uint32_t(now-request);
        pending = false;
        up = true;
        openedStartBefore = openedEnd ? start : 0;
        start = now;
        currentEnd = expiry();
        openedEndBefore = openedEnd;
        openedEnd = currentEnd;
        closedEarly = 0;
        recordStart(now);
        return true;
    }
    void recordStart(uint64_t now) {
        if (lastEnd) {
            const uint32_t gap = uint32_t(now-lastEnd);
            if (written == 2 || gap < gapMin) gapMin = gap;
            if (gap > gapMax) gapMax = gap;
            ++gaps[gap == 0 ? 0 : gap <= 1024 ? 1 : gap <= 4096 ? 2 :
                   gap <= 16384 ? 3 : gap <= 65536 ? 4 : 5];
        }
        history[written++%64] = {now,Start,0};
    }
    void close(uint64_t now, Edge edge, unsigned cause) {
        if (up || probe) {
            history[written++%64] = {now,edge,cause};
            lastEnd = now;
        }
        if (up && now < expiry()) closedEarly = now;
        // A session that was retired, or that ended under a pause, has no tail and no successor.
        if (edge != End || cause) previousRequest = currentEnd = previousEnd = 0;
        pending = up = probe = false;
    }
    bool measured(uint64_t stamp) const {
        if (probe && stamp >= start && stamp < probeEnd) return true;
        if (live(stamp)) return true;
        // The RX descriptor carries air-rise GP2; a queued MPDU can precede END.
        uint64_t end = 0;
        for (unsigned i=0; i<64 && i<written; ++i) {
            const auto &e = history[(written-1-i)%64];
            if (e.edge != Start) end = e.gp2;
            else if (stamp >= e.gp2) return end && stamp < end;
        }
        return false;
    }
    void sample(uint64_t now) {
        if (!firstRequest || now < firstRequest) return;
        const auto full = (now-firstRequest)/second;
        if (full > seconds+128) seconds = full-128;
        while (seconds < full) {
            secondsUs[seconds%128] = coveredUs(firstRequest+(seconds+1)*second);
            ++seconds;
        }
    }
    uint32_t coveredUs(uint64_t now) const {
        const uint64_t from = now > second ? now-second : 0;
        uint64_t end = now, sum = 0;
        bool ended = false;
        for (unsigned i=0; i<64 && i<written; ++i) {
            const auto &e = history[(written-1-i)%64];
            if (e.gp2 > now) { ended = e.edge != Start; continue; }
            if (e.edge != Start) { end = e.gp2; ended = true; }
            else if (end > from) {
                // Never count past D on a missing END.
                const auto limit = probe ? probeEnd : expiry();
                const auto stop = ended || end < limit ? end : limit;
                if (stop > from) sum += stop-(e.gp2 > from ? e.gp2 : from);
            }
            if (e.gp2 <= from) break;
        }
        return uint32_t(sum);
    }
};
// One entry per charged MPDU. The smallest charge is a 44 us ACK, so the
// crossing event and one v7 airtime adjustment per response also fit.
struct Reactive {
    struct Entry { uint64_t stamp; unsigned us, ack; } ring[1368]{};
    static constexpr unsigned capacity = sizeof(ring)/sizeof(ring[0]);
    unsigned head = 0, count = 0, us = 0, peak = 0, acks = 0;
    // Measured ACK and retry airtime closes admission at three percent.
    static constexpr unsigned limitUs = 30000;
    uint64_t overruns = 0;
    unsigned overrunUs = 0;
    // A reply holds shared headroom until its exact v7 result.
    unsigned replyHeld = 0;
    bool allowsReply(uint64_t now, unsigned worst) {
        expire(now);
        return !replyHeld && count+1 < capacity && us <= limitUs && worst <= limitUs-us;
    }
    void expire(uint64_t now) {
        while (count && now-ring[head].stamp >= second) {
            us -= ring[head].us;
            acks -= ring[head].ack;
            head = (head+1)%capacity;
            --count;
        }
    }
    // Record irrevocable 802.11 control airtime. The bound is checked before dispatch.
    bool debit(uint64_t now, unsigned cost, bool ack = false) {
        expire(now);
        if (count < capacity) {
            ring[(head+count++)%capacity] = {now,cost,ack};
        } else {
            // Expire irrevocable charges in the last slot at their later timestamp.
            auto &newest = ring[(head+count-1)%capacity];
            newest.stamp = now;
            newest.us += cost;
            newest.ack += ack;
        }
        us += cost;
        acks += ack;
        if (us > peak) peak = us;
        if (us > limitUs) {
            ++overruns;
            overrunUs = us-limitUs;
        }
        return true;
    }
};
struct Station {
    uint64_t since = 0, tx = 0, rx = 0, failed = 0;
    bool queued(uint64_t now, bool waiting) {
        if (!waiting) since = 0;
        else if (!since) since = now;
        return waiting && now-since >= 2*second;
    }
    void success(uint64_t now, unsigned frames, bool covered) {
        since = now;
        if (covered) tx += frames;
    }
};
struct Dialog {
    uint8_t peer[6]{}, token = 0, params[2]{};
    uint64_t received = 0;
    // Preserve the little-endian ADDBA negotiation parameters.
    unsigned ssn = 0, timeout = 0;
    bool considered = false;
    bool structural = false; // The worker proved capacity, capability or lifetime refusal.
    unsigned parameter() const { return params[0] | (unsigned(params[1])<<8); }
    unsigned tid() const { return (parameter()>>2)&15; }
    unsigned window() const {
        const unsigned requested = parameter()>>6;
        return !requested || requested > 64 ? 64 : requested;
    }
};
struct Declines {
    // Fail closed on table exhaustion. No live key may be evicted by another peer.
    struct Key { uint8_t peer[6], token; uint64_t sent; bool accepted; } keys[32]{};
    Dialog waiting{};
    unsigned requests = 0, responses = 0, skips = 0, completed = 0;
    unsigned superseded = 0; // A stale or repeated pending request replaced by a new one.
    // Why a request got no response. Every skip is counted under exactly one cause: the
    // first group at reception, the second when the response was due, the last when a
    // pending request was dropped with its window or arm.
    enum Refusal { CoverageDown, PeerUnheard, PeerOff44, LocalOff44, PeerWindow, Paused, SlotTaken,
                   Malformed, OwnAddress, RepeatedToken,
                   ReplyRepeatedToken, ReplyCoverage, ReplyLifetime, ReplyWindow, ReplyWindowShort,
                   ReplyCapacity, ReplyBudget, ReplyReserve, ReplyDoorbell,
                   Dropped,
                   // At reception again: the family has AWDL off, the receive windows are
                   // retired, or the requester's own clock is not measured.
                   FamilyOff, WindowsRetired, PeerTimeline, Refusals };
    uint64_t refusals[Refusals]{};
    void skip(Refusal why) { ++skips; ++refusals[why]; }
    Key *available(const Dialog &d, uint64_t now) {
        Key *free = nullptr;
        for (auto &key : keys) {
            if (!key.sent || (now >= key.sent && now-key.sent >= second)) free = &key;
            else if (key.token == d.token && !memcmp(key.peer,d.peer,6))
                // A lost successful response may be retried immediately under the TX fence.
                return key.accepted ? &key : nullptr;
        }
        return free;
    }
    void discard() { if (waiting.received) skip(Dropped); waiting = {}; }
};
// An ADDBA response must start within 10 ms of its request.
constexpr uint64_t replyLifetimeUs = 10000;
inline bool timely(uint64_t received, uint64_t now, bool served) {
    return served && now >= received && now-received <= replyLifetimeUs;
}
inline bool parseDialog(const uint8_t *f, unsigned len, bool pad, Dialog &d) {
    const uint8_t bssid[] = {0,0x25,0,0xff,0x94,0x73}, zero[6]{};
    if (len < 24) return false;
    const unsigned body = 24 + ((f[1]&0x80) ? 4 : 0) + (pad ? 2 : 0);
    if (len < body+9 || f[0] != 0xd0 || (f[1]&0x47) || (f[22]&15) ||
        (f[10]&1) || !memcmp(f+10,zero,6) || memcmp(f+16,bssid,6) ||
        f[body] != 3 || f[body+1] != 0) return false;
    memcpy(d.peer,f+10,6);
    d.token = f[body+2];
    memcpy(d.params,f+body+3,2);
    d.timeout = f[body+5] | (unsigned(f[body+6])<<8);
    d.ssn = (f[body+7]>>4) | (unsigned(f[body+8])<<4);
    return true;
}
inline void decline(const Dialog &d, const uint8_t *vif, unsigned sequence, awdl_tx::Mpdu &m) {
    const uint8_t bssid[] = {0,0x25,0,0xff,0x94,0x73};
    m.size = 33;
    memset(m.bytes,0,m.size);
    m.bytes[0] = 0xd0;
    memcpy(m.bytes+4,d.peer,6);
    memcpy(m.bytes+10,vif,6);
    memcpy(m.bytes+16,bssid,6);
    m.bytes[22] = uint8_t(sequence<<4);
    m.bytes[23] = uint8_t(sequence>>4);
    m.bytes[24] = 3;
    m.bytes[25] = 1;
    m.bytes[26] = d.token;
    m.bytes[27] = 37;
    memcpy(m.bytes+29,d.params,2);
}
// Negotiate immediate BA without A-MSDU. Keep the decline wire image.
// Keep the advertised bit clear. RX accepts split A-MSDUs in either case.
// With `amsdu` the answer keeps the A-MSDU bit the dialog states.
inline void baResponse(const Dialog &d, const uint8_t *vif, unsigned sequence,
                       bool allocated, awdl_tx::Mpdu &m, bool amsdu = false) {
    decline(d,vif,sequence,m);
    if (!allocated) return;
    m.bytes[27] = 0;
    const unsigned parameter = (d.window()<<6) | (d.tid()<<2) | 2 | (amsdu ? d.parameter()&1 : 0);
    m.bytes[29] = uint8_t(parameter);
    m.bytes[30] = uint8_t(parameter>>8);
    m.bytes[31] = uint8_t(d.timeout);
    m.bytes[32] = uint8_t(d.timeout>>8);
}
inline unsigned controlCost(const uint8_t *f, unsigned n, bool aggregate) {
    if (n < 10 || (f[0]&3)) return 0;
    const unsigned type = f[0]&12;
    if (type == 4) {
        // BAR solicits a BA. Budget the longer basic bitmap unless compressed.
        if (f[0] == 0x84 && n >= 20)
            return awdl_tx::ofdm6((f[16]&4) ? 28 : 148,0).us;
        return f[0] == 0xb4 ? 44 : 0; // CTS to RTS
    }
    if (n < 24 || (type != 0 && type != 8) || f[0] == 0xe0) return 0;
    if (type == 8 && (f[0]&0x80)) {
        const unsigned qos = 24+((f[1]&3)==3 ? 6 : 0);
        if (n < qos+2) return 0;
        const unsigned policy = (f[qos]>>5)&3;
        if (aggregate) return awdl_tx::ofdm6(28,0).us; // conservative per MPDU
        if (policy) return 0;
    }
    return 44;
}
struct Advertised {
    uint64_t opening = 0;
    uint16_t aw = 0, mask = 0;
    awdl_tx::Mode role = awdl_tx::Mode::Idle;
    // Locate a GP2 sample in the advertised 16-slot 802.11 AWDL sequence.
    unsigned slotAt(uint64_t stamp) const {
        return (aw/4+(stamp-opening)/awdl_tx::LocalTimeline::eawUs)%16;
    }
    // A reactive reply uses unretired SET 129 slots, narrowed to the confirmed mask on a bridge.
    uint16_t replySlots(bool bridge, uint16_t removed) const {
        return bridge ? mask : uint16_t(~removed);
    }
    bool serves(uint64_t stamp, uint64_t &end) const {
        if (!opening || stamp < opening) return false;
        const auto span = awdl_tx::LocalTimeline::eawUs;
        const uint64_t elapsed = stamp-opening;
        end = stamp + span-elapsed%span;
        return mask & (1u << slotAt(stamp));
    }
};
// The phase-A learner is silent during chained grants. Qualify
// the station's filtered beacons independently of peer locks and session edges.
struct StationBeacons {
    awdl_shadow::Beacon previous{}, latest{};
    awdl_shadow::StrideLearner learner{};
    unsigned stride = 0;
    void observe(const awdl_shadow::Beacon &b) {
        if (b.intervalTU != latest.intervalTU || b.tsf < latest.tsf) {
            *this = {};
        } else if (latest.intervalTU && b.adjacentTo(latest)) {
            stride = learner.add(b.strideFrom(latest));
        }
        previous = latest;
        latest = b;
    }
    void witness(awdl_shadow::BeaconAudit &audit, uint32_t open, uint32_t close) const {
        audit.stride = stride;
        audit.intervalTU = latest.intervalTU;
        if (previous.intervalTU) audit.add(previous,open,close);
        if (latest.intervalTU) audit.add(latest,open,close);
    }
    // Both report bootstrapping and paused probes share AP evidence.
    void feed(awdl_shadow::Planner &shadow) const {
        shadow.series.beaconStride = stride;
        shadow.series.beaconIntervalTU = latest.intervalTU;
        if (shadow.phase != awdl_shadow::Idle)
            witness(shadow.audit,uint32_t(shadow.w.opening),uint32_t(shadow.w.closing));
    }
};

struct State {
    // Kept across arms and across a closed receive path, so that a failure is remembered.
    awdl_switch::State channelSwitch;
    CommandTiming timing;
    uint64_t txStartedNs = 0;
    unsigned txStep = 0;
    // Absolute uptime on Tahoe x86_64. Zero denotes no queued edge.
    uint64_t tickDueNs = 0, lastTickNs = 0, publishedNs = 0;
    // Sample the first bootstrap blocker once per timer delivery.
    unsigned bootstrapReason = Preparing;
    // Window order relative to the current air lock, per arm.
    uint32_t followLockRelation[3]{};
    // The first failed term of each window the follow lock refused.
    uint32_t followLockTerms[11]{};
    uint32_t bootstrapCounts[BootstrapReasons]{};
    unsigned timerErrors = 0;
    bool inTick = false;
    uint8_t announced[64]{}; // Indexed by the same mode-log ordinal.
    awdl_tx::ModeCause causes[64]{};
    struct { uint32_t confirmed, withdraw, reportReason, follows; } follower{};
    unsigned startReadUs = 0;
    uint32_t deferred = 0, gapStraddles = 0, earlyEnds = 0;
    StationBeacons beacons;
    // Retain the initiating origin across coalesced requests and close retries.
    awdl_tx::ScanSource pauseSource = awdl_tx::ScanSource::None;
    awdl_tx::ScanSource scanSource = awdl_tx::ScanSource::None;
    // Root and follower counters remain attributable across role changes.
    uint32_t rejects[unsigned(WindowReject::Count)][2]{};
    awdl_shadow::GuardFailure lastGuard = awdl_shadow::GuardFailure::None;
    // Count one first refusal per predicted EAW until the first private attempt.
    uint64_t presenceRejects = 0; // All follower refusal classes since completion or pulse.
    static_assert(unsigned(WindowReject::Count) < 64,"presence rejection mask");
    uint32_t firstReject[unsigned(WindowReject::Count)]{};
    uint64_t openingRevision = 0;
    uint16_t openingAw = 0;
    bool firstPending = false;
    void trackOpening(uint64_t revision, uint16_t aw) {
        if (revision != openingRevision || aw != openingAw) {
            openingRevision = revision;
            openingAw = aw;
            firstPending = revision != 0;
        }
    }
    bool reject(awdl_tx::Mode role, WindowReject why) {
        if (role == awdl_tx::Mode::Follower) presenceRejects |= uint64_t(1)<<unsigned(why);
        if (firstPending && role == awdl_tx::Mode::Follower) {
            awdl_prediction::increment(firstReject[unsigned(why)]);
            firstPending = false;
        }
        awdl_prediction::increment(rejects[unsigned(why)][role == awdl_tx::Mode::Follower]);
        return false;
    }
    Coverage coverage;
    Reactive budget;
    Station station;
    Declines declines;
    Advertised advertised;
    uint64_t kinds[unsigned(awdl_mif::Unicast::Count)]{}, outside = 0, down = 0;
    uint64_t frames = 0, bytes = 0, retries = 0;
    bool reply = false;
};
}
