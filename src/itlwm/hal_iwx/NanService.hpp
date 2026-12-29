// SPDX-License-Identifier: GPL-2.0
// The data service on the borrowed primary X: two single-link data stations, the second
// one (station 9) on X, and one serialized TX owner. Holds the clock anchor taken from the
// timing fit, Offer (the reading of a peer's two slot encodings), Plan (the X bitmap with
// its guards and the schedule commands), SessionTurnover, StationChecks, and Service, the
// state of a run on X with its Record for the reader. Used by ItlIwxNanService.inc,
// ItlIwxBz.inc, ItlIwxNanTiming.inc, ItlIwxRxBa.inc, ItlIwxArm.inc, ItlIwxAwdlSession.inc,
// NanPlan.hpp and NanReturn.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "NanStationProbe.hpp"
#include "NanTiming.hpp"

namespace nan_service {
using namespace nan_timing;
using nan_probe::Reason;
constexpr unsigned station = 9, eaw = 4*slot, minimum = 4096;
constexpr uint64_t fresh = 600000, lifetime = 3*period+8192;
// The decision history is bounded independently of the MPDU ring.
constexpr unsigned events = 2048;
constexpr unsigned episodes = 64, samples = 4096;
inline int distance(uint32_t a, uint32_t b, unsigned mod) {
    return int((a-b+mod/2)%mod)-int(mod/2);
}
struct Anchor {
    uint32_t gp2, opening, phase, guard;
    uint64_t tsf, expiry, generation, timeline, votes;
    uint64_t at(uint32_t stamp) const { return tsf+uint32_t(stamp-gp2); }
};
// A fit modulo 16 TU cannot detect a whole-slot slip. Check all its
// actual votes against the most recent full 512 TU index as well.
// Only the local plan may request four tight votes.
inline Reason anchor(const Report &r, unsigned role, uint64_t now, Anchor &a, unsigned need=8) {
    if (role != Root && role != Follower) return nan_probe::Clock;
    const auto &s = r.role[role];
    const auto &rxClock = s.rxClock;
    if (rxClock.periods < (need==4 && rxClock.spreadUs<=512 ? 4u : 8u) || !s.windows) return nan_probe::NoAnchor;
    const auto &last = s.ends[(s.windows-1)%depth];
    if (last.ordinal != r.notes || (last.flags&complete) != complete) return nan_probe::Clock;
    if (rxClock.spreadUs > 1024 || rxClock.ppm < -20 || rxClock.ppm > 20) return nan_probe::Drift;
    unsigned votes = 0;
    for (unsigned i=0; i<s.windows && i<depth && votes<rxClock.periods; ++i) {
        const auto &w = s.ends[(s.windows-1-i)%depth];
        if (!(w.flags&Pair)) continue;
        if (!votes) {
            if (now < w.hostUs || now >= w.hostUs+lifetime) return nan_probe::NoAnchor;
            const auto phase = (uint32_t(w.tsfPhase)+distance(uint32_t(rxClock.medianUs),uint32_t(w.tsfPhase),slot))%period;
            // Two observed widths plus two countdown quantizations, cross-band
            // residual and drift through expiry. Round up to whole TU.
            unsigned guard = unsigned(2*rxClock.spreadUs+2*1024+64+32+1023)/1024*1024;
            a = {uint32_t(w.rxGp2),uint32_t(last.opening),phase,guard<minimum?minimum:guard,
                 w.rxTsf,w.hostUs+lifetime,last.generation,last.timeline,rxClock.periods};
        }
        const int residual = distance(uint32_t(w.tsfPhase),a.phase,period);
        if (residual < -1024 || residual > 1024) return nan_probe::Drift;
        ++votes;
    }
    return votes == rxClock.periods ? nan_probe::Keep : nan_probe::NoAnchor;
}

// Pair the two 16-entry wire encodings.
// Zero primaries mark a reduced plan. An isolated social slot is
// insufficient evidence of a change to another joined primary.
struct Offer {
    unsigned mask = 0, legacy = 0, own = 0;
    bool full = false;
    void read(unsigned ch, const uint8_t *modern, const uint8_t *old, unsigned installed) {
        full = true;
        bool moved = false;
        for (unsigned i=0; i<16; ++i) {
            const auto *entry = modern+2*i;
            if (!entry[0]) full = false;
            if (entry[0]==awdl_link::channel()) own |= 1u<<i;
            if (entry[1]!=128) continue;
            if (entry[0]!=ch) {
                if (i && i<8 && entry[0] && entry[0]!=awdl_link::channel() && entry[0]==entry[16] && entry[17]==128)
                    moved = true;
                continue;
            }
            const unsigned code = old[2*i] | unsigned(old[2*i+1])<<8;
            if (!code || code==0x2e1d || (legacy && code!=legacy)) {
                mask = legacy = 0;
                return;
            }
            legacy = code;
            mask |= 1u<<i;
        }
        if (moved && !(mask & (mask>>8))) mask = legacy = 0;
        else if (!full && !mask) legacy = installed;
    }
};

struct Plan {
    unsigned primary = 0, legacy = 0, mask = 0, bitmap = 0;
    // The same bitmap repeats in both
    // halves. Intersect the actual edges first, then inset ONCE.
    static unsigned paired(unsigned mask) { return mask & (mask>>8) & 255; }
    // [start, start+slot) may straddle
    // two EAWs. Count both even after intersecting a surviving map.
    static unsigned touched(unsigned start) {
        const unsigned first = start/eaw;
        const unsigned last = ((start+slot-1)%period)/eaw;
        return (0x101u<<first) | (0x101u<<last);
    }
    static bool tailFits(uint64_t end, uint64_t fenceEnd, unsigned retryAir) {
        return end >= fenceEnd+1000+retryAir;
    }
    static Plan select(unsigned ch, unsigned word, unsigned common, unsigned phase,
                       uint32_t ours, uint32_t theirs, unsigned guard) {
        Plan p{ch,word};
        if (!nan_probe::primary(ch) || !word || guard < minimum || guard > eaw/2) return {};
        const int skew = distance(theirs,ours,cycle);
        // A whole-EAW slip is not an alignment. With at most half an
        // EAW of skew plus half an EAW of guard, only the immediate
        // neighbours of the starting EAW can be needed.
        if (skew < -int(eaw/2) || skew > int(eaw/2)) return p;
        const unsigned neighbours = paired(common);
        const unsigned offered = paired(common);
        const unsigned before = guard+(skew>0 ? skew : 0);
        const unsigned after = guard+(skew<0 ? -skew : 0);
        for (unsigned i=0; i<32; ++i) {
            const unsigned start = (i*slot-phase)%period;
            const unsigned index = start/eaw, pos = start%eaw;
            if (!(offered & (1u<<index))) continue;
            // Expand by both clocks' outer margins. An internal seam
            // needs no guard if the neighbour is paired in both halves.
            if (pos<before && !(neighbours & (1u<<((index+7)%8)))) continue;
            if (pos+slot+after>eaw && !(neighbours & (1u<<((index+1)%8)))) continue;
            p.bitmap |= 1u<<i;
            p.mask |= touched(start);
        }
        return p;
    }
    static Plan guarded(unsigned ch, unsigned word, unsigned common, const Anchor &a,
                        uint32_t peerOpening) {
        const auto instant = unsigned(a.at(a.opening)%period);
        auto p = select(ch,word,common,instant,a.opening,peerOpening,a.guard);
        if (p.bitmap && instant!=a.phase)
            p.intersect(select(ch,word,common,a.phase,a.opening,peerOpening,a.guard).bitmap,a.phase);
        return p;
    }
    // After a withdrawal prefer the
    // surviving pairs. Do not chase additions during a valid lease.
    // The mask must describe exactly the bits still programmed.
    void intersect(unsigned bits, unsigned phase) {
        bitmap &= bits;
        mask = 0;
        for (unsigned i=0; i<32; ++i) if (bitmap & (1u<<i))
            mask |= touched((i*slot-phase)%period);
    }
    bool covers(const Plan &old) const {
        return primary == old.primary && legacy == old.legacy && old.bitmap &&
            !(old.bitmap & ~bitmap) && !(old.mask & ~mask);
    }
    unsigned remaining(uint64_t tsf) const {
        const unsigned i = (tsf%period)/slot;
        if (!(bitmap & (1u<<i))) return 0;
        unsigned left = slot-tsf%slot;
        for (unsigned j=1; j<32 && (bitmap & (1u<<((i+j)%32))); ++j) left+=slot;
        return left;
    }
    // Bound a complementary 44 reservation and the next worker wake
    // by the first programmed X bit, including across bitmap wrap.
    unsigned untilX(uint64_t tsf) const {
        if (!bitmap) return UINT32_MAX;
        const unsigned i = (tsf%period)/slot;
        for (unsigned j=0; j<32; ++j)
            if (bitmap & (1u<<((i+j)%32))) return j ? j*slot-tsf%slot : 0;
        return UINT32_MAX;
    }
    // The follower projects TLV 18 after
    // intersecting the root. Mirror its final 44 entries before X proof.
    static void baseline(const uint8_t *modern, uint8_t *old) {
        for (unsigned i=0; i<16; ++i) {
            if (modern[2*i]==awdl_link::channel()) kgp_bz::store16(old+2*i,awdl_link::legacyWord(awdl_link::channel()));
            else if (!modern[2*i]) kgp_bz::store16(old+2*i,0);
        }
    }
    // One writer for both final 44 encodings.
    static void write44(unsigned pairs, uint8_t *modern, uint8_t *old) {
        for (unsigned i=0; i<16; ++i) {
            const bool on = pairs & (1u<<(i%8));
            kgp_bz::store16(modern+2*i,on ? 0x802c : 0);
            kgp_bz::store16(old+2*i,on ? 0x2e1d : 0);
        }
    }
    void advertise(uint8_t *modern, uint8_t *old) const {
        if (!bitmap) return;
        if (mask) write44(255,modern,old);
        for (unsigned i=0; i<16; ++i) if (mask & (1u<<i)) {
            kgp_bz::store16(modern+2*i,0x8000|primary);
            kgp_bz::store16(old+2*i,legacy);
        }
    }
    void schedule(uint8_t *out, uint32_t map=UINT32_MAX) const {
        kgp_bz::nanSchedule(out);
        kgp_bz::store32(out,map & ~bitmap);
        kgp_bz::store32(out+12,bitmap);
        kgp_bz::nanChannelEntry(out+16,primary);
        out[22] = nan_probe::link;
        // Availability TLV: two 16-byte entries with distinct time maps.
        auto *attr = out+38;
        kgp_bz::store16(out+36,kgp_bz::NanAttributeBytes+16);
        kgp_bz::store16(attr+1,kgp_bz::NanAttributeBytes+16-3);
        kgp_bz::store32(attr+13,map & ~bitmap);
        kgp_bz::copy(attr+22,attr+6,16);
        kgp_bz::store32(attr+29,bitmap);
        attr[34] = kgp_bz::nanOperatingClass(primary);
        kgp_bz::store16(attr+35,kgp_bz::nanChannelBit(primary));
    }
    void peerSchedule(uint8_t *out) const {
        kgp_bz::nanPeerSchedule(out);
        kgp_bz::store32(out+8+12*kgp_bz::NanContext,~bitmap);
        kgp_bz::store32(out+8,bitmap);
        kgp_bz::nanChannelEntry(out+12,primary);
        out[18] = nan_probe::link;
        out[19] = 0;
    }
};
enum Operation { AddLink, ActivateLink, LocalMap, Management, PeerMap, DataStation, Rates, Queue, Operations };
struct Totals { uint64_t given, ack, bytes, us; };
struct Episode {
    uint64_t id, role, channel, mask, bitmap, guard, phase, votes, queue,
             startGp2, startTsf, endGp2, endTsf, reason, valid, firstSync, syncSeq;
    Totals link[2];
};
// Do not use the MAC sequence as an identifier. A train shares a token
// and the transmitter can number MPDUs. Sample the unchanged QoS body,
// skipping mutable headers. Nothing from the packet is retained verbatim.
inline uint32_t fingerprint(const uint8_t *frame, unsigned bytes) {
    uint32_t value = 2166136261u ^ bytes;
    for (unsigned i=26; i<bytes; ++i) {
        if (i>=90 && i+64<bytes) i = bytes-64;
        value = (value^frame[i])*16777619u;
    }
    return value;
}
struct Sample { uint32_t gp2, digest, episodeLink; };
// Decision and traffic context survive an idle
// tail. Counters in events are low words of the cumulative handoffs/ACKs.
enum Kind : unsigned { SampleNote, Refusal, Begin, End, Aborted };
enum Detail : unsigned { None, NoX, FirstOffer, Unpaired, TrackConflict, Guard,
                         LostBits, Wider, StationTraffic = 8, Expired, Encoding, FewVotes };
struct Event {
    uint64_t hostUs, stationBytes;
    uint32_t episode, gp2, age, bitmap, given44, ack44, givenX, ackX;
    uint16_t offer, confirmed, common, mask;
    uint8_t kind, reason, detail, role, primary, slots44, reserved[2];
};
static_assert(sizeof(Event)==64,"X event ABI");
struct Traffic {
    uint64_t last = 0, bytes = 0, busyUntil = 0, large = 0;
    void sample(uint64_t us, uint64_t tx) {
        // A sustained station upload with no bulk AWDL handoff should
        // not cause repeated idle changes to the station PHY.
        if (last && us>last && us-last<=lifetime && tx>=bytes && tx-bytes>=65536)
            busyUntil = us+cycle;
        bytes = tx;
        last = us;
    }
    bool yieldStation(uint64_t us, bool queued) const {
        return !queued && us>=last && us<busyUntil && (!large || (us>=large && us-large>=cycle));
    }
};
// Count distinct 16 TU slots sampled
// by the TX worker. A waiting peer and a publication are separate facts.
struct Load {
    uint64_t visited, ready, waiting, filled, bytes44, bytesX;
};
struct Record {
    uint64_t version = 3, links = 0, attempts = 0, depth = 0, beacons = 0, departures = 0;
    uint64_t ended[nan_probe::Reasons]{}, refused[nan_probe::Reasons]{}, errors[2*Operations]{};
    uint64_t phone[Roles][17]{}, phase[Roles][16]{};
    Totals link[2]{};
    uint64_t count = 0, frames = 0;
    Episode history[episodes]{};
    Sample trace[samples]{};
    uint64_t eventCount = 0;
    Event trail[events]{};
    Load load{};
};
static_assert(sizeof(Record)==sizeof(Load)+sizeof(Event)*events+8*(6+2*nan_probe::Reasons+2*Operations+Roles*33+10+25*episodes+3*samples/2+1),"X record ABI");
// What the X worker met while it bound and unbound the X station.
struct BaOutcomes {
    uint64_t deferred = 0, waits = 0, confirmed = 0, undoLocal = 0;
};
/* A receive session's stations are never changed; the session is ended
 * and the peer asks for it again.
 *
 * While X stands, the link's peer reaches us through two stations, and its block-ack
 * sessions must name both. The device has a command that changes a session's stations; it
 * could widen a standing session when X begins and narrow it when X ends. Three times on
 * hardware the device answered that command with a number that was not the session's.
 * What the device then holds cannot be told, so the driver had to restart it, and the
 * peer vanished from the Finder for it.
 *
 * So that command is not sent. Before X opens, with the X station standing, every
 * session of the link's peer that lacks it is removed, and the peer is sent the deleting
 * frame; it asks again within milliseconds and the new session is made for both
 * stations. Before the X station goes, every session that names it is removed the same
 * way and comes back for the one station. A peer that does not ask again is served
 * without a session: slower, and no fault.
 *
 * Troubleshooting. A transfer that stalls for a moment where X begins or ends: read the
 * line "X session turnover". "not removed" before X opens means the device was busy and X
 * was taken down in order, to be tried again; before X ends it means X waited a tick.
 * "the removal FAILED" is the one case that still restarts the device: the X station
 * cannot be removed from under a session. Sessions ended and none coming back: read the
 * line "peer sending without a session", which counts the deleting frames. */
struct SessionTurnover {
    enum Edge { BeforeOpen, BeforeEnd, Edges };
    // The stations a session of the link's peer must name at this edge and after it.
    static constexpr bool namesXStation(Edge edge) { return edge == BeforeOpen; }
    struct Log {
        uint64_t ended[Edges]{}, notRemoved[Edges]{}, failed[Edges]{};
        uint64_t lastUs[Edges]{}, longestUs[Edges]{};
    } log;
    // How long the removals of one edge took, all sessions together.
    void took(Edge edge, uint64_t us) {
        log.lastUs[edge] = us;
        if (us > log.longestUs[edge]) log.longestUs[edge] = us;
    }
};
// The first failed condition owns a station decision.
// Keep live cancellations separate from the public refusal denominator.
struct StationChecks {
    enum Cause { Primary, Narrow, Links, NoBeacon, FutureBeacon, OldBeacon,
                 BlockHold, NoBulk, ReturnChannel, Run, Retry, Declared, Health,
                 Shadow, Concurrent, Inactive, Width, OfferEpoch, LiveEpoch, Upload, Count };
    struct Record {
        uint64_t refused[Count]{}, live[Count]{}, retried=0, ageUs=0;
    } log;
    uint64_t until=0, epoch=0, retry=0;
    Reason fail(Cause cause, bool running) {
        ++(running ? log.live : log.refused)[cause];
        return nan_probe::Station;
    }
    void missed(uint64_t us, uint64_t beacon, uint64_t station) {
        log.ageUs=us-beacon;
        until=us+period;
        epoch=station;
    }
    bool wake(uint64_t us, uint64_t station) {
        if (!until || us>=until || station!=epoch || us<retry) return false;
        until=0;
        retry=us+period;
        ++log.retried;
        return true;
    }
};
struct Service {
    StationChecks checks;
    // Learn only from two complete declarations.
    // The full map owns the radio. A separate intersection owns TX.
    unsigned fullMask = 0, latest44 = 0;
    bool lastFull = false;
    static constexpr unsigned peerTimeout = 2*cycle;
    uint64_t linkAdds = 0, absent = 0;
    bool skipped = false, present = false;
    unsigned presenceRoom(uint32_t gp2, bool onX=true) const {
        const unsigned mask = onX ? plan.mask & observed : latest44 | observed;
        unsigned i = (gp2-peerOpening)%cycle/eaw;
        if (!(mask & (1u<<i))) return 0;
        unsigned left = eaw-(gp2-peerOpening)%eaw;
        for (unsigned j=1; j<16 && (mask & (1u<<((i+j)%16))); ++j) left += eaw;
        return left;
    }
    bool commandSent = false;
    // Wait once at re-admission. Withdrawal is immediate. The gap
    // between end and begin exceeded five AWs on hardware.
    static constexpr unsigned settleUs = slot/2;
    bool settling = false;
    bool pendingGrowth() const {
        if (!fullMask && lastFull && Plan::paired(previous) && (previous & ~observed)) return true;
        return surviving && Plan::paired(observed) && (previous & ~observed);
    }
    Record log{};
    Plan plan{};
    unsigned surviving = 0;
    uint64_t lastSlot = 0;
    bool visited = false, usable = false, waiting = false, filled = false;
    Anchor clock{};
    unsigned role = Other, declared = 0, observed = 0, previous = 0, legacy = 0;
    uint64_t stationEpoch = 0, seen = 0, retry = 0, advertised = 0, unitEpisode = 0;
    uint64_t offerStation = 0;
    uint32_t peerGp2 = 0, peerOpening = 0;
    Traffic traffic{};
    unsigned common = 0, slots44 = 255, offerRole = Other;
    Detail detail = None;
    void record(Kind kind, Reason reason, unsigned mode, uint64_t us, uint32_t gp2) {
        const bool episode = kind==Begin || kind==End || (kind==SampleNote && open);
        const auto &link = log.link;
        const auto age = seen && us>=seen && us-seen<UINT32_MAX ? unsigned(us-seen) : UINT32_MAX;
        log.trail[log.eventCount++%events] = {
            us,traffic.bytes,episode ? uint32_t(log.count) : 0u,gp2,age,started ? plan.bitmap : 0u,
            uint32_t(link[0].given),uint32_t(link[0].ack),uint32_t(link[1].given),uint32_t(link[1].ack),
            uint16_t(previous),uint16_t(observed),uint16_t(common),uint16_t(started ? plan.mask : 0),
            uint8_t(kind),uint8_t(reason),uint8_t(reason ? detail : None),uint8_t(mode),
            uint8_t(declared),uint8_t(slots44),{}
        };
    }
    // A second independent declaration confirms additions. A withdrawal
    // takes effect on its first observation. Never pair across a role,
    // station, peer or clock discontinuity.
    bool observe(unsigned mode, unsigned ch, unsigned word, unsigned mask,
                 uint32_t gp2, uint32_t origin, uint64_t us, uint64_t epoch, bool full = false, unsigned own = 0) {
        const bool continuous = seen && offerStation==epoch && us>=seen && us-seen<peerTimeout &&
            uint32_t(gp2-peerGp2)<peerTimeout && offerRole==mode && declared==ch && legacy==word;
        const bool recent = seen && offerStation==epoch && us>=seen && us-seen<fresh && uint32_t(gp2-peerGp2)<fresh;
        if (recent && gp2==peerGp2) return false;
        const bool same = recent && offerRole==mode && declared==ch && legacy==word;
        if (!same) surviving = 0;
        const unsigned prior = observed;
        observed = same ? previous & mask : 0;
        latest44 = own;
        if (!continuous) fullMask = 0;
        if (!started && full && lastFull && same && previous==mask && Plan::paired(mask))
            fullMask = Plan::paired(mask)*0x101u;
        lastFull = full;
        previous = mask;
        declared = ch;
        legacy = word;
        offerRole = mode;
        offerStation = epoch;
        seen = us;
        peerGp2 = gp2;
        peerOpening = origin;
        common = 0; // No track comparison yet for this declaration.
        if (started && !pending) {
            if (stationEpoch!=epoch) cancel(nan_probe::Station);
            else if (role!=mode) cancel(nan_probe::Clock);
            else if (plan.primary!=ch) cancel(nan_probe::Station);
            else if ((!mask && full) || word!=plan.legacy) {
                detail = mask ? Encoding : NoX;
                cancel(nan_probe::Plan);
            } else if (!continuous) { detail = Expired; cancel(nan_probe::Stale); }
        }
        return Plan::paired(observed) && prior!=observed;
    }
    static constexpr unsigned guardMissesMost = 4;
    unsigned guardMisses = 0;
    bool busyBeforeOpen = false;
    uint32_t guardMissGp2 = 0;
    uint64_t guardMissesHeld = 0;
    Reason qualify(const Anchor &a, unsigned track) {
        common = observed & track;
        // Recheck the installed edges on a new clock fit, never against
        // the transient TX intersection. Reserve two TU for fit jitter.
        if (!fullMask || (!started && !previous)) detail = NoX;
        else if (!started && !(common & fullMask)) detail = TrackConflict;
        else {
            auto fit = a;
            if (!started) fit.guard += 2048;
            const auto next = Plan::guarded(declared,legacy,fullMask,fit,peerOpening);
            const bool fits = next.bitmap && next.mask==fullMask && (!started || next.covers(plan));
            // A running plan is not given up for one frame of the peer. The peer's opening
            // comes from each of its sync frames in whole TU, so a single frame can move the
            // skew by a TU or two and push an edge slot out of its guard. Ending the run for
            // each such frame costs about 1.6 s on the slots of 44 alone before the next
            // begins, many times a minute with the Mac as root and an iPad following it.
            // Only `guardMissesMost` checks in a row that do not fit end the run;
            // the installed plan and its clock stay as they are meanwhile.
            // Repeated checks of one frame of the peer count once.
            if (!fits && started && guardMisses && guardMissGp2==peerGp2 && guardMisses < guardMissesMost) {
                detail = None;
                return nan_probe::Keep;
            }
            guardMissGp2 = peerGp2;
            if (!fits && started && ++guardMisses < guardMissesMost) {
                ++guardMissesHeld;
                detail = None;
                return nan_probe::Keep;
            }
            if (!fits) detail = Guard;
            else {
                guardMisses = 0;
                if (!started) plan = next;
                clock = a;
                detail = None;
                return nan_probe::Keep;
            }
        }
        return nan_probe::Plan;
    }
    BaOutcomes ba{};
    bool started = false, open = false, hadEpisode = false;
    int queue = -1;
    Reason pending = nan_probe::Keep;
    bool running() const { return started; }
    Episode &current() { return log.history[(log.count-1)%episodes]; }
    void cancel(Reason why) {
        if (started && why && (pending == nan_probe::Keep || why == nan_probe::Fault)) pending = why;
    }
    bool serving(uint64_t us) const {
        return open && !pending && us < clock.expiry && seen && us >= seen && us-seen < peerTimeout;
    }
    // The virtual host session covers
    // both routes. It grants no TX permission or announcement proof.
    uint16_t hostSlots(uint16_t radio, uint64_t us) const {
        return serving(us) ? uint16_t(radio | plan.mask) : radio;
    }
    unsigned room(uint32_t gp2, uint64_t us) const {
        if (!serving(us) || !advertised || us<advertised || us-advertised>=fresh ||
            uint32_t(gp2-peerGp2)>=fresh || !(plan.mask & (1u<<((gp2-peerOpening)%cycle/eaw)))) return 0;
        // Bound the entire fence by the air-rise age as well as host
        // delivery time. A delayed RX must never extend the lease.
        auto remaining = plan.remaining(clock.at(gp2));
        if (us-seen>=fresh) return 0;
        const auto left = presenceRoom(gp2);
        if (left<remaining) remaining = left;
        const auto air = fresh-uint32_t(gp2-peerGp2);
        const auto room = remaining<air ? remaining : air;
        const auto expiry = (seen<advertised?seen:advertised)+fresh;
        const auto available = (expiry<clock.expiry?expiry:clock.expiry)-us;
        return unsigned(available<room?available:room);
    }
    void sampleSlot(uint32_t gp2, bool hasRoom, bool queued) {
        const auto key = clock.at(gp2)/slot;
        if (!visited || lastSlot!=key) {
            lastSlot = key;
            visited = true;
            usable = waiting = filled = false;
            ++log.load.visited;
            skipped = present = false;
        }
        // Only a fresh explicit absence counts. A later presence in
        // this same 16 TU interval supersedes the provisional skip.
        if (hasRoom || (uint32_t(gp2-peerGp2)<fresh &&
            (previous & (1u<<((gp2-peerOpening)%cycle/eaw))))) {
            present = true;
            if (skipped) { --absent; skipped = false; }
        } else if (!present && !skipped && uint32_t(gp2-peerGp2)<fresh) {
            ++absent;
            skipped = true;
        }
        if (hasRoom && !usable) { usable = true; ++log.load.ready; }
        if (hasRoom && queued && !waiting) { waiting = true; ++log.load.waiting; }
    }
    void begin(uint32_t gp2, uint64_t us) {
        visited = false;
        auto &e = log.history[log.count++%episodes];
        e = {};
        e.id = log.count; e.role = role; e.channel = plan.primary; e.queue = queue;
        e.mask = plan.mask; e.bitmap = plan.bitmap; e.guard = clock.guard;
        e.phase = clock.phase; e.votes = clock.votes;
        e.startGp2 = gp2; e.startTsf = clock.at(gp2); e.valid = 1;
        open = hadEpisode = true;
        record(Begin,nan_probe::Keep,role,us,gp2);
    }
    // Runs ended, by our role in the run and by the reason. A run that ends needs a new
    // proof before the primary is advertised again, so many ends under one role cost speed.
    uint64_t ended[Roles][nan_probe::Reasons]{};
    void close(bool valid, uint32_t stamp, uint64_t us) {
        if (!open) return;
        auto &e = current();
        e.reason = pending;
        if (valid) { e.endGp2 = stamp; e.endTsf = clock.at(stamp); e.valid |= 2; }
        record(End,pending,role,us,valid ? stamp : 0);
        if (role<Roles && unsigned(pending)<nan_probe::Reasons) ++ended[role][pending];
        advertised = 0;
        open = false;
    }
    void finish(uint64_t ns) {
        if (!started) return;
        if (!hadEpisode) record(Aborted,pending,role,ns/1000,0);
        close(false,0,ns/1000);
        surviving = pending==nan_probe::Plan && detail==LostBits && seen ? plan.bitmap : 0;
        hadEpisode = false;
        ++log.ended[pending];
        // A try that met a busy device before X opened sent no command that failed: it is
        // repeated after a second, not after the five of a failed command, which would be
        // 5 s on the slots of 44 alone each time.
        const unsigned cooldown = pending==nan_probe::Command ? (busyBeforeOpen ? 1000000 : 5000000) :
            pending==nan_probe::Plan ? 0 : 100000;
        busyBeforeOpen = false;
        retry = ns/1000+cooldown;
        // A genuine loss requires a quiet cycle and a new pair of
        // declarations. A failed local command keeps its own retry time.
        if (pending!=nan_probe::Command) {
            retry = ns/1000+cycle;
            fullMask = 0;
            lastFull = false;
        }
        if (pending == nan_probe::Peer || pending == nan_probe::Fault || pending == nan_probe::Stop ||
            pending == nan_probe::Station || pending == nan_probe::Clock || pending == nan_probe::Cluster) seen = 0;
        started = false; queue = -1; log.depth = 0; pending = nan_probe::Keep;
        guardMisses = 0;
    }
    void given(bool x, bool tail, uint32_t gp2, uint32_t digest) {
        if (!tail) unitEpisode = open ? log.count : 0;
        if (x) {
            sampleSlot(gp2,true,true);
            if (!filled) { filled = true; ++log.load.filled; }
        }
        ++log.link[x].given;
        if (!unitEpisode) return;
        ++current().link[x].given;
        log.trace[log.frames++%samples] = {gp2,digest,uint32_t(unitEpisode<<1)|unsigned(x)};
    }
    void done(bool x, bool ack, unsigned bytes, uint64_t us) {
        auto add = [&](Totals &t) {
            if (ack) { ++t.ack; t.bytes+=bytes; }
            t.us+=us;
        };
        add(log.link[x]);
        // A 44 unit may finish after X has reopened. Credit its
        // original episode, never the one live at completion time.
        if (unitEpisode) {
            auto &e = log.history[(unitEpisode-1)%episodes];
            if (e.id==unitEpisode) add(e.link[x]);
            if (ack) (x ? log.load.bytesX : log.load.bytes44) += bytes;
        }
    }
};
}
