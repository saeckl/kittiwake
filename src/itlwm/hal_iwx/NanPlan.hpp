// SPDX-License-Identifier: GPL-2.0
// The plan of the link on 44: which slots of the device's map the link holds and which
// slot pairs our sync frames advertise. Holds the helpers that place and write the map
// (cover covers the promise on 44, including both edges), Fill (a link on another channel
// for the slots the map leaves), the counters Demand, Gaps, Offers and Downlink, GroupWindow
// and Waiting (the windows of the peers), and Shape, which picks the shape by need (one
// slot pair when idle, an open shape for a search, every slot for load only) and steps the
// map and its clock. Used by ItlIwxBz.inc, ItlIwxNanService.inc, ItlIwxNanSix.inc,
// ItlIwxPrivateRx.inc, ItlIwxArm.inc and ItlIwxAwdlSession.inc; NanSix.hpp includes it.
#pragma once
#include "AwdlLink.hpp"
#include "NanService.hpp"
#include "NanLinkRest.hpp"

namespace nan_plan {
using nan_timing::slot;
using nan_timing::period;
using nan_service::eaw;
constexpr uint32_t full = UINT32_MAX;

// Half-open intervals. Lift the left edge by one period before subtracting
// the guard, then fold the *indices* back across the end of the bitmap.
constexpr uint32_t cover(unsigned mask, unsigned phase, unsigned guard) {
    uint32_t bits = 0;
    for (unsigned i=0; i<8; ++i) if (mask & (1u<<i)) {
        const unsigned begin = period + phase%period + i*eaw;
        for (unsigned j=(begin-guard)/slot; j<=(begin+eaw+guard-1)/slot; ++j)
            bits |= 1u<<(j%32);
    }
    return bits;
}
inline void advertise(unsigned mask, uint8_t *modern, uint8_t *old) {
    nan_service::Plan::write44(mask,modern,old);
}
inline void schedule(uint32_t map, uint8_t *out) {
    kgp_bz::nanSchedule(out);
    kgp_bz::store32(out,map);
    kgp_bz::store32(out+51,map);
}

// Invalidate the only used entry and omit its TLV.
inline void scheduleNone(uint8_t *out) {
    kgp_bz::nanSchedule(out);
    kgp_bz::store32(out,0);
    out[10]=0xff;
    kgp_bz::store16(out+36,0);
}
inline const nan_timing::Window &latest(const nan_timing::Report &report, unsigned role) {
    const auto &s=report.role[role];
    return s.ends[s.windows ? (s.windows-1)%nan_timing::depth : 0];
}

// Link ownership lasts from before ADD until REMOVE is acknowledged.
// A failed undo keeps its depth so the next worker can finish that undo.
struct Fill {
    enum State { None, Standing, Failed };
    enum Command { Add, Activate, Plain, Together, Inactive, Remove };
    struct Record { uint64_t state=0, adds=0, removes=0, errors=0, held=0; } log;
    uint64_t retry=0, yieldUntil=0;
    unsigned primary=0, depth=0;
    bool changing=false;
    bool owns() const { return changing || depth; }
    void snapshot(uint64_t us) {
        log.held=us<retry;
        log.state=log.held ? Failed : depth==2 ? Standing : None;
    }
    void forget() {
        primary=depth=0;
        changing=false;
        yieldUntil=0;
    }
    static void schedule(uint8_t *out, uint32_t map, unsigned ch) {
        if (map==full || !ch) return nan_plan::schedule(map,out);
        nan_service::Plan{ch,0,0,~map}.schedule(out,map);
    }
    // A changed channel retires the old binding even on the same PHY.
    // Plain may also commit a pending widening before handing off to X.
    template<class Send>
    bool drive(uint64_t us, unsigned ch, uint32_t map, bool pending, Send send) {
        if (us<retry || us<yieldUntil) ch=0;
        changing=true;
        const auto finish=[&](bool ok) {
            if (!ok) { ++log.errors; retry=us+600000000; }
            changing=false;
            snapshot(us);
            return ok;
        };
        if (depth && (depth!=2 || primary!=ch)) {
            if (depth==2) {
                if (!send(Plain)) return finish(false);
                pending=false;
                if (!send(Inactive)) return finish(false);
                depth=1;
            }
            if (!send(Remove)) return finish(false);
            depth=primary=0;
            ++log.removes;
        }
        if (!depth && ch) {
            if (!send(Add)) return finish(false);
            primary=ch;
            depth=1;
            if (!send(Activate)) return finish(false);
            depth=2;
            ++log.adds;
            if (map!=full) pending=true;
        }
        if (pending && !send(depth && map!=full ? Together : Plain)) return finish(false);
        return finish(true);
    }
};

// Sample only at arrivals. A bucket expires
// after the following quarter second, including across long idle gaps.
struct Demand {
    enum Cause : unsigned { None, X, Bulk, RxRate, TxRate, Queue };
    struct Record {
        uint64_t counts[5]{}, peakIdleOctets=0, peakIdleFrames=0;
        uint64_t lastCause=0, widenUs=0, maxWidenUs=0;
        // Episode onset is independent of the map answer.
        uint64_t episodes[5]{}, widened=0, alreadyFull=0, lastIn=0, lastOut=0, lastUs=0, cause=0;
    } log;
    struct Load {
        uint64_t octets=0, frames=0;
        bool high() const { return octets>=24000 || frames>=32; }
    };
    struct Direction {
        Load current{}, previous{};
        uint64_t bin=0;
        Load add(uint64_t us, unsigned bytes) {
            const auto now=us/250000;
            if (now!=bin) {
                previous=now==bin+1 ? current : Load{};
                current={};
                bin=now;
            }
            current.octets+=bytes;
            ++current.frames;
            return {current.octets+previous.octets,current.frames+previous.frames};
        }
    } inbound, outbound;
    Load sample{};
    Cause first=None;
    uint64_t began=0;
    uint64_t onset=0, last=0;
    void episode(uint64_t us, Cause cause, bool narrow, uint64_t quiet) {
        if (!last || us-last>=quiet) {
            onset=us;
            ++log.episodes[cause-1];
            log.cause=cause;
            log.alreadyFull+=!narrow;
            // Include the frames which crossed the rate threshold.
            const auto recentBytes=[&](const Direction &d) {
                const auto age=us/250000-d.bin;
                return (age<=1 ? d.current.octets : 0)+(age==0 ? d.previous.octets : 0);
            };
            log.lastIn=recentBytes(inbound);
            log.lastOut=recentBytes(outbound);
            if (narrow) { first=cause; began=us; }
        }
        last=us;
        log.lastUs=us-onset;
    }
    Cause rx(uint64_t us, unsigned octets) {
        if (last && us-last<3000000) log.lastIn+=octets;
        sample=inbound.add(us,octets);
        return sample.high() ? RxRate : None;
    }
    Cause tx(uint64_t us, unsigned octets, unsigned queued) {
        if (last && us-last<3000000) log.lastOut+=octets;
        sample=outbound.add(us,octets);
        return sample.high() ? TxRate : queued>8000 ? Queue : None;
    }
    static bool recent(uint64_t us, uint64_t lastNs) {
        return lastNs && us>=lastNs/1000 && us-lastNs/1000<500000;
    }
    void peak() {
        if (sample.octets>log.peakIdleOctets) log.peakIdleOctets=sample.octets;
        if (sample.frames>log.peakIdleFrames) log.peakIdleFrames=sample.frames;
    }
    void accepted(uint64_t us) {
        if (!first) return;
        ++log.widened;
        ++log.counts[first-1];
        log.lastCause=first;
        log.widenUs=us-began;
        if (log.widenUs>log.maxWidenUs) log.maxWidenUs=log.widenUs;
        first=None;
    }
    void reset() {
        onset=last=0;
        inbound={};
        outbound={};
        first=None;
    }
};

// The two observations can overlap. Neither proves why a beacon was missed.
struct Gaps {
    struct Record { uint64_t intervals[3]{}, windowEnd=0, scan=0; } log;
    uint64_t previous=0, scanEnd=0;
    void heard(uint64_t us, uint64_t interval, uint64_t window, uint64_t scanStart, bool scanning) {
        const auto start=previous;
        previous=us;
        if (!start || us<=start || !interval) return;
        const auto n=(us-start+interval/2)/interval;
        if (n<2) return;
        ++log.intervals[n>=4 ? 2 : n-2];
        if (window>start && window<=us) ++log.windowEnd;
        if (scanStart && scanStart<=us && (scanning || scanEnd>start)) ++log.scan;
    }
};

// One vote per window, from the latest complete
// sequence of the installed peer. A missing sequence cannot prove absence.
struct Offers {
    struct Record {
        uint64_t run=0, windows=0, decoded=0, noOffer=0, peerOther=0, ended=0;
        uint64_t latestUs=0, primary=0, listed=0;
    } log;
    uint64_t channels[256]{};
    uint8_t sequence[16]{};
    bool read=false;
    void observe(const uint8_t *modern, unsigned primary, uint64_t us) {
        log.latestUs=us;
        log.primary=primary;
        log.listed=0;
        for (unsigned i=0;i<16;++i) {
            sequence[i]=modern[2*i];
            if (primary && sequence[i]==primary) ++log.listed;
        }
        read=true;
    }
    void begin(uint64_t run) {
        if (!run || log.run==run) return;
        log.windows=log.decoded=log.noOffer=log.peerOther=log.ended=0;
        log.run=run;
        for (auto &v:channels) v=0;
        read=false;
    }
    void end(bool active, unsigned primary) {
        const bool valid=read;
        read=false;
        if (!active || !primary || !log.run) return;
        ++log.windows;
        if (!valid) return;
        ++log.decoded;
        bool listed=false;
        for (auto ch:sequence) {
            if (ch==primary) listed=true;
            if (ch && ch!=awdl_link::channel() && ++channels[ch]>channels[log.peerOther]) log.peerOther=ch;
        }
        if (!listed) ++log.noOffer;
    }
};

// Only the last ten complete seconds, on the same clock as beacon counts.
struct Downlink {
    enum { Frames, Retry, Window, Edge, MCS, Streams=MCS+17, Width=Streams+2, Count=Width+6 };
    struct Row { uint64_t bins[Count]{}; };
    struct Record { Row recent, total; } log;
    Row history[11]{};
    uint64_t times[11]{};
    static bool returned(uint32_t map, unsigned phase) {
        // A 20 ms interval can span two 16 TU boundaries.
        for (unsigned i=0;i<=1 && phase%slot+i*slot<20000;++i) {
            const unsigned pos=(phase/slot-i)%32;
            if (!(map&(1u<<pos)) && (map&(1u<<((pos-1)%32)))) return true;
        }
        return false;
    }
    void add(uint64_t us, bool retry, unsigned mcs, unsigned streams, unsigned width,
             bool afterWindow, bool edge) {
        const auto sec=us/1000000, index=sec%11;
        auto &row=history[index];
        if (times[index]!=sec) { row={}; times[index]=sec; }
        auto count=[&](unsigned k) { ++row.bins[k]; ++log.total.bins[k]; };
        count(Frames);
        if (retry) count(Retry);
        if (afterWindow) count(Window);
        if (edge) count(Edge);
        count(MCS+(mcs<16 ? mcs : 16));
        count(Streams+(streams==2));
        count(Width+(width<5 ? width : 5));
    }
    void snapshot(uint64_t us) {
        log.recent={};
        for (unsigned i=0;i<11;++i)
            if (us/1000000-times[i]>=1 && us/1000000-times[i]<=10)
                for (unsigned k=0;k<Count;++k) log.recent.bins[k]+=history[i].bins[k];
    }
};

// Each TLV 18 has its own GP2 origin.
// A known empty sequence closes TX. Never turn a clock mismatch into
// the no-sequence fallback. Track::windowWith bounds both ages.
struct GroupWindow {
    bool known=false;
    unsigned peer=16;
    uint64_t left=0;
    template<class Track> static unsigned mask(const Track &t) {
        return t.follower ? t.lastAnnouncedMask : t.a.channelMask;
    }
    template<class Track> static bool fresh(const Track &t, uint64_t ns) {
        return t.a.channelsKnown && t.seen && ns>=t.seen && ns/1000<t.expiryUs();
    }
    template<class Tracks>
    static GroupWindow at(const Tracks &tracks, uint32_t stamp, uint64_t ns, bool group=true) {
        GroupWindow w{};
        if (!group) return w;
        for (const auto &t:tracks) {
            if (!fresh(t,ns)) continue;
            w.known=true;
            const auto i=t.timelineSlot(stamp,ns);
            if (i>=16 || t.intoSlot(stamp)<2048) continue;
            const auto left=t.windowWith(mask(t),stamp,ns,true);
            if (left>w.left) { w.left=left; w.peer=i; }
        }
        return w;
    }
    template<class Sent>
    uint64_t room(const Sent &sent, uint64_t now, unsigned slots, unsigned listen) const {
        uint64_t end;
        if (!sent.serves(now,end) || !(slots & (1u<<sent.slotAt(now)))) return 0;
        const auto limit=left<listen ? left : listen;
        return end-now<limit ? end-now : limit;
    }
    // Preserve the base pairs. If no advertised peer midpoint is covered,
    // add the local pair containing its slot 10 (or first 44 slot).
    template<class Tracks>
    static unsigned pairs(const Tracks &tracks, uint32_t origin, uint64_t ns, unsigned base) {
        unsigned result=base;
        for (const auto &t:tracks) {
            if (!fresh(t,ns)) continue;
            const unsigned bits=mask(t);
            if (!bits) continue;
            const uint32_t zero=t.gp2+t.a.until-(t.a.target/4)*eaw;
            const unsigned shift=uint32_t(zero-origin+eaw/2)%period/eaw;
            const unsigned folded=(bits | (bits>>8)) & 255;
            const unsigned projected=((folded<<shift) | (folded>>(8-shift))) & 255;
            if (!(projected & base)) {
                const unsigned pick=(bits & (1u<<10)) ? 10 : __builtin_ctz(bits);
                result|=1u<<((pick+shift)%8);
            }
        }
        return result;
    }
};

// A missed opportunity is demand only. Compare in GP2
// time, including wraps. If the two narrow maps never meet, wait a
// complete peer cycle. Never hold Full by polling a stuck destination.
struct Waiting {
    struct Record { uint64_t pulses=0, cycleOnly=0, direct=0, lastAgeUs=0; } log;
    uint64_t retryUs=0;
    template<class Track, class Sent>
    bool pulse(const Track &peer, const Sent &sent, unsigned slots, uint64_t now,
               uint64_t ns, uint64_t queued, bool direct) {
        const auto us=ns/1000;
        if (us<retryUs || ns<queued || !GroupWindow::fresh(peer,ns)) return false;
        const auto age=(ns-queued)/1000;
        const unsigned mask=GroupWindow::mask(peer);
        const auto i=peer.timelineSlot(uint32_t(now),ns);
        if (!mask || i>=16 || age<eaw) return false;
        // Last completed 44 slot. Check the midpoint against both the
        // actual advertisement and the currently installed plan.
        bool shared=false;
        const unsigned into=peer.intoSlot(uint32_t(now));
        for (unsigned j=1; j<=16; ++j) {
            const unsigned back=into+j*eaw;
            if (back>age || back>now) break;
            if (!(mask & (1u<<((i+16-j)%16)))) continue;
            const auto middle=now-back+eaw/2;
            uint64_t end;
            if (sent.serves(middle,end) && (slots & (1u<<sent.slotAt(middle)))) {
                shared=true;
                break;
            }
        }
        if (!shared && age<nan_timing::cycle) return false;
        retryUs=us+10000000;
        ++log.pulses;
        log.cycleOnly+=!shared;
        log.direct+=direct;
        log.lastAgeUs=age;
        return true;
    }
};
struct Shape {
    Waiting waitingTx;
    // No promises on the receive-only walk.
    /* How much of the radio's time the link on 44 takes, by need.
     *
     * Every slot the map holds is time the station is away from its access point. On
     * hardware, with AirDrop switched on and nothing going on, a map that held 10 of 32
     * slots and gave way to the whole map for about six seconds at each change of the clock
     * (a neighbour taking or leaving the master's role), some 85 times an hour, let a web
     * speed test fall to a tenth.
     * An Apple machine in that state is on 44 in one slot of sixteen.
     *
     * Idle   one slot pair: the AWDL slots 2 and 10. Slot 10 is where every Apple device
     *        listens on 44 when idle; slot 2 comes with it because the device's map repeats
     *        after eight AWDL slots. No sign of anyone looking for anyone.
     * Open   the slots 0, 1, 2 and 8, 9, 10, where Apple devices are on 44 with the share
     *        sheet open, and the slots 5 and 13 (see openAwake). For openUs after a
     *        sign of search (sought()).
     * Full   every slot. Only for bulk in either direction, for X, and where no narrower map
     *        can be placed: at the link's start, after a refused map, and for a role whose
     *        clock is not at hand.
     * Alone  the receive-only walk when nothing is heard.
     *
     * A clock that changes under Idle or Open is taken on the spot (adopt()): the map is
     * first widened by the new slots, and narrowed to them after our own sync frame has
     * told the others. The whole map is not needed for that.
     *
     * Troubleshooting. Slow station with AirDrop on and idle: read "Plan time by shape".
     * "full" should rise only with transfers; if it rises when idle, "Plan full_s" names the
     * reason (settle: a role without a clock; refused: the device refused a map).
     * A device that does not find the host, or the host not finding it, while the shape is
     * idle: that device is not on 44 in slot 10 of the clock we follow; "open" should show
     * for 30 s after the host asks. Transfers slow to start: "Plan shape" should read full
     * within a second of the first bulk.
     * Search slow in either direction with the shape open: "Plan map loaded now" should show
     * 44 in the slots 0, 1, 2, 5 of each half; a device that is awake with no sheet open is
     * met in 5, 10 and 13 only. */
    enum Kind : uint8_t { Full, Idle, Open, Alone, Kinds };
    enum Reason { Fitting, Stable, Settle, Load, X, Refused, Start, Reasons };
    static constexpr unsigned width=KGP_BE200_NAN_PLAN_ALONE, step=width==9 ? 8 : 16;
    static constexpr uint64_t aloneAfterUs=10000000, unsettledUs=15000000, stableUs=1000000;
    enum Do : uint8_t { Nothing, SendMap };
    static constexpr uint64_t quietUs=3000000, settleUs=1100000, holdUs=600000000;
    // Two slot pairs, of which idlePair is one. Kept for the tests that place a map by it.
    static constexpr unsigned idle=KGP_BE200_NAN_PLAN_IDLE;
    // The one slot pair every role keeps when idle. Bit 2 of eight is the AWDL slots 2 and 10.
    static constexpr unsigned idlePair=4;
    static_assert(idlePair && !(idlePair & ~idle) && !(idlePair & (idlePair-1)), "one of the idle slots");
    static constexpr unsigned idleBase() { return idlePair; }
    unsigned idlePairs=idlePair;
    /* The open shape, and how long a sign of search keeps it.
     *
     * It holds the sheet slots and one more slot pair, 5 and 13. With the sheet slots alone
     * a search took 2 to 26 s in either direction on hardware. An Apple device that is awake
     * with no share sheet open is on 44 in the slots 5, 10 and 13 and nowhere else (every one
     * of the six such plans of a survey); the sheet slots meet it in slot 10 alone, once a
     * cycle.
     * Apple devices find each other meanwhile on a further channel in slot 2, which this
     * driver cannot serve beside the station, 44 and 6. With 5 and 13 such a device is met
     * three times a cycle.
     * The device's map repeats after eight AWDL slots, so a slot comes with the one eight
     * later: seven of sixteen cannot be loaded, the shape is eight of sixteen. Apple
     * devices with a sheet or window open are on 44 in three to eight. */
    static constexpr unsigned openSheet=0x07, openAwake=0x20;
    static constexpr unsigned open=openSheet | openAwake;
    static constexpr uint64_t openUs=30000000;
    /* A connection we open ourselves keeps the open shape for a shorter time. Its answer
     * comes within milliseconds when the peer is there, and an open that is not answered
     * is sent again after 1, 2, 4 and 8 s, each time a new sign. Universal Control opens
     * a connection to a Mac nearby about every five seconds, each answered within 5 ms;
     * with 30 s for each the plan is idle for long stretches and the station hears as few
     * as 31 of 98 beacons in ten seconds. */
    static constexpr uint64_t openOwnUs=8000000;
    static_assert(!(idlePair & ~open), "the idle slots are among the open ones");
    // The slot pairs a shape advertises. The walk advertises none.
    unsigned maskOf(Kind k) const { return k==Idle ? idlePairs : k==Open ? (open | idlePairs) : k==Alone ? 0 : 255; }
    bool narrow() const { return log.kind==Idle || log.kind==Open; }
    struct Record {
        uint64_t kind=Full, advertised=255, map=full, phase=0, guard=0;
        uint64_t time[Kinds]{}, changes=0, reanchor=0, noAnchor=0, refused=0, held=0;
        uint64_t heard[Kinds]{}, expected[Kinds]{}, outside=0, xRefused=0;
        uint64_t scans=0, background=0, scanAge=0;
        uint64_t narrowSent=0, narrowUs=0, heldNotes=0;
        uint64_t steps=0, wakes=0, unsettled=0, stepRefused=0, stepUs=0, maxStepUs=0;
        uint64_t fullUs[Reasons]{}, anchorWaitUs=0, maxAnchorWaitUs=0;
        uint64_t byRole=0, byGeneration=0, byTimeline=0, byPhase=0, byAge=0;
    } log;
    static constexpr uint64_t holdAnchorUs=10000000;
    // 40 ppm over the entire hold. Reserve that drift even for a
    // newly fitted clock near the edge of the already accepted map.
    static constexpr unsigned margin=1024, drift=holdAnchorUs*40/1000000;
    static_assert(drift<margin, "the hold must fit the map margin");
    uint64_t stable=0;
    static uint64_t measured(const nan_service::Anchor &a) { return a.expiry-nan_service::lifetime; }
    bool expired(uint64_t us) const { return us>measured(clock)+holdAnchorUs; }
    static constexpr unsigned extra=margin;
    Fill nanFill;
    Demand demand;
    Gaps gaps;
    bool consider(uint64_t us, bool owned, bool bulk, Demand::Cause frame=Demand::None, bool arrival=false) {
        if (!since) return false;
        const auto why=owned ? Demand::X : bulk ? Demand::Bulk : frame;
        if (!why) {
            if (arrival && log.kind==Idle) demand.peak();
            return false;
        }
        demand.episode(us,why,narrow() || walking(),quietUs);
        if (log.kind==Full) reason(us,owned ? X : Load);
        traffic(us);
        return narrow() || walking();
    }
    uint64_t lastSearch=0, clockMissingSince=0;
    bool heardOnWalk=false;
    uint64_t searchUntil=0;
    bool searching(uint64_t us) const { return lastSearch && us>=lastSearch && us<searchUntil; }
    // The host or a peer is looking for the other: a question of ours to one peer, a
    // connection opened by either side (seen in our SYN or our answer to one), a frame that
    // waits for a slot both sides hold, a frame of a device that has no role yet.
    // That is no load; it opens the plan and takes no more.
    // True when the worker has to open the plan.
    bool sought(uint64_t us, uint64_t keepUs=openUs) {
        const bool openAlready=searching(us);
        lastSearch=us;
        if (!openAlready || us+keepUs>searchUntil) searchUntil=us+keepUs;
        traffic(us);
        return !openAlready && log.kind==Idle;
    }
    // The shape for what is going on now, once the plan has a clock.
    // The link on 6 holds every slot. A peer is on 6 in
    // one slot of sixteen of its own clock, and the trial is about being heard there.
    bool trial=false;
    Kind wanted(uint64_t us) const {
        if (trial) return Full;
        if (demand.last && us-demand.last<quietUs) return Full;
        return searching(us) ? Open : Idle;
    }
    nan_rest::Beacons beacons[Kinds]{};
    // Attribute expected beacons by actual dwell, including split seconds.
    uint64_t dwell[11][Kinds]{}, second[11]{};
    uint64_t accounted=0, since=0, lastTraffic=0, lastScan=0, hold=0, published=0;
    // The wait for our own sync frame to publish a plan that
    // is not the full one, and why a sync frame was held meanwhile.
    struct Publish {
        enum Why : uint8_t { Ok, MapFull, BuildAnchor, BuildRole, BuildOther, RoomPlan, RoomAnchor, RoomRole,
            RoomRoot, RoomProfile, RoomAnchors, RoomAir, RoomLocks, RoomGeneration, RoomFresh, RoomDelta,
            RoomShort, Slot, Entries, Whys };
        uint64_t waits=0, ended=0, lost=0, lastUs=0, maxUs=0, sumUs=0, openUs=0;
        uint64_t asked=0, passed=0, askedWaiting=0, passedWaiting=0, fullRoom=0, services=0;
        uint64_t refused[Whys]{};
        uint64_t aged=0; // Room given on a prediction older than 0.6 s.
    } publish;
    static_assert(sizeof(Publish)==8*(13+Publish::Whys+KGP_BE200_NAN_PLAN_FRESH), "plan publication record");
    uint64_t publishOpen=0;
    // Every worker pass. A wait runs while the shape is not the full one and
    // no sync frame of ours has gone out since it was taken.
    void publishTick(uint64_t us) {
        const bool waiting=since && log.kind!=Full && !published;
        if (waiting) {
            if (!publishOpen) { publishOpen=us ? us : 1; ++publish.waits; }
            publish.openUs=us-publishOpen;
            return;
        }
        if (!publishOpen) return;
        if (since && log.kind!=Full && published) {
            ++publish.ended;
            publish.lastUs=published>publishOpen ? published-publishOpen : 0;
            publish.sumUs+=publish.lastUs;
            if (publish.lastUs>publish.maxUs) publish.maxUs=publish.lastUs;
        } else ++publish.lost; // The shape went back to full, or the link went.
        publishOpen=publish.openUs=0;
    }
    // The acknowledged map holds every slot and no other map is on its way.
    bool wholeMap() const { return log.kind!=Full && log.map==full && !sending; }
    nan_service::Anchor clock{};
    unsigned role=0;
    bool anchored=false, missing=false, recovery=false, sending=false;
    uint32_t request=full;
    Kind after=Full;

    Downlink downlink;
    Offers offers;
    Reason whyFull=Start;
    uint64_t fullAt=0, action=0, waiting=0, lastSync=0, due=0, requestedAt=0;
    bool wake=false;
    uint64_t notes=0, nextNote=0;
    // Local AW time sets the period. A single
    // simultaneous device timestamp translates GP2 into NAN bitmap indices.
    // No sender timestamp, master prediction, regression or X votes.
    uint64_t pairUs=0, pairTsf=0;
    uint32_t pairGp2=0;
    unsigned pairContext=0;
    bool localRoot=false;
    void pair(uint64_t us, uint32_t gp2, uint64_t tsf, unsigned context) {
        if (pairUs && context!=pairContext) { anchored=false; followSet=false; }
        pairUs=pairHeardUs=us;
        pairGp2=gp2;
        pairTsf=tsf;
        pairContext=context;
    }
    /* The root's pair, carried while no frame is heard on 44.
     *
     * A pair comes with a frame heard on 44. As the root next to devices that sleep we
     * hear one every 30 s or so. A pair that runs out after 10 s leaves the plan without
     * a clock, and it takes the whole map: 32 to 35 of 98 beacons of the station heard in
     * ten seconds, against 52 to 58 as a follower.
     * The phase the pair gives depends on the distance of the two device clocks alone.
     * That distance moves by 4 us at most over 135 to 642 s (five records, either role),
     * so the pair is as good later as when it was
     * taken. A new cluster or another context of the link drops it as before. */
    static constexpr uint64_t carryUs=600000000;
    uint64_t pairHeardUs=0, pairCarried=0;
    void carryPair(uint64_t us) {
        if (!pairUs || us<pairUs+holdAnchorUs/2 || us>pairUs+holdAnchorUs) return;
        if (us>=pairHeardUs+carryUs) return;
        pairUs=us;
        ++pairCarried;
    }
    template<class Timeline>
    bool localAnchor(const Timeline &t, uint64_t us, nan_service::Anchor &a) const {
        if (!t.valid || !pairUs || us<pairUs || us-pairUs>holdAnchorUs) return false;
        const uint32_t origin=uint32_t(t.gp2)-t.aw*slot;
        const unsigned phase=unsigned((pairTsf+uint32_t(origin-pairGp2))%period);
        a={pairGp2,origin,phase,localGuard,pairTsf,
           pairUs+nan_service::lifetime,t.gp2,t.aw,0};
        return true;
    }
    // A follower sends on its master's clock whether or not
    // that master is the root. The same clock places the plan. One device
    // timestamp pair translates it, as for the root. The countdown is in
    // TU, so successive frames differ by up to one; a quarter step follows
    // drift and a real jump starts again.
    static constexpr unsigned localGuard=nan_service::minimum+1024, followStep=2048;
    struct Follow {
        uint64_t used=0, stale=0, jumps=0, carried=0, heldRole=0, lastAgeUs=0;
        uint64_t resumed=0, forgotten=0;
    } follow;
    // A phone on its own network leaves 44 for a minute
    // or more and keeps its clock. With no role we send and advertise
    // nothing, so the map is only where we listen: stay on the slots it
    // will come back to. 40 ppm over this time is still inside the guard.
    // After it the plan opens and the walk may begin.
    static constexpr uint64_t rememberUs=120000000;
    static_assert(rememberUs*40/1000000<localGuard, "the remembered slots stay inside the guard");
    static constexpr uint64_t followFreshUs=3000000;
    unsigned liveRole=nan_timing::Other;
    uint32_t followPhase=0;
    uint64_t followGeneration=0, followTimeline=0;
    bool followSet=false;
    bool followAnchor(bool usable, uint32_t origin, uint64_t observedUs, uint64_t generation,
                      uint64_t timeline, uint64_t us, nan_service::Anchor &a) {
        if (!usable || !pairUs || us<pairUs || us-pairUs>holdAnchorUs ||
            us<observedUs || us-observedUs>followFreshUs) {
            ++follow.stale;
            return false;
        }
        const unsigned raw=unsigned((pairTsf+uint32_t(origin-pairGp2))%period);
        const int d=int((raw+period-followPhase+period/2)%period)-int(period/2);
        if (!followSet || generation!=followGeneration || timeline!=followTimeline ||
            d>int(followStep) || d<-int(followStep)) {
            if (followSet && generation==followGeneration && timeline==followTimeline) ++follow.jumps;
            followPhase=raw;
        } else followPhase=uint32_t((followPhase+period+d/4)%period);
        followSet=true;
        followGeneration=generation;
        followTimeline=timeline;
        const auto older=pairUs<observedUs ? pairUs : observedUs;
        a={pairGp2,origin,followPhase,localGuard,pairTsf,older+nan_service::lifetime,generation,timeline,0};
        follow.lastAgeUs=us-older;
        ++follow.used;
        return true;
    }
    // The advertised slots, placed by this clock, lie inside the map as it stands.
    bool covers(const nan_service::Anchor &a) const {
        const int d=int((a.phase+period-uint32_t(log.phase)%period+period/2)%period)-int(period/2);
        return unsigned(d<0 ? -d : d)<=log.guard/4 && a.guard<=log.guard &&
            !(cover(unsigned(log.advertised),a.phase,a.guard+drift) & ~log.map);
    }
    void enterRole(unsigned r, uint64_t us) {
        const bool root=r==nan_timing::Root;
        // observe() decides whether the new role's clock
        // leaves the slots where they are. Until it has, nothing is built.
        liveRole=r;
        if (root==localRoot) return;
        localRoot=root;
        if (!anchored || log.kind==Full) { published=0; anchored=false; }
        if (log.kind==Full) reason(us,Settle);
    }
    bool walking() const { return log.kind==Alone || (sending && after==Alone); }
    Publish::Why whyNoBuild() const {
        if (log.kind!=Full && !anchored) return Publish::BuildAnchor;
        if (log.kind!=Full && (liveRole!=role || (localRoot && role!=nan_timing::Root))) return Publish::BuildRole;
        return Publish::BuildOther;
    }
    bool canBuild() const {
        if (localRoot && log.kind!=Full && (!anchored || role!=nan_timing::Root)) return false;
        if (log.kind!=Full && (!anchored || liveRole!=role)) return false;
        return since && !walking() && !recovery;
    }
    // onLink: the frame came on 44, so in a slot the map holds now.
    bool hear(uint64_t us, bool onLink=true) {
        if (!since) return false;
        action=us;
        if (!waiting) waiting=us;
        if (!walking()) return false;
        if (!wake) ++log.wakes;
        wake=true;
        heardOnWalk|=onLink;
        return true;
    }
    bool roleChanged(unsigned r, uint64_t us=0) {
        enterRole(r,us);
        if (localRoot) { waiting=0; wake=walking(); return true; }
        if (r==nan_timing::Other) return false;
        waiting=0;
        if (!walking()) return false;
        wake=true;
        return true;
    }
    void reason(uint64_t us, Reason r) {
        if (whyFull!=r) { account(us); whyFull=r; }
    }
    void fault(uint64_t us) {
        if (sending) answer(us,false);
        recovery=true;
        hold=us+holdUs;
        reason(us,Refused);
    }
    static uint32_t walkMap(unsigned index) {
        const unsigned shift=(index*step)%32;
        const uint32_t bits=(1u<<width)-1;
        return shift ? (bits<<shift)|(bits>>(32-shift)) : bits;
    }
    unsigned position=0;
    Do walk(uint64_t us, unsigned r, bool &handled) {
        handled=true;
        const bool other=r==nan_timing::Other;
        if (!other) waiting=0;
        const bool timedOut=waiting && us-waiting>=unsettledUs;
        const bool heard=action && us-action<aloneAfterUs;
        const bool syncQuiet=!lastSync || us-lastSync>=aloneAfterUs;
        const bool mustBeFull=wanted(us)==Full || recovery || us<hold;
        if (log.kind==Alone) {
            if (mustBeFull) return send(full,Full);
            // A role has come. next() gives it its clock on the slots it was heard in.
            if (!other) { handled=false; return Nothing; }
            // A frame was heard on these slots. Stay on them until its sender has a
            // role or the wait for that runs out; its next frame comes where this one came.
            // The whole map is not taken for it. A frame heard on another channel
            // says nothing about these slots, and the walk goes on.
            if (wake && heardOnWalk && !timedOut) return Nothing;
            if (wake && heardOnWalk) ++log.unsettled;
            if (timedOut) waiting=0;
            wake=heardOnWalk=false;
        } else if (!other || mustBeFull || !syncQuiet || (heard && !timedOut) ||
                   (log.kind!=Full && anchored)) {
            // A narrow shape whose clock was forgotten begins the walk from where it stands.
            handled=false;
            return Nothing;
        }
        // Follow the note count through delivery jitter. If notes stop,
        // the timer still advances the walk after two elapsed periods.
        if (log.kind==Alone && us<due && notes<nextNote) return Nothing;
        if (log.kind!=Alone) {
            if (timedOut) ++log.unsettled;
            position=0;
            waiting=0;
            anchored=false;
            log.phase=log.guard=0;
        }
        requestedAt=us;
        nextNote=notes+2;
        due=us+2*period;
        return send(walkMap(position),Alone);
    }
    void account(uint64_t us) {
        if (!since || us<=accounted) return;
        log.time[log.kind] += us-accounted;
        if (log.kind==Full) log.fullUs[whyFull]+=us-accounted;
        if (log.map==full) { accounted=us; return; }
        log.narrowUs+=us-accounted;
        if (us-accounted>11000000) accounted=us-11000000;
        while (accounted<us) {
            const auto s=accounted/1000000, i=s%11;
            if (second[i]!=s) {
                second[i]=s;
                for (auto &v:dwell[i]) v=0;
            }
            const auto end=(s+1)*1000000;
            const auto stop=end<us ? end : us;
            dwell[i][log.kind]+=stop-accounted;
            accounted=stop;
        }
    }
    void snapshot(uint64_t us, uint64_t interval) {
        account(us);
        log.scanAge=log.scans ? us-lastScan : 0;
        log.held=us<hold;
        nanFill.snapshot(us);
        for (unsigned k=0;k<Kinds;++k) {
            uint64_t duration=0;
            for (unsigned i=0;i<11;++i)
                if (us/1000000>second[i] && us/1000000-second[i]<=10) duration+=dwell[i][k];
            log.expected[k]=interval ? (duration+interval/2)/interval : 0;
            log.heard[k]=beacons[k].total(us);
        }
    }
    void scan(uint64_t us, bool background) {
        ++log.scans;
        log.background+=background;
        lastScan=us;
    }
    unsigned slots() const {
        if (!canBuild()) return 0;
        return unsigned(log.advertised)*0x101u;
    }
    void change(Kind k, uint64_t us) {
        // A change of pairs within Idle also needs a fresh sync and settle.
        if (log.kind==k && log.advertised==maskOf(k)) return;
        account(us);
        log.kind=k;
        log.advertised=maskOf(k);
        if (k==Full) {
            fullAt=us;
            wake=false;
            whyFull=us<hold ? Refused : (demand.last && us-demand.last<quietUs) ? Load :
                localRoot ? Settle :
                waiting ? Settle : Fitting;
        }
        published=0;
        ++log.changes;
    }
    void gone(uint64_t us) {
        account(us);
        change(Full,us);
        log.map=full;
        log.phase=log.guard=0;
        since=published=0;
        wake=false;
        action=waiting=lastSync=0;
        pairUs=0;
        localRoot=false;
        followSet=false;
        liveRole=nan_timing::Other;
        offers.read=false;
        offers.log.latestUs=0;
        fullAt=us;
        whyFull=Start;
        demand.reset();
        lastSearch=clockMissingSince=searchUntil=0;
        heardOnWalk=false;
        waitingTx.retryUs=0;
        anchored=missing=recovery=sending=adopting=false;
        request=full;
        after=Full;
    }
    void start(uint64_t us) {
        gone(us);
        since=accounted=lastTraffic=us;
        nanFill.yieldUntil=0;
    }
    void traffic(uint64_t us) {
        nanFill.yieldUntil=us+quietUs;
        lastTraffic=us;
    }
    void sync(uint64_t us) { if (!published) published=us; }
    bool fits(const nan_service::Anchor &a, unsigned r) const {
        const int d=nan_service::distance(a.phase,log.phase,period);
        return anchored && r==role && a.generation==clock.generation && a.timeline==clock.timeline &&
            unsigned(d<0 ? -d : d)<=log.guard/4 && a.guard<=log.guard &&
            !(cover(unsigned(log.advertised),a.phase,a.guard+drift) & ~log.map);
    }
    Do send(uint32_t bits, Kind k) {
        request=bits;
        after=k;
        sending=true;
        return SendMap;
    }
    /* A clock for a narrow shape that has none, without the whole map.
     * The slots the new clock asks for are added to the map first; only when the device
     * has taken that map do we build on the new clock (anchor()), so no frame of ours names
     * a slot the map does not hold. next() narrows to the new slots after our sync frame
     * has gone out and settled. From the walk the shape becomes the idle one. */
    nan_service::Anchor adoptClock{};
    unsigned adoptRole=0;
    bool adopting=false;
    void anchor(const nan_service::Anchor &a, unsigned r, uint64_t us) {
        anchored=true;
        role=r;
        clock=a;
        log.phase=a.phase;
        log.guard=a.guard;
        stable=us;
        published=0;
        clockMissingSince=0;
        wake=heardOnWalk=false;
    }
    /* The slots the new clock must find in the map are those the shape asks for now
     * and those our sync frames still name. The two differ when the idle pair moved since
     * the map was sent (it follows the group windows of the peers). With only the first
     * looked at, the old pair stays advertised on a clock whose map lacks it, the next pass
     * finds the clock unfit and takes it again (896 times on hardware), and the plan never
     * opens. Slots are only added here; change() narrows the advertisement afterwards. */
    Do adopt(const nan_service::Anchor &a, unsigned r, uint64_t us) {
        const Kind k=log.kind==Alone ? Idle : Kind(log.kind);
        const unsigned stillAdvertised=k==log.kind ? unsigned(log.advertised) : 0;
        const auto slots=cover(maskOf(k) | stillAdvertised,a.phase,a.guard+extra);
        if (k==log.kind && !(slots & ~uint32_t(log.map))) {
            anchor(a,r,us);
            return Nothing;
        }
        adoptClock=a;
        adoptRole=r;
        adopting=true;
        return send(slots | uint32_t(log.map),k);
    }
    /* What a narrow shape or the walk does without a clock. Load cannot wait for one.
     * A role with its clock at hand takes it on the spot. With no role nothing of ours is
     * built, so the map stays as it is and the walk begins once all is quiet. A role whose
     * clock is not at hand yet (a new master is measured over a few of its frames) waits
     * clockWaitUs for it, silent, on the slots it has. Only then the whole map is taken:
     * on it our frames need no placement, and the others are not left without them. */
    static constexpr uint64_t clockWaitUs=2000000;
    Do research(const nan_service::Anchor *a, unsigned r, uint64_t us) {
        if (wanted(us)==Full) return send(full,Full);
        const bool named=r==nan_timing::Root || r==nan_timing::Follower;
        if (!named) { clockMissingSince=0; return Nothing; }
        if (a) return adopt(*a,r,us);
        if (!clockMissingSince) clockMissingSince=us;
        return us-clockMissingSince<clockWaitUs ? Nothing : send(full,Full);
    }
    // A note can arrive during a sleeping command. Close TX on the old
    // clock immediately, even when the worker cannot change the map.
    // Age the actual sample, never the worker's most recent lookup of it.
    void observe(const nan_service::Anchor *a, unsigned r, const nan_timing::Window &w,
                 uint64_t us, bool note=false) {
        if (!a && !missing) ++log.noAnchor;
        missing=!a;
        if (!anchored) return;
        // Another role, master or lock is a new name for the
        // clock. Keep the plan if the new clock itself covers what is
        // advertised. With no role nothing is built, so the hold applies.
        {
            const bool named=r==nan_timing::Root || r==nan_timing::Follower;
            const bool same=r==role && (a ? a->generation==clock.generation && a->timeline==clock.timeline :
                r!=nan_timing::Root && w.generation==clock.generation && w.timeline==clock.timeline);
            // The new measurement decides, whatever the age of the old one.
            if (a && named && log.kind!=Full && (!same || expired(us)) && covers(*a)) {
                if (same) ++follow.resumed;
                else ++follow.carried;
                clock=*a;
                role=r;
                return;
            }
            if (!a && !named && log.kind!=Full) {
                if (us<=measured(clock)+rememberUs) {
                    ++follow.heldRole;
                    return;
                }
                ++follow.forgotten;
            }
        }
        if (r!=role) ++log.byRole;
        else if (r==nan_timing::Root && (!a || a->generation!=clock.generation)) ++log.byGeneration;
        else if (r==nan_timing::Root && a->timeline!=clock.timeline) ++log.byTimeline;
        // The anchor names its own clock. A window end can still carry the lock before it.
        else if (r!=nan_timing::Root && (a ? a->generation : w.generation)!=clock.generation) ++log.byGeneration;
        else if (r!=nan_timing::Root && (a ? a->timeline : w.timeline)!=clock.timeline) ++log.byTimeline;
        else if (expired(us)) ++log.byAge;
        else if (a && !fits(*a,r)) ++log.byPhase;
        else {
            if (a) clock=*a;
            else if (note) ++log.heldNotes;
            return;
        }
        anchored=false;
        ++log.reanchor;
    }
    /* The plan's check of itself. Our sync frames must name 44 only in
     * slots the loaded map holds. No path should leave it otherwise; if one does, the others
     * send to us where we do not listen, and nothing in the plan's own steps ends that (on
     * hardware it needed Wi-Fi off and on). After lastingPasses passes and lastingUs of it the plan takes
     * the whole map, on which every slot is held, and fits a narrow shape anew.
     *
     * Troubleshooting. Devices missing in the Finder in both directions with the shape idle:
     * read "Plan self-check". "resets" counting means the plan found itself advertising a
     * slot it did not hold and took the whole map; the cause is then a step that changes the
     * clock, the map or the advertised slots without the other two. "not held now" above
     * lastingPasses means the reset itself is not taken (a command of the plan is out). */
    struct AdvertisedHeld {
        static constexpr unsigned lastingPasses=8;
        static constexpr uint64_t lastingUs=1000000;
        uint64_t resets=0, passesNow=0, sinceUs=0, lastResetUs=0;
        // True when the mismatch has lasted long enough to end it.
        bool lasted(bool unheld, uint64_t us) {
            if (!unheld) { passesNow=sinceUs=0; return false; }
            if (!passesNow++) sinceUs=us;
            return passesNow>lastingPasses && us-sinceUs>=lastingUs;
        }
        void reset(uint64_t us) { ++resets; lastResetUs=us; passesNow=sinceUs=0; }
    } advertisedHeld;
    static_assert(sizeof(AdvertisedHeld)==4*8, "the self-check record the reader knows");
    // A slot our sync frames name now that the loaded map does not hold.
    bool advertisesUnheldSlot() const {
        if (log.map==full || !canBuild()) return false;
        return cover(unsigned(log.advertised),clock.phase,clock.guard) & ~uint32_t(log.map);
    }
    Do next(uint64_t us, const nan_service::Anchor *a, unsigned r, bool owned, bool bulk,
            const nan_timing::Window &w) {
        publishTick(us);
        enterRole(r,us);
        consider(us,owned,bulk);
        if (!sending && us-lastTraffic>=quietUs) demand.first=Demand::None;
        if (!since || owned || sending) return Nothing;
        if (advertisedHeld.lasted(advertisesUnheldSlot(),us)) {
            advertisedHeld.reset(us);
            anchored=adopting=false;
            return send(full,Full);
        }
        bool handled;
        const auto result=walk(us,r,handled);
        if (handled) return result;
        if (log.kind==Full)
            reason(us,recovery || us<hold ? Refused :
                demand.last && us-demand.last<quietUs ? Load :
                localRoot ? Settle :
                r==nan_timing::Other ? (action ? Settle : Start) : Fitting);
        observe(a,r,w,us);
        const bool mustBeFull=recovery || us<hold;
        if (!mustBeFull && !anchored && log.kind!=Full) return research(a,r,us);
        if (mustBeFull || (!anchored && !a)) {
            if (recovery || log.map!=full) return send(full,Full);
            change(Full,us);
            return Nothing;
        }
        if (!anchored) {
            stable=us;
            log.anchorWaitUs=localRoot ? 0 : us-fullAt;
            if (log.anchorWaitUs>log.maxAnchorWaitUs) log.maxAnchorWaitUs=log.anchorWaitUs;
            anchored=true;
            role=r;
            log.phase=a->phase;
            log.guard=a->guard;
            clock=*a;
        }
        // Full sync first. Idle publication then starts the usual map settle.
        if (localRoot && log.kind==Full && !published) return Nothing;
        if (!localRoot && us-stable<stableUs) {
            if (log.kind==Full && whyFull==Fitting) reason(us,Stable);
            return Nothing;
        }
        const auto *measuredNow=a;
        a=&clock;
        const Kind k=wanted(us);
        const unsigned mask=maskOf(k);
        const auto bits=cover(mask,unsigned(log.phase),unsigned(log.guard)+extra);
        if (cover(mask,a->phase,a->guard+drift) & ~bits) {
            ++log.byPhase;
            // A small drift can cross a bitmap edge during settlement.
            ++log.reanchor;
            anchored=false;
            // On a narrow shape the clock is taken again without the whole map.
            return log.kind==Full ? send(full,Full) : research(measuredNow,r,us);
        }
        if (mask & ~log.advertised) {
            // Traffic can arrive before idle has settled. Confirm the
            // wider map first and give the new promise its own settle time.
            return send(bits | uint32_t(log.map),k);
        }
        change(k,us);
        if (bits!=log.map && published && us-published>=settleUs) return send(bits,k);
        return Nothing;
    }
    void answer(uint64_t us, bool accepted) {
        if (!sending) return;
        sending=false;
        if (after==Alone) {
            log.stepUs=us-requestedAt;
            if (log.stepUs>log.maxStepUs) log.maxStepUs=log.stepUs;
            if (accepted) {
                ++log.steps;
                ++position;
                if (due<=us) due=us+2*period;
            } else ++log.stepRefused;
        }
        if (!accepted) reason(us,Refused);
        if (!accepted) {
            ++log.refused;
            hold=us+holdUs;
            recovery=true;
            anchored=adopting=false;
            return;
        }
        recovery=false;
        account(us);
        if (request!=full) ++log.narrowSent;
        if (after==Full) wake=false;
        if ((narrow() || log.kind==Alone) && after==Full) demand.accepted(us);
        log.map=request;
        change(after,us);
        if (adopting) anchor(adoptClock,adoptRole,us);
        adopting=false;
    }
    // X runs on the whole map only; bulk has taken it before X is asked. The clock, the role
    // and X's own plan are not looked at: no narrower map carries X.
    bool allowX(const nan_service::Anchor &, unsigned, const nan_service::Plan &) const {
        if (!since || nanFill.owns()) return false;
        if (sending || recovery) return false;
        return log.kind==Full && log.map==full;
    }
    // GP2 wraps at an exact multiple of the sequence length. Test the live
    // timeline as well as the anchor that authorized the programmed map.
    unsigned room(uint32_t stamp, uint32_t origin) const {
        if (!canBuild()) return 0;
        if (log.kind==Full) return UINT32_MAX;
        const unsigned pos=(stamp-origin)%period;
        unsigned left=0;
        for (unsigned i=0;i<8 && (log.advertised & (1u<<((pos/eaw+i)%8)));++i)
            left+=eaw;
        return left ? left-pos%eaw : 0;
    }
};
}
