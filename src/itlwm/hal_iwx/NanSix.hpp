// SPDX-License-Identifier: GPL-2.0
// A schedule entry on channel 6, receive only. Holds the helpers that name its windows
// in the firmware schedule, Recovery (one restart per faulted device generation) and Six,
// the state of the link on 6 with its counters and its command paths. The paths a scan, a
// departure and the worker take are templates here, so the host test runs the code the
// driver runs. Used by ItlIwxNanSix.inc, ItlIwxBz.inc, ItlIwxBzTransport.inc and ItlIwx.hpp.
//
// The schedule holds two entries, 44 and 6, in the form X already runs; the idle fill
// leaves while 6 stands. The windows are named only behind a fresh follower whose master
// names 6 in slot 0 or 8. One retry policy, a bounded undo, and a fault hold that an
// asynchronous fault also arms.
//
// The firmware schedule has three entries and repeats every 512 TU, so a
// slot and the slot eight later are on the same channel. The link on 6 has
// no station and no queue: nothing is sent on 6 and 6 is not advertised.
//
// Ownership lasts from before ADD until REMOVE is acknowledged, or until the
// device that held the link has been stopped. Every hold is a time. The link belongs to
// one device generation and is retired with it.
//
// The link is fixed: the link on 6 and its context are set up with the NAN link and
// removed with it. What changes while it stands is only whether the schedule names its
// windows: one schedule command. There is no removal before a scan, before X or during a
// departure, and no restart is asked from here: the first fault of a running device asks
// for it, once per faulted generation, where the fault is taken (Recovery).
#pragma once
#include "AwdlLink.hpp"
#include "NanPlan.hpp"

namespace nan_six {
constexpr unsigned link=1, context=2, channel=6, pairs=1; // AWDL slots 0 and 8
constexpr uint64_t refusedUs=600000000, faultUs=3600000000ULL, againUs=10000000;
// A fault this soon after the removal is still laid to the entry.
constexpr uint64_t exposedUs=5000000;
// A scan request keeps the entry away for this long, until the scan flags say the same.
constexpr uint64_t scanUs=3000000;
// A follower seen this recently still counts: one missed measurement is no departure.
constexpr uint64_t freshUs=3000000;

// The windows of slots 0 and 8 that the 44 promise does not cover.
constexpr uint32_t windows(uint32_t map, unsigned phase) {
    return map==nan_plan::full ? 0 : nan_plan::cover(pairs,phase,0) & ~map;
}
// The master's own plan must name 6 in the pair we would listen in.
inline bool masterNames(const uint8_t *channels) {
    return channels && (channels[0]==channel || channels[8]==channel);
}

// Name the entry in a schedule that holds 44 alone: the same two-entry form
// as X, with our link and channel. 44 keeps every slot it has. Returns the
// windows actually named, 0 when the schedule has no room for them.
inline uint32_t apply(uint8_t *out, uint32_t bits) {
    const uint32_t on44=kgp_bz::le32(out);
    bits&=~on44;
    if (!bits || !on44 || out[22]!=0xff || out[34]!=0xff ||
        kgp_bz::le16(out+36)!=kgp_bz::NanAttributeBytes) return 0;
    kgp_bz::store32(out+12,bits);
    kgp_bz::nanChannelEntry(out+16,channel);
    out[22]=link;
    auto *attr=out+38;
    kgp_bz::store16(out+36,kgp_bz::NanAttributeBytes+16);
    kgp_bz::store16(attr+1,kgp_bz::NanAttributeBytes+16-3);
    kgp_bz::copy(attr+22,attr+6,16);
    kgp_bz::store32(attr+29,bits);
    attr[34]=kgp_bz::nanOperatingClass(channel);
    kgp_bz::store16(attr+35,kgp_bz::nanChannelBit(channel));
    return bits;
}

// The sender's own slot of an AWDL action frame, 16 when it has none.
inline unsigned slotOf(const uint8_t *f, size_t n) {
    if (!f || n<40+3+31 || f[0]!=0xd0 || f[40]!=4 || kgp_bz::le16(f+41)<31) return 16;
    return (kgp_bz::le16(f+43+29)>>2)&15;
}

// What ends before net80211. A departure heard on 6 can never concern a
// 5 GHz station. Actions and data end only while the entry is ours; without
// it they go on as if there were no link on 6.
// station: the last proven station primary, kept until NAN has left (Six::station).
constexpr bool consumes(bool owned, unsigned heardOn, unsigned station, unsigned type) {
    return heardOn==channel && station>14 &&
        (type==0xc0 || type==0xa0 || (owned && (type==0xd0 || (type&0x0c)==8)));
}

// A device fault while the peer route's queue stands ends the route for the
// boot. Not when the fault is laid to the entry and the queue held nothing:
// the restart removes the queue, and the entry is held instead.
constexpr bool routeLatches(bool onX, bool onSix, bool queue, bool queueBusy, bool queueCommand) {
    return !onX && (queue || queueCommand) && !(onSix && !queueBusy && !queueCommand);
}
// Whether the route's queue holds anything: its own count, or the one frame
// at the device if that frame is on this queue. A sync on the multicast
// queue is not the route's.
constexpr bool routeBusy(int routeQueue, unsigned queued, bool dmaOutstanding, int dmaQueue) {
    return routeQueue>=0 && (queued || (dmaOutstanding && dmaQueue==routeQueue));
}
// Windows that must leave for X, or a scan that waits for them to leave, are
// not waited for longer than this by the clock.
constexpr uint64_t leaveUs=20000000;
constexpr unsigned ones(uint32_t v) { return unsigned(__builtin_popcount(v)); }

// The first fault of a running device asks for its restart: once, bound to
// the generation that faulted, wherever the fault is noticed and whether or
// not a command waits or an interrupt follows. A device that is starting or
// stopping is its starter's or stopper's to deal with.
struct Recovery {
    uint32_t generation=0;
    bool asked=false;
    uint64_t requests=0;
    bool first(uint32_t now, bool running, bool shutdown) {
        if (!running || shutdown || (asked && generation==now)) return false;
        asked=true;
        generation=now;
        ++requests;
        return true;
    }
};

// Children are removed from the last to the first. The first one that does
// not go stops the removal. Returns the last child that still stands, or
// first-1 when all are gone. child(n) says whether child n is gone.
template<class Child> unsigned unwind(unsigned last, unsigned first, Child child) {
    for (unsigned back=last; back>=first && back; --back) if (!child(back)) return back;
    return first ? first-1 : 0;
}

struct Six {
    enum Command { Phy, Add, Activate, Map, Inactive, Remove, Commands };
    // Sent and acknowledged; not handed to the device; handed and not
    // acknowledged; not tried or void because the device changed.
    enum Result { Acked, Unsent, Unsure, Stale };
    enum Where { On44, On6, OnStation, Elsewhere, Places };
    struct Record {
        uint64_t state=0, bits=0, adds=0, removes=0, errors=0, held=0, faults=0;
        uint64_t sent[Commands]{}, failed[Commands]{}, lastUs[Commands]{}, maxUs[Commands]{};
        uint64_t lastError=0, upUs=0, maxUpUs=0;
        // Schedules of any sender that were not handed over, or not answered;
        // windows taken back because admission was lost; AUTH settles; links
        // retired with their device; restarts asked at a first fault.
        // X kept waiting for the windows past the deadline.
        uint64_t unsent=0, unsure=0, aborted=0, settles=0, retired=0, restarts=0, overdue=0;
        // Scans: windows dropped first; deferred to the worker; refused;
        // replayed; deferred and given up after the deadline.
        uint64_t scanDrains=0, scanDeferred=0, scanRefused=0, scanReplays=0, scanLost=0;
        // AWDL frames heard on 6 in clean intervals. With the windows named: in
        // and out of them. Without: in and out of the windows they would be.
        // Frames of an interval with a scan, a change or a gap are discarded.
        uint64_t in6=0, out6=0, offIn6=0, offOut6=0, scan6=0, unplaced6=0, discarded6=0;
        // The time those slots were open, in the same intervals.
        uint64_t inUs=0, outUs=0, offInUs=0, offOutUs=0;
        uint64_t dropped6=0, departures6=0, unslotted=0, data[Places]{}, awdlData[Places]{};
        // Teardowns that stopped at a child that did not go; faults taken
        // while X ran beside the link on 6.
        uint64_t teardownStops=0, besideX=0;
        // AWDL frames on 6 by schedule slot, with and without the windows.
        uint32_t bit6[32]{}, offBit6[32]{};
        // The same frames with the windows named, by the link (all sixteen
        // values the device can name) and the channel context.
        uint32_t link6[16]{}, phy6[4]{};
        // By channel and the sender's own slot, whatever the entry's state.
        uint32_t sync[Places][16]{}, master[Places][16]{};
        // Our own sync frames handed to the device. All of them are on 44.
        uint32_t sentSync[16]{};
    } log;
    // The frames of the interval that is still open.
    struct Pending {
        uint16_t slot[33]{}; // 32: no clock placed it
        uint16_t link[16]{}, phy[4]{};
        uint32_t frames=0;
    } pending;
    uint64_t retry=0, exposedUntil=0, quietUntil=0, freshUntil=0, accounted=0, xSince=0, owedSince=0;
    uint32_t bits=0;       // named in the last acknowledged schedule
    uint32_t would=0;      // the windows the entry would have now
    uint32_t life=0;       // the device generation of the link
    unsigned depth=0;      // 0 no link, 1 added, 2 active
    unsigned station=0;    // the last proven station primary, until NAN has left
    bool changing=false;
    bool doubt=false;      // a schedule may or may not stand unacknowledged
    bool lived=false;
    bool dirty=false;      // a scan request or a change since the last accounting
    bool owed=false, owedCache=false; // one deferred scan to replay
    bool owns() const { return changing || depth; }
    // The windows the device holds for certain.
    uint32_t standing() const { return depth==2 && !doubt ? bits : 0; }
    // The windows the device may hold.
    bool named() const { return depth==2 && (bits || doubt); }
    bool held(uint64_t us) const { return us<retry || us<quietUntil; }
    // The link itself waits only for a refusal's or a fault's hold, not for a scan's quiet.
    bool barred(uint64_t us) const { return us<retry; }
    // A fault now would be laid to the link.
    bool exposed(uint64_t us) const { return owns() || us<exposedUntil; }
    void hold(uint64_t until) { if (until>retry) retry=until; }
    // The device that held the link was stopped. Ownership, evidence, the
    // station and an owed scan go; the holds and the fault's tail stay.
    void retire() {
        if (depth || changing || doubt) ++log.retired;
        depth=0;
        bits=would=0;
        changing=doubt=lived=owed=owedCache=false;
        xSince=owedSince=0;
        dirty=true;
        freshUntil=0;
        station=0;
    }
    // Called wherever a generation is at hand. True when the link was another device's.
    bool settle(uint32_t generation) {
        if (!lived || life==generation) return false;
        retire();
        return true;
    }
    // The first fault of a device generation, seen while exposed.
    void fault(uint64_t us) {
        ++log.faults;
        hold(us+faultUs);
        snapshot(us);
    }
    void quiet(uint64_t us) {
        if (us+scanUs>quietUntil) quietUntil=us+scanUs;
        dirty=true;
    }
    void follower(uint64_t us) { freshUntil=us+freshUs; }
    // The deadlines, by the clock: at every worker pass, whether or not the
    // worker may do anything else, and at every request of X or of a scan.
    // xWaits: X runs or waits for its entry. True, once per deadline, when X
    // has waited twenty seconds for windows that still stand: the caller
    // asks for the restart. A deferred scan that old is given up.
    bool tend(uint64_t us, bool xWaits) {
        if (owed && us-owedSince>=leaveUs) {
            owed=owedCache=false;
            ++log.scanLost;
        }
        if (!xWaits || !named()) { xSince=0; return false; }
        if (!xSince) xSince=us;
        if (us-xSince<leaveUs) return false;
        xSince=us;
        ++log.overdue;
        return true;
    }
    // The station's primary while it is proven; zero does not replace it.
    void proven(unsigned primary) { if (primary) station=primary; }
    void released() { station=0; }
    // One handler for every schedule command, whoever sent it: the entry
    // itself, the fill, the plan, the link, X. named: the windows it gave to
    // 6. An acknowledgement says what the device holds. A command never
    // handed over changes nothing there; if it named the windows, they are
    // held as after any refused command. A command handed over and unanswered
    // may or may not stand, also when it took the windows away.
    void answered(uint32_t named, Result r, uint64_t us) {
        if (r==Stale) return;
        const uint32_t before=bits;
        if (r==Acked) {
            bits=depth==2 ? named : 0;
            doubt=false;
        } else if (r==Unsent) {
            if (named || before) { ++log.unsent; ++log.errors; }
            if (named) hold(us+refusedUs);
        } else {
            if (depth==2 && (named || before)) { doubt=true; ++log.unsure; ++log.errors; }
        }
        if (bits!=before || doubt) dirty=true;
    }
    void snapshot(uint64_t us) {
        log.held=held(us);
        log.state=depth | (log.held ? 4 : 0) | (doubt ? 8 : 0) | (owed ? 16 : 0);
        log.bits=standing();
    }
    void timed(Command c, uint64_t us) {
        log.lastUs[c]=us;
        if (us>log.maxUs[c]) log.maxUs[c]=us;
    }
    // Once per worker pass. A clean interval, with no scan request, no change
    // and no gap, commits its frames and its time together: the time is
    // shared between the slots inside the windows and the others, by their
    // number. Any other interval commits neither.
    void account(uint64_t us, uint32_t wouldNow) {
        const bool clean=accounted && us>accounted && us-accounted<=2000000 && !dirty && !changing;
        const uint32_t open=standing() ? standing() : would;
        if (clean) {
            const uint64_t dt=us-accounted, in=dt*ones(open)/32;
            (standing() ? log.inUs : log.offInUs)+=in;
            (standing() ? log.outUs : log.offOutUs)+=dt-in;
            for (unsigned i=0;i<32;++i) {
                if (!pending.slot[i]) continue;
                (standing() ? log.bit6 : log.offBit6)[i]+=pending.slot[i];
                (standing() ? (open&(1u<<i) ? log.in6 : log.out6) : (open&(1u<<i) ? log.offIn6 : log.offOut6))+=pending.slot[i];
            }
            log.unplaced6+=pending.slot[32];
            if (standing()) {
                for (unsigned i=0;i<16;++i) log.link6[i]+=pending.link[i];
                for (unsigned i=0;i<4;++i) log.phy6[i]+=pending.phy[i];
            }
        } else log.discarded6+=pending.frames;
        pending={};
        accounted=us;
        dirty=false;
        would=wouldNow;
    }
    // What the schedule should name now. Held windows only leave.
    uint32_t target(uint64_t us, uint32_t want) const { return held(us) ? 0 : want; }
    bool due(uint64_t us, uint32_t want) const {
        return depth==2 && !changing && (doubt || target(us,want)!=bits);
    }
    static Where place(unsigned ch, unsigned station) {
        return ch==awdl_link::wire() ? On44 : ch==channel ? On6 : ch && ch==station ? OnStation : Elsewhere;
    }
    // slot: the schedule slot of the reception, 32 when no clock places it.
    // link, phy: as the device names them, four and two bits.
    void heard(const uint8_t *f, size_t n, unsigned ch, bool scanning, unsigned slot, unsigned link, unsigned phy) {
        if (!f || n<24) return;
        const auto at=place(ch,station);
        const bool shaped=kgp_bz::nanAwdlShape(f,n);
        if (shaped && at==On6) {
            if (scanning) { ++log.scan6; dirty=true; }
            else if (pending.frames<0xffff) {
                ++pending.frames;
                ++pending.slot[slot<32 ? slot : 32];
                ++pending.link[link&15];
                ++pending.phy[phy&3];
            }
        }
        if ((f[0]&0x0c)==8) {
            ++log.data[at];
            if (shaped) ++log.awdlData[at];
            return;
        }
        if (!shaped) return;
        const unsigned own=slotOf(f,n);
        if (own<16) ++(f[30] ? log.master : log.sync)[at][own];
        else ++log.unslotted;
    }
    void sent(unsigned slot) { if (slot<16) ++log.sentSync[slot]; }

    // The paths below take the driver as `io`:
    //   uint32_t generation(); bool fault(); uint64_t now();
    //   Result send(Command,uint32_t named);  the link's commands, and for Map
    //       the plan's schedule naming these windows for 6
    //   bool eligible();   the station and the regulatory domain allow the link
    //   bool admit();      the windows may be named now, on evidence read now
    //   bool onThread(); bool claim(); void release();   the workers' fence
    //   void rescan(bool cache);   start the scan that was deferred
    // Every command sleeps. The generation it was sent on is carried across
    // the sleep, and an answer on another generation is void.

    template<class Io> Result command(Io &io, uint32_t g, Command c, uint32_t named) {
        if (io.generation()!=g) return Stale;
        ++log.sent[c];
        const auto before=io.now();
        Result r=io.send(c,named);
        if (io.generation()!=g) return Stale;
        timed(c,io.now()-before);
        // A fault of this device leaves its state unknown, whatever the answer was.
        if (io.fault() && r!=Unsent) r=Unsure;
        if (r!=Acked) { ++log.failed[c]; log.lastError=c; }
        if (c==Map) answered(named,r,io.now());
        else if (r==Unsent) { ++log.unsent; ++log.errors; }
        else if (r==Unsure) { ++log.unsure; ++log.errors; }
        return r;
    }
    // After the NAN link's own steps: the context, the link, its activation.
    // A step that is not taken leaves NAN as it is without the link on 6 and
    // holds the link for ten minutes. True when the link is active.
    template<class Io> bool up(Io &io) {
        const uint32_t g=io.generation();
        settle(g);
        if (depth || changing || io.fault() || barred(io.now()) || !io.eligible()) return depth==2;
        const auto begun=io.now();
        life=g;
        lived=true;
        changing=true;
        dirty=true;
        Result r=command(io,g,Phy,0);
        if (r==Acked) r=command(io,g,Add,0);
        if (r==Acked || r==Unsure) depth=1;      // Unanswered: it may stand.
        if (r==Acked) {
            r=command(io,g,Activate,0);
            if (r==Acked) { depth=2; ++log.adds; }
            // Not handed over: the link is known to be inactive, and goes again.
            else if (r==Unsent && command(io,g,Remove,0)==Acked) depth=0;
        }
        if (settle(io.generation())) return false;
        if (r!=Acked) hold(io.now()+refusedUs);
        else { log.upUs=io.now()-begun; if (log.upUs>log.maxUpUs) log.maxUpUs=log.upUs; }
        changing=false;
        snapshot(io.now());
        return depth==2;
    }
    // In the NAN link's teardown, before its own children. True when nothing
    // of the link on 6 is left on this device. False stops the teardown.
    template<class Io> bool down(Io &io) {
        const uint32_t g=io.generation();
        if (settle(g)) return true;
        if (!depth) return !changing;
        if (changing || io.fault()) return false;
        changing=true;
        dirty=true;
        bool gone=true;
        // The schedule without the windows first, then the link.
        if (depth==2 && named()) gone=command(io,g,Map,0)==Acked;
        if (gone && depth==2 && (gone=command(io,g,Inactive,0)==Acked)) depth=1;
        if (gone && depth==1 && (gone=command(io,g,Remove,0)==Acked)) {
            depth=0;
            bits=0;
            ++log.removes;
            exposedUntil=io.now()+exposedUs;
        }
        if (settle(io.generation())) return true;
        changing=false;
        snapshot(io.now());
        return gone && !depth;
    }
    // The worker, inside the fence: name the windows, move them or take them
    // out, with one schedule command. Naming them needs io.admit() before the
    // command and again after its answer.
    template<class Io> Result toggle(Io &io, uint32_t want) {
        const uint32_t g=io.generation();
        if (settle(g) || depth!=2 || changing || io.fault()) return Stale;
        uint32_t goal=target(io.now(),want);
        if (goal && !io.admit()) { goal=0; ++log.aborted; hold(io.now()+againUs); }
        if (goal==bits && !doubt) return Acked;
        changing=true;
        Result r=command(io,g,Map,goal);
        if (r==Acked && goal && !io.admit()) {
            // Admission was lost while the answer was waited for.
            ++log.aborted;
            hold(io.now()+againUs);
            r=command(io,g,Map,0);
        }
        if (settle(io.generation())) return Stale;
        changing=false;
        accounted=io.now();
        snapshot(io.now());
        return r;
    }
    // Before a scan starts. The link stays; only its windows leave the
    // schedule. 0: the scan may start. busy: it may not. On the work loop's
    // own thread nothing can be sent: with mayDefer the request is kept, the
    // worker takes the windows out and then starts that scan (replay).
    // counted: it is a scan, not a departure taking the same step.
    template<class Io> int scan(Io &io, bool mayDefer, bool cache, int busy, int stale, bool counted=true) {
        const uint32_t g=io.generation();
        quiet(io.now());
        settle(g);
        if (!named() && !changing) return 0;
        if (io.fault()) { log.scanRefused+=counted; return busy; }
        if (changing || io.onThread()) {
            if (!mayDefer) { log.scanRefused+=counted; return busy; }
            // Roaming takes precedence if a cache refresh and a roaming scan coincide.
            owedCache=cache && (!owed || owedCache);
            if (!owed) owedSince=io.now();
            owed=true;
            ++log.scanDeferred;
            return busy;
        }
        if (!io.claim()) { log.scanRefused+=counted; return busy; }
        changing=true;
        const Result r=command(io,g,Map,0);
        io.release();
        // The device was stopped while the command slept: this scan was the old device's.
        if (settle(io.generation()) || io.generation()!=g) return stale;
        changing=false;
        snapshot(io.now());
        if (r!=Acked || named()) { log.scanRefused+=counted; return busy; }
        log.scanDrains+=counted;
        return 0;
    }
    // The worker, after its toggle: the one deferred scan starts once the windows are out.
    template<class Io> bool replay(Io &io) {
        settle(io.generation());
        if (!owed || named() || changing || io.fault()) return false;
        const bool cache=owedCache;
        owed=owedCache=false;
        ++log.scanReplays;
        io.rescan(cache);
        return true;
    }
};
static_assert(sizeof(Six::Record)==8*(7+4*Six::Commands+3+7+5+7+4+3+2*Six::Places+2)+4*(64+16+4+16*(2*Six::Places+1)),
              "the published record");
}
