// SPDX-License-Identifier: GPL-2.0
// The frames of the private transmit path that are with the device: whose memory is whose.
// Holds Bodies, the ledger of the body areas the device reads from; Record, what the end
// of a frame needs to know of the frame on the air; Train, the order of the frames that
// are out; Depth and Watch, which decide in windows of ten seconds how many frames may be
// with the device at a time; Unit, the frames given together under one reservation;
// Pipeline; and the diagnosis of late sync frames and of the gaps between them.
// Used by the driver class in ItlIwx.hpp.
#pragma once
#include <stdint.h>
#include <stddef.h>

/* One region of memory for the body of a frame, and an end of a frame that reads what it
 * needs from the frame being built, hold only while one frame is with the device.
 *
 * So there are up to AreasMost body areas. An area is Free, Filled (a body was copied into
 * it and the frame is not yet given to the device) or AtDevice (the device may read it). It
 * becomes Free again in three ways only:
 *   - unsent(): the frame was never given to the device;
 *   - done(): the device let go of that frame, by its report or by the proved answer to a
 *     flush, named by the frame's key;
 *   - stopped(): a proved stop of the device's bus mastering.
 * Nothing else frees an area, and the memory of the areas is freed only when none is Filled
 * or AtDevice, or after stopped().
 *
 * With each area lies the record of the frame that is in it: what the end of a frame needs
 * to know of the frame on the air, written when the frame is given to the device.
 *
 * An area is the device's until the end of its own frame, named by its key, or a stop of
 * the device; the end of another frame never frees it. Below are the order of the frames
 * given together (Train) and the watch that decides how many may be (Depth). */
namespace awdl_flight {

enum : unsigned { AreasMost = 8, SmallBytes = 4096, TallBytes = 3*4096 };
enum : uint8_t { Free, Filled, AtDevice };
enum : uint8_t { NoKind, Sync, Reply, Data };

struct Key {
    uint64_t epoch = 0;
    uint32_t index = 0, queue = 0;
    constexpr bool same(const Key &o) const { return epoch == o.epoch && index == o.index && queue == o.queue; }
};

/* What the end of a frame reads of the frame on the air. `to` and `action` are in memory
 * only and are never published. */
struct Record {
    Key key{};
    uint8_t kind = NoKind, group = 0, bundle = 0;
    uint16_t frameSize = 0, airSize = 0, sequence = 0;
    uint8_t to[6]{};
    uint8_t action[6]{}; // octets 24 to 29 of the frame: the action of a reply
    uint64_t givenNs = 0;
    uint32_t longBody = 0; // The body of a long frame of the peer queue, 0 for any other.
    // From the frame as built (`frame`, `frameSize`) and, for several packets in one frame, the size on the air.
    static constexpr Record of(Key key, uint8_t kind, const uint8_t *frame, unsigned frameSize, bool bundled, unsigned airSize, uint64_t givenNs) {
        Record r;
        r.key = key; r.kind = kind; r.bundle = bundled; r.givenNs = givenNs;
        r.frameSize = uint16_t(frameSize > 0xffff ? 0xffff : frameSize);
        r.airSize = uint16_t(airSize > 0xffff ? 0xffff : airSize);
        if (frame && frameSize >= 24) {
            r.group = frame[4]&1;
            for (unsigned i = 0; i < 6; ++i) r.to[i] = frame[4+i];
            r.sequence = uint16_t(unsigned(frame[22] | frame[23] << 8) >> 4);
            for (unsigned i = 0; i < 6 && 24+i < frameSize; ++i) r.action[i] = frame[24+i];
        }
        return r;
    }
    // The facts two records of one frame must share (not the key and not the time).
    constexpr bool sameFrame(const Record &o) const {
        if (kind != o.kind || group != o.group || bundle != o.bundle || frameSize != o.frameSize || airSize != o.airSize ||
            sequence != o.sequence) return false;
        for (unsigned i = 0; i < 6; ++i) if (to[i] != o.to[i] || action[i] != o.action[i]) return false;
        return true;
    }
};

struct Bodies {
    uint8_t state[AreasMost]{};
    Key owner[AreasMost]{};
    uint8_t areas = 0, tallAreas = 0, next = 0; // the areas below tallAreas also have a tall region
    uint64_t taken = 0, gave = 0, unsentCount = 0, released = 0, stopReleased = 0, noArea = 0, wrongRelease = 0, wrongGive = 0,
        usedBy[AreasMost]{};

    // The memory exists: `count` areas, the first `tall` of them with a tall region. All are Free.
    constexpr void opened(unsigned count, unsigned tall) {
        areas = uint8_t(count > AreasMost ? AreasMost : count);
        tallAreas = uint8_t(tall > areas ? areas : tall);
        next = 0;
        for (unsigned i = 0; i < AreasMost; ++i) { state[i] = Free; owner[i] = Key{}; }
    }
    // The memory is gone.
    constexpr void closed() { areas = tallAreas = next = 0; for (unsigned i = 0; i < AreasMost; ++i) { state[i] = Free; owner[i] = Key{}; } }
    constexpr unsigned out() const { unsigned n = 0; for (unsigned i = 0; i < areas; ++i) n += state[i] == AtDevice; return n; }
    constexpr unsigned busy() const { unsigned n = 0; for (unsigned i = 0; i < areas; ++i) n += state[i] != Free; return n; }
    // The memory of the areas may be freed without a stop of the device.
    constexpr bool mayFree() const { return !busy(); }
    // An area for a body, in turn; -1 when none that fits is Free. A tall body needs an area with a tall region.
    constexpr int take(bool tall) {
        const unsigned among = tall ? tallAreas : areas;
        for (unsigned n = 0; n < among; ++n) {
            const unsigned i = (next+n) % among;
            if (state[i] != Free) continue;
            state[i] = Filled; owner[i] = Key{};
            next = uint8_t((i+1) % areas);
            ++taken; ++usedBy[i];
            return int(i);
        }
        ++noArea;
        return -1;
    }
    // The frame was not given to the device after all.
    constexpr void unsent(int i) {
        if (i < 0 || unsigned(i) >= areas || state[i] != Filled) { ++wrongRelease; return; }
        state[i] = Free; ++unsentCount;
    }
    // The frame is given to the device: from here the device may read the area.
    constexpr bool given(int i, Key key) {
        if (i < 0 || unsigned(i) >= areas || state[i] != Filled) { ++wrongGive; return false; }
        state[i] = AtDevice; owner[i] = key; ++gave;
        return true;
    }
    // The area of the frame with this key that is with the device, or -1.
    constexpr int find(Key key) const {
        for (unsigned i = 0; i < areas; ++i) if (state[i] == AtDevice && owner[i].same(key)) return int(i);
        return -1;
    }
    // The device let go of the frame with this key: its area is Free. -1 when no area is that frame's.
    constexpr int done(Key key) {
        const int i = find(key);
        if (i < 0) { ++wrongRelease; return -1; }
        state[i] = Free; ++released;
        return i;
    }
    // A proved stop of the device's bus mastering: it reads nothing any more.
    constexpr unsigned stopped() {
        unsigned n = 0;
        for (unsigned i = 0; i < areas; ++i) if (state[i] != Free) { state[i] = Free; ++n; }
        stopReleased += n;
        return n;
    }
};

/* A report names its frame by the low 12 bits of the position after it.
 * Whether a report is one of the interval before of its queue: its number lies in the
 * `previousLength` positions before the base of the interval, and it names no frame queued now.
 * Without the second part the answer is wrong once the frames of two intervals pass 4096. */
constexpr bool reportOfIntervalBefore(unsigned base, unsigned previousLength, unsigned number, bool namesQueuedFrame) {
    return ((base-number)&4095u) < previousLength && !namesQueuedFrame;
}
/* The number in a report is the device's reclaim point. How many frames queued before the frame it
 * names the device has let go of with it: 0 when it names the oldest, NotQueued when it names no
 * frame of the `queued` ones from `tail`. `ringCount` is a power of two. */
static constexpr unsigned NotQueued = ~0u;
constexpr unsigned framesBeforeReclaim(unsigned tail, unsigned named, unsigned queued, unsigned ringCount) {
    const unsigned before = (named-tail)&(ringCount-1);
    return before < queued ? before : NotQueued;
}

/* The sync frames of ours that were late or missed, by window of the watch.
 * `count` is the arm's own count as it stands; a rise since the last look is that many late frames;
 * another arm begins its count anew. A window that closes puts its number into a bin. */
struct LateWindows {
    enum : unsigned { Bins = 5 }; // 0, 1 to 2, 3 to 5, 6 to 10, more
    uint64_t seen = 0, seenFor = 0, inWindow = 0, windows = 0, total = 0, most = 0, bins[Bins]{};
    constexpr void look(uint64_t arm, uint64_t count) {
        if (arm != seenFor) { seenFor = arm; seen = count; return; }
        if (count > seen) inWindow += count-seen;
        seen = count;
    }
    constexpr void close() {
        ++windows; total += inWindow;
        if (inWindow > most) most = inWindow;
        ++bins[!inWindow ? 0 : inWindow <= 2 ? 1 : inWindow <= 5 ? 2 : inWindow <= 10 ? 3 : 4];
        inWindow = 0;
    }
};

/* The time from one hand-over of a sync frame of ours to the next, and what
 * the service did meanwhile: how each of its passes ended, in how many the owner held a frame at the
 * device, waited for a fence, or the arm was not live, how many units of the route were given, and
 * the last cause an arm ended for. Kept of the longest such time in which a unit of the route was
 * given, and the longest of all beside it. */
struct SyncGap {
    enum : unsigned { Exits = 16 };
    struct Seen { uint64_t ns = 0, units = 0, passes = 0, held = 0, fence = 0, notLive = 0, trip = 0, exits[Exits]{}; };
    uint64_t lastNs = 0, longestAnyNs = 0, sent = 0;
    Seen now, longest;
    constexpr void pass(unsigned exit, bool held, bool fence, bool live, unsigned trip) {
        if (!lastNs) return;
        ++now.passes; now.held += held; now.fence += fence; now.notLive += !live;
        if (trip) now.trip = trip;
        ++now.exits[exit < Exits ? exit : Exits-1];
    }
    constexpr void unit() { if (lastNs) ++now.units; }
    constexpr void handed(uint64_t nowNs) {
        ++sent;
        if (lastNs && nowNs > lastNs) {
            now.ns = nowNs-lastNs;
            if (now.ns > longestAnyNs) longestAnyNs = now.ns;
            if (now.units && now.ns > longest.ns) longest = now;
        }
        lastNs = nowNs; now = Seen{};
    }
};

/* The frames given to the device one after the other and not yet ended, oldest first. The
 * device reports the end of each frame by itself and in the order it was given them; any
 * other order is a fault. A flush returns every frame still out, oldest first, each once. */
struct Train {
    Key keys[AreasMost]{};
    uint8_t first = 0, count = 0; // a ring of the frames out
    uint64_t ends = 0, outOfOrder = 0, notOurs = 0, flushedBack = 0, full = 0;
    enum End : uint8_t { InOrder, OutOfOrder, NotOurs };
    constexpr unsigned out() const { return count; }
    constexpr bool given(Key key) {
        if (count >= AreasMost) { ++full; return false; }
        keys[(first+count) % AreasMost] = key; ++count;
        return true;
    }
    constexpr bool holds(Key key) const {
        for (unsigned i = 0; i < count; ++i) if (keys[(first+i) % AreasMost].same(key)) return true;
        return false;
    }
    // The end of the frame with this key. Only the oldest frame out may end.
    constexpr unsigned end(Key key) {
        if (count && keys[first].same(key)) { first = uint8_t((first+1) % AreasMost); --count; ++ends; return InOrder; }
        if (holds(key)) { ++outOfOrder; return OutOfOrder; }
        ++notOurs;
        return NotOurs;
    }
    // A flush took back what was still out: the keys in the order they were given, each once; nothing is out then.
    constexpr unsigned flushed(Key *back) {
        const unsigned n = count;
        for (unsigned i = 0; i < n; ++i) back[i] = keys[(first+i) % AreasMost];
        first = 0; count = 0; flushedBack += n;
        return n;
    }
};

/* How many frames may be with the device at a time. It begins at 1. After GoodWindows good
 * windows in a row it goes up one step, to at most `most`. A window that harms (most frames
 * failed, or our action frames below half) takes it down one step and the count of good
 * windows begins anew.
 * After a fault it takes consecutive, fully acknowledged single units with a clean ledger
 * before the depth is restored. */
struct Depth {
    enum Why : uint8_t { NoFault, WrongRelease, WrongGive, Missing, Differs, Order, NoArea };
    enum : unsigned { GoodWindows = 3 };
    uint8_t now = 1, most = 1, good = 0, fault = NoFault;
    // Where the depth begins and how many good windows a step up takes; set before open().
    uint8_t first = 1, need = GoodWindows;
    uint64_t ups = 0, downs = 0, faults = 0;
    enum : unsigned { CleanUnits = 32, Events = 16, GoodStep = 7, HarmedStep = 8 };
    uint8_t clean = 0, resume = 1;
    uint64_t changes = 0, restores = 0, events[Events]{};
    // Low bytes are reason, from, to and restore flag. The reader supplies the ordinal.
    constexpr void change(unsigned why, uint8_t to, bool restore = false) {
        events[changes++ % Events] = why | (unsigned(now)<<8) | (unsigned(to)<<16) | (unsigned(restore)<<24);
        now = to;
    }
    constexpr void finished(bool cleanAck) {
        if (!fault) return;
        if (!cleanAck) { clean = 0; return; }
        if (++clean < CleanUnits) return;
        change(fault,resume,true);
        ++restores;
        fault = NoFault; good = clean = 0;
    }
    constexpr void ramp(unsigned from, unsigned windows) {
        first = uint8_t(from < 1 ? 1 : from > AreasMost ? AreasMost : from);
        need = uint8_t(windows < 1 ? 1 : windows > 255 ? 255 : windows);
    }
    constexpr void open(unsigned upTo) {
        most = uint8_t(upTo < 1 ? 1 : upTo > AreasMost ? AreasMost : upTo);
        now = first < most ? first : most; good = 0;
    }
    constexpr unsigned allowed() const { return fault ? 1 : now; }
    constexpr void broke(unsigned why) {
        if (!fault) resume = now;
        fault = uint8_t(why);
        ++faults; change(why,1); good = clean = 0;
    }
    // A window of the watch that could be judged.
    constexpr void window(bool harmed) {
        if (fault) {
            if (harmed) { clean = 0; resume = 1; }
            return;
        }
        if (harmed) { if (now > 1) { change(HarmedStep,now-1); ++downs; } good = 0; return; }
        if (good < 255) ++good;
        if (good >= need && now < most) { change(GoodStep,now+1); ++ups; good = 0; }
    }
    /* The counts of faults as they stand, against what they were when last looked at: any
     * rise is a fault. `seen` is kept by the caller between looks. */
    struct Counts { uint64_t wrongRelease = 0, wrongGive = 0, missing = 0, differs = 0, order = 0, noArea = 0; };
    constexpr bool look(const Counts &is, Counts &seen) {
        const unsigned why = is.wrongRelease != seen.wrongRelease ? WrongRelease : is.wrongGive != seen.wrongGive ? WrongGive :
            is.missing != seen.missing ? Missing : is.differs != seen.differs ? Differs : is.order != seen.order ? Order :
            is.noArea != seen.noArea ? NoArea : NoFault;
        seen = is;
        if (why) broke(why);
        return why != NoFault;
    }
};

// One ring owner, two ordered publication units. Only a fully ramped route may pre-submit
// a second unit.
// Both debit the same fence before the first descriptor is visible.
struct Pipeline {
    enum : unsigned { Width = 4 };
    static constexpr unsigned limit(unsigned depth, unsigned areas, unsigned ring, bool named) {
        const unsigned wanted = depth == Width && named ? 2*Width : depth;
        const unsigned credits = ring > 1 ? ring-1 : 0;
        const unsigned available = areas < credits ? areas : credits;
        return !available ? 1 : wanted < available ? wanted : available;
    }
    static constexpr bool fits(unsigned frames, uint64_t room, unsigned air,
                               unsigned margin, unsigned fallback) {
        // For a pair allow the entire launch slack and both units' retry
        // cost before the *early* recovery timer, even on a shortened lease.
        return frames <= Width || (frames <= AreasMost &&
            room >= 1024ull + margin + fallback + 2ull*air);
    }
    static constexpr bool starts(unsigned ordinal) { return ordinal == 1 || ordinal == Width+1; }
    static constexpr bool ends(unsigned ordinal, bool last) { return last || ordinal == Width; }
};

// The v7 reply contains media duration, no start TSF. Estimate from
// response arrival. Keep batched/negative intervals out of the bins.
struct Gaps {
    uint64_t previous = 0, until = 0, counts[5]{}, sums[5]{}, invalid = 0, overlap = 0;
    constexpr void report(bool start, bool end, bool valid, uint64_t now,
                          unsigned media, uint64_t edge, bool continuous) {
        if (start && continuous && previous && now < until && now < edge) {
            if (!valid || !media) ++invalid;
            else if (now < previous+media) ++overlap;
            else {
                const uint64_t gap = now-previous-media;
                const unsigned bin = gap<500 ? 0 : gap<1000 ? 1 : gap<5000 ? 2 : gap<20000 ? 3 : 4;
                ++counts[bin]; sums[bin] += gap;
            }
        }
        previous = end && valid && media && now < edge ? now : 0;
        until = edge;
    }
};

// Snapshot the first peer EAW or local map edge at the doorbell.
// A host-outstanding descriptor is not proof of firmware queue occupancy.
struct Boundary {
    uint64_t edge = 0, nextEnd = 0;
    bool handover = false, stays = false;
    static constexpr Boundary at(uint64_t now, unsigned peerLeft, unsigned localLeft, bool sameNext, unsigned following) {
        const bool flip = localLeft && localLeft <= peerLeft;
        const uint64_t first = now+(flip ? localLeft : peerLeft);
        uint64_t limit = now+peerLeft+65536;
        if (flip && localLeft<peerLeft) limit = now+peerLeft;
        const uint64_t mapEnd = now+localLeft+(flip ? following : 0);
        return {first,mapEnd<limit ? mapEnd : limit,flip,sameNext};
    }
};
struct LinkProof {
    enum Field : unsigned { First, Second, Extended, SecondAck, SecondFailed, SecondUnknown,
        Held, MapFirst, SameNext, AbsentNext, Returned, Cross, CrossAck, CrossFailed,
        CrossUnknown, Beyond, MapCross, MapAck, MapFailed, MapUnknown, Cooldowns, Recovered, Fields };
    uint64_t n[Fields]{};
    unsigned cooldown = 0;
    // c109 has one shared owner and no verified pause. Evaluate the
    // eligibility predicate for observation only. No fence is extended.
    constexpr bool candidate(Boundary b) const { return b.handover && b.stays && !cooldown; }
    constexpr void finish(Boundary b, uint64_t now, bool held, bool returned,
                          bool ack, bool failed, bool second) {
        if (second) ++n[ack ? SecondAck : failed ? SecondFailed : SecondUnknown];
        if (held) {
            ++n[Held];
            n[MapFirst] += b.handover;
            if (candidate(b)) ++n[SameNext];
            if (!b.stays) ++n[AbsentNext];
        }
        n[Returned] += returned;
        if (now >= b.edge) {
            ++n[Cross];
            n[MapCross] += b.handover;
            const bool late = now >= b.nextEnd;
            n[Beyond] += late;
            ++n[late ? CrossUnknown : ack ? CrossAck : failed ? CrossFailed : CrossUnknown];
            if (b.handover)
                ++n[late ? MapUnknown : ack ? MapAck : failed ? MapFailed : MapUnknown];
            if (!ack || late) {
                if (!cooldown) ++n[Cooldowns];
                cooldown = Depth::CleanUnits;
            }
        } else if (cooldown && ack && !held) {
            if (!--cooldown) ++n[Recovered];
        }
    }
};

/* The frames given together under one reservation of the owner: one
 * peer, one rate, one window. The owner knows the unit by one token; the frames differ by their
 * place in the ring. What belongs to the unit and not to a frame is kept here between the first
 * frame's hand-over and the last frame's end. Packets that go back to the queue are put back
 * when the unit ends, the newest frame's first, so that they stand at the head in their order. */
struct Unit {
    uint8_t planned = 1, given = 0, ended = 0, againCount = 0;
    bool unknown = false, acked = false, heldRefused = false, heldAccepted = false;
    uint32_t usedUs = 0;
    int8_t again[AreasMost]{};
    uint64_t lastEndNs = 0;
    constexpr void begin(unsigned n) { *this = Unit{}; planned = uint8_t(n < 1 ? 1 : n > AreasMost ? AreasMost : n); }
    constexpr bool back(int area) {
        if (area < 0 || unsigned(area) >= AreasMost || againCount >= AreasMost) return false;
        for (unsigned i = 0; i < againCount; ++i) if (again[i] == area) return false; // an area's packets go back once
        again[againCount++] = int8_t(area);
        return true;
    }
    // The areas whose packets go back, in the order to put them back: the newest frame's first. Each once.
    constexpr unsigned takeBack(int8_t *areas) {
        const unsigned n = againCount;
        for (unsigned i = 0; i < n; ++i) areas[i] = again[n-1-i];
        againCount = 0;
        return n;
    }
};

/* The windows of the watch: ten seconds of the route's ends by the device's report, and of our
 * action frames handed to the device. Good: at least EndsLeast ends, at most a tenth of them
 * failed, and our action frames at their rate. Harmed: most of at least eight ends failed, or
 * the route busy and our action frames below SyncLeast in ten seconds. Anything else is not
 * judged. */
struct Watch {
    enum : unsigned { NotJudged, Good, Harmed, EndsLeast = 50, SyncLeast = 15 };
    static constexpr uint64_t WindowNs = 10000000000ull;
    uint64_t fromNs = 0, good = 0, harmed = 0, thin = 0;
    uint32_t ended = 0, failed = 0, sync = 0;
    constexpr void end(bool failure) { ++ended; if (failure) ++failed; }
    constexpr unsigned close(uint64_t now) {
        if (!fromNs) { fromNs = now; return NotJudged; }
        if (now < fromNs || now-fromNs < WindowNs) return NotJudged;
        const uint64_t span = now-fromNs;
        const uint64_t syncIn = uint64_t(sync)*WindowNs/span;
        unsigned verdict = NotJudged;
        if (ended >= 8 && uint64_t(failed)*2 > ended) verdict = Harmed;
        else if (ended >= EndsLeast && syncIn < SyncLeast) verdict = Harmed;
        else if (ended >= EndsLeast && uint64_t(failed)*10 <= ended) verdict = Good;
        fromNs = now; ended = failed = sync = 0;
        ++(verdict == Good ? good : verdict == Harmed ? harmed : thin);
        return verdict;
    }
};

}
