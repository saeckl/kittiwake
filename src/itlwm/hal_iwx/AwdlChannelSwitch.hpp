// SPDX-License-Identifier: GPL-2.0
// Time sharing of the one radio between the station's channel and AWDL on 44.
// The radio is on 44 only inside a discovery session of the private link, which is bound
// to a channel context of its own; between two sessions it is on the station's channel.
// Holds the rules for the slots the radio takes and for the session that covers them,
// Backoff, Counters, Presence (staying on 44 beyond the family's sequence while data
// waits, with its rate guard), OpeningLimit and Recovery (how often the path may open and
// when a latch lifts by itself), Width (the context at 80 MHz) and State. Included by
// AwdlChannels.hpp, AwdlCoverage.hpp, AwdlRootPsf.hpp and AwdlTxOwner.hpp.
#pragma once
#include "AwdlLink.hpp"
#include <stdint.h>
#include "AwdlParts.hpp"

namespace awdl_switch {
constexpr unsigned tu = 1024, slotUs = 64*tu, slots = 16;
// The station keeps at least this many slots of a cycle.
constexpr unsigned stationSlots = 4;
// The slots left to the station when the plan itself leaves fewer: every second run of
// four, so that the station is never away from its access point for more than four slots.
constexpr uint16_t stationBlock = 0xf0f0;
// The station is never away from its channel for more than this many slots in a row, and
// has at least one slot of its own between two absences.
constexpr unsigned absentSlots = 4;
// A session is requested this long before its first slot. None is shorter than the
// shortest, and none longer than the longest absence.
constexpr unsigned leadUs = 8*tu, shortestUs = 32*tu, longestUs = absentSlots*slotUs;
// A session that has not started this long after its request is taken back. A start
// inside this limit is taken even when it is later than the session is long.
constexpr unsigned startLimitUs = 150000;

// Only a station in the band segment of 44. The profile, DFS, ownership and
// concurrent-44 tests still apply.
inline bool away(unsigned primary) {
    // 149 is not beside 44: another band segment, where the profile gives 44 no leave to send.
    // With the link on 149 (awdl_link) every other 5 GHz channel of the station is beside it.
    return AWDL_PART_CHANNEL_SWITCH && awdl_link::beside(awdl_link::wire(),primary);
}
inline bool served(unsigned primary) { return primary == awdl_link::wire() || away(primary); }
// Station channels on which the follower report may open. The report itself stays the
// measured one: what the radio heard of the master in its own sessions on 44.
inline bool reports(unsigned primary) {
    return primary == awdl_link::wire() || (AWDL_PART_REPORT_BESIDE_44 && away(primary));
}

// A peer counts as present on 44 for this long after its last frame was received there. In
// the measured trial every acknowledged frame followed the peer's last frame by at most
// 33 ms, and every unanswered one by more than 300 ms.
constexpr uint64_t heardNowNs = 48ull*tu*1000;
// On the NAN link the radio does not leave 44, and the peer's own sequence already bounds
// a frame to the slots it names on 44. On hardware, with a
// phone as the peer, the 48 TU made both sides wait: the phone sent nothing while it waited
// for our data or our acknowledgements, we sent nothing because it had been silent for
// 49 ms, and the exchange went on with its next sync frame, 66 to 260 ms later. That was
// 456 times and 29 s of the 47 s both were on 44 in four transfers. The 77 frames that did
// leave later than 50 ms after its last one were all answered at the first try.
constexpr uint64_t heardLinkNs = uint64_t(KGP_BE200_NAN_HEARD_TU)*tu*1000;
constexpr uint64_t heardLimitNs = AWDL_PART_NAN_AWDL ? heardLinkNs : heardNowNs;
// Whether a frame for one peer may be given to the device: always with the station on 44,
// and with the link beside 44 only while the peer was just heard. A frame heard after the
// caller took its time counts as heard.
inline bool peerThere(bool linked, uint64_t heardNs, uint64_t hostNs) {
    if (!AWDL_PART_PEER_HEARD_NOW || !linked) return true;
    return heardNs && (hostNs < heardNs || hostNs-heardNs <= heardLimitNs);
}
// A held frame is flushed before its completion only here: the link is beside 44, the
// session has ended, so the radio has left 44, the frame was declared held, the device
// still has it and no flush was asked for it yet.
// A held frame of the peer queue does not wait for the session end:
// the device does not serve it again in that session.
inline bool flushHeldNow(bool linked, unsigned session, bool held, bool completed, bool flushAsked, bool withDevice,
                         bool onPeerQueue = false) {
    return AWDL_PART_FLUSH_HELD_OFF_44 && linked && (!session || (AWDL_PART_PEER_QUEUE_MOVE_HELD && onPeerQueue)) &&
        held && !completed && !flushAsked && withDevice;
}
// A peer's frame is handed to the family on the channel the private link receives on: the
// station's own, or 44 through the link's channel context while the station is beside 44.
inline bool delivers(unsigned station, unsigned frame, bool linked) {
    return station == frame || (AWDL_PART_DELIVER_BESIDE_44 && linked && away(station) && frame == awdl_link::wire());
}

// The slots in which the radio goes to 44, from the slots a plan holds on 44. The plan is
// never widened.
inline uint16_t radioSlots(uint16_t plan44) {
    // On the NAN link the driver does not move the radio. The firmware gives the station
    // its share, so no slot is taken from the plan for it here.
    if (AWDL_PART_NAN_AWDL) return plan44;
    unsigned station = 0;
    for (unsigned i=0; i<slots; ++i) if (!(plan44 & (1u<<i))) ++station;
    uint16_t radio = station >= stationSlots ? plan44 : uint16_t(plan44 & ~stationBlock);
    // No run of more than four slots, around the end of the cycle as well: the slot after
    // four in a row goes to the station.
    unsigned first = 0;
    while (first < slots && (radio & (1u<<first))) ++first;
    if (first >= slots) return uint16_t(~stationBlock);
    for (unsigned i=1, run=0; i<=slots; ++i) {
        const unsigned slot = (first+i)%slots;
        if (!(radio & (1u<<slot))) run = 0;
        else if (++run > absentSlots) { radio &= ~(1u<<slot); run = 0; }
    }
    return radio;
}

// The station keeps its slots and no absence is longer than four slots.
inline bool bounded(uint16_t radio) {
    if (AWDL_PART_NAN_AWDL) return true; // As in radioSlots().
    unsigned station = 0, first = 0;
    for (unsigned i=0; i<slots; ++i) if (!(radio & (1u<<i))) ++station;
    if (station < stationSlots) return false;
    while (first < slots && (radio & (1u<<first))) ++first;
    for (unsigned i=1, run=0; i<=slots; ++i) {
        if (!(radio & (1u<<((first+i)%slots)))) run = 0;
        else if (++run > absentSlots) return false;
    }
    return true;
}
// The slots in which the radio is on 44. A session of one slot is shorter than the
// station's beacon interval, and the device then often starts it late, after the beacon.
// So a lone slot is joined with its neighbour: the slot after it, which also closes a gap
// of one slot to the next run, or else the slot before it. The joined slot is one more in
// which the radio is on 44; the family's plan and the slots of our own frames stay as
// they are. A lone slot that cannot be joined inside the bounds stays alone.
inline uint16_t visitSlots(uint16_t plan44) {
    uint16_t radio = radioSlots(plan44);
    if (!AWDL_PART_JOINED_RUNS) return radio;
    for (unsigned slot=0; slot<slots; ++slot) {
        const unsigned after = (slot+1)%slots, before = (slot+slots-1)%slots;
        if (!(radio & (1u<<slot)) || (radio & (1u<<after)) || (radio & (1u<<before))) continue;
        if (bounded(uint16_t(radio | (1u<<after)))) radio |= 1u<<after;
        else if (bounded(uint16_t(radio | (1u<<before)))) radio |= 1u<<before;
    }
    return radio;
}

// The slots a root's frame names on 44 beside the plan because the radio joins them to a
// lone slot. Unicast data may leave there: the radio is on 44 and says so.
inline uint16_t joinedSlots(bool linked, bool root, uint16_t plan44, bool part = AWDL_PART_DATA_IN_NAMED_SLOTS) {
    return part && linked && root ? uint16_t(visitSlots(plan44) & ~plan44) : 0;
}
// Where an instant lies in the cycle of sixteen slots.
struct Position {
    unsigned slot = 0;
    uint32_t intoUs = 0;
    Position after(uint32_t us) const {
        const uint64_t total = uint64_t(slot)*slotUs+intoUs+us;
        return {unsigned(total/slotUs%slots),uint32_t(total%slotUs)};
    }
};
// The slots in which the radio listens as follower: those of the plan. Only a plan that
// shares no slot with the master's own sequence on 44 gets that sequence's slots as
// well, each added only while the station keeps its slots and no absence grows longer
// than four slots. A plan that meets the master already is left as it is: in the
// measured trial one added slot made a session of one slot in every cycle, more than
// half of them started late, and the rate of the peer fell to a quarter.
inline uint16_t listenSlots(uint16_t plan44, uint16_t master44) {
    uint16_t radio = radioSlots(plan44);
    if (!AWDL_PART_LISTEN_MASTER_SLOTS || (radio & master44)) return radio;
    for (unsigned slot=0; slot<slots; ++slot) {
        const uint16_t bit = uint16_t(1u<<slot);
        if ((master44 & bit) && !(radio & bit) && bounded(uint16_t(radio | bit))) radio |= bit;
    }
    return radio;
}
// A cycle of our own while no advertised one is known: its first instant starts a run.
// A master's cycle has sixteen slots as well, so a cycle that never moved would meet a
// slot of the master in every turn or in none. Two turns therefore take thirty-six slots:
// in the second turn the first slot of the station's block lasts five slots. The runs on
// 44 keep their length and the station only gains time. Every slot of a master's cycle is
// then met in two turns in a row within four such double turns.
struct FreeCycle {
    static constexpr unsigned doubleTurn = 2*slots+4, stretchedFrom = slots+4, stretchedTo = slots+9;
    uint64_t anchor = 0, turn = 0, slides = 0;
    // The position is read at every request, also while another cycle is followed. A
    // double turn counts as a turn of the search only when a session was asked on it.
    uint64_t usedTurn = UINT64_MAX;
    void used() { if (usedTurn != turn) { usedTurn = turn; ++slides; } }
    Position at(uint64_t now) {
        if (!anchor || now < anchor) { anchor = now; turn = 0; usedTurn = UINT64_MAX; }
        const uint64_t elapsed = now-anchor;
        if (!AWDL_PART_SEARCH_SLIDES) return {unsigned(elapsed/slotUs%slots),uint32_t(elapsed%slotUs)};
        const uint64_t passed = elapsed/slotUs;
        turn = passed/doubleTurn;
        const unsigned place = unsigned(passed%doubleTurn);
        const unsigned slot = place < stretchedFrom ? place%slots : place < stretchedTo ? 4 : place-stretchedFrom;
        return {slot,uint32_t(elapsed%slotUs)};
    }
};

struct Session {
    // Length of the session to request now, or zero with the time to ask again.
    uint32_t us = 0, waitUs = 0;
    // How long after its due time, one lead before the run, the request comes.
    uint32_t slipUs = 0;
};
// The session that covers the run of 44 slots at the position one lead ahead of now.
inline Session nextSession(uint16_t radio, Position now) {
    const Position ahead = now.after(leadUs);
    unsigned run = 0;
    while (run < slots && (radio & (1u<<((ahead.slot+run)%slots)))) ++run;
    if (run) {
        const uint64_t us = uint64_t(run)*slotUs-ahead.intoUs+leadUs;
        // The run began this many slots before the position one lead ahead.
        unsigned passed = 0;
        while (passed < slots && (radio & (1u<<((ahead.slot+slots-1-passed)%slots)))) ++passed;
        const uint32_t slipUs = uint32_t(passed%slots*slotUs+ahead.intoUs);
        if (us >= shortestUs+leadUs) return {uint32_t(us < longestUs ? us : longestUs),0,slipUs};
    }
    // The next slot on 44 that starts a run, one lead early.
    unsigned gap = run;
    while (gap < slots && !(radio & (1u<<((ahead.slot+gap)%slots)))) ++gap;
    if (gap >= slots) return {0,slotUs};
    return {0,uint32_t(uint64_t(gap)*slotUs-ahead.intoUs)};
}

enum Cause { Command, NoStart, Refused, Starved, StationFrame, Fault, Setup, Causes };
// After a failure the radio stays on the station's channel for a time that doubles with
// each failure in a row and starts again after a calm stretch. Nothing here is permanent.
struct Backoff {
    static constexpr uint64_t firstNs = 5000000000ULL, lastNs = 300000000000ULL, calmNs = 60000000000ULL;
    uint64_t until = 0, stepNs = 0;
    uint64_t failed[Causes]{};
    bool holds(uint64_t now) const { return now < until; }
    void fail(uint64_t now, Cause cause) {
        ++failed[cause];
        if (holds(now)) return;
        if (until && now >= until+calmNs) stepNs = 0;
        stepNs = !stepNs ? firstNs : stepNs*2 < lastNs ? stepNs*2 : lastNs;
        until = now+stepNs;
    }
    uint64_t failures() const {
        uint64_t sum = 0;
        for (auto count : failed) sum += count;
        return sum;
    }
};

struct Counters {
    // Sessions requested and sessions whose start the device reported.
    uint64_t requested = 0, done = 0;
    // From the request to the reported start.
    enum { Lt2ms, Lt4ms, Lt8ms, Lt16ms, Lt32ms, Lt64ms, Later, SwitchBins };
    uint64_t switchTime[SwitchBins]{};
    // Whole slots of a run that had passed when its session started.
    uint64_t slotsMissed = 0;
    // Time inside sessions, which is the time the station is absent from its channel.
    uint64_t absentUs = 0;
    // Station frames that failed, and ticks that found station frames waiting, in a session.
    uint64_t stationFailed = 0, stationWaiting = 0;
    // Starts taken although they came later than the session is long, and requests that
    // were shortened or put off to keep the station's slot between two absences.
    uint64_t lateStarts = 0, cappedRuns = 0;
    // Sessions the device ended itself while a frame of ours was with it.
    uint64_t lostWithFrame = 0;
    // Requests whose slots held one more of the master's own slots on 44.
    uint64_t masterSlotsJoined = 0;
    // Requests by the cycle their slots were counted on: one of our own, the sequence we
    // advertised as root, or the timeline of the master we follow.
    enum Cycle { Own, Advertised, Master, Cycles };
    uint64_t cycle[Cycles]{};
    // Frames received on 44 beside the station's channel: addressed to us alone, by frame
    // type, and addressed to a group. The device acknowledges what it receives for us.
    enum Received { UnicastManagement, UnicastControl, UnicastData, Group, ReceivedKinds };
    uint64_t received[ReceivedKinds]{};
    // Our own frames given to the device as follower beside 44: sync and master
    // indication frames, and data.
    enum Sent { FollowerAction, FollowerData, SentKinds };
    uint64_t sent[SentKinds]{};
    // Frames for one peer beside 44: data given to the device, acknowledged, completed
    // without an acknowledgement and declared held; replies to a request given to the device
    // inside and outside the slots the peer names on 44; and the data frames by the time
    // since the peer was last heard. Then the responses to a request, and the removal
    // frames of our own, that were refused because the peer was not just heard.
    enum ToPeer { DataSent, DataAcked, DataUnacked, DataHeld, ReplyInside, ReplyOutside,
                  HeardLt8ms, HeardLt16ms, HeardLt32ms, HeardLater, ReplySilent, RemovalSilent, ToPeerKinds };
    uint64_t toPeer[ToPeerKinds]{};
    void sentToPeer(uint64_t heardAgoNs) {
        ++toPeer[DataSent];
        ++toPeer[heardAgoNs < 8000000 ? HeardLt8ms : heardAgoNs < 16000000 ? HeardLt16ms :
                 heardAgoNs < 32000000 ? HeardLt32ms : HeardLater];
    }
    // A frame the device still held when its session ended: flushes asked with the radio
    // off 44, answers that showed the queue empty, answers after which the read position
    // had moved, answers that still showed the frame queued, completions that reported the
    // frame dropped, completions that reported a failed transmission, and that status. Then
    // the frames released on the answer alone, the completions that came for such a frame
    // afterwards, and the status of the last of them. Last the completions that reported a
    // transmission that succeeded, in time and after the release.
    enum HeldFlush { Asked, Answered, Moved, StillQueued, Dropped, NotDropped, LastStatus,
                     Released, LateCompletion, LateStatus, Succeeded, LateSucceeded, HeldFlushKinds };
    uint64_t heldFlush[HeldFlushKinds]{};
    // The frame released on the answer alone, as its index in the arm plus one.
    uint64_t releasedFrame = 0;
    // The session a held frame's flush was asked in, and the frames
    // that came back from such a flush with a failed transmission while it still stood.
    bool heldFlushInSession = false;
    uint64_t heldFlushSession = 0, heldFailedInSession = 0;
    void heldFlushAsked(bool up, uint64_t start) { heldFlushInSession = up; heldFlushSession = start; }
    bool heldFailedOn44(bool up, uint64_t start, bool part = AWDL_PART_HELD_FAILED_IN_SESSION) {
        if (!part || !up || !heldFlushInSession || start != heldFlushSession) return false;
        ++heldFailedInSession;
        return true;
    }
    // True when the answer alone proves the frame gone: the read position moved to the
    // producer and the frame is the only one queued.
    static bool answerReleases(unsigned before, unsigned after, unsigned producer, unsigned queued, bool withDevice) {
        return AWDL_PART_RELEASE_FLUSHED_FRAME && withDevice && queued == 1 && before != after && after == producer;
    }
    void heldFlushReleased(unsigned index) { ++heldFlush[Released]; releasedFrame = uint64_t(index)+1; }
    // A completion that reports the frame sent. The device reports the transmission it
    // made before it answered the flush: the flush empties the queue, so nothing is sent
    // after its answer. A retry limit, a lifetime end and every other failure give no such
    // proof of where and when the frame was tried.
    static bool heldSuccess(unsigned status, unsigned sent, unsigned sentDirect) {
        return AWDL_PART_HELD_SUCCESS_KEEPS_ARM && (status == sent || status == sentDirect);
    }
    // A completion for a frame whose memory is already free. True when it is the completion
    // of the released frame and reports a failed transmission.
    bool completedAfterRelease(unsigned index, unsigned status, unsigned droppedStatus,
                               unsigned sent, unsigned sentDirect) {
        if (releasedFrame != uint64_t(index)+1) return false;
        releasedFrame = 0;
        ++heldFlush[LateCompletion];
        heldFlush[LateStatus] = status;
        if (heldSuccess(status,sent,sentDirect)) { ++heldFlush[LateSucceeded]; return false; }
        return status != droppedStatus;
    }
    // The answer to the flush of a held frame, by the read positions it reports and the
    // producer position of the queue: the device has let go of the frame only when its
    // read position stands at the producer.
    bool heldFlushAnswered(unsigned before, unsigned after, unsigned producer) {
        if (after != producer) { ++heldFlush[StillQueued]; return false; }
        ++heldFlush[Answered];
        if (before != after) ++heldFlush[Moved];
        return true;
    }
    // The completion of a frame after such a flush. A drop and a transmission that
    // succeeded are accepted.
    bool heldFlushCompleted(unsigned status, unsigned droppedStatus, unsigned sent, unsigned sentDirect) {
        if (heldSuccess(status,sent,sentDirect)) { ++heldFlush[Succeeded]; return true; }
        const bool dropped = status == droppedStatus;
        ++heldFlush[dropped ? Dropped : NotDropped];
        if (!dropped) heldFlush[LastStatus] = status;
        return dropped;
    }
    // Requests by the time they came after their due time.
    enum { SlipLt1ms, SlipLt2ms, SlipLt4ms, SlipLt8ms, SlipLt16ms, SlipLater, SlipBins };
    uint64_t requestSlip[SlipBins]{};
    void slipped(uint32_t us) {
        ++requestSlip[us < 1000 ? SlipLt1ms : us < 2000 ? SlipLt2ms : us < 4000 ? SlipLt4ms :
                      us < 8000 ? SlipLt8ms : us < 16000 ? SlipLt16ms : SlipLater];
    }
    // Starts by the length asked for, shorter than two slots or not, and those among them
    // that came more than 16 ms after their request.
    enum { ShortStarts, ShortLate, LongStarts, LongLate, StartKinds };
    uint64_t startsByLength[StartKinds]{};
    // Frames for us alone on 44 by the slot of the sequence we advertised: one in which the
    // radio is on 44 by plan, or another. Only what the device received is seen.
    enum { InsideSlots, OutsideSlots, SlotKinds };
    uint64_t unicastBySlot[SlotKinds]{};
    void receive(uint8_t frameControl, bool group) {
        const unsigned type = (frameControl>>2)&3;
        ++received[group ? Group : type == 0 ? UnicastManagement : type == 1 ? UnicastControl : UnicastData];
    }
    void started(uint64_t request, uint64_t start, uint32_t askedUs = 0) {
        ++done;
        const uint64_t us = start > request ? start-request : 0;
        if (askedUs) {
            const unsigned kind = askedUs < 2*slotUs-2*leadUs ? ShortStarts : LongStarts;
            ++startsByLength[kind];
            if (us > 16000) ++startsByLength[kind+1];
        }
        ++switchTime[us < 2000 ? Lt2ms : us < 4000 ? Lt4ms : us < 8000 ? Lt8ms : us < 16000 ? Lt16ms :
                     us < 32000 ? Lt32ms : us < 64000 ? Lt64ms : Later];
        if (us > leadUs) slotsMissed += (us-leadUs)/slotUs;
    }
    void ended(uint64_t start, uint64_t end) { if (end > start) absentUs += end-start; }
};

// Which slots the radio takes and where the present instant lies in their cycle.
struct Timeline {
    unsigned source = Counters::Own;
    uint16_t plan44 = uint16_t(~stationBlock);
    Position position;
};
// The cycle to follow: as root the sequence we advertised; as follower the timeline of the
// master with the family's plan, whose slots are counted on that timeline; a cycle of our
// own while neither is known or the plan holds no slot on 44, so that a master can be heard.
inline Timeline timeline(bool advertised, uint16_t advertisedMask, Position advertisedAt,
                         bool following, uint16_t familyPlan44, Position masterAt, Position own) {
    if (advertised) return {Counters::Advertised,advertisedMask,advertisedAt};
    if (following && familyPlan44) return {Counters::Master,familyPlan44,masterAt};
    return {Counters::Own,uint16_t(~stationBlock),own};
}

// Presence on 44 beyond the family's sequence while unicast data waits.
// The long form is the one the family itself sets for a busy link: these slots of its plan.
constexpr uint16_t longPlan44 = 0x3e3f;
struct Presence {
    static constexpr uint64_t second = 1000000000ULL;
    static constexpr uint64_t dataGraceNs = second/5, baselineSkipNs = 2*second, baselineNs = 6*second,
        rateWindowNs = 10*second, stationBackNs = 30*second, extraLifeNs = 2*second;
    uint64_t lastDataNs = 0, dataSinceNs = 0, markNs = 0, markAcked = 0, backUntilNs = 0, stationSeen = 0, extraNs = 0;
    bool marked = false, measured = false, off = false, active = false, stationKnown = false;
    // The slots the last frame of ours named beyond the radio's slots of the family's sequence.
    uint16_t extra = 0;
    // The measure of the guard: acknowledged unicast data frames for the peer a second,
    // in the family's own sequence (baseline) and in the last ten seconds with the part.
    uint64_t baselinePerSecond = 0, lastPerSecond = 0;
    uint64_t activations = 0, slotsAdded = 0, sessionsAdded = 0, addedUs = 0, steppedBackStation = 0,
        offByRate = 0, notWithin = 0;
    // As follower. The slots the master's own sequence holds on 44,
    // noted where the radio asks for a session and only while our sent sequence counts
    // its slots as the master does; and whether the radio took the added slots there.
    static constexpr uint64_t masterLifeNs = 2*second;
    uint16_t master44 = 0;
    uint64_t masterNs = 0, takenNs = 0;
    bool decidedAsFollower = false;
    uint64_t followerActivations = 0, followerNoMaster = 0;
    void master(uint16_t slots, uint64_t now) { master44 = slots; masterNs = now; }
    // The slots a follower's frame may add: none while the master's are not known.
    // On the NAN link every slot, as the device listens in each.
    uint16_t followerLimit(uint64_t now, bool onLink = AWDL_PART_PRESENCE_ON_LINK) const {
        if (onLink) return UINT16_MAX;
        return AWDL_PART_PRESENCE_AS_FOLLOWER && master44 && now >= masterNs && now-masterNs < masterLifeNs ? master44 : 0;
    }
    // Whether the radio may take the slots of the last frame: always those of a root's;
    // those of a follower's only inside the master's slots, which `agreed` holds when the
    // slot counts agree and is zero otherwise.
    bool takes(bool root, bool follower, uint16_t agreed, uint64_t now) {
        if (!live(now)) return false;
        const bool ok = decidedAsFollower ? AWDL_PART_PRESENCE_AS_FOLLOWER && follower && agreed && !(extra & ~agreed) :
            root;
        if (ok && decidedAsFollower) takenNs = now;
        return ok;
    }
    // The window for unicast data counts the added slots as root, and as follower only
    // while the radio took them within the last cycle and a half.
    uint16_t served(bool root, bool follower, uint64_t now) const {
        if (!live(now)) return 0;
        if (!decidedAsFollower) return root ? extra : 0;
        return AWDL_PART_PRESENCE_AS_FOLLOWER && follower && takenNs && now >= takenNs &&
            now-takenNs < 3*second/2 ? extra : 0;
    }
    void data(uint64_t now) { lastDataNs = now; }
    // A unicast data frame of a peer arrived: it counts for the presence beside 44.
    uint64_t dataArrived = 0;
    void arrived(uint64_t now, bool part = AWDL_PART_PRESENCE_ON_RECEIVED_DATA) {
        if (!part) return;
        lastDataNs = now;
        ++dataArrived;
    }
    bool live(uint64_t now) const { return extra && now >= extraNs && now-extraNs < extraLifeNs; }
    void idle() {
        dataSinceNs = 0;
        marked = active = stationKnown = stepOpen = false;
    }
    // The measure starts anew: for a new data peer, whose rate the old baseline says
    // nothing about (on hardware the guard stepped back once at a phone's start), and
    // after baselineLifeNs without data. The steps start anew at every activation, so no
    // step from before a pause enters the median. A shorter pause keeps the baseline: the
    // part came back 39 times in one measured arm, and eight seconds of measuring each
    // time would cost a fifth of the arm.
    static constexpr uint64_t baselineLifeNs = 10*second;
    uint64_t idleSinceNs = 0, baselineResets = 0;
    void measureAnew(bool part = AWDL_PART_PRESENCE_RATE_RESET) {
        if (!part) return;
        ++baselineResets;
        measured = off = active = marked = stepOpen = remeasure = false;
        baselinePerSecond = lastPerSecond = 0;
        rateCount = baseCount = 0;
        for (auto &r : rates) r = 0;
        for (auto &b : base) b = 0;
        rateBackNs = rateBackUntilNs = 0;
        dataSinceNs = 0;
        // The slots the frames name are decided where a frame is built.
        if (!AWDL_PART_PRESENCE_RESET_KEEPS_SLOTS) extra = 0;
    }
    void peerChanged() { measureAnew(); }
    // The rate guard by medians. The transfer stalls for seconds on
    // its own (a change of role, the sender), so one window says little. The measure is
    // taken in steps; the baseline is the median of three steps of two seconds the first
    // time and of six steps of five seconds after a step back; with the part the median of
    // the last six steps of five seconds is compared with it at every step. A step is void
    // when this was not called for a second inside it or the part was not active through
    // it. Below the baseline the part steps back for thirty seconds, twice as long each
    // time in a row up to four minutes, measures the baseline again meanwhile and returns.
    // Nothing is off for the boot.
    static constexpr uint64_t stepNs = 5*second, firstStepNs = 2*second, voidGapNs = second,
        rateBackFirstNs = 30*second, rateBackLastNs = 240*second;
    static constexpr unsigned firstSteps = 3, steps = 6;
    uint64_t rates[steps]{}, base[steps]{};
    unsigned rateCount = 0, baseCount = 0;
    uint64_t stepMarkNs = 0, stepMarkAcked = 0, lastDecideNs = 0, rateBackNs = 0, rateBackUntilNs = 0;
    bool stepOpen = false, remeasure = false;
    uint64_t windowsVoid = 0, rateChecks = 0;
    static uint64_t median(const uint64_t *values, unsigned count) {
        uint64_t sorted[steps]{};
        if (!count || count > steps) return 0;
        for (unsigned i=0; i<count; ++i) {
            unsigned at = i;
            for (; at && sorted[at-1] > values[i]; --at) sorted[at] = sorted[at-1];
            sorted[at] = values[i];
        }
        return count&1 ? sorted[count/2] : (sorted[count/2-1]+sorted[count/2])/2;
    }
    // A step of the measure: true when one is complete, with its rate.
    bool step(uint64_t now, uint64_t acked, uint64_t length, uint64_t &rate) {
        if (!stepOpen) {
            stepOpen = true;
            stepMarkNs = now;
            stepMarkAcked = acked;
            return false;
        }
        if (now-stepMarkNs < length) return false;
        rate = (acked-stepMarkAcked)*second/(now-stepMarkNs);
        stepMarkNs = now;
        stepMarkAcked = acked;
        return true;
    }
    // Called when a root frame of ours is built: the slots to name and visit beside `radio`.
    // `limit` holds the slots that may be added: all for a root, the
    // master's own on 44 for a follower.
    uint64_t namedAtOnce = 0; // Decisions that skipped the measure.
    uint16_t decide(uint16_t radio, uint64_t now, bool queued, bool root, uint64_t acked, uint64_t stationFailures,
                    uint16_t limit = UINT16_MAX, bool follower = false, bool onLink = AWDL_PART_PRESENCE_ON_LINK) {
        extra = 0;
        decidedAsFollower = follower;
        if (follower && !AWDL_PART_PRESENCE_AS_FOLLOWER) root = false;
        if (!AWDL_PART_PRESENCE_WHILE_DATA) return 0;
        if (queued) lastDataNs = now;
        const bool waiting = lastDataNs && now >= lastDataNs && now-lastDataNs < dataGraceNs;
        const bool gap = lastDecideNs && now >= lastDecideNs && now-lastDecideNs > voidGapNs;
        lastDecideNs = now;
        if (!waiting || !root) {
            if (!idleSinceNs) idleSinceNs = now;
            idle();
            return 0;
        }
        if (idleSinceNs) {
            if ((measured || off) && now-idleSinceNs >= baselineLifeNs) measureAnew();
            idleSinceNs = 0;
        }
        if (AWDL_PART_PRESENCE_RATE_MEDIAN && gap && (stepOpen || marked)) {
            // Not called for a second: what was measured across that time says nothing.
            stepOpen = marked = false;
            ++windowsVoid;
        }
        if (!dataSinceNs) dataSinceNs = now;
        if (!stationKnown) {
            stationSeen = stationFailures;
            stationKnown = true;
        }
        if (active && stationFailures != stationSeen) {
            ++steppedBackStation;
            backUntilNs = now+stationBackNs;
        }
        stationSeen = stationFailures;
        // On the link nothing is measured first and nothing steps back by rate: a baseline
        // of zero is below every rate.
        if (onLink && (!measured || off)) {
            measured = true;
            off = remeasure = false;
            baselinePerSecond = 0;
            ++namedAtOnce;
        }
        if (AWDL_PART_PRESENCE_RATE_MEDIAN) {
            if (off && now >= rateBackUntilNs) off = false;
            if (!measured) {
                if (now-dataSinceNs < baselineSkipNs) return 0;
                uint64_t rate = 0;
                if (!step(now,acked,remeasure ? stepNs : firstStepNs,rate)) return 0;
                base[baseCount++] = rate;
                if (baseCount < (remeasure ? steps : firstSteps)) return 0;
                baselinePerSecond = median(base,baseCount);
                baseCount = 0;
                measured = true;
                stepOpen = false;
            }
            if (off) return 0;
        } else {
        if (off) return 0;
        if (!measured) {
            if (now-dataSinceNs < baselineSkipNs) return 0;
            if (!marked) {
                marked = true;
                markNs = now;
                markAcked = acked;
                return 0;
            }
            if (now-markNs < baselineNs) return 0;
            baselinePerSecond = (acked-markAcked)*second/(now-markNs);
            measured = true;
            marked = false;
        }
        }
        if (follower && !limit) {
            // The master's slots are not known: nothing may be added.
            ++followerNoMaster;
            active = marked = stepOpen = false;
            return 0;
        }
        const uint16_t longRadio = visitSlots(longPlan44);
        const uint16_t wider = uint16_t(radio | (longRadio & limit));
        const bool within = !(radio & ~longRadio) && wider != radio && bounded(wider);
        if (now < backUntilNs || !within) {
            if (!within) ++notWithin;
            active = marked = stepOpen = false;
            return 0;
        }
        if (!active) {
            active = true;
            marked = stepOpen = false;
            ++activations;
            if (follower) ++followerActivations;
            if (AWDL_PART_PRESENCE_RATE_RESET) {
                // No step from before this activation.
                rateCount = 0;
                for (auto &r : rates) r = 0;
            }
            slotsAdded += unsigned(__builtin_popcount(uint16_t(wider & ~radio)));
        }
        uint64_t rate = 0;
        if (AWDL_PART_PRESENCE_RATE_MEDIAN) {
            if (step(now,acked,stepNs,rate)) {
                rates[rateCount++%steps] = rate;
                if (rateCount >= steps) {
                    ++rateChecks;
                    lastPerSecond = median(rates,steps);
                    if (lastPerSecond < baselinePerSecond) {
                        // Slower with the part: back to the family's sequence for a time,
                        // in which the baseline is measured again.
                        ++offByRate;
                        off = true;
                        active = stepOpen = measured = false;
                        remeasure = true;
                        rateCount = baseCount = 0;
                        rateBackNs = !rateBackNs ? rateBackFirstNs : rateBackNs*2 < rateBackLastNs ? rateBackNs*2 : rateBackLastNs;
                        rateBackUntilNs = now+rateBackNs;
                        return 0;
                    }
                    rateBackNs = 0;
                }
            }
        } else if (!marked) {
            marked = true;
            markNs = now;
            markAcked = acked;
        } else if (now-markNs >= rateWindowNs) {
            lastPerSecond = (acked-markAcked)*second/(now-markNs);
            if (lastPerSecond < baselinePerSecond) {
                off = true;
                active = false;
                ++offByRate;
                return 0;
            }
            markNs = now;
            markAcked = acked;
        }
        extra = uint16_t(wider & ~radio);
        extraNs = now;
        return extra;
    }
    // A session asked for with the added slots, and the one the family's sequence alone gave.
    void asked(uint32_t us, uint32_t plainUs) {
        if (us <= plainUs) return;
        ++sessionsAdded;
        addedUs += us-plainUs;
    }
};
// The last sessions as they were asked for and as they ran, for diagnosis only.
struct SessionLog {
    struct Row { uint64_t radio, slot, intoUs, us, startDelayUs, ranUs; } rows[8]{};
    uint64_t written = 0;
    void requested(uint16_t radio, Position at, uint32_t us) {
        rows[written++%8] = {radio,at.slot,at.intoUs,us,0,0};
    }
    Row *last() { return written ? &rows[(written-1)%8] : nullptr; }
    void started(uint64_t delayUs) { if (auto *row = last()) row->startDelayUs = delayUs ? delayUs : 1; }
    void ended(uint64_t ranUs) { if (auto *row = last()) row->ranUs = ranUs; }
};

// What the device reported when it failed with the link on its own channel context.
// Numbers only; kept until the next such failure.
struct FaultRecord {
    uint64_t count = 0, why = 0, error = 0, step = 0, command = 0, stage = 0;
    // The last error notification of the device: its type and the command it names.
    uint64_t replies = 0, replyType = 0, replyCommand = 0;
};

/* How often the private path may be opened, and how often an opening may be given up,
 * counted for a stretch of time and not for the boot.
 *
 * With both counted since boot, on hardware a run of eight restarts left four openings
 * given up; the latch of the restarts lifted by itself after its calm stretch, the path
 * latched again at once with "limit", and nothing but a reboot of the Mac lifted that.
 * So a count is forgotten when its stretch is over, an opening that came up whole clears
 * the openings given up, and a path latched for the limit opens again by itself.
 *
 * Troubleshooting. AirDrop gone with "LatchReason 10 (limit)": read the line "openings
 * of the path in this stretch". It names the stretch's end; the path opens again then
 * without any help. The same line rising again and again means something else gives the
 * openings up: look at the restarts and at the fault lines first. */
struct OpeningLimit {
    static constexpr unsigned mostOpenings = 48, mostGivenUp = 4;
    static constexpr uint64_t stretchNs = 600ull*1000000000ull;
    uint64_t stretchSinceNs = 0;
    unsigned openings = 0, givenUp = 0;
    uint64_t reached = 0, healed = 0;
    void opening(uint64_t nowNs) { age(nowNs); ++openings; }
    void gaveUp(uint64_t nowNs) { age(nowNs); ++givenUp; }
    // The path came up whole: what was given up before says nothing about it any more.
    void cameUp() { givenUp = 0; }
    bool givenUpTooOften(uint64_t nowNs) {
        age(nowNs);
        return givenUp >= mostGivenUp;
    }
    bool tooMany(uint64_t nowNs) { return givenUpTooOften(nowNs) || openings >= mostOpenings; }
    // When the counts of this stretch are forgotten; 0 with nothing counted.
    uint64_t endsNs() const { return stretchSinceNs ? stretchSinceNs + stretchNs : 0; }
private:
    void age(uint64_t nowNs) {
        if (stretchSinceNs && nowNs >= stretchSinceNs && nowNs - stretchSinceNs < stretchNs) return;
        stretchSinceNs = nowNs ? nowNs : 1;
        openings = givenUp = 0;
    }
};

// A device restart leaves the receive path latched. After a calm stretch the latch is
// lifted by itself, subject to the recovery window.
struct Recovery {
    enum Kind { None, Restart, Fault };
    static constexpr uint64_t calmNs = 60000000000ULL;
    /* The calm stretch after a restart the driver asked for. The first in
     * a window is short: one mishap heals fast. Any further one in the window gets the long
     * stretch: on hardware stretches of 3, 6, 12 and 24 s let the path come up into
     * the same trouble eight times in three minutes, and each time took the Wi-Fi along. */
    static constexpr uint64_t firstCalmNs = 3000000000ULL;
    static constexpr uint64_t calmAfter(bool fault, unsigned restartsInWindow) {
        return fault || restartsInWindow ? calmNs : firstCalmNs;
    }
    // Legacy builds cap faults and restarts per boot. The trial reuses eight as its window size.
    static constexpr unsigned faultCap = 2, restartCap = 8;
    // Never veto a safety stop. Pace re-entry from the proven stop, with a rolling window
    // instead of a boot latch. XSessionChange is never asked for: XSessionEnd stands for
    // the change that narrows a session.
    enum Cause { InitTask, XSessionChange, XSessionEnd, XTimeout, XQueue, XUndo,
                 XDrain, PeerBa, PeerRemove, LinkBa, LinkRoute, LinkQueue,
                 RouteOrphan, Held, PeerQueue, Watchdog, Radio, StateChange,
                 DeviceIrq, FirmwareReply, Transport,
                 Window /* after a listening window */,
                 LeaveAfterNan /* the station leaves a device NAN was started on */ };
    /* A restart at such a leave is the leave's ordinary way and no sign of trouble
     * (station_link::LeaveAfterNan). It gets the short stretch whatever came before it,
     * and restarts that follow do not find it in their window: a Mac that roams ten
     * times in ten minutes must not be held for a minute each time, nor run into the
     * limit of eight. */
    static constexpr uint64_t leaveCalmNs = firstCalmNs;
    static constexpr bool paced(uint64_t cause) { return cause != LeaveAfterNan; }
    static constexpr uint64_t second = 1000000000ULL, window = 600*second;
    static constexpr unsigned history = 32;
    struct Event { uint64_t when, cause, faultCode, delay, limited; };
    struct Record {
        uint64_t count = 0;
        Event events[history]{};
    } record{};
    unsigned requested = InitTask;
    uint64_t code = 0, delayNs = 0;
    void mark(Cause reason) {
        unsigned empty = InitTask;
        __atomic_compare_exchange_n(&requested,&empty,unsigned(reason),false,__ATOMIC_RELAXED,__ATOMIC_RELAXED);
    }
    void prepare(unsigned faultCode, bool firmware) {
        // A second restart during calm needs its own stop proof.
        if (waiting()) { kind = None; stoppedNs = 0; }
        code = faultCode;
        if (faultCode==17 || firmware) {
            if (kind!=Fault) fault();
        } else if (!pending()) restart();
    }
    void schedule(uint64_t now) {
        auto &count = record.count;
        unsigned cause = __atomic_exchange_n(&requested,unsigned(InitTask),__ATOMIC_RELAXED);
        if (code==17) cause = DeviceIrq;
        else if (kind==Fault) cause = FirmwareReply;
        else if (code && cause==InitTask) cause = Transport;
        bool limited = false;
        if (kind!=Fault && !paced(cause)) delayNs = leaveCalmNs;
        else {
            // The paced stops of the window, the newest first; fullAt is the stop that
            // makes the window full together with this one.
            unsigned recent = 0;
            uint64_t fullAt = 0;
            for (unsigned back = 0; back<history && back<count && recent<restartCap; ++back) {
                const Event &past = record.events[(count-1-back)%history];
                if (now-past.when >= window) break;
                if (!paced(past.cause)) continue;
                if (++recent == restartCap-1) fullAt = past.when;
            }
            delayNs = calmAfter(kind==Fault,recent);
            // With this stop included, do not release until the oldest
            // of the most recent eight expires. Repeats cannot shorten it.
            if (recent>=restartCap-1 && fullAt+window>now+delayNs) { delayNs = fullAt+window-now; limited = true; }
        }
        record.events[count++%history] = {now,cause,code,delayNs,limited};
        code = 0;
    }
    unsigned kind = None;
    uint64_t stoppedNs = 0;
    uint64_t faults = 0, restarts = 0, lifted = 0, refused = 0;
    // Restarts of the device by the driver's own decision, for a frame it never returned.
    static constexpr unsigned heldRestartCap = 1;
    uint64_t heldRestarts = 0, heldRestartsRefused = 0;
    // True when the device is to be restarted and the latch will lift afterwards.
    bool restartForHeldFrame() {
        if (!AWDL_PART_HELD_FRAME_RESTART || (!KGP_BE200_NAN_HEAL && heldRestarts >= heldRestartCap)) { ++heldRestartsRefused; return false; }
        const auto refusedBefore = refused;
        restart();
        if (refused != refusedBefore || kind == None) { ++heldRestartsRefused; return false; }
        ++heldRestarts;
        return true;
    }
    bool off() const { return !KGP_BE200_NAN_HEAL && faults >= faultCap; }
    void fault() { ++faults; kind = Fault; stoppedNs = 0; }
    void restart() {
        if (++restarts > restartCap && !KGP_BE200_NAN_HEAL) { ++refused; return; }
        if (kind == None) { kind = Restart; stoppedNs = 0; }
    }
    // The device is proven stopped: the calm stretch starts here.
    void stopped(uint64_t now) {
        if (kind == None) return;
        if (stoppedNs) return;
        schedule(now);
        stoppedNs = now ? now : 1;
    }
    bool pending() const { return kind != None; }
    // The stop is proven and the calm stretch runs.
    bool waiting() const { return kind != None && stoppedNs; }
    bool due(uint64_t now) const { return kind != None && stoppedNs && now >= stoppedNs+delayNs; }
    // For the reader: what is left of the calm stretch; 0 when none runs or it is over.
    uint64_t calmLeftNs(uint64_t now) const { return waiting() && !due(now) ? stoppedNs+delayNs-now : 0; }
    void done() { ++lifted; kind = None; stoppedNs = 0; }
    // What kept the latch after the calm stretch, first reason first: the path not down,
    // a fault or shutdown of the device, an arm live or being prepared, the queue of the
    // arm still installed, a fence pending, a frame with the device, a frame pending, a
    // session still to be ended.
    enum Blocker { NotBlocked, PathUp, DeviceFault, ArmLive, QueueInstalled, FencePending, FrameWithDevice,
                   FramePending, SessionToEnd, Blockers };
    static unsigned blocker(bool pathDown, bool deviceFault, bool armLive, bool queueInstalled, bool fencePending,
                            bool frameWithDevice, bool framePending, bool sessionToEnd) {
        return !pathDown ? PathUp : deviceFault ? DeviceFault : armLive ? ArmLive : queueInstalled ? QueueInstalled :
            fencePending ? FencePending : frameWithDevice ? FrameWithDevice : framePending ? FramePending :
            sessionToEnd ? SessionToEnd : NotBlocked;
    }
    // Passes of the tick in which the lift was due and refused, the last reason, and what
    // the stop of the device ended: frames the confirmation had left, and sessions.
    uint64_t blockedPasses = 0, lastBlocker = 0, stopReleases = 0, stopSessions = 0;
    uint64_t ticksMade = 0; // Timers of the tick made when the device first answered alive.
    void blocked(unsigned why) { ++blockedPasses; lastBlocker = why; }
};

// The width of the second channel context on 44. The values of the channel mode and of the
// control channel position are the device's: 80 MHz is mode 2, and 44 is the first channel
// above the centre of the block 36 to 48.
struct Width {
    static constexpr uint8_t mode20 = 0, mode80 = 2, firstBelow = 0, firstAbove = 4, secondBelow = 1, secondAbove = 5;
    struct Channel { uint8_t mode, position; };
    // The control channel position of a channel in its block of four at 80 MHz.
    static constexpr uint8_t position80(unsigned place) {
        return place == 0 ? secondBelow : place == 1 ? firstBelow : place == 2 ? firstAbove : secondAbove;
    }
    static constexpr Channel on44(bool wide) {
        return wide ? Channel{mode80,position80((44-36)/4)} : Channel{mode20,firstBelow};
    }
    // The same for the link's channel as it is chosen now: 149 is the lowest of its block.
    static constexpr Channel onLink(unsigned link, bool wide) {
        return wide ? Channel{mode80,position80((link-awdl_link::blockFirst(link))/4)} : Channel{mode20,firstBelow};
    }
    // The context is at 80 MHz now.
    bool wide = false;
    // The device refused 80 MHz, or failed with the context at 80 MHz, in this boot.
    bool off = false;
    // Contexts set at 80 MHz, of these with the station in the same block; contexts set at
    // 20 MHz; refusals answered by the device; faults with the context at 80 MHz; openings
    // where the channel did not allow 80 MHz.
    uint64_t set = 0, sharedBlock = 0, narrow = 0, refused = 0, faulted = 0, notAllowed = 0;
    // Data frames given to the device at 80 MHz, and those of them acknowledged at the first try.
    uint64_t sent = 0, acked = 0;
    // Contexts accepted at 80 MHz whose receive chains could then not be set.
    uint64_t withdrawn = 0;
    // Faults at 80 MHz that were laid to a bundle and did not give the width up.
    uint64_t keptAfterBundle = 0;
    bool wanted(bool allowed) {
        if (!AWDL_PART_WIDE_44 || off) return false;
        if (!allowed) { ++notAllowed; return false; }
        return true;
    }
    void accepted(bool asked, bool stationInBlock) {
        wide = asked;
        if (asked) { ++set; sharedBlock += stationInBlock; } else ++narrow;
    }
    // The device answered the command with an error and still runs.
    void refusedByDevice() { wide = false; off = true; ++refused; }
    // The device failed. With the context at 80 MHz the width is not tried again.
    // A fault with a bundle at the device is laid to the bundle: the width had carried
    // frames before it and is kept.
    void deviceFault(bool bundleAtDevice = false) {
        if (wide && bundleAtDevice && AWDL_PART_WIDTH_KEPT_AFTER_BUNDLE_FAULT) ++keptAfterBundle;
        else if (wide) { off = true; ++faulted; }
        wide = false;
    }
    void down() { wide = false; }
    // The values as they are published, gathered here and not on the stack of the publication.
    static constexpr unsigned publishedValues = 12;
    mutable uint64_t published[publishedValues]{};
    const uint64_t *publish() const {
        published[0] = wide;
        published[1] = off;
        published[2] = set;
        published[3] = sharedBlock;
        published[4] = narrow;
        published[5] = refused;
        published[6] = faulted;
        published[7] = notAllowed;
        published[8] = sent;
        published[9] = acked;
        published[10] = withdrawn;
        published[11] = keptAfterBundle;
        return published;
    }
    // The command after the accepted context failed. The opening fails with it; the width
    // is not given up for the boot, because the device did not refuse or fail at 80 MHz.
    void chainsFailed() {
        if (wide) ++withdrawn;
        wide = false;
    }
    // A data frame of a VHT step goes out at 80 MHz only on a context that is.
    bool sends(bool vhtStep) const { return AWDL_PART_WIDE_TX && wide && vhtStep; }
};

struct State {
    // The private link is on a channel context of its own, set at each opening of the path
    // and cleared when the path is down.
    bool linked = false;
    Width width;
    SessionLog sessions;
    FaultRecord lastFault;
    Recovery recovery;
    // The device failed with the link on its own context.
    void fault(uint64_t now, uint64_t why, uint64_t error, uint64_t step, uint64_t command, uint64_t stage,
               bool bundleAtDevice = false) {
        ++lastFault.count;
        lastFault.why = why; lastFault.error = error; lastFault.step = step;
        lastFault.command = command; lastFault.stage = stage;
        backoff.fail(now,Fault);
        width.deviceFault(bundleAtDevice);
        // One failure of the device is counted once, however many places report it.
        if (recovery.kind != Recovery::Fault) recovery.fault();
    }
    // The session of the current request ran out this long after its start without an end.
    static constexpr unsigned endLimitUs = 100000;
    // A station frame failed: beside 44 this stops the switching for a while, not the arm.
    bool stationFailed(uint64_t now) {
        if (!linked) return false;
        ++counters.stationFailed;
        backoff.fail(now,StationFrame);
        return true;
    }
    Backoff backoff;
    Counters counters;
    FreeCycle cycle;
    // The slots of the last request and the time before which no request is due.
    uint16_t radio = 0;
    // The slots that our last sync or master indication frame named on 44, and the slots
    // of the plan it was built from.
    uint16_t advertised44 = 0, advertisedPlan44 = 0;
    // The slots the data peer's own sequence announced on 44, as last read. Published only.
    uint32_t peer44 = 0; // The announced slots in the upper half, the served ones in the lower.
    Presence presence;
    uint64_t notBefore = 0;
    // When the absence of the last session ends, by the host clock: at its request the
    // planned end, at its start the end the device will keep.
    uint64_t absentEndNs = 0;
    void absentFor(uint64_t fromNs, uint32_t us) { absentEndNs = fromNs+uint64_t(us)*1000; }
    // How long a request must still wait so that the session it asks for, which begins one
    // lead later, leaves the station one slot after the last absence. Zero if it need not.
    // On the NAN link a session is a window of the host; the device shares the radio with
    // the station by itself, with or without one. On hardware
    // every one of the 191 sessions of two transfers waited this slot (54 ms after 262 ms),
    // with data waiting all the time and no data frame held back for a station frame.
    uint32_t stationGapUs(uint64_t nowNs) const {
        if (!AWDL_PART_STATION_GAP) return 0;
        if (!absentEndNs) return 0;
        const uint64_t earliest = absentEndNs+uint64_t(slotUs-leadUs)*1000;
        return nowNs < earliest ? uint32_t((earliest-nowNs+999)/1000) : 0;
    }
};
}
