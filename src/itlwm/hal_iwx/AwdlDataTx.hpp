// SPDX-License-Identifier: GPL-2.0
// The way of a packet from the stack to the air: what the stack hands is made an AWDL
// data frame, waits in a queue for a window of its destination, and is charged to an
// airtime budget of data alone.
// Holds classify() and encode(), the looks into a packet (TCP segment, acknowledgement,
// congestion mark), TxQueue with its limits and the times a packet may wait, DataBudget,
// Bundle and Bundling (several packets for one peer in one A-MSDU, and how far that may
// go), and the counters that tell why a packet waited, had no room or left out of order.
// Included by AwdlPeerInput.hpp and NanBulk.hpp.
#pragma once
#include "AwdlParts.hpp"
#include "AwdlDataInput.hpp"
#include "AwdlDataRate.hpp"
#include "AwdlPsf.hpp"

namespace awdl_data {
// RX and TX share the AWDL SNAP prefix in AwdlDataInput.hpp.
enum Form { Encapsulated, StandardSnap, EthernetII, Short, InvalidLength, OtherLlc,
            OtherOui, OtherAppleType, BadAwdl, Forms };
enum Drop { Idle, GateClosed, Size, Full, Expired, Input, PeerChanged, BudgetLimit,
            SequenceFull, CopyFailure, Retired, Publication, ExpiredRoot, SupersededAck, ExpiredAck, Drops };
struct Body { unsigned offset = 0, size = 0; };
inline Form classify(const uint8_t *f, unsigned n, Body &b) {
    if (n < 14) return Short;
    const unsigned field = unsigned(f[12])<<8 | f[13];
    if (field >= 1536) {
        b = {12,n-12};
        return n > 14 ? EthernetII : InvalidLength;
    }
    if (field > 1500 || field > n-14 || field < 8) return InvalidLength;
    const uint8_t *llc = f+14;
    if (memcmp(llc,snap,3)) return OtherLlc;
    if (!llc[3] && !llc[4] && !llc[5]) {
        if (field == 8 || llc[6] < 6) return InvalidLength;
        b = {20,field-6};
        return StandardSnap;
    }
    if (memcmp(llc+3,snap+3,3)) return OtherOui;
    if (memcmp(llc+6,snap+6,2)) return OtherAppleType;
    unsigned payload;
    if (!decodeBody(llc,field,payload)) return BadAwdl;
    b = {14,field};
    return Encapsulated;
}
/* How a packet of the low-latency stream (lowLatencyPacket) leaves. As every
 * packet of the AWDL interface; or as a Mac with Apple's hardware sends it, RFC 1042
 * and the packet with no AWDL data head, with priority 7 or with priority 0. */
enum Stream : unsigned { StreamAwdl, StreamPlain7, StreamPlain0, Streams };
inline bool encode(const uint8_t *f, Form form, Body b, const uint8_t *self, const uint8_t *bssid,
                   uint16_t dataSequence, unsigned macSequence, awdl_tx::Mpdu &out, unsigned stream = StreamAwdl) {
    const bool plain = stream != StreamAwdl && form == EthernetII && b.offset == 12 && lowLatencyPacket(f+12,b.size);
    const unsigned prefix = form == Encapsulated ? 0 : plain ? unsigned(sizeof(rfcPrefix)) : 14;
    if (form > EthernetII || b.size > sizeof(out.bytes)-26-prefix) return false;
    out.size = 26+prefix+b.size;
    auto *bytes = out.bytes;
    memset(bytes,0,26);
    bytes[0] = 0x88;
    memcpy(bytes+4,f,6);
    memcpy(bytes+10,self,6);
    memcpy(bytes+16,bssid,6);
    awdl_tx::put16(bytes+22,(macSequence&4095)<<4);
    if (plain) {
        memcpy(bytes+26,rfcPrefix,sizeof(rfcPrefix));
        if (stream == StreamPlain7) bytes[24] = 7;
    } else if (prefix) {
        memcpy(bytes+26,snap,8);
        bytes[34] = 3;
        bytes[35] = 4;
        awdl_tx::put16(bytes+36,dataSequence);
        bytes[38] = bytes[39] = 0;
    }
    memcpy(bytes+26+prefix,f+b.offset,b.size);
    return true;
}
// The TCP data segment in a handed packet, if it is one: where it starts
// in the stream, how long it is and a number for its flow. Read only.
struct Segment {
    uint32_t seq = 0, flow = 0;
    uint16_t length = 0;
    bool data = false, again = false;
};
// Mark a queued IPv6 packet as having met congestion. Only a packet
// whose sender set one of the two capable codepoints is changed; the IPv6 header has no
// checksum and the mark is in no pseudo-header.
enum CongestionMark { MarkNotIp, MarkNotCapable, MarkAlready, Marked };
inline CongestionMark markCongestion(uint8_t *frame, Form form, Body body) {
    unsigned prefix = 0;
    if (form == Encapsulated) {
        unsigned payload;
        if (!decodeBody(frame+body.offset,body.size,payload)) return MarkNotIp;
        prefix = payload-2;
    }
    if (body.size < prefix+2+40) return MarkNotIp;
    auto *type = frame+body.offset+prefix;
    auto *ip = type+2;
    if (type[0] != 0x86 || type[1] != 0xdd || ip[0]>>4 != 6) return MarkNotIp;
    const unsigned ecn = (ip[1]>>4)&3;
    if (!ecn) return MarkNotCapable;
    if (ecn == 3) return MarkAlready;
    ip[1] |= 0x30;
    return Marked;
}
/* A group packet the stack gave in the AWDL form. An IPv6 packet to
 * a multicast address leaves with the Ethernet destination of RFC 2464 (bit 0 of the result),
 * and a sequence number of 0 in the data head is replaced by `sequence` (bit 1). */
inline unsigned groupEncapsulated(uint8_t *frame, size_t size, Body body, uint16_t sequence) {
    unsigned payload, did = 0;
    if (!(frame[0]&1) || body.offset+size_t(body.size) > size || !decodeBody(frame+body.offset,body.size,payload) || payload < 2) return 0;
    auto *head = frame+body.offset;
    const uint8_t *type = head+payload-2, *to = type+2+24;
    if (body.size >= payload+40 && frame[0] == 0x33 && frame[1] == 0x33 && type[0] == 0x86 && type[1] == 0xdd &&
        to[0] == 0xff && memcmp(frame+2,to+12,4)) { memcpy(frame+2,to+12,4); did |= 1; }
    if (!head[10] && !head[11] && sequence) { head[10] = uint8_t(sequence); head[11] = uint8_t(sequence>>8); did |= 2; }
    return did;
}
// A queued packet is an IPv6 TCP segment with SYN: an open, or the answer to one.
inline bool tcpOpens(const uint8_t *frame, Form form, Body body) {
    unsigned prefix = 0;
    if (form == Encapsulated) {
        unsigned payload;
        if (!decodeBody(frame+body.offset,body.size,payload)) return false;
        prefix = payload-2;
    }
    if (body.size < prefix+2+40+20) return false;
    const auto *type = frame+body.offset+prefix;
    const auto *ip = type+2;
    return type[0] == 0x86 && type[1] == 0xdd && ip[0]>>4 == 6 && ip[6] == 6 && (ip[40+13]&0x02);
}
inline Segment tcpSegment(const uint8_t *frame, Form form, Body body) {
    unsigned prefix = 0;
    if (form == Encapsulated) {
        unsigned payload;
        if (!decodeBody(frame+body.offset,body.size,payload)) return {};
        prefix = payload-2;
    }
    if (body.size < prefix+2) return {};
    const auto *type = frame+body.offset+prefix;
    const auto *ip = type+2;
    const unsigned size = body.size-prefix-2;
    unsigned offset, length, addresses, addressBytes;
    if (type[0] == 0x86 && type[1] == 0xdd) {
        if (size < 40 || ip[0]>>4 != 6 || ip[6] != 6) return {};
        offset = 40;
        length = unsigned(ip[4])*256+ip[5];
        addresses = 8;
        addressBytes = 32;
    } else if (type[0] == 8 && !type[1]) {
        if (size < 20 || ip[0]>>4 != 4 || ip[9] != 6 || (ip[6]&0xbf) || ip[7]) return {};
        offset = (ip[0]&15)*4;
        const unsigned total = unsigned(ip[2])*256+ip[3];
        if (offset < 20 || total < offset) return {};
        length = total-offset;
        addresses = 12;
        addressBytes = 8;
    } else return {};
    if (offset > size || length > size-offset || length < 20) return {};
    const auto *tcp = ip+offset;
    const unsigned header = (tcp[12]>>4)*4u;
    // A segment with data and without SYN, FIN or RST.
    if (header < 20 || header >= length || (tcp[13]&7)) return {};
    Segment s{};
    s.seq = uint32_t(tcp[4])<<24 | uint32_t(tcp[5])<<16 | uint32_t(tcp[6])<<8 | tcp[7];
    s.length = uint16_t(length-header);
    uint32_t hash = 2166136261u;
    for (unsigned i=0; i<addressBytes; ++i) hash = (hash^ip[addresses+i])*16777619u;
    for (unsigned i=0; i<4; ++i) hash = (hash^tcp[i])*16777619u;
    s.flow = hash|1;
    s.data = true;
    return s;
}
enum WindowBlock { Lead, FenceEnd, WindowBudget, WindowOwner, PeerOff44, LegacyOtherGate, NoDispatch, NoCandidate,
                   DataNotReady, Profile, Unconfirmed, FollowLost, Coverage, RetiredWindows,
                   ScanPaused, UnknownPeer, MasterPlanChanged, PeerTimeline, AdvertisedPlan,
                   LocalOff44, StationWaiting, OwnerSettle, SyncGuard, Capacity, PeerSilent, WindowBlocks };
// What the stack's TCP did with one flow and in which order its segments were given to the
// device. One flow is followed; another one takes its place after two seconds without a
// segment of the first.
struct SegmentOrder {
    static constexpr uint64_t idleNs = 2000000000ULL;
    uint32_t flow = 0, handedEnd = 0, sentSeq = 0;
    bool handedAny = false, sentAny = false;
    uint64_t lastNs = 0;
    uint64_t data = 0, handedAgain = 0, againWhileWaiting = 0, leftBehind = 0, otherFlow = 0;
    static bool before(uint32_t a, uint32_t b) { return int32_t(a-b) < 0; }
    // A segment the stack handed. True for one whose bytes were all handed before.
    bool handed(Segment &s, uint64_t now) {
        if (!AWDL_PART_SEGMENT_ORDER_COUNTED || !s.data) return false;
        if (flow != s.flow) {
            if (flow && now >= lastNs && now-lastNs < idleNs) {
                ++otherFlow;
                s.data = false;
                return false;
            }
            flow = s.flow;
            handedAny = sentAny = false;
        }
        lastNs = now;
        ++data;
        const uint32_t end = s.seq+s.length;
        if (handedAny && !before(handedEnd,end)) {
            s.again = true;
            ++handedAgain;
            return true;
        }
        handedEnd = end;
        handedAny = true;
        return false;
    }
    // The first copy of a segment handed again still waited in the data queue.
    void waiting() { ++againWhileWaiting; }
    // Every packet, whatever it carries, by the order the stack handed
    // it in: a packet given to the device after one handed later is behind. Short
    // acknowledgement-like packets are left out; the newest of them may pass by design.
    uint32_t arrivals = 0, leftOrdinal = 0;
    uint64_t packets = 0, packetsLeftBehind = 0;
    uint32_t arrived() { return ++arrivals; }
    // A packet sent again after a hold is counted apart: the second
    // packet of a held bundle made the first look behind. The depth of the data queue
    // behind each frame given to the device shows whether the stack offers more.
    uint64_t packetsResent = 0, heldBack = 0, bundlesEnded = 0, depths[6]{};
    // The packets held back by the cause their destination was passed
    // over for, those shorter than the packet passed over, and the walks that passed one.
    uint64_t heldBy[4]{}, heldShorter = 0;
    void held(unsigned cause, bool shorter) {
        ++heldBack;
        if (!AWDL_PART_DATA_STOPS_COUNTED) return;
        ++heldBy[cause%4];
        if (shorter) ++heldShorter;
    }
    // Data that waited was stopped before a sync pass: the stops, their time until the next
    // data frame was given to the device, and the stops in which a sync frame of ours left.
    uint64_t guardStops = 0, guardStoppedUs = 0, guardStopsWithSync = 0, guardSinceUs = 0;
    bool guardSync = false;
    // A stop ends with the session it began in. Counted on to the next data frame, through
    // the time off 44, it would give more time than the radio was on 44. The stop lasts to
    // the next data frame of the same session, or else to the last pass that looked for
    // data in that session.
    uint64_t guardSession = 0, guardSeenUs = 0;
    void guardStopped(uint64_t nowUs, bool part = AWDL_PART_DATA_STOPS_COUNTED, uint64_t session = 0) {
        if (!part) return;
        if (guardSinceUs && session != guardSession) guardEnd(guardSeenUs);
        if (guardSinceUs) { guardSeenUs = nowUs; return; }
        guardSinceUs = guardSeenUs = nowUs ? nowUs : 1;
        guardSession = session;
        guardSync = false;
        ++guardStops;
    }
    // The edges of a session on 44 in which unicast data waited. The
    // session begins for this count at the first pass that looked for data while some
    // waited, and ends at its last pass. Head: to the first data frame given to the device.
    // Carried: from there to the last acknowledgement. Tail: from there to the end. A
    // session without a data frame is empty. Each time is also counted under the last cause
    // a packet had no room for before it: the nine of NoRoom, the stop before a sync pass,
    // or none.
    enum Edge { EdgeNone = 9, EdgeGuard, EdgeCauses };
    static constexpr unsigned edgeBins = 5, edgeValues = 7+2*edgeBins+3*EdgeCauses;
    uint64_t edgeSession = 0, edgeFirstUs = 0, edgeLastUs = 0, edgeSentUs = 0, edgeAckUs = 0;
    unsigned edgeCause = EdgeNone, edgeHeadCause = EdgeNone;
    uint64_t edgeSessions = 0, edgeWithData = 0, edgeEmpty = 0, edgeHeadUs = 0, edgeCarriedUs = 0, edgeTailUs = 0,
        edgeEmptyUs = 0, edgeHeadBins[edgeBins]{}, edgeTailBins[edgeBins]{}, edgeHeadBy[EdgeCauses]{},
        edgeTailBy[EdgeCauses]{}, edgeEmptyBy[EdgeCauses]{};
    static unsigned edgeBin(uint64_t us) { return us < 1000 ? 0 : us < 4000 ? 1 : us < 16000 ? 2 : us < 64000 ? 3 : 4; }
    void edgeClose() {
        if (!edgeSession) return;
        ++edgeSessions;
        const uint64_t end = edgeLastUs;
        if (edgeSentUs) {
            const uint64_t head = edgeSentUs > edgeFirstUs ? edgeSentUs-edgeFirstUs : 0;
            const uint64_t last = edgeAckUs >= edgeSentUs ? edgeAckUs : edgeSentUs;
            const uint64_t tail = end > last ? end-last : 0;
            ++edgeWithData;
            edgeHeadUs += head;
            edgeCarriedUs += last-edgeSentUs;
            edgeTailUs += tail;
            ++edgeHeadBins[edgeBin(head)];
            ++edgeTailBins[edgeBin(tail)];
            edgeHeadBy[edgeHeadCause] += head;
            edgeTailBy[edgeCause] += tail;
        } else {
            const uint64_t all = end > edgeFirstUs ? end-edgeFirstUs : 0;
            ++edgeEmpty;
            edgeEmptyUs += all;
            edgeEmptyBy[edgeCause] += all;
        }
        edgeSession = 0;
    }
    // A pass that looked for data with the radio on 44.
    void edgeLooked(uint64_t nowUs, uint64_t session, bool waiting, bool part = AWDL_PART_SESSION_EDGES_COUNTED) {
        if (!part || !session) return;
        if (session != edgeSession) {
            edgeClose();
            if (!waiting) return;
            edgeSession = session;
            edgeFirstUs = edgeLastUs = nowUs;
            edgeSentUs = edgeAckUs = 0;
            edgeCause = edgeHeadCause = EdgeNone;
            return;
        }
        if (nowUs > edgeLastUs) edgeLastUs = nowUs;
    }
    void edgeSent(uint64_t nowUs, uint64_t session) {
        if (!edgeSession || session != edgeSession) return;
        if (!edgeSentUs) { edgeSentUs = nowUs ? nowUs : 1; edgeHeadCause = edgeCause; }
        if (nowUs > edgeLastUs) edgeLastUs = nowUs;
        edgeCause = EdgeNone;
    }
    void edgeAcked(uint64_t nowUs) {
        if (!edgeSession || !edgeSentUs) return;
        if (nowUs > edgeAckUs) edgeAckUs = nowUs;
        if (nowUs > edgeLastUs) edgeLastUs = nowUs;
    }
    void edgeWhy(unsigned cause) { if (edgeSession && cause < EdgeCauses) edgeCause = cause; }
    void guardEnd(uint64_t endUs) {
        if (endUs > guardSinceUs) guardStoppedUs += endUs-guardSinceUs;
        if (guardSync) ++guardStopsWithSync;
        guardSinceUs = 0;
    }
    // A pass that looked for data with the radio on 44.
    void guardSeen(uint64_t nowUs, uint64_t session) { if (guardSinceUs && session == guardSession) guardSeenUs = nowUs; }
    void syncSent() { if (guardSinceUs) guardSync = true; }
    void dataSent(uint64_t nowUs, uint64_t session = 0) {
        if (!guardSinceUs) return;
        guardEnd(session == guardSession ? nowUs : guardSeenUs);
    }
    // Why a unicast data packet had no room in a walk with the radio
    // on 44: the peer's sequence off 44, ours off 44, the peer not heard, no timeline of the
    // peer, no coverage, another cause of a closed window; then an open window too short for
    // the frame, for the lead, for the completion.
    enum NoRoom { RoomPeerOff44, RoomLocalOff44, RoomPeerSilent, RoomPeerTimeline, RoomCoverage, RoomOtherClosed,
                  RoomShort, RoomLead, RoomCompletion, NoRooms };
    uint64_t noRoom[NoRooms]{};
    void noRoomFor(bool closed, WindowBlock why, bool fenceEnd, bool lead, bool part = AWDL_PART_NO_ROOM_CAUSES_COUNTED) {
        if (!part) return;
        const unsigned cause = closed ? (why == PeerOff44 ? RoomPeerOff44 : why == LocalOff44 ? RoomLocalOff44 :
                           why == PeerSilent ? RoomPeerSilent : why == PeerTimeline ? RoomPeerTimeline :
                           why == Coverage ? RoomCoverage : RoomOtherClosed) :
                 fenceEnd ? RoomShort : lead ? RoomLead : RoomCompletion;
        ++noRoom[cause];
        edgeWhy(cause);
    }
    void left(uint32_t ordinal, bool ackLike, bool resent = false) {
        if (!AWDL_PART_SEGMENT_ORDER_COUNTED || !ordinal || ackLike) return;
        if (resent) { ++packetsResent; return; }
        ++packets;
        if (leftOrdinal && before(ordinal,leftOrdinal)) ++packetsLeftBehind;
        else leftOrdinal = ordinal;
    }
    void depth(unsigned waiting) {
        if (!AWDL_PART_SEGMENT_ORDER_COUNTED) return;
        ++depths[!waiting ? 0 : waiting < 2 ? 1 : waiting < 4 ? 2 : waiting < 8 ? 3 : waiting < 16 ? 4 : 5];
    }

    // A segment given to the device. One the stack handed again is behind by its nature
    // and not counted; a packet sent again after a hold is, if a later one left meanwhile.
    void sent(const Segment &s) {
        if (!AWDL_PART_SEGMENT_ORDER_COUNTED || !s.data || s.flow != flow) return;
        if (sentAny && !s.again && before(s.seq,sentSeq)) ++leftBehind;
        if (!sentAny || before(sentSeq,s.seq)) sentSeq = s.seq;
        sentAny = true;
    }
};
// The destinations of the packets a walk of the data queue passed over.
// A later packet for one of them waits behind. More than the table holds: every later
// unicast packet waits.
struct PassedOver {
    // Why the destination was passed over first, and how long that packet was.
    enum Cause : uint8_t { Unheard, NoRoom, Budget, Reply, Causes };
    const uint8_t *dest[4]{};
    uint8_t cause[4]{}, overflowCause = NoRoom;
    unsigned size[4]{};
    unsigned count = 0;
    bool overflow = false;
    void pass(const uint8_t *raw, bool ackLike, bool part = AWDL_PART_DATA_ORDER_BY_DESTINATION,
              Cause why = NoRoom, unsigned bytes = 0) {
        if (!part || ackLike || (raw[0]&1) || holds(raw,false,part)) return;
        if (count < 4) { cause[count] = why; size[count] = bytes; dest[count++] = raw; }
        else { overflow = true; overflowCause = why; }
    }
    // For a packet that `holds` keeps back: the cause, and whether it is shorter than the
    // packet passed over: a shorter one can leave where that one could not.
    Cause why(const uint8_t *raw, unsigned bytes, bool &shorter) const {
        shorter = false;
        for (unsigned i=0; i<count; ++i) if (!memcmp(dest[i],raw,6)) {
            shorter = bytes < size[i];
            return Cause(cause[i]);
        }
        return Cause(overflowCause);
    }
    bool holds(const uint8_t *raw, bool ackLike, bool part = AWDL_PART_DATA_ORDER_BY_DESTINATION) const {
        if (!part || ackLike || (raw[0]&1)) return false;
        if (overflow) return true;
        for (unsigned i=0; i<count; ++i) if (!memcmp(dest[i],raw,6)) return true;
        return false;
    }
};
// Compare validated ACK-like flows privately, including the IP family.
struct AckFlow {
    uint8_t protocol = 0, version = 0, addresses[32]{}, ports[4]{};
    bool matches(const AckFlow &other) const {
        return protocol && protocol == other.protocol && version == other.version &&
            !memcmp(addresses,other.addresses,sizeof(addresses)) && !memcmp(ports,other.ports,sizeof(ports));
    }
};
inline AckFlow ackLike(const uint8_t *frame, Form form, Body body) {
    unsigned prefix = 0;
    if (form == Encapsulated) {
        unsigned payload;
        if (!decodeBody(frame+body.offset,body.size,payload)) return {};
        prefix = payload-2;
    }
    if (body.size < prefix+2) return {};
    const auto *type = frame+body.offset+prefix;
    const auto *ip = type+2;
    const unsigned size = body.size-prefix-2;
    unsigned offset, length;
    AckFlow flow{};
    if (type[0] == 0x86 && type[1] == 0xdd) {
        if (size < 40 || ip[0]>>4 != 6) return {};
        flow.version = 6;
        flow.protocol = ip[6];
        memcpy(flow.addresses,ip+8,32);
        offset = 40;
        length = unsigned(ip[4])*256+ip[5];
    } else if (type[0] == 8 && !type[1]) {
        if (size < 20 || ip[0]>>4 != 4 || (ip[6]&0xbf) || ip[7]) return {};
        flow.version = 4;
        flow.protocol = ip[9];
        memcpy(flow.addresses,ip+12,8);
        offset = (ip[0]&15)*4;
        const unsigned total = unsigned(ip[2])*256+ip[3];
        if (offset < 20 || total < offset) return {};
        length = total-offset;
    } else return {};
    if (offset > size || length > size-offset) return {};
    const auto *transport = ip+offset;
    if (flow.protocol == 6) {
        if (length < 20 || transport[13] != 0x10 || (transport[12]&15) ||
            (transport[12]>>4)*4u != length) return {};
    } else if (flow.protocol == 17) {
        /* A short UDP packet with this first byte is a QUIC packet
         * with a short header. It is encrypted, so it need not be an acknowledgement: it can
         * carry the end of a stream, a close or a credit. On the NAN link about 2200 of
         * 14000 packets of four transfers were replaced by a newer one of their flow, and
         * in two runs one transfer towards us failed with its payload complete on the air.
         * There such a packet is sent like any other. A TCP segment that only acknowledges
         * is still replaced: its content is known. */
        if (AWDL_PART_NAN_AWDL) return {};
        if (length <= 8 || length > 8+64 || unsigned(transport[4])*256+transport[5] != length ||
            (transport[8]&0xc0) != 0x40) return {};
    } else return {};
    memcpy(flow.ports,transport,sizeof(flow.ports));
    return flow;
}

struct Sequences {
    struct Entry { uint8_t dest[6]; uint16_t next; };
    Entry entries[64]{};
    unsigned count = 0;
    Entry *find(const uint8_t *dest) {
        for (unsigned i=0; i<count; ++i) if (!memcmp(dest,entries[i].dest,6)) return entries+i;
        if (count == 64) return nullptr;
        memcpy(entries[count].dest,dest,6);
        return entries+count++;
    }
};
// Count observed, eligible intervals per destination and multicast.
// Unused time excludes the nominal PPDU time of successful doorbell submissions.
enum Expiry { NoWindow, OwnerBusy, BudgetBlocked, Drain, StationProtection, ServicePending, Expiries };
struct Opportunity {
    uint64_t first = 0, end = 0, plan = 0, revision = 0, used = 0;
    unsigned frames = 0;
    void sample(uint64_t now, uint64_t until, uint64_t planId, uint64_t tree,
                uint64_t (&hist)[6], uint64_t &unused) {
        if (end && (now >= end || until <= now || plan != planId || revision != tree)) {
            const uint64_t stop = now < end ? now : end;
            const uint64_t span = stop > first ? stop-first : 0;
            unused += span > used ? span-used : 0;
            ++hist[frames < 2 ? frames : frames < 4 ? 2 : frames < 8 ? 3 : frames < 16 ? 4 : 5];
            *this = {};
        }
        if (until <= now) return;
        if (!end) { first = now; plan = planId; revision = tree; }
        end = until;
    }
};
// Count distinct local 44 slots and each blocker once per slot.
// Host durations in microseconds, with exact sums for interval means.
struct WaitTimes {
    uint64_t bins[7]{}, totalUs = 0;
    void add(uint64_t ns) {
        const auto us = ns/1000;
        ++bins[us < 256 ? 0 : us < 1024 ? 1 : us < 4096 ? 2 : us < 16000 ? 3 :
               us < 64000 ? 4 : us < 300000 ? 5 : 6];
        totalUs += us;
    }
};
// The serial cycle of one data frame after another, in the bins a cycle of under a
// millisecond needs.
struct CycleTimes {
    uint64_t bins[7]{}, totalUs = 0;
    void add(uint64_t ns) {
        const auto us = ns/1000;
        ++bins[us < 32 ? 0 : us < 64 ? 1 : us < 128 ? 2 : us < 256 ? 3 : us < 512 ? 4 : us < 1024 ? 5 : 6];
        totalUs += us;
    }
};
// Device: doorbell to the reaped completion. Hop: completion to the sender that may sleep.
// Flush: the command that proves the queue empty. Service: its return to the entry of the
// next send. Publish: that entry to the next doorbell. Clock: one device clock read on the
// way. Whole: doorbell to doorbell.
// The last two are the pauses between two data frames of one
// session: from the end of a frame to the next one given to the device, when the next
// did not follow at once, after a frame that was acknowledged and after one that was not.
enum CycleStage { CycleDevice, CycleHop, CycleFlush, CycleService, CyclePublish, CycleClock, CycleWhole,
                  CycleGap, CycleGapUnacked, CycleStages };
// The end of the last data frame in a session, for the pause before the next one.
struct SessionGap {
    uint64_t doneNs = 0, session = 0;
    bool acked = false;
    void done(uint64_t now, uint64_t sessionStart, bool up, bool ack) {
        doneNs = up ? now : 0;
        session = sessionStart;
        acked = ack;
    }
    // The pause before a frame given to the device now, or zero when the last frame ended
    // in another session or outside one. Taken once.
    uint64_t before(uint64_t now, uint64_t sessionStart, bool up) {
        const uint64_t gap = up && doneNs && session == sessionStart && now > doneNs ? now-doneNs : 0;
        doneNs = 0;
        return gap;
    }
};
struct CycleMarks {
    uint64_t doorbellNs = 0, reapedNs = 0, flushedNs = 0;
    bool chained = false;
};
enum WaitGate { PublicationTime, OwnerTime, SettleTime, NoDispatchTime, ServiceTime, WaitGates };
struct WindowHistory {
    unsigned queueSlots = 0, candidates = 0, lastSlot = 16, seenReasons = 0;
    unsigned reasons[WindowBlocks]{};
    uint64_t nextSlotNs = 0, validUntilNs = 0;
    uint16_t localMask = 0;
    unsigned cursor = 0;
    uint64_t slotStartNs = 0, lastServiceNs = 0;
    WaitTimes unsampled{};
    void finishSlot(uint64_t endNs) {
        if (lastSlot != 16 && !seenReasons) {
            ++reasons[NoDispatch];
            if (endNs >= slotStartNs) unsampled.add(endNs-slotStartNs);
        }
        lastSlot = 16;
        seenReasons = 0;
    }
    // Advance the last qualified schedule across gaps between workloop samples.
    // The caller caps this interval at the packet deadline and anchor freshness.
    void advance(uint64_t until, uint64_t slotNs) {
        while (nextSlotNs && nextSlotNs <= until && nextSlotNs < validUntilNs) {
            finishSlot(nextSlotNs);
            cursor = (cursor+1)%16;
            if (localMask & (1u<<cursor)) observe(cursor,nextSlotNs);
            nextSlotNs += slotNs;
        }
        if (until >= validUntilNs) { finishSlot(validUntilNs); nextSlotNs = 0; }
    }
    void align(unsigned slot, uint16_t mask, uint64_t next, uint64_t limit, uint64_t now) {
        if (slot != cursor || !(mask & (1u<<slot))) finishSlot(now);
        cursor = slot;
        localMask = mask;
        if (mask & (1u<<slot)) observe(slot,now);
        nextSlotNs = next;
        validUntilNs = limit;
    }
    void observe(unsigned slot, uint64_t now) {
        if (slot == lastSlot) return;
        slotStartNs = now;
        lastSlot = slot;
        seenReasons = 0;
        ++candidates;
    }
    void reject(WindowBlock reason) {
        const unsigned bit = 1u << reason;
        if (!(seenReasons & bit)) ++reasons[reason];
        seenReasons |= bit;
    }
};
// Distinguish transport timing from changes to a peer lease.
enum PublicationRefusal { ShortPublication, Deadline, BusyOwner, PendingFence, LeaseChanged,
                          Transport, PublicationReasons };
enum BudgetRefusal { BudgetOk, SecondLimit, UnackedLimit, BothLimits, BudgetReasons };
struct TxStats {
    // First closed gate by recent root-change and presence-close bits.
    enum GateReason { PresenceRecovery, NativeGate, NativeDisabled, MasterLoss, FollowerMode, GateReasons };
    uint64_t gateContext[GateReasons][4]{};
    uint64_t staleTarget[2]{}, ackLike[2]{}, ackAge[4]{}, destQueuePeak = 0;
    // The newest acknowledgement of a flow that outlived its first lifetime without a
    // window: kept for the bounded wait, then sent, expired at the bound, replaced by two
    // newer ones of its flow, or ended otherwise; and one not kept because too many waited.
    enum KeptAck { AckKept, AckKeptSent, AckKeptExpired, AckKeptSuperseded, AckKeptOther, AckKeptLimit, KeptAcks };
    uint64_t keptAck[KeptAcks]{}, keptAckWaitMs[4]{};
    void keptAckEnded(uint64_t keptUntil, KeptAck how) { if (keptUntil) ++keptAck[how]; }
    void keptAckSent(uint64_t keptUntil, uint64_t at, uint64_t now) {
        if (!keptUntil) return;
        ++keptAck[AckKeptSent];
        const uint64_t ms = now > at ? (now-at)/1000000 : 0;
        ++keptAckWaitMs[ms < 250 ? 0 : ms < 500 ? 1 : ms < 1000 ? 2 : 3];
    }
    void expire(bool ack, bool carried, bool sending) {
        if (ack) ++ackAge[3];
        drop(ack ? ExpiredAck : carried ? ExpiredRoot : Expired,sending);
    }
    // Record independent destination evidence once per published unicast MPDU.
    void sentTo(uint64_t now, uint64_t heard, bool replaced) {
        constexpr uint64_t silenceNs = 5000000000ULL;
        if (heard && now >= heard && now-heard > silenceNs) ++staleTarget[0];
        if (replaced) ++staleTarget[1];
    }

    // Attribute a drop to the flow phase at enqueue or direct refusal.
    WaitTimes replyDelay{};
    uint64_t phaseDrops[2][Drops]{}, idleReasons[7]{}, reactiveSent = 0, reactiveDeferred = 0;
    void drop(Drop why, bool peerSending) {
        ++dropped[why];
        ++phaseDrops[peerSending][why];
    }
    WaitTimes waits[WaitGates]{};
    uint64_t tries[RateCount][4]{}, completionDispatches = 0;
    uint64_t publication[PublicationReasons]{}, budgets[BudgetReasons]{};
    // Frames that waited for the airtime budget, by destination row: the tracked transmitters,
    // then multicast, then a destination without a track.
    static constexpr unsigned budgetRows = 34;
    struct BudgetWait { uint64_t frames, totalUs, maxUs, queuePeak; } budgetWait[budgetRows]{};
    WaitTimes budgetWaits{};
    CycleTimes cycle[CycleStages]{};
    uint64_t walksSkipped = 0;
    // Frames for one peer that were given one whole cycle to wait beside 44.
    uint64_t cycleWaits = 0;
    // Frames sent inside the guard before a slot opening that could hold no sync frame of ours.
    uint64_t syncGuardLifted = 0, syncGuardLiftedByPeriod = 0;
    // Frames whose lifetime ended while the owner settled after a held frame, whatever the cause named.
    uint64_t expiredInSettle = 0;
    uint64_t budgetQueuePeak = 0;
    void budgetDeferred(unsigned row, unsigned destinationDepth, unsigned queueDepth) {
        auto &r = budgetWait[row < budgetRows ? row : budgetRows-1];
        if (destinationDepth > r.queuePeak) r.queuePeak = destinationDepth;
        if (queueDepth > budgetQueuePeak) budgetQueuePeak = queueDepth;
    }
    // A frame can wait for the budget more than once. It is one frame; each wait has its length.
    void budgetWaited(unsigned row, uint64_t ns, bool first) {
        auto &r = budgetWait[row < budgetRows ? row : budgetRows-1];
        if (first) ++r.frames;
        r.totalUs += ns/1000;
        if (ns/1000 > r.maxUs) r.maxUs = ns/1000;
        budgetWaits.add(ns);
    }
    uint64_t rates[2][RateCount]{}, transitions[RateCount][RateCount]{};
    uint64_t fpsSecond = 0, fpsCount = 0;
    void dispatch(uint64_t ns, bool group, Rate rate) {
        const auto second = ns/1000000000;
        if (fpsSecond != second) { fpsSecond = second; fpsCount = 0; }
        ++fpsCount;
        ++rates[group][rate];
        ++sent;
    }
    uint64_t noWindowReasons[WindowBlocks]{}, queuePlan44[17]{}, expiryPlan44[17]{},
             candidateWindows[10]{};
    void noWindow(const WindowHistory &h, unsigned currentSlots) {
        for (unsigned i=0; i<7; ++i) waits[NoDispatchTime].bins[i] += h.unsampled.bins[i];
        waits[NoDispatchTime].totalUs += h.unsampled.totalUs;
        if (!h.candidates) ++noWindowReasons[NoCandidate];
        ++queuePlan44[h.queueSlots];
        ++expiryPlan44[currentSlots];
        ++candidateWindows[h.candidates < 9 ? h.candidates : 9];
        for (unsigned i=0; i<WindowBlocks; ++i) noWindowReasons[i] += h.reasons[i];
    }
    // Definite v7 drops and descriptors retired by an exact flush range.
    uint64_t lifetimeDrops = 0, retryDrops = 0, flushed = 0;
    uint64_t expired[Expiries]{}, windowFrames[6]{}, windowUnusedUs = 0;
    uint64_t queued = 0, sent = 0, acked = 0, dropped[Drops]{}, failed[2]{}, completed[2]{},
             retries[2]{}, airtime = 0;
};
template<class Packet> struct TxQueue {
    // Retain 128 shared slots above one destination.
    static constexpr unsigned capacity = 1664, byteLimit = 5*512*1024;
    // The packets one destination may have waiting. On the NAN link there is one peer and
    // short UDP packets are not replaced; on hardware 483 packets found no room at 64.
    static constexpr unsigned destinationLimit = AWDL_PART_NAN_AWDL ? KGP_BE200_NAN_QUEUE : 64;
    static constexpr uint64_t normalAgeNs = 500000000, rootAgeNs = 3000000000ULL;
    // An acknowledgement is worth sending for a short time only. The newest one of a flow
    // may wait once for one whole cycle of sixteen slots, so that every recurring window of
    // its destination comes by, and at most this many wait at a time.
    static constexpr uint64_t ackAgeNs = 150000000, keptAckAgeNs = 1100000000;
    // Beside 44 the radio is on 44 in runs between the station's slots, and a frame for one
    // peer leaves only while that peer was just heard. Its window can be most of a cycle
    // away, so such a frame waits one whole cycle of sixteen slots.
    // Two cycles. With one cycle, on hardware 313 packets expired in twenty
    // stalls of somewhat more than one cycle, each a loss the sender's TCP answers by slowing
    // down. The bound stays: the sender repeats a packet after about a second anyway, and
    // the queue's length and byte limits hold whatever waits.
    static constexpr uint64_t cycleAgeNs = AWDL_PART_DATA_WAITS_TWO_CYCLES ? 2*keptAckAgeNs : keptAckAgeNs;
    // With the sparse-slot part group data waits as long: the one
    // slot of a sync master that names 44 once comes by once a cycle.
    static uint64_t dataAgeNs(bool beside44, bool group, bool sparse = AWDL_PART_SPARSE_SLOT) {
        return AWDL_PART_DATA_WAITS_ONE_CYCLE && beside44 && (!group || sparse) ? cycleAgeNs : normalAgeNs;
    }
    static constexpr unsigned keptAckLimit = 8;
    // Move one entry to the head and keep the order of all others.
    void promote(unsigned offset) {
        const auto entry = at(offset);
        for (unsigned i=offset; i; --i) at(i) = at(i-1);
        at(0) = entry;
    }
    // A bounded class of the rotating FIFO, including the original intake wait and every
    // change of root.
    unsigned groups=0;
    static constexpr unsigned groupLimit=32;
    // One cycle of sixteen slots is 1,048,576 us. A group frame for a peer with a single
    // slot on 44 otherwise expires just before it.
    static constexpr uint64_t groupNs=1250000000ULL;
    struct Entry {
        Packet packet;
        uint64_t at, revision;
        unsigned bytes;
        uint64_t rootSince = 0;
        bool ack = false;
        bool group=false, held=false;
        // Retain demand sampling. Rotating a waiting entry is not another packet.
        bool planCounted = false;
        // Set once for the newest acknowledgement of a flow that found no window in its
        // first lifetime: the time its bounded wait for the next window ends.
        uint64_t keptUntil = 0;
        // How long a data frame may wait, when that is not the usual time.
        uint64_t ageNs = 0;
        uint64_t key = 0;
    };
    // Keep an exact count for the common destination through rotations and
    // retries. Other destinations and reclaimable ACKs use the full walk.
    unsigned cursor = 0, same = 0, kept = 0;
    uint64_t common = 0;
    static uint64_t keyOf(const uint8_t *dest) {
        uint64_t key = 0;
        memcpy(&key,dest,6);
        return key;
    }
    void account(const Entry &e, bool add) {
        if (e.group) groups=add ? groups+1 : groups-1;
        if (add && !depth) common = e.key;
        if (e.key == common) same = add ? same+1 : same-1;
        if (e.keptUntil) kept = add ? kept+1 : kept-1;
    }
    bool prepend(Entry entry) {
        if (!fits(entry.bytes)) return false;
        account(entry,true);
        head = head ? head-1 : capacity-1;
        at(0) = entry;
        ++depth;
        bytes += entry.bytes;
        return true;
    }
    Entry items[capacity]{};
    unsigned head = 0, depth = 0, bytes = 0, reservedBytes = 0;

    // Read a logical FIFO position independently of the physical ring head.
    Entry &at(unsigned offset) { return items[(head+offset)%capacity]; }

    // Bound the shared backlog across all destinations, including multicast.
    bool fits(unsigned count) const { return depth < capacity && count <= byteLimit-bytes-reservedBytes; }
    // Requeue a complete lease without extending its deadline.
    bool push(Entry entry) {
        if (!fits(entry.bytes)) return false;
        account(entry,true);
        at(depth++) = entry;
        bytes += entry.bytes;
        return true;
    }
    // Bind a new stack copy to its enqueue time and election revision.
    bool push(Packet packet, uint64_t now, uint64_t revision, unsigned count) {
        return push({packet,now,revision,count});
    }
    Entry pop() {
        auto entry = at(0);
        account(entry,false);
        head = (head+1)%capacity;
        --depth;
        bytes -= entry.bytes;
        return entry;
    }
    // Remove a specific ACK while preserving the relative order of every survivor.
    Entry remove(unsigned offset) {
        if (!offset) return pop();
        auto entry = at(offset);
        account(entry,false);
        if (offset < depth/2) {
            for (unsigned i=offset; i; --i) at(i) = at(i-1);
            head = (head+1)%capacity;
            --depth;
            bytes -= entry.bytes;
            return entry;
        }
        for (unsigned i=offset+1; i<depth; ++i) at(i-1) = at(i);
        --depth;
        bytes -= entry.bytes;
        return entry;
    }
    // Churn gives a packet one bounded wait. Repeated changes cannot renew it.
    static uint64_t deadline(const Entry &entry) {
        if (entry.group) return entry.at+groupNs;
        if (entry.ack) return entry.keptUntil ? entry.keptUntil : entry.at+ackAgeNs;
        return entry.rootSince ? entry.rootSince+rootAgeNs : entry.at+(entry.ageNs ? entry.ageNs : normalAgeNs);
    }
    static bool expired(const Entry &entry, uint64_t now) {
        if (entry.group) return now>=deadline(entry);
        return (entry.ack || entry.rootSince) ? now >= deadline(entry) : now > deadline(entry);
    }
};
// The open fence of one frame at its worst case: the frame can occupy the air until the
// fence ends, and no longer than a hold may last.
inline unsigned openFenceUs(uint64_t now, uint64_t end, unsigned cost, unsigned heldLimit) {
    const uint64_t span = end > now ? end-now : 0;
    return unsigned(span < heldLimit ? span : heldLimit)+cost;
}
// Charge the open fence at its latest possible end before the next send. A frame the
// device holds is charged for the whole hold when the hold is seen, and a missing
// completion leaves that debit in place. Include both partial buckets.
struct DataBudget {
    // A 100 ms hold plus the retry charge can cross two bucket boundaries.
    static constexpr unsigned bucketCount = 103;
    struct Bucket { uint64_t ordinal; unsigned used, unacked; } buckets[bucketCount]{};
    uint64_t bookedEnd = 0;
    unsigned booked = 0;
    // Data may use 30 % of a second, and 5 % of ten seconds while nothing is acknowledged.
    static constexpr unsigned secondLimitUs = 300000, unackedLimitUs = 500000;
    struct Usage {
        unsigned recent = 0, unacked = 0;
        // The caller names the second's limit; the default is secondLimitUs.
        BudgetRefusal refusal(unsigned worst, unsigned second = secondLimitUs) const {
            if (recent+worst > second) return unacked+worst > unackedLimitUs ? BothLimits : SecondLimit;
            return unacked+worst > unackedLimitUs ? UnackedLimit : BudgetOk;
        }
    };
    Usage usage(uint64_t now) const {
        Usage sum{};
        const uint64_t tick = now/100000;
        for (const auto &b : buckets) {
            const uint64_t age = tick >= b.ordinal ? tick-b.ordinal : 0;
            if (age <= 10) sum.recent += b.used;
            if (age <= 100) sum.unacked += b.unacked;
        }
        return sum;
    }
    BudgetRefusal refusal(uint64_t now, unsigned worst, unsigned second = secondLimitUs) const {
        return usage(now).refusal(worst,second);
    }
    bool permits(uint64_t now, unsigned worst) const {
        return refusal(now,worst) == BudgetOk;
    }
    void debit(uint64_t now, unsigned us, bool ack) {
        const uint64_t ordinal = now/100000;
        auto &b = buckets[ordinal%bucketCount];
        if (b.ordinal != ordinal) b = {ordinal,0,0};
        b.used += us;
        if (ack) {
            for (auto &previous : buckets) previous.unacked = 0;
        } else b.unacked += us;
    }
    void reserve(uint64_t now, unsigned worst) {
        bookedEnd = now+worst;
        booked = worst;
        debit(bookedEnd,booked,false);
    }
    // Raise the open booking for a frame that outlasts its fence.
    void hold(unsigned worst) {
        if (!booked || worst <= booked) return;
        const auto end = bookedEnd;
        cancel();
        booked = worst;
        bookedEnd = end;
        debit(end,worst,false);
    }
    void cancel() {
        auto &b = buckets[(bookedEnd/100000)%bucketCount];
        if (booked && b.ordinal == bookedEnd/100000) {
            b.used -= booked;
            b.unacked -= booked;
        }
        booked = 0;
    }
    void finish(uint64_t now, unsigned us, bool ack) {
        cancel();
        debit(now,us,ack);
    }
};
// Several packets for one peer in one frame: an A-MSDU. The device still holds one frame
// under one token, with one completion and one flush, so every rule for a held frame is the
// rule for one frame. The body is at most 3,839 octets, the length every HT station
// receives, until bundles of that length were acknowledged; then it may grow to what the
// peer says it receives in one MPDU.
struct Bundle {
    static constexpr unsigned headerBytes = 26, checksum = 4, baseBody = 3839, maxPackets = 8, subframeHeader = 14;
    // The body limits by the MPDU length a peer announces: 3,895, 7,991 and 11,454 octets
    // less the header and the checksum. The first stays at the A-MSDU length of HT.
    static constexpr unsigned bodyLimit(unsigned mpduCode) {
        return mpduCode == 0 ? baseBody : (mpduCode == 1 ? 7991u : 11454u)-headerBytes-checksum;
    }
    static constexpr unsigned maxBody = 11454-headerBytes-checksum;
    uint8_t bytes[headerBytes+maxBody+2];
    unsigned size = 0, count = 0;
    unsigned packets[maxPackets];
    // When each packet was queued: a queue slot may be given to a new packet while the frame is published.
    uint64_t queuedAt[maxPackets];
    void clear() { size = count = 0; }
    static constexpr unsigned padded(unsigned octets) { return (octets+3)&~3u; }
    // The frame length after a frame of frameBytes joined one of sizeBytes; zero when it
    // does not fit a body of limit octets. sizeBytes zero begins the bundle. A subframe starts
    // on a multiple of four octets after the header, and only the last one is not padded.
    static constexpr unsigned grown(unsigned sizeBytes, unsigned frameBytes, unsigned limit = baseBody) {
        return frameBytes <= headerBytes || limit > maxBody ? 0
             : (sizeBytes ? headerBytes+padded(sizeBytes-headerBytes) : headerBytes)+subframeHeader+frameBytes-headerBytes
                   <= headerBytes+limit
               ? (sizeBytes ? headerBytes+padded(sizeBytes-headerBytes) : headerBytes)+subframeHeader+frameBytes-headerBytes : 0;
    }
    // One packet as encode() built it: a unicast QoS data frame from us in our BSS.
    bool add(const awdl_tx::Mpdu &frame, unsigned packet, unsigned limit = baseBody, uint64_t at = 0) {
        const unsigned next = grown(size,unsigned(frame.size),limit);
        if (!next || count >= maxPackets || frame.bytes[0] != 0x88 || (frame.bytes[4]&1)) return false;
        if (!count) {
            memcpy(bytes,frame.bytes,headerBytes);
            bytes[24] |= 0x80; // A-MSDU present
        } else if (memcmp(bytes+4,frame.bytes+4,18) || ((bytes[24]^frame.bytes[24])&15)) return false; // one priority to a frame
        const unsigned msdu = unsigned(frame.size)-headerBytes;
        unsigned start = count ? headerBytes+padded(size-headerBytes) : headerBytes;
        if (count) memset(bytes+size,0,start-size);
        memcpy(bytes+start,frame.bytes+4,6);
        memcpy(bytes+start+6,frame.bytes+10,6);
        bytes[start+12] = uint8_t(msdu>>8);
        bytes[start+13] = uint8_t(msdu);
        memcpy(bytes+start+subframeHeader,frame.bytes+headerBytes,msdu);
        size = next;
        queuedAt[count] = at;
        packets[count++] = packet;
        return true;
    }
    // The header of a bundle is that of its first packet with the A-MSDU bit and nothing else.
    bool headerSound(const awdl_tx::Mpdu &first, bool own = AWDL_PART_BUNDLE_HEADER) const {
        return !own || (count > 1 && bytes[0] == 0x88 && !memcmp(bytes,first.bytes,24) &&
                        bytes[24] == (first.bytes[24] | 0x80) && bytes[25] == first.bytes[25]);
    }
};
// The header the device sends with a data frame. For a bundle it is the bundle's own,
// which carries the A-MSDU bit. With the header of the first packet the receiver
// acknowledges the frame and cannot read it.
inline const uint8_t *airHeader(const Bundle &bundle, const awdl_tx::Mpdu &first, bool own = AWDL_PART_BUNDLE_HEADER) {
    return bundle.count > 1 && own ? bundle.bytes : first.bytes;
}
// A plan that names 44 in one or two slots of sixteen is sparse: the plan of a device that
// is joined to an access point on another channel and awake. On hardware, without the
// rules for such a plan, the system gave us 107 packets, 89 of them unicast, and none of
// those left: each waited for a window and expired. The counters tell which rule acted.
struct SparseSlots {
    enum Count { GroupWholeSlot,  // group data chosen in a sparse slot of the sync master, after its first AW
                 GroupChosen,     // group data chosen while the sync master's plan is sparse
                 UnicastChosen,   // unicast data chosen for a heard destination with a sparse plan
                 UnknownChosen,   // unicast data for a destination that was not heard, chosen in the group window
                 StationPassed,   // passes that went on with station frames waiting, a sparse slot being open
                 GuardStopped,    // passes the sync guard stopped while a sparse slot was open
                 // A pass that went on with station frames waiting takes only frames for a
                 // sparse plan, and the doorbell lets those pass as well. On hardware a pass
                 // that chose any frame had it refused by the doorbell for the waiting
                 // station frames: 239 packets were dropped, as many as passes.
                 StationSkipped,  // frames such a pass left queued: their destination's plan is not sparse
                 DoorbellPassed,  // frames for a sparse plan the doorbell let pass with station frames waiting
                 // The congestion mark (see AwdlParts.hpp).
                 CongestionMarked,     // packets marked at a deep queue
                 CongestionUnmarkable, // packets at a deep queue whose sender did not declare them capable
                 CongestionShort,      // packets at a deep queue too short to be marked
                 Counts };
    uint64_t counts[Counts]{};
    mutable uint64_t published[Counts]{};
    static constexpr bool sparse(uint16_t mask) {
        return mask && __builtin_popcount(mask) <= 2;
    }
    const uint64_t *publish() const {
        for (unsigned i = 0; i < Counts; ++i) published[i] = counts[i];
        return published;
    }
};
// Whether bundles are used, how long they may be, and what became of them. Three things end
// their use for a hold (SelfReset.hpp): a device fault with a bundle in flight, bundles that are never
// acknowledged, and bundles that are acknowledged while the peer sends us nothing any more,
// which is how a peer that does not take them apart would look.
struct Bundling {
    enum Cause : unsigned { On, DeviceFault, Unacked, Unanswered };
    static constexpr unsigned unackedLimit = 4, unansweredLimit = 64, tierProof = 16, tierFailures = 2;
    static constexpr uint64_t unansweredNs = 2000000000ULL;
    // The steps of a bundle, smallest first. Two packets no longer than a single frame may
    // be; two packets up to the shortest A-MSDU every receiver takes; up to eight packets
    // of that length; then the two longer MPDUs a peer may announce.
    static constexpr unsigned tiers = 5, baseTier = 2, singleFrameBody = 2304-Bundle::headerBytes;
    static constexpr unsigned tierPackets(unsigned step) { return step < baseTier ? 2 : Bundle::maxPackets; }
    static constexpr unsigned tierBody(unsigned step) {
        return !step ? singleFrameBody : step <= baseTier ? Bundle::baseBody : Bundle::bodyLimit(step-baseTier);
    }
    // Without the rise by acknowledgements alone, a step below the form of eight packets
    // also rose when a few bundles were acknowledged and many packets waited that this
    // step could not take.
    static constexpr unsigned blockedProof = 2, blockedLimit = 64;
    bool off = false, inFlight = false;
    unsigned cause = On, unackedRun = 0, unanswered = 0;
    uint64_t unansweredSince = 0;
    // The step allowed now. It rises after sixteen bundles were acknowledged at the present
    // one, and falls for good after two bundles that only the present step allows failed.
    unsigned tier = 0, tierAcked = 0, tierFailed = 0, flightBody = 0, flightPackets = 0;
    bool tierLocked = false;
    // The longest body acknowledged, and what was at the device when it failed.
    uint64_t largestAcked = 0, faultBody = 0, faultPackets = 0, tierBlocked = 0, blockedRun = 0;
    // Frames by their number of packets, two to eight; packets and octets in bundles;
    // bundles acknowledged and not; packets no longer queued when their bundle was sent;
    // bundles given up for a window too short or a frame that could not be built.
    uint64_t frames[Bundle::maxPackets-1]{}, packets = 0, octets = 0, acked = 0, failed = 0, missing = 0, single = 0;
    // Bundles are also made at the legacy step of 54 Mbit/s where the build says so.
    // Without them, on hardware a transfer from the Mac was 5,400 frames of one packet
    // each, 2,200 of them shorter than a full one, with 16 packets or more waiting at 97 %
    // of them.
    bool allowed(Rate rate, bool firstFrame, bool part = AWDL_PART_BUNDLE_PACKETS,
                 unsigned legacy = AWDL_PART_BUNDLE_LEGACY) const {
        return part && !off && !firstFrame &&
            (rate == Ht4 || rate == Vht4 || rate == Ht7 || rate == Vht7 || (legacy && rate == Legacy54));
    }
    // The longest body of a bundle at this rate on this queue. cap is what the queue allows
    // by the other rules. At a legacy step: a single frame's length, or the A-MSDU
    // length of HT, by the build; never the longer MPDUs of VHT.
    static constexpr uint32_t legacyCap(Rate rate, uint32_t cap, unsigned legacy = AWDL_PART_BUNDLE_LEGACY) {
        return rate != Legacy54 && rate != Legacy24 ? cap
             : legacy >= 2 ? uint32_t(Bundle::baseBody) : legacy == 1 ? uint32_t(singleFrameBody) : cap;
    }
    // The step in force for a peer: ours, held at the form of eight packets unless the peer
    // announces a longer MPDU and the device has a region to read a long body from.
    unsigned step(unsigned peerCode, bool longRegion, bool longPart = AWDL_PART_BUNDLE_LONG,
                  bool careful = AWDL_PART_BUNDLE_SMALLEST_FIRST) const {
        unsigned now = careful ? tier : tier+baseTier;
        if (now >= tiers) now = tiers-1;
        const unsigned longest = longPart && longRegion ? baseTier+(peerCode < 2 ? peerCode : 2) : baseTier;
        return now < longest ? now : longest;
    }
    unsigned bodyLimit(unsigned peerCode, bool longRegion, bool longPart = AWDL_PART_BUNDLE_LONG,
                       bool careful = AWDL_PART_BUNDLE_SMALLEST_FIRST) const {
        return tierBody(step(peerCode,longRegion,longPart,careful));
    }
    unsigned packetLimit(unsigned peerCode, bool longRegion, bool longPart = AWDL_PART_BUNDLE_LONG,
                         bool careful = AWDL_PART_BUNDLE_SMALLEST_FIRST) const {
        return tierPackets(step(peerCode,longRegion,longPart,careful));
    }
    // A packet waited that the eight-packet form would have taken and this step did not.
    void blocked(bool careful = AWDL_PART_BUNDLE_SMALLEST_FIRST) {
        if (!careful || tier >= baseTier) return;
        ++tierBlocked;
        if (blockedRun < blockedLimit) ++blockedRun;
        rise();
    }
    // A step rises only by bundles of its own that were acknowledged.
    void rise(bool careful = AWDL_PART_BUNDLE_SMALLEST_FIRST, bool byAcks = AWDL_PART_BUNDLE_RISE_BY_ACKS) {
        const unsigned last = careful ? tiers-1 : tiers-1-baseTier;
        if (tierLocked || tier >= last) return;
        const bool held = !byAcks && careful && tier < baseTier && tierAcked >= blockedProof && blockedRun >= blockedLimit;
        if (tierAcked < tierProof && !held) return;
        ++tier;
        tierAcked = 0;
        blockedRun = 0;
    }
    void sent(unsigned count, unsigned bytes) {
        if (count < 2 || count > Bundle::maxPackets) return;
        ++frames[count-2];
        packets += count;
        octets += bytes;
        inFlight = true;
        flightBody = bytes > Bundle::headerBytes ? bytes-Bundle::headerBytes : 0;
        flightPackets = count;
    }
    // Whether the bundle at the device is one that only the present step allows.
    bool flightAbove(bool careful = AWDL_PART_BUNDLE_SMALLEST_FIRST) const {
        const unsigned now = careful ? tier : tier+baseTier;
        if (!now || (!careful && now == baseTier)) return false;
        const unsigned below = (now < tiers ? now : tiers-1)-1;
        return flightBody > tierBody(below) || flightPackets > tierPackets(below);
    }
    // peerDataNs is when the peer last sent us a data frame of its own.
    void completed(bool ack, uint64_t now, uint64_t peerDataNs) {
        inFlight = false;
        const bool above = flightAbove();
        if (!ack) {
            ++failed;
            if (!acked && ++unackedRun >= unackedLimit) { off = true; cause = Unacked; }
            if (above && ++tierFailed >= tierFailures) {
                --tier;
                tierLocked = true;
                tierAcked = tierFailed = 0;
            }
            return;
        }
        ++acked;
        unackedRun = 0;
        if (flightBody > largestAcked) largestAcked = flightBody;
        if (above) tierFailed = 0;
        ++tierAcked;
        rise();
        if (!unansweredSince || peerDataNs >= unansweredSince) {
            unansweredSince = now;
            unanswered = 0;
        }
        if (++unanswered >= unansweredLimit && now-unansweredSince >= unansweredNs) { off = true; cause = Unanswered; }
    }
    // Returns whether a bundle was at the device when it failed.
    bool deviceFault() {
        const bool atDevice = inFlight;
        if (atDevice) { off = true; cause = DeviceFault; faultBody = flightBody; faultPackets = flightPackets; }
        inFlight = false;
        return atDevice;
    }
    // The hold on bundles is over (SelfReset.hpp): they begin again at the smallest step,
    // and what counted against them counts anew.
    void again() {
        off = tierLocked = false;
        cause = On;
        unackedRun = unanswered = 0;
        unansweredSince = 0;
        tier = tierAcked = tierFailed = 0;
        blockedRun = 0;
    }
    // The hold on a step that fell is over: it may rise again by acknowledged bundles.
    void unlockStep() { tierLocked = false; tierAcked = tierFailed = 0; }
    static constexpr unsigned publishedValues = 24;
    mutable uint64_t published[publishedValues]{};
    const uint64_t *publish() const {
        published[0] = off;
        published[1] = cause;
        for (unsigned i = 0; i < Bundle::maxPackets-1; ++i) published[2+i] = frames[i];
        published[9] = packets;
        published[10] = octets;
        published[11] = acked;
        published[12] = failed;
        published[13] = missing;
        published[14] = single;
        published[15] = unackedRun;
        published[16] = unanswered;
        published[17] = tier;
        published[18] = tierLocked;
        published[19] = tierFailed;
        published[20] = largestAcked;
        published[21] = faultBody;
        published[22] = faultPackets;
        published[23] = tierBlocked;
        return published;
    }
};
inline unsigned ofdm24(unsigned bytes) {
    return duration(Legacy24,bytes);
}
}
