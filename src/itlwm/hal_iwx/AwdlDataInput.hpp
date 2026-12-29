// SPDX-License-Identifier: GPL-2.0
// Receive the AWDL data frames of peers and hand their packets to the interface.
// Holds the decoders of unicast and of group-addressed AWDL data, HandUp, the check of a
// packet before the stack gets it, PeerTable, the recently heard transmitters whose data
// is taken, and Queue, which admits a decoded frame, drops repeats by their sequence
// number, keeps the packets until the interface takes them and counts every refusal by
// its cause. Output counts what we send, by link-layer metadata only.
// Included by AwdlDataTx.hpp and AwdlPeerInput.hpp.
#pragma once
// The descriptor receipt is retained until ifnet consumes it.
#include "NanPath.hpp"
#include "NanDuplicates.hpp"
#include "AwdlRxShape.hpp"
#include "AwdlMdns.hpp"
// The ingress bin is carried through ifnet completion.
#include "NanGroup.hpp"
#include "NanStream.hpp" // Same DNS verifier for both paths.
#include <stdint.h>
#include <string.h>

namespace awdl_data {
inline unsigned typeBin(unsigned type) { return type == 0x86dd ? 0 : type == 0x0806 ? 1 : 2; }

// Keep the first eight numeric fields, and keep counting those
// fields after the table fills. The aggregate bins still include every frame.
struct EtherTypes {
    struct Entry { uint64_t type, count; } entries[8]{};
    bool record(uint32_t type) {
        for (auto &entry : entries) {
            if (!entry.count || entry.type == type) {
                entry.type = type;
                ++entry.count;
                return true;
            }
        }
        return false;
    }
};

// Count only link-layer metadata. Never retain a frame or destination.
struct Output {
    uint64_t types[3]{}, classes[3]{}, destinations[2]{}, sizes[5]{};
    uint64_t forms[9]{};
    EtherTypes other, llc;
    uint64_t shortLlc = 0, llcOverflow = 0;
    // Packets of ours to the multicast DNS group, by the form of its address:
    // 33:33:00:00:00:fb, 33:33:80:00:00:fb. Counted as the stack gave them.
    uint64_t mdns[2]{};
    void record(const uint8_t *header, size_t copied, size_t size) {
        if (copied < 14) { ++classes[2]; ++types[2]; return; }
        if (header[0] == 0x33 && header[1] == 0x33 && !(header[2]&0x7f) && !header[3] && !header[4] && header[5] == 0xfb) ++mdns[header[2] >> 7];
        const unsigned field = unsigned(header[12]) << 8 | header[13];
        const unsigned bin = typeBin(field);
        ++types[bin];
        if (field >= 0x0600) {
            ++classes[0];
            if (bin == 2) other.record(field);
            return;
        }
        ++classes[1];
        ++destinations[header[0]&1];
        ++sizes[size <= 64 ? 0 : size <= 128 ? 1 : size <= 256 ? 2 : size <= 512 ? 3 : 4];
        if (field < 3 || copied < 17 || size-14 < field) { ++shortLlc; return; }
        const uint32_t key = uint32_t(header[14])<<16 | uint32_t(header[15])<<8 | header[16];
        if (!llc.record(key)) ++llcOverflow;
    }
};

struct Msdu {
    uint8_t ethernet[14];
    unsigned offset, length, seq, tid;
    int alignment; // Signed change to the descriptor-derived LLC start.
    bool retry, withSubframeHeader;
    bool enveloped; // The body stood in one more envelope.
};

/* Group-addressed AWDL data. The kinds of destination, which of them are taken, the
 * frame's shape, and what is remembered of the senders. */
enum class GroupKind : unsigned { None, MdnsV6, OtherV6, V4, Broadcast, Count };
inline GroupKind groupKind(const uint8_t *da) {
    static const uint8_t mdns[6]{0x33,0x33,0,0,0,0xfb}, all[6]{0xff,0xff,0xff,0xff,0xff,0xff};
    if (!memcmp(da,mdns,6)) return GroupKind::MdnsV6;
    if (da[0] == 0x33 && da[1] == 0x33) return GroupKind::OtherV6;
    if (da[0] == 0x01 && da[1] == 0x00 && da[2] == 0x5e && !(da[3]&0x80)) return GroupKind::V4;
    if (!memcmp(da,all,6)) return GroupKind::Broadcast;
    return GroupKind::None;
}
/* An Ethernet II packet with IPv6 to a multicast address, whose
 * Ethernet destination begins 33:33 and is not the one RFC 2464 derives from the IPv6
 * destination (33:33 and its last four octets). True when the destination was set right. */
inline bool groupMapV6(uint8_t *packet, size_t size) {
    if (size < 54 || packet[0] != 0x33 || packet[1] != 0x33 || packet[12] != 0x86 || packet[13] != 0xdd) return false;
    const uint8_t *to = packet+14+24;
    if (to[0] != 0xff || !memcmp(packet+2,to+12,4)) return false;
    memcpy(packet+2,to+12,4);
    return true;
}
constexpr bool groupTaken(GroupKind kind) { return kind == GroupKind::MdnsV6 || kind == GroupKind::OtherV6 || kind == GroupKind::V4; }
/* Whose a queued frame is when it is handed to the interface, by its Ethernet destination.
 * A frame taken as ours carried our address on the air; decodeFrame() refuses any other.
 * By the hand-over it can carry one more destination, the multicast DNS group, and only
 * because the driver wrote it there: awdl_mdns::answerToGroup() readdresses a peer's
 * answer to us alone in the copy for the host, which drops such an answer otherwise.
 * Troubleshooting: when the reader counts answers of a peer to us alone but the host does
 * not resolve that peer's service, read the reader's line on the hand-over of these
 * answers. A frame refused here for its destination is counted there and nowhere else. */
enum class HandoffOwner { Ours, Group, AnswerSentToGroup, Foreign };
inline HandoffOwner handoffOwner(const uint8_t *destination, const uint8_t *ours, bool takenForGroup) {
    if (!memcmp(destination,ours,6)) return HandoffOwner::Ours;
    if (takenForGroup) return (destination[0]&1) ? HandoffOwner::Group : HandoffOwner::Foreign;
    return groupKind(destination) == GroupKind::MdnsV6 ? HandoffOwner::AnswerSentToGroup : HandoffOwner::Foreign;
}
// Dispatch and decode use this same subtype filter.
constexpr bool groupData(unsigned fc) {
    if (fc==0x08) return true;
    return fc==0x88;
}
struct GroupRx {
    uint64_t handedType[2]{};
    struct OutputLog {
        uint64_t sent=0, inPeerSlot=0, held=0, dropped=0;
        struct Event { uint64_t us, local, peer; } events[32]{};
        void published(uint64_t us, unsigned local, unsigned peer) {
            events[sent++%32]={us,local,peer};
            inPeerSlot+=peer<16;
        }
    } output;
    static constexpr unsigned senders = 8, perSecond = 64, queueMost = 48;
    struct Sender { uint8_t address[6]; uint16_t seq; uint8_t tid; bool used; uint64_t at; } cache[senders]{};
    // Taken into the queue and handed to the stack; not taken: a repeat, a sender the data
    // path does not know, over the cap, another destination or shape, the path not open,
    // the queue full, no memory. Taken by GroupKind.
    uint64_t taken = 0, handed = 0, repeats = 0, unknownSender = 0, capped = 0, refused = 0, outside = 0, full = 0, memory = 0;
    uint64_t kinds[unsigned(GroupKind::Count)]{};
    // The way of a frame. Group-addressed data the device gave us on any channel, on 44,
    // those that entered the group path, and those with the AWDL BSSID.
    uint64_t atDevice = 0, on44 = 0, entered = 0, awdl = 0;
    // Of those the device gave us: on the station's channel, on a channel named 0, with
    // the AWDL BSSID on any channel; packets of ours set to the destination of RFC 2464.
    uint64_t onStation = 0, onNone = 0, awdlAtDevice = 0, txMapped = 0;
    // Group packets the stack gave in the AWDL form, and those given a sequence number.
    uint64_t txEncapsulated = 0, txNumbered = 0;
    // Data frames the device gave us on the NAN link's channel; of them dropped at once:
    // to another device, a group frame of another network; AWDL group frames ended after
    // the group path.
    uint64_t dataOnLink = 0, toOther = 0, groupOther = 0, awdlEnded = 0;
    // DMA arrival, kept apart from ifnet success. Time and sequence only. A capture
    // supplies the slot and sender.
    uint64_t descriptors = 0, lastGp2 = 0, lastSeq = 0;
    struct Delivery { uint64_t arrivalUs, seq; } delivered[16]{};
    uint64_t deliveries = 0;
    // Last synchronous command and successful handoffs only.
    uint64_t listSentUs = 0, listError = 0;
    uint64_t handedMdns = 0, handed01 = 0, handedOther = 0;
    nan_group::Meter slots{};
    nan_stream::Trace stream{};
    uint64_t lastGroupEvent=0;
    uint64_t second = 0;
    unsigned inSecond = 0;
    // A repeat: the retry bit and the number last taken from this sender on this TID.
    bool repeat(const uint8_t *sender, unsigned seq, unsigned tid, bool retry) const {
        for (const auto &s : cache)
            if (s.used && !memcmp(s.address,sender,6)) return retry && s.seq == seq && s.tid == tid;
        return false;
    }
    void remember(const uint8_t *sender, unsigned seq, unsigned tid, uint64_t now) {
        Sender *slot = nullptr;
        for (auto &s : cache) if (s.used && !memcmp(s.address,sender,6)) { slot = &s; break; }
        if (!slot) for (auto &s : cache) if (!s.used) { slot = &s; break; }
        if (!slot) { slot = &cache[0]; for (auto &s : cache) if (s.at < slot->at) slot = &s; }
        memcpy(slot->address,sender,6);
        slot->seq = uint16_t(seq); slot->tid = uint8_t(tid); slot->used = true; slot->at = now;
    }
    bool room(uint64_t now) {
        const uint64_t s = now/1000000000ull;
        if (s != second) { second = s; inSecond = 0; }
        if (inSecond >= perSecond) return false;
        ++inSecond;
        return true;
    }
};

// Firmware supplies one bounded subframe per RX descriptor.
enum class DecodeError { Bounds, Destination, Source, Body, None };
// Every addressed-data refusal has one numeric snapshot reason.
// What a packet must be before the stack gets it. A packet with no packet header, or one
// already given back, is not ours to free: it is left where it is. It must also be one
// buffer (parts is the number of mbufs of the packet).
enum class HandUp : unsigned { Sound, NoHeader, Freed, Linked, Short, Length, Parts, Count };
constexpr HandUp handUp(bool header, bool freed, bool linked, size_t stated, size_t chain, unsigned parts = 1) {
    return freed ? HandUp::Freed : !header ? HandUp::NoHeader : linked ? HandUp::Linked :
        stated < 14 ? HandUp::Short : stated != chain ? HandUp::Length : parts != 1 ? HandUp::Parts : HandUp::Sound;
}
constexpr bool handUpFree(HandUp h) { return h == HandUp::Linked || h == HandUp::Short || h == HandUp::Length || h == HandUp::Parts; }
enum class RxDrop { Oversize, Bounds, Destination, Source, Body, SubBounds, SubIndex,
                  HeldBytes, WindowMemory, Duplicate, Unknown, Outside, QueueFull, PacketMemory,
                  GroupFull, OrphanStation, OrphanBaid, StationId, Retiring, Unpublished, Lifetime,
                  Closing, Paused, StationMissing, Bssid, Tid, ArmEpoch, Grant, Sequence, Inactive,
                  Handoff, Protected, Fragment, Count };
struct Subframe {
    bool split, last, descriptorAmsdu;
    Phy phy;
    unsigned index;
    // Preserve RX_MPDU metadata across BA release within the original eight-byte record.
    constexpr Subframe(bool isSplit = false, bool isLast = false, unsigned subIndex = 0,
                       bool aggregateFlag = false, Phy modulation = Phy::Unknown)
        : split(isSplit), last(isLast), descriptorAmsdu(aggregateFlag), phy(modulation), index(subIndex) {}
};

inline DecodeError decodeFrame(const uint8_t *f, unsigned n, bool pad, const uint8_t *vif,
                               Msdu &out, bool allowGroup, bool split) {
    if (n < 26) return DecodeError::Bounds;
    if (f[0] != 0x88 || (f[1]&0x47) || (f[22]&15) || (!split && (f[24]&0x80)))
        return DecodeError::Body;
    if (((f[4]&1) && !allowGroup) || memcmp(f+4,vif,6)) return DecodeError::Destination;
    if ((f[10]&1) || !memcmp(f+10,vif,6)) return DecodeError::Source;
    unsigned offset = bodyPosition(f, pad);
    // A header-bearing split body still has to pass its DA, SA and length checks below.
    const unsigned aligned = snapPosition(f, n, offset, split);
    out.alignment = aligned ? int(aligned) - int(offset) : 0;
    if (aligned) offset = aligned;
    if (offset > n) return DecodeError::Bounds;
    const uint8_t *da = f+4;
    unsigned body = n-offset;
    // A split body that begins with the envelope has no subframe header.
    unsigned inner = 0;
    out.enveloped = false;
    unsigned stream = 0; // A body of the low-latency stream has no AWDL head (lowLatencyBody)
    out.withSubframeHeader = split && !startsWithAwdlSnap(f+offset,body) && !envelope(f+offset,body,inner) &&
        !lowLatencyBody(f+offset,body,stream);
    if (out.withSubframeHeader) {
        if (body < 14) return DecodeError::Bounds;
        da = f+offset;
        const unsigned length = (unsigned(da[12])<<8) | da[13];
        if (length > body-14 || body-14-length > 3) return DecodeError::Bounds;
        if (!(da[0]&1) && memcmp(da,vif,6)) return DecodeError::Destination;
        if (memcmp(da+6,f+10,6)) return DecodeError::Source;
        offset += 14;
        body = length;
    }
    // The envelope of a split body, with or without a subframe header before it.
    if (split && envelope(f+offset,body,inner)) {
        offset += sizeof(snap);
        body = inner;
        out.enveloped = true;
    }
    unsigned payload;
    if (!decodeBody(f+offset,body,payload) && !lowLatencyBody(f+offset,body,payload)) return DecodeError::Body;
    memcpy(out.ethernet,da,6);
    memcpy(out.ethernet+6,f+10,6);
    memcpy(out.ethernet+12,f+offset+payload-2,2);
    out.offset = offset+payload;
    out.length = body-payload;
    out.seq = (f[22]>>4) | (unsigned(f[23])<<4);
    out.tid = f[24]&15;
    out.retry = f[1]&8;
    return DecodeError::None;
}

// Plain Data has no QoS control. Accept only integral mDNS datagrams and normalize the
// alternate group after verification.
inline bool plainMdns(const uint8_t *ip, Msdu &m) {
    using namespace awdl_mdns;
    Udp6 u{};
    if (be16(m.ethernet+12)!=0x86dd || udp6(ip,m.length,Port,Port,u)!=Qu::Modified ||
        m.length!=40+u.udpLength || !toMdnsGroup(ip) || !be16(ip+46) ||
        udp6Sum(ip,u.udpLength)!=0xffff) return false;
    m.ethernet[2] &= 0x7f;
    return groupKind(m.ethernet)==GroupKind::MdnsV6;
}
inline DecodeError decodeGroup(const uint8_t *f, unsigned n, bool pad, const uint8_t *vif, Msdu &out) {
    if (n < 26) return DecodeError::Bounds;
    if (!groupData(f[0]) || (f[1]&0x47) || (f[22]&15)) return DecodeError::Body;
    const bool plain=f[0]==0x08;
    if (!plain && (f[24]&0x80)) return DecodeError::Body;
    if (!(f[4]&1)) return DecodeError::Destination;
    if ((f[10]&1) || !memcmp(f+10,vif,6)) return DecodeError::Source;
    const unsigned offset = bodyPosition(f, pad);
    if (offset > n) return DecodeError::Bounds;
    unsigned payload;
    if (!decodeBody(f+offset,n-offset,payload)) return DecodeError::Body;
    memcpy(out.ethernet,f+4,6);
    memcpy(out.ethernet+6,f+10,6);
    memcpy(out.ethernet+12,f+offset+payload-2,2);
    out.offset = offset+payload;
    out.length = n-offset-payload;
    out.seq = (f[22]>>4) | (unsigned(f[23])<<4);
    if (plain && !plainMdns(f+out.offset,out)) return DecodeError::Body;
    out.tid = plain ? 16 : f[24]&15; // Plain retry space is disjoint from all QoS TIDs.
    out.retry = f[1]&8;
    out.alignment = 0;
    out.withSubframeHeader = out.enveloped = false;
    return DecodeError::None;
}
inline bool decode(const uint8_t *f, unsigned n, bool pad, const uint8_t *vif, Msdu &out, bool allowGroup = false) {
    return decodeFrame(f,n,pad,vif,out,allowGroup,false) == DecodeError::None;
}

// Apple's "recently heard peer" RX model.
// A transmitter is a data peer while a valid PSF/MIF, a decoded data frame or a live
// BA station from it is younger than recentNs. Its token is keyed by transmitter and
// VIF generation only. The announced tree is kept for diagnostics and never gates RX.
struct PeerTable {
    // Only per-token comparisons and counts survive the incoming ARPA TLV.
    uint64_t hostRotations[33]{}; // Master observations, followed by the 32 peer slots.
    static constexpr unsigned capacity = 32;
    struct Peer {
        uint8_t ta[6], tree[6]; // tree: last announced tree, diagnostic only.
        uint64_t seen, generation, token, lastDataNs;
        uint64_t stationNs = 0; // Last STA_CONFIG install for this token.
        uint64_t hostHash = 0, hostToken = 0;
        // Transfer evidence can precede station installation.
        uint64_t deliveredNs = 0, ackedNs = 0, lastQueueNs = 0;
        unsigned queued = 0;
        // Private link-local identity from an accepted IPv6 handoff on this arm.
        uint8_t linkLocal[16]{};
        uint64_t identityArm = 0, identityNs = 0, heardNs = 0;
        // Keep the admitted transmitter token while queued or recently successful on air.
        bool transferActive(uint64_t now) const {
            const auto stamp = deliveredNs > ackedNs ? deliveredNs : ackedNs;
            return queued || (stamp && now >= stamp && now-stamp < 10000000000ULL);
        }
        bool departed = false, stationOwned = false; // Preserve this RX identity until firmware retirement.
        // Newest RX evidence for this transmitter: PSF/MIF, data, or a live BA station.
        uint64_t lastEvidence() const {
            uint64_t newest = seen > lastDataNs ? seen : lastDataNs;
            if (stationOwned && !departed) {
                if (heardNs > newest) newest = heardNs;
                if (stationNs > newest) newest = stationNs;
            }
            return newest;
        }
    } peers[capacity]{};
    uint64_t serial = 0;
    // Short activity horizon for TX and BA bookkeeping. RX acceptance uses recentNs.
    static constexpr uint64_t activeNs = 2000000000ULL;
    // RX acceptance horizon, within the 3-10 s range of the independent review.
    static constexpr uint64_t recentNs = 10000000000ULL;
    // Evictions when a new transmitter needs a slot: an idle entry, or the least recently heard.
    enum Eviction { IdleEviction, LruEviction, TableFull, EvictionCount };
    uint64_t evictions[EvictionCount]{};
    static bool fresh(uint64_t stamp, uint64_t now) {
        return stamp && (now < stamp || now-stamp < recentNs);
    }
    // Bind actual received MSDUs to their existing 802.11 transmitter token.
    void received(uint64_t token, uint64_t now) {
        auto &peer = peers[token % (sizeof(peers)/sizeof(peers[0]))];
        if (token && peer.token == token) peer.lastDataNs = now;
    }
    // Find an already observed transmitter for queue or completion accounting only.
    Peer *observed(const uint8_t *address,uint64_t generation) {
        for (auto &peer : peers)
            if (peer.token && peer.generation == generation && !memcmp(peer.ta,address,6)) return &peer;
        return nullptr;
    }
    // Link-local IPv6 sources identify one endpoint on the AWDL link across transmitter changes.
    void noteIdentity(Peer &peer, const uint8_t *ipv6, uint64_t arm, uint64_t now) {
        if (ipv6[0] >> 4 != 6 || ipv6[8] != 0xfe || (ipv6[9]&0xc0) != 0x80) return;
        memcpy(peer.linkLocal,ipv6+8,sizeof(peer.linkLocal));
        peer.identityArm = arm;
        peer.identityNs = now;
    }
    // A newer sender must share a witnessed endpoint and tree. A common root alone is ambiguous.
    bool replacedAlias(const Peer &target, uint64_t arm) const {
        if (!target.identityNs || target.identityArm != arm) return false;
        for (const auto &other : peers)
            if (other.generation == target.generation && other.identityArm == arm &&
                other.identityNs > target.identityNs && !memcmp(other.tree,target.tree,sizeof(target.tree)) &&
                !memcmp(other.linkLocal,target.linkLocal,sizeof(target.linkLocal))) return true;
        return false;
    }
    void observeHost(Peer &peer,const uint8_t *arpa,unsigned length,bool master) {
        if (length < 5 || !arpa[1] || arpa[1] > 63 || length != 4u+arpa[1]) return;
        // The flags and compressed-domain suffix are independent of the host label.
        uint64_t hash = 14695981039346656037ULL;
        for (unsigned i=0; i<arpa[1]; ++i) hash = (hash^arpa[2+i])*1099511628211ULL;
        if (peer.hostToken == peer.token && hash != peer.hostHash) {
            ++hostRotations[1+(&peer-peers)];
            if (master) ++hostRotations[0];
        }
        peer.hostHash = hash;
        peer.hostToken = peer.token;
    }
    void ownStation(uint64_t token, bool owned, uint64_t now = 0) {
        auto &peer = peers[token%32];
        if (token && peer.token == token) {
            if (!owned && peer.departed) peer = {};
            else {
                peer.stationOwned = owned;
                if (owned && now) peer.stationNs = now;
            }
        }
    }
    void departed(const uint8_t *ta, uint64_t generation) {
        for (auto &peer : peers)
            if (peer.stationOwned && peer.generation == generation && !memcmp(ta,peer.ta,6))
                peer.departed = true;
    }
    // Choose the entry for a newly heard transmitter: its existing entry, a free one, an
    // idle one, or the least recently heard entry that owns no station and no transfer.
    Peer *slotFor(const uint8_t *ta, uint64_t now) {
        Peer *empty = nullptr, *oldest = nullptr;
        for (auto &p : peers) {
            if (p.token && !memcmp(p.ta,ta,6)) return &p;
            if (!p.token) { if (!empty) empty = &p; continue; }
            if (p.stationOwned || p.transferActive(now)) continue;
            if (!oldest || p.lastEvidence() < oldest->lastEvidence()) oldest = &p;
        }
        if (empty) return empty;
        if (!oldest) { ++evictions[TableFull]; return nullptr; }
        ++evictions[fresh(oldest->lastEvidence(),now) ? LruEviction : IdleEviction];
        *oldest = {};
        return oldest;
    }
    // Record a valid PSF/MIF. `tree` may be null when the frame carries no decodable election.
    void observe(const uint8_t *ta, const uint8_t *tree, uint64_t generation, uint64_t now) {
        Peer *slot = slotFor(ta,now);
        if (!slot) return;
        const bool samePeer = slot->token && !memcmp(slot->ta,ta,6) && slot->generation == generation;
        if (!samePeer) {
            // A new transmitter or a new VIF generation starts a new identity.
            *slot = {};
            slot->token = (++serial<<5) | unsigned(slot-peers);
        }
        if (tree && memcmp(slot->tree,tree,6)) {
            slot->identityNs = 0; // An IPv6 alias witness belongs to one announced tree.
            memcpy(slot->tree,tree,6);
        }
        memcpy(slot->ta,ta,6);
        slot->seen = now;
        slot->generation = generation;
    }
    // The token of a recently heard transmitter in this generation, or 0.
    uint64_t known(const uint8_t *ta, uint64_t generation, uint64_t now) const {
        for (auto &p : peers)
            if (p.token && p.generation == generation && !p.departed && !memcmp(ta,p.ta,6))
                return fresh(p.lastEvidence(),now) ? p.token : 0;
        return 0;
    }
    unsigned size() const {
        unsigned n = 0;
        for (auto &p : peers) n += p.token != 0;
        return n;
    }
};

template<class Packet> struct Queue {
    struct Entry {
        Packet packet{};
        uint64_t session, peer, aggregate = 0;
        unsigned index = 0;
        bool baSubframe = false;
        bool tail = false; // Taken on the air in the bounded tail of its session.
        uint16_t groupSeq = 0;
        uint64_t streamEvent=0;
        bool groupQos = false;
        GroupKind destination = GroupKind::None;
        uint8_t groupBin = 15;
        bool groupAnswer = false;
        bool group = false; // A frame to a group, taken by acceptGroup().
        bool made = false;  // An answer the driver built, taken by acceptMade().
        uint64_t at = 0; // When the frame was taken.
        nan_path::Receipt receipt{};
        unsigned cacheIndex = 256;
        uint64_t cacheStamp = 0;
    };
    // From taking a frame to its hand-over to the interface, for
    // frames under 200 octets (acknowledgements) and for the others: under 0.25, 0.5, 1, 2,
    // 4, 8, 16 ms, and more; the longest of each; small frames, and those of them handed
    // over while our data queue held packets.
    uint64_t handoffUs[2][8]{}, handoffMaxUs[2]{}, smallHanded = 0, smallWhileQueued = 0;
    void handoff(unsigned octets, uint64_t us, bool dataWaiting) {
        const unsigned kind = octets < 200 ? 0 : 1;
        unsigned bin = 0;
        for (uint64_t edge = 250; bin < 7 && us >= edge; edge *= 2) ++bin;
        ++handoffUs[kind][bin];
        if (us > handoffMaxUs[kind]) handoffMaxUs[kind] = us;
        if (!kind) { ++smallHanded; if (dataWaiting) ++smallWhileQueued; }
    }
    // The sequence history, split groups and multicast cap are independent of this capacity.
    static constexpr unsigned capacity = 256;
    nan_duplicates::Cache recent{};
    void remember(const nan_duplicates::Cache::Key &key, const uint8_t *body, unsigned size) {
        recent.admit(key,body,size);
        auto &item = entries[(head+depth-1)%capacity];
        item.cacheIndex = key.index();
        item.cacheStamp = key.now;
    }
    Entry entries[capacity]{};
    void admitted(nan_path::Receipt receipt) {
        receipt.note(nan_path::Admitted);
        auto &item=entries[(head+depth-1)%capacity];
        item.receipt = receipt;
        groupRx.stream.radio(item.streamEvent,receipt.gp2,receipt.channel,receipt.mask,receipt.windowPhase);
    }
    // A released private BA MPDU has passed the agreement's duplicate window.
    // One sliding 802.11 sequence space per admitted transmitter and TID.
    // Age from the last admitted packet, independently for each TID.
    struct Sequence {
        uint64_t mask, lastAcceptedNs;
        unsigned newest;
        uint64_t space; // Changes when the peer/TID sequence history restarts.
        // An unseen retry can arrive behind the bitmap. Remember exact recent
        // admissions there too, without moving the forward sequence frontier.
        uint16_t recent[64];
        unsigned recentCount, nextRecent;
        bool duplicate(unsigned seq) const {
            const unsigned age = (newest-seq)&4095;
            if (age < 64) return mask & (uint64_t(1)<<age);
            if (age >= 2048) return false;
            for (unsigned i=0; i<recentCount; ++i) if (recent[i] == seq) return true;
            return false;
        }
        void remember(unsigned seq) {
            recent[nextRecent] = seq;
            nextRecent = (nextRecent+1)%64;
            if (recentCount < 64) ++recentCount;
            const unsigned forward = (seq-newest)&4095;
            if (!mask || (forward && forward < 2048)) {
                mask = forward < 64 ? (mask<<forward)|1 : 1;
                newest = seq;
            } else {
                const unsigned age = (newest-seq)&4095;
                if (age < 64) mask |= uint64_t(1)<<age;
            }
        }
    };
    // Keep the sliding duplicate run and the clock incarnation with the peer token.
    struct History {
        uint64_t token, clockStart, duplicates[33];
        unsigned nextDuplicate;
        bool storm;
        Sequence tid[16];
        void endRun() {
            if (!duplicates[0]) return;
            memset(duplicates,0,sizeof(duplicates));
            nextDuplicate = 0;
            storm = false;
        }
    } history[32]{};
    uint64_t duplicateStorms = 0, duplicateResets = 0;
    History &peerHistory(uint64_t token) {
        auto &h = history[token%32];
        if (h.token != token) { memset(&h,0,sizeof(h)); h.token = token; }
        return h;
    }
    void observeClock(uint64_t token,uint64_t start) {
        auto &h = peerHistory(token);
        if (start <= h.clockStart) return;
        for (auto &seq : h.tid)
            if (seq.space && seq.lastAcceptedNs < start) seq = {};
        h.endRun();
        h.clockStart = start;
    }
    void resetTid(uint64_t token,unsigned tid) {
        auto &h = peerHistory(token);
        h.tid[tid] = {};
        h.endRun();
    }
    void noteDuplicate(uint64_t token,unsigned tid,uint64_t now) {
        auto &h = peerHistory(token);
        const auto previous = h.duplicates[(h.nextDuplicate+32)%33];
        if (now < previous || now-previous > 2000000000ULL) h.endRun();
        h.duplicates[h.nextDuplicate] = now;
        h.nextDuplicate = (h.nextDuplicate+1)%33;
        const auto first = h.duplicates[h.nextDuplicate];
        if (!h.storm && first && now >= first && now-first <= 2000000000ULL) {
            ++duplicateStorms;
            h.tid[tid] = {};
            ++duplicateResets;
            h.storm = true;
        }
    }
    // A record can outlive the last split descriptor until ifnet consumes
    // its packets. A failed handoff leaves that index available to a retry.
    struct Aggregate {
        uint64_t id, space, touched, indices[2];
        unsigned tid, sn, pending, delivered, expected, highest;
        bool contains(unsigned i) const { return indices[i/64] & (uint64_t(1)<<(i%64)); }
    } groups[64]{};
    uint64_t serial = 0;
    static constexpr uint64_t freshness = 1000000000ULL;
    Aggregate *group(uint64_t space, unsigned sn, uint64_t now) {
        Aggregate *vacant = nullptr;
        for (auto &g : groups) {
            const bool stale = !g.id || now-g.touched >= freshness;
            if (!stale && space && g.space == space && g.sn == sn) return &g;
            if (stale && !g.pending && !vacant) vacant = &g;
        }
        return vacant;
    }
    void finish(const Entry &item, bool deliveredToStack) {
        groupRx.stream.finish(item.streamEvent,deliveredToStack);
        item.receipt.note(deliveredToStack ? nan_path::Handed : nan_path::HandoffDrop);
        if (!deliveredToStack) recent.failed(item.cacheIndex,item.cacheStamp);
        if (item.made) { ++(deliveredToStack ? madeHanded : madeRefused); return; }
        if (item.group && deliveredToStack) {
            ++groupRx.handedType[item.groupQos];
            groupRx.delivered[groupRx.deliveries++%16] = {item.at/1000,item.groupSeq};
            // V4 is the only admitted A1 class starting with 01.
            if (item.destination == GroupKind::MdnsV6) ++groupRx.handedMdns;
            else if (item.destination == GroupKind::V4) ++groupRx.handed01;
            else ++groupRx.handedOther;
        }
        if (item.group && deliveredToStack) {
            auto &row = groupRx.slots.log.rows[item.groupBin];
            ++row.handed;
            row.answers += item.groupAnswer;
        }
        if (item.baSubframe && deliveredToStack) ++baDelivered;
        if (!item.aggregate) return;
        auto &g = groups[item.aggregate%64];
        if (g.id != item.aggregate) return;
        --g.pending;
        if (!deliveredToStack) {
            g.indices[item.index/64] &= ~(uint64_t(1)<<(item.index%64));
            return;
        }
        if (++g.delivered != g.expected) return;
        auto &h = history[item.peer%32];
        auto &seq = h.tid[g.tid];
        if (h.token == item.peer && seq.space == g.space) seq.remember(g.sn);
        ++aggregates;
        g = {};
    }
    unsigned head = 0, depth = 0;
    uint64_t delivered = 0, bytes = 0, duplicate = 0, unknown = 0, outside = 0, malformed = 0, drops = 0;
    // Frames taken, and frames handed on, without a session on the NAN link.
    uint64_t linkTaken = 0, linkHanded = 0;
    // A decoded group frame of a known peer goes into the queue.
    GroupRx groupRx;
    awdl_mdns::Counts mdns; // Our questions asked for unicast, and the answers that came so.
    awdl_mdns::Traffic mdnsTraffic; // Questions and answers by direction.
    template<class Make>
    bool acceptGroup(uint64_t session, uint64_t peer, const Msdu &m, const uint8_t *payload, GroupKind kind, uint64_t now, Make make, unsigned bin = 15) {
        if (depth >= GroupRx::queueMost) { ++groupRx.full; return false; }
        Packet packet = make(m,payload,m.length);
        if (!packet) { ++groupRx.memory; return false; }
        Entry item{packet,session,peer};
        item.group = true;
        if (kind==GroupKind::MdnsV6 && awdl_mdns::be16(m.ethernet+12)==0x86dd) mdnsTraffic.heard(payload,m.length,true);
        if (kind==GroupKind::MdnsV6 && awdl_mdns::be16(m.ethernet+12)==0x86dd)
            item.streamEvent=groupRx.stream.note(true,m.ethernet+6,payload,m.length,m.seq,m.tid,now/1000);
        groupRx.lastGroupEvent=item.streamEvent;
        item.groupBin = bin<16 ? bin : 15;
        item.groupAnswer = kind==GroupKind::MdnsV6 && awdl_mdns::be16(m.ethernet+12)==0x86dd &&
            nan_group::answer(payload,m.length);
        item.groupSeq = uint16_t(m.seq);
        item.groupQos = m.tid<16;
        item.destination = kind;
        item.at = now;
        entries[(head+depth++)%capacity] = item;
        ++groupRx.taken;
        ++groupRx.kinds[unsigned(kind)];
        return true;
    }
    /* An answer the driver built from a peer's action frame (NanAnnounce.hpp)
     * goes to the host by the queue of the group frames, so that it is handed up in the same
     * place and under the same checks. It is no frame from the air: it is kept out of every
     * count of group frames and counted here. */
    uint64_t madeHanded = 0, madeRefused = 0;
    template<class Make>
    bool acceptMade(uint64_t session, uint64_t peer, const uint8_t *frame, unsigned size, uint64_t now, Make make) {
        if (size <= 14 || depth >= GroupRx::queueMost) return false;
        Msdu m{};
        memcpy(m.ethernet,frame,14);
        m.length = size-14;
        Packet packet = make(m,frame+14,m.length);
        if (!packet) return false;
        Entry item{packet,session,peer};
        item.group = item.made = true;
        item.destination = GroupKind::MdnsV6;
        item.at = now;
        entries[(head+depth++)%capacity] = item;
        return true;
    }
    uint64_t unsound[unsigned(HandUp::Count)]{}; // Packets not handed to the stack, by HandUp.
    // The session value of a frame taken on the link while no session has been asked.
    static constexpr uint64_t linkSession = 1;
    uint64_t types[3]{}, seqRestarts = 0, seqExpired = 0;
    // Every frame refused for being outside a session is counted twice over, at the place
    // that refused it: by where it was on the air relative to the sessions, and by the
    // receive state at that moment. The two answers are independent. The block-ack ingress
    // refuses on arrival; the queue refuses a frame that the reorder window released or
    // that came without one. Both places together are every such refusal.
    enum OutsideSite { OutsideAtIngress, OutsideAtQueue, OutsideSites };
    enum OutsideState { OutsideOpen, OutsideClosing, OutsideLatch, OutsidePaused, OutsideUnhealthy,
                        OutsideNoSession, OutsideNoRequest, OutsideStates };
    static constexpr unsigned outsideLateBins = 11;
    uint64_t outsideLate[OutsideSites][outsideLateBins]{}, outsideState[OutsideSites][OutsideStates]{};
    // The first that applies, in the order of the enumeration after Open; Open when none does.
    static constexpr unsigned outsideStateOf(bool closing, bool latch, bool paused, bool healthy, bool session, bool request) {
        return closing ? OutsideClosing : latch ? OutsideLatch : paused ? OutsidePaused :
               !healthy ? OutsideUnhealthy : !session ? OutsideNoSession : !request ? OutsideNoRequest : OutsideOpen;
    }
    static_assert(outsideStateOf(false,false,false,true,true,true) == OutsideOpen &&
                  outsideStateOf(true,true,true,false,false,false) == OutsideClosing &&
                  outsideStateOf(false,true,true,false,false,false) == OutsideLatch &&
                  outsideStateOf(false,false,true,false,false,false) == OutsidePaused &&
                  outsideStateOf(false,false,false,false,false,false) == OutsideUnhealthy &&
                  outsideStateOf(false,false,false,true,false,false) == OutsideNoSession &&
                  outsideStateOf(false,false,false,true,true,false) == OutsideNoRequest,"first that applies");
    void outsideAt(unsigned site, unsigned late, unsigned state) {
        ++outsideLate[site][late < outsideLateBins ? late : outsideLateBins-1];
        ++outsideState[site][state];
    }
    uint64_t subframes = 0, aggregates = 0, subDuplicates = 0, subRejects[4]{};
    uint64_t subLayouts[2]{}; // Stripped, with subframe header.
    uint64_t subEnveloped = 0; // Of those, bodies inside one more envelope.
    RxCensus census;
    uint64_t reasons[unsigned(RxDrop::Count)]{}, baDelivered = 0;
    // Tail frames at the handoff: inside a live session, within the tail's bounds, dropped.
    uint64_t tailHandoff[3]{};
    // Frames of an ended session that were not taken in its tail: handed on within its bounds, dropped.
    uint64_t lateHandoff[2]{};
    // At the hand-over, by HandoffOwner: a peer's answer to us alone that went up as sent to
    // the group, and frames refused for a destination that is not ours.
    uint64_t answersHandedAsGroup = 0, handoffForeign = 0;
    // Preserve the malformed-frame semantics independently of the complete rejection histogram.
    bool reject(RxDrop cause, bool invalid = false) {
        ++reasons[unsigned(cause)];
        if (invalid) ++malformed;
        return false;
    }
    EtherTypes deliveredTypes;
    template<class Known, class Make>
    bool accept(bool live, uint64_t session, const uint8_t *vif, const uint8_t *f, unsigned n,
                bool pad, uint64_t now, Known known, Make make, Subframe sub = {}, bool reordered = false,
                bool tail = false) {
        if (!live) return reject(RxDrop::Inactive);
        if (!session) { ++outside; return reject(RxDrop::Outside); }
        if (n >= 2 && (f[1] & 0x40)) return reject(RxDrop::Protected, true);
        if (n >= 2 && fragmented(f, n)) return reject(RxDrop::Fragment, true);
        Msdu m{};
        const auto error = decodeFrame(f,n,pad,vif,m,false,sub.split);
        if (error != DecodeError::None || (sub.split && sub.index >= 128)) {
            // Other was recorded at VIF ingress. Record later decode errors for the remaining classes.
            if (error != DecodeError::None && qosClass(f, n, pad, sub.descriptorAmsdu) != QosClass::Other)
                census.refused.record(rxShape(f, n, pad, sub.descriptorAmsdu, sub.phy));
            if (sub.split) ++subRejects[unsigned(error == DecodeError::None ? DecodeError::Bounds : error)];
            const auto cause = error == DecodeError::None ? RxDrop::SubIndex :
                RxDrop(unsigned(RxDrop::Bounds)+unsigned(error));
            return reject(cause,!sub.split || (error != DecodeError::Destination && error != DecodeError::Source));
        }
        const uint64_t peer = known(f+10);
        if (!peer) { ++unknown; return reject(RxDrop::Unknown); }
        auto &h = peerHistory(peer);
        auto &seq = h.tid[m.tid];
        const bool expired = seq.space && now-seq.lastAcceptedNs >= freshness;
        Aggregate *part = nullptr;
        bool continuing = false;
        if (sub.split && !reordered) {
            part = group(expired ? 0 : seq.space,m.seq,now);
            continuing = part && part->id && !expired && part->space == seq.space &&
                part->sn == m.seq && now-part->touched < freshness;
        }
        if (!expired && ((!reordered && m.retry && seq.duplicate(m.seq)) ||
                         (continuing && part->contains(sub.index)))) {
            if (sub.split) ++subDuplicates;
            else ++duplicate;
            noteDuplicate(peer,m.tid,now);
            return reject(RxDrop::Duplicate);
        }
        if (sub.split && !reordered && !part) { ++drops; return reject(RxDrop::GroupFull); }
        if (continuing && ((part->expected && sub.index >= part->expected) ||
                           (sub.last && (part->highest > sub.index ||
                                         (part->expected && part->expected != sub.index+1))))) {
            ++subRejects[unsigned(DecodeError::Bounds)];
            return reject(RxDrop::SubBounds,true);
        }
        if (depth == capacity) { ++drops; return reject(RxDrop::QueueFull); }
        Packet packet = make(m,f+m.offset,m.length);
        if (!packet) { ++drops; return reject(RxDrop::PacketMemory); }
        // A multicast DNS answer a peer sent to us alone. Counted, nothing else.
        if (m.ethernet[12] == 0x86 && m.ethernet[13] == 0xdd) mdns.rx(f+m.offset,m.length);
        if (m.ethernet[12] == 0x86 && m.ethernet[13] == 0xdd) mdnsTraffic.heard(f+m.offset,m.length,false);
        if (!reordered) h.endRun();
        const unsigned advance = (m.seq-seq.newest)&4095;
        if (expired || (!reordered && !continuing && seq.mask && !m.retry && (!advance || advance >= 2048))) {
            if (expired) ++seqExpired;
            else ++seqRestarts;
            seq = {};
        }
        if (!seq.space) seq.space = ++serial;
        Entry item{packet,session,peer};
        item.tail = tail;
        if (awdl_mdns::be16(m.ethernet+12)==0x86dd)
            item.streamEvent=groupRx.stream.note(false,f+10,f+m.offset,m.length,m.seq,m.tid,now/1000);
        if (sub.split && reordered) {
            // Firmware BA release already performed sequence and subframe duplicate checks.
            item.baSubframe = true;
            ++subframes;
            ++subLayouts[m.withSubframeHeader];
            if (m.enveloped) ++subEnveloped;
            seq.remember(m.seq);
        } else if (sub.split) {
            if (!continuing) {
                *part = {};
                part->id = (++serial<<6) | unsigned(part-groups);
                part->space = seq.space;
                part->sn = m.seq;
                part->tid = m.tid;
            }
            part->touched = now;
            part->indices[sub.index/64] |= uint64_t(1)<<(sub.index%64);
            if (sub.index > part->highest) part->highest = sub.index;
            if (sub.last) part->expected = sub.index+1;
            ++part->pending;
            ++subframes;
            ++subLayouts[m.withSubframeHeader];
            if (m.enveloped) ++subEnveloped;
            item.aggregate = part->id;
            item.index = sub.index;
        } else seq.remember(m.seq);
        if (!m.withSubframeHeader && (!(f[24] & 0x80) || m.alignment)) {
            const auto shape = rxShape(f, n, pad, sub.descriptorAmsdu, sub.phy);
            census.accepted.record(shape);
            const int shift = m.alignment;
            // Count one admission at its signed shift, including the RFC 1042 envelope.
            switch (shift) {
                case 2:  ++census.realigned[0]; break;
                case -2: ++census.realigned[1]; break;
                case 4:  ++census.realigned[2]; break;
                case -4: ++census.realigned[3]; break;
                case 8:  ++census.realigned[4]; break;
            }
        }
        seq.lastAcceptedNs = now;
        item.at = now;
        entries[(head+depth++)%capacity] = item;
        if (depth>recent.log.peak) recent.log.peak = depth;
        return true;
    }
    Entry pop() {
        if (!depth) return {};
        auto item = entries[head];
        entries[head] = {};
        head = (head+1)%capacity;
        --depth;
        return item;
    }
};
}
