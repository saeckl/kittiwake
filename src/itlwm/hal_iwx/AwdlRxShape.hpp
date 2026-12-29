// SPDX-License-Identifier: GPL-2.0
// Describe received 802.11 data frames and find the AWDL LLC/SNAP header in them.
// Holds the check of an AWDL data body, snapPosition(), which finds the header where
// padding or an HT control field has shifted it, the envelope of a packet inside an
// A-MSDU, the class of a QoS body, and Shape with its tables: a census of the shapes of
// data frames that were accepted or refused. Included by AwdlDataInput.hpp and AwdlMif.hpp.
#pragma once
#include <stdint.h>
#include <string.h>

namespace awdl_data {
// Identify the firmware-stripped split layout by its full LLC/SNAP prefix.
constexpr uint8_t snap[8] = {0xaa,0xaa,3,0,0x17,0xf2,8,0};
inline bool startsWithAwdlSnap(const uint8_t *body, unsigned size) {
    return size >= sizeof(snap) && !memcmp(body,snap,sizeof(snap));
}

// Validate either short or extended AWDL data headers in both directions.
inline bool decodeBody(const uint8_t *f, unsigned n, unsigned &payload) {
    if (n < 16 || !startsWithAwdlSnap(f,n) || f[8] != 3 || f[9] != 4) return false;
    unsigned offset = 12; // SNAP, data head and the little-endian AWDL sequence.
    if (f[offset] == 3) {
        // Long format opens and closes with type 3. Every short TLV has a u8 length.
        bool first = true;
        for (;;) {
            if (n-offset < 2 || f[offset+1] > n-offset-2) return false;
            const bool end = !first && f[offset] == 3;
            offset += 2+f[offset+1];
            if (end) break;
            first = false;
        }
    } else {
        if (f[offset] || f[offset+1]) return false;
        offset += 2;
    }
    if (n-offset <= 2 || ((unsigned(f[offset])<<8)|f[offset+1]) < 1536) return false;
    payload = offset+2;
    return true;
}

// Four-address data puts address four before QoS control (IEEE 802.11).
inline unsigned qosPosition(const uint8_t *frame) {
    return (frame[1] & 3) == 3 ? 30 : 24;
}

// Locate LLC after the MAC header, optional HT control and descriptor padding.
inline unsigned bodyPosition(const uint8_t *frame, bool pad) {
    const bool qos = frame[0] & 0x80;
    return qosPosition(frame) + (qos ? 2 : 0) + (qos && (frame[1] & 0x80) ? 4 : 0) + (pad ? 2 : 0);
}

// Search only complete signatures at candidate start offsets 24 through 48; zero means absent.
template<unsigned Width>
inline unsigned probe(const uint8_t *frame, unsigned size, const uint8_t (&prefix)[Width]) {
    for (unsigned offset = 24; offset <= 48 && offset + Width <= size; ++offset)
        if (!memcmp(frame + offset, prefix, Width)) return offset;
    return 0;
}

// Fragment number and More Fragments independently rule out a complete MSDU.
inline bool fragmented(const uint8_t *frame, unsigned size) {
    return (frame[1] & 4) || (size > 22 && (frame[22] & 15));
}

constexpr uint8_t rfcPrefix[] = {0xaa,0xaa,3,0,0,0};

// Match a complete eight-byte RFC 1042 LLC/SNAP envelope at the MAC body boundary.
inline bool hasRfcHeader(const uint8_t *body, unsigned size) {
    return size >= sizeof(snap) && !memcmp(body, rfcPrefix, sizeof(rfcPrefix));
}

/* A packet of the low-latency stream (Sidecar's picture). It carries no AWDL
 * data head: after RFC 1042 with the type of IPv6 comes the packet itself, from a unique
 * local address (fc00::/7), which the two sides make up for the stream, to a single
 * address, as on a Mac with Apple's own hardware. `typed` begins at the
 * type field, so the same rule reads what the stack hands us and what a peer sent. */
inline bool lowLatencyPacket(const uint8_t *typed, unsigned size) {
    if (size < 2+40 || typed[0] != 0x86 || typed[1] != 0xdd) return false;
    const uint8_t *ip = typed+2;
    return ip[0]>>4 == 6 && (ip[8]&0xfe) == 0xfc && ip[24] != 0xff;
}
// The body of such a frame on the air. `payload` is where the packet begins, as decodeBody() gives it.
inline bool lowLatencyBody(const uint8_t *body, unsigned size, unsigned &payload) {
    if (size < sizeof(rfcPrefix)+2+40 || memcmp(body, rfcPrefix, sizeof(rfcPrefix)) ||
        !lowLatencyPacket(body+sizeof(rfcPrefix), size-unsigned(sizeof(rfcPrefix)))) return false;
    payload = sizeof(rfcPrefix)+2;
    return true;
}

// A shift explains only a PAD/HTC disagreement. Retain all outer-header and AWDL body checks.
inline unsigned snapPosition(const uint8_t *frame, unsigned size, unsigned expected, bool split = false) {
    if (expected <= size && startsWithAwdlSnap(frame + expected, size - expected)) return expected;
    if (size < 26 || frame[0] != 0x88 || (frame[1] & 0x43) || fragmented(frame, size)) return 0;
    // A split MSDU with a subframe envelope must go through DA/SA validation.
    if (split && expected + 14 <= size) {
        const unsigned declared = (unsigned(frame[expected+12]) << 8) | frame[expected+13];
        const unsigned available = size - expected - 14;
        if (declared <= available && available-declared <= 3) return 0;
    }
    const unsigned found = probe(frame, size, snap);
    const unsigned shift = found > expected ? found - expected : expected - found;
    unsigned payload;
    // The QoS control itself cannot be part of an LLC header.
    if (found >= 26 && (shift == 2 || shift == 4) && decodeBody(frame + found, size - found, payload))
        return found;
    // Skip exactly one complete outer header, only on an ordinary QoS MPDU.
    if (split || expected > size || !hasRfcHeader(frame + expected, size - expected)) return 0;
    const unsigned inner = expected + sizeof(snap);
    return decodeBody(frame + inner, size - inner, payload) ? inner : 0;
}

// A packet of an A-MSDU may carry its AWDL body inside one more
// envelope: the six octets of rfcPrefix, a length of two octets, then the AWDL LLC/SNAP. The
// phone sends its full packets so. True when such an envelope stands at body: its length
// covers what follows but for a padding of three octets at most. `inner` is that length.
inline bool envelope(const uint8_t *body, unsigned size, unsigned &inner) {
    if (size < 2*sizeof(snap) || !hasRfcHeader(body, size) || !startsWithAwdlSnap(body + sizeof(snap), size - sizeof(snap)))
        return false;
    inner = (unsigned(body[6]) << 8) | body[7];
    return inner >= sizeof(snap) && inner <= size - sizeof(snap) && size - sizeof(snap) - inner <= 3;
}

enum class QosClass { Other, Snap, Aggregate };

// Classify the same bounded QoS body for the raw RX census and the delivery path.
inline QosClass qosClass(const uint8_t *frame, unsigned size, bool pad, bool descriptorAmsdu = false) {
    if (size < 26 || frame[0] != 0x88 || (frame[1] & 0x40) || fragmented(frame, size)) return QosClass::Other;
    const unsigned qos = qosPosition(frame);
    const bool aggregate = size >= qos + 2 && (frame[qos] & 0x80);
    const unsigned expected = bodyPosition(frame, pad);
    const unsigned offset = snapPosition(frame, size, expected, aggregate || descriptorAmsdu);
    if (aggregate && (!offset || offset == expected)) return QosClass::Aggregate;
    return offset ? QosClass::Snap : QosClass::Other;
}

enum class Phy : uint8_t { Unknown, Legacy, HT, VHT, HE, EHT };

// RX_MPDU v5+ rate_n_flags bits 10:8 give the modulation type (CCK and OFDM are legacy).
inline Phy rxPhy(unsigned format) {
    constexpr Phy formats[] = {Phy::Legacy, Phy::Legacy, Phy::HT, Phy::VHT, Phy::HE, Phy::EHT};
    return format < sizeof(formats)/sizeof(formats[0]) ? formats[format] : Phy::Unknown;
}

enum class Llc : uint8_t { Other, Awdl, Rfc1042, OtherSnap, Zero };

// Use only constant LLC classes. A short prefix cannot prove an all-zero LLC/SNAP.
inline Llc llcClass(const uint8_t *body, unsigned size) {
    constexpr uint8_t zero[sizeof(snap)]{};
    if (startsWithAwdlSnap(body, size)) return Llc::Awdl;
    if (size >= sizeof(rfcPrefix) && !memcmp(body, rfcPrefix, sizeof(rfcPrefix))) return Llc::Rfc1042;
    if (size >= 3 && !memcmp(body, rfcPrefix, 3)) return Llc::OtherSnap;
    if (size >= sizeof(zero) && !memcmp(body, zero, sizeof(zero))) return Llc::Zero;
    return Llc::Other;
}

struct Shape {
    uint8_t fc0, fc1, tid, amsdu, ack, htc, pad, descriptorAmsdu;
    Phy phy;
    uint8_t lengthBin, awdlOffset, rfcOffset;
    Llc llc;
    uint8_t reserved; // Explicit zero padding in the snapshot wire format.
    uint16_t rfcType; // Host-order EtherType, reusing two zero bytes in earlier rows.
};

// Inspect only bounded RX_MPDU bytes after the receiver address has been matched.
inline Shape rxShape(const uint8_t *frame, unsigned size, bool pad, bool aggregate, Phy phy) {
    const unsigned qos = qosPosition(frame);
    const uint8_t control = (frame[0] & 0x80) && size > qos ? frame[qos] : 0;
    const unsigned body = bodyPosition(frame, pad);
    Shape key{};
    key.fc0 = frame[0];
    key.fc1 = frame[1] & 0xc7;
    key.tid = control & 15;
    key.amsdu = control >> 7;
    key.ack = (control >> 5) & 3;
    key.htc = !!(frame[1] & 0x80);
    key.pad = pad;
    key.descriptorAmsdu = aggregate;
    key.phy = phy;
    key.lengthBin = size < 64 ? 0 : size < 256 ? 1 : size < 1024 ? 2 : size < 2048 ? 3 : 4;
    key.awdlOffset = probe(frame, size, snap);
    key.rfcOffset = probe(frame, size, rfcPrefix);
    key.llc = body <= size ? llcClass(frame + body, size - body) : Llc::Other;
    if (key.llc == Llc::Rfc1042 && size - body >= sizeof(snap))
        key.rfcType = (unsigned(frame[body+6]) << 8) | frame[body+7];
    return key;
}

template<unsigned Capacity> struct ShapeTable {
    struct Row { Shape key; uint64_t count; };
    static_assert(sizeof(Row) == 24, "RX shape wire row");
    Row rows[Capacity]{};
    uint64_t overflow = 0;

    // Retain the first distinct keys for the boot and continue counting hits after saturation.
    void record(const Shape &key) {
        for (auto &row : rows) {
            if (row.count && memcmp(&row.key, &key, sizeof(key))) continue;
            row.key = key;
            ++row.count;
            return;
        }
        ++overflow;
    }
};

// Null and QoS Null signal power state without an MSDU (IEEE 802.11).
inline bool nullData(uint8_t fc0) { return fc0 == 0x48 || fc0 == 0xc8; }

struct RxCensus {
    ShapeTable<32> refused;
    ShapeTable<16> accepted;
    uint64_t realigned[5]{}, nulls = 0;

    // At the VIF match, count every data-type Other exactly once, even outside an arm.
    void ingress(const uint8_t *frame, unsigned size, bool pad, bool aggregate, Phy phy, bool other) {
        if (nullData(frame[0])) ++nulls;
        else if (other && (frame[0] & 12) == 8)
            refused.record(rxShape(frame, size, pad, aggregate, phy));
    }
};
}
