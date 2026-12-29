// SPDX-License-Identifier: GPL-2.0
// Multicast DNS on the AWDL interface: ask for unicast answers, and tell them when they come.
// Holds queryUnicast(), which sets the unicast bit in the questions of a query of ours,
// answerToGroup(), which addresses a peer's unicast answer to the group in the copy that
// goes up to the host, read-only classifiers of such packets and the counters for all of
// it. Included by AwdlDataInput.hpp, NanGroup.hpp, NanResolve.hpp and NanStream.hpp.
// Written from RFC 6762 (5.4, 18), RFC 1035 (4.1) and RFC 8200/768.
#pragma once
#include <stdint.h>
#include <stddef.h>

/* The device gives us no group-addressed data of AWDL peers, so a multicast answer to our
 * question never reaches us. RFC 6762, 5.4: the top bit of the class
 * of a question asks for an answer by unicast. Unicast data of peers does reach us.
 *
 * Only a question of ours is changed: IPv6, no extension header, UDP from 5353 to 5353, to
 * ff02::fb, a DNS query with opcode 0 and at least one question, every question of the class
 * IN, the whole question section parsed inside the datagram, and a UDP checksum that is right
 * as the packet stands. Anything else is left as it is and counted by its reason. Answers,
 * the known answers after the questions and all other packets are never touched. */
namespace awdl_mdns {

enum class Qu : unsigned {
    NotV6,        // no IPv6 packet, or too short for one
    NotUdp,       // another next header (an extension header too)
    NotGroup,     // not to ff02::fb
    NotPorts,     // not from 5353 to 5353
    Length,       // the lengths of IPv6, UDP and the buffer do not agree, or no room for a DNS header
    Response,     // an answer
    Opcode,       // a query of another kind
    NoQuestion,
    Parse,        // a name or a question that does not end inside the datagram, or a label of an unknown kind
    TooMany,      // more questions than we keep places for
    Class,        // a question of a class that is not IN
    Checksum,     // the UDP checksum is absent or not right as the packet stands
    Already,      // every question asks for unicast already
    Modified,
    Count
};
enum : unsigned { QuestionsMost = 24, Port = 5353 };

inline unsigned be16(const uint8_t *p) { return unsigned(p[0])<<8 | p[1]; }

// The sum for the UDP checksum over the IPv6 pseudo-header and the datagram (its checksum field as it stands).
inline uint32_t udp6Sum(const uint8_t *ip, unsigned udpLength) {
    uint32_t sum = 0;
    for (unsigned i = 8; i < 40; i += 2) sum += be16(ip+i);        // both addresses
    sum += udpLength;                                              // the upper-layer length (below 65536)
    sum += 17;                                                     // the next header
    const uint8_t *u = ip+40;
    for (unsigned i = 0; i+1 < udpLength; i += 2) sum += be16(u+i);
    if (udpLength&1) sum += unsigned(u[udpLength-1])<<8;
    while (sum>>16) sum = (sum&0xffff)+(sum>>16);
    return sum;
}

// One name at `at` inside a DNS message of `n` octets: where the octet after it is, or 0.
inline unsigned nameEnd(const uint8_t *dns, unsigned n, unsigned at) {
    for (unsigned labels = 0; labels < 128; ++labels) {
        if (at >= n) return 0;
        const unsigned length = dns[at];
        if (!length) return at+1;
        if ((length&0xc0) == 0xc0) {               // a pointer ends the name; it must point back, inside the message
            if (at+2 > n) return 0;
            const unsigned target = (length&0x3f)<<8 | dns[at+1];
            return target < at && target >= 12 ? at+2 : 0;
        }
        if (length&0xc0) return 0;                 // 01 and 10 are no labels we know
        at += 1+length;
    }
    return 0;
}

struct Udp6 { const uint8_t *dns; unsigned dnsLength, udpLength; };
// The UDP datagram of an IPv6 packet without extension headers, by its ports. Qu::Modified stands for "it is one".
inline Qu udp6(const uint8_t *ip, size_t n, unsigned from, unsigned to, Udp6 &out) {
    if (!ip || n < 40 || ip[0]>>4 != 6) return Qu::NotV6;
    if (ip[6] != 17) return Qu::NotUdp;
    const unsigned payload = be16(ip+4);
    if (payload < 8 || size_t(40)+payload > n) return Qu::Length;
    const uint8_t *udp = ip+40;
    if (be16(udp) != from || be16(udp+2) != to) return Qu::NotPorts;
    if (be16(udp+4) != payload || payload < 8+12) return Qu::Length;
    out.dns = udp+8; out.dnsLength = payload-8; out.udpLength = payload;
    return Qu::Modified;
}

inline bool toMdnsGroup(const uint8_t *ip) {
    static constexpr uint8_t group[16]{0xff,0x02,0,0,0,0,0,0,0,0,0,0,0,0,0,0xfb};
    for (unsigned i = 0; i < 16; ++i) if (ip[24+i] != group[i]) return false;
    return true;
}
// An mDNS answer of a peer sent to us alone, in the copy that goes up to the host: an
// Ethernet header and an IPv6 packet of n octets. Only the two destination
// addresses and the UDP checksum change. Nothing else is touched, and anything that is not a
// whole, right mDNS response from a link-local address stays as it is.
inline bool answerToGroup(uint8_t *ether, uint8_t *ip, size_t n) {
    static constexpr uint8_t mac[6]{0x33,0x33,0,0,0,0xfb};
    static constexpr uint8_t group[16]{0xff,0x02,0,0,0,0,0,0,0,0,0,0,0,0,0,0xfb};
    if ((ether[0]&1) || ether[12] != 0x86 || ether[13] != 0xdd || n < 40 || ip[24] == 0xff ||
        ip[7] != 255 || ip[8] != 0xfe || ip[9] != 0x80) return false;
    const unsigned payload = unsigned(ip[4])<<8 | ip[5];
    if (ip[0]>>4 != 6 || ip[6] != 17 || payload < 8+12 || size_t(40)+payload != n) return false;
    uint8_t *udp = ip+40;
    if ((unsigned(udp[0])<<8 | udp[1]) != 5353 || (unsigned(udp[2])<<8 | udp[3]) != 5353 ||
        (unsigned(udp[4])<<8 | udp[5]) != payload || !(udp[6]|udp[7]) ||
        (udp[8+2]&0xf8) != 0x80 || udp6Sum(ip,payload) != 0xffff) return false;
    for (unsigned i = 0; i < 6; ++i) ether[i] = mac[i];
    for (unsigned i = 0; i < 16; ++i) ip[24+i] = group[i];
    udp[6] = udp[7] = 0;
    const unsigned sum = 0xffff-udp6Sum(ip,payload);
    udp[6] = uint8_t((sum ? sum : 0xffff)>>8);
    udp[7] = uint8_t(sum ? sum : 0xffff);
    return true;
}

/* A question of ours to the multicast DNS group: ask for the answer by unicast. `ip` is the
 * IPv6 packet, `n` the octets we have of it. Changes the packet only when it returns Modified. */
inline Qu queryUnicast(uint8_t *ip, size_t n) {
    Udp6 u{};
    if (!ip || n < 40 || ip[0]>>4 != 6) return Qu::NotV6;
    if (ip[6] != 17) return Qu::NotUdp;
    if (!toMdnsGroup(ip)) return Qu::NotGroup;
    const Qu shape = udp6(ip,n,Port,Port,u);
    if (shape != Qu::Modified) return shape;
    const uint8_t *dns = u.dns;
    if (dns[2]&0x80) return Qu::Response;
    if (dns[2]&0x78) return Qu::Opcode;
    const unsigned questions = be16(dns+4);
    if (!questions) return Qu::NoQuestion;
    if (questions > QuestionsMost) return Qu::TooMany;
    unsigned classAt[QuestionsMost], at = 12, plain = 0;
    for (unsigned q = 0; q < questions; ++q) {
        at = nameEnd(dns,u.dnsLength,at);
        if (!at || at+4 > u.dnsLength) return Qu::Parse;
        const unsigned cls = be16(dns+at+2);
        if ((cls&0x7fff) != 1) return Qu::Class;
        if (!(cls&0x8000)) ++plain;
        classAt[q] = at+2;
        at += 4;
    }
    if (!plain) return Qu::Already;
    uint8_t *udp = ip+40;
    if (!be16(udp+6) || udp6Sum(ip,u.udpLength) != 0xffff) return Qu::Checksum;
    for (unsigned q = 0; q < questions; ++q) ip[40+8+classAt[q]] |= 0x80;
    udp[6] = udp[7] = 0;
    unsigned sum = ~udp6Sum(ip,u.udpLength)&0xffff;
    if (!sum) sum = 0xffff;
    udp[6] = uint8_t(sum>>8); udp[7] = uint8_t(sum);
    return Qu::Modified;
}

/* A packet a peer sent to us: bit 0, a multicast DNS answer by unicast (IPv6, not to a group
 * address, UDP from 5353, the answer bit); bit 1, it carries a TXT record; bit 2, an SRV
 * record. The records are looked for only as far as the message parses. Read only. */
enum : unsigned { UnicastAnswer = 1, WithTxt = 2, WithSrv = 4 };
inline unsigned unicastAnswer(const uint8_t *ip, size_t n) {
    if (!ip || n < 40+8+12 || ip[0]>>4 != 6 || ip[6] != 17 || ip[24] == 0xff) return 0;
    const unsigned payload = be16(ip+4);
    if (payload < 8+12 || size_t(40)+payload > n || be16(ip+40) != Port || be16(ip+44) != payload) return 0;
    const uint8_t *dns = ip+48;
    const unsigned size = payload-8;
    if (!(dns[2]&0x80)) return 0;
    unsigned found = UnicastAnswer, at = 12;
    const unsigned questions = be16(dns+4), records = be16(dns+6)+be16(dns+8)+be16(dns+10);
    for (unsigned q = 0; q < questions; ++q) {
        at = nameEnd(dns,size,at);
        if (!at || at+4 > size) return found;
        at += 4;
    }
    for (unsigned r = 0; r < records && r < 64; ++r) {
        at = nameEnd(dns,size,at);
        if (!at || at+10 > size) return found;
        const unsigned type = be16(dns+at), length = be16(dns+at+8);
        if (at+10+length > size) return found;
        if (type == 16) found |= WithTxt;
        if (type == 33) found |= WithSrv;
        at += 10+length;
    }
    return found;
}

/* Diagnosis only. Multicast DNS on the AWDL interface by direction: ours
 * as the stack gave them, and those of peers as they were handed to the stack. On hardware
 * a peer did not list us although its questions arrived, and no answer of ours was on the
 * air; these counts say on which side of the driver an answer is missing.
 * 0 not multicast DNS, 1 a question, 2 an answer. Read only. */
inline unsigned dnsKind(const uint8_t *ip, size_t n) {
    if (!ip || n < 40+8+12 || ip[0]>>4 != 6 || ip[6] != 17 || (be16(ip+40) != Port && be16(ip+42) != Port)) return 0;
    return ip[50]&0x80 ? 2 : 1;
}
struct Traffic {
    // [0 a question, 1 an answer][0 to one device, 1 to the group]
    uint64_t ours[2][2]{}, peers[2][2]{};
    void sent(const uint8_t *ip, size_t n, bool group) { if (const unsigned k = dnsKind(ip,n)) ++ours[k-1][group]; }
    void heard(const uint8_t *ip, size_t n, bool group) { if (const unsigned k = dnsKind(ip,n)) ++peers[k-1][group]; }
};

struct Counts {
    uint64_t seen = 0;                          // group packets of ours in the AWDL form that are IPv6
    uint64_t by[unsigned(Qu::Count)]{};         // of them, by what was done
    uint64_t answers = 0, withTxt = 0, withSrv = 0; // answers by unicast taken from peers
    void rx(const uint8_t *ip, size_t n) {
        const unsigned found = unicastAnswer(ip,n);
        if (!found) return;
        ++answers;
        if (found&WithTxt) ++withTxt;
        if (found&WithSrv) ++withSrv;
    }
};

}
