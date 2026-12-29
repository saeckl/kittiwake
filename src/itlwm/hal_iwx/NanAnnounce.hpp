// SPDX-License-Identifier: GPL-2.0
/* AirDrop's service discovery around a receiver that hears no group frames. Holds the reader
 * of the AirDrop records in a peer's action frame (Entry, reading), the builder of the answer
 * handed to the host (build), and the two parts described below, PeerAnswers and OwnAnnounce.
 * ItlIwx holds one of each; ItlIwxPrivateRx.inc exports their counters.
 *
 * The limit this works around: on firmware c109 the device hands us no group-addressed data
 * frame that carries the AWDL BSSID. Every selective setting of the command set was tried
 * and gave none; the one switch that delivers them, "all data frames", ends acknowledgements
 * on every MAC and stays off. So multicast DNS, which AirDrop uses to find devices, reaches
 * the host only where a peer answers to us alone, and half of the peers do not. The host
 * listed 7 of 12 devices where an Apple machine listed 11, and no question of a peer ever
 * reached the host, so it answered none.
 *
 * Two parts, both without any change at the device:
 *
 * PeerAnswers. Every AWDL peer repeats its AirDrop service records in its action frames,
 * and those frames do reach us. On 12 of 12 devices they were the same, octet for octet,
 * as the records in the peer's own multicast DNS answers. From them the driver builds the
 * answer the host would have heard, and hands it up as if it had come to the group.
 * Only what the peer sent is used: the instance, the SRV record's six octets and host
 * label, and the TXT record as they stand in its frame, and as its address the source of
 * an IPv6 packet we received from that peer. A peer we never received a packet from is
 * skipped: no address is derived. The frames carry no lifetime, so the answer gets the
 * shortest one peers use themselves, 120 s, and is handed up again only while the frames
 * still carry the entry. No goodbye is made up: an entry that stops just runs out.
 *
 * OwnAnnounce. Peers ask for us by group questions we cannot hear, so the host never
 * answers them. The host's own last AirDrop answer to the group is therefore sent again
 * every ten seconds, unchanged, while the AWDL data path is open. It is forgotten when
 * the host itself withdraws the service with a goodbye.
 *
 * Troubleshooting. A device missing in the host's Finder: read "AirDrop answers made for
 * the host". "skipped for no address" rising means the peer never sent us a packet;
 * "not queued" means the receive path was shut or the sender was not a peer the data
 * path knew. "REFUSED BY THE INTERFACE" means the stack did not take them. A device
 * listed for two minutes after it left is this design, not a fault.
 * A device listed twice, with the same name and picture: it offers AirDrop under a new
 * instance, and the host still holds its old one. The device said goodbye for the old
 * one to the group, which we cannot hear. Where the old one is an answer of ours it runs
 * out within two minutes, and the journal of Diagnostics.hpp notes it ("under another
 * name", or a new device answered for while another answer runs out). Where it is the
 * device's own earlier answer to the host, it stays for the lifetime the device gave it.
 * "skipped for no address" for one device while others are answered: that device does
 * not answer the host. An iPhone set to "Contacts Only" (it falls back to that by itself)
 * behaves so; set it to "Everyone" first. For every device at once: they answer in slots
 * we are not on 44 for; read "Plan self-check" and "Plan time by shape" (NanPlan.hpp).
 * The host missing on other devices: read "Own AirDrop answer to the group"; "kept 0" means
 * the stack sent no AirDrop answer to the group since boot, "none kept now" that it withdrew
 * the service or never announced it.
 *
 * An entry without its text record. A phone that has sent us its whole entry can go on with
 * the pointer and the address record alone, and leave the text record out, for minutes (seen
 * on hardware from about a minute into the phone's own transfer). If every frame had to
 * carry all three, that phone's answer would run out after 120 s and the phone would leave
 * the host's Finder while it stands beside it. So an entry heard whole once stays alive
 * while the peer's frames still carry the pointer and the same address record; the text
 * record handed up is the last one that peer sent. Nothing is made up: a first answer still
 * needs all three,
 * and the 120 s from the last hearing stay. "heard without the text record" counts those
 * frames; it rising while "run out" does not is this rule at work. */
#pragma once
#include "NanResolve.hpp"

namespace nan_announce {
using awdl_mdns::be16;

static constexpr unsigned Lifetime = 120;                 // seconds, in each record handed up
static constexpr uint64_t second = 1000000;               // times here are microseconds
static constexpr uint64_t RefreshUs = 30*second, LifetimeUs = Lifetime*second, RetryUs = second;
// The service's name as a DNS name, and the codes that stand for names in an action frame.
static constexpr uint8_t Service[] = {8,'_','a','i','r','d','r','o','p',4,'_','t','c','p',5,'l','o','c','a','l',0};
static constexpr uint8_t Local[] = {5,'l','o','c','a','l',0};
enum : unsigned { CodeService = 0xc007, CodeOwner = 0xc000, CodeLocal = 0xc00c };
enum : unsigned { TypePtr = 12, TypeTxt = 16, TypeAaaa = 28, TypeSrv = 33 };

/* The AirDrop records of one peer, as its action frame gave them. Peers spell the instance
 * with capitals in one record and without in another; each record keeps its spelling. */
struct Entry {
    enum { InPointer, InService, InText, Spellings };
    uint8_t instance[Spellings][64]{};    // one label each: a length octet, then the label
    uint8_t host[64]{};
    uint8_t srv[6]{};                     // priority, weight and port
    uint8_t txt[128]{};
    uint8_t txtBytes = 0;
    // The pointer and the address record alone: what an entry without its text record still tells.
    bool sameService(const Entry &o) const {
        return !memcmp(instance[InPointer],o.instance[InPointer],64) &&
            !memcmp(instance[InService],o.instance[InService],64) &&
            !memcmp(host,o.host,sizeof(host)) && !memcmp(srv,o.srv,6);
    }
    bool same(const Entry &o) const {
        return sameService(o) && !memcmp(instance[InText],o.instance[InText],64) &&
            txtBytes == o.txtBytes && !memcmp(txt,o.txt,txtBytes);
    }
    // The name the host lists the device under. The records of one instance replace each
    // other at the host; those of another instance stand beside them.
    bool sameInstance(const Entry &o) const { return !memcmp(instance[InPointer],o.instance[InPointer],64); }
};

inline unsigned le16(const uint8_t *p) { return p[0]+256u*p[1]; }
inline bool label(const uint8_t *p, unsigned room) { return room >= 2 && p[0] && p[0] <= 63 && 1u+p[0] <= room; }

// What an action frame carried of a peer's AirDrop entry.
enum class Reading { Nothing, WithoutText, Whole };

/* The AirDrop entries among the elements of an action frame. Whole when the pointer, the
 * address record and the text record are all there, well formed, and name one instance;
 * WithoutText when only the text record is missing, and then `out` holds no text to use.
 * An entry (element 2): the owner's length, the owner, the type, the data's length, two
 * octets, the data. The length of the owner counts its closing code as one octet. */
inline Reading reading(const uint8_t *p, size_t n, Entry &out) {
    bool ptr = false, srv = false, txt = false;
    auto &named = out.instance;
    memset(named,0,sizeof(named));
    while (n >= 3) {
        const unsigned length = le16(p+1);
        // Octets after the last element are not ours to judge: what was read before them stands.
        if (length > n-3) break;
        const uint8_t *v = p+3;
        const unsigned tag = p[0];
        p += 3+length; n -= 3+length;
        if (tag != 2 || length < 9) continue;
        const unsigned end = le16(v)+1;
        if (end < 4 || end+5 > length || le16(v+end+1) != length-end-5) continue;
        const unsigned type = v[end], bytes = length-end-5, ownerBytes = end-2;
        const uint8_t *owner = v+2, *data = v+end+5;
        if (type == TypePtr) {
            if (ownerBytes != 2 || be16(owner) != CodeService || !label(data,bytes) || bytes != data[0]+3u ||
                be16(data+bytes-2) != CodeOwner) continue;
            memset(named[Entry::InPointer],0,64);
            memcpy(named[Entry::InPointer],data,1u+data[0]);
            ptr = true;
            continue;
        }
        if (type != TypeSrv && type != TypeTxt) continue;
        if (!label(owner,ownerBytes) || ownerBytes != owner[0]+3u || be16(owner+ownerBytes-2) != CodeService) continue;
        if (type == TypeSrv) {
            if (bytes < 10 || !label(data+6,bytes-6) || bytes != 9u+data[6] || be16(data+bytes-2) != CodeLocal) continue;
            memset(named[Entry::InService],0,64);
            memcpy(named[Entry::InService],owner,1u+owner[0]);
            memcpy(out.srv,data,6);
            memset(out.host,0,sizeof(out.host));
            memcpy(out.host,data+6,1u+data[6]);
            srv = true;
        } else {
            if (!bytes || bytes > sizeof(out.txt)) continue;
            memset(named[Entry::InText],0,64);
            memcpy(named[Entry::InText],owner,1u+owner[0]);
            memset(out.txt,0,sizeof(out.txt));
            memcpy(out.txt,data,bytes);
            out.txtBytes = uint8_t(bytes);
            txt = true;
        }
    }
    if (!ptr || !srv) return Reading::Nothing;
    const unsigned length = named[Entry::InPointer][0];
    const auto namesTheInstance = [&](unsigned spelling) {
        return named[spelling][0] == length && nan_group::sameLabel(named[spelling]+1,named[Entry::InPointer]+1,length);
    };
    if (!namesTheInstance(Entry::InService)) return Reading::Nothing;
    if (!txt) return Reading::WithoutText;
    return namesTheInstance(Entry::InText) ? Reading::Whole : Reading::Nothing;
}
inline bool read(const uint8_t *p, size_t n, Entry &out) { return reading(p,n,out) == Reading::Whole; }

/* The answer for the host: an Ethernet frame to the multicast DNS group from the peer, with
 * the pointer, the address record of the service, the text record, and the peer's address.
 * Returns its octets, or 0 when `room` is short. Names are written out in full. */
inline unsigned build(const Entry &e, const uint8_t *mac, const uint8_t *peerIp, uint8_t *out, unsigned room) {
    static constexpr uint8_t groupMac[6] = {0x33,0x33,0,0,0,0xfb};
    static constexpr uint8_t groupIp[16] = {0xff,0x02,0,0,0,0,0,0,0,0,0,0,0,0,0,0xfb};
    const uint8_t *pointed = e.instance[Entry::InPointer], *served = e.instance[Entry::InService];
    const uint8_t *described = e.instance[Entry::InText];
    const unsigned instance = 1u+pointed[0], host = 1u+e.host[0];
    const unsigned dns = 12 + (sizeof(Service)+10+instance+sizeof(Service)) +
        (instance+sizeof(Service)+10+6+host+sizeof(Local)) + (instance+sizeof(Service)+10+e.txtBytes) +
        (host+sizeof(Local)+10+16);
    const unsigned whole = 14+40+8+dns;
    if (!pointed[0] || served[0] != pointed[0] || described[0] != pointed[0] || !e.host[0] || !e.txtBytes || whole > room) return 0;
    uint8_t *w = out;
    auto bytes = [&](const uint8_t *from, unsigned count) { memcpy(w,from,count); w += count; };
    auto word = [&](unsigned v) { *w++ = uint8_t(v>>8); *w++ = uint8_t(v); };
    // The record's type, class, lifetime and data length. The pointer is shared by all who
    // offer the service; the three others are the peer's alone and replace what was cached.
    auto record = [&](unsigned type, unsigned dataBytes) {
        word(type); word(type == TypePtr ? 1 : 0x8001); word(0); word(Lifetime); word(dataBytes);
    };
    bytes(groupMac,6); bytes(mac,6); word(0x86dd);
    uint8_t *ip = w;
    word(0x6000); word(0); word(8+dns); *w++ = 17; *w++ = 255;
    bytes(peerIp,16); bytes(groupIp,16);
    uint8_t *udp = w;
    word(awdl_mdns::Port); word(awdl_mdns::Port); word(8+dns); word(0);
    word(0); word(0x8400); word(0); word(3); word(0); word(1);          // an answer, three records and one more
    bytes(Service,sizeof(Service)); record(TypePtr,instance+sizeof(Service));
    bytes(pointed,instance); bytes(Service,sizeof(Service));
    bytes(served,instance); bytes(Service,sizeof(Service)); record(TypeSrv,6+host+sizeof(Local));
    bytes(e.srv,6); bytes(e.host,host); bytes(Local,sizeof(Local));
    bytes(described,instance); bytes(Service,sizeof(Service)); record(TypeTxt,e.txtBytes);
    bytes(e.txt,e.txtBytes);
    bytes(e.host,host); bytes(Local,sizeof(Local)); record(TypeAaaa,16);
    bytes(peerIp,16);
    const unsigned sum = 0xffff-awdl_mdns::udp6Sum(ip,8+dns);
    udp[6] = uint8_t((sum ? sum : 0xffff)>>8);
    udp[7] = uint8_t(sum ? sum : 0xffff);
    return unsigned(w-out);
}

// What the driver knows of each peer, and what became of its answers.
struct PeerAnswers {
    enum Step { Nothing, NoAddress, First, Again };
    struct Row {
        uint8_t mac[6]{}, ip[16]{};
        Entry entry{};
        uint64_t heardUs = 0, handedUs = 0, triedUs = 0, addressUs = 0, skippedUs = 0;
        bool used = false, hasIp = false, live = false;
        bool whole = false;                // its entry was heard with all three records
        bool otherInstanceWaits = false;   // an entry under another instance came while the answer stood, not handed up yet
    } rows[32];
    // made: first answers for an entry; again: the same entry handed up once more.
    uint64_t made = 0, again = 0, ranOut = 0, noAddress = 0, notHandedUp = 0, liveNow = 0;
    // Answers handed up for a peer whose answer did not stand, and answers that first
    // carried another instance of a peer whose answer stood. The host got no goodbye for
    // the old instance, so until that runs out it can list the peer twice.
    uint64_t forNewPeers = 0, underAnotherName = 0;
    uint64_t withoutText = 0;              // frames that kept an entry alive without its text record

    Row *find(const uint8_t *mac) {
        for (auto &r : rows) if (r.used && !memcmp(r.mac,mac,6)) return &r;
        return nullptr;
    }
    // The row of a peer, taking the one longest unheard when the table is full.
    Row &rowOf(const uint8_t *mac) {
        if (auto *r = find(mac)) return *r;
        Row *oldest = &rows[0];
        for (auto &r : rows) {
            if (!r.used) { oldest = &r; break; }
            if ((r.heardUs > r.addressUs ? r.heardUs : r.addressUs) <
                (oldest->heardUs > oldest->addressUs ? oldest->heardUs : oldest->addressUs)) oldest = &r;
        }
        if (oldest->live) --liveNow;
        *oldest = {};
        oldest->used = true;
        memcpy(oldest->mac,mac,6);
        return *oldest;
    }
    // An IPv6 packet of the peer reached us: its link-local source is the peer's address.
    void address(const uint8_t *mac, const uint8_t *ip, unsigned n, uint64_t nowUs) {
        if ((mac[0]&1) || n < 40 || ip[0]>>4 != 6 || ip[8] != 0xfe || ip[9] != 0x80) return;
        auto &r = rowOf(mac);
        memcpy(r.ip,ip+8,16);
        r.hasIp = true;
        r.addressUs = nowUs;
    }
    // An action frame of the peer carried the whole entry. What is to be done, and for whom.
    Step heard(const uint8_t *mac, const Entry &e, uint64_t nowUs, Row *&row) {
        auto &r = rowOf(mac);
        row = &r;
        const bool changed = !r.live || !r.entry.same(e);
        if (r.live && !r.entry.sameInstance(e)) r.otherInstanceWaits = true;
        r.entry = e;
        r.whole = true;
        r.heardUs = nowUs;
        return due(r,changed,nowUs);
    }
    /* The peer's frame carried the pointer and the address record, and no text
     * record. A sign of life for the answer that stands for that very service, and nothing
     * else: no row is made, no entry is changed, and an answer that ran out stays out
     * until the whole entry is heard again. */
    Step heardWithoutText(const uint8_t *mac, const Entry &e, uint64_t nowUs, Row *&row) {
        Row *known = find(mac);
        if (!known || !known->whole || !known->live || !known->entry.sameService(e)) return Nothing;
        ++withoutText;
        known->heardUs = nowUs;
        row = known;
        return due(*known,false,nowUs);
    }
    // Whether the answer of a row just heard is to be handed up now.
    Step due(Row &r, bool changed, uint64_t nowUs) {
        if (!changed && nowUs-r.handedUs < RefreshUs) return Nothing;
        // Action frames come many times a second: an answer that found no room waits a second.
        if (r.triedUs && nowUs-r.triedUs < RetryUs) return Nothing;
        if (!r.hasIp) {
            if (!r.skippedUs || nowUs-r.skippedUs >= RefreshUs) { r.skippedUs = nowUs; ++noAddress; }
            return NoAddress;
        }
        return changed ? First : Again;
    }
    void handed(Row &r, Step step, uint64_t nowUs, bool wasHandedUp) {
        r.triedUs = nowUs;
        if (!wasHandedUp) { ++notHandedUp; return; }
        if (!r.live) ++forNewPeers;
        else if (r.otherInstanceWaits) ++underAnotherName;
        r.otherInstanceWaits = false;
        if (!r.live) ++liveNow;
        r.live = true;
        r.handedUs = nowUs;
        ++(step == First ? made : again);
    }
    // An entry not seen for the lifetime of its answer is gone at the host too.
    void expire(uint64_t nowUs) {
        for (auto &r : rows) {
            if (!r.used || !r.live || nowUs-r.heardUs < LifetimeUs) continue;
            r.live = false;
            --liveNow;
            ++ranOut;
        }
    }
};

enum class Own { Other, Question, Answer, Goodbye };
/* What a packet of the host's stack is to AirDrop's discovery: nothing, a question to the
 * group, an answer to the group, or an answer whose first record has no lifetime left, which
 * is how a service is withdrawn. Read only. */
inline Own ownKind(const uint8_t *raw, unsigned size) {
    using namespace awdl_mdns;
    if (size < 14 || !(raw[0]&1)) return Own::Other;
    awdl_data::Body body{};
    const auto form = awdl_data::classify(raw,size,body);
    unsigned payload = 2;
    if (form > awdl_data::EthernetII || (form == awdl_data::Encapsulated &&
        !awdl_data::decodeBody(raw+body.offset,body.size,payload)) || payload < 2 || body.size < payload+60) return Own::Other;
    const uint8_t *ip = raw+body.offset+payload;
    Udp6 u{};
    if (be16(ip-2) != 0x86dd || !toMdnsGroup(ip) || udp6(ip,body.size-payload,Port,Port,u) != Qu::Modified) return Own::Other;
    // The service's first two labels, written out where the name first stands.
    static constexpr unsigned labels = 14;
    bool named = false;
    for (unsigned at = 12; !named && at+labels <= u.dnsLength; ++at) named = !memcmp(u.dns+at,Service,labels);
    if (!named) return Own::Other;
    if (!(be16(u.dns+2)&0x8000)) return Own::Question;
    const unsigned first = be16(u.dns+4) ? 0 : nameEnd(u.dns,u.dnsLength,12);
    const bool withdrawn = first && be16(u.dns+6) && first+10 <= u.dnsLength &&
        !(be16(u.dns+first+4) | be16(u.dns+first+6));
    return withdrawn ? Own::Goodbye : Own::Answer;
}

// The host's own last AirDrop answer to the group, and its repeats.
// Both the stack's sending thread and the worker touch it: only under the intake's lock.
struct OwnAnnounce {
    static constexpr uint64_t EveryUs = 10*second;
    uint8_t raw[awdl_tx::maxMpdu]{}, incoming[awdl_tx::maxMpdu]{};
    unsigned size = 0;
    uint64_t sentUs = 0;
    uint64_t kept = 0, withdrawn = 0, repeated = 0, notTaken = 0;
    // The packet in `incoming`, as the host's stack gave it for sending.
    void fromStack(unsigned bytes, uint64_t nowUs) {
        const Own kind = ownKind(incoming,bytes);
        if (kind == Own::Goodbye) { size = 0; ++withdrawn; }
        if (kind != Own::Answer) return;
        memcpy(raw,incoming,bytes);
        size = bytes;
        sentUs = nowUs;
        ++kept;
    }
    bool due(uint64_t nowUs) const { return size && nowUs-sentUs >= EveryUs; }
    void sent(uint64_t nowUs, bool wasTaken) {
        sentUs = nowUs;
        ++(wasTaken ? repeated : notTaken);
    }
};
}
