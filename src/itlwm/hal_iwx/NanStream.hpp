// SPDX-License-Identifier: GPL-2.0
// Multicast DNS of the stream service, checked after AWDL decapsulation. parse accepts
// only an exact IPv6/UDP mDNS message and verifies the owner of every record. Trace binds
// a local, expiring offer to its sender and instance and records questions, TXT answers
// and their handoff. No identifiers leave the gate: the reader receives only the Record.
// Used by AwdlDataInput.hpp and ItlIwxNanService.inc.
#pragma once
#include "AwdlMdns.hpp"
#include "NanDnsName.hpp"

namespace nan_stream {
enum : unsigned { Question=1, Reply=2, Txt=4, Srv=8, Group=16, TxtData=32 };
struct Label {
    uint8_t bytes[64]{};
    bool same(const uint8_t *p) const {
        return p && bytes[0]==p[0] && bytes[0] && nan_resolve::equal(bytes+1,p+1,bytes[0]);
    }
    void set(const uint8_t *p) { memcpy(bytes,p,1u+p[0]); }
};

inline bool owner(const nan_resolve::Name &name, const Label *expected, Label *ask, unsigned type) {
    static constexpr uint8_t suffix[]={7,'_','a','s','q','u','i','c',4,'_','u','d','p',5,'l','o','c','a','l',0};
    const auto *bytes=name.bytes;
    if (ask && (type==12 || type==255) && name.size==sizeof(suffix) &&
        nan_resolve::equal(bytes,suffix,sizeof(suffix))) { ask->bytes[0]=0; return true; }
    if (!bytes[0] || name.size!=1u+bytes[0]+sizeof(suffix) ||
        !nan_resolve::equal(bytes+1+bytes[0],suffix,sizeof(suffix))) return false;
    if (expected && !expected->same(bytes)) return false;
    if (ask) {
        if (type!=255 && type!=16 && type!=33) return false;
        ask->set(bytes);
    }
    return true;
}
// RFC 6763 section 6.1. A single zero-length string is a real TXT RR.
// Distinguish the wire record from the presence of non-empty attributes.
inline unsigned textRecord(const uint8_t *p, unsigned n) {
    unsigned bits=Txt;
    for (unsigned i=0; i<n;) {
        const unsigned k=p[i++];
        if (k>n-i) return false;
        if (k) bits|=TxtData;
        i+=k;
    }
    return bits;
}
// Only exact IPv6/UDP mDNS messages. Require every owner and every extent,
// including records after a hit. Do not treat probes, known answers, authority
// records, TTL-zero withdrawals or partial packets as a positive response.
inline unsigned parse(const uint8_t *ip, unsigned n, bool group, const Label *expected, Label *ask=nullptr) {
    using namespace awdl_mdns;
    Udp6 u{};
    if (udp6(ip,n,Port,Port,u)!=Qu::Modified || n!=u.udpLength+40 || ip[8]==255 ||
        (group ? !toMdnsGroup(ip) : ip[24]==255) || !be16(ip+46) || udp6Sum(ip,u.udpLength)!=0xffff) return 0;
    const auto *d=u.dns;
    const unsigned size=u.dnsLength, flags=be16(d+2), qd=be16(d+4), an=be16(d+6), ns=be16(d+8), ar=be16(d+10);
    const bool qr=flags&0x8000;
    if ((flags&0x7bff) || (qr && ask) || qd>QuestionsMost || an+ns+ar>64) return 0;
    nan_resolve::Name name;
    unsigned at=12, found=0;
    for (unsigned i=0; i<qd; ++i) {
        at=name.read(d,size,at);
        if (!at || at+4>size) return 0;
        const unsigned type=be16(d+at);
        if (!qr && !(found&Question) && (be16(d+at+2)&0x7fff)==1 &&
            owner(name,expected,ask,type)) found|=Question;
        at+=4;
    }
    for (unsigned i=0; i<an+ns+ar; ++i) {
        at=name.read(d,size,at);
        if (!at || at+10>size) return 0;
        const unsigned type=be16(d+at), cls=be16(d+at+2)&0x7fff, len=be16(d+at+8);
        const bool live=be16(d+at+4) || be16(d+at+6);
        at+=10;
        if (len>size-at) return 0;
        if (qr && (i<an || i>=an+ns) && cls==1 && live && (type==16 || type==33) &&
            owner(name,expected,nullptr,type)) {
            if (type==16) {
                const unsigned bits=textRecord(d+at,len);
                if (!bits) return 0;
                found|=Reply|bits;
            } else {
                if (len<7 || name.read(d,size,at+6)!=at+len) return 0;
                found|=Reply|Srv;
            }
        }
        at+=len;
    }
    return at==size ? found : 0;
}

struct Event { uint64_t id, context, us, snTid, bits, result, radio; };
struct Record {
    uint64_t version=1, contexts=0, questions=0, lastAsk=0, events=0;
    uint64_t txt[2]{}, handed[2]{}, failed[2]{}, expired=0;
    Event rows[12]{};
};
static_assert(sizeof(Record)==96*8,"paired reader ABI");
struct Trace {
    Record log{};
    Label instance{}, request{};
    uint8_t peer[6]{};
    uint64_t seen=0, target=0, satisfied=0;
    bool missing=false;
    // Private state only. The reader receives only log, never these labels.
    void reset() { seen=target=satisfied=0; missing=false; log.lastAsk=0; }
    bool ask(const uint8_t *ip, unsigned n, uint64_t us) {
        Label q{};
        if (!(parse(ip,n,true,nullptr,&q)&Question)) return false;
        ++log.questions; log.lastAsk=us; request=q;
        return true;
    }
    bool fresh(uint64_t us) const { return seen && us>=seen && us-seen<10000000; }
    bool requested(uint64_t us) const {
        return fresh(us) && log.lastAsk && satisfied<log.lastAsk && us>=log.lastAsk && us-log.lastAsk<10000000 &&
               (!request.bytes[0] || request.same(instance.bytes));
    }
    // The compact MIF parser has validated the 36-byte instance label.
    void bind(const uint8_t *sender, const uint8_t *id, bool absent, uint64_t us) {
        if (!id || id[0]!=36) return;
        if (!fresh(us) || memcmp(peer,sender,6) || !instance.same(id)) {
            ++log.contexts; satisfied=0;
            memcpy(peer,sender,6); instance.set(id);
        }
        seen=us; missing=absent;
    }
    bool ready(const uint8_t *sender, uint64_t us) const {
        return target && target==log.contexts && requested(us) && missing && !memcmp(peer,sender,6);
    }
    uint64_t note(bool group, const uint8_t *sender, const uint8_t *ip, unsigned n,
                  unsigned sn, unsigned tid, uint64_t us) {
        if (!fresh(us) || memcmp(peer,sender,6)) return 0;
        const unsigned hit=parse(ip,n,group,&instance);
        if (!hit) return 0;
        if (hit&Txt) ++log.txt[group];
        const uint64_t id=++log.events;
        log.rows[(id-1)%12]={id,log.contexts,us,(sn&4095u)|((tid&31u)<<12),
                             hit|(group ? unsigned(Group) : 0u),0,0};
        return id;
    }
    void radio(uint64_t id, uint32_t gp2, uint8_t channel, uint8_t mask, uint8_t phase) {
        if (!id) return;
        auto &e=log.rows[(id-1)%12];
        if (e.id==id) e.radio=gp2 | (uint64_t(channel)<<32) | (uint64_t(mask)<<40) | (uint64_t(phase)<<48);
    }
    bool groupHit(uint64_t id) const {
        if (!id || !target) return false;
        const auto &e=log.rows[(id-1)%12];
        return e.id==id && e.context==target && (e.bits&(Group|Txt|Reply))==(Group|Txt|Reply);
    }
    void finish(uint64_t id, bool ok) {
        if (!id) return;
        auto &e=log.rows[(id-1)%12];
        if (e.id!=id) { ++log.expired; return; }
        if (e.result) return;
        e.result=ok ? 1 : 2;
        if (e.bits&Txt) {
            ++(ok ? log.handed : log.failed)[!!(e.bits&Group)];
            if (ok && e.context==log.contexts && e.us>satisfied) satisfied=e.us;
        }
    }
};
}
