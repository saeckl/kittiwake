// SPDX-License-Identifier: GPL-2.0
// Direct copies of the host's multicast DNS questions to the peers that offer what is
// asked for. Resolver learns the offers of each peer from the compact service records in
// its action frames, copies a matching question into a frame to that peer alone under a
// ticket of limited life, and measures the delay to the answer. All times in microseconds.
// Used by the data paths in ItlIwxArm.inc and ItlIwxAwdlSession.inc and by ItlIwx.hpp;
// NanAnnounce.hpp includes it.
#pragma once
#include "AwdlMdns.hpp"
#include "NanDnsName.hpp"
#include "AwdlAirElection.hpp"
#include "NanIntake.hpp"

namespace nan_resolve {
using awdl_mdns::be16;
constexpr unsigned second = 1000000, lifetime = 10*second, peers = 8, limit = 20;
// A copy may wait for the one slot of a peer that names
// 44 once a cycle (1,048,576 us), and no longer.
constexpr unsigned copyLife = 1250000;
// Ordinary unicast permits reactive replies. A question also needs
// the most recent local announcement. X already checks its published map.
template<class Sent>
inline uint64_t window(const Sent &ad, uint64_t now, uint64_t end, unsigned slots) {
    uint64_t edge=0;
    if (!end || !ad.serves(now,edge) || now-ad.opening>=awdl_air::graceNs/1000 ||
        !(slots & (1u<<ad.slotAt(now)))) return 0;
    return edge<end ? edge : end;
}
inline bool recent(uint64_t now, uint64_t then, unsigned age) {
    return then && now>=then && now-then<age;
}
inline unsigned le(const uint8_t *p) { return p[0]+256u*p[1]; }
inline void put(uint8_t *p, unsigned v) { p[0]=uint8_t(v>>8); p[1]=uint8_t(v); }

enum Service : unsigned { Drop, Stream, Pair, Prepare, Services };
inline unsigned service(const uint8_t *p, unsigned n, bool compact) {
    if (compact && n==2 && be16(p)==0xc007) return Drop;
    static constexpr const char *names[]={"_airdrop","_asquic","_applicationservicepairing","_appsvcprepair"};
    if (!n || p[0]+1u>n) return Services;
    for (unsigned i=0; i<Services; ++i) {
        if (p[0]!=strlen(names[i]) || !equal(p+1,reinterpret_cast<const uint8_t *>(names[i]),p[0])) continue;
        n-=1+p[0];
        p+=1+p[0];
        if (compact) return n==2 && be16(p)==(i==Stream ? 0xc00b : 0xc00a) ? i : Services;
        const char *s=i==Stream ? "\004_udp\005local" : "\004_tcp\005local";
        return n==12 && equal(p,reinterpret_cast<const uint8_t *>(s),12) ? i : Services;
    }
    return Services;
}
struct Label {
    uint8_t data[64]{};
    bool matches(const uint8_t *p) const { return data[0] && data[0]==*p && equal(data,p,*p+1); }
    void set(const uint8_t *p) { memcpy(data,p,*p+1); }
};
struct Offer {
    Label instance{}, host{};
    uint64_t seen=0;
};
struct Peer {
    uint64_t key=0, heard=0;
    uint8_t ip[16]{};
    Offer offers[Services]{};
    bool matches(const Name &q, unsigned type, uint64_t now) const {
        if (!recent(now,heard,lifetime) || !q.bytes[0]) return false;
        const auto *bytes=q.bytes;
        const unsigned skip=type==12 ? 0 : 1+bytes[0];
        if (type==28) {
            static constexpr uint8_t local[]={5,'l','o','c','a','l',0};
            if (q.size!=skip+sizeof(local) || !equal(bytes+skip,local,sizeof(local))) return false;
            for (const auto &o:offers) if (recent(now,o.seen,lifetime) && o.host.matches(bytes)) return true;
            return false;
        }
        if (type!=12 && type!=16 && type!=33) return false;
        unsigned i=service(bytes+skip,q.size-skip,false);
        return i<Services && recent(now,offers[i].seen,lifetime) &&
            (type==12 || offers[i].instance.matches(bytes));
    }
};
struct Record {
    uint64_t questions=0, queued=0, sent=0, acked=0, answers=0, txt=0, srv=0, limited=0;
    uint64_t byPeer[peers]{}, delay[16]{};
};
static_assert(sizeof(Record)==32*8,"resolve reader ABI");

// A credit stays occupied from intake through one second after the
// doorbell. A delayed or recycled ticket cannot transmit after expiry.
struct Copy {
    uint64_t id=0, at=0, sent=0, key=0;
    unsigned index=0, type=0;
    Name owner{};
    uint8_t src[16]{}, dst[16]{};
};
struct Resolver {
    Record log{};
    Peer table[peers]{};
    // Data may precede the first service MIF. Keep those sources separate
    // so an unrelated connection cannot occupy an advertising peer slot.
    struct Source { uint64_t key=0, at=0; uint8_t ip[16]{}; } sources[peers]{};
    Copy copies[limit]{};
    uint64_t serial=0;
    // Gate-owned workspace, never on the kernel stack or in diagnostics.
    Name name{};
    uint8_t frame[14+48+12+255+4]{};

    Peer *find(uint64_t key) {
        for (auto &p:table) if (p.key==key) return &p;
        return nullptr;
    }
    Peer *learn(const uint8_t *mac, uint64_t now) {
        const auto key=nan_intake::Queue::keyOf(mac);
        if (auto *p=find(key)) {
            if (recent(now,p->heard,lifetime)) return p;
            *p={};
        }
        for (auto &p:table) if (!recent(now,p.heard,lifetime)) {
            p={};
            p.key=key;
            log.byPeer[&p-table]=0;
            for (const auto &s:sources) if (s.key==key && recent(now,s.at,lifetime)) {
                memcpy(p.ip,s.ip,16);
                return &p;
            }
            // Bootstrap from the action transmitter until admitted IPv6
            // data supplies the actual link-local source (including privacy IIDs).
            p.ip[0]=0xfe; p.ip[1]=0x80;
            memcpy(p.ip+8,mac,3);
            p.ip[8]^=2;
            p.ip[11]=0xff; p.ip[12]=0xfe;
            memcpy(p.ip+13,mac+3,3);
            return &p;
        }
        return nullptr;
    }
    // Called after full Beacon validation. TLV 2 counts the final
    // suffix code as one byte in the little-endian owner length.
    void observe(const uint8_t *mac, const uint8_t *p, size_t n, uint64_t now) {
        if (mac[0]&1 || !nan_intake::Queue::keyOf(mac)) return;
        while (n>=3) {
            const unsigned len=le(p+1);
            if (len>n-3) return;
            const auto *v=p+3;
            const unsigned tag=*p;
            p+=3+len; n-=3+len;
            if (tag!=2 || len<9) continue;
            const unsigned end=le(v)+1;
            if (end<4 || end+5>len || le(v+end+1)!=len-end-5) continue;
            const unsigned t=v[end], bytes=len-end-5;
            if (t!=12 && t!=16 && t!=33) continue;
            const auto *r=v+end+5;
            const auto *instance=t==12 ? r : v+2;
            if ((t==12 && bytes<3) || !*instance || *instance>63) continue;
            const unsigned offset=t==12 ? 2 : 3+*instance;
            if (offset>=end || (t==12 && (bytes!=*instance+3u || be16(r+bytes-2)!=0xc000))) continue;
            const unsigned i=service(v+offset,end-offset,true);
            if (i==Services) continue;
            if (t==33 && (bytes<10 || !r[6] || r[6]>63 || bytes!=9u+r[6] || be16(r+bytes-2)!=0xc00c)) continue;
            auto *peer=learn(mac,now);
            if (!peer) return;
            auto &o=peer->offers[i];
            if (!recent(now,o.seen,lifetime) || !o.instance.matches(instance)) o={};
            o.instance.set(instance);
            if (t==33) o.host.set(r+6);
            peer->heard=o.seen=now;
        }
    }
    Copy *ticket(uint64_t id) {
        if (id) for (auto &c:copies) if (c.id==id) return &c;
        return nullptr;
    }
    bool ready(uint64_t id, const uint8_t *mac, uint64_t now) {
        const auto *c=ticket(id);
        if (!c || !recent(now,c->at,copyLife) || c->key!=nan_intake::Queue::keyOf(mac)) return false;
        const auto &p=table[c->index];
        return p.key==c->key && !memcmp(c->dst,p.ip,16) && p.matches(c->owner,c->type,now);
    }
    void published(uint64_t id, uint64_t now) {
        auto *c=ticket(id);
        if (!c || c->sent) return; // A transport replay is still one copy.
        c->sent=now;
        ++log.sent;
        ++log.byPeer[c->index];
    }
    Copy *available(uint64_t key, unsigned type, uint64_t now) {
        Copy *freeRow=nullptr;
        for (auto &c:copies) {
            if (!recent(now,c.sent ? c.sent : c.at,c.sent ? second : copyLife)) {
                if (!freeRow || c.at<freeRow->at) freeRow=&c;
            } else if (c.key==key && c.type==type && c.owner.same(name)) return nullptr;
        }
        return freeRow;
    }
    // Copy one IN question. Unfold compression so no pointer references
    // siblings or known answers. Ethernet II takes the normal unicast
    // AWDL sequence allocator. The stack packet stays read-only.
    template<class Enqueue>
    __attribute__((noinline)) void questions(const uint8_t *raw, unsigned size, uint64_t now, Enqueue enqueue) {
        using namespace awdl_mdns;
        if (size<14 || !(raw[0]&1)) return;
        awdl_data::Body body{};
        const auto form=awdl_data::classify(raw,size,body);
        unsigned off=2;
        if (form>awdl_data::EthernetII || (form==awdl_data::Encapsulated &&
            !awdl_data::decodeBody(raw+body.offset,body.size,off)) || off<2 || body.size<off+60) return;
        const auto *ip=raw+body.offset+off;
        Udp6 u{};
        if (be16(ip-2)!=0x86dd || ip[7]!=255 || be16(ip+8)!=0xfe80 || !toMdnsGroup(ip) ||
            udp6(ip,body.size-off,Port,Port,u)!=Qu::Modified || !be16(ip+46) ||
            udp6Sum(ip,u.udpLength)!=0xffff) return;
        const auto *d=u.dns;
        const unsigned count=be16(d+4);
        if (be16(d+2) || !count || count>QuestionsMost || be16(d+8)) return;
        // Validate the entire question section before committing any copy.
        unsigned at=12;
        for (unsigned i=0; i<count; ++i) {
            at=name.read(d,u.dnsLength,at);
            if (!at || at+4>u.dnsLength || (be16(d+at+2)&0x7fff)!=1) return;
            at+=4;
        }
        log.questions+=count;
        at=12;
        for (unsigned i=0; i<count; ++i) {
            at=name.read(d,u.dnsLength,at);
            const unsigned type=be16(d+at);
            at+=4;
            for (unsigned j=0; j<peers; ++j) {
                const auto &p=table[j];
                if (!p.matches(name,type,now)) continue;
                auto *c=available(p.key,type,now);
                if (!c) { ++log.limited; continue; }
                memcpy(frame,&p.key,6);
                memcpy(frame+6,raw+6,6);
                put(frame+12,0x86dd);
                auto *out=frame+14;
                memcpy(out,ip,48+12);
                memcpy(out+24,p.ip,16);
                put(out+52,1);
                memset(out+54,0,6);
                memcpy(out+60,name.bytes,name.size);
                put(out+60+name.size,type);
                put(out+62+name.size,0x8001);
                const unsigned length=8+12+name.size+4;
                put(out+4,length); put(out+44,length); put(out+46,0);
                const unsigned sum=0xffff-udp6Sum(out,length);
                put(out+46,sum ? sum : 0xffff);
                if (!enqueue(frame,14+40+length,++serial)) continue;
                c->id=serial; c->key=p.key; c->index=j;
                c->at=now; c->sent=0; c->type=type; c->owner=name;
                memcpy(c->src,ip+8,16); memcpy(c->dst,p.ip,16);
                ++log.queued;
            }
        }
    }
    void receive(const uint8_t *mac, const uint8_t *ip, unsigned n, uint64_t now) {
        using namespace awdl_mdns;
        static constexpr uint8_t prefix[8]={0xfe,0x80};
        if (n<40 || ip[0]>>4!=6 || be16(ip+4)>n-40 || memcmp(ip+8,prefix,8) || ip[24]==0xff) return;
        const auto key=nan_intake::Queue::keyOf(mac);
        auto *s=&sources[0];
        for (auto &row:sources) {
            if (row.key==key) { s=&row; break; }
            if (row.at<s->at) s=&row;
        }
        s->key=key;
        s->at=now;
        memcpy(s->ip,ip+8,16);
        auto *p=find(key);
        if (!p || !recent(now,p->heard,lifetime)) return;
        memcpy(p->ip,ip+8,16);
        Udp6 u{};
        if (udp6(ip,n,Port,Port,u)!=Qu::Modified || (u.dns[2]&0xf8)!=0x80 ||
            !be16(ip+46) || udp6Sum(ip,u.udpLength)!=0xffff) return;
        const auto *d=u.dns;
        unsigned at=12, count=be16(d+6)+be16(d+8)+be16(d+10);
        if (be16(d+4)>QuestionsMost || count>64) return;
        for (unsigned i=0; i<be16(d+4); ++i) {
            at=nameEnd(d,u.dnsLength,at);
            if (!at || at+4>u.dnsLength) return;
            at+=4;
        }
        uint64_t last=0;
        bool txt=false, srv=false;
        for (unsigned i=0; i<count; ++i) {
            at=name.read(d,u.dnsLength,at);
            if (!at || at+10>u.dnsLength) return;
            const unsigned type=be16(d+at), cls=be16(d+at+2);
            at+=10+be16(d+at+8);
            if (at>u.dnsLength) return;
            if ((cls&0x7fff)!=1) continue;
            txt|=type==16; srv|=type==33;
            for (const auto &c:copies)
                if (c.key==p->key && c.type==type && recent(now,c.sent,lifetime) && c.sent>last &&
                    !memcmp(c.dst,ip+8,16) && !memcmp(c.src,ip+24,16) && c.owner.same(name)) last=c.sent;
        }
        if (!last) return;
        log.delay[log.answers++%16]=now-last;
        log.txt+=txt; log.srv+=srv;
    }
};
}
