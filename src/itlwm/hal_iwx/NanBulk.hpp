// SPDX-License-Identifier: GPL-2.0
// Bulk data toward a peer: delay control and passive counters. Delay keeps a service clock
// per recipient and says when a waiting packet is due for a congestion mark. Meter follows
// one run of one UDP port pair and counts bytes, marks, drops, waiting times and received
// frames per slot class (own channel, other primary X, unreachable, unknown). Used by the
// data transmit path in ItlIwxAwdlSession.inc, the receive timing in ItlIwxNanTiming.inc and
// NanIntake.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlDataTx.hpp"
#include "NanBlock.hpp"

namespace nan_bulk {
constexpr uint64_t eaw = nan_block::slotUs*1000ull, cycle = 16*eaw;

// Advance only between closely spaced first
// publications. Freeze both clocks over gaps, including planned absence.
// At enqueue, exclude the open interval so it cannot predate the packet.
struct Delay {
    static constexpr uint64_t target = 32000000, spacing = 8000000, gap = 2000000;
    uint64_t token = 0, last = 0, service = 0, since = 0, marked = 0;
    bool high = false;
    uint64_t clock(uint64_t now) const {
        return service + (last && now > last && now-last <= gap ? now-last : 0);
    }
    uint64_t enter(uint64_t id, uint64_t now) {
        if (token != id) { *this = {}; token = id; }
        return clock(now);
    }
    bool due(uint64_t id, uint64_t at, uint64_t now) const {
        const auto t = clock(now);
        return token && token == id && high && now >= last && now-last <= gap &&
            t >= since+eaw && t > at+target && (!marked || now >= marked+spacing);
    }
    void sent(uint64_t id, uint64_t at, uint64_t now, bool ce, bool drained) {
        if (!id || id != token || now < last) return;
        service = clock(now);
        last = drained ? 0 : now;
        if (drained || service <= at+target) high = false;
        else if (!high) { high = true; since = service; }
        if (ce) marked = now;
    }
};

// Only complete, directly encapsulated IPv6 UDP. Keep the port pair private.
inline uint32_t ports(const uint8_t *ip, unsigned n, bool reverse = false) {
    if (n < 48 || ip[0]>>4 != 6 || ip[6] != 17 ||
        (unsigned(ip[4])<<8 | ip[5]) != n-40 || (unsigned(ip[44])<<8 | ip[45]) != n-40) return 0;
    const unsigned src = unsigned(ip[40])<<8 | ip[41], dst = unsigned(ip[42])<<8 | ip[43];
    return reverse ? (dst<<16 | src) : (src<<16 | dst);
}
inline uint32_t outbound(const uint8_t *f, awdl_data::Form form, awdl_data::Body body) {
    if ((f[0]&1) || form > awdl_data::EthernetII) return 0;
    const auto *b = f+body.offset;
    unsigned off = 2;
    if (form == awdl_data::Encapsulated && !awdl_data::decodeBody(b,body.size,off)) return 0;
    if (body.size < off || b[off-2] != 0x86 || b[off-1] != 0xdd) return 0;
    return ports(b+off,body.size-off);
}

enum Class : unsigned { Own, X, Unreachable, Unknown, Classes };
inline Class classify(unsigned ch, unsigned primary) {
    const unsigned link = awdl_link::channel();
    if (ch == link) return Own;
    // A joined primary outside the link's block counts as X as well: 149 beside a link on
    // 44, and 36 to 48 beside a link on 149.
    if (awdl_link::second(link,primary) && !nan_block::covers(link,80,primary)) return ch==primary ? X : Unreachable;
    if (!nan_block::covers(link,80,primary) || primary == link) return Unknown;
    if (ch == primary) return X;
    return nan_block::covers(link,80,ch) ? Unknown : Unreachable;
}
template<class Track>
inline Class slot(const Track *t, unsigned primary, uint64_t host, uint32_t stamp, bool air) {
    if (!t || !t->a.channelsKnown || host < t->seen) return Unknown;
    if (!air) stamp = t->gp2+uint32_t((host-t->seen)/1000);
    const auto i = t->timelineSlot(stamp,host);
    return i < 16 ? classify(t->channels[i],primary) : Unknown;
}
// 2 ms bins through 512 ms, then 16 ms through 3072 ms, then overflow.
constexpr unsigned bins = 417;
inline unsigned bin(uint64_t ns) {
    const auto ms = ns/1000000;
    return ms < 512 ? unsigned(ms/2) : ms < 3072 ? 256+unsigned((ms-512)/16) : bins-1;
}
struct Rx {
    uint64_t udp = 0, legacy44 = 0, legacyX = 0, wideData = 0;
};
struct Row {
    Rx rx{};
    uint64_t bytes = 0, marks = 0, drops = 0, expired = 0, waits[bins]{};
};
struct Record {
    uint64_t version = 1, run = 0, start = 0, last = 0, primary = 0;
    Row row[Classes]{};
};
static_assert(sizeof(Record) == (5+Classes*(8+bins))*8, "bulk reader ABI");

struct Meter {
    Record log{};
    Rx live[Classes]{};
    uint64_t token = 0;
    static constexpr uint64_t horizon = KGP_BE200_NAN_SOJOURN == 2 ? 180000000000ull : 5000000000ull;
    uint32_t pair = 0, joined = 0, txGp2 = 0;
    bool active(uint64_t id, uint64_t ns) const {
        return token && token == id && ns >= log.last && ns-log.last <= horizon;
    }
    // A new run needs a bulk-sized packet. Commit RX only between the
    // first and last outbound events, excluding discovery and the idle tail.
    // Heavy says the peers' data arrives in bulk; then a small packet of ours,
    // an acknowledgement, begins a run as a large one does.
    uint64_t offer(uint64_t id, uint32_t flow, unsigned bytes, uint64_t ns, unsigned primary, bool heavy) {
        if (heavy && bytes < 1000) bytes = 1000;
        if (!id || !flow) return 0;
        // X outlives the last packet of a run by three cycles.
        const auto idle = 3*cycle+50000000ull;
        if (!token || (ns >= log.last && ns-log.last > idle && bytes >= 1000)) {
            if (bytes < 1000) return 0;
            const auto next = log.run+1;
            memset(&log,0,sizeof(log));
            memset(live,0,sizeof(live));
            log.version = 1;
            log.run = next;
            log.start = ns;
            log.primary = primary;
            token = id;
            pair = flow;
        }
        if (id != token || flow != pair || log.primary != primary) return 0;
        advance(ns);
        return log.run;
    }
    void advance(uint64_t ns) {
        if (ns < log.last) return;
        log.last = ns;
        for (unsigned i=0; i<Classes; ++i) log.row[i].rx = live[i];
    }
    void receive(Class k, uint64_t Rx::*field) {
        ++(live[k].*field);
        log.row[k].rx = live[k];
    }
    void sent(uint64_t run, Class k, unsigned bytes, uint64_t at, uint64_t ns, bool ce) {
        if (!run || run != log.run || ns < at) return;
        advance(ns);
        auto &r = log.row[k];
        r.bytes += bytes;
        r.marks += ce;
        ++r.waits[bin(ns-at)];
    }
    void drop(uint64_t run, Class k, uint64_t ns, bool expired) {
        if (!run || run != log.run) return;
        advance(ns);
        ++log.row[k].drops;
        log.row[k].expired += expired;
    }
};
}
