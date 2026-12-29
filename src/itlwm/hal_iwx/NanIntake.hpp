// SPDX-License-Identifier: GPL-2.0
// Intake of outbound packets from the network stack: one FIFO whose credits stay taken
// until a packet's final disposition. Credits counts the held packets per destination in a
// trie of twelve nibbles. Ring holds the packets, refuses an offer with a counted reason and
// stamps each packet with the delay clock of its destination and the gaps between the
// stack's calls. Used by the data transmit path in ItlIwxAwdlSession.inc; ItlIwxNanTiming.inc
// samples the Record; NanResolve.hpp includes it.
#pragma once
#include "NanBulk.hpp"
// Interval totals travel with each packet through the FIFO.
#include "NanPause.hpp"

namespace nan_intake {
using Queue = awdl_data::TxQueue<unsigned>;
enum Refusal : unsigned { Closed, Size, Copy, Full, Bytes, Destination, Reasons };
struct Record {
    uint64_t version = 1, calls = 0, maximum = 0, overMs = 0, histogram[7]{};
    uint64_t depth = 0, peak = 0, drops = 0, refused[Reasons]{};
    uint64_t held = 0, bytes = 0, retired = 0, rejected = 0;
    void elapsed(uint64_t ns) {
        ++calls;
        if (ns > maximum) maximum = ns;
        overMs += ns > 1000000;
        ++histogram[ns <= 1000 ? 0 : ns <= 5000 ? 1 : ns <= 10000 ? 2 :
                    ns <= 50000 ? 3 : ns <= 100000 ? 4 : ns <= 1000000 ? 5 : 6];
    }
    bool refuse(Refusal reason) {
        ++drops;
        ++refused[reason];
        return false;
    }
};
static_assert(sizeof(Record) == 24*8, "intake reader ABI");

// Twelve nibbles per destination. No collision chains, peer lookup or scan
// for a free row. A new path needs at most twelve nodes per held packet.
struct Credits {
    struct Node { uint16_t child[16]{}, held = 0, pending = 0; };
    static_assert(12*Queue::capacity < 65535, "credit index");
    Node nodes[1+12*Queue::capacity]{};
    unsigned next = 1;
    uint16_t recycled = 0;

    Node &reserve(uint64_t key) {
        unsigned i = 0;
        for (unsigned n=0; n<12; ++n, key >>= 4) {
            auto &edge = nodes[i].child[key&15];
            if (!edge) {
                if (recycled) {
                    edge = recycled;
                    recycled = nodes[edge].pending;
                    nodes[edge].pending = 0;
                } else edge = next++;
            }
            i = edge;
            ++nodes[i].held;
        }
        return nodes[i];
    }
    void release(uint64_t key) {
        unsigned i = 0;
        for (unsigned n=0; n<12; ++n, key >>= 4) {
            auto &edge = nodes[i].child[key&15];
            i = edge;
            if (!--nodes[i].held) {
                edge = 0;
                // Reuse the now empty pending count as the free link.
                nodes[i].pending = recycled;
                recycled = i;
            }
        }
    }
};

struct Packet {
    uint64_t at, key, token, service;
    unsigned size;
    nan_pause::Gaps intervals;
    Credits::Node *owner;
    // A copy owns separate destination credit.
    uint64_t resolveId;
    uint8_t raw[awdl_tx::maxMpdu];
};
struct Ring {
    Packet packets[Queue::capacity]{};
    unsigned head = 0;
    bool open = false;
    nan_pause::Clock calls{};
    nan_pause::Closed closed{};
    nan_pause::Closure reason = nan_pause::BeforeArm;
    Credits credits{};
    Record log{};
    struct Clock { uint64_t key; nan_bulk::Delay delay; } clocks[32]{};

    // Charge the same group destination that the worker will put on air.
    // Keep the original header for the stack form and flow counters.
    static uint64_t destination(uint8_t *raw, unsigned size) {
        const auto original = Queue::keyOf(raw);
        if (!(raw[0]&1)) return original;
        awdl_data::Body body{};
        const auto form = awdl_data::classify(raw,size,body);
        if (form == awdl_data::EthernetII) awdl_data::groupMapV6(raw,size);
        if (form == awdl_data::Encapsulated) awdl_data::groupEncapsulated(raw,size,body,0);
        const auto key = Queue::keyOf(raw);
        memcpy(raw,&original,6);
        return key;
    }
    template<class CopyIn>
    bool offer(size_t size, uint64_t now, CopyIn copy, uint64_t resolveId=0, bool ownRepeat=false) {
        // The pace of the stack's calls is measured on the stack's calls
        // alone, not on a question of the resolver or a repeat of the host's own answer.
        const bool stackCall = !resolveId && !ownRepeat;
        if (stackCall) calls.tick(now);
        if (!open) closed.drop(reason,now);
        if (!open) return log.refuse(Closed);
        if (size < 14 || size > sizeof(Packet::raw)) return log.refuse(Size);
        if (log.held == Queue::capacity) return log.refuse(Full);
        if (size > Queue::byteLimit-log.bytes) return log.refuse(Bytes);
        auto &p = packets[(head+log.depth)%Queue::capacity];
        if (!copy(p.raw)) return log.refuse(Copy);
        p.key = destination(p.raw,unsigned(size));
        auto &owner = credits.reserve(p.key);
        if (owner.held > Queue::destinationLimit) {
            credits.release(p.key);
            return log.refuse(Destination);
        }
        p.owner = &owner;
        ++owner.pending;
        p.size = unsigned(size);
        p.at = now;
        p.intervals = stackCall ? calls.gaps : nan_pause::Gaps{};
        if (stackCall) calls.gaps = {};
        p.resolveId = resolveId;
        p.token = p.service = 0;
        for (const auto &c : clocks) if (c.delay.token && c.key == p.key) {
            p.token = c.delay.token;
            p.service = c.delay.clock(now);
            break;
        }
        ++log.held;
        log.bytes += size;
        if (++log.depth > log.peak) log.peak = log.depth;
        return true;
    }
    void publish(uint64_t key, uint64_t token, const nan_bulk::Delay &delay) {
        for (auto &c : clocks) if (c.key == key) c.delay.token = 0;
        clocks[token%32] = {key,delay};
    }
    // A single gated consumer borrows the front until finish. Producers
    // cannot reuse that storage even while the consumer is off lock.
    Packet *front() { return log.depth ? &packets[head] : nullptr; }
    void finish(bool admitted, bool retiring) {
        const auto &p = packets[head];
        --p.owner->pending;
        --log.depth;
        head = (head+1)%Queue::capacity;
        if (!admitted) {
            if (retiring) ++log.retired;
            else ++log.rejected;
            release(p.key,p.size);
        }
    }
    void release(uint64_t key, unsigned size) {
        credits.release(key);
        --log.held;
        log.bytes -= size;
    }
};
}
