// SPDX-License-Identifier: GPL-2.0
// Duplicates on the data route. Tx keeps each route MPDU to one handoff to the firmware and
// counts the repeats it refuses. Cache recognises a short QoS data frame that is received a
// second time. Record is the snapshot of both for the reader. Used by AwdlDataInput.hpp,
// the receive path in ItlIwxAwdlSession.inc and the transmit completion in ItlIwxArm.inc.
#pragma once
#include <stdint.h>
#include <string.h>

namespace nan_duplicates {
// TX v10 has no documented host sequence override. A second publication
// can change the SN even on the original station. A flush without tries
// does not prove that the MPDU never reached the peer. Keep retries
// inside the original device command, including for a train tail.
struct Tx {
    uint64_t blocked[2][4]{}, packets[2]{};
    // Count only actual vetoes and the stack packets they hold.
    void block(bool x, unsigned outcome, unsigned parked) {
        if (parked && outcome<4) {
            ++blocked[x][outcome];
            packets[x] += parked;
        }
    }
    bool requeue(bool x, unsigned outcome, bool candidate, unsigned parked) {
        if (candidate) block(x,outcome,parked);
        return false;
    }
};

struct Record {
    uint64_t version = 1;
    Tx tx{};
    uint64_t sameRise = 0, otherChannel = 0, otherContext = 0, retryLater = 0;
    uint64_t duplicates = 0, full = 0, peak = 0, capacity = 0;
};
static_assert(sizeof(Record)==19*8,"duplicate snapshot");

// Only cache short, admitted, unordered QoS returns. The caller has
// checked the receiver, peer and network. A collision, a large packet
// or a BA descriptor falls through to the normal validation path.
// No packet bytes or peer identifiers enter the exported record.
struct Cache {
    struct Key {
        uint64_t epoch, peerGeneration, now;
        uint32_t gp2;
        unsigned sn, tid, part, channel, context;
        bool retry;
        unsigned index() const { return (sn*17+tid*7+part)%256; }
    };
    struct Entry {
        Key key;
        unsigned size;
        uint8_t bytes[512];
    } entries[256]{};
    Record log{};
    bool duplicate(const Key &k, const uint8_t *body, unsigned size) {
        const auto &e = entries[k.index()];
        const auto &a = e.key;
        if (!a.now || k.epoch!=a.epoch || k.peerGeneration!=a.peerGeneration ||
            k.now<a.now || k.now-a.now>=100000000 ||
            a.sn!=k.sn || a.tid!=k.tid || a.part!=k.part || size!=e.size ||
            (a.gp2!=k.gp2 && !k.retry) || memcmp(body,e.bytes,size)) return false;
        if (a.gp2==k.gp2) {
            ++log.sameRise;
            log.otherChannel += k.channel!=a.channel;
            log.otherContext += k.context!=a.context;
        } else ++log.retryLater;
        return true;
    }
    void admit(const Key &k, const uint8_t *body, unsigned size) {
        auto &e = entries[k.index()];
        if (size>sizeof(e.bytes)) return;
        e.key = k;
        e.size = size;
        memcpy(e.bytes,body,size);
    }
    void failed(unsigned index, uint64_t stamp) {
        if (index<256 && entries[index].key.now==stamp) entries[index].key.now = 0;
    }
};
}
