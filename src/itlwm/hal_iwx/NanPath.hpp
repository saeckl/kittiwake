// SPDX-License-Identifier: GPL-2.0
// Path of one bulk run through the driver, for the reader. A Receipt follows a received
// frame from the hardware to its handoff or drop and counts every stage in the Ledger.
// Path records the arrivals of outbound packets per time bucket, the queue peaks and the
// retry ordinals. Signal keeps the peer's signal strength, its rate and the last 64
// acknowledgement results. Used by the receive path (ItlIwxRxBa.inc, ItlIwxAwdlSession.inc,
// ItlIwxNanTiming.inc) and by ItlIwx.hpp, which reach it through AwdlDataInput.hpp.
#pragma once
#include <stdint.h>
#include <string.h>

namespace nan_path {
enum Stage : unsigned { Hardware, Reorder, Bypass, Released, Admitted, Handed,
                        IngressDrop, BaDrop, QueueDrop, HandoffDrop, Stages };
struct Counts {
    uint64_t peer[Stages]{}, udp[Stages]{};
};
// The RX gate owns this ledger, including deferred releases and teardown.
// No pointer, token or port pair enters the exported record.
struct Ledger {
    uint64_t run = 0, last = 0;
    Counts total{}, tail{};
    void select(uint64_t id) {
        if (run != id) { *this = {}; run = id; }
    }
};
struct Receipt {
    Ledger *ledger = nullptr;
    uint64_t run = 0;
    bool udp = false;
    // RX descriptor evidence travels through BA release. These fields fill what were
    // seven bytes of padding.
    uint8_t channel=0, mask=0, windowPhase=0;
    uint32_t gp2=0;
    void note(Stage k) const {
        if (!ledger || ledger->run != run) return;
        ++ledger->total.peer[k];
        ++ledger->tail.peer[k];
        if (udp) { ++ledger->total.udp[k]; ++ledger->tail.udp[k]; }
    }
    Receipt take() {
        const auto copy = *this;
        *this = {};
        return copy;
    }
};

constexpr unsigned bins = 256, retries = 128;
struct Record {
    uint64_t version = 1, run = 0, now = 0, offer = 0, tx = 0, rx = 0;
    uint64_t depth = 0, bytes = 0, reserved = 0, parked = 0, input = 0;
    uint64_t peak = 0, peakBytes = 0, peakPeer = 0;
    uint64_t bucket = 0, peak10 = 0, arrivals[bins]{};
    uint64_t repeated = 0, ordinal[retries]{};
    uint64_t ack = 0, lost = 0, samples = 0, successes = 0, qualityAt = 0;
    uint64_t energy = 0, rate = 0, rssiGets = 0, rateGets = 0;
    uint64_t heard = 0, lqm = 0;
    Counts total{}, tail{};
};
static_assert(sizeof(Record) == (28+bins+retries+4*Stages)*8,"path reader ABI");

struct Signal {
    uint64_t token = 0, heard = 0, reported = 0, history = 0, qualityAt = 0;
    unsigned energy = 0, rate = 0, samples = 0;
    static constexpr uint64_t fresh = 2000000000;
    void select(uint64_t id) {
        if (id != token) { *this = {}; token = id; }
    }
    void heardAt(uint64_t now, unsigned a, unsigned b) {
        energy = !a || (b && b < a) ? b : a;
        heard = now;
    }
    void end(uint64_t now, bool ack, bool lost, unsigned mbps) {
        if (!ack && !lost) return;
        if (now < qualityAt || now-qualityAt > fresh) history = samples = 0;
        qualityAt = now;
        history = (history<<1) | unsigned(ack);
        if (samples < 64) ++samples;
        rate = mbps;
        reported = now;
    }
    static bool valid(uint64_t at, uint64_t now) { return at && now >= at && now-at <= fresh; }
    unsigned rssi(uint64_t now) const { return valid(heard,now) && energy < 128 ? energy : 0; }
    unsigned mbps(uint64_t now) const { return valid(reported,now) ? rate : 0; }
};

struct Path {
    Record log{};
    Signal signal{};
    uint64_t rssiGets = 0, rateGets = 0;
    void arrive(uint64_t run, uint64_t now) {
        if (!run) return;
        if (run != log.run) {
            memset(&log,0,sizeof(log));
            log.version = 1;
            log.run = run;
        }
        log.offer = now;
        const auto b = now/10000000;
        if (b != log.bucket) {
            if (b-log.bucket >= bins) memset(log.arrivals,0,sizeof(log.arrivals));
            else while (log.bucket < b) log.arrivals[++log.bucket%bins] = 0;
            log.bucket = b;
        }
        const auto count = ++log.arrivals[b%bins];
        if (count > log.peak10) log.peak10 = count;
    }
    void queued(unsigned depth, unsigned bytes, unsigned peer) {
        if (depth > log.peak) log.peak = depth;
        if (bytes > log.peakBytes) log.peakBytes = bytes;
        if (peer > log.peakPeer) log.peakPeer = peer;
    }
    void retry(uint64_t run, uint32_t ordinal) {
        if (run && run == log.run) log.ordinal[log.repeated++%retries] = ordinal;
    }
    void snapshot(const Ledger &rx, uint64_t now) {
        log.now = now;
        if (rx.run == log.run) {
            log.rx = rx.last;
            log.total = rx.total;
            log.tail = rx.tail;
        }
        log.energy = signal.rssi(now);
        log.rate = signal.mbps(now);
        log.samples = signal.samples;
        log.successes = __builtin_popcountll(signal.history);
        log.qualityAt = signal.qualityAt;
        log.lqm = log.samples ? 100*log.successes/log.samples : 0;
        log.rssiGets = rssiGets;
        log.rateGets = rateGets;
    }
};
}
