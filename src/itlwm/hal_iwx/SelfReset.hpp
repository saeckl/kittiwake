// SPDX-License-Identifier: GPL-2.0
// Holds in place of ends "for the boot". Several states switch a feature off after one
// bad event: a fault of the device during a command, a refusal, a proof that failed. None
// of them may need a reboot. Each is a Hold, after the model of the route's
// (NanRouteHold.hpp): the feature is tried again
// after a time that doubles with every end, and where the device itself kept the cause
// only on another device generation (after a restart of the device). A stretch without an
// end, counted from the end of the last hold, starts the time over.
//
// ItlIwx keeps one Hold per Latch (selfReset), begins and lifts them in
// ItlIwxSelfReset.inc and publishes them all as KGP_BE200_SELF_RESET; the reader prints
// one line per latch that ever ended.
//
// Two threads. The holds are lifted on the receive path, in the work loop's gate. Some
// are begun by a task of NAN, which sends its commands outside the gate, as it writes the
// rest of NAN's state. A hold therefore shows itself (`held`) only when it is whole, so
// that a lift never reads the end of an older hold for a new one.
//
// Troubleshooting. A feature is missing and the reader says "HELD NOW": that is one of
// these. The line gives how often it ended, how often it came back and how long the
// present hold still lasts. Nothing needs to be done. A hold that begins again and again
// names the feature whose command or proof keeps failing, and that feature's own lines
// say why.
#ifndef SELF_RESET_HPP
#define SELF_RESET_HPP
#include <stdint.h>
namespace self_reset {
struct Hold {
    uint64_t firstUs, mostUs, forgetUs;
    bool otherDevice; // the device kept the cause: only a restarted one is asked again
    bool held = false;
    uint32_t generation = 0;
    uint64_t until = 0, holdUs = 0;
    struct Log { uint64_t ends = 0, lifted = 0, lastHoldUs = 0; } log;
    constexpr Hold(uint64_t first, uint64_t most, uint64_t forget, bool device)
        : firstUs(first), mostUs(most), forgetUs(forget), otherDevice(device), holdUs(first) {}
    // The feature ended on device generation g. Counted once per end.
    void begin(uint32_t g, uint64_t us) {
        if (held) return;
        if (log.ends && us >= until && us - until >= forgetUs) holdUs = firstUs;
        generation = g;
        until = us + holdUs;
        log.lastHoldUs = holdUs;
        ++log.ends;
        holdUs = holdUs*2 > mostUs ? mostUs : holdUs*2;
        __atomic_store_n(&held, true, __ATOMIC_RELEASE); // last: the hold is whole now
    }
    // Whether the hold would lift now, without lifting it.
    bool over(uint32_t g, uint64_t us) const {
        return __atomic_load_n(&held, __ATOMIC_ACQUIRE) && us >= until && !(otherDevice && g == generation);
    }
    // True once per end: the hold is over, and the device is another one where that is asked.
    bool lift(uint32_t g, uint64_t us) {
        if (!over(g, us)) return false;
        held = false;
        ++log.lifted;
        return true;
    }
    // The feature came back by another way than this hold (a restart of the device, the
    // next association): the hold is over with it.
    void cameBack() {
        if (!held) return;
        held = false;
        ++log.lifted;
    }
    // The feature ended again in a way that is not tried again after a time: an older hold
    // of it must not bring it back. Not counted as a return.
    void drop() { held = false; }
    // For a state that a model sets by itself, where no hold can be begun: the hold begins
    // when the state is first seen. True once the state may be cleared.
    bool tend(bool ended, uint32_t g, uint64_t us) {
        if (!ended) { cameBack(); return false; }
        begin(g, us);
        return lift(g, us);
    }
    static constexpr unsigned RowWords = 5;
    void row(uint64_t *out) const {
        out[0] = log.ends; out[1] = log.lifted; out[2] = log.lastHoldUs; out[3] = held; out[4] = until;
    }
};
// The order of the published rows and of the reader's names (SELF_RESETS in tools/be200_reader/arm.py).
enum Latch : unsigned {
    NanClosed,        // a device fault during a NAN command
    RxBlockAck,       // block ack towards us refused, silent, or not removable
    PeerRechoice,     // the link's peer could not be exchanged
    RouteBundles,     // a fault with an A-MSDU of the route at the device
    CompletionProof,  // a completion that wrongly stood for the flush
    MacGroupFrames,   // the NAN MAC refused the flag for group frames
    MulticastFilter,  // the device refused the multicast filter
    DataBundles,      // bundles of data: a fault, never acknowledged, or never answered
    BundleStep,       // the step of bundles fell and was locked there
    ReceivePath,      // the private receive path latched for a deadline, a session, an address or memory
    NanStart,         // a start step of NAN refused without a fault
    NanLinkStart,     // a start step of the NAN link refused without a fault
    ContextRemoval,   // a fault while NAN's channel contexts were removed
    Latches
};
static constexpr uint64_t Second = 1000000, Minute = 60*Second, Hour = 60*Minute;
struct Holds {
    //                 first       most       forget     another device
    Hold of[Latches] = {
        {Minute,       Hour,      2*Hour,    true},   // NanClosed
        {Minute,       10*Minute, 30*Minute, false},  // RxBlockAck
        {Minute,       10*Minute, 30*Minute, false},  // PeerRechoice
        {Minute,       10*Minute, 30*Minute, false},  // RouteBundles
        {10*Minute,    2*Hour,    4*Hour,    true},   // CompletionProof
        {Hour,         Hour,      2*Hour,    false},  // MacGroupFrames
        {Hour,         Hour,      2*Hour,    false},  // MulticastFilter
        {10*Minute,    Hour,      2*Hour,    false},  // DataBundles
        {10*Minute,    Hour,      2*Hour,    false},  // BundleStep
        {Minute,       10*Minute, 30*Minute, false},  // ReceivePath
        {10*Second,    10*Minute, 30*Minute, false},  // NanStart
        {10*Second,    10*Minute, 30*Minute, false},  // NanLinkStart
        {10*Minute,    Hour,      2*Hour,    false},  // ContextRemoval
    };
    Hold &operator[](Latch latch) { return of[latch]; }
    // The published record: the time now, then one row per latch.
    static constexpr unsigned Words = 1 + Latches*Hold::RowWords;
    void record(uint64_t us, uint64_t *out) const {
        out[0] = us;
        for (unsigned i = 0; i < Latches; ++i) of[i].row(out + 1 + i*Hold::RowWords);
    }
};
}
#endif
