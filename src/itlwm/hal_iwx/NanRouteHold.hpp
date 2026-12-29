// SPDX-License-Identifier: GPL-2.0
// Hold on the route through the peer's station; ItlIwx keeps one Hold and asks it in
// ItlIwxRxBa.inc. An end of the route through the peer's station is a hold, not the
// rest of the boot. The route's queue is the device's: an end leaves it refused, faulted
// or half removed on that device, and only another device (a restart) is known to hold
// nothing of it. So the route may be asked again on another device generation than the
// one it ended on, and not before a time that doubles with every end, from one minute to
// ten. Half an hour without an end starts the time over.
#ifndef NAN_ROUTE_HOLD_HPP
#define NAN_ROUTE_HOLD_HPP
#include <stdint.h>
namespace nan_route {
struct Hold {
    static constexpr uint64_t firstUs=60000000, mostUs=600000000, forgetUs=1800000000;
    bool noted=false;
    uint32_t generation=0;
    uint64_t until=0, holdUs=firstUs, lastEnd=0;
    struct Log { uint64_t ends=0, lifted=0, lastHoldUs=0; } log;
    // The route is seen ended on device generation g. Once per end.
    void note(uint32_t g, uint64_t us) {
        if (noted) return;
        if (lastEnd && us-lastEnd>=forgetUs) holdUs=firstUs;
        noted=true;
        generation=g;
        until=us+holdUs;
        lastEnd=us;
        log.lastHoldUs=holdUs;
        ++log.ends;
        holdUs=holdUs*2>mostUs ? mostUs : holdUs*2;
    }
    // True once per end: on another device than the one it ended on, after the hold.
    // sameDevice: the end left nothing at the device (its queue was refused, so there is
    // none), and the device it ended on may be asked again as well.
    bool lift(uint32_t g, uint64_t us, bool sameDevice=false) {
        note(g,us);
        if ((g==generation && !sameDevice) || us<until) return false;
        noted=false;
        ++log.lifted;
        return true;
    }
};
}
#endif
