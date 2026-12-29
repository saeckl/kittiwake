// SPDX-License-Identifier: GPL-2.0
// Record of the first boot exchange on the AWDL interface.
// Boot keeps up to 96 rows of lifecycle events and ioctl GETs and SETs until the first
// successful sync enable (SET 117 with value 1). From then on it only counts the enables
// and times the first one after each interface up.
// AirportItlwm::bootNote() feeds it and publishes it as the property AWDLBootSync.
#pragma once
#include <stdint.h>
#include "AwdlLifecycle.hpp"

namespace awdl {
struct Boot {
    enum Kind : unsigned { Attach, Registered, Up, Down, LinkPost, Detach, Get, Set,
                           FamilyGet, FamilySet, StationUp, StationDown };
    struct Row {
        uint64_t ns, kind, state, number, result, value;
    };
    static constexpr unsigned limit = 96;
    uint64_t version = 1, ups = 0, upNs = 0, enabled = 0, outsideUp = 0;
    uint64_t afterUp = 0, firstDelayNs = 0, used = 0, dropped = 0;
    Row rows[limit]{};

    // The controller gate serializes these callbacks. Never pair a SET with
    // an earlier interface or count an enable during construction as latency.
    // Returns true when the caller should publish the record again.
    bool note(uint64_t ns, State state, Kind kind, unsigned number = 0,
              unsigned result = 0, uint64_t value = 0) {
        const bool sync = kind == Set && number == 117 && !result && value == 1;
        if (kind == Up) {
            ++ups;
            upNs = ns;
            afterUp = firstDelayNs = 0;
        } else if (kind == Down || kind == Detach) upNs = 0;
        if (!enabled) {
            if (used < limit) rows[used++] = {ns,kind,unsigned(state),number,result,value};
            else ++dropped;
        }
        if (sync) {
            ++enabled;
            if (state != State::Up || !upNs || ns < upNs) ++outsideUp;
            else if (!afterUp++) firstDelayNs = ns-upNs;
        }
        return !enabled || sync || kind == Up || kind == Down || kind == Detach;
    }
};
static_assert(sizeof(Boot) == (9+6*Boot::limit)*8, "boot record layout");
}
