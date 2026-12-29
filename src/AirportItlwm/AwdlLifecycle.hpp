// SPDX-License-Identifier: GPL-2.0
// Host-testable administrative state of one AWDL interface.
// Holds the states, the events, the transition function next(), the admission test
// acceptsRequest() and the state names. AirportItlwm uses it for the interface
// lifecycle (AirportAWDL.cpp) and for request admission (AirportVirtualIOCTL.cpp).
#pragma once

namespace awdl {
enum class State { Absent, Attaching, Down, Enabling, Up, Disabling, Removing };
enum class Event { Attach, Attached, Enable, Enabled, Disable, Disabled, Remove, Detached };

// Only CREATE's reserved object may request data before attach.
inline bool acceptsRequest(State state, bool stopping, const void *target,
                           const void *constructing, const void *attached)
{
    if (stopping || !target || state == State::Removing) return false;
    if (state == State::Absent || state == State::Attaching) return target == constructing;
    return target == attached;
}

// The controller workloop serializes transitions. Transitional states reserve
// the operation across synchronous, potentially reentrant framework callbacks.
inline State next(State state, Event event)
{
    switch (event) {
        case Event::Attach:   return state == State::Absent ? State::Attaching : state;
        case Event::Attached: return state == State::Attaching ? State::Down : state;
        case Event::Enable:   return state == State::Down ? State::Enabling : state;
        case Event::Enabled:  return state == State::Enabling ? State::Up : state;
        case Event::Disable:  return state == State::Up ? State::Disabling : state;
        case Event::Disabled: return state == State::Disabling ? State::Down : state;
        case Event::Remove:   return state == State::Down || state == State::Up ? State::Removing : state;
        case Event::Detached: return State::Absent;
    }
    return state;
}

inline const char *name(State state)
{
    switch (state) {
        case State::Absent: return "absent";
        case State::Attaching: return "attaching";
        case State::Down: return "down";
        case State::Enabling: return "enabling";
        case State::Up: return "up";
        case State::Disabling: return "disabling";
        case State::Removing: return "removing";
    }
    return "unknown";
}
}
