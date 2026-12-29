// SPDX-License-Identifier: GPL-2.0
// Identify output without inspecting an opaque caller or packet.
// Holds the source of an outgoing packet (station interface, AWDL interface or unknown),
// a helper that consumes and disposes of a packet from the AWDL interface, and saturating
// per-source packet counters. AirportItlwm::outputPacket() and outputFrom() use it.
#pragma once
#include <stdint.h>

namespace awdl {
enum class OutputSource { Station, Awdl, Unknown };

inline OutputSource outputSource(const void *sender, const void *station, const void *awdl)
{
    if (sender && sender == awdl) return OutputSource::Awdl;
    if (sender && sender == station) return OutputSource::Station;
    return OutputSource::Unknown;
}

// One push hands over one packet (possibly a chain of mbuf fragments).
template<class Packet, class Dispose>
bool consumeAwdlOutput(OutputSource source, Packet packet, Dispose dispose)
{
    if (source != OutputSource::Awdl) return false;
    if (packet) dispose(packet);
    return true;
}

struct OutputCounts {
    uint32_t packets[3] = {};
    void add(OutputSource source, uint32_t count)
    {
        auto *slot = &packets[static_cast<unsigned>(source)];
        auto old = __atomic_load_n(slot, __ATOMIC_RELAXED);
        while (old != UINT32_MAX) {
            auto next = count > UINT32_MAX - old ? UINT32_MAX : old + count;
            if (__atomic_compare_exchange_n(slot, &old, next, false,
                    __ATOMIC_RELAXED, __ATOMIC_RELAXED)) break;
        }
    }
};
}
