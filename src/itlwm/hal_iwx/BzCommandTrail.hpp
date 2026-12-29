// SPDX-License-Identifier: GPL-2.0
// What the fault record keeps about the time before a fault of the device: the last
// commands given to it, and the join of the station that was under way. ItlIwx notes
// every command in iwx_send_cmd and every join in iwx_bz_port_auth; bzC107FaultCapture
// copies both out. The reader (tools/be200_reader/faults.py) prints them.
//
// Troubleshooting. A fault that comes while the station leaves or joins is read from
// this: which commands of the teardown and of the join were the last, whether each one
// added, changed or removed its object, and whether the driver waited for its answer.
// A command that was not waited for can be the cause of a fault that is noticed only
// after a later command was sent.
#ifndef BZ_COMMAND_TRAIL_HPP
#define BZ_COMMAND_TRAIL_HPP
#include <stdint.h>
namespace bz_trail {
// The commands whose first eight octets are ids and an action, and nothing else. Of every
// other command only the number and the time are kept: a command may begin with an
// address or with a peer's data, and neither belongs in a published record.
constexpr bool beginsWithIdsOnly(uint32_t code) {
    switch (code & 0xffff) {
    case 0x108: // channel context: id, action
    case 0x305: // session protection: id, action
    case 0x308: // MAC configuration: id, action
    case 0x309: // link configuration: action, link
    case 0x30a: // station configuration: station, link
    case 0x30c: // station removal: station
    case 0x50f: // rate management: stations, channel context
    case 0x517: // queue configuration: operation, stations
        return true;
    default:
        return false;
    }
}
struct CommandTrail {
    static constexpr unsigned Depth = 32, WordsPerCommand = 2;
    static constexpr uint64_t NotWaitedFor = 1ull << 16;
    static constexpr unsigned TimeShift = 24; // 40 bits of microseconds: enough for twelve days
    uint64_t sent[Depth] = {}, head[Depth] = {};
    // `count` commands were noted before this one. `firstOctets` are the command's first
    // eight octets as sent: for most commands the action and the id of its object.
    void note(uint32_t count, uint64_t us, uint32_t code, bool waitedFor, uint64_t firstOctets) {
        sent[count % Depth] = us << TimeShift | (waitedFor ? 0 : NotWaitedFor) | (code & 0xffff);
        head[count % Depth] = beginsWithIdsOnly(code) ? firstOctets : 0;
    }
    // Oldest first, two words a command; `count` commands were noted so far.
    void copy(uint32_t count, uint64_t *out) const {
        for (unsigned i = 0; i < Depth; ++i) {
            out[WordsPerCommand*i] = sent[(count+i) % Depth];
            out[WordsPerCommand*i+1] = head[(count+i) % Depth];
        }
    }
};
/* The station's newest join: from which channel to which, and in which 802.11 state it
 * began. A join that begins in the run state is a roam. */
struct JoinNote {
    enum Context : unsigned { StationContext = 1, NanLinkContext = 2, SixContext = 4 };
    uint64_t joins = 0, atUs = 0;
    uint16_t fromChannel = 0, toChannel = 0;
    uint8_t fromState = 0;
    void begin(uint64_t us, unsigned from, unsigned to, unsigned state) {
        ++joins;
        atUs = us;
        fromChannel = uint16_t(from);
        toChannel = uint16_t(to);
        fromState = uint8_t(state);
    }
    // One word of the fault record. `contexts`: which channel contexts the device holds now.
    uint64_t word(unsigned contexts) const {
        return uint64_t(fromChannel) | uint64_t(toChannel) << 16 | uint64_t(fromState) << 32 | uint64_t(contexts & 7) << 40;
    }
};
static constexpr unsigned FaultTrailWords = CommandTrail::Depth*CommandTrail::WordsPerCommand + 4;
}
#endif
