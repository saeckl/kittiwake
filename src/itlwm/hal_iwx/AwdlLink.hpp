// SPDX-License-Identifier: GPL-2.0
// The channel of the AWDL link, chosen while the driver runs.
// Where the firmware's regulatory profile makes 44 a channel to send on only beside a
// station in 36 to 48 (0xf61 under DE), the family plans AWDL on 44 and the link is on 44.
// Where the profile releases 149 for sending (ACTIVE, 0x0f4b under US) the family plans
// AWDL on 149 beside a station outside 36 to 48, and the link follows it there.
// The channel is one value for the whole driver. It changes only while the link is idle
// and no arm stands (ItlIwx::nanLinkChannelAdopt); everything else reads it.
// Holds the channel, the rules that follow from it alone (which station channels the link
// stands beside, which of them a second primary may run on), and the words a frame names
// it with. The rules that need the profile are in AwdlChannels.hpp (Profile::linkChannel).
// Included by AwdlParts.hpp, so by every file of the AWDL path.
//
// The alias, a trial behind an administrator's key that is off after every start. Under a
// profile like DE's the family never plans 149, though the profile releases it for
// sending, and with the station outside 36 to 48 nothing is left to send on. With the key
// the family is shown 44 in the channel list for such a station, plans it, and the radio
// does on 149 what the family means for 44. channel() stays what the family says; wire()
// is where the radio is. Two places turn one into the other in AWDL action frames: the
// receive entry and the transmit command (swapFrame, swapTlvs). The firmware's commands,
// its receive channel and the profile's rules read wire(); everything that reads the
// family's plan or a frame reads channel(). Peers under DE name 149 in one slot of
// sixteen and keep their own plans when they hear ours.
//
// The alias on 6, a second trial behind a second key. Every Apple device names channel 6
// in one slot of sixteen. With the key the link is on 6 at 20 MHz (aliasWire), the plan
// holds every slot (NanPlan.hpp, Shape::trial), and the sequence in our frames names 149
// in as many slots as a third key says (list149): slots in which the radio is NOT on 149.
// On the family's side its 44 and the peers' 6 change places, so the family sees no slot
// in common with a peer and plans no data path.
//
// Troubleshooting. The reader prints the channel, the choice and its reason ("link
// channel"). A link that stays on 44 under a profile that releases 149: the family's plan
// does not name 149, or names 44 as well; the reader prints the plan.
#pragma once
#include <stdint.h>

#include <stddef.h>
#include <stdint.h>
namespace awdl_link {
constexpr unsigned lower = 44, upper = 149;
// The one value of each. In the kext they are defined once, in the HAL's unit
// (ItlIwx.cpp): as statics of inline functions every unit of the kext would have a copy
// of its own, and the report's unit (AirportAWDL.cpp) would not see what the link holds.
#ifdef KERNEL
uint8_t &now();
bool &aliasNow();
uint8_t &aliasWireNow();
#else
inline uint8_t &now() { static uint8_t ch = 44; return ch; }
inline bool &aliasNow() { static bool on = false; return on; }
inline uint8_t &aliasWireNow() { static uint8_t ch = 149; return ch; }
#endif
inline unsigned channel() { return now(); }
constexpr unsigned frequency(unsigned ch) { return ch <= 14 ? 2407 + 5*ch : 5000 + 5*ch; }
inline unsigned frequency() { return frequency(channel()); }
// The alias: the family's 44 is 149 on the air. Taken with the channel, at the start of the link.
inline bool alias() { return aliasNow(); }
// The alias's channel on the air: 149, or 6. Taken with the alias.
constexpr unsigned social = 6;
inline unsigned aliasWire() { return aliasWireNow(); }
// The slots of sixteen in which our sequence names 149 while the alias is on 6. Read where
// a frame leaves; it may change at any time.
// Where the radio is.
inline unsigned wire() { return alias() ? aliasWire() : channel(); }
// A channel the device received on, as the family's side names it.
inline unsigned heard(unsigned ch) { return !alias() ? ch : ch == aliasWire() ? 44u : ch == 44 ? aliasWire() : ch; }
// The lowest primary of the link's block of 80 MHz. A link on 2.4 GHz has no block.
constexpr unsigned blockFirst(unsigned link) { return link == upper ? 149 : 36; }
constexpr bool inBlock(unsigned link, unsigned ch) {
    return link > 14 && ch >= blockFirst(link) && ch <= blockFirst(link)+12 && (ch-blockFirst(link))%4 == 0;
}
// A primary of the 5 GHz band (the numbers of 2.4 and 6 GHz are told apart by the caller's
// band; a station there is never beside the link).
constexpr bool fiveGhz(unsigned ch) {
    return (ch >= 36 && ch <= 144 && ch%4 == 0) || (ch >= 149 && ch <= 177 && ch%4 == 1);
}
// Station channels the link stands beside, with a channel context of its own. On 44 these
// are the other primaries of its block: the profile gives 44
// leave to send only there. On 149 the profile releases the channel by itself, so every
// other 5 GHz channel of the station is beside it.
constexpr bool beside(unsigned link, unsigned station) {
    return link == social ? fiveGhz(station) :
           link == upper ? station != upper && fiveGhz(station)
                         : station == 36 || station == 40 || station == 48;
}
// Station channels a second primary (X) may be asked for, before the profile is asked:
// never the link's own, never a radar channel.
constexpr bool second(unsigned link, unsigned station) {
    return link == social ? false : link == upper ? station == 36 || station == 40 || station == 44 || station == 48 ||
                           station == 153 || station == 157 || station == 161
                         : station == 36 || station == 40 || station == 48 || station == 149;
}
// Station channels the alias is for: 5 GHz, where 44 has no leave beside the station and
// 149 has; not the two channels themselves.
constexpr bool aliasFits(unsigned station) {
    return fiveGhz(station) && station != 44 && station != 149 && !(station == 36 || station == 40 || station == 48);
}
// The words a sync frame names the channel with: TLV 18 (operating class and channel) and
// the older sequence. 115 and 124 are the 20 MHz classes of 44 and of 149, 128 is 80 MHz.
constexpr unsigned narrowClass(unsigned link) { return link == upper ? 124 : 115; }
constexpr uint16_t word(unsigned link, bool wide) { return uint16_t((wide ? 128 : narrowClass(link)) << 8 | link); }
constexpr uint16_t legacyWord(unsigned link) { return link == upper ? 0x971d : 0x2e1d; }
static_assert(word(44,true) == 0x802c && word(149,true) == 0x8095 && word(44,false) == 0x732c &&
              beside(44,36) && !beside(44,44) && !beside(44,149) && !beside(44,104) &&
              beside(149,36) && beside(149,128) && beside(149,157) && !beside(149,149) && !beside(149,6) && !beside(149,37) &&
              second(44,36) && !second(44,44) && second(149,44) && !second(149,149) && !second(149,128) &&
              beside(6,104) && beside(6,36) && !beside(6,1) && !beside(6,6) && !second(6,36) && !inBlock(6,36) && inBlock(44,36) &&
              frequency(6) == 2437 && frequency(44) == 5220,
              "the link's channel rules");

/* The alias on the air: 44 and 149 change places in what an AWDL action frame says.
 * tlvs: the frame from its first TLV (octet 40 of the frame). TLV 4 (sync): the channel of
 * the next window (octet 0), the master's channel (octet 3), and the older sequence behind
 * the 33 fixed octets, whose entry for 44 is 1d 2e and for 149 1d 97. TLV 18 (sequence):
 * entries of channel and operating class, where 115 and 116 of 44 are 124 and 126 of 149
 * and 128 is both; or of flags and channel; or of the channel alone. Doing it twice gives
 * the frame back. Returns the octets changed. */
// to: the alias's channel, 149 or 6. For 6 the classes are 81 on 6 and 128 on 44, and the
// older entry of 6 is 2b 06, as in the frames of Apple devices.
// With 6 a second swap gives the frame back but for the narrow class of 44, which returns as 128.
constexpr uint8_t swapChannel(uint8_t ch, unsigned to = upper) { return ch == 44 ? uint8_t(to) : ch == to ? 44 : ch; }
constexpr uint8_t swapClass(uint8_t channel, uint8_t cls, unsigned to = upper) {
    return to == social ? (channel == 44 ? 81 : channel == social ? 128 : cls)
         : channel == 44 ? (cls == 115 ? 124 : cls == 116 ? 126 : cls)
         : channel == 149 ? (cls == 124 ? 115 : cls == 126 ? 116 : cls) : cls;
}
inline unsigned swapOlder(uint8_t *entry, unsigned to = upper) {
    const uint8_t first = to == social ? 0x2b : 0x1d, second = to == social ? 0x06 : 0x97;
    if (entry[0] == 0x1d && entry[1] == 0x2e) { entry[0] = first; entry[1] = second; return 1; }
    if (entry[0] == first && entry[1] == second) { entry[0] = 0x1d; entry[1] = 0x2e; return 1; }
    return 0;
}
inline unsigned swapTlvs(uint8_t *tlvs, size_t n, unsigned to = upper) {
    unsigned changed = 0;
    size_t at = 0;
    while (n-at >= 3) {
        const unsigned type = tlvs[at];
        const size_t bytes = tlvs[at+1] | size_t(tlvs[at+2]) << 8;
        at += 3;
        if (bytes > n-at) break;
        uint8_t *v = tlvs+at;
        if (type == 4 && bytes >= 4) {
            if (v[0] == 44 || v[0] == to) { v[0] = swapChannel(v[0],to); ++changed; }
            if (v[3] == 44 || v[3] == to) { v[3] = swapChannel(v[3],to); ++changed; }
            if (bytes >= 39 && v[34] == 1)
                for (size_t e = 39; e+1 < bytes && e < 39+2*(size_t(v[33])+1); e += 2) changed += swapOlder(v+e,to);
        } else if (type == 18 && bytes >= 6) {
            const size_t count = size_t(v[0])+1;
            if (v[1] == 3) {
                for (size_t i = 0; i < count && 6+2*i+1 < bytes; ++i) {
                    uint8_t *e = v+6+2*i;
                    if (e[0] != 44 && e[0] != to) continue;
                    e[1] = swapClass(e[0],e[1],to);
                    e[0] = swapChannel(e[0],to);
                    ++changed;
                }
            } else if (v[1] == 1) {
                for (size_t i = 0; i < count && 6+2*i+1 < bytes; ++i) changed += swapOlder(v+6+2*i,to);
            } else if (v[1] == 0) {
                for (size_t i = 0; i < count && 6+i < bytes; ++i)
                    if (v[6+i] == 44 || v[6+i] == to) { v[6+i] = swapChannel(v[6+i],to); ++changed; }
            }
        }
        at += bytes;
    }
    return changed;
}
/* The trial on 6: what our own frame says of its sixteen slots, after the swap.
 * The radio is on 6 in every slot the link holds, so an entry that names 44 (the family's
 * own slot on 6, swapped) names 6. Then 149 is written into `slots` entries, in the order
 * of slotOrder: first the slot in which Apple devices name 149 themselves and the one
 * eight later, last slot 0; slot 8, where they are on 6, never. THE RADIO IS NOT ON 149 IN
 * THESE SLOTS. Both sequences of the frame are written: TLV 18 with classes, and the older
 * one in TLV 4. Returns the entries that name 149. */
constexpr uint8_t slotOrder[15] = {2,10,3,11,4,12,5,13,1,9,6,14,7,15,0};
constexpr uint16_t list149Mask(unsigned slots) {
    uint16_t mask = 0;
    for (unsigned i = 0; i < slots && i < 15; ++i) mask |= uint16_t(1u << slotOrder[i]);
    return mask;
}
static_assert(list149Mask(0) == 0 && list149Mask(2) == 0x0404 && list149Mask(15) == 0xfeff && list149Mask(99) == 0xfeff,
              "the slots of the trial's sequence");
inline unsigned trialList(uint8_t *tlvs, size_t n, unsigned slots) {
    const uint16_t mask = list149Mask(slots);
    unsigned named = 0;
    size_t at = 0;
    while (n-at >= 3) {
        const unsigned type = tlvs[at];
        const size_t bytes = tlvs[at+1] | size_t(tlvs[at+2]) << 8;
        at += 3;
        if (bytes > n-at) break;
        uint8_t *v = tlvs+at;
        if (type == 4 && bytes >= 39 && v[34] == 1) {
            for (size_t i = 0; i < 16 && i <= v[33] && 39+2*i+1 < bytes; ++i) {
                uint8_t *e = v+39+2*i;
                if (mask >> i & 1) { e[0] = 0x1d; e[1] = 0x97; }
                else if (e[0] == 0x1d && e[1] == 0x2e) { e[0] = 0x2b; e[1] = 0x06; }
            }
        } else if (type == 18 && bytes >= 6 && v[1] == 3) {
            for (size_t i = 0; i < 16 && i <= v[0] && 6+2*i+1 < bytes; ++i) {
                uint8_t *e = v+6+2*i;
                if (mask >> i & 1) { e[0] = 149; e[1] = 128; ++named; }
                else if (e[0] == 44) { e[0] = social; e[1] = 81; }
            }
        }
        at += bytes;
    }
    return named;
}
// A whole frame as received: an AWDL action frame (vendor action of 00:17:f2, type 8).
inline bool awdlAction(const uint8_t *f, size_t n) {
    return n >= 40 && f[0] == 0xd0 && f[24] == 0x7f && f[25] == 0 && f[26] == 0x17 && f[27] == 0xf2 && f[28] == 8;
}
inline unsigned swapFrame(uint8_t *f, size_t n, unsigned to = upper) { return awdlAction(f,n) ? swapTlvs(f+40,n-40,to) : 0; }

/* The record of the choices, for the diagnostics a user sends in: numbers only, no
 * address and no name. A row is written when the choice, its reason or what it was made
 * from changes. The first four rows after the start stay, the newest twelve follow.
 * seconds: since boot, as the journal's events. why: awdl_channels::Profile::LinkWhy.
 * flags: 1 the link is up, 2 the channel was taken now, 4 held (the link or an arm stands
 * on the other channel), 8 an arm stands, 16 the test key asks for 149, 32 the profile
 * allows direct traffic on the station's channel, 64 the station is on a radar channel,
 * 128 the plan was known. state: 1 the start of the link waits for the family's plan
 * (Profile::planDecides), 2 the alias is in use (the radio is on 149 for the family's 44),
 * 4 the alias is wanted, 8 the alias key is set, 16 the alias in use is on 6, 32 the alias
 * wanted is on 6, 64 the key for 6 is set. */
struct Choice {
    uint32_t seconds;
    uint8_t channel, wanted, why, station, plan44, plan149, flags, state;
    uint16_t domain, country;
    bool same(const Choice &o) const {
        return channel == o.channel && wanted == o.wanted && why == o.why && station == o.station &&
            plan44 == o.plan44 && plan149 == o.plan149 && flags == o.flags && state == o.state && domain == o.domain && country == o.country;
    }
};
static_assert(sizeof(Choice) == 16, "the record a diagnostics bundle keeps in full");
struct ChoiceLog {
    static constexpr unsigned first = 4, newest = 12;
    Choice rows[first+newest] = {};
    Choice last = {};
    uint32_t count = 0;
    bool note(const Choice &c) {
        // The family goes between two plans every few seconds while data moves. How
        // many slots name a channel decides nothing; whether any does, decides. The row keeps
        // the counts it was written with.
        Choice as = c;
        if (count && !as.plan44 == !last.plan44 && !as.plan149 == !last.plan149) { as.plan44 = last.plan44; as.plan149 = last.plan149; }
        if (count && as.same(last)) return false;
        last = c;
        rows[count < first ? count : first+(count-first)%newest] = c;
        ++count;
        return true;
    }
};
}
