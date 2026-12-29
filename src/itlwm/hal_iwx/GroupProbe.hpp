// SPDX-License-Identifier: GPL-2.0
// A probe behind an administrator's key: does the firmware take a group of its own on 149
// beside the station and the NAN link?
//
// Why: an iPad in a 5 GHz network puts the Sidecar stream on that network's channel.
// Beside an access point on a radar channel the driver does not send there. The probe
// answers whether the device carries three roles at once: the station, NAN, and a group
// on 149, where the device's profile lets us send. The Linux driver's table of
// combinations does not offer this one (NAN with a group not at all, with an access point
// only on one channel).
//
// What it does: with the administrator's key, and only while the station is associated and
// the NAN link stands on 149 (awdl_link::alias), it adds a third MAC of the group
// owner's type, its link on the NAN link's channel context (the device has three contexts
// and all are in use), the two stations of such a link with a queue each that nothing is
// ever written to, and a beacon. Nobody can join: no frame of a client is answered. The
// beacon names a protected network so that no device tries without being asked.
// Every step's answer is kept (State) and shown as text. Off after every start.
//
// The commands are the ones a Linux host sends to the same firmware when it sets up a
// group on 149 beside a station on 104 (a record of that exchange was read as a template;
// the ids are ours). Left out from that record: the multicast filter, the keys, and the
// elements for Wi-Fi Direct and WPS in the beacon.
//
// Land and limits: the channel context is the NAN link's and exists only where the
// profile releases 149 for sending; the beacon carries no country element.
//
// Included by ItlIwx.hpp. The device's side is ItlIwxGroupProbe.inc.
#ifndef GroupProbe_hpp
#define GroupProbe_hpp

#include <stdint.h>
#include <stddef.h>

namespace group_probe {

constexpr char key[] = "KittiwakeGroupProbe";
constexpr char notesKey[] = "KittiwakeGroupProbeNotes";

// Ids no other part of the driver uses: MAC 0 is the station's and 1 the NAN MAC; links 0
// (station), 1 (the link on 6) and 2 (NAN); stations 0 to 2 and 10 to 14.
constexpr unsigned mac = 2, link = 3, groupStation = 5, managementStation = 6;
constexpr unsigned groupTid = 0, managementTid = 15, channel = 149;
constexpr uint32_t add = 1, modify = 2, removal = 3, noContext = 0xff;
constexpr size_t macBytes = 56, linkBytes = 208, stationBytes = 112, beaconHead = 32, beaconMax = 256;
constexpr uint16_t beaconInterval = 100, dtimInterval = 200;

// The steps in the order they are sent; taken back in the opposite order.
enum Step : unsigned { MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkTimes, GroupStation, GroupQueue,
                       ManagementStation, ManagementQueue, Beacon, LinkSlot, LinkPower, Steps };
// The key takes the number of an order; each order is one arrangement of the steps.
//   1        The record's order.
//   2 to 5   The steps in other sequences, with and without the management station.
//   6 to 8   Order 3 with one change to the management station's command each: the
//            group's own address in place of the broadcast address (NAN's broadcast
//            station has that one already), no protection flag, and another id.
//   9, 10    With the link's transmit-power command (1.9f) before the stations and the
//            beacon, with the value that says "no limit of the driver's". It leaves the
//            device's own limits as they are. Order 10 has no management station.
//   11, 12   Orders 9 and 10 with the NAN link's channel context, which the group's link
//            shares, set to 20 MHz for the time of the probe (narrow()). That context is
//            80 MHz wide otherwise (149 to 161), while the group's link and its beacon
//            say 20 MHz.
//   13, 14   Orders 9 and 10 without NAN in the device: the key first holds NAN off
//            (HoldNan; it takes effect with the next association, Wi-Fi off and on), and
//            the probe then adds the channel context on 149 itself, 20 MHz, where NAN's
//            would be.
// Result on firmware c109 beside NAN, for the orders 1, 3, 4 and 6 to 12: the device takes
// the MAC, the link on 149, its activation and the group station with its queue. It faults
// in the command of the management station (UMAC 0x20103065) in each of these orders that
// sends it, whatever the sequence, the address, the flag, the id, the transmit power or the
// context's width. The orders 4, 10 and 12 stand; order 4 put no beacon on the air.
constexpr unsigned Orders = 14;
constexpr unsigned HoldNan = 100, FreeNan = 101; // values of the key beside the orders
constexpr bool narrow(unsigned order) { return order == 10 || order == 11; }
constexpr bool alone(unsigned order) { return order >= 12; }
constexpr unsigned powerBytes = 116;
constexpr uint16_t powerNoLimit = 0x7fff;
constexpr unsigned managementStationOther = 9;
enum Variant : unsigned { AsRecorded, OwnAddress, NoProtection, OtherId };
constexpr Variant variant(unsigned order) { return order == 5 ? OwnAddress : order == 6 ? NoProtection : order == 7 ? OtherId : AsRecorded; }
constexpr unsigned managementId(unsigned order) { return variant(order) == OtherId ? managementStationOther : managementStation; }
constexpr uint8_t End = 0xff;
constexpr uint8_t orders[Orders][Steps + 1] = {
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkTimes, GroupStation, GroupQueue, ManagementStation, ManagementQueue, Beacon, LinkSlot, End},
    // 2: the beacon at once after the activation.
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkTimes, Beacon, GroupStation, GroupQueue, ManagementStation, ManagementQueue, LinkSlot, End},
    // 3: the management station first.
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkTimes, ManagementStation, ManagementQueue, GroupStation, GroupQueue, Beacon, LinkSlot, End},
    // 4: without the management station.
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkTimes, GroupStation, GroupQueue, Beacon, LinkSlot, End, End, End},
    // 5: both stations on the link before it is active.
    {MacAdd, LinkAdd, LinkAccess, LinkContext, GroupStation, GroupQueue, ManagementStation, ManagementQueue, LinkActive, LinkTimes, Beacon, LinkSlot, End},
    // 6 to 8: as 3, with the management station's command changed (variant).
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkTimes, ManagementStation, ManagementQueue, GroupStation, GroupQueue, Beacon, LinkSlot, End},
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkTimes, ManagementStation, ManagementQueue, GroupStation, GroupQueue, Beacon, LinkSlot, End},
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkTimes, ManagementStation, ManagementQueue, GroupStation, GroupQueue, Beacon, LinkSlot, End},
    // 9: the record's order with the link's transmit power before the stations; 10: without the management station.
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkPower, LinkTimes, GroupStation, GroupQueue, ManagementStation, ManagementQueue, Beacon, LinkSlot, End},
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkPower, LinkTimes, GroupStation, GroupQueue, Beacon, LinkSlot, End, End, End},
    // 11 and 12: as 9 and 10, on a context of 20 MHz. 13 and 14 (the last two rows): as 9 and 10, without NAN.
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkPower, LinkTimes, GroupStation, GroupQueue, ManagementStation, ManagementQueue, Beacon, LinkSlot, End},
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkPower, LinkTimes, GroupStation, GroupQueue, Beacon, LinkSlot, End, End, End},
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkPower, LinkTimes, GroupStation, GroupQueue, ManagementStation, ManagementQueue, Beacon, LinkSlot, End},
    {MacAdd, LinkAdd, LinkAccess, LinkContext, LinkActive, LinkPower, LinkTimes, GroupStation, GroupQueue, Beacon, LinkSlot, End, End, End},
};
constexpr unsigned length(unsigned order) { unsigned n = 0; while (n < Steps && orders[order][n] != End) ++n; return n; }

// Why a request was not begun.
enum Refusal : unsigned { Begun, NoStation, NoLink, NotOn149, Passive, Versions, Faulted, NoMemory, Refusals };

inline void store16(uint8_t *p, uint16_t v) { p[0] = uint8_t(v); p[1] = uint8_t(v >> 8); }
inline void store32(uint8_t *p, uint32_t v) { store16(p, uint16_t(v)); store16(p + 2, uint16_t(v >> 16)); }
inline void fill(uint8_t *p, size_t n, uint8_t v = 0) { for (size_t i = 0; i < n; ++i) p[i] = v; }
inline void copy(uint8_t *to, const uint8_t *from, size_t n) { for (size_t i = 0; i < n; ++i) to[i] = from[i]; }

/* The group's address: the station's, locally administered, and different from the
 * station's and from the NAN management address (which flips the bit of value 4). */
inline void address(const uint8_t *own, uint8_t *out) { copy(out, own, 6); out[0] = uint8_t((out[0] | 2) ^ 8); }

/* The MAC: type 8, no filter flag (a probe request would reach the station's books). */
// The link's transmit power as the record sends it: no limit of the driver's.
inline void power(uint8_t *out) { fill(out, powerBytes); store32(out + 4, link); out[8] = uint8_t(powerNoLimit); out[9] = uint8_t(powerNoLimit >> 8); }
inline void macConfig(uint8_t *out, uint32_t action, const uint8_t *own)
{
    fill(out, macBytes); store32(out, mac); store32(out + 4, action);
    if (action == removal) return;
    store32(out + 8, 8); copy(out + 12, own, 6); store32(out + 32, 1);
}

enum LinkForm : unsigned { FormAdd, FormAccess, FormContext, FormActive, FormTimes, FormSlot, FormInactive, FormRemove };
/* The link, in the forms of the record: added without a context; the four access
 * categories; the context with the rates and the beacon interval; active; the DTIM
 * interval; the slot time. */
inline void linkConfig(uint8_t *out, unsigned form, const uint8_t *own, unsigned context)
{
    static constexpr uint8_t access[32] = {0x0f,0x00,0xff,0x03,0x07,0x01,0x00,0x00, 0x0f,0x00,0xff,0x03,0x03,0x02,0x00,0x00,
        0x07,0x00,0x0f,0x00,0x02,0x04,0xc0,0x0b, 0x03,0x00,0x07,0x00,0x02,0x08,0xe0,0x05};
    static constexpr uint8_t masks[] = {0, 0x08, 0x02, 0x01, 0x5e, 0x06, 0x01, 0};
    fill(out, linkBytes);
    store32(out, form == FormAdd ? add : form == FormRemove ? removal : modify); store32(out + 4, link);
    if (form == FormRemove) return;
    store32(out + 8, mac); copy(out + 16, own, 6);
    store32(out + 12, form <= FormAccess ? noContext : context);
    if (form == FormAdd) return;
    store32(out + 24, masks[form]); copy(out + 60, access, sizeof(access));
    if (form == FormAccess) { store32(out + 56, 1); return; }
    store32(out + 36, 0x0f); store32(out + 40, 0x15); store32(out + 56, 3); store32(out + 136, beaconInterval);
    if (form >= FormActive && form != FormInactive) store32(out + 28, 1);
    if (form >= FormTimes) store32(out + 140, dtimInterval);
    if (form == FormSlot) store32(out + 48, 1);
}

/* The link's two stations as recorded: the one for group data (type 2, the address the
 * Linux driver gives it) and the one for management frames to everybody (type 1). */
inline void station(uint8_t *out, bool management, unsigned order = 0, const uint8_t *own = nullptr)
{
    fill(out, stationBytes);
    store32(out, management ? managementId(order) : groupStation); store32(out + 4, 1u << link);
    if (management) {
        fill(out + 8, 6, 0xff); fill(out + 16, 6, 0xff); store32(out + 24, 1); store32(out + 36, 1);
        if (variant(order) == OwnAddress && own) { copy(out + 8, own, 6); copy(out + 16, own, 6); }
        if (variant(order) == NoProtection) store32(out + 36, 0);
    } else { out[8] = out[16] = 3; store32(out + 24, 2); }
}

/* The beacon command: the head, then the frame. A protected network on 149 at 20 MHz
 * with the elements of the record, without those for Wi-Fi Direct and WPS and without a
 * country element. Returns the command's length, 0 if the name does not fit. */
inline size_t beacon(uint8_t *out, size_t room, const uint8_t *own, const char *name, size_t nameBytes)
{
    static constexpr uint8_t rates[] = {0x01,0x08,0x8c,0x12,0x98,0x24,0xb0,0x48,0x60,0x6c};
    static constexpr uint8_t tim[] = {0x05,0x04,0x00,0x02,0x00,0x00};
    static constexpr uint8_t rest[] = {
        0x30,0x14,0x01,0x00,0x00,0x0f,0xac,0x04,0x01,0x00,0x00,0x0f,0xac,0x04,0x01,0x00,0x00,0x0f,0xac,0x02,0x0c,0x00,
        0x3b,0x02,0x7d,0x00,
        0x2d,0x1a,0xec,0x09,0x17,0xff,0xff,0,0,0,0,0,0,0,0,0x2c,0x01,0x01,0,0,0,0,0,0,0,0,0,0,
        0x3d,0x16,uint8_t(channel),0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,
        0x7f,0x08,0x04,0,0,0,0,0,0,0x40,
        0xdd,0x18,0x00,0x50,0xf2,0x02,0x01,0x01,0x81,0x00,0x03,0xa4,0x00,0x00,0x27,0xa4,0x00,0x00,0x42,0x43,0x5e,0x00,0x62,0x32,0x2f,0x00};
    const size_t frame = 24 + 12 + 2 + nameBytes + sizeof(rates) + sizeof(tim) + sizeof(rest);
    if (!nameBytes || nameBytes > 32 || beaconHead + frame > room) return 0;
    fill(out, beaconHead + frame);
    uint8_t *f = out + beaconHead, *p = f;
    p[0] = 0x80; fill(p + 4, 6, 0xff); copy(p + 10, own, 6); copy(p + 16, own, 6); p += 24;
    store16(p + 8, beaconInterval); store16(p + 10, 0x0011); p += 12; // an access point, protected
    *p++ = 0; *p++ = uint8_t(nameBytes); for (size_t i = 0; i < nameBytes; ++i) *p++ = uint8_t(name[i]);
    copy(p, rates, sizeof(rates)); p += sizeof(rates);
    const size_t timAt = size_t(p - f);
    copy(p, tim, sizeof(tim)); p += sizeof(tim);
    copy(p, rest, sizeof(rest));
    store16(out, uint16_t(frame)); store32(out + 12, link); store32(out + 16, uint32_t(timAt));
    return beaconHead + frame;
}

/* Frames to the group's address are no business of the station's books. */
inline bool forGroup(const uint8_t *frame, size_t length, const uint8_t *own)
{
    if (!frame || length < 10) return false;
    for (unsigned i = 0; i < 6; ++i) if (frame[4 + i] != own[i]) return false;
    return true;
}

/* The books. `standing` is the number of steps of the order the device holds; `wanted`
 * what the key last said, `order` which order it named (from 0). Everything else is counted
 * for the text; the steps in it are the names of Step, not places in the order. */
struct State {
    bool wanted = false;
    unsigned order = 0, asked = 0;
    unsigned standing = 0;
    int generation = 0;
    uint8_t own[6] = {};
    int queues[2] = {-1, -1}; // group data, management
    uint64_t asks = 0, ups = 0, downs = 0, lost = 0;
    uint64_t refused[Refusals] = {};
    uint32_t failedStep = Steps, failedError = 0, undoStep = Steps, undoError = 0;
    uint32_t narrowed = 0, narrowError = 0, widenError = 0; // the context at 20 MHz for the probe (orders 11, 12)
    bool holdNan = false;                    // NAN is not started while this is set (orders 13, 14)
    uint32_t context = 0, contextError = 0;  // the probe's own channel context stands
    uint32_t beaconVersion = 0, beaconBytes = 0;
    uint64_t beaconNotes = 0, framesDropped = 0;
    uint64_t upUs = 0;
    bool up() const { return standing && standing == length(order); }
};

} // namespace group_probe

#endif
