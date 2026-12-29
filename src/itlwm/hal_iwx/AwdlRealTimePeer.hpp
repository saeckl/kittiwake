// SPDX-License-Identifier: GPL-2.0
// What the family asks of the driver while it sets one AWDL peer up for real-time traffic,
// the one answer that changes for it and the windows the family is told of
// while it waits to send that peer its first frame, and that frame, sent to the
// peer with its status told to the family.
//
// Why it exists. Sidecar registers its traffic with request 164. On this family that
// request never reaches the driver: the family answers it itself, and to do so it asks
// the driver for other things, in this order:
//   1. It sets low-latency parameters for the peer (request 344).
//   2. It asks to enter the peer into the device's peer list (request 143, opcode 0) and
//      takes the peer for held once the driver says "entered" (message 51, opcode 1).
//   3. It puts the peer on its list of frames to send and waits 3000 ms for the status of
//      that frame. The frame is sent by a timer, and only message 41 ("a window of ours
//      begins") starts that timer.
//   4. It asks the driver to send the peer a frame that says "real time begins" (request
//      149) and waits 3000 ms for message 69: the peer's address and, at octet 6, a
//      status that is zero when the peer acknowledged the frame. Otherwise it asks again.
// A step the driver refuses or does not answer ends the registration, and Sidecar with it.
//
// The entry. A SET of 143 that names the peer of the last enabling 344 is answered with
// success, and the driver's next owner tick tells the family "entered", or "removed" for
// the request that removes it (opcode 2, message 51 with opcode 3). The driver keeps no
// peer list in the device: the family is told of an entry for this one peer so that it
// goes on to the next step. Every other 143 stays refused, as does 344 itself. A held
// peer stays held until a 143 takes it out.
//
// The windows. The driver posts messages 41 and 43 as the root only until the family is
// in a sync state (AwdlReport.inc). For `windowsNs` after "entered" was told, the root's
// own report (serviceRootReport) reports every window of ours, whatever sync state the
// family is in and without counting against the attempts of the usual report. The windows
// are renewed while the family works on the peer. The pair is built, posted and closed by
// the same owner under the same rules; a Mac that is not the root reports none, and the
// journal says so.
//
// The frame. A 149 has the form of the family's indication set (225): the peer's address
// at octet 4, the length of the fields at octet 40 and their place at octet 48. The fields
// are those of its master indication, with one more that names the real-time group (tag
// 31). A 149 that names the held peer, while the driver transmits, with sound fields of at
// most `startMost` octets, is answered with success and its fields are kept. The next
// master indication of ours is built as always, with these fields behind the prefix in
// place of the fields of the indication set (the group's field is kept, the other unknown
// fields are left out as always), and addressed to the peer instead of to all. It leaves
// in the place of our own indication, in a window of ours on the AWDL channel; nothing
// says the peer listens there at that time. Its end, as the device reports it, is told to
// the family with message 69 on the next owner tick. A frame the peer did not acknowledge
// does not count as a failed frame of the arm. One that found no place in `startNs` is
// dropped and the journal says so; the family then gives up by itself.
//
// The group's field. Once the family has set its real-time group up, every sync frame and
// indication of ours must carry the group's field (tag 31): a peer that hears frames
// without it is taken out of the group by the family after eight seconds. The field is
// passed on in every frame (AwdlPsfPrefix.hpp, passedTemplateTag).
//
// No slot is kept for the peer here and no real-time data is scheduled.
//
// What is noted. A 344 opens a window of ten seconds. In it the journal of Diagnostics.hpp
// gets one event for the 344, for each 143 that names its peer, for each "entered" or
// "removed" told, for each 149 and for each other SET that the driver refused, at most
// `notesMost` in one window. An event holds the request's number, whether the driver
// accepted, and one small detail (on or off, the opcode). The 143 of other peers come
// several times a second and are not noted. The first window reported for the peer is one
// event, and one more follows when the reporting ends: how many windows were reported and,
// if a pass could report none, the last reason. A 149 holds the number of windows reported
// before it and, when it was accepted, the octets kept; refused, the reason (Refused). One
// event shows the tags of its first eight fields. One event each: the frame was handed to
// the device (its size, the milliseconds since the request), its end (the device's status,
// acknowledged or not, the tries), the status told to the family, a frame dropped (Lost).
//
// The forms. Known from the family's code that fills them: 344 has the peer's address at
// octet 4 and "on" at octet 11; 143 and message 51 have 0x1d0 octets, an opcode at octet 4
// and the peer's address at octet 8. Nothing behind octet 13 of those requests is read. Of a
// 149 for the held peer the address, the length and the fields are read.
//
// Where the peer's address goes: into the message to the family, and to
// the low-latency interface, which answers the stack's neighbour question with it
// (AwdlLowLatency.hpp). No record and no event holds it or a part of it.
// The fields of the frame are kept until it is sent or dropped and are in no record.
//
// Troubleshooting
//   No "low-latency parameters" event     The family did not come as far as setting a
//   at a Sidecar try                      peer up; the host log says where it stopped.
//   "enter" accepted, no "told ... is     The owner tick did not run or the interface was
//   entered" after it                     stopping. The next SET on the interface asks
//                                         for the tick again.
//   "told ... is entered" and Sidecar     The family went on. The events after it in
//   still ends                            the same window name what it asked next; a
//                                         refused 149 is the frame it wants sent.
//   "reported 0 windows", reason "not     The Mac followed another device's clock or was
//   the root"                             idle. Windows are reported for the root only;
//                                         try again with no other Apple device awake
//                                         nearby but the iPad.
//   "reported 0 windows", reason "no      The plan held no slot on the AWDL channel in
//   window in the plan"                   those seconds (a scan, the access point's turn).
//   Windows reported and no 149           The family's timer ran and did not send: its
//                                         own text in CoreCapture says why ("not in an
//                                         AW", "not cached").
//   149 "REFUSED: the driver was not    AWDL was not transmitting (no AirDrop or Sidecar
//   transmitting"                         use had armed it, or a scan paused it).
//   149 refused for its fields           The event after it shows the tags. A tag 4, 5 or
//                                         18, or no single tag 24 of 40 octets, is a form
//                                         the driver does not send.
//   149 accepted and "dropped: no        No master indication of ours left in 2.5 s: the
//   place"                                arm's counters (T2bMi*) say why they were skipped.
//   "NOT ACKNOWLEDGED" at every try      The peer was not on the AWDL channel in our
//                                         window, or does not answer a frame from us. The
//                                         frame goes where our own indication goes, not in
//                                         a slot of the peer's own sequence.
//   Acknowledged, status told, and       The family went on; its text in CoreCapture and
//   Sidecar still ends                    the events after it say what it asked next.
//   AirDrop pauses after a try           A frame not acknowledged is tried again by the
//                                         device and costs airtime of the arm's budget.
//   AirDrop to that device is worse       The family now takes it for entered and may ask
//                                         for frames to it. The entry ends when the family
//                                         removes it or at the next boot.
#pragma once
#include <stdint.h>
#include <string.h>

namespace awdl_realtime {

constexpr int llwParams = 344, peerList = 143, sendAtOnce = 149;
constexpr unsigned llwPeerAt = 4, llwOnAt = 11;
// The second value of its event: off, on, or on for another address than the held peer's.
constexpr uint64_t llwOther = 2;
constexpr unsigned listOctets = 0x1d0, listOpcodeAt = 4, listPeerAt = 8;
constexpr uint32_t enter = 0, entered = 1, takeOut = 2, takenOut = 3;
constexpr unsigned listMessage = 51;
constexpr uint64_t windowNs = 10000000000ull;
constexpr unsigned notesMost = 28;
// In the first value of the journal's event, added to the request's number: the driver
// did not accept the request; the event is a message of the driver, not a request.
constexpr uint64_t notAccepted = 1024, told = 2048;
// In its second value for a 143: the opcode, at most opcodeMost.
constexpr uint64_t opcodeMost = 15;
// The windows reported for the peer. The family waits 3.0 s for the status of its frame.
constexpr unsigned windowMessage = 41;
constexpr uint64_t windowsNs = 4000000000ull;
constexpr unsigned windowsMost = 480;
// The first value of the event that ends the reporting: this, plus the number of windows.
// Its second value is the last reason a pass reported none, or 0.
constexpr uint64_t windowsSum = 4096;
enum Why : uint64_t { Reported = 0, NoClock = 1, NotRoot = 2, AddressRefused = 3, NoWindow = 4 };
// The frame of a 149: where the request names the peer, the length of the fields and the
// fields; the most octets kept; the field that names the real-time group and the election
// entry every indication has. A frame waits `startNs` for its place; the family waits 3.0 s.
constexpr unsigned frameToAt = 4, frameLengthAt = 40, frameFieldsAt = 48;
constexpr unsigned startMost = 1024, groupTag = 31, electionTag = 24, electionOctets = 40;
constexpr uint64_t startNs = 2500000000ull;
// Message 69 tells the family the end of the frame: the peer, and acknowledged or not.
constexpr unsigned statusMessage = 69, statusOctets = 8, statusFailedAt = 6;
// The first value of the events of the frame: one of these, plus a small number. The tags
// of the fields (plus their count); handed to the device (plus the frame's octets, second
// value the milliseconds since the request); ended (plus the device's status, second value
// 1 if acknowledged and the tries from bit 8); dropped (plus Lost, second value the
// milliseconds since the request).
constexpr uint64_t startFields = 65536, startHanded = 8192, startEnded = 16384, startLost = 32768;
constexpr uint64_t startSmallMost = 4095;
// In the second value of a 149's event, above the windows told: the octets kept, or why
// the request was refused.
constexpr unsigned detailShift = 16;
enum Refused : uint64_t { Taken = 0, NotLive = 1, NotThePeer = 2, Layout = 3, TooLong = 4, OneIsOut = 5 };
enum Lost : uint64_t { NoPlace = 1, NotBuilt = 2, RecordEnded = 3 };

struct Note {
    bool kept = false;
    uint64_t first = 0, second = 0;
};

// The frame of the last accepted 149.
struct Start {
    enum State : uint8_t { None, Waiting, WithDevice };
    uint8_t fields[startMost] = {};
    unsigned length = 0;
    uint32_t serial = 0;        // counts the accepted requests
    State state = None;
    uint64_t askedNs = 0;
    Lost why = NoPlace;         // why a waiting frame was not sent, if a build said so
    bool statusOwed = false;    // its end is still to be told to the family
    bool acked = false;
};

struct Setup {
    uint8_t peer[6] = {};
    bool named = false;     // the last 344 turned low latency on for `peer`
    bool held = false;      // a 143 that entered `peer` was accepted and none removed it since
    uint32_t owed = 0;      // `entered` or `takenOut` is still to be told to the family
    uint64_t until = 0;
    unsigned noted = 0;
    uint64_t windowsUntil = 0;  // our windows are reported to the family until then
    bool enteredTold = false;   // "entered" was told for the held peer
    unsigned windowsTold = 0;
    uint64_t windowsWhy = Reported;
    bool windowsSummed = true;  // the event that ends the reporting was made, or none is due
    Start start;

    static bool anyPeer(const uint8_t *address) {
        return (address[0] | address[1] | address[2] | address[3] | address[4] | address[5]) != 0;
    }
    bool namesPeer(const void *request) const {
        return (named || held) && !memcmp(static_cast<const uint8_t *>(request) + listPeerAt, peer, sizeof(peer));
    }
    static uint32_t opcodeOf(const void *request) {
        uint32_t opcode;
        memcpy(&opcode, static_cast<const uint8_t *>(request) + listOpcodeAt, sizeof(opcode));
        return opcode;
    }
    // The fields of an indication as the driver sends them: whole, none of the prefix's
    // own (4, 5, 18), and one election entry.
    static bool fieldsSound(const uint8_t *fields, unsigned length) {
        bool election = false;
        for (unsigned at = 0; at < length;) {
            if (length - at < 3) return false;
            const unsigned octets = fields[at + 1] | unsigned(fields[at + 2]) << 8;
            if (octets > length - at - 3) return false;
            const unsigned tag = fields[at];
            if (tag == 4 || tag == 5 || tag == 18) return false;
            if (tag == electionTag) {
                if (election || octets != electionOctets) return false;
                election = true;
            }
            at += 3 + octets;
        }
        return election;
    }
    static unsigned frameLength(const void *request) {
        uint16_t length;
        memcpy(&length, static_cast<const uint8_t *>(request) + frameLengthAt, sizeof(length));
        return length;
    }
    static const uint8_t *frameFields(const void *request) {
        const uint8_t *fields;
        memcpy(&fields, static_cast<const uint8_t *>(request) + frameFieldsAt, sizeof(fields));
        return fields;
    }
    bool frameForPeer(const void *request) const {
        return held && !memcmp(static_cast<const uint8_t *>(request) + frameToAt, peer, sizeof(peer));
    }
    // Whether a 149 is taken. `live`: the driver transmits on the AWDL channel now.
    Refused startAcceptable(const void *request, bool live) const {
        if (!frameForPeer(request)) return NotThePeer;
        if (!live) return NotLive;
        if (start.state == Start::WithDevice) return OneIsOut;
        const unsigned length = frameLength(request);
        const uint8_t *fields = frameFields(request);
        if (!length || !fields) return Layout;
        if (length > startMost) return TooLong;
        return fieldsSound(fields, length) ? Taken : Layout;
    }
    // Before the answer: true for the SET of 143 or of 149 that is accepted.
    bool accepts(int number, const void *request, bool live = false) const {
        if (!request) return false;
        if (number == sendAtOnce) return startAcceptable(request, live) == Taken;
        if (number != peerList || !namesPeer(request)) return false;
        const uint32_t opcode = opcodeOf(request);
        return opcode == enter || opcode == takeOut;
    }
    bool inWindow(uint64_t now) const { return now < until && noted < notesMost; }
    // After the answer of a SET with data. `now` is the host's time in nanoseconds.
    Note answered(int number, const void *request, bool ok, uint64_t now, bool live = false) {
        Note note;
        auto *octets = static_cast<const uint8_t *>(request);
        const uint64_t answer = ok ? 0 : notAccepted;
        // The family is at work on the held peer: its windows are reported for windowsNs
        // more. It sends that peer a frame only in a window it was told of, also the frame
        // that ends the group.
        if (held && enteredTold && (number == llwParams || (number == sendAtOnce && frameForPeer(request)))) {
            windowsUntil = now + windowsNs;
            windowsSummed = false;
        }
        if (number == llwParams) {
            const bool on = octets[llwOnAt] != 0;
            // While a peer is held, parameters that name another address leave it held. The
            // family sets them again shortly after the peer has acknowledged its frame; giving
            // the entry up then would end the windows and the frame that ends the group with
            // it. The entry is the family's to remove, by a 143.
            const bool other = on && held && anyPeer(octets + llwPeerAt) && memcmp(peer, octets + llwPeerAt, sizeof(peer));
            if (other) {
                until = now + windowNs;
                if (noted < notesMost) ++noted; else return note;
                note.kept = true;
                note.first = uint64_t(number) + answer;
                note.second = llwOther;
                return note;
            }
            if (on && anyPeer(octets + llwPeerAt)) {
                memcpy(peer, octets + llwPeerAt, sizeof(peer));
                named = true;
            } else {
                named = false;
            }
            until = now + windowNs;
            noted = 1;
            note.kept = true;
            note.first = uint64_t(number) + answer;
            note.second = on;
            return note;
        }
        if (number == sendAtOnce) {
            // Judged again as before the answer; kept only if both say so.
            uint64_t detail = startAcceptable(request, live);
            if (ok && detail == Taken) {
                start.length = frameLength(request);
                memcpy(start.fields, frameFields(request), start.length);
                start.state = Start::Waiting;
                start.askedNs = now;
                start.why = NoPlace;
                start.statusOwed = false;
                ++start.serial;
                detail = start.length;
            } else if (ok) {
                detail = 0;
            }
            if (!inWindow(now)) return note;
            note.second = windowsTold + (detail << detailShift);
        } else if (number == peerList) {
            if (!namesPeer(request)) return note;
            const uint32_t opcode = opcodeOf(request);
            if (ok && opcode == enter) { held = true; owed = entered; }
            if (ok && opcode == takeOut) { held = false; enteredTold = false; owed = takenOut; }
            if (!inWindow(now)) return note;
            note.second = opcode < opcodeMost ? opcode : opcodeMost;
        } else if (!inWindow(now) || ok) {
            return note;
        }
        ++noted;
        note.kept = true;
        note.first = uint64_t(number) + answer;
        return note;
    }
    Note keep(uint64_t first, uint64_t second, uint64_t now) {
        Note note;
        if (!inWindow(now)) return note;
        ++noted;
        note.kept = true;
        note.first = first;
        note.second = second;
        return note;
    }
    static uint64_t small(uint64_t value) { return value < startSmallMost ? value : startSmallMost; }
    static uint64_t msSince(uint64_t now, uint64_t then) { return now > then ? (now - then) / 1000000 : 0; }
    // After the answer of a 149 for the held peer: the tags of its first eight fields, the
    // first in the lowest octet, and how many fields it has. Fields that are not whole
    // end the count.
    Note startPicture(const void *request, uint64_t now) {
        Note note;
        if (!request || !frameForPeer(request)) return note;
        const unsigned length = frameLength(request);
        const uint8_t *fields = frameFields(request);
        if (!fields || length > startMost) return note;
        uint64_t count = 0, tags = 0;
        for (unsigned at = 0; length - at >= 3;) {
            const unsigned octets = fields[at + 1] | unsigned(fields[at + 2]) << 8;
            if (octets > length - at - 3) break;
            if (count < 8) tags |= uint64_t(fields[at]) << (8 * count);
            ++count;
            at += 3 + octets;
        }
        return keep(startFields + small(count), tags, now);
    }
    // A frame waits for its place in a window of ours.
    bool startWanted(uint64_t now) const {
        return held && start.state == Start::Waiting && now - start.askedNs < startNs;
    }
    // A build could not make the frame from the fields.
    void startNotBuilt() { start.why = NotBuilt; }
    // The frame of request `serial` was handed to the device, `octets` long.
    Note startHandedOver(uint64_t now, unsigned octets, uint32_t serial) {
        if (start.serial == serial && start.state == Start::Waiting) start.state = Start::WithDevice;
        return keep(startHanded + small(octets), msSince(now, start.askedNs), now);
    }
    // The device reported its end.
    Note startEndedAt(uint64_t now, bool acked, unsigned status, unsigned tries) {
        start.state = Start::None;
        start.statusOwed = held;
        start.acked = acked;
        return keep(startEnded + small(status), uint64_t(acked) + (uint64_t(tries) << 8), now);
    }
    // Once, for a frame that found no place in time or whose end never came.
    Note startExpired(uint64_t now) {
        Note note;
        if (start.state == Start::None) return note;
        const uint64_t most = start.state == Start::Waiting ? startNs : 2 * startNs;
        if (held && now - start.askedNs < most) return note;
        const Lost why = start.state == Start::Waiting ? start.why : RecordEnded;
        start.state = Start::None;
        return keep(startLost + why, msSince(now, start.askedNs), now);
    }
    // The end of the frame, written as message 69 into `message` of statusOctets octets.
    // False: none is owed.
    bool tellStatus(uint8_t *message, uint64_t now, Note &note) {
        if (!start.statusOwed) return false;
        start.statusOwed = false;
        if (!held) return false;
        memset(message, 0, statusOctets);
        memcpy(message, peer, sizeof(peer));
        // The family reads this octet as a status: zero is "acked", anything else is a
        // frame the peer did not acknowledge.
        message[statusFailedAt] = !start.acked;
        note = keep(uint64_t(statusMessage) + told, start.acked, now);
        return true;
    }
    // What is owed to the family, written as message 51 into `message` of listOctets
    // octets. Returns the opcode told, or 0 if nothing is owed.
    uint32_t tell(uint8_t *message, uint64_t now, Note &note) {
        const uint32_t opcode = owed;
        if (!opcode) return 0;
        owed = 0;
        windowsUntil = opcode == entered ? now + windowsNs : 0;
        enteredTold = opcode == entered;
        if (opcode == entered) { windowsTold = 0; windowsWhy = Reported; windowsSummed = false; }
        memset(message, 0, listOctets);
        memcpy(message + listOpcodeAt, &opcode, sizeof(opcode));
        memcpy(message + listPeerAt, peer, sizeof(peer));
        if (inWindow(now)) {
            ++noted;
            note.kept = true;
            note.first = uint64_t(listMessage) + told;
            note.second = opcode;
        }
        return opcode;
    }
    // A window of ours is to be reported to the family for the peer.
    bool windowsWanted(uint64_t now) const { return held && now < windowsUntil && windowsTold < windowsMost; }
    // A pass that wanted a window and could report none.
    void windowNotTold(Why why) { windowsWhy = why; }
    // Message 41 was posted while windows were wanted.
    Note windowTold(uint64_t now) {
        Note note;
        if (!windowsTold++ && inWindow(now)) {
            ++noted;
            note.kept = true;
            note.first = uint64_t(windowMessage) + told;
        }
        return note;
    }
    // Once, when the reporting has ended: by its time, by its number or with the entry.
    Note windowsEnded(uint64_t now) {
        Note note;
        if (windowsSummed || windowsWanted(now)) return note;
        windowsSummed = true;
        windowsUntil = 0;
        if (!inWindow(now)) return note;
        ++noted;
        note.kept = true;
        note.first = windowsSum + windowsTold;
        note.second = windowsWhy;
        return note;
    }
};

}
