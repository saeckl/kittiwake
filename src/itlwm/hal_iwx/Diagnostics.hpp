// SPDX-License-Identifier: GPL-2.0
// Diagnostics for testers: what happened, in the order it happened, so that a report like
// "the first transfer was fast, the second one hung" can be read afterwards. Window says
// until when a build keeps them, Journal keeps the last events, Transfers keeps one row
// per transfer. Pure logic without kernel types; the caller passes both clocks in.
//
// Everything here is numbers: counts, codes, octets and times. Nothing takes an address
// or a name, and nothing may be added that does. The records leave the Mac in the
// installer's diagnostics bundle.
//
// Used by ItlIwx.hpp. The wiring and the publication are in ItlIwxDiagnostics.inc; the
// reader's lines are in tools/be200_reader/diagnostics.py.
//
// Where the records go: the IORegistry only (KGP_BE200_DIAG_*). The driver is loaded by
// the boot loader and is no file of the system, and macOS drops the log lines of such a
// driver: none of its lines reaches the system log. The
// records therefore live as long as the driver is loaded. A reboot ends them.
#pragma once
#include <stdint.h>

namespace diagnostics {

/* Until when this build keeps ordinary diagnostics.
 *
 * SET BOTH DATES ANEW FOR EVERY RELEASE (docs/BUILD.md, "For every release").
 * buildUtc is the day the release is built, endUtc the day its diagnostics end; the
 * installer's release.json names the same end as "diagnostics_until".
 * BE200_DIAGNOSTICS_TEST fails if the end is not after the build or lies too far out,
 * and compares it with that file.
 *
 * A beta is used for a few weeks and then replaced. Testers who stay on it must not be
 * recorded for ever, so after endUtc the build keeps errors only.
 *
 * The state is worked out from the wall clock every time it is asked for and stored
 * nowhere: it changes by itself at the end, and needs no reboot and no setting.
 *
 * A clock before buildUtc is a wrong clock (an empty RTC battery, a reset of the NVRAM).
 * It counts as outside the window. The other choice would let a Mac that starts in the
 * past at every boot record without end. Such a Mac records again by itself once the
 * network has set its time.
 *
 * Troubleshooting. A tester's bundle with errors only and "ended": the build is past
 * its date, the current release records again. "clock before the build": the Mac's date
 * is wrong; set date and time. */
struct Window {
    static constexpr uint64_t buildUtc = 1797984000; // 2026-12-23 00:00 UTC
    static constexpr uint64_t endUtc = 1799971200;   // 2027-01-15 00:00 UTC
    enum State : uint64_t { Running, Ended, ClockBeforeBuild };
    static constexpr State state(uint64_t utcSeconds) {
        return utcSeconds < buildUtc ? ClockBeforeBuild : utcSeconds < endUtc ? Running : Ended;
    }
};

/* The last events, each with the time since boot and the wall clock.
 *
 * Kinds before FirstOrdinary are kept in every state of the window: they are what a
 * user would report anyway. The others are kept only while the window runs.
 *
 * note() may be called from any context and from several at once: it reads no lock and
 * allocates nothing. Writers claim their entry by an atomic count. An entry's kind is
 * None while it is being written, and a reader of a published copy skips such an entry.
 *
 * The two values of an entry, by kind (the reader names them):
 *   Loaded           the end of the window, 0
 *   StartFailed      the error, the life of the device
 *   DeviceFaulted    the device's error ids (UMAC << 32 | LMAC), the last command
 *   RestartsLimited  the cause, the calm in ms
 *   HoldNotLifted    what last refused the lift (awdl_switch::Recovery::Blocker), refused passes so far
 *   ArmTriesSlowed   the last reason, refusals in a row
 *   DeviceRestarted  the cause (awdl_switch::Recovery::Cause), the calm in ms
 *   StationJoined    the channel, 0
 *   StationLeft      0, 0
 *   Armed            arms by the driver so far, 0
 *   ArmRefused       the reason (ArmNotReady), refusals in a row
 *   PeerChanged      1 by a request of the device, 2 the second peer took the place, 0
 *   XBegan, XEnded   0, 0
 *   TransferBegan    the transfer's number, 0
 *   TransferEnded    the transfer's number, why (Transfers::End)
 *   AirDropPeerAnswered, AirDropPeerRenamed, AirDropAnswerRanOut
 *                    the answers standing at the host now, how many in this second
 *   RealTimeTrafficAsked
 *                    what was asked (awdl_traffic::Asked::What, and
 *                    awdl_traffic::notAccepted more if the driver did not accept), the
 *                    service (awdl_traffic::Asked::Service)
 *   RealTimeTrafficForm
 *                    the picture of a request that was not read (awdl_traffic::Form)
 *   RealTimeSetupAsked
 *                    a request of the family while it set a peer up for real-time traffic:
 *                    its number (awdl_realtime::notAccepted more if the driver did not
 *                    accept; awdl_realtime::told more for the driver's message to the
 *                    family), and on or off for 344, the opcode for 143 and the message
 *                    51, the windows told and the octets kept or the reason of a
 *                    refusal for 149; or one of the events of the frame for that peer,
 *                    whose first values AwdlRealTimePeer.hpp lists
 * A second in which one transfer ends and the next begins notes the end first.
 *
 * The three AirDrop kinds are for a device that the host's Finder lists twice or not at
 * all (NanAnnounce.hpp, PeerAnswers): an answer made for a device that had none standing,
 * one made under another instance while the device's old one stood, and one that ran
 * out. Troubleshooting a device listed twice: a "renamed" near that time, or an
 * "answered" with one more standing and a "ran out" up to two minutes later, is an old
 * answer of ours beside the new one. None of them near it: no answer of ours is in it,
 * and the second entry does not come from this driver.
 *
 * The two real-time kinds are for Sidecar (AwdlTrafficRegistration.hpp): a service asked
 * for low delay to one peer, and the driver accepted without serving it. The controller
 * notes them where it answers the request (AirportVirtualIOCTL.cpp). Troubleshooting a
 * Sidecar session that ends with the alert about other sessions: no such event near that
 * time means the request did not reach the driver; "begin, accepted" and a session that
 * still ends means the system dropped it for another reason, which the host log names.
 * On the family this driver runs under, the request does not reach the driver at all: the
 * family answers it, and what it asks of the driver for that is the third real-time kind
 * (AwdlRealTimePeer.hpp, which says how to read a Sidecar try from these events). */
struct Journal {
    enum Kind : uint64_t {
        None,
        Loaded, StartFailed, DeviceFaulted, RestartsLimited, HoldNotLifted, ArmTriesSlowed,
        FirstOrdinary,
        DeviceRestarted = FirstOrdinary, StationJoined, StationLeft, Armed, ArmRefused, PeerChanged,
        XBegan, XEnded, TransferBegan, TransferEnded,
        AirDropPeerAnswered, AirDropPeerRenamed, AirDropAnswerRanOut,
        RealTimeTrafficAsked, RealTimeTrafficForm, RealTimeSetupAsked,
        Kinds
    };
    static constexpr bool keeps(Kind kind, Window::State state) {
        return kind != None && kind < Kinds && (kind < FirstOrdinary || state == Window::Running);
    }
    struct Entry { uint64_t uptimeMs, utcSeconds, kind, first, second; };
    static constexpr unsigned depth = 64;
    struct Record {
        uint64_t version = 1;
        uint64_t total = 0;      // events kept since the driver was loaded; the newest depth of them are below
        uint64_t leftOut = 0;    // ordinary events that came while the window did not run
        uint64_t publishedUptimeMs = 0, publishedUtcSeconds = 0;
        Entry entries[depth] = {};
    } record;

    // True: the event was kept.
    bool note(Kind kind, uint64_t first, uint64_t second, uint64_t uptimeMs, uint64_t utcSeconds) {
        if (!keeps(kind, Window::state(utcSeconds))) {
            __atomic_fetch_add(&record.leftOut, 1, __ATOMIC_RELAXED);
            return false;
        }
        const uint64_t number = __atomic_fetch_add(&record.total, 1, __ATOMIC_RELAXED);
        Entry &entry = record.entries[number % depth];
        __atomic_store_n(&entry.kind, uint64_t(None), __ATOMIC_RELEASE);
        entry.uptimeMs = uptimeMs;
        entry.utcSeconds = utcSeconds;
        entry.first = first;
        entry.second = second;
        __atomic_store_n(&entry.kind, uint64_t(kind), __ATOMIC_RELEASE);
        return true;
    }
};

/* One row per transfer. The driver does not know files. It sees octets of data frames to
 * and from AWDL peers, so a transfer is a stretch of bulk data: it begins with a second
 * that carries beginOctetsPerSecond, and ends when no second has carried
 * dataOctetsPerSecond for idleEndMs. Small things (a contact, a link) stay below the
 * line and make no row.
 *
 * A row also ends when the bulk turns around, and the next row begins in that second. A
 * file goes one way, so bulk the other way is the next transfer however short the pause
 * was. The answers to a transfer go the other way as well, but they are a few hundredths
 * of it: a turn needs turnFactor times as much against the row's way as along it.
 *
 * idleEndMs is short, so that files sent one after the other the same way get a row
 * each: choosing the next file takes a person longer than that. The price is that
 * one transfer which stood still for longer and then went on makes two rows. The reader
 * says for every row how long after the row before it began and whether it went the
 * same way, which shows that case.
 *
 * The octets are those of frames on the air, with their headers and with frames that
 * were sent twice: a little more than the file.
 *
 * tick() takes one sample a second, from one context only.
 *
 * Troubleshooting, reading a row. The driver cannot tell a finished transfer from one
 * that hung, both end as DataStopped; these tell them apart:
 *   - lastSecondOctets near the peak: the data ended at full speed, as a finished file
 *     does. Far below the peak: it trickled out.
 *   - queuedWhenDataStopped above 0: frames of ours were still waiting for the peer when
 *     the data stopped. We had more to send and it did not go out.
 *   - longestGapMs: a pause inside the transfer that it recovered from.
 *   - a row that ended as DataStopped, and the next began a few seconds later the same
 *     way: one transfer that stood still for longer than idleEndMs, or two files.
 *     queuedWhenDataStopped above 0 on the first speaks for the stall.
 *   - bySecondPlace near the sum: the peer had no route of its own (the slow place).
 *   - xMs 0 on a long transfer: the second primary never ran for it.
 *   - End DeviceRestarted or DeviceFaulted: the journal row before it says why.
 * A hung transfer that was cancelled later than idleEndMs has ended as DataStopped
 * before the user cancelled. */
struct Transfers {
    static constexpr uint64_t beginOctetsPerSecond = 128*1024, dataOctetsPerSecond = 16*1024;
    static constexpr uint64_t idleEndMs = 3000;
    static constexpr uint64_t turnFactor = 4;
    enum End : uint64_t { Open, DataStopped, LinkWentDown, DeviceRestarted, DeviceFaulted, DiagnosticsEnded, TurnedAround };

    // The octet counts and the count of peer changes run on from the driver's load.
    struct Sample {
        uint64_t uptimeMs = 0, utcSeconds = 0;
        uint64_t toUs = 0, fromUs = 0, bySecondPlace = 0;
        uint64_t peerChanges = 0;
        uint64_t queuedForRoute = 0;  // frames of ours waiting in the route's queue now
        uint64_t deviceLife = 0;
        bool xRuns = false, linkUp = false, deviceFaulted = false;
    };
    struct Entry {
        uint64_t number;                 // from 1; 0 is an entry never used
        uint64_t beganUptimeMs, beganUtcSeconds;
        uint64_t lengthMs;               // from the begin to the last second with data
        uint64_t toUs, fromUs;           // octets
        uint64_t bySecondPlace;          // of both, those to and from the peer on the second place
        uint64_t peakOctetsPerSecond, lastSecondOctets;
        uint64_t longestGapMs;
        uint64_t xMs;                    // how long the second primary ran during it
        uint64_t peerChanges;
        uint64_t queuedWhenDataStopped;
        uint64_t end;                    // an End; Open while it runs
    };
    static constexpr unsigned depth = 32;
    struct Record {
        uint64_t version = 1;
        uint64_t total = 0;              // transfers begun since the driver was loaded
        uint64_t publishedUptimeMs = 0, publishedUtcSeconds = 0;
        Entry entries[depth] = {};
    } record;

    /* What one tick did. It ends one row at most and begins one at most. A row never
     * ends in the tick it began in, so a tick with both ended the row before the new one. */
    struct Step {
        bool began = false, ended = false;
        uint64_t beganNumber = 0, endedNumber = 0;
        End why = Open;
    };

    bool open() const { return current != nullptr; }

    // recording: the window runs. Outside it no transfer begins, and an open one ends.
    Step tick(const Sample &now, bool recording) {
        Step step;
        if (!sampled) { last = now; sampled = true; return step; }
        const Second second = {now.uptimeMs - last.uptimeMs, now.toUs - last.toUs, now.fromUs - last.fromUs};
        if (!second.ms) return step;
        const bool steady = cutShort(now, recording, last.deviceLife) == Open;
        if (open() && steady && turnedAround(second)) {
            if (!quietMs) current->queuedWhenDataStopped = last.queuedForRoute;
            end(step, TurnedAround);
        }
        if (!open() && steady && second.octetsPerSecond() >= beginOctetsPerSecond) begin(step, second);
        if (open()) {
            account(now, second);
            const End why = ended(now, recording);
            if (why != Open) end(step, why);
        }
        last = now;
        return step;
    }

private:
    // What one tick adds: the time since the last sample, and the octets each way in it.
    struct Second {
        uint64_t ms, toUs, fromUs;
        uint64_t octetsPerSecond() const { return (toUs + fromUs)*1000/ms; }
    };

    Sample last;
    bool sampled = false;
    Entry *current = nullptr;
    uint64_t quietMs = 0;       // since the last second with data
    uint64_t beganInLife = 0;
    bool towardsUs = false;     // the way the bulk went in the second the row began with

    // The second that crossed the line belongs to the transfer: it begins at the sample before.
    void begin(Step &step, const Second &second) {
        const uint64_t number = ++record.total;
        current = &record.entries[(number - 1) % depth];
        *current = Entry{};
        current->number = number;
        current->beganUptimeMs = last.uptimeMs;
        current->beganUtcSeconds = last.utcSeconds;
        quietMs = 0;
        beganInLife = last.deviceLife;
        towardsUs = second.toUs >= second.fromUs;
        step.began = true;
        step.beganNumber = number;
    }
    void end(Step &step, End why) {
        current->end = why;
        step.ended = true;
        step.endedNumber = current->number;
        step.why = why;
        current = nullptr;
    }
    // A second that would begin a transfer by itself, and whose bulk goes against the row.
    bool turnedAround(const Second &second) const {
        const uint64_t along = towardsUs ? second.toUs : second.fromUs;
        const uint64_t against = towardsUs ? second.fromUs : second.toUs;
        return against*1000/second.ms >= beginOctetsPerSecond && against >= along*turnFactor;
    }
    void account(const Sample &now, const Second &second) {
        const uint64_t octetsPerSecond = second.octetsPerSecond();
        current->toUs += second.toUs;
        current->fromUs += second.fromUs;
        current->bySecondPlace += now.bySecondPlace - last.bySecondPlace;
        current->peerChanges += now.peerChanges - last.peerChanges;
        if (now.xRuns) current->xMs += second.ms;
        if (octetsPerSecond >= dataOctetsPerSecond) {
            if (quietMs > current->longestGapMs) current->longestGapMs = quietMs;
            quietMs = 0;
            current->lengthMs = now.uptimeMs - current->beganUptimeMs;
            current->lastSecondOctets = octetsPerSecond;
            if (octetsPerSecond > current->peakOctetsPerSecond) current->peakOctetsPerSecond = octetsPerSecond;
            return;
        }
        if (!quietMs) current->queuedWhenDataStopped = now.queuedForRoute;
        quietMs += second.ms;
    }
    /* What ends a row whatever its data does: a fault or a restart of the device (life is
     * the device's life the row runs in), or the window's end. No row begins in such a
     * second either, which is why a row cannot end in the tick it began in. */
    static End cutShort(const Sample &now, bool recording, uint64_t life) {
        if (now.deviceFaulted) return DeviceFaulted;
        if (now.deviceLife != life) return DeviceRestarted;
        return recording ? Open : DiagnosticsEnded;
    }
    End ended(const Sample &now, bool recording) const {
        const End cut = cutShort(now, recording, beganInLife);
        if (cut != Open) return cut;
        if (quietMs < idleEndMs) return Open;
        return now.linkUp ? DataStopped : LinkWentDown;
    }
};

/* The octets of data frames to and from AWDL peers, counted where the frames pass.
 * Added from the receive path and from the host's output at once, read by the tick. */
struct Octets {
    uint64_t toUs = 0, fromUs = 0, bySecondPlace = 0;
    void heard(uint64_t octets, bool secondPlace) { add(toUs, octets, secondPlace); }
    void sent(uint64_t octets, bool secondPlace) { add(fromUs, octets, secondPlace); }
    void copyTo(uint64_t &heardSoFar, uint64_t &sentSoFar, uint64_t &bySecondPlaceSoFar) {
        heardSoFar = __atomic_load_n(&toUs, __ATOMIC_RELAXED);
        sentSoFar = __atomic_load_n(&fromUs, __ATOMIC_RELAXED);
        bySecondPlaceSoFar = __atomic_load_n(&bySecondPlace, __ATOMIC_RELAXED);
    }
private:
    void add(uint64_t &direction, uint64_t octets, bool secondPlace) {
        __atomic_fetch_add(&direction, octets, __ATOMIC_RELAXED);
        if (secondPlace) __atomic_fetch_add(&bySecondPlace, octets, __ATOMIC_RELAXED);
    }
};

/* What the tick sees change from one second to the next. */
struct Watched {
    bool stationJoined = false, xRuns = false;
    uint64_t answersForNewPeers = 0, answersUnderAnotherName = 0, answersRanOut = 0;
    // True: the value changed; `seen` is the new one.
    static bool changed(bool &kept, bool seen) {
        if (kept == seen) return false;
        kept = seen;
        return true;
    }
    // By how much a count grew since it was last looked at.
    static uint64_t grown(uint64_t &kept, uint64_t seen) {
        const uint64_t by = seen - kept;
        kept = seen;
        return by;
    }
};

}
