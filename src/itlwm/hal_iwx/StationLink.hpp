// SPDX-License-Identifier: GPL-2.0
// The station's link to its access point, judged by the driver itself: Watch decides when
// the access point has been silent too long, LeaveAfterNan decides how the station
// leaves a device NAN was started on, and UnhandledNotes counts the messages of the
// firmware the driver has no handler for. Pure logic without kernel types; all times are
// nanoseconds of the host's boot clock.
// Used by ItlIwx.hpp. The wiring: ItlIwxBz.inc (a frame of the access point, the leave),
// ItlIwx.cpp (the interface watchdog, the firmware's missed-beacon messages, the message
// dispatcher) and ItlIwxPrivateRx.inc (the diagnostics).
#pragma once
#include <stdint.h>

namespace station_link {

/* Has the station's access point gone silent?
 *
 * On hardware an access point was unplugged while a second one of the same network
 * stayed up. The station remained "associated" for minutes: no missed-beacon report the
 * driver knows came from the firmware, so nothing left the run state, the host kept the
 * link as up and never asked for a new join.
 *
 * The driver therefore judges by what it receives. Every frame the access point sends is
 * a sign of life: a beacon, data, an answer. After silenceNs without one the caller takes
 * the step net80211 has for missed beacons and sends the access point a probe request.
 * A beacon or an answer clears net80211's management timer. Without one its watchdog
 * leaves the run state five seconds later, and that reports the link as down to the host.
 *
 * Why time without any frame, and not a count of missed beacons: with AWDL up the radio
 * shares its time with channel 44, and a healthy station then hears only a part of the
 * beacons (31 to 70 of 98 in ten seconds on hardware, in every shape of the plan). Six
 * seconds without a single frame is many times the longest gap of such a link. Time in
 * which the station cannot be judged does not count: a scan takes the radio off the
 * station's channel, and a management exchange of its own holds the timer.
 *
 * The firmware's own count makes the watch faster, and does not replace it. This firmware
 * reports every beacon the station missed with a message of its own (MISSED_BEACONS,
 * command 0xf6 of the MAC group; the older report does not come). On hardware not one
 * came in fifteen minutes with AWDL sharing the radio, and one came for every beacon from
 * the moment the access point was unplugged: the device knows when it listened, which the
 * driver cannot know. missedInRowForProbe of them with no frame of the access point
 * between, net80211's own threshold and about three seconds, ask for the probe at once.
 * Only their number is used. The message's layout is not in our sources; its length and
 * first words are kept for the reader and decide nothing. A firmware that sends no such
 * message is judged by the silence alone, as before.
 *
 * Troubleshooting:
 *  - The link is reported as down though the access point is there: compare "probes" and
 *    "answered" in the reader. Probes that are all answered mean silences of silenceNs on
 *    a healthy link; find what kept the radio from the station's channel that long.
 *  - The access point is gone and the link stays up: "longest silence" must pass
 *    silenceNs. If it does not, frames with the access point's address still arrive, or
 *    scans follow each other without six seconds between them.
 *  - "not sent" counts probes net80211 could not queue. The watch asks again a second
 *    later, so a count that keeps growing means the station cannot transmit at all.
 *  - Probes "after missed-beacon messages" on a link that is fine mean the firmware
 *    misses beacons the driver does not see either: read "most in a row" and what the
 *    radio did then. An access point that is gone with no such message counted means
 *    this firmware does not send it; the silence alone then takes six seconds. */
struct Watch {
    static constexpr uint64_t silenceNs = 6000000000ull;
    static constexpr unsigned missedBeaconsCommand = 0xf6; // in the MAC configuration group
    static constexpr unsigned missedInRowForProbe = 30;
    static constexpr unsigned reportWordsKept = 5;
    enum class Step { Wait, Probe };
    // What the caller reads of the station once a second.
    struct Station {
        bool associated = false;   // in the run state, as a station
        bool scanning = false;     // the radio leaves the station's channel for a scan
        bool exchangeOpen = false; // net80211's management timer runs
    };
    // Counters for the reader, published as they are: eighteen words.
    struct Log {
        uint64_t probes = 0;           // probe requests asked for after a silence
        uint64_t answered = 0;         // of them ended by a frame of the access point
        uint64_t notSent = 0;          // of them never queued: no management timer followed
        uint64_t givenUp = 0;          // of them ended by leaving the run state
        uint64_t longestSilenceNs = 0; // the longest judged stretch without a frame
        uint64_t silenceNowNs = 0;     // the current one, filled by snapshot()
        uint64_t firmwareReports = 0;  // missed-beacon reports of the firmware
        uint64_t firmwareTrips = 0;    // of them over net80211's threshold
        uint64_t probesAfterMissed = 0;  // of the probes, those asked for by the missed-beacon messages
        uint64_t missedMessages = 0;     // missed-beacon messages of the firmware
        uint64_t missedInRowNow = 0;     // of them with no frame of the access point since, filled by snapshot()
        uint64_t mostMissedInRow = 0;
        uint64_t lastMessageOctets = 0;  // the last message as it came: its length
        uint64_t lastMessageWords[reportWordsKept]{}; // and its first words, little-endian
    } log;

    // A frame the access point sent, of any kind.
    void heard(uint64_t now) {
        if (probing) { probing = false; ++log.answered; }
        if (silentSince) silentSince = now;
        missedInRow = 0;
    }

    // The firmware says the station missed a beacon.
    void missedBeacon(const uint8_t *message, unsigned octets) {
        ++log.missedMessages;
        if (++missedInRow > log.mostMissedInRow) log.mostMissedInRow = missedInRow;
        log.lastMessageOctets = octets;
        for (unsigned word = 0; word < reportWordsKept; ++word) {
            const bool whole = message && 4*word+4 <= octets;
            log.lastMessageWords[word] = whole ? littleEndianWord(message+4*word) : 0;
        }
    }

    // Once a second. Probe: send the access point a probe request now.
    Step tick(const Station &station, uint64_t now) {
        if (!station.associated) {
            if (probing) ++log.givenUp;
            probing = false;
            silentSince = 0;
            missedInRow = 0;
            return Step::Wait;
        }
        // Our probe is out and net80211's timer decides what follows.
        if (probing && station.exchangeOpen) return Step::Wait;
        if (probing) { probing = false; ++log.notSent; }
        // Not to be judged now, or judged from this moment on.
        if (station.scanning || station.exchangeOpen || !silentSince) {
            silentSince = now;
            missedInRow = 0;
            return Step::Wait;
        }
        const uint64_t silence = now-silentSince;
        if (silence > log.longestSilenceNs) log.longestSilenceNs = silence;
        const bool silentTooLong = silence >= silenceNs;
        const bool firmwareMissesBeacons = missedInRow >= missedInRowForProbe;
        if (!silentTooLong && !firmwareMissesBeacons) return Step::Wait;
        // The silence keeps its start: a probe that could not be sent is asked for again.
        probing = true;
        ++log.probes;
        if (!silentTooLong) ++log.probesAfterMissed;
        return Step::Probe;
    }

    void snapshot(uint64_t now) {
        log.silenceNowNs = silentSince ? now-silentSince : 0;
        log.missedInRowNow = missedInRow;
    }

private:
    static uint64_t littleEndianWord(const uint8_t *at) {
        return uint64_t(at[0]) | uint64_t(at[1])<<8 | uint64_t(at[2])<<16 | uint64_t(at[3])<<24;
    }
    uint64_t silentSince = 0; // the last sign of life, or since when the station is judged; 0: not judged
    bool probing = false;     // a probe request was asked for and has no outcome yet
    unsigned missedInRow = 0; // missed-beacon messages since the last frame of the access point
};

/* How the station leaves its access point in a life of the device in which NAN was started.
 *
 * Taking NAN out of the device in order, then the station and its link, and putting a
 * fresh link back for the scan does not work: the first command after that faults the
 * device (UMAC 0x20103069), either a channel-context command of the next join or the
 * scan request before it. Waiting 600 ms does not help, nor does removing the channel
 * contexts NAN has left, nor removing the station's own. The cause inside the firmware
 * is not known. A reference driver for the same firmware goes through a leave and a scan
 * after NAN without a fault, with nearly the same commands for the leave itself; it
 * gives the device no NAN link, schedule or peer.
 *
 * So such a leave sends the device nothing. It asks for a restart of the device, and the
 * scan and the join run on the fresh device. That takes about as long as the recovery
 * from the fault and leaves out the fault, its record and its minute without AirDrop.
 *
 * Not for a device that is already at fault or being stopped: its restart or its stop is
 * on the way and clears NAN with the rest. And not in a life without NAN: that leave is
 * known to work in place and stays as it was.
 *
 * Troubleshooting. Read "restarts of the device at a leave after NAN" in the reader.
 *  - The count rises by one with every roam or loss of the access point once AirDrop's
 *    link has been up: that is the rule at work. Each has a "Restart" row with the
 *    reason leave_after_nan and a calm of 3 s.
 *  - Wi-Fi away for much longer than five seconds at a roam: look at the rows after it.
 *    A device fault or a second restart there is new and has its own row.
 *  - "DEVICE FAULT" with "NAN REMOVED n ms BEFORE" again: NAN was taken out in order
 *    after all, which this rule leaves only to a device that is being stopped. */
struct LeaveAfterNan {
    static constexpr bool byRestart(bool nanStartedInThisLife, bool deviceAtFault, bool deviceStopping) {
        return nanStartedInThisLife && !deviceAtFault && !deviceStopping;
    }
    struct Log {
        uint64_t leaves = 0;    // leaves that were ended by a restart
        uint64_t restarts = 0;  // restarts asked for them; one serves every leave of a life
    } log;
    void leaveHeld(bool restartAsked) {
        ++log.leaves;
        if (restartAsked) ++log.restarts;
    }
};

/* Messages of the firmware that reached the dispatcher and found no handler, by their
 * wide id (the group in the high octet, the command in the low one). The first ids keep a
 * count each; every message is counted in all.
 * Troubleshooting: when the firmware seems not to report something (a missed beacon, a
 * channel switch), read this table after reproducing it. An id that grows only then is the
 * report the driver does not understand yet. */
struct UnhandledNotes {
    static constexpr unsigned kept = 8;
    uint64_t all = 0;
    struct Row { uint64_t id = 0, count = 0; } rows[kept]{};
    void note(uint32_t id) {
        ++all;
        for (auto &row : rows) {
            if (row.count && row.id != id) continue;
            row.id = id;
            ++row.count;
            return;
        }
    }
};

} // namespace station_link
