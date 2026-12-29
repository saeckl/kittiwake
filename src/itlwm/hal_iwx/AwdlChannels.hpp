// SPDX-License-Identifier: GPL-2.0
// The channel list the AWDL interface reports (GET 207, CHANNELS_INFO) and the regulatory
// profile behind it.
// Holds Reply, the layout of the answer matched to Tahoe's; Profile, the channels of the
// current country as the firmware's MCC response gave them, with its generations, the
// fence around the station and the kept profile that comes back in force when the firmware
// refuses a country update; the evidence of the MCC worker and of the last capture; and
// ProfileSnapshot, which is sampled under the peer lock and published to the registry.
// Used by the driver class in ItlIwx.hpp.
#pragma once
#include "AwdlLink.hpp"
#include <stdint.h>
#include <stddef.h>
#include "AwdlParts.hpp"
#include <string.h>
#include "AwdlChannelSwitch.hpp"

namespace awdl_channels {
constexpr unsigned capacity = 400;
struct __attribute__((packed)) Reply {
    uint32_t version, reserved;
    uint16_t count, spec[capacity];
    uint8_t primary[capacity], indoor[capacity], dfs[capacity], passive[capacity];
    uint8_t width40[capacity], width80[capacity], padding[2];
    uint32_t perChannel[capacity], bitmap[capacity];
    uint8_t tail[0x1a9c - 0x190c];
};
static_assert(offsetof(Reply, version) == 0 && offsetof(Reply, count) == 8 &&
              offsetof(Reply, spec) == 0xa && offsetof(Reply, primary) == 0x32a &&
              offsetof(Reply, indoor) == 0x4ba && offsetof(Reply, dfs) == 0x64a &&
              offsetof(Reply, passive) == 0x7da && offsetof(Reply, width40) == 0x96a &&
              offsetof(Reply, width80) == 0xafa && offsetof(Reply, perChannel) == 0xc8c &&
              offsetof(Reply, bitmap) == 0x12cc && sizeof(Reply) == 0x1a9c,
              "Tahoe CHANNELS_INFO ABI");

struct Record {
    uint8_t number, dfs, passive, indoor, width40, width80;
};
static_assert(sizeof(Record) == 6, "fixed collector record");
struct Observation {
    bool seen = false;
    uint32_t status = 0;
    unsigned count = 0, used = 0;
    Record selected[4] = {};
    void clear(uint32_t result) {
        seen = true;
        status = result;
        count = used = 0;
    }
};

// The family owns a full typed kernel buffer on both verified entry paths.
// Its external wrapper separately bounds the copy to userspace.
inline bool write(void *out, size_t size, const Record *rows, unsigned count, Observation &last) {
    if (!out || size < sizeof(Reply)) return false;
    auto &r = *static_cast<Reply *>(out);
    memset(&r, 0, sizeof(r));
    r.version = 1;
    r.count = count < capacity ? count : capacity;
    last.clear(0);
    last.count = r.count;
    for (unsigned i = 0; i < r.count; ++i) {
        const Record &row = rows[i];
        r.primary[i] = row.number;
        r.dfs[i] = row.dfs;
        r.indoor[i] = row.indoor;
        r.passive[i] = row.passive;
        r.width40[i] = row.width40;
        r.width80[i] = row.width80;
        if ((row.number == 6 || row.number == 36 || row.number == 44 || row.number == 149)
            && last.used < 4) last.selected[last.used++] = row;
    }
    return true;
}

inline uint16_t country(const char *cc) {
    return (uint16_t(uint8_t(cc[0])) << 8) | uint8_t(cc[1]);
}
inline bool resolved(uint16_t cc) {
    unsigned a = cc >> 8, b = cc & 255;
    return a >= 'A' && a <= 'Z' && b >= 'A' && b <= 'Z' && a != 'X' && cc != 0x5a5a;
}

// Keep the last structurally complete MCC response, even for "00"/"ZZ".
struct MccResponse {
    uint32_t status, count;
    uint16_t domain;
    bool seen;
};

// Main-gate evidence across firmware lifetimes, including duplicate CHUBs.
struct MccWorker {
    enum Skip { None, State, Generation, Epoch, NotPending, Coalesced, SkipCount };
    uint64_t scheduled = 0, ran = 0, sent = 0, failed = 0, notifications = 0;
    uint64_t skips[SkipCount] = {}, byState[5] = {};
    uint8_t recentStates[16] = {};
    unsigned lastSkip = None, lastState = 0, lastNotificationState = 0;
    unsigned lastStatus = UINT32_MAX, lastError = 0;
    bool enteringScan = false;

    void skip(Skip why) { ++skips[why]; lastSkip = why; }
    void notified(unsigned state) {
        recentStates[notifications % sizeof(recentStates)] = state;
        ++notifications;
        lastNotificationState = state;
        if (state < 5) ++byState[state];
    }
    template<class Number, class Bytes> void publish(Number number, Bytes bytes,
                                                    bool pending, bool retry) const {
        number("MccScheduled", scheduled);
        number("MccRan", ran);
        number("MccSent", sent);
        number("MccFailed", failed);
        number("MccLastStatus", lastStatus);
        number("MccLastError", lastError);
        number("MccLastSkip", lastSkip);
        number("MccSkipState", skips[State]);
        number("MccSkipGeneration", skips[Generation]);
        number("MccSkipEpoch", skips[Epoch]);
        number("MccSkipNotPending", skips[NotPending]);
        number("MccCoalesced", skips[Coalesced]);
        number("MccLastState", lastState);
        number("MccEnteringScan", enteringScan);
        number("MccPending", pending);
        number("MccRetryAfterLeave", retry);
        number("MccNotifications", notifications);
        number("MccNotificationState", lastNotificationState);
        bytes("MccRecentStates", recentStates, sizeof(recentStates));
        bytes("MccNotificationsByState", byState, sizeof(byState));
    }
};

// Address-free witnesses of the last accepted MCC capture.
enum class Verdict : uint32_t { Kept, Invalid, Passive, UnknownBits, ConcurrentAllowed, Radar };
struct CaptureRecord {
    uint32_t number, flags, unknown;
    Verdict verdict;
};
static_assert(sizeof(CaptureRecord) == 16, "four u32 collector fields");
struct MccCapture {
    uint64_t generation;
    uint16_t domain;
    unsigned count;
    CaptureRecord records[5];
    // Read only: what the profile says of the other channels, for the record a user sends
    // in: 1, 6, 11 and 13, and 52 to 165. Nothing is decided from these rows.
    struct Seen { uint32_t number, flags; };
    unsigned seenCount;
    Seen seen[32];

    void observe(uint8_t number, uint32_t flags, uint32_t unknown, Verdict verdict) {
        if (number == 36 || number == 40 || number == 44 || number == 48 || number == 149) {
            if (count < 5) records[count++] = {number, flags, unknown, verdict};
        } else if ((number >= 52 && number <= 165) || number == 1 || number == 6 || number == 11 || number == 13) {
            if (seenCount < 32) seen[seenCount++] = {number, flags};
        }
    }
};

// 14 low-band and 37 high-band indices in the BE200 2.4/5 GHz NVM table.
// A new MCC profile replaces the prior list including any omitted suffix.
struct Profile {
    static constexpr unsigned maxChannels = 51;
    Record rows[maxChannels] = {};
    unsigned count = 0;
    uint16_t domain = 0, last51 = 0;
    uint16_t notifiedDomain = 0;
    uint8_t notifiedSource = 0;
    bool lowBand = false, highBand = false, ht = false, vht = false;
    bool seen51 = false;
    uint64_t generation = 0, refreshGeneration = 0;
    Observation last207;
    MccResponse lastMcc = {};
    MccCapture lastCapture = {};

    // A roam can replace the BSS before net80211 leaves RUN.
    bool stationFenced = true;
    uint64_t stationEpoch = 0, replyEpoch = 0, replyGeneration = 0, replies = 0;
    uint8_t replyConcurrent = 0;
    uint64_t history[8] = {}; // What stood at each of the last eight answers, see reply().
    // An MCC request already in flight at loss belongs to the old station.
    uint64_t lostProfileGeneration = 0;
    void leaveStation() {
        if (!stationFenced) lostProfileGeneration = generation;
        stationFenced = true;
        ++stationEpoch;
    }
    // The generation at which the device last stopped. Its station was gone then at the
    // latest, whenever the state machine reports the loss. A profile read from the
    // restarted device is therefore younger than the lost station, and the loss is
    // counted to the stop when the next station is joined. A profile from before the
    // stop is never taken: the stop itself made it invalid.
    uint64_t stopGeneration = 0, lossesCountedToStop = 0;
    bool stoppedSinceJoin = false;
    void deviceStopped() {
        stopGeneration = generation;
        stoppedSinceJoin = true;
    }
    void joinStation(bool countToStop = AWDL_PART_PROFILE_OF_RESTARTED_DEVICE) {
        if (countToStop && stoppedSinceJoin && lostProfileGeneration > stopGeneration &&
            lastCapture.generation > stopGeneration) {
            lostProfileGeneration = stopGeneration;
            ++lossesCountedToStop;
        }
        stoppedSinceJoin = false;
        stationFenced = false;
    }
    bool freshConcurrent44() const {
        if (!domain || lastCapture.domain != domain || lastCapture.generation != generation ||
            generation <= lostProfileGeneration) return false;
        // The link's channel is in the profile: 44 as a channel to send on beside the station
        // (passive with GO_CONCURRENT under DE) or released outright, 149 only released.
        const unsigned link = awdl_link::wire();
        // The trial's link on 6. The rows are the family's 5 GHz list; what the
        // device says of 6 the driver reads from its channel table (low6).
        if (link == awdl_link::social) return low6;
        for (unsigned i = 0; i < count; ++i)
            if (rows[i].number == link && !rows[i].dfs && (link == awdl_link::lower || !rows[i].passive)) return true;
        return false;
    }
    // Direct traffic on a channel of the station (a second primary): the profile holds the
    // channel as one to send on, outright or beside the station, and it is no radar channel.
    bool direct(uint8_t channel) const {
        if (!inForce() || generation <= lostProfileGeneration) return false;
        for (unsigned i = 0; i < count; ++i)
            if (rows[i].number == channel) return !rows[i].dfs;
        return false;
    }
    // The profile releases both 44 and 149 for sending by themselves (as under US, not under
    // DE, where 44 is a channel only beside the station). Only the family's plan then says
    // which of the two it uses, so the link does not start before the plan is known.
    bool planDecides() const {
        if (!inForce() || !countryReady()) return false;
        bool lower = false, upper = false;
        for (unsigned i = 0; i < count; ++i) {
            if (rows[i].passive || rows[i].dfs) continue;
            lower = lower || rows[i].number == awdl_link::lower;
            upper = upper || rows[i].number == awdl_link::upper;
        }
        return lower && upper;
    }
    /* The channel of the link, from the family's plan and the profile. The family plans
     * AWDL on 149 where the country releases it and the station is outside 36 to 48; the
     * link follows only where the profile releases 149 for sending (ACTIVE, no radar).
     * A plan that names 44, or none of the two, leaves the link on 44. Without a plan or a
     * profile the channel stays as it is. forced: the registry key of a test asks for 149,
     * the profile still decides. */
    enum LinkWhy : uint8_t { LinkPlanLower, LinkNoPlan, LinkNoProfile, LinkUpperAbsent, LinkUpperPassive,
                             LinkUpperRadar, LinkPlanBoth, LinkUpper, LinkForced, LinkReasons };
    uint8_t linkChannel(bool planKnown, unsigned plan44, unsigned plan149, uint8_t current, LinkWhy &why, bool forced = false) const {
        if (!forced) {
            if (!planKnown) { why = LinkNoPlan; return current; }
            if (!plan149) { why = LinkPlanLower; return awdl_link::lower; }
            if (plan44) { why = LinkPlanBoth; return awdl_link::lower; }
        }
        if (!inForce() || !countryReady()) { why = LinkNoProfile; return forced ? uint8_t(awdl_link::lower) : current; }
        for (unsigned i = 0; i < count; ++i) {
            if (rows[i].number != awdl_link::upper) continue;
            if (rows[i].dfs) { why = LinkUpperRadar; return awdl_link::lower; }
            if (rows[i].passive) { why = LinkUpperPassive; return awdl_link::lower; }
            why = forced ? LinkForced : LinkUpper;
            return awdl_link::upper;
        }
        why = LinkUpperAbsent;
        return awdl_link::lower;
    }

    /* A profile that was in force when it was invalidated is kept aside. On hardware the
     * firmware refused the country update that follows its own notification (status 4,
     * illegal) while the station was joined. It changed nothing, and without the kept
     * profile the driver has none for as long as the station stays joined: no arm until
     * Wi-Fi is switched off and on. After such a refusal the kept profile of the same
     * country is in force again. A stop of the device or a new SKU forgets it. */
    struct Kept {
        bool valid = false;
        Record rows[maxChannels] = {};
        unsigned count = 0;
        uint16_t domain = 0;
        MccCapture capture = {};
    } kept;
    uint64_t keptRestored = 0, keptRefused = 0;
    bool inForce() const {
        return count && domain && lastCapture.domain == domain && lastCapture.generation == generation;
    }
    void forget() { kept.valid = false; }
    void invalidate() {
        if (inForce()) {
            kept.valid = true;
            memcpy(kept.rows, rows, sizeof(rows));
            kept.count = count;
            kept.domain = domain;
            kept.capture = lastCapture;
        }
        ++generation; count = 0; domain = 0; refreshGeneration = 0;
    }
    // The firmware refused the update asked at requestGeneration for this country and
    // changed nothing. True when the kept profile is in force again.
    bool restoreRefused(uint64_t requestGeneration, uint16_t requested) {
        if (!kept.valid || generation != requestGeneration || count || domain ||
            kept.domain != requested || !resolved(requested)) { ++keptRefused; return false; }
        memcpy(rows, kept.rows, sizeof(rows));
        count = kept.count;
        domain = kept.domain;
        lastCapture = kept.capture;
        lastCapture.generation = generation;
        ++keptRestored;
        return true;
    }
    void countryChanged(uint16_t cc) {
        // A GET 51 during an in-flight MCC read must not retire the matching
        // response. Its applied domain is checked on publication and on read.
        if (count && (domain != cc || !resolved(cc))) invalidate();
    }
    void received51(uint16_t cc) {
        if (seen51 && cc != last51) countryChanged(cc);
        last51 = cc;
        seen51 = true;
    }
    bool countryReady() const {
        return seen51 && resolved(last51) && (!domain || domain == last51);
    }
    // The administrator's key. With it the family is told 44 beside a
    // station outside 36 to 48 when the profile releases 149 for sending and not 44 (as
    // under DE): what the family plans for 44 the radio does on 149 (awdl_link::alias).
    bool aliasOffer = false;
    bool sendsOn(unsigned number) const {
        for (unsigned i = 0; i < count; ++i)
            if (rows[i].number == number && !rows[i].passive && !rows[i].dfs) return true;
        return false;
    }
    // The alias on 6 (AwdlLink.hpp). alias6Offer is its key;
    // low6 says the device holds 6 as a channel to send on (set by the driver each second).
    // Where both keys are set, 6 is taken.
    bool alias6Offer = false, low6 = false;
    unsigned aliasTarget(uint8_t primary) const {
        if (!awdl_link::aliasFits(primary) || sendsOn(awdl_link::lower)) return 0;
        if (alias6Offer && low6) return awdl_link::social;
        return aliasOffer && sendsOn(awdl_link::upper) ? awdl_link::upper : 0;
    }
    bool aliasFor(uint8_t primary) const { return aliasTarget(primary) != 0; }
    // Only valid, known, non-DFS GO_CONCURRENT candidates survive capture as passive.
    unsigned select(uint8_t primary, Record *out, uint8_t &concurrent) const {
        concurrent = 0;
        unsigned used = 0;
        for (unsigned i = 0; i < count; ++i) {
            const auto &row = rows[i];
            if (row.passive) {
                // With the station beside 44 in its band segment, 44 stays a candidate.
                const bool beside = row.number == 44 && (awdl_link::beside(44,primary) || aliasFor(primary));
                if (stationFenced || !primary || (primary != row.number && !beside)) continue;
                if (!beside) concurrent = primary;
            }
            out[used++] = row;
        }
        return used;
    }
    // Whether the last answer no longer says what the family would be told now: 44 offered
    // or not, and the station channel offered as concurrent. The family asks only when it is
    // told to, so after a move of the station to another channel it keeps the old answer.
    bool answerOutdated(uint8_t primary) const {
        if (!replies || !primary || stationFenced || !countryReady() || !inForce()) return false;
        bool with44 = false;
        uint8_t concurrent = 0;
        for (unsigned i = 0; i < count; ++i) {
            const auto &row = rows[i];
            if (row.passive) {
                const bool beside = row.number == 44 && (awdl_link::beside(44,primary) || aliasFor(primary));
                if (primary != row.number && !beside) continue;
                if (!beside) concurrent = primary;
            }
            if (row.number == 44) with44 = true;
        }
        const bool told44 = history[(replies - 1) % 8] >> 16 & 1;
        return with44 != told44 || concurrent != replyConcurrent;
    }
    // One reminder for each state of station and profile, and one more if it went unheard.
    uint64_t remindedGeneration = 0, remindedEpoch = 0, remindedNs = 0, reminders = 0;
    uint8_t remindedTimes = 0;
    static constexpr uint64_t remindAgainNs = 10000000000ull;
    bool remindNow(uint8_t primary, uint64_t nowNs) {
        if (!answerOutdated(primary)) return false;
        if (remindedGeneration != generation || remindedEpoch != stationEpoch) {
            remindedGeneration = generation; remindedEpoch = stationEpoch; remindedTimes = 0;
        } else if (remindedTimes >= 2 || nowNs < remindedNs + remindAgainNs) return false;
        ++remindedTimes; ++reminders; remindedNs = nowNs;
        return true;
    }
    bool reply(void *data, size_t size, uint8_t primary) {
        uint8_t concurrent = 0;
        Record selected[maxChannels];
        unsigned used = countryReady() ? select(primary, selected, concurrent) : 0;
        if (!write(data, size, selected, used, last207)) return false;
        {   // What stood at this answer.
            bool with44 = false;
            for (unsigned i = 0; i < used; ++i) if (selected[i].number == 44) with44 = true;
            history[replies % 8] = uint64_t(used) | uint64_t(with44) << 16 | uint64_t(seen51) << 17 | uint64_t(resolved(last51)) << 18 |
                uint64_t(count != 0) << 19 | uint64_t(stationFenced) << 20 | uint64_t(primary) << 24 | generation << 32;
        }
        ++replies;
        replyGeneration = generation;
        replyEpoch = stationEpoch;
        replyConcurrent = concurrent;
        return true;
    }
};

// Sample under the peer lock; create registry objects only after releasing it.
struct ProfileSnapshot {
    uint16_t domain, notifiedDomain;
    uint8_t notifiedSource, skuBands;
    bool refreshPending;
    uint64_t generation;
    unsigned count, available, recordCount;
    Record records[4];
    MccResponse lastMcc;
    MccCapture lastCapture;

    uint64_t replies;
    uint8_t concurrent;
    bool stale;
    uint64_t keptRestored = 0, keptRefused = 0;
    bool stationFenced = false;

    void capture(const Profile &p, uint8_t primary) {
        domain = p.domain;
        keptRestored = p.keptRestored;
        keptRefused = p.keptRefused;
        stationFenced = p.stationFenced;
        notifiedDomain = p.notifiedDomain;
        notifiedSource = p.notifiedSource;
        refreshPending = p.refreshGeneration && p.refreshGeneration == p.generation;
        generation = p.generation;
        Record selected[Profile::maxChannels];
        count = p.select(primary, selected, concurrent);
        available = p.countryReady() ? count : 0;
        if (!available) concurrent = 0;
        replies = p.replies;
        stale = replies && (p.replyConcurrent != concurrent ||
            (p.replyConcurrent && (p.replyEpoch != p.stationEpoch || p.replyGeneration != generation)));
        skuBands = p.lowBand | (p.highBand << 1) | (p.ht << 2) | (p.vht << 3);
        lastMcc = p.lastMcc;
        lastCapture = p.lastCapture;
        if (concurrent && lastCapture.generation == generation && lastCapture.domain == domain) {
            for (unsigned i = 0; i < lastCapture.count; ++i) {
                auto &row = lastCapture.records[i];
                if (row.number == concurrent && row.verdict == Verdict::Passive)
                    row.verdict = Verdict::ConcurrentAllowed;
            }
        }
        recordCount = 0;
        for (unsigned i = 0; i < count && i < Profile::maxChannels && recordCount < 4; ++i) {
            const Record &r = selected[i];
            if (r.number == 6 || r.number == 36 || r.number == 44 || r.number == 149)
                records[recordCount++] = r;
        }
    }

    template<class Number, class Bytes> void publish(Number number, Bytes bytes) const {
        number("ChannelProfileDomain", domain, 16);
        number("ChannelNotifiedDomain", notifiedDomain, 16);
        number("ChannelNotifiedSource", notifiedSource, 8);
        number("ChannelRefreshPending", refreshPending, 8);
        number("ChannelProfileGeneration", generation, 64);
        number("ChannelProfileRestored", keptRestored, 64);
        number("ChannelProfileNotRestored", keptRefused, 64);
        number("ChannelStationFenced", stationFenced, 8); // the first re-arm refusal, shown
        number("ChannelProfileCount", count, 32);
        number("ChannelAvailableCount", available, 32);
        number("Channel207Replies", replies, 64);
        number("Channel207ConcurrentStale", stale, 8);
        number("ChannelConcurrentPrimary", concurrent, 8);
        number("ChannelSkuBands", skuBands, 8);
        bytes("ChannelProfileRecords", records, recordCount * sizeof(Record));
        if (lastCapture.domain) {
            number("ChannelCaptureDomain", lastCapture.domain, 16);
            number("ChannelCaptureGeneration", lastCapture.generation, 64);
            bytes("ChannelCaptureRecords", lastCapture.records, lastCapture.count * sizeof(CaptureRecord));
            bytes("ChannelCaptureSeen", lastCapture.seen, lastCapture.seenCount * sizeof(MccCapture::Seen));
        }
        if (lastMcc.seen) {
            number("ChannelMccStatus", lastMcc.status, 32);
            number("ChannelMccDomain", lastMcc.domain, 16);
            number("ChannelMccCount", lastMcc.count, 32);
        }
    }
};
}
