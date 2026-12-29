// SPDX-License-Identifier: GPL-2.0
// The election as it is heard on the air: which master we follow, and when each peer can
// be reached, from the AW timelines of received frames.
// Beacon decodes a peer's sync or master indication frame. Track keeps one transmitter's
// clock, its slots on 44 and when it was last heard. Election holds 32 tracks and the sync
// master: it acquires a master after two consistent frames, applies the RSSI floor to
// candidates and never to the sync master, takes no root below our own metric while the
// family elects itself, and gives a master up after missed slots or silence. Listening
// keeps the times the radio was on the channel; TreeView is for diagnosis.
//
// Troubleshooting. A transfer that stops, or a device that leaves the Finder, at a change
// of role: read "Follower spells" and the "FollowerSpell" rows. A spell that ends
// "stale_master" lost its master to silence; many short ones mean its sync frames are
// heard too rarely, and "Master's sync frames while we followed" says where they stopped.
// "Master candidates refused, by frame" names why a device heard on 44 was not followed:
// "not above ours" is the usual answer while the family elects itself, "BELOW THE SIGNAL
// FLOOR" a device too weak to follow, "votes short" one not yet heard twice in a row.
// Included by AwdlPeerInput.hpp, AwdlReport.hpp and NanResolve.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlParts.hpp"
#include "AwdlPsf.hpp"
#include "AwdlDataRate.hpp"
#include "NanBlock.hpp"

namespace awdl_air {
using awdl_prediction::Anchor;
using awdl_prediction::Slice;
constexpr unsigned slotUs = 64*1024;
constexpr uint64_t graceNs = 3000000000ULL; // Also the candidate horizon: heard within 3 s.
// Consistent frames that acquire a clock. The second frame is the consistency check.
constexpr unsigned acquireVotes = 2;
// Candidate RSSI floor when the family has not sent its own thresholds (SET 135).
constexpr int defaultRssiThreshold = -78;
// Bounds for a family-supplied floor.
constexpr int weakestRssiThreshold = -95, strictestRssiThreshold = -65;
inline bool same(const uint8_t *a, const uint8_t *b) { return !memcmp(a,b,6); }
inline bool individual(const uint8_t *a) {
    const uint8_t zero[6]{};
    return !(a[0]&1) && !same(a,zero);
}
struct Beacon {
    Anchor a{};
    unsigned distance = 0;
    Slice sync{}, channels{};
    // Keep optional capability evidence separate from election validity.
    awdl_data::RxRates caps{};
    // The sender announces us as its root: one of our own followers. Such a frame gives
    // the sender's clock and channel plan and nothing else. It is never an election input.
    bool follower = false;
    // With `ownFollowers`, a frame that names us as root is decoded when it is a
    // consistent follower frame: distance at least 1, and a parent that is neither missing
    // nor the sender itself. Without it, every frame naming us is refused.
    bool decode(const uint8_t *f, size_t n, const uint8_t *local, const uint8_t *bssid, bool ownFollowers = false) {
        if (n < 40 || !(f[4]&1) || (f[1]&8) || !individual(f+10) || same(f+10,local) ||
            !same(f+16,bssid) || (f[30] != 0 && f[30] != 3)) return false;
        Slice legacy{}, election{};
        bool seenHt = false, seenContainer = false;
        // Vote on the measured TLVs preceding any zero fill.
        for (size_t i=40, limit=awdl_rx::actionHeaderLimit(f,n); i<limit;) {
            if (n-i < 3) return false;
            const unsigned len = awdl_prediction::u16(f+i+1);
            if (len > n-i-3 || f[i] == 29) return false;
            Slice *field = nullptr;
            switch (f[i]) {
            case 4: field = &sync; break;
            case 5: field = &legacy; break;
            case 7:
                caps.readHt(f+i+3,seenHt ? 0 : len);
                seenHt = true;
                break;
            case 17:
                caps.readContainer(f+i+3,seenContainer ? 0 : len);
                seenContainer = true;
                break;
            case 18: field = &channels; break;
            case 24: field = &election; break;
            }
            // A repeated TLV keeps its first copy instead of hiding the sender.
            if (field && !field->p) *field = {f+i+3,len};
            i += 3+len;
        }
        // Decode the known prefix of a longer TLV; only a TLV too short to
        // hold the fields we read makes the frame unusable. A short TLV 24 is ignored.
        if (sync.n < 73 || channels.n < 41 || legacy.n < 21) return false;
        sync.n = 73;
        channels.n = 41;
        if (election.p && election.n < 24) election = {};
        const auto *root = legacy.p+5, *parent = sync.p+21;
        const auto *v = election.p;
        distance = legacy.p[3];
        a.metric = awdl_prediction::u32(legacy.p+11);
        follower = ownFollowers && same(root,local);
        if (distance >= 255 || !a.metric || !individual(root) || !individual(parent)) return false;
        // A follower names its top master in the sync TLV, and that is us.
        if (follower && !same(parent,local)) return false;
        // Outside our own tree neither the root nor the parent may be us.
        if (!follower && (same(root,local) || same(parent,local))) return false;
        if (follower && !distance) return false; // Only we are at distance 0 of our own tree.
        if ((!distance && (!same(root,f+10) || !same(root,parent))) ||
            (distance && (same(root,f+10) || same(parent,f+10)))) return false;
        if (v && (!same(root,v) || !same(parent,v+6) || awdl_prediction::u32(v+20) != a.metric ||
                  awdl_prediction::u32(v+16) != distance)) return false;
        memcpy(a.root,root,6);
        memcpy(a.sender,f+10,6);
        if (awdl_prediction::decodeSchedule(f,sync,channels,{sync.p+33,40},v,a) != awdl_prediction::None)
            return false;
        return a.period == 16 && a.presence == 4 && a.entries == 16 && a.step == 3 &&
            a.common >= 16 && a.until <= slotUs;
    }
};
// A run may cross slot 15. An all-44 plan ends at the caller's
// freshness or coverage boundary, with no artificial gap at sequence wrap.
inline uint32_t run44(uint16_t mask, unsigned slot, unsigned into) {
    if (!(mask & (1u << slot))) return 0;
    if (mask == UINT16_MAX) return UINT32_MAX;
    unsigned count = 1;
    while (mask & (1u << ((slot+count)%16))) ++count;
    return count*slotUs-into;
}
// A candidate remembers why its first vote started another clock.
enum Restart { Advance, Grace, ResumeNoBridge, NewPlanLowStreak, Other, Restarts };
struct Track {
    Anchor a{};
    uint64_t seen = 0;
    uint32_t gp2 = 0;
    unsigned streak = 0, distance = 0;
    uint64_t clockStart = 0, planSince = 0;
    // TLV 18 primaries for the address-free dispatch diagnostics.
    uint8_t channels[16]{};
    awdl_data::RateControl rate{};
    uint64_t lastDataRx = 0;
    // GP2 of the first counted beacon on this candidate clock.
    uint32_t firstVoteGp2 = 0;
    Restart restartCause = Other;
    bool periodAtRestart = false;
    // The master's channel hint and AF period may change before its slot sequence.
    uint8_t nextChannel = 0, masterChannel = 0;
    bool differentPlan(const Beacon &b) const {
        if (a.channelMask != b.a.channelMask || a.common != b.a.common || a.af != b.a.af ||
            (b.sync.p && (nextChannel != b.sync.p[0] || masterChannel != b.sync.p[3]))) return true;
        if (b.channels.n == 41)
            for (unsigned i=0; i<16; ++i)
                if (channels[i] != b.channels.p[6+2*i]) return true;
        return false;
    }
    // Host times of the last three distinct, on-plan AW votes.
    uint64_t voteTimes[3]{}, lastDataActivity = 0;
    // The last frame from this sender was below the candidate RSSI floor.
    bool belowRssiFloor = false;
    // The sender announces us as its root. Its track serves unicast timing only.
    bool follower = false;
    // The 44 slots of a follower's latest frame, before they are combined with the frame before.
    uint16_t lastAnnouncedMask = 0;
    bool sending(uint64_t now) const {
        return lastDataRx && now >= lastDataRx && now-lastDataRx <= 50000000;
    }
    // The last request of this transmitter that asks us for a response.
    uint64_t lastRequestRx = 0;
    // When this transmitter was last heard: its last sync or master indication frame, its
    // last decoded data frame for us, its last request to us, or its acknowledgement of a
    // unicast frame of ours.
    uint64_t lastAckRx = 0;
    uint64_t heardNs() const {
        auto frame = lastDataRx > lastRequestRx ? lastDataRx : lastRequestRx;
        if (AWDL_PART_ACK_COUNTS_AS_HEARD && lastAckRx > frame) frame = lastAckRx;
        return seen > frame ? seen : frame;
    }
    // The current standalone declaration, separate from the election, follower
    // intersection and all advertised masks.
    nan_block::Plan declared{};
    // Exact class and primary on the joined PHY. This never expands the wide link on 44
    // into a different band.
    uint16_t wideSlots = 0;
    uint16_t onPrimary(unsigned ch) const {
        uint16_t mask = 0;
        if (a.channelsKnown)
            for (unsigned i=0; i<16; ++i)
                if (channels[i]==ch) mask |= 1u<<i;
        return mask;
    }
    uint64_t expiryUs() const { return (seen+graceNs)/1000; }
    nan_block::Plan routePlan(bool wide) const {
        return {uint16_t(a.channelMask),uint16_t(wide && a.channelsKnown ? declared.other : 0)};
    }
    void readChannels(Slice seq) {
        declared = {};
        wideSlots = 0;
        if (!seq.p || seq.n != 41) return;
        for (unsigned i=0; i<16; ++i) {
            channels[i] = seq.p[6+2*i];
            if (seq.p[7+2*i]==128) wideSlots |= 1u<<i;
            const auto kind = nan_block::classify(awdl_link::channel(),80,channels[i],seq.p[7+2*i]);
            if (kind == nan_block::Own) declared.own |= 1u<<i;
            if (kind == nan_block::Other) declared.other |= 1u<<i;
        }
    }
    // How far into its slot an instant lies.
    uint32_t intoSlot(uint32_t stamp) const { return (stamp-gp2+slotUs-a.until)%slotUs; }
    unsigned slotAt(uint32_t stamp, uint64_t host) const {
        return a.channelMask ? timelineSlot(stamp,host) : 16;
    }
    unsigned timelineSlot(uint32_t stamp, uint64_t host) const {
        const unsigned age = stamp-gp2;
        if (!seen || host < seen || host-seen >= graceNs || age >= graceNs/1000) return 16;
        return (uint16_t(a.target-4)/4+(age+slotUs-a.until)/slotUs)%16;
    }
    // Negative means an incompatible timeline. Zero means another frame in this EAW.
    int advance(const Anchor &next, uint32_t rx, bool incumbent, bool beyondGrace = false) const {
        const unsigned aw = uint16_t(next.target-a.target), elapsed = rx-gp2;
        const int64_t residual = int64_t(elapsed)+next.until-a.until-int64_t(aw)*16384;
        const int64_t drift = int64_t(uint32_t(next.phy-a.phy))-elapsed;
        const int64_t guard = int64_t(next.guard)*1024;
        if ((!beyondGrace && aw > 4*(graceNs/1000/slotUs+1)) || residual < -guard || residual > guard ||
            drift < -guard || drift > guard || (!incumbent && a.counter && next.counter && uint32_t(next.counter-a.counter) >= 0x80000000u)) return -1;
        // A missed advertised slot does not break a challenger's track. The
        // clock residual, drift and counter checks above decide consistency.
        return aw/4;
    }
    uint64_t window(uint32_t stamp, uint64_t host, bool unicast) const {
        return windowWith(a.channelMask,stamp,host,unicast);
    }
    // The same window on this timeline for another set of 44 slots, without a copy of the track.
    uint64_t windowWith(uint16_t channelMask, uint32_t stamp, uint64_t host, bool unicast) const {
        if (!seen || host < seen || host-seen >= graceNs) return 0;
        const unsigned age = stamp-gp2;
        if (age >= graceNs/1000) return 0;
        const unsigned phase = age+slotUs-a.until;
        const unsigned slot = (uint16_t(a.target-4)/4+phase/slotUs)%16;
        const unsigned into = phase%slotUs, duration = a.common*1024;
        uint64_t left = unicast ? run44(channelMask,slot,into) :
            (channelMask & (1u<<slot)) && into < duration ? duration-into : 0;
        const uint64_t hostLeft = (graceNs-(host-seen))/1000, gp2Left = graceNs/1000-age;
        if (left > hostLeft) left = hostLeft;
        return left < gp2Left ? left : gp2Left;
    }
};
// secondNs is a second for timers and bins. rootAudibleNs asks whether a device was heard:
// it spans one cycle of sixteen slots (1,048,576 us) with a margin, as a master with a
// single slot on 44 is heard there only once a cycle.
constexpr uint64_t secondNs = 1000000000ULL;
constexpr uint64_t rootAudibleNs = 1250000000ULL; // Direct RX within the preceding cycle.
// Describe what the retired TLV 24 vote veto would have decided.
struct TreeView {
    static constexpr uint64_t audibleNs = 1000000000ULL;
    static constexpr unsigned minimumVoters = 2;
    enum Decision { AllowedNoEvidence, AllowedAgree, AllowedMajority, BlockedMismatch, BlockedMinority, Decisions };
    struct Vote { uint8_t sender[6]{}, root[6]{}; uint64_t seen = 0; uint32_t phy = 0; };
    Vote votes[32]{}; // Same bound as the election peer table.
    uint64_t splits = 0, overflowUntil = 0;
    bool split = false;

    // Count a decoded PSF/MIF once per sender for one second from its covered reception.
    static bool fresh(const Vote &vote, uint64_t now) {
        return vote.seen && now >= vote.seen && now-vote.seen < audibleNs;
    }

    // Expire old votes and detect split episodes for the TLV 24 diagnostic counters.
    void refresh(uint64_t now) {
        const Vote *first = nullptr;
        bool divided = false;
        for (const auto &vote : votes) {
            if (!fresh(vote,now)) continue;
            if (!first) first = &vote;
            else if (!same(first->root,vote.root)) divided = true;
        }
        if (divided && !split) ++splits;
        split = divided;
    }

    // Replace the sender's vote after validating its PSF/MIF election and schedule TLVs.
    void observe(const Anchor &anchor, uint64_t now) {
        refresh(now);
        Vote *oldest = votes;
        for (auto &vote : votes) {
            if (vote.seen && same(vote.sender,anchor.sender)) { oldest = &vote; break; }
            if (vote.seen < oldest->seen) oldest = &vote;
        }
        if (oldest->seen && now >= oldest->seen && now-oldest->seen < audibleNs) {
            if (!same(oldest->sender,anchor.sender)) {
                // Losing a fresh sender makes the tally incomplete until its vote expires.
                const auto expires = oldest->seen+audibleNs;
                if (expires > overflowUntil) overflowUntil = expires;
            }
            else if (anchor.phy == oldest->phy && same(oldest->root,anchor.root)) return;
        }
        oldest->phy = anchor.phy;
        memcpy(oldest->sender,anchor.sender,sizeof(oldest->sender));
        memcpy(oldest->root,anchor.root,sizeof(oldest->root));
        oldest->seen = now;
        refresh(now);
    }

    struct Assessment {
        unsigned voters = 0;
        Decision decision = AllowedNoEvidence;
        // Label the historical TLV 24 decision for the diagnostic edge counter.
        bool wouldRefuse() const {
            return decision == BlockedMismatch || decision == BlockedMinority;
        }
    };

    // Classify the proposed TLV 24 root using one fresh PSF/MIF per non-local sender.
    Assessment assess(const uint8_t *root, uint64_t now) const {
        Assessment result{};
        const Vote *first = nullptr;
        unsigned supporting = 0;
        bool unanimous = true;
        for (const auto &vote : votes) {
            if (!fresh(vote,now)) continue;
            if (!first) first = &vote;
            else if (!same(first->root,vote.root)) unanimous = false;
            ++result.voters;
            if (same(root,vote.root)) ++supporting;
        }
        if (result.voters < minimumVoters || now < overflowUntil) return result;
        if (unanimous) result.decision = supporting ? AllowedAgree : BlockedMismatch;
        else result.decision = supporting*2 >= result.voters ? AllowedMajority : BlockedMinority;
        return result;
    }
};

// The times the radio was on the AWDL channel while the station holds another channel.
// A master's slot outside these spans was never listened to, so it is no missed slot.
struct Listening {
    enum { Spans = 16, GraceSpans = 6, SlotsPerSpan = 64 };
    // An open span is trusted for the longest run the radio stays on the channel, and a slot more.
    static constexpr uint64_t recentNs = 10000000000ULL, openLimitNs = 5ULL*slotUs*1000;
    struct Span { uint64_t from, to; } spans[Spans]{};
    unsigned next = 0;
    uint64_t lastBegan = 0;
    bool open = false;
    // Without a session for a while the radio is taken as listening all the time again.
    bool partial(uint64_t now) const { return AWDL_PART_LISTENED_MISSES && lastBegan && now >= lastBegan && now-lastBegan < recentNs; }
    uint64_t end(const Span &s, uint64_t now) const {
        if (s.to) return s.to;
        const auto limit = s.from+openLimitNs;
        return now < limit ? now : limit;
    }
    void ended(uint64_t now) {
        if (!open) return;
        auto &s = spans[next%Spans];
        s.to = now > s.from ? end(s,now) : s.from+1;
        ++next;
        open = false;
    }
    void began(uint64_t now) {
        ended(now);
        spans[next%Spans] = {now,0};
        lastBegan = now;
        open = true;
    }
    // Whole spans that began after the given time.
    unsigned spansSince(uint64_t from) const {
        unsigned count = 0;
        for (auto &s : spans) if (s.from > from && s.to) ++count;
        return count;
    }
};
struct Election {
    static constexpr unsigned peerCount = 32; // Bounded 802.11 transmitter tracks.
    Track peers[peerCount]{}, master{};
    uint64_t lastPeriodChange = 0, restarts[Restarts]{}, restartCount = 0;
    // Only committed replacements enter the ring. No identities leave this model.
    struct RestartRecord { uint64_t ordinal, reason, sameSender, sameRoot, errorBucket, periodChanged; };
    RestartRecord restartRecords[32]{};
    void recordRestart(const Track &next) {
        const int64_t elapsed = uint32_t(next.gp2-master.gp2);
        const int64_t edge = elapsed + next.a.until - master.a.until;
        const int predicted = int((edge + 8192) / 16384);
        const int error = int16_t(next.a.target-master.a.target-predicted);
        const unsigned magnitude = error < 0 ? -error : error;
        const unsigned bucket = magnitude == 0 ? 0 : magnitude <= 1 ? 1 : magnitude <= 2 ? 2 : 3;
        ++restarts[next.restartCause];
        auto &row = restartRecords[restartCount%32];
        row = {++restartCount,next.restartCause,same(next.a.sender,master.a.sender),
            same(next.a.root,master.a.root),bucket,next.periodAtRestart};
    }
    // Bridge an incumbent clock independently of its 44-slot set.
    uint64_t bridges[3]{}, resumeMissUntil = 0;
    bool awaitingRelock = false, clockRetired = false;
    // Weak is a candidate below the RSSI floor. BelowSelf is a root below the family's self
    // metric while the family elects itself. Each rejected frame counts under one cause.
    enum Reject { Duplicate, NotExpected, NotEligible, Votes, Clock, Weak, BelowSelf, Rejects };
    uint64_t rejects[Rejects]{};
    // Frames outside their advertised 44 slot that re-anchored [incumbent, candidate].
    uint64_t offSlotFrames[2]{};
    // Acquisition time bins, <100 ms, <300 ms, <1 s, <3 s, longer.
    uint64_t acquisitionMs[5]{};
    // The candidate RSSI floor in dBm. It starts at the default and follows the family's
    // election thresholds when a plausible value was observed.
    int rssiThreshold = defaultRssiThreshold;
    uint64_t rssiThresholdSets = 0;
    bool familyRssiThreshold = false;
    // The family's request is a fixed structure of four 32-bit words: a version, then three
    // values whose meaning is not documented. The request interface carries no length, so
    // the caller passes a pointer to that structure and only its version word is checked.
    // Only the first value is read, as a signed dBm floor. A floor stricter than
    // strictestRssiThreshold could hide a nearby peer because of a wrong guess, so such a
    // value is ignored and the current floor stays.
    void observeRssiThresholds(const uint8_t *descriptor) {
        ++rssiThresholdSets;
        if (!descriptor || awdl_prediction::u32(descriptor) != 1) return;
        const int value = int32_t(awdl_prediction::u32(descriptor+4));
        if (value >= weakestRssiThreshold && value <= strictestRssiThreshold) {
            rssiThreshold = value;
            familyRssiThreshold = true;
        }
    }
    bool strongEnough(int dbm) const { return dbm >= rssiThreshold; }
    // The receive path notes the signal of the frame it is about to observe. A weak frame
    // still updates the sender's measured timeline. It only cannot make a new sender our
    // sync master. A sender changes side only when it crosses the floor by the hysteresis
    // margin, so a device near the floor does not flip with every frame.
    static constexpr int rssiHysteresisDb = 3;
    int frameRssiDbm = 0;
    bool frameRssiKnown = false;
    void noteFrameRssi(int dbm) { frameRssiDbm = dbm; frameRssiKnown = true; }
    void forgetFrameRssi() { frameRssiKnown = false; }
    bool frameBelowFloor(const Track &track, const uint8_t *sender) const {
        if (!frameRssiKnown) return false;
        if (!track.seen || !same(track.a.sender,sender)) return frameRssiDbm < rssiThreshold;
        return frameRssiDbm < rssiThreshold+(track.belowRssiFloor ? rssiHysteresisDb : -rssiHysteresisDb);
    }
    // The root the family's latest SET 151 names, when it is not us.
    bool familyNamesOther = false;
    uint8_t familyNamedRoot[6]{};
    // Signal of frames from senders that were not our sync master: below -90 dBm, -84,
    // -78, -72, and stronger. With the lowest and highest value seen.
    uint64_t candidateRssi[5]{};
    int candidateRssiMin = 0, candidateRssiMax = 0;
    // Weak frames accepted as candidates because the family elected their root.
    uint64_t weakOnFamilyTree = 0;
    // Faint frames of a candidate that left its votes alone: with none to keep, and with
    // at least one.
    uint64_t weakKept[2]{};
    // The family's own election view from its latest SET 151.
    bool familyElectsSelf = false;
    uint32_t familySelfMetric = 0;
    uint8_t familyLocal[6]{};
    // A root that does not outrank us while the family elects the Mac. This includes a
    // device that announces us as its root: following it would form a loop.
    /* A master worth following (see AwdlParts.hpp).
     * reachableChannel() is the set of channels the radio can be on; everything below
     * reads it. 6 and 149 are the channels every device names beside its own. */
    uint8_t stationChannel = 0;
    static bool reachableChannel(uint8_t channel, uint8_t station) {
        return channel == awdl_link::channel() || (station && channel == station);
    }
    static constexpr bool socialChannel(uint8_t channel) { return channel == 6 || channel == 149; }
    enum FollowCase { FollowAsBefore, FewAndOwnChannel, FewSlots, EnoughNoData, EnoughWithData, FollowCases };
    static constexpr unsigned followCase(bool familyElectsMac, unsigned reachableSlots, bool ownChannelNamed, bool dataOnTree,
                                         unsigned least = KGP_BE200_AWDL_MASTER_USEFUL) {
        return !familyElectsMac || !least ? FollowAsBefore : reachableSlots < least ? (ownChannelNamed ? FewAndOwnChannel : FewSlots) :
            dataOnTree ? EnoughWithData : EnoughNoData;
    }
    static constexpr bool caseDeclines(unsigned followCase, bool familyRoot = KGP_BE200_AWDL_FAMILY_ROOT) {
        return followCase == FewAndOwnChannel || followCase == FewSlots ||
            (familyRoot && (followCase == EnoughNoData || followCase == EnoughWithData));
    }
    // The slots of a plan on a reachable channel; without the list of channels, its slots on 44.
    unsigned reachableSlots(const Track &t, bool *ownChannelNamed = nullptr) const {
        unsigned slots = 0, named = 0;
        bool own = false;
        for (auto channel : t.channels) {
            if (!channel) continue;
            ++named;
            if (reachableChannel(channel,stationChannel)) ++slots;
            else if (!socialChannel(channel)) own = true;
        }
        if (ownChannelNamed) *ownChannelNamed = own;
        return named ? slots : unsigned(__builtin_popcount(t.a.channelMask));
    }
    uint64_t followDeclined[FollowCases]{};
    unsigned lastFollowCase = 0;
    unsigned followCaseOf(const Track &t, uint64_t now) const {
        bool own = false, data = false;
        const unsigned slots = reachableSlots(t,&own);
        for (auto &other : peers) if (carriesData(other,now) && same(other.a.root,t.a.root)) data = true;
        return followCase(familyElectsSelf && familySelfMetric,slots,own,data);
    }
    bool declinesMaster(const Track &t, uint64_t now) const { return caseDeclines(followCaseOf(t,now)); }
    void countDeclined(const Track &t, uint64_t now) { ++followDeclined[lastFollowCase = followCaseOf(t,now)]; }
    // While the family sets a peer up for real-time traffic or holds one, its election alone
    // says who the root is. If the driver leaves the root role for an iPad's higher metric
    // while the family still names the Mac, no window of ours is reported and the family's
    // wait of 3 s for its first frame to that peer runs out. A Mac with Apple's own hardware
    // is the root of such a group whatever the peer's metric says. With this set, every
    // root counts as below the family's own
    // while the family elects the Mac, and no heard root vetoes the root role.
    bool familyKeepsRoot = false;
    // For the seconds in which the family sets a real-time peer up, no master is acquired
    // at all. The family elects only at the end of a window reported to it,
    // and a follower's report stays open for as long as the master is followed: while the
    // Mac follows a root, even one the family itself named, no window is reported and
    // the family's first frame to the peer misses its 3 s. Standing alone, the Mac reports
    // windows of its own clock (noRoleState()), and the family elects at each of them,
    // as it does on a Mac with Apple's own hardware.
    bool standAlone = false;
    bool belowFamilySelf(const Anchor &anchor) const {
        return familyElectsSelf && familySelfMetric &&
            (familyKeepsRoot || !outranksSelf(anchor.metric,anchor.root,familySelfMetric,familyLocal));
    }
    // Latencies start at the first changed announcement and at the committed adoption, respectively.
    uint64_t changedAt = 0, presenceDue = 0, planAdoptMs[5]{}, presenceResumeMs[5]{};
    uint64_t notExpectedRun = 0, notExpectedBins[5]{};
    static unsigned planBin(uint64_t ns) {
        return ns < 100000000 ? 0 : ns < 500000000 ? 1 : ns < 1000000000 ? 2 : ns <= graceNs ? 3 : 4;
    }
    static unsigned runBin(uint64_t n) {
        return n == 1 ? 0 : n <= 4 ? 1 : n <= 15 ? 2 : n <= 63 ? 3 : 4;
    }
    void publishedPresence(uint64_t now) {
        if (presenceDue && now >= presenceDue) {
            ++presenceResumeMs[planBin(now-presenceDue)];
            presenceDue = 0;
        }
    }
    bool resumeTrack = false;
    uint64_t pauseBegan = 0, resumed = 0;
    void endProfilePause(uint64_t now) {
        if (resumeTrack && (now < pauseBegan || now-pauseBegan > graceNs))
            resetMasterTrack();
        resumed = resumeTrack ? now : 0;
        resumeMissUntil = resumed ? now+graceNs : 0;
        awaitingRelock = following();
    }
    bool reject(Reject why) { ++rejects[why]; return false; }
    void resetMasterTrack() {
        clockRetired = true;
        resumeTrack = false;
        resumed = 0;
        for (auto &t : peers)
            if (t.seen && same(t.a.sender,master.a.sender)) {
                t.streak = 0;
                t.clockStart = 0;
                t.rate = {};
                break;
            }
    }
    // Presence does not re-anchor the master's AW or extend a TX window.
    uint64_t presenceNs = 0, listenFromNs = 0, floorPrevented = 0, longestLossNs[2]{};
    // Kept across a retired master: the radio's own times on the channel do not depend on it.
    Listening listening;
    // Masters given up while the radio shared its time: by missed slots, by silence, and
    // for any other reason, such as a better master or a changed root.
    enum { LostMisses, LostSilence, LostOther, PartialLosses };
    uint64_t lossesPartial[PartialLosses]{};
    uint32_t presenceGP2 = 0;
    unsigned savedMisses = 0;
    enum Hold { TxHold = 1, ScanHold = 2 };
    unsigned localHold = 0;
    bool floorCounted = false;
    // Silences of a sparse master that passed three seconds and did not end the following.
    uint64_t sparseSilenceKept = 0;
    bool sparseCounted = false;
    uint64_t lastHeard() const { return presenceNs > master.seen ? presenceNs : master.seen; }
    void heard(uint32_t rx, uint64_t now) {
        presenceNs = now;
        presenceGP2 = rx;
        savedMisses = 0;
        floorCounted = sparseCounted = false;
    }
    // Validate the 802.11 transmitter field before counting direct evidence of root presence.
    static const uint8_t *transmitter(const uint8_t *frame, unsigned size) {
        if (size < 16 || (frame[0]&3)) return nullptr;
        const unsigned type = frame[0]&12, subtype = frame[0]>>4;
        // Control frames with an explicit TA (BAR, BA, PS-Poll, RTS and CF-End).
        if (type == 12 || (type == 4 && !(subtype == 8 || subtype == 9 || subtype == 10 ||
            subtype == 11 || subtype == 14 || subtype == 15)) || (type != 4 && size < 24)) return nullptr;
        return frame+10;
    }
    // Match only a subtype that actually carries an 802.11 transmitter address.
    static bool transmittedBy(const uint8_t *frame, unsigned size, const uint8_t *root) {
        const auto *sender = transmitter(frame,size);
        return sender && same(sender,root);
    }
    bool fromMaster(const uint8_t *f, unsigned size, uint32_t rx, uint64_t now) const {
        if (!following() || !transmittedBy(f,size,master.a.sender) || now < lastHeard()) return false;
        const auto previous = presenceNs >= master.seen ? presenceGP2 : master.gp2;
        return int32_t(rx-previous) > 0 || now-lastHeard() >= graceNs;
    }
    uint64_t since = 0, heldNs = 0, switches = 0, losses[2]{}, revision = 0;
    // Attribute invalidated queue revisions at the actual election edge.
    enum RevisionCause { RetiredClock, Acquired, RootChanged, ParentChanged, ClockRestart, Multiple, RevisionCauses };
    RevisionCause revisionCause = Acquired;
    uint64_t familySelf = 0, familyMissing = 0, familyAgrees = 0;
    bool following() const { return master.seen != 0; }
    uint64_t followMs(uint64_t now) const { return (heldNs+(since ? now-since : 0))/1000000; }
    void retire(uint64_t now) {
        if (following() && listening.partial(now)) ++lossesPartial[LostOther];
        if (since) heldNs += now-since;
        since = 0;
        changedAt = presenceDue = notExpectedRun = 0;
        master = {};
        resumeTrack = false;
        pauseBegan = resumed = resumeMissUntil = 0;
        awaitingRelock = false;
        presenceNs = listenFromNs = 0;
        savedMisses = 0;
        floorCounted = sparseCounted = false;
        memset(peers,0,sizeof(peers));
        revisionCause = RetiredClock;
        ++revision;
    }
    unsigned expectedMisses(uint64_t now) const {
        const uint64_t slotNs = uint64_t(slotUs)*1000;
        const auto edge = master.seen+uint64_t(master.a.until)*1000;
        const auto from = lastHeard() > listenFromNs ? lastHeard() : listenFromNs;
        const auto first = from > edge ? (from-edge+slotNs-1)/slotNs : 0;
        unsigned misses = savedMisses;
        if (now < edge || !master.a.channelMask) return misses;
        const auto complete = (now-edge)/slotNs;
        if (listening.partial(now)) {
            // Only a master slot that lies wholly inside a span on the channel can be missed.
            for (auto &s : listening.spans) {
                if (!s.from) continue;
                const auto to = listening.end(s,now);
                auto lo = s.from > from ? s.from : from;
                if (lo < edge) lo = edge;
                if (to <= lo) continue;
                const auto begin = (lo-edge+slotNs-1)/slotNs;
                auto end = (to-edge)/slotNs;
                if (end > complete) end = complete;
                if (end > begin+Listening::SlotsPerSpan) end = begin+Listening::SlotsPerSpan;
                for (auto i=begin; i<end && misses<3; ++i)
                    if (master.a.channelMask & (1u<<((master.a.target/4+i)%16))) ++misses;
            }
            return misses;
        }
        for (auto i=first; i<complete && misses<3; ++i)
            if (master.a.channelMask & (1u<<((master.a.target/4+i)%16))) ++misses;
        return misses;
    }
    void hold(Hold reason, bool paused, uint64_t now) {
        const unsigned next = paused ? localHold | reason : localHold & ~reason;
        if (!localHold && next && following()) savedMisses = expectedMisses(now);
        if (localHold && !next) listenFromNs = now;
        localHold = next;
    }
    static constexpr uint64_t sparseSilenceNs = 2*graceNs;
    static constexpr unsigned sparseSlots = 4;
    // The master holds fewer than four slots on 44 in the sequence it advertises, and the
    // radio comes to 44 in sessions only. With the radio on 44 all the time nothing changes.
    bool sparseMaster(uint64_t now) const {
        return AWDL_PART_SPARSE_MASTER_SILENCE && following() && listening.partial(now) && master.a.channelMask &&
            unsigned(__builtin_popcount(master.a.channelMask)) < sparseSlots;
    }
    // Allow at least two 512 TU periods. Count only complete EAWs common to both
    // sequences. Never apply newly widened coverage retrospectively to an older sync.
    static constexpr uint64_t silenceFloorNs = 1050000000ULL;
    uint64_t maskSeen = 0, staleByListen = 0, staleByTime = 0;
    unsigned listenMask = 0;
    void listen(unsigned slots) {
        listenMask = maskSeen==master.seen ? listenMask & slots : slots;
        maskSeen = master.seen;
    }
    // The last frame of the master heard away from 44, after the last one heard on 44. It
    // proves that the master lives and nothing about its clock.
    uint64_t aliveNs = 0, aliveHeard = 0;
    mutable uint64_t aliveKept = 0, aliveKeptFor = 0; // counted once a frame on 44, in a rule that reads only
    void alive(const uint8_t *f, unsigned size, uint64_t now) {
        if (!following() || now<master.seen || !transmittedBy(f,size,master.a.sender)) return;
        aliveNs = now;
        ++aliveHeard;
    }
    bool keptAlive(uint64_t now) const {
        if (aliveNs<=master.seen || now<aliveNs || now-aliveNs>=silenceFloorNs || now-master.seen>=sparseSilenceNs) return false;
        if (aliveKeptFor!=master.seen) { aliveKeptFor = master.seen; ++aliveKept; }
        return true;
    }
    unsigned syncLoss(uint64_t now) const {
        if (!following() || localHold || now<master.seen || now-master.seen<silenceFloorNs) return 0;
        // By the master's own plan, whatever we listen to.
        const bool sparse = master.a.channelMask && unsigned(__builtin_popcount(master.a.channelMask)) < sparseSlots;
        const uint64_t silence = sparse ? sparseSilenceNs : graceNs;
        const unsigned most = sparse ? 4 : 2;
        // Bound silence even with no shared slots or no schedule evidence.
        if (now-master.seen>=silence) return keptAlive(now) ? 0 : 2;
        const unsigned common = maskSeen==master.seen ? listenMask & master.a.channelMask : 0;
        if (!common) return 0;
        const uint64_t width = slotUs*1000ull;
        uint64_t edge = master.seen+master.a.until*1000ull;
        unsigned missed = 0;
        for (unsigned i=master.a.target/4; edge+width<=now; ++i,edge+=width)
            if (edge>=listenFromNs && (common & (1u<<(i%16))) && ++missed==most) return keptAlive(now) ? 0 : 1;
        return 0;
    }
    void countSyncLoss(unsigned why) {
        if (why==1) ++staleByListen;
        if (why==2) ++staleByTime;
    }
    unsigned lossCause(uint64_t now) const {
        if (localHold || !following() || now < lastHeard()) return 0;
        auto age = now-lastHeard();
        // A covered session cannot hear the incumbent during its own REMOVE.
        // Discount only the known blind interval, only until fresh presence.
        if (resumeTrack && resumed && lastHeard() < resumed && now >= resumed) {
            const auto from = lastHeard() > pauseBegan ? lastHeard() : pauseBegan;
            age -= resumed-from;
        }
        if (age < silenceFloorNs) return 0;
        if (now < resumeMissUntil && age < graceNs) return 0;
        // A sparse master sends about one frame a cycle of sixteen slots, and a frame of
        // it was seen missing on the air itself. Three seconds then hold two frames only,
        // and three counted slots are three frames. Six seconds hold five.
        const bool sparse = sparseMaster(now);
        // Both normal expiry and report recovery use the same common slots.
        if (!sparse) return syncLoss(now);
        if (age < (sparse ? sparseSilenceNs : graceNs)) return 0;
        // Silence counts only against times the radio came to the channel and heard nothing.
        return !listening.partial(now) || listening.spansSince(lastHeard()) >= Listening::GraceSpans ? 2 : 0;
    }
    bool expire(uint64_t now) {
        if (!following() || localHold || now < lastHeard()) return false;
        const auto age = now-lastHeard();
        if (age < 1000000000ULL && !floorCounted && expectedMisses(now) >= 3) {
            ++floorPrevented;
            floorCounted = true;
        }
        const unsigned cause = lossCause(now);
        if (!cause) {
            if (age >= graceNs && !sparseCounted && sparseMaster(now)) { ++sparseSilenceKept; sparseCounted = true; }
            return false;
        }
        sparseCounted = false;
        countSyncLoss(syncLoss(now));
        ++losses[cause-1];
        const auto others = lossesPartial[LostOther];
        if (age > longestLossNs[cause-1]) longestLossNs[cause-1] = age;
        retire(now);
        if (listening.partial(now)) {
            ++lossesPartial[cause-1];
            lossesPartial[LostOther] = others;
        }
        return true;
    }
    void invalidatePlan(const uint8_t *sender, uint32_t rx) {
        for (auto &t : peers)
            if (t.seen && same(t.a.sender,sender) && int32_t(rx-t.gp2) > 0) {
                t.a.channelMask = 0;
                // Invalidate X even for a plan without 44.
                t.a.channelsKnown = false;
                t.streak = 0;
                if (following() && same(master.a.sender,sender)) {
                    master.a.channelMask = 0;
                    memset(master.channels,0,sizeof(master.channels));
                }
                return;
            }
    }
    const Track *peer(const uint8_t *dest) const {
        for (auto &t : peers)
            if (t.seen && same(t.a.sender,dest) && same(master.a.root,t.a.root)) return &t;
        return nullptr;
    }
    // Frames of our own followers: decoded, entered as a new follower track, and heard
    // again after more than the freshness time.
    uint64_t followerFrames = 0, followerTracks = 0, followerExpired = 0;
    // One of our own followers was heard. Only its track is written: its clock, its channel
    // plan and its rates, for unicast data and block-ack replies to it. The sync master,
    // the votes, the revision and every other election state stay untouched, and the track
    // carries no votes, so it can never be acquired.
    void observeFollower(const Beacon &beacon, uint32_t rx, uint64_t now) {
        const auto &anchor = beacon.a;
        ++followerFrames;
        auto &track = trackFor(peers,anchor.sender);
        const bool sameSender = track.seen && same(track.a.sender,anchor.sender);
        const bool known = sameSender && track.follower && same(track.a.root,anchor.root);
        const bool fresh = known && now >= track.seen && now-track.seen < graceNs;
        if (fresh && (anchor.sequence == track.a.sequence || anchor.phy == track.a.phy || int32_t(rx-track.gp2) <= 0))
            return;
        if (!known) ++followerTracks;
        else if (!fresh) ++followerExpired;
        const bool restart = !fresh || !track.clockStart || track.advance(anchor,rx,false) < 0;
        const auto previous = track;
        // A follower may announce a narrower plan in its sync frames than in its master
        // indications. The slots both of its last two frames hold on 44 are the ones it
        // serves, and only a change of those is a new plan. Otherwise every other frame
        // would look like one and cancel a frame already leased to it.
        const uint16_t served = restart ? anchor.channelMask : uint16_t(anchor.channelMask & previous.lastAnnouncedMask);
        const bool newPlan = restart || served != previous.a.channelMask;
        track = {anchor,now,rx,0,beacon.distance,restart ? now : previous.clockStart,newPlan ? now : previous.planSince};
        track.a.channelMask = served;
        track.lastAnnouncedMask = anchor.channelMask;
        track.follower = true;
        track.restartCause = restart ? Other : previous.restartCause;
        if (sameSender) {
            if ((!newPlan || AWDL_PART_RATE_FROM_CAPABILITIES) && previous.rate.caps.ht == beacon.caps.ht &&
                previous.rate.caps.vht == beacon.caps.vht) {
                track.rate = previous.rate;
                if (newPlan) track.rate.planChanged();
            }
            if (!restart) track.lastDataRx = previous.lastDataRx;
            track.lastRequestRx = previous.lastRequestRx;
            track.lastDataActivity = previous.lastDataActivity;
        }
        track.rate.announce(beacon.caps);
        track.belowRssiFloor = frameBelowFloor(previous,anchor.sender);
        track.nextChannel = beacon.sync.p ? beacon.sync.p[0] : 0;
        track.masterChannel = beacon.sync.p ? beacon.sync.p[3] : 0;
        track.readChannels(beacon.channels);
    }
    // A transmitter's own track, whatever tree it announces and whether or not we follow
    // a sync master ourselves. Its clock and its data activity belong to the transmitter.
    const Track *transmitter(const uint8_t *ta) const {
        for (auto &t : peers)
            if (t.seen && same(t.a.sender,ta)) return &t;
        return nullptr;
    }
    // A transmitter we measured recently, whatever tree it announces. Unicast data and
    // block-ack replies follow this timeline. The followed tree plays no part.
    const Track *heardTrack(const uint8_t *transmitter, uint64_t now) const {
        for (auto &t : peers)
            if (t.seen && same(t.a.sender,transmitter) && now >= t.seen && now-t.seen < graceNs) return &t;
        return nullptr;
    }
    // Whether a root with this metric and address outranks us as root. A higher metric
    // wins. With equal metrics the larger address wins, compared byte by byte from the
    // first byte, which is the final tie break of the AWDL election order.
    static bool outranksSelf(uint32_t rootMetric, const uint8_t *root, uint32_t selfMetric, const uint8_t *self) {
        return rootMetric > selfMetric || (rootMetric == selfMetric && memcmp(root,self,6) > 0);
    }
    // Recently heard devices whose root outranks us, split by whether they could become our
    // sync master. Only a device above the candidate RSSI floor with at least one 44 slot
    // in its plan may stop our root TX. A device that announces us as root is our own
    // follower and never counts.
    // With needVotes a device counts only once it has the votes of an acquisition: one
    // that is heard now and then cannot be followed, and is then noted as unproven.
    struct RootVeto { bool eligible = false, weakOnly = false, noSlot = false, unproven = false; };
    // A retired vote cannot reappear after our next handoff. Keep the peer's independent
    // data clock.
    uint64_t retiredVoteNs = 0;
    RootVeto rootVeto(uint32_t selfMetric, const uint8_t *self, uint64_t now, bool needVotes = false) const {
        RootVeto veto;
        if (familyKeepsRoot || standAlone) return veto;
        for (auto &t : peers) {
            if (t.seen<=retiredVoteNs) continue;
            if (!t.seen || now < t.seen || now-t.seen >= graceNs || same(t.a.root,self) ||
                !outranksSelf(t.a.metric,t.a.root,selfMetric,self)) continue;
            if (declinesMaster(t,now)) { veto.noSlot = true; continue; } // Nor does one not worth following.
            if (!t.a.channelMask) veto.noSlot = true; // Never on 44: it can never be acquired.
            else if (t.belowRssiFloor) veto.weakOnly = true;
            else if (AWDL_PART_VETO_NEEDS_VOTES && needVotes && t.streak < acquireVotes) veto.unproven = true;
            else veto.eligible = true;
        }
        if (veto.eligible) veto.weakOnly = veto.noSlot = false;
        return veto;
    }
    // Stop following the current sync master without forgetting what was measured. The
    // heard devices keep their timelines for unicast data; none of them keeps a vote.
    void releaseMaster(uint64_t now) {
        if (!following()) return;
        if (since) heldNs += now-since;
        since = 0;
        changedAt = presenceDue = notExpectedRun = 0;
        master = {};
        resumeTrack = awaitingRelock = false;
        pauseBegan = resumed = resumeMissUntil = 0;
        presenceNs = listenFromNs = 0;
        savedMisses = 0;
        floorCounted = sparseCounted = false;
        for (auto &t : peers) t.streak = 0;
        revisionCause = RetiredClock;
        ++revision;
    }
    void observeData(const uint8_t *sender, uint64_t now) {
        const auto *t = transmitter(sender);
        if (t) peers[t-peers].lastDataActivity = peers[t-peers].lastDataRx = now;
    }
    // A request for a response was received from this transmitter: it is there now.
    void observeRequest(const uint8_t *sender, uint64_t now) {
        const auto *t = transmitter(sender);
        if (t) peers[t-peers].lastRequestRx = now;
    }
    bool sending(const uint8_t *dest, uint64_t now) const {
        const auto *t = transmitter(dest);
        return t && t->sending(now);
    }
    // Use the same bounded transmitter lookup for held and live PSF/MIF evidence.
    static Track &trackFor(Track (&tracks)[peerCount], const uint8_t *sender) {
        Track *oldest = tracks;
        for (auto &entry : tracks) {
            if (entry.seen && same(entry.a.sender,sender)) return entry;
            if (entry.seen < oldest->seen) oldest = &entry;
        }
        return *oldest;
    }
    uint64_t shorterPathRefused = 0, parentReroot[2]{};

    // Only a new, on-plan PSF/MIF from the elected transmitter can start its new TLV 24 tree.
    bool parentChangesTree(const Beacon &beacon, uint32_t rx, uint64_t now) const {
        const auto &anchor = beacon.a;
        return following() && same(master.a.sender,anchor.sender) && !same(master.a.root,anchor.root) &&
            now >= master.seen && int32_t(rx-master.gp2) > 0 && anchor.phy != master.a.phy &&
            (anchor.channelMask & (1u << ((uint16_t(anchor.target-4)/4)%16)));
    }

    // Keep an audible data parent or a first hop supplying at least as many covered AW votes.
    bool retainParent(const Track &candidate, uint64_t now) const {
        if (now < master.seen) return true;
        if (now-master.seen >= rootAudibleNs) return false;
        const auto *parent = peer(master.a.sender);
        constexpr uint64_t activeDataNs = 2*rootAudibleNs;
        if (parent && parent->lastDataActivity && now >= parent->lastDataActivity &&
            now-parent->lastDataActivity <= activeDataNs) return true;
        const auto &current = master.voteTimes;
        const auto &votes = candidate.voteTimes;
        return !votes[0] || !current[0] || current[2]-current[0] <= votes[2]-votes[0];
    }

    // A device that carries our data and is heard now. It is on 44 where our data is.
    bool carriesData(const Track &t, uint64_t now) const {
        return t.seen && now >= t.seen && now-t.seen < rootAudibleNs && t.lastDataActivity &&
            now >= t.lastDataActivity && now-t.lastDataActivity <= 2*rootAudibleNs;
    }
    // Our own sync frames go out in the slots our sync master is on 44. A root that is
    // rarely there leaves us nearly silent, and the device we exchange data with then
    // loses us. While such a device is heard on the same tree, it is the sync master to
    // acquire, one hop further from the root, and any other candidate waits. The wait
    // ends by itself within two seconds without data from that device.
    uint64_t dataParentPreferred = 0;
    bool dataParentWaits(const Track &candidate, uint64_t now) const {
        if (carriesData(candidate,now)) return false;
        for (auto &t : peers)
            if (&t != &candidate && carriesData(t,now) && same(t.a.root,candidate.a.root) &&
                t.a.channelMask && !t.belowRssiFloor && !t.follower) return true;
        return false;
    }

    // Apply the PSF/MIF election to the live transmitter track.
    bool observe(const Beacon &beacon, uint32_t rx, uint64_t now, const uint8_t *endorsedRoot = nullptr) {
        const auto before = rejects[NotExpected];
        const bool accepted = observeTrack(beacon,rx,now,trackFor(peers,beacon.a.sender),false,endorsedRoot);
        if (rejects[NotExpected] != before) {
            if (notExpectedRun) --notExpectedBins[runBin(notExpectedRun)];
            ++notExpectedBins[runBin(++notExpectedRun)];
        } else notExpectedRun = 0;
        return accepted;
    }
    // Measure the same clock and votes during a TLV 24 takeover hold.
    // A held challenger has a different root and cannot update the incumbent or its peers.
    bool observeTrack(const Beacon &beacon, uint32_t rx, uint64_t now, Track &track, bool held,
                      const uint8_t *endorsedRoot = nullptr) {
        const auto &anchor = beacon.a;
        const bool incumbent = following() && same(master.a.sender,anchor.sender) && same(master.a.root,anchor.root);
        const bool sameRoot = following() && same(master.a.root,anchor.root);
        const bool higher = !following() || anchor.metric > master.a.metric;
        const bool shorterPath = sameRoot && anchor.metric >= master.a.metric && beacon.distance < master.distance;
        // An incumbent's fresh TLV 24 endorsement permits a tie on a different tree.
        const bool endorsedTie = following() && !sameRoot && anchor.metric == master.a.metric &&
            endorsedRoot && same(anchor.root,endorsedRoot);
        const bool parentChange = !held && parentChangesTree(beacon,rx,now);
        // The RSSI floor applies to a sender that would become our sync master, never to the
        // sender that already is.
        const bool fromSyncMaster = following() && same(master.a.sender,anchor.sender);
        const bool frameWeak = frameBelowFloor(track,anchor.sender);
        if (!held && !fromSyncMaster && frameRssiKnown) {
            ++candidateRssi[frameRssiDbm < -90 ? 0 : frameRssiDbm < -84 ? 1 : frameRssiDbm < -78 ? 2 : frameRssiDbm < -72 ? 3 : 4];
            if (!candidateRssiMin || frameRssiDbm < candidateRssiMin) candidateRssiMin = frameRssiDbm;
            if (!candidateRssiMax || frameRssiDbm > candidateRssiMax) candidateRssiMax = frameRssiDbm;
        }
        // The floor keeps us from choosing a sync master we can barely hear. It does not
        // overrule the family: a sender on the tree the family elected is a candidate.
        const bool onFamilyTree = familyNamesOther && same(anchor.root,familyNamedRoot);
        if (frameWeak && !fromSyncMaster && onFamilyTree && !held) ++weakOnFamilyTree;
        const bool weakCandidate = frameWeak && !fromSyncMaster && !onFamilyTree;
        const bool eligible = !weakCandidate && (higher || shorterPath || endorsedTie || parentChange);
        const bool expected = anchor.channelMask & (1u<<((uint16_t(anchor.target-4)/4)%16));
        int advance = -1;
        const bool resumedIncumbent = incumbent && resumeTrack && resumed && now >= resumed &&
            now-resumed < graceNs;
        if (track.seen && now >= track.seen && (now-track.seen < graceNs || resumedIncumbent) && same(track.a.sender,anchor.sender) &&
            same(track.a.root,anchor.root)) {
            if (anchor.sequence == track.a.sequence || anchor.phy == track.a.phy ||
                int32_t(rx-track.gp2) <= 0) return !held && reject(Duplicate);
            advance = track.advance(anchor,rx,incumbent);
        }
        // A noisy candidate, or a sparse sync stream with other root traffic,
        // can still land on the measured incumbent clock. Never revive a track
        // explicitly cleared by a scan/watchdog or extrapolate across GP2 ambiguity.
        bool incumbentClock = false;
        if (incumbent && !clockRetired && track.clockStart && master.clockStart && now >= master.seen &&
            now-master.seen < uint64_t(UINT16_MAX)*16384*1000 && int32_t(rx-master.gp2) > 0 &&
            (advance < 0 || track.clockStart != master.clockStart || track.streak < acquireVotes)) {
            const int steps = master.advance(anchor,rx,true,true);
            if (steps >= 0) {
                advance = steps;
                incumbentClock = true;
            }
        }
        unsigned votes = advance < 0 ? 0 : track.streak;
        if (incumbentClock) votes = acquireVotes;
        // Every consistent frame counts, inside or outside its advertised 44 slot.
        // Only the signal of this one frame speaks against the sender, and the frame
        // continues the clock its earlier frames set.
        const bool keepsVotes = !incumbent && weakCandidate && advance >= 0 &&
            (higher || shorterPath || endorsedTie || parentChange);
        if (keepsVotes) { if (!held) ++weakKept[votes ? 1 : 0]; }
        else
        if (!eligible && !incumbent) votes = 0;
        else if ((advance || !votes) && votes < acquireVotes) ++votes;
        const bool newPlan = advance < 0 || track.differentPlan(beacon);
        const bool planChange = incumbent && master.differentPlan(beacon);
        if (!held && incumbent && planChange && !changedAt) changedAt = now;
        const bool countedVote = !keepsVotes && (advance != 0 || !track.streak);
        if (!expected && anchor.channelMask) ++offSlotFrames[incumbent ? 0 : 1];
        uint64_t times[3]{};
        if (advance >= 0 && track.streak) memcpy(times,track.voteTimes,sizeof(times));
        if (countedVote) {
            times[0] = times[1];
            times[1] = times[2];
            times[2] = now;
        }
        const auto previousRate = track.rate;
        const auto previousRx = track.lastDataRx;
        const auto previousRequest = same(track.a.sender,anchor.sender) ? track.lastRequestRx : 0;
        const auto previousActivity = same(track.a.sender,anchor.sender) ? track.lastDataActivity : 0;
        bool bridge = false;
        bool restart = advance < 0 || !track.clockStart;
        Restart cause = restart ? (track.seen && now >= track.seen && now-track.seen >= graceNs ?
            Grace : track.seen ? Advance : Other) : track.restartCause;
        if (incumbent && resumeTrack) {
            bridge = (resumedIncumbent || !resumed) && advance >= 0 && anchor.channelMask &&
                (incumbentClock || (track.clockStart == master.clockStart && track.streak == acquireVotes &&
                 master.advance(anchor,rx,true) >= 0));
            resumeTrack = false;
            if (bridge) {
                ++bridges[newPlan ? 1 : 0];
                resumeMissUntil = newPlan && resumed ? resumed+graceNs : 0;
            }
            if (!bridge) { restart = true; cause = ResumeNoBridge; votes = expected ? 1 : 0; }
        } else if (incumbent && track.streak < acquireVotes && newPlan && advance < 0) {
            restart = true;
            cause = NewPlanLowStreak;
            votes = expected ? 1 : 0;
        }
        const auto firstVote = restart || !track.streak ? rx : track.firstVoteGp2;
        const auto clockOrigin = incumbentClock ? master.clockStart : track.clockStart;
        const bool periodChanged = restart ? lastPeriodChange && now >= lastPeriodChange &&
            now-lastPeriodChange <= 1000000000ULL : track.periodAtRestart;
        track = {anchor,now,rx,votes,beacon.distance,restart ? now : clockOrigin,newPlan ? now : track.planSince};
        memcpy(track.voteTimes,times,sizeof(times));
        track.periodAtRestart = periodChanged;
        track.restartCause = cause;
        track.firstVoteGp2 = incumbentClock ? master.firstVoteGp2 : firstVote;
        if ((!newPlan || AWDL_PART_RATE_FROM_CAPABILITIES) && previousRate.caps.ht == beacon.caps.ht &&
            previousRate.caps.vht == beacon.caps.vht) {
            track.rate = previousRate;
            if (newPlan) track.rate.planChanged();
        }
        if (!restart || parentChange) track.lastDataRx = previousRx;
        track.lastRequestRx = previousRequest;
        track.lastDataActivity = previousActivity;
        track.rate.announce(beacon.caps);
        track.belowRssiFloor = frameWeak;
        track.nextChannel = beacon.sync.p ? beacon.sync.p[0] : 0;
        track.masterChannel = beacon.sync.p ? beacon.sync.p[3] : 0;
        track.readChannels(beacon.channels);
        // A held PSF/MIF can qualify for release. Only the live election commits it.
        if (held) {
            const bool qualified = anchor.channelMask && eligible && votes == acquireVotes;
            if (qualified && (standAlone || belowFamilySelf(anchor))) { ++rejects[BelowSelf]; return false; }
            if (qualified && declinesMaster(track,now)) { countDeclined(track,now); return false; }
            return qualified;
        }
        // A frame outside its advertised 44 slot only updates timing (handled above
        // and below). A plan with no 44 slot at all can never be served, so a candidate with
        // one is not acquired, and an incumbent announcing one closes service at once.
        if (!anchor.channelMask) {
            if (incumbent) {
                master.a.channelMask = 0;
                memset(master.channels,0,sizeof(master.channels));
            }
            return reject(NotExpected);
        }
        if (parentChange) {
            // Commit the identity on vote one. Its clock remains unusable until vote three.
            for (auto &other : peers) if (&other != &track) other.streak = 0;
            changedAt = presenceDue = 0;
            master = track;
            clockRetired = true;
            resumeTrack = awaitingRelock = false;
            resumeMissUntil = 0;
            heard(rx,now);
            ++switches;
            revisionCause = RootChanged;
            ++revision;
            ++parentReroot[beacon.distance == 0];
            return false;
        }
        if (!incumbent && !eligible) return reject(weakCandidate ? Weak : NotEligible);
        // While the family elects itself, never acquire a root below our self metric.
        if (!incumbent && (standAlone || belowFamilySelf(anchor))) return reject(BelowSelf);
        if (!incumbent && declinesMaster(track,now)) { countDeclined(track,now); return false; }
        if (!incumbent && sameRoot) {
            const bool dense = times[0] && times[1]-times[0] < secondNs &&
                times[2]-times[1] < secondNs;
            if (retainParent(track,now) || (shorterPath && !dense)) {
                if (shorterPath) ++shorterPathRefused;
                return reject(NotEligible);
            }
        }
        if (AWDL_PART_ACQUIRE_DATA_PARENT && !following() && dataParentWaits(track,now)) {
            ++dataParentPreferred;
            return reject(NotEligible);
        }
        // An AW reset needs acquireVotes consistent observations on the new clock.
        if (votes < acquireVotes) return reject(advance < 0 && incumbent ? Clock : Votes);
        if (!following() || !incumbent) {
            // Acquisition latency from the first counted frame of this clock.
            const uint64_t first = times[0] ? times[0] : times[1] ? times[1] : now;
            const auto ms = now >= first ? (now-first)/1000000 : 0;
            ++acquisitionMs[ms < 100 ? 0 : ms < 300 ? 1 : ms < 1000 ? 2 : ms < 3000 ? 3 : 4];
        }
        if (!incumbent || master.clockStart != track.clockStart) {
            if (!following()) since = now;
            else if (!sameRoot) ++switches;
            if (following()) recordRestart(track);
            if (!following()) revisionCause = Acquired;
            else if (!sameRoot) revisionCause = RootChanged;
            else revisionCause = incumbent ? ClockRestart : ParentChanged;
            ++revision;
            for (auto &other : peers) if (&other != &track) other.streak = 0;
        }
        if (incumbent && anchor.metric != master.a.metric)
            for (auto &other : peers) if (&other != &track) other.streak = 0;
        resumeTrack = false;
        if (awaitingRelock && !bridge) ++bridges[2];
        if (!incumbent || restart) resumeMissUntil = 0;
        awaitingRelock = false;
        clockRetired = false;
        if (!incumbent || master.clockStart != track.clockStart) presenceDue = 0;
        else if (planChange && changedAt && now >= changedAt) {
            ++planAdoptMs[planBin(now-changedAt)];
            presenceDue = now;
        }
        changedAt = 0;
        master = track;
        heard(rx,now);
        return true;
    }
    void family(const uint8_t *e, const uint8_t *local) {
        if (!e) ++familyMissing;
        else if (same(e,local)) ++familySelf;
        else if (following() && same(e,master.a.root) && same(e+6,master.a.sender) &&
                 awdl_prediction::u32(e+16) == master.distance+1 &&
                 awdl_prediction::u32(e+20) == master.a.metric) ++familyAgrees;
    }
    void project(uint8_t *e, uint32_t selfMetric) const {
        memcpy(e,master.a.root,6);
        memcpy(e+6,master.a.sender,6);
        awdl_tx::put32(e+16,master.distance+1);
        awdl_tx::put32(e+20,master.a.metric);
        awdl_tx::put32(e+24,selfMetric);
    }
};
}
