// SPDX-License-Identifier: GPL-2.0
// The peer queue of the AWDL transmit path. Unicast data for the data peer leaves on a queue
// of its own station, with a data TID and a rate configuration that states what our frames
// use. Everything else stays on the queue of station 3. One frame is at the device over both
// queues; the owner, its fence, the settle and the restart are those of the arm. This file
// holds the decisions only: the queue's state (State), the completion as proof
// (CompletionProof), the reports still owed (OwedReports) and the contents of the rate and
// station commands. The driver (class ItlIwx) sends the commands from its worker.
#pragma once
#include "AwdlParts.hpp"
#include "AwdlDataRate.hpp"
#include <stdint.h>
#include <string.h>

namespace awdl_peerq {
// The body of a bundle on the queue of station 3 and of a bundle on the peer queue before
// the device's word: no longer than a single frame may be.
constexpr unsigned singleFrameBody = 2304-26;
constexpr unsigned dataTid = 0;
// The data peer changes only after its predecessor had no unicast
// data for this long and the new destination had at least this many frames since, so that
// two destinations in turn do not move the queue for every frame (on hardware: seven changes in
// one transfer).
constexpr uint64_t peerQuietNs = 3000000000ULL;
constexpr unsigned peerSwitchFrames = 16;
// A removal the device refuses is tried again this many times in all, a second
// apart, so the worker and the close are never held by it; then the device is restarted.
constexpr unsigned removeTries = 3;
constexpr uint64_t removeSpacingNs = 1000000000ULL;
// The device keeps a held frame of the peer queue untried for the
// rest of its session, and the held-frame flush is asked only after the session
// ends, and only beside 44. A frame goes on the peer queue only while the link is beside 44
// and the session is up and ends within this time, so a held one is flushed inside the
// 100 ms held limit when the device ends the session on time. A missing end falls to the
// existing timeout path. After this many held frames the
// queue is off for the boot. A held frame published less than backToBackNs after the
// previous completion on the queue is counted apart from one published later.
constexpr uint64_t sessionRoomUs = 60000;
constexpr unsigned heldTries = 3;
constexpr uint64_t backToBackNs = 2000000ULL;
// On hardware two of three held frames came less than 0.4 ms after the
// previous completion on the queue. A frame goes on the peer queue only this long after it.
constexpr uint64_t spacingNs = backToBackNs;
// With held frames moved to station 3 the queue goes off only after
// this many held frames in a row with no acknowledgement on the queue between them. The
// worst share of held frames seen is one in three, so six in a row by chance is below
// 0.2 %, while a queue the device no longer serves reaches six within a few sessions.
constexpr unsigned heldInRow = 6;
// Unheard frames held in a row, with nothing heard between them, after
// which none leaves unheard: four sessions are two cycles, the age of a waiting packet.
constexpr unsigned unheardInRow = 4;
// Held frames of the queue in one session after which it rests for that
// session: a session of four slots has three slot boundaries inside it, where frames are held.
constexpr unsigned heldInSession3 = 3;
// Peer queues installed in one arm at most: the current one and
// those set aside.
constexpr unsigned peerQueuesMax = 3;
// Unicast frames to the data peer, no two of them a second apart,
// before a queue is opened for it. On hardware a queue opened after one frame served a
// peer that got 22 frames in all.
constexpr unsigned demandFrames = 64;
constexpr uint64_t demandGapNs = 1000000000ULL;
// The completion as the proof on the peer queue: when it may stand
// for the flush, how often it did, and the evidence that ends it (for a hold, SelfReset.hpp).
struct CompletionProof {
    bool off = false;
    // The frame last proved this way, as its index in the arm plus one, and whether no
    // flush of the queue came since.
    uint64_t frame = 0, proved = 0, wrong = 0;
    bool sinceFlush = false;
    // sent: the status is a transmission that succeeded or one that failed with tries.
    bool allowed(bool onPeerQueue, bool matched, bool held, bool sent, bool queueEmpty, bool inSession,
                 bool part = AWDL_PART_PEER_COMPLETION_PROVES) const {
        return part && !off && onPeerQueue && matched && !held && sent && queueEmpty && inSession;
    }
    static uint64_t key(unsigned epoch, unsigned index) { return (uint64_t(epoch) << 32) | (uint64_t(index)+1); }
    void took(unsigned epoch, unsigned index) { frame = key(epoch,index); ++proved; sinceFlush = true; }
    // A report for a frame after its proof: the device still had it.
    bool lateReport(unsigned epoch, unsigned index) {
        if (frame != key(epoch,index)) return false;
        return fail();
    }
    // A flush answer of the queue: frames it names after such a proof were still queued.
    bool flushed(bool namesFrames) {
        const bool bad = sinceFlush && namesFrames;
        sinceFlush = false;
        return bad && fail();
    }
    bool fail() { ++wrong; off = true; frame = 0; sinceFlush = false; return true; }
    // The hold on the proof is over (SelfReset.hpp): completions may stand for the flush again.
    void again() { off = false; }
    // Frames of the peer queue that kept their flush, by the first
    // condition that refused the proof.
    enum Refusal { NotMatched, Held, WithDevice, FlushBusy, Status, RingNotEmpty, OutOfSession, PastFence, Fence, Refusals };
    uint64_t refused[Refusals]{};
    bool refuse(Refusal why) { ++refused[why]; return false; }
    // The ring is empty when its read position stands at its producer. The producer counts
    // on past the ring's length.
    static bool ringEmpty(unsigned queued, unsigned tail, unsigned cur, unsigned length,
                          bool byLength = AWDL_PART_PROOF_RING_BY_LENGTH) {
        if (queued) return false;
        if (!byLength) return tail == cur;
        return length && !(length & (length-1)) && !((tail ^ cur) & (length-1));
    }
};

// The rate configuration for the peer's station, version 4 of the command: the width the
// context sends at, VHT, one stream on the chain our frames leave on, MCS 0 to 7, the long
// guard interval, no LDPC, the OFDM rates from 6 Mbit/s on, and the longest MPDU the peer
// says it receives. Every frame still names its own rate.
struct RateConfig {
    static constexpr unsigned size = 28, stationAt = 0, widthAt = 4, modeAt = 5, chainsAt = 6, shortGuardAt = 7,
        flagsAt = 8, legacyAt = 10, ratesAt = 12, lengthAt = 24, txopAt = 26;
    static constexpr unsigned vhtMode = 2, ofdmRates = 0xff0, streamRates = 0xff, width80 = 2;
    // The longest MPDU by the code a peer announces in its VHT element.
    static constexpr unsigned mpduLength(unsigned code) { return code == 0 ? 3895 : code == 1 ? 7991 : 11454; }
    uint8_t bytes[size]{};
    RateConfig(unsigned station, unsigned chain, bool wide, unsigned mpduCode) {
        bytes[stationAt] = uint8_t(station);
        bytes[widthAt] = wide ? width80 : 0;
        bytes[modeAt] = vhtMode;
        bytes[chainsAt] = uint8_t(chain);
        bytes[legacyAt] = uint8_t(ofdmRates);
        bytes[legacyAt+1] = uint8_t(ofdmRates>>8);
        bytes[ratesAt] = uint8_t(streamRates);
        const unsigned length = mpduLength(mpduCode);
        bytes[lengthAt] = uint8_t(length);
        bytes[lengthAt+1] = uint8_t(length>>8);
    }
    // From the peer's fields, as Linux fills the command for a
    // station: the mode the peer receives, every chain given, a guard interval bit for
    // each width the peer takes the short one at, LDPC and STBC as it receives them, and
    // for each stream the MCS its map allows (HT: its MCS octet). At 20 MHz no VHT MCS 9.
    // The second stream only when asked for. `wide` is 80 MHz and needs a VHT peer.
    static constexpr unsigned htMode = 1, stbcFlag = 1, ldpcFlag = 2;
    static constexpr unsigned streams(const awdl_data::RxRates &caps) {
        return caps.vht ? ((caps.vhtRxMap>>2&3) != 3 ? 2 : 1) : caps.ht2 ? 2 : 1;
    }
    RateConfig(unsigned station, unsigned chains, bool wide, const awdl_data::RxRates &caps,
               bool twoStreams = AWDL_PART_PEER_RATE_TWO_STREAMS) {
        const bool both = (chains&3) == 3;
        wide = wide && caps.vht;
        bytes[stationAt] = uint8_t(station);
        bytes[widthAt] = wide ? width80 : 0;
        bytes[modeAt] = caps.vht ? vhtMode : caps.ht ? htMode : 0;
        bytes[chainsAt] = uint8_t(chains);
        bytes[shortGuardAt] = uint8_t((caps.htInfo&0x20 ? 1 : 0) | (caps.htInfo&0x40 ? 2 : 0) |
                                      (caps.vht && (caps.vhtInfo&0x20) ? 4 : 0));
        const bool stbc = both && (caps.vht ? (caps.vhtInfo>>8&7) != 0 : (caps.htInfo>>8&3) != 0);
        const bool ldpc = caps.vht ? (caps.vhtInfo&0x10) != 0 : (caps.htInfo&1) != 0;
        bytes[flagsAt] = uint8_t((stbc ? stbcFlag : 0) | (ldpc ? ldpcFlag : 0));
        bytes[legacyAt] = uint8_t(ofdmRates);
        bytes[legacyAt+1] = uint8_t(ofdmRates>>8);
        const unsigned count = twoStreams && both && streams(caps) > 1 ? 2 : 1;
        for (unsigned stream = 0; stream < count; ++stream) {
            unsigned rates = 0;
            if (caps.vht) {
                const unsigned code = caps.vhtRxMap>>(2*stream)&3;
                rates = code == 3 ? 0 : code == 2 ? 0x3ff : code == 1 ? 0x1ff : 0xff;
                if (!wide) rates &= 0x1ff;
            } else if (caps.ht) rates = stream ? caps.ht2 : caps.ht;
            // Three widths a stream: 80 MHz and below, 160, 320.
            bytes[ratesAt+6*stream] = uint8_t(rates);
            bytes[ratesAt+6*stream+1] = uint8_t(rates>>8);
        }
        const unsigned length = caps.vht ? mpduLength(caps.mpduCode) : caps.htInfo&0x800 ? 7935 : 3839;
        bytes[lengthAt] = uint8_t(length);
        bytes[lengthAt+1] = uint8_t(length>>8);
    }
    // The bytes as four numbers for the publication, the first octet lowest.
    uint64_t word(unsigned i) const {
        uint64_t v = 0;
        for (unsigned k = 0; k < 8 && 8*i+k < size; ++k) v |= uint64_t(bytes[8*i+k])<<(8*k);
        return v;
    }
};

// What the station command says of a peer the device may aggregate
// for, from the peer's fields as Linux takes them from an access point's: the minimum MPDU
// spacing of its HT field, the A-MPDU length exponent of its VHT field (of the HT field
// without one), the service period length of a QoS station, and MIMO with two streams.
struct StationParams {
    uint32_t mimo = 0, spacing = 0, maxSize = 0, spLength = 0;
    StationParams() = default;
    explicit StationParams(const awdl_data::RxRates &caps, bool both = false,
                           bool twoStreams = AWDL_PART_PEER_RATE_TWO_STREAMS) {
        spacing = caps.htValid ? caps.htAmpdu>>2&7 : 0;
        maxSize = caps.vht ? caps.vhtInfo>>23&7 : caps.htValid ? caps.htAmpdu&3 : 0;
        spLength = 128;
        mimo = twoStreams && both && RateConfig::streams(caps) > 1;
    }
};

// The commands of the peer queue, as published with the last error.
enum Operation : unsigned { NoOperation, Add, Remove, Rates, Flush, Station, Link };

// Why the peer queue is closed for the boot.
enum Off : unsigned { On, QueueRefused, QueueFailed, ConfigRefused, Fault, Held, OffCauses };

struct State {
    // The data peer: the destination our unicast data went to last, and when.
    uint8_t dataPeer[6]{};
    bool havePeer = false;
    uint64_t dataPeerNs = 0;
    // The queue, when open: its id, the station and its token, the peer it serves.
    int qid = -1;
    unsigned station = 0;
    uint64_t stationToken = 0;
    uint8_t peer[6]{};
    // The configuration in force: sent and accepted, and the width it states.
    bool configured = false, statedWide = false;
    // The device's word for the station: the longest A-MSDU and the TIDs it enables it for.
    bool noted = false;
    uint32_t amsduSize = 0, amsduTids = 0;
    Off off = On;
    // A station whose opening met a report still owed at the queue's first position gets
    // no further opening; its successor may.
    uint64_t refusedToken = 0;
    // Refused removals of the open queue, and when the next try is due.
    unsigned removeFailures = 0;
    uint64_t removeRetryNs = 0;
    // Frames sent on the queue before it opened: a removal tells whether the queue carried any.
    uint64_t sentAtOpen = 0;
    // Removals by what the queue carried, kept apart from the counters above so the
    // published array only grows at its end.
    enum Removal { RemovedCarried, RemovedEmpty, RemoveFailedCarried, RemoveFailedEmpty, Removals };
    uint64_t removals[Removals]{};
    // The last command of the peer queue that failed: its id, which operation, the error
    // and the device's status word (UINT32_MAX where the device gave none).
    uint64_t commandErrors = 0;
    uint32_t lastCommand = 0, lastOperation = NoOperation, lastErrno = 0, lastStatus = 0;
    // Held frames of the peer queue, by the time from the previous completion on the queue
    // to their publication; frames for the data peer sent on station 3 because the session
    // ended too late for the peer queue.
    uint64_t lastDoneNs = 0, publishGapNs = UINT64_MAX;
    uint64_t heldOnPeer = 0, heldBackToBack = 0, heldSpaced = 0, lastHeldGapUs = 0, outsideRoom = 0, notLinked = 0;
    // The queue went off or lost its data peer in this arm: it stays
    // installed and carries nothing until the close removes it. Frames kept on station 3
    // for the spacing; the flush before the removal and its answer; queues left to the stop.
    bool retiredForArm = false;
    uint64_t tooSoon = 0, flushAsked = 0, flushAnswered = 0, flushEmpty = 0, flushNotEmpty = 0, leftForStop = 0;
    // Retired only because its peer is not the data peer: used again
    // when it is. The destination that may become the data peer and its frames since the
    // data peer's last data; changes that did not happen; times the queue was used again.
    bool retiredForPeer = false;
    uint8_t candidate[6]{};
    bool haveCandidate = false;
    unsigned candidateFrames = 0;
    uint64_t flipsHeld = 0, resumed = 0;
    // The payload length of the last reply to a command of the peer queue (UINT32_MAX when
    // none was kept), and the last flush answer: queues named, read positions before and
    // after, the producer, frames queued, and which of station (1), TID (2), queue (4) matched.
    uint32_t lastReplyLen = 0;
    uint64_t lastFlushQueues = 0, lastFlushBefore = 0, lastFlushAfter = 0, lastFlushProducer = 0,
             lastFlushQueued = 0, lastFlushMatch = 0;
    // The last flush named no queue for the queue's station: the
    // device has none there. Queues counted as removed on that answer. The last REMOVE
    // answer that was not accepted as read: its length and first four words.
    bool lastFlushGone = false;
    uint64_t removedByAnswer = 0;
    static constexpr unsigned replyWords = 4;
    uint32_t removeReplyLen = 0, removeReply[replyWords]{};
    // Held frames of the peer queue in a row with no acknowledgement between them; held
    // frames by their end: released untried, or completed after all. Frames whose packets
    // went back to the data queue for station 3, such frames given to the device again,
    // and frames whose packets the data queue could not take back.
    unsigned heldRun = 0;
    bool heldOpen = false;
    // The session a frame of the peer queue was held in, by its
    // start: the device does not serve the queue again in it. Frames kept on
    // station 3 for that; settles not paid after a frame released untried.
    bool heldInSession = false;
    uint64_t heldSessionStart = 0, afterHeld = 0, settleSkipped = 0;
    // Where a held frame of the queue stood: in its session, to the
    // session's end, after the peer was last heard, after how many acknowledged frames of
    // the queue in that session, and where in the peer's slot it was given to the device;
    // the last also for every frame of the queue, to compare.
    struct HoldAt {
        uint32_t sinceStartUs = 0, toEndUs = 0, slotUs = 0;
        uint64_t hostNs = 0, heardNs = 0;
        bool heardSinceDispatch = false;
    };
    static constexpr unsigned timeBins = 5, slotBins = 8;
    uint64_t holdStart[timeBins]{}, holdToEnd[timeBins]{}, holdHeard[timeBins]{}, holdAcked[timeBins]{},
             holdSlot[slotBins]{}, sentSlot[slotBins]{};
    static unsigned msBin(uint64_t us) { return us < 16000 ? 0 : us < 32000 ? 1 : us < 64000 ? 2 : us < 128000 ? 3 : 4; }
    static unsigned heardBin(uint64_t us) { return us < 4000 ? 0 : us < 16000 ? 1 : us < 48000 ? 2 : us < 200000 ? 3 : 4; }
    static unsigned countBin(uint64_t n) { return !n ? 0 : n < 4 ? 1 : n < 16 ? 2 : n < 64 ? 3 : 4; }
    static unsigned slotBin(uint32_t us) { return us/8192 < slotBins ? us/8192 : slotBins-1; }
    // The rest after a held frame: lifted when the peer is heard after it, unless the
    // peer was heard while the frame was held.
    uint64_t heldAtNs = 0, restLiftedByHeard = 0, restWholeSession = 0;
    bool restWhole = false, restLifted = false;
    // The whole-session rest was taken because the peer was heard
    // during the hold; an acknowledged frame of ours on station 3 after the hold ends it.
    bool restByHeardInHold = false;
    uint64_t restLiftedByAck = 0;
    void ackedOnSync(uint64_t nowNs, bool up, uint64_t start, bool part = AWDL_PART_PEER_QUEUE_REST_ENDS_BY_ACK) {
        if (!part || !up || start != heldSessionStart || !heldInSession || restLifted || !restWhole ||
            !restByHeardInHold || nowNs <= heldAtNs) return;
        restWhole = restByHeardInHold = false;
        restLifted = true;
        ++restLiftedByAck;
    }
    unsigned ackedInSession = 0;
    uint64_t ackSessionStart = 0;
    // Unheard frames held in a row with nothing heard between them.
    unsigned unheardRun = 0;
    uint64_t unheardLastNs = 0, unheardStopped = 0;
    // An acknowledged frame of the queue starts the count of held
    // frames again: only held frames in a row rest the session.
    void ackedIn(uint64_t sessionStart, bool inRow = AWDL_PART_PEER_QUEUE_HOLDS_IN_ROW) {
        if (sessionStart != ackSessionStart) { ackSessionStart = sessionStart; ackedInSession = 0; }
        ++ackedInSession;
        if (inRow) holdsInSession = 0;
    }
    unsigned holdsInSession = 0;
    uint64_t holdCountStart = 0, restByCount = 0;
    void noteHold(const HoldAt &h, bool up, uint64_t sessionStart, bool notHeard,
                  bool untilHeard = AWDL_PART_PEER_QUEUE_REST_UNTIL_HEARD,
                  bool holdsASession = AWDL_PART_PEER_QUEUE_HOLDS_A_SESSION,
                  bool endsByAck = AWDL_PART_PEER_QUEUE_REST_ENDS_BY_ACK) {
        ++holdStart[msBin(h.sinceStartUs)];
        ++holdToEnd[msBin(h.toEndUs)];
        ++holdHeard[h.heardNs && h.hostNs >= h.heardNs ? heardBin((h.hostNs-h.heardNs)/1000) : h.heardNs ? 0 : timeBins-1];
        ++holdAcked[countBin(up && sessionStart == ackSessionStart ? ackedInSession : 0)];
        ++holdSlot[slotBin(h.slotUs)];
        heldAtNs = h.hostNs;
        restWhole = !untilHeard || h.heardSinceDispatch;
        restByHeardInHold = untilHeard && h.heardSinceDispatch;
        if (untilHeard && h.heardSinceDispatch) ++restWholeSession;
        // The third held frame of one session rests the queue for it.
        if (up && sessionStart == holdCountStart) ++holdsInSession;
        else { holdCountStart = sessionStart; holdsInSession = 1; }
        // Also over a rest that an acknowledgement may end.
        if (holdsASession && untilHeard && (!restWhole || (endsByAck && restByHeardInHold)) && up &&
            holdsInSession >= heldInSession3) {
            restByHeardInHold = false;
            restWhole = true;
            ++restByCount;
        }
        if (notHeard) {
            if (h.heardNs > unheardLastNs) unheardRun = 0;
            unheardLastNs = h.hostNs;
            if (++unheardRun == unheardInRow) ++unheardStopped;
        }
    }
    // The peer's last frame or acknowledgement, looked at before a frame for it is placed.
    // Only in the session the frame was held in: the rest ends with
    // that session anyway, and a lift after it is none.
    void heard(uint64_t heardNs, bool up, uint64_t start) {
        if (!up || start != heldSessionStart || !heldInSession || restLifted || restWhole || heardNs <= heldAtNs) return;
        restLifted = true;
        ++restLiftedByHeard;
    }
    uint64_t heldReleased = 0, heldCompleted = 0, movedToSync = 0, resent = 0, moveDropped = 0;
    // A queue set aside: installed at the device, not the current
    // one, with everything that belongs to it alone. Nothing of it is at the device while
    // it is here. The fields above this struct that it names are the current queue's.
    struct Aside {
        bool used = false, final = false;
        int qid = -1;
        unsigned station = 0;
        uint64_t stationToken = 0;
        uint8_t peer[6]{};
        bool configured = false, statedWide = false, noted = false, lastFlushGone = false;
        uint32_t amsduSize = 0, amsduTids = 0;
        unsigned removeFailures = 0;
        uint64_t removeRetryNs = 0, carriedFrames = 0, lastDoneNs = 0, publishGapNs = UINT64_MAX;
        unsigned heldRun = 0, ackedInSession = 0, unheardRun = 0, holdsInSession = 0;
        bool heldOpen = false, heldInSession = false, restWhole = false, restLifted = false, restByHeardInHold = false;
        uint64_t heldSessionStart = 0, heldAtNs = 0, ackSessionStart = 0, unheardLastNs = 0, holdCountStart = 0;
        // The completion proof of the queue: its last frame proved, and whether no flush came since.
        uint64_t proofFrame = 0;
        bool proofSinceFlush = false;
    };
    Aside aside[peerQueuesMax]{};
    // Peers the device refused a queue beside another: on station 3 until the last queue goes.
    uint8_t refusedPeers[peerQueuesMax][6]{};
    unsigned refusedCount = 0;
    // An ADD beside another queue ended without the device's word: no further queue this boot.
    bool perPeerOff = false;
    enum PerPeer { SetAside, TakenBack, OpenedBeside, PeerRefused, WrongQueue, LateOnAside, PerPeers };
    uint64_t perPeer[PerPeers]{};
    // Frames to the data peer in a row; queues removed in the arm for
    // a new data peer, removals that failed (none is tried again this boot), openings held
    // for want of demand (once a data peer), refusals beyond the list.
    unsigned demandCount = 0;
    uint64_t demandLastNs = 0;
    bool demandHeld = false, evictOff = false, refusedOver = false;
    uint64_t evicted = 0, evictFailed = 0, heldForDemand = 0, refusalsOver = 0;
    bool demanded(bool part = AWDL_PART_PEER_QUEUE_DEMAND) const { return !part || demandCount >= demandFrames; }
    // The opening waits for demand: counted once for each data peer.
    void holdForDemand() {
        if (!demandHeld) ++heldForDemand;
        demandHeld = true;
    }
    // The queue set aside that carried a frame longest ago, never the data peer's.
    int evictVictim() const {
        int victim = -1;
        for (unsigned i = 0; i < peerQueuesMax; ++i)
            if (aside[i].used && (!havePeer || memcmp(aside[i].peer,dataPeer,6)) &&
                (victim < 0 || aside[i].lastDoneNs < aside[victim].lastDoneNs)) victim = int(i);
        return victim;
    }
    // A removal in the arm ended: the place is free, or no further removal this boot.
    void evictEnded(bool removed, CompletionProof *proof = nullptr) {
        ++(removed ? evicted : evictFailed);
        if (!removed) evictOff = true;
        else if (AWDL_PART_PEER_QUEUE_EVICT_CLEAN) {
            // Nothing of the removed queue is the state of the next one.
            clearCurrent();
            if (proof) { proof->frame = 0; proof->sinceFlush = false; }
        }
    }
    // The rate configuration as a question, once a boot. Asked for the
    // current queue after it carried as many frames as an opening needs and its last frame
    // is ten seconds old. The answer is kept as it came and nothing depends on it.
    static constexpr uint64_t rateTrialQuietNs = 10000000000ULL;
    bool rateTrialAsked = false;
    uint64_t rateTrialAccepted = 0, rateTrialMarkedFailed = 0, rateTrialErrno = 0, rateTrialReplyLen = 0,
        rateTrialWord = 0, peerBaNotifs = 0, peerBaTxed = 0, peerBaDone = 0;
    bool rateTrialDue(uint64_t nowNs, bool part = AWDL_PART_PEER_QUEUE_RATE_TRIAL) const {
        return part && !rateTrialAsked && open() && off == On && !retiredForArm &&
            counts[Sent]-sentAtOpen >= demandFrames && lastDoneNs && nowNs >= lastDoneNs &&
            nowNs-lastDoneNs >= rateTrialQuietNs;
    }
    // The long-frame probe. Two packets as one A-MSDU on the queue of
    // the station the device took the rate configuration for, without the device's word on
    // long frames. One at a time through the first longProof; then every eligible pair,
    // while no more than longWindowBad of the last 64 were held or failed.
    enum LongEnd : unsigned { LongOn, LongHeldEarly, LongFailedEarly, LongFault, LongHolds };
    static constexpr unsigned longProof = 8, longBodyCap = 3200, longPackets = 2, longWindowBad = 8, longStatedMpdu = 11454;
    unsigned longEnd = LongOn;
    /* On the NAN route the sizes have one rule, which the driver keeps with the
     * outcomes of the route's frames (kgp_bz::NanRouteSize) and states here: the largest class open, 0 single
     * packets, 1 the body of two full packets, 2 a wide one, 3 a tall one. A class still
     * opens first by the proof below. */
    uint8_t sizeCap = 3;
    static constexpr unsigned sizeClass(uint32_t body) { return body > wideBodyCap ? 3 : body > longBodyCap ? 2 : body > singleFrameBody ? 1 : 0; }
    // The wide A-MSDUs of the NAN route.
    static constexpr unsigned wideBodyCap = 6200, widePackets = 4, wideProof = 64;
    uint64_t wideSent = 0, wideAcked = 0, wideBad = 0, wideLargestAcked = 0;
    bool wideOpen(bool part = AWDL_PART_NAN_ROUTE_BUNDLE_WIDE) const { return part && sizeCap >= 2 && longOpen() && longAcked >= wideProof; }
    // The tall A-MSDUs of the VHT rung, longer than a wide one.
    static constexpr unsigned tallBodyCap = 11000, tallProof = 256;
    uint64_t tallSent = 0, tallAcked = 0, tallBad = 0, tallLargestAcked = 0;
    bool tallOpen(bool part = KGP_BE200_NAN_ROUTE_TALL, bool wide = AWDL_PART_NAN_ROUTE_BUNDLE_WIDE) const {
        return part && sizeCap >= 3 && wideOpen(wide) && wideAcked >= tallProof;
    }
    // The packets a long frame of this body may hold.
    // With `four`, a frame of the body of two full packets takes up to
    // four that fit it (replies are short); a frame held to a single frame's body stays at two.
    // With `eight`, eight in a frame of the body of two or of the wide one.
    static constexpr unsigned eightPackets = 8;
    static constexpr unsigned packetsFor(uint32_t body, bool four = KGP_BE200_NAN_REPLY_FOUR, bool eight = KGP_BE200_NAN_REPLY_EIGHT) {
        if (eight && body >= longBodyCap) return eightPackets;
        if (four && body == longBodyCap) return widePackets;
        return body > longBodyCap ? widePackets : longPackets;
    }
    uint64_t longMany = 0; // frames of three or four packets within the body of two
    uint64_t longEight = 0; // Frames of five to eight packets.
    bool longAtDevice = false;
    uint32_t longFlightBody = 0;
    uint64_t longWindow = 0; // the last 64 long frames, newest in bit 0; a set bit was held or failed
    uint64_t longSent = 0, longAcked = 0, longHeld = 0, longFailed = 0, longOverSent = 0, longOverAcked = 0,
        longSmallest = 0, longLargest = 0, longLargestAcked = 0, longLastBody = 0;
    static unsigned longBits(uint64_t v) { unsigned n = 0; for (; v; v &= v-1) ++n; return n; }
    bool longOpen() const { return longEnd == LongOn && longAcked >= longProof && sizeCap >= 1; }
    // The longest MPDU the last rate configuration sent states.
    unsigned longStated() const { return unsigned(rateWords[3] & 0xffff); }
    bool longArmed(bool part = AWDL_PART_PEER_QUEUE_LONG_PROBE) const {
        return part && longEnd == LongOn && !longAtDevice && rateTrialAsked && rateTrialAccepted && !rateTrialMarkedFailed &&
            rateStationLive && open() && station == rateStation && off == On && !retiredForArm &&
            longStated() == longStatedMpdu;
    }
    // The body a long frame may have for a peer that receives peerBody; zero when none may leave.
    uint32_t longBody(bool onPeer, bool vhtStep, bool firstFrame, uint32_t peerBody,
                      bool part = AWDL_PART_PEER_QUEUE_LONG_PROBE) const {
        if (!onPeer || !vhtStep || firstFrame || !longArmed(part)) return 0;
        return peerBody < longBodyCap ? peerBody : longBodyCap;
    }
    // The body such a frame may have on the NAN route, which asks
    // no question: ready says the route stands at its top named rate with its proof. The
    // first longProof no longer than a single frame may be. And the probe's end, for the record.
    // `peerBody` is what the peer states it receives when a region for
    // such a body stands, else zero; a wide frame is longer than longBodyCap.
    uint32_t routeBody(bool ready, uint32_t peerBody = 0, bool part = AWDL_PART_NAN_ROUTE_BUNDLE,
                       bool wide = AWDL_PART_NAN_ROUTE_BUNDLE_WIDE, bool rung = false, bool tall = KGP_BE200_NAN_ROUTE_TALL) const {
        if (!part || !ready || longEnd != LongOn || longAtDevice) return 0;
        // At the VHT rung (`rung`) a tall one, by what the peer states.
        if (rung && tallOpen(tall,wide) && peerBody > wideBodyCap) return peerBody < tallBodyCap ? peerBody : uint32_t(tallBodyCap);
        if (wideOpen(wide) && peerBody > longBodyCap) return peerBody < wideBodyCap ? peerBody : uint32_t(wideBodyCap);
        return longOpen() ? uint32_t(longBodyCap) : uint32_t(singleFrameBody);
    }
    unsigned probeEnd() const { return longEnd; }
    // A long frame was given to the device; body is its length after the header.
    void longPlaced(uint32_t body) {
        longAtDevice = true;
        longFlightBody = body;
        ++longSent;
        longLastBody = body;
        if (body > singleFrameBody) ++longOverSent;
        if (!longSmallest || body < longSmallest) longSmallest = body;
        if (body > longLargest) longLargest = body;
        if (body > wideBodyCap) ++tallSent;
        else if (body > longBodyCap) ++wideSent;
    }
    // Its end: acknowledged, taken back untried by the flush (held), or failed.
    // On the NAN route (`lenient`) the end is only counted here, by its size; `untried`
    // is there every end that says nothing of the air. What closes a size is the driver's one rule (sizeCap).
    void longDone(bool acked, bool untried, bool lenient = AWDL_PART_NAN_ROUTE_BUNDLE) {
        if (!longAtDevice) return;
        longAtDevice = false;
        if (lenient) {
            const unsigned c = sizeClass(longFlightBody);
            if (!acked) {
                ++(untried ? longHeld : longFailed);
                if (!untried && c >= 2) ++(c == 3 ? tallBad : wideBad);
                return;
            }
            ++longAcked;
            if (c) ++longOverAcked;
            if (longFlightBody > longLargestAcked) longLargestAcked = longFlightBody;
            if (c == 3) { ++tallAcked; if (longFlightBody > tallLargestAcked) tallLargestAcked = longFlightBody; }
            if (c == 2) { ++wideAcked; if (longFlightBody > wideLargestAcked) wideLargestAcked = longFlightBody; }
            return;
        }
        // The long-frame probe on the P2P path: an early loss ends it, and later the rule of the last 64.
        const bool wasOpen = longOpen();
        longWindow <<= 1;
        if (acked) {
            ++longAcked;
            if (longFlightBody > singleFrameBody) ++longOverAcked;
            if (longFlightBody > longLargestAcked) longLargestAcked = longFlightBody;
            return;
        }
        longWindow |= 1;
        ++(untried ? longHeld : longFailed);
        if (longEnd != LongOn) return;
        if (!wasOpen) longEnd = untried ? LongHeldEarly : LongFailedEarly;
        else if (longBits(longWindow) > longWindowBad) longEnd = LongHolds;
    }
    // The device failed. Returns whether a long frame was at the device.
    bool longFault() {
        const bool atDevice = longAtDevice;
        longAtDevice = false;
        if (atDevice && longEnd == LongOn) longEnd = LongFault;
        return atDevice;
    }
    // The hold after such a fault is over (SelfReset.hpp): long frames are proved anew.
    void longAgain() { if (longEnd == LongFault) longEnd = LongOn; }
    // Between transfers: the peer is here and nothing moved for it.
    // `demandNs` is the newest of the stack's last packet for the peer and the peer's last
    // data to us; `waiting` is a packet for it in the data queue.
    static constexpr uint64_t rateTrialIdleNs = 20000000000ULL, rateTrialHeardNs = 2000000000ULL;
    bool rateTrialBetween(uint64_t nowNs, uint64_t demandNs, uint64_t heardNs, bool waiting,
                          bool part = AWDL_PART_RATE_QUESTION_BETWEEN_TRANSFERS) const {
        if (!part) return true;
        return !waiting && heardNs && nowNs >= heardNs && nowNs-heardNs <= rateTrialHeardNs &&
            nowNs >= demandNs && nowNs-demandNs >= rateTrialIdleNs &&
            nowNs >= lastDoneNs && nowNs-lastDoneNs >= rateTrialIdleNs;
    }
    // The station the question was asked for, whether its answer was
    // read, whether the device sent its rate note for it, and whether its queue still is.
    static constexpr uint32_t answerMax = 4096; // no answer of the device is longer; an empty buffer reads far above
    bool rateAsking = false, rateAnswerRead = false, rateNoted = false, rateStationLive = false;
    unsigned rateStation = 0;
    void rateTrialBegins() {
        rateAsking = true;
        rateStation = station;
        rateStationLive = open();
    }
    // Frames without a command rate, and why they ended for the boot.
    enum DeviceRateOff : unsigned { DeviceRateOn, DeviceRateHeld, DeviceRateBlockAck, DeviceRateFailed,
                                    DeviceRatePauses, DeviceRateOddIndex };
    static constexpr unsigned deviceFailLimit = 8, deviceTypes = 8, deviceCodes = 16, deviceWidths = 8;
    // The pause. Holds are judged over the last 64 frames of the
    // device's choice; with named rates 0.75 % of the frames are held, 8 of 64 is 12.5 %.
    enum DevicePause : unsigned { PauseHeld, PauseFailed, PauseBlockAck, DevicePauses };
    static constexpr unsigned devicePauseFailLimit = 16, deviceHeldLimit = 8, devicePausesMax = 4;
    static constexpr uint64_t devicePauseNs = 5000000000ULL, deviceGraceNs = 1000000000ULL;
    uint64_t deviceWindowBits = 0, devicePauseUntilNs = 0, deviceGraceUntilNs = 0, devicePaused[DevicePauses]{},
        deviceHeld = 0, deviceHeldInGrace = 0, deviceHeldUnheard = 0, deviceFlushed = 0;
    unsigned deviceWindowHeld = 0;
    bool deviceAtDevice = false, deviceGraceSet = false;
    // What the reports of such frames said beside type, code and width; the rate notes;
    // the station and rate commands as sent; notifications by what they did.
    enum BaDid : unsigned { BaCompleted, BaNoProgress, BaNothingOut, BaOdd, BaNotDone, BaEmpty, BaDids };
    uint64_t deviceStream2 = 0, deviceShortGuard = 0, deviceLdpc = 0, deviceStbc = 0, deviceTopCode = 0,
        noteLastRate = 0, noteRates = 0, stationRestated = 0, stationErrno = 0, stationWords[4]{},
        rateWords[4]{}, rateFirstErrno = 0, rateFirstWidth = 0, rateSends = 0, baDid[BaDids]{}, baLastFlags = 0,
        baLastRate = 0, rateWaited = 0;
    // The link stated again with the AWDL BSSID; a question a queue
    // change interrupted; and a frame of station 3 declared held inside a session: how
    // often, the session state then, and the time since the last flush of a held frame of
    // the peer queue and since the last hold of a frame of the device's choice.
    static constexpr unsigned rateInterruptsMax = 3, interruptedErrno = 6; // ENXIO
    static constexpr uint64_t noTimeUs = 0xffffffffULL;
    uint64_t linkRestated = 0, linkErrno = 0, rateInterrupted = 0, syncHeldInside = 0, syncHeldState = 0,
        syncHeldSinceFlushUs = noTimeUs, syncHeldSinceDeviceHoldUs = noTimeUs, syncHeldInPause = 0,
        heldFlushNs = 0, deviceHeldNs = 0;
    void linkStated(int error) {
        ++linkRestated;
        linkErrno = uint32_t(error < 0 ? -error : error);
    }
    static uint64_t sinceUs(uint64_t thenNs, uint64_t nowNs) {
        if (!thenNs || nowNs < thenNs) return noTimeUs;
        const uint64_t us = (nowNs-thenNs)/1000;
        return us < noTimeUs ? us : noTimeUs-1;
    }
    // state: the session step in the low four bits, 16 the window up, 32 the link beside 44.
    void syncHeld(unsigned state, uint64_t nowNs) {
        ++syncHeldInside;
        syncHeldState = state;
        syncHeldSinceFlushUs = sinceUs(heldFlushNs,nowNs);
        syncHeldSinceDeviceHoldUs = sinceUs(deviceHeldNs,nowNs);
        if (deviceArmed() && nowNs < devicePauseUntilNs) ++syncHeldInPause;
    }
    // The queue or its station changed while the commands of the question slept: nothing
    // was asked of the queue there is now. The question stays due; after three such it
    // counts as asked, so the commands cannot repeat without end.
    void rateTrialInterrupted(bool keeps = AWDL_PART_RATE_QUESTION_KEEPS) {
        rateAsking = false;
        ++rateInterrupted;
        if (!keeps || rateInterrupted >= rateInterruptsMax) rateTrialAnswered(interruptedErrno,false,UINT32_MAX,0);
    }
    // The question was due and the peer's fields were not known.
    void rateWaits() { ++rateWaited; }
    unsigned deviceRateOff = DeviceRateOn, deviceFailRun = 0;
    uint64_t deviceFrames = 0, deviceAcked = 0, deviceFailed = 0, deviceRetries = 0, deviceMediaUs = 0,
        deviceLastRate = 0, deviceBoundUs = 0, deviceType[deviceTypes]{}, deviceCode[deviceCodes]{},
        deviceWidth[deviceWidths]{};
    // The device may choose for this queue: the bound of a frame is taken for that.
    bool deviceArmed(bool part = AWDL_PART_PEER_QUEUE_DEVICE_RATE) const {
        return part && rateTrialAsked && rateTrialAccepted && rateAnswerRead && !rateTrialMarkedFailed && rateNoted &&
            rateStationLive && open() && station == rateStation && off == On && !retiredForArm &&
            deviceRateOff == DeviceRateOn;
    }
    // The device chooses for a frame placed now: armed and not in a pause.
    bool deviceRate(uint64_t nowNs, bool part = AWDL_PART_PEER_QUEUE_DEVICE_RATE,
                    bool pause = AWDL_PART_DEVICE_RATE_PAUSE) const {
        return deviceArmed(part) && (!pause || nowNs >= devicePauseUntilNs);
    }
    void deviceStepsBack(DeviceRateOff why) { if (deviceRateOff == DeviceRateOn) deviceRateOff = why; }
    // A frame without a command rate was given to the device.
    void devicePlaced(uint64_t nowNs) {
        deviceAtDevice = true;
        if (deviceGraceSet) return;
        deviceGraceSet = true;
        deviceGraceUntilNs = nowNs+deviceGraceNs;
    }
    // The frame being built: without a command rate when it is a single unicast frame for
    // this queue and the device chooses now.
    bool devicePlaces(bool candidate, uint64_t nowNs) {
        deviceAtDevice = false;
        if (!candidate || !deviceRate(nowNs)) return false;
        devicePlaced(nowNs);
        return true;
    }
    // What a notification did. An index that fits nothing ends the device's choice.
    void blockAckDid(BaDid what) {
        ++baDid[what];
        if (what == BaOdd) deviceStepsBack(DeviceRateOddIndex);
    }
    void blockAckSaid(uint32_t flags, uint32_t rate) { baLastFlags = flags; baLastRate = rate; }
    void deviceWindowPush(bool heldFrame) {
        deviceWindowHeld -= unsigned(deviceWindowBits>>63);
        deviceWindowBits = deviceWindowBits<<1 | heldFrame;
        deviceWindowHeld += heldFrame;
    }
    // The device's choice pauses; the fourth pause ends it for the boot. After a pause the
    // window is empty and the first second is the device's again.
    void devicePause(DevicePause why, uint64_t nowNs) {
        if (deviceRateOff != DeviceRateOn || nowNs < devicePauseUntilNs) return;
        ++devicePaused[why];
        uint64_t pauses = 0;
        for (unsigned i = 0; i < DevicePauses; ++i) pauses += devicePaused[i];
        deviceWindowBits = 0;
        deviceWindowHeld = 0;
        deviceFailRun = 0;
        deviceGraceSet = false;
        if (pauses >= devicePausesMax) deviceStepsBack(DeviceRatePauses);
        else devicePauseUntilNs = nowNs+devicePauseNs;
    }
    // The longest a frame of the device's choice may take once: at 6 Mbit/s, the lowest
    // rate of the configuration (long preamble, SERVICE, FCS and tail bits).
    static constexpr unsigned floorUs(unsigned bytes) { return 20+4*((16+8*(bytes+4)+6+23)/24); }
    unsigned deviceBound(bool onQueue, unsigned bytes, unsigned nominal) const {
        if (!onQueue || !deviceArmed()) return nominal;
        const unsigned floor = floorUs(bytes);
        return floor > nominal ? floor : nominal;
    }
    // The report of one frame the device chose the rate for: the rate word as it came.
    // A frame the flush took back is no transmission: counted apart.
    void deviceDone(bool acked, uint32_t rate, unsigned retries, unsigned mediaUs, uint64_t nowNs = 0,
                    bool flushed = false, bool pause = AWDL_PART_DEVICE_RATE_PAUSE) {
        // A frame counted as held is in the window already.
        const bool counted = !deviceAtDevice;
        deviceAtDevice = false;
        if (pause && flushed) { ++deviceFlushed; return; }
        if (pause && !counted) deviceWindowPush(false);
        deviceStream2 += rate>>4 & 1;
        deviceShortGuard += rate>>20 & 1;
        deviceLdpc += rate>>16 & 1;
        deviceStbc += rate>>17 & 1;
        if ((rate>>8 & 7) >= 2 && (rate & 15) > deviceTopCode) deviceTopCode = rate & 15;
        ++deviceFrames;
        ++(acked ? deviceAcked : deviceFailed);
        deviceRetries += retries;
        deviceMediaUs += mediaUs;
        deviceLastRate = rate;
        ++deviceType[rate>>8 & 7];
        ++deviceCode[rate & 15];
        ++deviceWidth[rate>>11 & 7];
        if (acked) deviceFailRun = 0;
        else if (++deviceFailRun >= (pause ? devicePauseFailLimit : deviceFailLimit)) {
            if (pause) devicePause(PauseFailed,nowNs);
            else deviceStepsBack(DeviceRateFailed);
        }
    }
    void rateTrialAnswered(int error, bool markedFailed, uint32_t replyLen, uint32_t word, bool read = false,
                           bool readPart = AWDL_PART_PEER_RATE_ANSWER_READ) {
        rateTrialAsked = true;
        rateAsking = false;
        rateAnswerRead = read;
        rateTrialErrno = uint32_t(error < 0 ? -error : error);
        rateTrialMarkedFailed = markedFailed;
        rateTrialAccepted = !error && (!readPart || read);
        rateTrialReplyLen = replyLen;
        rateTrialWord = word;
    }
    // A block acknowledgement notification of the device for a station with a peer queue.
    // With the pause part it pauses the device's choice instead of ending it, and with
    // completion by notification it is no cause at all.
    bool peerBlockAck(unsigned sta, unsigned txed, unsigned done, uint64_t nowNs = 0,
                      bool part = AWDL_PART_PEER_QUEUE_RATE_TRIAL, bool pause = AWDL_PART_DEVICE_RATE_PAUSE,
                      bool completes = AWDL_PART_PEER_BA_COMPLETES) {
        if (!part || !((open() && station == sta) || asideOn(sta) >= 0)) return false;
        // Frames of the device's choice at this station end or pause by it.
        if (open() && station == sta && deviceArmed()) {
            if (!pause) deviceStepsBack(DeviceRateBlockAck);
            else if (!completes) devicePause(PauseBlockAck,nowNs);
        }
        ++peerBaNotifs;
        peerBaTxed += txed;
        peerBaDone += done;
        return true;
    }
    // Counters, published in this order.
    enum Count { Opened, Removed, OpenRefused, OpenFailed, Configs, ConfigRefused, Restated, Notes, Granted,
                 NotGranted, PeerChanges, Sent, Acked, Fallback, ReopenAtOwed, Faults, Retired, RemoveFailed,
                 RestartAsked, Counts };
    uint64_t counts[Counts]{};
    static constexpr unsigned stateValues = 8, errorValues = 5, heldValues = 6, closeValues = 7, followValues = 10,
        moveValues = 12, restValues = 2, unheardValues = 3, holdValues = 40, perPeerValues = PerPeers+3,
        evictValues = 6, rateValues = 9, deviceValues = 43, rampValues = 40, probeValues = 8, longValues = 12;
    static constexpr unsigned publishedValues = Counts+stateValues+Removals+errorValues+heldValues+closeValues+
        followValues+moveValues+restValues+unheardValues+holdValues+perPeerValues+evictValues+rateValues+deviceValues+rampValues+probeValues+longValues;
    mutable uint64_t published[publishedValues]{};

    bool open() const { return qid >= 0; }
    // Data for the data peer goes to the peer queue once it is open and, with the rate
    // configuration part, configured.
    bool carries(const uint8_t *dest, bool part = AWDL_PART_PEER_QUEUE,
                 bool rates = AWDL_PART_PEER_QUEUE_RATE_CONFIG) const {
        return part && open() && (configured || !rates) && off == On && !retiredForArm && !memcmp(dest,peer,6);
    }
    // A frame for the data peer may take the queue while the peer was
    // not just heard: beside 44, with the session up, and not in a session a frame of the
    // queue was held in. One held frame so ends the attempts of its session.
    uint64_t unheardAcked = 0, unheardUnacked = 0, unheardHeld = 0;
    // And not after unheardInRow such frames in a row were held with
    // nothing heard from the peer since the last of them.
    bool unheard(const uint8_t *dest, bool linked, bool up, uint64_t start,
                 bool part = AWDL_PART_PEER_QUEUE_UNHEARD, uint64_t heardNs = 0,
                 bool stops = AWDL_PART_UNHEARD_STOPS) const {
        return part && linked && up && carries(dest) && !(heldInSession && start == heldSessionStart) &&
            !(stops && unheardRun >= unheardInRow && heardNs <= unheardLastNs);
    }
    // The destination of a unicast frame given to the device. Returns whether the data peer changed.
    // A change needs the old data peer quiet for peerQuietNs and the
    // new destination with peerSwitchFrames frames since its last data. A destination that
    // gathered frames and lost them to data for the data peer, or to another destination,
    // is a change that did not happen.
    bool notePeer(const uint8_t *dest, uint64_t now) {
        if (havePeer && !memcmp(dest,dataPeer,6)) {
            // The demand: frames to the data peer with no second between.
            if (now < demandLastNs || now-demandLastNs > demandGapNs) demandCount = 0;
            if (demandCount < demandFrames) ++demandCount;
            demandLastNs = now;
            dataPeerNs = now;
            dropCandidate();
            return false;
        }
        if (havePeer) {
            if (!haveCandidate || memcmp(dest,candidate,6)) {
                dropCandidate();
                memcpy(candidate,dest,6);
                haveCandidate = true;
            }
            ++candidateFrames;
            if (now < dataPeerNs || now-dataPeerNs < peerQuietNs || candidateFrames < peerSwitchFrames) return false;
        }
        const bool changed = havePeer;
        // The frames that made it the data peer count towards its demand.
        demandCount = candidateFrames ? candidateFrames : 1;
        if (demandCount > demandFrames) demandCount = demandFrames;
        demandLastNs = now;
        demandHeld = false;
        memcpy(dataPeer,dest,6);
        havePeer = true;
        dataPeerNs = now;
        haveCandidate = false;
        candidateFrames = 0;
        if (changed) ++counts[PeerChanges];
        return changed;
    }
    void dropCandidate() {
        if (haveCandidate && candidateFrames) ++flipsHeld;
        haveCandidate = false;
        candidateFrames = 0;
    }
    // The queue is wanted for the data peer's station when none is open, nothing closed it,
    // the data peer was not refused one, the arm has room and the data peer has shown demand.
    bool wantsOpen(bool stationReady, uint64_t token, bool part = AWDL_PART_PEER_QUEUE,
                   bool demand = AWDL_PART_PEER_QUEUE_DEMAND) const {
        return part && off == On && !open() && havePeer && stationReady && token && token != refusedToken &&
            !refused(dataPeer) && installed() < peerQueuesMax && !(asideCount() && perPeerOff) && demanded(demand);
    }
    unsigned asideCount() const {
        unsigned n = 0;
        for (const auto &q : aside) n += q.used;
        return n;
    }
    unsigned installed() const { return unsigned(open())+asideCount(); }
    int asideFor(const uint8_t *address) const {
        for (unsigned i = 0; i < peerQueuesMax; ++i)
            if (aside[i].used && !memcmp(aside[i].peer,address,6)) return int(i);
        return -1;
    }
    int asideQueue(unsigned queue) const {
        for (unsigned i = 0; i < peerQueuesMax; ++i)
            if (aside[i].used && aside[i].qid >= 0 && unsigned(aside[i].qid) == queue) return int(i);
        return -1;
    }
    int asideOn(unsigned sta) const {
        for (unsigned i = 0; i < peerQueuesMax; ++i)
            if (aside[i].used && aside[i].station == sta) return int(i);
        return -1;
    }
    // A station that holds a queue of the arm, current or set aside.
    bool installedOn(unsigned sta, uint64_t token) const {
        if (open() && station == sta && stationToken == token) return true;
        const int i = asideOn(sta);
        return i >= 0 && aside[i].stationToken == token;
    }
    int freeAside() const {
        for (unsigned i = 0; i < peerQueuesMax; ++i)
            if (!aside[i].used) return int(i);
        return -1;
    }
    bool refused(const uint8_t *address) const {
        // With more refusals than the list holds, every peer.
        if (refusedOver) return true;
        for (unsigned i = 0; i < refusedCount; ++i)
            if (!memcmp(refusedPeers[i],address,6)) return true;
        return false;
    }
    // The device refused this peer a queue beside another: no further try while a queue
    // of the arm is installed.
    void refusePeer(const uint8_t *address, bool capped = AWDL_PART_PEER_REFUSALS_CAPPED) {
        ++perPeer[PeerRefused];
        if (refused(address)) return;
        if (refusedCount >= peerQueuesMax) {
            // The list is full: this peer would be forgotten and
            // asked for again at every pass.
            if (capped) { refusedOver = true; ++refusalsOver; }
            return;
        }
        memcpy(refusedPeers[refusedCount++],address,6);
    }
    // What the worker does for a data peer the current queue does not serve.
    // A queue beside needs the data peer's demand; with every place
    // used, the queue set aside longest unused makes room.
    enum Switch { Stay, TakeBack, OpenBeside, Evict };
    Switch switchFor(bool part = AWDL_PART_PEER_QUEUE_PER_PEER, bool evict = AWDL_PART_PEER_QUEUE_EVICT_IDLE,
                     bool demand = AWDL_PART_PEER_QUEUE_DEMAND) const {
        if (!part || off != On || !havePeer || (open() && !peerLeft())) return Stay;
        if (asideFor(dataPeer) >= 0) return TakeBack;
        // With no queue current the opening is the ordinary one.
        if (!open() || perPeerOff || refused(dataPeer) || !demanded(demand)) return Stay;
        if (installed() < peerQueuesMax) return OpenBeside;
        return evict && !evictOff && evictVictim() >= 0 ? Evict : Stay;
    }
    // The current queue is set aside. Returns its place, or -1 when it stays.
    int setAside(CompletionProof &proof) {
        const int i = freeAside();
        if (!open() || i < 0) return -1;
        auto &q = aside[i];
        q = Aside{};
        q.used = true;
        q.final = retiredForArm && !retiredForPeer;
        q.qid = qid;
        q.station = station;
        q.stationToken = stationToken;
        memcpy(q.peer,peer,6);
        q.configured = configured;
        q.statedWide = statedWide;
        q.noted = noted;
        q.lastFlushGone = lastFlushGone;
        q.amsduSize = amsduSize;
        q.amsduTids = amsduTids;
        q.removeFailures = removeFailures;
        q.removeRetryNs = removeRetryNs;
        q.carriedFrames = counts[Sent]-sentAtOpen;
        q.lastDoneNs = lastDoneNs;
        q.publishGapNs = publishGapNs;
        q.heldRun = heldRun;
        q.ackedInSession = ackedInSession;
        q.unheardRun = unheardRun;
        q.holdsInSession = holdsInSession;
        q.heldOpen = heldOpen;
        q.heldInSession = heldInSession;
        q.restWhole = restWhole;
        q.restLifted = restLifted;
        q.restByHeardInHold = restByHeardInHold;
        q.heldSessionStart = heldSessionStart;
        q.heldAtNs = heldAtNs;
        q.ackSessionStart = ackSessionStart;
        q.unheardLastNs = unheardLastNs;
        q.holdCountStart = holdCountStart;
        q.proofFrame = proof.frame;
        q.proofSinceFlush = proof.sinceFlush;
        proof.frame = 0;
        proof.sinceFlush = false;
        clearCurrent();
        ++perPeer[SetAside];
        return i;
    }
    // A queue set aside becomes the current one, with no queue current. It comes back
    // retired: the worker's step uses it again when its station serves the data peer.
    bool takeBack(int i, CompletionProof &proof) {
        if (open() || i < 0 || unsigned(i) >= peerQueuesMax || !aside[i].used) return false;
        auto &q = aside[i];
        qid = q.qid;
        station = q.station;
        stationToken = q.stationToken;
        memcpy(peer,q.peer,6);
        configured = q.configured;
        statedWide = q.statedWide;
        noted = q.noted;
        lastFlushGone = q.lastFlushGone;
        amsduSize = q.amsduSize;
        amsduTids = q.amsduTids;
        removeFailures = q.removeFailures;
        removeRetryNs = q.removeRetryNs;
        sentAtOpen = counts[Sent]-q.carriedFrames;
        lastDoneNs = q.lastDoneNs;
        publishGapNs = q.publishGapNs;
        heldRun = q.heldRun;
        ackedInSession = q.ackedInSession;
        unheardRun = q.unheardRun;
        holdsInSession = q.holdsInSession;
        heldOpen = q.heldOpen;
        heldInSession = q.heldInSession;
        restWhole = q.restWhole;
        restLifted = q.restLifted;
        restByHeardInHold = q.restByHeardInHold;
        heldSessionStart = q.heldSessionStart;
        heldAtNs = q.heldAtNs;
        ackSessionStart = q.ackSessionStart;
        unheardLastNs = q.unheardLastNs;
        holdCountStart = q.holdCountStart;
        proof.frame = q.proofFrame;
        proof.sinceFlush = q.proofSinceFlush;
        retiredForArm = true;
        retiredForPeer = !q.final;
        q = Aside{};
        ++perPeer[TakenBack];
        return true;
    }
    // No queue is current: everything that belonged to the last one is as at the start.
    void clearCurrent() {
        qid = -1;
        station = 0;
        stationToken = 0;
        memset(peer,0,6);
        configured = statedWide = noted = lastFlushGone = false;
        amsduSize = amsduTids = 0;
        removeFailures = 0;
        removeRetryNs = 0;
        sentAtOpen = counts[Sent];
        lastDoneNs = 0;
        publishGapNs = UINT64_MAX;
        heldRun = ackedInSession = unheardRun = holdsInSession = 0;
        heldOpen = heldInSession = restWhole = restLifted = restByHeardInHold = false;
        heldSessionStart = heldAtNs = ackSessionStart = unheardLastNs = holdCountStart = 0;
        retiredForArm = retiredForPeer = false;
    }
    // A report for a frame whose completion was its proof on a queue now set aside.
    bool lateOnAside(uint64_t key) {
        for (auto &q : aside) {
            if (!q.used || !q.proofFrame || q.proofFrame != key) continue;
            q.proofFrame = 0;
            ++perPeer[LateOnAside];
            return true;
        }
        return false;
    }
    // The device stopped: every queue of the arm went with it.
    void closedAll() {
        closed(false);
        for (auto &q : aside) q = Aside{};
        refusedCount = 0;
        refusedOver = false;
        // A removal that failed in the arm ends the removals of that arm only.
        if (AWDL_PART_PEER_QUEUE_EVICT_CLEAN) evictOff = false;
        rateStationLive = false;
    }
    void opened(int queue, unsigned sta, uint64_t token, const uint8_t *address) {
        qid = queue;
        station = sta;
        stationToken = token;
        memcpy(peer,address,6);
        configured = statedWide = noted = false;
        amsduSize = amsduTids = 0;
        sentAtOpen = counts[Sent];
        heldRun = 0;
        heldOpen = lastFlushGone = heldInSession = false;
        ++counts[Opened];
    }
    // The queue no longer exists at the device: removed, or gone with the device.
    void closed(bool removedByUs) {
        if (!open()) return;
        const bool hadFrames = carried();
        // The queue the rate question was asked for is gone.
        if (station == rateStation) rateStationLive = false;
        qid = -1;
        station = 0;
        stationToken = 0;
        configured = statedWide = noted = false;
        amsduSize = amsduTids = 0;
        removeFailures = 0;
        removeRetryNs = 0;
        retiredForArm = retiredForPeer = false;
        if (removedByUs) {
            ++counts[Removed];
            ++removals[hadFrames ? RemovedCarried : RemovedEmpty];
        }
        // With the last queue of the arm the refusals end.
        if (!asideCount()) {
            refusedCount = 0;
            refusedOver = false;
            // And a failed removal does not stop the next arm's.
            if (AWDL_PART_EVICT_OFF_ENDS_WITH_QUEUES) evictOff = false;
        }
    }
    // Whether a frame may take the peer queue now (GP2 microseconds). The held-frame flush
    // comes only beside 44, at the end the device reports, which is one session length after
    // the start it took, however late that start was.
    // And not before the spacing after the previous completion on the queue (host time).
    enum Gate { Open, NotLinked, NoRoom, TooSoon, AfterHeld };
    // The queue rests in the session a frame of it was held in.
    bool rests(bool up, uint64_t start, bool part = AWDL_PART_PEER_QUEUE_NO_SETTLE) const {
        return part && up && heldInSession && !restLifted && start == heldSessionStart;
    }
    // With held frames flushed inside the session, the session only
    // has to be up, and no spacing is kept.
    static Gate gate(bool linked, bool up, uint64_t start, uint32_t sessionUs, uint64_t now,
                     uint64_t lastDone = 0, uint64_t nowNs = 0, bool moveHeld = AWDL_PART_PEER_QUEUE_MOVE_HELD) {
        if (!linked) return NotLinked;
        if (moveHeld) return up ? Open : NoRoom;
        const uint64_t end = start+sessionUs;
        if (!(up && end > now && end-now <= sessionRoomUs)) return NoRoom;
        return lastDone && (nowNs < lastDone || nowNs-lastDone < spacingNs) ? TooSoon : Open;
    }
    // A frame for the data peer left on station 3 while the queue could carry it.
    void keptOnSync(Gate why) {
        if (why != Open) ++(why == NotLinked ? notLinked : why == TooSoon ? tooSoon : why == AfterHeld ? afterHeld : outsideRoom);
    }
    // The queue carries nothing more in this arm; it stays installed until the close.
    // Unless it was retired only because its peer is not the data
    // peer; any other cause makes it final.
    void retire(bool forPeer = false) {
        if (!open() || (retiredForArm && (forPeer || !retiredForPeer))) return;
        if (!retiredForArm && off == On && havePeer && memcmp(dataPeer,peer,6)) ++counts[Retired];
        retiredForArm = true;
        retiredForPeer = forPeer;
    }
    // Causes that retire the queue for the arm: off, its station gone or replaced.
    bool endsForArm(bool stationPresent, uint64_t token) const {
        return off != On || !stationPresent || token != stationToken;
    }
    bool peerLeft() const { return !havePeer || memcmp(dataPeer,peer,6); }
    // The worker's step for the open queue. Returns whether it carries nothing now.
    bool follow(bool stationPresent, uint64_t token) {
        if (!open()) return true;
        if (endsForArm(stationPresent,token)) { retire(false); return true; }
        if (peerLeft()) { retire(true); return true; }
        if (retiredForArm && retiredForPeer) {
            retiredForArm = retiredForPeer = false;
            ++resumed;
        }
        return retiredForArm;
    }
    // The queue is removed only where the queue of station 3 is: in the close, with the
    // session removed, so the radio no longer goes to 44.
    static bool removable(bool closing, bool session) { return closing && !session; }
    // The retire causes of the open queue: off, its station gone or replaced, its peer no
    // longer the data peer. A pause retires nothing.
    bool mustRetire(bool stationPresent, uint64_t token) const {
        return open() && (endsForArm(stationPresent,token) ? !retiredForArm || retiredForPeer :
                          peerLeft() && !retiredForArm);
    }
    // The flush before the removal: answered for this queue, and empty when both read
    // positions stand at the producer with nothing queued.
    // One queue named, and the answer kept for publication.
    bool flushProves(bool answered, unsigned queues, unsigned sta, unsigned tid, unsigned queue, uint16_t before,
                     uint16_t after, uint16_t producer, unsigned queued) {
        ++flushAsked;
        lastFlushQueues = answered ? queues : UINT32_MAX;
        lastFlushBefore = before;
        lastFlushAfter = after;
        lastFlushProducer = producer;
        lastFlushQueued = queued;
        lastFlushMatch = answered ? unsigned(sta == station) | unsigned(tid == dataTid)<<1 | unsigned(int(queue) == qid)<<2 : 0;
        lastFlushGone = answered && !queues && sta == station;
        if (!answered) return false;
        ++flushAnswered;
        const bool empty = queues == 1 && lastFlushMatch == 7 && before == after && after == producer && !queued;
        // An answer that names no queue for the station is neither: the queue is gone.
        if (!goneByAnswer()) ++(empty ? flushEmpty : flushNotEmpty);
        return empty;
    }
    // A frame on the peer queue was given to the device, or completed there.
    void framePublished(uint64_t nowNs) {
        publishGapNs = lastDoneNs && nowNs >= lastDoneNs ? nowNs-lastDoneNs : UINT64_MAX;
    }
    // An acknowledgement ends the run of held frames. A frame that
    // was held ends released untried or completed after all.
    void frameCompleted(uint64_t nowNs, bool acked = false, bool untried = false, bool notHeard = false,
                        uint32_t slotUs = 0) {
        lastDoneNs = nowNs;
        ++sentSlot[slotBin(slotUs)];
        if (notHeard && !untried) ++(acked ? unheardAcked : unheardUnacked);
        if (notHeard && acked) unheardRun = 0;
        if (acked) heldRun = 0;
        if (heldOpen) ++(untried ? heldReleased : heldCompleted);
        if (heldOpen && untried) heldFlushNs = nowNs;
        heldOpen = false;
    }
    // The device held the frame of the peer queue. Returns true when the queue went off.
    // With held frames moved: off after heldInRow held frames with no acknowledgement
    // between them; otherwise after heldTries in all.
    // A held frame sent while the peer was not heard says nothing
    // about the queue: the peer may not have been there. It does not count towards the run.
    bool held(bool moveHeld = AWDL_PART_PEER_QUEUE_MOVE_HELD, bool up = false, uint64_t sessionStart = 0,
              bool notHeard = false, uint64_t nowNs = 0, bool pause = AWDL_PART_DEVICE_RATE_PAUSE,
              bool atOnce = AWDL_PART_DEVICE_HELD_PAUSES_AT_ONCE) {
        heldInSession = up;
        heldSessionStart = sessionStart;
        restLifted = false;
        ++heldOnPeer;
        ++(publishGapNs < backToBackNs ? heldBackToBack : heldSpaced);
        lastHeldGapUs = publishGapNs == UINT64_MAX ? UINT64_MAX : publishGapNs/1000;
        heldOpen = true;
        // A held frame ends the frames of the device's choice.
        // With the pause only a frame of the device's choice counts,
        // not in the first second, not while the peer was not heard, and by the window.
        if (!pause) { if (deviceArmed()) deviceStepsBack(DeviceRateHeld); }
        else if (deviceAtDevice) {
            deviceAtDevice = false;
            ++deviceHeld;
            deviceHeldNs = nowNs;
            // At once: the device holds a frame while its own block
            // acknowledgement request is pending, and no second frame may meet that.
            if (atOnce) {
                if (notHeard) ++deviceHeldUnheard;
                else if (nowNs < deviceGraceUntilNs) ++deviceHeldInGrace;
                devicePause(PauseHeld,nowNs);
            } else if (notHeard) ++deviceHeldUnheard;
            else if (nowNs < deviceGraceUntilNs) ++deviceHeldInGrace;
            else {
                deviceWindowPush(true);
                if (deviceWindowHeld > deviceHeldLimit) devicePause(PauseHeld,nowNs);
            }
        }
        if (notHeard) { ++unheardHeld; return false; }
        ++heldRun;
        if ((moveHeld ? heldRun < heldInRow : heldOnPeer < heldTries) || off != On) return false;
        closeForBoot(Held);
        return true;
    }
    // The packets of a frame released untried went back to the data queue, or did not fit.
    void moved(bool kept) { ++(kept ? movedToSync : moveDropped); }
    // The queue is gone by the device's own answer to a flush.
    bool goneByAnswer(bool part = AWDL_PART_PEER_QUEUE_CONFIRM_REMOVE) const { return part && lastFlushGone; }
    // A REMOVE answer is accepted as read when it is empty or the queue configuration
    // reply with a zero second 16-bit word.
    static bool removeAccepted(const uint8_t *bytes, uint32_t length) {
        return !length || (length == 8 && !bytes[2] && !bytes[3]);
    }
    // Keep the length and the first words of a REMOVE answer that was not accepted as
    // read. When the head holds one of these addresses no word is kept: ours on the private
    // link, the peer's, the station's own and the access point's.
    void noteRemoveReply(const uint8_t *bytes, uint32_t length, const uint8_t *own, const uint8_t *other,
                         const uint8_t *station = nullptr, const uint8_t *ap = nullptr) {
        removeReplyLen = length;
        uint8_t head[4*replyWords]{};
        // No answer was kept: nothing to read.
        const unsigned kept = length == UINT32_MAX ? 0 : length < sizeof(head) ? unsigned(length) : unsigned(sizeof(head));
        memcpy(head,bytes,kept);
        bool address = false;
        for (unsigned i = 0; i+6 <= kept; ++i)
            address |= !memcmp(head+i,own,6) || !memcmp(head+i,other,6) || (station && !memcmp(head+i,station,6)) ||
                (ap && !memcmp(head+i,ap,6));
        for (unsigned i = 0; i < replyWords; ++i)
            removeReply[i] = address ? 0 : uint32_t(head[4*i]) | uint32_t(head[4*i+1])<<8 |
                uint32_t(head[4*i+2])<<16 | uint32_t(head[4*i+3])<<24;
    }
    // Whether the open queue carried a frame in its lifetime.
    bool carried() const { return open() && counts[Sent] > sentAtOpen; }
    // A removal command of the open queue that failed, by any error.
    void removeFailed() { ++removals[carried() ? RemoveFailedCarried : RemoveFailedEmpty]; }
    // The station and the rate configuration as they were sent.
    void stationStated(int error, const StationParams &p) {
        ++stationRestated;
        stationErrno = uint32_t(error < 0 ? -error : error);
        stationWords[0] = p.mimo;
        stationWords[1] = p.spacing;
        stationWords[2] = p.maxSize;
        stationWords[3] = p.spLength;
    }
    void rateSent(const RateConfig &config, bool first, int error) {
        ++rateSends;
        if (first) {
            rateFirstErrno = uint32_t(error < 0 ? -error : error);
            rateFirstWidth = config.bytes[RateConfig::widthAt]+1u;
        } else for (unsigned i = 0; i < 4; ++i) rateWords[i] = config.word(i);
    }
    // A command of the peer queue that failed.
    void commandFailed(uint32_t command, Operation operation, int error, uint32_t status) {
        ++commandErrors;
        lastCommand = command;
        lastOperation = operation;
        lastErrno = uint32_t(error < 0 ? -error : error);
        lastStatus = status;
    }
    void closeForBoot(Off why) {
        if (off == On && why != On) off = why;
    }
    // The next removal waits for its spacing after a refused one.
    bool removeWaits(uint64_t now) const { return removeRetryNs && now < removeRetryNs; }
    // A removal the device refused: the queue is off for the boot. Returns true when the
    // tries are spent and the device must be restarted to end the queue.
    bool removeRefused(uint64_t now) {
        ++counts[RemoveFailed];
        closeForBoot(QueueFailed);
        if (++removeFailures >= removeTries) { removeRetryNs = 0; return true; }
        removeRetryNs = now+removeSpacingNs;
        return false;
    }
    // The configuration is due after the opening, and again when the width of the context
    // differs from what it states.
    // Never without the rate configuration part.
    bool configDue(bool contextWide, bool rates = AWDL_PART_PEER_QUEUE_RATE_CONFIG) const {
        return rates && open() && off == On && (!configured || statedWide != contextWide);
    }
    void configAnswered(bool accepted, bool wide) {
        if (!accepted) {
            ++counts[ConfigRefused];
            closeForBoot(Off::ConfigRefused);
            return;
        }
        if (configured) ++counts[Restated];
        ++counts[Configs];
        configured = true;
        statedWide = wide;
    }
    // A frame on the peer queue goes out no wider than the configuration in force states;
    // without the rate configuration part, as wide as on the queue of station 3.
    bool sendsWide(bool contextWide, bool rates = AWDL_PART_PEER_QUEUE_RATE_CONFIG) const {
        return contextWide && (!rates || (configured && statedWide));
    }
    // The rate notification for the station.
    void note(bool amsdu, uint32_t size, uint32_t tids, bool hasRate = false, uint32_t rate = 0) {
        ++counts[Notes];
        if (hasRate) { ++noteRates; noteLastRate = rate; }
        // The device's rate control spoke for the station asked about.
        if ((rateAsking || rateTrialAsked) && rateStationLive && station == rateStation) rateNoted = true;
        if (!amsdu) return;
        const bool before = granted();
        noted = true;
        amsduSize = size;
        amsduTids = tids;
        if (granted() && !before) ++counts[Granted];
        if (!granted()) ++counts[NotGranted];
    }
    // The device gave an A-MSDU length above a single frame and enabled TID 0.
    bool granted() const { return noted && amsduSize > singleFrameBody && (amsduTids >> dataTid & 1); }
    // The longest body of a bundle on the queue a frame leaves on. On the queue of station 3
    // and before the device's word: a single frame. On the peer queue after it: the device's
    // length, and never above what the peer receives. Without the rate configuration part
    // no grant is taken: a single frame on both queues.
    uint32_t bodyCap(bool onPeer, uint32_t peerBody, bool part = AWDL_PART_PEER_QUEUE,
                     bool rates = AWDL_PART_PEER_QUEUE_RATE_CONFIG) const {
        if (!part) return UINT32_MAX;
        if (!onPeer || !rates || !granted()) return singleFrameBody;
        return amsduSize < peerBody ? amsduSize : peerBody;
    }
    const uint64_t *publish() const {
        for (unsigned i = 0; i < Counts; ++i) published[i] = counts[i];
        published[Counts] = off;
        published[Counts+1] = open();
        published[Counts+2] = configured;
        published[Counts+3] = statedWide;
        published[Counts+4] = noted;
        published[Counts+5] = amsduSize;
        published[Counts+6] = amsduTids;
        published[Counts+7] = granted();
        for (unsigned i = 0; i < Removals; ++i) published[Counts+stateValues+i] = removals[i];
        uint64_t *error = published+Counts+stateValues+Removals;
        error[0] = commandErrors;
        error[1] = lastCommand;
        error[2] = lastOperation;
        error[3] = lastErrno;
        error[4] = lastStatus;
        uint64_t *hold = error+errorValues;
        hold[0] = heldOnPeer;
        hold[1] = heldBackToBack;
        hold[2] = heldSpaced;
        hold[3] = lastHeldGapUs;
        hold[4] = outsideRoom;
        hold[5] = notLinked;
        uint64_t *close = hold+heldValues;
        close[0] = tooSoon;
        close[1] = flushAsked;
        close[2] = flushAnswered;
        close[3] = flushEmpty;
        close[4] = flushNotEmpty;
        close[5] = leftForStop;
        close[6] = retiredForArm;
        uint64_t *follow = close+closeValues;
        follow[0] = flipsHeld;
        follow[1] = resumed;
        follow[2] = retiredForPeer;
        follow[3] = lastReplyLen;
        follow[4] = lastFlushQueues;
        follow[5] = lastFlushBefore;
        follow[6] = lastFlushAfter;
        follow[7] = lastFlushProducer;
        follow[8] = lastFlushQueued;
        follow[9] = lastFlushMatch;
        uint64_t *move = follow+followValues;
        move[0] = removedByAnswer;
        move[1] = removeReplyLen;
        for (unsigned i = 0; i < replyWords; ++i) move[2+i] = removeReply[i];
        move[6] = heldRun;
        move[7] = heldReleased;
        move[8] = heldCompleted;
        move[9] = movedToSync;
        move[10] = resent;
        move[11] = moveDropped;
        uint64_t *rest = move+moveValues;
        rest[0] = afterHeld;
        rest[1] = settleSkipped;
        uint64_t *notHeard = rest+restValues;
        notHeard[0] = unheardAcked;
        notHeard[1] = unheardUnacked;
        notHeard[2] = unheardHeld;
        uint64_t *where = notHeard+unheardValues;
        for (unsigned i = 0; i < timeBins; ++i) {
            where[i] = holdStart[i];
            where[timeBins+i] = holdToEnd[i];
            where[2*timeBins+i] = holdHeard[i];
            where[3*timeBins+i] = holdAcked[i];
        }
        for (unsigned i = 0; i < slotBins; ++i) {
            where[4*timeBins+i] = holdSlot[i];
            where[4*timeBins+slotBins+i] = sentSlot[i];
        }
        where[4*timeBins+2*slotBins] = restLiftedByHeard;
        where[4*timeBins+2*slotBins+1] = restWholeSession;
        where[4*timeBins+2*slotBins+2] = unheardStopped;
        where[4*timeBins+2*slotBins+3] = restByCount;
        uint64_t *each = where+holdValues;
        for (unsigned i = 0; i < PerPeers; ++i) each[i] = perPeer[i];
        each[PerPeers] = uint64_t(qid+1);
        each[PerPeers+1] = installed();
        each[PerPeers+2] = perPeerOff;
        uint64_t *room = each+perPeerValues;
        room[0] = evicted;
        room[1] = evictFailed;
        room[2] = evictOff;
        room[3] = heldForDemand;
        room[4] = demandCount;
        room[5] = refusalsOver;
        uint64_t *rate = room+evictValues;
        rate[0] = rateTrialAsked;
        rate[1] = rateTrialAccepted;
        rate[2] = rateTrialMarkedFailed;
        rate[3] = rateTrialErrno;
        rate[4] = rateTrialReplyLen;
        rate[5] = rateTrialWord;
        rate[6] = peerBaNotifs;
        rate[7] = peerBaTxed;
        rate[8] = peerBaDone;
        uint64_t *device = rate+rateValues;
        device[0] = rateAnswerRead;
        device[1] = rateNoted;
        device[2] = rateStationLive;
        device[3] = deviceArmed();
        device[4] = deviceRateOff;
        device[5] = deviceFrames;
        device[6] = deviceAcked;
        device[7] = deviceFailed;
        device[8] = deviceRetries;
        device[9] = deviceMediaUs;
        device[10] = deviceLastRate;
        for (unsigned i = 0; i < deviceTypes; ++i) device[11+i] = deviceType[i];
        for (unsigned i = 0; i < deviceCodes; ++i) device[19+i] = deviceCode[i];
        for (unsigned i = 0; i < deviceWidths; ++i) device[35+i] = deviceWidth[i];
        uint64_t *ramp = device+deviceValues;
        ramp[0] = stationRestated;
        ramp[1] = stationErrno;
        for (unsigned i = 0; i < 4; ++i) { ramp[2+i] = stationWords[i]; ramp[6+i] = rateWords[i]; }
        ramp[10] = rateSends;
        ramp[11] = rateFirstErrno;
        ramp[12] = rateFirstWidth;
        ramp[13] = noteRates;
        ramp[14] = noteLastRate;
        ramp[15] = deviceStream2;
        ramp[16] = deviceShortGuard;
        ramp[17] = deviceLdpc;
        ramp[18] = deviceStbc;
        ramp[19] = deviceTopCode;
        for (unsigned i = 0; i < DevicePauses; ++i) ramp[20+i] = devicePaused[i];
        ramp[23] = devicePauseUntilNs/1000000;
        ramp[24] = deviceWindowHeld;
        ramp[25] = deviceHeld;
        ramp[26] = deviceHeldInGrace;
        ramp[27] = deviceHeldUnheard;
        ramp[28] = deviceFlushed;
        ramp[29] = deviceAtDevice;
        for (unsigned i = 0; i < BaDids; ++i) ramp[30+i] = baDid[i];
        ramp[36] = baLastFlags;
        ramp[37] = baLastRate;
        ramp[38] = deviceFailRun;
        ramp[39] = rateWaited;
        uint64_t *probe = ramp+rampValues;
        probe[0] = linkRestated;
        probe[1] = linkErrno;
        probe[2] = rateInterrupted;
        probe[3] = syncHeldInside;
        probe[4] = syncHeldState;
        probe[5] = syncHeldSinceFlushUs;
        probe[6] = syncHeldSinceDeviceHoldUs;
        probe[7] = syncHeldInPause;
        uint64_t *lng = probe+probeValues;
        lng[0] = longSent;
        lng[1] = longAcked;
        lng[2] = longHeld;
        lng[3] = longFailed;
        lng[4] = longEnd;
        lng[5] = longOpen();
        lng[6] = longOverSent;
        lng[7] = longOverAcked;
        lng[8] = longSmallest;
        lng[9] = longLargest;
        lng[10] = longLargestAcked;
        lng[11] = longLastBody;
        return published;
    }
};

// A report the device still owes for a frame released on the flush answer, per queue id
// and kept for the boot. The device completes the frames of one queue in ring order, so
// any later completion on the same id proves the report will not come. A device restart
// ends every queue and every record. The record blocks nothing.
struct OwedReports {
    static constexpr unsigned queues = 64;
    struct Record { bool owed; uint16_t position; uint64_t lifetime, sinceNs; };
    Record records[queues]{};
    enum Count { Late, ClearedByLater, Carried, Reopened, AtOwed, Restarts, Superseded, DroppedAtSyncOpen, Counts };
    uint64_t counts[Counts]{}, longestUs = 0;
    static constexpr unsigned publishedValues = Counts+2;
    mutable uint64_t published[publishedValues]{};
    // A frame at ring position position of the queue's lifetime was released on the flush answer.
    void released(unsigned qid, unsigned position, uint64_t lifetime, uint64_t now) {
        if (qid >= queues) return;
        auto &r = records[qid];
        if (r.owed) ++counts[Superseded];
        r = {true,uint16_t(position),lifetime,now};
    }
    // A completion on the queue for the frame after ring position sequence-1. The report of
    // a record of another lifetime at its own position is consumed here and finishes
    // nothing. Returns true when the completion was that late report.
    bool consumesLate(unsigned qid, unsigned sequence, uint64_t lifetime, uint64_t now) {
        if (qid >= queues || !records[qid].owed || records[qid].lifetime == lifetime ||
            ((records[qid].position+1u)&4095u) != (sequence&4095u)) return false;
        end(qid,now);
        ++counts[Late];
        return true;
    }
    // The late report of a frame released in the same lifetime, consumed by the existing path.
    void lateInLifetime(unsigned qid, unsigned position, uint64_t lifetime, uint64_t now) {
        if (qid >= queues || !records[qid].owed || records[qid].lifetime != lifetime ||
            records[qid].position != uint16_t(position)) return;
        end(qid,now);
        ++counts[Late];
    }
    // A matched completion of a later frame on the same queue id.
    void laterCompletion(unsigned qid, uint64_t now) {
        if (qid >= queues || !records[qid].owed) return;
        end(qid,now);
        ++counts[ClearedByLater];
    }
    // The queue was removed with a record outstanding; the record stays for the boot.
    void removed(unsigned qid) {
        if (qid < queues && records[qid].owed) ++counts[Carried];
    }
    // A queue id given out again. A record at the position the new lifetime starts at would
    // make its first completion ambiguous: such an opening is refused by the caller.
    bool reopenAtOwed(unsigned qid, unsigned start) {
        if (qid >= queues || !records[qid].owed) return false;
        ++counts[Reopened];
        if ((records[qid].position&4095u) != (start&4095u)) return false;
        ++counts[AtOwed];
        return true;
    }
    // The queue of station 3 opened at the owed position. The device sets the start, and
    // waiting for a restart would be a latch, so the opening is accepted and the record
    // dropped. Assumed, not proved: on this device no
    // frame released on a flush answer has had a late report; a late
    // one would still meet the unknown-owner checks of the reply.
    void dropAtSyncOpen(unsigned qid) {
        if (qid >= queues || !records[qid].owed) return;
        records[qid] = {};
        ++counts[DroppedAtSyncOpen];
    }
    bool owes(unsigned qid) const { return qid < queues && records[qid].owed; }
    void deviceRestarted() {
        bool any = false;
        for (auto &r : records) { any |= r.owed; r = {}; }
        if (any) ++counts[Restarts];
    }
    void end(unsigned qid, uint64_t now) {
        auto &r = records[qid];
        const auto us = now > r.sinceNs ? (now-r.sinceNs)/1000 : 0;
        if (us > longestUs) longestUs = us;
        r = {};
    }
    const uint64_t *publish() const {
        unsigned owed = 0;
        for (const auto &r : records) owed += r.owed;
        for (unsigned i = 0; i < Counts; ++i) published[i] = counts[i];
        published[Counts] = owed;
        published[Counts+1] = longestUs;
        return published;
    }
};
}
