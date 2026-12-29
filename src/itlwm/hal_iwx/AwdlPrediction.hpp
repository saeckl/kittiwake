// SPDX-License-Identifier: GPL-2.0
// Read-only timing of a direct master on the associated primary channel 44.
// Holds the byte helpers of the AWDL files, NativePlan (the plan the family programs with
// SET 129), the numeric histories of the family's SETs and templates, decode(), which
// reads the sync, channel sequence, tree and election TLVs of a received AWDL action frame
// into an Anchor, and Prediction, which follows a root's clock from such anchors and
// names the cause when the lock ends. Nothing here transmits.
// Included by AwdlPsf.hpp, AwdlShadow.hpp and AwdlTemplateCensus.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlRx.hpp" // Shared AWDL action padding boundary.
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace awdl_prediction {
inline uint16_t u16(const uint8_t *p) { return p[0] | uint16_t(p[1]) << 8; }
inline uint32_t u32(const uint8_t *p) { return u16(p) | uint32_t(u16(p + 2)) << 16; }
inline void increment(uint32_t &n) { if (n != UINT32_MAX) ++n; }

// SET 129 on family 4C07538B, including its native AW step.
struct NativePlan {
    static constexpr unsigned header = 16, stride = 12, capacity = 32;
    uint8_t bytes[header + stride * capacity] = {};
    bool observed = false, paddingOmitted = false;
    unsigned count() const { return bytes[5] <= capacity ? bytes[5] : 0; }
    unsigned size() const { return header + stride * count(); }
    static uint8_t channel(const uint8_t *descriptor, unsigned index) {
        return descriptor[header + stride * index];
    }
    // Compare all announced 44 slots when a follower changes its sequence.
    uint32_t mask44() const {
        uint32_t mask = 0;
        for (unsigned i = 0; i < count(); ++i)
            if (channel(bytes, i) == awdl_link::channel()) mask |= 1u << i;
        return mask;
    }
    unsigned slot(uint32_t target) const {
        return count() ? (target / (1u + bytes[7])) % count() : UINT32_MAX;
    }
    void accept(const uint8_t *descriptor) {
        observed = true;
        paddingOmitted = false;
        memcpy(bytes, descriptor, 10);
        // Family initializes the remaining header and record padding to zero.
        // An external SET may supply opaque data there. Never export it.
        for (unsigned i = 10; i < size(); ++i) {
            if (i >= header && (i-header) % stride < 4) bytes[i] = descriptor[i];
            else {
                paddingOmitted |= descriptor[i] != 0;
                bytes[i] = 0;
            }
        }
    }
};

// Only numeric fields of the matched native descriptors. No borrowed pointer
// or payload enters the observation. The table includes pre-delivery SETs.
struct SetSample {
    uint32_t calls, changes, last[5];
};
struct SetHistory {
    SetSample rows[8] = {};
    void observe(int request, const void *data) {
        if (!data) return;
        auto *p = static_cast<const uint8_t *>(data);
        uint32_t words[5] = {};
        unsigned row;
        switch (request) {
        case 116: row = 0; memcpy(words, p, 20); break;
        case 225: row = 1; words[0] = u32(p+12); words[1] = u32(p+16); words[2] = u16(p+40); break;
        case 151: row = 2; words[0] = u32(p+4); break;
        case 129: row = 3; words[0] = p[5]; words[1] = words[0] && words[0] <= NativePlan::capacity ? NativePlan::channel(p, 0) : 0; break;
        case 136: row = 4; words[0] = u32(p+4); break;
        case 208: row = 5; words[0] = u32(p+4); break;
        case 117: row = 6; words[0] = u32(p+8); break;
        case 134: row = 7; words[0] = u32(p+4); break;
        default: return;
        }
        auto &sample = rows[row];
        if (sample.calls && memcmp(sample.last, words, sizeof(words))) increment(sample.changes);
        memcpy(sample.last, words, sizeof(words));
        increment(sample.calls);
    }
};

// The two family producers supply TLVs starting at payload byte zero.
// UINT32_MAX marks unavailable comparisons/steps. Hop and metric words have
// meaning only when hasElection is set. Keep the previous AW private per SET.
constexpr uint32_t unavailable = UINT32_MAX;
struct TemplateSummary {
    uint32_t valid = 0, invalid = 0, lastValid = 0, hasElection = 0;
    uint32_t sameMaster = unavailable, topIsLocal = unavailable, hops = 0;
    uint32_t selfMetric = 0, topMetric = 0, syncIsLocal = unavailable, awStep = unavailable, topCounter = 0;
};
static_assert(sizeof(TemplateSummary) == 12 * sizeof(uint32_t), "template evidence layout");
// Compare borrowed election identities before returning from SET 151.
struct TemplateMatch {
    bool root = false, parent = false, metric = false;
};
struct TemplateHistory {
    TemplateSummary summary[2];
    int latest = -1; // Latest accepted SET in this lifetime
    uint32_t previousAW[2] = {unavailable, unavailable};

    TemplateMatch observe(int request, const void *descriptor, const uint8_t *local, const uint8_t *announced = nullptr) {
        TemplateMatch match;
        const bool mi = request == 225;
        const unsigned i = mi ? 1 : 0;
        latest = int(i);
        const auto *data = static_cast<const uint8_t *>(descriptor);
        size_t n = mi ? u16(data + 40) : u32(data + 4);
        const uint8_t *p;
        memcpy(&p, data + (mi ? 48 : 8), sizeof(p));
        TemplateSummary next;
        next.valid = summary[i].valid;
        next.invalid = summary[i].invalid;
        uint32_t aw = unavailable;
        bool ok = p && n && n <= 2304;
        while (ok && n) {
            if (n < 3) { ok = false; break; }
            const unsigned tag = p[0], len = u16(p + 1);
            p += 3;
            n -= 3;
            if (len > n) { ok = false; break; }
            if (tag == 24) {
                if (len != 40 || next.hasElection) { ok = false; break; }
                next.hasElection = 1;
                next.sameMaster = !memcmp(p, p + 6, 6);
                if (local) next.topIsLocal = !memcmp(p, local, 6);
                next.topCounter = u32(p + 12);
                next.hops = u32(p + 16);
                next.topMetric = u32(p + 20);
                next.selfMetric = u32(p + 24);
                if (announced && local) {
                    match.root = !memcmp(p, announced, 6);
                    match.parent = !memcmp(p + 6, announced, 6);
                    match.metric = next.topMetric > next.selfMetric ||
                        (next.topMetric == next.selfMetric && memcmp(p, local, 6) > 0);
                }
            } else if (tag == 4) {
                if (len < 33 || aw != unavailable) { ok = false; break; }
                if (local) next.syncIsLocal = !memcmp(p + 21, local, 6);
                aw = u16(p + 29);
                if (previousAW[i] != unavailable) next.awStep = uint16_t(aw - previousAW[i]);
            }
            n -= len;
            p += len;
        }
        if (ok) {
            increment(next.valid);
            next.lastValid = 1;
            summary[i] = next;
            previousAW[i] = aw;
        } else {
            TemplateSummary invalid;
            invalid.valid = next.valid;
            invalid.invalid = next.invalid;
            increment(invalid.invalid);
            summary[i] = invalid;
            previousAW[i] = unavailable;
        }
        return ok ? match : TemplateMatch{};
    }
};

enum Loss { None, Lifetime, Silence, Master, Channel, Schedule, Clock, Sequence, Residual, Superseded, LossKinds };
// Count wire shapes before applying the direct-root policy.
struct DecodeStats {
    uint32_t results[LossKinds] = {}, conflicts = 0, lowerRoots = 0, lowerRootsUndecoded = 0;
    // In tag order 4, 5, 18, 20, 24. Columns are last length and distinct lengths.
    uint32_t lengths[5][2] = {};
    uint32_t opclass44[256] = {}, entryCounts[256] = {}, steps[256] = {};
};
struct Record {
    uint32_t lock, reason, gp2, aw, frameSequence, targetAW, boundaryGP2;
};
static_assert(sizeof(Record) == 28 && sizeof(SetSample) == 28, "T0 property word layout");
constexpr unsigned capacity = 512;
// The first range preserves the individual T0 anchor rejection
// reasons. Explicit identity/clock replacements also apply to air-managed locks.
enum LockEnd : unsigned { SenderChange = LossKinds, RootChange, AirClockChange,
                          AirAdoption, ProfileReset, LockEndKinds };
// Count events in disjoint ten-second intervals starting at arm.
struct ArmRate {
    uint64_t origin = 0, interval = 0, count = 0, maximum = 0, bins3 = 0;
    void start(uint64_t now) { origin = now; interval = count = 0; }
    void event(uint64_t now) {
        if (!origin || now < origin) return;
        const auto bin = (now-origin)/10000000000ULL;
        if (bin != interval) { interval = bin; count = 0; }
        if (++count == 3) ++bins3;
        if (count > maximum) maximum = count;
    }
};
struct Series {
    ArmRate churn;
    uint32_t lockEnds[LockEndKinds]{}, lifetimeBins[4]{}, pulseAnchors[4]{};
    NativePlan nativePlan;
    DecodeStats decode;
    Record rows[capacity] = {};
    uint64_t written = 0;
    uint32_t locks = 0, losses[LossKinds] = {}, heldRejects[LossKinds] = {};
    void add(Record row) { rows[written++ % capacity] = row; }
};
struct Slice {
    const uint8_t *p;
    size_t n;
};
struct Anchor {
    uint8_t sender[6], root[6], presence, step, entries;
    bool relayParent; // A consistent one-hop declaration, never a T0 anchor.
    bool namesRoot, channelsKnown; // Standalone TLV 18 is authoritative
    uint16_t period, af, common, guard, aw, sequence, target;
    uint32_t channelMask, phy, counter, until, metric;
};

// The classifier caps the management body at 2304 bytes. Keep the exact
// length membership private and publish only the last value and cardinality.
struct LengthHistory {
    uint32_t seen[5][2304 / 32 + 1] = {};
    void observe(unsigned row, unsigned len, DecodeStats &stats) {
        if (len > 2304) return;
        auto &word = seen[row][len / 32];
        const uint32_t bit = uint32_t(1) << (len % 32);
        stats.lengths[row][0] = len;
        if (!(word & bit)) {
            word |= bit;
            ++stats.lengths[row][1];
        }
    }
};

inline void observeSequence(Slice seq, DecodeStats &stats) {
    if (seq.n < 4) return;
    const unsigned entries = 1u + seq.p[0];
    increment(stats.entryCounts[entries-1]);
    increment(stats.steps[seq.p[3]]);
    if (seq.p[1] != 3) return;
    for (unsigned i = 0; i < entries && 8u + 2*i <= seq.n; ++i)
        if (seq.p[6+2*i] == awdl_link::channel()) increment(stats.opclass44[seq.p[7+2*i]]);
}

inline bool primary44(const uint8_t *entry) {
    const unsigned cls = entry[1];
    // The classes a device names the link's channel as a primary with: 20, 40, 80 and 160 MHz.
    if (awdl_link::channel() == awdl_link::upper) return entry[0] == 149 && (cls == 124 || cls == 125 || cls == 126 || cls == 128);
    return entry[0] == 44 && (cls == 115 || cls == 116 || cls == 128 || cls == 129);
}

// Share the timing decode with the host PSF round trip. The RX
// caller still requires a direct root before accepting a clock observation.
inline Loss decodeSchedule(const uint8_t *f, Slice sync, Slice seq, Slice embedded,
                           const uint8_t *election, Anchor &a) {
    const auto *s = sync.p;
    // TLV 18 supplies primaries. An embedded copy can use centre
    // channels in a different encoding while describing the same slot timing.
    const bool standalone = seq.p != nullptr;
    if (!standalone) seq = embedded;
    if (seq.n < 6 || seq.p[0] >= 32 || seq.p[1] != 3 || seq.p[2] ||
        u16(seq.p+4) != 0xffff) return Schedule;
    if (embedded.p && (embedded.n < 6 || embedded.p[0] != seq.p[0] ||
        embedded.p[3] != seq.p[3] || u16(embedded.p+4) != 0xffff)) return Schedule;
    a.entries = 1 + seq.p[0];
    a.step = seq.p[3];
    const size_t bytes = 6 + 2*a.entries;
    if (seq.n < bytes || seq.n - bytes > 3) return Schedule;
    a.channelsKnown = standalone;
    a.channelMask = 0;
    for (unsigned i = 0; i < a.entries; ++i)
        if (standalone && primary44(seq.p+6+2*i)) a.channelMask |= uint32_t(1) << i;
    a.period = u16(s+5);
    a.af = u16(s+7);
    a.common = u16(s+13);
    a.guard = s[4] < 2 ? 2 : s[4];
    a.presence = s[27];
    a.aw = u16(s+29);
    const uint32_t periodTU = uint32_t(a.period)*a.presence;
    if (!a.presence || (65536 % a.presence) || !a.period || !a.af ||
        periodTU > 1024 || a.common > periodTU || a.common <= 2u*a.guard) return Schedule;
    a.target = uint16_t(a.aw - a.aw % a.presence + a.presence);
    a.sequence = u16(f+22) >> 4;
    a.phy = u32(f+32);
    a.counter = election ? u32(election+12) : 0; // TLV 5 has no v2 counter.
    const uint32_t lag = a.phy - u32(f+36), countdown = u16(s+1);
    if (!a.phy || !u32(f+36) || countdown > periodTU || lag >= countdown*1024) return Clock;
    a.until = countdown*1024 - lag;
    return None;
}

// The caller has already classified an unfragmented, foreign AWDL action.
inline Loss decode(const uint8_t *f, size_t n, Anchor &a, DecodeStats &stats, LengthHistory &history) {
    Slice sync = {}, seq = {}, embedded = {}, tree = {}, election = {};
    bool invalid = false;
    for (size_t pos = 40, limit = awdl_rx::actionHeaderLimit(f,n); pos < limit;) {
        if (n - pos < 3) return Schedule;
        unsigned type = f[pos], len = u16(f + pos + 1);
        pos += 3;
        if (len > n - pos) return Schedule;
        Slice value = {f + pos, len};
        pos += len;
        Slice *slot;
        unsigned row;
        switch (type) {
        case 4:
            row = 0; slot = &sync;
            if (len > 33) {
                embedded = {value.p + 33, len - 33u};
                observeSequence(embedded, stats);
            }
            break;
        case 5: history.observe(1, len, stats); continue; // Election v2 governs T0.
        case 18: row = 2; slot = &seq; observeSequence(value, stats); break;
        case 20: row = 3; slot = &tree; break;
        case 24:
            row = 4; slot = &election;
            if (len == 40) {
                memcpy(a.root, value.p, 6);
                a.namesRoot = true;
                a.metric = u32(value.p+20); // Rank named roots even on decode failure.
            }
            break;
        case 29: invalid = true; continue;
        default: continue;
        }
        history.observe(row, len, stats);
        if (slot->p) invalid = true;
        *slot = value;
    }
    if (invalid || n < 40 || sync.n < 33 || election.n != 40) return Schedule;
    const auto *s = sync.p, *v = election.p, *sender = f + 10;
    memcpy(a.sender, sender, 6);
    memcpy(a.root, v, 6);
    const uint8_t zero[6]{};
    a.relayParent = u32(v+16) == 1 && u32(v+20) && !(v[0]&1) && memcmp(v,zero,6) &&
        memcmp(v,sender,6) && !memcmp(s+21,v,6) && !memcmp(v+6,v,6);
    if (memcmp(s+21, sender, 6) || memcmp(v, sender, 6) || memcmp(v+6, sender, 6) ||
        u32(v+16) || !u32(v+20) || u32(v+20) != u32(v+24) || u32(v+12) != u32(v+36))
        return Master;
    if (tree.n >= 6 && memcmp(tree.p, sender, 6)) return Master;
    return decodeSchedule(f, sync, seq, embedded, v, a);
}

struct Prediction {
    Series series;
    LengthHistory lengths;
    Anchor last = {};
    uint32_t gp2 = 0, boundary = 0;
    uint64_t observedNs = 0, conflictUntilNs = 0;
    uint8_t contender[6] = {};
    uint32_t conflictUs = 0, conflictMetric = 0;
    unsigned anchors = 0, rejectStreak = 0;
    uint16_t firstAW = 0, maxAF = 0;
    uint64_t lockedNs = 0;
    void endLock(unsigned cause, uint64_t now) {
        if (anchors != 3) return;
        increment(series.lockEnds[cause]);
        series.churn.event(now);
        const uint64_t age = now >= lockedNs ? now-lockedNs : 0;
        increment(series.lifetimeBins[age < 1000000000ULL ? 0 : age < 5000000000ULL ? 1 :
                                      age < 30000000000ULL ? 2 : 3]);
    }
    unsigned replacementCause(const Anchor &next, unsigned fallback) const {
        if (memcmp(next.sender,last.sender,6)) return SenderChange;
        if (memcmp(next.root,last.root,6)) return RootChange;
        return fallback;
    }
    void lose(Loss why, uint64_t now = 0, unsigned cause = LockEndKinds) {
        if (anchors == 3) {
            endLock(cause == LockEndKinds ? unsigned(why) : cause, now ? now : observedNs);
            increment(series.losses[why]);
            series.add({series.locks, why, gp2, last.aw, last.sequence, last.target, boundary});
        }
        rejectStreak = 0;
        anchors = 0;
        maxAF = 0;
        last = {};
        if (why == Lifetime) conflictUntilNs = 0;
    }
    // Allow 96 AWs between root observations on the current schedule.
    uint32_t silenceTimeoutUs() const {
        return 96u * last.period * 1024u;
    }
    uint32_t conflictTimeoutUs() const {
        uint32_t us = uint32_t(maxAF)*2048;
        return us < 1000000 ? us : 1000000;
    }
    bool airManaged = false;
    void expire(uint64_t now) {
        if (airManaged) return;
        if (anchors && now-observedNs >= uint64_t(silenceTimeoutUs())*1000) lose(Silence,now);
    }
    // An isolated bad sample cannot move the anchor or renew its silence timer.
    bool holdReject(Loss why) {
        if (anchors != 3 || (why != Clock && why != Schedule && why != Sequence)) return false;
        if (++rejectStreak == 3) return false;
        increment(series.heldRejects[why]);
        return true;
    }
    void startConflict(const Anchor &next, uint64_t now) {
        increment(series.decode.conflicts);
        conflictUs = conflictTimeoutUs();
        conflictMetric = next.metric;
        memcpy(contender, next.root, sizeof(contender));
        conflictUntilNs = now + uint64_t(conflictUs)*1000;
        lose(Master,now,SenderChange);
    }
    void observe(const uint8_t *f, size_t size, uint32_t rx, uint64_t now, uint8_t *successor = nullptr, bool *awReset = nullptr,
                 const uint8_t *treeRoot = nullptr, const uint8_t *returnRoot = nullptr,
                 const uint8_t *returnCandidate = nullptr) {
        expire(now);
        if (size < 40 || !(f[4] & 1) || (f[1] & 8)) return;
        // Only our tree's root can announce its merge. Other direct
        // roots cannot donate anchors, start a conflict or refresh the silence timer.
        // A previously nominated sender can return only by fully
        // decoding as a direct root. Its relay or malformed frame has no authority.
        const bool returning = treeRoot && memcmp(f+10,treeRoot,6);
        if (returning && !(returnRoot && !memcmp(f+10,returnRoot,6)) &&
            !(returnCandidate && !memcmp(f+10,returnCandidate,6))) return;
        Anchor next = {};
        Loss why = decode(f, size, next, series.decode, lengths);
        increment(series.decode.results[why]);
        if (returning) {
            if (why != None) return;
            lose(Master,now,replacementCause(next,Master));
            conflictUntilNs = 0;
        }
        if (why != None) {
            if (treeRoot && successor && why == Master && next.relayParent) {
                memcpy(successor,next.root,6);
                lose(Master,now,replacementCause(next,Master));
                return;
            }
            if (anchors && next.namesRoot && memcmp(next.root, last.root, 6)) {
                if (memcmp(f+10, last.sender, 6)) {
                    if (next.metric < last.metric) {
                        increment(series.decode.lowerRootsUndecoded);
                        return;
                    }
                    if (next.metric == last.metric) {
                        startConflict(next, now);
                        return;
                    }
                }
                if (successor && anchors == 3 && why == Master && next.relayParent &&
                    !memcmp(f+10,last.sender,6)) memcpy(successor,next.root,6);
                lose(Master,now,memcmp(f+10,last.sender,6) ? SenderChange : RootChange);
                return;
            }
            if (anchors && !memcmp(f+10, last.sender, 6) && holdReject(why)) return;
            if (anchors && (!memcmp(f+10, last.sender, 6) ||
                (why == Master && memcmp(next.root, last.sender, 6)))) lose(why,now);
            return;
        }
        // While roots alternate, every switch restarts the quiet interval.
        // Only a single surviving direct root can begin acquisition again.
        if (conflictUntilNs) {
            // Only contenders at the disputed rank extend its quiet interval.
            if (next.metric < conflictMetric && now < conflictUntilNs) {
                increment(series.decode.lowerRoots);
                return;
            }
            if (next.metric != conflictMetric) conflictUntilNs = 0;
            else if (memcmp(contender, next.sender, 6)) {
                memcpy(contender, next.sender, 6);
                conflictUntilNs = now + uint64_t(conflictUs)*1000;
            }
            if (now < conflictUntilNs) return;
            conflictUntilNs = 0;
        }
        const uint32_t edge = rx + next.until;
        // Rank complete direct roots before comparing unrelated clocks.
        if (anchors && memcmp(next.sender, last.sender, 6)) {
            if (next.metric < last.metric) {
                increment(series.decode.lowerRoots);
                return;
            }
            if (next.metric == last.metric) {
                startConflict(next, now);
                return;
            }
            if (successor && anchors == 3) memcpy(successor,next.root,6);
            lose(Superseded,now,SenderChange);
        }
        if (anchors) {
            const uint32_t elapsed = rx - gp2;
            const uint32_t senderElapsed = next.phy-last.phy;
            const int64_t clockError = int64_t(senderElapsed)-elapsed;
            const uint16_t advance = uint16_t(next.target - last.target);
            const int64_t residual = int64_t(elapsed) + next.until - last.until -
                                     int64_t(advance)*last.period*1024;
            const bool restarted = awReset && treeRoot && uint16_t(next.aw-last.aw) >= 0x8000;
            if (next.sequence == last.sequence && next.phy == last.phy) return;
            if (restarted) { *awReset = true; why = Sequence; }
            else if (next.sequence == last.sequence || next.phy == last.phy) return;
            else if (elapsed >= 0x80000000u || senderElapsed >= 0x80000000u ||
                     clockError < -int64_t(next.guard)*1024 || clockError > int64_t(next.guard)*1024) why = Clock;
            else if (elapsed >= silenceTimeoutUs()) why = Silence;
            else if (next.period != last.period || next.presence != last.presence ||
                     next.guard != last.guard || next.common != last.common || next.step != last.step ||
                     next.entries != last.entries) why = Schedule;
            else if (advance >= 0x8000 || uint16_t(next.aw-last.aw) >= 0x8000 ||
                     next.counter-last.counter >= 0x80000000u) why = Sequence;
            else if (residual < -int64_t(next.guard)*1024 || residual > int64_t(next.guard)*1024) why = Residual;
            if (why != None) {
                // Keep a qualified first frame on a restarted AW timeline.
                if (!treeRoot && holdReject(why)) return;
                const bool established = anchors == 3;
                lose(why,now);
                if (established && !treeRoot && (why == Sequence || why == Schedule || why == Clock)) return;
            }
        }
        rejectStreak = 0;
        if (!anchors) firstAW = next.aw;
        if (anchors < 2 || (anchors == 2 && next.aw != firstAW)) {
            ++anchors;
            if (anchors == 3) {
                increment(series.locks);
                lockedNs = now;
            }
        }
        gp2 = rx;
        last = next;
        if (next.af > maxAF) maxAF = next.af;
        boundary = edge;
        observedNs = now;
        // The countdown edge opens the next EAW. Include that opening and
        // search at most one 16-slot cycle, including across the AW wrap.
        if (anchors != 3 || !next.channelMask) return;
        for (unsigned ahead = 0; ahead < 16; ++ahead) {
            const unsigned advance = ahead * next.presence;
            const uint16_t future = uint16_t(next.target + advance);
            const unsigned slot = (future / (next.step + 1u)) % next.entries;
            if (next.channelMask & (uint32_t(1) << slot)) {
                series.add({series.locks, None, rx, next.aw, next.sequence, future,
                            edge + advance * next.period * 1024u});
                break;
            }
        }
    }
};
}
