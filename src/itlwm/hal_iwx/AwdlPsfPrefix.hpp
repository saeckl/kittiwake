// SPDX-License-Identifier: GPL-2.0
// Build the prefix of a sync frame (PSF): the sync, election and channel sequence TLVs
// that stand in front of the fields of the family's template.
// A follower builds it with buildFromLock() from a coherent observation of the direct root
// and the family's accepted SETs; root-only content of the observation is replaced in our
// copy and counted, never sent. A root builds it in AwdlRootPsf.hpp through writePrefix().
// Also holds the service offer check, the HT and tree placeholders, the refusal details
// with their counts, the template tags the driver knows (a field with an unknown tag is
// left out of the frame), and a dry run of a template that needs no arm.
// Included by AwdlRootPsf.hpp and ItlIwx.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlParts.hpp"
#include "AwdlRootClock.hpp"

namespace awdl_tx {
// The family packs one service byte per set group in its 32-bit mask.
// Recognize a withdrawal independently of the layout after the service TLV.
constexpr unsigned serviceHeader = 9, maxServiceLength = serviceHeader+32;
enum class ServiceOffer { Invalid, Withdrawn, Offered };
inline ServiceOffer serviceOffer(const uint8_t *tlvs, size_t size) {
    if (!tlvs || size < 3+serviceHeader || tlvs[0] != 6) return ServiceOffer::Invalid;
    const unsigned length = awdl_prediction::u16(tlvs+1);
    if (length > size-3 || length != serviceHeader+__builtin_popcount(awdl_prediction::u32(tlvs+8)))
        return ServiceOffer::Invalid;
    for (unsigned i=serviceHeader; i<length; ++i)
        if (tlvs[3+i]) return ServiceOffer::Offered;
    return ServiceOffer::Withdrawn;
}
// Private snapshot of the two slices of the *accepted* root observation.
// The adapter must invalidate these on lock loss, replacement or a clock reset.
struct RootProfile {
    Revision revision;
    uint64_t rx;
    uint32_t lock;
    uint16_t sequence;
    awdl_prediction::Slice sync, channels;
};
// TLV 7 (HT) is part of the frame. Sending it requires agreement between NVM chains,
// usable firmware chains and local HT rates. The sync frame and the master indication
// both use the local two-stream HT placeholder.
constexpr bool includeHt = true;
// Size the reservation and publication gate for the same on-air layout.
// The longest base frame is 317 bytes, with a service offer of 15 bytes. The family's offer
// grows by one byte for each service group it sets, in either role, and the sync frame grows
// with it. Follower TLV 20 adds a header and two entries.
constexpr unsigned maxPsfBytes(Mode mode) {
    constexpr unsigned base = 317 + (includeHt ? 12 : 0)
        + (maxServiceLength-15)
        ;
    if (mode == Mode::Follower) return base + 3 + 12;
    return mode == Mode::Root ? base : 0;
}
// Longest frame the publication gate hands to the device for a reservation of this kind.
// A sync frame was charged for maxPsfBytes of its role; data and the master indication
// are charged by their own length.
constexpr unsigned maxPublishedBytes(bool data, bool response, bool mif, Mode mode) {
    return data || mif ? maxMpdu : response ? 33 : maxPsfBytes(mode);
}
struct RxStreams {
    unsigned nvm, usable;
    const uint8_t *mcs; // local HT supported MCS, first four stream octets
};
// The family builds its TLV 7 from the HT element the driver replied with: two zero octets,
// then that element from its capability word on, as far as its last octet that is not zero.
// Five octets end at the A-MPDU parameters; each further one is an octet of the element's
// MCS set and of what follows it. The element ends 26 octets after its header, and the copy
// can run two octets past it.
constexpr unsigned minHtValue = 5, maxHtValue = 30, htWireValue = 9;
// What the octets after the fifth hold, against the local MCS set.
enum class HtTail : unsigned { None, Zero, Local, Other, Count };
inline HtTail htTail(awdl_prediction::Slice value, const uint8_t *localMcs) {
    if (!value.p || value.n <= minHtValue) return HtTail::None;
    bool zero = true, local = localMcs != nullptr;
    for (unsigned i = minHtValue; i < value.n; ++i) {
        const uint8_t octet = value.p[i];
        if (octet) zero = false;
        if (local && octet != (i-minHtValue < 4 ? localMcs[i-minHtValue] : 0)) local = false;
    }
    return zero ? HtTail::Zero : local ? HtTail::Local : HtTail::Other;
}
// The wire form is the native one for two streams. The capability word and the A-MPDU
// parameters are the family's. The MCS octets are always the local ones: whatever the
// family's value holds after its fifth octet is never sent.
inline unsigned htPlaceholder(awdl_prediction::Slice value, RxStreams streams, uint8_t *out) {
    if (!value.p || value.n < minHtValue || value.p[0] || value.p[1] ||
        streams.nvm != 2 || streams.usable != 2 || !streams.mcs ||
        streams.mcs[0] != 255 || streams.mcs[1] != 255 || streams.mcs[2] || streams.mcs[3])
        return 0;
    memcpy(out,value.p,5);
    memset(out+5,255,streams.usable);
    memset(out+5+streams.usable,0,2);
    return 7+streams.usable;
}
// Normalize both native follower tree shapes and retain only refusal counts.
enum class TreeRefusal { Len6Other, Len12Other, Len12Tail, OtherLength, Count };
struct TreeRefusals {
    uint32_t bins[unsigned(TreeRefusal::Count)]{};
    bool reject(TreeRefusal why) {
        awdl_prediction::increment(bins[unsigned(why)]);
        return false;
    }
};
inline bool treePlaceholder(awdl_prediction::Slice value, const Identity &local, uint8_t (&out)[12],
                            TreeRefusals &refusals) {
    if (value.n != 6 && value.n != 12) return refusals.reject(TreeRefusal::OtherLength);
    if (!value.p || !individual(local) || memcmp(local.bytes,value.p,6))
        return refusals.reject(value.n == 6 ? TreeRefusal::Len6Other : TreeRefusal::Len12Other);
    const Identity zero{};
    if (value.n == 12 && memcmp(value.p+6,zero.bytes,6))
        return refusals.reject(TreeRefusal::Len12Tail);
    memcpy(out,local.bytes,6);
    memset(out+6,0,6);
    return true;
}
struct FamilySchedule {
    // Snapshot all three accepted SETs under the same owner as the template.
    // A change to any input advances the composite replacement revision.
    Revision revision;
    const awdl_prediction::NativePlan *plan;
    const uint32_t *sync116, *presence136; // five and two native words
    RxStreams streams{};
};
enum class Prefix { Ok, Layout, Alignment, Stale, Root, Timing, Plan, Slot, Supplement, Election, Frame, Count };
// One saturated detail bin for each rejected predicate, in wire order.
// Every refusal has its own detail; LayoutSize onwards are appended to keep the layout.
enum class Detail {
    StaleRootRevision, StaleFamilyRevision, StaleTemplateRevision, StaleAnchors,
    StaleNoLock, StaleLock, StaleRxClock, StaleSequence,
    StaleBeforeRx, StaleSilence, RootChannelsUnknown, RootLaunchIdentity,
    RootSyncIdentity, RootTxChannel, RootMasterChannel, RootAw,
    RootGuard, TimingNo116, TimingNo136, TimingPresenceMode,
    TimingSyncMode, TimingCommonField, TimingPeriodField, TimingExtensionField,
    TimingAfField, TimingPresenceField, TimingPresenceCount, TimingAnchorPresence,
    TimingAnchorPeriod, TimingAnchorAf, TimingAnchorCommon, TimingZeroExtension,
    TimingZeroPeriod, TimingZeroAf, TimingGuardTooLong, TimingCommonTooLong,
    TimingSpanTooLong, TimingExtensionLimit17, TimingExtensionLimit18, TimingExtensionLimit19,
    TimingExtensionLimit20, PlanMissing, PlanUnobserved, PlanPadding,
    PlanCount, PlanVersion, PlanReserved4, PlanReserved6,
    PlanReserved8, PlanStep, PlanMarker, PlanAnchorStep,
    PlanAnchorEntries, PlanSequenceCount, PlanEncoding, PlanDuplicate,
    PlanSequenceStep, PlanFill, PlanSlotChannel, PlanSlotEncoding,
    PlanTrailingBytes, PlanLegacySequence, PlanChannelMask, RootNextAw,
    RootZeroCountdown, RootCountdownSpan, RootClockOverflow, RootBoundary,
    LayoutSize, PlanEmptyIntersection, PlanTargetOutside, SlotTiming,
    SupplementTemplate, SupplementElection, SupplementTree, SupplementHt,
    ElectionMismatch, FrameFinish,
    Count
};
// Root content we do not refuse on. Our own copy is sanitised and the
// observation is only counted. None of these values reaches our frame.
enum class Sanitised {
    Alignment,       // sync bytes 31-32, AP beacon alignment delta; ours is 0
    ExtensionLimit,  // sync bytes 17-20 above the EAW maximum; ours is clamped
    TxChannel,       // sync byte 0 other than 44; we transmit on 44
    LegacyHeader,    // embedded legacy sequence header; ours is a constant
    LegacyEntry,     // embedded legacy entries; ours are constants for served slots
    SequenceEntry,   // TLV 18 entry encodings outside our served slots
    TrailingBytes,   // TLV 18 trailing bytes; ours are zero
    Count
};
// These sub-bins are separate from the prefix detail layout.
enum class LegacyRefusal { Header, Padding, Entry0Or6, Entry44, Entry149, Stray44, Count };
enum class SlotRefusal { EmptyIntersection, TargetOutside, Count };
inline bool nativeAf(uint32_t af) { return af == 110 || af == 220 || af == 440; }

// The slots a channel sequence names on 44, and a sequence that names 44 in the given
// slots and no channel in the others.
inline uint16_t slotsOn44(const uint8_t *entries) {
    uint16_t mask = 0;
    for (unsigned i=0; i<16; ++i) if (awdl_prediction::u16(entries+2*i) == own44Now()) mask |= 1u<<i; // Our own frame's entry.
    return mask;
}
inline void nameSlots(uint8_t *entries, uint16_t mask) {
    for (unsigned i=0; i<16; ++i) put16(entries+2*i,mask & (1u<<i) ? own44Now() : 0);
}

struct PrefixCounts {
    // Compare the private TLV 18 with the accepted local SET 129.
    static constexpr unsigned channelEntries = 40+76+24+3+6; // MPDU, TLVs 4/5, TLV 18 header and encoding.
    uint64_t planRewrites = 0, stalePlans = 0;
    uint8_t advertisedPlan[16]{};
    void projectPlan(uint8_t *entries, uint16_t mask) {
        bool changed = false;
        for (unsigned i=0; i<16; ++i) {
            const uint16_t channel = mask & (1u<<i) ? own44Now() : 0;
            if (awdl_prediction::u16(entries+2*i) == channel) continue;
            put16(entries+2*i,channel);
            changed = true;
        }
        if (changed) { ++stalePlans; ++planRewrites; }
    }
    uint32_t detail[unsigned(Detail::Count)]{};
    uint32_t byResult[unsigned(Prefix::Count)]{};
    // Observations of root content that our copy replaced.
    uint32_t sanitised[unsigned(Sanitised::Count)]{};
    // The refusing predicate of the most recent build, for TX-block attribution.
    Detail lastRefusal = Detail::Count;
    Prefix refuse(Prefix result, Detail reason) {
        awdl_prediction::increment(detail[unsigned(reason)]);
        lastRefusal = reason;
        return result;
    }
    void sanitise(Sanitised what) { awdl_prediction::increment(sanitised[unsigned(what)]); }
    // Count unserved slots on successful builds and each refused master value.
    uint32_t zeroedSlots = 0, refusedMasterChannel[256]{};
    uint32_t omitted7 = 0;
    TreeRefusals treeRefusals;
    // Last refusal operands and channel counts across refused slot checks.
    uint32_t planMask44 = 0, seqMask44 = 0, afFamily = 0, afRoot = 0, slotDisagree = 0;
    uint32_t planChannels[256]{}, seqChannels[256]{};
    uint32_t legacyRefusals[unsigned(LegacyRefusal::Count)]{}, legacyPadNonZero = 0, afFollowRoot = 0;
    uint32_t slotRefusals[unsigned(SlotRefusal::Count)]{}, slotPriorMask = 0, slotTarget = 0;
    // The root's embedded legacy sequence never reaches our frame. Count only.
    void observeLegacy(LegacyRefusal reason) {
        awdl_prediction::increment(legacyRefusals[unsigned(reason)]);
        sanitise(reason == LegacyRefusal::Header ? Sanitised::LegacyHeader : Sanitised::LegacyEntry);
    }
    void recordSlotRefusal(const awdl_prediction::NativePlan &plan, const uint8_t *seq, SlotRefusal reason,
                           uint32_t priorMask, unsigned targetSlot) {
        awdl_prediction::increment(slotRefusals[unsigned(reason)]);
        if (reason == SlotRefusal::TargetOutside) {
            slotPriorMask = priorMask;
            slotTarget = targetSlot;
        }
        planMask44 = servedSlots(plan);
        seqMask44 = 0;
        for (unsigned i=0; i<16; ++i) {
            const auto channel = seq[6+2*i];
            if (channel == awdl_link::channel()) seqMask44 |= 1u << i;
            awdl_prediction::increment(planChannels[plan.channel(plan.bytes,i)]);
            awdl_prediction::increment(seqChannels[channel]);
        }
        // One refusal counts under exactly one detail: the specific slot predicate.
        lastRefusal = reason == SlotRefusal::EmptyIntersection ?
            Detail::PlanEmptyIntersection : Detail::PlanTargetOutside;
        awdl_prediction::increment(detail[unsigned(lastRefusal)]);
    }
};

// Freeze the intersection of the decoded root schedule and accepted SET 129 at ADD.
inline uint16_t followerSlots(const awdl_prediction::Prediction &p) {
    const auto &last = p.last;
    if (!last.channelsKnown || last.entries != 16 || last.step != 3) return 0;
    return servedSlots(p.series.nativePlan) & last.channelMask;
}

// The tags of a family template the driver knows how to send or to refuse.
inline bool knownTemplateTag(unsigned tag) {
    switch (tag) {
    case 2: case 4: case 5: case 6: case 7: case 12: case 16: case 17: case 18: case 20:
    case 21: case 24: case 33: return true;
    default: return false;
    }
}
// A field the driver does not read and sends as the family set it, wherever it stands: the
// real-time group's (tag 31). The family writes it into its sync template and its
// indication set while such a group is active (its updateSyncFrameTemplate and
// buildMasterIndicationTemplate), and a peer of the group looks for it in every frame of
// ours: the family takes a peer out of the group after five seconds of frames without it
// (AwdlRealTimePeer.hpp).
constexpr unsigned realTimeGroupTag = 31;
inline bool passedTemplateTag(unsigned tag) { return tag == realTimeGroupTag; }
// A field of a family template that is left out of the frame: its tag is not known.
inline bool omittedTemplateTag(unsigned tag) {
    return AWDL_PART_TEMPLATE_OMITS_UNKNOWN && !knownTemplateTag(tag) && !passedTemplateTag(tag);
}

// Accept only the complete Tahoe census layout, including omitted fields.
inline const uint8_t *familyElection(const Template151 &t, awdl_prediction::Slice *followerTree = nullptr) {
    constexpr uint8_t tags[] = {6,24,12,7,17,21,20};
    constexpr uint8_t lengths[] = {9,40,47,5,14,2,6};
    const uint8_t *election = nullptr;
    unsigned next = 0;
    for (size_t i = 0; i < t.size;) {
        if (t.size-i < 3) return nullptr;
        const unsigned tag = t.bytes[i], len = awdl_prediction::u16(t.bytes+i+1);
        if (len > t.size-i-3) return nullptr;
        // A field with an unknown tag may stand anywhere; copyTail() leaves it out. A field
        // that is passed on may stand anywhere too; copyTail() copies it.
        if (omittedTemplateTag(tag) || passedTemplateTag(tag)) { i += 3+len; continue; }
        if (next == sizeof(tags) || tag != tags[next]) return nullptr;
        if (tag == 20 && followerTree) {
            // A confirmation source must have a supported native tree layout.
            if (len != 6 && len != 12) return nullptr;
            *followerTree = {t.bytes+i+3,len};
        } else if (tag == 6) {
            if (len < serviceHeader || len > maxServiceLength ||
                len != serviceHeader+__builtin_popcount(awdl_prediction::u32(t.bytes+i+8))) return nullptr;
        } else if (tag == 7) {
            // As long as the family's stored HT element can make it. The builder reads
            // the first five octets and checks the two before the capability word.
            if (len < minHtValue || len > maxHtValue) return nullptr;
        } else if (len != lengths[next]) return nullptr;
        if (tag == 24) election = t.bytes+i+3;
        ++next;
        i += 3+len;
    }
    return next == sizeof(tags) ? election : nullptr;
}

namespace detail {
// The fields of the family's template that follow the fixed prefix, as both roles send
// them. Without a destination only the length is found, by the same steps.
template<bool ht>
inline bool copyTail(const Template151 &t, RxStreams streams, const uint8_t *e, const uint8_t *followerTree,
                     uint8_t *dest, size_t &kept) {
    using awdl_prediction::u16;
    kept = 0;
    for (size_t i = 0; i < t.size;) {
        const size_t length = 3 + u16(t.bytes+i+1);
        const auto tag = t.bytes[i];
        auto *field = dest ? dest+kept : nullptr;
        if (omittedTemplateTag(tag)) { i += length; continue; }
        if (tag == 20 && followerTree) {
            if (field) {
                field[0] = 20;
                put16(field+1,12);
                memcpy(field+3,followerTree,12);
            }
            kept += 15;
        } else if (tag == 7 && ht) {
            uint8_t wire[htWireValue];
            const awdl_prediction::Slice value{t.bytes+i+3,uint16_t(length-3)};
            const unsigned n = htPlaceholder(value,streams,wire);
            if (!n) return false;
            if (field) {
                field[0] = tag;
                put16(field+1,n);
                memcpy(field+3,wire,n);
            }
            kept += 3+n;
        } else if (tag != 7 && tag != 20) {
            if (field) {
                memcpy(field,t.bytes+i,length);
                // Project the self counter into every outgoing self-root TLV 24.
                if (!followerTree && tag == 24)
                    memcpy(field+3+12,e+36,4);
            }
            kept += length;
        }
        i += length;
    }
    return true;
}

// Both roles preserve the same validated census tail and project TLV 5.
template<bool ht>
inline Prefix writePrefix(const uint8_t *s, const uint8_t *legacy, const uint8_t *seq,
                          const uint8_t *e, const Template151 &t, RxStreams streams,
                          Launch launch, Mpdu &out, const uint8_t *followerTree) {
    using awdl_prediction::u16;
    auto *sync = out.bytes+40;
    sync[0] = 4;
    put16(sync+1,73);
    memcpy(sync+3,s,33);
    memcpy(sync+36,legacy,40);
    auto *election = sync+76;
    election[0] = 5;
    put16(election+1,21);
    auto *v = election+3;
    memset(v,0,21);
    v[3] = e[16];
    memcpy(v+5,e,6);
    memcpy(v+11,e+20,8);
    auto *channels = election+24;
    channels[0] = 18;
    put16(channels+1,41);
    memcpy(channels+3,seq,41);
    size_t kept = 0;
    if (!copyTail<ht>(t,streams,e,followerTree,channels+44,kept)) return Prefix::Supplement;
    return finishFrame(144+kept,launch,out,!followerTree) == Build::Ok ? Prefix::Ok : Prefix::Frame;
}

template<bool ht>
inline Prefix encodePrefix(const awdl_prediction::Prediction &prediction, const RootProfile &root,
                            const FamilySchedule &family,
                            const Template151 &t, Launch launch, uint16_t grantMask, Mpdu &out, PrefixCounts &counts) {
    auto refuse = [&](Prefix result, Detail reason) { return counts.refuse(result,reason); };
    counts.lastRefusal = Detail::Count;
    using awdl_prediction::u16;
    using awdl_prediction::u32;
    out.size = 0;
    const auto &last = prediction.last;
    if (!root.revision.matches(launch.revision)) return refuse(Prefix::Stale, Detail::StaleRootRevision);
    if (!family.revision.matches(launch.revision)) return refuse(Prefix::Stale, Detail::StaleFamilyRevision);
    if (!t.revision.matches(launch.revision)) return refuse(Prefix::Stale, Detail::StaleTemplateRevision);
    if (prediction.anchors != 3) return refuse(Prefix::Stale, Detail::StaleAnchors);
    if (!root.lock) return refuse(Prefix::Stale, Detail::StaleNoLock);
    if (root.lock != prediction.series.locks) return refuse(Prefix::Stale, Detail::StaleLock);
    if (uint32_t(root.rx) != prediction.gp2) return refuse(Prefix::Stale, Detail::StaleRxClock);
    if (root.sequence != last.sequence) return refuse(Prefix::Stale, Detail::StaleSequence);
    if (launch.dispatch < root.rx) return refuse(Prefix::Stale, Detail::StaleBeforeRx);
    if (launch.dispatch-root.rx >= prediction.silenceTimeoutUs()) return refuse(Prefix::Stale, Detail::StaleSilence);
    const auto *s = root.sync.p, *seq = root.channels.p;
    if (!s || root.sync.n != 73 || !seq || root.channels.n != 41) return refuse(Prefix::Layout, Detail::LayoutSize);
    // Count observed padding even if a later predicate rejects the build.
    if (u16(s+71)) awdl_prediction::increment(counts.legacyPadNonZero);
    // Our sync copy. Root-only content is replaced here, never refused on.
    uint8_t ownSync[33];
    memcpy(ownSync,s,sizeof(ownSync));
    // The 151 template has no sync TLV, so the family supplies no alignment delta: send 0.
    if (u16(s+31)) { counts.sanitise(Sanitised::Alignment); put16(ownSync+31,0); }
    if (!last.channelsKnown) return refuse(Prefix::Root, Detail::RootChannelsUnknown);
    if (memcmp(launch.root.bytes,last.root,6)) return refuse(Prefix::Root, Detail::RootLaunchIdentity);
    // We transmit on 44, whatever the root writes into its own TX channel byte.
    if (s[0] != awdl_link::channel()) { counts.sanitise(Sanitised::TxChannel); ownSync[0] = uint8_t(awdl_link::channel()); }
    if (s[3] != 0 && s[3] != 6 && s[3] != 44 && s[3] != 149) {
        awdl_prediction::increment(counts.refusedMasterChannel[s[3]]);
        return refuse(Prefix::Root, Detail::RootMasterChannel);
    }
    if (u16(s+29) != last.aw) return refuse(Prefix::Root, Detail::RootAw);
    if ((s[4] < 2 ? 2 : s[4]) != last.guard) return refuse(Prefix::Root, Detail::RootGuard);
    const auto *params = family.sync116, *presence = family.presence136;
    if (!params) return refuse(Prefix::Timing, Detail::TimingNo116);
    if (!presence) return refuse(Prefix::Timing, Detail::TimingNo136);
    if (presence[0]) return refuse(Prefix::Timing, Detail::TimingPresenceMode);
    if (params[0]) return refuse(Prefix::Timing, Detail::TimingSyncMode);
    if (params[1] != u16(s+13)) return refuse(Prefix::Timing, Detail::TimingCommonField);
    if (params[2] != u16(s+5)) return refuse(Prefix::Timing, Detail::TimingPeriodField);
    if (params[3] != u16(s+11)) return refuse(Prefix::Timing, Detail::TimingExtensionField);
    const auto rootAf = u16(s+7);
    const bool followRootAf = params[4] != rootAf;
    if (followRootAf) {
        counts.afFamily = params[4];
        counts.afRoot = rootAf;
        if (!nativeAf(params[4]) || !nativeAf(rootAf))
            return refuse(Prefix::Timing, Detail::TimingAfField);
    }
    if (presence[1] != u16(s+27)) return refuse(Prefix::Timing, Detail::TimingPresenceField);
    if (presence[1] != 4) return refuse(Prefix::Timing, Detail::TimingPresenceCount);
    if (last.presence != presence[1]) return refuse(Prefix::Timing, Detail::TimingAnchorPresence);
    if (last.period != params[2]) return refuse(Prefix::Timing, Detail::TimingAnchorPeriod);
    if (last.af != rootAf) return refuse(Prefix::Timing, Detail::TimingAnchorAf);
    if (last.common != params[1]) return refuse(Prefix::Timing, Detail::TimingAnchorCommon);
    if (!params[3]) return refuse(Prefix::Timing, Detail::TimingZeroExtension);
    if (!last.period) return refuse(Prefix::Timing, Detail::TimingZeroPeriod);
    if (!last.af) return refuse(Prefix::Timing, Detail::TimingZeroAf);
    if (last.common <= 2u*last.guard) return refuse(Prefix::Timing, Detail::TimingGuardTooLong);
    if (last.common > last.period) return refuse(Prefix::Timing, Detail::TimingCommonTooLong);
    if (last.period*last.presence > 1024) return refuse(Prefix::Timing, Detail::TimingSpanTooLong);
    // Each advertised extension limit must fit the EAW at the family's
    // accepted extension length. Preserve the individual root limits.
    // Clamp our copy of a limit that would not fit, instead of refusing.
    const unsigned maximum = (last.period*last.presence-last.common)/params[3];
    for (unsigned i = 17; i <= 20; ++i) {
        if (s[i] <= maximum) continue;
        counts.sanitise(Sanitised::ExtensionLimit);
        ownSync[i] = uint8_t(maximum);
    }
    const auto *plan = family.plan;
    if (!plan) return refuse(Prefix::Plan, Detail::PlanMissing);
    if (!plan->observed) return refuse(Prefix::Plan, Detail::PlanUnobserved);
    if (plan->paddingOmitted) return refuse(Prefix::Plan, Detail::PlanPadding);
    if (plan->count() != 16) return refuse(Prefix::Plan, Detail::PlanCount);
    if (u32(plan->bytes) != 1) return refuse(Prefix::Plan, Detail::PlanVersion);
    if (plan->bytes[4]) return refuse(Prefix::Plan, Detail::PlanReserved4);
    // Require the observed family byte in the follower prefix.
    if (plan->bytes[6] != observedPlanByte6) return refuse(Prefix::Plan, Detail::PlanReserved6);
    if (plan->bytes[8]) return refuse(Prefix::Plan, Detail::PlanReserved8);
    if (plan->bytes[7] != 3) return refuse(Prefix::Plan, Detail::PlanStep);
    if (plan->bytes[9] != 255) return refuse(Prefix::Plan, Detail::PlanMarker);
    if (last.step != 3) return refuse(Prefix::Plan, Detail::PlanAnchorStep);
    if (last.entries != 16) return refuse(Prefix::Plan, Detail::PlanAnchorEntries);
    if (seq[0] != 15) return refuse(Prefix::Plan, Detail::PlanSequenceCount);
    if (seq[1] != 3) return refuse(Prefix::Plan, Detail::PlanEncoding);
    if (seq[2]) return refuse(Prefix::Plan, Detail::PlanDuplicate);
    if (seq[3] != 3) return refuse(Prefix::Plan, Detail::PlanSequenceStep);
    if (u16(seq+4) != 65535) return refuse(Prefix::Plan, Detail::PlanFill);
    // Project both encodings onto the supported 44 slots.
    uint8_t sequence[41] = {15,3,0,3,255,255}, legacy[40] = {15,1,0,3,255,255};
    // The output's two padding bytes stay zero for every root padding value.
    if (memcmp(legacy,s+33,6)) counts.observeLegacy(LegacyRefusal::Header);
    const uint16_t planMask = servedSlots(*plan);
    uint16_t seqMask = 0;
    for (unsigned i = 0; i < 16; ++i)
        if (seq[6+2*i] == awdl_link::channel()) seqMask |= 1u << i;
    const uint16_t served = planMask & seqMask;
    // Verify the dispatch mask against wire evidence independently of TLV 18.
    const uint16_t dispatchMask = launch.measuredPresence ? seqMask : served;
    if (!dispatchMask) {
        counts.recordSlotRefusal(*plan,seq,SlotRefusal::EmptyIntersection,0,0);
        return Prefix::Plan;
    }
    // Only our served 44 slots reach the frame, and we write their encodings
    // ourselves. Unusual root encodings elsewhere are observed, not refused.
    // The names say 44, the link's first channel; the values are those of the link's channel.
    const unsigned link = awdl_link::channel(), otherSocial = link == 149 ? 44 : 149;
    const uint16_t wire44 = awdl_link::word(link,true), legacy44 = awdl_link::legacyWord(link);
    for (unsigned i = 0; i < 16; ++i) {
        const auto *entry = seq+6+2*i;
        const auto wire = u16(entry), old = u16(s+39+2*i);
        if (entry[0] != link && old == legacy44) counts.observeLegacy(LegacyRefusal::Stray44);
        else if (entry[0] == link && old != legacy44) counts.observeLegacy(LegacyRefusal::Entry44);
        else if (entry[0] == otherSocial && old != awdl_link::legacyWord(otherSocial)) counts.observeLegacy(LegacyRefusal::Entry149);
        else if ((entry[0] == 0 || entry[0] == 6) && old != (entry[0] ? 0x062b : 0))
            counts.observeLegacy(LegacyRefusal::Entry0Or6);
        const bool usualWire = entry[0] == link ? wire == wire44 : entry[0] == otherSocial ? wire == awdl_link::word(otherSocial,true) :
            entry[0] == 6 ? wire == 0x5106 : entry[0] == 0 ? wire == 0 : true;
        if (!usualWire) counts.sanitise(Sanitised::SequenceEntry);
        if (served & (1u << i)) {
            put16(sequence+6+2*i,own44Now()); // The root's entry is still checked against wire44.
            put16(legacy+6+2*i,legacy44);
        }
    }
    for (size_t i = 38; i < root.channels.n; ++i)
        if (seq[i]) { counts.sanitise(Sanitised::TrailingBytes); break; }
    const uint64_t span = uint64_t(last.period)*last.presence*tu;
    if (last.target != uint16_t(last.aw-last.aw%last.presence+last.presence)) return refuse(Prefix::Root, Detail::RootNextAw);
    if (!last.until) return refuse(Prefix::Root, Detail::RootZeroCountdown);
    if (last.until > span) return refuse(Prefix::Root, Detail::RootCountdownSpan);
    if (root.rx > UINT64_MAX-last.until) return refuse(Prefix::Root, Detail::RootClockOverflow);
    if (uint32_t(root.rx+last.until) != prediction.boundary) return refuse(Prefix::Root, Detail::RootBoundary);
    const uint64_t elapsed = launch.dispatch-root.rx;
    const uint64_t phase = elapsed+span-last.until;
    const uint16_t first = uint16_t(last.target-last.presence + (phase/span)*last.presence);
    const unsigned targetSlot = plan->slot(first);
    if (!(dispatchMask & (1u << targetSlot))) {
        counts.recordSlotRefusal(*plan,seq,SlotRefusal::TargetOutside,grantMask,targetSlot);
        return Prefix::Plan;
    }
    if ((last.channelMask & planMask) != served || grantMask != dispatchMask ||
        (launch.measuredPresence && last.channelMask != seqMask))
        return refuse(Prefix::Plan, Detail::PlanChannelMask);
    if (launch.dispatch < phase%span || (!launch.slotTiming && phase%span >= last.common*tu))
        return refuse(Prefix::Slot, Detail::SlotTiming);
    launch.anchor = root.rx;
    launch.window = {launch.dispatch-phase%span, first, last.period, last.common, last.af, last.presence};
    constexpr size_t prefixSize = 76 + 24 + 44;
    if (!t.bytes || !t.size || t.size > maxMpdu-40-prefixSize)
        return refuse(Prefix::Supplement, Detail::SupplementTemplate);
    awdl_prediction::Slice tree{};
    const auto *e = familyElection(t,&tree);
    if (!e) return refuse(Prefix::Supplement, Detail::SupplementElection);
    if (memcmp(e,last.root,6) || memcmp(e+6,last.sender,6) || !u32(e+16) || u32(e+20) != last.metric)
        return refuse(Prefix::Election, Detail::ElectionMismatch);
    // SET 116 owns our advertised AF cadence; AW phase follows the peer.
    put16(ownSync+7,uint16_t(params[4]));
    launch.window.afTu = uint16_t(params[4]);
    memcpy(ownSync+21,last.sender,6);
    uint8_t wireTree[12];
    if (!treePlaceholder(tree,launch.local,wireTree,counts.treeRefusals))
        return refuse(Prefix::Supplement, Detail::SupplementTree);
    auto result = writePrefix<ht>(ownSync,legacy,sequence,e,t,family.streams,launch,out,wireTree);
    if (result == Prefix::Supplement) return refuse(result, Detail::SupplementHt);
    if (result == Prefix::Frame) return refuse(result, Detail::FrameFinish);
    if (result == Prefix::Ok) {
        // Project the family's served slots throughout a transfer.
        counts.projectPlan(out.bytes+PrefixCounts::channelEntries,planMask);
        for (unsigned i=0; i<16; ++i) {
            if (!(served & (1u << i))) awdl_prediction::increment(counts.zeroedSlots);
            if ((planMask ^ seqMask) & (1u << i)) awdl_prediction::increment(counts.slotDisagree);
        }
    }
    return result;
}
} // namespace detail

// What the sync frame builder makes of a template by the checks that depend on the template
// alone: its layout, its TLV 7 and the length of the frame in either role. Nothing is sent
// or reserved for it, so it can be asked before anything is armed.
enum class TemplateCheck : unsigned { Ok, Absent, Layout, Ht, Size, Count };
struct TemplateDryRun {
    uint32_t results[unsigned(TemplateCheck::Count)]{}, tails[unsigned(HtTail::Count)]{};
    // No template has been asked about yet: the last result names none.
    uint32_t lastResult = unsigned(TemplateCheck::Count), lastHtLength = 0, lastRootBytes = 0, lastFollowerBytes = 0;
    // The forms of the templates refused for their layout: the tags and value lengths in
    // the order written, and the size of the template. No value octet is kept. A tag row
    // whose length runs past the template is the last one of its form.
    struct RefusedForm {
        uint32_t count;
        uint16_t size, entries;
        uint16_t tagLength[12][2];
    } refused[4]{};
    uint32_t refusedOverflow = 0;
    void noteRefused(const Template151 &t) {
        RefusedForm form{};
        form.size = uint16_t(t.size);
        for (size_t i = 0; t.size-i >= 3 && form.entries < 12;) {
            const unsigned length = awdl_prediction::u16(t.bytes+i+1);
            form.tagLength[form.entries][0] = t.bytes[i];
            form.tagLength[form.entries++][1] = uint16_t(length);
            if (length > t.size-i-3) break;
            i += 3+length;
        }
        for (auto &known : refused) {
            if (known.count && (known.size != form.size || known.entries != form.entries ||
                                memcmp(known.tagLength,form.tagLength,sizeof(form.tagLength)))) continue;
            form.count = known.count;
            known = form;
            awdl_prediction::increment(known.count);
            return;
        }
        awdl_prediction::increment(refusedOverflow);
    }
};
static_assert(sizeof(TemplateDryRun::RefusedForm) == 56, "published layout");
template<bool ht = includeHt>
inline TemplateCheck checkTemplate(const Template151 &t, RxStreams streams, unsigned *rootBytes = nullptr,
                                   unsigned *followerBytes = nullptr, awdl_prediction::Slice *htValue = nullptr) {
    if (!t.bytes || !t.size) return TemplateCheck::Absent;
    // Either tree the family writes: a follower sends its own, a root sends none.
    awdl_prediction::Slice tree{};
    if (!familyElection(t,&tree)) return TemplateCheck::Layout;
    if (htValue)
        for (size_t i = 0; i < t.size; i += 3+awdl_prediction::u16(t.bytes+i+1))
            if (t.bytes[i] == 7) *htValue = {t.bytes+i+3,awdl_prediction::u16(t.bytes+i+1)};
    const uint8_t ownTree[12]{};
    size_t root = 0, follower = 0;
    if (!detail::copyTail<ht>(t,streams,nullptr,nullptr,nullptr,root) ||
        !detail::copyTail<ht>(t,streams,nullptr,ownTree,nullptr,follower)) return TemplateCheck::Ht;
    if (rootBytes) *rootBytes = unsigned(40+144+root);
    if (followerBytes) *followerBytes = unsigned(40+144+follower);
    if (40+144+root > maxPsfBytes(Mode::Root) || 40+144+follower > maxPsfBytes(Mode::Follower))
        return TemplateCheck::Size;
    return TemplateCheck::Ok;
}
// Count one template. The streams are the two the builder accepts unless the caller knows the card's.
inline TemplateCheck dryRun(TemplateDryRun &run, const Template151 &t, RxStreams streams) {
    unsigned root = 0, follower = 0;
    awdl_prediction::Slice value{};
    const auto result = checkTemplate<true>(t,streams,&root,&follower,&value);
    awdl_prediction::increment(run.results[unsigned(result)]);
    if (result == TemplateCheck::Layout) run.noteRefused(t);
    if (value.p) awdl_prediction::increment(run.tails[unsigned(htTail(value,streams.mcs))]);
    run.lastResult = unsigned(result);
    run.lastHtLength = uint32_t(value.n);
    run.lastRootBytes = root;
    run.lastFollowerBytes = follower;
    return result;
}

// Count the precise refusal once per attempted build,
// even when validation fails before touching the MPDU.
template<bool ht = includeHt>
inline Prefix buildFromLock(const awdl_prediction::Prediction &prediction, const RootProfile &root,
                            const FamilySchedule &family, const Template151 &t, Launch launch,
                            uint16_t grantMask, Mpdu &out, PrefixCounts &counts) {
    const auto result = detail::encodePrefix<ht>(prediction,root,family,t,launch,grantMask,out,counts);
    awdl_prediction::increment(counts.byResult[unsigned(result)]);
    if (result == Prefix::Ok && !ht) awdl_prediction::increment(counts.omitted7);
    return result;
}
}
