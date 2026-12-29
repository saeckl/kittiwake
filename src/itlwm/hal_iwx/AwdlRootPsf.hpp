// SPDX-License-Identifier: GPL-2.0
// Build the sync frame we send as root, that is when the family has elected us master,
// from the family's template on our own timeline.
// Holds the fixed format fields of a native root frame, RootChannels, the refusal reasons
// and their counts, rootElection(), which checks that the family's election record names
// us as master and as parent, and buildRoot(), which checks every input, fills the sync
// fields and the channel sequence and writes the frame through the prefix builder.
// Included by AwdlMif.hpp and AwdlPeerInput.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlChannelSwitch.hpp"
#include "AwdlPsfPrefix.hpp"
#include "AwdlRootClock.hpp"

namespace awdl_tx {
struct FixedRootFields {
    uint8_t guard;
    uint16_t flags;
    uint8_t limits[4], reserved;
    uint16_t alignment;
};

// 9,869 native root frames on one day plus 1,430 frames on the next
// had identical format fields across both roles.
constexpr FixedRootFields nativeRootFormat{0,0x1800,{3,3,3,3},0,0};

struct RootChannels {
    uint8_t transmit, master;
    bool freshConcurrent44;
    // Slots beyond the family's plan in which the radio is on 44 as well. The channel
    // sequence states where a peer can reach us, and the radio stays on 44 for the whole
    // coverage session, whatever the family's plan names for a slot.
    uint16_t radioOn44 = 0;
    // Slots of the plan in which the radio is on the station's channel instead.
    uint16_t absent = 0;
};

enum class RootRefusal {
    Ok, Revision, Template, Master, Parent, Distance, Metric, Counter,
    SyncMissing, PresenceMissing, SyncVersion, Common, Period, Extension, Af,
    PresenceVersion, Presence, FixedMissing, Channel, MasterChannel, Guard, Flags,
    Limits, Reserved, Alignment, PlanMissing, PlanHeader, Clock, Slot, Frame, Count
};

// Count self-elected 151 counter shapes and refuse only a missing self counter.
enum class RootCounter { Equal, Filled, Replaced, ZeroSelf, Count };

struct RootCounts {
    uint32_t bins[unsigned(RootRefusal::Count)]{}, zeroedSlots = 0;
    uint32_t counter[unsigned(RootCounter::Count)]{};
    // One distinct refusal at most per recorded root window (600/arm).
    struct AfBin { uint32_t value, count; } afRefused[600]{};
    unsigned afBins = 0;
    uint32_t lastAf = 0;
    bool acceptAf(uint32_t value) {
        lastAf = value;
        // Share the native AF set with follower mismatch admission.
        if (nativeAf(value)) return true;
        awdl_prediction::increment(bins[unsigned(RootRefusal::Af)]);
        unsigned i = 0;
        while (i < afBins && afRefused[i].value != value) ++i;
        if (i == sizeof(afRefused)/sizeof(afRefused[0])) return false;
        if (i == afBins) afRefused[afBins++].value = value;
        awdl_prediction::increment(afRefused[i].count);
        return false;
    }
};

inline RootRefusal rootElection(const uint8_t *e, const Identity &local, RootCounts &counts) {
    using awdl_prediction::u32;
    if (!e) return RootRefusal::Template;
    if (!individual(local) || memcmp(e,local.bytes,6)) return RootRefusal::Master;
    if (memcmp(e+6,local.bytes,6)) return RootRefusal::Parent;
    if (u32(e+16)) return RootRefusal::Distance;
    if (!u32(e+20) || u32(e+20)!=u32(e+24)) return RootRefusal::Metric;
    const uint32_t top = u32(e+12), self = u32(e+36);
    RootCounter shape;
    if (!self) shape = RootCounter::ZeroSelf;
    else if (top == self) shape = RootCounter::Equal;
    else if (!top) shape = RootCounter::Filled;
    else shape = RootCounter::Replaced;
    awdl_prediction::increment(counts.counter[unsigned(shape)]);
    if (shape == RootCounter::ZeroSelf)
        return RootRefusal::Counter;
    return RootRefusal::Ok;
}

inline RootRefusal buildRoot(const FixedRootFields *fixed, RootChannels channels,
                             const LocalTimeline &clock,
                             const FamilySchedule &family, const Template151 &t,
                             Launch launch, Mpdu &out, RootCounts &counts) {
    using R = RootRefusal;
    out.size = 0;
    auto record = [&](R r) {
        awdl_prediction::increment(counts.bins[unsigned(r)]);
        return r;
    };
    if (!family.revision.matches(launch.revision) || !t.revision.matches(launch.revision))
        return record(R::Revision);
    if (!t.bytes || t.size > maxMpdu-184) return record(R::Template);
    // The family's template has a tree field of twelve octets while the family
    // follows another root, and of six when it is root itself. A root's frame leaves that
    // field out (copyTail), so both lengths are taken here, as the election of the master
    // indication takes them. With six only, the frame for the real-time peer is never
    // built while the Mac follows another root.
    awdl_prediction::Slice tree{};
    const auto *e = familyElection(t,&tree);
    const auto election = rootElection(e,launch.local,counts);
    if (election != R::Ok) return record(election);
    const auto *p = family.sync116, *presence = family.presence136;
    if (!p) return record(R::SyncMissing);
    if (!presence) return record(R::PresenceMissing);
    if (p[0]) return record(R::SyncVersion);
    if (p[1]!=16) return record(R::Common);
    if (p[2]!=16) return record(R::Period);
    if (p[3]!=16) return record(R::Extension);
    if (!counts.acceptAf(p[4])) return R::Af;
    if (presence[0]) return record(R::PresenceVersion);
    if (presence[1]!=4) return record(R::Presence);
    if (!fixed) return record(R::FixedMissing);
    if (channels.transmit!=awdl_link::channel() || !channels.freshConcurrent44) return record(R::Channel);
    if (channels.master!=awdl_link::channel()) return record(R::MasterChannel);
    if (fixed->guard) return record(R::Guard);
    if (fixed->flags!=0x1800) return record(R::Flags);
    for (auto limit : fixed->limits) if (limit!=3) return record(R::Limits);
    if (fixed->reserved) return record(R::Reserved);
    if (fixed->alignment) return record(R::Alignment);
    const auto *plan = family.plan;
    if (!plan || !plan->observed) return record(R::PlanMissing);
    if (!rootPlanHeader(*plan)) return record(R::PlanHeader);
    const auto mask = servedSlots(*plan);
    if (!clock.window(launch.dispatch,p[4],launch.window)) return record(R::Clock);
    uint8_t sequence[41]{15,3,0,3,255,255}, legacy[40]{15,1,0,3,255,255};
    unsigned zeroed = 0;
    const uint16_t advertised = (mask | channels.radioOn44) & ~channels.absent;
    for (unsigned i=0; i<16; ++i) {
        if (advertised & (1u<<i)) {
            put16(sequence+6+2*i,own44Now());
            put16(legacy+6+2*i,0x2e1d);
        } else ++zeroed;
    }
    // Our own frame still leaves only in a slot the family's plan holds on 44.
    // A slot-timed frame uses the same sync fields after the common AW.
    const auto ownSlot = plan->slot(launch.window.firstAw);
    if (ownSlot >= 16 || !(mask & (1u<<ownSlot)) ||
        (!launch.slotTiming && launch.dispatch-launch.window.opening >= 16*tu)) return record(R::Slot);
    uint8_t sync[33]{};
    sync[0] = channels.transmit;
    sync[3] = channels.master;
    sync[4] = fixed->guard;
    put16(sync+5,p[2]);
    put16(sync+7,p[4]);
    put16(sync+9,fixed->flags);
    put16(sync+11,p[3]);
    put16(sync+13,p[1]);
    memcpy(sync+17,fixed->limits,4);
    memcpy(sync+21,launch.local.bytes,6);
    sync[27] = presence[1];
    sync[28] = fixed->reserved;
    put16(sync+31,fixed->alignment);
    launch.root = launch.local;
    launch.anchor = launch.window.opening;
    if (detail::writePrefix<includeHt>(sync,legacy,sequence,e,t,family.streams,
                                                   launch,out,nullptr)!=Prefix::Ok) return record(R::Frame);
    for (unsigned i=0; i<zeroed; ++i) awdl_prediction::increment(counts.zeroedSlots);
    return record(R::Ok);
}
}
