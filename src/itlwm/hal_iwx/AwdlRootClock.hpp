// SPDX-License-Identifier: GPL-2.0
// Map the boot-local GP2 timeline to the family's 16-slot root schedule.
// Holds the modes of the AWDL path (idle, follower, root, relocking), the check of the
// system's plan header, the slots of that plan that are served on channel 44,
// LocalTimeline, which turns a GP2 time into the window and AW counter of our own
// schedule, and RoleSelection, which decides the wanted mode and names the cause.
// Included by AwdlPsfPrefix.hpp, AwdlRelock.hpp and AwdlRootPsf.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlPsf.hpp"
#include "AwdlParts.hpp"

namespace awdl_tx {
enum class Mode : uint32_t { Idle, Follower, Root, Relocking = 4 }; // 3 denotes a reactive ledger row.

// Apply the same observed SET 129 byte to root scheduling and construction.
inline bool rootPlanHeader(const awdl_prediction::NativePlan &plan) {
    return plan.observed && !plan.paddingOmitted && awdl_prediction::u32(plan.bytes)==1 &&
        !plan.bytes[4] && plan.count()==16 && plan.bytes[6]==observedPlanByte6 && plan.bytes[7]==3 &&
        !plan.bytes[8] && plan.bytes[9]==255;
}

// The entry our own frames write for a slot on 44, channel first and operating class
// second. Off the NAN link it is the system's 0x802c.
constexpr uint16_t own44 = uint16_t((AWDL_PART_NAN_AWDL ? KGP_BE200_NAN_CLASS44 : 128) << 8 | 44);
// The entry as it is written now. While the NAN link stands at 80 MHz it is the system's;
// the driver sets it where the link comes up and goes.
inline uint16_t &own44Now() { static uint16_t word = own44; return word; }
// The entry for the link's channel as it is chosen now (awdl_link), narrow or at 80 MHz.
inline uint16_t ownWord(bool wide) {
    return AWDL_PART_NAN_AWDL ? awdl_link::word(awdl_link::channel(),wide) : uint16_t(128 << 8 | awdl_link::channel());
}

inline uint16_t servedSlots(const awdl_prediction::NativePlan &plan) {
    // On the NAN link every slot is on 44. The link's own map names all of them and the
    // firmware shares the radio with the station by itself, so the slots the system's plan
    // gives to other channels are served on 44 as well.
    if (AWDL_PART_NAN_ALL_SLOTS) return rootPlanHeader(plan) ? 0xffff : 0;
    uint16_t mask = 0;
    if (rootPlanHeader(plan))
        for (unsigned i=0; i<16; ++i)
            if (awdl_prediction::u32(plan.bytes+plan.header+i*plan.stride)==awdl_link::channel()) mask |= 1u<<i;
    return mask;
}

struct LocalTimeline {
    static constexpr unsigned awUs = 16*tu, eawUs = 4*awUs;
    uint64_t gp2 = 0;
    uint16_t aw = 0;
    bool valid = false;

    void start(uint64_t sample, uint16_t seed) {
        if (valid) return;
        gp2 = sample;
        aw = seed;
        valid = true;
    }

    bool window(uint64_t stamp, uint16_t afTu, CommonWindow &w) const {
        if (!valid || stamp < gp2) return false;
        const uint64_t elapsed = stamp-gp2;
        const uint16_t counter = uint16_t(aw+elapsed/awUs);
        const unsigned phase = (counter%4)*awUs+elapsed%awUs;
        if (stamp < phase) return false;
        w = {stamp-phase,uint16_t(counter-counter%4),16,16,afTu,4};
        return true;
    }

    // First complete eligible EAW at or after earliest, including AW counter wrap.
    bool next(uint64_t earliest, const awdl_prediction::NativePlan &plan, uint16_t afTu, CommonWindow &w) const {
        const auto mask = servedSlots(plan);
        if (!mask || !window(earliest,afTu,w)) return false;
        for (unsigned i=0; i<=16; ++i) {
            if (w.opening >= earliest && (mask & (1u<<plan.slot(w.firstAw)))) return true;
            if (UINT64_MAX-w.opening < eawUs) return false;
            w.opening += eawUs;
            w.firstAw = uint16_t(w.firstAw+4);
        }
        return false;
    }
};

// Count idle decisions at the mode owner, once per evaluation.
struct RootBlocks {
    uint32_t metric = 0, announced = 0, other = 0;
};

// Preserve the predicate that determined the selected mode.
enum class ModeCause : uint8_t {
    Paused, Switching, Confirmed, SelfElection, ElectionMissing, ReportAnnounced,
    ForeignMetric, Withdrawal, ReportTrip, LostFollowing, AwReset, RootChanged, SelfHandover, RelockWindow, RelockExpired, FlapLimit
};
struct RoleSelection {
    unsigned consecutive = 0;
    void accept151(bool selfRoot) {
        if (!selfRoot) consecutive = 0;
        else if (consecutive < 2) ++consecutive;
    }
    Mode wanted(bool confirmed, bool currentElection, bool announced, bool metricBlocks,
                RootBlocks *blocks = nullptr, ModeCause *cause = nullptr) const {
        auto select = [&](Mode mode, ModeCause why) {
            if (cause) *cause = why;
            return mode;
        };
        if (confirmed) return select(Mode::Follower,ModeCause::Confirmed);
        if (!currentElection || consecutive != 2) {
            if (blocks) awdl_prediction::increment(blocks->other);
            return select(Mode::Idle,ModeCause::ElectionMissing);
        } else if (announced) {
            if (blocks) awdl_prediction::increment(blocks->announced);
            return select(Mode::Idle,ModeCause::ReportAnnounced);
        } else if (metricBlocks) {
            if (blocks) awdl_prediction::increment(blocks->metric);
            return select(Mode::Idle,ModeCause::ForeignMetric);
        } else {
            return select(Mode::Root,ModeCause::SelfElection);
        }
    }
};
}
