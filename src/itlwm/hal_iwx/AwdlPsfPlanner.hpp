// SPDX-License-Identifier: GPL-2.0
// Decide when a sync frame may leave in a confirmed window on the extended GP2 clock.
// Holds Slot, one window as the caller states it; DispatchWindow, the tick of a dispatch
// with its slack and deadlines; RootBlock, the furthest step a root sync frame reached in
// a second in which none left; the statistics of late windows by cause; and Planner, which
// admits one dispatch per window and keeps the spacing between two frames.
// Included by AwdlMif.hpp and AwdlTxOwner.hpp.
#pragma once
#include "AwdlLink.hpp"
#include <stdint.h>
#include "AwdlParts.hpp"


namespace awdl_tx {
// Median native follower phase is about 9 ms from the base AW
// opening. Leave a further 2 TU plus one full PPDU for the flush exchange.
constexpr uint32_t earlyDispatchUs = 9000, flushMarginUs = 2048;
struct Slot {
    uint64_t opening, closing, confirmedOpening, grantEnd;
    uint32_t guardUs, maxLaunchDelayUs, airtimeUs;
    unsigned nativePrimary, rootPrimary;
    bool confirmed;
    bool trimGrant = false; // Bound this frame by the actual session expiry.
};
// Both the timer and the submitter spend the same tick-relative slack.
struct DispatchWindow {
    uint64_t tick, trimmedEnd;
    uint32_t maxLaunchDelayUs; // total timer slack + worst-case delay to air rise
    uint64_t dispatchEnd = UINT64_MAX, flushBy = 0;
    // The launch budget and early-slot cap are relative to the tick.
    uint32_t slack(uint32_t limit = 1024) const {
        const uint32_t tolerance = maxLaunchDelayUs < limit ? maxLaunchDelayUs : limit;
        if (tick > dispatchEnd) return 0;
        return dispatchEnd-tick < tolerance ? uint32_t(dispatchEnd-tick) : tolerance;
    }
    // Called after submit admits the GP2 sample used to stamp the frame.
    uint64_t publicationDeadline(uint64_t dispatch) const {
        const uint64_t launchEnd = tick + slack(maxLaunchDelayUs);
        // An expired launch budget must fail the final GP2 check.
        if (dispatch >= launchEnd) return launchEnd;
        return launchEnd - dispatch < 256 ? launchEnd : dispatch + 256;
    }
};
// The furthest step a root sync frame reached in a second in which none left, in the order
// of the path from window to doorbell. The latest step reached names the second.
// Window: no usable root window. Plan: the planner admitted no dispatch. Lead and Reserve:
// refused before the reservation. Builder: the frame was not built. Size to Late: the
// publication gate refused the built frame, by the predicate that refused it.
// Service: every pass of the second ended before a root window was tried, in the settle or
// drain of the queue, in report recovery, behind a pending fence or with data sent. It
// names a second only when no step of the frame's own path did, whatever its index.
enum class RootBlock : unsigned { Unnamed, Window, Plan, Lead, Reserve, Builder, Size, State, Device,
                                  Template, Election, Coverage, Role, Lease, Late, Service, Count };
inline bool furtherRootBlock(RootBlock step, RootBlock than) {
    const auto rank = [](RootBlock b) {
        return b == RootBlock::Unnamed ? 0u : b == RootBlock::Service ? 1u : unsigned(b)+1;
    };
    return rank(step) > rank(than);
}
enum class Plan { Skip, Wait, Dispatch };
// Attribute follower misses on the same GP2 samples used for admission.
enum class LateCause { Guard, ConfirmedOpening, FirstService, Timer, Submission, Publication, PublicationClock, Count };
struct LateDelta {
    uint64_t samples = 0;
    int64_t minimum = 0, maximum = 0, last = 0;
    void add(int64_t us) {
        if (!samples || us < minimum) minimum = us;
        if (!samples || us > maximum) maximum = us;
        last = us;
        ++samples;
    }
};
struct LateStats {
    uint64_t causes[unsigned(LateCause::Count)]{};
    LateDelta tickFromOpening, nowFromTick;
    void miss(LateCause cause, uint64_t opening, uint64_t tick, uint64_t now) {
        ++causes[unsigned(cause)];
        tickFromOpening.add(int64_t(tick-opening));
        if (cause != LateCause::PublicationClock)
            nowFromTick.add(now >= tick ? int64_t(now-tick) : -int64_t(tick-now));
    }
};
class Planner {
    uint64_t opening = 0, tick = 0;
    bool seen = false, consumed = false;
public:
    uint64_t late = 0;
    LateStats followerStats, rootStats;
    void miss(bool follower, LateCause cause, uint64_t now) {
        (follower ? followerStats : rootStats).miss(cause,opening,tick,now);
    }

    // Windows in which a follower whose previous sync frame was a second old was offered a
    // place later than the usual cap, and windows whose rest could not hold the frame. Each
    // window counts once. The rest must also hold the room the publication gate asks for.
    uint64_t overdue[2]{}, overdueOpening = 0;
    static constexpr uint64_t overdueUs = 1000000, lateRoomUs = 4608;
    // Two sync frames of this kind are never closer than this, whatever the period.
    static constexpr unsigned minSpacingTu = 110;
    // A window opening at `opening` cannot hold a frame: every place up to the usual cap is
    // closer to the previous frame than the smallest spacing. A place past the cap needs a
    // previous frame a second old, which this excludes as well.
    // With the period the planner spaces by, the same holds for every place up to the cap
    // while that period has not passed. A place within `reach` past the cap is refused as
    // long as the previous frame is not yet a second old there, so the period counts only
    // up to that bound.
    static bool spacingExcludes(uint64_t opening, uint64_t previousDispatch, unsigned periodTu = 0,
                                unsigned reachUs = 0) {
        const uint64_t latest = opening+earlyDispatchUs;
        uint64_t spacing = uint64_t(periodTu < minSpacingTu ? minSpacingTu : periodTu)*1024;
        const uint64_t overdueBound = overdueUs > reachUs ? overdueUs-reachUs : 0;
        if (spacing > overdueBound) spacing = overdueBound;
        return previousDispatch && latest >= previousDispatch && latest-previousDispatch < spacing;
    }
    Plan poll(const Slot &s, uint64_t now, uint64_t previousDispatch, unsigned periodTu,
              DispatchWindow &window, bool follower = false) {
        if (!s.confirmed || s.nativePrimary != awdl_link::channel() || s.rootPrimary != awdl_link::channel() ||
            !periodTu || !s.airtimeUs || !s.maxLaunchDelayUs) return Plan::Skip;
        const uint64_t guard = s.guardUs < 2048 ? 2048 : s.guardUs;
        if (s.closing <= s.opening || s.closing-s.opening <= 2*guard) return Plan::Skip;
        const uint64_t close = s.trimGrant && s.grantEnd < s.closing ? s.grantEnd : s.closing;
        if (close <= s.opening+guard) return Plan::Skip;
        if (!s.trimGrant)
        if (s.grantEnd < s.closing || s.grantEnd-s.closing < 2048) return Plan::Skip;
        const uint64_t end = close-guard;
        const uint64_t flushLead = uint64_t(s.airtimeUs) + flushMarginUs;
        const uint64_t duration = uint64_t(s.maxLaunchDelayUs) + s.airtimeUs + flushLead;
        if (seen && (s.opening < opening || (s.opening == opening && consumed))) return Plan::Skip;
        if (!seen || opening != s.opening) {
            seen = true;
            opening = s.opening;
            consumed = false;
            tick = opening+guard;
            uint64_t confirmed = s.confirmedOpening;
            if (s.trimGrant) confirmed += guard;
            if (tick < confirmed) tick = confirmed;
            if (tick < now) tick = now; // First service after confirmation can already be inside the AW.
        }
        const uint64_t spacing = uint64_t(periodTu < minSpacingTu ? minSpacingTu : periodTu)*1024;
        uint64_t cap = s.closing-opening < earlyDispatchUs ? s.closing : opening+earlyDispatchUs;
        // The cap keeps a follower frame at the usual place in its window. A follower that has
        // sent no sync frame for a second sends a true one later in the window rather than
        // none: with few windows a second, one first service after the cap costs seconds.
        // With KGP_BE200_NAN_ROOT_OVERDUE a root has the same rule.
        const bool pastCap = (follower || KGP_BE200_NAN_ROOT_OVERDUE) && tick > cap && previousDispatch && tick > previousDispatch &&
            tick-previousDispatch >= overdueUs;
        if (pastCap) {
            const bool room = tick <= end && end-tick >= duration+lateRoomUs;
            if (room) cap = end;
            if (overdueOpening != opening) {
                overdueOpening = opening;
                ++overdue[!room];
            }
        }
        if ((previousDispatch && (tick < previousDispatch || tick-previousDispatch < spacing)) ||
            tick > cap || tick > end || end-tick < duration) {
            consumed = true;
            if (tick > cap) {
                ++late;
                // First lower bound that independently excludes an in-cap dispatch.
                const auto cause = opening+guard > cap ? LateCause::Guard :
                    s.confirmedOpening > cap ? LateCause::ConfirmedOpening : LateCause::FirstService;
                miss(follower,cause,now);
            }
            return Plan::Skip;
        }
        window = {tick,end,s.maxLaunchDelayUs,cap,end-flushLead};
        if (now < tick) return Plan::Wait;
        consumed = true;
        if (now-tick > window.slack()) {
            ++late;
            miss(follower,LateCause::Timer,now);
            return Plan::Skip;
        }
        return Plan::Dispatch;
    }
};
}
