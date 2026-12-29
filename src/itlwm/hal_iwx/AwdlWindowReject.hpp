// SPDX-License-Identifier: GPL-2.0
// The outcomes of one EAW admission call, without any address in them.
// Holds the list of reasons for which a window is not admitted and, in the same order, the
// property key under which the count of each reason is exported. Included by
// AwdlCoverage.hpp, AwdlPeerInput.hpp and ItlIwxArm.inc.
#pragma once
namespace awdl_session {
enum class WindowReject {
    Session, Presence, Timing, Concurrent44, Timeline,
    FollowLock, RootProfile, RootSchedule, Countdown, AnchorAge,
    ReportEvidence, ReportBound, PhaseAge, ReportPlan, AdvertisedRepeat,
    UnservedSlot, RootAf, OpeningGuard, RootBssid, Retired,
    Busy, ClockRead, ClockEpoch, Demand, Role,
    PeerState, TemplateKind, TemplateInvalid, TemplateGeneration, TemplateEpoch,
    ProtocolBssid, Period, OpeningRepeat, AnchorCapacity, PlanWait,
    PlanSkip, TxCapacity, Reserve,
    ParentSleep, // The parent was off 44 in this EAW. Ordinary sleep, not a block.
    Count
};
constexpr const char *windowRejectKeys[] = {
    "T2cWindowRejectSession",
    "T2cWindowRejectPresence",
    "T2cWindowRejectTiming",
    "T2cWindowRejectConcurrent44",
    "T2cWindowRejectTimeline",
    "T2cWindowRejectFollowLock",
    "T2cWindowRejectRootProfile",
    "T2cWindowRejectRootSchedule",
    "T2cWindowRejectCountdown",
    "T2cWindowRejectAnchorAge",
    "T2cWindowRejectReportEvidence",
    "T2cWindowRejectReportBound",
    "T2cWindowRejectPhaseAge",
    "T2cWindowRejectReportPlan",
    "T2cWindowRejectAdvertisedRepeat",
    "T2cWindowRejectUnservedSlot",
    "T2cWindowRejectRootAf",
    "T2cWindowRejectOpeningGuard",
    "T2cWindowRejectRootBssid",
    "T2cWindowRejectRetired",
    "T2cWindowRejectBusy",
    "T2cWindowRejectClockRead",
    "T2cWindowRejectClockEpoch",
    "T2cWindowRejectDemand",
    "T2cWindowRejectRole",
    "T2cWindowRejectPeerState",
    "T2cWindowRejectTemplateKind",
    "T2cWindowRejectTemplateInvalid",
    "T2cWindowRejectTemplateGeneration",
    "T2cWindowRejectTemplateEpoch",
    "T2cWindowRejectProtocolBssid",
    "T2cWindowRejectPeriod",
    "T2cWindowRejectOpeningRepeat",
    "T2cWindowRejectAnchorCapacity",
    "T2cWindowRejectPlanWait",
    "T2cWindowRejectPlanSkip",
    "T2cWindowRejectTxCapacity",
    "T2cWindowRejectReserve",
    "T2cWindowRejectParentSleep",
};
static_assert(sizeof(windowRejectKeys)/sizeof(*windowRejectKeys) == unsigned(WindowReject::Count),
              "one property per admission reason");
}
