// SPDX-License-Identifier: GPL-2.0
// Included by ItlIwxBz.inc.
//
// The diagnostics for testers (Diagnostics.hpp): how an event reaches the journal, the
// tick that follows transfers, and the publication in the IORegistry.
//
// Who notes what. The places that decide something note it themselves, one line each:
// the load (ItlIwx.cpp), a failed start (ItlIwx.cpp), a fault (ItlIwxBz.inc), a proven
// stop (ItlIwxPrivateRx.inc), an arm and its refusal (ItlIwxArm.inc), a change of the
// link's peer (ItlIwxBz.inc). Each calls a
// function of this file that is named for what happened. The controller notes a request
// for real-time traffic where it answers it (AirportVirtualIOCTL.cpp), and what the
// family asks while it sets a peer up for it there and where it tells the family of the
// peer's entry (AirportAWDL.cpp). What only shows
// as a change of state is found by the tick: the station joined or left, X began or
// ended, a transfer began or ended, a hold that is long over still stands.
//
// The tick runs once a second on the watchdog's own work loop, not under the main
// command gate. It only reads single values of the driver's state. A value read while
// it changes costs one second of accuracy in a row and nothing else.
//
// Published: KGP_BE200_DIAG_UNTIL and KGP_BE200_DIAG_STATE (plain numbers),
// KGP_BE200_DIAG_EVENTS (the journal) and KGP_BE200_DIAG_TRANSFERS (the rows).
//
// Troubleshooting. The reader shows no "Diagnostics" section: the driver is older than
// this file, or the watchdog has not run yet. The events stop growing while the Mac is
// in use: read the state line; "ended" and "clock before the build" are explained in
// Diagnostics.hpp.

// The wall clock in seconds since 1970, by the call net80211 already uses.
uint64_t ItlIwx::diagnosticsUtcSeconds()
{
    struct timeval now;
    microtime(&now);
    return now.tv_sec > 0 ? uint64_t(now.tv_sec) : 0;
}

// Not inlined: callers on the arm path keep their stack frames.
__attribute__((noinline)) void ItlIwx::diagnosticsNote(diagnostics::Journal::Kind kind, uint64_t first, uint64_t second)
{
    diagnosticsJournal.note(kind, first, second, iwx_boot_time_ns()/1000000, diagnosticsUtcSeconds());
}

// A failed start can leave the interface down, and the watchdog with it: published here.
__attribute__((noinline)) void ItlIwx::diagnosticsStartFailed(int error, int deviceLife)
{
    diagnosticsNote(diagnostics::Journal::StartFailed, uint64_t(error < 0 ? -error : error), uint64_t(deviceLife));
    diagnosticsPublish(diagnosticsUtcSeconds(), false);
}

void ItlIwx::diagnosticsArmed(uint64_t armsSoFar)
{
    diagnosticsNote(diagnostics::Journal::Armed, armsSoFar);
}

// The refusal that makes the tries slow is an error; the others are ordinary.
void ItlIwx::diagnosticsArmRefused(uint64_t reason, uint64_t refusalsInRow)
{
    const bool slowedNow = refusalsInRow == kgp_bz::NanSelfArmTriesMost;
    // The tries come every 8 s: note the first three, then each power of two.
    if (!slowedNow && refusalsInRow > 3 && (refusalsInRow & (refusalsInRow - 1))) return;
    diagnosticsNote(slowedNow ? diagnostics::Journal::ArmTriesSlowed : diagnostics::Journal::ArmRefused, reason, refusalsInRow);
}

// The device is proven stopped. Where the restart record took a new row for it, the row
// becomes an event; a stop that was recorded before is not noted twice.
void ItlIwx::diagnosticsStopped(const awdl_switch::Recovery &recovery)
{
    using diagnostics::Journal;
    if (recovery.record.count == diagnosticsStopsNoted) return;
    diagnosticsStopsNoted = recovery.record.count;
    const auto &stop = recovery.record.events[(recovery.record.count - 1) % awdl_switch::Recovery::history];
    const uint64_t calmMs = stop.delay/1000000;
    diagnosticsNote(stop.limited ? Journal::RestartsLimited : Journal::DeviceRestarted, stop.cause, calmMs);
}

// The hold after a stop of the device is long over and still stands: its lift is refused,
// or the tick that lifts it does not run. Once for each stop. A refusal for a pass or two
// is ordinary, the path may still be coming down.
void ItlIwx::diagnosticsHoldOverdue(const awdl_switch::Recovery &recovery)
{
    static constexpr uint64_t overdueNs = 10000000000ull;
    const uint64_t stoppedNs = recovery.stoppedNs;
    if (!recovery.waiting() || diagnosticsHoldNotedForStopNs == stoppedNs) return;
    if (iwx_boot_time_ns() < stoppedNs + recovery.delayNs + overdueNs) return;
    diagnosticsHoldNotedForStopNs = stoppedNs;
    diagnosticsNote(diagnostics::Journal::HoldNotLifted, recovery.lastBlocker, recovery.blockedPasses);
}

void ItlIwx::diagnosticsPeerChanged(uint64_t how)
{
    __atomic_fetch_add(&diagnosticsPeerChanges, 1, __ATOMIC_RELAXED);
    diagnosticsNote(diagnostics::Journal::PeerChanged, how);
}

// A data frame of an AWDL peer for us, and a packet of the host's stack for one.
void ItlIwx::diagnosticsHeard(const uint8_t *sender, size_t octets)
{
    diagnosticsOctets.heard(octets, nanSecond.added() && nanSecond.is(sender));
}

void ItlIwx::diagnosticsSent(const uint8_t *receiver, size_t octets)
{
    if (receiver[0] & 1) return; // to a group: not a transfer
    diagnosticsOctets.sent(octets, nanSecond.added() && nanSecond.is(receiver));
}

/* The answers made for the host in place of the group answers it cannot hear, for a
 * device that its Finder lists twice or not at all (NanAnnounce.hpp). They are counted
 * where they are made, on the receive path; the tick notes what the counts grew by. A
 * run-out is counted when the next action frame of any peer comes, so with no peer left
 * in range its note comes late. */
void ItlIwx::diagnosticsAirDropAnswers()
{
    using diagnostics::Journal;
    using diagnostics::Watched;
    auto &watched = diagnosticsWatched;
    const auto &answers = nanPeerAnswers;
    const uint64_t standing = answers.liveNow;
    if (const uint64_t made = Watched::grown(watched.answersForNewPeers, answers.forNewPeers))
        diagnosticsNote(Journal::AirDropPeerAnswered, standing, made);
    if (const uint64_t made = Watched::grown(watched.answersUnderAnotherName, answers.underAnotherName))
        diagnosticsNote(Journal::AirDropPeerRenamed, standing, made);
    if (const uint64_t ranOut = Watched::grown(watched.answersRanOut, answers.ranOut))
        diagnosticsNote(Journal::AirDropAnswerRanOut, standing, ranOut);
}

/* Once a second, from the interface watchdog. */
void ItlIwx::diagnosticsTick()
{
    using diagnostics::Journal;
    using diagnostics::Watched;
    using diagnostics::Window;
    struct ieee80211com *ic = &com.sc_ic;
    const uint64_t utcSeconds = diagnosticsUtcSeconds();

    const bool joined = ic->ic_opmode == IEEE80211_M_STA && ic->ic_state == IEEE80211_S_RUN;
    if (Watched::changed(diagnosticsWatched.stationJoined, joined)) {
        if (!joined) diagnosticsNote(Journal::StationLeft);
        else diagnosticsNote(Journal::StationJoined, ic->ic_bss ? ieee80211_chan2ieee(ic, ic->ic_bss->ni_chan) : 0);
    }
    if (Watched::changed(diagnosticsWatched.xRuns, nanX.running()))
        diagnosticsNote(diagnosticsWatched.xRuns ? Journal::XBegan : Journal::XEnded);
    diagnosticsHoldOverdue(activeTx.coverageTrial.channelSwitch.recovery);
    diagnosticsAirDropAnswers();

    diagnostics::Transfers::Sample sample;
    sample.uptimeMs = iwx_boot_time_ns()/1000000;
    sample.utcSeconds = utcSeconds;
    diagnosticsOctets.copyTo(sample.toUs, sample.fromUs, sample.bySecondPlace);
    sample.peerChanges = __atomic_load_n(&diagnosticsPeerChanges, __ATOMIC_RELAXED);
    {
        const int route = nanRouteQueue;
        const int queues = int(sizeof(com.txq)/sizeof(com.txq[0]));
        sample.queuedForRoute = route >= 0 && route < queues ? uint64_t(com.txq[route].queued) : 0;
    }
    sample.deviceLife = uint64_t(com.sc_generation);
    sample.xRuns = diagnosticsWatched.xRuns;
    sample.linkUp = nanLinkState == kgp_bz::NanLinkUp;
    sample.deviceFaulted = fBzFault != 0;

    const auto step = diagnosticsTransfers.tick(sample, Window::state(utcSeconds) == Window::Running);
    if (step.ended) diagnosticsNote(Journal::TransferEnded, step.endedNumber, step.why);
    if (step.began) diagnosticsNote(Journal::TransferBegan, step.beganNumber);
    diagnosticsPublish(utcSeconds, step.began || step.ended || diagnosticsTransfers.open());
}

/* Each value goes to the registry when it has changed. The records are copied from the
 * driver object, so nothing of them is on this stack. */
void ItlIwx::diagnosticsPublish(uint64_t utcSeconds, bool transfersChanged)
{
    auto *registry = com.sc_pcitag;
    if (!registry) return;
    const uint64_t uptimeMs = iwx_boot_time_ns()/1000000;
    auto &published = diagnosticsPublished;

    const uint64_t state = diagnostics::Window::state(utcSeconds);
    if (published.state != state) {
        published.state = state;
        registry->setProperty("KGP_BE200_DIAG_UNTIL", diagnostics::Window::endUtc, 64);
        registry->setProperty("KGP_BE200_DIAG_STATE", state, 32);
    }
    auto &events = diagnosticsJournal.record;
    const uint64_t kept = __atomic_load_n(&events.total, __ATOMIC_RELAXED);
    const uint64_t leftOut = __atomic_load_n(&events.leftOut, __ATOMIC_RELAXED);
    if (published.events != kept || published.leftOut != leftOut) {
        published.events = kept;
        published.leftOut = leftOut;
        events.publishedUptimeMs = uptimeMs;
        events.publishedUtcSeconds = utcSeconds;
        registry->setProperty("KGP_BE200_DIAG_EVENTS", &events, sizeof(events));
    }
    if (transfersChanged || !published.transfers) {
        published.transfers = true;
        auto &rows = diagnosticsTransfers.record;
        rows.publishedUptimeMs = uptimeMs;
        rows.publishedUtcSeconds = utcSeconds;
        registry->setProperty("KGP_BE200_DIAG_TRANSFERS", &rows, sizeof(rows));
    }
}
