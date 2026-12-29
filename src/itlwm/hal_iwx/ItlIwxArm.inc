// SPDX-License-Identifier: GPL-2.0
// Member functions of ItlIwx for the arm of the AWDL transmit path; included by ItlIwx.cpp.
// Holds the arm's readiness check, start, self-start and automatic restart, its timers,
// pause, resume and end; the TX queue and the body areas of its frames; the service pass
// that plans, builds and submits sync frames as root or follower and hands over to data;
// the publication of one frame to the device with its final checks; and the handling of
// TX reports, flush answers and block acknowledgement notifications that end a frame.
#include "AwdlWindowReject.hpp"
using namespace awdl_tx;

void ItlIwx::detachArmTimers()
{
    {   // The wake of the data queue goes first, taken out under its lock.
        IOInterruptEventSource *wake = nullptr;
        withIntake([&] { wake = dataWakeEvent; dataWakeEvent = nullptr; dataWakePending = false; });
        if (wake) {
            wake->disable();
            getMainWorkLoop()->removeEventSource(wake);
            wake->release();
        }
    }
    // Detach arm-local sources before reusing the ledger or releasing the HAL.
    auto detach = [&](IOTimerEventSource *&slot) {
        auto *source = slot;
        if (!source) return;
        slot = nullptr;
        source->disable();
        getMainWorkLoop()->removeEventSource(source);
        source->release();
    };
    detach(blockTimer);
    blockDueNs = 0;
    nanBlock.visits = {};
    detach(tickTimer);
    detach(hardTimer);
    auto *timer = txTimer;
    if (!timer) return;
    txTimer = nullptr;
    timer->disable();
    getMainWorkLoop()->removeEventSource(timer);
    timer->release();
}

bool ItlIwx::startSessionTimers()
{
    auto attach = [&](IOTimerEventSource *&slot, unsigned priority, IOTimerEventSource::Action action) {
        slot = IOTimerEventSource::timerEventSource(priority,this,action);
        if (slot && getMainWorkLoop()->addEventSource(slot) == kIOReturnSuccess) return true;
        OSSafeReleaseNULL(slot);
        return false;
    };
    // A sync, fence or pause timeout can
    // replace txTimer's deadline. This source only wakes the same worker.
    if (!attach(blockTimer,kIOTimerEventSourceOptionsPriorityHigh,[](OSObject *owner, IOTimerEventSource *sender) {
        auto *hal = static_cast<ItlIwx *>(owner);
        hal->retain();
        if (hal->blockTimer == sender && hal->activeTx.live && hal->txTimer) {
            hal->blockDueNs = 0;
            hal->activeTx.timerResult(hal->txTimer->setTimeoutUS(1));
        }
        hal->release();
    })) return false;
    if (!attach(tickTimer,kIOTimerEventSourceOptionsPriorityKernelHigh,[](OSObject *owner, IOTimerEventSource *sender) {
        auto *hal = static_cast<ItlIwx *>(owner);
        hal->retain();
        if (hal->tickTimer == sender) hal->handleSessionTickTimer();
        hal->release();
    }) || !attach(hardTimer,kIOTimerEventSourceOptionsPriorityKernel,[](OSObject *owner, IOTimerEventSource *sender) {
        auto *hal = static_cast<ItlIwx *>(owner);
        hal->retain();
        if (hal->hardTimer == sender) hal->handleSessionWatchdogTimer();
        hal->release();
    })) return false;
    auto &state = activeTx.coverageTrial;
    state.lastTickNs = iwx_boot_time_ns();
    // Establish both deadlines under the gate before any firmware command can sleep.
    if (hardTimer->wakeAtTime(kIOTimeOptionsWithLeeway,state.lastTickNs+100000000,0) != kIOReturnSuccess)
        return false;
    scheduleSessionTick(1);
    return activeTx.preparing;
}

/* Fresh arm and in-place resume share the same station and RX gates.
 *
 * Troubleshooting. AirDrop open and nothing sent by us: read "armed by the driver itself"
 * and the "last refusal" under it; the reason is the first check below that failed.
 * "peer reason": no peer is ready yet. After Wi-Fi came back or the device restarted every
 * peer is heard anew, so a handful of refusals is normal and the driver tries again by
 * itself; at 24 in a row it stops until AirDrop asks anew (close and reopen the window).
 * "station re-arm": the station is not in a state to start beside; the "answer" rows say
 * what is missing (no channel 44 in the list, the country, the profile, the join).
 * "health now" other than 0 names a condition of the station that forbids an arm.
 * Before AirDrop is opened "armed ... 0 time(s)" is the normal state. */
ArmNotReady ItlIwx::armReadiness(bool resume, bool operatorArm, bool skipSession)
{
    using Reason = ArmNotReady;
    auto &rx = privateRx;
    Identity local{};
    memcpy(local.bytes,rx.vif,6);
    if (!individual(local) || !memcmp(rx.vif,com.sc_ic.ic_myaddr,6)) return Reason::Vif;
    if (!rxTimer || !openingTimer || (resume && !txTimer)) return Reason::Timers;
    rxHealthNote(1); // The arm is refused on this.
    if (!rxHealthy()) return Reason::RxHealth;
    if (!rxLifetime()) return Reason::Lifetime;
    if (!rxShadowChannel()) return Reason::ShadowChannel;
    if (rx.stage != 6) return Reason::Stage;
    if (!resume && !skipSession && rx.session) return Reason::Session;
    if (rx.busy) return Reason::Busy;
    if (rx.windowsRetired) return Reason::Retired;
    if (!dma5Leased()) return Reason::Dma;
    {   // Which condition of the station refused, for the record.
        const auto station = stationRearmStatus();
        if (station != awdl_peer::RearmRefusal::None) {
            nanArmStation = uint8_t(station);
            nanArmScan = uint8_t((privateRx.deferredScan ? kgp_bz::NanArmScanDeferred : 0) |
                (privateRx.scanCalls ? kgp_bz::NanArmScanCall : 0) |
                (com.sc_ic.ic_mgt_timer ? kgp_bz::NanArmScanManagement : 0) |
                ((com.sc_flags & (IWX_FLAG_SCANNING | IWX_FLAG_BGSCAN)) ? kgp_bz::NanArmScanFirmware : 0) |
                ((com.sc_ic.ic_flags & IEEE80211_F_BGSCAN) ? kgp_bz::NanArmScanNet : 0));
            // No profile: the station's worker asks the device for it; the next arm finds it.
            if (station == awdl_peer::RearmRefusal::Profile && awdlMccTask.t_func &&
                !(com.sc_flags & IWX_FLAG_SHUTDOWN)) task_add(com.sc_nswq,&awdlMccTask);
            return Reason::StationRearm;
        }
    }
    /* TX command 12 and its response 9 have the layout of 10 and 7 (PLAN-FW-MLD section 2). */
    static_assert(IWX_LONG_GROUP == 0x01 && IWX_TX_CMD == 0x1c, "ids of the arm's frames");
    if (!kgp_bz::armVersionsC107(kgp_bz::ArmTxNeeds,[&](uint8_t group,uint8_t id,bool note) {
            return note ? iwx_lookup_notif_ver(&com,group,id) : iwx_lookup_cmd_ver(&com,group,id); })) return Reason::TxVersions;
    bool ready = false;
    withPeer([&](auto &p) {
        if (operatorArm) { ready = p.operatorPeerReady(); return; }
        ready = p.txPeerReady(resume, txSession.clean(activeTx.reason));
        if (!resume && activeTx.reason == Trip::LockLost && p.dischargedLockLoss()) ready = true;
    });
    if (!ready) return Reason::PeerReason;
    // Test the inter-identity airtime gap before waiting on a passive END.
    if (!resume && txSession.arms && (!activeTx.removalUs ||
        iwx_boot_time_ns()-activeTx.tripNs < activeTx.removalUs*1000+1000000000ULL))
        return Reason::RemovalWait;
    return Reason::None;
}

IOReturn ItlIwx::handleArmRequest(bool arm, uint64_t nonce, uint64_t sequence, ArmNotReady &predicate, PassiveReportOwner owner)
{
    auto &a = activeTx;
    // Report the first failed predicate in the original admission order.
    using Reason = ArmNotReady;
    predicate = Reason::None;
    auto notReady = [&](Reason why) {
        predicate = why;
        return kIOReturnNotReady;
    };
    if (!getMainWorkLoop()->inGate() || getMainWorkLoop()->onThread() || !bzDevice() ||
        !com.sc_pcitag) return notReady(Reason::Worker);
    // An open peer queue belongs to the arm and is removed before a new one.
    const auto pending = [&]() {
        return a.identity || a.qid >= 0 || a.preparing || armTxPending()
            || a.peerTx.qid >= 0 || peerQueue.asideCount()
            ;
    };
    // A privileged refused disarm gets a new ticket in the setter's gated publication.
    const bool active = a.live || (!arm && a.preparing)
        || (!arm && txSession.waiting(a.reason))
        ;
    const uint64_t nowUs = iwx_boot_time_ns()/1000;
    if (!txSession.accepts(arm,nonce,sequence,active,a.reason,pending(),nowUs)) {
        // Refused for the cap alone: counted, and the reader says when the next arm is taken.
        if (arm && nonce == txSession.challenge && txSession.armIsDue(sequence,active,a.reason,pending()))
            txSession.armWindow.refused();
        if (!arm && active &&
            !txSession.restart &&
            (nonce != txSession.challenge || sequence != txSession.arms)) {
            const auto old = txSession.challenge;
            txSession.challenge = 0;
            uint64_t fresh;
            do {
                read_random(&fresh,sizeof(fresh));
                fresh &= INT64_MAX;
            } while (fresh == old || fresh == nonce || !txSession.issue(fresh));
        }
        return kIOReturnNotPermitted;
    }
    if (!arm) {
        txSession.consume(false,nowUs);
        if (!a.live && !a.preparing) return kIOReturnSuccess;
        tripArm(Trip::Disarm);
        a.owner.disarm();
        return kIOReturnSuccess;
    }
    if (txSession.waitingPassiveEnd) return notReady(Reason::Session);
    auto &rx = privateRx;
    if (rx.session == 1 || rx.session == 2) {
        // Ticket admission excluded live, preparing and retiring TX owners. The scan close
        // also removes the stage-6 RX identity, so wait for its natural firmware END.
        const auto other = armReadiness(false, true, true);
        if (other != Reason::None) return notReady(other);
        unsigned elapsedMs;
        IOReturn result;
        if (!waitPassiveSessionEnd(elapsedMs)) result = notReady(Reason::Session);
        else if (!com.sc_pcitag || !txSession.accepts(true, nonce, sequence, a.live, a.reason, pending(), iwx_boot_time_ns()/1000))
            result = kIOReturnNotPermitted;
        else result = startArm(predicate, false, owner); // Re-check all readiness gates once.
        const unsigned bin = result != kIOReturnSuccess ? 3 : elapsedMs < 100 ? 0 : elapsedMs < 300 ? 1 : 2;
        ++txSession.armSessionWaitMs[bin];
        return result;
    }
    return startArm(predicate,false,owner);
}

// Wait through START for the passive SESSION_PROTECTION END on one absolute deadline.
bool ItlIwx::waitPassiveSessionEnd(unsigned &elapsedMs)
{
    auto &rx = privateRx;
    constexpr uint64_t nsPerMs = 1000000;
    const uint64_t start = mach_absolute_time(); // Tahoe x86_64 absolute ticks are ns.
    const uint64_t deadline = start + 600 * nsPerMs;
    const auto ended = rx.ended;
    ++txSession.armSessionWaits;
    txSession.waitingPassiveEnd = true;
    while (rx.session && rxLifetime() && mach_absolute_time() < deadline) {
        if (getMainCommandGate()->commandSleep(&rx.session, deadline, THREAD_UNINT) != THREAD_AWAKENED)
            break;
    }
    txSession.waitingPassiveEnd = false;
    elapsedMs = (mach_absolute_time() - start) / nsPerMs;
    return !rx.session && rx.ended != ended && elapsedMs < 600;
}

// Both entry points rebuild the private identity through normal ADD.
IOReturn ItlIwx::startArm(ArmNotReady &predicate, bool automatic, PassiveReportOwner owner)
{
    using Reason = ArmNotReady;
    auto &arm = activeTx;
    auto &rx = privateRx;
    auto notReady = [&](Reason why) { predicate = why; return kIOReturnNotReady; };
    const auto readiness = armReadiness(false,!automatic);
    if (readiness != Reason::None) return notReady(readiness);
    const bool newCleanArm = txSession.arms && txSession.clean(arm.reason);
    if (txSession.arms) {
        const IOReturn kept = keepEndedArm(automatic);
        if (kept != kIOReturnSuccess) return kept;
    }
    txSession.stationCondition = ArmSession::OtherStationEnd;
    if (!automatic) txSession.consume(true,iwx_boot_time_ns()/1000);
    // Only an admitted operator ticket may consume passive ownership.
    if (!automatic && owner.settle) owner.settle(owner.context);
    withPeer([&](auto &p) { resetPeerStateForArm(p,automatic,newCleanArm); });
    memcpy(arm.armedVif,rx.vif,sizeof(arm.armedVif));
    arm.coverageTrial.timing.armFailure = {};
    memset(dataInput.history,0,sizeof(dataInput.history));
    memset(dataInput.groups,0,sizeof(dataInput.groups));
    withPeer([](auto &p) { memset(&p.dataPeers,0,sizeof(p.dataPeers)); });
    arm.retired = arm.preparing = true;
    const IOReturn sources = createArmEventSources();
    if (sources != kIOReturnSuccess) return sources;
    if (!startSessionTimers()) {
        endActiveArm(Trip::Timeout);
        return kIOReturnNoResources;
    }
    // The arm start below retires the peer generation. Note first whether the family's
    // current sync template names us, so the root role can keep it for the new arm.
    withPeer([&](auto &p) { p.noteRootTemplateBeforeArm(rx.vif); });
    // No RX request is outstanding. All six passive steps are removed synchronously.
    const bool closeFailed = rxClose(RxEnabled) || arm.reason != Trip::None || rx.stage;
    if (closeFailed || rx.session) {
        tripArm(Trip::UnknownOwner);
        return notReady(closeFailed ? Reason::Stage : Reason::Session);
    }
    rxTick();
    if (!arm.live || !arm.owner.active() || !arm.identity || rx.stage != 6) {
        tripArm(Trip::UnknownOwner);
        return notReady(Reason::Stage);
    }
    withPeer([&](auto &p) {
        // Only successful admission with a new operator ticket clears the delay.
        if (!automatic) {
            p.report.resetBackoff();
            p.report.usableElection();
        }
        p.rearm.refused = awdl_peer::RearmRefusal::None;
    });
    return kIOReturnSuccess;
}

/* An arm ran before in this boot. Keeps its final counters under a property of its own and
 * rebuilds the arm's record empty; what outlives one arm is carried over: the airtime
 * ledger, the timeline, the last clock and the time sharing beside 44. */
IOReturn ItlIwx::keepEndedArm(bool automatic)
{
    auto &arm = activeTx;
    // Keep an entire final numeric checkpoint for each previous arm, including late replies.
    rxPublish();
    auto *snapshot = OSDynamicCast(OSDictionary,com.sc_pcitag->getProperty("AWDLPrivateRx"));
    if (!snapshot) return kIOReturnNoMemory;
    // One checkpoint per arm, the newest ten kept: the digit is the arm's number modulo ten.
    char key[] = "T2aCompletedArm0";
    key[sizeof(key)-2] += txSession.arms % 10;
    const char *checkpoint = key;
    char continuation[] = "T2aCompletedContinuation00";
    if (automatic) {
        continuation[sizeof(continuation)-3] += (txSession.autoRearms/10)%10; // the newest hundred are kept
        continuation[sizeof(continuation)-2] += txSession.autoRearms%10;
        checkpoint = continuation;
    }
    if (!com.sc_pcitag->setProperty(checkpoint,snapshot)) return kIOReturnNoMemory;
    // The 60 s PSF/MIF ledger outlives the private identity. Keep it off
    // the kernel stack while reconstructing the embedded descriptor owner.
    auto *history = IOMalloc(sizeof(Budget));
    if (!history) return kIOReturnNoMemory;
    memcpy(history,&arm.owner.airtimeHistory(),sizeof(Budget));
    pastAttempts += arm.totalAttempts();
    pastUsedUs += arm.usedUs;
    auto timeline = arm.timeline;
    const auto clock = arm.lastClock, sampled = arm.clockSampleNs, epoch = arm.epoch;
    // The time sharing beside 44 belongs to the receive path, not to one arm: which
    // channel context the link is bound to, its backoff and its counters stay.
    txSession.switchKept = arm.coverageTrial.channelSwitch;
    // All DMA and timer references have been retired before resetting the ledger.
    detachArmTimers();
    // Reconstruct the complete arm, including its sync queue.
    flightArmEnded(); // What this arm's ledger counted goes to the boot's ledger.
    using ActiveTx = decltype(activeTx);
    new (&arm) ActiveTx{};
    arm.coverageTrial.channelSwitch = txSession.switchKept;
    memcpy(&arm.owner.airtimeHistory(),history,sizeof(Budget));
    IOFree(history,sizeof(Budget));
    arm.timeline = timeline;
    arm.lastClock = clock;
    arm.clockSampleNs = sampled;
    arm.epoch = epoch;
    return kIOReturnSuccess;
}

/* What the peer input and the data path remember of an earlier arm is not carried into
 * this one: streaks, witnesses, counters, parked packets and a root report. */
void ItlIwx::resetPeerStateForArm(awdl_peer::Input &p, bool automatic, bool newCleanArm)
{
    const bool retiredPassive = !automatic && !p.report.announced && p.report.evidence.reason;
    if (!p.report.passiveRetirement && (newCleanArm || retiredPassive)) p.resetCleanAttempt(automatic);
    txSession.softTrip = Trip::None;
    txSession.awaitFamilyEnable = false;
    if (automatic && p.rearm.used == txSession.budgetAtTrip)
        p.rearm.commit(iwx_boot_time_ns());
    p.restartElectionForArm();
    p.localProfileProbe = p.planPending = false;
    p.retainedSlots = UINT16_MAX;
    p.removedSlots = 0;
    // Start a fresh window streak and arm-local diagnostics.
    p.stale = {};
    p.confirmed.lock = 0;
    p.clockProbeSince = 0;
    p.gapStart = p.bridgeStart = p.lastBridgeWindow = p.dueSince = 0;
    p.reopeningStaleReport = false;
    p.rearmStartNs = automatic ? iwx_boot_time_ns() : 0;
    // Verification witnesses belong to one arm. Guard counts span the boot.
    p.expiredRootHeardNs = 0;
    memset(p.shadow.phaseNs,0,sizeof(p.shadow.phaseNs));
    p.planReopenLock = p.lastPlanLock = p.lastPlanOpenNs = 0;
    memset(p.planDecisions,0,sizeof(p.planDecisions));
    memset(p.profile.waiting,0,sizeof(p.profile.waiting));
    p.profile.invalidSince = p.profile.lastReset = 0;
    p.confirmDriver = p.confirmFamilyAgrees = 0;
    p.nativeDataGate = p.missingView = false;
    // A new arm starts fresh path and opportunity counters.
    memset(p.followerOutput,0,sizeof(p.followerOutput));
    memset(dataWindows,0,sizeof(dataWindows));
    awdl_tx::resetInPlace(dataStats);
    // Never report an earlier arm's errors on a successor.
    nanOutputErrors = 0;
    nanPath.signal = {};
    memset(heldEvents,0,sizeof(heldEvents));
    lastDataCompletion = 0;
    closeHeldRecovered = 0;
    resetScheduled = firmwareErrorSeen = false;
    memset(closeResets,0,sizeof(closeResets));
    memset(dataStationStamp,0,sizeof(dataStationStamp));
    awdl_tx::resetInPlace(dataSequences);
    dataPending = false;
    for (auto &bundle : dataBundles) bundle.clear();
    dataArea = -1;
    dataBundling.inFlight = false;
    releaseParkedPackets();
    peerQueue.longAtDevice = false;
    p.activeDemand = {};
    p.stackCalls = {};
    // A report of an earlier arm is not carried into this one.
    p.dropRootReport();
    p.rootReport.attempts = p.rootReport.misses = 0;
    p.rootReport.lastAttemptNs = 0;
    p.demandTrip = false;
    p.rootProfileValid = false;
}

/* The timer that drives the arm and the wake for waiting data. The arm needs the timer;
 * without the wake it still runs. */
IOReturn ItlIwx::createArmEventSources()
{
    txTimer = IOTimerEventSource::timerEventSource(kIOTimerEventSourceOptionsPriorityHigh,this,
        [](OSObject *owner,IOTimerEventSource *sender) {
            auto *hal = static_cast<ItlIwx *>(owner);
            hal->retain();
            if (hal->txTimer == sender) hal->serviceArm();
            hal->release();
        });
    if (!txTimer || getMainWorkLoop()->addEventSource(txTimer) != kIOReturnSuccess) {
        OSSafeReleaseNULL(txTimer);
        tripArm(Trip::UnknownOwner);
        return kIOReturnNoResources;
    }
    {   // The arm does not depend on this source.
        auto *wake = IOInterruptEventSource::interruptEventSource(this,
            [](OSObject *owner,IOInterruptEventSource *sender,int) {
                auto *hal = static_cast<ItlIwx *>(owner);
                hal->retain();
                hal->serviceDataWake(sender);
                hal->release();
            });
        if (wake && getMainWorkLoop()->addEventSource(wake) == kIOReturnSuccess) {
            wake->enable();
            withIntake([&] { dataWakeEvent = wake; dataWakePending = false; });
        } else OSSafeReleaseNULL(wake);
    }
    return kIOReturnSuccess;
}

/* The arm the driver starts by itself, on the sleepable passive RX
 * tick under the workloop gate. The arm session's rule and the readiness check are those of
 * an operator's arm; a refusal is counted and tried again later. */
bool ItlIwx::startSelfArm()
{
    using Reason = ArmNotReady;
    auto &session = txSession;
    auto &arm = activeTx;
    auto &rx = privateRx;
    if (selfArmBusy) return false;
    const auto admissible = [&]() {
        const bool pending = arm.identity || arm.qid >= 0 || arm.preparing || armTxPending() ||
            arm.peerTx.qid >= 0 || peerQueue.asideCount();
        // Not after an operator's disarm, and not where the continuation of an arm waits.
        return com.sc_pcitag && !session.waitingPassiveEnd && arm.reason != Trip::Disarm && !session.waiting(arm.reason) &&
            session.accepts(true,session.challenge,session.arms+1,arm.live,arm.reason,pending,iwx_boot_time_ns()/1000);
    };
    if (!kgp_bz::nanSelfArmTries(rx.wanted,nanLinkState == kgp_bz::NanLinkUp,nanPeerState == kgp_bz::NanPeerAdded,
                                 admissible(),selfArmNextNs,iwx_boot_time_ns())) return false;
    selfArmBusy = true;
    Reason predicate = Reason::None;
    IOReturn result = kIOReturnNotReady;
    if (rx.session == 1 || rx.session == 2) {
        // As the operator's arm: wait for the natural end of the passive session.
        unsigned elapsedMs = 0;
        predicate = armReadiness(false,true,true);
        if (predicate != Reason::None) {}
        else if (!waitPassiveSessionEnd(elapsedMs)) predicate = Reason::Session;
        else if (!rx.wanted || !admissible()) result = kIOReturnNotPermitted;
        else result = startArm(predicate,false,selfArmOwner);
    } else result = startArm(predicate,false,selfArmOwner);
    selfArmBusy = false;
    if (result == kIOReturnSuccess) {
        ++selfArms;
        selfArmTries = 0;
        selfArmNextNs = 0;
        selfArmLast = 0;
        diagnosticsArmed(selfArms);
        return true;
    }
    selfArmLast = predicate != Reason::None ? uint8_t(predicate) : kgp_bz::NanSelfArmNoReason;
    ++selfArmRefused;
    selfArmNextNs = iwx_boot_time_ns() + kgp_bz::nanSelfArmWaitNs(selfArmTries++);
    diagnosticsArmRefused(selfArmLast, selfArmTries);
    return false;
}

// Called only on the sleepable passive RX tick under the workloop gate.
bool ItlIwx::tryAutoRearm()
{
    auto &session = txSession;
    const auto &arm = activeTx;
    if (arm.live || arm.preparing || !session.waiting(arm.reason)) return false;
    const auto now = iwx_boot_time_ns();
    const auto trip = arm.tripNs;
    unsigned block = 0;
    if (!privateRx.wanted || session.awaitFamilyEnable) block = ArmSession::Disabled;
    else if (now-session.causeNs < 3000000000ULL) block = ArmSession::Quiet;
    else if (arm.identity || arm.qid >= 0 || armTxPending() || session.needsEnd) block = ArmSession::Pending;
    else withPeer([&](auto &p) {
        // A station/report recovery already charged for this trip is shared.
        if (p.rearm.used != session.budgetAtTrip) return;
        if (!p.rearm.available(now)) block = ArmSession::Budget; // Refilling bucket.
        else if (p.rearm.used && now-p.rearm.lastNs < 10000000000ULL) block = ArmSession::Spacing;
    });
    if (!block) {
        ArmNotReady predicate{};
        if (startArm(predicate,true) == kIOReturnSuccess) {
            ++session.autoRearms;
            session.lastAutoMs = (iwx_boot_time_ns()-trip)/1000000;
            return true;
        }
        block = predicate == ArmNotReady::None ? unsigned(ArmSession::StartFailed) : unsigned(predicate);
    }
    ++session.refused[block];
    return false;
}

/* The memory of the body areas. The first area must be had; every
 * further one, and every tall region, is taken if it can be had, and the areas with a tall
 * region are the first ones. Nothing is with the device when this runs. */
int ItlIwx::allocateBodyAreas()
{
    auto &arm = activeTx;
    using namespace awdl_flight;
    static_assert(KGP_BE200_TX_FLIGHT_AREAS <= AreasMost && SmallBytes == 4096 && TallBytes == 3*4096, "the body areas");
    if (!arm.identity || arm.bodies.areas) return ENOMEM;
    unsigned areas = 0, tall = 0;
    bool tallHad = AWDL_PART_BUNDLE_LONG;
    for (; areas < KGP_BE200_TX_FLIGHT_AREAS; ++areas) {
        auto &m = arm.bodyMemory[areas];
        // Both regions for a frame's body as cached memory.
        if (iwx_tx_body_alloc(&m.small,SmallBytes)) break;
        if (tallHad && !iwx_tx_body_alloc(&m.tall,TallBytes)) ++tall; else tallHad = false;
    }
    if (!areas) return ENOMEM;
    arm.bodies.opened(areas,tall);
    for (auto &f : arm.flights) f = {};
    // Nothing is out; the depth keeps what it learned in this boot.
    arm.train = {};
    arm.unit = {};
    if (!flightBoot.opened) {
        flightBoot.opened = true;
        if (KGP_BE200_TX_FLIGHT_RAMP) flightBoot.depth.ramp(2,1);
        flightBoot.depth.open(KGP_BE200_TX_FLIGHT_DEPTH < areas ? KGP_BE200_TX_FLIGHT_DEPTH : areas);
    }
    return 0;
}

/* The memory of the body areas is freed here and nowhere else. Without a proved stop of the
 * device only when no area is filled or with the device; `stopped` says the caller proved
 * that the device's bus mastering has stopped, and then every area is free. Returns whether
 * the memory is gone. */
bool ItlIwx::freeBodyAreas(bool stopped)
{
    auto &arm = activeTx;
    if (stopped) arm.bodies.stopped();
    if (!arm.bodies.mayFree()) return false;
    for (unsigned i = 0; i < awdl_flight::AreasMost; ++i) {
        auto &m = arm.bodyMemory[i];
        if (m.small.cmd) iwx_dma_contig_free(&m.small);
        if (m.tall.cmd) iwx_dma_contig_free(&m.tall);
    }
    arm.bodies.closed();
    return true;
}

/* The transmit state is about to be built anew for the next arm. What
 * its ledger counted goes to the boot's. */
void ItlIwx::flightArmEnded()
{
    flightNoteOpen();
    const auto &arm = activeTx;
    const auto &bodies = arm.bodies;
    using F = FlightBoot;
    const uint64_t add[F::PastCounts]{bodies.taken,bodies.gave,bodies.unsentCount,bodies.released,bodies.stopReleased,bodies.noArea,bodies.wrongRelease,bodies.wrongGive,
                                      arm.flightMissing,arm.flightDiffers};
    for (unsigned i = 0; i < F::PastCounts; ++i) flightBoot.past[i] += add[i];
    for (unsigned i = 0; i < awdl_flight::AreasMost; ++i) flightBoot.pastUsedBy[i] += bodies.usedBy[i];
    ++flightBoot.arms;
}

/* An arm ends with frames the device has not let go of. Which ones: by the
 * sequence number in the frame and by the ring position, the oldest three; and what the last report
 * before had named, with the interval of the queue. Kept for the boot. */
void ItlIwx::flightNoteOpen()
{
    auto &arm = activeTx;
    using F = FlightBoot;
    unsigned at[awdl_flight::AreasMost], n = 0;
    for (unsigned i = 0; i < arm.bodies.areas; ++i) if (arm.bodies.state[i] == awdl_flight::AtDevice) at[n++] = i;
    if (!n || flightBoot.openNoted == arm.epoch+1) return; // once for an arm
    flightBoot.openNoted = arm.epoch+1;
    for (unsigned i = 1; i < n; ++i) // by the time given, oldest first
        for (unsigned k = i; k && arm.flights[at[k]].givenNs < arm.flights[at[k-1]].givenNs; --k) { const unsigned t = at[k]; at[k] = at[k-1]; at[k-1] = t; }
    auto &open = flightBoot.open;
    ++open[F::OpenTimes];
    open[F::OpenCount] = n;
    for (unsigned i = 0; i < 3; ++i) {
        open[F::OpenSeq0+2*i] = i < n ? arm.flights[at[i]].sequence : 0;
        open[F::OpenPos0+2*i] = i < n ? arm.flights[at[i]].key.index : 0;
    }
    open[F::OpenLastSsn] = flightBoot.lastSsn;
    open[F::OpenLastSeq] = flightBoot.lastEndedSeq;
    const auto *q = arm.queueOf(arm.flights[at[0]].key.queue);
    open[F::OpenBase] = q ? q->baseIndex : 0;
    open[F::OpenPrevious] = q ? q->previousLength : 0;
    open[F::OpenGiven] = q ? q->given : 0;
}

// A count of the ledger over the boot: the arms that ended and the one that stands.
uint64_t ItlIwx::flightTotal(unsigned which) const
{
    const auto &arm = activeTx;
    const auto &bodies = arm.bodies;
    using F = FlightBoot;
    const uint64_t now[F::PastCounts]{bodies.taken,bodies.gave,bodies.unsentCount,bodies.released,bodies.stopReleased,bodies.noArea,bodies.wrongRelease,bodies.wrongGive,
                                      arm.flightMissing,arm.flightDiffers};
    return which < F::PastCounts ? flightBoot.past[which]+now[which] : 0;
}

int ItlIwx::openArmTxQueue()
{
    auto &arm = activeTx;
    if (allocateBodyAreas()) return ENOMEM;
    // The queue of the NAN multicast data station: added once in a life of the link and used
    // again by every later arm.
    int q = nanPathQueue;
    if (q >= 0) {
        ++fNan[kgp_bz::NanQueueReused];
        if (com.txq[q].queued || !com.txq[q].ring_count) return EBUSY; // a frame of an earlier arm is still at the device
    } else {
        q = iwx_tvqm_enable_txq(&com,awdl_tx::syncTid,0,arm.capacity,true,awdl_tx::syncStation);
        if (q > 0) { nanPathQueue = q; fNan[kgp_bz::NanDataQueue] = unsigned(q); }
    }
    if (q < 0) return -q;
    auto &ring = com.txq[q];
    privateRx.queue = arm.qid = q;
    arm.baseIndex = ring.cur;
    arm.given = 0;
    arm.lifetime = ++queueLifetimes;
    // A report still owed by an earlier lifetime of this queue id at the position this one
    // starts at would make the first completion ambiguous. The device sets the start and
    // the arm must not wait for a restart: the opening is accepted and the record dropped
    // (counted). This rests on an assumption, not a proof; see
    // OwedReports::dropAtSyncOpen.
    if (AWDL_PART_PEER_QUEUE && owedReports.reopenAtOwed(unsigned(q),unsigned(ring.cur)))
        owedReports.dropAtSyncOpen(unsigned(q));
    arm.coverageTrial.channelSwitch.counters.releasedFrame = 0;
    ++arm.epoch;
    baArmEpoch = arm.epoch;
    return arm.owner.arm(arm.epoch,q,ring.ring_count) ? 0 : EBUSY;
}

// Close the producer before withdrawing its grant. Matched
// completions and the flush watchdog keep running against the same owner.
void ItlIwx::tripArm(Trip why, ScanSource source)
{
    if (why == Trip::None) return;
    // Record scan entry before a resulting arm retirement or native disable.
    if (why == Trip::Scan || why == Trip::Roam)
        withPeer([](auto &p) { p.noteDisableEvent(p.ScanEvent,iwx_boot_time_ns()); });
    auto &arm = activeTx;
    auto &rx = privateRx;
    if (arm.live || arm.preparing) {
        if (why == Trip::Scan && !arm.pause.scanning()) arm.coverageTrial.pauseSource = source;
        if (why == Trip::Roam && !arm.pause.scanning()) arm.coverageTrial.pauseSource = ScanSource::Roam;
    }
    // Only a scan on the original association can retain this arm.
    if (arm.live && (why == Trip::Scan || why == Trip::Roam)) {
        const auto change = stationChangeTrip();
        if (change != Trip::None) { endActiveArm(change); return; }
        if (arm.owner.reason() != Trip::None) { endActiveArm(arm.owner.reason()); return; }
        if (txSession.terminal) { endActiveArm(why); return; }
        if (arm.pause.scanning()) {
            // Count origins once. Close and deferred replay are stages of the same request.
            const auto now = iwx_boot_time_ns();
            if (arm.pause.expired(now)) { checkArmPause(); return; }
            if (source != ScanSource::Internal) arm.pause.extendScan(now);
            else {
                arm.pause.restarting = false;
                arm.pause.scanClearNs = 0;
            }
            return;
        }
        // A station scan also takes priority over a live short recovery probe.
        if (arm.pause.active()) arm.pause.finish(iwx_boot_time_ns());
    }
    if (arm.live && PauseHistory::bin(why) >= 0 && arm.owner.reason() != Trip::None) {
        endActiveArm(arm.owner.reason());
        return;
    }
    if (PauseHistory::bin(why) < 0 || !arm.live || !arm.identity || !rxLifetime() ||
        rx.latch || rx.stage != 6 || arm.qid < 0 || arm.qid != rx.queue ||
        memcmp(arm.armedVif,rx.address,6) || memcmp(rx.vif,rx.address,6)) {
        endActiveArm(why);
        return;
    }
    if (arm.pause.active()) return;
    const auto now = iwx_boot_time_ns();
    if (!arm.pause.begin(why,now,rx.requested)) {
        if (why == Trip::Roam) why = Trip::Scan;
        endActiveArm(why);
        return;
    }
    arm.coverageTrial.declines.discard();
    arm.coverageTrial.advertised = {};
    if (arm.pause.scanning()) {
        arm.scanBlock = stationScanBlock();
        arm.event(now,ActiveTx::ScanPause,unsigned(arm.coverageTrial.pauseSource),arm.scanBlock);
        arm.pause.observeScan(PauseHistory::Block(arm.scanBlock),now);
    }
    arm.owner.pause();
    if (txTimer) txTimer->cancelTimeout();
    arm.followerGrantMask = 0;
    arm.rootGrant.planReplaced = true;
    withPeer([&](auto &p) {
        if (arm.pause.scanning()) {
            p.holdAir(awdl_air::Election::ScanHold,true,now);
            if (p.air.since) p.air.heldNs += now-p.air.since;
            p.air.since = 0;
            p.pauseProfile(now,awdl_report::Evidence::Scan);
            p.nativeDataGate = false;
            p.pauseScan();
            return;
        }
        p.pauseTransmission(why,now);
    });
    updateArmMode();
    // Reuse the cancelled timer solely for an already submitted flush.
    // The RX watchdog remains independent while that command sleeps.
    if (arm.owner.fence.pending && !arm.owner.fence.requested && !flushInProgress.command &&
        (!txTimer || activeTx.timerResult(txTimer->setTimeoutUS(1)) != kIOReturnSuccess)) {
        endActiveArm(arm.owner.failFlush(FlushCause::PauseTimer));
        return;
    }
    if (!arm.owner.fence.pending && txTimer) arm.timerResult(txTimer->setTimeoutUS(250000));
    if (arm.owner.fence.pending) rx.nextTickMS = 1;
    awdl_peer::wakePeer(*this,now,1);
    if (rxTimer) rxTimer->setTimeoutUS(1);
}

// Recheck the same physical owner and completed probe at a successor opening.
bool ItlIwx::armResumeReady(uint64_t now)
{
    auto &arm = activeTx;
    const auto &pause = arm.pause;
    if (!pause.active() || now-pause.since >= 120000000000ULL || !pause.grantCompleted ||
        now-pause.since < uint64_t(awdl_shadow::duration)*1000 ||
        armTxPending() || !arm.identity || !privateRx.epoch || privateRx.phase != 1 ||
        privateRx.session > 2 || arm.qid < 0 || privateRx.queue != arm.qid ||
        memcmp(arm.armedVif,privateRx.vif,6) || memcmp(arm.armedVif,privateRx.address,6) ||
        !getMainWorkLoop()->inGate() || getMainWorkLoop()->onThread() || !bzDevice() ||
        !com.sc_pcitag) return false;
    return armReadiness(true) == ArmNotReady::None;
}

void ItlIwx::checkArmPause()
{
    auto &arm = activeTx;
    auto &pause = arm.pause;
    if (!pause.active()) return;
    const auto now = iwx_boot_time_ns();
    if (pause.scanning()) {
        observeStationScan(now);
        const auto change = stationChangeTrip();
        if (change != Trip::None) endActiveArm(change);
        else if (pause.expired(now)) {
            ++pause.escalations[1];
            endActiveArm(Trip::Scan);
        } else {
            bool pending = false;
            withPeer([&](auto &p) {
                if (now-p.relock.holdStart(pause.since) >= awdl_session::relockGraceMs*1000000ULL)
                    p.expireScanReport(now);
                pending = p.report.withdraw;
            });
            if (pending) awdl_peer::wakePeer(*this,now,1);
        }
        return;
    }
    if (now-pause.since >= 120000000000ULL) {
        ++pause.escalations[1];
        if (!rxHealthy()) return;
        endActiveArm(pause.cause);
        return;
    }
    bool waiting = false;
    withPeer([&](auto &p) {
        waiting = p.lostNs != 0;
        if (waiting) {
            const auto refusal = p.rearm.admission(stationRearmStatus(),awdlChannels.generation,now,
                p.report.announced || p.report.withdraw || p.report.postingWithdrawal);
            if (refusal != awdl_peer::RearmRefusal::None)
                awdl_prediction::increment(p.miCensus.rearmPolicy[unsigned(refusal)]);
        }
    });
    if (waiting) {
        // A native self-election has no follower 41. Its own verified local grant
        // and two current self-rooted 151s can resume the root owner in place.
        const auto &rootGrant = arm.rootGrant;
        const bool beside = arm.coverageTrial.channelSwitch.linked;
        if (awdl_report::guardBeside44(awdl_report::openingGuard(rootGrant),beside) != awdl_shadow::GuardFailure::None || !armResumeReady(now)) return;
        uint32_t raw, readUs;
        uint64_t stamp;
        if (!rxClock(raw,readUs) || !advanceArmClock(raw,stamp) || stamp < rootGrant.w.opening || stamp >= rootGrant.w.closing) return;
        withPeer([&](auto &p) {
            p.prediction.expire(now);
            if (p.generation != p.lostGeneration || !p.report.evidence.withdrawn || !p.postLoss151 ||
                !p.scanQuiet(now) || p.demandTrip || p.prediction.conflictUntilNs > now ||
                p.prediction.anchors || p.txMode() != Mode::Root || rootGrant.timingRevision != p.timingRevision ||
                rootGrant.mask != servedSlots(p.prediction.series.nativePlan) || privateRx.session != 2 ||
                !rootGrant.afAllowed || p.rearm.admission(stationRearmStatus(),awdlChannels.generation,now,
                    p.report.announced || p.report.withdraw || p.report.postingWithdrawal) != awdl_peer::RearmRefusal::None ||
                !arm.owner.resume()) return;
            p.finishHandover(now);
            pause.finish(now);
            ++pause.resumes;
        });
        updateArmMode();
        return;
    }
    if (!armResumeReady(now)) return;
    withPeer([&](auto &p) {
        p.prediction.expire(now);
        if (!p.txPeerReady(true) || p.demandTrip || !p.scanQuiet(now) ||
            p.prediction.conflictUntilNs > now || !p.freshPauseLock() || !arm.owner.resume()) return;
        // A probe grant collected while paused never conveys TX or report authority.
        p.shadow.revoke();
        p.roles = {};
        p.templates.latest = -1;
        p.templateEpoch = 0;
        p.report.resetAttempt(false);
        p.sampleStaleTime(now);
        p.txPaused = false;
        p.resumeProfile(awdl_peer::Input::Profile::Local,now);
        p.localProfileProbe = false;
        arm.followerGrantMask = 0;
        arm.rootGrant.planReplaced = true;
        pause.finish(now);
        ++pause.resumes;
    });
}

// Retire the ticket on the resource owner's gated teardown edge.
void ItlIwx::endArmForStationRemoval(ArmSession::StationSite site)
{
    const bool infra = site == ArmSession::InfraMacRemoved;
    if (site == ArmSession::VifRemoved || site == ArmSession::IdentityReplaced || site == ArmSession::FirmwareChanged)
        withPeer([](auto &p) { p.retainedMi.descriptor.length = 0; });
    txSession.interfaceDown(infra ? ArmSession::StationRejoin : site == ArmSession::FirmwareChanged ?
                            ArmSession::FirmwareRestart : ArmSession::VifRestart);
    if ((!activeTx.live && !activeTx.preparing) || activeTx.reason != Trip::None) return;
    ++txSession.stationSites[site];
    txSession.stationCondition = infra ? ArmSession::Rejoin : ArmSession::InterfaceChange;
    if (infra) withPeer([](auto &p) {
        if (p.report.announced) p.report.infraGraceDeadline = iwx_boot_time_ns()+awdl_air::graceNs;
    });
    endActiveArm(Trip::Station);
}

// Extend a device clock value that was just read onto the arm's 64-bit clock.
bool ItlIwx::extendDeviceClock(uint32_t raw, uint64_t &stamp)
{
    const uint64_t base = activeTx.lastClock;
    const uint32_t delta = raw-uint32_t(base);
    if (delta >= (1u<<31) || base > UINT64_MAX-delta) return false;
    stamp = base+delta;
    return true;
}

bool ItlIwx::nextRootWindow(uint64_t earliest, const awdl_prediction::NativePlan &plan, uint16_t afTu,
                               uint64_t &opening, uint32_t &aw)
{
    awdl_tx::CommonWindow next{};
    if (!activeTx.timeline.next(earliest,plan,afTu,next)) return false;
    opening = next.opening;
    aw = next.firstAw;
    return true;
}

void ItlIwx::endActiveArm(Trip why)
{
    auto &arm = activeTx;
    if (why == Trip::None) return;
    nanScanReset(); // The hold of scans ends with the arm.
    ArmEnd end{};
    end.why = why;
    end.host = iwx_boot_time_ns();
    const auto &trial = arm.coverageTrial;
    end.unproved = arm.owner.rotationUnproved() || (arm.owner.fence.pending &&
        end.host >= trial.txStartedNs && end.host-trial.txStartedNs >= awdl_tx::TxOwner::heldDeadlineNs);
    noteFlushTrip(end);
    judgeDeviceFault(end);
    // A device fault discovered during clean teardown survives the initiating trip.
    if ((!arm.live && !arm.preparing) || arm.reason != Trip::None) return;
    countArmEnd(end);
    withPeer([&](auto &p) { settleReportAtArmEnd(p,end); });
    if (end.rootReportEnds) awdl_peer::wakePeer(*this,end.host,1000);
    releaseArmOwnership(end);
    withPeer([&](auto &p) { clearPeerStateAfterArm(p,end); });
    awdl_peer::wakePeer(*this,arm.tripNs,1);
    if (rxTimer) rxTimer->setTimeoutUS(1);
}

/* The record of an arm that ends for a flush says which rule ended it. */
void ItlIwx::noteFlushTrip(const ArmEnd &end)
{
    auto &arm = activeTx;
    const auto &trial = arm.coverageTrial;
    if (end.why == Trip::Flush) {
        static_assert(unsigned(awdl_tx::FlushCause::Count) == 10, "ten causes");
        const auto &fence = arm.owner.fence;
        ++fNan[kgp_bz::NanTrips];
        fNan[kgp_bz::NanTripFence] = kgp_bz::nanTripFence(fence.pending,fence.requested,fence.answered,fence.matched,fence.recovering,
            fence.heldFlush,fence.doorbell,fence.transportReply,arm.owner.dmaOutstanding(),end.unproved,flushInProgress.command != nullptr,
            privateRx.session);
        fNan[kgp_bz::NanTripElapsedUs] = end.host >= trial.txStartedNs ? (end.host-trial.txStartedNs)/1000 : 0;
        fNan[kgp_bz::NanTripKind] = unsigned(arm.owner.kind);
        for (unsigned i = 0; i < 10; ++i) fNan[kgp_bz::NanTripCauseFirst+i] = arm.owner.flushStats.causes[i];
        nanPublish();
    }
}

/* Whether the device itself is at fault. A device fault ends the session for good; any
 * other end is kept as the cause a later arm may recover from. */
void ItlIwx::judgeDeviceFault(ArmEnd &end)
{
    auto &arm = activeTx;
    const auto &trial = arm.coverageTrial;
    end.deviceFault = end.why == Trip::Firmware || fBzFault || firmwareErrorSeen ||
        (end.why == Trip::UnknownOwner && arm.owner.dmaFault) ||
        ((end.why == Trip::Flush || end.why == Trip::Timeout || end.why == Trip::UnknownOwner) && end.unproved) ||
        (end.why == Trip::Timeout && trial.timing.armFailure.error == ETIMEDOUT && trial.timing.armFailure.id);
    if (txSession.arms && end.deviceFault) txSession.terminal = true;
    if ((arm.live || arm.preparing) && !end.deviceFault) txSession.softTrip = end.why;
    if (txSession.authorized && !end.deviceFault) txSession.causeNs = end.host;
}

/* Counts the end under its cause; only the first end of an arm is counted. */
void ItlIwx::countArmEnd(ArmEnd &end)
{
    auto &arm = activeTx;
    if (end.why == Trip::Scan || end.why == Trip::Roam) end.detail = unsigned(arm.coverageTrial.pauseSource);
    if (end.why == Trip::Flush)
        for (unsigned i=0; i<unsigned(FlushCause::Count); ++i)
            if (arm.owner.flushStats.causes[i]) { end.detail = i+1; break; }
    if (end.why == Trip::Station) ++txSession.stationEnds[txSession.stationCondition];
    ++txSession.armEnds[unsigned(end.why)]; // Count the first retirement only.
}

/* The report to the family at the end of the arm: what the report's owner still has to
 * settle, and which close or withdrawal the end owes. */
void ItlIwx::settleReportAtArmEnd(awdl_peer::Input &p, ArmEnd &end)
{
    p.wide.close(end.host);
    // A root report that is still ours, or a window still open, is settled by the report owner.
    end.rootReportEnds = p.rootReport.current || p.rootReport.phase != awdl_peer::Input::RootReport::None;
    p.report.endStall();
    p.report.unansweredSince = 0;
    p.noteDisableEvent(p.ArmEndEvent+unsigned(end.why),end.host);
    // Keep disarmed events outside both ten-second histograms.
    p.prediction.series.churn.origin = p.report.evidence.rate41.origin = 0;
    end.recoveryWithSync = p.report.liveTripNs && p.syncRequested;
    // Account for an active private confirmation before releasing arm ownership.
    p.report.endDriver(end.why == Trip::Scan || end.why == Trip::Roam ? awdl_report::Evidence::Scan :
        awdl_report::Evidence::Profile,end.host);
    p.report.allowEndWithdrawal = p.report.announced && p.txTrial &&
        (txSession.restart == ArmSession::FirmwareRestart || end.why == Trip::Disarm || end.why == Trip::Channel || end.why == Trip::Firmware || firmwareErrorSeen);
    if (p.report.outstanding && p.shadow.finished && p.report.coveredClose(p.shadow.terminal)) {
        using Report = awdl_report::State;
        p.report.owedEndClose = end.why == Trip::Disarm ? Report::DisarmClose :
            end.why == Trip::Firmware || txSession.restart == ArmSession::FirmwareRestart ?
            Report::FirmwareClose : Report::ArmEndClose;
    }
    continuity.sample(end.host);
    continuity.transition(end.host,nan_continuity::Down,nan_continuity::ArmEnd,p.syncEvidence(end.host));
    p.syncDue = false;
    p.report.finishLiveTrips(end.host);
}

/* Takes the arm out of service: its timers, the data intake, the session, the owner of
 * the frames, and the device time of the end. */
void ItlIwx::releaseArmOwnership(const ArmEnd &end)
{
    auto &arm = activeTx;
    arm.event(iwx_boot_time_ns(),ActiveTx::ArmTrip,unsigned(end.why),end.detail);
    if (end.why == Trip::Scan) arm.coverageTrial.scanSource = arm.coverageTrial.pauseSource;
    if (end.why == Trip::Roam) arm.coverageTrial.scanSource = ScanSource::Roam;
    if (tickTimer) tickTimer->cancelTimeout();
    arm.coverageTrial.tickDueNs = 0;
    // Close first, release pending credits one at a time.
    drainDataIntake(true);
    retireSessionAtArmEnd(end.why);
    arm.live = arm.preparing = false;
    arm.pause.finish(iwx_boot_time_ns());
    arm.reason = end.why;
    txSession.needsEnd = privateRx.session != 0;
    arm.owner.revoke(end.why,true);
    arm.tripNs = iwx_boot_time_ns();
    if (fBzFault) arm.tripGP2 = arm.lastClock;
    else {
    if (!arm.lastClock) {
        uint32_t raw, uncertainty;
        if (rxClock(raw,uncertainty)) arm.lastClock = raw;
    }
    readExtendedGP2(arm.lastClock,arm.tripGP2);
    }
    if (txTimer) txTimer->cancelTimeout();
    privateRx.closing = true;
    if (!privateRx.latch) privateRx.latch = RxDisabled;
}

/* What the peer input held for this arm ends with it: the relock, the root role, the
 * service offer, waiting master indications and the active follower. */
void ItlIwx::clearPeerStateAfterArm(awdl_peer::Input &p, const ArmEnd &end)
{
    auto &arm = activeTx;
    txSession.budgetAtTrip = p.rearm.used;
    // A watchdog may retire an unconfirmed report while SET 117 is still current.
    txSession.awaitFamilyEnable = p.report.evidence.reason == awdl_report::FamilySilent &&
        !end.recoveryWithSync;
    if (end.why == Trip::Scan || end.why == Trip::Roam)
        p.report.requestWithdrawal(awdl_report::WithdrawCause::Scan);
    if (txSession.clean(end.why) && p.report.outstanding && !p.report.evidence.reason)
        p.report.trip(awdl_report::Station);
    if (txSession.clean(end.why) && awdl_report::recoverable(p.report.evidence.reason)) p.rearm.tracking = true;
    p.mi.invalidate();
    p.lostNs = 0;
    memset(p.previousRoot,0,sizeof(p.previousRoot));
    p.scanHold = false;
    p.relock.finish(arm.tripNs,false);
    p.relock.heldReport = p.relock.skipPending = false;
    p.relock.serving = Mode::Idle;
    p.prediction.airManaged = p.nativeDataGate = false;
    p.profile.attemptInterval(arm.tripNs,false);
    p.profile.endInterval(arm.tripNs);
    // The root role belongs to one arm and ends with it.
    p.clearRootRole(awdl_peer::Input::FamilyRootRole::ArmEnded,arm.tripNs);
    // A replacement arm must establish its own service offer.
    p.retireService151();
    p.sampleBridge(arm.tripNs,false);
    p.clearDeferredMi(p.Dropped);
    // A master indication kept from a pause belongs to this arm and ends with it.
    p.clearPausedMi(p.PausedDropped);
    p.finishMiWait(arm.tripNs);
    p.shadow.timeFollowing(nullptr,arm.tripNs);
    p.stale = {};
    p.report.evidence.wait151.finish(arm.tripNs); // Close an interrupted 151 wait.
    p.takeoverHold.clear(arm.tripNs); // End the arm-scoped PSF/MIF witness.
    p.air.retire(arm.tripNs);
    p.txPaused = p.txTrial = false;
    p.report.armEnded();
    p.report.invalidate(awdl_report::WithdrawCause::PeerBreaker);
}

RxStreams ItlIwx::deviceRxStreams()
{
    return {unsigned(iwx_num_of_ant(com.sc_nvm.valid_rx_ant)),
            unsigned(iwx_num_of_ant(iwx_fw_valid_rx_ant(&com))),com.sc_ic.ic_sup_mcs};
}

// Extend GP2 independently of the currently locked sender.
bool ItlIwx::advanceArmClock(uint32_t raw, uint64_t &now)
{
    auto &arm = activeTx;
    const uint64_t host = iwx_boot_time_ns();
    if (!arm.timeline.valid) {
        uint16_t seed;
        read_random(&seed,sizeof(seed));
        arm.timeline.start(raw,seed);
        arm.lastClock = raw;
    }
    const uint32_t elapsed = raw-uint32_t(arm.lastClock);
    if (elapsed >= (1u<<31) || (arm.clockSampleNs && host-arm.clockSampleNs >= (1ull<<31)*1000) ||
        arm.lastClock > UINT64_MAX-elapsed) return false;
    arm.clockSampleNs = host;
    now = arm.lastClock += elapsed;
    return true;
}

void ItlIwx::updateArmMode()
{
    auto &arm = activeTx;
    ModeChoice choice{};
    choice.deferForFence = !arm.pause.active() && arm.owner.fence.pending;
    choice.host = iwx_boot_time_ns();
    // Sample the obligation under the same peer lock as the transition.
    withPeer([&](auto &p) {
        judgeRelock(p,choice);
        chooseArmMode(p,choice);
    });
    if (choice.terminal != Trip::None) endActiveArm(choice.terminal);
    // Without a role nothing else wakes the report often enough (AwdlPeerInput.hpp, noRoleState()).
    else if (choice.noRole) awdl_peer::wakePeer(*this,choice.host,20000);
    if ((choice.skipped || (choice.wanted == Mode::Relocking && arm.mode != choice.wanted)) && !pauseForRelock(choice)) return;
    if (choice.wanted == arm.mode) return;
    if (choice.deferForFence) {
        if (txTimer && !arm.owner.fence.requested) activeTx.timerResult(txTimer->setTimeoutUS(1));
        return;
    }
    switchArmMode(choice);
}

/* A relock that is running ends here when the arm's state no longer carries it, and
 * ends the arm when the lock is lost for good. */
void ItlIwx::judgeRelock(awdl_peer::Input &p, ModeChoice &choice)
{
    p.prediction.expire(iwx_boot_time_ns());
    p.checkRelock(choice.host);
    auto &relock = p.relock;
    if (relock.since && !p.scanHold) {
        if (p.demandTrip) choice.terminal = Trip::Demand;
        else if (p.reason != awdl_peer::Armed || p.generation != relock.lifetime || p.syncEpoch != relock.epoch) {
            relock.finish(choice.host,false);
            relock.heldReport = false;
        }
        else if (p.report.withdraw || p.report.evidence.reason || relock.flapLimit || relock.due(choice.host)) {
            choice.terminal = Trip::LockLost;
            if (relock.flapLimit) choice.cause = ModeCause::FlapLimit;
            else if (relock.due(choice.host)) { ++relock.expired; choice.cause = ModeCause::RelockExpired; }
            else choice.cause = ModeCause::ReportTrip;
            if (!p.report.evidence.reason) p.report.trip(awdl_report::LockLost);
        }
    }
}

/* Chooses the mode from the family's current state, and tells the continuity record
 * and the silence record why. A flush that is pending defers the change. */
void ItlIwx::chooseArmMode(awdl_peer::Input &p, ModeChoice &choice)
{
    auto &arm = activeTx;
    auto &relock = p.relock;
    arm.coverageTrial.follower = {p.report.evidence.confirmed,p.report.withdraw,
        unsigned(p.report.evidence.reason),p.follows()};
    // The root role is recomputed from the family's current template on every pass.
    // Measure from publication, never from a role change.
    static_assert(LocalTimeline::eawUs*1000ull==nan_continuity::eaw,"AWDL clock");
    continuity.sample(choice.host);
    p.syncDue = continuity.urgent(choice.host);
    // Only count guaranteed listening slots.
    p.air.listen(nanPlan.slots());
    // A real-time peer is held: the family's election alone names the root (AwdlAirElection.hpp).
    p.air.familyKeepsRoot = p.realTime.held;
    // While the family sets that peer up, the Mac stands alone and reports its own windows.
    p.air.standAlone = p.realTime.windowsWanted(choice.host);
    // A trial (startFollows). The family can go on following the peer's own root; the Mac,
    // alone, then has a root's mode and no template of a root, sends no sync frame and
    // little data, and the stream ends after 8 s.
    // With the trial the Mac keeps a master whose root is the one the family names.
    if (startFollows && p.air.standAlone && p.air.following() && p.air.familyNamesOther &&
        awdl_air::same(p.air.master.a.root,p.air.familyNamedRoot)) {
        p.air.standAlone = false;
        ++startFollowKept;
    }
    startWaitsNow = p.realTime.startWanted(iwx_boot_time_ns());
    realTimeHeldNow = p.realTime.held;
    if (p.air.standAlone && p.air.following()) p.releaseFollowingMaster(choice.host);
    const auto prior = p.syncEvidence(choice.host);
    const bool expired = p.recoverSync(choice.host);
    p.refreshRootRole(choice.host);
    if (choice.terminal == Trip::None && !arm.pause.active()) choice.wanted = p.txMode(&arm.rootBlocks,&choice.cause);

    choice.announced = p.reportAnnounced();
    choice.skipped = relock.skipPending;
    relock.skipPending = false;
    choice.deferForFence = choice.deferForFence && !choice.skipped && choice.wanted != Mode::Relocking && choice.terminal == Trip::None;
    if (!choice.deferForFence) relock.serving = choice.wanted;
    if (!choice.deferForFence) {
        const bool waiting = (p.report.liveTripNs || p.report.familyWaitDue(choice.host)) &&
            choice.wanted!=Mode::Root && !p.mayBridge(choice.host) && !p.silentPresence(choice.host);
        const auto next = waiting && !p.syncDue ? nan_continuity::Recovery : unsigned(choice.wanted);
        // Normal expiry can precede this pass, or a fence can defer it.
        const auto losses=p.air.staleByListen+p.air.staleByTime;
        const bool lost=expired || (continuity.reportedLosses!=losses &&
            continuity.role==nan_continuity::Follower && next!=nan_continuity::Follower);
        continuity.reportedLosses=losses;
        const auto why = lost ? nan_continuity::StaleMaster :
            next==nan_continuity::Recovery ? (p.report.liveTripNs ? nan_continuity::ReportTrip : nan_continuity::FamilyWait) :
            continuity.role==nan_continuity::Recovery ? (p.syncDue ? nan_continuity::Deadline : nan_continuity::Resumed) :
            nan_continuity::ModeChange;
        continuity.transition(choice.host,next,why,expired ? prior : p.syncEvidence(choice.host),unsigned(choice.wanted),unsigned(choice.cause));
    }
    if (choice.wanted == Mode::Idle && arm.mode == Mode::Relocking && !relock.since) choice.cause = ModeCause::RelockWindow;
    // Name what kept us out of both roles. Observe only.
    const bool roleWasAsked = choice.terminal == Trip::None && !arm.pause.active();
    if (choice.wanted == Mode::Idle && startWaitsNow) {
        ++startIdle;
        startIdleTerms |= roleWasAsked ? p.idleTermsMissing() : 0x80000000u;
    }
    if (choice.wanted == Mode::Idle)
        nanSilence.idleChosen(roleWasAsked ? p.idleTermsMissing() :
                              nan_silence::idleBit(nan_silence::IdleTerm::ArmPausedOrEnding));
    choice.locks = {p.generation,p.report.window.lock,p.prediction.series.locks};
    choice.noRole = p.sampleNoRole(choice.host) && p.rootReport.noRoleDue;
}

/* Stops what is reserved before a relock or a skipped window. False: the pause could
 * not be timed and the arm ended. */
bool ItlIwx::pauseForRelock(const ModeChoice &choice)
{
    auto &arm = activeTx;
    if (choice.skipped) arm.owner.cancelReservation();
    else arm.owner.pause();
    arm.followerGrantMask = 0;
    arm.coverageTrial.declines.discard();
    arm.coverageTrial.advertised = {};
    if (arm.owner.fence.pending && !arm.owner.fence.requested &&
        (!txTimer || activeTx.timerResult(txTimer->setTimeoutUS(1)) != kIOReturnSuccess)) {
        endActiveArm(arm.owner.failFlush(FlushCause::PauseTimer));
        return false;
    }
    awdl_peer::wakePeer(*this,choice.host,1);
    return true;
}

/* Enters the chosen mode and logs the change with its cause. */
void ItlIwx::switchArmMode(const ModeChoice &choice)
{
    auto &arm = activeTx;
    if (arm.coverageTrial.coverage.up) {
        arm.rootGrant.phase = awdl_shadow::Idle;
        arm.coverageTrial.advertised = {};
    }
    arm.mode = choice.wanted;
    // An active role must wait for the full map.
    if (nanPlan.roleChanged(nanTimingRole(),choice.host/1000)) iwx_add_task(&com,systq,&nanPlanTask);
    ++arm.switches;
    arm.modeLog[(arm.switches-1)%nitems(arm.modeLog)] = {arm.switches,iwx_boot_time_ns(),unsigned(choice.wanted)};
    arm.modeLocks[(arm.switches-1)%nitems(arm.modeLocks)] = choice.locks;
    const auto index = (arm.switches-1)%nitems(arm.modeLog);
    arm.coverageTrial.causes[index] = choice.cause;
    arm.coverageTrial.announced[index] = choice.announced;
    // A grant already owned by firmware must reach END before a new ADD.
    if (arm.rootGrant.phase != awdl_shadow::Idle) arm.rootGrant.planReplaced = true;
}

// Bind the root window to the SET 116 revision at grant selection.
bool ItlIwx::requestRootWindow(uint64_t host, bool &issue)
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    if (!arm.live) return false;
    if (arm.mode != Mode::Root) {
        bool probe = false;
        if (arm.pause.active()) withPeer([&](auto &p) { probe = p.txMode() == Mode::Root; });
        if (!probe) return false;
    }
    auto &rootGrant = arm.rootGrant;
    // Openings given up count for a stretch of time (awdl_switch::OpeningLimit).
    if (rx.sparseRequests() >= 600 || rx.windowsRetired || rxOpenings.givenUpTooOften(host) ||
        host-rx.phaseStart < 10*rxSecond || host-rx.lastStart < rxSecond || arm.owner.fence.pending)
        return true;
    uint32_t raw, readUs;
    uint64_t now;
    if (!rxClock(raw,readUs) || !advanceArmClock(raw,now)) return true;
    withPeer([&](auto &p) {
        const auto *sync = p.report.sync;
        const bool zeroAf = p.timingRevision && !sync[0] && sync[1] == 16 &&
            sync[2] == 16 && sync[3] == 16 && !sync[4];
        if (p.txMode() != Mode::Root || p.reason != awdl_peer::Armed || p.demandTrip ||
            !p.nativeEnabled || !p.nativePresence || (!p.nativeTiming && !zeroAf) ||
            !awdlChannels.freshConcurrent44() || !rxShadowChannel()) return;
        const auto &plan = p.prediction.series.nativePlan;
        CommonWindow w;
        const auto af = p.report.sync[4];
        // The slot index depends only on AW. Validate the full 32-bit AF before ADD.
        if (!arm.timeline.next(now+awdl_shadow::guard,plan,uint16_t(af),w)) return;
        const uint64_t ahead = w.opening-now;
        if (ahead > 40*tu) {
            rx.nextTickMS = unsigned((ahead-40*tu)/1000)+1;
            return;
        }
        p.shadow.closeAccounting(host-rx.requestTime >= 500000000);
        if (p.shadow.phase == awdl_shadow::Planned) p.shadow.finish(awdl_shadow::Interrupted);
        if (p.shadow.phase != awdl_shadow::Idle) return;
        // A full chained TX ledger cannot consume a pause's probe budget.
        arm.rootWindowRoom();
        const bool recordWindow = arm.rootWindowsUsed < nitems(arm.rootWindows);
        if (!recordWindow && !arm.pause.active()) return;
        if (arm.rootWindowsUsed && arm.rootWindows[arm.rootWindowsUsed-1].opening == w.opening) return;
        rootGrant = {};
        rootGrant.timingRevision = p.timingRevision;
        rootGrant.w.opening = w.opening;
        rootGrant.w.closing = w.opening+16*tu;
        rootGrant.w.request = now;
        rootGrant.w.target = w.firstAw;
        rootGrant.w.nativeChannel = awdl_link::channel();
        rootGrant.w.nativeSlot = plan.slot(w.firstAw);
        rootGrant.mask = servedSlots(plan);
        rootGrant.audit.stride = p.shadow.series.beaconStride;
        rootGrant.audit.intervalTU = p.shadow.series.beaconIntervalTU;
        if (p.shadow.havePrevious)
            rootGrant.audit.add(p.shadow.previous,uint32_t(rootGrant.w.opening),uint32_t(rootGrant.w.closing));
        if (arm.pause.active())
            arm.coverageTrial.beacons.witness(rootGrant.audit,uint32_t(w.opening),uint32_t(rootGrant.w.closing));
        if (recordWindow) arm.rootWindows[arm.rootWindowsUsed++] = {w.opening,w.firstAw,rootGrant.w.nativeSlot,rootGrant.mask,0,0};
        // A refused TX period does not cancel an otherwise qualified RX grant.
        rootGrant.afAllowed = arm.rootPrefix.acceptAf(af);
        if (!p.nativeTiming) {
            ++arm.rootSkips;
            return;
        }
        rootGrant.phase = awdl_shadow::Requested;
        issue = true;
    });
    return true;
}

// Independent station beacon witnesses bind GP2 to sniffer time even without a phone root.
void ItlIwx::recordBeaconAnchor(const awdl_shadow::Beacon &b)
{
    auto &arm = activeTx;
    if (!arm.live || !arm.timeline.valid) return;
    auto &rootGrant = arm.rootGrant;
    if (rootGrant.phase != awdl_shadow::Idle) rootGrant.audit.add(b,uint32_t(rootGrant.w.opening),uint32_t(rootGrant.w.closing));
    const int32_t delta = int32_t(b.gp2-uint32_t(arm.lastClock));
    if (delta < -2000000 || delta > 2000000 || (delta<0 && arm.lastClock<uint32_t(-delta))) return;
    // The RX classifier already matched the station AP on primary 44.
    arm.coverageTrial.beacons.observe(b);
    const uint64_t stamp = arm.lastClock+delta;
    if (arm.beaconCount && stamp <= arm.beaconAnchors[arm.beaconCount-1][0]+250000) return;
    if (arm.beaconCount == nitems(arm.beaconAnchors)) return;
    auto &point = arm.beaconAnchors[arm.beaconCount++];
    point[0] = stamp;
    point[1] = b.tsf;
    point[2] = b.sequence;
}

void ItlIwx::serviceArmAtOpening(const uint8_t *bssid)
{
    auto &arm = activeTx;
    if (!arm.live || !txTimer) return;
    memcpy(arm.bssid,bssid,6);
    serviceArm();
}

void ItlIwx::recordFenceInRow()
{
    auto &arm = activeTx;
    const auto &fence = arm.owner.fence;
    if (fence.owner.epoch != arm.epoch || fence.owner.index >= arm.attempts) return;
    auto &row = arm.rows[fence.owner.index];
    row.request = fence.request;
    row.published = fence.published;
    row.response = fence.response;
    row.completion = fence.completed;
    row.status = fence.status;
}

// Sample the peer's EAW before any busy,
// fence, mode or coverage return. Only the worker counts as a visit.
void ItlIwx::nanBlockVisit()
{
    auto &arm = activeTx;
    const auto host = iwx_boot_time_ns();
    if (!blockTimer || host < blockDueNs || !nanRouteCarries(nanPeerAddress)) return;
    blockDueNs = 0;
    nanBlock.gate.tick(nanBlock.log,host/1000);
    uint32_t raw, uncertainty;
    if (!rxClock(raw,uncertainty)) return;
    unsigned delay = 20000;
    withPeer([&](auto &p) {
        const auto *t = p.air.heardTrack(nanPeerAddress,host);
        if (!t || !t->a.channelsKnown) return;
        const auto i = t->timelineSlot(raw,host);
        if (i >= 16) return;
        delay = awdl_air::slotUs-t->intoSlot(raw);
        nanBlock.advertised(t->seen,t->declared);
        nanBlock.observe(*t,raw,host,nanLinkWide);
        auto &visits = nanBlock.visits;
        if (visits.kind == nan_block::Outside || visits.result == nan_block::Filled) return;
        bool queued = false;
        for (unsigned j=0; j<dataQueue.depth && !queued; ++j)
            queued = nanRouteCarries(dataSlots[dataQueue.at(j).packet].raw);
        const auto left = t->windowWith(visits.kind==nan_block::Own ? visits.last.own : visits.last.other,raw,host,true);
        const auto &rx = privateRx;
        visits.visit(nanBlock.log,
            visits.kind==nan_block::Other && nanBlock.gate.resume ? nan_block::Gated :
            visits.kind==nan_block::Other && (!nanRouteVht || nanRouteStep!=1) ? nan_block::Narrow :
            arm.owner.fence.pending ? nan_block::Fence :
            rx.session!=2 || rx.windowsRetired || rx.busy || arm.pause.active() ||
            !arm.coverageTrial.coverage.up || !rxHealthy() ? nan_block::Coverage :
            !queued ? nan_block::Empty :
            left <= 1000+flushMarginUs+flushFallbackUs+TxOwner::minCompletionUs ?
                nan_block::Late : nan_block::Admission);
    });
    blockDueNs = host+uint64_t(delay)*1000;
    if (arm.timerResult(blockTimer->wakeAtTime(kIOTimeOptionsWithLeeway,blockDueNs,0)) != kIOReturnSuccess)
        blockDueNs = 0; // the coverage pulse retries
}

void ItlIwx::serviceArm()
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    if (!beginArmPass()) return;
    if (!armHealthAllowsPass()) return;
    auto &owner = arm.owner;
    withPeer([&](auto &) { owner.beginDrain(iwx_boot_time_ns(),dataQueue.depth != 0); });
    bool continueData = false;
    arm.serviceExit = ActiveTx::Fence;
    if (owner.fence.pending) {
        continueData = serviceHeldFence();
        if (!continueData) return;
    }
    // Service outstanding fences first. Only the gated worker can
    // consume, and a pass must not delay a flush by walking new input.
    drainDataIntake(false);
    if (!servicePeerStationsInPass()) return;
    if (arm.syncDisabled) return;
    if (!waitOutPauseSettleAndDrain()) return;
    arm.serviceExit = ActiveTx::ModeCheck;
    updateArmMode();
    // A change of clock revokes the lease before the next TX.
    if (nanX.open && (nanTimingRole()!=nanX.role || !nanX.serving(iwx_boot_time_ns()/1000))) {
        nanX.cancel(nanTimingRole()!=nanX.role ? nanXAt(8,nan_probe::Clock) : nan_probe::Stale);
        if (!nanPeerTaskBusy) iwx_add_task(&com,systq,&nanPeerTask);
    }
    if (!arm.live) return;
    const bool continuous = arm.coverageTrial.coverage.up;
    if (!serveReportRecovery(continuous)) return;
    if (continuous && !pollWhileCovered()) return;
    using R = awdl_session::WindowReject;
    if (arm.mode == Mode::Relocking) {
        qualifyLocalTimeline(continuous);
        updateArmMode();
        // Relocking owes no sync. Keep the unicast window and final gates.
        if (arm.mode == Mode::Relocking) sendUnicastWithoutSync();
        return;
    }
    if (arm.mode == Mode::Idle) {
        arm.serviceExit = ActiveTx::IdleService;
        // We send no sync frame while idle. Queued unicast data still goes out.
        sendUnicastWithoutSync();
        return;
    }
    if (!nanPlan.canBuild()) {
        if (nanPlan.walking()) iwx_add_task(&com,systq,&nanPlanTask);
        ++nanPlan.publish.services;
        ++nanPlan.publish.refused[nanPlan.whyNoBuild()];
        return;
    }
    // Every path below evaluates a real admission predicate, even on rejection.
    arm.windowNs = arm.serviceNs;
    arm.serviceExit = ActiveTx::Admission;
    if (rx.session != 2) { rejectSyncWindow(continuous,R::Session); return; }
    if (rx.windowsRetired) { rejectSyncWindow(continuous,R::Retired); return; }
    if (rx.busy) { rejectSyncWindow(continuous,R::Busy); return; }
    ArmPass pass{};
    pass.continuous = continuous;
    pass.continueData = continueData;
    // Anchor both dispatch timers to the GP2 read, before planning.
    pass.sampleTime = mach_absolute_time();
    if (!rxClock(pass.raw,pass.uncertainty)) { rejectSyncWindow(continuous,R::ClockRead); return; }
    // Both frame types enter the same reservation and completion path.
    pass.charge = ofdm6(maxPsfBytes(arm.mode),0);
    pass.local = arm.mode == Mode::Root;
    if (!advanceArmClock(pass.raw,pass.now)) { rejectSyncWindow(continuous,R::ClockEpoch); return; }
    if (pass.continuous && nanX.open && !nanX.pending && serveXInterval(pass)) return;
    withPeer([&](auto &p) { planSyncFrame(p,pass); });
    if (pass.reserved) submitSyncFrame(pass);
    if ((!pass.reserved || pass.syncRefusedAfterReserve) && pass.trip == Trip::None && pass.continuous && sendDataAfterSync(pass)) return;
    if (!owner.fence.pending && nanX.open && !nanX.pending) {
        const auto due = nanX.plan.untilX(nanX.clock.at(uint32_t(pass.now)));
        if (due && ((pass.next && due<pass.next) || (!pass.next && due<20000))) pass.next = due;
    }
    tripArm(pass.trip);
    if (arm.live && !arm.pause.active() && pass.next) {
        // On Tahoe x86_64 Mach ticks are ns. A fresh GP2 read still gates dispatch.
        if (activeTx.timerResult(txTimer->wakeAtTime(kIOTimeOptionsWithLeeway,pass.sampleTime+pass.next*1000,0)) != kIOReturnSuccess)
            tripArm(owner.failFlush(FlushCause::NextTimer));
    }
    // Independent watchdog can expire the grant while the flush sender sleeps.
    if (arm.live && owner.fence.pending && rxTimer) rxTimer->setTimeoutMS(1);
}

/* Hands the reserved sync frame to the device: the owner calls back at the moment of
 * dispatch, the frame is built for that moment and published. Then the pass records what
 * was sent, or why nothing was. */
void ItlIwx::submitSyncFrame(ArmPass &pass)
{
    auto &arm = activeTx;
    auto &owner = arm.owner;
    uint64_t dispatch = pass.now;
    const bool read = readExtendedGP2(pass.now,dispatch);
    const auto lateBefore = owner.lateSubmissions;
    owner.publicationRefusal = RootBlock::Count;
    // Named before the device has it, so that its end is known whenever it comes.
    if (pass.mif && pass.start) {
        arm.startOut = true;
        arm.startIndex = pass.token.index;
    }
    const bool submitted = owner.submit(pass.token,dispatch,[&](uint64_t stamp) {
        bool built = false;
        withPeer([&](auto &p) { built = buildSyncFrame(p,pass,stamp,read); });
        return built && publishTxFrame(pass.token,pass.admitted.publicationDeadline(stamp),stamp,pass.revision,pass.observation);
    });
    if (pass.mif && pass.start) {
        awdl_realtime::Note note;
        if (!submitted) arm.startOut = false;
        else withPeer([&](auto &p) { note = p.realTime.startHandedOver(iwx_boot_time_ns(),pass.miSize,pass.startSerial); });
        if (note.kept) diagnosticsNote(diagnostics::Journal::RealTimeSetupAsked,note.first,note.second);
    }
    if (submitted) noteSyncFrameSent(pass,dispatch);
    else noteSyncFrameRefused(pass,dispatch,lateBefore);
}

/* Builds the sync frame for the dispatch time `stamp` into arm.frame. The family state is
 * checked against the one the plan was made in; `read` says whether the device clock
 * could be read for the dispatch. False: no frame; the cause is counted where it arose. */
bool ItlIwx::buildSyncFrame(awdl_peer::Input &p, ArmPass &pass, uint64_t stamp, bool read)
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    bool built = false;
    const auto &shadow = p.shadow;
    const auto &anchor = p.prediction.last;
    if (!read || p.txMode() != arm.mode || p.demandTrip || p.generation != pass.revision.generation ||
        p.syncEpoch != pass.revision.epoch || p.txRevision != pass.revision.replacement ||
        (!pass.local && (p.prediction.observedNs != pass.observation ||
                    (pass.continuous ?
                     !p.presenceSlots(pass.row.target,iwx_boot_time_ns()) :
                    (!p.report.outstanding || shadow.w.opening+pass.rootRx-shadow.rx != pass.row.opening)
                    )
                    ))) {
        if (pass.mif) ++arm.mi.skips[unsigned(awdl_mif::Skip::StaleTemplate)];
        return false;
    }
    FamilySchedule family{pass.revision,&p.prediction.series.nativePlan,p.report.sync,p.presenceWords};
    family.plan = &p.txPlan(iwx_boot_time_ns());
    if (includeHt) family.streams = deviceRxStreams();
    Template151 bytes{p.supplement,p.supplementSize,pass.revision};
    // Project TLV 5 from the current family election during a 225/151 race.
    // The saved 151 and its revision stay owned by the setter.
    uint8_t miSupplement[sizeof(p.supplement)];
    // SET 225 and private publication use one projection.
    // As root we publish the family's own template unchanged. As follower the
    // election entry is projected onto the tree we follow.
    bytes = pass.local ? (pass.start ? p.rootTxBuilt(iwx_boot_time_ns(),miSupplement) : p.root151()) : p.projected151(iwx_boot_time_ns(),miSupplement,true);
    if (pass.local) family.plan = &p.prediction.series.nativePlan;
    if (!bytes.size) {
        // A root build with nothing to build from must never pass unnoticed.
        if (pass.local) ++p.familyRoot.buildsWithoutTemplate;
        return false;
    }
    Launch launch{};
    launch.revision = pass.revision;
    launch.slotTiming = pass.mif;
    launch.measuredPresence = pass.continuous && !pass.local && !p.txSlots(pass.row.target,iwx_boot_time_ns());
    if (launch.measuredPresence) family.plan = &p.prediction.series.nativePlan;
    launch.sequence = arm.totalAttempts() % 4096;
    launch.timing = Timing::DispatchLocal;
    launch.dispatch = stamp;
    memcpy(launch.local.bytes,rx.vif,6);
    memcpy(launch.root.bytes,anchor.root,6);
    memcpy(launch.bssid.bytes,arm.bssid,6);
    CommonWindow own;
    if (!arm.timeline.window(stamp,p.report.sync[4],own)) return false;
    pass.roleRow.localAw = uint16_t(own.firstAw+(stamp-own.opening)/LocalTimeline::awUs);
    built = pass.local ? buildRootSyncFrame(p,pass,stamp,family,bytes,launch) : buildFollowerSyncFrame(p,pass,family,bytes,launch);
    built = fitPlanIntoSyncFrame(p,pass,built);
    if (pass.mif) built = finishMasterIndication(p,pass,built,family,launch);
    if (built && pass.local) built = stampRootCounter(p,own.opening,pass.start);
    return built;
}

/* The root's frame, from our own timeline and the family's own template. */
bool ItlIwx::buildRootSyncFrame(awdl_peer::Input &p, ArmPass &pass, uint64_t stamp, awdl_tx::FamilySchedule &family,
                                awdl_tx::Template151 &bytes, awdl_tx::Launch &launch)
{
    auto &arm = activeTx;
    bool built = false;
    // Snapshot the operating primary and regulatory evidence at dispatch.
    const uint8_t primary = awdlStationPrimary();
    // Beside 44 our frames leave on 44, in the sessions of the private link.
    const bool away = arm.coverageTrial.channelSwitch.linked && awdl_switch::away(primary);
    const uint8_t air = away ? uint8_t(awdl_link::channel()) : primary;
    RootChannels channels{air,air,awdlChannels.freshConcurrent44()};
    if (away) {
        // The sequence names 44 in the slots in which the radio is there: not
        // in those of the plan that the station keeps, and also in those the
        // radio joins to a lone slot of the plan.
        const uint16_t plan = family.plan ? servedSlots(*family.plan) : 0;
        uint16_t radio = awdl_switch::visitSlots(plan);
        // While unicast data waits the radio is also in
        // the slots of the family's long form, and the frame names them.
        {
            auto &beside = arm.coverageTrial.channelSwitch;
            radio |= beside.presence.decide(radio,iwx_boot_time_ns(),dataQueue.depth != 0,arm.mode == Mode::Root,
                beside.counters.toPeer[awdl_switch::Counters::DataAcked],
                beside.counters.stationFailed+beside.backoff.failures());
        }
        channels.absent = plan & ~radio;
        channels.radioOn44 = radio & ~plan;
        arm.coverageTrial.channelSwitch.advertised44 = radio;
        arm.coverageTrial.channelSwitch.advertisedPlan44 = plan;
    }
    // Under a live coverage session the radio is on 44 in every slot.
    else if (pass.continuous && arm.coverageTrial.coverage.live(stamp)) channels.radioOn44 = UINT16_MAX;
    built = buildRoot(&nativeRootFormat,channels,arm.timeline,family,bytes,launch,
                      arm.frame,arm.rootPrefix) == RootRefusal::Ok;
    // A builder refusal after reservation is its own TX-block cause.
    if (!built) p.silence.noteBuildRefusal(p.silence.rootBuildBin);
    return built;
}

/* The follower's frame, projected onto the tree we follow from the lock on its root. */
bool ItlIwx::buildFollowerSyncFrame(awdl_peer::Input &p, ArmPass &pass, awdl_tx::FamilySchedule &family,
                                    awdl_tx::Template151 &bytes, awdl_tx::Launch &launch)
{
    auto &arm = activeTx;
    const auto &shadow = p.shadow;
    const auto &anchor = p.prediction.last;
    bool built = false;
    const auto lock =
        (p.announcedPresence() || p.silentPresence(iwx_boot_time_ns())) ? p.prediction.series.locks :
        p.confirmedContext() ? p.confirmed.lock :
        shadow.lock;
    RootProfile root{pass.revision,pass.rootRx,lock,anchor.sequence,
        {p.syncProfile,sizeof(p.syncProfile)},{p.sequenceProfile,sizeof(p.sequenceProfile)}};
    built = buildFromLock(p.prediction,root,family,bytes,launch,pass.roleRow.mask,arm.frame,arm.prefix) == Prefix::Ok;
    // Beside 44 the follower's sequence names 44 where the radio is, as the
    // root's does, from the plan that the frame was built with.
    if (built && arm.coverageTrial.channelSwitch.linked && awdl_switch::away(awdlStationPrimary())) {
        auto &away = arm.coverageTrial.channelSwitch;
        away.advertisedPlan44 = slotsOn44(arm.frame.bytes+PrefixCounts::channelEntries);
        away.advertised44 = awdl_switch::visitSlots(away.advertisedPlan44);
        // While unicast data waits the radio is also in
        // those slots of the family's long form that the master's own
        // sequence holds on 44, and the frame names them.
        {
            const auto nowNs = iwx_boot_time_ns();
            away.advertised44 |= away.presence.decide(away.advertised44,nowNs,dataQueue.depth != 0,
                arm.mode == Mode::Follower,away.counters.toPeer[awdl_switch::Counters::DataAcked],
                away.counters.stationFailed+away.backoff.failures(),away.presence.followerLimit(nowNs),true);
        }
        nameSlots(arm.frame.bytes+PrefixCounts::channelEntries,away.advertised44);
    }
    // Name the refusing prefix predicate in the TX-block accounting.
    if (!built) p.silence.noteBuildRefusal(unsigned(arm.prefix.lastRefusal));
    return built;
}

/* Where both builders meet: writes the channel sequence the NAN plan and an open X link
 * allow, and checks that the frame names the window it was planned for. */
bool ItlIwx::fitPlanIntoSyncFrame(awdl_peer::Input &p, ArmPass &pass, bool built)
{
    auto &arm = activeTx;
    // Project both baseline encodings.
    // Only the complete proven plan below may overlay X.
    if (built) nan_service::Plan::baseline(arm.frame.bytes+PrefixCounts::channelEntries,arm.frame.bytes+82);
    // Both builders converge here, before X.
    if (!nanPlan.canBuild()) built=false;
    if (built && nanPlan.log.kind!=nan_plan::Shape::Full) {
        arm.coverageTrial.channelSwitch.advertised44=nanPlan.slots();
        nan_plan::advertise(nanPlan.log.advertised,arm.frame.bytes+PrefixCounts::channelEntries,arm.frame.bytes+82);
    }
    if (built && nanX.open && !nanX.pending) {
        nanX.cancel(nanXCheck(p,iwx_boot_time_ns()/1000));
        if (!nanX.pending) {
            const auto plan = returns.gate.proven(nanX,iwx_boot_time_ns()/1000);
            plan.advertise(arm.frame.bytes+PrefixCounts::channelEntries,arm.frame.bytes+82);
        }
        else if (!nanPeerTaskBusy) iwx_add_task(&com,systq,&nanPeerTask);
    }
    if (built) {
        const auto aw = awdl_prediction::u16(arm.frame.bytes+43+29);
        built = (pass.mif ? aw-aw%4 : aw) == pass.row.target;
    }
    return built;
}

/* A master indication gets its tail: the service part the family set, with the election
 * entry stated as the sync frame states it. */
bool ItlIwx::finishMasterIndication(awdl_peer::Input &p, ArmPass &pass, bool built, awdl_tx::FamilySchedule &family, awdl_tx::Launch &launch)
{
    auto &arm = activeTx;
    if (!built) { ++arm.mi.builds[unsigned(awdl_mif::BuildMi::Prefix)]; return false; }
    if (p.mi.serial != arm.miSerial || !p.mi.current(p.txMi151(iwx_boot_time_ns()),p.miLock(iwx_boot_time_ns()))) {
        ++arm.mi.skips[unsigned(awdl_mif::Skip::StaleTemplate)];
        return false;
    }
    // The family's fields for its real-time peer, if the plan was made with them and they
    // still wait (AwdlRealTimePeer.hpp).
    if (pass.start && (!p.realTime.startWanted(iwx_boot_time_ns()) || p.realTime.start.serial != pass.startSerial)) {
        ++arm.mi.skips[unsigned(awdl_mif::Skip::StaleTemplate)];
        return false;
    }
    unsigned written;
    const auto result = pass.start ?
        awdl_mif::Template::tailOf(p.realTime.start.fields,p.realTime.start.length,arm.mode,launch.local,family.streams,
                                   written,&arm.frame,awdl_realtime::groupTag) :
        p.mi.tail(arm.mode,launch.local,family.streams,written,&arm.frame);
    built = result == awdl_mif::BuildMi::Ok && written == pass.miSize;
    if (pass.start && !built) p.realTime.startNotBuilt();
    if (built) {
        // A follower's election entry is projected onto the tree it follows.
        // A root's entry is the family's own, copied from its current sync
        // template: the stored tail may still hold an older projection.
        uint8_t lone[40];
        const auto *ownElection = !pass.local ? nullptr : pass.start ? p.rootTxElection(iwx_boot_time_ns(),lone) : p.selfElection();
        if (pass.local && !ownElection) built = false;
        if (ownElection == lone) ++p.familyRoot.loneStarts[0];
        if (ownElection == lone) {
            const auto *named = p.mi.election151(p.rootCandidate151());
            if (named) ++p.familyRoot.loneNamed[!memcmp(named,p.realTime.peer,6) ? 0 : !memcmp(named+6,p.realTime.peer,6) ? 1 : 2];
        }
        for (unsigned i=40+144; built && i<written; i+=3+awdl_prediction::u16(arm.frame.bytes+i+1)) {
            if (arm.frame.bytes[i] != 24) continue;
            if (pass.local) {
                auto *entry = arm.frame.bytes+i+3;
                memcpy(entry,ownElection,40);
                // A root is its own top master, so its top-master counter is
                // its self counter. The sync frame states it that way. The
                // master indication must state the same election, or a peer
                // that compares counters first sees two different roots.
                if (memcmp(entry+12,ownElection+36,4)) {
                    memcpy(entry+12,ownElection+36,4);
                    ++p.familyRoot.mifCounterProjected;
                }
            } else p.air.project(arm.frame.bytes+i+3,(p.txTransition(iwx_boot_time_ns()) ||
                    p.adoptedService(iwx_boot_time_ns())) ?
                    p.confirmed.selfMetric : p.report.evidence.posts[p.report.openIndex%64].metrics.self41);
        }
    }
    if (result != awdl_mif::BuildMi::Ok) ++arm.mi.builds[unsigned(result)];
    // To the peer alone: it acknowledges the frame, and the device reports that.
    if (built && pass.start) memcpy(arm.frame.bytes+4,p.realTime.peer,sizeof(p.realTime.peer));
    return built;
}

/* A root advances its own counter. Every election entry of the frame, sync frame or
 * master indication, states the value of its extended window as top-master counter and
 * as self counter. Only the frame is written: the family's templates stay as the family
 * set them. False: the family has no election entry of ours to count from. */
bool ItlIwx::stampRootCounter(awdl_peer::Input &p, uint64_t opening, bool start)
{
    auto &arm = activeTx;
    uint8_t lone[40];
    const auto *ownElection = start ? p.rootTxElection(iwx_boot_time_ns(),lone) : p.selfElection();
    if (!ownElection) return false;
    const auto counter = p.rootCounter(awdl_prediction::u32(ownElection+36),opening);
    for (unsigned i=40; i+3 <= arm.frame.size; i += 3+awdl_prediction::u16(arm.frame.bytes+i+1)) {
        if (arm.frame.bytes[i] != 24 || awdl_prediction::u16(arm.frame.bytes+i+1) != 40 ||
            i+43 > arm.frame.size) continue;
        put32(arm.frame.bytes+i+3+12,counter);
        put32(arm.frame.bytes+i+3+36,counter);
    }
    return true;
}

/* The sync frame is with the device: the records of the arm, the root and the meters. */
void ItlIwx::noteSyncFrameSent(ArmPass &pass, uint64_t dispatch)
{
    auto &arm = activeTx;
    auto &owner = arm.owner;
    if (!pass.local) {
        for (unsigned i=0; i<16; ++i)
            arm.prefix.advertisedPlan[i] = arm.frame.bytes[PrefixCounts::channelEntries+2*i];
        auto &away = arm.coverageTrial.channelSwitch;
        if (away.linked) ++away.counters.sent[awdl_switch::Counters::FollowerAction];
    } else withPeer([&](auto &p) {
        using Role = awdl_peer::Input::FamilyRootRole;
        ++p.familyRoot.txFrames[pass.mif ? Role::MasterIndication : Role::SyncFrame];
        p.familyRoot.noteSyncFrame(iwx_boot_time_ns());
    });
    if (pass.mif) {
        arm.miBytes[arm.attempts] = pass.miSize;
        arm.recentMi[arm.mi.attempts % nitems(arm.recentMi)] = {iwx_boot_time_ns(),pass.miSize};
        ++arm.mi.attempts;
        ++arm.mi.errors[(dispatch-pass.admitted.tick)/256];
        arm.mi.lastMi = dispatch;
    } else {
        const uint16_t bit = 1u << ((pass.row.target/4)%16);
        arm.repeatedPsfSlot = arm.lastPsfSlot == bit ? bit : 0;
        arm.lastPsfSlot = bit;
        if (owner.budgetPsfFrom) {
            owner.longestBudgetPsfUs = MAX(owner.longestBudgetPsfUs,dispatch-owner.budgetPsfFrom);
            owner.budgetPsfFrom = 0;
        }
        arm.mi.lastPsf = dispatch;
    }
    if (pass.continuous) {
        uint16_t mask = pass.roleRow.mask;
        // The local 129 is projected, independently of the root mask.
        // As root the advertised plan is the family's own plan, bound at the grant.
        if (!pass.local) {
            mask = 0;
            for (unsigned i=0; i<16; ++i)
                if (arm.prefix.advertisedPlan[i] == awdl_link::channel()) mask |= 1u<<i;
            // Beside 44 the frame names the radio's slots. The windows of our own
            // frames keep the slots of the plan the frame was built with.
            const auto &away = arm.coverageTrial.channelSwitch;
            if (away.linked && mask == away.advertised44) mask = away.advertisedPlan44;
        }
        mask = slotsOn44(arm.frame.bytes+PrefixCounts::channelEntries);
        const auto previousOpening = arm.coverageTrial.advertised.opening;
        arm.syncIntervalUs = previousOpening && pass.row.opening > previousOpening ? pass.row.opening-previousOpening : 0;
        arm.coverageTrial.advertised = {pass.row.opening,uint16_t(pass.row.target),mask,arm.mode};
    }
    arm.opening = pass.row.opening;
    pass.row.dispatch = dispatch;
    arm.roleRows[arm.attempts] = pass.roleRow;
    if (pass.local) {
        ++arm.rootAttempts;
        if (arm.rootWindowsUsed && arm.rootWindows[arm.rootWindowsUsed-1].opening == pass.row.opening)
            arm.rootWindows[arm.rootWindowsUsed-1].submission = arm.attempts+1;
    }
    arm.serviceExit = ActiveTx::SyncSent;
    nanBlock.visits.stop(nanBlock.log,uint32_t(dispatch),nan_block::Sync,false);
    dataSegments.syncSent();
    ++flightBoot.watch.sync; // An action frame of ours handed to the device.
    continuity.handed(iwx_boot_time_ns());
    withPeer([&](auto &p) { p.syncDue = false; });
    flightBoot.syncGap.handed(iwx_boot_time_ns());
    nanSilence.handed(iwx_boot_time_ns(),{uint8_t(arm.mode),uint8_t(nanPlan.log.kind)});
    nanSix.sent((awdl_prediction::u16(arm.frame.bytes+43+29)>>2)&15); // By our own slot.
    owner.syncYield.sent();
    arm.rows[arm.attempts++] = pass.row;
    arm.reservedUs += pass.charge.us;
    // A matched v7 advances this fallback to an immediate wake.
    const auto remaining = pass.admitted.flushBy-pass.now;
    pass.next = remaining > flushFallbackUs ? remaining-flushFallbackUs : 1;
}

/* The reserved sync frame did not go out: names the step that refused it. */
void ItlIwx::noteSyncFrameRefused(ArmPass &pass, uint64_t dispatch, uint64_t lateBefore)
{
    auto &arm = activeTx;
    auto &owner = arm.owner;
    if (owner.lateSubmissions != lateBefore) {
        if (pass.mif) ++arm.mi.skips[unsigned(awdl_mif::Skip::Window)];
        else
            arm.planner.miss(!pass.local,LateCause::Submission,dispatch);
    }
    pass.trip = owner.reason();
    pass.syncRefusedAfterReserve = !owner.fence.pending;
    // As root the other sync frame type takes the next opening, and the step that
    // refused is named: the publication gate's own predicate, a late submission, or
    // the builder. A follower keeps its own alternation.
    if (pass.local && pass.syncRefusedAfterReserve) owner.syncYield.refused(pass.mif,pass.row.opening);
    if (pass.local)
        owner.noteRootBlock(owner.publicationRefusal != RootBlock::Count ? owner.publicationRefusal :
                            owner.lateSubmissions != lateBefore ? RootBlock::Late : RootBlock::Builder);
}

/* Notes why this pass sends no sync frame: for the silence meter in any plan shape, for
 * the coverage record, and for the root how far its frame came. Always false, so a step
 * can return its rejection. */
bool ItlIwx::rejectSyncWindow(bool continuous, awdl_session::WindowReject why)
{
    auto &arm = activeTx;
    using R = awdl_session::WindowReject;
    nanSilence.windowRefused(unsigned(why),iwx_boot_time_ns()); // In any plan shape.
    if (startWaitsNow) ++startRefused[unsigned(why)];
    if (continuous) arm.coverageTrial.reject(arm.mode,why);
    // Name how far the root's sync frame came in this pass.
    if (arm.mode == Mode::Root)
        arm.owner.noteRootBlock(why == R::Reserve ? RootBlock::Reserve :
                              why == R::PlanWait || why == R::PlanSkip || why == R::AdvertisedRepeat ?
                              RootBlock::Plan : RootBlock::Window);
    return false;
}

/* Inside a programmed X interval no sync frame can go out on 44. The same ordered backlog
 * goes to X at once, also after each completed train; the data window ends at the earlier
 * of the lease and the edge of the bitmap. True: the interval was served and the pass ends. */
bool ItlIwx::serveXInterval(ArmPass &pass)
{
    auto &arm = activeTx;
    auto &owner = arm.owner;
    const auto left = nanX.plan.remaining(nanX.clock.at(uint32_t(pass.now)));
    if (!left) return false;
    const auto room = nanX.room(uint32_t(pass.now),iwx_boot_time_ns()/1000);
    bool queued = false;
    withPeer([&](auto &p) {
        p.prediction.expire(iwx_boot_time_ns());
        for (unsigned i=0; i<dataQueue.depth && !queued; ++i)
            queued = nanRouteCarries(dataSlots[dataQueue.at(i).packet].raw);
    });
    nanX.sampleSlot(uint32_t(pass.now),room!=0,queued);
    dataLiftedSyncUs = 0;
    dataLiftedByPeriod = false;
    if (room && queued && sendAwdlData(pass.now,UINT64_MAX,true)) {
        arm.serviceExit = ActiveTx::DataSent;
        if (pass.continueData) ++dataStats.completionDispatches;
        // Keep the independent fence watchdog on X.
        if (arm.live && owner.fence.pending && rxTimer) rxTimer->setTimeoutMS(1);
    } else if (arm.live && !owner.fence.pending &&
               arm.timerResult(txTimer->setTimeoutUS(MIN(left,2000u))) != kIOReturnSuccess)
        endActiveArm(Trip::Timeout);
    return true;
}

/* Plans the sync frame of this pass: checks the templates and the window, lets the
 * periodic sync frame and the master indication settle whose turn it is, and reserves
 * the frame. Leaves pass.reserved set when a frame is to be built, and otherwise the
 * time of the next pass and whether data may go out instead. */
/* The BSSID every AWDL frame carries; the family and the arm must both state it. */
static const uint8_t protocolBssid[] = {0,0x25,0,0xff,0x94,0x73};

void ItlIwx::planSyncFrame(awdl_peer::Input &p, ArmPass &pass)
{
    SyncPlan sync{};
    if (!syncFrameMayBePlanned(p,pass,sync) || !admitSyncWindow(p,pass,sync) || !describeSyncSlot(p,pass,sync)) return;
    chooseSyncFrameKind(p,pass,sync);
    pass.reserved = syncFrameIsDue(p,pass,sync) && reserveSyncFrame(p,pass,sync);
}

/* The family's side: its role, its state and its templates must stand for this arm
 * before a window is looked at. False: rejected, with the cause counted. */
bool ItlIwx::syncFrameMayBePlanned(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync)
{
    auto &arm = activeTx;
    using R = awdl_session::WindowReject;
    p.prediction.expire(iwx_boot_time_ns());
    sync.w = pass.continuous || pass.local ? &arm.rootGrant.w : &p.shadow.w;
    if (p.demandTrip) { pass.trip = Trip::Demand; return rejectSyncWindow(pass.continuous,R::Demand); }
    if (p.txMode() != arm.mode) return rejectSyncWindow(pass.continuous,R::Role);
    if (p.reason != awdl_peer::Armed) return rejectSyncWindow(pass.continuous,R::PeerState);
    sync.serviceTime = iwx_boot_time_ns();
    sync.bridge = pass.continuous && p.txTransition(sync.serviceTime) && (p.mayBridge(sync.serviceTime) || p.silentPresence(sync.serviceTime));
    if (p.templates.summary[0].lastValid
        && !sync.bridge
        ) {
        // A root template carried into this arm keeps the generation it was stored in.
        // root151() has already checked that it still stands for this arm.
        const bool carriedRootTemplate = pass.local && p.root151().size;
        if (!carriedRootTemplate && p.templateGeneration != p.generation) return rejectSyncWindow(pass.continuous,R::TemplateGeneration);
        if (!p.templateEpoch || p.templateEpoch != p.syncEpoch) return rejectSyncWindow(pass.continuous,R::TemplateEpoch);
    } else {
        // Attribute an invalid layout to the actual eligible follower target below.
        if (!pass.continuous || pass.local)
            return rejectSyncWindow(pass.continuous,R::TemplateInvalid);
    }
    if (memcmp(p.configBssid,protocolBssid,6)) return rejectSyncWindow(pass.continuous,R::ProtocolBssid);
    sync.plan = sync.bridge && !p.silentPresence(sync.serviceTime) ? &p.confirmed.plan : &p.prediction.series.nativePlan;
    sync.period = p.report.sync[4];
    return true;
}

/* The window the frame would go out in, by the kind of pass: inside a running session,
 * as root on its own grant, or as follower on the lock of the tree. Sets the offset into
 * the device's clock and the guard. False: no window; a wait or its cause is noted. */
bool ItlIwx::admitSyncWindow(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync)
{
    auto &arm = activeTx;
    auto &shadow = p.shadow;
    auto &report = p.report;
    const auto &rootGrant = arm.rootGrant;
    const auto &w = *sync.w;
    const auto &plan = *sync.plan;
    sync.offset = 0;
    sync.guard = awdl_shadow::guard;
    if (pass.continuous) {
        pass.revision = {p.generation,p.syncEpoch,p.txRevision};
        pass.observation = p.prediction.observedNs;
        pass.syncSerial = p.mi.serial;
        if (!admitTxWindow(p,pass.now,pass.rootRx,pass.next,false,&pass.dataOpportunity)) return false;
        if (!pass.local) sync.guard = MAX(sync.guard,unsigned(p.prediction.last.guard)*1024);
    } else
    if (pass.local) {
        const bool beside = arm.coverageTrial.channelSwitch.linked;
        if (!rootGrant.afAllowed || rootGrant.timingRevision != p.timingRevision || awdl_report::guardBeside44(awdl_report::openingGuard(rootGrant),beside) != awdl_shadow::GuardFailure::None || rootGrant.mask != servedSlots(plan) ||
            !awdlChannels.freshConcurrent44() || !p.nativeTiming || !p.nativePresence) return false;
        memcpy(arm.bssid,p.configBssid,6);
    } else {
        uint64_t shadowNow;
        if (rootGrant.phase != awdl_shadow::Idle || !shadow.clock(pass.raw,shadowNow) || shadow.phase != awdl_shadow::Listening ||
            !shadow.watch || !report.outstanding || report.window.opening != w.opening ||
            report.window.target != w.target || !p.reportPlan(w.target) ||
            report.evidence.posts[report.openIndex%64].returnBoundUs >= awdl_shadow::guard ||
            !p.rootProfileValid || !p.prediction.last.af || memcmp(arm.bssid,protocolBssid,6) ||
            memcmp(p.rootBssid,arm.bssid,6) || pass.now < shadowNow-shadow.rx) return false;
        // Rebase a reacquired shadow lock into the boot GP2 epoch, modulo 2^64.
        sync.offset = pass.now-shadowNow;
        pass.rootRx = shadow.rx+sync.offset;
        sync.guard = MAX(sync.guard,unsigned(p.prediction.last.guard)*1024);
    }
    return true;
}

/* The slot the planner is asked about: the admitted window in device time, with the
 * spacing a sync frame must keep to the last one. False: the template or the window
 * cannot be used; rejected with the cause. */
bool ItlIwx::describeSyncSlot(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync)
{
    auto &arm = activeTx;
    using R = awdl_session::WindowReject;
    const auto &w = *sync.w;
    const auto templateTime = iwx_boot_time_ns();
    // The family's frame for its real-time peer has a template while the Mac stands alone.
    sync.lone = pass.local && p.loneStart(templateTime);
    const bool usable = p.mi.election151(pass.local ? p.rootTx151(templateTime) : p.sync151(templateTime)) != nullptr;
    if (!pass.local && pass.continuous && (!usable || p.txSlots(w.target,templateTime))) p.observeConfirmedWindow(usable,templateTime);
    if (!usable && !sync.bridge) {
        ++p.mifBlocked[p.Service151];
        pass.dataOpportunity = p.templates.summary[0].lastValid;
        return rejectSyncWindow(pass.continuous,R::TemplateInvalid);
    }
    if (!sync.period || sync.period > UINT16_MAX) return rejectSyncWindow(pass.continuous,R::Period);
    if (w.opening+sync.offset == arm.opening) return rejectSyncWindow(pass.continuous,R::OpeningRepeat);
    // A full diagnostic buffer owns no TX resources.
    sync.slot = Slot{w.opening+sync.offset,w.closing+sync.offset,w.start+sync.offset,w.request+sync.offset+awdl_shadow::duration,
              sync.guard,2048,pass.charge.us,uint8_t(awdl_link::channel()),uint8_t(awdl_link::channel()),true};
    if (pass.continuous) {
        sync.slot.grantEnd = arm.coverageTrial.coverage.txExpiry();
        sync.slot.confirmedOpening = arm.coverageTrial.coverage.start;
        sync.slot.trimGrant = true;
    }
    // Bind follower spacing to both AF periods at this observation.
    sync.spacing = pass.local ? sync.period : MAX(sync.period,p.prediction.last.af);
    pass.syncSpacingTu = sync.spacing;
    sync.previousPsf = arm.mi.lastPsf;
    return true;
}

/* Asks the planner whether a periodic sync frame fits the slot, and when. */
awdl_tx::Plan ItlIwx::pollSyncFrame(ArmPass &pass, SyncPlan &sync)
{
    auto &arm = activeTx;
    return arm.planner.poll(sync.slot,pass.now,sync.previousPsf,sync.spacing,pass.admitted,!pass.local);
}

/* Decides which of the two goes out in this slot: the periodic sync frame or the master
 * indication. Leaves the planner's answer in sync.decision and, for a master indication,
 * its window and its airtime in the pass. */
void ItlIwx::chooseSyncFrameKind(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync)
{
    auto &arm = activeTx;
    const auto &rootGrant = arm.rootGrant;
    const auto &w = *sync.w;
    auto &mi = arm.mi;
    sync.decision = Plan::Skip;
    sync.served = pass.local ? rootGrant.mask : (arm.followerGrantMask &
        p.presenceSlots(w.target,sync.serviceTime));
    sync.psfFirst = mi.psfFirst(pass.now);
    // With two served slots, frame-by-frame alternation can put every PSF in the same slot.
    const uint16_t targetBit = 1u << ((w.target/4)%16);
    if (__builtin_popcount(sync.served) == 2 && (sync.served & arm.repeatedPsfSlot) &&
        (sync.served & targetBit) && targetBit != arm.repeatedPsfSlot)
        sync.psfFirst = true;
    const bool startWaits = p.realTime.startWanted(iwx_boot_time_ns());
    auto &startSlots = p.rootReport.startSlots;
    if (startWaits) ++startSlots[0];
    // The frame the family waits for does not stand behind a measured sync frame
    //; slot 1 counts the slots where it would have.
    const bool measuredAny = p.measuredSync(sync.serviceTime);
    if (measuredAny && startWaits) ++startSlots[1];
    const bool measured = measuredAny && !startWaits;
    if (measured) sync.psfFirst = true;
    // Alone before the family's election, only the family's frame is ours to send.
    if (sync.lone) sync.psfFirst = false;
    if (sync.psfFirst) sync.decision = pollSyncFrame(pass,sync);
    if (measured) mi.skip(sync.slot.opening,awdl_mif::Skip::PsfConflict);
    else
    if (!p.mi.current(p.txMi151(iwx_boot_time_ns()),p.miLock(iwx_boot_time_ns()))) {
        if (startWaits) ++startSlots[2];
        ++p.mifBlocked[p.mi.length ? p.Changed225 : p.Missing225];
        if (!p.mi.length && !p.miWaitStart) p.miWaitStart = sync.serviceTime;
        mi.skip(sync.slot.opening,awdl_mif::Skip::StaleTemplate);
    }
    else if (sync.slot.opening > mi.consumed) offerMasterIndication(p,pass,sync);
    else if (startWaits) ++startSlots[3];
    if (!pass.mif && !sync.psfFirst && !sync.lone) sync.decision = pollSyncFrame(pass,sync);
    if (sync.lone) ++p.familyRoot.loneStarts[pass.mif && pass.start ? 1 : 2];
}

/* A slot the master indication has not used yet. It takes the slot when the periodic sync
 * frame does not want it, yields, or would use up the airtime both need. */
void ItlIwx::offerMasterIndication(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync)
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    auto &owner = arm.owner;
    const auto &w = *sync.w;
    const auto &plan = *sync.plan;
    auto &mi = arm.mi;
    // Give the PSF the first contended EAW, then alternate contended slots.
    // A PSF-ineligible slot remains available regardless of whose turn it is.
    // A type refused after its last reservation leaves this opening to the other.
    const bool psfYields = owner.syncYield.applies(false,sync.slot.opening);
    const bool mifYields = owner.syncYield.applies(true,sync.slot.opening);
    const bool psfWins = sync.decision != Plan::Skip && !psfYields;
    Identity vif{};
    memcpy(vif.bytes,rx.vif,6);
    const auto shape = p.mi.tail(arm.mode,vif,deviceRxStreams(),pass.miSize,nullptr);
    // Alone before the family's election its own indication is still a follower's
    // and is not asked; only the frame for the real-time peer is.
    if (shape != awdl_mif::BuildMi::Ok && !sync.lone) {
        awdl_prediction::increment(mi.builds[unsigned(shape)]);
        mi.consumed = sync.slot.opening;
        if (p.realTime.startWanted(iwx_boot_time_ns())) ++p.rootReport.startSlots[4];
    } else {
        // The family's fields for its real-time peer take the place of the indication
        // set's, in the same slot and at the same offset (AwdlRealTimePeer.hpp).
        bool start = false;
        if (p.realTime.startWanted(iwx_boot_time_ns())) {
            unsigned startSize = 0;
            if (awdl_mif::Template::tailOf(p.realTime.start.fields,p.realTime.start.length,arm.mode,vif,deviceRxStreams(),
                                           startSize,nullptr,awdl_realtime::groupTag) == awdl_mif::BuildMi::Ok) {
                start = true;
                pass.miSize = startSize;
            } else p.realTime.startNotBuilt();
        }
        if (sync.lone && !start) { mi.consumed = sync.slot.opening; return; }
        auto miSlot = sync.slot;
        const auto miCharge = ofdm6(pass.miSize,0);
        miSlot.airtimeUs = miCharge.us;
        DispatchWindow target{};
        uint64_t skipsBefore[unsigned(awdl_mif::Skip::Count)];
        for (unsigned i=0; i<unsigned(awdl_mif::Skip::Count); ++i) skipsBefore[i] = mi.skips[i];
        // Count a feasible opportunity even when the PSF wins arbitration.
        const auto choice = mi.poll(miSlot,plan,w.target,sync.served,p.mi,pass.now,false,target
            , !pass.local && pass.continuous && !p.txSlots(w.target,sync.serviceTime)
            , start);
        if (choice != Plan::Skip && mi.opportunityOpening != sync.slot.opening) {
            mi.opportunities.add(iwx_boot_time_ns());
            mi.opportunityOpening = sync.slot.opening;
        }
        // When both compete for the remaining budget, admit the MIF first.
        // The frame for the real-time peer does not wait for the sync frame's turn.
        const bool mifPriority = psfWins && choice != Plan::Skip && (start ||
            (owner.airtimeHistory().available(pass.now,{2,pass.charge.us+miCharge.us}) == Debit::Limit &&
             owner.airtimeHistory().available(pass.now,miCharge) == Debit::Ok));
        if (mifPriority) owner.skipSync(false,sync.slot.opening,pass.now,sync.previousPsf);
        if (start) {
            auto &slots = p.rootReport.startSlots;
            if (choice == Plan::Skip) ++slots[5];
            else if (psfWins && !mifPriority) ++slots[6];
            else if (mifYields) ++slots[7];
            else ++slots[8];
            for (unsigned i=0; i<unsigned(awdl_mif::Skip::Count); ++i) if (mi.skips[i] != skipsBefore[i]) ++slots[9+i];
        }
        if (psfWins && !mifPriority && choice != Plan::Skip) {
            mi.consumed = sync.slot.opening;
            ++mi.skips[unsigned(awdl_mif::Skip::PsfConflict)];
        }
        if ((!psfWins || mifPriority) && choice != Plan::Skip && !mifYields) {
            pass.mif = true;
            pass.start = start;
            pass.startSerial = p.realTime.start.serial;
            pass.charge = miCharge;
            pass.admitted = target;
            sync.decision = choice;
            arm.miSerial = p.mi.serial;
        }
    }
}

/* Acts on the planner's answer. True: the frame is due now. False: it waits, and the pass
 * is told for how long, or the slot is skipped. */
bool ItlIwx::syncFrameIsDue(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync)
{
    auto &arm = activeTx;
    using R = awdl_session::WindowReject;
    const auto &w = *sync.w;
    if (pass.local && arm.rootWindowsUsed && arm.rootWindows[arm.rootWindowsUsed-1].opening == w.opening && sync.decision != Plan::Skip) arm.rootWindows[arm.rootWindowsUsed-1].tick = pass.admitted.tick;
    pass.dataOpportunity = sync.decision != Plan::Dispatch;
    if (sync.decision == Plan::Wait) {
        pass.next = pass.admitted.tick-pass.now;
        pass.syncPlanned = true;
        // A late native MIF offset leaves no early PSF fallback.
        // Wake one dispatch tolerance ahead and resample GP2. Only poll()
        // can admit the frame at its actual SET 225 offset. Halve short
        // rechecks, then use the exact deadline for the final 200 us.
        if (pass.mif && !pass.local && p.mi.offset > earlyDispatchUs &&
            pass.next > awdl_peer::maxSpinNs/1000)
            pass.next -= MIN(pass.next/2, uint64_t(pass.admitted.slack()));
        return rejectSyncWindow(pass.continuous,R::PlanWait);
    }
    if (sync.decision == Plan::Skip) {
        awdl_prediction::increment(arm.skipped);
        return rejectSyncWindow(pass.continuous,R::PlanSkip);
    }
    return true;
}

/* Reserves the frame with the owner of the transmit queue and notes what it was planned
 * with. False: nothing is reserved; the cause is counted. */
bool ItlIwx::reserveSyncFrame(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync)
{
    auto &arm = activeTx;
    auto &owner = arm.owner;
    using R = awdl_session::WindowReject;
    const auto &rootGrant = arm.rootGrant;
    const auto &w = *sync.w;
    const auto &plan = *sync.plan;
    owner.beginDrain(iwx_boot_time_ns(),dataQueue.depth != 0);
    if (owner.drainSinceNs) return false;
    if (arm.attempts == arm.capacity) { pass.trip = Trip::Capacity; return rejectSyncWindow(pass.continuous,R::TxCapacity); }
    if (!owner.enoughLead(pass.mif ? TxOwner::Mif : TxOwner::Psf,pass.admitted.trimmedEnd,pass.now)) {
        if (pass.local) owner.noteRootBlock(RootBlock::Lead);
        return rejectSyncWindow(pass.continuous,R::PlanSkip);
    }
    if (!owner.reserve(pass.admitted,pass.now,pass.charge,pass.token,pass.mif)) {
        pass.trip = owner.reason();
        if (owner.budgetLimited) owner.skipSync(pass.mif,sync.slot.opening,pass.now,sync.previousPsf);
        if (pass.mif && owner.budgetLimited)
            awdl_prediction::increment(arm.mi.skips[unsigned(awdl_mif::Skip::Budget)]);
        return rejectSyncWindow(pass.continuous,R::Reserve);
    }
    pass.revision = {p.generation,p.syncEpoch,p.txRevision};
    pass.observation = p.prediction.observedNs;
    pass.row = {uint16_t(w.target),sync.slot.opening,sync.slot.closing,sync.guard,pass.admitted.tick,0,arm.totalAttempts()%4096};
    pass.row.closing = pass.admitted.trimmedEnd+sync.guard;
    // The ledger and builder use the mask retained at the grant request.
    pass.roleRow = {unsigned(arm.mode),0,plan.slot(w.target),pass.local ? rootGrant.mask : arm.followerGrantMask};
    return true;
}

/* No sync frame left in this pass: data goes out instead. Group data needs the admission
 * of the sync frame; unicast data goes whenever the arm is live. True: a frame was sent
 * and the pass ends. */
bool ItlIwx::sendDataAfterSync(ArmPass &pass)
{
    auto &arm = activeTx;
    arm.dataSyncRevision = pass.revision;
    arm.dataSyncObservation = pass.observation;
    arm.dataSyncSerial = pass.syncSerial;
    // Group data needs the sync admission above. Unicast data is sent whenever the arm
    // is live, whatever refused our sync frame, including a build refusal after the
    // reservation. With no sync frame scheduled in this pass there is nothing for the
    // sync guard to protect.
    const bool unicastOnly = !pass.dataOpportunity || pass.syncRefusedAfterReserve;
    if (pass.syncRefusedAfterReserve) pass.next = 0;
    uint64_t guarded = unicastOnly && !pass.next ? UINT64_MAX : pass.next;
    dataLiftedSyncUs = 0;
    dataLiftedByPeriod = false;
    // Keep the remaining lead to the next opening when sync is overdue.
    if (!continuity.urgent(iwx_boot_time_ns()))
    if (pass.next && !pass.syncPlanned && guarded != UINT64_MAX)
        withPeer([&](auto &p) {
            bool byPeriod = false;
            if (!syncExcludedAtOpening(p,pass.now+pass.next,pass.syncSpacingTu,&byPeriod)) return;
            dataLiftedSyncUs = pass.next;
            dataLiftedByPeriod = byPeriod;
            guarded = UINT64_MAX;
        });
    // A frame refused under a lifted guard is looked at again soon, not only at the opening.
    const bool guardLifted = dataLiftedSyncUs != 0;
    if (sendAwdlData(pass.now,guarded,unicastOnly)) {
        arm.serviceExit = ActiveTx::DataSent;
        if (pass.continueData) ++dataStats.completionDispatches;
        return true;
    }
    // Revisit a backlogged opportunity without sleeping to the next EAW.
    // The next pass computes sync priority and the full guard again.
    withPeer([&](auto &) {
        if (dataQueue.depth && (pass.next > 13000 || (guardLifted && pass.next > 2000) || (unicastOnly && !pass.next))) pass.next = 2000;
    });
    // A pass under the guard by the named rate that gave nothing is looked at again soon.
    if (dataNamedGuard && pass.next > 2000) withPeer([&](auto &) { if (dataQueue.depth) pass.next = 2000; });
    return false;
}

/* Opens a pass of the service: notes how the last one ended, takes the heartbeat and
 * follows the master's opening. False: no pass now, because this is not the sleepable
 * worker, a command of the session still sleeps in the gate, or the arm is not live. */
bool ItlIwx::beginArmPass()
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    if (!getMainWorkLoop()->inGate()) return false;
    // How the pass before ended and what the owner holds, for the time between two sync frames.
    flightBoot.syncGap.pass(unsigned(arm.serviceExit),arm.owner.dmaOutstanding(),arm.owner.fence.pending,arm.live,unsigned(arm.owner.reason()));
    nanSilence.passEnded(unsigned(arm.serviceExit),arm.mode == Mode::Follower); // Also while the time between two sync frames still runs.
    if (!txTimer || getMainWorkLoop()->onThread()) {
        if (arm.live) arm.serviceExit = ActiveTx::NoWorker;
        return false;
    }
    // Only the sleepable worker is a service heartbeat.
    if (arm.live) {
        arm.serviceNs = iwx_boot_time_ns();
        arm.serviceExit = ActiveTx::BusyService;
        nanBlockVisit();
    }
    trackFollowedOpening();
    // A START can wake this sender while its ADD still sleeps in the gate.
    if (arm.coverageTrial.timing.step || (arm.live && rx.busy)) {
        if (arm.coverageTrial.firstPending) arm.coverageTrial.reject(Mode::Follower,awdl_session::WindowReject::Busy);
        if (arm.live && activeTx.timerResult(txTimer->setTimeoutUS(1000)) != kIOReturnSuccess) endActiveArm(Trip::Timeout);
        return false;
    }
    return arm.live;
}

/* Keeps the followed availability window counter of the opening being tried, so that
 * timer polls and retries of the report share one sample. */
void ItlIwx::trackFollowedOpening()
{
    auto &arm = activeTx;
    auto &trial = arm.coverageTrial;
    // Use the followed AW counter, so timer polls and 41 retries share one sample.
    if (!arm.live || arm.totalAttempts()) trial.trackOpening(0,0);
    else withPeer([&](auto &p) {
        const auto host = iwx_boot_time_ns();
        const auto &master = p.air.master;
        if (p.txMode() != Mode::Follower || host < master.seen) {
            trial.trackOpening(0,0);
            return;
        }
        const auto age = (host-master.seen)/1000;
        const auto phase = age+LocalTimeline::eawUs-master.a.until;
        trial.trackOpening(p.air.revision,uint16_t(master.a.target-4+4*(phase/LocalTimeline::eawUs)));
    });
}

/* The channel and the private receive path must stand for a pass. A passing loss of
 * health still lets a frame at the device be served; without one the pass ends. */
bool ItlIwx::armHealthAllowsPass()
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    arm.serviceExit = ActiveTx::Health;
    if (awdlStationPrimary() && !awdl_switch::served(awdlStationPrimary())) { tripArm(Trip::Channel); return false; }
    if (!arm.pause.active() && (!rxHealthy() || !rxLifetime() || !rxShadowChannel() ||
        rx.stage != 6 || rx.queue != arm.qid || memcmp(rx.vif,rx.address,6))) {
        // A station scan or time event can coincide with the descriptor deadline.
        uint64_t now;
        if (arm.owner.dmaOutstanding() && rxLifetime() && readFenceTime(arm.owner,now))
            recordHeldFrame(now);
        // A transient scan/time event does not prevent servicing an existing fence.
        if (!rxLifetime() || rx.stage != 6 || rx.queue != arm.qid || memcmp(rx.vif,rx.address,6)) return false;
        if (!arm.owner.fence.pending) {
            // A transient health loss bars TX. Live firmware IDs still have bounded retirement.
            if (baCurrent && !rxHealthy() && !rx.closing && !fBzFault) {
                servicePeerStations();
                if (arm.live) arm.timerResult(txTimer->setTimeoutUS(20000));
            }
            return false;
        }
    }
    return true;
}

/* A frame of ours is at the device and its proof is outstanding: reads the device time,
 * lets the owner judge it, and asks for the flush or takes the completion as proof.
 * True: the proof came in this pass and data may go on under the same gate. */
bool ItlIwx::serviceHeldFence()
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    auto &owner = arm.owner;
    bool continueData = false;
    uint64_t now;
    if (!readFenceTime(owner,now)) { tripArm(owner.failFlush(FlushCause::Gp2Read)); return false; }
    recordHeldFrame(now,rx.session != 2);
    owner.tick(now);
    if (owner.reason() != Trip::None) { tripArm(owner.reason()); return false; }
    if (rx.session != 2
        && !owner.fence.recovering && !owner.fence.matched
        ) { tripArm(Trip::End); return false; }
    // A flush of a nonempty v2 queue may transmit. Wait for v7.
    if (!owner.fence.matched) {
        auto &away = arm.coverageTrial.channelSwitch;
        if (!heldFlushDueNow(now)) {
            if (activeTx.timerResult(txTimer->setTimeoutUS(100)) != kIOReturnSuccess) endActiveArm(Trip::Timeout);
            return false;
        }
        owner.fence.heldFlush = true;
        ++away.counters.heldFlush[awdl_switch::Counters::Asked];
        away.counters.heldFlushAsked(rx.session == 2 && arm.coverageTrial.coverage.up,arm.coverageTrial.coverage.start);
    }
    const auto token = owner.fence.owner;
    withPeer([&](auto &p) { p.holdAir(awdl_air::Election::TxHold,true,iwx_boot_time_ns()); });
    const bool cycleFlush = dataCycle.reapedNs && !dataCycle.flushedNs && !flushInProgress.command &&
        !owner.fence.requested;
    const auto flushStart = cycleFlush ? iwx_boot_time_ns() : 0;
    // On the peer queue the matched completion may be the proof.
    if (completionProvesFlush(owner,token,now)) startTxQuarantine();
    else
    if (!flushInProgress.command && !owner.fence.requested && sendArmFlush(owner,token)) tripArm(Trip::Flush);
    if (cycleFlush) {
        dataCycle.flushedNs = iwx_boot_time_ns();
        dataStats.cycle[awdl_data::CycleHop].add(flushStart-dataCycle.reapedNs);
        dataStats.cycle[awdl_data::CycleFlush].add(dataCycle.flushedNs-flushStart);
    }
    recordFenceInRow();
    getMainCommandGate()->commandWakeup(&owner.fence);
    if (arm.live && owner.fence.pending && !flushInProgress.command &&
        activeTx.timerResult(txTimer->setTimeoutUS(100)) != kIOReturnSuccess) endActiveArm(Trip::Timeout);
    if (arm.live && !owner.fence.pending && !arm.pause.active() && arm.coverageTrial.coverage.up) {
        // The v7 woke this sleepable worker. Continue under the same gate
        // once the empty-cursor ACK is proved and the command has returned.
        continueData = arm.completionService && !owner.settleUntilUs && !owner.drainSinceNs;
        arm.completionService = false;
        dataCycle.chained = continueData && dataCycle.flushedNs;
        if (!continueData)
            activeTx.timerResult(txTimer->setTimeoutUS(1));
    }
    if (!owner.fence.pending && !owner.settleUntilUs)
        withPeer([&](auto &p) { p.holdAir(awdl_air::Election::TxHold,false,iwx_boot_time_ns()); });
    if (arm.live && arm.pause.active() && !owner.fence.pending)
        arm.timerResult(txTimer->setTimeoutUS(250000));
    return continueData;
}

/* Whether the flush of the held frame is asked now instead of waiting for its report. */
bool ItlIwx::heldFlushDueNow(uint64_t now)
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    auto &owner = arm.owner;
    // Beside 44 the radio has left 44 once the session has ended, and the device
    // repeats the frame no further. The flush is asked then; the frame's completion
    // decides afterwards whether it is accepted.
    auto &away = arm.coverageTrial.channelSwitch;
    // On the NAN link also inside the session, once
    // the frame has been at the device for 100 ms.
    const bool inSessionFlush = awdl_tx::TxOwner::heldFlushDue(rx.session == 2,owner.fence.recovering,
        owner.fence.matched,owner.fence.requested || flushInProgress.command,owner.dmaOutstanding(),now,
        owner.fence.dispatch);
    if (inSessionFlush) { ++fNan[kgp_bz::NanHeldFlushInSession]; nanPublish(); }
    const bool xHeld = arm.xTx.qid>=0 && owner.fence.owner.queue==unsigned(arm.xTx.qid) &&
        owner.fence.recovering && !owner.fence.requested && !flushInProgress.command && owner.dmaOutstanding();
    return inSessionFlush || xHeld ||
        awdl_switch::flushHeldNow(away.linked,rx.session,owner.fence.recovering,owner.fence.matched,
                                  owner.fence.requested || flushInProgress.command,owner.dmaOutstanding(),
                                  AWDL_PART_PEER_QUEUE && arm.dataQueueId(int(owner.fence.owner.queue)));
}

/* Serves the peer stations' block-ack work. A command of it sleeps, so the owner is
 * checked again afterwards. False: something changed during it; the pass starts anew. */
bool ItlIwx::servicePeerStationsInPass()
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    // Recheck the owner after a sleeping BA command; sample the slot clock below.
    const auto baArm = arm.epoch;
    const auto priorStations = baCurrent;
    if (servicePeerStations() && (baCurrent >= priorStations || !arm.live || arm.epoch != baArm || arm.owner.fence.pending || rx.busy ||
        rx.stage != 6 || rx.queue != arm.qid || memcmp(rx.vif,rx.address,6) || !rxHealthy() ||
        !rxLifetime() || !rxShadowChannel() || !awdl_switch::served(awdlStationPrimary()))) {
        if (arm.live) arm.timerResult(txTimer->setTimeoutUS(1));
        return false;
    }
    return true;
}

/* A pause, the settle time after a flush and a queue rotation each end the pass and say
 * when to come back. */
bool ItlIwx::waitOutPauseSettleAndDrain()
{
    auto &arm = activeTx;
    auto &owner = arm.owner;
    if (arm.pause.active()) {
        arm.serviceExit = ActiveTx::Paused;
        arm.timerResult(txTimer->setTimeoutUS(250000));
        return false;
    }
    if (owner.settleUntilUs) {
        const auto host = iwx_boot_time_ns();
        if (host < arm.quarantineEndNs) {
            arm.serviceExit = ActiveTx::Settle;
            if (activeTx.timerResult(txTimer->setTimeoutUS(unsigned((arm.quarantineEndNs-host+999)/1000))) != kIOReturnSuccess)
                endActiveArm(Trip::Timeout);
            return false;
        }
        withPeer([&](auto &p) {
            p.holdAir(awdl_air::Election::TxHold,false,host);
            p.resumeProfile(awdl_peer::Input::Profile::Local,host);
        });
        dataStats.waits[awdl_data::SettleTime].add(host-(arm.quarantineEndNs-PauseHistory::settleNs));
        arm.event(host,ActiveTx::QuarantineEnd,owner.kind);
        arm.quarantineEndNs = owner.settleUntilUs = 0;
    }
    if (owner.drainSinceNs) {
        arm.serviceExit = ActiveTx::Drain;
        if (rotateTxQueueIndices() && activeTx.timerResult(txTimer->setTimeoutUS(1)) != kIOReturnSuccess)
            endActiveArm(Trip::Timeout);
        return false;
    }
    return true;
}

/* While the family's report recovers no sync frame is owed. An answer to a block-ack
 * request and unicast data still go out. False: the pass ends here. */
bool ItlIwx::serveReportRecovery(bool continuous)
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    // Keep the service alive even between coverage sessions.
    // The native owner must reconfirm before any new private dispatch.
    bool recoveringReport = false, pendingReply = false;
    withPeer([&](auto &p) {
        const auto now = iwx_boot_time_ns();
        p.retryDeferredMi(now);
        p.installPausedMi(now);
        p.reuseAcceptedMi(now);
        recoveringReport = (p.report.liveTripNs || p.report.familyWaitDue(now)) && !p.mayBridge(now) && !p.silentPresence(now);
        // The elected root owes its own sync frames. A follower's report recovery stays open
        // beside them: nothing of it is posted, answered or dropped here, and it goes on by
        // its own rules once a master is followed again.
        if (recoveringReport && p.txMode() == awdl_tx::Mode::Root) {
            recoveringReport = false;
            ++p.familyRoot.besideRecovery;
        }
        if (continuity.urgent(now)) recoveringReport = false;
        // A later service wait needs its own G sample after a committed resume.
        if (recoveringReport && !p.hasOpening151() && (p.resumeCounted || !p.resumedOpening151(now)))
            p.report.evidence.wait151.held(awdl_report::Wait151::Service, now);
        // An ADDBA the block-ack worker has decided is answered even while our report recovers.
        const auto &pending = arm.coverageTrial.declines.waiting;
        pendingReply = recoveringReport && continuous && !rx.busy && pending.received && pending.considered;
    });
    if (!recoveringReport) return true;
    uint64_t now;
    if (pendingReply && readExtendedGP2(arm.lastClock,now) && answerBlockAckRequest(now)) {
        arm.windowNs = arm.serviceNs;
        arm.serviceExit = ActiveTx::DeclineSent;
        return false;
    }
    // Unicast data follows the destination's own timeline, not our sync frame.
    // No sync frame is due while the report recovers, so no sync guard applies.
    if (continuous && !rx.busy && readExtendedGP2(arm.lastClock,now) && sendAwdlData(now,UINT64_MAX,true)) {
        arm.serviceExit = ActiveTx::DataSent;
        return false;
    }
    arm.serviceExit = ActiveTx::WaitingReport;
    if (arm.timerResult(txTimer->setTimeoutUS(20000)) != kIOReturnSuccess) endActiveArm(Trip::UnknownOwner);
    return false;
}

/* Under coverage: keeps a poll timer for role and slot changes, and answers a waiting
 * block-ack request. False: the pass ends here. */
bool ItlIwx::pollWhileCovered()
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    // Poll role/slot changes while no frame owns the timer. A dispatch or
    // fence below replaces this wake with its precise existing deadline.
    if (activeTx.timerResult(txTimer->setTimeoutUS(20000)) != kIOReturnSuccess) { endActiveArm(Trip::UnknownOwner); return false; }
    if (!rx.busy && arm.coverageTrial.declines.waiting.received) {
        uint64_t now;
        if (readExtendedGP2(arm.lastClock,now) && answerBlockAckRequest(now)) {
            arm.windowNs = arm.serviceNs;
            arm.serviceExit = ActiveTx::DeclineSent;
            return false;
        }
        if (!arm.live) return false;
    }
    return true;
}

/* A local winner has no family opening. It is qualified on a real guarded local window,
 * after two fresh native self elections and a drained fence. */
void ItlIwx::qualifyLocalTimeline(bool continuous)
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    uint32_t raw, uncertainty;
    uint64_t now;
    if (continuous && !rx.busy && !rx.windowsRetired && rxClock(raw,uncertainty) && advanceArmClock(raw,now))
        withPeer([&](auto &p) {
            auto &lock = p.relock;
            uint64_t rootRx = 0, next = 0;
            if (!lock.since || lock.due(iwx_boot_time_ns()) || lock.flapLimit ||
                p.reason != awdl_peer::Armed || p.demandTrip || p.report.withdraw ||
                p.report.evidence.reason || !p.nativeEnabled || !p.current151().size ||
                p.roles.consecutive != 2 || p.prediction.conflictUntilNs > iwx_boot_time_ns() ||
                (p.prediction.anchors && p.prediction.last.metric >= p.templates.summary[0].selfMetric) ||
                !admitTxWindow(p,now,rootRx,next,true)) return;
            const auto &w = arm.rootGrant.w;
            if (now < w.opening || now >= w.closing-awdl_shadow::guard ||
                now < arm.coverageTrial.coverage.start+awdl_shadow::guard ||
                now+awdl_shadow::guard >= arm.coverageTrial.coverage.expiry() ||
                !arm.owner.resume()) return;
            // The qualified local timeline retires the foreign plan.
            p.rootBeacons.detach();
            lock.finish(iwx_boot_time_ns(),true);
        });
}

bool ItlIwx::publishTxFrame(Token token, uint64_t latest, uint64_t dispatch, Revision revision, uint64_t observation)
{
    auto &arm = activeTx;
    OutgoingFrame out{token,latest,dispatch,revision,observation};
    if (!describePublishedFrame(out)) return false;
    dataLeaseSub = 0; // The check of the lease a data frame is at: 1 to 6, as set by the checks.
    if (!claimRingEntry(out) || !buildTxCommand(out)) return publicationRefused(out);
    out.beforeClock = mach_absolute_time();
    out.haveStamp = readExtendedGP2(out.dispatch,out.stamp);
    bool published = false;
    withPeer([&](auto &p) {
        published = passDoorbellChecks(p,out);
        if (published) ringDoorbell(p,out);
    });
    if (published) return true;
    if (out.ownArea) arm.bodies.unsent(out.area); // Never the device's (a data frame's by its choice).
    mbuf_freem(out.m);
    if (!out.ready) arm.owner.revoke(Trip::UnknownOwner);
    return publicationRefused(out);
}

/* The arm's state is checked twice, on entry and again at the doorbell. Names which part
 * of it stands against a frame. */
nan_silence::Gate ItlIwx::armStateGate()
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    return !arm.live ? Gate::ArmEnded : arm.pause.active() ? Gate::Paused :
        privateRx.session != 2 ? Gate::NoReceiveSession : Gate::QueueOrToken;
}

/* A refused frame names the step that refused it, and no refusal passes unnamed: for a
 * sync frame of ours the single check that stopped it, for a data frame the step of the
 * hand-over. Always false, so a refusal can be returned with it. */
bool ItlIwx::publicationRefused(const OutgoingFrame &out)
{
    auto &arm = activeTx;
    if (!out.data && !out.response) nanSilence.stoppedAtGate(out.gate,iwx_boot_time_ns());
    if (!out.data && !out.response) arm.owner.publicationRefusal = out.step;
    if (out.data) dataLeaseStep = uint8_t(out.step); // The step that refused a data frame.
    return false;
}

/* Says what is to be published: a sync frame, an answer or a data frame, and for a data
 * frame its body area and whether several packets are bundled. False: the data frame's
 * area or bundle is not sound; nothing is noted, because no step has begun. */
bool ItlIwx::describePublishedFrame(OutgoingFrame &out)
{
    auto &arm = activeTx;
    out.response = arm.coverageTrial.reply;
    out.data = dataPending;
    if (out.data) dataRefusal = awdl_data::Transport;
    out.timePublish = iwx_boot_time_ns();
    // A data frame comes with the body area its choice took; its packets lie with it.
    out.dataFrameArea = out.data ? dataArea : -1;
    if (out.data && (out.dataFrameArea < 0 || unsigned(out.dataFrameArea) >= arm.bodies.areas)) return false;
    const auto &dataBundle = dataBundles[out.data ? out.dataFrameArea : 0]; // read for a data frame only
    // The bundled command and payload both describe the assembled frame.
    out.bundled = out.data && dataBundle.count > 1;
    out.airBytes = out.bundled ? dataBundle.bytes : arm.frame.bytes;
    out.airSize = out.bundled ? dataBundle.size : unsigned(arm.frame.size);
    out.airHeader = out.data ? awdl_data::airHeader(dataBundle,arm.frame) : arm.frame.bytes;
    static_assert(awdl_data::Bundle::baseBody <= 4096 && awdl_data::Bundle::maxBody <= 3*4096 &&
                  awdl_data::Bundle::headerBytes == 26, "the body of a bundle fits the region the device reads it from");
    // A body longer than a page is read from the region of three pages, and only when that exists.
    out.longBody = out.bundled && out.airSize-26 > 4096;
    if (out.bundled && (out.airSize > sizeof(dataBundle.bytes) || out.airSize <= 26 || memcmp(out.airBytes+4,arm.frame.bytes+4,18) ||
                    !dataBundle.headerSound(arm.frame) ||
                    (out.longBody && (!arm.bundleRegion() || out.airSize-26 > 3*4096)))) return false;
    out.frameAw = out.data || out.response ? 0 : awdl_prediction::u16(arm.frame.bytes+43+29);
    out.mif = !out.data && !out.response && arm.frame.bytes[30] == 3;
    if (out.mif) out.frameAw -= out.frameAw%4;
    return true;
}

/* Finds the queue the token names and the entry of its ring the frame takes. One frame is
 * at the device over all queues, except the further frames of a unit that is out on the
 * peer queue. False: refused; out.step and out.gate name the check. */
bool ItlIwx::claimRingEntry(OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    // A refused sync frame names the step that refused it.
    out.step = RootBlock::Size;
    // Set before each check a sync frame can fail.
    out.gate = Gate::FrameSize;
    if (arm.frame.size > maxPublishedBytes(out.data,out.response,out.mif,arm.mode)) return false;
    out.step = RootBlock::State;
    // The token names the queue: that of station 3, or the peer queue for
    // unicast data to the data peer.
    out.queue = arm.queueOf(out.token.queue);
    out.gate = rxHealthy() ? armStateGate() : Gate::ReceiveUnhealthy;
    if (!arm.live || arm.pause.active() || !rxHealthy() || !arm.bodies.areas || privateRx.session != 2 ||
        !out.queue || out.token.index != arm.attempts || out.token.index >= arm.capacity ||
        (out.queue != static_cast<ActiveTx::Queue *>(&arm) && (!out.data || (arm.frame.bytes[4]&1))) ||
        arm.frame.size < (out.response ? (arm.frame.bytes[25] == 2 ? 30u : 33u) : 40u)) return false;
    auto &q = *out.queue;
    out.onPeer = arm.dataQueueId(q.qid);
    out.step = RootBlock::Device;
    out.gate = Gate::DeviceRing;
    auto &ring = com.txq[q.qid];
    out.index = ring.cur & (ring.ring_count-1);
    auto &entry = ring.data[out.index];
    // One frame at the device over both queues: a publication is refused while either ring
    // holds one.
    bool otherHolds = false;
    if (out.onPeer) otherHolds = arm.qid >= 0 && com.txq[arm.qid].queued;
    else otherHolds = arm.peerTx.qid >= 0 && com.txq[arm.peerTx.qid].queued;
    if (&q!=&arm.peerTx && arm.peerTx.qid>=0 && com.txq[arm.peerTx.qid].queued) otherHolds = true;
    if (&q!=&arm.xTx && arm.xTx.qid>=0 && com.txq[arm.xTx.qid].queued) otherHolds = true;
    // Nor while a queue set aside holds one, which it never should.
    for (const auto &aside : arm.peerAside) otherHolds |= aside.qid >= 0 && com.txq[aside.qid].queued;
    // But a further frame of the unit that is out on the peer queue, up to its plan.
    // Only while every frame of the unit is still out: the owner holds the unit and none of its frames has ended.
    out.follow = arm.trainFollow && out.data && out.onPeer && arm.unit.given && arm.unit.given < arm.unit.planned && !arm.unit.ended &&
        arm.owner.dmaOutstanding() && ring.queued == int(arm.unit.given) && !entry.m;
    // A further frame that may not follow is refused and nothing else happens: the unit goes on as it is.
    if (arm.trainFollow && !out.follow) return false;
    // The second unit may only join the same
    // live reservation, before any report or flush, with ledger credit.
    if (out.follow && (!arm.owner.fence.owner.matches(out.token) || arm.owner.fence.requested ||
        arm.owner.fence.recovering || arm.train.out()!=arm.unit.given || arm.bodies.out()!=arm.unit.given ||
        unsigned(ring.queued)+1 >= unsigned(ring.ring_count) ||
        arm.unit.given >= awdl_flight::Pipeline::limit(flightBoot.depth.allowed(),
            arm.bodies.areas,unsigned(ring.ring_count),true))) return false;
    if ((out.follow ? ring.queued >= int(arm.unit.planned) : ring.queued != 0) || entry.m || ring.qid != q.qid || otherHolds ||
        unsigned(ring.cur) != (q.baseIndex+q.given)%getTxQueueSize()) {
        arm.owner.dmaFault = true;
        arm.owner.revoke(Trip::UnknownOwner);
        return false;
    }
    return true;
}

/* Names the rate of a data frame in its command: the step of the rate ladder and the
 * width, or no rate at all where the device places the frame itself. False: the frame is
 * not for the aggregation trial's queue and was given back. */
bool ItlIwx::nameDataRate(OutgoingFrame &out, iwx_tx_cmd_gen3 *tx, unsigned antennas)
{
    auto &arm = activeTx;
    auto &q = *out.queue;
    // Gen3 legacy OFDM indices start at 6 Mb/s; index four selects 24 Mb/s.
    using namespace awdl_data;
    unsigned bits = IWX_RATE_MCS_LEGACY_OFDM_MSK | iwx_rate2idx(dataRate == Legacy54 ? 108 : 48);
    if (dataRate == Ht4 || dataRate == Ht7) bits = IWX_RATE_MCS_HT_MSK | (dataRate == Ht4 ? 4 : 7);
    if (dataRate == Vht4 || dataRate == Vht7) bits = IWX_RATE_MCS_VHT_MSK | (dataRate == Vht4 ? 4 : 7);
    // On a context of 80 MHz a VHT frame for one peer uses the whole width. Frames
    // for a group and the legacy steps stay at 20 MHz on the control channel.
    auto &width = arm.coverageTrial.channelSwitch.width;
    // On the peer queue no wider than its configuration in force states; without the
    // rate configuration part as on the queue of station 3.
    dataWide = !(arm.frame.bytes[4]&1) && width.sends(dataRate == Vht4 || dataRate == Vht7) &&
        (!out.onPeer || peerQueue.sendsWide(true));
    if (dataWide) {
        bits |= IWX_RATE_MCS_CHAN_WIDTH_80;
        ++width.sent;
    }
    tx->rate_n_flags = htole32(bits | ((antennas & -antennas) << IWX_RATE_MCS_ANT_POS));
    // On the peer queue whose station the device took the rate
    // configuration for, a single unicast frame names no rate: the device chooses
    // rate and width. Its fence was taken at the lowest rate of the configuration.
    // Not while the device's choice pauses.
    dataByDevice = peerQueue.devicePlaces(out.onPeer && !out.bundled && !(arm.frame.bytes[4]&1),iwx_boot_time_ns());
    if (dataByDevice) {
        if (dataWide) { --width.sent; dataWide = false; }
        tx->flags = htole16(IWX_TX_FLAGS_ENCRYPT_DIS);
        tx->rate_n_flags = 0;
    }
    // No host rate or checksum request on the
    // unencrypted 44 peer queue. Keep the actual header and PAD.
    if (nanAmpdu.selected) {
        if (&q!=&arm.peerTx || out.bundled || out.airSize>nan_ampdu::Trial::maxFrame ||
            (out.airHeader[4]&1) || (out.airHeader[1]&0x40)) {
            mbuf_freem(out.m);
            return false;
        }
        if (dataWide) { --width.sent; dataWide=false; }
    }
    // On the route a frame names no rate: the device places it.
    // With named rates also an A-MSDU of the route.
    nanRoutePlaces(tx,out.onPeer && (AWDL_PART_NAN_ROUTE_RATE || !out.bundled) && !(arm.frame.bytes[4]&1),
                   (antennas & -antennas) << IWX_RATE_MCS_ANT_POS,out.token.queue);
    return true;
}

/* Takes the area the frame's body is copied into. False: none fits; the frame's copy is
 * given back, and so is an area taken here. */
bool ItlIwx::takeBodyArea(OutgoingFrame &out, unsigned hdrLen)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    /* The body goes into an area that is free. From here to the end
     * of this function the area is filled and not yet the device's; it becomes the device's at
     * the doorbell below, and is free again if the frame is not published. */
    // A data frame's area was taken by its choice, which also gives it back; any
    // other frame takes one here and gives it back here.
    out.ownArea = !out.data;
    out.area = out.ownArea ? arm.bodies.take(out.longBody) : out.dataFrameArea;
    out.gate = Gate::BodyArea;
    if (out.area < 0 || out.airSize-hdrLen > (out.longBody ? awdl_flight::TallBytes : awdl_flight::SmallBytes) ||
        (out.longBody && unsigned(out.area) >= arm.bodies.tallAreas)) {
        if (out.ownArea && out.area >= 0) arm.bodies.unsent(out.area);
        mbuf_freem(out.m);
        return false;
    }
    return true;
}

/* Builds the transmit command and its descriptor in driver storage, copies the body into
 * its area and hands the memory to the device's side. For a data frame it names the rate,
 * or leaves the choice to the device. False: refused, with nothing left allocated. */
bool ItlIwx::buildTxCommand(OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    auto &q = *out.queue;
    auto &ring = com.txq[q.qid];
    auto &entry = ring.data[out.index];
    const auto antennas = iwx_fw_valid_tx_ant(&com);
    nanRouteAllAntennas = antennas; // For a level with two streams.
    out.gate = Gate::Antennas;
    if (!antennas) return false;
    out.gate = Gate::Memory;
    out.m = nullptr;
    if (mbuf_gethdr(MBUF_DONTWAIT,MBUF_TYPE_DATA,&out.m)) return false;
    if (mbuf_copyback(out.m,0,out.airSize,out.airBytes,MBUF_DONTWAIT)) {
        mbuf_freem(out.m);
        return false;
    }
    // Retain the exact copy length with this descriptor.
    mbuf_pkthdr_setlen(out.m,out.airSize);
    // The command and its descriptor are built in driver-owned storage, not on the stack.
    // Publication is serialized by the command gate.
    auto &cmd = publishTxCommand;
    memset(&cmd,0,sizeof(cmd));
    cmd.hdr.cmd = IWX_TX_CMD;
    cmd.hdr.qid = q.qid;
    cmd.hdr.idx = out.index;
    auto *tx = reinterpret_cast<iwx_tx_cmd_gen3 *>(cmd.data);
    // Readiness pins TX v10. The v8 header names its reserved tail ttl.
    // v10 has no on-air TTL or per-command retry limit. The data rate requests no RTS.
    static_assert(offsetof(iwx_tx_resp,failure_rts) == 2 && offsetof(iwx_tx_resp,failure_frame) == 3 &&
                  offsetof(iwx_tx_resp,wireless_media_time) == 8 && offsetof(iwx_tx_resp,tx_queue) == 36 &&
                  offsetof(iwx_tx_resp,status) == 40 && sizeof(iwx_tx_resp) == 44,
                  "unexpected single-frame TX response");
    static_assert(offsetof(iwx_tx_cmd_gen3,dram_info) == 8 && offsetof(iwx_tx_cmd_gen3,rate_n_flags) == 16 &&
                  offsetof(iwx_tx_cmd_gen3,ttl) == 20 && offsetof(iwx_tx_cmd_gen3,hdr) == 28,
                  "unexpected TX command prefix");
    tx->len = htole16(out.airSize);
    tx->flags = htole16(IWX_TX_FLAGS_CMD_RATE | IWX_TX_FLAGS_ENCRYPT_DIS);
    const unsigned hdrLen = out.data ? 26 : 24;
    // An A-MSDU's command names no padding after the header, and has none.
    const bool plain = out.bundled;
    static_assert(kgp_bz::nanBundleCommandBytes(sizeof(cmd.hdr)+sizeof(*tx),26,true) == 58 &&
                  (kgp_bz::nanBundleAssist(26) & IWX_TX_CMD_OFFLD_AMSDU) && !(kgp_bz::nanBundleAssist(26) & IWX_TX_CMD_OFFLD_PAD) &&
                  kgp_bz::nanBundleAssist(26) == (IWX_TX_CMD_OFFLD_MH_SIZE(13) | IWX_TX_CMD_OFFLD_AMSDU), "the command of an A-MSDU");
    tx->offload_assist = htole32(plain ? kgp_bz::nanBundleAssist(hdrLen)
                                       : uint32_t(itlTxOffloadHeader(hdrLen) | (out.bundled ? IWX_TX_CMD_OFFLD_AMSDU : 0)));
    // Group receiver uses the no-ACK policy. Legacy OFDM index zero is 6 Mbit/s.
    tx->rate_n_flags = htole32(IWX_RATE_MCS_LEGACY_OFDM_MSK |
                              ((antennas & -antennas) << IWX_RATE_MCS_ANT_POS));
    if (out.data && !nameDataRate(out,tx,antennas)) return false;
    // The header the device sends is that of the frame on the air. For a bundle it is the
    // bundle's own, which carries the A-MSDU bit; with the header of the first packet the
    // receiver acknowledges the frame and cannot read it.
    const uint64_t timeCommand = iwx_boot_time_ns();
    memcpy(tx->hdr,out.airHeader,hdrLen);
    if (!takeBodyArea(out,hdrLen)) return false;
    auto &body = out.longBody ? arm.bodyMemory[out.area].tall : arm.bodyMemory[out.area].small;
    memcpy(body.vaddr,out.airBytes+hdrLen,out.airSize-hdrLen);
    // With the alias the frame's 44 leaves as 149, in the copy the device sends.
    if (awdl_link::alias() && !out.data && hdrLen == 24 && out.airSize >= 40 && awdl_link::awdlAction(out.airBytes,out.airSize) &&
        awdl_link::swapTlvs(static_cast<uint8_t *>(body.vaddr)+16,out.airSize-40,awdl_link::aliasWire())) {
        ++linkAliasTx;
        // On 6 the sequence names 6 where the link is, and 149 in the slots of the trial.
        if (awdl_link::aliasWire() == awdl_link::social &&
            awdl_link::trialList(static_cast<uint8_t *>(body.vaddr)+16,out.airSize-40,linkList149)) ++linkList149Tx;
    }
    const uint64_t timeCopied = iwx_boot_time_ns();
    auto &desc = publishTxDescriptor;
    memset(&desc,0,sizeof(desc));
    desc.num_tbs = htole16(3);
    desc.tbs[0].addr = htole64(entry.cmd_paddr);
    desc.tbs[0].tb_len = htole16(IWX_FIRST_TB_SIZE);
    desc.tbs[1].addr = htole64(entry.cmd_paddr+IWX_FIRST_TB_SIZE);
    // The command of an A-MSDU without padding ends with its header.
    const unsigned commandTail = sizeof(cmd.hdr)+sizeof(*tx)+hdrLen-IWX_FIRST_TB_SIZE;
    desc.tbs[1].tb_len = htole16(plain ? commandTail : _ALIGN(commandTail,4));
    desc.tbs[2].addr = htole64(body.paddr);
    desc.tbs[2].tb_len = htole16(out.airSize-hdrLen);
    out.ready = iwx_tx_publish_control(&ring,out.index,&desc,&cmd,plain);
    iwx_tx_update_byte_tbl(&com,&ring,out.index,out.airSize,3);
    iwx_dma_info *regions[]{&body,&ring.cmd_dma,&ring.desc_dma,&ring.bc_tbl};
    for (auto *region : regions)
        if (!region->cmd || region->cmd->synchronize(kIODirectionOut) != kIOReturnSuccess) out.ready = false;
    if (out.data) { // The parts of this hand-over.
        const uint64_t timeSynced = iwx_boot_time_ns();
        txTimes[0] += out.timePublish > dataSelectedNs ? out.timePublish-dataSelectedNs : 0;
        txTimes[1] += timeCommand-out.timePublish;
        txTimes[2] += timeCopied-timeCommand;
        txTimes[3] += timeSynced-timeCopied;
        ++txTimesCount;
        txTimesBytes += out.airSize;
    }
    return true;
}

/* The last checks before the doorbell, with the frame built and the device clock read:
 * the family state, the lease of the window, X and the NAN plan. Each sets out.step and
 * out.gate before it can fail. False: the frame does not go out. */
bool ItlIwx::passDoorbellChecks(awdl_peer::Input &p, OutgoingFrame &out)
{
    if (!familyStateAllowsFrame(p,out) || !rootElectionNamesUs(p,out) || !replyStillOwed(p,out)) return false;
    if (!frameHasSourceAndClock(p,out) || !xRouteAllowsFrame(p,out) || !armReadyForFrame(p,out)) return false;
    if (!leaseStillHolds(p,out)) return false;
    return publicationInTime(p,out) && planHasRoom(p,out);
}

/* The family's state at the doorbell: a master indication still has its template, the
 * sync is not disabled, and a tree in transition holds what depends on it. Also names
 * the kind of frame for the checks that follow. */
bool ItlIwx::familyStateAllowsFrame(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    out.step = RootBlock::Template;
    out.gate = Gate::MifTemplate;
    if (out.mif && (p.mi.serial != arm.miSerial || !p.mi.current(p.txMi151(iwx_boot_time_ns()),p.miLock(iwx_boot_time_ns())) ||
                !awdl_switch::served(awdlStationPrimary()) || !rxShadowChannel())) return false;
    out.blockPeer = nullptr;
    out.blockKind = nan_block::Outside;
    out.syncCheckNs = iwx_boot_time_ns();
    out.step = RootBlock::State;
    out.gate = Gate::SyncDisabled;
    if (arm.syncDisabled) return false;
    // Revalidate the confirmed lease at the doorbell, including data.
    if (!out.response) p.sampleTree(out.syncCheckNs); // Tree diagnostics only.
    out.transition = p.txTransition(out.syncCheckNs);
    // Unicast data and block-ack responses do not depend on our own sync frame or mode.
    // They are checked below against the peer's measured timeline and channel 44.
    out.unicastData = out.data && !(arm.frame.bytes[4]&1);
    out.independent = out.response || out.unicastData;
    // A root has no followed tree to bridge. Its sync frames and group data have their
    // own checks below.
    out.rootSync = !out.data && !out.response && arm.mode == Mode::Root;
    const bool rootFrame = !out.independent && arm.mode == Mode::Root;
    out.step = RootBlock::Lease;
    out.gate = Gate::TreeTransition;
    if (out.transition && !out.independent && !rootFrame && !p.mayBridge(out.syncCheckNs) &&
        (out.data || !p.silentPresence(out.syncCheckNs))) return false;
    return true;
}

/* What a root announces about itself, checked on the bytes that are about to go out. */
bool ItlIwx::rootElectionNamesUs(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    out.step = RootBlock::Election;
    out.gate = Gate::RootElection;
    if (out.rootSync) {
        // Last check on what we are about to announce: every election entry of a root
        // frame names us as root and sync master, at distance 0, with the family's
        // own self metric. Anything else is dropped and counted.
        uint8_t lone[40];
        const auto *own = arm.startOut && out.token.index == arm.startIndex ? p.rootTxElection(iwx_boot_time_ns(),lone) : p.selfElection();
        bool named = false, ours = own != nullptr;
        for (unsigned i=40; ours && i+3 <= arm.frame.size; i += 3+awdl_prediction::u16(arm.frame.bytes+i+1)) {
            if (arm.frame.bytes[i] != 24) continue;
            const auto *entry = arm.frame.bytes+i+3;
            named = true;
            ours = i+3+28 <= arm.frame.size && awdl_air::same(entry,privateRx.vif) &&
                awdl_air::same(entry+6,privateRx.vif) && !awdl_prediction::u32(entry+16) &&
                awdl_prediction::u32(entry+20) == awdl_prediction::u32(own+24) &&
                awdl_prediction::u32(entry+24) == awdl_prediction::u32(own+24);
        }
        if (!named || !ours) {
            ++p.familyRoot.framesRefused;
            return false;
        }
    }
    return true;
}

/* An answer to a block-ack request is sent only while what it answers still stands. */
bool ItlIwx::replyStillOwed(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    out.published151Ns = 0;
    if (out.response) {
        const auto *station = peerStationFor(arm.frame.bytes+4);
        if (arm.frame.bytes[25] == 2) {
            const auto tid = arm.frame.bytes[27]>>4;
            // A deleting frame either ends a session we hold, or tells
            // the link's peer that we hold none (NanRxBaOrphan). When only the first
            // passes, the second is never sent: on hardware the phone kept
            // sending aggregates under a session we had ended for X, was never told, never
            // asked anew, and 310 MB crawled at 0.7 MB/s without block acknowledgements.
            // If "told with a deleting frame" stays 0 while "not sent" grows, look here.
            const bool endsHeldSession = station && tid < 8 && station->sessions[tid].published;
            const bool tellsNoSession = !endsHeldSession && nanRxBaOrphan.owes(tid) &&
                kgp_bz::peerSame(arm.frame.bytes+4,nanPeerAddress,6);
            if (!endsHeldSession && !tellsNoSession) return false;
            const auto &windowOf = endsHeldSession ? *station : nanRxBaOrphanPeer;
            if (!out.haveStamp || delbaReplyWindowEnd(p,windowOf,out.stamp,out.syncCheckNs) <= out.latest) return false;
        } else if (arm.frame.bytes[27] == 0) {
            const unsigned tid = (arm.frame.bytes[29]>>2)&15;
            // A BAR received before publication invalidates the old grant.
            const auto *track = p.air.transmitter(arm.frame.bytes+4);
            if (!station || tid >= 8 || station->barRepair[tid].parameter() || !ownsRxBaSession(*station,tid) ||
                station->sessions[tid].clockDetached || (track && track->clockStart > station->sessions[tid].clockStart) ||
                p.knownDataPeer(station->peer,privateRx.vif,out.syncCheckNs) != station->token) return false;
        }
    }
    return true;
}

/* A sync frame needs the family's template it was built from, and every frame the device
 * clock that was read for it. */
bool ItlIwx::frameHasSourceAndClock(awdl_peer::Input &p, OutgoingFrame &out)
{
    using Gate = nan_silence::Gate;
    out.step = RootBlock::Template;
    if (!out.data && !out.response) {
        const auto source = out.rootSync ? (activeTx.startOut && out.token.index == activeTx.startIndex ? p.rootTx151(iwx_boot_time_ns()) : p.root151()) : p.dispatch151(out.syncCheckNs);
        out.gate = Gate::NoSyncSource;
        if (!source.size) return false;
        out.published151Ns = out.rootSync ? p.serviceEntryNs : source.bytes == p.saved151 ? p.savedAt : p.service151Ns;
    }
    // Recheck the selected route for every doorbell, including train tails.
    out.gate = Gate::NoDeviceClock;
    if (!out.haveStamp) return false;
    return true;
}

/* The frame's queue must match where the radio is at this device time: in an X stretch
 * of the map or on 44. A sync frame also announces only X slots that are proven. */
bool ItlIwx::xRouteAllowsFrame(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    out.onX = out.queue==&arm.xTx;
    if (nanX.open && !nanX.pending && (out.onX || (!out.data && !out.response))) {
        nanX.cancel(nanXCheck(p,out.syncCheckNs/1000));
        if (nanX.pending && !nanPeerTaskBusy) iwx_add_task(&com,systq,&nanPeerTask);
    }
    // Commands may sleep with a partially installed or retiring map.
    // Respect its X reservation through the restore acknowledgement.
    const bool mapped = nanX.running() && nanX.log.depth>=nan_service::LocalMap;
    const bool inX = mapped && nanX.plan.remaining(nanX.clock.at(uint32_t(out.stamp)));
    out.gate = Gate::XSlotRunning; // for a sync frame: X holds this stretch of the map
    if (out.onPeer && out.onX != linkRates.x) return false;
    if (out.onX && (nanRoutePosAtDevice < 2 || nanRoutePosAtDevice >= kgp_bz::NanRoutePositions ||
                !(nanRouteAllowedNow() & (1u << nanRoutePosAtDevice)))) return false;
    if (inX != out.onX || (out.onX && (!nanX.room(uint32_t(out.stamp),out.syncCheckNs/1000) ||
        !nanRouteCarries(arm.frame.bytes+4)))) return false;
    out.gate = Gate::XPending;
    if (!out.data && !out.response && nanX.open && nanX.pending) return false;
    // Check the bytes already built, including expiry between build and DMA.
    out.announced = 0;
    if (!out.data && !out.response) {
        out.gate = Gate::XChannelEntry;
        const auto *entries = arm.frame.bytes+PrefixCounts::channelEntries;
        for (unsigned i=0; i<16; ++i)
            if (entries[2*i]!=awdl_link::channel() && entries[2*i]) {
                if (entries[2*i]!=nanX.plan.primary) return false;
                out.announced |= 1u<<i;
            }
        out.gate = Gate::XNotProven;
        if (out.announced & ~returns.gate.proven(nanX,out.syncCheckNs/1000).mask) return false;
    }
    return true;
}

/* The built frame is in the device's memory, and the arm is live in a session. */
bool ItlIwx::armReadyForFrame(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    if (out.data && out.ready) dataRefusal = awdl_data::LeaseChanged;
    out.step = out.ready ? RootBlock::State : RootBlock::Device;
    out.gate = out.ready ? armStateGate() : Gate::DescriptorNotReady;
    if (!out.ready || !arm.live || arm.pause.active() || privateRx.session != 2) return false;
    out.step = RootBlock::Lease;
    return true;
}

/* What the frame was reserved under must still hold: with coverage, the coverage lease,
 * our role and the lease of the frame's own kind; without, the plain grant of a sync
 * frame. */
bool ItlIwx::leaseStillHolds(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    if (!arm.coverageTrial.coverage.up) return ungrantedFrameAllowed(p,out);
    if (!coverageAndRoleHold(p,out)) return false;
    if (out.data) return dataLeaseHolds(p,out);
    if (out.response) return replyWindowHolds(p,out);
    return syncGrantHolds(p,out);
}

/* The coverage lease is live at this device time, and our role still carries what
 * depends on it. */
bool ItlIwx::coverageAndRoleHold(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    const auto &coverage = arm.coverageTrial.coverage;
    out.step = RootBlock::Coverage;
    out.gate = Gate::CoverageLease;
    if (!out.haveStamp || !coverage.live(out.stamp) || !rxHealthy() || !awdl_switch::served(awdlStationPrimary()) ||
        !rxShadowChannel() || !awdlChannels.freshConcurrent44() || p.demandTrip) return false;
    // Our mode, a relock or a lost root silence our sync frame and group data only.
    // Unicast data and replies use the same rule here as when they were reserved:
    // the peer's measured window, checked below, in any mode.
    out.step = RootBlock::Role;
    if (!out.independent) {
        // The three checks below, by the first that can stop the frame.
        const bool modeChanged = p.txMode() != arm.mode || arm.mode == Mode::Idle || arm.mode == Mode::Relocking;
        out.gate = modeChanged ? Gate::ModeChanged : arm.mode == Mode::Follower ? Gate::MasterLost : Gate::RootRefused;
        // What holds a follower's sync frame here.
        if (arm.mode == Mode::Follower)
            ++nanFollowWhy[p.txMode() != arm.mode ? 10 : !p.rootProfileValid ? 11 :
                p.air.lossCause(iwx_boot_time_ns()) ? 12 : 13];
        if (p.txMode() != arm.mode || arm.mode == Mode::Idle || arm.mode == Mode::Relocking) return false;
        if (arm.mode == Mode::Follower && (!p.rootProfileValid || p.air.lossCause(iwx_boot_time_ns()))) return false;
        // The frame for the real-time peer is asked with its own rule (startTxRefusal).
        const bool startFrame = arm.startOut && out.token.index == arm.startIndex;
        if (arm.mode == Mode::Root && (startFrame ? p.startTxRefusal(iwx_boot_time_ns()) : p.rootTxRefusal(out.syncCheckNs)) !=
            awdl_peer::Input::FamilyRootRole::ExitCauses)
            return false;
    }
    out.step = RootBlock::Lease;
    out.gate = Gate::GrantChanged;
    return true;
}

/* A data frame's lease: the destination's window and route, the rate it was built for
 * and the plan it was reserved under. dataLeaseSub names the check that stopped it. */
bool ItlIwx::dataLeaseHolds(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    const auto host = iwx_boot_time_ns();
    const auto track = trackForDestination(p,arm.frame.bytes+4);
    bool reactive = false;
    auto end = dataWindowEnd(p,track,out.stamp,host,nullptr,&reactive,arm.frame.bytes[4]&1);
    if (!out.follow && dataSlots[dataReservedSlot].resolveId && !out.onX)
        end=nan_resolve::window(arm.coverageTrial.advertised,out.stamp,end,nanPlan.slots());
    dataLeaseSub = 1;
    if (track < multicastTrack && nanRouteCarries(arm.frame.bytes+4)) {
        const auto &t = p.air.peers[track];
        out.blockKind = t.routePlan(nanLinkWide).at(t.timelineSlot(uint32_t(out.stamp),host));
        // The checked X window is
        // on its own PHY even outside the 80 MHz block of channel 44.
        if (out.onX && end) out.blockKind = nan_block::Other;
        if (out.blockKind == nan_block::Other && !out.onPeer) return false;
        if (nanAmpdu.selected && (out.blockKind!=nan_block::Own || !nanLinkWide ||
            nanPeerSwap || !nanAmpdu.profile.matches(t.rate.caps) ||
            (nanAmpdu.profile.both && !nanRouteBoth()))) return false;
        if (out.onPeer) out.blockPeer = &t;
    }
    if (out.onPeer) {
        if (nanAmpdu.selected && (!out.blockPeer || reactive || out.onX)) return false;
        // The ladder can move immediately after preparing a probe.
        // Check the actual command position too, including tails.
        if (out.blockKind == nan_block::Outside || (out.follow && out.blockKind != nanBlock.unit) ||
            (out.blockKind == nan_block::Other && (nanPeerSwap || nanBlock.gate.resume ||
             nanRoutePosAtDevice < 2 || nanRoutePosAtDevice >= kgp_bz::NanRoutePositions))) return false;
    }
    if (reactive != dataReactive) return false;
    if (reactive) {
        auto &budget = arm.coverageTrial.budget;
        if (!budget.allowsReply(host/1000,replyReserveUs)) return false;
    }
    dataLeaseSub = 2;
    // Group data rides on our sync frame's lease and the followed tree. A unicast
    // frame is leased by its destination's plan alone.
    const Revision current{p.generation,p.syncEpoch,p.txRevision};
    if (!out.unicastData && (!current.matches(arm.dataSyncRevision) ||
        p.prediction.observedNs != arm.dataSyncObservation || p.mi.serial != arm.dataSyncSerial ||
        p.air.revision != dataRevision)) return false;
    dataLeaseSub = 3;
    if (track < multicastTrack && p.air.peers[track].rate.selected() != dataRate) return false;
    dataLeaseSub = 4;
    if (!end || dataPlanSince != (track == multicastTrack ? p.air.master : p.air.peers[track]).planSince)
        return false;
    dataLeaseSub = 5;
    // Station frames that wait refuse a frame here as they
    // stop a pass, and not a frame for a sparse plan, as there.
    if (host > dataExpiryNs || end < dataFenceEnd+1000) return false;
    // A shortened lease must still
    // cover the reserved train margin at every doorbell.
    if (out.onX && !nan_service::Plan::tailFits(end,dataFenceEnd,arm.owner.reserved().us)) return false;
    dataLeaseSub = 6;
    if (stationFrameWaiting(host)) {
        if (!trackHasSparsePlan(p,track)) return false;
        ++dataSparse.counts[awdl_data::SparseSlots::DoorbellPassed];
    }
    return true;
}

/* A reply goes out inside the requester's own measured window on 44. */
bool ItlIwx::replyWindowHolds(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    // As at the request, not held for the acknowledgements.
    if (!arm.coverageTrial.budget.allowsReply(out.syncCheckNs/1000,arm.owner.reserved().us)) {
        if (arm.coverageTrial.budget.replyHeld) return false;
        ++nanReplyBesideAcks[1];
    }
    // The requester's own measured 44 window admits the reply, by the same
    // shared-slot rule that admitted the request.
    const auto *requester = p.air.heardTrack(arm.frame.bytes+4,out.syncCheckNs);
    awdl_data::WindowBlock replyBlock = awdl_data::WindowBlocks;
    if (!requester || !unicastWindowEnd(p,*requester,out.stamp,out.syncCheckNs,&replyBlock,
                                        arm.frame.bytes[25] != 2)) {
        if (requester && replyBlock == awdl_data::PeerSilent)
            ++arm.coverageTrial.channelSwitch.counters.toPeer[arm.frame.bytes[25] == 2 ?
                awdl_switch::Counters::RemovalSilent : awdl_switch::Counters::ReplySilent];
        return false;
    }
    if (arm.coverageTrial.channelSwitch.linked) {
        const auto slot = requester->slotAt(uint32_t(out.stamp),out.syncCheckNs);
        const bool inside = slot < 16 && (requester->a.channelMask & (1u<<slot));
        ++arm.coverageTrial.channelSwitch.counters.toPeer[inside ? awdl_switch::Counters::ReplyInside :
                                                        awdl_switch::Counters::ReplyOutside];
    }
    return true;
}

/* A sync frame's grant is the one it was planned under. */
bool ItlIwx::syncGrantHolds(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    if (p.generation != out.revision.generation || p.syncEpoch != out.revision.epoch ||
        p.txRevision != out.revision.replacement || arm.rootGrant.planReplaced ||
        arm.rootGrant.timingRevision != p.timingRevision ||
        (arm.mode == Mode::Follower && (p.prediction.observedNs != out.observation ||
            !arm.followerGrantMask || p.presenceSlots(out.frameAw,out.syncCheckNs) != arm.followerGrantMask)) ||
        (arm.mode == Mode::Root && servedSlots(p.prediction.series.nativePlan) != arm.rootGrant.mask)) return false;
    return true;
}

/* Without coverage only a sync frame goes out, under the grant of its mode. */
bool ItlIwx::ungrantedFrameAllowed(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    out.gate = Gate::NoGrant;
    if (out.data || p.txMode() != arm.mode || arm.mode == Mode::Idle || p.demandTrip ||
        (arm.mode == Mode::Follower && !p.followerCanPublish(arm.followerGrantMask,out.frameAw)) ||
        (arm.mode == Mode::Root && (arm.rootGrant.phase != awdl_shadow::Listening || arm.rootGrant.planReplaced ||
            !arm.rootGrant.afAllowed || arm.rootGrant.timingRevision != p.timingRevision ||
            !awdlChannels.freshConcurrent44() || arm.rootGrant.mask != servedSlots(p.prediction.series.nativePlan))) ||
        p.generation != out.revision.generation || p.syncEpoch != out.revision.epoch ||
        p.txRevision != out.revision.replacement || (arm.mode == Mode::Follower && p.prediction.observedNs != out.observation)) return false;
    return true;
}

/* Bounds the time of the doorbell after the DMA setup and the checks: the owner admits
 * the publication, the frame is not late, and what expires has not expired. */
bool ItlIwx::publicationInTime(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    out.checkUs = (mach_absolute_time()-out.beforeClock+999)/1000;
    out.step = RootBlock::Late;
    // Bound the time of the doorbell after DMA setup and the final peer check.
    out.kind = out.data ? TxOwner::Data : out.response ?
        (arm.frame.bytes[24] == 3 && arm.frame.bytes[25] == 1 ? TxOwner::Decline : TxOwner::Reactive) :
        out.mif ? TxOwner::Mif : TxOwner::Psf;
    out.gate = Gate::LateAdmission;
    if (out.haveStamp && !arm.owner.admitPublication(out.kind,out.stamp+out.checkUs)) return false;
    out.gate = Gate::LateClock;
    if (!out.haveStamp || out.stamp > out.latest || out.checkUs > out.latest-out.stamp) {
        arm.planner.miss(arm.mode == Mode::Follower,out.haveStamp ? LateCause::Publication : LateCause::PublicationClock,
                       out.haveStamp ? out.stamp : 0);
        if (out.mif) ++arm.mi.skips[unsigned(awdl_mif::Skip::Window)];
        if (out.data) dataRefusal = awdl_data::Deadline;
        ++arm.finalLate;
        return false;
    }
    // Enforce the short ACK lifetime after the final DMA and lease checks.
    out.publicationNs = iwx_boot_time_ns();
    if (out.data && dataSlots[dataReservedSlot].flow.protocol && out.publicationNs >= dataExpiryNs) return false;
    // The intake deadline still binds after DMA preparation.
    if (out.data && (arm.frame.bytes[4]&1) && (out.onX || out.publicationNs>=dataExpiryNs)) return false;
    // Check freshness at publication too.
    out.direct = out.data && !out.follow ? dataSlots[dataReservedSlot].resolveId : 0;
    if (out.direct && !nanResolve.ready(out.direct,out.airBytes+4,out.publicationNs/1000)) return false;
    out.publicationNsOrNow = iwx_boot_time_ns();
    out.gate = Gate::XNotProven;
    if (out.announced && (out.announced & ~returns.gate.proven(nanX,out.publicationNs/1000).mask)) return false;
    // Check before the X exception too, under the publication gate.
    out.gate = Gate::PlanCannotBuild;
    if (!nanPlan.canBuild()) return false;
    return true;
}

/* The NAN plan must leave room on 44 for the frame; for a sync frame outside the full
 * shape each refusal is counted. */
bool ItlIwx::planHasRoom(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    using Gate = nan_silence::Gate;
    out.gate = Gate::PlanRoom;
    // Every queue, including replies, group, sync and train tails.
    // The same checks, each counted for a sync frame
    // outside the full shape.
    if (!out.onX) {
        using W=nan_plan::Shape::Publish;
        auto &pub=nanPlan.publish;
        uint8_t why=W::Ok;
        const auto left=nanPlanRoom(p,uint32_t(out.stamp),out.publicationNs/1000,&why);
        const bool counted=!out.data && !out.response && nanPlan.log.kind!=nan_plan::Shape::Full;
        const bool waiting=counted && !nanPlan.published;
        if (counted) { ++pub.asked; pub.askedWaiting+=waiting; }
        if (left<=out.checkUs+64) {
            if (counted) ++pub.refused[left ? uint8_t(W::RoomShort) : why];
            return false;
        }
        out.gate = Gate::PlanSlot;
        if (counted && !(nanPlan.slots() & (1u<<((out.frameAw/4)%16)))) { ++pub.refused[W::Slot]; return false; }
        out.gate = Gate::PlanEntries;
        if (counted && slotsOn44(arm.frame.bytes+PrefixCounts::channelEntries)!=nanPlan.slots()) {
            ++pub.refused[W::Entries];
            return false;
        }
        if (counted) { ++pub.passed; pub.passedWaiting+=waiting; pub.fullRoom+=why==W::MapFull; }
    }
    return true;
}

/* Gives the frame to the device: the ring entry, the records of the unit and the body
 * area, then the doorbell, then the meters that count from it. */
void ItlIwx::ringDoorbell(awdl_peer::Input &p, OutgoingFrame &out)
{
    auto &arm = activeTx;
    auto &q = *out.queue;
    auto &ring = com.txq[q.qid];
    auto &entry = ring.data[out.index];
    q.slots[out.index] = out.token;
    q.positions[out.index] = uint16_t(ring.cur);
    replayEvidence[out.area] = {};
    ++q.given;
    entry.m = out.m;
    ++ring.queued;
    // The area is the device's until this frame ends, and the frame has its record.
    const awdl_flight::Key key = ActiveTx::flightKey(out.token,q.positions[out.index]);
    arm.bodies.given(out.area,key);
    // The first frame of a unit finds nothing out. A list of the order that still
    // names a frame has lost its step. Empty it and enter single-frame recovery.
    if (!out.follow && arm.train.out()) {
        ++flightBoot.stale;
        arm.train = {};
        flightBoot.depth.broke(awdl_flight::Depth::Order);
        ++flightBoot.seen.order; // already logged here, do not restart recovery on the next end
    }
    arm.train.given(key);
    ++flightBoot.framesGiven;
    if (!out.follow) flightBoot.unitGivenNs = iwx_boot_time_ns();
    if (!out.follow && out.data && out.onPeer) flightBoot.syncGap.unit();
    if (!out.follow) arm.unit.begin(out.data && out.onPeer ? arm.unit.planned : 1); // the first frame of its unit; a train's plan was set by its choice
    ++arm.unit.given;
    if (out.data) dataArea = -1; // No longer the frame being built.
    arm.flights[out.area] = awdl_flight::Record::of(key,
        out.data ? awdl_flight::Data : out.response ? awdl_flight::Reply : awdl_flight::Sync,
        out.airBytes,out.airSize,out.bundled,out.airSize,out.publicationNsOrNow);
    noteUnitBoundary(out);
    ring.cur = (ring.cur+1)%getTxQueueSize();
    iwx_dma_publish_barrier();
    arm.coverageTrial.txStartedNs = out.publicationNs;
    IWX_WRITE(&com,IWX_HBUS_TARG_WRPTR,(q.qid<<16)|ring.cur);
    resolveFlight[out.area]=out.direct;
    if (out.direct) nanResolve.published(out.direct,iwx_boot_time_ns()/1000);
    countOnLink(p,out);
    logDispatch(p,out);
    countPublishedFrame(p,out);
    arm.owner.beginDrain(iwx_boot_time_ns(),dataQueue.depth != 0);
    ++privateRx.submissions;
}

/* For the proof of the link: where in its slot the peer is when the frame is given, and
 * whether peer and radio stay on this channel into the next slot. */
void ItlIwx::noteUnitBoundary(const OutgoingFrame &out)
{
    auto &arm = activeTx;
    if (out.onPeer && out.blockPeer) {
        using L = awdl_flight::LinkProof;
        auto &proof = flightBoot.links[out.onX];
        if (arm.unit.given==1) ++proof.n[L::First];
        if (arm.unit.given==awdl_flight::Pipeline::Width+1) ++proof.n[L::Second];
        if (arm.unit.given>awdl_flight::Pipeline::Width) ++proof.n[L::Extended];
        const unsigned next = (out.blockPeer->timelineSlot(uint32_t(out.stamp),out.syncCheckNs)+1)%16;
        const auto tsf = nanX.clock.at(uint32_t(out.stamp));
        const unsigned localLeft = out.onX ? nanX.plan.remaining(tsf) :
            nanX.open ? nanX.plan.untilX(tsf) : UINT32_MAX;
        const bool stays = out.blockPeer->a.channelsKnown &&
            out.blockPeer->channels[next]==(out.onX ? nanX.plan.primary : awdl_link::channel()) &&
            (out.onX ? bool(nanX.observed & out.blockPeer->wideSlots & (1u<<next)) :
             out.blockPeer->routePlan(nanLinkWide).at(next)==out.blockKind);
        const unsigned peerLeft = awdl_air::slotUs-out.blockPeer->intoSlot(uint32_t(out.stamp));
        const unsigned following = localLeft>peerLeft ? 0 : out.onX ?
            nanX.plan.untilX(tsf+localLeft) : nanX.plan.remaining(tsf+localLeft);
        flightBoot.boundary[out.area] = awdl_flight::Boundary::at(out.stamp,peerLeft,localLeft,stays,following);
    }
}

/* What counts from the doorbell on the link the frame went out on: the NAN plan on 44,
 * the X stretch and its proof, the block of the peer's map, and the route. */
void ItlIwx::countOnLink(awdl_peer::Input &p, const OutgoingFrame &out)
{
    auto &arm = activeTx;
    if (!out.onX) {
        const auto at=uint32_t(out.stamp+(mach_absolute_time()-out.beforeClock+999)/1000);
        if (out.data && (arm.frame.bytes[4]&1)) {
            const auto w=nan_plan::GroupWindow::at(p.air.peers,at,out.publicationNs);
            const auto local=arm.coverageTrial.advertised.slotAt(out.stamp+uint32_t(at-out.stamp));
            dataInput.groupRx.output.published(out.publicationNs/1000,local,w.peer);
        }
        if (!nanPlanRoom(p,at,out.publicationNs/1000)) ++nanPlan.log.outside;
        if (!out.data && !out.response) nanPlan.sync(out.publicationNs/1000);
    }
    // Distinguish route demand from an AP upload.
    if (out.data && out.onPeer) {
        if (nanAmpdu.selected) nanAmpdu.given(out.publicationNs/1000,out.follow);
        if (out.airSize>1000) nanX.traffic.large = out.publicationNs/1000;
        // Count only published packets.
        replayOrigin[out.area].published(replayLog,out.onX);
        nanX.given(out.onX,out.follow,uint32_t(out.stamp),nan_service::fingerprint(out.airBytes,out.airSize));
        static_assert(kgp_bz::NanRoutePositions==7,"X VHT bins");
        if (out.onX) ++pauses.log.given[nanRoutePosAtDevice-2];
        if (out.onX && !out.follow) pauses.startX(nanX.plan.remaining(nanX.clock.at(uint32_t(out.stamp))));
    }
    if (!out.data && !out.response) {
        const auto *track = p.air.transmitter(nanPeerAddress);
        returns.sync(nanX,track && track->a.channelsKnown ? track->channels : nullptr,
                     arm.frame.bytes+PrefixCounts::channelEntries,out.announced,out.publicationNs/1000);
    }
    if (!out.data && !out.response && nanX.open && !nanX.pending) {
        // The first sync is still a clock marker. Open X TX only
        // after publishing both proven runs in the same frame.
        nanX.advertised = out.announced==nanX.plan.mask ? out.publicationNs/1000 : 0;
        auto &e = nanX.current();
        if (!e.firstSync) {
            e.firstSync = awdl_prediction::u32(arm.frame.bytes+32);
            e.syncSeq = awdl_prediction::u16(arm.frame.bytes+22)>>4;
        }
    }
    // Classify each published MPDU at its final GP2 check.
    if (out.data) nanBulk.txGp2 = uint32_t(out.stamp);
    if (out.blockPeer) {
        nanBlock.observe(*out.blockPeer,uint32_t(out.stamp),out.syncCheckNs,nanLinkWide);
        nanBlock.given(out.blockKind);
    }
    if (out.data) nanRouteGiven(); // The time with the device counts from here.
    // The role our sync frames leave in, noted at each change. A record only.
    else if (!out.response) nanRoleLog.note(iwx_boot_time_ns()/1000000,unsigned(arm.mode),p.air.master.distance,
                                        p.air.master.a.metric,p.familyRoot.selfMetric);
}

/* The dispatch in the arm's log, with where the root was at that moment, and the window
 * a frame bridged while the tree changes. */
void ItlIwx::logDispatch(awdl_peer::Input &p, const OutgoingFrame &out)
{
    auto &arm = activeTx;
    arm.coverageTrial.txStep = out.data ? awdl_session::DataTx : out.response ? awdl_session::DeclineTx : out.mif ? awdl_session::MifTx : awdl_session::PsfTx;
    const auto host = arm.coverageTrial.txStartedNs;
    const auto &master = p.air.master;
    const auto *root = master.distance ? p.air.peer(master.a.root) : &master;
    const unsigned slot = root ? root->slotAt(uint32_t(out.stamp+out.checkUs),host) : 16;
    arm.dispatchContext = {privateRx.session,unsigned(!!(com.sc_flags & IWX_FLAG_TE_ACTIVE)),slot,
        slot < 16 ? uint64_t(root->channels[slot]) : 0,
        arm.lastCompletionNs ? (host-arm.lastCompletionNs)/1000 : UINT64_MAX};
    if (out.mif && !out.data && !out.response && p.retainedMi.serial == p.mi.serial) ++p.retainedMifTx;
    if (!out.data && !out.response && p.silentPresence(host)) ++p.presenceDiagnostics.duringReset;
    arm.dispatchEndsSession = arm.owner.windowEnd()+awdl_shadow::guard >= arm.coverageTrial.coverage.txExpiry();
    arm.event(host,ActiveTx::Dispatch,out.kind,arm.owner.publicationLead(),arm.dispatchContext);
    p.profile.attemptInterval(host,true);
    p.sampleBridge(host,out.transition);
    if (out.transition) {
        const auto window = out.data ? arm.coverageTrial.advertised.opening +
            (out.stamp-arm.coverageTrial.advertised.opening)/awdl_air::slotUs*awdl_air::slotUs :
            arm.rootGrant.w.opening;
        const auto aw = out.data ? uint16_t(arm.coverageTrial.advertised.aw +
            4*((window-arm.coverageTrial.advertised.opening)/awdl_air::slotUs)) : uint16_t(arm.rootGrant.w.target);
        if (!p.lastBridgeWindow || p.lastBridgeAw != aw || host-p.lastBridgeWindow > 2*awdl_air::slotUs*1000) {
            ++p.report.evidence.bridgeWindows;
            p.lastBridgeWindow = host;
            p.lastBridgeAw = aw;
        }
    }
}

/* The published frame in the counters of its kind: for data how recently its peer was
 * heard, for a sync frame the presence it announced and the age of its template. */
void ItlIwx::countPublishedFrame(awdl_peer::Input &p, const OutgoingFrame &out)
{
    auto &arm = activeTx;
    const auto host = arm.coverageTrial.txStartedNs;
    if (out.data && dataTrack < multicastTrack) {
        const auto &peer = p.air.peers[dataTrack];
        // Classify once after the doorbell, with the checked destination still locked.
        const auto *dest = arm.frame.bytes+4;
        const auto *target = p.dataPeers.observed(dest,p.generation);
        const auto *station = peerStationFor(dest);
        auto heard = peer.seen;
        if (target) heard = MAX(heard,MAX(target->heardNs,target->seen));
        if (station) heard = MAX(heard,station->heardNs);
        // A packet sent again after its release from the peer queue was counted when it left first.
        if (!dataResent) dataStats.sentTo(host,heard,target && p.dataPeers.replacedAlias(*target,p.armEpoch));
        if (peer.sending(host)) dataStats.replyDelay.add(host-peer.lastDataRx);
        if (dataReactive) {
            auto &budget = arm.coverageTrial.budget;
            budget.replyHeld = replyReserveUs;
            ++dataStats.reactiveSent;
        }
    }
    if (!out.data && !out.response) {
        if (arm.mode == Mode::Follower && !p.txSlots(out.frameAw,out.syncCheckNs))
            ++p.report.evidence.presenceCurrentPlan;
        p.retainedSlots = servedSlots(p.txPlan(host));
        p.air.publishedPresence(host);
        arm.recordSyncAge(out.syncCheckNs-out.published151Ns);
    }
}

bool ItlIwx::handleTxResponsePacket(iwx_rx_packet *pkt)
{
    // The report, the word after it and the length of both are
    // judged in one place, for a report of the device and for one built from a block
    // acknowledgement notification.
    const size_t payload = iwx_rx_packet_payload_len(pkt);
    // An aggregate TX response has no individual result. Wait for BA
    // or the existing flush proof, never parse it as a single report.
    const auto *tx=reinterpret_cast<const iwx_tx_resp *>(pkt->data);
    if (payload>=sizeof(*tx) && tx->frame_count>1 && nanAmpdu.selected &&
        nanRouteQueue>=0 && activeTx.peerTx.qid==nanRouteQueue &&
        le16toh(tx->tx_queue)==unsigned(nanRouteQueue) &&
        payload>=offsetof(iwx_tx_resp,status)+size_t(tx->frame_count)*sizeof(tx->status)+4) return true;
    uint32_t after = 0;
    if (payload >= sizeof(iwx_tx_resp)+sizeof(after)) memcpy(&after,pkt->data+sizeof(iwx_tx_resp),sizeof(after));
    return handleTxReport(*reinterpret_cast<const iwx_tx_resp *>(pkt->data),after,payload);
}

bool ItlIwx::handleTxReport(const iwx_tx_resp &report, uint32_t after, size_t payload)
{
    auto &arm = activeTx;
    ReportedEnd reported{};
    reported.v7 = &report;
    reported.qid = le16toh(reported.v7->tx_queue);
    // The v7 names the queue of station 3 or the peer queue.
    auto *queue = arm.reportQueueOf(reported.qid);
    // A queue of ours removed with a report still owed, whose id the station did not take:
    // only that late report is ours, and it finishes nothing.
    if (!queue && AWDL_PART_PEER_QUEUE && owedReports.owes(reported.qid) && reported.qid < 32 && !(fBzQueueOwned & (1u<<reported.qid))) {
        uint32_t late;
        if (reported.v7->frame_count != 1 || payload != sizeof(*reported.v7)+sizeof(late)) return false;
        late = after;
        return owedReports.consumesLate(reported.qid,le32toh(late)&4095,0,iwx_boot_time_ns());
    }
    if (!queue) return false;
    reported.queue = queue;
    using FB = FlightBoot;
    ++flightBoot.rep[FB::RepSeen]; // Every report for a queue of ours, over the boot.
    // A trip closes the producer immediately. A terminal exact reply can still
    // fence the held descriptor before an intentional teardown completes.
    if (!arm.live && !arm.owner.dmaOutstanding()) { ++arm.stale; ++flightBoot.rep[FB::RepDead]; return true; }
    auto &ring = com.txq[reported.qid];
    if (!rxLifetime() || reported.v7->frame_count != 1 ||
        payload != sizeof(*reported.v7)+sizeof(reported.ssn)) {
        arm.owner.dmaFault = true;
        tripArm(Trip::UnknownOwner);
        return true;
    }
    reported.ssn = le32toh(after)&4095;
    reported.index = (reported.ssn-1)&(ring.ring_count-1);
    flightBoot.lastSsn = reported.ssn;
    if (reportOfEarlierFrame(reported) || !reportNamesFrameOut(reported) || !reportIsInOrder(reported)) return true;
    endReportedFrames(reported);
    return true;
}

/* True: the report is for a frame of an earlier interval or an earlier lifetime of the
 * queue. It is counted and finishes nothing. */
bool ItlIwx::reportOfEarlierFrame(ReportedEnd &reported)
{
    auto &arm = activeTx;
    auto &q = *reported.queue;
    auto &ring = com.txq[reported.qid];
    using FB = FlightBoot;
    /* A v7 carries the low 12 producer bits, not a host token. Check the
     * previous interval before looking up a possibly overwritten physical slot.
     * Not for a report that names a frame queued now. The check takes the
     * `previousLength` positions before the base for the interval before. An interval ends after a
     * count of units; with one frame to a unit two intervals stay far below the 4096 positions the
     * report can name. With trains they do not: once the frames of the interval before and of this
     * one pass 4096 together, the positions of this interval fall into that range, and the report of
     * a frame that is out would be dropped here without a word, and its frame would never end. A frame that
     * is queued now, of this arm, at the position the report names, is the frame the report is for. */
    const bool queuedNow = ring.queued > 0 && ((reported.index-unsigned(ring.tail))&(ring.ring_count-1)) < unsigned(ring.queued) &&
        ring.data[reported.index].m && q.slots[reported.index].epoch == arm.epoch && q.slots[reported.index].queue == reported.qid &&
        ((q.positions[reported.index]+1u)&4095) == reported.ssn;
    if (awdl_flight::reportOfIntervalBefore(q.baseIndex,q.previousLength,reported.ssn,queuedNow)) { ++arm.stale; ++flightBoot.rep[FB::RepInterval]; return true; }
    if (awdl_flight::reportOfIntervalBefore(q.baseIndex,q.previousLength,reported.ssn,false)) ++flightBoot.rep[FB::RepSpared];
    // The late report of a frame released in an earlier lifetime of this queue id.
    if (AWDL_PART_PEER_QUEUE && owedReports.consumesLate(reported.qid,reported.ssn,q.lifetime,iwx_boot_time_ns())) { ++arm.stale; ++flightBoot.rep[FB::RepLate]; return true; }
    return false;
}

/* The entry the report names must be this arm's, and its frame still out. False: the
 * report named another owner, which ends the arm, or a frame that ended before. */
bool ItlIwx::reportNamesFrameOut(ReportedEnd &reported)
{
    auto &arm = activeTx;
    auto &q = *reported.queue;
    auto &ring = com.txq[reported.qid];
    using FB = FlightBoot;
    reported.token = q.slots[reported.index];
    if (reported.token.epoch != arm.epoch || reported.token.queue != reported.qid ||
        ((q.positions[reported.index]+1u)&4095) != reported.ssn) {
        arm.owner.dmaFault = true;
        tripArm(Trip::UnknownOwner);
        return false;
    }
    if (reported.token.index < arm.attempts && !ring.data[reported.index].m) {
        ++arm.duplicates;
        ++flightBoot.rep[FB::RepDuplicate];
        // A report for a frame after its completion was its proof.
        // Also for the last frame proved on a queue set aside.
        if (!completionProof.lateReport(unsigned(reported.token.epoch),reported.token.index) &&
            peerQueue.lateOnAside(awdl_peerq::CompletionProof::key(unsigned(reported.token.epoch),reported.token.index)))
            completionProof.fail();
        if (AWDL_PART_PEER_QUEUE) owedReports.lateInLifetime(reported.qid,q.positions[reported.index],q.lifetime,iwx_boot_time_ns());
        // The completion of a frame that was released on the flush answer. Its memory is
        // free already and nothing of it is touched here. A failed transmission can mean a
        // try after the radio left 44, and ends the arm as it does for a completion that
        // came in time. A transmission that succeeded is counted, and the arm goes on.
        if (arm.coverageTrial.channelSwitch.counters.completedAfterRelease(reported.token.index,
                le16toh(reported.v7->status.status)&IWX_TX_STATUS_MSK,IWX_TX_STATUS_FAIL_FIFO_FLUSHED,
                IWX_TX_STATUS_SUCCESS,IWX_TX_STATUS_DIRECT_DONE))
            tripArm(arm.owner.failFlush(FlushCause::Reply));
        return false;
    }
    return true;
}

/* False: the report is out of order, which ends the arm. Sets how many frames of a train
 * the report passes. */
bool ItlIwx::reportIsInOrder(ReportedEnd &reported)
{
    auto &arm = activeTx;
    auto &q = *reported.queue;
    auto &ring = com.txq[reported.qid];
    using FB = FlightBoot;
    /* The report is for the oldest frame out. With a train out there
     * are several frames queued, all of one unit; a report for any but the oldest is a fault,
     * counted as an end out of order. */
    const bool trainOut = ring.queued > 1 && ring.queued <= int(arm.unit.given) && arm.unit.given > 1;
    /* The number in the report is the device's reclaim point: it has let go
     * of every frame of the queue before it. A report that names a frame of the train behind the
     * oldest one therefore ends the frames before it too. They are of the same unit, queued, each at
     * the position after the one before. They end below, oldest first, each once and by its own key,
     * with a synthetic flush status. The SCD SSN proves
     * reclaim only. No TX status applies to these earlier frames. */
    reported.passed = 0;
    if (trainOut && reported.token.index+1 == arm.attempts && ring.data[reported.index].m && ring.tail != int(reported.index)) {
        const unsigned before = awdl_flight::framesBeforeReclaim(unsigned(ring.tail),reported.index,unsigned(ring.queued),ring.ring_count);
        bool whole = before != awdl_flight::NotQueued;
        for (unsigned i = 0; whole && i < before; ++i) {
            const unsigned at = (unsigned(ring.tail)+i)&(ring.ring_count-1);
            whole = ring.data[at].m && q.slots[at].matches(reported.token) &&
                q.positions[at] == uint16_t((q.positions[reported.index]+getTxQueueSize()-(before-i))%getTxQueueSize());
        }
        if (whole) reported.passed = before;
    }
    if (reported.token.index+1 != arm.attempts || !ring.data[reported.index].m || (ring.queued != 1 && !trainOut) ||
        (ring.tail != int(reported.index) && !reported.passed)) {
        if (trainOut && ring.data[reported.index].m && ring.tail != int(reported.index)) {
            ++flightBoot.outOfOrder;
            flightBoot.depth.broke(awdl_flight::Depth::Order);
            ++flightBoot.seen.order; // already logged here, do not restart recovery on the next end
        }
        ++flightBoot.rep[FB::RepRefused];
        arm.owner.dmaFault = true;
        tripArm(Trip::UnknownOwner);
        return false;
    }
    return true;
}

/* Ends the frame the report names, and before it the frames of its train that the
 * report passed. */
void ItlIwx::endReportedFrames(ReportedEnd &reported)
{
    auto &arm = activeTx;
    auto &q = *reported.queue;
    auto &ring = com.txq[reported.qid];
    using FB = FlightBoot;
    uint64_t now;
    if (!readFenceTime(arm.owner,now)) { tripArm(Trip::UnknownOwner); return; }
    // A completion in ring order after a released frame: its report will not come.
    if (AWDL_PART_PEER_QUEUE) owedReports.laterCompletion(reported.qid,iwx_boot_time_ns());
    const auto status = le16toh(reported.v7->status.status)&IWX_TX_STATUS_MSK;
    recordHeldFrame(now);
    const auto host = iwx_boot_time_ns();
    arm.event(host,ActiveTx::V7,arm.owner.kind,status);
    arm.lastCompletionNs = host;
    if (!arm.owner.fence.lateSuccess && (status == IWX_TX_STATUS_SUCCESS || status == IWX_TX_STATUS_DIRECT_DONE) &&
        (now > arm.owner.fence.end || host-arm.coverageTrial.txStartedNs >
            (arm.owner.fence.end-arm.owner.fence.dispatch)*1000)) {
        arm.owner.fence.lateSuccess = true;
        ++arm.owner.lateOnAir[arm.owner.kind];
    }
    dataReportedRate = le32toh(reported.v7->initial_rate); // The rate word of the report.
    if (reported.passed) { // The frames before the reclaim point, oldest first.
        ++flightBoot.rep[FB::RepPassed];
        const unsigned oldest = unsigned(ring.tail), synthetic = IWX_TX_STATUS_FAIL_FIFO_FLUSHED;
        for (unsigned i = 0; i < reported.passed; ++i) {
            const unsigned at = (oldest+i)&(ring.ring_count-1);
            ++flightBoot.rep[FB::RepPassedFrames];
            const int area = arm.bodies.find(ActiveTx::flightKey(reported.token,q.positions[at]));
            if (area>=0) replayEvidence[area].reclaimed = true;
            finishTxFrame(reported.token,at,now,synthetic,0,0,0);
            // an end that closed the arm or took more than its frame: the frame of the report is left to the close
            if (!ring.data[reported.index].m || !q.slots[reported.index].matches(reported.token) || ring.tail != int((at+1)&(ring.ring_count-1))) return;
        }
    }
    ++flightBoot.rep[FB::RepEnded];
    finishTxFrame(reported.token,reported.index,now,le16toh(reported.v7->status.status)&IWX_TX_STATUS_MSK,
                   le16toh(reported.v7->wireless_media_time),reported.v7->failure_frame,reported.v7->failure_rts);
}

// Whether the completion of this frame stands for its flush, and the
// proof itself. The frame is one of the peer queue, the only one queued; it completed as
// sent or as failed with tries, was not held, and the session it was given to the device
// in still runs.
bool ItlIwx::completionProvesFlush(awdl_tx::TxOwner &owner, Token token, uint64_t now)
{
    auto &arm = activeTx;
    auto &proof = completionProof;
    using P = awdl_peerq::CompletionProof;
    const auto &cover = arm.coverageTrial.coverage;
    const bool onPeer = &owner == &arm.owner && arm.dataQueueId(int(token.queue));
    // On the NAN link a data frame of the link's own queue takes the
    // same proof. It is the frame whose completion the data cycle has just taken.
    const bool onLink = AWDL_PART_LINK_COMPLETION_PROVES && !onPeer && &owner == &arm.owner &&
        dataCycle.reapedNs && !dataCycle.flushedNs;
    if (!(onPeer || onLink) || !AWDL_PART_PEER_COMPLETION_PROVES || proof.off) return false;
    const auto &ring = com.txq[token.queue];
    const unsigned status = owner.fence.status & IWX_TX_STATUS_MSK;
    const bool sent = status == IWX_TX_STATUS_SUCCESS || status == IWX_TX_STATUS_DIRECT_DONE ||
        status == IWX_TX_STATUS_FAIL_SHORT_LIMIT || status == IWX_TX_STATUS_FAIL_LONG_LIMIT;
    // The first condition that refuses is counted.
    if (!owner.fence.matched) return proof.refuse(P::NotMatched);
    if (owner.fence.recovering || owner.fence.heldFlush || !arm.live || owner.reason() != Trip::None) return proof.refuse(P::Held);
    if (owner.dmaOutstanding()) return proof.refuse(P::WithDevice);
    if (owner.fence.requested || flushInProgress.command) return proof.refuse(P::FlushBusy);
    if (!sent) return proof.refuse(P::Status);
    if (!P::ringEmpty(ring.queued,unsigned(ring.tail),unsigned(ring.cur),ring.ring_count)) return proof.refuse(P::RingNotEmpty);
    if (!(privateRx.session == 2 && cover.up && cover.start <= owner.fence.dispatch)) return proof.refuse(P::OutOfSession);
    if (!(owner.fence.completed < owner.fence.end)) return proof.refuse(P::PastFence);
    if (!owner.completionProves(token,now)) return proof.refuse(P::Fence);
    proof.took(unsigned(token.epoch),token.index);
    return true;
}

// The answer to the flush proved that the device has let go of the held frame: its read
// position moved to the producer and the frame was the only one queued. The device sends
// no completion for such a frame. It is released here as after a completion that reports
// it dropped. The read position has passed the frame's descriptor, so the device reads
// nothing of it again; the station's flush path of this driver frees frames on the same
// proof. A completion that still comes finds the slot empty and frees nothing.
void ItlIwx::releaseFlushedFrame(Token token, uint64_t now, uint16_t before, uint16_t after)
{
    auto &arm = activeTx;
    // The proof is taken on the queue the frame is on.
    auto *queue = arm.queueOf(token.queue);
    if (!queue || !queue->given || !arm.owner.dmaOutstanding() ||
        !arm.owner.fence.heldFlush || !arm.owner.fence.owner.matches(token)) return;
    auto &q = *queue;
    auto &ring = com.txq[q.qid];
    if (!ring.ring_count) return;
    // The frame at the device is the last one given to its queue.
    // Or the frames of one unit, the last of them the last one given. Every
    // one of them is checked before any is released.
    const unsigned out = unsigned(ring.queued);
    const unsigned position = (q.baseIndex+q.given-1)%getTxQueueSize();
    const unsigned index = position&(ring.ring_count-1);
    // By the ring's own facts, and a refusal is counted by its reason.
    if (!out || out > awdl_flight::AreasMost) { ++flightBoot.releaseRefused[0]; return; }
    if (token.index+1 != arm.attempts) { ++flightBoot.releaseRefused[1]; return; }
    if (((ring.tail+out-1)&(ring.ring_count-1)) != int(index)) { ++flightBoot.releaseRefused[2]; return; }
    for (unsigned i = 0; i < out; ++i) {
        const unsigned at = (ring.tail+i)&(ring.ring_count-1);
        if (!q.slots[at].matches(token) || !ring.data[at].m ||
            q.positions[at] != uint16_t((position+getTxQueueSize()-(out-1-i))%getTxQueueSize())) { ++flightBoot.releaseRefused[3]; return; }
    }
    arm.coverageTrial.channelSwitch.counters.heldFlushReleased(token.index);
    // The device owes these frames' reports until they come or a later frame of the queue completes.
    if (AWDL_PART_PEER_QUEUE) owedReports.released(unsigned(q.qid),position,q.lifetime,iwx_boot_time_ns());
    // A flush can cover only a suffix of the live train.
    // The last frame ends the unit. Keep the original bounds through all releases.
    const uint16_t producer = uint16_t(ring.cur);
    for (unsigned i = 0; i < out; ++i) {
        const unsigned at = ring.tail&(ring.ring_count-1);
        if (!ring.data[at].m || !q.slots[at].matches(token)) { ++flightBoot.releaseRefused[4]; return; } // an end took more than its own frame: stop
        const int area = arm.bodies.find(ActiveTx::flightKey(token,q.positions[at]));
        if (area>=0) replayEvidence[area].returned =
            nan_replay::flushed(before,after,producer,out,q.positions[at]);
        routeFlushAnswered = true; // This end is made here, from the flush's answer alone.
        finishTxFrame(token,at,now,IWX_TX_STATUS_FAIL_FIFO_FLUSHED,0,0,0);
    }
}

// Prove the entire prefix before completing its first
// frame. Feed only exact successes through the serialized report path.
void ItlIwx::nanTxBa(const iwx_compressed_ba_notif &ba, size_t length)
{
    auto &arm=activeTx;
    auto &peerTxQueue=arm.peerTx;
    auto &log=nanAmpdu.log;
    const unsigned sent=le16toh(ba.txed), done=le16toh(ba.done);
    ++log.notes;
    log.sent+=sent;
    log.done+=done;
    log.multi+=sent>1;
    const auto token=arm.owner.fence.owner;
    const auto generation=com.sc_generation;
    const auto lifetime=peerTxQueue.lifetime;
    const auto live=[&] {
        return generation==com.sc_generation && generation==nanGeneration && !fBzFault &&
            rxLifetime() && arm.live && arm.owner.dmaOutstanding() && arm.owner.fence.pending &&
            !arm.owner.fence.requested && token.matches(arm.owner.fence.owner) &&
            token.epoch==arm.epoch && token.index+1==arm.attempts && nanAmpdu.selected &&
            peerTxQueue.qid>=0 && unsigned(peerTxQueue.qid)==token.queue && token.queue<nitems(com.txq) &&
            peerTxQueue.lifetime==lifetime && peerTxQueue.qid==nanRouteQueue && nanRouteCarries(nanPeerAddress);
    };
    ++log.unclear;
    if (!live() || le16toh(ba.tfd_cnt)!=1 || le16toh(ba.ra_tid_cnt)!=1 ||
        length!=offsetof(iwx_compressed_ba_notif,tfd)+sizeof(iwx_compressed_ba_tfd)+sizeof(iwx_compressed_ba_ratid)) return;
    auto &ring=com.txq[token.queue];
    if (ring.ring_count!=nan_ampdu::Trial::descriptors || ring.queued<=0 ||
        unsigned(ring.tail)>=unsigned(ring.ring_count) || ring.qid!=peerTxQueue.qid) return;
    const unsigned first=ring.tail, tail=peerTxQueue.positions[first], mask=ring.ring_count-1;
    const auto &t=ba.tfd[0];
    const unsigned count=nan_ampdu::Trial::prefix(le32toh(ba.flags),le16toh(ba.tfd_cnt),
        le16toh(ba.ra_tid_cnt),token.queue,le16toh(t.q_num),t.tid,le16toh(t.tfd_index),
        tail,unsigned(ring.queued),sent,done);
    if (!count) return;
    for (unsigned i=0;i<count;++i) {
        const auto at=(first+i)&mask;
        if (!ring.data[at].m || !peerTxQueue.slots[at].matches(token) || peerTxQueue.positions[at]!=uint16_t(tail+i) ||
            arm.bodies.find(ActiveTx::flightKey(token,peerTxQueue.positions[at]))<0) return;
    }
    --log.unclear;
    ++replayLog.by[0].baWindows;
    nanAmpdu.proved(iwx_boot_time_ns()/1000,count);
    iwx_tx_resp report{};
    report.frame_count=1;
    report.initial_rate=ba.tx_rate;
    report.tx_queue=htole16(uint16_t(token.queue));
    report.status.status=htole16(IWX_TX_STATUS_SUCCESS);
    // Aggregate media time is charged once. No individual retry bitmap.
    const auto media=le32toh(ba.wireless_time);
    for (unsigned i=0;i<count;++i) {
        const auto at=(first+i)&mask;
        if (!live() || unsigned(ring.tail)!=at || !ring.data[at].m || !peerTxQueue.slots[at].matches(token)) return;
        report.wireless_media_time=htole16(uint16_t(i ? 0 : media>65535 ? 65535 : media));
        if (!handleTxReport(report,htole32(tail+i+1),sizeof(report)+sizeof(uint32_t)) ||
            generation!=com.sc_generation || peerTxQueue.lifetime!=lifetime || unsigned(ring.tail)!=((at+1)&mask)) return;
        ++log.completed;
    }
}

// Observe before normal route retirement. Never
// complete DMA or assign an aggregate ACK count to an individual hole.
void ItlIwx::nanReplayBa(const iwx_compressed_ba_notif &ba)
{
    auto &arm = activeTx;
    static_assert(nan_service::station==9 && kgp_bz::NanPeerDataStation==10 &&
                  awdl_peerq::dataTid==0,"replay station and TID contract");
    const bool x = ba.sta_id==nan_service::station;
    const auto &q = x ? arm.xTx : arm.peerTx;
    const auto &token = arm.owner.fence.owner;
    if (!arm.live || !arm.owner.dmaOutstanding() || q.qid<0 || unsigned(q.qid)!=token.queue ||
        token.epoch!=arm.epoch || le16toh(ba.tfd_cnt)!=1 || ba.ra_tid_cnt ||
        (le32toh(ba.flags)!=IWX_BA_RESP_TX_AGG && le32toh(ba.flags)!=IWX_BA_RESP_TX_BAR)) return;
    const auto &ring = com.txq[q.qid];
    if (!ring.ring_count || ring.queued<=0 || unsigned(ring.queued)>awdl_flight::AreasMost ||
        unsigned(ring.tail)>=unsigned(ring.ring_count)) return;
    const auto &t = ba.tfd[0];
    const nan_replay::BlockAck window{ba.sta_id,le16toh(t.q_num),t.tid,le16toh(t.tfd_index),
                                     le16toh(ba.txed),le16toh(ba.done)};
    const unsigned tail = q.positions[ring.tail];
    const unsigned count = window.prefix(x ? nan_service::station : kgp_bz::NanPeerDataStation,
                                         token.queue,tail,unsigned(ring.queued));
    if (!count) return;
    int areas[awdl_flight::AreasMost];
    for (unsigned i=0; i<count; ++i) {
        const unsigned at = (ring.tail+i)&(ring.ring_count-1);
        if (!ring.data[at].m || !q.slots[at].matches(token) || q.positions[at]!=uint16_t(tail+i)) return;
        areas[i] = arm.bodies.find(ActiveTx::flightKey(token,q.positions[at]));
        if (areas[i]<0) return;
    }
    ++replayLog.by[x].baWindows;
    for (unsigned i=0; i<count; ++i) replayEvidence[areas[i]].acknowledged = true;
}

// A block acknowledgement notification of the device for a station
// with a peer queue. With a transmit session of the device's own, the one frame at the
// device is reported by such a notification and not by a report of its own: the
// notification names the queue and the index up to which it is done. When that index
// has passed the frame, the frame completes as by its report: acknowledged if the
// notification says a frame done, with the notification's rate, tries and time. The
// report is built here and handed to the one place that completes a frame, so every
// check of a report holds for it. A notification that passes nothing is counted and
// the frame waits. An index that fits nothing releases nothing and ends the device's
// choice for the boot. Returns false when the station has no peer queue.
bool ItlIwx::completeFromPeerBlockAck(const iwx_compressed_ba_notif &ba)
{
    using PQ = awdl_peerq::State;
    auto &arm = activeTx;
    auto &pq = peerQueue;
    const unsigned tfds = le16toh(ba.tfd_cnt), done = le16toh(ba.done);
    // A BA note is evidence only, never a new completion.
    if (ba.sta_id == kgp_bz::NanPeerDataStation && nanLinkState != kgp_bz::NanLinkIdle)
        nanBlock.note();
    if (nanLinkState!=kgp_bz::NanLinkIdle &&
        (ba.sta_id==nan_service::station || ba.sta_id==kgp_bz::NanPeerDataStation)) {
        nanReplayBa(ba);
        return false; // retain the NAN-specific withdrawal path, never synthesize a legacy report
    }
    if (!pq.peerBlockAck(ba.sta_id,le16toh(ba.txed),done,iwx_boot_time_ns())) return false;
    pq.blockAckSaid(le32toh(ba.flags),le32toh(ba.tx_rate));
    if (!AWDL_PART_PEER_BA_COMPLETES) return true;
    if (!tfds) { pq.blockAckDid(PQ::BaEmpty); return true; }
    for (unsigned i = 0; i < tfds; ++i) {
        const unsigned qid = le16toh(ba.tfd[i].q_num), ssn = le16toh(ba.tfd[i].tfd_index)&4095;
        // Only for the peer queue, and only for the station of that queue.
        auto *queue = arm.peerTx.qid >= 0 && qid == unsigned(arm.peerTx.qid) && pq.open() && pq.station == ba.sta_id ?
            arm.reportQueueOf(qid) : nullptr;
        const auto *ring = queue ? &com.txq[qid] : nullptr;
        if (!ring || !ring->ring_count || ring->queued != 1 || !arm.owner.dmaOutstanding() || !arm.live) {
            pq.blockAckDid(PQ::BaNothingOut);
            continue;
        }
        const unsigned position = queue->positions[ring->tail]&4095;
        if (ssn == position) { pq.blockAckDid(PQ::BaNoProgress); continue; }
        if (ssn != ((position+1)&4095)) { pq.blockAckDid(PQ::BaOdd); continue; }
        pq.blockAckDid(done ? PQ::BaCompleted : PQ::BaNotDone);
        iwx_tx_resp report{};
        report.frame_count = 1;
        report.failure_frame = ba.retry_cnt;
        report.initial_rate = ba.tx_rate;
        const uint32_t media = le32toh(ba.wireless_time);
        report.wireless_media_time = htole16(uint16_t(media > 0xffff ? 0xffff : media));
        report.tx_queue = htole16(uint16_t(qid));
        report.status.status = htole16(done ? IWX_TX_STATUS_SUCCESS : IWX_TX_STATUS_FAIL_LONG_LIMIT);
        handleTxReport(report,htole32(ssn),sizeof(report)+sizeof(uint32_t));
    }
    return true;
}

// Only the matching v7 releases a serialized data descriptor.
void ItlIwx::finishTxFrame(Token token, unsigned index, uint64_t now, unsigned status,
                            unsigned media, unsigned frameRetries, unsigned rtsRetries)
{
    auto &arm = activeTx;
    EndedFrame frame{token,index,now,status,media,frameRetries,rtsRetries};
    frame.charge = arm.owner.reserved();
    frame.response = arm.coverageTrial.reply;
    frame.data = dataPending;
    identifyEndedFrame(frame);
    chargeEndedFrame(frame);
    frame.heldFlushed = arm.owner.fence.heldFlush && arm.owner.fence.owner.matches(frame.token);
    frame.heldFlushRefused = false;
    // Where the flush of this frame came from, read before the owner completes it.
    frame.routeFlush =
        frame.flightArea>=0 && replayEvidence[frame.flightArea].reclaimed ? kgp_bz::NanSsnReclaim :
        routeFlushAnswered ? kgp_bz::NanFlushAnswer : frame.heldFlushed ? kgp_bz::NanFlushHeld :
        arm.owner.fence.requested ? kgp_bz::NanFlushFence : kgp_bz::NanFlushNone;
    routeFlushAnswered = false;
    if (frame.verdict == Completion::Unknown) arm.unit.unknown = true;
    // The owner ends its unit with the last frame; an end of unknown kind among the frames is the unit's.
    // The frame to the family's real-time peer: one the peer did not acknowledge is no
    // failed frame of the arm, and its end is told to the family (AwdlRealTimePeer.hpp).
    const bool startFrame = arm.startOut && frame.sync && frame.last && frame.token.index == arm.startIndex;
    const auto reply = !frame.last ? Reply::Matched :
        arm.owner.complete(frame.token,arm.unit.unknown ? Completion::Unknown : frame.verdict,frame.now,{frame.triesUsed,frame.used},frame.status,!frame.data
        && !arm.owner.fence.recovering && !startFrame
        );
    if (startFrame) {
        arm.startOut = false;
        awdl_realtime::Note note;
        const auto ended = iwx_boot_time_ns();
        withPeer([&](auto &p) {
            note = p.realTime.startEndedAt(ended,frame.sent,frame.status,1+frame.frameRetries+frame.rtsRetries);
        });
        if (note.kept) diagnosticsNote(diagnostics::Journal::RealTimeSetupAsked,note.first,note.second);
        awdl_peer::wakePeer(*this,ended,1);
    }
    if (reply == Reply::Matched && !frameLeftDevice(frame)) return; // The unit goes on with its further frames.
    getMainCommandGate()->commandWakeup(&arm.owner.fence);
    if (frame.accountingFault) endActiveArm(Trip::Budget);
    if (arm.live && arm.coverageTrial.coverage.up && !arm.owner.fence.pending && txTimer)
        activeTx.timerResult(txTimer->setTimeoutUS(1));
    if (frame.heldFlushRefused) arm.owner.failFlush(FlushCause::Reply);
    tripArm(arm.owner.reason());
}

/* Finds the record of the frame that ended and compares it with the copy its ring entry
 * kept: a failed follow can replace the build buffer, so no end is taken on trust. A
 * frame without a record, or one that differs, is counted. */
void ItlIwx::identifyEndedFrame(EndedFrame &frame)
{
    auto &arm = activeTx;
    auto &ring = com.txq[frame.token.queue];
    // A failed follow can replace the build
    // buffer even when exactly one frame was published. Compare every
    // record with the wire copy retained by its own ring descriptor.
    const auto *flightQueue = arm.queueOf(frame.token.queue);
    frame.flightKey = ActiveTx::flightKey(frame.token,flightQueue ? flightQueue->positions[frame.index] : 0);
    frame.flightArea = arm.bodies.find(frame.flightKey);
    frame.last = ring.queued <= 1;
    const auto packet = ring.data[frame.index].m;
    const unsigned size = packet ? unsigned(mbuf_pkthdr_len(packet)) : 0;
    uint8_t prefix[30]{};
    frame.readable = size>=sizeof(prefix) && size<=0xffff && !mbuf_copydata(packet,0,sizeof(prefix),prefix);
    const auto wire = awdl_flight::Record::of(frame.flightKey,
        frame.data ? awdl_flight::Data : frame.response ? awdl_flight::Reply : awdl_flight::Sync,
        prefix,size,frame.data && (prefix[24]&0x80),size,0);
    frame.flight = frame.flightArea >= 0 ? arm.flights[frame.flightArea] : wire;
    frame.bundleOk = true;
    if (frame.data && frame.flightArea>=0)
        frame.bundleOk = bool(wire.bundle)==(dataBundles[frame.flightArea].count>1) &&
            (!wire.bundle || dataBundles[frame.flightArea].size==size);
    frame.matches = frame.flight.key.same(frame.flightKey) && frame.flight.sameFrame(wire);
    if (frame.flightArea < 0) ++arm.flightMissing;
    else if (!frame.readable || !frame.matches || !frame.bundleOk) ++arm.flightDiffers;
    ++flightBoot.checked;
    if (!frame.readable) ++flightBoot.unreadable;
    else if (!frame.matches) ++flightBoot.wrongHeader;
    else if (!frame.bundleOk) ++flightBoot.wrongBundle;
}

/* What the frame cost and how it ended, from the device's report: the verdict for the
 * owner, the airtime to debit, and for an answer the correction of its budget. */
void ItlIwx::chargeEndedFrame(EndedFrame &frame)
{
    auto &arm = activeTx;
    frame.sync = !frame.data && !frame.response;
    if (frame.sync) {
        arm.owner.syncUsage[0] += frame.media > frame.charge.us;
        arm.owner.syncUsage[1] += frame.frameRetries != 0;
        arm.owner.syncUsage[2] += frame.rtsRetries != 0;
    }
    frame.sent = frame.status == IWX_TX_STATUS_SUCCESS
        || frame.status == IWX_TX_STATUS_DIRECT_DONE
        ;
    frame.failed = frame.status >= IWX_TX_STATUS_FAIL_INTERNAL_CROSSED_RETRY &&
        frame.status <= IWX_TX_STATUS_FAIL_STA_COLOR_MISMATCH;
    frame.verdict = frame.sent ? Completion::Success : frame.failed ? Completion::DefiniteFailure : Completion::Unknown;
    // Media time below one complete PPDU cannot justify a smaller on-air debit.
    frame.triesUsed = 1;
    frame.used = frame.media ? MAX(frame.media,ofdm6(frame.flight.frameSize,0).us) : frame.charge.us;
    // A zero-media retried sync has a conservative upper bound from the doorbell
    // to the matched completion. Never silently refund an unknown retry.
    frame.accountingFault = false;
    if (frame.sync) {
        frame.triesUsed += frame.frameRetries+frame.rtsRetries;
        frame.accountingFault = !frame.charge.tries || !frame.charge.us;
        if (!frame.media && frame.triesUsed > 1) {
            const auto dispatch = arm.owner.fence.dispatch;
            if (frame.now <= dispatch || frame.now-dispatch > UINT32_MAX) frame.accountingFault = true;
            else frame.used = MAX(frame.used,unsigned(frame.now-dispatch));
        }
        if (frame.accountingFault) ++arm.owner.syncUsage[3];
    }
    if (frame.response) {
        const unsigned tries = 1u+frame.frameRetries+frame.rtsRetries;
        const unsigned actual = MAX(frame.media,frame.charge.us*tries);
        if (arm.owner.fence.lateSuccess) {
            const auto completionUs = iwx_boot_time_ns()/1000;
            auto &budget = arm.coverageTrial.budget;
            budget.expire(completionUs);
            auto &original = budget.ring[arm.reactiveDebitSlot];
            if (completionUs-arm.reactiveDebitUs < awdl_session::second &&
                original.stamp == arm.reactiveDebitUs && original.us == frame.charge.us) {
                budget.us -= original.us;
                original.us = 0;
            }
            budget.debit(completionUs,actual);
        } else if (actual > frame.charge.us) {
            arm.coverageTrial.budget.debit(iwx_boot_time_ns()/1000,actual-frame.charge.us);
        }
    }
    if (arm.coverageTrial.txStep) {
        auto &trial = arm.coverageTrial;
        const auto ns = iwx_boot_time_ns();
        trial.timing.record(trial.txStep,IWX_TX_CMD,(frame.sent || (frame.data && frame.failed)
            || (arm.owner.fence.recovering && frame.failed)
            ) ? 0 : frame.status ? frame.status : EIO,ns-trial.txStartedNs,ns,!arm.live);
        trial.txStep = 0;
    }
}

/* The owner matched the end to the frame it holds: the device has let go of it. Frees
 * what the frame held and tells whoever counts on its kind. False: further frames of the
 * unit are still out, and nothing more happens until the last one ends. */
bool ItlIwx::frameLeftDevice(EndedFrame &frame)
{
    auto &arm = activeTx;
    releaseRingEntry(frame);
    judgeHeldFlush(frame);
    if (arm.miBytes[frame.token.index]) { ++arm.mi.completions; arm.mi.airtime += frame.used; }
    if (arm.roleRows[frame.token.index].mode == unsigned(Mode::Root)) ++arm.rootCompletions;
    if (frame.sync && frame.sent) {
        // A matched presence completion ends this window's blocker evidence.
        withPeer([&](auto &p) { p.sampleGap(iwx_boot_time_ns(),true); });
        arm.coverageTrial.presenceRejects = 0;
    }
    if (frame.data) dataFrameEnded(frame);
    else if (frame.response) replyFrameEnded(frame);
    else arm.usedUs += frame.used;
    if (!frame.last) return false;
    recordFenceInRow();
    // The RX workloop cannot wait for its own command response.
    // Advance the sleepable sender only for this matched, unrequested fence.
    if (arm.live && arm.owner.reason() == Trip::None && arm.owner.fence.pending &&
        !arm.owner.fence.requested && !flushInProgress.command) {
        bool woke = false;
        if (txTimer) {
            if (arm.completionService)
                woke = activeTx.timerResult(txTimer->wakeAtTime(kIOTimeOptionsWithLeeway,mach_absolute_time(),0)) == kIOReturnSuccess;
            else
                woke = activeTx.timerResult(txTimer->setTimeoutUS(1)) == kIOReturnSuccess;
        }
        if (!woke) arm.owner.failFlush(FlushCause::NextTimer);
    }
    return true;
}

/* Gives back the ring entry, the place in the order of the unit and the body area, and
 * takes the times of the unit. */
void ItlIwx::releaseRingEntry(EndedFrame &frame)
{
    auto &arm = activeTx;
    auto &ring = com.txq[frame.token.queue];
    auto &entry = ring.data[frame.index];
    mbuf_freem(entry.m);
    entry.m = nullptr;
    if (ring.queued > 0) --ring.queued;
    ring.tail = (frame.index+1)&(ring.ring_count-1);
    // The oldest frame out ended. Any other order is counted; the watch sees it.
    {
        const unsigned order = arm.train.end(frame.flightKey);
        ++(order == awdl_flight::Train::InOrder ? flightBoot.inOrder : order == awdl_flight::Train::OutOfOrder ? flightBoot.outOfOrder : flightBoot.notOurs);
    }
    ++arm.unit.ended;
    if (arm.unit.given > 1) { // the gap between the ends inside a train
        const uint64_t endNs = iwx_boot_time_ns();
        if (arm.unit.lastEndNs && endNs >= arm.unit.lastEndNs) {
            const uint64_t us = (endNs-arm.unit.lastEndNs)/1000;
            ++flightBoot.gapUs[kgp_bz::nanTimeBin(us)]; ++flightBoot.gapCount; flightBoot.gapSumUs += us;
        }
        arm.unit.lastEndNs = endNs;
    }
    /* The device let go of this frame (its report, or the proved
     * answer to a flush), so its body area is free: this frame's
     * area and no other. An end that names no area is counted and frees nothing. */
    arm.bodies.done(frame.flightKey);
    // What the last end named, and what was acknowledged, over the boot.
    flightBoot.lastEndedSeq = frame.flight.sequence; flightBoot.lastEndedPos = frame.flightKey.index;
    if (frame.data && frame.sent && !frame.flight.group) { flightBoot.ackedBytes += frame.flight.airSize; ++flightBoot.ackedFrames; }
    if (frame.data && arm.dataQueueId(int(frame.token.queue))) {
        const auto end = iwx_boot_time_ns();
        const auto us = frame.last && flightBoot.unitGivenNs && end>flightBoot.unitGivenNs ? (end-flightBoot.unitGivenNs)/1000 : 0;
        nanX.done(frame.token.queue==unsigned(arm.xTx.qid),frame.status==IWX_TX_STATUS_SUCCESS,frame.flight.airSize,us);
    }
    frame.blockDuration = 0;
    if (frame.last && frame.data && flightBoot.unitGivenNs) {
        const uint64_t endNs = iwx_boot_time_ns();
        if (endNs > flightBoot.unitGivenNs) { flightBoot.unitOutUs += (endNs-flightBoot.unitGivenNs)/1000; ++flightBoot.unitsTimed; }
        if (endNs > flightBoot.unitGivenNs) frame.blockDuration = (endNs-flightBoot.unitGivenNs)/1000;
        flightBoot.unitGivenNs = 0;
    }
    ++arm.completions[frame.status];
}

/* A frame that came back after its flush was asked while the device held it. */
void ItlIwx::judgeHeldFlush(EndedFrame &frame)
{
    auto &arm = activeTx;
    // The frame came back after a flush asked while the device held it. The frame's
    // memory is free either way. A drop is accepted, and so is a transmission that
    // succeeded: the device made it before it answered the flush. A failed transmission
    // can mean a try after the radio left 44, and ends the arm.
    // A frame released on the flush answer alone takes the same way as a drop.
    // Judged for every frame of a unit, acted on with its last.
    if (frame.heldFlushed) {
        auto &counters = arm.coverageTrial.channelSwitch.counters;
        if (counters.releasedFrame == uint64_t(frame.token.index)+1 ||
            counters.heldFlushCompleted(frame.status,IWX_TX_STATUS_FAIL_FIFO_FLUSHED,
                IWX_TX_STATUS_SUCCESS,IWX_TX_STATUS_DIRECT_DONE))
            arm.unit.heldAccepted = true;
        // Failed while the session of the flush still stands.
        else if (counters.heldFailedOn44(privateRx.session == 2 && arm.coverageTrial.coverage.up,arm.coverageTrial.coverage.start))
            arm.unit.heldAccepted = true;
        else arm.unit.heldRefused = true;
        if (frame.last) {
            if (arm.unit.heldRefused) frame.heldFlushRefused = true;
            else if (arm.unit.heldAccepted) startTxQuarantine();
        }
    }
}

/* A data frame ended: its packets, its rate, its airtime and the meters of the link. */
void ItlIwx::dataFrameEnded(EndedFrame &frame)
{
    auto &arm = activeTx;
    frame.group = frame.flight.group;
    frame.retries = frame.frameRetries+frame.rtsRetries;
    frame.bundle = frame.flight.bundle != 0;
    // A frame that named its rate is charged by that rate's time, or the device's report.
    const unsigned ladder = MAX(frame.media,awdl_data::duration(dataRate,unsigned(frame.flight.airSize))*(1+frame.retries));
    const bool named = !frame.group && nanRouteCostLevel < kgp_bz::NanRouteVhtLevels;
    frame.actual = !named ? ladder :
        MAX(frame.media,kgp_bz::nanRouteVhtLevelAirUs(nanRouteCostLevel,unsigned(frame.flight.airSize))*(1+frame.frameRetries)); // An RTS is not a try of the frame.
    if (named) { ++nanRouteCost[0]; nanRouteCost[1] += frame.actual; nanRouteCost[2] += ladder; }
    frame.ack = !frame.group && frame.status == IWX_TX_STATUS_SUCCESS;
    if (frame.ack && frame.flightArea>=0 && resolveFlight[frame.flightArea] && frame.readable && frame.matches && frame.bundleOk)
        ++nanResolve.log.acked;
    // Requeued packets end with their later handoff.
    // A replay decision does not mean the original frame was untried.
    frame.movedOn = false;
    frame.longProbeDone = false;
    if (arm.dataQueueId(int(frame.token.queue))) peerQueueFrameEnded(frame);
    // A completion that names a queue set aside belongs to
    // no current state: counted, and nothing of the current queue moves.
    else if (arm.asideQueueId(int(frame.token.queue))) ++peerQueue.perPeer[awdl_peerq::State::WrongQueue];
    // A frame for the data peer acknowledged on station 3.
    else if (AWDL_PART_PEER_QUEUE && frame.ack && peerQueue.carries(frame.flight.to))
        peerQueue.ackedOnSync(iwx_boot_time_ns(),arm.coverageTrial.coverage.up && privateRx.session == 2,
                              arm.coverageTrial.coverage.start);
    if (!frame.movedOn) {
        ++dataStats.tries[dataRate][!frame.retries ? 0 : frame.retries <= 2 ? 1 : frame.retries <= 6 ? 2 : 3];
        ++dataStats.completed[frame.group];
        dataStats.failed[frame.group] += !frame.sent;
    }
    dataStats.lifetimeDrops += frame.status == IWX_TX_STATUS_FAIL_LIFE_EXPIRE;
    dataStats.retryDrops += frame.status == IWX_TX_STATUS_FAIL_INTERNAL_CROSSED_RETRY ||
        frame.status == IWX_TX_STATUS_FAIL_SHORT_LIMIT || frame.status == IWX_TX_STATUS_FAIL_LONG_LIMIT ||
        frame.status == IWX_TX_STATUS_FAIL_BT_RETRY;
    lastDataCompletion = frame.now;
    // The end of this frame, for the gap to the next one.
    dataGap.done(iwx_boot_time_ns(),arm.coverageTrial.coverage.start,
                 arm.coverageTrial.coverage.up && privateRx.session == 2,frame.ack || frame.group);
    dataStats.acked += frame.ack;
    nanFlowLog.left(frame.now/1000000,fNan[kgp_bz::NanRouteSent],fNan[kgp_bz::NanRouteAcked],dataStats.sent,dataStats.acked); // A record only.
    // What the device chose for a frame without a command rate.
    // A frame the flush took back is told apart.
    if (dataByDevice && !frame.group)
        peerQueue.deviceDone(frame.ack,dataReportedRate,frame.retries,frame.media,iwx_boot_time_ns(),
                             frame.status == IWX_TX_STATUS_FAIL_FIFO_FLUSHED);
    if (frame.last) dataByDevice = false;
    if (frame.ack && !frame.group) dataSegments.edgeAcked(frame.now);
    if (dataWide) arm.coverageTrial.channelSwitch.width.acked += frame.ack && !frame.retries;
    if (frame.last) dataWide = false;
    if (!frame.group && arm.coverageTrial.channelSwitch.linked)
        ++arm.coverageTrial.channelSwitch.counters.toPeer[frame.ack ? awdl_switch::Counters::DataAcked : awdl_switch::Counters::DataUnacked];
    dataStats.retries[frame.group] += frame.retries;
    dataStats.airtime += frame.actual;
    // The unit's airtime and whether any of its frames was acknowledged.
    arm.unit.usedUs += frame.actual;
    if (frame.ack) arm.unit.acked = true;
    if (dataReactive && frame.last) {
        // Replace the full dispatch-window reservation with the v7 charge
        // at completion, including a late on-air success.
        auto &budget = arm.coverageTrial.budget;
        const auto stamp = iwx_boot_time_ns()/1000;
        budget.expire(stamp);
        budget.replyHeld = 0;
        budget.debit(stamp,frame.actual);
        dataReactive = false;
    }
    withPeer([&](auto &p) {
        // A matched unicast v7 success identifies the actual recipient across plan changes.
        if (frame.ack) {
            const auto completed = iwx_boot_time_ns();
            if (auto *peer = p.dataPeers.observed(frame.flight.to,p.generation)) peer->ackedNs = completed;
            if (auto *station = peerStationFor(frame.flight.to)) station->ackedNs = completed;
        }
        if (frame.group || dataTrack >= multicastTrack || p.air.revision != dataRevision) return;
        auto &peer = p.air.peers[dataTrack];
        // The acknowledgement shows the peer on 44 now.
        if (frame.ack && awdl_air::same(peer.a.sender,frame.flight.to)) peer.lastAckRx = iwx_boot_time_ns();
        if (!awdl_air::same(peer.a.sender,frame.flight.to) || peer.planSince != dataPlanSince ||
            peer.rate.selected() != dataRate) return;
        // Not a frame the flush took back.
        if (!peer.rate.counts(frame.status == IWX_TX_STATUS_FAIL_FIFO_FLUSHED)) return;
        peer.rate.complete(frame.ack && !frame.retries,1+frame.retries);
        if (peer.rate.selected() != dataRate)
            ++dataStats.transitions[dataRate][peer.rate.selected()];
    });
    if (frame.bundle && !frame.longProbeDone) {
        uint64_t peerDataNs = 0;
        withPeer([&](auto &p) {
            if (const auto *sender = p.air.transmitter(frame.flight.to)) peerDataNs = sender->lastDataRx;
        });
        dataBundling.completed(frame.ack,iwx_boot_time_ns(),peerDataNs);
    }
    if (frame.flightArea >= 0) dataBundles[frame.flightArea].clear();
    if (frame.last) dataUnitEnded(frame);
}

/* A data frame on a peer queue ended: one outcome from what the device reported, and
 * from it the one decision for its packets, the rate and the sizes. */
void ItlIwx::peerQueueFrameEnded(EndedFrame &frame)
{
    auto &arm = activeTx;
    if (frame.ack) ++peerQueue.counts[awdl_peerq::State::Acked];
    /* One outcome, from what the device reported (tries of an RTS are not
     * tries of the frame), and from it the one decision for the packets, the rate and the sizes. */
    const bool x = frame.token.queue==unsigned(arm.xTx.qid);
    auto &counts = replayLog.by[x];
    const auto evidence = frame.flightArea>=0 ? replayEvidence[frame.flightArea] : nan_replay::Evidence{};
    const unsigned outcome = evidence.classify(frame.ack,frame.routeFlush==kgp_bz::NanFlushAnswer,
        frame.status==IWX_TX_STATUS_FAIL_SHORT_LIMIT || frame.status==IWX_TX_STATUS_FAIL_LONG_LIMIT,
        frame.frameRetries,frame.status==IWX_TX_STATUS_FAIL_FIFO_FLUSHED && frame.flightArea>=0);
    if (frame.ack) pauses.success(nanBlock.unit,iwx_boot_time_ns());
    static_assert(kgp_bz::NanTxOutcomes==4,"X end bins");
    if (linkRates.x && outcome<kgp_bz::NanTxOutcomes) ++pauses.log.outcomes[pauses.band][outcome];
    nanBlock.done(iwx_boot_time_ns()/1000,frame.ack,outcome==kgp_bz::NanTxFailed,
                  outcome==kgp_bz::NanTxUnknown,frame.flight.airSize,frame.last,frame.blockDuration);
    // Host response time minus v7 media duration is an estimate.
    // Never bridge queues, plans, epochs, EAWs or synthetic ends.
    using Pipe = awdl_flight::Pipeline;
    auto &f = flightBoot;
    const unsigned ordinal = arm.unit.ended;
    const auto edge = frame.flightArea>=0 ? f.boundary[frame.flightArea] : awdl_flight::Boundary{};
    const bool valid = frame.flightArea>=0 && frame.readable && frame.matches && frame.bundleOk &&
        !arm.owner.fence.hostClock && !frame.heldFlushed && frame.routeFlush==kgp_bz::NanFlushNone &&
        (frame.ack || outcome==kgp_bz::NanTxFailed);
    const bool same = frame.token.epoch==f.lastEpoch && frame.token.queue==f.lastQueue &&
        dataPlanSince==f.lastPlan && dataTrack==f.lastTrack;
    for (unsigned i=0; i<2; ++i)
        f.gapsByUnit[i].report(Pipe::starts(ordinal) && i==unsigned(ordinal>1),
            Pipe::ends(ordinal,frame.last),valid,frame.now,frame.media,edge.edge,same);
    f.lastQueue = frame.token.queue; f.lastEpoch = frame.token.epoch;
    f.lastPlan = dataPlanSince; f.lastTrack = dataTrack;
    if (frame.flightArea>=0) f.links[x].finish(edge,frame.now,frame.heldFlushed,evidence.returned,
        frame.ack,outcome==kgp_bz::NanTxFailed,ordinal>Pipe::Width);
    const bool requested = counts.decide(outcome,evidence);
    if (!requested && !frame.ack && frame.flightArea>=0)
        dataInput.recent.log.tx.block(x,outcome,peerParkedBy[frame.flightArea].count);
    const bool requeue = requested && frame.flightArea>=0 && peerParkedBy[frame.flightArea].count;
    if (requested && !requeue) ++counts.missed;
    if (requeue) {
        const auto &parked = peerParkedBy[frame.flightArea];
        for (unsigned i=0; i<parked.count; ++i)
            dataSlots[parked.entries[i].packet].origin = {uint8_t(x ? 9 : 10),evidence.returned};
    }
    if (requeue) ++nanRouteAgain[outcome];
    if (frame.ack) peerQueue.ackedIn(arm.coverageTrial.coverage.start);
    peerQueue.frameCompleted(iwx_boot_time_ns(),frame.ack,requeue,dataNotHeard,dataIntoSlotUs);
    /* Packets that go back to the queue go back when the unit
     * ends, the newest frame's first, so that they stand at its head in their order.
     * Packets that do not go back are dropped here. A frame without an area (counted
     * above) has no packets we can name. */
    if (requeue && frame.flightArea >= 0 && peerParkedBy[frame.flightArea].count) frame.movedOn = arm.unit.back(frame.flightArea);
    else if (frame.flightArea >= 0) settleParkedPackets(frame.flightArea,false);
    // Unknown or replayable outcomes do not establish terminal loss.
    const bool lost = !requeue && outcome==kgp_bz::NanTxFailed && !evidence.acknowledged;
    if (lost) ++nanOutputErrors;
    if (frame.ack || lost) withPeer([&](auto &p) {
        const auto *peer = p.dataPeers.observed(frame.flight.to,p.generation);
        if (!peer || memcmp(frame.flight.to,nanPeerAddress,6)) return;
        const auto rate = kgp_bz::rateV3toV2(dataReportedRate);
        unsigned mbps = 0;
        if (!(rate & IWX_RATE_MCS_SGI_MSK)) {
            for (unsigned level=0; level<kgp_bz::NanRouteVhtLevels; ++level)
                if (kgp_bz::nanRouteVhtLevelSame(rate,level))
                    mbps = kgp_bz::nanRouteVhtLevelBits(level)/4;
            if ((rate & 0x3f1f) == 0x203) mbps = 26;
            if ((rate & 0x3f1f) == 0x207) mbps = 65;
        }
        const auto at = iwx_boot_time_ns();
        nanPath.signal.select(peer->token);
        nanPath.signal.end(at,frame.ack,lost,mbps);
        if (nanBulk.active(peer->token,at)) {
            nanPath.log.ack += frame.ack;
            nanPath.log.lost += lost;
        }
    });
    // The end of a long-probe frame, before the bundle is cleared.
    // By the record of this frame; the peer queue's mark is set from it.
    frame.longProbeDone = frame.flight.longBody != 0;
    peerQueue.longAtDevice = frame.longProbeDone;
    peerQueue.longFlightBody = frame.flight.longBody;
    const unsigned sizeClass = frame.longProbeDone ? awdl_peerq::State::sizeClass(frame.flight.longBody) : 0;
    peerQueue.longDone(frame.ack,outcome != kgp_bz::NanTxFailed);
    // A long frame of the unit that is still out keeps the mark.
    for (unsigned i = 0; i < arm.bodies.areas; ++i)
        if (int(i) != frame.flightArea && arm.bodies.state[i] == awdl_flight::AtDevice && arm.flights[i].longBody) peerQueue.longAtDevice = true;
    peerQueue.settleSkipped = arm.owner.peerSettleSkipped;
    // A frame the device never sent counts as one not acknowledged.
    // Every end goes to the one ladder with its outcome and its facts.
    nanRouteDone(outcome,{dataReportedRate,frame.status,frame.frameRetries,frame.rtsRetries,frame.media,frame.routeFlush,
                          unsigned(frame.flight.sequence),unsigned(frame.flight.airSize),sizeClass},frame.last);
}

/* The last frame of a data unit ended: the packets that go back, the watch over the
 * depth, the budget and the marks of the unit. */
void ItlIwx::dataUnitEnded(EndedFrame &frame)
{
    auto &arm = activeTx;
    auto &ring = com.txq[frame.token.queue];
    // The unit ends: its packets that go back, the newest frame's first; its budget; its marks.
    int8_t back[awdl_flight::AreasMost];
    const unsigned backs = arm.unit.takeBack(back);
    for (unsigned i = 0; i < backs; ++i) settleParkedPackets(back[i],true);
    ++flightBoot.sizes[arm.unit.given <= awdl_flight::AreasMost ? arm.unit.given : awdl_flight::AreasMost];
    /* The watch: a window of ten seconds that closed says good or harmed and moves
     * the depth one step. A new fault starts single-frame recovery. */
    if (arm.dataQueueId(int(frame.token.queue))) {
        const uint64_t windowsBefore = flightBoot.watch.good+flightBoot.watch.harmed+flightBoot.watch.thin;
        const unsigned verdict = flightBoot.watch.close(iwx_boot_time_ns());
        if (flightBoot.watch.good+flightBoot.watch.harmed+flightBoot.watch.thin != windowsBefore) {
            flightBoot.late.look(arm.epoch+1,arm.planner.late+arm.owner.lateSubmissions+arm.finalLate);
            flightBoot.late.close();
        }
        if (verdict != awdl_flight::Watch::NotJudged) flightBoot.depth.window(verdict == awdl_flight::Watch::Harmed);
        using F = FlightBoot;
        const awdl_flight::Depth::Counts counts{flightTotal(F::WrongRelease),flightTotal(F::WrongGive),flightTotal(F::Missing),
            flightTotal(F::Differs),flightBoot.outOfOrder+flightBoot.notOurs+flightBoot.stale,flightTotal(F::NoArea)};
        const bool fault = flightBoot.depth.look(counts,flightBoot.seen);
        flightBoot.depth.finished(!fault && arm.unit.given==1 && frame.ack && !frame.heldFlushed &&
            !arm.owner.fence.recovering && !arm.train.out() && !arm.bodies.busy() && !ring.queued);
    }
    dataBudget.finish(iwx_boot_time_ns()/1000,arm.unit.usedUs,arm.unit.acked);
    dataPending = false;
    if (dataCycle.doorbellNs && !dataCycle.reapedNs) {
        dataCycle.reapedNs = iwx_boot_time_ns();
        dataStats.cycle[awdl_data::CycleDevice].add(dataCycle.reapedNs-dataCycle.doorbellNs);
    }
    withPeer([&](auto &) {
        arm.completionService = frame.sent && dataQueue.depth && !arm.owner.fence.recovering;
    });
}

/* An answer to a block-ack request ended: the session it belongs to learns of it. */
void ItlIwx::replyFrameEnded(EndedFrame &frame)
{
    auto &arm = activeTx;
    auto *station = peerStationFor(frame.flight.to);
    const bool delba = frame.flight.action[1] == 2;
    const unsigned tid = delba ? frame.flight.action[3]>>4 : (frame.flight.action[5]>>2)&15;
    if (station && tid < 8 && station->arm == arm.epoch) {
        auto &session = station->sessions[tid];
        if (delba && frame.sent && !session.delbaSent) {
            // Start the fresh-dialog interval at the first proved local teardown.
            peerBlockAckHealth(station->token).removalNs = iwx_boot_time_ns();
            session.delbaSent = true;
            ++baStats.delba[1];
        } else if (!delba && session.published && frame.flight.action[3] == 0) {
            if (!frame.sent) {
                noteRxBaFailure(station->token,tid,awdl_ba::Teardown);
                ++baStats.failures[awdl_ba::Publication];
            } else if (!session.completionNs) session.completionNs = iwx_boot_time_ns();
        }
    }
    ++arm.coverageTrial.declines.completed;
    arm.coverageTrial.reply = false;
}

// A transport completion alone does not expose the firmware failure flag.
// These MAC/link/station/session operations use the matched command ACK.
int ItlIwx::sendAcknowledgedCommand(uint32_t id, const void *bytes, size_t size)
{
    iwx_host_cmd cmd{};
    cmd.id = id;
    cmd.flags = IWX_CMD_WANT_RESP;
    cmd.data[0] = bytes;
    cmd.len[0] = size;
    cmd.resp_pkt_len = sizeof(iwx_rx_packet)+sizeof(iwx_tx_queue_cfg_rsp);
    const int err = iwx_send_cmd(&com,&cmd);
    const auto *reply = cmd.resp_pkt;
    const bool matched = !err && rxLifetime() && reply && !(reply->hdr.group_id & IWX_CMD_FAILED_MSK);
    iwx_free_resp(&com,&cmd);
    return matched ? 0 : err ? err : EPROTO;
}

void ItlIwx::recordPeerClockAnchor(const awdl_peer::Input &p)
{
    auto &arm = activeTx;
    const auto &shadow = p.shadow;
    if (!shadow.lock || !p.rootProfileValid) return;
    if (shadow.lock != arm.clockLock) {
        if (arm.totalAttempts() && arm.anchorCount) return; // Keep an already recorded lock after TX.
        arm.anchorCount = 0;
        arm.clockLock = shadow.lock;
    }
    uint64_t stamp = shadow.rx;
    // A fresh lock can start after boot GP2 wrapped. Use the same
    // epoch for the first anchor (before binding) and the retained window.
    const int32_t delta = int32_t(uint32_t(shadow.rx)-uint32_t(arm.lastClock));
    if (delta < -2000000 || delta > 2000000 || (delta < 0 && arm.lastClock < uint32_t(-delta))) return;
    stamp = arm.lastClock+delta;
    if (arm.anchorCount && (stamp <= arm.anchors[arm.anchorCount-1][0] ||
        stamp-arm.anchors[arm.anchorCount-1][0] < 250000)) return;
    if (arm.anchorCount == nitems(arm.anchors)) {
        // Apply the same 250 ms sampling interval after the diagnostic buffer fills.
        if (!arm.lastDroppedAnchor || (stamp > arm.lastDroppedAnchor && stamp-arm.lastDroppedAnchor >= 250000)) {
            ++arm.anchorRingDropped;
            arm.lastDroppedAnchor = stamp;
        }
        return;
    }
    auto &anchor = arm.anchors[arm.anchorCount++];
    anchor[0] = stamp;
    anchor[1] = p.prediction.last.aw;
    anchor[2] = p.prediction.last.sequence;
}

// The sleepable close owner holds r.busy. TXPATH_FLUSH can block on its own
// timer while this independent deadline remains able to remove the RX grant.
int ItlIwx::drainTxBeforeRemove()
{
    auto &arm = activeTx;
    auto &fence = arm.owner.fence;
    // Close takes over the same token, including an in-flight flush.
    const auto hard = arm.coverageTrial.txStartedNs + awdl_tx::TxOwner::heldDeadlineNs; // The frame's own limit.
    uint64_t stamp;
    readFenceTime(arm.owner,stamp);
    recordHeldFrame(stamp,true);
    const bool held = fence.recovering;
    while (rxLifetime() && !fBzFault && (fence.pending || flushInProgress.command)) {
        const auto host = iwx_boot_time_ns();
        if (host >= hard) return ETIMEDOUT;
        if (fence.transportReply && !fence.answered) return EPROTO;
        if (fence.matched && !fence.requested && !flushInProgress.command) {
            const int err = sendArmFlush(arm.owner,fence.owner);
            if (err && (!fence.doorbell || fence.transportReply || fBzFault)) return err;
            continue;
        }
        const auto deadline = mach_absolute_time()+(hard-host);
        getMainCommandGate()->commandSleep(&fence,deadline,THREAD_UNINT);
    }
    if (fence.pending || !rxLifetime() || fBzFault) return EIO;
    if (held) ++closeHeldRecovered;
    return 0;
}
