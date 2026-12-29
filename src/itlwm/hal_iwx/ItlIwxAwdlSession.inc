// SPDX-License-Identifier: GPL-2.0
// Member functions of ItlIwx for the AWDL session beside the station and the data sent in it.
// Included by ItlIwx.cpp. The file holds the session protection on channel 44 (request, start
// and end, removal, the scan pause and its resume, the supervising timers), the windows in which
// a sync frame, a block-ack reply or data may leave, the handling of received frames, and the
// data path from the stack's hand-over through queueing and expiry to the send (sendAwdlData).
// Group data leaves as root in the AW of our own advertised slots. Unicast data and block-ack
// replies follow the peer's measured 44 window, not our sync frame. Command, report and
// publication latency stay off the tick re-arm path.
static constexpr uint64_t sessionTickSilenceLimitNs = 100000000, publishIntervalLimitNs = 1000000000;

// Consume the REMOVE fence before any new untagged ADD.
bool ItlIwx::sessionRemovalSettling(uint64_t now)
{
    auto &rx = privateRx;
    if (rx.quarantineUntil && now >= rx.quarantineUntil) {
        rx.quarantineUntil = 0;
        rx.windowsRetired = false;
    }
    return rx.windowsRetired;
}

int ItlIwx::removeAwdlSession()
{
    auto &rx = privateRx;
    if (!rx.session) return 0;
    rx.windowsRetired = true; // Includes notifications delivered inside commandSleep.
    rx.quarantineUntil = 0;
    const int err = rxStep(7,true);
    if (err || !rxLifetime() || fBzFault) return err ? err : EIO;
    rx.session = 0;
    txSession.needsEnd = false;
    rx.quarantineUntil = iwx_boot_time_ns()+PauseHistory::settleNs;
    rx.nextTickMS = MIN(rx.nextTickMS,300u);
    if (rxTimer) rxTimer->setTimeoutMS(300);
    auto &coverage = activeTx.coverageTrial.coverage;
    if (coverage.pending || coverage.up || coverage.probe) {
        uint64_t stamp = activeTx.lastClock;
        readExtendedGP2(stamp,stamp);
        coverage.sample(stamp);
        coverage.close(stamp,awdl_session::Retire,unsigned(activeTx.pause.cause));
    }
    coverage.request = 0;
    getMainCommandGate()->commandWakeup(&rx.session);
    return 0;
}

awdl_tx::Trip ItlIwx::stationChangeTrip()
{
    const auto primary = awdlStationPrimary();
    if (!primary || !rxLifetime()) {
        return Trip::None;
    }
    if (!awdl_switch::served(primary)) return Trip::Channel;
    if (memcmp(privateRx.ap,com.sc_ic.ic_bss->ni_bssid,6)) return Trip::Roam;
    return Trip::None;
}

int ItlIwx::removeAwdlSessionForScan()
{
    // Only session protection yields to the scan. The MAC and its peers stay installed.
    if (!privateRx.session) return 0;
    rxBusy(awdl_session::SessionRemove);
    const int err = removeAwdlSession();
    rxBusy(0);
    getMainCommandGate()->commandWakeup(&privateRx.busy);
    if (err) rxFault(RxCommand,err);
    return err;
}

// A START may arrive inside the ADD's commandSleep. Both must succeed before
// the next origin can spend a new pause or the producer can dispatch again.
void ItlIwx::finishScanPause(uint64_t now)
{
    auto &arm = activeTx;
    auto &pause = arm.pause;
    if (!pause.scanning() || !pause.restarting) return;
    if (privateRx.busy) { pause.resumeBlock = PauseHistory::RxBusy; return; }
    if (!arm.coverageTrial.coverage.up || privateRx.session != 2) {
        pause.resumeBlock = privateRx.session ? PauseHistory::Start : PauseHistory::Add;
        return;
    }
    checkArmPause();
    if (!arm.live) return;
    pause.resumeBlock = stationScanBlock();
    if (pause.resumeBlock != PauseHistory::Ready) return;
    if (stationRearmStatus() != awdl_peer::RearmRefusal::None || !rxHealthy()) {
        pause.resumeBlock = PauseHistory::Station;
        return;
    }
    if (!rxShadowChannel()) { pause.resumeBlock = PauseHistory::Channel; return; }
    bool ready = false;
    withPeer([&](auto &p) {
        if (p.report.withdraw || p.report.postingWithdrawal) {
            pause.resumeBlock = PauseHistory::Withdrawal;
            return;
        }
        if (p.demandTrip || p.reason != awdl_peer::Armed) {
            pause.resumeBlock = PauseHistory::Breaker;
            return;
        }
        pause.resumeBlock = PauseHistory::Owner;
        ready = arm.owner.resume();
        if (ready) {
            p.holdAir(awdl_air::Election::ScanHold,false,now);
            if (p.air.following()) p.air.since = now;
            p.resumeProfile(awdl_peer::Input::Profile::Scan,now);
            p.txPaused = p.scanHold = false;
        }
    });
    if (!ready) return;
    pause.resumeBlock = PauseHistory::Ready;
    arm.event(now,ActiveTx::ScanResume,unsigned(arm.coverageTrial.pauseSource),pause.resumeBlock);
    for (auto &station : baStations)
        for (auto &session : station.sessions)
            if (session.allocationOwned && !session.releaseSampled && session.baid < IWX_MAX_BAID)
                baWindows[session.baid].resumeHealth(pause.since,now);
    pause.resumeUs = (now-pause.scanClearNs)/1000;
    pause.finish(now);
    ++pause.resumes;
    if (activeTx.timerResult(txTimer->setTimeoutUS(1)) != kIOReturnSuccess) endActiveArm(Trip::UnknownOwner);
}

void ItlIwx::serviceScanPause(uint64_t now)
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    auto &pause = arm.pause;
    if (rx.busy) { pause.resumeBlock = PauseHistory::RxBusy; return; }
    if (armTxPending()) { pause.resumeBlock = PauseHistory::Fence; return; }
    if (!pause.restarting && rx.session) {
        pause.resumeBlock = PauseHistory::Remove;
        if (removeAwdlSessionForScan()) return;
    }
    if (!arm.live || !pause.scanning()) return;
    pause.resumeBlock = stationScanBlock();
    if (pause.resumeBlock == PauseHistory::Ready && rx.holds) pause.resumeBlock = PauseHistory::Hold;
    if (pause.resumeBlock != PauseHistory::Ready) {
        pause.scanClearNs = 0;
        pause.restarting = false;
        return;
    }
    if (!pause.scanClearNs) pause.scanClearNs = now;
    if (sessionRemovalSettling(now)) { pause.resumeBlock = PauseHistory::Quarantine; return; }
    if (now < pause.lastRequestNs+PauseHistory::settleNs) {
        pause.resumeBlock = PauseHistory::LastRequest;
        return;
    }
    if (!rxHealthy() || stationRearmStatus() != awdl_peer::RearmRefusal::None)
        pause.resumeBlock = PauseHistory::Station;
    else if (!rxShadowChannel()) pause.resumeBlock = PauseHistory::Channel;
    if (pause.resumeBlock != PauseHistory::Ready) {
        return;
    }
    pause.restarting = true;
    runSessionTick(now);
    finishScanPause(iwx_boot_time_ns());
}

void ItlIwx::handleStationRoamRequest()
{
    if (!getMainWorkLoop()->inGate()) {
        getMainCommandGate()->runAction([](OSObject *,void *owner,void *,void *,void *) -> IOReturn {
            static_cast<ItlIwx *>(owner)->handleStationRoamRequest();
            return kIOReturnSuccess;
        },this);
        return;
    }
    if (activeTx.live) peerScan(true);
    else {
        const auto now = iwx_boot_time_ns();
        withPeer([&](auto &p) { p.trip(awdl_peer::DfsOrRoamRequest,false,now); });
        awdl_peer::wakePeer(*this,now,1000);
    }
}

void ItlIwx::endArmOnTimeout()
{
    if (!activeTx.live && !activeTx.preparing) return;
    ++privateRx.timeouts;
    endActiveArm(Trip::Timeout);
}

void ItlIwx::scheduleSessionTick(unsigned delayUs)
{
    auto &arm = activeTx;
    if (!arm.live && !arm.preparing) return;
    auto &state = arm.coverageTrial;
    const auto now = iwx_boot_time_ns();
    auto due = now + uint64_t(MIN(delayUs,20000u))*1000;
    if (arm.pause.scanning() && due > arm.pause.since+arm.pause.limitNs())
        due = arm.pause.since+arm.pause.limitNs();
    if (state.tickDueNs && state.tickDueNs <= due) return;
    for (unsigned attempt = 0; attempt < 2; ++attempt) {
        if (tickTimer->wakeAtTime(kIOTimeOptionsWithLeeway,due,0) == kIOReturnSuccess) {
            state.tickDueNs = due;
            return;
        }
        ++state.timerErrors;
    }
    // No assumption that a failed replacement preserved the previous deadline.
    endArmOnTimeout();
}

/* The pulse of a session, every 20 ms: samples the peer state, watches that service and
 * windows keep coming, supervises a scan pause and a pending command, and runs the
 * receive tick. It ends the arm when one of them is overdue. */
void ItlIwx::handleSessionTickTimer()
{
    auto &arm = activeTx;
    auto &state = arm.coverageTrial;
    // Bootstrap the first route or retry a missed wake.
    if (arm.live && txTimer && !blockDueNs && nanRouteCarries(nanPeerAddress))
        arm.timerResult(txTimer->setTimeoutUS(1));
    state.tickDueNs = 0;
    if (!arm.live && !arm.preparing) return;
    const auto now = iwx_boot_time_ns();
    auto &timing = state.timing;
    TickPulse pulse;
    withPeer([&](auto &p) { samplePeerOnTick(p,now,pulse); });
    // This independent pulse survives a lost TX timer or Idle return.
    if (arm.live && arm.liveSinceNs && !arm.syncDisabled) watchServiceAndWindows(now,pulse);
    if (pulse.wakeReport) awdl_peer::wakePeer(*this,now,1);
    if (superviseScanPause(now)) return;
    if (privateRx.busy) ++timing.busySkips;
    if (timing.deadline && now < timing.deadline && now-state.lastTickNs < sessionTickSilenceLimitNs) {
        ++timing.commandSkips;
        state.lastTickNs = now;
        scheduleSessionTick(20000);
        return;
    }
    if (timing.deadline && now >= timing.deadline) {
        timing.fail(ETIMEDOUT,now,privateRx.closing);
        endArmOnTimeout();
        return;
    }
    if (now-state.lastTickNs >= sessionTickSilenceLimitNs) { endArmOnTimeout(); return; }
    scheduleSessionTick(20000);
    // A station scan may sleep inside the deferred replay. This independent
    // delivery still supervises the pause and cannot enter a second RX tick.
    if (arm.pause.scanning()) state.lastTickNs = now;
    if (!arm.live || state.inTick || privateRx.busy) return;
    state.inTick = true;
    if (arm.pause.active()) state.lastTickNs = now;
    privateRx.nextTickMS = 20;
    rxTick();
    state.inTick = false;
    if (arm.live && privateRx.nextTickMS < 20) scheduleSessionTick(privateRx.nextTickMS*1000);
}

/* Samples the peer state once per pulse, also in busy windows and windows without a send,
 * and notes for the watch whether the report owner has to be woken and since when a
 * usable window may be expected. */
void ItlIwx::samplePeerOnTick(awdl_peer::Input &p, uint64_t now, TickPulse &pulse)
{
    auto &arm = activeTx;
    auto &state = arm.coverageTrial;
    auto &timing = state.timing;
    // Sample on the workloop, including busy and zero-send windows.
    // This host-to-GP2 projection is diagnostic only. TX takes a fresh GP2 read.
    const auto stamp = arm.clockSampleNs && now >= arm.clockSampleNs ?
        arm.lastClock+(now-arm.clockSampleNs)/1000 : arm.lastClock;
    for (unsigned i=0; i<=multicastTrack; ++i)
        if (i == multicastTrack || p.air.peers[i].seen || dataWindows[i].end)
            sampleDataWindow(p,i,stamp,dataWindowEnd(p,i,stamp,now));
    expireQueuedData(p,stamp,now,false);
    if (arm.live && !p.wideNow(now)) noteWaitingUnicast(p,now);
    // Sample even a live arm with no covered PSF/MIF observations.
    p.sampleTree(now);
    p.sampleFamilyView();
    p.sampleRootSigns(now);
    p.sampleGap(now,false);
    if (p.followingBelowFamilySelf()) ++p.familyRoot.followingBlocked;
    const auto blocker = p.blocker(now,state.presenceRejects,arm.owner.budgetLimited,arm.owner.fence.pending,
                                   arm.pause.scanning(),privateRx.busy || !rxLifetime(),
                                   p.silence.pendingBuild < p.silence.buildBins);
    // A pass that ended before the root window names the second when no later step did.
    auto rootStep = arm.owner.takeRootBlock();
    if (rootStep == RootBlock::Unnamed &&
        (arm.serviceExit == ActiveTx::BusyService || arm.serviceExit == ActiveTx::Health ||
         arm.serviceExit == ActiveTx::Fence || arm.serviceExit == ActiveTx::Paused ||
         arm.serviceExit == ActiveTx::Settle || arm.serviceExit == ActiveTx::Drain ||
         arm.serviceExit == ActiveTx::WaitingReport || arm.serviceExit == ActiveTx::DataSent ||
         arm.serviceExit == ActiveTx::DeclineSent)) rootStep = RootBlock::Service;
    p.silence.sample(now,arm.live && (p.air.following() || p.familyElectsSelf()),false,blocker,rootStep);
    state.presenceRejects = 0;
    if (p.rootSilenceEstablished(now)) p.confirmed.lock = 0;
    p.sampleBridge(now,p.txTransition(now) && p.mayBridge(now));
    p.checkRootBeacons(now);
    pulse.wakeReport = p.report.withdraw;
    // Wake the report owner at its deadline before scoring TX inactivity.
    if (p.report.familyWaitDue(now)) {
        pulse.wakeReport = true;
        pulse.familyWaitNs = MIN(now,p.report.pending41[0]+awdl_air::graceNs);
    }
    // A bounded retry delay is intentional time without TX windows.
    pulse.retryDelay = p.waitingForSuccessor(now) ||
        (p.retryPending && !p.report.announced && (now < p.report.backoffUntilNs || p.retryLimited));
    pulse.reportTripNs = p.report.liveTripNs;
    if (pulse.reportTripNs && p.report.evidence.reason && !p.rearm.tracking) pulse.wakeReport = true;
    pulse.reconfirmedNs = p.report.reconfirmedNs;
    pulse.audible = !p.air.localHold && p.air.following() && now >= p.air.lastHeard() && now-p.air.lastHeard() < rxSecond;
    state.bootstrapReason = p.bootstrapReason(arm.live,privateRx.busy || state.inTick || timing.deadline,
                                               arm.pause.active(),privateRx.session == 2);
    awdl_prediction::increment(state.bootstrapCounts[state.bootstrapReason]);
    // Sample both histograms once per serviced pulse across arms.
    awdl_prediction::increment(p.bootstrapReasons[state.bootstrapReason]);
    awdl_prediction::increment(p.prediction.series.pulseAnchors[p.prediction.anchors]);
}

    /* A queued unicast may predate peer confirmation. Observes its original lease on this
 * pulse, outside sync construction and publication: the newest packet that is still
 * current and unicast names its destination to the peer state. */
void ItlIwx::noteWaitingUnicast(awdl_peer::Input &p, uint64_t now)
{
    for (unsigned remaining=dataQueue.depth; remaining; --remaining) {
        const auto &entry = dataQueue.at(remaining-1);
        if (entry.revision != p.air.revision || dataQueue.expired(entry,now)) continue;
        const auto *dest = dataSlots[entry.packet].raw;
        if (dest[0]&1) continue;
        p.noteUnicast(dest,now);
        if (p.wide.since) {
            p.wide.last = entry.at;
            break;
        }
    }
}

/* Restarts the service when the arm was not served for a second, or when no usable window
 * came within the grace time of audible, unpaused listening. */
void ItlIwx::watchServiceAndWindows(uint64_t now, TickPulse &pulse)
{
    auto &arm = activeTx;
    if (!pulse.audible || arm.pause.active() || pulse.retryDelay) arm.listenSinceNs = 0;
    else if (!arm.listenSinceNs) arm.listenSinceNs = now;
    const auto lastRecovery = MAX(arm.liveSinceNs,arm.watchdogRecoveryNs);
    const bool serviceLate = now-MAX(lastRecovery,arm.serviceNs) > rxSecond;
    // Polling an unconfirmed report cannot evaluate a usable
    // follower window. Give the report owner G of audible, unpaused time.
    const auto windowFrom = MAX(MAX(arm.windowNs,pulse.familyWaitNs),MAX(pulse.reportTripNs,pulse.reconfirmedNs));
    const auto windowDeadline = MAX(lastRecovery,MAX(arm.listenSinceNs,windowFrom))+awdl_air::graceNs;
    const bool windowLate = arm.listenSinceNs && now > windowDeadline;
    if (serviceLate || windowLate) {
        ++txSession.watchdogResets[serviceLate ? 0 : 1];
        arm.watchdogRecoveryNs = now;
        if (windowLate) {
            txSession.windowWatchdog[0] = arm.rootGrant.w.target;
            txSession.windowWatchdog[1] = windowDeadline;
            txSession.windowWatchdog[2] = now;
            withPeer([&](auto &p) {
                p.resumeProfile(awdl_peer::Input::Profile::Local,now);
            });
        }
        if (txTimer) arm.timerResult(txTimer->setTimeoutUS(1));
        pulse.wakeReport = true;
    }
}

/* Notes what holds a scan pause open and ends the arm when the pause lasted too long.
 * Returns true when the arm was ended. */
bool ItlIwx::superviseScanPause(uint64_t now)
{
    auto &arm = activeTx;
    auto &state = arm.coverageTrial;
    auto &timing = state.timing;
    if (arm.pause.scanning()) {
        if (timing.deadline) arm.pause.resumeBlock = PauseHistory::Command;
        else if (state.inTick) arm.pause.resumeBlock = PauseHistory::TickBusy;
        else if (privateRx.busy) arm.pause.resumeBlock = PauseHistory::RxBusy;
        else if (privateRx.deferredScan) arm.pause.resumeBlock = PauseHistory::Deferred;
    }
    if (arm.pause.scanning()) observeStationScan(now);
    if (arm.pause.scanning() && arm.pause.expired(now)) {
        ++arm.pause.escalations[1];
        endActiveArm(Trip::Scan);
        return true;
    }
    return false;
}

void ItlIwx::handleSessionWatchdogTimer()
{
    auto &arm = activeTx;
    auto &state = arm.coverageTrial;
    const auto now = iwx_boot_time_ns();
    if (arm.live || arm.preparing) {
        auto deadline = state.lastTickNs+sessionTickSilenceLimitNs;
        auto &timing = state.timing;
        if (timing.deadline && timing.deadline < deadline) deadline = timing.deadline;
        if (timing.deadline && now >= timing.deadline)
            timing.fail(ETIMEDOUT,now,privateRx.closing);
        if (now < deadline) {
            // Publish before the next supervision interval could cross one second.
            const auto published = state.publishedNs;
            if (hardTimer->wakeAtTime(kIOTimeOptionsWithLeeway,deadline,0) == kIOReturnSuccess) {
                if (!published || now-published >= publishIntervalLimitNs-sessionTickSilenceLimitNs) rxPublish();
                return;
            }
            ++state.timerErrors;
        }
        endArmOnTimeout();
    }
    if (!com.sc_pcitag) return;
    if (arm.reason == Trip::Timeout) {
        // Publish the revoked producer first. This worker owns an independent
        // path to the bounded firmware fence and REMOVE, even if rxTimer vanished.
        rxPublish();
        if (!privateRx.busy && !state.timing.step) rxClose(RxDeadline);
    }
    // Quiet retirement can otherwise stop the legacy publisher inside its throttle.
    rxPublish();
}

void ItlIwx::retireSessionAtArmEnd(Trip why)
{
    auto &state = activeTx.coverageTrial;
    auto &coverage = state.coverage;
    uint64_t stamp = activeTx.lastClock;
    if ((coverage.up || coverage.probe) && !fBzFault) readExtendedGP2(stamp,stamp);
    if (stamp < coverage.start) stamp = coverage.start;
    withPeer([&](auto &p) {
        const auto hostNs = iwx_boot_time_ns();
        expireQueuedData(p,stamp,hostNs,true);
        for (unsigned i=0; i<=multicastTrack; ++i) sampleDataWindow(p,i,stamp,0);
        p.txPaused = true;
        activeTx.owner.endDrain(hostNs);
    });
    coverage.sample(stamp);
    coverage.close(stamp,awdl_session::Retire,unsigned(why));
    if (state.txStep) {
        const auto hostNs = iwx_boot_time_ns();
        state.timing.record(state.txStep,IWX_TX_CMD,why == Trip::Timeout ? ETIMEDOUT : ECANCELED,
                            hostNs-state.txStartedNs,hostNs,false);
        state.txStep = 0;
    }
    while (dataInput.depth) {
        const auto item = dataInput.pop();
        dataInput.finish(item,false);
        mbuf_freem(item.packet);
        ++dataInput.outside;
    }
    state.advertised = {};
    state.declines.discard();
}

void ItlIwx::serviceShadowOpening(uint32_t raw, uint64_t now, uint64_t sampleNs)
{
    auto &state = activeTx.coverageTrial;
    const auto &coverage = state.coverage;
    // A new ADD owns no window until its matched START.
    // Use the clock read at the notification or tick to arm the dedicated opening timer.
    uint64_t edge = 0;
    withPeer([&](auto &p) {
        auto &shadow = p.shadow;
        // A session's proof holds only while the link is beside 44.
        if (!state.channelSwitch.linked) shadow.armProof(0);
        // Drive the next uncommitted opening from the covered
        // session tick as well as RX. A busy forecast is not a measured grant.
        p.prediction.expire(sampleNs);
        const bool due = p.txTrial && p.rootAudible(sampleNs) && !p.txPaused &&
            !p.scanHold && !p.air.localHold && !p.report.outstanding && !p.report.awaiting &&
            !p.report.withdraw && !p.report.evidence.reason && p.prediction.anchors == 3 &&
            !p.prediction.rejectStreak && p.needsPlanOpening(p.prediction.series.locks,sampleNs);
        const bool firstDue = due && !p.dueSince;
        p.sampleDue(due,sampleNs);
        if (due && coverage.up && !shadow.watch && !shadow.finished) {
            const auto &pred = p.prediction;
            const unsigned age = raw-pred.gp2;
            if (age <= 2000000 && now >= age) {
                const auto anchor = now-age;
                const auto firstEdge = MAX(now+1,coverage.start+awdl_shadow::guard);
                if (shadow.phase == awdl_shadow::Listening && now >= shadow.w.opening+awdl_report::openingBudgetUs)
                    shadow.finish(awdl_shadow::LateStart);
                if (shadow.phase == awdl_shadow::Accounting) shadow.closeAccounting(true);
                const bool distant = firstDue && shadow.w.opening > firstEdge+awdl_air::slotUs;
                if (shadow.phase == awdl_shadow::Planned && (distant || shadow.w.opening < firstEdge || shadow.planReplaced))
                    shadow.finish(awdl_shadow::Interrupted);
                if (shadow.phase == awdl_shadow::Idle) {
                    state.beacons.feed(shadow);
                    const auto allowed = p.followerSearchMask(activeTx.prefix,false);
                    shadow.observe(pred,com.sc_generation,[&](uint32_t target) {
                        return p.shadowBlockers(target,true);
                    },false,p.familyTemplate(),allowed,unsigned(firstEdge-anchor),true);
                }
            }
        }
        if (shadow.phase == awdl_shadow::Idle) return;
        shadow.check(p.prediction);
        state.beacons.feed(shadow);
        if (due && coverage.up && shadow.phase == awdl_shadow::Listening && !shadow.planReplaced &&
            shadow.w.request == coverage.request && now < shadow.w.opening+awdl_report::openingBudgetUs)
            p.sampleDue(true,sampleNs,true);
        if (shadow.phase == awdl_shadow::Accounting) {
            shadow.closeAccounting(now >= shadow.w.end && now-shadow.w.end >= 500000);
            return;
        }
        if (!coverage.up || shadow.phase != awdl_shadow::Planned) return;
        const auto blockers = p.shadowBlockers(shadow.w.target,true);
        if (blockers) { shadow.disqualify(blockers); return; }
        uint64_t shadowNow;
        if (!shadow.clock(raw,shadowNow)) { shadow.finish(awdl_shadow::ClockUnknown); return; }
        // The first anchor after GP2 wrap can be in a different 32-bit epoch
        // from START. Extend the forecast into the boot clock before comparing.
        const auto offset = now-shadowNow;
        shadow.rx += offset;
        shadow.w.opening += offset;
        shadow.w.closing += offset;
        const uint64_t until = shadow.w.closing+awdl_shadow::guard;
        if (shadow.w.opening < coverage.start+awdl_shadow::guard) {
            if (coverage.lastEnd && coverage.lastEnd < coverage.start && coverage.lastEnd < until) {
                ++state.gapStraddles;
                shadow.finish(awdl_shadow::ShortGrant);
            } else shadow.finish(awdl_shadow::LateStart);
            return;
        }
        if (until > coverage.expiry()) {
            if (!shadow.deferred) ++state.deferred;
            shadow.deferred = true;
            return;
        }
        if (now >= shadow.w.opening && now-shadow.w.opening >= awdl_report::openingBudgetUs) {
            shadow.finish(awdl_shadow::LateStart);
            return;
        }
        shadow.protectedUs = coverage.sessionUs;
        shadow.w.request = coverage.request;
        shadow.armProof(state.channelSwitch.linked ? coverage.request : 0);
        shadow.setPhase(awdl_shadow::Requested);
        shadow.grants.begin(shadow.w.target,true);
        shadow.grants.notification(1,1,shadow.phase);
        shadow.notification(true,coverage.start,state.startReadUs);
        p.sampleDue(due,sampleNs,shadow.phase == awdl_shadow::Listening);
        if (shadow.phase == awdl_shadow::Listening)
            edge = shadow.w.opening >= now ? sampleNs+(shadow.w.opening-now)*1000 : sampleNs-(now-shadow.w.opening)*1000;
    });
    if (edge) awdl_peer::scheduleOpening(*this,iwx_boot_time_ns(),edge);
}

void ItlIwx::runSessionTick(uint64_t host)
{
    auto &arm = activeTx;
    auto &state = arm.coverageTrial;
    auto &coverage = state.coverage;
    auto &rx = privateRx;
    state.lastTickNs = host;
    uint32_t raw, uncertainty;
    uint64_t now;
    if (!rxClock(raw,uncertainty) || !advanceArmClock(raw,now)) {
        if (arm.owner.fence.pending || arm.quarantineEndNs) return;
        endActiveArm(Trip::End);
        return;
    }
    coverage.sample(now);
    bool queued = false;
    for (unsigned queue=IWX_DQA_CMD_QUEUE+1; queue<32 && queue<nitems(com.txq); ++queue)
        if ((fBzQueueOwned & (1u<<queue)) && com.txq[queue].queued) queued = true;
    if (stationOrSessionOverdue(now,host,queued)) return;
    rx.nextTickMS = MIN(rx.nextTickMS,20u);
    if (arm.pause.active() && !(arm.pause.scanning() && arm.pause.restarting)) return;
    if (stationRearmStatus() != awdl_peer::RearmRefusal::None || !rxHealthy() || !rxShadowChannel()) {
        return;
    }
    if (!arm.pause.active()) serviceShadowOpening(raw,now,host);
    if (coverage.up) return;
    if (rx.session || rx.busy || rx.windowsRetired || !coverage.canRequest(now)) return;
    // Never queue an ADD behind a descriptor or its matched flush.
    if (armTxPending() || state.timing.step) return;
    uint32_t sessionUs = awdl_session::durationUs;
    if (state.channelSwitch.linked && !planSessionBeside44(now,host,sessionUs)) return;
    requestSession(now,host,sessionUs);
}

/* Watches the station's waiting frames and the session's start and end. Beside 44 the
 * station comes first: a starved station or a session that does not start backs the
 * switching off; without the channel switch they end the arm. Returns true when this
 * tick is over. */
bool ItlIwx::stationOrSessionOverdue(uint64_t now, uint64_t host, bool queued)
{
    auto &arm = activeTx;
    auto &state = arm.coverageTrial;
    auto &coverage = state.coverage;
    auto &rx = privateRx;
    if (state.channelSwitch.linked) {
        // Beside 44 the station comes first: its waiting frames or a session that does not
        // start stop the switching for a while and leave the arm as it is.
        auto &away = state.channelSwitch;
        if (queued && coverage.up) ++away.counters.stationWaiting;
        if (state.station.queued(host/1000,queued)) {
            state.station.since = 0;
            away.backoff.fail(host,awdl_switch::Starved);
        }
        if (coverage.pending && now >= coverage.request+awdl_switch::startLimitUs) {
            ++rx.timeouts;
            // Taken back, so that no late start finds the path waiting.
            away.backoff.fail(host,awdl_switch::NoStart);
            removeAwdlSessionForScan();
            return true;
        }
        // The device ends a session one length after its start, and beside 44 a start can
        // be late: the end is awaited from the start, not from the request.
        if (coverage.up && now >= coverage.start+coverage.sessionUs+awdl_switch::State::endLimitUs) { ++rx.timeouts; endActiveArm(Trip::Timeout); return true; }
    } else {
        if (state.station.queued(host/1000,queued)) { endActiveArm(Trip::StationStarved); return true; }
        if (coverage.timedOut(now)) { ++rx.timeouts; endActiveArm(Trip::Timeout); return true; }
    }
    return false;
}

/* Beside 44: decides when the radio next goes to 44 and for how long, from the sequence
 * we last sent or, as follower, the master's timeline with the family's plan. Returns
 * false when no session is asked for now; a later tick is scheduled where one is due. */
bool ItlIwx::planSessionBeside44(uint64_t now, uint64_t host, uint32_t &sessionUs)
{
    auto &state = activeTx.coverageTrial;
    auto &away = state.channelSwitch;
    if (away.backoff.holds(host)) return false;
    if (host < away.notBefore) {
        // Wake at the due time: the next tick alone comes up to its whole period late.
        if (AWDL_PART_REQUEST_ON_TIME) scheduleSessionTick(unsigned((away.notBefore-host+999)/1000));
        return false;
    }
    // As root the slots follow the sequence we last sent. As follower they follow the
    // master's timeline with the family's plan, as the windows for sending do: a cycle
    // of our own would meet the master's slots only by chance.
    const auto &sent = state.advertised;
    const bool known = sent.opening && now >= sent.opening;
    bool following = false;
    uint16_t familyPlan44 = 0, master44 = 0;
    awdl_switch::Position masterAt;
    withPeer([&](awdl_peer::Input &p) {
        if (!p.air.following()) return;
        const auto &master = p.air.master;
        const unsigned slot = master.slotAt(uint32_t(now),host);
        if (slot >= 16) return;
        if (known) {
            // The sequence we sent as follower counts its slots as the master does. Only
            // then do the master's own slots on 44 join it.
            if (sent.role == Mode::Follower && slot == sent.slotAt(now)) {
                master44 = master.a.channelMask;
                // Noted for the presence; it lapses when not noted again.
                away.presence.master(master44,host);
            }
            return;
        }
        following = true;
        masterAt = {slot,master.intoSlot(uint32_t(now))};
        familyPlan44 = servedSlots(p.confirmedContext() ? p.txPlan(host) : p.prediction.series.nativePlan);
        master44 = master.a.channelMask;
    });
    const auto cycle = awdl_switch::timeline(known,sent.mask,
        known ? awdl_switch::Position{sent.slotAt(now),uint32_t((now-sent.opening)%awdl_switch::slotUs)} : awdl_switch::Position{},
        following,familyPlan44,masterAt,away.cycle.at(now));
    away.radio = awdl_switch::visitSlots(cycle.plan44);
    // The radio goes where our last root frame said it would be.
    const uint16_t familyRadio = away.radio;
    // And where our last follower frame said, inside the master's slots.
    if (AWDL_PART_PRESENCE_WHILE_DATA && known &&
        away.presence.takes(sent.role == Mode::Root,sent.role == Mode::Follower,master44,host) &&
        awdl_switch::bounded(uint16_t(away.radio | away.presence.extra))) away.radio |= away.presence.extra;
    if (master44 && cycle.source != awdl_switch::Counters::Own) {
        // The joined runs first, then the master's slots: neither moves a slot of the plan.
        const uint16_t listening = awdl_switch::listenSlots(away.radio,master44);
        if (listening != away.radio && awdl_switch::bounded(listening)) {
            away.radio = listening;
            ++away.counters.masterSlotsJoined;
        }
    }
    const auto position = cycle.position;
    // Advertising X removes 44 from sent.mask. Keep the virtual session up for those X slots
    // too. Leave the actual 44 mask and the presence accounting intact.
    auto hostSlots = away.radio;
    if (known) hostSlots = nanX.hostSlots(hostSlots,host/1000);
    const auto session = awdl_switch::nextSession(hostSlots,position);
    if (!session.us) {
        away.notBefore = host+uint64_t(session.waitUs)*1000;
        scheduleSessionTick(session.waitUs);
        return false;
    }
    // The station has its slot between two absences, whatever cycle the last one followed.
    if (const uint32_t gapUs = away.stationGapUs(host)) {
        ++away.counters.cappedRuns;
        away.notBefore = host+uint64_t(gapUs)*1000;
        scheduleSessionTick(gapUs);
        return false;
    }
    sessionUs = session.us;
    if (away.radio != familyRadio) away.presence.asked(
        awdl_switch::nextSession(away.radio,position).us,awdl_switch::nextSession(familyRadio,position).us);
    away.absentFor(host,session.us);
    ++away.counters.requested;
    away.counters.slipped(session.slipUs);
    ++away.counters.cycle[cycle.source];
    if (cycle.source == awdl_switch::Counters::Own) away.cycle.used();
    away.sessions.requested(hostSlots,position,session.us);
    return true;
}

/* Asks the device for a session of this length and settles a refusal: beside 44 a refusal
 * of a device that still answers backs the switching off, any other failure ends the arm. */
void ItlIwx::requestSession(uint64_t now, uint64_t host, uint32_t sessionUs)
{
    auto &arm = activeTx;
    auto &state = arm.coverageTrial;
    auto &coverage = state.coverage;
    auto &rx = privateRx;
    coverage.begin(now,sessionUs);
    rx.session = 1;
    rxBusy(awdl_session::SessionAdd);
    rx.requestTime = host;
    ++rx.requested;
    ++rx.chainedRequests;
    arm.mi.requests.add(host);
    int err = rxStep(7,false);
    if (!rxLifetime()) return;
    rxBusy(0);
    getMainCommandGate()->commandWakeup(&rx.busy);
    if (state.channelSwitch.linked && err && err != ETIMEDOUT && !fBzFault) {
        // The device refused the session and still answers: no session exists.
        ++rx.failures;
        state.channelSwitch.backoff.fail(iwx_boot_time_ns(),awdl_switch::Command);
        coverage.close(now,awdl_session::Retire,0);
        coverage.request = 0;
        rx.session = 0;
        getMainCommandGate()->commandWakeup(&rx.session);
        return;
    }
    if (err || fBzFault) {
        ++rx.failures;
        endActiveArm(err == ETIMEDOUT ? Trip::Timeout : Trip::UnknownOwner);
        rxFault(RxCommand,err ? err : EIO);
        return;
    }
    ++rx.accepted;
    if (!arm.live || (!arm.pause.scanning() && !rxHealthy())) rxClose(rx.latch ? RxReason(rx.latch) : RxHealth);
}

bool ItlIwx::handleSessionNotification(unsigned start, unsigned status)
{
    auto &arm = activeTx;
    auto &coverage = arm.coverageTrial.coverage;
    if (!arm.live || (!coverage.up && !coverage.pending)) return false;
    auto &rx = privateRx;
    uint32_t raw, uncertainty;
    uint64_t now;
    const auto sampleNs = iwx_boot_time_ns();
    rx.firmwareStatus = status;
    const bool clock = rxClock(raw,uncertainty) && advanceArmClock(raw,now);
    if (!clock && !start && status == 1 && rx.session == 2 && coverage.up && arm.owner.fence.pending) {
        closeSessionWithoutClock(now);
        return true;
    }
    auto &away = arm.coverageTrial.channelSwitch;
    if (away.linked && clock && status != 1 && rx.session && !arm.owner.fence.pending) {
        sessionRefusedBeside44(now,sampleNs);
        return true;
    }
    bool lateStart = false;
    if (away.linked && start && status == 1 && clock && rx.session == 1 && coverage.pending && !coverage.up && now >= coverage.request) {
        // Beside 44 a start may come later than a short session is long. Inside the start
        // limit it is taken; beyond it the tick takes the session back as one that did not start.
        if (now >= coverage.request+awdl_switch::startLimitUs) { scheduleSessionTick(1); return true; }
        lateStart = now >= coverage.expiry();
    }
    // The device ended the session itself while a frame of ours is
    // with it. The session is over; the end below serves the frame's proof as after a
    // normal end, and the switching pauses as after a refused session.
    const bool lostWithFrame = AWDL_PART_SESSION_LOST_KEEPS_PROOF && away.linked && clock && !start && status != 1 &&
        rx.session == 2 && coverage.up && arm.owner.fence.pending;
    if (lostWithFrame) {
        ++rx.failures;
        ++away.counters.lostWithFrame;
        away.backoff.fail(sampleNs,awdl_switch::Refused);
    }
    if ((status != 1 && !lostWithFrame) || !clock ||
        (start ? rx.session != 1 || !coverage.opened(now,away.linked ? awdl_switch::startLimitUs : 0) : rx.session != 2 || !coverage.up)) {
        ++rx.failures;
        endActiveArm(Trip::End);
        return true;
    }
    if (away.linked) countSessionBeside44(start,lateStart,now,sampleNs);
    // An arm that ended with the scan pause has nothing left to wake.
    if (start && !sessionStarted(raw,uncertainty,now,sampleNs)) return true;
    if (!start) sessionEnded(raw,uncertainty,now);
    getMainCommandGate()->commandWakeup(&rx.session);
    awdl_peer::wakePeer(*this,iwx_boot_time_ns(),1);
    scheduleSessionTick(1);
    return true;
}

/* The session's end came but the device clock could not be read, with a frame of ours
 * still at the device. END is real: close coverage at the last measured instant, then
 * service only the outstanding proof. A later START needs a fresh device clock. */
void ItlIwx::closeSessionWithoutClock(uint64_t &now)
{
    auto &arm = activeTx;
    auto &coverage = arm.coverageTrial.coverage;
    auto &rx = privateRx;
    coverage.close(arm.lastClock < coverage.start ? coverage.start : arm.lastClock,awdl_session::End,unsigned(arm.pause.cause));
    rx.session = 0;
    ++rx.ended;
    arm.rootGrant.phase = awdl_shadow::Idle;
    arm.coverageTrial.declines.discard();
    withPeer([](auto &p) { p.shadow.finish(awdl_shadow::ClockUnknown); });
    readFenceTime(arm.owner,now);
    recordHeldFrame(now,true);
    getMainCommandGate()->commandWakeup(&rx.session);
    activeTx.timerResult(txTimer->setTimeoutUS(1));
}

/* Beside 44 the device did not grant the session, or ended it: nothing of it is left, and
 * the switching backs off. */
void ItlIwx::sessionRefusedBeside44(uint64_t now, uint64_t sampleNs)
{
    auto &arm = activeTx;
    auto &coverage = arm.coverageTrial.coverage;
    auto &rx = privateRx;
    auto &away = arm.coverageTrial.channelSwitch;
    ++rx.failures;
    away.backoff.fail(sampleNs,awdl_switch::Refused);
    if (coverage.up) {
        away.counters.ended(coverage.start,now);
        withPeer([&](auto &p) { p.air.listening.ended(sampleNs); });
    }
    coverage.close(now,awdl_session::Retire,0);
    coverage.request = 0;
    rx.session = 0;
    arm.rootGrant.phase = awdl_shadow::Idle;
    arm.coverageTrial.declines.discard();
    withPeer([](auto &p) { p.shadow.finish(awdl_shadow::Interrupted); });
    getMainCommandGate()->commandWakeup(&rx.session);
    scheduleSessionTick(1);
}

/* Beside 44: counts the session's start or end, and tells the election the times we
 * listen on 44. */
void ItlIwx::countSessionBeside44(bool start, bool lateStart, uint64_t now, uint64_t sampleNs)
{
    auto &coverage = activeTx.coverageTrial.coverage;
    auto &away = activeTx.coverageTrial.channelSwitch;
    if (start) {
        away.counters.started(coverage.request,now,coverage.sessionUs);
        away.sessions.started(now > coverage.request ? now-coverage.request : 0);
        if (lateStart) ++away.counters.lateStarts;
        away.absentFor(sampleNs,coverage.sessionUs);
    } else {
        away.counters.ended(coverage.start,now);
        away.sessions.ended(now > coverage.start ? now-coverage.start : 0);
    }
    // The election counts a master's slot as missed only inside these times on 44.
    withPeer([&](auto &p) { start ? p.air.listening.began(sampleNs) : p.air.listening.ended(sampleNs); });
}

/* The device started the session: a scan pause ends, the shadow opening is served and
 * the transmit timer is woken. Returns false when the arm was no longer live once the
 * scan pause had ended; nothing further was done then. */
bool ItlIwx::sessionStarted(uint32_t raw, uint32_t uncertainty, uint64_t now, uint64_t sampleNs)
{
    auto &arm = activeTx;
    auto &rx = privateRx;
    rx.session = 2;
    ++rx.started;
    arm.coverageTrial.startReadUs = uncertainty;
    rx.lastStart = sampleNs;
    finishScanPause(sampleNs);
    if (!arm.live) return false;
    if (!arm.pause.active() && rxHealthy() && rxShadowChannel())
        serviceShadowOpening(raw,now,sampleNs);
    arm.mi.grants.add(rx.lastStart);
    if (!arm.pause.active() && activeTx.timerResult(txTimer->setTimeoutUS(1)) != kIOReturnSuccess)
        endActiveArm(Trip::UnknownOwner);
    return true;
}

/* The device ended the session: coverage closes, the shadow window is accounted, and a
 * frame still at the device gets its proof served or ends the arm. */
void ItlIwx::sessionEnded(uint32_t raw, uint32_t uncertainty, uint64_t now)
{
    auto &arm = activeTx;
    auto &coverage = arm.coverageTrial.coverage;
    auto &rx = privateRx;
    coverage.close(now,awdl_session::End,unsigned(arm.pause.cause));
    rx.session = 0;
    ++rx.ended;
    arm.rootGrant.phase = awdl_shadow::Idle;
    arm.coverageTrial.declines.discard();
    withPeer([&](auto &p) {
        auto &shadow = p.shadow;
        if (shadow.phase != awdl_shadow::Listening) return;
        uint64_t stamp;
        if (!shadow.clock(raw,stamp)) shadow.finish(awdl_shadow::ClockUnknown);
        else {
            if (stamp < shadow.w.request+shadow.protectedUs) ++arm.coverageTrial.earlyEnds;
            shadow.notification(false,stamp,uncertainty);
            shadow.closeAccounting(false);
        }
    });
    recordHeldFrame(now,true);
    if (arm.owner.fence.pending && (arm.owner.fence.recovering || arm.owner.fence.matched)) {
        if (activeTx.timerResult(txTimer->setTimeoutUS(1)) != kIOReturnSuccess) endActiveArm(Trip::Flush);
    } else
    if (arm.owner.fence.pending) endActiveArm(Trip::End);
}

// Project the same AW counter and slot mask as the on-air prefix builder.
// The last station beacon and the measured ADD/START still gate each opening.
bool ItlIwx::admitTxWindow(awdl_peer::Input &p, uint64_t now, uint64_t &rootRx, uint64_t &next, bool rootProbe, bool *alreadyServed)
{
    auto &arm = activeTx;
    // Record the first failed continuous admission predicate.
    using R = awdl_session::WindowReject;
    auto &trial = arm.coverageTrial;
    const auto &coverage = trial.coverage;
    // The silence record hears these refusals too. Observe only.
    auto reject = [&](R why) {
        nanSilence.windowRefused(unsigned(why),iwx_boot_time_ns());
        if (p.realTime.startWanted(iwx_boot_time_ns())) ++startRefused[unsigned(why)];
        return trial.reject(arm.mode,why);
    };
    if (!coverage.live(now)) return reject(R::Session);
    if (!p.nativePresence) return reject(R::Presence);
    if (!p.nativeTiming) return reject(R::Timing);
    if (!awdlChannels.freshConcurrent44()) return reject(R::Concurrent44);
    const auto &plan = p.prediction.series.nativePlan;
    const bool local = rootProbe || arm.mode == Mode::Root; // Same guards on a relock probe.
    const auto host = iwx_boot_time_ns();
    // A current native successor offer owns the new lock's service.
    p.sampleTree(host); // Measure the former veto at this window.
    const bool adopted = !local && p.adoptedService(host);
    const bool silent = !local && p.silentPresence(host);
    const bool bridge = silent || (!local && p.txTransition(host) && p.mayBridge(host));
    // Raw data presence cannot extend the driver's covered successor clock.
    if (!local && !silent && p.report.driverConfirmed && !p.driverProfile(host)) return reject(R::ReportEvidence);
    if (!local && p.clockProbeSince && !bridge) return reject(R::ReportEvidence);
    CommonWindow window{};
    uint16_t mask = servedSlots(plan);
    if (local) {
        if (!arm.timeline.window(now,p.report.sync[4],window)) return reject(R::Timeline);
    } else {
        const auto &last = p.prediction.last;
        const unsigned age = uint32_t(now)-p.prediction.gp2;
        if (!bridge && !adopted && !p.follows()) {
            awdl_prediction::increment(trial.followLockRelation[p.followLockRelation()]);
            static_assert(sizeof(trial.followLockTerms)/sizeof(trial.followLockTerms[0]) == awdl_peer::Input::FollowLockTerms, "one bin per term");
            awdl_prediction::increment(trial.followLockTerms[p.followLockTerm()]);
            return reject(R::FollowLock);
        }
        if (!p.rootProfileValid) return reject(R::RootProfile);
        if (last.period != 16 || last.presence != 4) return reject(R::RootSchedule);
        if (!last.until || last.until > LocalTimeline::eawUs) return reject(R::Countdown);
        if (age > 2000000 || now < age) return reject(R::AnchorAge);
        if (!bridge && (p.report.outstanding || p.report.awaiting)) return reject(R::ReportEvidence);
        if (!bridge && !adopted && (!p.report.evidence.confirmed || p.report.withdraw)) return reject(R::ReportEvidence);
        if (!bridge && !adopted && p.report.evidence.posts[p.report.openIndex%64].returnBoundUs >= awdl_shadow::guard)
            return reject(R::ReportBound);
        rootRx = now-age;
        const uint64_t phase = age + LocalTimeline::eawUs-last.until;
        if (now < phase%LocalTimeline::eawUs) return reject(R::PhaseAge);
        window.opening = now-phase%LocalTimeline::eawUs;
        window.firstAw = uint16_t(last.target-4+4*(phase/LocalTimeline::eawUs));
        mask = p.followerGrantSlots(window.firstAw);
        if (bridge) mask = silent ? 0 : p.txSlots(window.firstAw,host);
    }
    next = window.opening+LocalTimeline::eawUs-now;
    // Skip both PSF and MIF before reserving.
    if (!rootProbe && !(nanPlan.slots() & (1u<<((window.firstAw/4)%16)))) {
        if (alreadyServed) *alreadyServed=true; // X can still carry unicast.
        return reject(R::UnservedSlot);
    }
    const bool outsideReport = !local && (bridge ? !mask : !p.reportPlan(window.firstAw));
    if (outsideReport) {
        // Preserve the plan-reopen observation even when presence can use this EAW.
        p.observeConfirmedWindow(false,host);
        const auto slotBit = 1u << ((window.firstAw/4)%16);
        if (p.stale.firstNs && (p.air.master.a.channelMask & slotBit) && !p.shadowBlockers(window.firstAw,true))
            p.stale.planRejected = true;
        mask = p.presenceSlots(window.firstAw,host);
    }
    if (outsideReport && !mask) {
        // Feed the actual refused target into the opening decision.
        const auto planTerm = p.reportPlanTerm(window.firstAw,bridge);
        p.silence.remember(p.silence.pendingPlan,planTerm);
        ++p.mifBlocked[p.ReportCoverage];
        // A different unicast destination may be on 44 while the root sleeps.
        // Only the root slot predicate is sync-specific. Keep native and shadow
        // readiness, and check the actual destination again at the doorbell.
        const auto &anchor = p.prediction.last;
        const auto slotBit = 1u<<((window.firstAw/4)%16);
        const auto blockers = p.reportNativeBlockers(window.firstAw);
        if (!bridge && alreadyServed && anchor.channelsKnown && anchor.entries == 16 && anchor.step == 3 &&
            plan.count() == 16 && plan.bytes[7] == 3 && !(blockers & ~awdl_shadow::blockedBy(awdl_shadow::NativeSlot)) &&
            !p.shadowBlockers(window.firstAw,true) &&
            (!(anchor.channelMask & slotBit) || (blockers & awdl_shadow::blockedBy(awdl_shadow::NativeSlot))))
            *alreadyServed = true;
        // The parent is off 44 in this EAW. That is ordinary sleep, not a block.
        if (planTerm == awdl_peer::Input::PlanTerm::ParentSlot) return reject(R::ParentSleep);
        return reject(R::ReportPlan);
    }
    // A usable target breaks the streak even when spacing or the owner delays TX.
    if (!local && !outsideReport && p.stale.firstNs && p.sync151(iwx_boot_time_ns()).size) p.stale = {};
    unsigned slot = plan.slot(window.firstAw);
    if (bridge && !silent) slot = p.confirmed.plan.slot(window.firstAw);
    // A refreshed follower countdown can move the same EAW by a few us.
    const auto &last = arm.coverageTrial.advertised;
    if (last.opening && last.aw == window.firstAw && now >= last.opening &&
        now-last.opening < 2*LocalTimeline::eawUs) {
        if (alreadyServed) *alreadyServed = true;
        return reject(R::AdvertisedRepeat);
    }
    if (slot >= 16 || !(mask & (1u<<slot))) return reject(R::UnservedSlot);
    auto &rootGrant = arm.rootGrant;
    if (rootGrant.w.opening != window.opening || rootGrant.phase != awdl_shadow::Listening ||
        rootGrant.w.request != coverage.request || rootGrant.timingRevision != p.timingRevision || rootGrant.mask != mask) {
        rootGrant = {};
        rootGrant.w.opening = window.opening;
        rootGrant.w.closing = window.opening+LocalTimeline::awUs;
        rootGrant.w.start = coverage.start;
        rootGrant.w.request = coverage.request;
        rootGrant.w.target = window.firstAw;
        rootGrant.w.nativeSlot = slot;
        rootGrant.w.nativeChannel = awdl_link::channel();
        rootGrant.mask = mask;
        rootGrant.timingRevision = p.timingRevision;
        rootGrant.afAllowed = !local || arm.rootPrefix.acceptAf(p.report.sync[4]);
        rootGrant.phase = awdl_shadow::Listening;
        if (local) arm.rootWindowRoom();
        if (local && arm.rootWindowsUsed < nitems(arm.rootWindows))
            arm.rootWindows[arm.rootWindowsUsed++] = {window.opening,window.firstAw,slot,mask,0,0};
    }
    if (!rootGrant.afAllowed) return reject(R::RootAf);
    trial.beacons.witness(rootGrant.audit,uint32_t(window.opening),uint32_t(rootGrant.w.closing));
    const auto failure = awdl_report::guardBeside44(awdl_report::openingGuard(rootGrant,awdl_session::durationUs,true),
                                                  trial.channelSwitch.linked);
    if (failure != awdl_shadow::GuardFailure::None) {
        trial.lastGuard = failure;
        return reject(R::OpeningGuard);
    }
    if (!local) arm.followerGrantMask = mask;
    memcpy(arm.bssid,p.configBssid,6);
    if (!local && memcmp(p.rootBssid,arm.bssid,6)) return reject(R::RootBssid);
    if (adopted) p.confirmed.measured = true;
    return true;
}

bool ItlIwx::advertisedSlotCovers(uint64_t stamp, uint64_t &end)
{
    auto advertised = activeTx.coverageTrial.advertised;
    bool valid = false;
    withPeer([&](auto &p) {
        // As root we advertise the family's own plan. Retained slots belong to a follower plan.
        advertised.mask &= (advertised.role == Mode::Root ? uint16_t(UINT16_MAX) : p.retainedSlots) &
            servedSlots(p.prediction.series.nativePlan);
        valid = advertised.role == p.txMode();
    });
    return valid && advertised.serves(stamp,end);
}

// A block-ack request is answered while its sender is measured on channel 44 and the
// family's plan keeps our radio there. This is the same shared-slot rule as unicast data.
// Our own sync frame and its advertised plan play no part.
bool ItlIwx::requesterReplyWindow(const uint8_t *requester, uint64_t stamp, uint64_t &end,
                                awdl_data::WindowBlock *why, bool answersRequest)
{
    end = 0;
    if (why) *why = awdl_data::UnknownPeer;
    withPeer([&](auto &p) {
        const auto host = iwx_boot_time_ns();
        if (const auto *track = p.air.heardTrack(requester,host))
            end = unicastWindowEnd(p,*track,stamp,host,why,answersRequest);
    });
    return end != 0;
}

void ItlIwx::receiveAddressedFrame(const uint8_t *frame, unsigned size, const iwx_rx_mpdu_desc &desc)
{
    auto &arm = activeTx;
    auto &trial = arm.coverageTrial;
    const bool pad = desc.mac_flags2 & IWX_RX_MPDU_MFLG2_PAD;
    const bool split = desc.mac_flags2 & IWX_RX_MPDU_MFLG2_AMSDU;
    const auto kind = awdl_mif::unicastKind(frame,size,pad,split);
    const bool last = desc.amsdu_info & IWX_RX_MPDU_AMSDU_LAST_SUBFRAME;
    // Split subframes share one on-air MPDU and one ACK.
    unsigned cost = (!split || last) ?
        awdl_session::controlCost(frame,size,le16toh(desc.phy_info)&IWX_RX_MPDU_PHY_AMPDU) : 0;
    cost = aggregateAckCost(frame,size,desc,cost);
    ++arm.addressed.seen;
    ++trial.kinds[unsigned(kind)];
    const int32_t delta = int32_t(le32toh(desc.v3.gp2_on_air_rise)-uint32_t(arm.lastClock));
    const uint64_t air = arm.lastClock+delta;
    uint64_t end;
    const bool served = advertisedSlotCovers(air,end);
    classifyRxFrameWindow(frame,size,desc,air,served);
    nanRxBaOrphanSeen(frame,size,le16toh(desc.phy_info)&IWX_RX_MPDU_PHY_AMPDU);
    if (frame[0] == 0x84 && size >= 20 && !(frame[16]&2)) { // Raw addressed BAR, independent of firmware release notifications.
        // A single-TID BAR carries the sequence control after BAR control.
        if (auto *station = peerStationFor(frame+10))
            noteBlockAckRequest(*station,frame[17]>>4,(frame[18]>>4)|(unsigned(frame[19])<<4),false);
    }
    const bool coverageUp = trial.coverage.measured(air);
    trial.outside += !served;
    trial.down += !coverageUp;
    // Count addressed split QoS data in the same traffic census.
    if (kind == awdl_mif::Unicast::QosSnap || kind == awdl_mif::Unicast::AmsduData) {
        ++trial.frames;
        trial.bytes += size-(pad ? 2 : 0);
        trial.retries += !!(frame[1]&8);
    }
    const bool ack = cost == 44 && (frame[0]&12) != 4;
    if (cost) trial.budget.debit(iwx_boot_time_ns()/1000,cost,ack);
    // Charge all synchronous duplicate drops, including BA and cache misses, to the
    // descriptor's source station.
    struct RxAccount {
        nan_replay::Record &log;
        const uint64_t &total;
        uint64_t start;
        unsigned status;
        ~RxAccount() {
            if (total!=start) log.receive(status & IWX_RX_MPDU_RES_STATUS_SRC_STA_FOUND ?
                (status & IWX_RX_MPDU_RES_STATUS_STA_ID_MSK)>>24 : 0,total-start);
        }
    };
    const auto &drops = dataInput.reasons[unsigned(awdl_data::RxDrop::Duplicate)];
    RxAccount account{replayLog,drops,drops,le32toh(desc.status)};
    // Charge airtime first. Leave BA advancement, fragments and encrypted traffic to their owners.
    const unsigned offset = 26+(pad ? 2 : 0);
    const bool cacheable = size>offset && size-offset<=512 && frame[0]==0x88 && !(frame[1]&0xc7) &&
        !(frame[22]&15) && nanPeerState==kgp_bz::NanPeerAdded && !nanPeerSwap &&
        !memcmp(frame+10,nanPeerAddress,6) && !memcmp(frame+16,kgp_bz::AwdlBssid,6) &&
        ((le32toh(desc.reorder_data)&IWX_RX_MPDU_REORDER_BAID_MASK)>>IWX_RX_MPDU_REORDER_BAID_SHIFT)
            ==IWX_RX_REORDER_DATA_INVALID_BAID;
    nan_duplicates::Cache::Key key{};
    if (cacheable) {
        key = {arm.epoch,fNan[kgp_bz::NanRechoices],iwx_boot_time_ns(),uint32_t(air),unsigned(awdl_prediction::u16(frame+22))>>4,
               unsigned(frame[24]&15),split ? 256u+desc.amsdu_info : 0u,desc.v3.channel,
               // Read the MAC mask at the RX notification version's offset.
               unsigned(kgp_bz::rxMacContext(desc))<<8 | desc.mac_phy_idx, bool(frame[1]&8)};
        if (dataInput.recent.duplicate(key,frame+offset,size-offset)) {
            dataInput.reject(awdl_data::RxDrop::Duplicate);
            return;
        }
    }
    // Every exit either transferred or rejected this receipt.
    nanPathIngress(frame,size,pad,split,desc);
    // The phase when the MPDU arrived, before BA reordering.
    static_assert(sizeof(nan_path::Receipt)==24,"unchanged RX receipt");
    nanIngress.channel=desc.v3.channel;
    nanIngress.mask=kgp_bz::rxMacContext(desc);
    nanIngress.gp2=le32toh(desc.v3.gp2_on_air_rise);
    struct IngressEnd {
        nan_path::Receipt &receipt;
        ~IngressEnd() { receipt.take().note(nan_path::IngressDrop); }
    } endReceipt{nanIngress};
    // Account on-air cost above even for Null data. Never enqueue a partial or encrypted MSDU.
    if (awdl_data::nullData(frame[0])) return;
    if ((frame[0] & 12) == 8) {
        if (frame[1] & 0x40) { dataInput.reject(awdl_data::RxDrop::Protected, true); return; }
        if (awdl_data::fragmented(frame, size)) { dataInput.reject(awdl_data::RxDrop::Fragment, true); return; }
        if (frame[0] != 0x88) { dataInput.reject(awdl_data::RxDrop::Body, true); return; }
    }
    if (takePeerStationFrame(frame,size,pad,air,desc)) return;
    if (frame[0] == 0x88) {
        // RX split descriptors share the outer QoS header and SN.
        awdl_data::Subframe part{split,last,unsigned(desc.amsdu_info & IWX_RX_MPDU_AMSDU_SUBFRAME_IDX_MASK)};
        part.phy = rxFramePhy(desc);
        part.descriptorAmsdu = split;
        if (queueReceivedData(frame,size,pad,air,part)) {
            dataInput.admitted(nanIngress.take());
            if (cacheable) dataInput.remember(key,frame+offset,size-offset);
        }
        else nanIngress.take().note(nan_path::QueueDrop);
    }
    if (kind != awdl_mif::Unicast::Addba) return;
    auto &declines = trial.declines;
    ++declines.requests;
    awdl_session::Dialog incoming{};
    const bool parsed = awdl_session::parseDialog(frame,size,pad,incoming);
    // One pending dialog slot must not starve another peer. A pending request past its
    // 10 ms reply lifetime, or one from the same peer, gives way. A request the block-ack
    // worker has already taken up stays: replacing it while the worker configures the
    // station or allocates the receive window would roll that work back.
    const bool workerOwnsPending = declines.waiting.considered || trial.timing.busyStep == awdl_session::PeerBa;
    if (parsed && declines.waiting.received && !workerOwnsPending && (air < declines.waiting.received ||
        air-declines.waiting.received > awdl_session::replyLifetimeUs || !memcmp(declines.waiting.peer,incoming.peer,6))) {
        ++declines.superseded;
        declines.waiting = {};
    }
    // The request itself shows its sender on 44 now, before the response is decided.
    if (parsed) withPeer([&](auto &p) { p.air.observeRequest(incoming.peer,iwx_boot_time_ns()); });
    uint64_t requesterEnd = 0;
    awdl_data::WindowBlock block = awdl_data::WindowBlocks;
    const bool answerable = parsed && requesterReplyWindow(incoming.peer,air,requesterEnd,&block);
    if (!coverageUp || !answerable || arm.pause.active() || declines.waiting.received || !parsed ||
        !memcmp(incoming.peer,privateRx.vif,6) || !memcmp(incoming.peer,com.sc_ic.ic_myaddr,6) ||
        !memcmp(incoming.peer,privateRx.ap,6) || !declines.available(incoming,air)) {
        using D = awdl_session::Declines;
        declines.skip(!parsed ? D::Malformed :
               !memcmp(incoming.peer,privateRx.vif,6) || !memcmp(incoming.peer,com.sc_ic.ic_myaddr,6) ||
               !memcmp(incoming.peer,privateRx.ap,6) ? D::OwnAddress :
               arm.pause.active() ? D::Paused : !coverageUp ? D::CoverageDown :
               !answerable ? (block == awdl_data::UnknownPeer ? D::PeerUnheard : block == awdl_data::PeerOff44 ? D::PeerOff44 :
                              block == awdl_data::LocalOff44 ? D::LocalOff44 : block == awdl_data::Coverage ? D::CoverageDown :
                              block == awdl_data::ScanPaused ? D::Paused : block == awdl_data::DataNotReady ? D::FamilyOff :
                              block == awdl_data::RetiredWindows ? D::WindowsRetired :
                              block == awdl_data::PeerTimeline ? D::PeerTimeline : D::PeerWindow) :
               declines.waiting.received ? D::SlotTaken : D::RepeatedToken);
        return;
    }
    incoming.received = air;
    declines.waiting = incoming;
    if (!arm.owner.fence.pending && activeTx.timerResult(txTimer->setTimeoutUS(1)) != kIOReturnSuccess)
        endActiveArm(Trip::UnknownOwner);
}

bool ItlIwx::answerBlockAckRequest(uint64_t now)
{
    return sendBlockAckReply(now,nullptr,0);
}

// Send the recipient DELBA using the same bounded TX owner as the ADDBA response.
bool ItlIwx::sendDelba(BaStation &station,unsigned tid,uint64_t now)
{
    return sendBlockAckReply(now,&station,tid);
}

// Share the response budget, launch guard, DMA publication and matched v7 fence.
bool ItlIwx::sendBlockAckReply(uint64_t now,BaStation *delba,unsigned tid)
{
    // Replies and unicast can run in Other.
    if (!nanPlan.canBuild()) return false;
    auto &arm = activeTx;
    auto &trial = arm.coverageTrial;
    auto &declines = trial.declines;
    auto request = declines.waiting;
    if (!delba) {
        if (!request.received) return false;
        declines.waiting = {};
    }
    uint64_t end = 0;
    // The reply window is the peer's own measured 44 window, for a response and a removal.
    awdl_data::WindowBlock replyBlock = awdl_data::WindowBlocks;
    const bool served = requesterReplyWindow(delba ? delba->peer : request.peer,now,end,&replyBlock,!delba);
    if (!served && replyBlock == awdl_data::PeerSilent)
        ++trial.channelSwitch.counters.toPeer[delba ? awdl_switch::Counters::RemovalSilent : awdl_switch::Counters::ReplySilent];
    if (delba) {
        if (!arm.live || arm.syncDisabled || arm.pause.active() || privateRx.closing || !served ||
            !rxHealthy() || !awdl_switch::served(awdlStationPrimary())) return false;
        uint64_t peerEnd = 0;
        withPeer([&](auto &input) { peerEnd = delbaReplyWindowEnd(input,*delba,now,iwx_boot_time_ns()); });
        if (!peerEnd) return false;
        end = MIN(end,peerEnd);
        memcpy(request.peer,delba->peer,sizeof(request.peer));
        request.received = now; // The 10 ms TX reservation starts at the admitted removal opportunity.
    }
    auto *key = delba ? nullptr : declines.available(request,now);
    const auto cost = ofdm6(delba ? 30 : 33,0);
    const auto &coverage = trial.coverage;
    end = MIN(end,coverage.txExpiry());
    const uint32_t guard = awdl_shadow::guard;
    const unsigned launch = 1024;
    const auto peerToken = delba ? 0 : dialogPeerToken(request.peer);
    auto *health = peerToken ? &peerBlockAckHealth(peerToken) : nullptr;
    const unsigned requestTid = request.tid();
    const bool fallback = health && health->blocks(requestTid);
    const bool capped = health && requestTid < 8 && health->declineRun[requestTid] == health->maxDeclines;
    // Keep a fourth transient refusal eligible for a real grant until the original request expires.
    // Returns true when the request waits again. It is then still open, not skipped.
    auto retryCapped = [&] {
        if (!capped || request.structural) return false;
        if (now < request.received || now-request.received > 10000-launch-cost.us) {
            ++baStats.failures[awdl_ba::Lifetime];
            return false;
        }
        request.considered = false;
        declines.waiting = request;
        return true;
    };
    // A skip is a request that will get no response. A request that waits again is not one,
    // and neither is a removal frame, which answers no request.
    auto skipUnless = [&](bool requeued, awdl_session::Declines::Refusal why) {
        if (!requeued && !delba) declines.skip(why);
    };
    if ((!delba && !key) || !coverage.live(now) || !awdl_session::timely(request.received,now,served) ||
        now+launch+cost.us > request.received+10000 ||
        end <= now+guard+launch+2*cost.us+flushMarginUs || arm.attempts >= arm.capacity) {
        using D = awdl_session::Declines;
        skipUnless(retryCapped(),!delba && !key ? D::ReplyRepeatedToken : !coverage.live(now) ? D::ReplyCoverage :
               !served ? D::ReplyWindow :
               !awdl_session::timely(request.received,now,true) || now+launch+cost.us > request.received+10000 ?
               D::ReplyLifetime : arm.attempts >= arm.capacity ? D::ReplyCapacity : D::ReplyWindowShort);
        return false;
    }
    end = MIN(end-guard,request.received+10000);
    if (end-now < launch+2*cost.us+flushMarginUs) {
        skipUnless(retryCapped(),awdl_session::Declines::ReplyWindowShort);
        return false;
    }
    DispatchWindow window{now,end,launch,now+launch,end-flushMarginUs-cost.us};
    Token token{};
    trial.budget.expire(iwx_boot_time_ns()/1000);
    // The answer is not held for the airtime of the acknowledgements.
    // Data without a session is acknowledged frame by frame, and the answer ends that.
    if (!trial.budget.allowsReply(iwx_boot_time_ns()/1000,cost.us)) {
        if (trial.budget.replyHeld) {
            skipUnless(retryCapped(),awdl_session::Declines::ReplyBudget);
            return false;
        }
        ++nanReplyBesideAcks[0];
    }
    if (!arm.owner.enoughLead(TxOwner::Decline,window.trimmedEnd,now)) {
        if (!delba) declines.waiting = request;
        return false;
    }
    auto *station = peerStationFor(request.peer);
    const bool accepted = !delba && dialogMatchesRxBaSession(request);
    auto *session = station && request.tid() < 8 ? &station->sessions[request.tid()] : nullptr;
    if (!delba && !accepted && session && session->request == request.received && session->allocationOwned) {
        session->retiring = true;
        if (session->published && station->arm == arm.epoch) noteRxBaFailure(station->token,request.tid(),awdl_ba::Teardown);
        ++baStats.failures[awdl_ba::Generation]; // Stale negotiation witness.
    }
    if (!accepted && capped && !request.structural) {
        retryCapped();
        return false;
    }
    if (!arm.owner.reserve(window,now,cost,token,false,true)) {
        skipUnless(retryCapped(),awdl_session::Declines::ReplyReserve);
        return false;
    }
    auto negotiated = request;
    if (accepted) {
        // Immediate BA. A-MSDU is as the request states it when KGP_BE200_NAN_RXBA_AMSDU is set, otherwise off.
        const unsigned parameters = (session->window<<6) | (request.tid()<<2) | 2 | (KGP_BE200_NAN_RXBA_AMSDU ? request.parameter()&1 : 0);
        if (parameters & 1) ++baStats.amsduAnswers;
        negotiated.params[0] = uint8_t(parameters);
        negotiated.params[1] = uint8_t(parameters>>8);
        negotiated.timeout = unsigned(session->timeoutNs/1024000); // 802.11 TU to wire units.
    }
    awdl_session::baResponse(negotiated,privateRx.vif,arm.totalAttempts()%4096,accepted,arm.frame,KGP_BE200_NAN_RXBA_AMSDU);
    if (delba) {
        arm.frame.size = 30;
        arm.frame.bytes[25] = 2; // Block Ack action DELBA, recipient (initiator bit clear).
        arm.frame.bytes[26] = 0;
        arm.frame.bytes[27] = uint8_t(tid<<4);
        arm.frame.bytes[28] = 39; // IEEE 802.11 reason: requested end of BA agreement.
        arm.frame.bytes[29] = 0;
    }
    trial.reply = true;
    const bool sent = arm.owner.submit(token,now,[&](uint64_t stamp) {
        return publishTxFrame(token,window.publicationDeadline(stamp),stamp,{},0);
    });
    bool waitsAgain = false;
    if (!sent && !delba && arm.owner.shortPublication) { declines.waiting = request; waitsAgain = true; }
    else if (!sent) waitsAgain = retryCapped();
    if (!sent) { trial.reply = false; skipUnless(waitsAgain,awdl_session::Declines::ReplyDoorbell); tripArm(arm.owner.reason()); return false; }
    if (!delba) {
        ++baStats.response[accepted ? 0 : 1];
        if (!health && !request.structural) ++baStats.failures[awdl_ba::Lifetime];
    }
    if (accepted) {
        if (session->published) ++baStats.reused;
        auto &health = peerBlockAckHealth(station->token);
        if (health.ownRemoval) { ++baStats.freshAfterOwnRemoval; health.ownRemoval = false; }
        health.acceptedNs[request.tid()] = iwx_boot_time_ns();
        session->published = true;
        // The peer asked anew and has its answer. A deleting frame still
        // owed for the TID would end this new session, so it is owed no longer.
        if (kgp_bz::peerSame(request.peer,nanPeerAddress,6)) nanRxBaOrphan.held(request.tid());
    } else if (fallback && !delba && !request.structural) ++baStats.fallbackDeclines;
    if (!delba && health && requestTid < 8) {
        auto &run = health->declineRun[requestTid];
        if (accepted || request.structural) run = 0;
        else {
            if (run) --baStats.declineRuns[run-1]; // Move this open run to its new length.
            ++baStats.declineRuns[run++];
        }
    }
    if (key) {
        memcpy(key->peer,request.peer,6);
        key->token = request.token;
    // Last possible air time is the fenced end. Keep the key through the
    // following second even if the device used all its launch slack.
        key->sent = window.trimmedEnd;
        key->accepted = accepted;
        ++declines.responses;
    }
    arm.roleRows[arm.attempts] = {3,0,0,0}; // Addressed response in the shared fence ledger.
    arm.rows[arm.attempts] = {0,now,end+guard,guard,now,now,arm.totalAttempts()%4096};
    ++arm.attempts;
    const auto debitUs = iwx_boot_time_ns()/1000;
    trial.budget.expire(debitUs);
    arm.reactiveDebitSlot = (trial.budget.head+trial.budget.count)%nitems(trial.budget.ring);
    arm.reactiveDebitUs = debitUs;
    trial.budget.debit(debitUs,cost.us);
    if (arm.live && activeTx.timerResult(txTimer->setTimeoutUS(unsigned(window.flushBy-now > flushFallbackUs ?
        window.flushBy-now-flushFallbackUs : 1))) != kIOReturnSuccess) endActiveArm(Trip::Flush);
    return true;
}

// All stack output is copied under the peer lock. Only this workloop
// can reserve a descriptor, publish the doorbell or consume a completion.
// The normal v7 and window flush have already retired the last
// frame. Fence the empty queue explicitly before rebasing its logical indices.
bool ItlIwx::rotateTxQueueIndices()
{
    auto &arm = activeTx;
    auto &owner = arm.owner;
    const auto token = owner.fence.owner;
    // The last frame may be on either queue. The barrier is the empty queue of
    // station 3; the peer queue, when open, must be empty at its producer as well.
    // An already fenced X queue may have retired before the next backlog starts a rotation.
    // The barrier only touches the sync queue. All live cursors are checked below.
    bool known = arm.queueOf(token.queue) != nullptr;
    known |= owner.fence.routeStation==nan_service::station && owner.rotationReady(token);
    if (arm.qid < 0 || unsigned(arm.qid) >= nitems(com.txq) || !known) {
        endActiveArm(Trip::UnknownOwner);
        return false;
    }
    auto &ring = com.txq[arm.qid];
    auto emptyAt = [&](const ActiveTx::Queue &queue) {
        const auto &queueRing = com.txq[queue.qid];
        return unsigned(queueRing.cur) == (queue.baseIndex+queue.given)%getTxQueueSize() && queueRing.ring_count && !queueRing.queued &&
            unsigned(queueRing.tail) == (unsigned(queueRing.cur) & (queueRing.ring_count-1));
    };
    // Check and rebase all three producer coordinates.
    if (arm.xTx.qid >= 0 && !emptyAt(arm.xTx)) { endActiveArm(Trip::UnknownOwner); return false; }
    if (!owner.rotationReady(token) || token.index+1 != arm.attempts || !emptyAt(arm) ||
        (arm.peerTx.qid >= 0 && !emptyAt(arm.peerTx))) {
        endActiveArm(Trip::UnknownOwner);
        return false;
    }
    // A queue set aside is empty by the rule that set it aside.
    for (const auto &aside : arm.peerAside)
        if (aside.qid >= 0 && !emptyAt(aside)) { endActiveArm(Trip::UnknownOwner); return false; }
    owner.barrier = TxOwner::Barrier::Waiting;
    const int rotationGeneration = com.sc_generation;
    withPeer([&](auto &p) { p.holdAir(awdl_air::Election::TxHold,true,iwx_boot_time_ns()); });
    const int err = sendArmFlush(owner,token);
    getMainCommandGate()->commandWakeup(&owner.fence);
    if (err || owner.barrier != TxOwner::Barrier::Acknowledged) {
        // A stop of the device during the command retired this rotation; it stays retired.
        if (rotationGeneration != com.sc_generation && !owner.rotationUnproved()) return false;
        owner.barrier = TxOwner::Barrier::Waiting;
        endActiveArm(owner.failFlush(FlushCause::FlushCmd));
        return false;
    }
    if (!arm.live) return false; // Disarm may run while the command sleeps.
    bool rotated = false;
    withPeer([&](auto &p) {
        const auto hostNs = iwx_boot_time_ns();
        expireQueuedData(p,arm.lastClock,hostNs,false);
        p.holdAir(awdl_air::Election::TxHold,false,hostNs);
        rotated = owner.rotate(token,hostNs);
    });
    if (!rotated) { endActiveArm(Trip::UnknownOwner); return false; }
    ++arm.epoch;
    // Only the TX ring rotated. The RX BAID still belongs to the same live arm.
    for (auto &station : baStations)
        if (station.stationOwned && station.arm == token.epoch) station.arm = arm.epoch;
    // Save the retired interval beside the new base after the proved rotation,
    // for each queue.
    if (arm.xTx.qid >= 0) {
        arm.xTx.previousLength = arm.xTx.given;
        arm.xTx.baseIndex = com.txq[arm.xTx.qid].cur;
        arm.xTx.given = 0;
    }
    arm.previousLength = arm.given;
    arm.baseIndex = ring.cur;
    arm.given = 0;
    if (arm.peerTx.qid >= 0) {
        arm.peerTx.previousLength = arm.peerTx.given;
        arm.peerTx.baseIndex = com.txq[arm.peerTx.qid].cur;
        arm.peerTx.given = 0;
    }
    for (auto &aside : arm.peerAside) {
        if (aside.qid < 0) continue;
        aside.previousLength = aside.given;
        aside.baseIndex = com.txq[aside.qid].cur;
        aside.given = 0;
    }
    arm.coverageTrial.channelSwitch.counters.releasedFrame = 0;
    arm.attempts = 0;
    arm.retireRootWindows();
    memset(arm.miBytes,0,sizeof(arm.miBytes));
    arm.startOut = false;
    return !arm.pause.active();
}

// Reserve the full retry and fence horizon before the next sync opportunity.
static constexpr unsigned dataFenceUs = 12000, dataSyncGuardUs = 1000;
// Both admission and expiry use the same worst-case retry/flush reservation.
static uint64_t fenceEndInWindow(uint64_t now, uint64_t end, unsigned cost) {
    if (end <= now+1000+1024+2*cost+flushMarginUs) return 0;
    return MIN(end-1000,now+dataFenceUs);
}

// Project a validated root anchor onto the host clock only for expiry accounting.
static void alignWindowHistory(awdl_data::WindowHistory &history, const awdl_air::Track &master,
                           uint16_t mask, uint32_t stamp, uint64_t host)
{
    const unsigned slot = master.slotAt(stamp,host);
    if (slot >= 16) { history.finishSlot(host); history.nextSlotNs = 0; return; }
    const unsigned age = stamp-master.gp2;
    const unsigned into = (age+awdl_air::slotUs-master.a.until)%awdl_air::slotUs;
    history.align(slot,mask,host+uint64_t(awdl_air::slotUs-into)*1000,
            master.seen+awdl_air::graceNs,host);
}

// Correlate a closed data gate with actual root edges and covered 43s.
static unsigned gateCloseContext(const awdl_peer::Input &peer,uint64_t now) {
    const auto recent = [now](uint64_t edge) {
        return edge && now >= edge && now-edge < awdl_air::graceNs;
    };
    return unsigned(recent(peer.lastRootChange())) | (unsigned(recent(peer.report.dataEdges.presenceNs))<<1);
}

// A closed gate can postpone a queued copy. The doorbell always checks the new lease.
static void countGateClosedDrop(awdl_data::TxStats &stats,const awdl_peer::Input &peer,uint64_t now,bool sending) {
    using Stats = awdl_data::TxStats;
    // A disabled family closes the gate for every frame, so it is named first.
    const auto reason = !peer.nativeEnabled ? Stats::NativeDisabled :
        peer.recoveringPresence() ? Stats::PresenceRecovery :
        peer.txMode() != awdl_tx::Mode::Follower ? Stats::FollowerMode :
        !peer.nativeDataGate ? Stats::NativeGate : Stats::MasterLoss;
    ++stats.gateContext[reason][gateCloseContext(peer,now)];
    stats.drop(awdl_data::GateClosed,sending);
}

// Carry a pre-existing packet across the first root edge or covered close in its lifetime.
// Recheck this under the producer lock after a failed final publication as well.
void ItlIwx::carryEntryAcrossRootEdge(const awdl_peer::Input &peer,const DataSlot &slot,awdl_data::TxQueue<unsigned>::Entry &entry) {
    const auto firstEdge = peer.report.dataEdges.firstSince(slot.edgeCursor,entry.at);
    if (!entry.rootSince && firstEdge && firstEdge >= entry.at && firstEdge <= dataQueue.deadline(entry))
        entry.rootSince = firstEdge;
    if (entry.rootSince) entry.revision = peer.air.revision;
    // A unicast lease follows its destination, not the election revision.
    if (!(slot.raw[0]&1)) entry.revision = peer.air.revision;
}

// An acknowledgement that found no window in its lifetime is the last word of its flow when
// no newer one is queued: the peer waits for it and nothing will replace it. Such a frame
// gets one bounded wait for the next window, counted from its enqueue. It is sent as the
// stack wrote it. An older one, or one that already had its wait, expires as before, and
// only a bounded number wait at a time. The entry is outside the queue while this runs.
bool ItlIwx::keepNewestAckForWindow(awdl_data::TxQueue<unsigned>::Entry &entry, uint64_t now)
{
    if (!entry.ack || entry.keptUntil || now >= entry.at+dataQueue.keptAckAgeNs) return false;
    const auto &own = dataSlots[entry.packet];
    unsigned waiting = 0;
    for (unsigned i=0; i<dataQueue.depth; ++i) {
        const auto &other = dataQueue.at(i);
        if (other.keptUntil) ++waiting;
        const auto &slot = dataSlots[other.packet];
        if (other.ack && other.at >= entry.at && !memcmp(slot.raw,own.raw,6) && own.flow.matches(slot.flow))
            return false;
    }
    if (waiting >= dataQueue.keptAckLimit) {
        ++dataStats.keptAck[awdl_data::TxStats::AckKeptLimit];
        return false;
    }
    entry.keptUntil = entry.at+dataQueue.keptAckAgeNs;
    ++dataStats.keptAck[awdl_data::TxStats::AckKept];
    return true;
}

// Mark only the encoded head of a transmission, before bundling. Failed publications and
// parked retries keep their original copy.
void ItlIwx::markCongestionOnHead(const DataEntry &entry, uint64_t hostNs, awdl_tx::Mpdu &out)
{
    auto &slot = dataSlots[entry.packet];
    slot.ce = false;
    if (!slot.bulkRun || slot.bulkRun != nanBulk.log.run || slot.viaSync ||
        !dataDelay[slot.queuePeer%32].due(slot.queuePeer,slot.serviceAt,hostNs)) return;
    using namespace awdl_data;
    if (entry.bytes < KGP_BE200_NAN_ECN_BYTES) { ++dataSparse.counts[SparseSlots::CongestionShort]; return; }
    const auto result = markCongestion(out.bytes,Encapsulated,{26,unsigned(out.size-26)});
    if (result == MarkNotCapable) ++dataSparse.counts[SparseSlots::CongestionUnmarkable];
    slot.ce = result == Marked;
}

void ItlIwx::recordDataPublished(const awdl_peer::Input &p, const DataEntry &entry, uint64_t hostNs)
{
    auto &slot = dataSlots[entry.packet];
    if (slot.bulkRun && slot.bulkRun == nanBulk.log.run && hostNs > nanPath.log.tx) {
        // Exclude time at the device and before arrival. Censor the first handoff and changed grids.
        const auto last = pauses.log.tx.last;
        const auto from = MAX(MAX(last,entry.at),txIdleEndNs);
        if (last && txIdleEndNs && hostNs>from && hostNs-from>=20000000 && hostNs-txIdleEndNs<2000000000ull) {
            const auto *sender = p.air.transmitter(slot.raw);
            const auto stamp = nanBulk.txGp2;
            const unsigned i = sender && sender->a.channelsKnown && sender->planSince<=from && sender->clockStart<=from ?
                sender->timelineSlot(stamp,hostNs) : 16;
            pauses.log.demand.project(hostNs-from,i,i<16 ? sender->intoSlot(stamp) : 0,[&](unsigned j) {
                return sender->channels[j] ? nan_bulk::classify(sender->channels[j],unsigned(nanBulk.log.primary)) :
                    nan_bulk::Unknown;
            });
        }
        pauses.published(slot.bulkRun,hostNs);
        nanPath.log.tx = hostNs;
        nanRx.select(slot.bulkRun);
        nanRx.tail = {};
        if (slot.viaSync) nanBulk.advance(hostNs);
    }
    if (slot.viaSync || !slot.queuePeer) return;
    const auto &peer = p.dataPeers.peers[slot.queuePeer%32];
    if (peer.token != slot.queuePeer) return;
    // Snapshot the same service clock at hand-over.
    withIntake([&] {
        auto &delay = dataDelay[slot.queuePeer%32];
        delay.sent(slot.queuePeer,slot.serviceAt,hostNs,slot.ce,peer.queued <= 1 && !slot.credit->pending);
        intake.publish(entry.key,slot.queuePeer,delay);
    });
    if (slot.ce) {
        // Preserve the same CE bit across an unknown completion and retry.
        awdl_data::markCongestion(slot.raw,slot.form,slot.body);
        ++dataSparse.counts[awdl_data::SparseSlots::CongestionMarked];
    }
    if (!slot.bulkRun) return;
    const auto k = nan_bulk::slot(p.air.transmitter(slot.raw),unsigned(nanBulk.log.primary),hostNs,nanBulk.txGp2,true);
    nanBulk.sent(slot.bulkRun,k,entry.bytes,entry.at,hostNs,slot.ce);
    // Use the same handoff and original GP2 as the bulk meter.
    // Stop all measurement at the last handoff.
    if (slot.bulkRun==nanBulk.log.run) returns.fixed.commit(nanX,slot.bulkRun,hostNs/1000,txIdleBy[IdleGuard]+txIdleOpen[IdleGuard]);
    if (slot.bulkRun==nanBulk.log.run) returns.sent(slot.bulkRun,nanBulk.log.primary,k,nanBulk.txGp2,hostNs/1000);
}

void ItlIwx::countDroppedDataPacket(const awdl_peer::Input &p, const DataSlot &slot, uint64_t hostNs, bool expired)
{
    // Includes expiry while reserved.
    if (expired && (slot.raw[0]&1)) ++dataInput.groupRx.output.dropped;
    if (slot.bulkRun) nanBulk.drop(slot.bulkRun,nan_bulk::slot(p.air.transmitter(slot.raw),unsigned(nanBulk.log.primary),hostNs,0,false),hostNs,expired);
}

void ItlIwx::expireQueuedData(awdl_peer::Input &p, uint64_t now, uint64_t host, bool retire, uint64_t nextSync)
{
    using namespace awdl_data;
    // Sample during life, including owner stalls between send calls.
    if (!dataQueue.depth) return;
    ExpiryWalk walk;
    walk.usage = dataBudget.usage(host/1000);
    // The samples below judge by the limit the sender uses.
    walk.secondUs = nanRouteNamedUs(0) ? KGP_BE200_ROUTE_SECOND_MS*1000u : DataBudget::secondLimitUs;
    const auto &master = p.air.master;
    walk.masterSlots = __builtin_popcount(master.a.channelMask);
    const unsigned slotIndex = master.slotAt(uint32_t(now),host);
    walk.localMask = servedSlots(p.prediction.series.nativePlan);
    walk.candidate = slotIndex < 16 && (walk.localMask & (1u << slotIndex));
    walk.ownerBusy = armTxPending() || activeTx.owner.drainSinceNs ||
        now < activeTx.owner.settleUntilUs;
    walk.stationWaiting = stationFrameWaiting(host);
    walk.syncGuarded = sendingSyncFrames(now) && nextSync < dataFenceUs+dataSyncGuardUs;
    for (unsigned remaining=dataQueue.depth; remaining; --remaining) {
        auto entry = dataQueue.pop();
        auto &slot = dataSlots[entry.packet];
        carryEntryAcrossRootEdge(p,slot,entry);
        const bool expired = dataQueue.expired(entry,host);
        auto &history = slot.history;
        history.advance(expired ? dataQueue.deadline(entry) : host,uint64_t(awdl_air::slotUs)*1000);
        if (!expired && !retire) {
            if (!entry.group && !(slot.raw[0]&1) && entry.revision==p.air.revision) askWideSlotsForWaitingUnicast(p,slot,entry,now,host);
            if (host >= entry.at && entry.revision == p.air.revision)
                alignWindowHistory(history,master,walk.localMask,uint32_t(now),host);
            if (walk.candidate && host >= entry.at && entry.revision == p.air.revision) noteWhyPacketWaits(p,slot,now,host,walk);
            dataQueue.push(entry);
            continue;
        }
        const auto &arm = activeTx;
        const Expiry cause = expired ? expiryCause(p,slot,entry,now,host,walk) : NoWindow;
        // Neither a missing window nor a late service is a reason to lose the last
        // acknowledgement of a flow. A scan pause, a drain or the budget still end it.
        if (expired && !retire && (cause == NoWindow || cause == ServicePending) && keepNewestAckForWindow(entry,host)) {
            dataQueue.push(entry);
            continue;
        }
        slot.busy = false;
        countDroppedDataPacket(p,slot,host,expired);
        slot.dequeued(p,host);
        releaseIntakeCharge(entry);
        closeBudgetWait(p,slot,host);
        if (!expired) {
            dataStats.keptAckEnded(entry.keptUntil,TxStats::AckKeptOther);
            dataStats.drop(Retired,slot.peerSending);
            continue;
        }
        dataStats.keptAckEnded(entry.keptUntil,TxStats::AckKeptExpired);
        if (cause == NoWindow) {
            history.finishSlot(dataQueue.deadline(entry));
            dataStats.noWindow(history,walk.masterSlots);
        }
        if (cause == ServicePending)
            dataStats.waits[ServiceTime].add(host-(history.lastServiceNs ? history.lastServiceNs : entry.at));
        ++dataStats.expired[cause];
        if (now < arm.owner.settleUntilUs) ++dataStats.expiredInSettle;
        dataStats.expire(entry.ack,entry.rootSince,slot.peerSending);
    }
}

/* A unicast packet that has waited a listening window's length while the plan stands
 * idle: the plan may be asked to widen, at most once per retry time. Uses the locked
 * expiry walk, even when the worker cannot submit. No installed route is required. */
void ItlIwx::askWideSlotsForWaitingUnicast(awdl_peer::Input &p, const DataSlot &slot, const DataEntry &entry, uint64_t now, uint64_t host)
{
    const bool due = nanPlan.since && nanPlan.log.kind==nan_plan::Shape::Idle &&
        host/1000>=nanPlan.waitingTx.retryUs && host>=entry.at &&
        host-entry.at>=uint64_t(nan_plan::eaw)*1000 &&
        !returns.active(host/1000) && !nan_plan::Demand::recent(host/1000,nanBulk.log.last);
    if (!due) return;
    const auto *peer=p.air.heardTrack(slot.raw,host);
    if (peer && nanPlan.waitingTx.pulse(*peer,activeTx.coverageTrial.advertised,
        nanPlan.slots(),now,host,entry.at,slot.resolveId!=0))
        nanPlanSearch(host/1000);
}

/* Notes in the packet's window history why it could not leave in this slot of ours:
 * no window, no room before the fence, the sync guard, the station, the owner or the
 * budget. The samples judge by the limit the sender uses. */
void ItlIwx::noteWhyPacketWaits(awdl_peer::Input &p, DataSlot &slot, uint64_t now, uint64_t host, ExpiryWalk &walk)
{
    using namespace awdl_data;
    auto &history = slot.history;
    const auto track = trackForDestination(p,slot.raw);
    // Consecutive copies for one recipient share this locked clock sample.
    // Publication takes a fresh clock and rechecks every gate at the doorbell.
    if (track != walk.sampledTrack) {
        walk.sampledTrack = track;
        walk.sampledEnd = dataWindowEnd(p,track,now,host,&walk.sampledReason);
    }
    // A packet released untried waits for its peer to be heard; until then it has no
    // window, whatever the peer queue may send.
    const bool waitsHeard = AWDL_PART_PEER_QUEUE_UNHEARD && !AWDL_PART_NAN_ROUTE && slot.viaSync && track < multicastTrack &&
        !awdl_switch::peerThere(activeTx.coverageTrial.channelSwitch.linked,p.air.peers[track].heardNs(),host);
    const auto end = waitsHeard ? 0 : walk.sampledEnd;
    const auto size = 26+slot.body.size+(slot.form == Encapsulated ? 0 : 14);
    // At the lowest rate where the device chooses.
    const unsigned cost = track < multicastTrack ?
        peerQueue.deviceBound(peerQueue.carries(slot.raw),size,p.air.peers[track].rate.bound(size)) : ofdm24(size);
    uint64_t fence = 0;
    if (!end) history.reject(waitsHeard ? PeerSilent : walk.sampledReason);
    else {
        fence = fenceEndInWindow(now,end,2*cost);
        if (!fence) history.reject(FenceEnd);
        else if (fence-now < TxOwner::minLeadUs) history.reject(Lead);
    }
    if (walk.syncGuarded) history.reject(SyncGuard);
    if (walk.stationWaiting) history.reject(StationWaiting);
    if (now < activeTx.owner.settleUntilUs) history.reject(OwnerSettle);
    if (activeTx.attempts >= activeTx.capacity) history.reject(Capacity);
    if (walk.ownerBusy) history.reject(WindowOwner);
    if (fence && walk.usage.refusal(openFenceUs(now,fence,2*cost,TxOwner::heldLimitUs),walk.secondUs) != BudgetOk)
        history.reject(WindowBudget);
}

/* Why an expired packet never left. A timer can first see the expired packet in a newly
 * usable window: that case (ServicePending) is kept apart from a pending owner and from an
 * exhausted budget. */
awdl_data::Expiry ItlIwx::expiryCause(awdl_peer::Input &p, const DataSlot &slot, const DataEntry &entry, uint64_t now, uint64_t host, const ExpiryWalk &walk)
{
    using namespace awdl_data;
    const auto &arm = activeTx;
    if (arm.owner.drainSinceNs && dataQueue.deadline(entry) >= arm.owner.drainSinceNs) return Drain;
    if (arm.pause.active() || stationFrameWaiting(host)) return StationProtection;
    if (armTxPending()) return OwnerBusy;
    if (entry.revision != p.air.revision) return NoWindow;
    const auto track = trackForDestination(p,slot.raw);
    const auto end = dataWindowEnd(p,track,now,host);
    const auto bytes = 26+slot.body.size+(slot.form == Encapsulated ? 0 : 14);
    const unsigned cost = track < multicastTrack ?
        peerQueue.deviceBound(peerQueue.carries(slot.raw),bytes,p.air.peers[track].rate.bound(bytes)) : ofdm24(bytes);
    const auto fence = fenceEndInWindow(now,end,2*cost);
    if (!fence || fence-now < TxOwner::minLeadUs) return NoWindow;
    return walk.usage.refusal(openFenceUs(now,fence,2*cost,TxOwner::heldLimitUs),walk.secondUs) == BudgetOk ? ServicePending : BudgetBlocked;
}

// Charge an in-flight reservation too, since a failed publication may requeue it.
bool ItlIwx::makeRoomInDataQueue(awdl_peer::Input &peer,unsigned bytes,unsigned &index,uint64_t now,
                         const uint8_t *dest,const awdl_data::AckFlow &flow,unsigned &destCount) {
    const unsigned none = dataQueue.capacity;
    unsigned oldestFlow = none, oldestDest = none, flowCount = 0, reclaimable = 0;
    destCount = 0;
    if (dataQueue.reservedBytes && !memcmp(dataSlots[dataReservedSlot].raw,dest,6)) {
        ++destCount;
    }
    // Avoid a cold walk over thousands of packet buffers on each UDP arrival.
    if (!flow.protocol && index != none && dataQueue.fits(bytes) &&
        (!dataQueue.depth || dataQueue.common == dataQueue.keyOf(dest)) &&
        destCount+dataQueue.same < dataQueue.destinationLimit) {
        destCount += dataQueue.same;
        return true;
    }
    auto older = [&](unsigned i,unsigned prior) {
        return prior == none || dataQueue.at(i).at < dataQueue.at(prior).at;
    };
    for (unsigned i=0; i<dataQueue.depth; ++i) {
        const auto &entry = dataQueue.at(i);
        const auto &slot = dataSlots[entry.packet];
        if (slot.flow.protocol) reclaimable += entry.bytes;
        if (memcmp(slot.raw,dest,6)) continue;
        ++destCount;
        if (slot.flow.protocol && older(i,oldestDest)) oldestDest = i;
        if (flow.matches(slot.flow)) {
            ++flowCount;
            if (older(i,oldestFlow)) oldestFlow = i;
        }
    }
    if (dataQueue.bytes+dataQueue.reservedBytes+bytes > dataQueue.byteLimit+reclaimable) return false;
    auto evict = [&](unsigned position) {
        const auto removed = dataQueue.remove(position);
        auto &victim = dataSlots[removed.packet];
        destCount -= !memcmp(victim.raw,dest,6);
        if (dataQueue.expired(removed,now)) {
            dataStats.keptAckEnded(removed.keptUntil,awdl_data::TxStats::AckKeptExpired);
            dataStats.expire(true,false,victim.peerSending);
        } else {
            dataStats.keptAckEnded(removed.keptUntil,awdl_data::TxStats::AckKeptSuperseded);
            dataStats.drop(awdl_data::SupersededAck,victim.peerSending);
        }
        victim.busy = false;
        victim.dequeued(peer,now);
        releaseIntakeCharge(removed);
        if (index == none) index = removed.packet;
    };
    if (flowCount >= 2) evict(oldestFlow);
    else if (destCount >= dataQueue.destinationLimit) {
        if (oldestDest == none) return false;
        evict(oldestDest);
    }
    while (index == none || !dataQueue.fits(bytes)) {
        unsigned oldest = none;
        for (unsigned i=0; i<dataQueue.depth; ++i)
            if (dataSlots[dataQueue.at(i).packet].flow.protocol && older(i,oldest)) oldest = i;
        if (oldest == none) return false;
        evict(oldest);
    }
    return true;
}

// Stack observations must not serialize on TX either.
void ItlIwx::countStackOutputCall(awdl_peer::Output path, uint64_t now)
{
    withIntake([&] {
        if (!intake.open) return;
        awdl_peer::count(intakeOutput.calls[path]);
        intakeOutput.last = now;
        if (!intakeRate.record(now/1000,awdl_peer::Input::stackCallLimit)) {
            intakeOutput.runaway = true;
            intake.reason = nan_pause::Runaway;
            intake.open = false;
        }
    });
}

bool ItlIwx::offerDataPacket(mbuf_t packet)
{
    const auto start = iwx_boot_time_ns();
    bool accepted;
    withIntake([&] {
        const auto size = mbuf_pkthdr_len(packet);
        accepted = intake.offer(size,iwx_boot_time_ns(),[&](uint8_t *raw) {
            return !mbuf_copydata(packet,0,size,raw);
        });
        if (accepted) wakeWorkerForIntake();
        // Keep the host's own AirDrop answer to the group (NanAnnounce.hpp).
        // Looked at whether or not the intake took it: a goodbye counts while it is shut too.
        uint8_t header[14]{};
        auto &own = nanOwnAnnounce;
        if (size >= sizeof(header) && size <= sizeof(own.incoming) && !mbuf_copydata(packet,0,sizeof(header),header) &&
            (header[0]&1) && !mbuf_copydata(packet,0,size,own.incoming))
            own.fromStack(unsigned(size),iwx_boot_time_ns()/1000);
        intake.log.elapsed(iwx_boot_time_ns()-start);
    });
    return accepted;
}

/* The same way for a packet the native low-latency interface hands as octets:
 * a whole Ethernet frame, as the stack gives it to the AWDL interface. Called on the
 * thread of the program that sends; the intake's lock is all it takes. */
bool ItlIwx::offerDataOctets(const uint8_t *frame, size_t size)
{
    if (!frame) return false;
    const auto start = iwx_boot_time_ns();
    bool accepted;
    withIntake([&] {
        accepted = intake.offer(size,start,[&](uint8_t *raw) {
            memcpy(raw,frame,size);
            return true;
        });
        if (accepted) wakeWorkerForIntake();
        intake.log.elapsed(iwx_boot_time_ns()-start);
    });
    return accepted;
}

// Under the intake's lock, after a packet was taken: the first one in an empty intake wakes the worker.
void ItlIwx::wakeWorkerForIntake()
{
    if (intake.log.depth != 1 || !dataWakeEvent) return;
    ++dataWakes[0];
    if (dataWakePending) ++dataWakes[1];
    else { dataWakePending = true; dataWakeEvent->interruptOccurred(nullptr,nullptr,0); }
}

/* Peers ask the group for AirDrop receivers, and on firmware c109 we hear no group frame, so
 * the host never answers. Its last answer to the group goes out again, unchanged, every ten
 * seconds while the intake is open. It takes the way of every packet of the stack. */
void ItlIwx::nanOwnAnnounceRepeat()
{
    const uint64_t now = iwx_boot_time_ns();
    withIntake([&] {
        auto &own = nanOwnAnnounce;
        if (!intake.open || !own.due(now/1000)) return;
        const bool taken = intake.offer(own.size,now,[&](uint8_t *out) {
            memcpy(out,own.raw,own.size);
            return true;
        },0,true);
        own.sent(now/1000,taken);
        if (taken) wakeWorkerForIntake();
    });
}

// Only the gated worker consumes. A borrowed entry remains charged until
// rejected or finally released, including across publication and replay.
void ItlIwx::drainDataIntake(bool retire)
{
    OutputBatch batch;
    unsigned count, peak;
    withIntake([&] {
        if (retire) intake.reason = nan_pause::Retired;
        if (retire) intake.open = false;
        batch = intakeOutput;
        intakeOutput = {};
        peak = intakeRate.peak;
        count = unsigned(intake.log.depth);
    });
    if (batch.last) withPeer([&](auto &p) {
        p.stackCalls.peak = peak;
        for (unsigned i=0; i<=awdl_peer::Kick; ++i)
            if (batch.calls[i]) p.output(awdl_peer::Output(i),batch.last,batch.calls[i]);
        if (batch.runaway) p.demandRunaway(batch.last);
    });
    // Bound a service pass even under a continuous producer.
    if (!retire && count > 32) count = 32;
    while (count--) {
        nan_intake::Packet *item;
        withIntake([&] { item = intake.front(); });
        pauses.calls.merge(item->intervals);
        const bool admitted = !retire && admitIntakePacket(*item);
        if (admitted) nanSecondSentTo(item->raw,item->size);
        if (admitted) diagnosticsSent(item->raw,item->size);
        // The original has first claim. Borrow its immutable intake bytes until finish. No
        // recursive admission.
        bool asked=false;
        if (!retire && (item->raw[0]&1))
            nanResolve.questions(item->raw,item->size,iwx_boot_time_ns()/1000,
                [&](const uint8_t *raw, unsigned size, uint64_t id) {
                    bool queued=false;
                    withIntake([&] {
                        queued=intake.offer(size,iwx_boot_time_ns(),[&](uint8_t *out) {
                            memcpy(out,raw,size);
                            return true;
                        },id);
                    });
                    asked|=queued;
                    return queued;
                });
        // The answer comes to us alone, in a slot the peer picks.
        if (asked) {
            const auto hostUs=iwx_boot_time_ns()/1000;
            ++nanQuestionWide[0];
            nanQuestionWide[1]+=nanPlan.log.kind!=nan_plan::Shape::Full;
            nanPlanSearch(hostUs);
        }
        withIntake([&] { intake.finish(admitted,retire); });
    }
}

/* What the stack hands for one device, by protocol, and what became of it: noted when
 * admitIntakePacket is left, on whichever way. A record only (NanFlowLog). */
struct ItlIwx::IntakeFlowNote {
    ItlIwx *driver; unsigned cls, octets; const uint64_t *before; const bool *taken; uint64_t arrivedMs;
    ~IntakeFlowNote() {
        if (!cls) return;
        unsigned outcome = 0;
        if (!*taken) {
            outcome = 0xff;
            for (unsigned i = 0; i < awdl_data::Drops; ++i) if (driver->dataStats.dropped[i] != before[i]) { outcome = i+1; break; }
        }
        driver->nanFlowLog.handed(cls,arrivedMs,octets,outcome,driver->fNan[kgp_bz::NanRouteSent],driver->fNan[kgp_bz::NanRouteAcked],driver->dataStats.sent,driver->dataStats.acked);
    }
};

/* Takes one packet of the stack into the data queue, or drops it with the cause counted.
 * Returns whether it was queued. */
bool ItlIwx::admitIntakePacket(const nan_intake::Packet &packet)
{
    IntakeAdmission admission{};
    admission.packet = &packet;
    admission.size = packet.size;
    auto copy = [&](unsigned count, uint8_t *target) { memcpy(target,packet.raw,count); return true; };
    withPeer([&](auto &p) {
        using namespace awdl_data;
        // Test the live gate and peer at consumption. Age and arrival
        // records always start at the original stack hand-over.
        admission.host = iwx_boot_time_ns();
        admission.arrived = packet.at;
        admission.peerSending = admission.size >= sizeof(admission.dest) && copy(sizeof(admission.dest),admission.dest) && p.air.sending(admission.dest,admission.host);
        // What the stack hands for one device, by protocol, and what became of it, noted
        // at every way out of this function. A record only (NanFlowLog).
        uint8_t flowHead[96];
        const unsigned flowHave = unsigned(MIN(size_t(admission.size),sizeof(flowHead)));
        uint64_t flowDrops[Drops];
        IntakeFlowNote flowNote{this,flowHave >= 14 && copy(flowHave,flowHead) ? kgp_bz::nanFlowClass(flowHead,flowHave) : 0,
                   unsigned(admission.size),flowDrops,&admission.accepted,admission.arrived/1000000};
        if (flowNote.cls) memcpy(flowDrops,dataStats.dropped,sizeof(flowDrops));
        if (!classifyIntakePacket(p,admission)) return;
        offerToBulkRun(p,admission);
        if (!gatesAllowPacket(p,admission) || !placePacketInSlot(p,admission)) return;
        queueIntakePacket(p,admission);
    });
    return admission.accepted;
}

/* Copies the packet into a free slot, or beside the slots when none is free, and names
 * its form. False: no arm takes data, or the packet is too long or of no form we send. */
bool ItlIwx::classifyIntakePacket(awdl_peer::Input &p, IntakeAdmission &admission)
{
    using namespace awdl_data;
    const auto &packet = *admission.packet;
    if (!p.txTrial) { ++dataStats.idleReasons[0]; dataStats.drop(Idle,admission.peerSending); return false; }
    if (admission.size > sizeof(dataInspect)) { dataStats.drop(Size,admission.peerSending); return false; }
    // Queue reclamation and expiry attribution share the gated service clock.
    admission.index = claimFreeDataSlot();
    admission.raw = admission.index == nitems(dataSlots) ? dataInspect : dataSlots[admission.index].raw;
    memcpy(admission.raw,packet.raw,admission.size);
    admission.form = classify(admission.raw,admission.size,admission.body);
    ++p.dataOutput.forms[admission.form];
    p.countOutput(admission.raw,admission.size,admission.size);
    // Counted above as the stack gave it; it leaves with the destination of RFC 2464.
    if (admission.form == EthernetII && awdl_data::groupMapV6(admission.raw,admission.size)) ++dataInput.groupRx.txMapped;
    // The stack gives group packets in the AWDL form, numbered 0.
    if (admission.form == Encapsulated && (admission.raw[0]&1)) numberGroupPacketFromStack(admission.raw,admission.size,admission.body);
    if (admission.form > EthernetII) { dataStats.drop(Input,admission.peerSending); return false; }
    // Our multicast DNS packets to one peer, counted. Read only.
    if (admission.form == EthernetII && admission.size >= 14 && !(admission.raw[0]&1) && admission.raw[12] == 0x86 && admission.raw[13] == 0xdd)
        dataInput.mdnsTraffic.sent(admission.raw+14,admission.size-14,false);
    return true;
}

/* Offers the packet to the record of bulk runs and tells the plan, the path and the
 * pauses that it arrived. */
void ItlIwx::offerToBulkRun(awdl_peer::Input &p, IntakeAdmission &admission)
{
    using namespace awdl_data;
    admission.recipient = p.dataPeers.observed(admission.dest,p.generation);
    const auto runBefore = nanBulk.log.run, lastBefore = nanBulk.log.last;
    admission.run = admission.recipient ? nanBulk.offer(admission.recipient->token,nan_bulk::outbound(admission.raw,admission.form,admission.body),
                                               unsigned(admission.size),admission.arrived,nanBulk.joined,nanRxHeavy(admission.arrived/1000)) : 0;
    // Count the runs begun, those begun by a packet of ours below 1000 bytes, and those
    // within 30 s of the run before.
    if (nanBulk.log.run != runBefore) {
        ++nanBulkBegun[0];
        nanBulkBegun[1] += admission.size < 1000;
        nanBulkBegun[2] += runBefore && admission.arrived >= lastBefore && admission.arrived-lastBefore <= 30000000000ull;
    }
    nanPlan.offers.begin(admission.run);
    nanPath.arrive(admission.run,admission.arrived);
    pauses.arrive(admission.run,admission.arrived);
}

/* The gates of the data path: a role that may send to the group, an open gate for the
 * destination, a frame that fits, and room among the group packets. */
bool ItlIwx::gatesAllowPacket(awdl_peer::Input &p, IntakeAdmission &admission)
{
    using namespace awdl_data;
    // Unicast data does not depend on our follower sync; only multicast does.
    admission.unicastDest = !(admission.raw[0]&1);
    if (p.txMode() != Mode::Follower && !p.rootGroupDataReady() && !admission.unicastDest) {
        const unsigned reason = !p.air.following() ? 1 : p.txPaused ? 2 : p.retryLimited ? 3 :
            p.reason != awdl_peer::Armed ? 4 : p.demandTrip ? 5 : 6;
        ++dataStats.idleReasons[reason];
        dataStats.drop(Idle,admission.peerSending);
        return false;
    }
    const bool groupGateOpen = p.rootGroupDataReady() || (p.dataReady() && !p.air.lossCause(admission.host));
    const bool gateClosed = admission.unicastDest ? !p.unicastGateOpen() : !groupGateOpen;
    if (gateClosed) {
        countGateClosedDrop(dataStats,p,admission.host,admission.peerSending);
        return false;
    }
    if (admission.body.size+26+(admission.form == Encapsulated ? 0 : 14) > maxMpdu) {
        dataStats.drop(Size,admission.peerSending);
        return false;
    }
    if (!admission.unicastDest && (dataQueue.groups>=dataQueue.groupLimit || admission.host>=admission.arrived+dataQueue.groupNs)) {
        ++dataInput.groupRx.output.dropped;
        return false;
    }
    return true;
}

/* Makes room in the queue and starts the packet's slot; a deep queue of the destination
 * marks the packet. False: the queue is full. */
bool ItlIwx::placePacketInSlot(awdl_peer::Input &p, IntakeAdmission &admission)
{
    using namespace awdl_data;
    admission.flow = admission.unicastDest ? ackLike(admission.raw,admission.form,admission.body) : AckFlow{};
    if (!makeRoomInDataQueue(p,admission.size,admission.index,admission.host,admission.raw,admission.flow,admission.destCount)) {
        if (admission.run) nanBulk.drop(admission.run,nan_bulk::slot(p.air.transmitter(admission.dest),nanBulk.joined,admission.host,0,false),admission.host,false);
        dataStats.drop(Full,admission.peerSending);
        return false;
    }
    if (admission.raw != dataSlots[admission.index].raw) memcpy(dataSlots[admission.index].raw,admission.raw,admission.size);
    auto &slot = dataSlots[admission.index];
    beginSlotForNewPacket(p,slot,admission.host,admission.body,admission.form,admission.flow,admission.peerSending);
    // The peer answers in a slot of its choosing, and only a wide plan was answered.
    if (admission.unicastDest && awdl_data::tcpOpens(slot.raw,admission.form,admission.body)) {
        const auto hostUs=iwx_boot_time_ns()/1000;
        ++nanOpenWide[0];
        nanOpenWide[1]+=nanPlan.log.kind!=nan_plan::Shape::Full;
        // While the family holds a real-time peer the full time stays.
        nanPlanSearch(hostUs,!realTimeHeldNow);
    }
    // A deep queue of this destination marks the packet.
    if (AWDL_PART_CONGESTION_MARK && admission.unicastDest && admission.destCount+1 > unsigned(KGP_BE200_NAN_ECN)) {
        // A short packet is an acknowledgement, not a load.
        const auto mark = admission.size < size_t(KGP_BE200_NAN_ECN_BYTES) ? (++dataSparse.counts[SparseSlots::CongestionShort],awdl_data::MarkNotIp)
                                                                  : markCongestion(slot.raw,admission.form,admission.body);
        if (mark == Marked) ++dataSparse.counts[SparseSlots::CongestionMarked];
        else if (mark == MarkNotCapable) ++dataSparse.counts[SparseSlots::CongestionUnmarkable];
    }
    return true;
}

/* Enters the packet into the data queue with what the stack said about it. */
void ItlIwx::queueIntakePacket(awdl_peer::Input &p, IntakeAdmission &admission)
{
    using namespace awdl_data;
    const auto &packet = *admission.packet;
    auto &slot = dataSlots[admission.index];
    awdl_data::TxQueue<unsigned>::Entry queued{admission.index,admission.arrived,p.air.revision,unsigned(admission.size),0,admission.flow.protocol != 0};
    slot.bulkRun = admission.run;
    if (admission.recipient) dataDelay[admission.recipient->token%32].enter(admission.recipient->token,admission.arrived);
    slot.credit = packet.owner;
    slot.resolveId = packet.resolveId;
    // Before the first publication of this token its clock is zero,
    // even if service began while the copy waited in the ring.
    slot.serviceAt = admission.recipient && packet.token == admission.recipient->token ? packet.service : 0;
    queued.key = packet.key;
    slot.ce = false;
    // The build gate stops the usual queue walk while listening alone.
    if (nanPlan.walking() && admission.unicastDest && nanRouteCarries(slot.raw)) {
        queued.planCounted=true;
        const auto hostUs=iwx_boot_time_ns()/1000;
        nanPlanDemand(hostUs,nanPlan.demand.tx(hostUs,queued.bytes,dataQueue.bytes+dataQueue.reservedBytes+queued.bytes));
    }
    queued.group=!admission.unicastDest;
    const auto ageNs = dataQueue.dataAgeNs(activeTx.coverageTrial.channelSwitch.linked,admission.dest[0]&1);
    if (ageNs != dataQueue.normalAgeNs) { queued.ageNs = ageNs; ++dataStats.cycleWaits; }
    admission.accepted = dataQueue.push(queued);
    slot.busy = admission.accepted;
    if (admission.accepted) noteQueuedDataPacket(p,slot,admission.dest,admission.host,admission.arrived,admission.run,admission.destCount,admission.flow);
    else {
        countDroppedDataPacket(p,slot,admission.host,false);
        dataStats.drop(Full,admission.peerSending);
    }
}

/* The next slot no packet waits in, from the cursor on. Returns nitems(dataSlots) when
 * every slot is taken. The cursor moves on either way. */
unsigned ItlIwx::claimFreeDataSlot()
{
    unsigned index = dataQueue.cursor;
    while (dataSlots[index].busy) {
        index = (index+1)%nitems(dataSlots);
        if (index == dataQueue.cursor) { index = nitems(dataSlots); break; }
    }
    dataQueue.cursor = (index+1)%nitems(dataSlots);
    return index;
}

/* A group packet the stack hands in the AWDL form: map its destination, give it our next
 * group sequence number, and read a multicast DNS question in it. The stack numbers these
 * packets 0. */
void ItlIwx::numberGroupPacketFromStack(uint8_t *raw, unsigned size, awdl_data::Body &body)
{
    ++dataInput.groupRx.txEncapsulated;
    if (!++dataGroupSequence) ++dataGroupSequence;
    const unsigned did = awdl_data::groupEncapsulated(raw,size,body,dataGroupSequence);
    if (did&1) ++dataInput.groupRx.txMapped;
    if (did&2) ++dataInput.groupRx.txNumbered; else --dataGroupSequence;
    // A multicast DNS question of ours asks for its answer by unicast.
    unsigned payload = 0;
    const bool bodyDecodes = body.offset+size_t(body.size) <= size &&
        awdl_data::decodeBody(raw+body.offset,body.size,payload) && payload >= 2 && body.size >= payload+40;
    if (!bodyDecodes) return;
    uint8_t *type = raw+body.offset+payload-2;
    const bool isIpv6 = type[0] == 0x86 && type[1] == 0xdd;
    if (!isIpv6) return;
    ++dataInput.mdns.seen;
    dataInput.mdnsTraffic.sent(type+2,body.size-payload,true);
    // A question of our stack to the group that names the stream service: the listening
    // window may be asked for (NanGroup.hpp). The packet is read for that, never changed.
    const auto question = awdl_mdns::queryUnicast(type+2,body.size-payload);
    ++dataInput.mdns.by[unsigned(question)];
    // Only real questions, never incidental labels in known answers.
    if (question != awdl_mdns::Qu::Modified && question != awdl_mdns::Qu::Already) return;
    dataInput.groupRx.stream.ask(type+2,body.size-payload,iwx_boot_time_ns()/1000);
}

/* Starts the slot's record for a packet just copied into it: the window history from the
 * master's plan, what the packet is, and no budget wait or route history yet. */
void ItlIwx::beginSlotForNewPacket(const awdl_peer::Input &p, DataSlot &slot, uint64_t host, const awdl_data::Body &body,
                                   awdl_data::Form form, const awdl_data::AckFlow &flow, bool peerSending)
{
    slot.history = {};
    slot.history.lastServiceNs = host;
    const auto &master = p.air.master;
    slot.history.queueSlots = __builtin_popcount(master.a.channelMask);
    if (host >= master.seen && host-master.seen < awdl_air::graceNs)
        alignWindowHistory(slot.history,master,servedSlots(p.prediction.series.nativePlan),
                       master.gp2+uint32_t((host-master.seen)/1000),host);
    slot.body = body;
    slot.form = form;
    slot.flow = flow;
    slot.peerSending = peerSending;
    slot.edgeCursor = p.report.dataEdges.cursor;
    slot.budgetSince = 0;
    slot.budgetCounted = false;
    slot.viaSync = false;
    slot.origin = {};
    slot.segment = awdl_data::tcpSegment(slot.raw,form,body);
}

/* The packet is in the queue: count it for its peer and for the queue's depth, note its
 * order of arrival, and whether it is a segment whose first copy still waits here. */
void ItlIwx::noteQueuedDataPacket(awdl_peer::Input &p, DataSlot &slot, const uint8_t *dest, uint64_t host, uint64_t arrived,
                                  uint64_t run, unsigned destCount, const awdl_data::AckFlow &flow)
{
    if (nanBulk.active(nanBulk.token,host))
        nanPath.queued(dataQueue.depth,dataQueue.bytes,run ? destCount+1 : 0);
    dataStats.destQueuePeak = MAX(dataStats.destQueuePeak,destCount+1);
    if (flow.protocol) ++dataStats.ackLike[flow.protocol == 17];
    slot.queuePeer = 0;
    if (auto *peer = p.dataPeers.observed(dest,p.generation)) {
        slot.queuePeer = peer->token;
        ++peer->queued;
        peer->lastQueueNs = host;
    }
    ++dataStats.queued;
    // The order of arrival, and data for the presence beside 44.
    slot.ordinal = dataSegments.arrived();
    if (!(dest[0]&1)) activeTx.coverageTrial.channelSwitch.presence.data(host);
    // A segment handed again whose first copy still waits here.
    if (dataSegments.handed(slot.segment,arrived))
        for (unsigned i=0; i<dataQueue.depth; ++i) {
            const auto &other = dataSlots[dataQueue.at(i).packet];
            if (&other == &slot || !other.segment.data || other.segment.flow != slot.segment.flow ||
                other.segment.seq != slot.segment.seq) continue;
            dataSegments.waiting();
            break;
        }
    if (!(dest[0]&1)) p.noteUnicast(dest,host);
}

/* The frame on the peer queue ended. Released untried, its packets go back to the head of
 * the data queue in their order, with the time they were queued first, and leave on the
 * queue of station 3. In every other case their copies are free again.
 * Only the packets of the frame in the given body area are handled. An area below 0 (the
 * end of a frame the ledger has no area for, counted there) takes every area. */
bool ItlIwx::settleParkedPackets(int area, bool move)
{
    bool movedOn = false;
    if (area < 0) {
        for (int i = 0; i < int(awdl_flight::AreasMost); ++i) if (peerParkedBy[i].count) movedOn |= settleParkedPackets(i,move);
        return movedOn;
    }
    if (unsigned(area) >= awdl_flight::AreasMost) return false;
    withPeer([&](auto &p) {
        auto &parked = peerParkedBy[area];
        if (move && parked.count) {
            bool kept = true;
            for (unsigned i=parked.count; i--;) {
                const auto &entry = parked.entries[i];
                auto &slot = dataSlots[entry.packet];
                if (!kept || !dataQueue.prepend(entry)) {
                    countDroppedDataPacket(p,slot,iwx_boot_time_ns(),false);
                    releaseIntakeCharge(entry);
                    dataStats.drop(awdl_data::Full,slot.peerSending);
                    kept = slot.busy = false;
                    continue;
                }
                slot.viaSync = true;
                if (auto *peer = p.dataPeers.observed(slot.raw,p.generation)) {
                    slot.queuePeer = peer->token;
                    ++peer->queued;
                    nanPath.retry(slot.bulkRun,slot.ordinal);
                    nanPath.queued(dataQueue.depth,dataQueue.bytes,peer->token == nanBulk.token ? peer->queued : 0);
                }
            }
            peerQueue.moved(kept);
            movedOn = kept;
            parked.count = 0;
        }
        releaseParkedPackets(area);
    });
    return movedOn;
}

void ItlIwx::releaseParkedPackets(int area)
{
    if (area < 0 || unsigned(area) >= awdl_flight::AreasMost) return;
    auto &parked = peerParkedBy[area];
    for (unsigned i=0; i<parked.count; ++i) {
        dataSlots[parked.entries[i].packet].busy = false;
        releaseIntakeCharge(parked.entries[i]);
    }
    parked.count = 0;
}

void ItlIwx::releaseParkedPackets()
{
    for (int i = 0; i < int(awdl_flight::AreasMost); ++i) releaseParkedPackets(i);
}

// Capture the first deadline observation, before either proof changes queue state.
void ItlIwx::recordHeldFrame(uint64_t now, bool closing)
{
    auto &arm = activeTx;
    if (closing) arm.owner.noteClosing();
    const bool inRecovery = arm.owner.fence.recovering;
    if (!inRecovery && !arm.owner.beginHeld(now,closing)) return;
    // A held frame ends the chain of frames. Its marks would stretch the next cycle's stages.
    dataCycle = {};
    auto &event = heldEvents[(arm.owner.held-1)%nitems(heldEvents)];
    if (event.ordinal == arm.owner.held) return;
    // A held frame of the peer queue is counted; after three the queue is off for the boot and
    // the worker removes it once nothing is at the device. With the move part it goes off after
    // six in a row with no acknowledgement between them, and the close removes it.
    if (AWDL_PART_PEER_QUEUE && arm.dataQueueId(int(arm.owner.fence.owner.queue))) {
        // Where the held frame stood, and whether its peer was heard while the device held it.
        const auto &cover = arm.coverageTrial.coverage;
        awdl_peerq::State::HoldAt heldAt{};
        heldAt.hostNs = iwx_boot_time_ns();
        if (cover.up && now >= cover.start) {
            heldAt.sinceStartUs = uint32_t(now-cover.start);
            heldAt.toEndUs = cover.start+cover.sessionUs > now ? uint32_t(cover.start+cover.sessionUs-now) : 0;
        }
        heldAt.slotUs = dataIntoSlotUs;
        if (const auto *station = peerStationFor(peerQueue.peer)) heldAt.heardNs = MAX(station->heardNs,station->ackedNs);
        heldAt.heardSinceDispatch = heldAt.heardNs > dataSelectedNs;
        peerQueue.noteHold(heldAt,cover.up,cover.start,dataNotHeard);
        peerQueue.held(AWDL_PART_PEER_QUEUE_MOVE_HELD,arm.coverageTrial.coverage.up,arm.coverageTrial.coverage.start,
                       dataNotHeard,iwx_boot_time_ns()); // The time, for the pause.
    } else if (arm.coverageTrial.coverage.up && privateRx.session == 2) {
        // A frame of station 3 held inside a session: note the session state and what the peer
        // queue did last.
        peerQueue.syncHeld(privateRx.session | 16 | (arm.coverageTrial.channelSwitch.linked ? 32 : 0),iwx_boot_time_ns());
    }
    const auto &beacon = arm.coverageTrial.beacons.latest;
    const uint32_t age = uint32_t(now)-beacon.gp2;
    event = {};
    event.ordinal = arm.owner.held;
    // Tell a frame whose window ended with the session from one held inside a session.
    // The place is the one fixed at dispatch: a renewed session must not move it.
    ++arm.heldBySessionEnd[arm.dispatchEndsSession];
    event.observedGP2 = now;
    event.kind = arm.owner.kind;
    event.leadUs = arm.owner.fence.end-arm.owner.fence.dispatch;
    ++arm.heldLeadUs[arm.dispatchEndsSession][event.leadUs < 4096 ? 0 : event.leadUs < 8192 ? 1 :
                                          event.leadUs < 16384 ? 2 : event.leadUs < 32768 ? 3 : 4];
    const auto host = iwx_boot_time_ns();
    auto context = arm.dispatchContext;
    context.session = privateRx.session;
    context.timeEvent = !!(com.sc_flags & IWX_FLAG_TE_ACTIVE);
    context.completionAgeUs = arm.lastCompletionNs ? (host-arm.lastCompletionNs)/1000 : UINT64_MAX;
    withPeer([&](auto &p) { p.holdAir(awdl_air::Election::TxHold,true,host); });
    // A held data frame is charged for the whole hold, not for its fence.
    if (dataPending) dataBudget.hold(TxOwner::heldLimitUs+dataBudget.booked);
    if (dataPending && !(arm.frame.bytes[4]&1) && arm.coverageTrial.channelSwitch.linked)
        ++arm.coverageTrial.channelSwitch.counters.toPeer[awdl_switch::Counters::DataHeld];
    arm.event(host,ActiveTx::Held,arm.owner.kind,event.leadUs,context);
    event.sessionStartAgeUs = privateRx.lastStart && host >= privateRx.lastStart ?
        (host-privateRx.lastStart)/1000 : UINT64_MAX;
    event.alreadyRecovering = inRecovery;
    event.beaconAgeUs = beacon.intervalTU && age < (1U<<31) ? uint64_t(age) : UINT64_MAX;
    event.completionAgeUs = lastDataCompletion ? now-lastDataCompletion : UINT64_MAX;
    event.macPowerFlags = stationPowerGeneration == com.sc_generation ? uint64_t(stationPowerFlags) : UINT64_MAX;
    event.powerSave = !!(com.sc_ic.ic_flags & IEEE80211_F_PMGTON);
    for (unsigned queue=IWX_DQA_CMD_QUEUE+1; queue<32 && queue<nitems(com.txq); ++queue)
        if (fBzQueueOwned & (1u<<queue)) event.stationQueued += com.txq[queue].queued;
    event.scanPending = privateRx.deferredScan || privateRx.scanCalls || arm.pause.scanning() ||
        (com.sc_flags & (IWX_FLAG_SCANNING | IWX_FLAG_BGSCAN)) || (com.sc_ic.ic_flags & IEEE80211_F_BGSCAN);
    event.timeEvent = !!(com.sc_flags & IWX_FLAG_TE_ACTIVE);
    withPeer([&](auto &) { event.queueDepth = dataQueue.depth; });
}

// Keep the quiet interval on host time as well, including a GP2 outage.
void ItlIwx::startTxQuarantine()
{
    auto &arm = activeTx;
    // Measure the serialized lease from doorbell through exact proof.
    const auto host = iwx_boot_time_ns();
    if (arm.coverageTrial.txStartedNs && host >= arm.coverageTrial.txStartedNs)
        dataStats.waits[awdl_data::OwnerTime].add(host-arm.coverageTrial.txStartedNs);
    // The settles not paid on the NAN link, for the record.
    if (fNan[kgp_bz::NanSettlesSkipped] != arm.owner.linkSettleSkipped) {
        fNan[kgp_bz::NanSettlesSkipped] = arm.owner.linkSettleSkipped;
        nanPublish();
    }
    if (arm.owner.settleUntilUs && !arm.quarantineEndNs) {
        withPeer([&](auto &p) { p.holdAir(awdl_air::Election::TxHold,true,host); });
        arm.quarantineEndNs = host+PauseHistory::settleNs;
        arm.event(host,ActiveTx::QuarantineStart,arm.owner.kind);
    }
}

void ItlIwx::observeStationScan(uint64_t now)
{
    auto &arm = activeTx;
    const auto block = stationScanBlock();
    arm.pause.observeScan(block,now);
    const unsigned reason = block == PauseHistory::Ready ? arm.pause.resumeBlock : block;
    if (arm.scanBlock != reason) {
        arm.event(now,ActiveTx::ScanBlock,unsigned(arm.coverageTrial.pauseSource),reason);
        arm.scanBlock = reason;
    }
}

bool ItlIwx::stationFrameWaiting(uint64_t host)
{
    if (!AWDL_PART_STATION_HOLD) return false; // Not on the NAN link.
    for (unsigned queue=IWX_DQA_CMD_QUEUE+1; queue<32 && queue<nitems(com.txq); ++queue) {
        if (!(fBzQueueOwned & (1u<<queue))) continue;
        const auto &ring = com.txq[queue];
        if (!ring.queued || !ring.ring_count) continue;
        const auto &oldest = ring.data[ring.tail & (ring.ring_count-1)];
        const unsigned token = __atomic_load_n(&oldest.tx2I_token,__ATOMIC_ACQUIRE);
        // A conventional or pre-arm descriptor has no current lease timestamp.
        if (!token || token > kTx2ICount) return true;
        const auto stamp = dataStationStamp[token-1];
        if (!stamp || (host >= stamp && host-stamp > 20000000)) return true;
    }
    return false;
}

unsigned ItlIwx::trackForDestination(const awdl_peer::Input &p, const uint8_t *dest)
{
    if (dest[0]&1) return multicastTrack;
    // A unicast destination is any transmitter we measured recently. Its tree is irrelevant.
    const auto *peer = p.air.heardTrack(dest,iwx_boot_time_ns());
    // With the sparse-slot part a destination that was not heard takes the group window, the
    // slots every listener of our sync master has.
    return peer ? unsigned(peer-p.air.peers) : AWDL_PART_SPARSE_SLOT ? multicastTrack : multicastTrack+1;
}

// Whether a heard device whose plan names 44 in one or two slots is on 44 now, by its own clock.
bool ItlIwx::sparsePeerOnChannelNow(const awdl_peer::Input &p, uint64_t now, uint64_t host) const
{
    for (const auto &t : p.air.peers)
        if (awdl_data::SparseSlots::sparse(t.a.channelMask) && t.window(uint32_t(now),host,true)) return true;
    return false;
}

// Whether a frame of this track goes to a sparse plan: its heard destination's, or the sync
// master's for group data and for a destination that was not heard.
bool ItlIwx::trackHasSparsePlan(const awdl_peer::Input &p, unsigned track) const
{
    return AWDL_PART_SPARSE_SLOT && track <= multicastTrack &&
        awdl_data::SparseSlots::sparse((track < multicastTrack ? p.air.peers[track] : p.air.master).a.channelMask);
}

// Check GP2 against both the fitted and the live origin. A check that fails gives its name in
// why. While the acknowledged map holds every slot, the radio is on 44 whatever the clocks
// say, as under the full shape.
unsigned ItlIwx::nanPlanRoom(const awdl_peer::Input &p, uint32_t stamp, uint64_t hostUs, uint8_t *why) const
{
    using W=nan_plan::Shape::Publish;
    const auto &plan=nanPlan;
    auto noRoom=[&](uint8_t cause) -> unsigned { if (why) *why=cause; return 0; };
    if (why) *why=W::Ok;
    if (!plan.since || plan.recovery) return noRoom(W::RoomPlan);
    if (plan.log.kind==nan_plan::Shape::Full) return UINT32_MAX;
    if (plan.wholeMap()) { if (why) *why=W::MapFull; return UINT32_MAX; }
    if (!plan.anchored || plan.expired(hostUs)) return noRoom(W::RoomAnchor);
    if (plan.role!=nanTimingRole()) return noRoom(W::RoomRole);
    uint32_t origin;
    if (plan.role==nan_timing::Root) {
        const auto &timeline=activeTx.timeline;
        if (!timeline.valid || timeline.gp2!=plan.clock.generation || timeline.aw!=plan.clock.timeline) return noRoom(W::RoomRoot);
        origin=uint32_t(timeline.gp2)-timeline.aw*nan_timing::slot;
    } else {
        const auto &pred=p.prediction;
        if (!p.rootProfileValid) return noRoom(W::RoomProfile);
        if (pred.anchors!=3) return noRoom(W::RoomAnchors);
        if (!pred.airManaged) return noRoom(W::RoomAir);
        if (pred.series.locks!=plan.clock.timeline) return noRoom(W::RoomLocks);
        if (p.generation!=plan.clock.generation) return noRoom(W::RoomGeneration);
        // As long as the plan's anchor lives. 40 ppm over it is 63 us.
        static_assert(nan_service::lifetime>nan_service::fresh && nan_service::lifetime<2000000, "prediction age");
        if (hostUs<pred.observedNs/1000 || hostUs-pred.observedNs/1000>=nan_service::lifetime) return noRoom(W::RoomFresh);
        if (hostUs-pred.observedNs/1000>=nan_service::fresh) ++nanPlanAged;
        origin=pred.gp2+pred.last.until-uint32_t(pred.last.target/4)*nan_service::eaw;
    }
    const auto delta=nan_service::distance(origin,plan.clock.opening,nan_timing::cycle);
    if (delta < -1024 || delta > 1024) return noRoom(W::RoomDelta);
    return MIN(plan.room(stamp,origin),plan.room(stamp,plan.clock.opening));
}

/* No window: tells the caller why, if it asked, and is the end 0. */
static uint64_t noWindow(awdl_data::WindowBlock *reason, awdl_data::WindowBlock why)
{
    if (reason) *reason = why;
    return 0;
}

// Report the actual failed dispatch predicate to queued frames.
uint64_t ItlIwx::dataWindowEnd(const awdl_peer::Input &p, unsigned track, uint64_t now, uint64_t host,
                           awdl_data::WindowBlock *reason, bool *reactive, bool group)
{
    using namespace awdl_data;
    const auto &arm = activeTx;
    if (reactive) *reactive = false;
    if (track > multicastTrack) return noWindow(reason,UnknownPeer);
    p.sampleTree(host);
    if (track != multicastTrack) {
        if (nanX.open && nanX.plan.remaining(nanX.clock.at(uint32_t(now)))) return xLinkWindowEnd(p,track,now,host,reason);
        return unicastDataWindowEnd(p,track,now,host,reason,reactive);
    }
    // The local promise, live listen map and at least one independent
    // peer clock must all cover the reservation, including at publication.
    const auto heard=nan_plan::GroupWindow::at(p.air.peers,uint32_t(now),host,group);
    uint64_t groupEnd=0;
    if (heard.known) {
        if (!heard.left) return noWindow(reason,PeerOff44);
        const auto room=heard.room(arm.coverageTrial.advertised,now,nanPlan.slots(),nanPlanRoom(p,uint32_t(now),host/1000));
        if (!room) return noWindow(reason,LocalOff44);
        groupEnd=now+room;
        if (nanX.open) groupEnd=MIN(groupEnd,now+nanX.plan.untilX(nanX.clock.at(uint32_t(now))));
    }
    if (p.rootGroupDataReady()) return rootGroupWindowEnd(p,now,reason,heard.known,groupEnd);
    return followerGroupWindowEnd(p,now,host,reason,heard.known,groupEnd);
}

/* The window for unicast data to the declared peer while the X link has slots left: the
 * peer's own timeline and the paired offer must both name the slot. */
uint64_t ItlIwx::xLinkWindowEnd(const awdl_peer::Input &p, unsigned track, uint64_t now, uint64_t host, awdl_data::WindowBlock *reason)
{
    using namespace awdl_data;
    const auto &arm = activeTx;
    const auto &coverage = arm.coverageTrial.coverage;
    const auto &peer = p.air.peers[track];
    if (arm.xTx.qid<0 || !nanRouteCarries(peer.a.sender) || !coverage.live(now) ||
        privateRx.windowsRetired || arm.pause.active() || !p.txTrial || p.demandTrip ||
        !p.unicastGateOpen() || !peer.seen || host<peer.seen ||
        host-peer.seen>=nan_service::fresh*1000 || nanTimingRole()!=nanX.role ||
        nanPeerSwap || nanX.plan.primary!=awdlStationPrimary()) return noWindow(reason,LocalOff44);
    // Match the latest standalone peer timeline and the paired, class-128 offer at every
    // publication.
    const auto i = peer.timelineSlot(uint32_t(now),host);
    if (nanBlock.gate.resume || !nanLinkWide || i>=16 ||
        peer.channels[i]!=nanX.plan.primary ||
        !(peer.wideSlots & (1u<<i)) ||
        i!=(uint32_t(now)-nanX.peerOpening)%nan_service::cycle/nan_service::eaw)
        return noWindow(reason,PeerOff44);
    auto left = nanX.room(uint32_t(now),host/1000);
    // Clip the whole reservation on both timelines. A seam in
    // the fixed map can be an absence in the current peer map.
    const auto present = peer.onPrimary(nanX.plan.primary) & peer.wideSlots;
    const auto trackLeft = peer.windowWith(present,uint32_t(now),host,true);
    if (trackLeft<left) left = unsigned(trackLeft);
    if (!left) return noWindow(reason,PeerOff44);
    return MIN(now+left,coverage.txExpiry());
}

/* The window for unicast data on 44: the destination's own window, cut by the room of
 * our plan and by the start of the next X slot. Says as well whether a frame now would
 * be a reply outside the slots our sync frame advertises. */
uint64_t ItlIwx::unicastDataWindowEnd(const awdl_peer::Input &p, unsigned track, uint64_t now, uint64_t host,
                                      awdl_data::WindowBlock *reason, bool *reactive)
{
    using namespace awdl_data;
    auto end = unicastWindowEnd(p,p.air.peers[track],now,host,reason,false,true);
    const auto room=nanPlanRoom(p,uint32_t(now),host/1000);
    if (!room || (KGP_BE200_NAN_PLAN_STAGE<3 && nanPlan.log.kind==nan_plan::Shape::Idle && nanRouteCarries(p.air.peers[track].a.sender)))
        return noWindow(reason,LocalOff44);
    if (end>now+room) end=now+room;
    // The same fence bound applies at selection and publication. Leave no 44 train over X.
    if (end && nanX.open) {
        const auto until = nanX.plan.untilX(nanX.clock.at(uint32_t(now)));
        if (end > now+until) end = now+until;
        // X RX can withdraw a slot before the independent 44 track catches up. Respect the
        // earlier of the two boundaries. Keep the radio fence but apply the extra intersection
        // only after the proven map is public.
        if ((!KGP_BE200_NAN_BASELINE_44 || nanX.advertised) && nanRouteCarries(p.air.peers[track].a.sender)) {
            if (uint32_t(now-nanX.peerGp2)>=nan_service::fresh) return noWindow(reason,PeerTimeline);
            const auto left = nanX.presenceRoom(uint32_t(now),false);
            if (!left) return noWindow(reason,PeerOff44);
            if (end>now+left) end = now+left;
        }
    }
    // Airtime rule: a frame outside a slot our own sync frame advertises
    // is a reactive reply and stays under the reply budget.
    if (end && reactive) {
        *reactive = !slotAdvertisedNow(p,now,host);
        // The declared route has the same direct status at selection and publication.
        if (*reactive && nanRouteCarries(p.air.peers[track].a.sender)) *reactive = false;
    }
    return end;
}

/* The window for group data as root: the availability window of a 44 slot our last sync
 * frame advertised. There is no parent to follow. */
uint64_t ItlIwx::rootGroupWindowEnd(const awdl_peer::Input &p, uint64_t now, awdl_data::WindowBlock *reason, bool heardKnown, uint64_t groupEnd)
{
    using namespace awdl_data;
    const auto &arm = activeTx;
    const auto &coverage = arm.coverageTrial.coverage;
    // As root, group data goes out in the AW of our own advertised 44 slots. There is
    // no parent to follow: our last sync frame and the family's plan define the slots.
    if (!coverage.live(now)) return noWindow(reason,Coverage);
    if (privateRx.windowsRetired) return noWindow(reason,RetiredWindows);
    if (arm.pause.active()) return noWindow(reason,ScanPaused);
    auto advertised = arm.coverageTrial.advertised;
    // Only a recent sync frame of ours tells listeners where we are, as a recent frame
    // of the destination does for unicast data.
    if (advertised.role != Mode::Root || !advertised.opening || now < advertised.opening ||
        now-advertised.opening >= awdl_air::graceNs/1000) return noWindow(reason,AdvertisedPlan);
    advertised.mask &= servedSlots(p.prediction.series.nativePlan);
    uint64_t slotEnd = 0;
    if (!advertised.serves(now,slotEnd)) return noWindow(reason,LocalOff44);
    if (heardKnown) return MIN(MIN(slotEnd,groupEnd),coverage.txExpiry());
    // Listeners are certain only during the AW at the start of each slot.
    const uint64_t slotStart = slotEnd-LocalTimeline::eawUs, awEnd = slotStart+LocalTimeline::awUs;
    if (now >= awEnd) return noWindow(reason,LocalOff44);
    return MIN(awEnd,coverage.txExpiry());
}

/* The window for group data as follower: our sync master's window in a slot our own sync
 * frame advertises, while the master is followed and its plan is the one we cached. */
uint64_t ItlIwx::followerGroupWindowEnd(const awdl_peer::Input &p, uint64_t now, uint64_t host, awdl_data::WindowBlock *reason,
                                        bool heardKnown, uint64_t groupEnd)
{
    using namespace awdl_data;
    const auto &arm = activeTx;
    const auto &coverage = arm.coverageTrial.coverage;
    if (!p.dataReady()) return noWindow(reason,DataNotReady);
    if (!p.rootProfileValid) return noWindow(reason,Profile);
    const bool bridge = p.txTransition(host);
    if (bridge && !p.mayBridge(host)) return noWindow(reason,Unconfirmed);
    if ((!bridge && !p.adoptedService(host) && (!p.follows() || p.report.withdraw)) || p.air.lossCause(host)) return noWindow(reason,FollowLost);
    if (!coverage.live(now)) return noWindow(reason,Coverage);
    if (privateRx.windowsRetired) return noWindow(reason,RetiredWindows);
    if (arm.pause.active()) return noWindow(reason,ScanPaused);
    // Group data follows our sync master's AW in slots our own sync frame advertises.
    // An evicted or replaced sender track cannot authorize the cached master's AW.
    const auto *current = p.air.peer(p.air.master.a.sender);
    if (!current || current->planSince != p.air.master.planSince ||
        current->a.channelMask != p.air.master.a.channelMask) return noWindow(reason,MasterPlanChanged);
    const auto &peer = p.air.master;
    if (!peer.seen) return noWindow(reason,PeerTimeline);
    auto advertised = arm.coverageTrial.advertised;
    if (advertised.role != Mode::Follower || !advertised.opening || now < advertised.opening)
        return noWindow(reason,AdvertisedPlan);
    // Slots the family removed close at once. Added slots become ordinary local
    // windows only when our sync frame actually advertises them.
    const auto native = servedSlots(p.txPlan(host));
    advertised.mask &= bridge ? native : uint16_t(p.retainedSlots & native);
    uint64_t end = 0;
    if (!advertised.serves(now,end)) return noWindow(reason,LocalOff44);
    // A sync master that names 44 once or twice a cycle is there for the whole slot, and our own
    // sync frame takes the start of it.
    const auto left = heardKnown ? groupEnd-now :
        peer.window(uint32_t(now),host,AWDL_PART_SPARSE_SLOT && SparseSlots::sparse(peer.a.channelMask));
    if (!left) {
        const auto slot = peer.slotAt(uint32_t(now),host);
        return noWindow(reason,!peer.a.channelMask || (slot < 16 && !(peer.a.channelMask & (1u<<slot))) ?
                      PeerOff44 : PeerTimeline);
    }
    if (bridge) {
        // Clip the data fence against the current root countdown as well as
        // the last advertised local timeline. A peer's clock may differ.
        const auto &anchor = p.prediction.last;
        const unsigned age = uint32_t(now)-p.prediction.gp2;
        if (!anchor.until || anchor.until > awdl_air::slotUs || age >= p.prediction.silenceTimeoutUs())
            return noWindow(reason,PeerTimeline);
        const uint64_t phase = age+awdl_air::slotUs-anchor.until;
        const auto availabilityWindow = uint16_t(anchor.target-4+4*(phase/awdl_air::slotUs));
        const auto run = awdl_air::run44(native,(availabilityWindow/4)%16,phase%awdl_air::slotUs);
        if (!run) return noWindow(reason,LocalOff44);
        end = MIN(end,now+run);
    }
    return MIN(MIN(end,now+left),coverage.txExpiry());
}

// Unicast data is gated on the destination's measured timeline and our presence on
// channel 44 only. Our own sync frame, its advertised plan, our mode and the followed tree
// play no part. The doorbell calls this same function, so both always agree. The fence,
// owner and airtime rules apply in sendAwdlData.
uint64_t ItlIwx::unicastWindowEnd(const awdl_peer::Input &p, const awdl_air::Track &peer,
                                  uint64_t now, uint64_t host, awdl_data::WindowBlock *reason,
                                  bool answersRequest, bool dataFrame)
{
    using namespace awdl_data;
    const auto &arm = activeTx;
    const auto &coverage = arm.coverageTrial.coverage;
    auto reject = [&](WindowBlock why) -> uint64_t {
        if (reason) *reason = why;
        return 0;
    };
    // The family must have AWDL enabled. Its sync state is not consulted.
    if (!p.txTrial || p.demandTrip || !p.unicastGateOpen()) return reject(DataNotReady);
    if (!coverage.live(now)) return reject(Coverage);
    if (privateRx.windowsRetired) return reject(RetiredWindows);
    if (arm.pause.active()) return reject(ScanPaused);
    if (!peer.seen) return reject(PeerTimeline);
    // Beside 44 the peer must have been heard on 44 just now, for data and for a response
    // alike. Its sequence says where it may be; only its own frame shows that it is there.
    // A data frame for the data peer may leave unheard on the peer queue; sendAwdlData keeps such a
    // frame off the queue of station 3.
    if (!awdl_switch::peerThere(arm.coverageTrial.channelSwitch.linked,peer.heardNs(),host) &&
        !(dataFrame && !answersRequest &&
          peerQueue.unheard(peer.a.sender,arm.coverageTrial.channelSwitch.linked,coverage.up,coverage.start,
                            AWDL_PART_PEER_QUEUE_UNHEARD,peer.heardNs())))
        return reject(PeerSilent);
    // A response to a request we just received needs no slot at all: the peer sent it on
    // 44 and waits there, and our radio received it there. In the measured trial the radio
    // acknowledged requests in slots that both plans held off 44. The response is bounded
    // by its own short lifetime and by the coverage session.
    if (answersRequest) return coverage.txExpiry();
    // A shared slot: the destination is measured on 44 there, and the family's current
    // channel plan keeps our radio on 44 there. Neither our advertised plan nor our sync
    // frame counts.
    auto slot = peer.slotAt(uint32_t(now),host);
    uint16_t peerMask = peer.a.channelMask;
    // Only declared link-2 data may use another primary. Never expand a group, reply or sync window.
    if (dataFrame && !nanPeerSwap && nanRouteCarries(peer.a.sender)) {
        slot = peer.timelineSlot(uint32_t(now),host);
        peerMask = peer.routePlan(nanLinkWide).allowed(slot,nanRouteVht && nanRouteStep==1,!nanBlock.gate.resume);
        if (nanX.open && (!KGP_BE200_NAN_BASELINE_44 || nanX.advertised)) {
            // Even a wide 44 PPDU must not run into a missing slot.
            peerMask &= peer.declared.own | peer.declared.other;
        }
    }
    if (!peerMask || (slot < 16 && !(peerMask & (1u<<slot)))) return reject(PeerOff44);
    // While a confirmed follower plan is being replaced, the radio still follows the plan
    // it confirmed. Without one (idle or root) the family's latest plan is all there is.
    const auto &familyPlan = p.confirmedContext() ? p.txPlan(host) : p.prediction.series.nativePlan;
    // And the slots our last root frame named beside it.
    const auto &presence = arm.coverageTrial.channelSwitch.presence;
    // And, as root, the slot our last frame named because the radio joins it to a lone slot of
    // the plan.
    const auto &sentPlan = arm.coverageTrial.advertised;
    const bool sentAsRoot = arm.mode == Mode::Root && sentPlan.role == Mode::Root && sentPlan.opening && now >= sentPlan.opening &&
        now-sentPlan.opening < awdl_air::graceNs/1000;
    const uint16_t localMask = uint16_t(servedSlots(familyPlan) |
        (AWDL_PART_PRESENCE_WHILE_DATA ? presence.served(arm.mode == Mode::Root,arm.mode == Mode::Follower,host) : 0) |
        awdl_switch::joinedSlots(arm.coverageTrial.channelSwitch.linked,sentAsRoot,sentPlan.mask));
    // The family's plan is indexed by the slots of our own tree. A peer in another tree
    // counts its slots on its own clock, so the two masks cannot be combined bit by bit.
    // For such a peer the window is the peer's own run on 44, cut where our own plan,
    // read on our own clock, leaves 44.
    const bool rootTimeline = arm.mode == Mode::Root && arm.timeline.valid;
    const bool ownTree = rootTimeline ? awdl_air::same(peer.a.root,privateRx.vif) :
        p.air.following() && awdl_air::same(peer.a.root,p.air.master.a.root);
    if (!ownTree && (rootTimeline || p.air.following())) {
        uint64_t local = 0;
        if (rootTimeline) {
            CommonWindow own{};
            if (arm.timeline.window(now,0,own)) {
                const auto localSlot = familyPlan.slot(own.firstAw);
                if (localSlot < 16) local = awdl_air::run44(localMask,localSlot,unsigned(now-own.opening));
            }
        } else local = p.air.master.windowWith(localMask,uint32_t(now),host,true);
        if (!local) return reject(LocalOff44);
        const auto theirs = peer.windowWith(peerMask,uint32_t(now),host,true);
        if (!theirs) return reject(PeerTimeline);
        return MIN(now+MIN(theirs,local),coverage.txExpiry());
    }
    const auto left = peer.windowWith(peerMask & localMask,uint32_t(now),host,true);
    if (!left) return reject(slot < 16 && peerMask ? LocalOff44 : PeerTimeline);
    return MIN(now+left,coverage.txExpiry());
}

// True when our own sync frame advertises the current slot as a served 44 slot.
bool ItlIwx::slotAdvertisedNow(const awdl_peer::Input &p, uint64_t now, uint64_t host) const
{
    auto advertised = activeTx.coverageTrial.advertised;
    if ((advertised.role != Mode::Follower && advertised.role != Mode::Root) || !advertised.opening || now < advertised.opening) return false;
    // As root we advertise the family's own plan. As follower, slots the family removed
    // close at once and added slots count only after our sync frame advertised them.
    const auto native = servedSlots(advertised.role == Mode::Root ? p.prediction.series.nativePlan : p.txPlan(host));
    const uint16_t sentMask = advertised.mask;
    advertised.mask &= advertised.role == Mode::Root || p.txTransition(host) ? native : uint16_t(p.retainedSlots & native);
    // As root beside 44 the frame also named the slot the radio joins and the slots of the
    // presence: data there is no reply to be kept under the reply budget.
    if (AWDL_PART_DATA_IN_NAMED_SLOTS && advertised.role == Mode::Root && activeTx.mode == Mode::Root) {
        const auto &away = activeTx.coverageTrial.channelSwitch;
        advertised.mask |= awdl_switch::joinedSlots(away.linked,true,sentMask);
        if (away.linked && AWDL_PART_PRESENCE_WHILE_DATA) advertised.mask |= away.presence.served(true,false,host);
    }
    uint64_t end = 0;
    return advertised.serves(now,end);
}

// Data keeps clear of our next sync frame only while we are actually sending sync frames.
// With a sparse cadence the frames are further apart, so the guard stays for twice the
// last measured interval, at most one second.
bool ItlIwx::sendingSyncFrames(uint64_t now) const
{
    const auto &advertised = activeTx.coverageTrial.advertised;
    const uint64_t twoSlots = 2*uint64_t(awdl_air::slotUs);
    const uint64_t cadence = MIN(2*activeTx.syncIntervalUs,uint64_t(1000000));
    return advertised.opening && now >= advertised.opening && now-advertised.opening < MAX(twoSlots,cadence);
}

// Outside a window that holds a planned frame, the next sync opportunity is the next slot
// opening, and the guard keeps data clear of it. A follower sends nothing there when the
// planners' own spacing rules exclude both frame types: a PSF anywhere up to its cap, and
// the MIF at its offset or beyond the guard, where a later pass plans it and guards it by
// its own time. Such an opening needs no guard. A root alternates its frames by other
// rules and keeps the guard at every opening.
// periodTu is the period the PSF planner spaced by in this pass, or zero when it did not get
// that far; the smallest spacing then stands in. byPeriod tells whether only the period
// excluded the PSF.
bool ItlIwx::syncExcludedAtOpening(const awdl_peer::Input &p, uint64_t opening, unsigned periodTu,
                               bool *byPeriod) const
{
    const auto &arm = activeTx;
    if (arm.mode != Mode::Follower) return false;
    const unsigned reach = dataFenceUs+dataSyncGuardUs;
    const bool bySmallest = awdl_tx::Planner::spacingExcludes(opening,arm.mi.lastPsf);
    if (!bySmallest && !(AWDL_PART_SEND_GAPS &&
                         awdl_tx::Planner::spacingExcludes(opening,arm.mi.lastPsf,periodTu,reach))) return false;
    if (byPeriod) *byPeriod = !bySmallest;
    return p.mi.offset >= reach || arm.mi.spacingExcludes(opening,p.mi);
}

/* Runs in the gate. The data queue was empty and got a packet: the service looks now and not
 * at its next poll. Nothing is done while a frame is at the device or a flush runs; their
 * ends call the service themselves. */
void ItlIwx::serviceDataWake(IOInterruptEventSource *sender)
{
    bool queued = false;
    withIntake([&] {
        if (dataWakeEvent != sender) return;
        dataWakePending = false;
        queued = intake.log.depth != 0;
    });
    auto &arm = activeTx;
    if (!queued || !arm.live || arm.pause.active() || arm.owner.fence.pending || flushInProgress.command || !txTimer) return;
    ++dataWakes[2];
    arm.timerResult(txTimer->setTimeoutUS(1));
}

// Our sync frame is not being sent in this mode (idle or relocking). Queued unicast data
// still goes out by its destination's window. Returns true when a frame was published.
bool ItlIwx::sendUnicastWithoutSync()
{
    auto &arm = activeTx;
    const auto &rx = privateRx;
    if (!arm.live || !arm.coverageTrial.coverage.up || arm.pause.active() || rx.busy || rx.session != 2 ||
        rx.windowsRetired) return false;
    bool queued = false;
    withPeer([&](auto &) { queued = dataQueue.depth != 0; });
    uint32_t raw, uncertainty;
    uint64_t now;
    if (!queued || !rxClock(raw,uncertainty) || !advanceArmClock(raw,now)) return false;
    if (sendAwdlData(now,UINT64_MAX,true)) {
        arm.serviceExit = ActiveTx::DataSent;
        return true;
    }
    // Look again within the destination's slot instead of waiting for the idle poll.
    withPeer([&](auto &) { queued = dataQueue.depth != 0; });
    if (arm.live && queued && !arm.owner.fence.pending && txTimer) arm.timerResult(txTimer->setTimeoutUS(2000));
    return false;
}

void ItlIwx::sampleDataWindow(const awdl_peer::Input &p, unsigned track, uint64_t now, uint64_t end)
{
    const auto &peer = track == multicastTrack ? p.air.master : p.air.peers[track];
    dataWindows[track].sample(now,end > 1000 ? end-1000 : 0,peer.planSince,p.air.revision,
                              dataStats.windowFrames,dataStats.windowUnusedUs);
}

// The packet whose wait is split by cause is one for the declared peer of the route.
#define KGP_IDLE_OURS(dest) (!memcmp((dest),nanPeerAddress,6))

/* The steps of one pass of sendAwdlData, in their order: beginDataPass, chooseDataFrame,
 * submitDataFrame, settleSentPackets, countSentFrame, sendTrainFollowers. sendAwdlData
 * itself stands below them. */

/* The checks before the queue is looked at: the owner is free, the rates of the link are
 * chosen, expired frames are walked, and neither a sync frame of ours that is due nor a
 * waiting frame of the station stops data now. Returns false when this pass sends nothing. */
bool ItlIwx::beginDataPass(uint64_t now, DataPass &pass)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    pass.host = iwx_boot_time_ns();
    // The owner serializes both queues. Freeze the selected ladder through
    // every tail and completion, even if the map is withdrawn meanwhile.
    if (arm.owner.fence.pending || arm.owner.dmaOutstanding()) return false;
    pass.xWindow = nanX.room(uint32_t(now),pass.host/1000)!=0;
    if (linkRates.select(pass.xWindow,nanLadder,nanRouteVhtStartDue)) nanRouteMoved();
    // The walk of the whole queue looks for expired frames and keeps the window history. A
    // frame that follows the last one at once does not repeat it within a millisecond; the
    // loop below still passes over an expired frame.
    // Only the service pass that proved the last frame's fence counts as following at once.
    pass.chained = dataCycle.chained;
    dataCycle.chained = false;
    // The lift counts only where the guard would have refused this pass. Keep the original
    // deadline even when a short named-rate pass may have lifted the normal guard.
    pass.ampduSync =dataLiftedSyncUs ? dataLiftedSyncUs : pass.nextSync;
    pass.guardLifted = dataLiftedSyncUs && dataLiftedSyncUs < dataFenceUs+dataSyncGuardUs && sendingSyncFrames(now);
    pass.liftedByPeriod = pass.guardLifted && dataLiftedByPeriod;
    dataLiftedSyncUs = 0;
    dataLiftedByPeriod = false;
    pass.walked = !pass.chained || pass.host < dataWalkNs || pass.host-dataWalkNs >= dataWalkNsMin;
    if (pass.walked) {
        dataWalkNs = pass.host;
        withPeer([&](auto &p) { expireQueuedData(p,now,pass.host,false,pass.nextSync); });
    } else ++dataStats.walksSkipped;
    // Inside the guard before a sync frame of ours the pass still walks while the route
    // stands at a named level and the sync frame is far enough for the least frame the owner admits.
    pass.syncDueUs = pass.nextSync;
    // On the proven map fenceEndInWindow keeps the full 1 ms once, in addition to the normal retry
    // and flush, so the sync guard is not reserved a second time here.
    pass.extraSyncUs = dataSyncGuardUs;
    if (pass.nextSync<dataFenceUs+dataSyncGuardUs && nanX.open && returns.named &&
        returns.gate.proven(nanX,pass.host/1000).mask==returns.named)
        pass.extraSyncUs = 0;
    pass.namedGuard = false;
    // The late and missed sync frames of the arm, for the window of the watch.
    flightBoot.late.look(arm.epoch+1,arm.planner.late+arm.owner.lateSubmissions+arm.finalLate);
    if (sendingSyncFrames(now) && pass.nextSync < dataFenceUs+dataSyncGuardUs && nanRouteNamedUs(0) &&
        pass.nextSync >= pass.extraSyncUs+1000+flushMarginUs+flushFallbackUs+TxOwner::minCompletionUs) {
        pass.namedGuard = true;
        pass.nextSync = UINT64_MAX;
        ++namedGuardBy[0];
    }
    dataNamedGuard = pass.namedGuard;
    // Station frames that wait do not stop data while a device with a sparse plan is on 44: that
    // slot comes once a cycle. The sync guard stays, since our sync frame in that slot is what
    // keeps us known to the device; its stops there are counted.
    const bool syncGuardedNow = sendingSyncFrames(now) && pass.nextSync < dataFenceUs+dataSyncGuardUs;
    bool stationHolds = stationFrameWaiting(pass.host);
    pass.sparseOnly = false; // This pass takes frames for a sparse plan only.
    if (AWDL_PART_SPARSE_SLOT && (syncGuardedNow || stationHolds)) {
        bool open = false;
        withPeer([&](auto &p) { open = dataQueue.depth && sparsePeerOnChannelNow(p,now,pass.host); });
        if (open && syncGuardedNow) ++dataSparse.counts[awdl_data::SparseSlots::GuardStopped];
        else if (open) { ++dataSparse.counts[awdl_data::SparseSlots::StationPassed]; stationHolds = false; pass.sparseOnly = true; }
    }
    if (syncGuardedNow || stationHolds) {
        nanBlock.visits.stop(nanBlock.log,uint32_t(now),syncGuardedNow ? nan_block::Sync : nan_block::Station,false);
        // The cause of the wait of the oldest packet, where the pass ends here.
        withPeer([&](auto &) { if (dataQueue.depth) txIdleSaw(syncGuardedNow ? IdleGuard : IdleStation,dataQueue.at(0).at,pass.host); });
        // Counted while the radio is on 44 and data waits.
        if (sendingSyncFrames(now) && pass.nextSync < dataFenceUs+dataSyncGuardUs && arm.coverageTrial.coverage.up)
            withPeer([&](auto &) {
                if (dataQueue.depth) dataSegments.guardStopped(now,AWDL_PART_DATA_STOPS_COUNTED,arm.coverageTrial.coverage.start);
                // The stop is a pass of the session, and its cause.
                dataSegments.edgeLooked(now,arm.coverageTrial.coverage.start,dataQueue.depth != 0);
                if (dataQueue.depth) dataSegments.edgeWhy(awdl_data::SegmentOrder::EdgeGuard);
            });
        return false;
    }
    // A stop before a sync pass lasts no longer than its session.
    if (arm.coverageTrial.coverage.up) dataSegments.guardSeen(now,arm.coverageTrial.coverage.start);
    // A pass that looks for data with the radio on 44.
    if (arm.coverageTrial.coverage.up) dataSegments.edgeLooked(now,arm.coverageTrial.coverage.start,dataQueue.depth != 0);
    if (now < arm.owner.settleUntilUs || armTxPending() || arm.attempts >= arm.capacity) {
        withPeer([&](auto &) { if (dataQueue.depth) txIdleSaw(IdleOwner,dataQueue.at(0).at,pass.host); });
        withPeer([&](auto &) {
            if (dataQueue.depth) ++dataStats.publication[arm.owner.fence.pending ? PendingFence : BusyOwner];
        });
        return false;
    }
    return true;
}

/* A frame that leaves the queue while it waits for the budget still counts its wait. */
void ItlIwx::closeBudgetWait(const awdl_peer::Input &p, DataSlot &slot, uint64_t host)
{
    if (!slot.budgetSince) return;
    dataStats.budgetWaited(trackForDestination(p,slot.raw),host > slot.budgetSince ? host-slot.budgetSince : 0,
                           !slot.budgetCounted);
    slot.budgetSince = 0;
}

/* The end of the fence of a frame of this airtime for the packet, or 0 if it does not fit.
 * Keeps a full completion horizon on X, plus the retry-inclusive airtime of the whole
 * train. Asked again for each smaller train before falling back. */
uint64_t ItlIwx::dataFenceEndFor(const DataCandidate &candidate, uint64_t now, const DataPass &pass, unsigned air)
{
    if (candidate.peerFrame && pass.xWindow && !nan_service::Plan::tailFits(candidate.uncut,now+dataFenceUs,air)) return 0;
    return fenceEndInWindow(now,candidate.uncut,air);
}

/* Whether this pass looks at the packet at all. A packet behind a full budget, group data
 * in a unicast-only pass and an expired packet keep their place. A packet whose peer state
 * changed or whose gate is closed is dropped and counted. Returns false when the packet is
 * done with for this pass. */
bool ItlIwx::candidateStillWanted(awdl_peer::Input &p, const DataPass &pass, const DataFrameChoice &choice, DataCandidate &candidate)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    candidate.unicastDest = !(candidate.slot.raw[0]&1);
    // The budget is one for all destinations. Frames behind a waiting one keep their order.
    // An expired frame is left for the next walk of the queue, which accounts for it.
    if (choice.budgetFull || (pass.unicastOnly && !candidate.unicastDest) || dataQueue.expired(candidate.entry,pass.host)) {
        candidate.slot.busy = dataQueue.push(candidate.entry);
        return false;
    }
    // The walk carries a frame across a root edge. Without the walk this frame is
    // carried here, before its revision is judged.
    if (!pass.walked) carryEntryAcrossRootEdge(p,candidate.slot,candidate.entry);
    if (candidate.unicastDest) candidate.entry.revision = p.air.revision; // See carryEntryAcrossRootEdge.
    if (candidate.entry.revision != p.air.revision) {
        const auto cause = p.air.revision-candidate.entry.revision == 1 ? p.air.revisionCause : awdl_air::Election::Multiple;
        ++p.peerChangedCause[cause];
        closeBudgetWait(p,candidate.slot,pass.host);
        countDroppedDataPacket(p,candidate.slot,pass.host,false);
        candidate.slot.dequeued(p,pass.host);
        releaseIntakeCharge(candidate.entry);
        dataStats.keptAckEnded(candidate.entry.keptUntil,TxStats::AckKeptOther);
        dataStats.drop(PeerChanged,candidate.slot.peerSending);
        return false;
    }
    const bool gateClosed = candidate.unicastDest ? !p.unicastGateOpen() : !(p.dataReady() || p.rootGroupDataReady());
    if (gateClosed && !candidate.entry.rootSince) {
        closeBudgetWait(p,candidate.slot,pass.host);
        countDroppedDataPacket(p,candidate.slot,pass.host,false);
        candidate.slot.dequeued(p,pass.host);
        releaseIntakeCharge(candidate.entry);
        dataStats.keptAckEnded(candidate.entry.keptUntil,TxStats::AckKeptOther);
        countGateClosedDrop(dataStats,p,pass.host,candidate.slot.peerSending);
        return false;
    }
    candidate.track = trackForDestination(p,candidate.slot.raw);
    // With station frames waiting only a frame for a sparse plan leaves; every other one
    // keeps its place for a pass the station does not hold.
    if (pass.sparseOnly && !trackHasSparsePlan(p,candidate.track)) {
        ++dataSparse.counts[awdl_data::SparseSlots::StationSkipped];
        candidate.slot.busy = dataQueue.push(candidate.entry);
        return false;
    }
    // The slots the data peer's own sequence announced on 44, whichever queue carries its data.
    if (candidate.unicastDest && candidate.track < multicastTrack && peerQueue.havePeer && !memcmp(candidate.slot.raw,peerQueue.dataPeer,6))
        arm.coverageTrial.channelSwitch.peer44 = uint32_t(p.air.peers[candidate.track].lastAnnouncedMask)<<16 |
            p.air.peers[candidate.track].a.channelMask; // Upper 16 bits: announced. Lower 16 bits: served.
    // Count the first route offer, not queue rotations.
    if (candidate.unicastDest && !candidate.entry.planCounted && nanPlan.since && nanRouteCarries(candidate.slot.raw)) {
        candidate.entry.planCounted=true;
        nanPlanDemand(pass.host/1000,nanPlan.demand.tx(pass.host/1000,candidate.entry.bytes,dataQueue.bytes+dataQueue.reservedBytes));
    }
    return true;
}

/* Finds the end of the window the packet's destination has now, and whether a frame for
 * it would be a reply outside our own slots. */
void ItlIwx::openCandidateWindow(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataCandidate &candidate)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    candidate.reactive = false;
    candidate.closedBy = {};
    candidate.end = dataWindowEnd(p,candidate.track,now,pass.host,&candidate.closedBy,&candidate.reactive,!candidate.unicastDest);
    if (candidate.slot.resolveId && candidate.end && !pass.xWindow) {
        candidate.end=nan_resolve::window(arm.coverageTrial.advertised,now,candidate.end,nanPlan.slots());
        if (!candidate.end) candidate.closedBy=LocalOff44;
    }
    candidate.windowClosed = !candidate.end;
    if (candidate.entry.group && candidate.windowClosed && !candidate.entry.held) {
        ++dataInput.groupRx.output.held;
        candidate.entry.held=true;
    }
    // Data for the declared peer of the link is no reply outside our slots.
    if (candidate.reactive && !kgp_bz::nanPeerReply(true,!(candidate.slot.raw[0]&1),!memcmp(candidate.slot.raw,nanPeerAddress,6),
                                          nanPeerState == kgp_bz::NanPeerAdded,nanLinkState == kgp_bz::NanLinkUp)) {
        candidate.reactive = false;
        ++nanPeerDirect;
    }

}

/* Decides the queue the packet leaves on and whether it has to wait: for its peer to be
 * heard, or behind a packet for the same destination that this walk passed over. Returns
 * false when it waits. */
bool ItlIwx::candidateMayLeaveNow(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataWalk &walk, DataCandidate &candidate)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    candidate.size = 26+candidate.slot.body.size+(candidate.slot.form == Encapsulated ? 0 : 14);
    candidate.rate = candidate.track < multicastTrack ? &p.air.peers[candidate.track].rate : &candidate.groupRate;
    // Unicast data for the data peer leaves on its queue once that is open (and, with
    // the rate configuration part, configured); everything else, and that data
    // meanwhile, on the queue of station 3. The peer queue is used only beside 44 with
    // the session up and its end, one length after the start the device took, near
    // enough that a frame the device holds there is flushed inside the held limit, and
    // 2 ms or more after the previous completion on the queue.
    const auto &cover = arm.coverageTrial.coverage;
    const auto linkGate = awdl_peerq::State::gate(arm.coverageTrial.channelSwitch.linked,cover.up,cover.start,
                                              cover.sessionUs,now,peerQueue.lastDoneNs,iwx_boot_time_ns());
    // A packet released untried from the peer queue leaves on the queue of station 3.
    // The queue rests for the session a frame of it was held in. The rest ends when the
    // peer is heard after the held frame, in the session of that frame only.
    if (candidate.unicastDest && candidate.track < multicastTrack && peerQueue.carries(candidate.slot.raw))
        peerQueue.heard(p.air.peers[candidate.track].heardNs(),cover.up,cover.start);
    candidate.gate = linkGate == awdl_peerq::State::Open && peerQueue.rests(cover.up,cover.start) ?
        awdl_peerq::State::AfterHeld : linkGate;
    // On the NAN link, to the declared peer, while the route stands. A packet that came
    // back from the route (viaSync) is, with the route, a packet sent again and nothing
    // else: it leaves on the route, rides in a frame with others and waits for no proof
    // of its own that the peer is heard. On the P2P path it leaves by station 3.
    candidate.peerFrame = candidate.unicastDest && candidate.track < multicastTrack && !candidate.reactive && nanRouteCarries(candidate.slot.raw);
    // While the peer was not just heard only the peer queue carries a frame for it.
    candidate.notHeard = AWDL_PART_PEER_QUEUE_UNHEARD && candidate.unicastDest && candidate.track < multicastTrack &&
        !awdl_switch::peerThere(arm.coverageTrial.channelSwitch.linked,p.air.peers[candidate.track].heardNs(),pass.host);
    // A packet for the data peer that has to wait for the peer to be heard, as one
    // released untried does, keeps every later packet for that peer behind it in
    // this pass, so none overtakes it on the peer queue.
    // The cause of this packet's wait, where it waits to be heard.
    if (candidate.notHeard && !candidate.reactive && (!candidate.peerFrame || walk.unheardBehind) && KGP_IDLE_OURS(candidate.slot.raw)) txIdleSaw(IdleUnheard,candidate.entry.at,pass.host);
    const bool waitsHeard = candidate.notHeard && !candidate.reactive && (!candidate.peerFrame || walk.unheardBehind);
    // A packet that waits for its peer to be heard has no window.
    if (candidate.track <= multicastTrack) sampleDataWindow(p,candidate.track,now,waitsHeard ? 0 : candidate.end);
    if (waitsHeard) {
        if (peerQueue.carries(candidate.slot.raw)) walk.unheardBehind = true;
        walk.passed.pass(candidate.slot.raw,candidate.entry.ack || candidate.entry.keptUntil,AWDL_PART_DATA_ORDER_BY_DESTINATION,awdl_data::PassedOver::Unheard,candidate.slot.body.size);
        candidate.slot.busy = dataQueue.push(candidate.entry);
        return false;
    }
    // A packet behind one this walk passed over for the same destination waits too, so
    // that it does not leave first.
    if (walk.passed.holds(candidate.slot.raw,candidate.entry.ack || candidate.entry.keptUntil) && KGP_IDLE_OURS(candidate.slot.raw)) txIdleSaw(IdleBehind,candidate.entry.at,pass.host);
    if (walk.passed.holds(candidate.slot.raw,candidate.entry.ack || candidate.entry.keptUntil)) {
        bool shorter = false;
        const auto why = walk.passed.why(candidate.slot.raw,candidate.slot.body.size,shorter);
        dataSegments.held(why,shorter);
        candidate.slot.busy = dataQueue.push(candidate.entry);
        return false;
    }
    return true;
}

/* Gathers the further packets for the same peer that can leave in the same frame. They
 * stay in the queue until the frame is with the device. */
void ItlIwx::growCandidateBundle(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    // Further packets for the same peer that can leave in the same frame. They stay in
    // the queue until the frame is with the device. Acknowledgements are not bundled:
    // the newest of them replaces the others while it waits.
    choice.bundleExtras = 0;
    candidate.airSize = candidate.size;
    // The stack hands packets over in the AWDL form or as Ethernet II; a bundle holds
    // packets of one form. Its length is bounded by what the peer receives and by what
    // was acknowledged so far.
    const bool bundleForm = candidate.slot.form == EthernetII || (AWDL_PART_BUNDLE_ANY_FORM && candidate.slot.form == Encapsulated);
    // A frame on the peer queue carries one packet, but for the long-frame probe: two
    // packets on the queue of the station the device took the rate configuration for, by
    // the probe's own bounds and whatever the bundle steps of station 3 say.
    candidate.longBody = peerQueue.longBody(candidate.peerFrame,candidate.rate->selected() == Vht4 || candidate.rate->selected() == Vht7,candidate.rate->first,
                                                 Bundle::bodyLimit(candidate.rate->caps.mpduCode));
    // On the NAN route at its top named rate, by the same probe, with what the peer
    // states it receives when the region for a long body stands.
    if (!candidate.longBody) candidate.longBody = nanRouteBody(candidate.peerFrame,arm.bundleRegion() ? Bundle::bodyLimit(candidate.rate->caps.mpduCode) : 0);
    if (candidate.peerFrame) nanRoutePeerVht = kgp_bz::nanRouteVhtPeer(candidate.rate->caps.vht,candidate.rate->caps.vhtRxMap);
    if (candidate.peerFrame) nanRoutePeerMap = candidate.rate->caps.vht ? candidate.rate->caps.vhtRxMap : 0xffffu;
    // The first frame of a new queue begins at MCS 7 with one stream, or the highest
    // position allowed below it.
    if (candidate.peerFrame && nanRouteVhtStartDue) {
        nanRouteVhtStartDue = false;
        if (kgp_bz::nanRouteVhtStart(true,nanLinkWide,nanRoutePeerVht,nanRouteStep,nanRouteVht)) {
            nanLadder.pos = uint8_t(kgp_bz::nanRouteStartPos(nanRouteAllowedNow()));
            nanLadder.fresh();
            nanRouteMoved();
            ++nanRouteVhtStarts;
        }
    }
    if (candidate.peerFrame && pass.xWindow && linkRates.refresh(nanLadder,nanRouteAllowedNow()))
        nanRouteMoved();
    if ((candidate.longBody || (dataBundling.allowed(candidate.rate->selected(),candidate.rate->first) && !(AWDL_PART_PEER_QUEUE_SINGLE_PACKETS && candidate.peerFrame))) &&
        candidate.unicastDest && candidate.track < multicastTrack && !candidate.reactive && !candidate.entry.ack && !candidate.entry.keptUntil && bundleForm) {
        choice.bundleLimit = dataBundling.bodyLimit(candidate.rate->caps.mpduCode,arm.bundleRegion());
        if (llwSmallBundles && choice.bundleLimit > awdl_data::Bundle::baseBody) choice.bundleLimit = awdl_data::Bundle::baseBody;
        // On the queue of station 3 no longer than a single frame; on the peer queue
        // no longer than the device's length for the station and what the peer receives,
        // and a single frame while no rate configuration is sent. At a legacy step by
        // the build's own bound (the link).
        const auto cap = dataBundling.legacyCap(candidate.rate->selected(),
            peerQueue.bodyCap(candidate.peerFrame,Bundle::bodyLimit(candidate.rate->caps.mpduCode)));
        if (cap < choice.bundleLimit) choice.bundleLimit = cap;
        if (candidate.longBody) choice.bundleLimit = candidate.longBody;
        const unsigned packetLimit = candidate.longBody ? awdl_peerq::State::packetsFor(candidate.longBody) :
            dataBundling.packetLimit(candidate.rate->caps.mpduCode,arm.bundleRegion());
        choice.trainPacketLimit = packetLimit;
        choice.trainLongBody = candidate.longBody;
        // A first packet too long for this step, or a further one this step refuses
        // and the form of eight packets would take, counts towards the next step.
        bool stepHeld = !Bundle::grown(0,candidate.size,choice.bundleLimit) && Bundle::grown(0,candidate.size) && dataQueue.depth > 1;
        unsigned grown = Bundle::grown(0,candidate.size,choice.bundleLimit);
        // Direct questions travel alone for a per-copy completion.
        if (candidate.slot.resolveId) grown=0;
        for (unsigned i=0; grown && i<dataQueue.depth && choice.bundleExtras+1 < Bundle::maxPackets; ++i) {
            const auto &other = dataQueue.at(i);
            const auto &waiting = dataSlots[other.packet];
            // A packet released untried from the peer queue does not ride on a frame of it.
            if (waiting.resolveId && !memcmp(waiting.raw,candidate.slot.raw,6)) break;
            if (other.ack || other.keptUntil || waiting.form != candidate.slot.form || memcmp(waiting.raw,candidate.slot.raw,6) ||
                dataQueue.expired(other,pass.host) || (AWDL_PART_PEER_QUEUE_MOVE_HELD && !AWDL_PART_NAN_ROUTE && candidate.peerFrame && waiting.viaSync)) {
                // A packet for this destination that the bundle cannot take ends it: no
                // later one rides ahead of it.
                if (AWDL_PART_DATA_ORDER_BY_DESTINATION && !other.ack && !other.keptUntil &&
                    !memcmp(waiting.raw,candidate.slot.raw,6) && !dataQueue.expired(other,pass.host)) {
                    ++dataSegments.bundlesEnded;
                    break;
                }
                continue;
            }
            const unsigned waitingSize = 26+waiting.body.size+(waiting.form == Encapsulated ? 0 : 14);
            const auto next = choice.bundleExtras+1 < packetLimit ? Bundle::grown(grown,waitingSize,choice.bundleLimit) : 0;
            // The first packet that does not fit ends the bundle, so packets keep their order.
            if (!next) {
                stepHeld = Bundle::grown(grown,waitingSize) != 0;
                break;
            }
            grown = next;
            dataBundleExtraAt[choice.bundleExtras] = other.at;
            dataBundleExtra[choice.bundleExtras++] = other.packet;
        }
        if (choice.bundleExtras) candidate.airSize = grown;
        if (stepHeld && !candidate.longBody) dataBundling.blocked();
    }
    chooseAggregateTrial(p,now,pass,choice,candidate);
}

/* Decides whether the frame is the first of an aggregate of two: only bulk data on an
 * actual 44 opportunity, never a resolver question, an acknowledgement, a frame for X or
 * a reply. An aggregate carries one packet per frame. */
void ItlIwx::chooseAggregateTrial(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate)
{
    using namespace awdl_data;
    using Trial=nan_ampdu::Trial;
    candidate.aggregate = candidate.peerFrame && !candidate.reactive && !pass.xWindow && nanLinkWide && !candidate.slot.resolveId &&
        !candidate.entry.ack && !candidate.entry.keptUntil && !pass.namedGuard && !pass.sparseOnly && dataQueue.depth &&
        returns.active(pass.host/1000) && returns.log.run==nanBulk.log.run &&
        flightBoot.depth.allowed()>=2 && nanLadder.probe>=kgp_bz::NanRoutePositions &&
        Trial::fits(candidate.size,candidate.end>now ? candidate.end-now : 0,pass.ampduSync) &&
        nanAmpdu.profile.wide && nanAmpdu.profile.matches(candidate.rate->caps) &&
        p.air.peers[candidate.track].routePlan(true).at(p.air.peers[candidate.track].timelineSlot(uint32_t(now),pass.host))==nan_block::Own &&
        nanAmpdu.ready(pass.host/1000);
    if (candidate.aggregate) {
        // Leave extras queued for the second descriptor. Its
        // single packet fits even with the bundle sizing overhead.
        choice.bundleExtras=0;
        candidate.airSize=candidate.size;
        choice.trainPacketLimit=1;
        choice.bundleLimit=Trial::maxFrame-Bundle::headerBytes+Bundle::subframeHeader;
        choice.trainLongBody=0;
    }
}

/* Fits the frame before the end of its window, the data fence and our next sync frame,
 * with one retry. A bundle that does not fit gives way to its first packet alone. Returns
 * false, with the cause counted, when even that has no room. */
bool ItlIwx::fitCandidateBeforeFence(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataWalk &walk, DataFrameChoice &choice, DataCandidate &candidate)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    candidate.uncut = candidate.end;
    bool noRoom = false, leadShort = false; // The lead kept for the count.
    bool beforeSync = false; // The sync frame of ours, not the window, bounds this frame.
    for (;;) {
        // A frame of the device's choice is bounded at 6 Mbit/s.
        choice.cost = {2,2*peerQueue.deviceBound(candidate.peerFrame && !choice.bundleExtras,candidate.airSize,candidate.rate->bound(candidate.airSize))};
        // On the route by its named rate, where that is longer.
        choice.cost.us = 2*nanRouteBound(candidate.peerFrame,candidate.airSize,choice.cost.us/2);
        // Allow one retry and keep one millisecond clear at the slot boundary.
        candidate.end = dataFenceEndFor(candidate,now,pass,choice.cost.us);
        // Under the guard by the named rate a frame of the route has its fence
        // end a guard before our sync frame, and no other frame leaves.
        if (pass.namedGuard) {
            const uint64_t syncEnd = now+pass.syncDueUs-pass.extraSyncUs;
            beforeSync = !candidate.peerFrame || candidate.uncut > syncEnd;
            if (!candidate.peerFrame) candidate.end = 0;
            else if (candidate.end && candidate.uncut > syncEnd) candidate.end = fenceEndInWindow(now,syncEnd,choice.cost.us);
        }
        // Room between dispatch and the flush deadline, here and in a fence no window end cuts.
        const uint64_t fenceCost = uint64_t(flushMarginUs)+choice.cost.us;
        leadShort = candidate.end && !arm.owner.enoughLead(TxOwner::Data,candidate.end,now);
        noRoom = !candidate.end || leadShort ||
            !arm.owner.completionRoom(TxOwner::Data,candidate.end > fenceCost ? candidate.end-fenceCost : 0,now,
                                    dataFenceUs > fenceCost ? dataFenceUs-fenceCost : 0);
        if (!noRoom || !choice.bundleExtras) break;
        // The window does not hold the bundle: the first packet goes alone, if it fits.
        choice.bundleExtras = 0;
        candidate.airSize = candidate.size;
        ++dataBundling.single;
    }
    if (noRoom) {
        if (candidate.peerFrame) nanBlock.visits.stop(nanBlock.log,uint32_t(now),
            candidate.windowClosed ? nan_block::Lease : beforeSync ? nan_block::Sync : nan_block::Late);
        // Why, with the radio on 44.
        if (candidate.unicastDest && arm.coverageTrial.coverage.up)
            dataSegments.noRoomFor(candidate.windowClosed,candidate.closedBy,!candidate.end,leadShort);
        if (beforeSync && KGP_IDLE_OURS(candidate.slot.raw)) txIdleSaw(IdleGuard,candidate.entry.at,pass.host);
        if (KGP_IDLE_OURS(candidate.slot.raw)) txIdleSaw(IdleNoRoom,candidate.entry.at,pass.host);
        if (beforeSync) ++namedGuardBy[candidate.peerFrame ? 2 : 3];
        walk.passed.pass(candidate.slot.raw,candidate.entry.ack || candidate.entry.keptUntil,AWDL_PART_DATA_ORDER_BY_DESTINATION,awdl_data::PassedOver::NoRoom,candidate.slot.body.size);
        candidate.slot.busy = dataQueue.push(candidate.entry);
        return false;
    }
    return true;
}

/* Plans how many frames the unit has: a train of frames for the route, two for an
 * aggregate, otherwise one, and counts why a frame of the route leaves alone. */
void ItlIwx::planCandidateTrain(uint64_t now, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    using Trial=nan_ampdu::Trial;
    /* A frame of the route that carries several packets may be followed by
     * further frames for the same peer at the same named rate, given
     * to the device together, as many as the watch allows and as end, with one retry
     * each, before the fence this frame alone would have: the window's end, and the stop
     * before our sync frame. Every further frame is taken to be as long as the longest
     * this step allows. A frame the reservation cannot hold is counted. Not while the
     * ladder tries a rate: that frame leaves alone. */
    choice.trainFrames = 1;
    if (candidate.peerFrame && !candidate.reactive && choice.bundleExtras && !candidate.entry.ack && !candidate.entry.keptUntil && flightBoot.depth.allowed() > 1 &&
        nanLadder.probe >= kgp_bz::NanRoutePositions) {
        const unsigned fullAir = 26+choice.bundleLimit;
        Charge more{2,2*peerQueue.deviceBound(false,fullAir,candidate.rate->bound(fullAir))};
        more.us = 2*nanRouteBound(candidate.peerFrame,fullAir,more.us/2);
        unsigned trainDepth = flightBoot.depth.allowed();
        // Reserve both units atomically. Keep one free ring entry, the retry allowance of
        // every MPDU, the X tail, the sync deadline and the early timer.
        const int qid = pass.xWindow ? arm.xTx.qid : arm.peerTx.qid;
        trainDepth = awdl_flight::Pipeline::limit(trainDepth,
            choice.bundleLimit > awdl_flight::SmallBytes ? arm.bodies.tallAreas : arm.bodies.areas,
            qid >= 0 ? unsigned(com.txq[qid].ring_count) : 0,nanRouteNamedUs(fullAir)!=0);
        for (; trainDepth > 1; --trainDepth) {
            const unsigned total = choice.cost.us+(trainDepth-1)*more.us;
            uint64_t endN = dataFenceEndFor(candidate,now,pass,total);
            if (pass.namedGuard) {
                const uint64_t syncEnd = now+pass.syncDueUs-pass.extraSyncUs;
                if (endN && candidate.uncut > syncEnd) endN = fenceEndInWindow(now,syncEnd,total);
            }
            const uint64_t fenceCostN = uint64_t(flushMarginUs)+total;
            if (!awdl_flight::Pipeline::fits(trainDepth,endN > now ? endN-now : 0,total,flushMarginUs,flushFallbackUs))
                endN = 0;
            if (endN && arm.owner.enoughLead(TxOwner::Data,endN,now) &&
                arm.owner.completionRoom(TxOwner::Data,endN > fenceCostN ? endN-fenceCostN : 0,now,
                                       dataFenceUs > fenceCostN ? dataFenceUs-fenceCostN : 0)) {
                choice.cost.us = total;
                candidate.end = endN;
                break;
            }
            ++flightBoot.heldBack;
        }
        choice.trainFrames = trainDepth;
        if (trainDepth == 1) ++flightBoot.one[FlightBoot::OneFit];
    }
    else if (candidate.aggregate) {
        // Charge two MPDUs at the firmware floor, one retry each.
        choice.cost={4,Trial::charge()};
        choice.trainFrames=2;
        candidate.end=now+Trial::fenceUs;
    }
    else if (candidate.peerFrame && !candidate.reactive) // Why this frame of the route leaves alone.
        ++flightBoot.one[!choice.bundleExtras ? FlightBoot::OneSingle : candidate.entry.ack || candidate.entry.keptUntil ? FlightBoot::OneAck :
                         flightBoot.depth.allowed() <= 1 ? FlightBoot::OneDepth : FlightBoot::OneProbe];
}

/* Charges the data budget, and for a reply the reply budget. Returns false when a budget
 * is full: the packet waits in its queue and those behind it keep their order. */
bool ItlIwx::chargeDataBudget(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataWalk &walk, DataFrameChoice &choice, DataCandidate &candidate)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    // Charge the data budget for the longest time this frame's fence can stay open
    // (DataBudget: the limit of a second and the limit while nothing is acknowledged).
    // A completion in time gives the unused part back.
    choice.reserveUs = openFenceUs(now,candidate.end,choice.cost.us,TxOwner::heldLimitUs);
    // While the route stands at a named rate the second's limit is the part's
    // (AwdlParts.hpp). One ledger serves every frame, so a frame beside the route is
    // judged by the same limit and does not wait behind the route's air. The
    // unacknowledged limit stays.
    const auto budgetLimit = dataBudget.refusal(pass.host/1000,choice.reserveUs,
        nanRouteNamedUs(0) ? KGP_BE200_ROUTE_SECOND_MS*1000u : DataBudget::secondLimitUs);
    const auto limit = budgetLimit;
    if (limit != BudgetOk) {
        // A full budget delays the frame in its queue. The age limit of the queue still
        // bounds the wait, so a budget that never frees cannot hold a frame for good.
        if (!candidate.slot.budgetSince) {
            candidate.slot.budgetSince = pass.host;
            if (!candidate.slot.budgetCounted) ++dataStats.budgets[limit];
        }
        const auto &waiting = p.dataPeers.peers[candidate.slot.queuePeer%32];
        dataStats.budgetDeferred(candidate.track,candidate.slot.queuePeer && waiting.token == candidate.slot.queuePeer ? waiting.queued : 0,
                                 dataQueue.depth+1);
        choice.budgetFull = true;
        if (KGP_IDLE_OURS(candidate.slot.raw)) txIdleSaw(IdleBudget,candidate.entry.at,pass.host);
        walk.passed.pass(candidate.slot.raw,candidate.entry.ack || candidate.entry.keptUntil,AWDL_PART_DATA_ORDER_BY_DESTINATION,awdl_data::PassedOver::Budget,candidate.slot.body.size);
        candidate.slot.busy = dataQueue.push(candidate.entry);
        return false;
    }
    if (candidate.slot.budgetSince) {
        dataStats.budgetWaited(candidate.track,pass.host > candidate.slot.budgetSince ? pass.host-candidate.slot.budgetSince : 0,!candidate.slot.budgetCounted);
        candidate.slot.budgetCounted = true;
        candidate.slot.budgetSince = 0;
    }
    if (candidate.reactive) {
        auto &budget = arm.coverageTrial.budget;
        if (!budget.allowsReply(pass.host/1000,unsigned(candidate.end-now))) {
            ++dataStats.reactiveDeferred;
            if (KGP_IDLE_OURS(candidate.slot.raw)) txIdleSaw(IdleReply,candidate.entry.at,pass.host);
            walk.passed.pass(candidate.slot.raw,candidate.entry.ack || candidate.entry.keptUntil,AWDL_PART_DATA_ORDER_BY_DESTINATION,awdl_data::PassedOver::Reply,candidate.slot.body.size);
            candidate.slot.busy = dataQueue.push(candidate.entry);
            return false;
        }
    }
    return true;
}

/* Builds the frame in arm.frame and takes its body area, with the packets that ride with
 * it. Returns false when the frame cannot be built; the packet is then dropped, or put
 * back when no area is free. */
bool ItlIwx::buildChosenFrame(awdl_peer::Input &p, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    choice.sequence = candidate.slot.form == Encapsulated ? nullptr : dataSequences.find(candidate.slot.raw);
    if (candidate.slot.form != Encapsulated && !choice.sequence) {
        countDroppedDataPacket(p,candidate.slot,pass.host,false);
        candidate.slot.dequeued(p,pass.host);
        releaseIntakeCharge(candidate.entry);
        dataStats.keptAckEnded(candidate.entry.keptUntil,TxStats::AckKeptOther);
        dataStats.drop(SequenceFull,candidate.slot.peerSending);
        return false;
    }
    choice.ready = encode(candidate.slot.raw,candidate.slot.form,candidate.slot.body,privateRx.vif,p.configBssid,
                   choice.sequence ? choice.sequence->next : 0,arm.totalAttempts(),arm.frame,llwStream);
    if (!choice.ready) {
        countDroppedDataPacket(p,candidate.slot,pass.host,false);
        candidate.slot.dequeued(p,pass.host);
        releaseIntakeCharge(candidate.entry);
        dataStats.keptAckEnded(candidate.entry.keptUntil,TxStats::AckKeptOther);
        dataStats.drop(Size,candidate.slot.peerSending);
        return false;
    }
    /* The frame being built has its body area from here on, and its packets lie with
     * that area. The area is given back below if the frame is not published. No area
     * free: this pass chooses nothing. */
    if (dataArea >= 0) { dataBundles[dataArea].clear(); arm.bodies.unsent(dataArea); }
    dataArea = arm.bodies.take(choice.bundleExtras && candidate.airSize-26 > awdl_flight::SmallBytes);
    if (dataArea < 0) {
        choice.ready = false;
        candidate.slot.busy = dataQueue.push(candidate.entry);
        return false;
    }
    markCongestionOnHead(candidate.entry,pass.host,arm.frame);
    auto &dataBundle = dataBundles[dataArea];
    dataBundle.clear();
    if (choice.bundleExtras) {
        // Each further packet takes the next data sequence number, as it would alone.
        // A packet in the AWDL form carries the number the stack gave it.
        bool built = (choice.sequence || candidate.slot.form == Encapsulated) && dataBundle.add(arm.frame,candidate.entry.packet,choice.bundleLimit,candidate.entry.at);
        for (unsigned i=0; built && i<choice.bundleExtras; ++i) {
            dataSlots[dataBundleExtra[i]].ce = false;
            const auto &more = dataSlots[dataBundleExtra[i]];
            built = more.form == candidate.slot.form &&
                encode(more.raw,more.form,more.body,privateRx.vif,p.configBssid,
                       choice.sequence ? uint16_t(choice.sequence->next+1+i) : uint16_t(0),arm.totalAttempts(),dataBundlePacket,llwStream) &&
                dataBundle.add(dataBundlePacket,dataBundleExtra[i],choice.bundleLimit,dataBundleExtraAt[i]);
        }
        if (!built || dataBundle.count != choice.bundleExtras+1) {
            // The first packet goes alone, charged as the bundle would have been.
            dataBundle.clear();
            ++dataBundling.single;
        }
    }
    // Keep the FIFO walk independent of origin.
    auto &batch = replayOrigin[dataArea];
    batch = {};
    batch.add(candidate.slot.origin);
    for (unsigned i=1; i<dataBundle.count; ++i) batch.add(dataSlots[dataBundleExtra[i-1]].origin);
    return true;
}

/* Notes the built frame as this pass's choice: how it leaves, its window, and what the
 * completion needs to know about it. */
void ItlIwx::recordChosenFrame(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate)
{
    using namespace awdl_data;
    const auto &dataBundle = dataBundles[dataArea]; // The bundle built with the frame.
    choice.entry = candidate.entry;
    choice.toPeer = candidate.peerFrame;
    choice.toX = candidate.peerFrame && nanX.room(uint32_t(now),pass.host/1000);
    if (pass.namedGuard) ++namedGuardBy[1]; // A frame chosen inside the older guard.
    choice.longFrame = candidate.longBody && candidate.peerFrame && dataBundle.count > 1;
    choice.peerGate = candidate.gate;
    // A packet sent again is one packet sent once in the per-packet counts.
    dataResent = AWDL_PART_PEER_QUEUE && candidate.slot.viaSync;
    dataNotHeard = candidate.notHeard && candidate.peerFrame;
    dataIntoSlotUs = candidate.track < multicastTrack ? p.air.peers[candidate.track].intoSlot(uint32_t(now)) : 0;
    dataSelectedNs = pass.host;
    dataReservedSlot = candidate.entry.packet;
    dataQueue.reservedBytes = candidate.entry.bytes;
    candidate.slot.busy = true; // Reserve this slot across the final publication check.
    choice.track = dataTrack = candidate.track;
    if (AWDL_PART_SPARSE_SLOT) { // Which rule chose this frame.
        using S = awdl_data::SparseSlots;
        if (candidate.track < multicastTrack) {
            if (S::sparse(p.air.peers[candidate.track].a.channelMask)) ++dataSparse.counts[S::UnicastChosen];
        } else if (candidate.unicastDest) ++dataSparse.counts[S::UnknownChosen];
        else if (S::sparse(p.air.master.a.channelMask)) {
            ++dataSparse.counts[S::GroupChosen];
            if (!p.air.master.window(uint32_t(now),pass.host,false)) ++dataSparse.counts[S::GroupWholeSlot];
        }
    }
    if (candidate.track != multicastTrack) {
        const auto heard = p.air.peers[candidate.track].heardNs();
        peerHeardAgoNs = pass.host > heard ? pass.host-heard : 0;
    }
    dataRate = candidate.rate->selected();
    dataPlanSince = (candidate.track == multicastTrack ? p.air.master : p.air.peers[candidate.track]).planSince;
    dataRevision = candidate.entry.revision;
    dataExpiryNs = dataQueue.deadline(candidate.entry);
    dataReactive = candidate.reactive;
    replyReserveUs = candidate.reactive ? unsigned(candidate.end-now) : 0;
    nanAmpdu.selected=candidate.aggregate;
    dataFenceEnd = candidate.end;
    choice.windowEnd = candidate.uncut > 1000 ? candidate.uncut-1000 : 0;
    choice.window = {now,candidate.end,1024,now+1024,candidate.end-flushMarginUs-choice.cost.us};
}

/* Walks the queue for the one frame this pass gives to the device: the first packet whose
 * destination has a window now, with room before the fence and in the budget, built into
 * a body area together with the packets that may ride with it. A packet that cannot leave
 * now keeps its place; one that can never leave is dropped and counted. */
void ItlIwx::chooseDataFrame(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataFrameChoice &choice)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    arm.owner.beginDrain(pass.host,dataQueue.depth != 0);
    if (arm.owner.drainSinceNs && dataQueue.depth) txIdleSaw(IdleDrain,dataQueue.at(0).at,pass.host);
    if (arm.owner.drainSinceNs) return;
    if (dataQueue.kept)
    // An acknowledgement that waited for this window leaves before anything else.
    for (unsigned i=1; i<dataQueue.depth; ++i)
        if (dataQueue.at(i).keptUntil && !dataQueue.at(0).keptUntil) { dataQueue.promote(i); break; }
    DataWalk walk;
    unsigned walkLeft = dataQueue.depth;
    for (; walkLeft && !choice.ready; --walkLeft) {
        const auto popped = dataQueue.pop();
        DataCandidate candidate{popped,dataSlots[popped.packet]};
        candidate.slot.busy = false;
        candidate.slot.history.lastServiceNs = pass.host > candidate.entry.at ? pass.host : candidate.entry.at;
        if (!candidateStillWanted(p,pass,choice,candidate)) continue;
        openCandidateWindow(p,now,pass,candidate);
        if (!candidateMayLeaveNow(p,now,pass,walk,candidate)) continue;
        growCandidateBundle(p,now,pass,choice,candidate);
        if (!fitCandidateBeforeFence(p,now,pass,walk,choice,candidate)) continue;
        planCandidateTrain(now,pass,choice,candidate);
        if (!chargeDataBudget(p,now,pass,walk,choice,candidate)) continue;
        if (!buildChosenFrame(p,pass,choice,candidate)) continue;
        recordChosenFrame(p,now,pass,choice,candidate);
    }
    // The packets not looked at pass to the tail as well, so those left waiting before the
    // chosen frame stay ahead of them. Taking the first packet leaves the rest in order already.
    if (walkLeft == dataQueue.depth) walkLeft = 0;
    if (AWDL_PART_DATA_WALK_KEEPS_ORDER && choice.ready)
        for (; walkLeft; --walkLeft) dataQueue.push(dataQueue.pop());
}

/* Reserves the owner for the chosen frame and publishes it. A refusal puts the packet back
 * in the queue or drops it, by its cause, and trips the arm with the owner's reason. */
bool ItlIwx::submitDataFrame(uint64_t now, const DataPass &pass, DataFrameChoice &choice, Token &token)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    const int builtArea = dataArea;
    auto &dataBundle = dataBundles[builtArea];
    // Queue inspection precedes submission. Use a fresh dispatch timestamp within
    // the original reservation, with the original sync and publication ceilings.
    uint64_t dispatch = 0;
    const auto clockRead = iwx_boot_time_ns();
    const bool clock = readExtendedGP2(now,dispatch);
    dataStats.cycle[CycleClock].add(iwx_boot_time_ns()-clockRead);
    dataRefusal = LeaseChanged;
    arm.unit.planned = uint8_t(choice.trainFrames); // The unit the first publication begins.
    ++flightBoot.planned[choice.trainFrames <= awdl_flight::AreasMost ? choice.trainFrames : awdl_flight::AreasMost];
    dataPending = clock && arm.owner.reserve(choice.window,dispatch,choice.cost,token,false,true,
        choice.toX ? unsigned(arm.xTx.qid) :
        choice.toPeer && arm.peerTx.qid >= 0 ? unsigned(arm.peerTx.qid) : TxOwner::noRoute);
    if (dataPending) dataBudget.reserve(iwx_boot_time_ns()/1000,choice.reserveUs);
    arm.owner.noteWindowEnd(dataPending ? choice.windowEnd : 0);
    const bool submitted = dataPending && arm.owner.submit(token,dispatch,[&](uint64_t stamp) {
        // Data has no embedded sync timestamp. Spend its admitted 1 TU
        // preparation slack, still checked at the doorbell against the fence.
        return publishTxFrame(token,choice.window.dispatchEnd,stamp,{},0);
    });
    if (submitted) return true;
    nanAmpdu.selected=false;
    nameDataRefusal(now,choice,clock,dispatch);
    const auto failedAt = iwx_boot_time_ns();
    dataPending = false;
    // The further packets of a bundle never left the queue.
    dataBundle.clear();
    // Nor was the area ever the device's.
    if (dataArea >= 0) { arm.bodies.unsent(dataArea); dataArea = -1; }
    withPeer([&](auto &peer) { putBackRefusedPacket(peer,pass,choice,failedAt); });
    tripArm(arm.owner.reason());
    return false;
}

/* Why the owner or the publication refused the frame, kept in dataRefusal. A reservation
 * that stood gives its budget back. The refusal ends a visit to the peer, by its cause. */
void ItlIwx::nameDataRefusal(uint64_t now, const DataFrameChoice &choice, bool clock, uint64_t dispatch)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    if (!dataPending) {
        if (arm.owner.fence.pending) dataRefusal = PendingFence;
        else if (!clock || dispatch < now || dispatch-now > choice.window.slack()) dataRefusal = Deadline;
        else dataRefusal = BusyOwner;
    } else {
        dataBudget.cancel();
        if (arm.owner.shortPublication) dataRefusal = ShortPublication;
    }
    if (choice.toPeer) nanBlock.visits.stop(nanBlock.log,uint32_t(now),
        dataRefusal==PendingFence ? nan_block::Fence : dataRefusal==LeaseChanged ? nan_block::Lease :
        dataRefusal==Deadline || dataRefusal==ShortPublication ? nan_block::Late : nan_block::Publish);
}

/* Two newer acknowledgements of the same flow may wait behind the reserved one, queued
 * while it was published. Returns true when they supersede the reserved copy. If an older
 * copy is queued instead, that one is dropped and the reserved copy stays. */
bool ItlIwx::newerAcksSupersede(awdl_peer::Input &peer, const DataEntry &selected, uint64_t failedAt)
{
    using namespace awdl_data;
    const auto &reserved = dataSlots[selected.packet];
    unsigned matching = 0, oldest = dataQueue.depth;
    for (unsigned i=0; i<dataQueue.depth; ++i) {
        const auto &entry = dataQueue.at(i);
        const auto &waiting = dataSlots[entry.packet];
        if (memcmp(reserved.raw,waiting.raw,6) || !reserved.flow.matches(waiting.flow)) continue;
        ++matching;
        if (entry.at < selected.at && (oldest == dataQueue.depth ||
            entry.at < dataQueue.at(oldest).at)) oldest = i;
    }
    if (matching < 2) return false;
    // With no older copy queued the reserved one is the oldest: the two newer ones supersede it.
    if (oldest == dataQueue.depth) return true;
    const auto removed = dataQueue.remove(oldest);
    auto &victim = dataSlots[removed.packet];
    victim.busy = false;
    victim.dequeued(peer,failedAt);
    releaseIntakeCharge(removed);
    dataStats.keptAckEnded(removed.keptUntil,TxStats::AckKeptSuperseded);
    dataStats.drop(SupersededAck,victim.peerSending);
    return false;
}

/* The chosen packet after a refused publication: back into the queue when the refusal was
 * one of timing or of a changed lease and the packet has not expired, otherwise dropped
 * and counted by its cause. */
void ItlIwx::putBackRefusedPacket(awdl_peer::Input &peer, const DataPass &pass, DataFrameChoice &choice, uint64_t failedAt)
{
    using namespace awdl_data;
    dataQueue.reservedBytes = 0;
    carryEntryAcrossRootEdge(peer,dataSlots[choice.entry.packet],choice.entry);
    // A service that came too late for the last acknowledgement of a flow gives it
    // its one bounded wait, as a missing window does.
    if ((dataRefusal == ShortPublication || dataRefusal == Deadline) &&
        dataQueue.expired(choice.entry,failedAt)) keepNewestAckForWindow(choice.entry,failedAt);
    bool defer = (dataRefusal == ShortPublication || dataRefusal == Deadline ||
        (choice.entry.group && dataRefusal == LeaseChanged) ||
        (choice.entry.rootSince && dataRefusal == LeaseChanged)) && !dataQueue.expired(choice.entry,failedAt);
    ++dataStats.publication[dataRefusal];
    // By the step of the hand-over that refused, and within the lease by the check.
    if (dataRefusal == LeaseChanged) {
        const unsigned refusedStep = dataLeaseStep == unsigned(RootBlock::Lease) && dataLeaseSub ? 16u+dataLeaseSub : dataLeaseStep;
        ++leaseBy[refusedStep < LeaseSteps ? refusedStep : LeaseSteps-1];
    }
    if (dataRefusal == Deadline) dataStats.waits[PublicationTime].add(failedAt-pass.host);
    // Enqueues may run during publication. Only two newer queued ACKs can
    // supersede the reserved copy when its publication is deferred.
    const bool superseded = defer && choice.entry.ack && newerAcksSupersede(peer,choice.entry,failedAt);
    if (superseded) defer = false;
    dataSlots[choice.entry.packet].busy = defer &&
        dataQueue.push(choice.entry);
    if (!dataSlots[choice.entry.packet].busy) {
        countDroppedDataPacket(peer,dataSlots[choice.entry.packet],failedAt,dataQueue.expired(choice.entry,failedAt));
        dataSlots[choice.entry.packet].dequeued(peer,failedAt);
        releaseIntakeCharge(choice.entry);
        if (dataQueue.expired(choice.entry,failedAt)) {
            ++dataStats.expired[ServicePending];
            dataStats.waits[ServiceTime].add(failedAt-pass.host);
            dataStats.keptAckEnded(choice.entry.keptUntil,TxStats::AckKeptExpired);
            dataStats.expire(choice.entry.ack,choice.entry.rootSince,dataSlots[choice.entry.packet].peerSending);
        } else {
            dataStats.keptAckEnded(choice.entry.keptUntil,superseded ? TxStats::AckKeptSuperseded : TxStats::AckKeptOther);
            dataStats.drop(superseded ? SupersededAck : Publication,dataSlots[choice.entry.packet].peerSending);
        }
    }
}

/* The frame is with the device: its packets leave the queue, parked with the frame's area
 * where the peer queue keeps their copies. */
void ItlIwx::settleSentPackets(const DataFrameChoice &choice, int builtArea)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    auto &dataBundle = dataBundles[builtArea];
    withPeer([&](auto &peer) {
        if (choice.entry.ack) {
            const auto age = arm.coverageTrial.txStartedNs-choice.entry.at;
            ++dataStats.ackAge[age < 16000000 ? 0 : age < 64000000 ? 1 : 2];
            dataStats.keptAckSent(choice.entry.keptUntil,choice.entry.at,arm.coverageTrial.txStartedNs);
        }
        recordDataPublished(peer,choice.entry,arm.coverageTrial.txStartedNs);
        dataSlots[choice.entry.packet].dequeued(peer,iwx_boot_time_ns());
        dataSlots[choice.entry.packet].busy = false;
        dataQueue.reservedBytes = 0;
        // The packets of a frame on the peer queue keep their copies until the frame ends.
        const bool park = AWDL_PART_PEER_QUEUE && AWDL_PART_PEER_QUEUE_MOVE_HELD && choice.toPeer;
        auto &peerParked = peerParkedBy[builtArea]; // Parked with the frame's area.
        if (park) {
            releaseParkedPackets(builtArea);
            dataSlots[choice.entry.packet].busy = true;
            peerParked.entries[peerParked.count++] = choice.entry;
        }
        else releaseIntakeCharge(choice.entry);
        if (AWDL_PART_PEER_QUEUE && dataSlots[choice.entry.packet].viaSync) ++peerQueue.resent;
        dataSegments.sent(dataSlots[choice.entry.packet].segment);
        dataSegments.left(dataSlots[choice.entry.packet].ordinal,dataSlots[choice.entry.packet].flow.protocol != 0,
                          dataSlots[choice.entry.packet].viaSync);
        // The frame is with the device: the further packets of a bundle leave the queue now,
        // each as a packet that was sent. One that is no longer queued is only counted.
        for (unsigned i=1; i<dataBundle.count; ++i) {
            unsigned offset = 0;
            // The slot and the time it was queued name the packet: a slot given to a new
            // packet while the frame was published is not the one that was sent.
            while (offset < dataQueue.depth && (dataQueue.at(offset).packet != dataBundle.packets[i] ||
                                                dataQueue.at(offset).at != dataBundle.queuedAt[i])) ++offset;
            if (offset == dataQueue.depth) { ++dataBundling.missing; continue; }
            const auto sentWith = dataQueue.remove(offset);
            auto &more = dataSlots[sentWith.packet];
            more.budgetSince = 0;
            dataSegments.sent(more.segment);
            dataSegments.left(more.ordinal,more.flow.protocol != 0,more.viaSync);
            recordDataPublished(peer,sentWith,arm.coverageTrial.txStartedNs);
            more.dequeued(peer,iwx_boot_time_ns());
            more.busy = false;
            if (park && peerParked.count < nitems(peerParked.entries)) {
                more.busy = true;
                peerParked.entries[peerParked.count++] = sentWith;
            }
            else releaseIntakeCharge(sentWith);
        }
    });
}

/* The counts of a frame given to the device: segments, bundle and long-probe sizes, the
 * peer queue's pauses, the cycle times and the airtime used in the window. */
void ItlIwx::countSentFrame(uint64_t now, const DataPass &pass, const DataFrameChoice &choice, int builtArea)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    auto &dataBundle = dataBundles[builtArea];
    dataSegments.depth(dataQueue.depth);
    dataSegments.dataSent(now,arm.coverageTrial.coverage.start);
    if (!(arm.frame.bytes[4]&1)) dataSegments.edgeSent(now,arm.coverageTrial.coverage.start);
    if (dataBundle.count > 1) {
        if (choice.sequence) choice.sequence->next = uint16_t(choice.sequence->next+dataBundle.count-1);
        // A long-probe frame is the peer queue's, not a bundle of the steps.
        if (choice.longFrame) peerQueue.longPlaced(dataBundle.size-Bundle::headerBytes);
        if (choice.longFrame) arm.flights[builtArea].longBody = dataBundle.size-Bundle::headerBytes; // With the frame's record.
        else dataBundling.sent(dataBundle.count,dataBundle.size);
        // A frame of three or four packets within the body of two.
        if (choice.longFrame && dataBundle.count > 2 && dataBundle.size-Bundle::headerBytes <= peerQueue.longBodyCap) ++peerQueue.longMany;
        if (choice.longFrame && dataBundle.count > 4) ++peerQueue.longEight;
    }
    // The data peer is the destination of the unicast data given to the device last.
    if (AWDL_PART_PEER_QUEUE && !(arm.frame.bytes[4]&1)) {
        using PQ = awdl_peerq::State;
        if (choice.toPeer) {
            {   // The pause since the last frame's end, by whether a packet waited.
                const uint64_t nowNs = iwx_boot_time_ns(), endNs = txIdleEndNs, at = choice.entry.at;
                if (endNs && nowNs > endNs && nowNs-endNs < 2000000000ull) {
                    const uint64_t empty = at > endNs ? (at < nowNs ? at : nowNs)-endNs : 0, waited = nowNs-endNs-empty;
                    txIdle[0] += empty; txIdle[3] += waited;
                    if (empty >= 20000000ull) { ++txIdle[1]; txIdle[2] += empty; }
                    if (waited >= 20000000ull) { ++txIdle[4]; txIdle[5] += waited; }
                    // The rest of the wait, after the walk last said why, was a wait for a walk
                    // to reach it.
                    txIdleSaw(IdleNotReached,at,nowNs);
                    if (waited >= 10000000ull && waited < 40000000ull) { // By the cause that took most of it.
                        unsigned most = 0;
                        for (unsigned i = 1; i < IdleWhys; ++i) if (txIdleOpen[i] > txIdleOpen[most]) most = i;
                        using FB = FlightBoot;
                        const unsigned kind = most == IdleNoRoom ? FB::GapFence : most == IdleNotReached ? FB::GapNoWalk :
                            most == IdleGuard ? FB::GapSync : FB::GapOther;
                        ++flightBoot.gaps[kind]; flightBoot.gapNs[kind] += waited;
                    }
                    txIdleTake(); // The causes of a wait that a frame of the route ended.
                }
                txIdleDrop();
            }
            ++peerQueue.counts[PQ::Sent];
            peerQueue.framePublished(iwx_boot_time_ns());
        } else if (peerQueue.havePeer && !memcmp(peerQueue.dataPeer,arm.frame.bytes+4,6)) {
            ++peerQueue.counts[PQ::Fallback];
            if (peerQueue.carries(arm.frame.bytes+4)) peerQueue.keptOnSync(choice.peerGate);
        }
        // The rate guard of the presence measures a new data peer anew.
        if (peerQueue.notePeer(arm.frame.bytes+4,iwx_boot_time_ns())) arm.coverageTrial.channelSwitch.presence.peerChanged();
    }
    if (pass.guardLifted) ++dataStats.syncGuardLifted;
    if (pass.liftedByPeriod) ++dataStats.syncGuardLiftedByPeriod;
    {
        // Split the cycle when this frame follows the last one without a pause between them.
        const auto doorbell = iwx_boot_time_ns();
        auto &cycle = dataCycle;
        // Otherwise the pause since the last frame of this session.
        const bool gapAcked = dataGap.acked;
        const uint64_t gap = dataGap.before(doorbell,arm.coverageTrial.coverage.start,
                                            arm.coverageTrial.coverage.up && privateRx.session == 2);
        if (pass.chained && cycle.flushedNs && cycle.doorbellNs && pass.host >= cycle.flushedNs) {
            dataStats.cycle[CycleService].add(pass.host-cycle.flushedNs);
            dataStats.cycle[CyclePublish].add(doorbell-pass.host);
            dataStats.cycle[CycleWhole].add(doorbell-cycle.doorbellNs);
        } else if (gap) dataStats.cycle[gapAcked ? CycleGap : CycleGapUnacked].add(gap);
        cycle = {doorbell,0,0,false};
    }
    if (choice.sequence) ++choice.sequence->next;
    ++dataWindows[choice.track].frames;
    dataWindows[choice.track].used += duration(dataRate,dataBundle.count > 1 ? dataBundle.size : unsigned(arm.frame.size));
    dataStats.dispatch(iwx_boot_time_ns(),choice.track == multicastTrack,dataRate);
    if (arm.mode == Mode::Follower && arm.coverageTrial.channelSwitch.linked)
        ++arm.coverageTrial.channelSwitch.counters.sent[awdl_switch::Counters::FollowerData];
    if (choice.track != multicastTrack && arm.coverageTrial.channelSwitch.linked)
        arm.coverageTrial.channelSwitch.counters.sentToPeer(peerHeardAgoNs);
    if (arm.mode == Mode::Root)
        withPeer([&](auto &peer) {
            using Role = awdl_peer::Input::FamilyRootRole;
            ++peer.familyRoot.txFrames[choice.track == multicastTrack ? Role::GroupData : Role::UnicastData];
        });
}

/* Gives the further frames of a train to the device. The first frame is with the device and its packets
 * have left the queue. Each further frame takes the next packets
 * for the same destination from the queue, in their order, into an area and a bundle of
 * its own; it is published under the same token and the same fence; then its packets leave
 * the queue and are parked with its area. Whatever stops a further frame (no packet, no
 * area, the frame not built, the publication refused) ends the train there: the frames
 * given stay as they are, and the packets not given stay in the queue. */
void ItlIwx::sendTrainFollowers(uint64_t now, const DataFrameChoice &choice, const Token &token)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    unsigned stop = TrainStop::Whole;
    uint8_t dest[6];
    memcpy(dest,arm.frame.bytes+4,6);
    const auto form = dataSlots[choice.entry.packet].form;
    while (arm.unit.given < choice.trainFrames && stop == TrainStop::Whole) {
        TrainFrame frame;
        withPeer([&](auto &peer) { stop = buildTrainFrame(peer,choice,dest,form,frame); });
        if (stop != TrainStop::Whole) break;
        // The publication, under the unit's token and inside its fence.
        dataArea = frame.area;
        uint64_t stamp = 0;
        const bool stamped = readExtendedGP2(now,stamp);
        arm.trainFollow = true;
        const bool published = stamped && publishTxFrame(token,choice.window.dispatchEnd,stamp,{},0);
        arm.trainFollow = false;
        if (!published) {
            // The old single-frame check would now read the rejected candidate.
            if (arm.unit.given == 1) ++flightBoot.refusedSecond;
            dataBundles[frame.area].clear();
            if (dataArea >= 0) arm.bodies.unsent(dataArea);
            dataArea = -1;
            stop = TrainStop::NotPublished;
            break;
        }
        withPeer([&](auto &peer) { settleTrainFrame(peer,choice,frame); });
    }
    ++flightBoot.stops[stop];
    dataSegments.depth(dataQueue.depth);
}

/* Takes the next packets for the train's destination from the queue, in their order, and
 * builds one further frame of them in an area of its own. The packets stay queued until
 * the frame is published. Returns why no frame was built, or TrainStop::Whole. */
unsigned ItlIwx::buildTrainFrame(awdl_peer::Input &peer, const DataFrameChoice &choice, const uint8_t *dest, awdl_data::Form form, TrainFrame &frame)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    const auto pickedAt = iwx_boot_time_ns();
    const unsigned most = choice.trainPacketLimit && choice.trainPacketLimit < Bundle::maxPackets ? choice.trainPacketLimit : Bundle::maxPackets;
    const DataEntry *dataTrainHead = nullptr;
    for (unsigned i=0; i<dataQueue.depth && frame.count < most; ++i) {
        const auto &other = dataQueue.at(i);
        const auto &waiting = dataSlots[other.packet];
        if (memcmp(waiting.raw,dest,6)) continue;
        // A packet for this destination that cannot ride ends the frame: none overtakes it.
        if (waiting.resolveId) break;
        if (other.ack || other.keptUntil || waiting.form != form || dataQueue.expired(other,pickedAt)) break;
        if (!frame.count) dataTrainHead = &other;
        const unsigned size = 26+waiting.body.size+(waiting.form == Encapsulated ? 0 : 14);
        const unsigned next = Bundle::grown(frame.grown,size,choice.bundleLimit);
        if (!next) break;
        frame.grown = next;
        frame.picksAt[frame.count] = other.at;
        frame.picks[frame.count++] = other.packet;
    }
    if (!frame.count) return TrainStop::NoPacket;
    frame.area = arm.bodies.take(frame.grown > 26+awdl_flight::SmallBytes);
    if (frame.area < 0) return TrainStop::NoArea;
    auto &batch = replayOrigin[frame.area];
    batch = {};
    for (unsigned i=0; i<frame.count; ++i) batch.add(dataSlots[frame.picks[i]].origin);
    auto &bundle = dataBundles[frame.area];
    bundle.clear();
    bool built = choice.sequence || form == Encapsulated;
    for (unsigned i=0; built && i<frame.count; ++i) {
        const auto &more = dataSlots[frame.picks[i]];
        auto &into = i ? dataBundlePacket : arm.frame;
        built = more.form == form &&
            encode(more.raw,more.form,more.body,privateRx.vif,peer.configBssid,
                   choice.sequence ? uint16_t(choice.sequence->next+i) : uint16_t(0),arm.totalAttempts(),into,llwStream);
        if (built && !i) markCongestionOnHead(*dataTrainHead,pickedAt,into);
        else dataSlots[frame.picks[i]].ce = false;
        if (built && frame.count > 1) built = bundle.add(into,frame.picks[i],choice.bundleLimit,frame.picksAt[i]);
    }
    if (!built || (frame.count > 1 && bundle.count != frame.count)) {
        bundle.clear();
        arm.bodies.unsent(frame.area);
        frame.area = -1;
        return TrainStop::NotBuilt;
    }
    return TrainStop::Whole;
}

/* A further frame of the train is with the device: its packets leave the queue, parked
 * with the frame's area, and the frame is counted. */
void ItlIwx::settleTrainFrame(awdl_peer::Input &peer, const DataFrameChoice &choice, const TrainFrame &frame)
{
    using namespace awdl_data;
    auto &arm = activeTx;
    auto &bundle = dataBundles[frame.area];
    auto &parked = peerParkedBy[frame.area];
    releaseParkedPackets(frame.area);
    const auto leftAt = iwx_boot_time_ns();
    for (unsigned i=0; i<frame.count; ++i) {
        unsigned offset = 0;
        while (offset < dataQueue.depth && (dataQueue.at(offset).packet != frame.picks[i] ||
                                            dataQueue.at(offset).at != frame.picksAt[i])) ++offset;
        if (offset == dataQueue.depth) { ++dataBundling.missing; continue; }
        const auto sentWith = dataQueue.remove(offset);
        auto &more = dataSlots[sentWith.packet];
        more.budgetSince = 0;
        dataSegments.sent(more.segment);
        dataSegments.left(more.ordinal,more.flow.protocol != 0,more.viaSync);
        recordDataPublished(peer,sentWith,arm.coverageTrial.txStartedNs);
        more.dequeued(peer,leftAt);
        more.busy = false;
        if (AWDL_PART_PEER_QUEUE && AWDL_PART_PEER_QUEUE_MOVE_HELD && parked.count < nitems(parked.entries)) {
            more.busy = true;
            parked.entries[parked.count++] = sentWith;
        }
        else releaseIntakeCharge(sentWith);
    }
    if (choice.sequence) choice.sequence->next = uint16_t(choice.sequence->next+frame.count);
    const unsigned airBytes = frame.count > 1 ? bundle.size : unsigned(arm.frame.size);
    if (frame.count > 1) {
        if (choice.trainLongBody) {
            peerQueue.longPlaced(bundle.size-Bundle::headerBytes);
            arm.flights[frame.area].longBody = bundle.size-Bundle::headerBytes;
        } else dataBundling.sent(bundle.count,bundle.size);
    }
    ++peerQueue.counts[awdl_peerq::State::Sent];
    peerQueue.framePublished(leftAt);
    ++dataWindows[choice.track].frames;
    dataWindows[choice.track].used += duration(dataRate,airBytes);
    dataStats.dispatch(leftAt,false,dataRate);
}

/* Gives at most one unit of data to the device: one frame, or a train of frames for one
 * peer. unicastOnly: our sync frame is blocked or not due, so group data must wait. Unicast
 * data goes out by the destination's own window. Returns whether a frame was given. */
bool ItlIwx::sendAwdlData(uint64_t now, uint64_t nextSync, bool unicastOnly)
{
    if (!nanPlan.canBuild()) return false;
    DataPass pass{};
    pass.nextSync = nextSync;
    pass.unicastOnly = unicastOnly;
    if (!beginDataPass(now,pass)) return false;
    DataFrameChoice choice{};
    withPeer([&](auto &p) { chooseDataFrame(p,now,pass,choice); });
    if (!choice.ready) return false;
    // The area of the frame chosen above and its packets.
    const int builtArea = dataArea;
    Token token{};
    if (!submitDataFrame(now,pass,choice,token)) return false;
    settleSentPackets(choice,builtArea);
    countSentFrame(now,pass,choice,builtArea);
    auto &arm = activeTx;
    if (choice.trainFrames > 1 && choice.toPeer && arm.unit.given == 1) sendTrainFollowers(now,choice,token);
    arm.roleRows[arm.attempts] = {5,0,0,0};
    arm.rows[arm.attempts] = {0,now,choice.window.trimmedEnd+1000,1000,now,arm.owner.fence.dispatch,arm.totalAttempts()%4096};
    ++arm.attempts;
    const auto delay = choice.window.flushBy-arm.owner.fence.dispatch;
    if (activeTx.timerResult(txTimer->setTimeoutUS(unsigned(delay > flushFallbackUs ? delay-flushFallbackUs : 1))) != kIOReturnSuccess)
        endActiveArm(Trip::Flush);
    return true;
}
