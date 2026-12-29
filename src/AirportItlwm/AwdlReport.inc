// SPDX-License-Identifier: GPL-2.0
// The AWDL window report to the system's Wi-Fi family. Member functions of AirportItlwm,
// included by AirportAWDL.cpp.
// serviceReport() posts the start (message 41) and the end (message 43) of a window, for a
// master the driver follows or for its own window as root. withdrawReport() ends a report
// with message 46 or silently. takePassiveReport() settles a report before the passive RX
// identity is removed. observeReportRole() checks a role indication against the report.
// All posts into the family are gated and made by the peer-drain owner.

// Read the actual S on the announcing VIF only during a live trial.
bool AirportItlwm::reportSyncConsistent(LifecycleAwdlInterface *vif, bool *selfMaster)
{
    if (!vif || vif != fAWDLInterface || awdlStopping || (!selfMaster && vif != reportVif) ||
        awdlState != awdl::State::Up) return false;
    const auto *manager = reinterpret_cast<const uint8_t *>(peerManager(vif));
    // A repeated local 134 can also arrive just after the 46.
    if (selfMaster) *selfMaster = manager && manager[0x293c] == 1;
    return vif == reportVif && manager && awdl_prediction::u32(manager+0xcd4) == 2;
}

void AirportItlwm::observeReportRole(const void *descriptor, uint64_t entryGeneration)
{
    const auto *d = static_cast<const uint8_t *>(descriptor);
    auto *vif = fAWDLInterface;
    const uint8_t zero[6] = {};
    const bool localParent = vif && memcmp(vif->requestedAddress.octet, zero, 6) &&
        !(vif->requestedAddress.octet[0] & 1) && awdl_shadow::accept134(d, 24, vif->requestedAddress.octet, true);
    bool checkMaster = localParent && reportVif;
    if (localParent && !reportVif) {
        peerHal->withPeer([&](awdl_peer::Input &p) {
            checkMaster = p.report.evidence.withdrawn && awdl_report::needsStationFence(p.report.evidence.reason);
        });
    }
    bool selfMaster = false;
    const bool sync = reportSyncConsistent(vif, checkMaster ? &selfMaster : nullptr);
    peerHal->withPeer([&](awdl_peer::Input &p) {
        if (entryGeneration != p.generation) return;
        // The pinned internal ioctl ABI supplies a fixed 24-byte descriptor.
        if (p.txTrial) return;
        if (p.scanHold) return; // No role confirmation during a scan.
        if (selfMaster && localParent && p.txTrial && p.report.announced && !p.relock.heldReport)
            p.beginRelock(peerTimeNs(),awdl_tx::ModeCause::SelfHandover);
        if (p.relock.since || p.relock.heldReport) return;
        if (p.report.switchNs) return; // The old election cannot confirm or reject its successor.
        p.report.role(d, 24, p.follows() && peerHal->rxLifetime() && p.report.window.generation == unsigned(peerHal->privateRx.generation),
                      sync, peerTimeNs(), selfMaster);
    });
}

// This retained VIF is the sole destination of the corresponding withdrawal.
// Clear authority before entering the family, which can call stop or detach.
void AirportItlwm::withdrawReport()
{
    auto *vif = reportVif;
    if (!vif) return;
    ReportWithdrawal withdrawal{};
    withdrawal.vif = vif;
    if (peerHal) peerHal->withPeer([&](auto &p) { graceBeforeWithdrawal(p,withdrawal); });
    if (withdrawal.graceWakeUs) {
        awdl_peer::wakePeer(*peerHal,peerTimeNs(),unsigned(withdrawal.graceWakeUs));
        return;
    }
    if (peerHal && peerHal->activeTx.live
        && !withdrawal.passiveRetirement
        ) {
        // Retain the VIF until the retiring producer has both replies.
        if (peerHal->activeTx.live && peerHal->armTxPending()) {
            awdl_peer::wakePeer(*peerHal,peerTimeNs(),1000);
            return;
        }
    }
    // Only the owner can enter the family while a peer call sleeps.
    if (reportPosting || (peerThread && peerThread != current_thread())) {
        peerHal->withPeer([](awdl_peer::Input &p) { p.report.invalidate(awdl_report::WithdrawCause::Vif); });
        return;
    }
    // Preserve only an enable still present immediately before this lifetime's 46.
    withdrawal.current = vif == fAWDLInterface && !vif->retiring && !awdlStopping && rxSyncConfirmed &&
        awdlState == awdl::State::Up;
    withdrawal.manager = withdrawal.current && peerHal->rxLifetime() ?
        reinterpret_cast<const uint8_t *>(peerManager(vif)) : nullptr;
    reportVif = nullptr;
    peerHal->withPeer([&](awdl_peer::Input &p) { settleWithdrawal(p,withdrawal); });
    withdrawal.ownCall = !peerThread;
    if (withdrawal.ownCall) peerThread = current_thread();
    if (withdrawal.silent) postSilentClose(withdrawal);
    else postWithdrawal(withdrawal);
    vif->release();
    if (withdrawal.ownCall) finishPeerCalls();
}

/* After the station left 44 the withdrawal waits a grace for it to come back. Sets the
 * wake while the grace runs; once it is over, only an interface that is still current
 * and a station that did not return allow the 46. */
void AirportItlwm::graceBeforeWithdrawal(awdl_peer::Input &p, ReportWithdrawal &withdrawal)
{
    auto &report = p.report;
    withdrawal.passiveRetirement = report.passiveRetirement;
    if (!report.infraGraceDeadline) return;
    const auto now = peerTimeNs();
    const bool currentVif = withdrawal.vif == fAWDLInterface && !awdlStopping && !withdrawal.vif->retiring &&
        awdlState == awdl::State::Up;
    const bool returned = !peerHal->privateRx.holds && awdl_switch::reports(peerHal->awdlStationPrimary());
    if (currentVif && !returned && now < report.infraGraceDeadline) {
        constexpr unsigned pollUs = 20000; // Match the 20 ms station supervision tick.
        const auto remainingUs = (report.infraGraceDeadline-now+999)/1000;
        withdrawal.graceWakeUs = remainingUs < pollUs ? remainingUs : pollUs;
        return;
    }
    report.allowEndWithdrawal = currentVif && !returned;
    report.infraGraceDeadline = 0;
}

/* Under the peer lock, before the family is entered: decides whether the report ends
 * with a 46 or silently, and settles the report's state for it. Only the arm ending this
 * announcement can authorize the native 46. */
void AirportItlwm::settleWithdrawal(awdl_peer::Input &p, ReportWithdrawal &withdrawal)
{
    p.report.invalidate(awdl_report::WithdrawCause::Vif);
    // Re-entry during 46 cannot admit a new lifetime.
    p.report.postingWithdrawal = true;
    auto &state = p.report;
    p.roleNs = 0;
    withdrawal.scanRetirement = state.pendingCause == awdl_report::WithdrawCause::Scan;
    withdrawal.now = peerTimeNs();
    withdrawal.verifying = p.verificationWithdrawal();
    p.audibleVerification(withdrawal.now); // Record the age even when the root has gone silent.
    withdrawal.familySilent = state.pendingCause == awdl_report::WithdrawCause::FamilySilent;
    // The family elected the Mac, so this report ends by design. It is not a recovery:
    // it must not spend the rearm budget or count as an in-arm rearm.
    // That holds only for a withdrawal made while we transmitted as root or still followed
    // a root that did not outrank us. Any other withdrawal keeps the normal rate limit.
    withdrawal.rootRoleWithdrawal = p.rootRoleWithdrawing();
    p.familyRoot.withdrawalExempt = false;
    p.expiredRootHeardNs = 0;
    if (state.pendingCause == awdl_report::WithdrawCause::PeerBreaker)
        ++state.evidence.peerBreaker[p.demandTrip ? awdl_peer::TxPressure : p.reason];
    withdrawal.silent = !state.allowEndWithdrawal;
    state.allowEndWithdrawal = false;
    if (state.owedEndClose != awdl_report::State::EndCloseCauses &&
        (!withdrawal.manager || state.lifetime != p.generation ||
         state.window.generation != unsigned(peerHal->privateRx.generation))) {
        ++state.skippedEndClose[state.owedEndClose];
    }
    state.owedEndClose = awdl_report::State::EndCloseCauses;
    if (withdrawal.silent) retireReportSilently(p,withdrawal);
    else announceWithdrawal(p,withdrawal);
}

/* The report ends without a 46: a window that the shadow covered is still closed with
 * 43, and an active follower may try again. */
void AirportItlwm::retireReportSilently(awdl_peer::Input &p, ReportWithdrawal &withdrawal)
{
    auto &state = p.report;
    const auto &terminal = p.shadow.terminal;
    withdrawal.close = withdrawal.manager && state.outstanding && p.generation == state.lifetime &&
        unsigned(peerHal->privateRx.generation) == state.window.generation &&
        p.shadow.finished && state.coveredClose(terminal);
    if (withdrawal.close) {
        withdrawal.payload.build(terminal.target,uint32_t(terminal.opening),uint32_t(terminal.closing),terminal.beacons,state.root);
        state.close(terminal,peerTimeNs(),awdl_prediction::u32(withdrawal.manager+0x2813),
            withdrawal.scanRetirement ? awdl_report::CloseCause::Scan : withdrawal.verifying ?
            awdl_report::CloseCause::Verification : withdrawal.familySilent ? awdl_report::CloseCause::FamilySilent :
            state.armOwned ? awdl_report::CloseCause::Follower : awdl_report::CloseCause::Passive);
    }
    if (withdrawal.scanRetirement) {
        ++p.scanWithout46;
        p.noteDisableEvent(p.ScanNo46,peerTimeNs());
        if (!withdrawal.passiveRetirement && p.txTrial && !state.liveTripNs) {
            state.resetAttempt(false);
            p.retryPending = true;
        }
    }
    if (withdrawal.verifying) ++p.verificationWithout46;
    const bool retrySilent = !withdrawal.passiveRetirement && !withdrawal.scanRetirement && p.txTrial && withdrawal.current && withdrawal.manager &&
        p.generation == state.lifetime && p.reason == awdl_peer::Armed && !p.demandTrip;
    if (withdrawal.passiveRetirement) {
        state.passiveRetirement = false;
        state.evidence.reason = awdl_report::Armed;
    }
    // Silent retirement can close presence without an outstanding AW.
    if (state.announced && !withdrawal.close) state.dataEdges.record(withdrawal.now,true);
    state.retirePending41();
    state.awaiting = state.evidence.confirmed = false;
    state.outstanding = state.announced = state.withdraw = false;
    state.pendingCause = awdl_report::WithdrawCause::None;
    // Retain only an observed open native data gate on this same VIF.
    p.nativeDataGate = !withdrawal.scanRetirement && withdrawal.manager && (withdrawal.manager[0x8528]&2) &&
        awdl_prediction::u32(withdrawal.manager+0xcd4) == 2;
    p.shadow.watch = p.shadow.finished = false;
    if (withdrawal.scanRetirement) p.confirmed.lock = 0;
    p.stale = {};
    p.rootBeacons.detach();
    // A successor with no native reply stays on RX after the genuine close.
    if (retrySilent && withdrawal.familySilent) p.parkSilentSuccessor(withdrawal.now);
    if (retrySilent && withdrawal.rootRoleWithdrawal) state.resetAttempt(false);
    else if (retrySilent && p.rearm.available(withdrawal.now)) { // Refilling bucket.
        if (withdrawal.verifying) p.retryAfterVerification(withdrawal.now,true);
        else {
            if (withdrawal.familySilent) ++p.silentInArm;
            p.retrySilentReport(withdrawal.now);
        }
    }
}

/* The report ends with a 46: notes what it is withdrawn with, for the row of this post
 * and for the family's enable that the 46 may take along. */
void AirportItlwm::announceWithdrawal(awdl_peer::Input &p, ReportWithdrawal &withdrawal)
{
    auto &state = p.report;
    p.confirmed.lock = 0;
    if (p.prediction.anchors) state.observeAnchor(p.prediction.last);
    state.withdrawnManagerCounter = state.liveParent(withdrawal.manager) ? awdl_prediction::u32(withdrawal.manager+0x2807) : 0;
    // A recoverable RX fence can precede 46 while the enabled VIF and its 117 epoch survive.
    const bool sameEpoch = withdrawal.manager || (withdrawal.current && awdl_report::recoverable(state.evidence.reason));
    // Snapshot covered refusals once per grant since the last verified close.
    state.withdrawal(peerTimeNs(), sameEpoch ? p.syncEpoch : 0);
    p.rootBeacons.detach();
    // This clean following loss has now discharged its own 46.
    if (p.txPaused && state.evidence.reason == awdl_report::LockLost &&
        !state.liveTripNs &&
        state.evidence.withdrawCause == awdl_report::WithdrawCause::Follows)
        state.evidence.reason = awdl_report::Armed;
    auto &row = state.evidence.posts[(state.evidence.written-1)%64];
    const auto &counts = p.shadow.reportGates.counts;
    row.refusedDispatch = counts[unsigned(awdl_shadow::ReportGate::DispatchBudget)] - state.dispatchAtFresh;
    row.refusedGuard = counts[unsigned(awdl_shadow::ReportGate::Guarded)] - state.guardAtFresh;
    p.withdrawnEnable = p.nativeEnabled && withdrawal.manager && (withdrawal.manager[0x8528] & 2) &&
        p.report.lifetime == p.generation && p.report.window.generation == unsigned(peerHal->privateRx.generation);
    p.nativeEnabled = false;
    p.shadow.watch = p.shadow.finished = false;
}

/* Posts the 43 of a silent end, if one is owed, and lets a new lifetime in again. */
void AirportItlwm::postSilentClose(ReportWithdrawal &withdrawal)
{
    if (withdrawal.close) {
        reportPosting = true;
        if (peerHal->activeTx.live) peerHal->activeTx.event(peerTimeNs(),ItlIwx::ActiveTx::Report,43);
        withdrawal.vif->postMessage(43,withdrawal.payload.close,sizeof(withdrawal.payload.close));
        reportPosting = false;
    }
    peerHal->withPeer([](auto &p) { p.report.postingWithdrawal = false; });
}

/* Posts the 46 and reads the family's enable after it; then releases the attempt the
 * report was withdrawn for. */
void AirportItlwm::postWithdrawal(ReportWithdrawal &withdrawal)
{
    uint32_t zero = 0;
    if (peerHal->activeTx.retired) peerHal->withPeer([&](auto &p) {
        ++p.report.switches.posted;
        p.report.switches.pending46Ns = peerTimeNs();
    });
    // Record entry to the native call before any synchronous callback.
    peerHal->withPeer([&](auto &p) {
        const auto now = peerTimeNs();
        if (withdrawal.manager) p.sampleNativeEnable(withdrawal.manager[0x8528]&2,now);
        p.noteDisableEvent(p.WithdrawEvent+unsigned(p.report.evidence.withdrawCause),now);
        if (peerHal->activeTx.retired)
            peerHal->activeTx.event(now,ItlIwx::ActiveTx::Report,46,unsigned(p.report.evidence.withdrawCause));
    });
    withdrawal.vif->postMessage(46, &zero, sizeof(zero));
    if (withdrawal.manager && !awdlStopping && withdrawal.vif == fAWDLInterface && !withdrawal.vif->retiring &&
        reinterpret_cast<const uint8_t *>(peerManager(withdrawal.vif)) == withdrawal.manager && peerHal->rxLifetime())
    {
        const auto now = peerTimeNs();
        const bool enabled = withdrawal.manager[0x8528] & 2;
        peerHal->withPeer([&](auto &p) { p.sampleNativeEnable(enabled,now); });
        peerHal->activeTx.observeNative(now,enabled,true);
    }
    peerHal->withPeer([&](awdl_peer::Input &p) { releaseWithdrawnAttempt(p,withdrawal); });
}

/* Only the completed 46 on the same live interface releases this attempt. */
void AirportItlwm::releaseWithdrawnAttempt(awdl_peer::Input &p, ReportWithdrawal &withdrawal)
{
    p.report.postingWithdrawal = false;
    if (withdrawal.passiveRetirement) {
        p.report.passiveRetirement = false;
        p.report.resetAttempt(false);
        p.report.evidence.reason = awdl_report::Armed;
        return;
    }
    // Only the completed 46 on the same live VIF releases this attempt.
    if (withdrawal.current && withdrawal.vif == fAWDLInterface && !awdlStopping && !withdrawal.vif->retiring &&
        peerHal->activeTx.live && p.generation == p.report.lifetime)
    {
        // TryRearm owns admission after this native call returns.
        if (p.report.liveTripNs) return;
        p.retryAfterVerification(peerTimeNs());
    }
}

// Settle the old indication before removing the passive RX identity.
void AirportItlwm::takePassiveReport()
{
    auto *vif = reportVif;
    if (!vif) return;
    bool withdrawal = false, close = false;
    awdl_shadow::Payloads payload{};
    const bool same = vif == fAWDLInterface && !vif->retiring && !awdlStopping &&
        rxSyncConfirmed && awdlState == awdl::State::Up && peerHal->rxLifetime();
    const auto *manager = same ? reinterpret_cast<const uint8_t *>(peerManager(vif)) : nullptr;
    peerHal->withPeer([&](auto &p) {
        auto &report = p.report;
        withdrawal = report.withdraw || !same;
        if (withdrawal) { report.passiveRetirement = true; return; }
        const auto now = peerTimeNs();
        const bool current = manager && report.announced && report.lifetime == p.generation &&
            report.window.generation == unsigned(peerHal->privateRx.generation);
        const auto &terminal = p.shadow.terminal;
        close = current && !reportPosting && (!peerThread || peerThread == current_thread()) &&
            report.outstanding && p.shadow.finished && report.coveredClose(terminal);
        if (close) {
            payload.build(terminal.target,uint32_t(terminal.opening),uint32_t(terminal.closing),terminal.beacons,report.root);
            report.close(terminal,now,awdl_prediction::u32(manager+0x2813),awdl_report::CloseCause::Takeover);
        }
        if (current && !report.outstanding && report.evidence.confirmed && !report.evidence.reason && p.follows() &&
            p.reportRootAudible(report.root,now) && (manager[0x8528]&2) && p.syncRequested &&
            p.nativeEnabled && p.service151Ns && p.hasOpening151()) {
            p.passiveGeneration = p.generation;
            p.passiveEpoch = p.syncEpoch;
            memcpy(p.passiveRoot,report.root,sizeof(p.passiveRoot));
        }
        if (report.announced && !close) report.dataEdges.record(now,true);
        report.retirePending41();
        p.skipDriverOpening();
        report.announced = false;
        report.resetAttempt(false);
    });
    if (withdrawal) { withdrawReport(); return; }
    reportVif = nullptr;
    if (close) {
        const bool ownCall = !peerThread;
        if (ownCall) peerThread = current_thread();
        reportPosting = true;
        vif->postMessage(43,payload.close,sizeof(payload.close));
        reportPosting = false;
        if (ownCall) finishPeerCalls();
    }
    vif->release();
}

void AirportItlwm::serviceReport(uint64_t edgeNs)
{
    auto &hal = *peerHal;
    ReportPass pass{};
    pass.edgeNs = edgeNs;
    sampleHeldTemplateWait();
    awdl_report::State::reserveRootAlias(hal);
    // An opening wake can beat the RX watchdog to a silence deadline.
    if (hal.activeTx.live) hal.updateArmMode();
    hal.withPeer([&](awdl_peer::Input &p) { preflightReport(p,pass); });
    if (pass.deadline) {
        const auto now = peerTimeNs();
        awdl_peer::wakePeer(hal,now,pass.deadline > now ? unsigned((pass.deadline-now+999)/1000) : 1);
    }
    if (pass.pending) { withdrawReport(); return; }
    if (pass.retiredVif) { closeRetiredReport(pass); return; }
    if (!pass.interested && !pass.rootInterested) return;
    readReportInputs(pass);
    if (serviceRootReport(pass)) return;
    pass.rootOpeningWake = pass.openingWakeNs != 0;
    // While our own window is open, the follower path posts nothing.
    if (!pass.interested || pass.rootWindowOpen) { armReportWakes(pass); return; }
    hal.withPeer([&](awdl_peer::Input &p) { planFollowerReport(p,pass); });
    if (pass.message == 46) { withdrawReport(); return; }
    if (pass.message && postFollowerReport(pass)) return;
    armReportWakes(pass);
}

/* Samples the family's manager for a held wait on its election template, on the report
 * workloop. An observation only: never a replacement template, never permission to post. */
void AirportItlwm::sampleHeldTemplateWait()
{
    auto &hal = *peerHal;
    uint64_t readStamp = 0;
    hal.withPeer([&](auto &peer) {
        if (peer.txTrial && !peer.txPaused && !peer.scanHold && !peer.demandTrip &&
            peer.reason == awdl_peer::Armed && !peer.report.withdraw && !peer.report.postingWithdrawal &&
            peer.report.evidence.wait151.takeRead(peerTimeNs()))
            readStamp = peer.report.evidence.wait151.lastReadNs;
    });
    if (readStamp) {
        const auto family = sampleReportFamily();
        hal.withPeer([&](auto &peer) {
            auto &wait = peer.report.evidence.wait151;
            if (wait.lastReadNs != readStamp) return; // A new interval owns the manager now.
            if (family.valid) {
                wait.lastSync = family.sync;
                peer.sampleNativeEnable(family.flags & 2, peerTimeNs());
                if (family.sync == 2 && (family.flags & 2)) peer.sampleWaitOffer(peerTimeNs());
                else peer.forgetWaitOffer();
            } else {
                peer.forgetWaitOffer();
                ++wait.unavailable;
            }
        });
    }
}

/* Before anything is read from the family: the deadlines that must wake this service, the
 * report of an interface that was replaced, and whether a follower report or the root's
 * own report has business in this pass. Opening exits are recorded even before a covered
 * grant exists. */
void AirportItlwm::preflightReport(awdl_peer::Input &p, ReportPass &pass)
{
    using Open = awdl_report::OpenGates;
    auto &hal = *peerHal;
    auto &rx = hal.privateRx;
    if (p.rootBeacons.edgeNs && p.txTrial && p.report.announced && !p.report.withdraw) {
        p.checkRootBeacons(peerTimeNs());
        pass.deadline = p.rootBeacons.lastNs + awdl_session::relockGraceMs*1000000ULL;
        if (p.rootBeacons.edgeNs < pass.deadline) pass.deadline = p.rootBeacons.edgeNs;
    }
    if (p.scanHold && p.reportAnnounced()) {
        pass.deadline = p.relock.holdStart(hal.activeTx.pause.since)+awdl_session::relockGraceMs*1000000ULL;
        if (peerTimeNs() >= pass.deadline) p.expireScanReport(peerTimeNs());
    } else if (p.relock.since) {
        const auto expiry = p.relock.holdStart(p.relock.since)+awdl_session::relockGraceMs*1000000ULL;
        if (!pass.deadline || expiry < pass.deadline) pass.deadline = expiry;
    }
    // Discharge the old VIF lease once. RX preserved the covered
    // terminal before replacing the clock. Independent withdrawals retain priority.
    auto &report = p.report;
    if (p.txTrial && report.takeoverPending && report.announced && !report.withdraw &&
        reportVif && reportVif == fAWDLInterface && !reportVif->retiring && !awdlStopping &&
        !reportPosting && (!peerThread || peerThread == current_thread()) && rxSyncConfirmed &&
        awdlState == awdl::State::Up && hal.rxLifetime() && report.lifetime == p.generation &&
        report.window.generation == unsigned(rx.generation)) {
        const auto *manager = reinterpret_cast<const uint8_t *>(peerManager(reportVif));
        if (manager) {
            pass.retiredVif = reportVif;
            reportVif = nullptr;
            pass.closeTakeover = p.retireTakeoverReport(peerTimeNs(),awdl_prediction::u32(manager+0x2813),pass.takeoverPayload);
        }
    }
    pass.pending = p.report.withdraw;
    unsigned preflight = Open::Count;
    if (!p.report.announced) {
        if (p.report.evidence.reason) preflight = Open::EvidenceReason;
        else if (p.shadow.phase != awdl_shadow::Listening) preflight = Open::ShadowPhase;
    }
    if (p.txTrial && p.retryLimited) preflight = Open::AdmitRetry;
    pass.recovering = p.txTrial && p.txPaused && p.lostNs && p.report.evidence.withdrawn;
    if (p.txPaused && !pass.recovering) preflight = Open::Paused;
    pass.interested = preflight == Open::Count;
    pass.rootInterested = p.rootReport.phase != awdl_peer::Input::RootReport::None || p.rootReport.current ||
        p.rootReportWanted(0) || p.rootReport.noRoleDue;
    if (pass.pending || !pass.interested) {
        const auto now = peerTimeNs();
        p.sampleOpeningFollow(now);
        if (!pass.pending && preflight == Open::ShadowPhase) {
            auto &bins = p.report.evidence.opening.shadowPhaseGate;
            ++bins[p.shadow.phase];
            if (p.shadow.watch) ++bins[awdl_shadow::Accounting+1];
            if (p.shadow.finished) ++bins[awdl_shadow::Accounting+2];
        }
        p.report.evidence.opening.blocked(pass.pending ? unsigned(Open::Withdrawal) : preflight,now);
    }
}

/* The interface that held the report was replaced: posts the close of its covered window,
 * if there is one, and lets go of the interface. */
void AirportItlwm::closeRetiredReport(ReportPass &pass)
{
    auto &hal = *peerHal;
    awdl_peer::wakePeer(hal,peerTimeNs(),1); // Re-evaluate the successor on the next owner tick.
    if (pass.closeTakeover) {
        const bool ownCall = !peerThread;
        if (ownCall) peerThread = current_thread();
        reportPosting = true;
        hal.activeTx.event(peerTimeNs(),ItlIwx::ActiveTx::Report,43);
        pass.retiredVif->postMessage(43,pass.takeoverPayload.close,sizeof(pass.takeoverPayload.close));
        reportPosting = false;
        if (ownCall) finishPeerCalls();
    }
    pass.retiredVif->release();
}

/* What this pass works from: the interface, its manager, the health of the private
 * receive path and one read of the device clock. */
void AirportItlwm::readReportInputs(ReportPass &pass)
{
    auto &hal = *peerHal;
    auto &rx = hal.privateRx;
    pass.resumeReady = pass.recovering && hal.armResumeReady(peerTimeNs());
    pass.vif = fAWDLInterface;
    pass.manager = awdlState == awdl::State::Up && !awdlStopping && rxSyncConfirmed ?
        peerManager(pass.vif) : nullptr;

    pass.healthy = pass.manager && hal.rxLifetime() && rx.epoch && rx.stage == 6 &&
        rx.phase == 1 && hal.rxHealthy() && hal.rxShadowChannel();
    pass.probe = pass.edgeNs ? peerTimeNs() : 0;
    pass.before = peerTimeNs();
    pass.clockOK = pass.healthy && !rx.busy && !rx.windowsRetired && rx.session == 2 && hal.rxClock(pass.raw, pass.readUs);
    pass.afterRead = pass.edgeNs ? peerTimeNs() : pass.before;
    pass.bytes = reinterpret_cast<const uint8_t *>(pass.manager);
}

/* Arms the wakes this pass asked for. */
void AirportItlwm::armReportWakes(const ReportPass &pass)
{
    auto &hal = *peerHal;
    if (awdlStopping || !hal.peerTimer) return;
    const auto now = peerTimeNs();
    if (pass.openingWakeNs && !hal.openingDeadlineNs) {
        // A root opening is not a follower opening: it leaves the follower's gate alone.
        if (!pass.edgeNs) awdl_peer::scheduleOpening(hal, now, pass.openingWakeNs, !pass.rootOpeningWake);
        else {
            // Give another delivery its spin aperture when still far from the edge.
            const auto retryAt = pass.openingWakeNs > now && pass.openingWakeNs - now > awdl_peer::maxSpinNs ?
                pass.openingWakeNs - awdl_peer::maxSpinNs : pass.openingWakeNs;
            if (const auto next = awdl_peer::openingRetry(now, pass.edgeNs, retryAt))
                awdl_peer::armOpening(hal, pass.edgeNs, next);
        }
    }
    if (pass.wakeUs) awdl_peer::wakePeer(hal, now, pass.wakeUs);
}

/* The root role's own report. While we transmit as root and the family is in no sync
 * state, one window of our own clock is reported: its start as 41, posted at its real
 * opening, and its end as 43. The posts are made here, by the same owner and under the
 * same rules as a follower's. The arm end withdraws a report that is still ours, once.
 * True: a message was posted and the pass ends. */
bool AirportItlwm::serviceRootReport(ReportPass &pass)
{
    auto &hal = *peerHal;
    enum { Nothing, Open, Close, Withdraw } rootPost = Nothing;
    awdl_shadow::Payloads rootPayload{};
    uint64_t rootStamp = 0;
    // The device clock was read once above; it is only extended here.
    bool rootClock = pass.clockOK && hal.extendDeviceClock(pass.raw,rootStamp);
    // Without a role there is often no session of the host's receive path, and the read
    // above asks for one. A window of our own clock needs the device clock alone.
    bool withoutRoleDue = false;
    hal.withPeer([&](awdl_peer::Input &p) { withoutRoleDue = p.rootReport.noRoleDue || p.rootReport.noRole; });
    if (!rootClock && withoutRoleDue && pass.manager && hal.rxLifetime()) {
        uint32_t raw = 0, readUs = 0;
        rootClock = hal.rxClock(raw,readUs) && hal.extendDeviceClock(raw,rootStamp);
    }
    const uint32_t familySync = pass.bytes ? awdl_prediction::u32(pass.bytes+0xcd4) : UINT32_MAX;
    hal.withPeer([&](awdl_peer::Input &p) {
        using Root = awdl_peer::Input::RootReport;
        auto &root = p.rootReport;
        const auto now = peerTimeNs();
        auto build = [&] {
            // Every field is our own: the AW counter and the edges of this window on
            // our clock, and our address as the master of that clock.
            rootPayload.build(root.aw,uint32_t(root.opening),uint32_t(root.closing),0,pass.vif->requestedAddress.octet);
        };
        // The family that was told about the window is gone, this is another interface,
        // or the family's sync was turned off and on again in between: nothing more is
        // posted for that report.
        if (root.noRoleDue) ++root.noRoleWhy[!pass.bytes ? 1 : !rootClock ? 2 : !hal.activeTx.live ? 3 : 0];
        if (!pass.bytes || (root.owner && root.owner != pass.vif) || p.rootReportOutlived()) {
            if (root.phase != Root::None || root.current) p.dropRootReport();
            return;
        }
        if (root.phase == Root::Opened) {
            // The window we opened is closed when it has really ended. Until then no
            // other report is posted.
            pass.rootWindowOpen = true;
            if (reportPosting) return;
            const bool ended = rootClock ? rootStamp >= root.closing :
                now >= root.openingHostNs+4*uint64_t(root.closing-root.opening)*1000;
            if (!ended) { pass.wakeUs = 4000; return; }
            build();
            rootPost = Close;
            return;
        }
        if (root.phase == Root::Scheduled) {
            if (!(root.noRole ? p.noRoleState() : p.rootReportWanted(familySync,root.realTime))) { p.cancelRootReport(); return; }
            if (!rootClock) {
                if (now > root.openingHostNs+uint64_t(awdl_report::openingBudgetUs)*1000) p.missRootReport(now);
                else pass.openingWakeNs = root.openingHostNs;
                return;
            }
            if (rootStamp < root.opening) {
                // An armed opening timer keeps its edge, so that its spin still ends at it.
                if (!pass.edgeNs && !hal.openingDeadlineNs) root.openingHostNs = now+(root.opening-rootStamp)*1000;
                pass.openingWakeNs = root.openingHostNs;
                return;
            }
            const auto bound = rootStamp-root.opening+(peerTimeNs()-pass.before+999)/1000;
            if (bound >= awdl_report::openingBudgetUs || reportPosting ||
                !p.rootReportAddress(pass.vif->requestedAddress.octet)) { p.missRootReport(now); return; }
            build();
            rootPost = Open;
            return;
        }
        // A follower report replaced ours: the family's sync master is that root now.
        if (root.current && p.report.announced) root.current = false;
        if (root.current && !reportPosting && (!hal.activeTx.live || !p.txTrial)) {
            rootPost = Withdraw;
            return;
        }
        // A real-time peer wants every window of ours reported (AwdlRealTimePeer.hpp). A
        // pass that can report none leaves its reason for the journal.
        const bool forPeer = p.realTime.windowsWanted(now);
        if (!rootClock || !hal.activeTx.live) {
            if (forPeer) p.realTime.windowNotTold(awdl_realtime::NoClock);
            return;
        }
        // Without a role the family still needs windows to elect at (noRoleState()).
        const bool usual = p.rootReportDue(now,familySync);
        const bool withoutRole = !usual && p.noRoleWindowDue(now);
        if (!usual && !withoutRole && !p.realTimeWindowDue(now,familySync)) {
            if (forPeer) p.realTime.windowNotTold(awdl_realtime::NotRoot);
            return;
        }
        if (!p.rootReportAddress(pass.vif->requestedAddress.octet)) {
            if (withoutRole) ++root.noRoleWhy[4];
            if (usual) root.lastAttemptNs = now;
            if (forPeer) p.realTime.windowNotTold(awdl_realtime::AddressRefused);
            return;
        }
        uint64_t opening = 0;
        uint32_t aw = 0;
        if (!hal.nextRootWindow(rootStamp+awdl_peer::Input::rootReportLeadUs,p.prediction.series.nativePlan,
                                   uint16_t(p.report.sync[4]),opening,aw)) {
            if (forPeer) p.realTime.windowNotTold(awdl_realtime::NoWindow);
            if (withoutRole) ++root.noRoleWhy[5];
            return;
        }
        if (withoutRole) ++root.noRoleWhy[6];
        p.scheduleRootReport(opening,aw,now+(opening-rootStamp)*1000,!usual && !withoutRole,withoutRole);
        pass.openingWakeNs = root.openingHostNs;
    });
    if (rootPost != Nothing) {
        pass.vif->retain();
        reportPosting = true;
        if (hal.activeTx.live)
            hal.activeTx.event(peerTimeNs(),ItlIwx::ActiveTx::Report,rootPost == Open ? 41 : rootPost == Close ? 43 : 46);
        uint32_t zero = 0;
        if (rootPost == Open) pass.vif->postMessage(41,rootPayload.open,sizeof(rootPayload.open));
        else if (rootPost == Close) pass.vif->postMessage(43,rootPayload.close,sizeof(rootPayload.close));
        else pass.vif->postMessage(46,&zero,sizeof(zero));
        reportPosting = false;
        uint32_t returned = 0, returnReadUs = 0;
        const bool bounded = rootPost == Open && hal.rxClock(returned,returnReadUs);
        awdl_realtime::Note peerNote;
        bool nextForPeer = false;
        hal.withPeer([&](awdl_peer::Input &p) {
            auto &root = p.rootReport;
            const auto now = peerTimeNs();
            nextForPeer = rootPost == Close && p.realTime.windowsWanted(now);
            if (rootPost == Open) {
                if (p.realTime.windowsWanted(now)) peerNote = p.realTime.windowTold(now);
                if (root.noRole) ++root.noRoleWhy[7];
                p.openedRootReport(now,pass.vif);
                // How long after the true opening the family had the start of the window.
                root.lastReturnUs = bounded ? returned-uint32_t(root.opening) : UINT32_MAX;
                if (root.lastReturnUs >= awdl_shadow::guard) ++root.lateReturn;
            } else if (rootPost == Close) {
                p.closedRootReport();
            } else {
                root.current = false;
                root.owner = nullptr;
                ++root.withdrawn46;
            }
        });
        pass.vif->release();
        if (peerNote.kept) hal.diagnosticsNote(diagnostics::Journal::RealTimeSetupAsked,peerNote.first,peerNote.second);
        if (awdlStopping || !hal.peerTimer) return true;
        // The end of the opened window is due one AW later.
        if (rootPost == Open) awdl_peer::wakePeer(hal,peerTimeNs(),17000);
        // The next window for a real-time peer is scheduled by the next pass.
        else if (nextForPeer) awdl_peer::wakePeer(hal,peerTimeNs(),1000);
        return true;
    }
    return false;
}

/* The follower's report: decides whether this pass opens a window (41), closes the one
 * that is outstanding (43) or withdraws (46), and leaves the message and its payload in
 * the pass. Every way out names the gate that stopped it. */
void AirportItlwm::planFollowerReport(awdl_peer::Input &p, ReportPass &pass)
{
    using Open = awdl_report::OpenGates;
    using Gate = awdl_shadow::ReportGate;
    auto &state = p.report;
    FollowerOpening attempt{};
    beginFollowerPlan(p,pass,attempt);
    if (!roleWithdrawalSettled(p,pass,attempt) || !reportStateAllowsOpening(p,pass,attempt)) return;
    if (!attempt.concurrent) { refuseOpening(p,pass,attempt,pass.healthy ? Gate::Concurrent : Gate::ClockOK); return; }
    if (state.evidence.reason) { blockOpening(p,attempt,Open::EvidenceReason); return; }
    if (state.outstanding) { closeOutstandingReport(p,pass,attempt); return; }
    if (!openingGatesPass(p,pass,attempt) || !electionAllowsOpening(p,pass,attempt) || !dispatchOpening(p,pass,attempt)) return;
    commitOpening(p,pass,attempt);
}

/* Counts a pass that posts no opening under the gate that stopped it. Always false, so a
 * step can return with it. */
bool AirportItlwm::blockOpening(awdl_peer::Input &p, const FollowerOpening &attempt, unsigned gate)
{
    p.report.evidence.opening.blocked(gate,attempt.now);
    return false;
}

/* The same for a gate of the report itself: it is also noted for the opening result of
 * an active follower, for the shadow's own count and for a re-arm. Always false. */
bool AirportItlwm::refuseOpening(awdl_peer::Input &p, const ReportPass &pass, const FollowerOpening &attempt,
                                 awdl_shadow::ReportGate gate, uint32_t value, unsigned detail)
{
    using Open = awdl_report::OpenGates;
    auto &shadow = p.shadow;
    auto &state = p.report;
    auto &opening = state.evidence.opening;
    if (p.txTrial && detail == Open::No151)
        state.evidence.wait151.held(awdl_report::Wait151::Opening, attempt.now);
    opening.blocked(detail == Open::Count ? unsigned(gate) : detail,attempt.now,value);
    if (p.txTrial && !state.announced && p.openingResult != awdl_session::OpeningAttempt)
        p.openingResult = awdl_session::ReportGate + unsigned(gate);
    if (shadow.phase == awdl_shadow::Listening || shadow.phase == awdl_shadow::Accounting)
        shadow.reportGates.observe(gate, value);
    if (pass.recovering) awdl_prediction::increment(p.miCensus.rearmGates[unsigned(gate)]);
    return false;
}

/* Brings the prediction, the relock and the shadow up to this moment and finds out
 * whether channel 44 can be heard beside the station's channel. */
void AirportItlwm::beginFollowerPlan(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    auto &hal = *peerHal;
    auto &rx = hal.privateRx;
    auto &shadow = p.shadow;
    auto &state = p.report;
    attempt.now = peerTimeNs();
    auto &audit = state.evidence.wake;
    if (pass.edgeNs) {
        audit.peerClock.sample(pass.before - pass.probe);
        if (pass.healthy && !rx.busy && !rx.windowsRetired && rx.session == 2)
            audit.rxClock.sample(pass.afterRead - pass.before);
    }
    p.prediction.expire(attempt.now);
    p.checkRelock(attempt.now);
    attempt.relocking = p.relock.since != 0;
    shadow.check(p.prediction);
    // The passive row is granted only on the current unfenced RUN primary. Beside 44
    // the radio hears the master in its own sessions on 44, so the same row applies.
    auto &profile = hal.awdlChannels;
    attempt.concurrent = false;
    if (pass.healthy && awdl_switch::reports(hal.awdlStationPrimary()) && !profile.stationFenced && profile.countryReady()) {
        for (unsigned i = 0; i < profile.count; ++i)
            if (profile.rows[i].number == awdl_link::wire() && !profile.rows[i].dfs) attempt.concurrent = true;
        // The trial's link on 6 has no row; the driver reads 6 from the channel table.
        if (awdl_link::wire() == awdl_link::social && profile.low6) attempt.concurrent = true;
    }
    // Only a live shadow grant can accumulate opening diagnostics.
    p.sampleOpeningFollow(attempt.now);
}

/* A withdrawal owed because the family changed its role goes first, once the old transmit
 * fence is acknowledged. False: this pass is spent on it. */
bool AirportItlwm::roleWithdrawalSettled(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    auto &hal = *peerHal;
    auto &state = p.report;
    using Cause = awdl_report::WithdrawCause;
    if (hal.activeTx.live && state.withdraw && state.pendingCause == Cause::FamilyRole &&
        p.roles.consecutive) {
        // Acknowledge the old TX fence before posting its terminal withdrawal.
        if (hal.activeTx.owner.fence.pending) { pass.wakeUs = 1000; return blockOpening(p,attempt,Open::FamilyFence); }
        pass.message = 46;
        return blockOpening(p,attempt,Open::Withdrawal);
    }
    return true;
}

/* What the report's own state allows, by the state it is in: relocking onto a root,
 * switching to a successor, following actively, or announced passively. False: this pass
 * posts no opening; a close or a withdrawal may be set instead. */
bool AirportItlwm::reportStateAllowsOpening(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    auto &state = p.report;
    if (attempt.relocking || p.relock.heldReport) return relockAllowsReport(p,pass,attempt);
    if (state.switchNs) return switchAllowsReport(p,pass,attempt);
    if (p.txTrial) return activeFollowerMayReport(p,pass,attempt);
    if (state.announced) return passiveReportStands(p,pass,attempt);
    return true;
}

/* While a lost root is waited for: the report is held only while the station still
 * allows it, and nothing is posted before the relock is due. */
bool AirportItlwm::relockAllowsReport(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    auto &hal = *peerHal;
    auto &state = p.report;
    if (!attempt.concurrent || !p.nativeEnabled || !(pass.bytes[0x8528]&2) ||
        p.reason != awdl_peer::Armed || p.demandTrip ||
        (state.announced && pass.vif != reportVif)) {
        state.trip(awdl_report::Station);
        if (state.withdraw) pass.message = 46;
        return blockOpening(p,attempt,Open::RelockStation);
    }
    if (!attempt.relocking || p.relock.due(attempt.now) || p.relock.flapLimit ||
        p.syncEpoch != p.relock.epoch || p.generation != p.relock.lifetime ||
        hal.armTxPending() || state.withdraw || state.evidence.reason) return blockOpening(p,attempt,Open::RelockWait);
    return true;
}

/* Between the old master and its successor: the old window is closed if it was covered,
 * and the new one opens only once the prediction is locked onto the successor. */
bool AirportItlwm::switchAllowsReport(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    using Cause = awdl_report::WithdrawCause;
    auto &hal = *peerHal;
    auto &rx = hal.privateRx;
    auto &shadow = p.shadow;
    auto &state = p.report;
    if (!hal.activeTx.live || !attempt.concurrent || !p.nativeEnabled || !pass.bytes || !(pass.bytes[0x8528]&2) ||
        !p.nativePresence || !p.nativeTiming || awdl_prediction::u32(pass.bytes+0xcd4) != 2 || pass.vif != reportVif ||
        p.generation != state.switchLifetime || unsigned(rx.generation) != state.window.generation ||
        p.syncEpoch != state.switchEpoch || p.reason != awdl_peer::Armed ||
        attempt.now-state.switchNs >= awdl_report::staleNs) state.invalidate(Cause::Follows);
    if (state.withdraw) { pass.message = 46; return blockOpening(p,attempt,Open::Withdrawal); }
    pass.wakeUs = 4000;
    if (hal.activeTx.owner.fence.pending) return blockOpening(p,attempt,Open::SwitchFence);
    if (state.outstanding) {
        const auto &terminal = shadow.terminal;
        if (!shadow.finished || !state.coveredClose(terminal)) {
            state.invalidate(Cause::Follows);
            pass.message = 46;
            return blockOpening(p,attempt,Open::Outstanding);
        }
        pass.payload.build(terminal.target,uint32_t(terminal.opening),uint32_t(terminal.closing),terminal.beacons,state.root);
        state.close(terminal,attempt.now,awdl_prediction::u32(pass.bytes+0x2813),awdl_report::CloseCause::Switch);
        state.rebind();
        shadow.finished = false;
        pass.message = 43;
        return blockOpening(p,attempt,Open::Outstanding);
    }
    if (p.prediction.anchors != 3 || p.prediction.rejectStreak ||
        p.prediction.series.locks == state.oldLock ||
        memcmp(p.prediction.last.root,state.successor,6)) return blockOpening(p,attempt,Open::SwitchLock);
    return true;
}

/* An active follower: the family's answers are taken, and the report goes on only while
 * we follow, hear 44 and the reported interface is still ours. */
bool AirportItlwm::activeFollowerMayReport(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    using Gate = awdl_shadow::ReportGate;
    auto &hal = *peerHal;
    auto &rx = hal.privateRx;
    auto &shadow = p.shadow;
    auto &state = p.report;
    if (state.takeoverPending) return blockOpening(p,attempt,Open::ReportVif);
    if (pass.bytes) p.sampleNativeEnable(pass.bytes[0x8528]&2,attempt.now);
    if (!pass.bytes || awdl_prediction::u32(pass.bytes+0xcd4) != 2) p.forgetWaitOffer();
    if (attempt.concurrent && pass.bytes && (pass.bytes[0x8528]&2)) p.adoptService(attempt.now);
    // Count from 41, including an opening confirmed from cached inputs.
    if (state.announced && !state.withdraw && pass.vif == reportVif &&
        p.serviceFamilyWait(attempt.now,pass.healthy && (pass.bytes[0x8528]&2) && !hal.activeTx.pause.active(),
                            pass.bytes && (pass.bytes[0x8528]&2) && awdl_prediction::u32(pass.bytes+0xcd4) == 2)) {
        pass.wakeUs = unsigned((state.pending41[0]+awdl_air::graceNs-attempt.now+999)/1000);
        return blockOpening(p,attempt,unsigned(Gate::Awaiting));
    }
    // Recheck asynchronous responses after a covered close.
    if (!p.scanHold && pass.healthy && pass.vif == reportVif)
        p.confirmDriverReport(attempt.now,unsigned(rx.generation),awdl_prediction::u32(pass.bytes+0xcd4));
    if (state.withdraw) { pass.message = 46; return blockOpening(p,attempt,Open::Withdrawal); }
    if (p.txMode() != awdl_tx::Mode::Follower)
        return blockOpening(p,attempt,p.air.following() ? Open::FollowerMode : Open::NotFollowing);
    if (!attempt.concurrent) return blockOpening(p,attempt,unsigned(pass.healthy ? Gate::Concurrent : Gate::ClockOK));
    if (p.scanHold) return blockOpening(p,attempt,Open::ScanHold);
    if (!p.rootProfileValid) return blockOpening(p,attempt,Open::RootProfile);
    if (state.announced && pass.vif != reportVif) return blockOpening(p,attempt,Open::ReportVif);
    if (state.outstanding && (!p.follows() || !p.reportPlan(state.window.target) ||
        (shadow.finished && !state.coveredClose(shadow.terminal)) ||
        (!shadow.finished && (!shadow.watch || (shadow.phase != awdl_shadow::Listening &&
                                        shadow.phase != awdl_shadow::Accounting)))))
        p.skipDriverOpening();
    return true;
}

/* A passive report that is announced: every condition it was announced under must still
 * hold; the first that does not withdraws it. */
bool AirportItlwm::passiveReportStands(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    using Gate = awdl_shadow::ReportGate;
    using Cause = awdl_report::WithdrawCause;
    auto &hal = *peerHal;
    auto &rx = hal.privateRx;
    auto &shadow = p.shadow;
    auto &state = p.report;
    bool refused = false;
    // A family that elects itself does not answer our report. Withdraw once, never trip.
    if (p.rootRoleOwnsReport() && state.awaiting && attempt.now - state.closedNs >= awdl_report::responseNs)
        p.withdrawForRootRole();
    else
    state.expire(attempt.now);
    if ((state.awaiting || state.evidence.confirmed) &&
        (p.generation != state.lifetime || unsigned(rx.generation) != state.window.generation ||
         p.prediction.series.locks != state.window.lock ||
         (p.prediction.anchors == 3 && memcmp(p.prediction.last.root, state.root, 6))))
        state.trip(awdl_report::FamilyRole);
    // Retire only the missed grant between verified reports.
    if (pass.vif != reportVif) state.invalidate(Cause::Vif);
    else if (!attempt.concurrent) {
        refused = true;
        refuseOpening(p,pass,attempt,pass.healthy ? Gate::Concurrent : Gate::ClockOK);
        state.invalidate(Cause::Concurrent);
    }
    else if (!p.follows()) state.invalidate(Cause::Follows);
    else if (!p.nativeEnabled) state.invalidate(Cause::NativeEnable);
    else if (!p.prediction.last.channelsKnown) state.invalidate(Cause::ChannelsUnknown);
    else if (!p.nativeTiming) state.invalidate(Cause::NativeTiming);
    else if (!p.nativePresence) state.invalidate(Cause::NativePresence);
    else if (p.reason != awdl_peer::Armed) state.invalidate(Cause::PeerBreaker);
    else if (!(pass.bytes[0x8528] & 2) || awdl_prediction::u32(pass.bytes+0xcd4) != 2) {
        refused = true;
        if (!(pass.bytes[0x8528] & 2)) refuseOpening(p,pass,attempt,Gate::Enable, pass.bytes[0x8528]);
        else refuseOpening(p,pass,attempt,Gate::SyncState, awdl_prediction::u32(pass.bytes+0xcd4));
        state.trip(awdl_report::FamilySync);
    }
    else if (shadow.failedGrants != state.failedAtOpen) {
        // AP audit failure leaves this 41 unverified. A later real window
        // may open under the retained announcement. Never synthesize its 43.
        if (p.txTrial && state.outstanding && shadow.finished &&
            shadow.terminal.outcome == awdl_shadow::BeaconIncomplete &&
            shadow.terminal.opening == state.window.opening && shadow.terminal.lock == state.window.lock &&
            shadow.failedGrants == state.failedAtOpen+1 && !p.rootBeacons.lost(attempt.now)) {
            auto &post = state.evidence.posts[state.openIndex%64];
            post.verdict = awdl_report::Failed;
            post.reason = awdl_report::Verification;
            state.outstanding = shadow.finished = false;
        }
        if (state.outstanding) {
            // Preserve the evidence at the first withdrawal only.
            if (!state.withdraw) shadow.grants.withdraw();
            state.invalidate(Cause::FailedGrant);
        } else {
            state.evidence.skippedOpenings += shadow.failedGrants - state.failedAtOpen;
            state.failedAtOpen = shadow.failedGrants;
            state.skippedTarget = shadow.lastFailedTarget;
            state.hasSkippedTarget = true;
        }
    }
    if (state.withdraw) {
        pass.message = 46;
        if (!refused) blockOpening(p,attempt,Open::Withdrawal);
        return false;
    }
    return true;
}

/* A window is reported open: closes it with 43 when the shadow covered it whole, and
 * withdraws when it can no longer be verified. Always false: the pass ends here. */
bool AirportItlwm::closeOutstandingReport(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    auto &shadow = p.shadow;
    auto &state = p.report;
    const auto &terminal = shadow.terminal;
    if (!p.reportPlan(state.window.target)) state.trip(awdl_report::Verification);
    else if (state.liveReannouncing && !state.liveParent(pass.bytes)) state.trip(awdl_report::FamilyRole);
    else if (shadow.finished) {
        if (terminal.outcome == awdl_shadow::Covered && terminal.complete && terminal.uninterrupted &&
            terminal.target == state.window.target && terminal.opening == state.window.opening &&
            terminal.closing == state.window.closing && terminal.generation == state.window.generation &&
            terminal.lock == state.window.lock && terminal.lead >= awdl_shadow::guard && terminal.trail >= awdl_shadow::guard) {
            pass.payload.build(terminal.target, uint32_t(terminal.opening), uint32_t(terminal.closing), terminal.beacons, state.root);
            state.markRefusalCounts(shadow.reportGates);
            state.close(terminal, attempt.now, awdl_prediction::u32(pass.bytes+0x2813),
                        p.txTrial ? awdl_report::CloseCause::Follower :
                        awdl_report::CloseCause::Passive);
            shadow.finished = false;
            pass.message = 43;
        } else state.trip(awdl_report::Verification);
    } else if (!shadow.watch || (shadow.phase != awdl_shadow::Listening && shadow.phase != awdl_shadow::Accounting))
        state.trip(awdl_report::Verification);
    if (state.withdraw) pass.message = 46;
    pass.wakeUs = 4000;
    return blockOpening(p,attempt,Open::Outstanding);
}

/* The gates every opening passes, in the order their refusals are counted: our role, the
 * family's readiness and its plan for the slot, the guard around the window, and the lock
 * of the prediction. Reads the shadow's clock for the opening. */
bool AirportItlwm::openingGatesPass(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    using Gate = awdl_shadow::ReportGate;
    auto &hal = *peerHal;
    auto &rx = hal.privateRx;
    auto &shadow = p.shadow;
    auto &state = p.report;
    auto &audit = state.evidence.wake;
    auto &opening = state.evidence.opening;
    const auto &w = shadow.w;
    // Only the foreign follower path can report an opening.
    if (hal.activeTx.live && (hal.activeTx.mode == awdl_tx::Mode::Root ||
        p.txMode() == awdl_tx::Mode::Root)) return blockOpening(p,attempt,Open::RootMode);
    if (state.announced) pass.wakeUs = 50000;
    if (state.awaiting) return refuseOpening(p,pass,attempt,Gate::Awaiting);
    // Keep confirmed coverage across compatible SET 129 refreshes.
    if (!p.txTrial && state.announced && state.evidence.confirmed && p.follows() &&
        p.reportRootAudible(state.root,attempt.now)) return blockOpening(p,attempt,Open::PlanConfirmed);
    // Tree disagreement is sampled independently of successor report admission.
    if (awdl_air::same(shadow.root,p.air.master.a.root)) p.sampleTree(attempt.now);
    if (p.waitingForSuccessor(attempt.now)) return refuseOpening(p,pass,attempt,Gate::Bootstrap);
    if (p.txTrial && !p.needsPlanOpening(shadow.w.lock,attempt.now))
        return blockOpening(p,attempt,p.planOpeningGrace(shadow.w.lock,attempt.now) ? Open::PlanGrace : Open::PlanConfirmed);
    if (state.announced && state.hasSkippedTarget && state.skippedTarget == w.target)
        return refuseOpening(p,pass,attempt,Gate::SkippedTarget);
    if (!pass.clockOK) return refuseOpening(p,pass,attempt,Gate::ClockOK);
    // A pre-opening beacon or election can arrive after START.
    // Schedule the GP2 edge even if the evidence to post is still missing.
    const auto clockStart = pass.edgeNs ? peerTimeNs() : 0;
    attempt.haveStamp = shadow.clock(pass.raw, attempt.stamp);
    if (pass.edgeNs) audit.shadowClock.sample(peerTimeNs() - clockStart);
    if (shadow.phase == awdl_shadow::Listening && attempt.haveStamp && attempt.stamp < w.opening) {
        pass.openingWakeNs = pass.afterRead + (w.opening-attempt.stamp)*1000;
        pass.rootOpeningWake = false;
    }
    if (!pass.vif->hasReportPlan) return refuseOpening(p,pass,attempt,Gate::HasReportPlan);
    if (!pass.vif->hasReportPresence) return refuseOpening(p,pass,attempt,Gate::HasReportPresence);
    if (!pass.vif->hasSyncParams) return refuseOpening(p,pass,attempt,Gate::HasSyncParams);
    if (!(pass.bytes[0x8528] & 2)
        && !(state.announced && p.driverSyncRequested())
        && !(p.coldBootstrap() && awdl_prediction::u32(pass.bytes+0xcd4) == 0)
        ) return refuseOpening(p,pass,attempt,Gate::Enable, pass.bytes[0x8528]);
    if (pass.bytes[0x8a34] != 16) return refuseOpening(p,pass,attempt,Gate::AwLength, pass.bytes[0x8a34]);
    if (pass.bytes[0x8a49] != 3) return refuseOpening(p,pass,attempt,Gate::PlanStep, pass.bytes[0x8a49]);
    const auto channel = pass.bytes[0x8a4a + ((w.target/4)%16)];
    if (channel != awdl_link::channel()) return refuseOpening(p,pass,attempt,Gate::FamilySlot44, channel);
    // Retain all family and beacon gates inside a renewed session.
    auto guardFailure = awdl_report::openingGuard(shadow,shadow.protectedUs);
    if (attempt.relocking && (guardFailure == awdl_report::GuardFailure::BeforeBeacon ||
                      guardFailure == awdl_report::GuardFailure::None)) {
        const bool direct = p.relock.directLock && p.relock.directLock == w.lock &&
            p.prediction.anchors == 3 && p.prediction.series.locks == w.lock &&
            int32_t(uint32_t(w.opening)-p.relock.firstGp2) >= 0;
        guardFailure = direct ? awdl_report::GuardFailure::None : awdl_report::GuardFailure::BeforeBeacon;
    }
    // Beside 44 the session bounds the opening, as it does for our own frames there.
    if (awdl_report::guardBeside44(guardFailure,shadow.sessionOpens()) != awdl_report::GuardFailure::None) {
        // openingGuard returns the same GuardFailure enum used to size this histogram.
        ++opening.guardFail[unsigned(guardFailure)];
        return refuseOpening(p,pass,attempt,Gate::Guarded,unsigned(guardFailure));
    }
    if (!p.reportPlan(w.target)) return refuseOpening(p,pass,attempt,Gate::ReportPlan);
    if (p.prediction.anchors != 3) return refuseOpening(p,pass,attempt,Gate::Anchors);
    if (w.generation != unsigned(rx.generation)) return refuseOpening(p,pass,attempt,Gate::Generation);
    if (w.lock != p.prediction.series.locks) return refuseOpening(p,pass,attempt,Gate::Lock);
    if (memcmp(shadow.root, p.prediction.last.root, sizeof(shadow.root))) return refuseOpening(p,pass,attempt,Gate::Root);
    return true;
}

/* The election must make the opening's root the family's master: by the family's own
 * template for an active follower, by the evidence of the air for a passive one. */
bool AirportItlwm::electionAllowsOpening(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    auto &shadow = p.shadow;
    auto &state = p.report;
    attempt.t = p.familyTemplate();
    attempt.self = awdl_prediction::u32(pass.bytes+0x2813);
    // Check a post-reset 41 against the prospective root before it has a report.
    attempt.currentTreeRecovery = p.silentResetEpoch && p.silentResetEpoch == p.syncEpoch &&
        p.silentResetGeneration == p.generation && !state.announced && awdl_prediction::u32(pass.bytes+0xcd4) == 2 &&
        p.profileCheck(attempt.now,shadow.root) == awdl_report::Evidence::ProfileChecks;
    if (p.txTrial) return activeElectionAllows(p,pass,attempt);
    if (!state.evidence.confirmed) return passiveElectionAllows(p,pass,attempt);
    return true;
}

/* An active follower opens on the tree it follows; without a current election template
 * only as a bootstrap, which is rationed. */
bool AirportItlwm::activeElectionAllows(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    using Gate = awdl_shadow::ReportGate;
    auto &shadow = p.shadow;
    auto &state = p.report;
    const auto &w = shadow.w;
    if (!p.air.following()) return refuseOpening(p,pass,attempt,Gate::Bootstrap,0,Open::NotFollowing);
    if (!awdl_air::same(shadow.root,p.air.master.a.root)) return refuseOpening(p,pass,attempt,Gate::Bootstrap,0,Open::RootMismatch);
    if (!p.syncRequested) return refuseOpening(p,pass,attempt,Gate::Bootstrap,0,Open::NoSyncRequest);
    if (!p.syncEpoch) return refuseOpening(p,pass,attempt,Gate::Bootstrap,0,Open::NoSyncEpoch);
    const auto sync = awdl_prediction::u32(pass.bytes+0xcd4);
    if (sync != 2 && !(sync == 0 && (state.announced || p.coldBootstrap())))
        return refuseOpening(p,pass,attempt,Gate::SyncState,sync);
    if (p.staleOpening(w.lock,attempt.now) && !p.sync151(attempt.now).size &&
        (p.opening151FloorNs <= state.lastNative151Ns || p.opening151FloorNs <= state.bootstrap41Ns))
        p.nonRootFloorNs = p.opening151FloorNs = attempt.now;
    if (!p.hasOpening151() && !(sync == 2 && p.resumedOpening151(attempt.now))) {
        if (sync != 2 && !p.coldBootstrap()) return refuseOpening(p,pass,attempt,Gate::Bootstrap,0,Open::No151);
        if (attempt.now < state.backoffUntilNs) {
            ++state.evidence.churnBlocked;
            return refuseOpening(p,pass,attempt,Gate::Bootstrap,0,Open::BootstrapBackoff);
        }
        // Each driver retry still needs a genuine current AW and the retry guards.
        if (!attempt.currentTreeRecovery && !state.driverConfirmed && !state.bootstrapAvailable(p.opening151FloorNs)) {
            // The spent bootstrap was answered with an election this lock cannot use.
            if (!state.bootstrapRenewable(attempt.now)) return refuseOpening(p,pass,attempt,Gate::Bootstrap,0,Open::No151);
            attempt.renewedBootstrap = true;
        }
        attempt.bootstrap41 = true;
    }
    return true;
}

/* A passive report opens when the root beats our own metric, and by the way it came to
 * this opening: relocking, recovering, switching, re-announcing or the first bootstrap. */
bool AirportItlwm::passiveElectionAllows(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    using Gate = awdl_shadow::ReportGate;
    auto &hal = *peerHal;
    auto &shadow = p.shadow;
    auto &state = p.report;
    const auto &w = shadow.w;
    const auto &last = p.prediction.last;
    if (!memcmp(shadow.root, pass.vif->requestedAddress.octet, sizeof(shadow.root)))
        return refuseOpening(p,pass,attempt,Gate::Bootstrap);
    const bool current151 = p.templates.latest == 0 && p.templateEpoch && p.templateEpoch == p.syncEpoch;
    if (p.coldBootstrap() && (!(pass.bytes[0x8528] & 2) || !p.nativeEnabled) &&
        attempt.t && (!current151 || !p.current151().size))
        return refuseOpening(p,pass,attempt,Gate::Bootstrap);
    const uint32_t sync = awdl_prediction::u32(pass.bytes+0xcd4);
    // The re-arm sample can predate this opening. Monitor inputs
    // can change before 43, so budget the full ordinary draw while self is low.
    if (attempt.self <= 65 && last.metric <= 541) return refuseOpening(p,pass,attempt,Gate::UndrawnSelf, attempt.self);
    const bool beatsSelf = attempt.t && last.metric > attempt.self;
    attempt.following = current151 && beatsSelf && state.canReannounce(last, *attempt.t);
    if (attempt.relocking) {
        if (!current151 || !p.current151().size || !beatsSelf ||
            w.lock == p.relock.retiredLock || memcmp(shadow.root,p.relock.candidate,6) || !p.rootProfileValid ||
            p.strongAnchors != 3 || p.prediction.rejectStreak ||
            p.prediction.conflictUntilNs > attempt.now) return refuseOpening(p,pass,attempt,Gate::Bootstrap);
        // A retained follower may already have native S=2. Require a current
        // direct election for this root, or the ordinary S=0 bootstrap.
        const auto *e = awdl_mif::Template::election151(p.current151());
        const bool direct = awdl_mif::directElection(e,last) &&
            (attempt.t->topCounter <= last.counter || attempt.t->topCounter-last.counter <= 8);
        if ((!direct && (sync || !awdl_shadow::election(last,attempt.t).familyValid)) ||
            (sync != 0 && sync != 2)) return refuseOpening(p,pass,attempt,Gate::Bootstrap);
    } else
    if (pass.recovering) {
        if (!p.successorReady(pass.resumeReady,attempt.now) || !beatsSelf) return refuseOpening(p,pass,attempt,Gate::Bootstrap);
        if (sync != 0 && sync != 2) return refuseOpening(p,pass,attempt,Gate::SyncState,sync);
        const auto policy = p.rearm.admission(hal.stationRearmStatus(),hal.awdlChannels.generation,
            attempt.now,state.announced || state.withdraw || state.postingWithdrawal);
        if (policy != awdl_peer::RearmRefusal::None) {
            awdl_prediction::increment(p.miCensus.rearmPolicy[unsigned(policy)]);
            return blockOpening(p,attempt,Open::RearmPolicy);
        }
        attempt.following = false;
        attempt.live = true; // The family must really follow this parent through the covered close.
    } else
    if (state.switchNs) {
        // A current native adoption is independent of the old 41/43 response.
        const bool family = current151 && state.successor151 && attempt.t && attempt.t->topMetric == last.metric &&
            (attempt.t->topCounter <= last.counter || attempt.t->topCounter-last.counter <= 8);
        if (last.metric <= attempt.self || (!family && !state.liveParent(pass.bytes))) return refuseOpening(p,pass,attempt,Gate::Bootstrap);
        attempt.live = true;
    } else
    if (!attempt.following && current151 && state.canReannounceLive(pass.bytes, p.syncEpoch, last, *attempt.t)) {
        if (sync != 2) return refuseOpening(p,pass,attempt,Gate::SyncState, sync);
        attempt.live = true;
    } else if (attempt.following) {
        if (sync != 0 && sync != 2) return refuseOpening(p,pass,attempt,Gate::SyncState, sync);
    } else if (!attempt.t && p.syncEpoch) {
        // Check the current manager only when the template path has no witness.
        if (!state.liveSelfRoot(pass.bytes, pass.vif->requestedAddress.octet, last.metric)) return refuseOpening(p,pass,attempt,Gate::Bootstrap);
        if (sync) return refuseOpening(p,pass,attempt,Gate::SyncState, sync);
        attempt.bootstrapLive = true;
    } else {
        if (!beatsSelf || !awdl_shadow::election(last, attempt.t).familyValid) return refuseOpening(p,pass,attempt,Gate::Bootstrap);
        if (sync) return refuseOpening(p,pass,attempt,Gate::SyncState, sync);
    }
    return true;
}

/* The opening is at hand: it must be inside its budget, both owners of the report must
 * permit it, and a relock, a recovery or a retry is spent only now. */
bool AirportItlwm::dispatchOpening(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    using Open = awdl_report::OpenGates;
    using Gate = awdl_shadow::ReportGate;
    auto &hal = *peerHal;
    auto &shadow = p.shadow;
    auto &state = p.report;
    const auto &w = shadow.w;
    if (!attempt.haveStamp) return refuseOpening(p,pass,attempt,Gate::ClockRead);
    if (attempt.stamp < w.opening) return refuseOpening(p,pass,attempt,Gate::BeforeOpening);
    attempt.dispatch = peerTimeNs();
    attempt.dispatchBound = attempt.stamp-w.opening + (attempt.dispatch-pass.before+999)/1000;
    shadow.reportGates.dispatch(attempt.dispatchBound);
    if (attempt.dispatchBound >= awdl_report::openingBudgetUs) return refuseOpening(p,pass,attempt,Gate::DispatchBudget);
    // Check both report owners before spending any retry or bootstrap.
    attempt.audible = p.reportRootAudible(shadow.root,attempt.dispatch);
    if (!state.permitsOpening(shadow.root,attempt.dispatch,attempt.audible,p.successorLossNs != 0))
        return refuseOpening(p,pass,attempt,Gate::Bootstrap,0,attempt.now < state.backoffUntilNs ? Open::BootstrapBackoff : unsigned(Gate::Bootstrap));
    if (attempt.relocking) {
        if (p.relock.due(attempt.dispatch) || !hal.activeTx.owner.resume()) return refuseOpening(p,pass,attempt,Gate::Lock);
        p.relock.finish(attempt.dispatch,true);
        p.relock.heldReport = false;
        state.resetAttempt(false);
        state.firstOpenNs = attempt.dispatch;
        state.lastAcceptedCounter = p.prediction.last.counter;
    }
    if (pass.recovering) {
        if (attempt.dispatch-p.lostNs >= 120000000000ULL || !hal.activeTx.owner.resume()) return refuseOpening(p,pass,attempt,Gate::Lock);
        p.finishHandover(attempt.dispatch);
        state.withdrawalEpoch = p.syncEpoch;
        hal.activeTx.pause.finish(attempt.dispatch);
        ++hal.activeTx.pause.resumes;
    }
    attempt.staleOpening = p.txTrial && p.staleOpening(w.lock,attempt.dispatch);
    if (attempt.staleOpening) {
        p.retryPending = true;
        if (!p.admitRetry(attempt.dispatch)) return blockOpening(p,attempt,Open::AdmitRetry);
        ++p.staleReopens;
        ++p.staleMs[awdl_report::State::waitBin(attempt.dispatch-p.stale.firstNs)];
        state.evidence.confirmed = false;
    }
    if (p.txTrial && !state.announced && !p.admitRetry(attempt.dispatch)) return blockOpening(p,attempt,Open::AdmitRetry);
    return true;
}

/* Commits the opening: builds the 41, notes what it was opened with and why, and starts
 * the shadow's watch over the window. */
void AirportItlwm::commitOpening(awdl_peer::Input &p, ReportPass &pass, FollowerOpening &attempt)
{
    auto &shadow = p.shadow;
    auto &state = p.report;
    auto &opening = state.evidence.opening;
    const auto &w = shadow.w;
    shadow.reportGates.posted = true;
    state.notePosted();
    pass.payload.build(w.target, uint32_t(w.opening), uint32_t(w.closing), 0, shadow.root);
    const bool hasTemplate = attempt.t && attempt.t->lastValid && attempt.t->hasElection;
    const awdl_report::PostMetrics metrics = {hasTemplate, p.prediction.last.metric, attempt.self, 0,
                                             hasTemplate ? attempt.t->selfMetric : 0};
    if (!state.announced) state.markRefusalCounts(shadow.reportGates);
    if (state.switchNs) {
        ++state.switches.avoided;
        state.switches.toLock = w.lock;
        state.switchNs = 0;
        state.withdrawalEpoch = p.syncEpoch; // Scope live-close validation to this adoption.
        state.firstOpenNs = attempt.dispatch;
    }
    if (p.txTrial && !state.announced) p.openingResult = awdl_session::OpeningAttempt;
    // Capture the opening cause before retiring its pending plan state.
    const bool planReplacement = p.txTrial && p.confirmedContext() && p.confirmed.lock == w.lock &&
        ((p.planPending && p.planReopenLock == w.lock) || (attempt.staleOpening && p.stale.planRejected));
    if (p.txTrial) {
        p.countResumedOpening(attempt.dispatch);
        state.evidence.wait151.finish(attempt.dispatch);
        if (state.driverConfirmed) state.retirePending41();
        if (attempt.bootstrap41) {
            if (attempt.renewedBootstrap) state.renewBootstrap();
            state.bootstrapOutcome = awdl_report::State::BootstrapOutcome::Pending;
            state.bootstrap41Ns = attempt.dispatch;
            ++state.evidence.bootstrap41[awdl_report::Evidence::Posted];
        }
        p.planReopenLock = 0;
        p.reopeningStaleReport = attempt.staleOpening;
        p.stale = {};
        if (p.rearmStartNs) {
            ++p.rearmTo41Ms[awdl_report::State::waitBin(attempt.dispatch-p.rearmStartNs)];
            p.rearmStartNs = 0;
        }
        p.lastPlanLock = w.lock;
        p.lastPlanOpenNs = attempt.dispatch;
        p.planPending = false;
    }
    opening.restart(opening.followSince,attempt.dispatch);
    memcpy(p.reportSender,p.prediction.last.sender,sizeof(p.reportSender));
    state.open(w, shadow.root, p.generation, attempt.dispatch, unsigned(attempt.dispatchBound), p.prediction.last.counter,
               metrics, attempt.following, attempt.live, p.syncEpoch);
    // Capture manager inputs before a synchronous reply can enter.
    // Keep the successor origin even when the family changes plan before G.
    state.currentReply().parentSuccessor = p.takeoverSuccessor && p.air.following() &&
        awdl_air::same(shadow.root,p.air.master.a.root) && !awdl_air::same(shadow.root,p.lostRoot);
    state.currentReply().planReplacement = planReplacement;
    state.currentReply().currentTreeRecovery = attempt.currentTreeRecovery;
    // A committed current-tree opening releases pre-silence station bindings.
    if (attempt.currentTreeRecovery || pass.recovering) p.currentTreeRearmNs = attempt.dispatch;
    if (attempt.currentTreeRecovery) ++state.evidence.rearmCurrentTree;
    p.silentResetEpoch = 0;
    state.describeOpening(pass.bytes[0x8528],awdl_prediction::u32(pass.bytes+0xcd4),attempt.audible,attempt.bootstrap41);
    if (attempt.bootstrapLive) ++state.evidence.bootstrapLive;
    state.failedAtOpen = shadow.failedGrants;
    shadow.watch = true;
    shadow.finished = false;
    pass.message = 41;
    pass.wakeUs = 4000;
}

/* Posts the follower's 41 or 43 and judges what came back: the post is synchronous, and a
 * SET, a scan or a teardown can retire the grant while it runs. True: the interface was
 * replaced during the post and the pass ends without arming a wake. */
bool AirportItlwm::postFollowerReport(ReportPass &pass)
{
    auto &hal = *peerHal;
    auto &rx = hal.privateRx;
    pass.vif->retain();
    if (!reportVif) { pass.vif->retain(); reportVif = pass.vif; }
    reportPosting = true;
    if (hal.activeTx.live) hal.activeTx.event(peerTimeNs(),ItlIwx::ActiveTx::Report,pass.message);
    if (pass.message == 41) pass.vif->postMessage(41, pass.payload.open, sizeof(pass.payload.open));
    else pass.vif->postMessage(43, pass.payload.close, sizeof(pass.payload.close));
    reportPosting = false;
    // Reentrant SET, scan or teardown can retire the grant during the post.
    if (reportVif != pass.vif) { pass.vif->release(); return true; }
    const bool same = !awdlStopping && fAWDLInterface == pass.vif && !pass.vif->retiring &&
        awdlState == awdl::State::Up && peerManager(pass.vif) == pass.manager;
    // Bound the entire synchronous 41, including the gap between committing
    // its slot and entering the family. An uncertain dispatch cannot verify.
    uint32_t returned = 0, returnReadUs = 0;
    const bool bounded = pass.message == 41 && same && hal.rxClock(returned, returnReadUs);
    bool withdraw = false;
    hal.withPeer([&](awdl_peer::Input &p) {
        if (pass.message == 41) {
            auto &row = p.report.evidence.posts[p.report.openIndex % 64];
            row.returnBoundUs = bounded ? returned - uint32_t(row.opening) : UINT32_MAX;
            // An unbounded return overrides even a reentrant loss of lock.
            if ((!p.report.withdraw || bounded || p.report.evidence.reason == awdl_report::LockLost) &&
                row.returnBoundUs >= awdl_shadow::guard)
            {
                if (p.txTrial) {
                    p.report.takeoverClose = {}; // An unbounded 41 cannot leave a covered 43 to post.
                    p.skipDriverOpening();
                }
                else
                p.report.trip(awdl_report::Verification);
            }
        }
        // Sample the actual post-41 manager bit. The next RX need not precede the close.
        if (same && pass.message == 41 && p.txTrial && p.follows() && !p.report.withdraw)
            p.nativeEnabled = (pass.bytes[0x8528] & 2) != 0;
        if (p.txTrial) {
            if (same) {
                const auto now = peerTimeNs();
                p.sampleNativeEnable(pass.bytes[0x8528]&2,now);
                hal.activeTx.observeNative(now,!!(pass.bytes[0x8528]&2));
            }
            p.nativeDataGate = same && (pass.bytes[0x8528]&2) && awdl_prediction::u32(pass.bytes+0xcd4) == 2;
            if (same && pass.message == 43 && hal.rxLifetime()) {
                const bool wasConfirmed = p.report.evidence.confirmed;
                const auto now = peerTimeNs();
                p.confirmDriverReport(now,unsigned(rx.generation),awdl_prediction::u32(pass.bytes+0xcd4));
                if (wasConfirmed && !p.report.withdraw) p.saveConfirmedPlan(now);
            }
            withdraw = p.report.withdraw;
            return;
        }
        if (same && !p.report.withdraw && (!(pass.bytes[0x8528] & 2) || awdl_prediction::u32(pass.bytes+0xcd4) != 2))
            p.report.trip(awdl_report::FamilySync);
        if (same && p.report.liveReannouncing && pass.message == 43 && !p.report.withdraw)
            p.report.confirmLiveClose(p.follows() && p.report.window.generation == unsigned(rx.generation) &&
                p.report.liveParent(pass.bytes), awdl_prediction::u32(pass.bytes+0xcd4) == 2 &&
                p.syncEpoch == p.report.withdrawalEpoch);
        else if (same && p.report.reannouncing && !p.report.withdraw)
            p.report.checkConfirmation(awdl_prediction::u32(pass.bytes+0xcd4) == 2);
        if (!p.report.switchNs)
        if (!p.relock.since && !p.scanHold)
        if (same && !p.follows()) p.report.invalidate(awdl_report::WithdrawCause::Follows);
        withdraw = p.report.withdraw;
    });
    if (!same || withdraw) withdrawReport();
    else if (pass.message == 41 && hal.activeTx.live) hal.serviceArmAtOpening(awdlBSSID);
    if (same && !withdraw && pass.message == 43 && hal.activeTx.live &&
        hal.activeTx.mode == awdl_tx::Mode::Idle) hal.updateArmMode();
    pass.vif->release();
    return false;
}
