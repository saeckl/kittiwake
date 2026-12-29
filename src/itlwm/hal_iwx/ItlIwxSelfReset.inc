// SPDX-License-Identifier: GPL-2.0
// Included by ItlIwxBz.inc.
//
// The holds that took the place of ends "for the boot" (SelfReset.hpp): where they are
// published and lifted. What ends a feature begins its hold at the place of the end
// (selfResetBegin), or, for a state that a model sets by itself, when it is first seen
// here (selfResetTend). All of them lift here: once a second by the clock of received
// frames (selfResetTick), and the receive path's latch on its own tick (liftReceiveLatch),
// which is the context its siblings liftRestartLatch and liftOpeningLimit run in.
//
// Troubleshooting. A hold that does not lift although its time is over waits for its
// second condition: NAN after a fault and the proof by completion for a restarted device,
// the receive path for being down with nothing of the old arm at the device. The reader
// says which. A start of NAN or of its link that stays failed with no hold at all left a
// step in the device that it could not take back: the station's leave removes it.

void ItlIwx::selfResetPublish()
{
    if (!pci.pa_tag) return;
    selfReset.record(iwx_boot_time_ns()/1000, selfResetRecord);
    pci.pa_tag->setProperty("KGP_BE200_SELF_RESET", selfResetRecord, sizeof(selfResetRecord));
}

void ItlIwx::selfResetBegin(self_reset::Latch latch)
{
    selfReset[latch].begin(uint32_t(com.sc_generation), iwx_boot_time_ns()/1000);
}

bool ItlIwx::selfResetLift(self_reset::Latch latch)
{
    return selfReset[latch].lift(uint32_t(com.sc_generation), iwx_boot_time_ns()/1000);
}

bool ItlIwx::selfResetTend(self_reset::Latch latch, bool ended)
{
    return selfReset[latch].tend(ended, uint32_t(com.sc_generation), iwx_boot_time_ns()/1000);
}

/* Every received frame; works once a second. The frames of the station are the one clock
 * that runs whenever a hold matters: without a joined station nothing of this is used. */
void ItlIwx::selfResetTick()
{
    const uint64_t now = iwx_boot_time_ns();
    if (now < selfResetLookNs) return;
    selfResetLookNs = now + 1000000000ULL;
    liftNanStartHolds();
    nanLinkChannelTend();
    liftNanHolds();
    liftTransmitHolds();
    // The receive path's latch lifts on its own tick, which a latched path does not keep
    // running: wake it once the hold is over. Where it was the timer that could not be
    // made, this makes it.
    if (!receiveLatchLifts()) selfReset[self_reset::ReceivePath].cameBack(); // a restart lifted it
    else {
        selfResetBegin(self_reset::ReceivePath);
        if (selfReset[self_reset::ReceivePath].over(uint32_t(com.sc_generation), now/1000)) rxArm(1);
    }
    selfResetPublish();
}

/* A start that is held is asked again when its hold is over. NAN itself: closed after a
 * device fault during one of its commands (on another device generation), or failed at a
 * step the device refused. The NAN link: failed at a refused step. Without this each
 * waited for the next association of the station. */
void ItlIwx::liftNanStartHolds()
{
    auto *sc = &com;
    if (sc->sc_ic.ic_state != IEEE80211_S_RUN || !(sc->sc_flags & IWX_FLAG_STA_ACTIVE) || fBzFault) return;
    const bool sameDevice = nanGeneration == sc->sc_generation;
    // A start that came through by another way (the next association, the wake of a rest)
    // ends its hold.
    if (nanState == kgp_bz::NanRunning) selfReset[self_reset::NanStart].cameBack();
    if (nanLinkState == kgp_bz::NanLinkUp) selfReset[self_reset::NanLinkStart].cameBack();
    if (nanState == kgp_bz::NanRunning && nanLinkState == kgp_bz::NanLinkFailed && sameDevice &&
        selfResetLift(self_reset::NanLinkStart)) {
        nanLinkState = kgp_bz::NanLinkIdle;
        iwx_add_task(sc, systq, &nanLinkTask);
    }
    const bool failed = nanState == kgp_bz::NanFailed;
    if (!fNan[kgp_bz::NanClosed] && !failed) return;
    if (fNan[kgp_bz::NanClosed]) {
        if (!selfResetLift(self_reset::NanClosed)) return;
        fNan[kgp_bz::NanClosed] = 0;
    }
    if (failed && sameDevice) {
        if (!selfResetLift(self_reset::NanStart)) return;
        nanState = kgp_bz::NanIdle; // the failed start took back all it had added: the books are empty
    }
    if (nanState != kgp_bz::NanIdle) { nanPublish(); return; }
    fNan[kgp_bz::NanQueued] = 0;
    nanNextNs = iwx_boot_time_ns() + kgp_bz::NanFirstTryNs;
    nanWanted = true;
    fNan[kgp_bz::NanWanted] = 1;
    nanPublish();
}

/* What the NAN link does without after a refusal or a failed removal comes back. */
void ItlIwx::liftNanHolds()
{
    bool changed = false;
    if (fNan[kgp_bz::NanRxBaOff] && selfResetLift(self_reset::RxBlockAck)) {
        fNan[kgp_bz::NanRxBaOff] = 0;
        // Three silent sessions in a row ended it; after the hold they are counted anew.
        for (auto &peer : nanRxBa) peer.silentRun = 0;
        changed = true;
    }
    if (fNan[kgp_bz::NanRechoiceOff] && selfResetLift(self_reset::PeerRechoice)) { fNan[kgp_bz::NanRechoiceOff] = 0; changed = true; }
    // The next start of the link sends the flag, and the filter, once more.
    if (nanMacGroupOff && selfResetLift(self_reset::MacGroupFrames)) nanMacGroupOff = false;
    if (nanMcastOff && selfResetLift(self_reset::MulticastFilter)) nanMcastOff = false;
    if (changed) nanPublish();
}

/* The transmit models switch themselves off (a fault with a frame at the device, a proof
 * that failed): the hold begins when that is first seen here. */
void ItlIwx::liftTransmitHolds()
{
    if (selfResetTend(self_reset::RouteBundles, peerQueue.longEnd == awdl_peerq::State::LongFault)) peerQueue.longAgain();
    if (selfResetTend(self_reset::CompletionProof, completionProof.off)) completionProof.again();
    if (selfResetTend(self_reset::DataBundles, dataBundling.off)) dataBundling.again();
    // A step that is locked while bundles are off altogether waits for them: its own hold
    // is over without a return.
    if (dataBundling.off) selfReset[self_reset::BundleStep].drop();
    else if (selfResetTend(self_reset::BundleStep, dataBundling.tierLocked)) dataBundling.unlockStep();
}

// The reasons a latch of the receive path lifts for in place, after a hold. A failed
// command is among them only where it was memory that failed (the path's timer or its
// queue could not be made): every other one asked for the restart of the device, whose
// stop lifts the latch (liftRestartLatch).
bool ItlIwx::receiveLatchLifts() const
{
    const unsigned latch = privateRx.latch;
    return latch == RxDeadline || latch == RxSession || latch == RxAddress ||
        (latch == RxCommand && privateRx.status == ENOMEM);
}

/* A receive path latched for a deadline, a refused session, an address or memory does
 * not stay latched until a restart of the device. After its
 * hold it lifts in place, on the proof the lift after a restart asks for: the path is
 * down and nothing of the ended arm is at the device or on its way there. A path that
 * does not come to that stays latched, and the next restart of the device lifts it. */
void ItlIwx::liftReceiveLatch()
{
    auto &rx = privateRx;
    if (!receiveLatchLifts()) return;
    selfResetBegin(self_reset::ReceivePath);
    if (!selfReset[self_reset::ReceivePath].over(uint32_t(com.sc_generation), iwx_boot_time_ns()/1000)) return;
    // A restart that is under way lifts the latch by its own rule.
    if (activeTx.coverageTrial.channelSwitch.recovery.pending()) return;
    // Down as an ordinary close leaves the path. Its epoch stays set until the device is
    // stopped and is no part of this: it only says that the path was open in this life of
    // the device, and it is set through every close and new opening.
    const bool pathDown = !rx.stage && !rx.busy && !rx.session && !rx.holds;
    const unsigned blocker = awdl_switch::Recovery::blocker(pathDown,
        fBzFault || fPc1Fault || fPc1Suspended || (com.sc_flags & (IWX_FLAG_SHUTDOWN | IWX_FLAG_HW_ERR)),
        activeTx.live || activeTx.preparing, activeTx.identity || activeTx.qid >= 0, activeTx.owner.fence.pending,
        activeTx.owner.dmaOutstanding(), armTxPending(), txSession.needsEnd);
    // No stop of the device proves the removal of the ended arm here: it must have completed.
    const bool removalOpen = txSession.arms && !activeTx.removalUs;
    if (blocker || removalOpen || txSession.terminal) { ++receiveLatchWaits; return; }
    selfResetLift(self_reset::ReceivePath);
    rx.latch = 0;
    rx.closing = false;
    // The arm that ended with the latch counts as ended; a new arm needs a new ticket.
    txSession.authorized = false;
    if (txSession.arms && !txSession.clean(activeTx.reason)) txSession.softTrip = activeTx.reason;
    rxTransition(RxIdle);
    rxPublish();
}
