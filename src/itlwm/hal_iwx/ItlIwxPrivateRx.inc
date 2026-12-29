// SPDX-License-Identifier: GPL-2.0
// The private receive path of the AWDL support: member functions of ItlIwx, included by
// ItlIwx.cpp. It holds the path's timer and tick (rxArm, rxTick), the family's wish and the
// health check (rxWanted, rxHealthy), the firmware steps that open and close the path
// (rxStep, rxClose), the flush of the arm's TX queue and its answer, the session
// notification, the sorting of received frames (rxConsume) with the hand-up of peers' data,
// and the address-free diagnostics dictionary "AWDLPrivateRx" (rxPublish and its helpers).
// Command layouts/order derived from R49, Copyright (c) 2026 KGP, and the
// Intel Linux firmware interface. See docs/PROVENANCE.md.
#include <sys/random.h>

// Default IOTimerEventSource uses a sleepable thread call under this same
// workloop gate. The interrupt event source can run during commandSleep.
void ItlIwx::rxArm(unsigned delay)
{
    // After the driver's stop removed the timer, none is ever made again.
    if (rxTimerRemoved) return;
    if (!rxTimer) {
        rxTimer = IOTimerEventSource::timerEventSource(this, [](OSObject *owner, IOTimerEventSource *timer) {
            auto *iwx = static_cast<ItlIwx *>(owner);
            iwx->retain();
            // An RX hint can advance the armed tick, never replace its deadline.
            if (iwx->rxTimer == timer && (iwx->activeTx.live || iwx->activeTx.preparing))
                iwx->scheduleSessionTick(1);
            else
            if (iwx->rxTimer == timer) {
                iwx->privateRx.nextTickMS = 1000;
                iwx->rxTick();
                if (iwx->rxTimer == timer) {
                    const auto now = iwx_boot_time_ns();
                    if (now - iwx->privateRx.lastPublish >= 1000000000ULL) {
                        iwx->privateRx.lastPublish = now;
                        iwx->rxPublish();
                        // A TX flood can stop deliveries before the first station toggle.
                        bool recovery = false;
                        iwx->withPeer([&](awdl_peer::Input &p) {
                            recovery = p.needsRecovery();
                         });
                        if (recovery) awdl_peer::wakePeer(*iwx, now, 1000);
                    }
                    const auto &rx = iwx->privateRx;
                    // Later native timers may issue requests after sync is disabled.
                    bool observe = false;
                    iwx->withPeer([&](awdl_peer::Input &p) { observe = p.started; });
                    bool lifting = false;
                    lifting = iwx->activeTx.coverageTrial.channelSwitch.recovery.waiting();
                    if (rx.needsTick() || observe || lifting) timer->setTimeoutMS(rx.nextTickMS);
                }
            }
            iwx->release();
        });
        if (!rxTimer || getMainWorkLoop()->addEventSource(rxTimer) != kIOReturnSuccess) {
            OSSafeReleaseNULL(rxTimer);
            privateRx.latch = RxCommand;
            privateRx.status = ENOMEM;
            rxTransition(RxCommand);
            rxPublish();
            return;
        }
    }
    rxTimer->setTimeoutMS(delay);
}

void ItlIwx::rxRemoveTimer()
{
    rxTimerRemoved = true;
    // Nothing of this load holds a later one back: its bounds are rates
    // (CountPerStretch.hpp), and a new load starts the device anew.
    tripArm(awdl_tx::Trip::Sleep);
    detachArmTimers();
    // The recovery budget refills and is deliberately not carried to a new attachment.
    uint32_t reason = 0;
    withPeer([&](awdl_peer::Input &p) { reason = p.report.evidence.reason; });
    if (reason && com.sc_pcitag) com.sc_pcitag->setProperty("AWDLReportRetired", reason, 32);
    // The link's timers retire with the private path.
    nanRest.gone(iwx_boot_time_ns()/1000);
    nanPlan.gone(iwx_boot_time_ns()/1000);
    if (nanRestTimer) {
        nanRestTimer->cancelTimeout();
        nanRestTimer->disable();
        getMainWorkLoop()->removeEventSource(nanRestTimer);
        OSSafeReleaseNULL(nanRestTimer);
    }
    if (nanHoldTimer) {
        nanHoldPending = nanHoldOpen = false;
        nanHoldTimer->disable();
        getMainWorkLoop()->removeEventSource(nanHoldTimer);
        OSSafeReleaseNULL(nanHoldTimer);
    }
    if (nanPeerSwapTimer) {
        nanPeerSwapRetry.settled(false);
        nanPeerSwapTimer->cancelTimeout();
        nanPeerSwapTimer->disable();
        getMainWorkLoop()->removeEventSource(nanPeerSwapTimer);
        OSSafeReleaseNULL(nanPeerSwapTimer);
    }
    if (!rxTimer) return;
    rxTimer->disable();
    getMainWorkLoop()->removeEventSource(rxTimer);
    OSSafeReleaseNULL(rxTimer);
}

static constexpr uint64_t rxSecond = 1000000000ULL;
// The session-window implementation is kept for its test
// fixtures. Only a qualified shadow target can request a production ADD.
static constexpr bool rxSessionWindows = false;

void ItlIwx::peerRevoke()
{
    withPeer([](awdl_peer::Input &p) { p.revoke(iwx_boot_time_ns()); });
}

/* True when a scan request is not to become a scan: an AirDrop session runs on the NAN link.
 * Decided for each request by the same rule at its origin and at its admission, in the gate,
 * with no token between the two. A scan that is let pass keeps that until a scan really
 * starts (rxDeferScan), so a request that starts none does not use it up. */
bool ItlIwx::nanScanHeld(bool origin)
{
    const uint64_t now = iwx_boot_time_ns();
    const auto choice = kgp_bz::nanScanChoice(activeTx.live, now, nanToUsNs, nanScanHeldSinceNs,
        uint64_t(KGP_BE200_NAN_SCAN_HOLD) * 1000000000ULL);
    if (choice == kgp_bz::NanScanFree) { nanScanHeldSinceNs = 0; nanScanPass = false; return false; }
    if (choice == kgp_bz::NanScanPass) nanScanPass = true;
    if (nanScanPass) return false;
    if (!nanScanHeldSinceNs) nanScanHeldSinceNs = now;
    if (origin) ++fNan[kgp_bz::NanScansHeld];
    return true;
}

void ItlIwx::peerScan(bool roaming)
{
    // Even an early-return SET interrupts a live grant at origin.
    if (!getMainWorkLoop()->inGate()) {
        getMainCommandGate()->runAction([](OSObject *, void *owner, void *roam, void *, void *) -> IOReturn {
            static_cast<ItlIwx *>(owner)->peerScan(bool(uintptr_t(roam)));
            return kIOReturnSuccess;
        }, this, reinterpret_cast<void *>(uintptr_t(roaming)));
        return;
    }
    if (nanScanHeld(true)) return; // No trip; the request is answered from the cache.
    const bool armedOrigin = activeTx.live;
    tripArm(awdl_tx::Trip::Scan,roaming ? awdl_tx::ScanSource::Roam : awdl_tx::ScanSource::Host);
    if (armedOrigin) {
        // A seventh pause may already have ended the arm. Charge this origin
        // only to the armed policy and give the passive span a fresh baseline.
        withPeer([](auto &p) {
            const auto now = iwx_boot_time_ns();
            if (p.recordScanRequest(now)) awdl_peer::count(p.stats.scanBursts);
            p.burstStartNs = now;
        });
        return;
    }
    withPeer([](awdl_peer::Input &p) { p.scan(iwx_boot_time_ns()); });
    if (activeTx.pause.active()) return; // Keep stage 6 through scan.
    if (privateRx.session) {
        privateRx.closing = true;
        if (rxTimer) rxTimer->setTimeoutMS(1);
    }
}

void ItlIwx::peerStationChange()
{
    // Serialize the wake with peer-timer removal, including net80211 callers.
    if (!getMainWorkLoop()->inGate()) {
        getMainCommandGate()->runAction([](OSObject *, void *owner, void *, void *, void *) -> IOReturn {
            static_cast<ItlIwx *>(owner)->peerStationChange();
            return kIOReturnSuccess;
        }, this);
        return;
    }
    bool wake = false;
    if (activeTx.live || activeTx.preparing) {
        // The RUN/BSS notification precedes any confirmed deauthentication.
        withPeer([&](auto &) { awdlChannels.leaveStation(); });
        return;
    }
    withPeer([&](awdl_peer::Input &p) {
        // A lost lock, incompatible plan or decline needs a new station fence.
        if (!awdlChannels.stationFenced && awdl_report::needsStationFence(p.report.evidence.reason))
            p.rearm.stationAfterFamilyTrip = true;
        // Trip before revoking the outstanding report window.
        if (!awdlChannels.stationFenced || p.started) p.report.trip(awdl_report::Station);
        if (!awdlChannels.stationFenced) p.rearm.tracking = true;
        wake = p.rearm.tracking;
        p.rearm.interrupt(awdl_peer::RearmRefusal::Fenced);
        awdlChannels.leaveStation(); // Retire concurrent permission before BSS replacement.
        if (p.monitoring()) p.trip(awdl_peer::StationChange,false,iwx_boot_time_ns());
        else p.revoke(iwx_boot_time_ns());
    });
    if (wake) awdl_peer::wakePeer(*this, iwx_boot_time_ns(), 1000);
}
// The controller drain holds the main gate and the peer lock here.
awdl_tx::PauseHistory::Block ItlIwx::stationScanBlock()
{
    using P = awdl_tx::PauseHistory;
    if (privateRx.deferredScan) return P::Deferred;
    if (privateRx.scanCalls) return P::ScanCall;
    if (com.sc_ic.ic_mgt_timer) return P::Management;
    if (com.sc_flags & (IWX_FLAG_SCANNING | IWX_FLAG_BGSCAN)) return P::FirmwareScan;
    if (com.sc_ic.ic_flags & IEEE80211_F_BGSCAN) return P::NetScan;
    return P::Ready;
}
awdl_peer::RearmRefusal ItlIwx::stationRearmStatus()
{
    using R = awdl_peer::RearmRefusal;
    if (awdlChannels.stationFenced) return R::Fenced;
    const auto primary = awdlStationPrimary();
    if (!primary || (com.sc_ic.ic_bss->ni_associd & 0x3fff) > IEEE80211_AID_MAX || fBzFault || fPc1Suspended || fPc1Fault || privateRx.latch) return R::NotRun;
    if (!awdl_switch::served(primary)) return R::WrongPrimary;
    if (privateRx.deferredScan || privateRx.scanCalls || com.sc_ic.ic_mgt_timer ||
        (com.sc_flags & (IWX_FLAG_SCANNING | IWX_FLAG_BGSCAN)) ||
        (com.sc_ic.ic_flags & IEEE80211_F_BGSCAN)) return R::ScanOrRoam;
    if (!awdlChannels.countryReady()) return R::Country;
    // Beside a link on 149 the station may be on a radar channel: nothing of ours is sent there.
    if (!awdlChannels.freshConcurrent44() || !isset(com.sc_ic.ic_chan_active, awdl_link::wire()) ||
        (awdl_link::wire() == awdl_link::lower && (com.sc_ic.ic_bss->ni_chan->ic_flags & IEEE80211_CHAN_DFS))) return R::Profile;
    return R::None;
}
static constexpr unsigned rxDurationTU = 100;
static_assert(sizeof(iwx_session_prot_cmd) == 24 && sizeof(iwx_session_prot_notif) == 16,
              "GL92 session protection v2/v3");

void ItlIwx::rxTransition(RxReason why)
{
    privateRx.reason = why;
    privateRx.transition = iwx_boot_time_ns();
}

bool ItlIwx::rxDeferScan(bool cacheOnly)
{
    auto &rx = privateRx;
    // The state of the hold is read and written in the gate only. This object is the
    // action's first own argument, not the gate's owner.
    if (!getMainWorkLoop()->inGate())
        return getMainCommandGate()->runAction([](OSObject *, void *owner, void *cache, void *, void *) -> IOReturn {
            return static_cast<ItlIwx *>(owner)->rxDeferScan(bool(uintptr_t(cache))) ? kIOReturnSuccess : kIOReturnError;
        }, this, reinterpret_cast<void *>(uintptr_t(cacheOnly))) == kIOReturnSuccess;
    if (nanScanHeld(false)) return true; // no scan starts
    // On the work loop's thread nothing can be sent. The request is kept, with its kind.
    // The worker takes the windows out of the schedule and hands the request to the replay below.
    if (nanSixDefer(cacheOnly)) return true;
    if (!getMainWorkLoop()->onThread() || (!rx.stage && !rx.busy) || fBzFault) {
        // A scan starts now. One that was let pass during a session is counted and used up here.
        if (nanScanPass) { nanScanPass = false; nanScanHeldSinceNs = 0; ++fNan[kgp_bz::NanScansPassed]; }
        return false;
    }
    tripArm(cacheOnly ? awdl_tx::Trip::Scan : awdl_tx::Trip::Roam);
    // Roaming takes precedence if a cache refresh and a roaming scan coincide.
    rx.cacheScan = cacheOnly && (!rx.deferredScan || rx.cacheScan);
    withPeer([](awdl_peer::Input &p) {
        if (p.txPaused) return;
        if (p.report.outstanding) p.report.trip(awdl_report::Scan);
    });
    // The paused producer already revoked its window.
    if (!activeTx.pause.scanning())
        peerRevoke();
    rx.deferredScan = true;
    if (!activeTx.pause.active())
        rx.closing = true;
    if (rxTimer) rxTimer->setTimeoutMS(1);
    return true;
}

// The one admission entry: every power change, SET 117 and removal of the interface reports
// the family's wish here, also from inside a family request. It records the wish and opens
// or closes the path; it posts nothing to the family.
void ItlIwx::rxWanted(bool enable, const uint8_t *vif, int syncSet)
{
    if (!bzDevice() || !getMainWorkLoop()->inGate()) return;
    auto &rx = privateRx;
    if (syncSet == 1) ++rx.syncTrue;
    if (syncSet == 0) ++rx.syncFalse;
    if (enable) ++fBzArm[kgp_bz::ArmWanted]; // Admitted on firmware c107.
    if (syncSet == -2) enable = false;
    // A live arm can retain RX after a family disable.
    nanRest.family(enable, iwx_boot_time_ns()/1000);
    nanRestArm();
    // Sample the actual manager bit before a policy change can retire the arm.
    if (sampleFamily && (enable != rx.wanted || syncSet >= 0)) {
        const auto family = sampleFamily(getController());
        if (family.valid) withPeer([&](auto &p) { p.sampleNativeEnable(family.flags & 2,iwx_boot_time_ns()); });
    }
    // A new disable during the idle interval restarts the quiet clock.
    txSession.familyEnable(enable,!rx.wanted || syncSet == 1 || (enable && memcmp(vif,rx.vif,6)));
    if (rx.wanted && !enable && txSession.waiting(activeTx.reason))
        txSession.causeNs = iwx_boot_time_ns();
    using Session = awdl_tx::ArmSession;
    if (syncSet == -2) endArmForStationRemoval(Session::VifRemoved);
    else if (vif && rx.wanted && memcmp(vif,rx.vif,6)) endArmForStationRemoval(Session::IdentityReplaced);
    else if (activeTx.live || activeTx.preparing) {
        activeTx.syncDisabled = !enable;
        if (!enable) return; // Keep RX ownership while all new TX is fenced.
        if (txTimer) activeTx.timerResult(txTimer->setTimeoutUS(1));
    }
    if (enable) memcpy(rx.vif, vif, sizeof(rx.vif));
    if (enable) nanAddressSet(); // The link waits for this address.
    if (rx.wanted && !enable) {
        peerRevoke();
        if (!activeTx.pause.active())
            rx.closing = true;
        rxTransition(RxDisabled);
    }
    const bool changed = enable != rx.wanted;
    rx.wanted = enable;
    if (changed) {
        // A new wish of the family begins the driver's own tries anew.
        if (enable) { selfArmTries = 0; selfArmNextNs = 0; }
        rx.lastGateChange = iwx_boot_time_ns();
        if (rx.needsTick()) rxArm(1);
    }
    if (com.sc_pcitag) rxPublish();
}

bool ItlIwx::rxLifetime()
{
    return privateRx.generation == com.sc_generation && privateRx.reset == fPc1ResetEpoch &&
        fBzHardwareOwned && !fPc1Suspended && !fPc1Fault;
}

bool ItlIwx::rxHealthy()
{
    auto &rx = privateRx;
    auto &ic = com.sc_ic;
    auto *ni = ic.ic_bss;
    constexpr unsigned required = IWX_FLAG_MAC_ACTIVE | IWX_FLAG_BINDING_ACTIVE |
        IWX_FLAG_STA_ACTIVE | IWX_FLAG_MLD_TXQ_ACTIVE;
    constexpr unsigned conflicts = IWX_FLAG_HW_ERR | IWX_FLAG_RFKILL | IWX_FLAG_SHUTDOWN |
        IWX_FLAG_SCANNING | IWX_FLAG_BGSCAN | IWX_FLAG_TXFLUSH | IWX_FLAG_TE_ACTIVE;
    if (!rx.wanted || rx.closing || rx.latch || rx.holds || !bzCommandReady(&com) ||
        !fBzAdmitted || fPc1Fault || fPc1Suspended || fTx2IBlocked || com.sc_mld_txq_failed ||
        ic.ic_opmode != IEEE80211_M_STA || ic.ic_state != IEEE80211_S_RUN ||
        com.ns_nstate != IEEE80211_S_RUN || ic.ic_mgt_timer || (ic.ic_flags & IEEE80211_F_BGSCAN) ||
        (com.sc_flags & conflicts) || (com.sc_flags & required) != required ||
        !ni || !ni->ni_port_valid || !(ni->ni_associd & 0x3fff) ||
        !ni->ni_chan || ni->ni_chan == IEEE80211_CHAN_ANYC) return false;
    auto *phy = reinterpret_cast<iwx_node *>(ni)->in_phyctxt;
    if (phy != &com.sc_phyctxt[0] || phy->id != 0 || phy->channel != ni->ni_chan) return false;
    unsigned channel = ieee80211_chan2ieee(&ic, ni->ni_chan);
    if (ni->ni_chan->ic_freq != 2437 && ni->ni_chan->ic_freq != 5220 &&
        ni->ni_chan->ic_freq != 5745 && !awdl_switch::away(channel)) return false;
    return (!rx.stage && !rx.busy) || (rxLifetime() && channel == rx.channel &&
                                      !memcmp(rx.ap, ni->ni_bssid, 6));
}

/* The conditions of rxHealthy() one by one, in its order. 0 is
 * healthy; any other number names the first false condition. It decides
 * nothing: rxHealthy() above stays the check. A host test keeps the two in step. */
unsigned ItlIwx::rxHealthCode()
{
    auto &rx = privateRx;
    auto &ic = com.sc_ic;
    auto *ni = ic.ic_bss;
    constexpr unsigned required = IWX_FLAG_MAC_ACTIVE | IWX_FLAG_BINDING_ACTIVE |
        IWX_FLAG_STA_ACTIVE | IWX_FLAG_MLD_TXQ_ACTIVE;
    constexpr unsigned conflicts = IWX_FLAG_HW_ERR | IWX_FLAG_RFKILL | IWX_FLAG_SHUTDOWN |
        IWX_FLAG_SCANNING | IWX_FLAG_BGSCAN | IWX_FLAG_TXFLUSH | IWX_FLAG_TE_ACTIVE;
    if (!rx.wanted) return 1;
    if (rx.closing) return 2;
    if (rx.latch) return 3;
    if (rx.holds) return 4;
    if (!bzCommandReady(&com)) return 5;
    if (!fBzAdmitted) return 6;
    if (fPc1Fault) return 7;
    if (fPc1Suspended) return 8;
    if (fTx2IBlocked) return 9;
    if (com.sc_mld_txq_failed) return 10;
    if (ic.ic_opmode != IEEE80211_M_STA) return 11;
    if (ic.ic_state != IEEE80211_S_RUN) return 12;
    if (com.ns_nstate != IEEE80211_S_RUN) return 13;
    if (ic.ic_mgt_timer) return 14;
    if ((ic.ic_flags & IEEE80211_F_BGSCAN)) return 15;
    if ((com.sc_flags & conflicts)) return 16;
    if ((com.sc_flags & required) != required) return 17;
    if (!ni) return 18;
    if (!ni->ni_port_valid) return 19;
    if (!(ni->ni_associd & 0x3fff)) return 20;
    if (!ni->ni_chan) return 21;
    if (ni->ni_chan == IEEE80211_CHAN_ANYC) return 22;
    auto *phy = reinterpret_cast<iwx_node *>(ni)->in_phyctxt;
    if (phy != &com.sc_phyctxt[0]) return 23;
    if (phy->id != 0) return 24;
    if (phy->channel != ni->ni_chan) return 25;
    unsigned channel = ieee80211_chan2ieee(&ic, ni->ni_chan);
    if (ni->ni_chan->ic_freq != 2437 && ni->ni_chan->ic_freq != 5220 &&
        ni->ni_chan->ic_freq != 5745 && !awdl_switch::away(channel)) return 26;
    if (!rx.stage && !rx.busy) return 0;
    if (!rxLifetime()) return 27;
    if (channel != rx.channel) return 28;
    if (memcmp(rx.ap, ni->ni_bssid, 6)) return 29;
    return 0;
}

/* Called where a decision is about to be taken on rxHealthy(). Notes a false
 * condition with the device flags of that moment, and publishes. */
void ItlIwx::rxHealthNote(unsigned site)
{
    const unsigned code = rxHealthCode();
    if (!code) return;
    kgp_bz::healthNote(fBzHealth, code, site, com.sc_flags);
    if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_C107_HEALTH", fBzHealth, sizeof(fBzHealth));
}

// Definite listen outcomes retire only the measurement.
void ItlIwx::rxLatch(RxReason why)
{
    auto &rx = privateRx;
    tripArm(why == RxDeadline ? awdl_tx::Trip::Timeout : awdl_tx::Trip::UnknownOwner);
    peerRevoke();
    if (!rx.latch) rx.latch = why;
    rx.closing = true;
    rxTransition(why);
}

void ItlIwx::rxFault(RxReason why, int error)
{
    rxLatch(why);
    privateRx.status = error;
    if (!rxLifetime() || (com.sc_flags & IWX_FLAG_SHUTDOWN)) return;
    bzFail(33, error);
    task_add(systq, &com.init_task);
}

// A restart of the device without a fault of its own. The stop that comes with it is the
// proof that the device holds nothing of ours any more.
void ItlIwx::rxRestartDevice()
{
    if (!(com.sc_flags & IWX_FLAG_SHUTDOWN)) task_add(systq,&com.init_task);
}

// A host proof failure retires AWDL. Restart only on device evidence.
void ItlIwx::reportCloseFault(int error)
{
    auto &arm = activeTx;
    const auto &fence = arm.owner.fence;
    if (!rxLifetime() || resetScheduled || (com.sc_flags & IWX_FLAG_SHUTDOWN)) return;
    if (firmwareErrorSeen) countDeviceReset(FirmwareError);
    else if (fence.doorbell && !fence.transportReply && !fence.answered &&
             iwx_boot_time_ns() >= arm.coverageTrial.txStartedNs+awdl_tx::TxOwner::heldDeadlineNs)
        countDeviceReset(FlushUnacked);
    else {
        privateRx.status = error;
        return;
    }
    rxFault(RxCommand,error);
}

// The arm ended with a frame the device never returned, and no fault restarts the device
// for it. Asked once for such a frame, however often the close comes back to it.
void ItlIwx::restartDeviceForHeldFrame(bool unreturned)
{
    // Also for a body area the ledger does not call free.
    if (!unreturned || heldRestartAsked || !(activeTx.owner.dmaOutstanding() || activeTx.bodies.busy()) || !rxLifetime() || fBzFault ||
        resetScheduled || (com.sc_flags & IWX_FLAG_SHUTDOWN)) return;
    heldRestartAsked = true;
    if (!activeTx.coverageTrial.channelSwitch.recovery.restartForHeldFrame()) return;
    heldRestartGranted = true;
    // The restart record follows the confirmed stop.
    activeTx.coverageTrial.channelSwitch.recovery.mark(awdl_switch::Recovery::Held);
    countDeviceReset(Other);
    rxRestartDevice();
}

void ItlIwx::rxStopped()
{
    forgetPeerStations();
    endArmForStationRemoval(awdl_tx::ArmSession::FirmwareChanged);
    peerRevoke();
    auto &rx = privateRx;
    // Radio-off also stops the device. Only a proved clean retirement
    // can survive it. System sleep is latched at the controller PM callback.
    if (activeTx.identity || activeTx.qid >= 0 || activeTx.owner.fence.pending ||
        activeTx.owner.dmaOutstanding() || txSession.needsEnd)
        tripArm(awdl_tx::Trip::UnknownOwner);
    if (activeTx.epoch && activeTx.owner.deviceStopped()) ++activeTx.coverageTrial.channelSwitch.recovery.stopReleases;
    if (AWDL_PART_NAN_REVIEW && activeTx.epoch) activeTx.owner.stopRetiresRotation();
    // The session of the ended arm went down with the device. Nothing is left to end.
    if (AWDL_PART_STOP_RELEASES_OWNER && txSession.needsEnd) {
        txSession.needsEnd = false;
        ++activeTx.coverageTrial.channelSwitch.recovery.stopSessions;
    }
    // A restart of our own for a held frame is no fault of the device.
    const bool ownRestart = heldRestartGranted;
    heldRestartAsked = heldRestartGranted = false;
    activeTx.identity = false;
    activeTx.qid = -1;
    // The caller proved the terminal bus-master stop, so every body area is free.
    freeBodyAreas(true);
    // Caller proved terminal bus-master stop. No packet map ever refers here.
    iwx_dma_contig_free(&rx.descriptors);
    iwx_dma_contig_free(&rx.byteCounts);
    iwx_dma_contig_free(&nanDataDescriptors); // The multicast data queue's memory.
    for (unsigned i = 0; i < 2; ++i) { iwx_dma_contig_free(&groupDescriptors[i]); iwx_dma_contig_free(&groupCounts[i]); }
    iwx_dma_contig_free(&nanDataCounts);
    iwx_dma_contig_free(&nanPeerDescriptors);
    iwx_dma_contig_free(&nanPeerCounts);
    if ((rx.stage || rx.busy) && !rx.latch) {
        rxOpeningGivenUp();
        rx.latch = RxPower;
    }
    {
        auto &away = activeTx.coverageTrial.channelSwitch;
        const auto host = iwx_boot_time_ns();
        // The device went down with the private link on its own channel context, and no
        // fault was recorded for it yet.
        if (rx.stage && away.linked && away.recovery.kind != awdl_switch::Recovery::Fault
            && !ownRestart && !(KGP_BE200_NAN_HEAL && away.recovery.pending())
            )
            away.fault(host,fBzFault,uint32_t(rx.status),0,0,rx.stage);
        // The device is stopped: nothing is bound to a channel context any more, and the
        // calm stretch before the latch is lifted starts here.
        away.linked = false;
        away.width.down();
        away.recovery.stopped(host);
        diagnosticsStopped(away.recovery);
        if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_NAN_RESTART",&away.recovery.record,sizeof(away.recovery.record));
        // A session's proof ends with the link beside 44.
        withPeer([](awdl_peer::Input &p) { p.shadow.armProof(0); });
    }
    const bool publish = rx.epoch || rx.wanted || rx.activations;
    rx.stage = rx.phase = rx.session = 0;
    rx.queue = -1;
    rx.windowsRetired = false;
    rx.quarantineUntil = 0;
    rxBusy(0);
    rx.epoch = rx.closing = rx.deferredScan = false;
    getMainCommandGate()->commandWakeup(&rx.busy);
    if (publish) rxPublish();
    // Keep the tick running for the lift of the latch. A timer that was removed with the
    // driver's stop is never made again here.
    if (rxTimer && activeTx.coverageTrial.channelSwitch.recovery.waiting() && getMainWorkLoop()->inGate())
        rxTimer->setTimeoutMS(1000);
}

// Each invocation publishes at most one firmware command. The private queue
// consists only of zeroed byte counts and descriptors. No txq[], TID mapping,
// packet-command pool, mbuf storage or producer is installed for this queue.
void ItlIwx::rxBusy(unsigned step)
{
    activeTx.coverageTrial.timing.hold(step,iwx_boot_time_ns());
    privateRx.busy = step != 0;
}

template<class F> int ItlIwx::sendTimedCommand(unsigned step, unsigned id, bool closing, F send)
{
    /* The peer station's commands pass on firmware c107 too; the peer queue stays
     * refused at its service (servicePeerQueue). */
    auto &timing = activeTx.coverageTrial.timing;
    if (timing.step) return EBUSY;
    timing.begin(step,id,iwx_boot_time_ns(),activeTx.live || activeTx.preparing || activeTx.identity);
    if (timing.deadline && timing.busyStep) {
        const auto limit = timing.busyStart+timing.limit;
        if (limit < timing.deadline) timing.deadline = limit;
        if (timing.start >= timing.deadline) return timing.finish(ETIMEDOUT,timing.start,closing,ETIMEDOUT);
    }
    // Bound the sleeping transport by the same absolute 100 ms as the held token.
    if (step == awdl_session::Flush && activeTx.owner.fence.pending) {
        const uint64_t hard = activeTx.coverageTrial.txStartedNs+awdl_tx::TxOwner::heldDeadlineNs;
        if (hard < timing.deadline) timing.deadline = hard;
        if (timing.start >= hard) return timing.finish(ETIMEDOUT,timing.start,closing,ETIMEDOUT);
    }
    privateCommandThread = current_thread();
    const int err = send();
    privateCommandThread = nullptr;
    return timing.finish(err,iwx_boot_time_ns(),closing || (step == awdl_session::Flush && !activeTx.live),
                         ETIMEDOUT);
}

/* Every step of the arm is counted with its result, and a
 * failed one names its command. */
int ItlIwx::rxStep(unsigned step, bool remove)
{
    const int result = rxStepSend(step, remove);
    static const unsigned ops[] = {0,IWX_MAC_CONFIG_CMD,IWX_LINK_CONFIG_CMD,
        IWX_LINK_CONFIG_CMD,IWX_LINK_CONFIG_CMD,IWX_AUX_STA_CMD,0,IWX_ROC_CMD}; // The hold is a ROC; station 3 is auxiliary.
    if (step && step <= 7) {
        const uint32_t id = step == 6 ? iwx_cmd_id(IWX_SCD_QUEUE_CONFIG_CMD,IWX_DATA_PATH_GROUP,0) :
            iwx_cmd_id(step == 5 && remove ? unsigned(IWX_STA_REMOVE_CMD) : ops[step],IWX_MAC_CONF_GROUP,0);
        kgp_bz::armNote(fBzArm, step, remove, id, result);
        bzC107ArmPublish();
    }
    return result;
}
int ItlIwx::rxStepSend(unsigned step, bool remove)
{
    static const unsigned macOps[] = {0,IWX_MAC_CONFIG_CMD,IWX_LINK_CONFIG_CMD,
        IWX_LINK_CONFIG_CMD,IWX_LINK_CONFIG_CMD,
        IWX_AUX_STA_CMD,0,IWX_ROC_CMD};
    if (!step || step > 7) return EINVAL;
    const unsigned id = step == 6 ? iwx_cmd_id(IWX_SCD_QUEUE_CONFIG_CMD,IWX_DATA_PATH_GROUP,0) :
        iwx_cmd_id(step == 5 && remove ? unsigned(IWX_STA_REMOVE_CMD) : macOps[step],IWX_MAC_CONF_GROUP,0);
    return sendTimedCommand(step+(remove ? 7 : 0),id,remove,[&] { return rxStepBody(step,remove); });
}

int ItlIwx::rxStepBody(unsigned step, bool remove)
{
    /* On the NAN link the path has no MAC, link or station of its own
     * (steps 1 to 5 send nothing and stand while the link stands), a passive opening has no
     * queue, and the hold is a window of the host's own: the link's schedule has the radio
     * on the channel. Only the queue of an arm is real (step 6, below). */
    if (step >= 1 && step <= 5) return remove || nanCarries() ? 0 : ENETDOWN;
    /* A close never sends a removal: the queue is added by the first arm and stays for the
     * life of the link, which removes it at its own stop (nanLinkCommand). A removal sent for
     * a queue that was never added makes the device assert. */
    if (step == 6 && (remove || !activeTx.preparing)) return 0;
    if (step == 6) return openArmTxQueue(); // an arm in preparation adds its queue
    if (step == 7) {
        unsigned window = rxDurationTU;
        if (activeTx.coverageTrial.coverage.pending) window = activeTx.coverageTrial.coverage.sessionUs/1024;
        return nanHold(remove, window);
    }
    return EINVAL;
}

/* The ROC note of the private path, counted and handed to
 * the session handler as link 1's start or end. */
void ItlIwx::rxRocNote(const void *bytes, size_t length)
{
    uint8_t session[sizeof(iwx_session_prot_notif)];
    const bool ours = kgp_bz::rocNote(fBzArm, static_cast<const uint8_t *>(bytes), length,
        IWX_SESSION_PROTECT_CONF_P2P_DEVICE_DISCOV, session);
    bzC107ArmPublish();
    if (ours && privateRx.epoch) rxNotification(session, sizeof(session));
}

int ItlIwx::rxClose(RxReason why, bool firmwareScan)
{
    auto &rx = privateRx;
    if (!getMainWorkLoop()->inGate())
        return getMainCommandGate()->runAction([](OSObject *, void *owner, void *reason, void *firmware, void *) -> IOReturn {
            return static_cast<ItlIwx *>(owner)->rxClose(RxReason(uintptr_t(reason)),bool(uintptr_t(firmware)));
        }, this, reinterpret_cast<void *>(uintptr_t(why)), reinterpret_cast<void *>(uintptr_t(firmwareScan)));
    if (why == RxInfraMacRemoved) endArmForStationRemoval(awdl_tx::ArmSession::InfraMacRemoved);
    if (!rx.epoch) return 0;
    /* Every close of an open path is counted by its reason. */
    if (rx.stage) {
        kgp_bz::healthClose(fBzHealth, unsigned(why));
        if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_C107_HEALTH", fBzHealth, sizeof(fBzHealth));
    }
    PathClose close{};
    close.why = why;
    close.firmwareScan = firmwareScan;
    if (!armAllowsClose(close)) return close.result;
    peerRevoke();
    if (fBzFault || !rxLifetime()) return ENXIO;
    if (!rx.busy && !rx.stage) return 0;
    rx.closing = true;
    rxTransition(why);
    if (getMainWorkLoop()->onThread()) return EBUSY;
    close.generation = com.sc_generation;
    close.epoch = fPc1ResetEpoch;
    if (!waitForBusyPath(close)) return close.result;
    if (!rx.stage) return 0;
    if (nanX.running()) nanXService(nan_probe::Stop);
    rxBusy(19); // Drain and reverse the installed stages.
    countFlushEnd();
    if (!drainHeldFrame(close) || !removeArmIdentity(close)) return close.result;
    removeInstalledStages(close);
    releaseArmQueue(close);
    if (close.generation != com.sc_generation || close.epoch != fPc1ResetEpoch) return ENXIO;
    if (!rxLifetime() && !close.err) close.err = ENXIO;
    if (close.err || fBzFault) {
        rxOpeningGivenUp();
        if (activeTx.epoch) reportCloseFault(close.err ? close.err : EIO);
        else
        rxFault(RxCommand, close.err ? close.err : EIO);
    }
    rx.phase = 0;
    rxBusy(0);
    rx.closing = rx.latch != 0;
    getMainCommandGate()->commandWakeup(&rx.busy);
    if (close.err || fBzFault) rxPublish();
    return close.err ? close.err : fBzFault ? EIO : 0;
}

/* Notes the result of rxClose where a step ends the close. Always false, so a step can
 * return with it. */
bool ItlIwx::closeEnds(PathClose &close, int result)
{
    close.result = result;
    return false;
}

/* What a live or paused arm allows: some reasons to close only drain the arm's frames or
 * leave the path as it is, others end the arm first. False: the close ends here. */
bool ItlIwx::armAllowsClose(PathClose &close)
{
    auto &rx = privateRx;
    if (activeTx.live && close.why == RxStation) {
        // RxHold bars new doorbells until the infrastructure operation returns.
        if (!armTxPending()) return closeEnds(close,0);
        if (getMainWorkLoop()->onThread()) return closeEnds(close,EBUSY);
        return closeEnds(close,drainTxBeforeRemove());
    }
    if (activeTx.live && close.why == RxHealth && !rx.closing) return closeEnds(close,0);
    if (activeTx.live && close.why != RxScan && close.why != RxPower && rx.stage) {
        // This close removes the private MAC/queue before returning to the caller.
        endArmForStationRemoval(awdl_tx::ArmSession::PrivateMacRemoved);
    }
    if ((activeTx.live || activeTx.preparing) && (close.why == RxScan || close.why == RxPower))
        tripArm(close.why == RxScan ? awdl_tx::Trip::Scan : close.why == RxPower ?
            awdl_tx::Trip::Sleep : awdl_tx::Trip::Station,
            close.firmwareScan ? awdl_tx::ScanSource::Firmware : awdl_tx::ScanSource::Internal);
    // The pause's step has noted what rxClose returns: it is not noted a second time here.
    if (activeTx.pause.active() && !pauseAllowsClose(close)) return false;
    return true;
}

/* During a pause the station may go ahead only once the old ADD has ended and both
 * replies have retired; the MAC, the link and the queue stay installed. */
bool ItlIwx::pauseAllowsClose(PathClose &close)
{
    auto &rx = privateRx;
    // A station operation may proceed only after the old ADD has ended
    // and both replies have retired. Keep the MAC, link and queue installed.
    if (close.why != RxScan && close.why != RxStation) return closeEnds(close,0);
    if (activeTx.pause.scanning()) {
        // A station caller can sleep here while the TX and ADD callbacks drain.
        // The interrupt-thread path replays the station scan from rxTick.
        uint32_t budget = 1250;
        while (rx.busy || armTxPending()) {
            if (getMainWorkLoop()->onThread()) return closeEnds(close,EBUSY);
            void *event = rx.busy ? static_cast<void *>(&rx.busy) : static_cast<void *>(&activeTx.owner.fence);
            if (iwx_gate_sleep(&com,event,&budget,IWX_GATE_WAIT_NOTIF)) {
                endActiveArm(awdl_tx::Trip::Timeout);
                break;
            }
            if (!rxLifetime() || fBzFault) return closeEnds(close,ENXIO);
        }
        if (activeTx.pause.scanning()) {
            if (!rx.session) return closeEnds(close,0); // The scan keeps peer BAIDs.
            if (getMainWorkLoop()->onThread()) return closeEnds(close,EBUSY);
            return closeEnds(close,removeAwdlSessionForScan());
        }
    }
    peerRevoke();
    uint32_t budget = 2000;
    while (activeTx.pause.active() && (rx.busy || rx.session || armTxPending())) {
        if (getMainWorkLoop()->onThread()) return closeEnds(close,EBUSY);
        void *event = rx.busy ? static_cast<void *>(&rx.busy) :
            rx.session ? static_cast<void *>(&rx.session) : static_cast<void *>(&activeTx.owner.fence);
        if (iwx_gate_sleep(&com,event,&budget,IWX_GATE_WAIT_NOTIF)) {
            endActiveArm(awdl_tx::Trip::Timeout);
            break;
        }
        if (!rxLifetime() || fBzFault) return closeEnds(close,ENXIO);
    }
    if (activeTx.pause.active()) return closeEnds(close,0);
    return true;
}

/* What a close still has to wait for: a command of the path that is under way, or the
 * flush of a held frame. Null: nothing. */
void *ItlIwx::closeWaitsFor()
{
    auto &rx = privateRx;
    if (rx.busy) return &rx.busy;
    // Disarm may overlap the sleepable empty-queue command. Its caller
    // wakes this gate before REMOVE can take ownership of the queue.
    if (flushInProgress.command) return &activeTx.owner.fence;
    return nullptr;
}

/* Waits until no command of the path is under way. False: the device was restarted
 * meanwhile, or the wait ran out, which is reported as a fault of the close. */
bool ItlIwx::waitForBusyPath(PathClose &close)
{
    uint32_t budget = 1250;
    while (void *event = closeWaitsFor()) {
        int err = iwx_gate_sleep(&com,event,&budget,IWX_GATE_WAIT_NOTIF);
        if (close.generation != com.sc_generation || close.epoch != fPc1ResetEpoch) return closeEnds(close,ENXIO);
        if (err && closeWaitsFor()) {
            auto &timing = activeTx.coverageTrial.timing;
            const auto now = iwx_boot_time_ns();
            timing.record(awdl_session::Drain,0,err,now-timing.busyStart,now,true);
            rxPublish();
            if (activeTx.identity) reportCloseFault(err);
            else
            rxFault(RxCommand, err);
            return closeEnds(close,err);
        }
        if (fBzFault) return closeEnds(close,ENXIO);
    }
    return true;
}
/* An arm that ended for a flush. When nothing of it can be with the
 * device, it ends as an arm with nothing outstanding and the latch lifts by itself, as after
 * any end that is no fault of the device; no stop of the device is needed. That is so when no
 * private queue holds a frame, no body area is in use, the owner holds no frame, no flush
 * command is under way, and the fence is either proved or lacks only the answer to its flush
 * after the frame's own completion. In any other case nothing changes: the path stays latched
 * until the device is stopped. Both are counted, once for an arm, with the reason it was kept. */
void ItlIwx::countFlushEnd()
{
    auto &owner = activeTx.owner;
    if (activeTx.identity && owner.reason() == awdl_tx::Trip::Flush) {
        bool queued = activeTx.qid >= 0 && com.txq[activeTx.qid].queued;
        queued = queued || (activeTx.peerTx.qid >= 0 && com.txq[activeTx.peerTx.qid].queued);
        for (const auto &aside : activeTx.peerAside) queued = queued || (aside.qid >= 0 && com.txq[aside.qid].queued);
        // The borrowed PHY owns no TX storage.
        queued = queued || (nanX.queue >= 0 && com.txq[nanX.queue].queued);
        queued = queued || (nanRouteQueue >= 0 && com.txq[nanRouteQueue].queued);
        flightNoteOpen(); // The frames still named as the device's.
        const unsigned kept = queued ? FlushEndQueued : activeTx.bodies.busy() ? FlushEndAreas : owner.dmaOutstanding() ? FlushEndWithDevice :
            flushInProgress.command ? FlushEndCommand : owner.fence.pending && !owner.flushEndProvenEmpty() ? FlushEndFence : FlushEndNothingPending;
        unsigned what = kept;
        if (kept == FlushEndNothingPending && owner.fence.pending) what = owner.endFenceProvenEmpty() ? FlushEndByCompletion : FlushEndFence;
        if (flushEndCounted != activeTx.epoch) { flushEndCounted = activeTx.epoch; ++flushEnds[what]; }
    }
}

/* Waits for a frame that is still under its fence. A frame the device never returned
 * restarts the device; a frame still pending makes the close fail with a timeout. */
bool ItlIwx::drainHeldFrame(PathClose &close)
{
    auto &owner = activeTx.owner;
    if (activeTx.identity && owner.fence.pending)
        close.drainError = drainTxBeforeRemove();
    if (close.generation != com.sc_generation || close.epoch != fPc1ResetEpoch) return closeEnds(close,ENXIO);
    close.err = 0;
    close.err = close.drainError;
    if (close.err && activeTx.identity) {
        txSession.terminal = true;
        closeStatusFrom = 1; // The status kept below is of the wait for the pending fence.
        reportCloseFault(close.err);
        // The device never returned the frame and nothing else restarts or stops it.
        close.heldFrameUnreturned = !resetScheduled && owner.dmaOutstanding() && close.why != RxPower;
        // The removal of a peer's station waits for this frame, so the close cannot get
        // past it. The device is restarted for it here, with the path still up, as after
        // a fault of the device; the stop that comes with the restart takes the path down.
        restartDeviceForHeldFrame(close.heldFrameUnreturned);
        // A responsive transport can retire the private queue through REMOVE.
        // Unproved packet backing stays pinned for a positive device stop.
        if (!resetScheduled && !fBzFault && !flushInProgress.command) close.err = 0;
    }
    if (!close.err && activeTx.identity && armTxPending()
        && !close.drainError && (owner.fence.pending || owner.dmaOutstanding() || flushInProgress.command)
        ) {
        close.err = ETIMEDOUT;
        closeStatusFrom = 2; // A frame still pending at the close.
        auto &timing = activeTx.coverageTrial.timing;
        const auto now = iwx_boot_time_ns();
        timing.record(awdl_session::Drain,0,close.err,now-timing.busyStart,now,true);
    }
    return true;
}

/* Removes what the arm installed for its peers. False: a peer's station is still being
 * removed, and the close comes back with the tick. */
bool ItlIwx::removeArmIdentity(PathClose &close)
{
    auto &rx = privateRx;
    // REMOVE gets its own busy interval after the cancellation wait has finished.
    if (activeTx.identity && !close.err) {
        rxBusy(awdl_session::Drain);
        // With a peer queue the session goes first, so the queue is removed as the queue
        // of station 3 is: with the radio no longer going to 44. Also with only queues set
        // aside left.
        if (peerQueue.installed() && rx.session) close.err = removeAwdlSession();
        if (!close.err && removePeerStation()) {
            rxBusy(0);
            getMainCommandGate()->commandWakeup(&rx.busy);
            // With a frame the device never returned the removal cannot come through
            // soon. The close then comes back at the pace of the tick.
            rxArm(close.heldFrameUnreturned ? 1000 : 1);
            return closeEnds(close,EBUSY);
        }
    }
    return true;
}

/* Removes the session and the six stages of the path, last installed first. */
void ItlIwx::removeInstalledStages(PathClose &close)
{
    auto &rx = privateRx;
    if (!close.err && rx.session) {
        // v3 has no request cookie. Fence notifications before the command
        // can sleep, including an END delivered inside the REMOVE call.
        close.err = removeAwdlSession();
    }
    while (!close.err && rxLifetime() && !fBzFault && rx.stage) {
        const unsigned step = rx.stage;
        // PHY assignment has no independent remove. Link REMOVE retires it.
        if (step != 3) close.err = rxStep(step, true);
        if (!close.err && rxLifetime() && !fBzFault) {
            if (step == 1 && activeTx.identity) {
                activeTx.identity = false;
                activeTx.removalUs = (iwx_boot_time_ns()-activeTx.tripNs+999)/1000;
                readExtendedGP2(activeTx.tripGP2,activeTx.removeGP2);
            }
            if (step == 6) rx.queue = -1;
            --rx.stage;
        }
    }
    // With the path down, no link is bound to the second channel context.
    if (!rx.stage && !close.err && rxLifetime() && !fBzFault) {
        auto &away = activeTx.coverageTrial.channelSwitch;
        away.linked = false;
        away.width.down();
        // A session's proof ends with the link beside 44.
        withPeer([](awdl_peer::Input &p) { p.shadow.armProof(0); });
    }
}

/* With the path down the arm gives up its queue and its body areas, unless a frame may
 * still be with the device: then only a stop of the device proves the memory free. */
void ItlIwx::releaseArmQueue(PathClose &close)
{
    auto &rx = privateRx;
    auto &owner = activeTx.owner;
    if (!close.err && !rx.stage && activeTx.qid >= 0) {
        // An uncertain DMA owner is handed only to the terminal bus-master stop.
        // So is a body area the ledger does not call free.
        const bool bodiesBusy = activeTx.bodies.busy() != 0;
        if (bodiesBusy && !owner.dmaOutstanding()) ++bodiesHeldAtEnd;
        if (owner.dmaOutstanding() || owner.fence.pending || bodiesBusy) {
            // Keep the queue ID and uncertain DMA isolated until rxStopped.
            // The normal REMOVE sequence has retired the private firmware objects.
            txSession.terminal = true;
            // Only a stop of the device proves the frame's memory free. The device is
            // restarted for it if the drain above did not ask already;
            // the latch then lifts after the calm stretch as after any restart without a
            // device fault.
            restartDeviceForHeldFrame((owner.dmaOutstanding() || bodiesBusy) && close.why != RxPower);
        }
        else {
            if (nanX.running()) nanXService(nan_probe::Stop);
            activeTx.qid = -1;
            // The queue of the route stays with the link; the arm
            // gives up its record. Nothing of it is at the device or under a fence in this
            // branch, so the record goes whatever the owner still names.
            if (activeTx.peerTx.qid >= 0) {
                owner.dropPeer();
                activeTx.peerTx.qid = -1;
            }
            freeBodyAreas(false); // No area is filled or with the device in this branch.
            if (txSession.clean(activeTx.reason) && !txSession.terminal && !txSession.needsEnd &&
                rx.latch == RxDisabled) rx.latch = 0;
        }
    }
}

// Call only after rxHealthy() has passed: the station's node and channel are read here
// without another test.
bool ItlIwx::rxShadowChannel()
{
    auto &ic = com.sc_ic;
    bool on44 = privateRx.channel == awdl_link::wire();
    // Beside 44 the private link reaches 44 through its own channel context.
    on44 = on44 || activeTx.coverageTrial.channelSwitch.linked;
    return on44 && isset(ic.ic_chan_active, awdl_link::wire()) &&
        (awdl_link::wire() != awdl_link::lower || !(ic.ic_bss->ni_chan->ic_flags & IEEE80211_CHAN_DFS));
}

// Whether a peer's frame from this channel was received on the private link's channel.
bool ItlIwx::rxPeerChannel(unsigned channel)
{
    // The caller names the channel as the family's side does (awdl_link::heard); the rule is the radio's.
    return awdl_switch::delivers(privateRx.channel,awdl_link::heard(channel),activeTx.coverageTrial.channelSwitch.linked);
}

// GL-C0 uses the absolute PRPH GP2 address (no UMAC offset).
// Bracket NIC access with continuous host time. The event-to-read bound is
// measured separately from the earliest possible device event in Planner.
bool ItlIwx::rxClock(uint32_t &stamp, uint32_t &readUs)
{
    auto before = iwx_boot_time_ns();
    if (!rxLifetime() || !iwx_nic_lock(&com)) {
        activeTx.clockFailure = ActiveTx::NicAccess;
        return false;
    }
    stamp = iwx_read_prph(&com, 0xd02c68);
    iwx_nic_unlock(&com);
    uint64_t elapsed = (iwx_boot_time_ns() - before + 999) / 1000;
    if (elapsed >= awdl_shadow::guard || stamp == UINT32_MAX) {
        activeTx.clockFailure = stamp == UINT32_MAX ? ActiveTx::NicAccess : ActiveTx::Uncertainty;
        return false;
    }
    readUs = uint32_t(elapsed);
    return true;
}

// Unwrap one short operation relative to its submitted token.
bool ItlIwx::readExtendedGP2(uint64_t base, uint64_t &stamp)
{
    uint32_t raw, uncertainty;
    if (!rxClock(raw,uncertainty)) return false;
    const uint32_t delta = raw-uint32_t(base);
    if (delta >= (1u<<31) || base > UINT64_MAX-delta) {
        activeTx.clockFailure = ActiveTx::ClockEpoch;
        return false;
    }
    stamp = base+delta;
    return true;
}

// Preserve ordering through a GP2 outage. The dispatch host
// timestamp bounds even a readable but stalled GP2. Never use this for TX admission.
bool ItlIwx::readFenceTime(awdl_tx::TxOwner &owner, uint64_t &stamp)
{
    auto &fence = owner.fence;
    if (!fence.pending) return readExtendedGP2(fence.dispatch,stamp);
    uint64_t sampled = fence.dispatch;
    if (!fence.hostClock && !readExtendedGP2(fence.dispatch,sampled)) {
        fence.hostClock = true;
        const auto why = !rxLifetime() ? ActiveTx::Lifetime : privateRx.stage != 6 ? ActiveTx::Stage :
            privateRx.session != 2 ? ActiveTx::SessionClock : activeTx.clockFailure;
        ++activeTx.clockFailures[why];
        activeTx.event(iwx_boot_time_ns(),ActiveTx::Gp2Failure,why);
    }
    const auto elapsed = (iwx_boot_time_ns()-activeTx.coverageTrial.txStartedNs)/1000;
    stamp = fence.proofTime(elapsed,sampled);
    return true;
}

void ItlIwx::sampleFlushAtDoorbell(bool published)
{
    auto &owner = *flushInProgress.owner;
    const auto token = flushInProgress.token;
    // An empty-queue barrier has no air window. The existing
    // command watchdog bounds its acknowledgement while the gate sleeps.
    if (flushInProgress.rotation) {
        if (!published) activeTx.event(iwx_boot_time_ns(),ActiveTx::FlushRequest,owner.kind,1);
        owner.rotationDoorbell(token,published);
        return;
    }
    uint64_t stamp;
    // Preserve the first failure across both doorbell samples and reply.
    if (!readFenceTime(owner,stamp)) owner.failFlush(awdl_tx::FlushCause::Gp2Read);
    else if (!published) {
        owner.flushRequest(token,stamp);
        activeTx.event(iwx_boot_time_ns(),ActiveTx::FlushRequest,owner.kind);
    } else if (!owner.fence.publish(token,stamp)) owner.failFlush(awdl_tx::FlushCause::Publish);
}

// The caller retains this token and its DMA until both independent responses
// arrive or a positive device stop. The station's flush/reclaim path is separate.
int ItlIwx::sendArmFlush(awdl_tx::TxOwner &owner, awdl_tx::Token token)
{
    return sendTimedCommand(awdl_session::Flush,IWX_TXPATH_FLUSH,!activeTx.live,[&] {
        return sendArmFlushBody(owner,token);
    });
}

int ItlIwx::sendArmFlushBody(awdl_tx::TxOwner &owner, awdl_tx::Token token)
{
    auto &rx = privateRx;
    using awdl_tx::FlushCause;
    const auto fail = [&](FlushCause site, int err) { owner.failFlush(site); return err; };
    // TXPATH_FLUSH v2 has no drop flag. Never publish it with a live descriptor. The one
    // exception is the held frame of an ended session, with the radio off 44.
    if (owner.dmaOutstanding() && !owner.fence.heldFlush) return EBUSY;
    const bool rotation = owner.rotationReady(token);
    // The flush names the station and TID of the queue the frame is on. The
    // barrier of a rotation is always the queue of station 3.
    const unsigned routeQueue = rotation ? owner.syncQueue() : token.queue;
    const bool routed = activeTx.queueOf(routeQueue) && owner.routes(routeQueue);
    if (!getMainWorkLoop()->inGate() || getMainWorkLoop()->onThread() ||
        (!rotation && (!owner.fence.pending || !owner.fence.owner.matches(token) || owner.fence.requested)) ||
        !rxLifetime() || rx.stage != 6 || rx.queue < 0 || !routed ||
        memcmp(rx.address,rx.vif,sizeof(rx.vif)) || flushInProgress.command) return fail(FlushCause::FlushCmd,EBUSY);
    iwx_tx_path_flush_cmd flush = {};
    flush.sta_id = htole32(owner.stationOf(routeQueue));
    flush.tid_mask = htole16(owner.flushMaskOf(routeQueue)); // On c107 every TID, as the reference.
    iwx_host_cmd cmd = {};
    cmd.id = IWX_TXPATH_FLUSH;
    cmd.flags = IWX_CMD_WANT_RESP;
    cmd.data[0] = &flush;
    cmd.len[0] = sizeof(flush);
    cmd.resp_pkt_len = sizeof(iwx_rx_packet)+sizeof(iwx_tx_path_flush_cmd_rsp);
    flushInProgress = {};
    flushInProgress.rotation = rotation;
    flushInProgress.command = &cmd;
    flushInProgress.owner = &owner;
    flushInProgress.token = token;
    const auto generation = com.sc_generation;
    const auto reset = fPc1ResetEpoch;
    // Every flush is noted with its station and TID mask.
    ++fNan[kgp_bz::NanFlushes];
    fNan[kgp_bz::NanFlushLast] = (uint64_t(owner.stationOf(routeQueue)) << 16) | owner.flushMaskOf(routeQueue);
    const int result = iwx_send_cmd(&com,&cmd);
    if (result) { ++fNan[kgp_bz::NanFlushErrors]; fNan[kgp_bz::NanFlushLastError] = uint64_t(result < 0 ? -result : result); }
    nanPublish();
    const bool matched = flushInProgress.proved && !result && rxLifetime() &&
        generation == com.sc_generation && reset == fPc1ResetEpoch;
    flushInProgress = {};
    iwx_free_resp(&com,&cmd);
    if (matched) return 0;
    if (!rotation && generation == com.sc_generation && reset == fPc1ResetEpoch && rxLifetime() &&
        owner.fence.doorbell && !owner.fence.transportReply &&
        (!result || result == ETIMEDOUT) &&
        iwx_boot_time_ns()-activeTx.coverageTrial.txStartedNs < awdl_tx::TxOwner::heldDeadlineNs)
        return 0; // An outstanding ACK still owns the original deadline.
    return fail(result ? FlushCause::FlushCmd : FlushCause::Reply,result ? result : EPROTO);
}

// Record arrival and validate the empty cursor in the matched RX
// callback. A sleeping sender can wake after another notification or the deadline.
void ItlIwx::handleArmFlushAnswer(int commandIndex, const iwx_rx_packet *pkt)
{
    auto &clock = flushInProgress;
    if (!clock.command || clock.commandIndex != commandIndex || !rxLifetime()) return;
    auto &owner = *clock.owner;
    const auto token = clock.token;
    const auto host = iwx_boot_time_ns();
    activeTx.event(host,ActiveTx::FlushAck,owner.kind,unsigned(!pkt));
    /* What the device answered to a flush of the arm, noted before any check. */
    static_assert(sizeof(iwx_tx_path_flush_cmd_rsp) == kgp_bz::FlushAnswerBytes, "flush answer");
    kgp_bz::flushNote(fBzArm, pkt ? reinterpret_cast<const uint8_t *>(pkt->data) : nullptr, pkt ? iwx_rx_packet_payload_len(pkt) : 0,
        pkt && (pkt->hdr.group_id & IWX_CMD_FAILED_MSK));
    bzC107ArmPublish();
    if (!clock.rotation) owner.fence.transportReply = true;
    // The answer is read on the queue the flush named.
    const unsigned routeQueue = clock.rotation ? owner.syncQueue() : token.queue;
    if (!pkt || (pkt->hdr.group_id & IWX_CMD_FAILED_MSK) ||
        iwx_rx_packet_payload_len(pkt) != sizeof(iwx_tx_path_flush_cmd_rsp) ||
        privateRx.stage != 6 || privateRx.queue < 0 || !activeTx.queueOf(routeQueue)) return;
    const auto *reply = reinterpret_cast<const iwx_tx_path_flush_cmd_rsp *>(pkt->data);
    if (le16toh(reply->num_flushed_queues) != 1) return;
    const auto &q = reply->queues[0];
    const auto before = le16toh(q.read_before_flush), after = le16toh(q.read_after_flush);
    activeTx.event(host,ActiveTx::FlushReport,owner.kind,uint16_t(after-before));
    const auto &ring = com.txq[routeQueue];
    bool releases = false;
    uint64_t releaseAt = 0;
    if (!clock.rotation && owner.fence.heldFlush) {
        // The held frame is the only one in the queue. The device has let go of it when its
        // read position stands at the producer, whether or not the position moved. The
        // frame's completion can come before this answer or after it. A completion decides
        // whether the frame is accepted; without one, a read position that moved past the
        // frame releases it.
        // The queue may also hold the frames of the one unit that is out and nothing else, or
        // nothing at all: the frame's completion may come before this answer, and then the
        // queue is empty and the answer still proves the fence. Refusing the answer for an
        // empty queue leaves the flush unproved and ends the arm for it. This is told by the
        // ring and the unit, not by the list of the order.
        const bool unitOnly = ring.queued <= 1 || (ring.queued <= int(activeTx.unit.given) && activeTx.unit.given > 1);
        auto note = [&] { // what an answer that released nothing found, for the record
            ++flightBoot.answersKept;
            const uint64_t facts[FlightBoot::NoteWords]{before,after,uint16_t(ring.cur),uint64_t(ring.queued),activeTx.unit.given,activeTx.unit.ended,
                                                       activeTx.train.out(),owner.dmaOutstanding()};
            for (unsigned i = 0; i < FlightBoot::NoteWords; ++i) flightBoot.answerNote[i] = facts[i];
        };
        if (!ring.ring_count || ring.queued < 0 || !unitOnly ||
            !activeTx.coverageTrial.channelSwitch.counters.heldFlushAnswered(before,after,uint16_t(ring.cur))) {
            if (ring.queued > 0) note();
            return;
        }
        // The answer alone releases only frames that are still queued.
        releases = &owner == &activeTx.owner && awdl_switch::Counters::answerReleases(before,after,
            uint16_t(ring.cur),ring.queued ? 1 : 0,owner.dmaOutstanding());
        if (!releases && ring.queued > 0) note();
    } else {
    // After a completion stood for the flush, an answer that names frames on the peer queue
    // shows the queue was not empty. The same holds on the link's own queue, where the proof
    // is taken as well.
    if (!clock.rotation && (activeTx.dataQueueId(int(routeQueue)) ||
        (AWDL_PART_LINK_COMPLETION_PROVES && &owner == &activeTx.owner && activeTx.peerTx.qid < 0)))
        completionProof.flushed(before != after);
    if (before != after || after != uint16_t(ring.cur) || !ring.ring_count || ring.queued) return;
    }
    const auto sta = le16toh(reply->sta_id), tid = le16toh(q.tid), queue = le16toh(q.queue_num);
    if (clock.rotation) clock.proved = owner.rotationResponse(token,sta,tid,queue);
    else {
        uint64_t stamp;
        readFenceTime(owner,stamp);
        clock.proved = owner.flushResponse(token,sta,tid,queue,stamp,releases);
        if (clock.proved) startTxQuarantine();
        releases = releases && clock.proved;
        releaseAt = stamp;
    }
    // The exact ACK ends the command watchdog even if its caller wakes later.
    if (clock.proved && host < activeTx.coverageTrial.timing.deadline)
        activeTx.coverageTrial.timing.deadline = 0;
    // Forward pointers only after the owner matched the answer.
    if (releases) releaseFlushedFrame(token,releaseAt,before,after);
}

bool ItlIwx::rxNotification(const void *bytes, size_t length)
{
    auto &rx = privateRx;
    if (length != sizeof(iwx_session_prot_notif)) {
        withPeer([](auto &p) { p.shadow.grants.hint(awdl_shadow::GrantReason::InvalidNotification); });
        tripArm(awdl_tx::Trip::End);
        ++rx.mismatches;
        withPeer([](awdl_peer::Input &p) { p.shadow.finish(awdl_shadow::Interrupted); });
        return true;
    }
    iwx_session_prot_notif n;
    memcpy(&n, bytes, sizeof(n));
    unsigned link = le32toh(n.mac_id), conf = le32toh(n.conf_id);
    if (link != 1 || conf != IWX_SESSION_PROTECT_CONF_P2P_DEVICE_DISCOV) {
        ++rx.mismatches;
        return !(link == 0 && conf == IWX_SESSION_PROTECT_CONF_ASSOC);
    }
    // Route only the private link/config here. Association notifications keep their owner.
    if (activeTx.live || activeTx.identity)
        activeTx.event(iwx_boot_time_ns(),ActiveTx::Session,le32toh(n.start),le32toh(n.status));
    if (sessionRemovalSettling(iwx_boot_time_ns())) { ++rx.quarantineHits; return true; }
    if (!rx.session) {
        ++rx.lateNotifs;
        ++rx.mismatches;
        endActiveArm(awdl_tx::Trip::End);
        if (rxTimer) rxTimer->setTimeoutMS(1);
        return true;
    }
    const unsigned start = le32toh(n.start), status = le32toh(n.status);
    withPeer([&](auto &p) { p.shadow.grants.notification(start,status,p.shadow.phase); });
    if (!rxLifetime() || rx.windowsRetired || !rx.session || start > 1 ||
        (start && (rx.session != 1 || rx.latch))) {
        ++rx.mismatches;
        if (activeTx.live) endActiveArm(awdl_tx::Trip::End);
        withPeer([](awdl_peer::Input &p) { p.shadow.finish(awdl_shadow::Interrupted); });
        if (rxTimer && !rx.needsTick()) rxTimer->setTimeoutMS(1);
        return true;
    }
    if (handleSessionNotification(start,status)) return true;
    if (!noteCoverageProbe(start,status)) return true;
    // A rejected START may already have its terminal END in the RX batch.
    // Preserve the first failure status and let the owner omit REMOVE.
    if (!start && rx.latch == RxSession) {
        rx.session = 0;
        return true;
    }
    // Root protection uses the same matched link-1 START and END.
    const bool localGrant = activeTx.rootGrant.phase != awdl_shadow::Idle;
    if (!start && status == 1 && rx.session == 2) txSession.needsEnd = false;
    if (activeTx.live && !start) tripOnEarlyEnd(localGrant);
    if (activeTx.live && status != 1) tripArm(awdl_tx::Trip::End);
    if (localGrant) noteRootGrant(start,status);
    else if (status == 1 && (start || rx.session == 2)) noteShadowWindow(start);
    // START wakes a sleepable controller callback; only its live GP2 check can post.
    awdl_peer::wakePeer(*this, iwx_boot_time_ns(), 1000);
    settleSessionState(start,status);
    getMainCommandGate()->commandWakeup(&rx.session);
    return true;
}

/* A short recovery probe keeps the shadow and the resume path it had; its real START and
 * END still belong to the history of the coverage. False: the device clock could not be
 * read, and the arm has ended. */
bool ItlIwx::noteCoverageProbe(unsigned start, unsigned status)
{
    auto &rx = privateRx;
    // Short recovery probes retain the original shadow and resume path, but
    // their real START/END also belong to the physical identity history.
    if (activeTx.live && status == 1 && (start || rx.session == 2)) {
        auto &coverage = activeTx.coverageTrial.coverage;
        uint64_t stamp;
        if (!readExtendedGP2(activeTx.lastClock,stamp)) { endActiveArm(awdl_tx::Trip::End); return false; }
        coverage.sample(stamp);
        if (start) {
            coverage.probe = true;
            coverage.start = stamp;
            coverage.probeEnd = stamp+awdl_shadow::duration;
            coverage.recordStart(stamp);
        } else coverage.close(stamp,awdl_session::End,unsigned(activeTx.pause.cause));
    }
    return true;
}

/* An END while a frame is under its fence, or before a promised report window has
 * closed, came too early for the arm. */
void ItlIwx::tripOnEarlyEnd(bool localGrant)
{
    bool promised = false;
    uint64_t closing = 0, stamp = 0;
    withPeer([&](auto &p) {
        promised = p.report.outstanding;
        closing = p.report.window.closing;
    });
    if (localGrant && activeTx.rootAttempts && activeTx.opening == activeTx.rootGrant.w.opening) {
        promised = true;
        closing = activeTx.rootGrant.w.closing;
    }
    if (activeTx.owner.fence.pending || (promised &&
        (!readExtendedGP2(activeTx.lastClock,stamp) || stamp < closing+awdl_shadow::guard)))
        tripArm(awdl_tx::Trip::End);
}

/* The root's own window: its START binds the opening to the clock sample, its END frees
 * the grant and counts a window that carried no report. */
void ItlIwx::noteRootGrant(unsigned start, unsigned status)
{
    auto &rootGrant = activeTx.rootGrant;
    uint32_t raw, readUs;
    uint64_t stamp;
    const auto sampleTime = mach_absolute_time();
    if (!start) {
        if (activeTx.rootWindowsUsed && !activeTx.rootWindows[activeTx.rootWindowsUsed-1].submission)
            awdl_prediction::increment(activeTx.rootSkips);
        rootGrant.phase = awdl_shadow::Idle;
        if (rxTimer) rxTimer->setTimeoutMS(1);
    } else if (status == 1 && rxClock(raw,readUs) && advanceArmClock(raw,stamp)) {
        rootGrant.w.start = stamp;
        rootGrant.phase = awdl_shadow::Listening;
        if (activeTx.pause.active() && rxTimer && stamp <= rootGrant.w.opening)
            rxTimer->setTimeoutUS(unsigned(rootGrant.w.opening-stamp)+1);
        if (txTimer && activeTx.live && !activeTx.pause.active()) {
            // Bind the root opening to the START clock sample as well.
            const auto delay = stamp < rootGrant.w.opening ? rootGrant.w.opening-stamp : 0;
            if (activeTx.timerResult(txTimer->wakeAtTime(kIOTimeOptionsWithLeeway,sampleTime+delay*1000,0)) != kIOReturnSuccess)
                tripArm(activeTx.owner.failFlush(awdl_tx::FlushCause::WakeAtStart));
        }
    }
}

/* The window the shadow planned: the notification is placed on the peer's clock, and a
 * START before the opening schedules the wake for it. */
void ItlIwx::noteShadowWindow(unsigned start)
{
    uint32_t raw = 0, readUs = 0;
    // START can reserve its opening even when the family owner sleeps.
    const auto before = iwx_boot_time_ns();
    uint64_t edge = 0;
    const bool valid = rxClock(raw, readUs);
    const bool channelOK = rxHealthy() && rxShadowChannel();
    withPeer([&](awdl_peer::Input &p) {
        auto &plan = p.shadow;
        if (plan.phase == awdl_shadow::Idle) return;
        p.prediction.expire(iwx_boot_time_ns());
        plan.check(p.prediction);
        uint64_t stamp;
        if (p.shadowBlockers(plan.w.target, channelOK)) plan.finish(awdl_shadow::Interrupted);
        else if (!valid || !plan.clock(raw, stamp)) plan.finish(awdl_shadow::ClockUnknown);
        else if (plan.phase != awdl_shadow::Idle) {
            plan.notification(start, stamp, readUs);
            if (start && plan.phase == awdl_shadow::Listening && stamp < plan.w.opening)
                edge = before + (plan.w.opening-stamp)*1000;
            plan.closeAccounting(false);
        }
    });
    if (edge) awdl_peer::scheduleOpening(*this, iwx_boot_time_ns(), edge);
}

/* What the session is after this notification: failed and latched, started, or ended. */
void ItlIwx::settleSessionState(unsigned start, unsigned status)
{
    auto &rx = privateRx;
    rx.firmwareStatus = status;
    if (status != 1 || (!start && rx.session == 1)) {
        ++rx.failures;
        if (!start) rx.session = 0; // A real END retires even a failed grant.
        rxLatch(RxSession);
    } else if (start) {
        ++rx.started;
        rx.lastStart = iwx_boot_time_ns();
        if (activeTx.live && !activeTx.pause.active()) activeTx.mi.grants.add(rx.lastStart);
        rx.session = 2;
    } else {
        ++rx.ended;
        if (activeTx.pause.active() && rx.requested > activeTx.pause.requestsAtPause)
            activeTx.pause.grantCompleted = true;
        rx.session = 0;
    }
}

// The family asks for the channels when it is told the country changed. After a move of the
// station to another channel nothing tells it, and it keeps the list it has.
void ItlIwx::remindChannelList()
{
    const uint8_t primary = awdlStationPrimary();
    if (!primary || mccPending || mccEventOwed) return;
    bool remind = false;
    withPeer([&](awdl_peer::Input &) { remind = awdlChannels.remindNow(primary, iwx_boot_time_ns()); });
    if (remind && com.sc_ic.ic_event_handler)
        com.sc_ic.ic_event_handler(&com.sc_ic, IEEE80211_EVT_COUNTRY_CODE_UPDATE, nullptr);
}

void ItlIwx::rxTick()
{
    if (!bzDevice() || !getMainWorkLoop()->inGate() || getMainWorkLoop()->onThread()) return;
    // Independent of RX, including missing window ends.
    if (nanX.running() && !nanPeerTaskBusy) {
        nanXService(nan_probe::Keep);
    }
    // The peer worker sends the two commands; this only asks.
    {
        awdl_data::RxRates caps{};
        if (nanAmpduDue(caps)) iwx_add_task(&com,systq,&nanPeerTask);
    }
    auto &rx = privateRx;
    if (rx.quarantineUntil && !sessionRemovalSettling(iwx_boot_time_ns())) rxPublish();
    liftRestartLatch();
    liftOpeningLimit();
    liftReceiveLatch();
    remindChannelList();
    if (tryAutoRearm()) return;
    if (startSelfArm()) return;
    if (!sampleClockOnTick()) return;
    superviseLiveArm();
    if (!receivePathSettled()) return;
    if (!rx.stage) { openReceivePath(); return; }
    serviceReceiveWindows(iwx_boot_time_ns());
}

/* Samples the device clock of the interface, during passive receive as well as during an
 * arm. False: a live arm has no valid sample on its clock, and the tick waits. */
bool ItlIwx::sampleClockOnTick()
{
    auto &rx = privateRx;
    // Sample the interface GP2 during passive RX as well as during an arm.
    if (rx.stage && !txSession.terminal) {
        uint32_t raw, uncertainty;
        uint64_t stamp;
        if (rxLifetime() && rxClock(raw,uncertainty)) {
            if (txSession.restart && !activeTx.live && !activeTx.preparing && rx.stage == 6 && !rx.busy && !rx.session && rxHealthy()) {
                uint16_t seed;
                read_random(&seed,sizeof(seed));
                txSession.reanchor(activeTx,armTxPending(),raw,seed,iwx_boot_time_ns());
            }
            if (!advanceArmClock(raw,stamp) && activeTx.live
            && !activeTx.owner.fence.pending && !activeTx.quarantineEndNs
            ) {
                // Wait for a valid sample on the original clock. A new baseline needs a real teardown.
                activeTx.coverageTrial.lastTickNs = iwx_boot_time_ns();
                return false;
            }
        }
    }
    return true;
}

/* What a live arm needs on every tick: its mode, the requests that end it, its pause and
 * the flush of a frame that is held. */
void ItlIwx::superviseLiveArm()
{
    auto &rx = privateRx;
    if (activeTx.live) {
        updateArmMode();
        awdl_tx::Trip why = awdl_tx::Trip::None;
        withPeer([&](auto &p) {
            if (p.demandTrip) why = awdl_tx::Trip::Demand;
            else if (p.reason == awdl_peer::DfsOrRoamRequest) why = awdl_tx::Trip::Roam;
            // The data path drains the old fence across takeoverPending and takeoverSuccessor.
            // Its election/report owner supervises real loss independently of the descriptor.
        });
        // The station SET uses peerScan. The remaining peer breaker is a forbidden request.
        if (why == awdl_tx::Trip::Roam) endActiveArm(why);
        else
        tripArm(why);
    }
    if (activeTx.pause.active()) {
        if (awdlStationPrimary() && !awdl_switch::served(awdlStationPrimary())) endActiveArm(awdl_tx::Trip::Channel);
        checkArmPause();
    }
    if (activeTx.live && activeTx.owner.fence.pending) {
        uint64_t stamp;
        if (!readFenceTime(activeTx.owner,stamp))
            tripArm(activeTx.owner.failFlush(awdl_tx::FlushCause::Gp2Read));
        else {
            recordHeldFrame(stamp);
            if (activeTx.owner.fence.matched && !activeTx.owner.fence.requested &&
                !flushInProgress.command && activeTx.timerResult(txTimer->setTimeoutUS(1)) != kIOReturnSuccess)
                activeTx.owner.failFlush(awdl_tx::FlushCause::NextTimer);
            activeTx.owner.tick(stamp);
            tripArm(activeTx.owner.reason());
            if (activeTx.live) rx.nextTickMS = 1;
        }
    }
}

/* Scans, a pause and the health of the path come before any opening or window. False:
 * the tick is spent on one of them, or the path must stay as it is. */
bool ItlIwx::receivePathSettled()
{
    auto &rx = privateRx;
    if (rx.busy || fBzFault) return false;
    if (rx.deferredScan) {
        if (rxClose(RxScan)) return false;
        bool cache = rx.cacheScan;
        rx.deferredScan = false;
        nanScanPass = true; // The path was closed for this scan; it is not held now.
        if (cache) ieee80211_begin_cache_bgscan_counted(&com.sc_ic.ic_if);
        else ieee80211_begin_bgscan_counted(&com.sc_ic.ic_if);
        return false;
    }
    if (activeTx.pause.scanning()) {
        serviceScanPause(iwx_boot_time_ns());
        return false;
    }
    if (activeTx.pause.active() && rx.session && iwx_boot_time_ns()-rx.requestTime >= 2*rxSecond) {
        ++rx.timeouts;
        rxLatch(RxDeadline);
    }
    if (activeTx.live && !rx.closing && (!rxHealthy() || activeTx.syncDisabled)) {
        activeTx.coverageTrial.lastTickNs = iwx_boot_time_ns();
        return false;
    }
    if (rx.stage && !rx.closing) rxHealthNote(2); // A close under way was noted at its start.
    if (rx.stage && (rx.closing || !rxHealthy())) {
        rxClose(rx.latch ? RxReason(rx.latch) : rx.wanted ? RxHealth : RxDisabled);
        return false;
    }
    if (!rx.stage && rx.quarantineUntil) return false;
    if (!rx.stage && !rx.latch) rx.closing = false;
    // A retired arm can leave r.wanted set. Wait for the next enable before reopening.
    if (!rx.stage && nanRest.off) return false;
    if (!rxHealthy()) return false;
    return true;
}

/* Opens the private receive path: the six steps of its identity on the device. An arm in
 * preparation goes live with the sixth. */
void ItlIwx::openReceivePath()
{
    auto &rx = privateRx;
    if (!receivePathMayOpen() || !takeReceiveIdentity()) return;
    rx.epoch = true;
    rxBusy(1);
    rxTransition(RxEnabled);
    if (!addReceiveSteps()) return;
    if (rx.stage == 6 && !rx.latch) rxOpenings.cameUp();
    rxBusy(0);
    getMainCommandGate()->commandWakeup(&rx.busy);
    if (rx.latch) return;
    rxHealthNote(3);
    if (!rxHealthy()) {
        // During ADD, the missed-beacon notification marks
        // closing with RxHealth. Preserve that origin on the existing scan trip.
        rxClose(rx.closing ? RxScan : RxHealth,rx.closing && rx.reason == RxHealth);
        return;
    }
    if (activeTx.preparing) armGoesLive();
    rx.phase = 1;
    rxTransition(RxPhaseA);
    rx.phaseStart = iwx_boot_time_ns();
    if (activeTx.live && rxTimer) rxTimer->setTimeoutUS(1);
}

/* The conditions for an opening, each refusal counted or latched: the NAN link carries
 * the path, no backoff beside 44, not too many openings, and the firmware's versions. */
bool ItlIwx::receivePathMayOpen()
{
    auto &rx = privateRx;
    /* NAN and the P2P device of this path do not run together. The path opens on the NAN
     * link once the link is up under the interface's address; until then the refusals
     * are counted. */
    if (!nanCarries()) {
    if (!(fNan[kgp_bz::NanPathRefused]++ & 0xff)) nanPublish();
    return false;
    }
    ++fNan[kgp_bz::NanPathAllowed];
    // After a failed channel switch the path stays closed beside 44 until the backoff ends.
    // Legacy builds also stop after two device faults beside 44.
    if (awdl_switch::away(awdlStationPrimary()) &&
        (activeTx.coverageTrial.channelSwitch.backoff.holds(iwx_boot_time_ns()) ||
         activeTx.coverageTrial.channelSwitch.recovery.off())) return false;
    // The limit holds for a stretch of time, not for the boot (awdl_switch::OpeningLimit).
    if (rxOpenings.tooMany(iwx_boot_time_ns())) {
        ++rxOpenings.reached;
        rx.latch = RxLimit;
        rxTransition(RxLimit);
        return false;
    }
    /* On c107 the path opens for the c107 table's versions and no others. */
    static_assert(IWX_MAC_CONF_GROUP == 0x03 && IWX_MAC_CONFIG_CMD == 0x08 && IWX_LINK_CONFIG_CMD == 0x09 &&
        IWX_DATA_PATH_GROUP == 0x05 && IWX_SCD_QUEUE_CONFIG_CMD == 0x17 && IWX_ROC_CMD == 0x0e &&
        IWX_ROC_NOTIF == 0xf8, "ids of the arm's path");
    if (!kgp_bz::armVersionsC107(kgp_bz::ArmPathNeeds,[&](uint8_t group,uint8_t id,bool note) {
            return note ? iwx_lookup_notif_ver(&com,group,id) : iwx_lookup_cmd_ver(&com,group,id); })) {
        rx.latch = RxVersion;
        rxTransition(RxVersion);
        return false;
    }
    return true;
}

/* The identity of the opening: the address (an arm's own, or a random one), the station's
 * network and channel, and the memory of the receive queue. False: none could be taken. */
bool ItlIwx::takeReceiveIdentity()
{
    auto &rx = privateRx;
    uint8_t address[6];
    if (activeTx.preparing) {
        if (memcmp(activeTx.armedVif,rx.vif,6) || !memcmp(activeTx.armedVif,com.sc_ic.ic_myaddr,6)) {
            if (memcmp(activeTx.armedVif,rx.vif,6))
                endArmForStationRemoval(awdl_tx::ArmSession::IdentityReplaced);
            else tripArm(awdl_tx::Trip::Addressed);
            return false;
        }
        memcpy(address,activeTx.armedVif,sizeof(address));
    }
    else {
    read_random(address, sizeof(address));
    address[0] = (address[0] & 0xfc) | 2;
    if (!memcmp(address, com.sc_ic.ic_myaddr, 6) || !memcmp(address, rx.vif, 6) ||
        !memcmp(address, rx.address, 6)) {
        rx.latch = RxAddress;
        rxTransition(RxAddress);
        return false;
    }
    }
    memcpy(rx.address, address, 6);
    memcpy(rx.ap, com.sc_ic.ic_bss->ni_bssid, 6);
    rx.channel = ieee80211_chan2ieee(&com.sc_ic, com.sc_ic.ic_bss->ni_chan);
    activeTx.coverageTrial.channelSwitch.linked = awdl_switch::away(rx.channel);
    // With the station on 44 its beacons are the proof again.
    if (!activeTx.coverageTrial.channelSwitch.linked)
        withPeer([](awdl_peer::Input &p) { p.shadow.armProof(0); });
    ++rx.activations;
    rxOpenings.opening(iwx_boot_time_ns());
    rx.generation = com.sc_generation;
    rx.reset = fPc1ResetEpoch;
    // Allocate only once. Clean removal can reuse immutable zero bytes.
    // Partial allocations remain owned until the existing terminal stop.
    auto prepare = [&](iwx_dma_info &dma, bus_size_t bytes, bus_size_t alignment) {
        if (dma.cmd) return true;
        if (iwx_tx_control_alloc(&dma, bytes, alignment)) return false;
        memset(dma.vaddr, 0, bytes);
        return dma.cmd->synchronize(kIODirectionOut) == kIOReturnSuccess;
    };
    if (!prepare(rx.descriptors, IWX_MIN_256_BA_QUEUE_SIZE_GEN3 * sizeof(iwx_tfh_tfd), 256) ||
        !prepare(rx.byteCounts, sizeof(iwx_bz_bc_tbl), 0)) {
        rxOpeningGivenUp();
        rx.latch = RxCommand;
        rx.status = ENOMEM;
        rxTransition(RxCommand);
        return false;
    }
    return true;
}

/* Adds the six steps on the device, in order. False: the driver's lifetime ended while a
 * command slept, and nothing may be touched. */
bool ItlIwx::addReceiveSteps()
{
    auto &rx = privateRx;
    for (unsigned step = 1; step <= 6; ++step) {
        // Include RX delivered while the MAC ADD acknowledgement sleeps.
        if (step == 1 && activeTx.preparing) activeTx.identity = true;
        int err = rxStep(step, false);
        if (!rxLifetime()) return false;
        if (activeTx.coverageTrial.channelSwitch.linked && err && err != ETIMEDOUT && !fBzFault &&
            (step == 3 || step == 4)) {
            // The device refused the second channel context or the link on it and still
            // answers. The path is taken down in order and tried again after the backoff.
            activeTx.coverageTrial.channelSwitch.backoff.fail(iwx_boot_time_ns(),awdl_switch::Setup);
            rx.closing = true;
            break;
        }
        if (err || fBzFault) {
            rxOpeningGivenUp();
            rxFault(RxCommand, err ? err : EIO);
            break;
        }
        rx.stage = step;
        rxHealthNote(4);
        if (!rxHealthy()) {
            if (!rx.deferredScan && rx.reason != RxScan) rxOpeningGivenUp();
            break;
        }
    }
    return true;
}

/* The sixth step succeeded for an arm in preparation: it is live from here. */
void ItlIwx::armGoesLive()
{
    activeTx.preparing = false;
    activeTx.live = true;
    const int managerEnable = sampleManagerSyncEnable();
    withPeer([&](auto &p) { beginArmSupervision(p,managerEnable); });
}

/* Under the peer lock: the peer input starts to supervise the new arm, with the root
 * role taken from the family's current template. */
void ItlIwx::beginArmSupervision(awdl_peer::Input &p, int managerEnable)
{
    auto &rx = privateRx;
    p.relock = {}; // Flap windows belong to a single arm.
    p.txTrial = true;
    // No intake across an arm boundary.
    withIntake([&] {
        intakeOutput = {};
        intakeRate = {};
        // Retain the first arm time across retirements.
        if (!intake.closed.opened) intake.closed.opened = iwx_boot_time_ns();
        intake.open = true;
    });
    const auto liveNs = iwx_boot_time_ns();
    // The new arm derives the root role from the family's current template.
    // A template that is still current for this generation and epoch is fresh evidence.
    memcpy(p.familyRoot.local,rx.vif,sizeof(p.familyRoot.local));
    if (managerEnable >= 0) p.adoptManagerEnable(managerEnable != 0);
    p.adoptRootTemplateForArm();
    p.noteFamilyActivity(liveNs);
    p.refreshRootRole(liveNs);
    // Begin supervision only after the sixth ADD succeeds.
    activeTx.liveSinceNs = liveNs;
    p.prediction.series.churn.start(liveNs);
    p.report.evidence.rate41.start(liveNs);
    p.armEpoch = activeTx.epoch;
    // Time the wait from the successful firmware arm boundary.
    p.report.evidence.wait151.begin(awdl_report::Wait151::Arm, liveNs);
    p.beginRootHistory(); // Aliases and delivered bytes belong to this arm.
    p.armClock = iwx_boot_time_ns;
    p.report.liveClock = iwx_boot_time_ns;
    p.profile.invalid(liveNs);
    if (activeTx.epoch > 1)
        p.resumeProfile(awdl_peer::Input::Profile::Rearm,liveNs);
}

/* With the path open: a live arm runs its session tick; otherwise a window is requested
 * for the root's own window or for the one the shadow planned. */
void ItlIwx::serviceReceiveWindows(uint64_t now)
{
    auto &rx = privateRx;
    if (activeTx.live && (!activeTx.pause.active() || activeTx.coverageTrial.coverage.up ||
                          activeTx.coverageTrial.coverage.pending) &&
        (!rx.session || activeTx.coverageTrial.coverage.up || activeTx.coverageTrial.coverage.pending)) {
        runSessionTick(now);
        return;
    }
    if (rx.session) {
        if (now - rx.requestTime >= 2 * rxSecond) {
            withPeer([&](auto &p) { p.shadow.grants.hint(rx.session == 1 ?
                awdl_shadow::GrantReason::MissingStart : awdl_shadow::GrantReason::MissingEnd); });
            ++rx.timeouts;
            rxLatch(RxDeadline);
            rxClose(RxDeadline);
        }
        return;
    }
    // Give the waiting operator the END before scheduling another passive ADD.
    if (!activeTx.live && txSession.waitingPassiveEnd) return;
    bool rootIssue = false;
    if (requestRootWindow(now,rootIssue)) {
        if (!rootIssue) return;
    } else if (!rxSessionWindows && !planShadowRequest(now)) return;
    requestReceiveWindow(now);
}

/* The shadow planned a window. True: it is to be requested now. */
bool ItlIwx::planShadowRequest(uint64_t now)
{
    auto &rx = privateRx;
    bool pending = false;
    withPeer([&](awdl_peer::Input &p) {
        p.prediction.expire(now);
        p.shadow.check(p.prediction);
        p.shadow.closeAccounting(now-rx.requestTime >= 500000000);
        pending = p.shadow.phase == awdl_shadow::Planned;
    });
    if (!pending) return false;
    uint32_t raw = 0, readUs = 0;
    bool valid = rxClock(raw, readUs), issue = false;
    withPeer([&](awdl_peer::Input &p) { issue = admitPlannedWindow(p,now,valid,raw,readUs); });
    return issue;
}

/* Under the peer lock: the planned window is requested only if nothing blocks it, the
 * clock is known, the budget allows it and it is neither too early nor too late. */
bool ItlIwx::admitPlannedWindow(awdl_peer::Input &p, uint64_t now, bool valid, uint32_t raw, uint32_t readUs)
{
    auto &rx = privateRx;
    bool issue = false;
    auto &plan = p.shadow;
    if (plan.phase != awdl_shadow::Planned) return false;
    uint64_t stamp;
    const auto blockers = p.shadowBlockers(plan.w.target, rxShadowChannel());
    if (blockers) plan.disqualify(blockers);
    else if (!valid || !plan.clock(raw, stamp)) plan.finish(awdl_shadow::ClockUnknown);
    else if (rx.windowsRetired || rx.sparseRequests() >= 600 || rxOpenings.givenUpTooOften(iwx_boot_time_ns()) ||
             now-rx.phaseStart < 10*rxSecond)
        plan.finish(awdl_shadow::Budget);
    else if (stamp + 40*awdl_shadow::tu < plan.w.opening) {
        rx.nextTickMS = unsigned((plan.w.opening - stamp - 40*awdl_shadow::tu)/1000) + 1;
    // A rotated target can be forecast during the cooldown.
    } else if (activeTx.live && !p.txPaused && p.txMode() == awdl_tx::Mode::Follower &&
               now-rx.lastStart < rxSecond && stamp+awdl_shadow::guard+(rxSecond-(now-rx.lastStart))/1000+1000 < plan.w.opening) {
        rx.nextTickMS = unsigned((rxSecond-(now-rx.lastStart))/1000000)+1;
    } else if (now-rx.lastStart < rxSecond) plan.finish(awdl_shadow::Budget);
    else if (stamp + awdl_shadow::guard > plan.w.opening) plan.finish(awdl_shadow::LateStart);
    else {
        plan.protectedUs = awdl_shadow::duration;
        if (activeTx.live) activeTx.coverageTrial.beacons.feed(plan);
        plan.w.request = stamp;
        plan.w.maxReadUs = readUs;
        // A discovery-only grant cannot later authorize an unserved TX slot.
        activeTx.followerGrantMask = p.followerGrantSlots(plan.w.target);
        if (p.txTrial && p.txMode() == awdl_tx::Mode::Follower && !activeTx.followerGrantMask) {
            const auto mask = awdl_tx::followerSlots(p.prediction);
            if (!p.txPaused) p.recordFollowerSlotRefusal(activeTx.prefix,mask);
            plan.disqualify(awdl_shadow::blockedBy(awdl_shadow::NativeSlot));
            return false;
        }
        plan.grants.begin(plan.w.target,p.txTrial);
        plan.setPhase(awdl_shadow::Requested);
        issue = true;
    }
    return issue;
}

/* Asks the device for the window (step 7) and judges its answer. */
void ItlIwx::requestReceiveWindow(uint64_t now)
{
    auto &rx = privateRx;
    if (rx.windowsRetired || rx.sparseRequests() >= 600) return;
    if (now - rx.phaseStart < 10 * rxSecond || now - rx.lastStart < rxSecond) return;
    if (rxSessionWindows) {
        if (rx.phase != 2) rxTransition(RxPhaseB);
        rx.phase = 2;
    }
    rxBusy(7);
    rx.session = 1;
    rx.requestTime = now;
    ++rx.requested;
    if (activeTx.live && !activeTx.pause.active()) activeTx.mi.requests.add(now);
    int err = rxStep(7, false);
    if (!rxLifetime()) return;
    rxBusy(0);
    getMainCommandGate()->commandWakeup(&rx.busy);
    if (err || fBzFault) {
        ++rx.failures;
        withPeer([](auto &p) { p.shadow.grants.hint(awdl_shadow::GrantReason::Command); });
        rxFault(RxCommand, err ? err : EIO);
        return;
    }
    ++rx.accepted;
    if (!rxHealthy()) rxClose(rx.latch ? RxReason(rx.latch) : RxHealth);
}

static void rxCount(uint32_t &counter)
{
    if (counter != UINT32_MAX) ++counter;
}

bool ItlIwx::rxConsume(mbuf_t m, iwx_rx_mpdu_desc *desc)
{
    ReceivedFrame received{};
    received.m = m;
    received.desc = desc;
    auto &rx = privateRx;
    auto &ic = com.sc_ic;
    auto *ni = ic.ic_bss;
    if (fBzFault || !rxLifetime()) { mbuf_freem(received.m); return true; }
    received.scanning = rx.scanCalls || (com.sc_flags & (IWX_FLAG_SCANNING | IWX_FLAG_BGSCAN)) ||
        (ic.ic_flags & IEEE80211_F_BGSCAN) || ic.ic_state == IEEE80211_S_SCAN;
    if (activeTx.pause.active()) received.scanning = received.scanning && !rx.session && !rx.busy;
    else
    received.scanning = received.scanning && !rx.stage && !rx.busy;
    // The AUTH task programs the target before net80211 commits the new state.
    const bool target = ni && ni->ni_chan && ni->ni_chan != IEEE80211_CHAN_ANYC &&
        (ic.ic_state == IEEE80211_S_RUN || ic.ic_state == IEEE80211_S_ASSOC ||
         ic.ic_state == IEEE80211_S_AUTH || com.ns_nstate == IEEE80211_S_AUTH);
    const uint32_t status = le32toh(received.desc->status);
    const bool contradictory = (status & IWX_RX_MPDU_RES_STATUS_SRC_STA_FOUND) &&
        ((status & IWX_RX_MPDU_RES_STATUS_STA_ID_MSK) >> 24) != IWX_STATION_ID;
    received.frame = static_cast<const uint8_t *>(mbuf_data(received.m));
    received.result = awdl_rx::classify(received.frame, mbuf_len(received.m), target ? ni->ni_bssid : nullptr,
        ic.ic_myaddr, target && received.desc->v3.channel == ieee80211_chan2ieee(&ic, ni->ni_chan),
        contradictory, received.scanning);
    // Beside 44 the AWDL frames arrive on 44 while the station's frames stay on its channel.
    received.beside44 = activeTx.coverageTrial.channelSwitch.linked;
    // Inside a session the radio should be on 44. Whatever it receives elsewhere then
    // disproves a window that the session was to prove.
    if (received.beside44 && received.desc->v3.channel != awdl_link::wire() && activeTx.coverageTrial.coverage.up)
        withPeer([&](awdl_peer::Input &p) { p.shadow.heardElsewhere(awdl_link::heard(received.desc->v3.channel),le32toh(received.desc->v3.gp2_on_air_rise)); });
    if (received.result.path == awdl_rx::Station) {
        noteStationFrame(received);
        return false;
    }
    received.dbm = iwx_rxmq_get_signal_strength(&com, received.desc);
    if (received.result.path == awdl_rx::Scan) {
        passScanFrame(received);
    } else if (rx.phase && !received.scanning && !rx.closing && !rx.latch && rxHealthy() &&
               received.desc->v3.channel == (received.beside44 ? awdl_link::wire() : rx.channel) && mbuf_len(received.m) >= 24 && memcmp(received.frame + 10, rx.ap, 6)) {
        auto &sample = rx.sample[rx.phase == 1 ? 0 : rx.session == 2 ? 2 : 1];
        // Beside 44: what reached us on 44, for us alone or for a group.
        if (received.beside44) countBeside44(received);
        if (received.result.kind < awdl_rx::Control) {
            rxCount(sample.management[received.result.kind]);
            // PASS_ALL scan beacons/probe responses have no per-MPDU scan UID.
            // Even after scan completion, exclude these types from the positive control.
            if (received.result.kind != awdl_rx::Beacon && received.result.kind != awdl_rx::ProbeResponse &&
                !(received.frame[10] & 1) && (received.frame[0] & 3) == 0)
                rxCount(sample.positive);
            rxCount(sample.rssi[received.dbm == -256 ? 0 : received.dbm < -80 ? 1 : received.dbm < -60 ? 2 : 3]);
        }
        if (received.result.path == awdl_rx::Action) {
            rxCount(sample.accepted[received.result.subtype == 3]);
            // Count only actions rescued from Short in this phase A sample.
            if (rx.phase == 1 && received.result.zeroPadded) rxCount(rx.zeroPadded);
            observeAwdlAction(received);
        } else rxCount(sample.rejects[received.result.reason]);
    }
    mbuf_freem(received.m);
    return true;
}

/* A frame of the station's own network. Counted for the arm; a beacon also feeds the
 * shadow, which measures the station's presence against our windows on 44. */
void ItlIwx::noteStationFrame(ReceivedFrame &received)
{
    auto &rx = privateRx;
    if (activeTx.live && (activeTx.coverageTrial.coverage.up || activeTx.coverageTrial.coverage.probe))
        ++activeTx.coverageTrial.station.rx;
    if (received.result.kind == awdl_rx::Beacon && rx.stage == 6 && rxHealthy())
        withPeer([&](awdl_peer::Input &p) { noteStationBeacon(p,received); });
}

/* The station's beacon: the reference for the due times, and inside a window the measured
 * disproof of it. */
void ItlIwx::noteStationBeacon(awdl_peer::Input &p, ReceivedFrame &received)
{
    auto &rx = privateRx;
    if (p.shadow.phase != awdl_shadow::Idle) {
        p.prediction.expire(iwx_boot_time_ns());
        p.shadow.check(p.prediction);
        if (!rxShadowChannel()) p.shadow.disqualify(awdl_shadow::blockedBy(awdl_shadow::ChannelDFS));
    }
    p.shadow.beacon(received.frame, mbuf_len(received.m), received.desc->v3.channel, rx.ap,
                    le32toh(received.desc->v3.gp2_on_air_rise), rx.phase == 1 && !rx.session);
    // The station's beacon on its own channel: the reference for the due times,
    // and inside a window the measured disproof.
    p.shadow.stationBeacon(received.frame, mbuf_len(received.m), received.desc->v3.channel, rx.ap, le32toh(received.desc->v3.gp2_on_air_rise));
    if (received.beside44) p.shadow.heardElsewhere(awdl_link::heard(received.desc->v3.channel), le32toh(received.desc->v3.gp2_on_air_rise));
    // Apply the armed cadence before scoring a close.
    if (p.shadow.havePrevious && p.shadow.previous.gp2 == le32toh(received.desc->v3.gp2_on_air_rise))
        recordBeaconAnchor(p.shadow.previous);
    if (activeTx.live) activeTx.coverageTrial.beacons.feed(p.shadow);
    p.shadow.closeAccounting(false);
}

/* A frame of another network heard during a scan goes to the scan's own receiver. */
void ItlIwx::passScanFrame(ReceivedFrame &received)
{
    auto &ic = com.sc_ic;
    ieee80211_rxinfo info = {};
    info.rxi_chan = received.desc->v3.channel;
    info.rxi_rssi = MAX(0, MIN(ic.ic_max_rssi, received.dbm - IWX_MIN_DBM));
    info.rxi_tstamp = (uint32_t)le64toh(received.desc->v3.tsf_on_air_rise);
    info.rxi_flags = IEEE80211_RXI_FOREIGN_SCAN;
    if (info.rxi_chan)
        ieee80211_recv_mgmt(&ic, received.m, nullptr, &info, received.frame[0] & IEEE80211_FC0_SUBTYPE_MASK);
}

/* Beside 44: what reached us on 44, for us alone or for a group, and for a frame for us
 * alone whether it came in a slot we advertised. */
void ItlIwx::countBeside44(const ReceivedFrame &received)
{
    auto &rx = privateRx;
    const bool group = received.frame[4] & 1;
    if (group || !memcmp(received.frame+4,rx.vif,6)) activeTx.coverageTrial.channelSwitch.counters.receive(received.frame[0],group);
    // A frame for us alone, by the slot of the sequence we advertised.
    const auto &sent = activeTx.coverageTrial.advertised;
    if (!group && !memcmp(received.frame+4,rx.vif,6) && sent.opening) {
        auto &away = activeTx.coverageTrial.channelSwitch;
        const uint64_t at = sent.opening+int64_t(int32_t(le32toh(received.desc->v3.gp2_on_air_rise)-uint32_t(sent.opening)));
        if (at >= sent.opening)
            ++away.counters.unicastBySlot[(away.radio>>sent.slotAt(at))&1 ?
                awdl_switch::Counters::InsideSlots : awdl_switch::Counters::OutsideSlots];
    }
}

/* An AWDL action frame: observed under the peer lock, then the arm's mode, the receive
 * timer and the peer's wake follow what the observation found. */
void ItlIwx::observeAwdlAction(ReceivedFrame &received)
{
    auto &rx = privateRx;
    auto &ic = com.sc_ic;
    received.foreign = memcmp(received.frame + 10, ic.ic_myaddr, 6) &&
        memcmp(received.frame + 10, rx.vif, 6) && memcmp(received.frame + 10, rx.address, 6);
    if (received.foreign && activeTx.live) awdl_report::State::reserveRootAlias(*this);
    withPeer([&](awdl_peer::Input &p) { observeActionFrame(p,received); });
    if (activeTx.live) updateArmMode();
    // The receive edge uses the same takeover exemption of the data path as rxTick.
    if (received.schedule && rxTimer) rxTimer->setTimeoutMS(1);
    if (received.arm) awdl_peer::wakePeer(*this, iwx_boot_time_ns(), 1000);
}

/* Under the peer lock: counts who sent the frame, measures a foreign sender's timeline
 * and gives the frame to the peer input. */
void ItlIwx::observeActionFrame(awdl_peer::Input &p, ReceivedFrame &received)
{
    auto &rx = privateRx;
    auto *ni = com.sc_ic.ic_bss;
    // Independent of the native handoff and its return.
    received.now = iwx_boot_time_ns();
    // After a storm only passive root acquisition may restart.
    received.acquire = p.acquireRoot(received.now);
    countRolelessAndMaster(p,received);
    if (received.foreign && received.acquire && rx.epoch && rx.phase == 1 && rx.stage == 6 &&
        (received.beside44 || (rx.channel == awdl_link::wire() && ni->ni_chan->ic_freq == awdl_link::frequency(awdl_link::wire()))))
        measureSender(p,received);
    received.arm = p.observe(received.frame, mbuf_len(received.m), awdl_link::heard(received.desc->v3.channel), received.beside44 ? awdl_link::frequency() : ni->ni_chan->ic_freq,
                    received.dbm, le32toh(received.desc->v3.gp2_on_air_rise),
                    received.foreign && peerTimer && rx.epoch && rx.phase == 1 && rx.stage == 6,received.now);
}

/* Counts only: a foreign sender heard while we neither follow nor are root, and a frame
 * of the master we follow, each by the first condition that keeps it from being measured. */
void ItlIwx::countRolelessAndMaster(awdl_peer::Input &p, ReceivedFrame &received)
{
    auto &rx = privateRx;
    auto *ni = com.sc_ic.ic_bss;
    // Counts only: a foreign sender heard while we neither follow nor are root.
    received.roleless = received.foreign && !p.air.following() && p.txMode() != awdl_tx::Mode::Root;
    if (received.roleless) {
        ++nanRoleless[0];
        if (!received.acquire) ++nanRoleless[1];
        else if (!(rx.epoch && rx.phase == 1 && rx.stage == 6)) ++nanRoleless[2];
        else if (!(received.beside44 || (rx.channel == awdl_link::wire() && ni->ni_chan->ic_freq == awdl_link::frequency(awdl_link::wire())))) ++nanRoleless[3];
    }
    // Counts only: a frame of the master we follow.
    received.ofMaster = received.foreign && p.air.following() && awdl_air::same(received.frame+10,p.air.master.a.sender);
    if (received.ofMaster) {
        ++nanMasterRx[0];
        if (!received.acquire) ++nanMasterRx[1];
        else if (!(rx.epoch && rx.phase == 1 && rx.stage == 6)) ++nanMasterRx[2];
        else if (!(received.beside44 || (rx.channel == awdl_link::wire() && ni->ni_chan->ic_freq == awdl_link::frequency(awdl_link::wire())))) ++nanMasterRx[3];
        else ++nanMasterRx[4];
    }
}

/* A foreign frame heard on 44 measures its sender's timeline: the prediction observes it,
 * and a new anchor plans the shadow's next window. */
void ItlIwx::measureSender(awdl_peer::Input &p, ReceivedFrame &received)
{
    auto &rx = privateRx;
    auto &forecast = p.prediction;
    received.oldTime = p.prediction.observedNs;
    received.oldLocks = p.prediction.series.locks;
    // A weak frame still measures its sender's timeline. The election refuses
    // it only as a new sync master, and counts that refusal itself.
    if (p.txTrial) p.air.noteFrameRssi(received.dbm);
    else p.air.forgetFrameRssi();
    const bool measured = (!p.txTrial || (!rx.windowsRetired && !rx.busy && rx.session == 2 &&
        activeTx.coverageTrial.coverage.measured(activeTx.lastClock+
            int32_t(le32toh(received.desc->v3.gp2_on_air_rise)-uint32_t(activeTx.lastClock)))));
    if (received.roleless) ++nanRoleless[measured ? 5 : 4];
    // Its next frame comes in a slot of its own choosing.
    if (received.roleless && (measured || !rx.windowsRetired)) {
        ++nanRolelessHeard[0];
        nanRolelessHeard[1]+=nanPlan.log.kind!=nan_plan::Shape::Full;
        nanPlanSearch(received.now/1000);
    }
    // The descriptor named 44 above; the host's timer adds nothing.
    if (!measured)
        ++nanHeardOn44[received.roleless ? 0 : 1][rx.windowsRetired ? 0 : rx.busy ? 1 : rx.session != 2 ? 2 : 3];
    if (measured || !rx.windowsRetired)
    {
        // What the observer did with the master's frame.
        uint64_t skips[awdl_peer::Input::Profile::Skips], refusals[awdl_air::Election::Rejects];
        memcpy(skips,p.profile.skips,sizeof(skips));
        memcpy(refusals,p.air.rejects,sizeof(refusals));
        p.observeRoot(received.frame, mbuf_len(received.m), le32toh(received.desc->v3.gp2_on_air_rise), received.now, rx.vif);
        if (received.ofMaster) {
            ++nanMasterRx[5];
            bool named = forecast.observedNs != received.oldTime;
            nanMasterRx[20] += named;
            for (unsigned i=0; i<awdl_peer::Input::Profile::Skips; ++i)
                if (p.profile.skips[i] != skips[i]) { ++nanMasterRx[6+i]; named = true; }
            for (unsigned i=0; i<awdl_air::Election::Rejects; ++i)
                if (p.air.rejects[i] != refusals[i]) { ++nanMasterRx[13+i]; named = true; }
            nanMasterRx[21] += !named;
        }
    }
    if (p.txTrial && received.oldLocks != forecast.series.locks) {
        activeTx.coverageTrial.advertised = {};
        activeTx.coverageTrial.declines.discard();
        activeTx.rootGrant.phase = awdl_shadow::Idle;
    }
    p.shadow.check(forecast);
    if (!forecast.anchors) p.strongAnchors = 0;
    if (received.oldTime != forecast.observedNs) planShadowAfterAnchor(p,received);
}

/* The prediction took the frame as a new anchor: counts strong anchors, and lets the
 * shadow plan the window it listens in next. */
void ItlIwx::planShadowAfterAnchor(awdl_peer::Input &p, ReceivedFrame &received)
{
    auto &rx = privateRx;
    auto &forecast = p.prediction;
    if (forecast.anchors == 1 || received.dbm < -65) p.strongAnchors = 0;
    if (received.dbm >= -65 && p.strongAnchors < 3) ++p.strongAnchors;
    if (p.scanPaused() && forecast.anchors == 3 && p.strongAnchors == 3)
        p.reason = awdl_peer::Armed;
    const bool channelOK = rxShadowChannel();
    bool busy = rx.session || rx.busy || rx.windowsRetired;
    if (activeTx.live && !activeTx.pause.active())
        busy = rx.windowsRetired;
    uint32_t searchMask = UINT32_MAX, earliestUs = 0;
    if (activeTx.live && !activeTx.pause.active()) {
        // Bootstrap in a mutually served slot before the first 41.
        activeTx.coverageTrial.beacons.feed(p.shadow);
        if (p.txMode() != awdl_tx::Mode::Root)
            searchMask = p.followerSearchMask(activeTx.prefix,busy);
    } else
    // An empty intersection has no eligible follower target.
    if (activeTx.live && p.txMode() == awdl_tx::Mode::Follower)
    {
        searchMask = p.followerSearchMask(activeTx.prefix,busy);
        if (p.mi.current(p.current151(),p.miLock(iwx_boot_time_ns())) && (searchMask & p.mi.bitmap)) {
            searchMask &= p.mi.bitmap;
            const uint64_t age = received.now-rx.lastStart;
            earliestUs = awdl_shadow::guard + 2000 +
                (age < rxSecond ? unsigned((rxSecond-age+999)/1000) : 0);
        }
    }
    const auto prior = p.shadow.phase;
    p.shadow.observe(forecast, com.sc_generation, [&](uint32_t target) {
        return p.shadowBlockers(target, channelOK);
    },
        busy
        || (activeTx.live && p.txMode() == awdl_tx::Mode::Root)
        , p.familyTemplate(), searchMask, earliestUs);
    if (activeTx.live && forecast.anchors == 3) recordPeerClockAnchor(p);
    received.schedule = p.shadow.phase == awdl_shadow::Planned &&
        (prior != awdl_shadow::Planned || received.oldLocks != forecast.series.locks);
}

// Copy only a validated MSDU, before the RX ring recycles.
// The transmitter must have been heard recently; see knownDataPeer.
uint64_t ItlIwx::knownDataPeerToken(const uint8_t *ta)
{
    uint64_t known = 0;
    withPeer([&](auto &p) { known = p.knownDataPeer(ta,privateRx.vif,iwx_boot_time_ns()); });
    return known;
}

// Resolve a data frame's transmitter. A BA station of the same transmitter that is
// still returning data keeps its token while the action frames are momentarily quiet.
uint64_t ItlIwx::dataPeerToken(const uint8_t *address,uint64_t expected,DataCheck check)
{
    auto token = knownDataPeerToken(address);
    auto *station = peerStationFor(address);
    if (station && !token && check == DataCheck::Ingress && stationReturningData(*station)) {
        token = station->token;
        ++rxPeerStats.acceptedByStation;
    }
    if (token && (!expected || expected == token)) {
        if (check == DataCheck::Ingress) ++rxPeerStats.accepted;
        return token;
    }
    if (check == DataCheck::Ingress) ++rxPeerStats.unknown[station ? RxPeerStats::WithStation : RxPeerStats::Unheard];
    if (station) ++baStats.unknownWithStation;
    return 0;
}

void ItlIwx::countDataOutsideSession(unsigned site,uint64_t air)
{
    static_assert(unsigned(decltype(activeTx.coverageTrial.coverage)::LateBins) == decltype(dataInput)::outsideLateBins,"one bin per answer");
    const auto &coverage = activeTx.coverageTrial.coverage;
    dataInput.outsideAt(site,coverage.late(air),dataInput.outsideStateOf(privateRx.closing,privateRx.latch,
        activeTx.pause.active(),rxHealthy(),privateRx.session == 2,coverage.request != 0));
}

bool ItlIwx::queueReceivedData(const uint8_t *f, unsigned n, bool pad, uint64_t air, awdl_data::Subframe sub, bool reordered,
                          bool priorSession)
{
    const auto &coverage = activeTx.coverageTrial.coverage;
    // Inside the live session, or released from the session directly before it, or on the
    // air in the bounded tail of an accepted session while the next one is being set up.
    const bool live = privateRx.session == 2 && (coverage.live(air) || priorSession);
    const bool tail = AWDL_PART_PRIOR_SESSION && !live && coverage.tail(air);
    /* On the NAN link the firmware receives on 44 and acknowledges whether a session of ours
     * runs or not; a session is a timer of the host there. A data frame that the firmware
     * acknowledged and that is refused here for arriving between two sessions is a loss the
     * sender learns of only from its own timers; on hardware 152 such frames were refused in
     * one run. With the arm up such a frame is taken like one inside a session. */
    const bool link = AWDL_PART_NAN_AWDL && activeTx.live && !(live || tail);
    const bool eligible = (live || tail || link) && !privateRx.closing &&
        !privateRx.latch && !activeTx.pause.active() && rxHealthy();
    const uint64_t sessionValue = coverage.request ? coverage.request : link ? decltype(dataInput)::linkSession : 0;
    if (eligible && link) ++dataInput.linkTaken;
    if (eligible && (tail || priorSession)) ++baStats.sessionEdge[tail ? 0 : 1];
    if (activeTx.live && (!eligible || !sessionValue)) countDataOutsideSession(decltype(dataInput)::OutsideAtQueue,air);
    const bool accepted = dataInput.accept(activeTx.live,eligible ? sessionValue : 0,privateRx.vif,f,n,pad,iwx_boot_time_ns(),
        [&](const uint8_t *ta) {
            const auto token = dataPeerToken(ta,0,reordered ? DataCheck::Recheck : DataCheck::Ingress);
            // Only decoded data from a known peer establishes reply eligibility.
            if (token) withPeer([&](auto &p) {
                const auto host = iwx_boot_time_ns();
                if (auto *station = peerStationFor(ta)) {
                    if (station->token == token) notePeerStationData(*station,host);
                }
                // Invalidate retry history before testing this decoded MPDU.
                if (const auto *track = p.air.transmitter(ta)) dataInput.observeClock(token,track->clockStart);
                p.dataPeers.received(token,host);
                p.air.observeData(ta,host);
                // Data that arrives keeps the presence beside 44.
                activeTx.coverageTrial.channelSwitch.presence.arrived(host);
                p.noteUnicast(ta,host);
            });
            return token;
        },
        [&](const awdl_data::Msdu &m, const uint8_t *payload, unsigned size) -> mbuf_t {
            /* The packet is one buffer, as a network driver hands it up. A small header mbuf
             * with the Ethernet header and the first 74 octets, and the rest in a chain behind
             * it, goes well only for a packet whose headers lie in those 74 octets. On hardware
             * a Mac sent one TCP segment of 14 kB as ten IPv6 fragments, and the kernel stopped
             * in the stack's input thread on an mbuf without packet header while it put them
             * together. */
            mbuf_t packet = nullptr;
            unsigned parts = 1;
            const size_t whole = 14+size_t(size);
            if (mbuf_allocpacket(MBUF_DONTWAIT,whole,&parts,&packet) || !packet) return nullptr;
            if (parts != 1 || !(mbuf_flags(packet) & MBUF_PKTHDR) || mbuf_next(packet) || mbuf_nextpkt(packet) ||
                mbuf_maxlen(packet) < whole ||
                mbuf_copyback(packet,0,14,m.ethernet,MBUF_DONTWAIT) ||
                mbuf_copyback(packet,14,size,payload,MBUF_DONTWAIT) || mbuf_next(packet)) {
                mbuf_freem(packet);
                return nullptr;
            }
            mbuf_setlen(packet,whole);
            mbuf_pkthdr_setlen(packet,whole);
            // Known unicast, past duplicate rejection and allocation. Keep the delivered
            // bytes intact.
            if (m.ethernet[12]==0x86 && m.ethernet[13]==0xdd) {
                nanResolve.receive(f+10,payload,size,iwx_boot_time_ns()/1000);
                nanPeerAnswers.address(f+10,payload,size,iwx_boot_time_ns()/1000);
            }
            // Only in the copy for the host, after the resolver read the original.
            if (auto *up = static_cast<uint8_t *>(mbuf_data(packet)))
                nanAnswerGroup += awdl_mdns::answerToGroup(up,up+14,size);
            return packet;
        },sub,reordered,eligible && tail);
    // Count decoded reverse UDP only after admission,
    // with its original GP2 stamp even when BA delivery was deferred.
    if (accepted && !memcmp(f+10,nanPeerAddress,6)) {
        awdl_data::Msdu m{};
        if (awdl_data::decodeFrame(f,n,pad,privateRx.vif,m,false,sub.split) == awdl_data::DecodeError::None &&
            m.ethernet[12] == 0x86 && m.ethernet[13] == 0xdd) {
            const auto flow = nan_bulk::ports(f+m.offset,m.length,true);
            if (flow) withPeer([&](auto &p) {
                const auto host = iwx_boot_time_ns();
                const auto *peer = p.dataPeers.observed(f+10,p.generation);
                if (peer && nanBulk.active(peer->token,host) && flow == nanBulk.pair) {
                    const auto k = nan_bulk::slot(p.air.transmitter(f+10),unsigned(nanBulk.log.primary),host,uint32_t(air),true);
                    // Publish admission without waiting for TX.
                    nanBulk.receive(k,&nan_bulk::Rx::udp);
                    // Retain the air-rise clock across BA.
                    if (returns.log.run==nanBulk.log.run) returns.udp(k,uint32_t(air),host/1000);
                }
            });
        }
    }
    if (accepted) awdl_peer::wakePeer(*this,iwx_boot_time_ns(),1);
    return accepted;
}

// The packet of a group frame. One buffer with its packet header, built as the maker in
// queueReceivedData() builds the packet of a frame addressed to us; the two differ in nothing
// but their place.
static mbuf_t makeGroupDataPacket(const awdl_data::Msdu &m, const uint8_t *payload, unsigned size)
{
    mbuf_t packet = nullptr;
    unsigned parts = 1;
    const size_t whole = 14+size_t(size);
    if (mbuf_allocpacket(MBUF_DONTWAIT,whole,&parts,&packet) || !packet) return nullptr;
    if (parts != 1 || !(mbuf_flags(packet) & MBUF_PKTHDR) || mbuf_next(packet) || mbuf_nextpkt(packet) ||
        mbuf_maxlen(packet) < whole ||
        mbuf_copyback(packet,0,14,m.ethernet,MBUF_DONTWAIT) ||
        mbuf_copyback(packet,14,size,payload,MBUF_DONTWAIT) || mbuf_next(packet)) {
        mbuf_freem(packet);
        return nullptr;
    }
    mbuf_setlen(packet,whole);
    mbuf_pkthdr_setlen(packet,whole);
    return packet;
}

/* A data frame on 44 to a group address, from the receive path,
 * in the same context as a frame addressed to us. Counted by what became of it. */
void ItlIwx::receiveGroupFrame(const uint8_t *f, unsigned n, const iwx_rx_mpdu_desc &desc, unsigned bin)
{
    // The descriptor context is preserved across the queue.
    (void)bin;
    auto &groupRx = dataInput.groupRx;
    ++groupRx.entered;
    if (n < 26 || memcmp(f+16,kgp_bz::AwdlBssid,6)) return;
    ++groupRx.awdl;
    // Count the validated Ethernet destination.
    awdl_data::Msdu m{};
    if (!awdl_data::groupTaken(awdl_data::groupKind(f+4)) || (desc.mac_flags2 & IWX_RX_MPDU_MFLG2_AMSDU) ||
        awdl_data::decodeGroup(f,n,desc.mac_flags2 & IWX_RX_MPDU_MFLG2_PAD,privateRx.vif,m) != awdl_data::DecodeError::None) {
        ++groupRx.refused;
        return;
    }
    const auto kind = awdl_data::groupKind(m.ethernet);
    if (!activeTx.live || privateRx.closing || privateRx.latch || activeTx.pause.active() || !rxHealthy()) { ++groupRx.outside; return; }
    const uint64_t token = dataPeerToken(f+10,0,DataCheck::Recheck);
    if (!token) { ++groupRx.unknownSender; return; }
    if (groupRx.repeat(f+10,m.seq,m.tid,m.retry)) { ++groupRx.repeats; return; }
    const uint64_t now = iwx_boot_time_ns();
    groupRx.remember(f+10,m.seq,m.tid,now);
    if (!groupRx.room(now)) { ++groupRx.capped; return; }
    const auto &coverage = activeTx.coverageTrial.coverage;
    const bool taken = dataInput.acceptGroup(coverage.request ? coverage.request : decltype(dataInput)::linkSession,token,m,f+m.offset,kind,now,
        makeGroupDataPacket,bin);
    if (taken && groupRx.lastGroupEvent) {
        uint8_t phase=0;
        groupRx.stream.radio(groupRx.lastGroupEvent,le32toh(desc.v3.gp2_on_air_rise),desc.v3.channel,kgp_bz::rxMacContext(desc),phase);
    }
    if (taken) awdl_peer::wakePeer(*this,now,1);
}

/* An action frame of a peer, already checked as AWDL, with its elements.
 * If it carries the peer's whole AirDrop entry, the host gets the multicast DNS answer it
 * cannot hear on this firmware: c109 hands us no group frame with the AWDL BSSID unless
 * acknowledgements are given up. Only what the peer sent goes into the answer; the rules
 * and the troubleshooting are in NanAnnounce.hpp. */
void ItlIwx::nanPeerAnswerHeard(const uint8_t *peer, const uint8_t *elements, size_t size)
{
    using nan_announce::PeerAnswers;
    const uint64_t nowUs = iwx_boot_time_ns()/1000;
    nanPeerAnswers.expire(nowUs);
    if (peer[0]&1) return;
    // An entry without its text record keeps a standing answer alive.
    const auto carried = nan_announce::reading(elements,size,nanPeerAnswerEntry);
    PeerAnswers::Row *row = nullptr;
    const auto step = carried == nan_announce::Reading::Whole ? nanPeerAnswers.heard(peer,nanPeerAnswerEntry,nowUs,row) :
        carried == nan_announce::Reading::WithoutText ? nanPeerAnswers.heardWithoutText(peer,nanPeerAnswerEntry,nowUs,row) :
        PeerAnswers::Nothing;
    if (step != PeerAnswers::First && step != PeerAnswers::Again) return;
    nanPeerAnswers.handed(*row,step,nowUs,nanPeerAnswerHandUp(*row));
}

// Queue the answer for the host where a group frame of the peer would be queued, and under
// the conditions of receiveGroupFrame(): the receive path open, the sender a peer it knows.
bool ItlIwx::nanPeerAnswerHandUp(const nan_announce::PeerAnswers::Row &row)
{
    if (!activeTx.live || privateRx.closing || privateRx.latch || activeTx.pause.active() || !rxHealthy()) return false;
    const uint64_t token = dataPeerToken(row.mac,0,DataCheck::Recheck);
    if (!token) return false;
    const unsigned size = nan_announce::build(row.entry,row.mac,row.ip,nanPeerAnswerFrame,sizeof(nanPeerAnswerFrame));
    if (!size) return false;
    const auto &coverage = activeTx.coverageTrial.coverage;
    const uint64_t now = iwx_boot_time_ns();
    const bool taken = dataInput.acceptMade(coverage.request ? coverage.request : decltype(dataInput)::linkSession,
        token,nanPeerAnswerFrame,size,now,makeGroupDataPacket);
    if (taken) awdl_peer::wakePeer(*this,now,1);
    return taken;
}

// The family manager's sync-enable flag, or -1 when the manager cannot be sampled here.
int ItlIwx::sampleManagerSyncEnable()
{
    if (!sampleFamily || !getMainWorkLoop()->inGate()) return -1;
    const auto family = sampleFamily(getController());
    return family.valid ? int((family.flags & 2) != 0) : -1;
}

// Everything rxPublish snapshots before it builds registry objects. The kernel stack is
// 16 KB and the family reaches rxPublish deep in its own call chain, so none of this may
// live on the stack. One instance is allocated per publication and freed on every exit.
struct ItlIwx::PublishScratch {
    // Copy only fixed numeric evidence under the port lock.
    // Allocate registry objects after unlocking; no frame is serialized.
    // Copy only ordered TLV headers and frequencies for publication.
    // Copy the independent numeric census, never the owned MI body.
    awdl_mif::Census *miCensus = nullptr;
    awdl_shadow::GrantEvidence grants;
    awdl_tx::TemplateCensus *census = nullptr;
    awdl_cap::Requests capabilityRequests{};
    awdl_tx::TemplateDryRun templateDryRun{};
    unsigned templateBuild = 0; // The retained template against the card's own streams.
    awdl_peer::Evidence evidence = {};
    awdl_prediction::TemplateSummary templates[2]; // Numeric results only
    awdl_prediction::SetHistory sets = {}, preDelivery = {};
    // A bounded ring snapshot is too large for the kernel stack.
    awdl_prediction::Series *series = nullptr;
    awdl_shadow::Series *shadow = nullptr;
    awdl_peer::Rearm recovery;
    awdl_peer::Redraw redraw;
    awdl_shadow::ReportGates reportGates; // Address-free covered-window counters.
    uint64_t reportSample = 0;
    awdl_report::Evidence *reports = nullptr;
    awdl_shadow::Election election = {};
    uint32_t shadowLock = 0, shadowPhase = 0;
    // Snapshot the returned fields only, including an empty/error reply.
    awdl_channels::Observation channelInfo;
    uint64_t channelHistory[11]{}; // The last eight answers, events held and posted late, reminders.
    // Read profile and reply evidence in the same critical section.
    awdl_channels::ProfileSnapshot profile = {};
    uint16_t country51 = 0;
    bool countrySeen = false;
    bool sampled = false;
    unsigned depth = 0, breaker = 0, scanPause = awdl_peer::NoPause;
    bool started = false;
    uint64_t snapshotNs = 0;
    uint64_t publishedAtNs = 0; // Sample time of this publication, for the cadence of a consumed arm.
    static void *operator new(size_t, void *storage) { return storage; }
    // The helpers free each series after publishing it and clear the pointer. Whatever a
    // helper left behind, for example on an early return, is freed here.
    ~PublishScratch() {
        if (miCensus) IOFree(miCensus,sizeof(*miCensus));
        if (census) IOFree(census,sizeof(*census));
        if (series) IOFree(series,sizeof(*series));
        if (shadow) IOFree(shadow,sizeof(*shadow));
        if (reports) IOFree(reports,sizeof(*reports));
        if (follower.restartRows) IOFree(follower.restartRows,sizeof(awdl_air::Election::restartRecords));
    }
    // Follower, election and report diagnostics copied under the peer lock.
    struct Follower {
    awdl_data::Output output;
    uint64_t followMs = 0, lastRootChangeNs = 0, switches = 0, lost[2]{}, family[3]{};
    // Publish counts and durations only, including empty opportunities.
    uint64_t paths[awdl_peer::Kick+1]{};
    // No template bytes or identities cross the snapshot boundary.
    // Copy presence statistics under the election lock.
    uint64_t search[7]{}, longestLossNs[2]{}, prevented = 0, lostBeside[3]{}, listenedSpans = 0, sessionProven = 0, proofRefused[3]{};
    uint64_t driver = 0, agrees = 0;
    uint32_t masterMetric = 0, selfMetric = 0;
    // The least slots, the family's root always, the family elects the Mac, the
    // driver's mode, following, the master's reachable slots, the station's channel, masters not taken by case (four),
    // masters let go, the last case, sync frames and master indications sent as root, devices heard now that are not taken.
    uint64_t useful[16]{};
    awdl_peer::Input::Profile profile{};
    uint64_t airRejects[awdl_air::Election::Rejects]{}, resets[awdl_peer::Reasons]{};
    uint64_t reportResets[awdl_report::LockLost+1]{}, rejected[3]{}, breakerAge = 0, quiet = 0;
    uint64_t bridges[3]{}, decisions[awdl_peer::Input::PlanDecisions]{};
    uint64_t waitMs[5]{}, responseMs[5]{}, prior151[2]{}, unanswered = 0, carries = 0;
    // Export report edges and response deadlines as numeric counters only.
    uint64_t disableAfter[awdl_peer::Input::DisableEvents]{}, reenableMs[5]{};
    // Copy gate evidence under the peer lock before publishing.
    uint64_t staleReopens = 0, scanNo46 = 0, staleMs[5]{}, rearmMs[5]{};
    uint64_t phases[awdl_shadow::Accounting+1]{}, deferred[5]{}, deferredMs[5]{}, paused225[6]{}, paused225Ms[5]{};
    uint64_t silentInArm = 0, verificationNo46 = 0, verification[2]{}, rootAge[5]{};
    uint64_t mifBlocked[awdl_peer::Input::MifBlocks]{};
    uint64_t reenables = 0, lateFamily = 0, silentAtG = 0;
    uint64_t recovered = 0, disabledCount = 0, disabledMax = 0;
    uint64_t liveTrips[awdl_report::LockLost+1]{}, tripEndMs[5]{};
    unsigned breaker = 0;
    bool validProfile = false;
    // Snapshot only aggregate counts and durations from the private plan and queues.
    uint64_t hostRotations[33]{}, adoptMs[5]{}, resumeMs[5]{}, unexpected[5]{};
    awdl_data::TxStats tx{};
    uint64_t restartBins[awdl_air::Restarts]{}, peerChanged[awdl_air::Election::RevisionCauses]{};
    // Copy the numeric ring off the kernel stack for the registry serializer.
    awdl_air::Election::RestartRecord *restartRows = nullptr;
    } follower;
    // Tree, takeover and presence diagnostics copied under the peer lock.
    struct Tree {
    // Export one counter for each possible SET 129 served-slot count.
    uint32_t planTransfer44[17]{};
    uint64_t parentReroot[2]{}, planWide[3]{}, treeSplits = 0, shorterPathRefused = 0;
    // Publish decision counts without exporting any voter or root identity.
    awdl_peer::Input::TreeCounters treeCounters{};
    // Publish only counts and elapsed-time bins from the takeover.
    awdl_peer::Input::TakeoverHold::Counts takeoverCounts{};
    uint64_t parking[awdl_peer::Input::ParkingEvents]{}; // Report parking transitions.
    // Copy only numeric diagnostics while the peer lock is held.
    decltype(awdl_peer::Input::silence) silence{};
    uint64_t presenceFailures[awdl_peer::Input::PresenceFailures]{}, filtered[4]{}, foreignDelivered = 0;
    awdl_peer::Input::PresenceDiagnostics presenceTerms{}; // Numeric admission evidence.
    uint64_t retainedMifTx = 0, miWaitMs[5]{};
    unsigned familyPeers = 0;
    } tree;
    // Election acquisition, root role and family request tables.
    struct ElectionTables {
    uint64_t acquisition[5]{}, offSlot[2]{}, threshold[3]{}, role[7]{}, roleDurations[5]{};
    uint64_t roleExits[awdl_peer::Input::FamilyRootRole::ExitCauses]{}, roleGuards[4]{}, roleBuildEmpty = 0, roleBesideRecovery = 0;
    uint64_t roleHeldBy[awdl_peer::Input::FamilyRootRole::Signs]{};
    uint64_t roleFrames[awdl_peer::Input::FamilyRootRole::FrameKinds]{};
    uint64_t sets[2*3*4*2]{}, selfMetric[2][6]{}, rootMetric[2][6]{}, afChanges[2]{};
    uint64_t roleGenerationDeferred = 0, roleYields = 0, roleDeadlinesKept = 0, roleYield[5]{}, roleSyncGaps[6]{}, roleMifCounter = 0, roleCounter[3]{}, followerTracks[3]{}, candidateRssi[8]{}, scanLockWithheld = 0, rootReport[12]{};
    uint64_t outputPeak[awdl_peer::Outputs]{}, demandTripPaths[awdl_peer::Outputs]{}, stackCallPeak = 0;
    uint64_t heardPlans[kgp_bz::HeardRows][kgp_bz::HeardWords]{};
    awdl_peer::Input::RequestLedger requestLedger;
    } electionTables;
};

// One publication: the registry dictionary being filled and its heap scratch.
struct ItlIwx::DiagnosticsDictionary {
    OSDictionary *dictionary;
    PublishScratch &scratch;
    // Every write names its target dictionary, the top level or a nested one.
    void number(OSDictionary *target, const char *key, uint64_t value, unsigned bits = 64) {
        auto *n = OSNumber::withNumber(value, bits);
        if (n) { target->setObject(key, n); n->release(); }
    }
    void bins(OSDictionary *target, const char *key, const void *bytes, size_t size) {
        auto *data = OSData::withBytes(bytes, size);
        if (data) { target->setObject(key, data); data->release(); }
    }
};

/* The publishers below write the diagnostics, one group of values each. They are flat
 * lists on purpose: one line per published value, in the order the readers print them.
 * Some are long; splitting them would only scatter a list. To find where a value comes
 * from, search for its key here. */

// The private RX session: stage, phase, gate and grant counters.
__attribute__((noinline)) void ItlIwx::publishSessionState(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    number("C107HealthCode", rxHealthCode()); // The health check now; 0 is healthy.
    number("Epoch", rx.epoch);
    number("Stage", rx.stage);
    number("Phase", rx.phase);
    number("Session", rx.session);
    number("EnableGate", rx.wanted);
    number("SyncSets", rx.syncTrue + rx.syncFalse);
    number("SyncTrue", rx.syncTrue);
    number("SyncFalse", rx.syncFalse);
    number("LastGateChangeNs", rx.lastGateChange);
    number("WindowsRetired", rx.windowsRetired);
    number("LastReason", rx.reason);
    number("LastTransitionNs", rx.transition);
    number("LatchReason", rx.latch);
    number("FirmwareError", rx.status);
    number("SessionStatus", rx.firmwareStatus);
    number("Channel", rx.channel);
    number("Activations", rx.activations);
    number("Abandoned", rx.abandoned);
    // What counts against the opening limit now, and when it is forgotten.
    number("OpeningsInStretch", rxOpenings.openings);
    number("GivenUpInStretch", rxOpenings.givenUp);
    number("OpeningStretchEndsNs", rxOpenings.endsNs());
    number("OpeningLimitReached", rxOpenings.reached);
    number("OpeningLimitHealed", rxOpenings.healed);
    number("Requests", rx.requested);
    number("Accepted", rx.accepted);
    number("Started", rx.started);
    number("Ended", rx.ended);
    number("Failed", rx.failures);
    number("TimedOut", rx.timeouts);
    number("Mismatched", rx.mismatches);
    number("PrivateQueueSubmissions", rx.submissions);
}

// Copy the peer-side evidence under the peer lock. Large series live on the heap.
__attribute__((noinline)) void ItlIwx::snapshotPeerState(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    scratch.miCensus = static_cast<awdl_mif::Census *>(IOMalloc(sizeof(awdl_mif::Census)));
    scratch.census = static_cast<awdl_tx::TemplateCensus *>(IOMalloc(sizeof(awdl_tx::TemplateCensus)));
    scratch.series = static_cast<awdl_prediction::Series *>(IOMalloc(sizeof(awdl_prediction::Series)));
    scratch.shadow = static_cast<awdl_shadow::Series *>(IOMalloc(sizeof(awdl_shadow::Series)));
    scratch.reports = static_cast<awdl_report::Evidence *>(IOMalloc(sizeof(awdl_report::Evidence)));
    withPeer([&](awdl_peer::Input &p) {
        p.prediction.expire(iwx_boot_time_ns());
        p.shadow.check(p.prediction);
        scratch.recovery = p.rearm;
        scratch.redraw = p.redraw;
        scratch.reportGates = p.shadow.reportGates;
        scratch.reportSample = iwx_boot_time_ns();
        // Publish finished opening intervals even on an idle snapshot.
        p.report.finishReplies(scratch.reportSample);
        if (scratch.reports) *scratch.reports = p.report.evidence;
        if (scratch.shadow) memcpy(scratch.shadow, &p.shadow.series, sizeof(*scratch.shadow));
        scratch.shadowLock = p.shadow.lock;
        scratch.shadowPhase = p.shadow.phase;
        if (scratch.shadowLock) scratch.election = awdl_shadow::election(p.prediction.last, p.familyTemplate());
        if (scratch.series) memcpy(scratch.series, &p.prediction.series, sizeof(*scratch.series));
        scratch.profile.capture(awdlChannels, awdlStationPrimary());
        scratch.channelInfo = awdlChannels.last207;
        memcpy(scratch.channelHistory,awdlChannels.history,sizeof(awdlChannels.history));
        scratch.channelHistory[8] = mccEventsHeld; scratch.channelHistory[9] = mccEventsLate;
        scratch.channelHistory[10] = awdlChannels.reminders;
        scratch.country51 = awdlChannels.last51;
        scratch.countrySeen = awdlChannels.seen51;
        scratch.capabilityRequests = p.capabilityRequests;
        scratch.templateDryRun = p.templateDryRun;
        scratch.templateBuild = unsigned(awdl_tx::checkTemplate<true>({p.supplement,p.supplementSize,{}},deviceRxStreams()));
        scratch.sampled = true;
        memcpy(scratch.templates, p.templates.summary, sizeof(scratch.templates));
        scratch.sets = p.sets;
        scratch.preDelivery = p.preDeliverySets;
        scratch.grants = p.shadow.grants;
        if (scratch.miCensus) *scratch.miCensus = p.miCensus;
        if (scratch.census) *scratch.census = p.census;
        scratch.evidence = p.stats;
        scratch.depth = p.depth;
        scratch.breaker = p.reason;
        scratch.scanPause = p.scanPause(iwx_boot_time_ns());
        scratch.started = p.started;
    });
}

// Rearm state, the family manager sample and native delivery counters.
__attribute__((noinline)) void ItlIwx::publishDeliveryEvidence(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    number("PeerPortReady", peerInput && peerLock && peerTimer);
    number("FirstDeliverySeen", scratch.started);
    number("BreakerReason", scratch.breaker);
    number("FamilyTemplateKeptAcrossRearm", scratch.recovery.templatesKept); // Series 34.
    number("RxRearms", scratch.recovery.rx);
    number("ReportRearms", scratch.recovery.reports);
    number("RearmBudgetLeft", scratch.recovery.left(scratch.reportSample)); // 0..6, never negative.
    number("StationStableMs", scratch.recovery.stableMs);
    number("LastRearmReason", scratch.recovery.lastReason);
    number("LastRearmRefusal", uint32_t(scratch.recovery.refused));
    number("LastRearmNs", scratch.recovery.lastNs);
    // Each publication has its own manager sample, including before a station toggle.
    awdl_peer::FamilySnapshot family;
    if (sampleFamily && getMainWorkLoop()->inGate()) family = sampleFamily(getController());
    // Include passive and re-arm wait intervals in the manager-bit census.
    if (family.valid) withPeer([&](auto &p) { p.sampleNativeEnable(family.flags & 2,iwx_boot_time_ns()); });
    number("ManagerSampleValid", family.valid);
    number("ManagerFlags", family.flags);
    number("ManagerSyncState", family.sync);
    number("ManagerSelfMaster", family.selfMaster);
    number("ManagerHops", family.hops);
    number("MetricSampleNs", scratch.redraw.sampleNs);
    number("MetricSampleValid", scratch.redraw.valid);
    number("FirstMetricChangeNs", scratch.recovery.used ? scratch.redraw.firstChangeNs : 0);
    if (scratch.redraw.valid) {
        number("ManagerSelfMetric", scratch.redraw.self);
        number("MetricOverride", scratch.redraw.overrideMetric);
        number("MetricEnabled", scratch.redraw.enabled);
        number("MetricSchedule", scratch.redraw.schedule);
        number("MetricElapsedMs", scratch.redraw.elapsedMs);
        number("MetricThresholdMs", scratch.redraw.thresholdMs);
        number("MetricChanSwitchCapable", scratch.redraw.capable);
    }
    number("ScanPause", scratch.scanPause);
    number("ScanRequests", scratch.evidence.scans);
    number("ScanBursts", scratch.evidence.scanBursts);
    number("Pending", scratch.depth);
    number("HighWater", scratch.evidence.high);
    number("MaxCallNs", scratch.evidence.maxCallNs);
    number("DeliveredMIF", scratch.evidence.mif);
    number("DeliveredPSF", scratch.evidence.psf);
    number("DropQueueFull", scratch.evidence.full);
    number("DropEpochEnd", scratch.evidence.epochEnd);
    // Why a peer's frame was not handed to the family: its channel is not the private
    // link's, the path is otherwise not live, the input is not armed, or it is of an
    // older generation.
    bins("PeerDeliverRefused", scratch.evidence.refused, sizeof(scratch.evidence.refused));
    number("DropNoManager", scratch.evidence.noManager);
    number("DropMetadata", scratch.evidence.metadata);
    number("DropAllocationOrCopy", scratch.evidence.allocation);
    number("DropRadioPolicy", scratch.evidence.steering);
    number("DropUnicast", scratch.evidence.unicast);
    number("DropDisabled", scratch.evidence.disabled);
    // Gate samples and the first observed change since boot.
    const auto &gate = scratch.evidence.gate;
    number("NativeGateOpen", gate.open);
    number("NativeGateClosed", gate.closed);
    number("NativeLastState", gate.last.state);
    number("NativeLastFlags", gate.last.flags);
    number("NativeFirstChangeCall", gate.firstChangeCall);
    number("NativeBeforeState", gate.before.state);
    number("NativeBeforeFlags", gate.before.flags);
    number("NativeAfterState", gate.after.state);
    number("NativeAfterFlags", gate.after.flags);
    number("CalleeTrue", scratch.evidence.yes);
    number("CalleeFalse", scratch.evidence.no);
    dictionary->setObject("CalleeErrorAvailable", kOSBooleanFalse);
}

// Grant evidence and the layout census of the family templates.
__attribute__((noinline)) void ItlIwx::publishTemplateCensus(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    const auto &gate = scratch.evidence.gate;
    // The main gate owns worker counters and pending flags.
    if (scratch.sampled) {
        number("T2aSessionStart",scratch.grants.lastStart);
        number("T2aSessionStatus",scratch.grants.lastStatus);
        bins("T2aGrantFailures",scratch.grants.failures,sizeof(scratch.grants.failures));
        bins("T2aGrantWithdrawals",scratch.grants.withdrawals,sizeof(scratch.grants.withdrawals));
        bins("T2aLastFailedGrant",&scratch.grants.failed,sizeof(scratch.grants.failed));
        bins("T2aWithdrawnGrant",&scratch.grants.withdrawal,sizeof(scratch.grants.withdrawal));
    }
    if (scratch.miCensus) {
        if (scratch.sampled) {
            const auto &c = *scratch.miCensus;
            const auto &layouts = c.layouts;
            bins("T2b225Layouts",layouts.rows,layouts.used*sizeof(layouts.rows[0]));
            bins("T2b225Ht",layouts.ht,layouts.htUsed*sizeof(layouts.ht[0]));
            bins("T2b225Vht",layouts.vht,layouts.vhtUsed*sizeof(layouts.vht[0]));
            number("T2b225VhtOverflow",layouts.vhtOverflow);
            bins("T2b225HtValues",layouts.htValues,layouts.htValuesUsed*sizeof(layouts.htValues[0]));
            number("T2b225HtValuesOverflow",layouts.htValuesOverflow);
            number("T2b225HtOtherLength",layouts.htOtherLength);
            number("T2b225HtRefused",layouts.htRefused);
            bins("T2b225Tree",layouts.tree,layouts.treeUsed*sizeof(layouts.tree[0]));
            bins("T2b225Offset",c.offsets,c.offsetBins*sizeof(c.offsets[0]));
            number("T2b225Bitmap",c.lastBitmap);
            number("T2b225Length",c.lastLength);
            number("T2b225Malformed",layouts.malformed);
            number("T2b225Overflow",layouts.overflow);
            // Fields with a tag the driver leaves out, and the last such tag.
            number("T2b225UnknownFields",c.unknownFields);
            number("T2b225LastUnknownTag",c.lastUnknownTag);
            number("T2b225HtOverflow",layouts.htOverflow);
            number("T2b225OffsetOverflow",c.offsetOverflow);
            number("T2b229Calls",c.calls229);
            number("T2b229Length",c.length229);
            number("T2bAccepted225",c.accepted);
            number("T2bRootChanges",c.rootChanges);
            number("T2bLockLostToRearmUs",c.rearmUs);
            bins("T2bRearmGates",c.rearmGates,sizeof(c.rearmGates));
            bins("T2bRearmRefusals",c.recovery,sizeof(c.recovery));
            bins("T2bRearmPolicy",c.rearmPolicy,sizeof(c.rearmPolicy));
            bins("T2bElectionOrder",c.electionOrder,sizeof(c.electionOrder));
            bins("T2bLayoutDryRun",c.layoutDryRun,sizeof(c.layoutDryRun));
            const char *const names[] = {"T2bAcceptDisarmed","T2bAcceptPaused","T2bAcceptStale151",
                "T2bAcceptDestination","T2bAcceptLayout","T2bAcceptPrefix","T2bAcceptUnknown",
                "T2bAcceptDuplicate","T2bAcceptLength","T2bAcceptMissing24","T2bAcceptElection"};
            static_assert(nitems(names) == unsigned(awdl_mif::Accept::Count),"accept bins");
            for (unsigned i=0; i<nitems(names); ++i) number(names[i],c.refusals[i]);
        }
        IOFree(scratch.miCensus,sizeof(*scratch.miCensus));
        scratch.miCensus = nullptr;
    }
    if (scratch.census) {
        if (scratch.sampled) {
            bins("T2a151Layouts", scratch.census->rows, scratch.census->used * sizeof(scratch.census->rows[0]));
            bins("T2a151Ht",scratch.census->ht,scratch.census->htUsed*sizeof(scratch.census->ht[0]));
            number("T2a151HtOverflow",scratch.census->htOverflow);
            bins("T2a151Vht",scratch.census->vht,scratch.census->vhtUsed*sizeof(scratch.census->vht[0]));
            number("T2a151VhtOverflow",scratch.census->vhtOverflow);
            bins("T2a151HtValues",scratch.census->htValues,
                 scratch.census->htValuesUsed*sizeof(scratch.census->htValues[0]));
            number("T2a151HtValuesOverflow",scratch.census->htValuesOverflow);
            number("T2a151HtOtherLength",scratch.census->htOtherLength);
            number("T2a151HtRefused",scratch.census->htRefused);
            bins("T2a151Tree",scratch.census->tree,scratch.census->treeUsed*sizeof(scratch.census->tree[0]));
            number("T2a151Malformed", scratch.census->malformed);
            number("T2a151LayoutOverflow", scratch.census->overflow);
        }
        IOFree(scratch.census, sizeof(*scratch.census));
        scratch.census = nullptr;
    }
}

// The arm: ticket, session, pauses, trip and the master-indication ledger.
__attribute__((noinline)) void ItlIwx::publishArmState(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
    const auto &gate = scratch.evidence.gate;
    // Only numeric transaction evidence leaves the gate.
    if (!txSession.challenge
        && !txSession.restart
    ) {
        uint64_t random;
        do { read_random(&random,sizeof(random)); }
        while (!txSession.issue(random & INT64_MAX));
    }
    awdl_report::State::SwitchStats switches{};
    withPeer([&](auto &p) { switches = p.report.switches; });
    bins("T2aHandovers",&switches,sizeof(switches));
    number("T2aBootNonce",txSession.challenge);
    number("T2aArmSequence",txSession.arms);
    {   // How many arms the last ten minutes saw and when the next is taken (ArmWindow.hpp).
        uint64_t window[arm_window::Window::Words];
        txSession.armWindow.record(iwx_boot_time_ns()/1000,window);
        bins("T2aArmWindow",window,sizeof(window));
        // The same for the multicast filter of the NAN MAC, and lifts of the receive
        // path's latch that waited for the path to come to rest.
        uint64_t filter[decltype(nanMcastWindow)::Words];
        nanMcastWindow.record(iwx_boot_time_ns()/1000,filter);
        bins("NanMcastWindow",filter,sizeof(filter));
        number("ReceiveLatchWaits",receiveLatchWaits);
    }
    number("T2aAutoRearms",txSession.autoRearms);
    number("T2aAutoRearmLastMs",txSession.lastAutoMs);
    bins("T2aAutoRearmRefused",txSession.refused,sizeof(txSession.refused));
    // Arms the driver started itself, its refused tries, the
    // refusals in a row now and the last reason (a ArmNotReady, or 31 for none named).
    number("T2aSelfArms",selfArms);
    number("T2aSelfArmRefused",selfArmRefused);
    number("T2aSelfArmRow",selfArmTries);
    number("T2aSelfArmLast",selfArmLast);
    // All three fields describe the same last refusal, across re-arms.
    const auto refusals = setterDiagnostics ? setterDiagnostics->snapshot() : 0;
    number("T2aSetterRefusal", uint8_t(refusals));
    number("T2aArmNotReady", uint8_t(refusals >> 8));
    // The station's condition at the last arm refused for it
    // (awdl_peer::RearmRefusal), what held its scan state then, and the profile asked for.
    number("T2aArmStation", nanArmStation);
    number("T2aArmStationScan", nanArmScan);
    number("ChannelProfileAsked", nanProfileAsked);
    number("ChannelProfileAskTaken", nanProfileTaken);
    number("ChannelProfileAskStatus", nanProfileStatus);
    number("ChannelProfileAskError", nanProfileError);
    number("NanPeerDirect", nanPeerDirect);
    {   /* The route's ladder. Position, positions allowed (bits), ends in the window,
         * failed in it, failed in a row, Unknown in a row with the radio hearing, ends since the position was
         * taken, the position a frame is due to be tried at (7 none), the peer announces VHT, its map, our
         * antennas, MIMO allowed, frames given at the rung or above, acknowledged at another rate, the times
         * stepped down from each position (a byte each), the moves (stay, up, down, to the robust position), the
         * chains heard at an unacknowledged frame with two streams (both, only A, only B, none), frames tried at
         * the robust position (given, acknowledged, ended otherwise), frames sent again by outcome, Unknown ends
         * with the radio silent by absence (none, window, beacon, both) and the same with the radio hearing, the
         * sizes (largest class open, times closed, opened again, acknowledged since, the times each class was
         * closed a byte each), us since the last end of a discovery window and since the last beacon of the
         * station (0 none), the beacon's interval in us, beacons seen. All counts are of the boot, over every
         * queue of the route; the ladder itself begins anew with a queue. Then the ends by position and outcome,
         * the record of ends not acknowledged, and the frame at the device. */
        const uint64_t nowUs = iwx_boot_time_ns()/1000;
        uint64_t downs = 0, closed = 0;
        for (unsigned i = 0; i < kgp_bz::NanRoutePositions; ++i) downs |= uint64_t(nanLadder.downs[i]) << 8*i;
        for (unsigned i = 0; i < kgp_bz::NanSizeClasses; ++i) closed |= uint64_t(nanRouteSize.closed[i]) << 8*i;
        const uint64_t ladder[]{nanLadder.pos,nanRouteAllowedNow(),nanLadder.n,nanLadder.failed(),nanLadder.failRun,nanLadder.unknownRun,
            nanLadder.held,nanLadder.probe,nanRoutePeerVht,nanRoutePeerMap,
            nanRouteAllAntennas,uint64_t(iwx_mimo_enabled(&com) != 0),nanRouteVhtSent,nanRouteOtherRate,downs,
            nanRouteMoves[0],nanRouteMoves[1],nanRouteMoves[2],nanRouteMoves[3],
            nanRouteChains[0],nanRouteChains[1],nanRouteChains[2],nanRouteChains[3],
            nanRouteProbes[0],nanRouteProbes[1],nanRouteProbes[2],
            nanRouteAgain[0],nanRouteAgain[1],nanRouteAgain[2],nanRouteAgain[3],
            nanRouteNoReportBy[0][0],nanRouteNoReportBy[0][1],nanRouteNoReportBy[0][2],nanRouteNoReportBy[0][3],
            nanRouteNoReportBy[1][0],nanRouteNoReportBy[1][1],nanRouteNoReportBy[1][2],nanRouteNoReportBy[1][3],
            nanRouteSize.cap,nanRouteSize.closes,nanRouteSize.opens,nanRouteSize.ackedSince,closed,
            nanWindowUs && nowUs > nanWindowUs ? nowUs-nanWindowUs : 0,nanBeaconUs && nowUs > nanBeaconUs ? nowUs-nanBeaconUs : 0,
            nanBeaconPeriodUs,nanBeacons};
        bins("NanRouteLadderB",ladder,sizeof(ladder));
        bins("NanRouteEndsB",nanRouteEndsBy,sizeof(nanRouteEndsBy));
        {   // The times of the route, in the bins of kgp_bz::nanTimeBin.
            const auto &t = nanTimes;
            uint64_t times[7+3*kgp_bz::NanTimeBins]{t.ackedCount,t.ackedUs,t.ackedAirUs,t.waitingCount,t.waitingUs,t.emptyCount,t.emptyUs};
            for (unsigned i = 0; i < kgp_bz::NanTimeBins; ++i) {
                times[7+i] = t.acked[i]; times[7+kgp_bz::NanTimeBins+i] = t.idleWaiting[i]; times[7+2*kgp_bz::NanTimeBins+i] = t.idleEmpty[i];
            }
            bins("NanRouteTimes",times,sizeof(times));
        }
        // The records by time: the entries, then the count of all entries made; and the ms
        // since boot now.
        bins("NanRoleLog",nanRoleLog.w,sizeof(nanRoleLog.w)+sizeof(nanRoleLog.count));
        bins("NanFlowLog",nanFlowLog.w,sizeof(nanFlowLog.w)+sizeof(nanFlowLog.count));
        { const uint64_t nowMs = nowUs/1000; bins("NanLogNowMs",&nowMs,sizeof(nowMs)); }
        bins("NanRouteBadB",nanBad,sizeof(nanBad));
        bins("NanRouteAtB",nanBadAt,sizeof(nanBadAt));
        number("NanRouteBadCount", nanBadCount);
    }
    number("T2cAmsduEnveloped", dataInput.subEnveloped);
    // Answers of ours that stated A-MSDU, and frames of three or four short packets.
    number("NanRxBaAmsduPart", KGP_BE200_NAN_RXBA_AMSDU);
    number("NanRxBaAmsduAnswers", baStats.amsduAnswers);
    number("NanReplyFourPart", KGP_BE200_NAN_REPLY_FOUR);
    number("NanReplyMany", peerQueue.longMany);
    number("NanReplyEightPart", KGP_BE200_NAN_REPLY_EIGHT);
    number("NanReplyEight", peerQueue.longEight);
    // New choices of the peer in use now, and those that came back.
    number("NanRechoiceUsed", nanRechoicesMade);
    number("NanRechoiceBack", nanRechoicesBack);
    number("NanRechoiceQuiet", nanRechoiceQuiets);
    number("NanRouteVhtHold", 1);
    {   // The levels above the rung, and the pauses between frames of the route.
        bins("NanTxIdle",txIdle,sizeof(txIdle));
    }
    bins("NanTxIdleWhy",txIdleBy,sizeof(txIdleBy));
    number("NanTxIdleDropped", txIdleDropped); // Causes of waits no frame of the route ended.
    bins("NanLeaseSteps",leaseBy,sizeof(leaseBy));
    bins("NanNamedGuard",namedGuardBy,sizeof(namedGuardBy));
    bins("NanRouteCost",nanRouteCost,sizeof(nanRouteCost));
    {   // The parts of the hand-over of a data frame, in ns, and the kind of the body's memory.
        const uint64_t times[]{KGP_BE200_TX_BODY_CACHED,txTimesCount,txTimesBytes,txTimes[0],txTimes[1],txTimes[2],txTimes[3]};
        bins("NanTxTimes",times,sizeof(times));
    }
    {   // The three parts for speed: whether each is in the build, and what each did.
        const uint64_t speed[]{KGP_BE200_NAN_ROUTE_VHT_START,nanRouteVhtStarts,KGP_BE200_NAN_RECHOICE_TARGET,nanRechoiceTargets,
                               KGP_BE200_NAN_ROUTE_TALL,peerQueue.tallSent,peerQueue.tallAcked,peerQueue.tallBad,peerQueue.sizeCap < 3,
                               peerQueue.tallLargestAcked,peerQueue.wideAcked};
        bins("NanSpeed",speed,sizeof(speed));
    }
    // The NAN link's width, and why 80 MHz was given up.
    number("NanLinkWidth", nanLinkState == kgp_bz::NanLinkUp ? (nanLinkWide ? 80 : 20) : 0);
    number("NanWideOff", nanWideHold.cause);
    number("NanWideHoldLeftMs", nanWideHold.leftNs(iwx_boot_time_ns())/1000000);
    number("NanWideHoldLevel", nanWideHold.level);
    number("NanWideHoldsBegun", nanWideHold.begun);
    number("NanWideHoldsRanOut", nanWideHold.ranOut);
    number("NanWideLeavesForgiven", nanWideHold.forgiven);
    number("NanWideEarlyLeave", nanWideHold.earlyLeave);
    number("NanWideChannelRefused", nanWideHold.channelRefused);
    number("NanWideSet", nanWideSet);
    number("NanWideNarrow", nanWideNarrow);
    number("NanWideError", nanWideError);
    // The wide A-MSDUs of the route.
    number("NanRouteWideGiven", nanWide[0]);
    number("NanRouteWideAcked", nanWide[1]);
    number("NanRouteWideBad", nanWide[2]);
    number("NanRouteWideOff", nanWide[3]);
    number("NanRouteWideLargest", nanWide[4]);
    number("T2aSetterRefusals", refusals >> 16);
    number("T2aTerminal",txSession.terminal);
    number("T2aClean",
           !baCurrent &&
           txSession.clean(arm.reason) && !txSession.terminal && !txSession.needsEnd &&
           !arm.identity && arm.qid < 0 && !arm.owner.fence.pending && !arm.owner.dmaOutstanding() &&
           !rx.windowsRetired && !rx.latch && arm.removalUs);
    number("T2aBootAttempts",pastAttempts+arm.totalAttempts());
    number("T2aBootUsedUs",pastUsedUs+arm.usedUs);
    number("T2aConsumed",arm.retired);
    number("T2aActive",arm.live);
    // Per-arm transitions and durations, including a pause still in progress.
    number("T2aPaused",unsigned(arm.pause.cause));
    number("T2aPausedNow",arm.pause.active());
    number("T2aResumes",arm.pause.resumes);
    number("T2aRootAf",arm.rootPrefix.lastAf);
    bins("T2aRootAfRefused",arm.rootPrefix.afRefused,arm.rootPrefix.afBins*sizeof(arm.rootPrefix.afRefused[0]));
    number("T2aPauseLongestUs",arm.pause.durationUs(iwx_boot_time_ns()));
    bins("T2aPauses",arm.pause.causes,sizeof(arm.pause.causes));
    bins("T2aPauseEscalations",arm.pause.escalations,sizeof(arm.pause.escalations));
    number("T2aIdentity",arm.identity);
    number("T2aTripReason",unsigned(arm.reason));
    number("T2aTripGP2",arm.tripGP2);
    number("T2aRemoveGP2",arm.removeGP2);
    number("T2aRemovalUs",arm.removalUs);
    const char *const skipNames[] = {"T2bMiSkipWindow","T2bMiSkipGrant","T2bMiSkipBudget",
        "T2bMiSkipSpacing","T2bMiSkipPsfConflict","T2bMiSkipStaleTemplate"};
    const char *const buildNames[] = {"T2bBuildPrefix","T2bBuildHt","T2bBuildTree","T2bBuildSize"};
    static_assert(nitems(skipNames) == unsigned(awdl_mif::Skip::Count),"skip bins");
    static_assert(nitems(buildNames) == unsigned(awdl_mif::BuildMi::Ok),"build bins");
    for (unsigned i=0; i<nitems(skipNames); ++i) number(skipNames[i],arm.mi.skips[i]);
    for (unsigned i=0; i<nitems(buildNames); ++i) number(buildNames[i],arm.mi.builds[i]);
    number("T2bMiAttempts",arm.mi.attempts);
    number("T2bMiCompletions",arm.mi.completions);
    number("T2bMiAirtimeUs",arm.mi.airtime);
    number("T2bPsfAirtimeUs",arm.usedUs-arm.mi.airtime);
    bins("T2bMiOffsetError",arm.mi.errors,sizeof(arm.mi.errors));
    bins("T2bMiFrameBytes",arm.miBytes,arm.attempts*sizeof(arm.miBytes[0]));
    scratch.snapshotNs = iwx_boot_time_ns();
    number("T2bGrantRequestsPerSecond",arm.mi.requests.count(scratch.snapshotNs));
    number("T2bGrantsPerSecond",arm.mi.grants.count(scratch.snapshotNs));
    number("T2bMiOpportunitiesPerSecond",arm.mi.opportunities.count(scratch.snapshotNs));
    bins("T2bUnicastRx",arm.unicast,sizeof(arm.unicast));
    const uint8_t zeroVif[6]{};
    const bool vifKnown = rx.epoch && memcmp(rx.vif,zeroVif,6);
    number("T2bStationOwnsVif",vifKnown && awdlStationPrimary() && !memcmp(com.sc_ic.ic_myaddr,rx.vif,6));
    number("T2bPrivateOwnsVif",vifKnown && rx.stage >= 1 && rxLifetime() && !memcmp(rx.address,rx.vif,6));
    number("T2bPrivateAckEligible",vifKnown && rx.stage == 6 && rxLifetime() && !rx.closing &&
        !rx.latch && rx.session == 2 && !memcmp(rx.address,rx.vif,6));
    unsigned recentBytes = 0;
    for (const auto &sample : arm.recentMi)
        if (scratch.snapshotNs-sample.ns < 1000000000ULL) recentBytes += sample.bytes;
    number("T2bMiBytesPerSecond",recentBytes);
}

// Firmware command timing and the private data receive counters.
__attribute__((noinline)) void ItlIwx::publishCommandsAndDataInput(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
        auto &trial = arm.coverageTrial;
        const auto &timing = trial.timing;
        auto sample = [&](const char *key, const awdl_session::CommandSample &s) {
            uint64_t row[] = {s.step,s.step == awdl_session::Flush ? unsigned(IWX_LONG_GROUP) :
                (s.id>>8)&255,s.id&255,s.error,s.us};
            bins(key,row,sizeof(row));
        };
        sample("T2cCommandLast",timing.last);
        sample("T2cArmFailure",timing.armFailure);
        bins("T2cCommandSeconds",timing.seconds,sizeof(timing.seconds));
        sample("T2cCommandFailure",timing.failure);
        sample("T2cCloseFailure",timing.closeFailure);
        bins("T2cCommandCounts",timing.counts,sizeof(timing.counts));
        const auto second = scratch.snapshotNs/1000000000;
        number("T2cCommandMaxUs",timing.bucket == second ? timing.longest : 0);
        number("T2cCommandPreviousMaxUs",timing.bucket == second ? timing.previous :
            timing.bucket+1 == second ? timing.longest : 0);
        number("T2cCommandInFlight",timing.step);
        number("T2cBusyStep",timing.busyStep);
        number("T2cBusyUs",timing.busyStep ? (scratch.snapshotNs-timing.busyStart)/1000 : timing.busyUs);
        const auto hold = timing.busyStep ? (scratch.snapshotNs-timing.busyStart)/1000 : 0;
        number("T2cBusyMaxUs",MAX(hold,timing.busyMax));
        number("T2cBusyMaxStep",hold > timing.busyMax ? timing.busyStep : timing.busyMaxStep);
        number("T2cBusySkips",timing.busySkips);
        number("T2cCommandSkips",timing.commandSkips);
        number("T2cDataDelivered",dataInput.delivered);
        number("T2cDataDeliveredBytes",dataInput.bytes);
        number("T2cDataDuplicates",dataInput.duplicate);
        number("T2cDataSeqRestarts",dataInput.seqRestarts);
        number("T2cDataSeqExpired",dataInput.seqExpired);
        number("T2cDataUnknownPeers",dataInput.unknown);
        number("T2cDataOutsideSession",dataInput.outside);
        {   // Sample the open interval without adding it twice.
            const uint64_t us = iwx_boot_time_ns()/1000;
            nanRestPublishedUs = us;
            auto record = nanRest.log;
            if (record.resting) record.restingUs += us-record.lastStopUs;
            const uint64_t station[]{nanRest.off ? us-record.lastOffUs : 0,
                nanRestBeacons.total(us), nan_rest::Beacons::expected(nanBeaconPeriodUs)};
            bins("T2cLinkRest",&record,sizeof(record));
            bins("T2cLinkRestStation",station,sizeof(station));
            stationLink.snapshot(iwx_boot_time_ns());
            bins("T2cStationLink",&stationLink.log,sizeof(stationLink.log));
            bins("T2cLeaveRestart",&leaveAfterNan.log,sizeof(leaveAfterNan.log));
            bins("T2cPeerSwapRetry",&nanPeerSwapRetry.log,sizeof(nanPeerSwapRetry.log));
            bins("T2cUnhandledNotes",&unhandledNotes,sizeof(unhandledNotes));
            // Scalar counters only.
            nanPlan.snapshot(us,nanBeaconPeriodUs);
            bins("T2cPlan",&nanPlan.log,sizeof(nanPlan.log));
            // A record of its own; the plan's layout stays.
            bins("T2cDemand",&nanPlan.demand.log,sizeof(nanPlan.demand.log));
            // Its own record; the plan's layout stays.
            bins("T2cPlanFollow",&nanPlan.follow,sizeof(nanPlan.follow));
            // Its own record; the plan's layout stays.
            nanPlan.publish.aged=nanPlanAged;
            bins("T2cPlanPublish",&nanPlan.publish,sizeof(nanPlan.publish));
            // The plan's check that every advertised slot is held.
            bins("T2cPlanSelfCheck",&nanPlan.advertisedHeld,sizeof(nanPlan.advertisedHeld));
            {   // Where our sync frames stop, in any plan shape, and whether
                // the plan worker still steps. X as the plan counts it, and its map command.
                const nan_silence::PlanView view{nanX.open,nanX.running(),bool(nanX.pending),
                                                 nanPlan.sending,nanPlan.requestedAt};
                nan_silence::publish(nanSilence,view,iwx_boot_time_ns(),nanSilenceWords);
                bins("T2cSyncSilence",nanSilenceWords,sizeof(nanSilenceWords));
            }
            bins("T2cMasterAlive",nanMasterAlive,sizeof(nanMasterAlive));
            bins("T2cQuestionWide",nanQuestionWide,sizeof(nanQuestionWide));
            bins("T2cOpenWide",nanOpenWide,sizeof(nanOpenWide));
            // The channel-6 entry and the frames by channel and slot.
            nanSix.snapshot(us);
            bins("T2cSix",&nanSix.log,sizeof(nanSix.log));
            // Separate records, so that no other record's layout changes.
            bins("T2cWaiting",&nanPlan.waitingTx.log,sizeof(nanPlan.waitingTx.log));
            bins("T2cXStation",&nanX.checks.log,sizeof(nanX.checks.log));
            bins("T2cTxAmpdu",&nanAmpdu.log,sizeof(nanAmpdu.log));
            bins("T2cAmpduRefresh",&nanAmpdu.refresh,sizeof(nanAmpdu.refresh));
            bins("T2cGaps",&nanPlan.gaps.log,sizeof(nanPlan.gaps.log));
            // Counts only, without frame or peer identifiers.
            nanPlan.downlink.snapshot(us);
            bins("T2cDownlink",&nanPlan.downlink.log,sizeof(nanPlan.downlink.log));
            nanPlan.offers.log.ended=nanPlan.offers.log.run && !returns.active(us) &&
                !nan_plan::Demand::recent(us,nanBulk.log.last);
            bins("T2cOffers",&nanPlan.offers.log,sizeof(nanPlan.offers.log));
            // Publish only scalar ownership counters.
            bins("T2cFill",&nanPlan.nanFill.log,sizeof(nanPlan.nanFill.log));
        }
        number("T2cDataLinkTaken",dataInput.linkTaken);
        number("T2cDataLinkHanded",dataInput.linkHanded);
        number("T2cDataAnswersHandedAsGroup",dataInput.answersHandedAsGroup);
        number("T2cDataHandoffForeign",dataInput.handoffForeign);
        {   // Group-addressed data of peers, and our packets to the multicast DNS group.
            const auto &groupRx = dataInput.groupRx;
            const uint64_t group[]{groupRx.taken,groupRx.handed,groupRx.repeats,groupRx.unknownSender,groupRx.capped,groupRx.refused,groupRx.outside,groupRx.full,groupRx.memory,
                                   groupRx.kinds[1],groupRx.kinds[2],groupRx.kinds[3],
                                   // The way of a frame, and the MAC's flag.
                                   groupRx.atDevice,groupRx.on44,groupRx.entered,groupRx.awdl,uint64_t(KGP_BE200_NAN_MAC_GROUP),nanMacGroupSent,nanMacGroupRefused,
                                   groupRx.onStation,groupRx.onNone,groupRx.awdlAtDevice,uint64_t(KGP_BE200_AWDL_TX_GROUP_MAP),groupRx.txMapped,
                                   uint64_t(KGP_BE200_AWDL_TX_GROUP_ENCAP),groupRx.txEncapsulated,groupRx.txNumbered,
                                   uint64_t(KGP_BE200_NAN_MCAST_PASS),nanMcastSent,nanMcastRefused,
                                   groupRx.dataOnLink,groupRx.toOther,groupRx.groupOther,groupRx.awdlEnded};
            bins("T2cDataGroup",group,sizeof(group));
            // All fields numeric, no packet bytes.
            const uint64_t port[]{kgp_bz::NanMac,kgp_bz::NanMcastPort,groupRx.descriptors,groupRx.lastGp2,groupRx.lastSeq,groupRx.deliveries};
            // Publish only aggregate counts and numeric RX metadata.
            bins("T2cA3",&nanA3.snapshot(nanA3Session()),sizeof(nan_a3::Report));
            bins("T2cGroupPort",port,sizeof(port));
            // A record of its own; the port and delivery records keep their formats.
            const uint64_t list[]{groupRx.listSentUs,groupRx.listError,groupRx.handedMdns,groupRx.handed01,groupRx.handedOther};
            bins("T2cGroupList",list,sizeof(list));
            bins("T2cGroupTypes",groupRx.handedType,sizeof(groupRx.handedType));
            bins("T2cGroupTx",&groupRx.output,sizeof(groupRx.output));
            bins("T2cResolve",&nanResolve.log,sizeof(nanResolve.log));
            bins("T2cGroupDelivery",groupRx.delivered,sizeof(groupRx.delivered));
            bins("T2cGroupSlots",&groupRx.slots.log,sizeof(groupRx.slots.log));
            // Fixed numeric evidence. Never publish MIF labels or TXT data.
            bins("T2cStream",&groupRx.stream.log,sizeof(groupRx.stream.log));
        }
        {   // The body areas and the records of the frames with the device. The counts are
            // of the boot; what is with the device is of now.
            const auto &bodies = activeTx.bodies;
            using F = FlightBoot;
            uint64_t flight[16+awdl_flight::AreasMost]{uint64_t(KGP_BE200_TX_FLIGHT_AREAS),bodies.areas,bodies.tallAreas,bodies.out(),bodies.busy(),flightTotal(F::Taken),
                flightTotal(F::Gave),flightTotal(F::Unsent),flightTotal(F::Released),flightTotal(F::StopReleased),flightTotal(F::NoArea),
                flightTotal(F::WrongRelease),flightTotal(F::WrongGive),flightBoot.arms,
                flightTotal(F::Missing) | flightTotal(F::Differs) << 32,bodiesHeldAtEnd};
            for (unsigned i = 0; i < awdl_flight::AreasMost; ++i) flight[16+i] = flightBoot.pastUsedBy[i]+bodies.usedBy[i];
            bins("T2aFlight",flight,sizeof(flight));
        }
        {   // The trains of the route, the order of their ends, and the watch of the depth, of the boot.
            const auto &flight = flightBoot;
            uint64_t train[16+2*(awdl_flight::AreasMost+1)+5+14]{uint64_t(KGP_BE200_TX_FLIGHT_DEPTH),flight.depth.now,flight.depth.most,flight.depth.fault,
                flight.depth.ups,flight.depth.downs,flight.depth.faults,flight.watch.good,flight.watch.harmed,flight.watch.thin,flight.heldBack,flight.inOrder,
                flight.outOfOrder,flight.notOurs+flight.stale,flight.gapCount,flight.gapSumUs};
            unsigned at = 16;
            for (unsigned i = 0; i <= awdl_flight::AreasMost; ++i) train[at++] = flight.sizes[i];
            for (unsigned i = 0; i <= awdl_flight::AreasMost; ++i) train[at++] = flight.planned[i];
            for (unsigned i = 0; i < 5; ++i) train[at++] = flight.stops[i];
            for (unsigned i = 0; i < 14; ++i) train[at++] = flight.gapUs[i];
            bins("T2aTrain",train,sizeof(train));
        }
        {   // Boot counters and the latest depth changes.
            const auto &flight = flightBoot;
            const auto &w = flight.depth;
            uint64_t depth[5+awdl_flight::Depth::Events]{w.changes,w.restores,w.clean,w.resume,awdl_flight::Depth::CleanUnits};
            for (unsigned i=0; i<awdl_flight::Depth::Events; ++i) depth[5+i] = w.events[i];
            bins("T2aDepth",depth,sizeof(depth));
            using L = awdl_flight::LinkProof;
            const uint64_t ledger[]{flight.checked,flight.unreadable,flight.wrongHeader,flight.wrongBundle,flight.refusedSecond};
            bins("T2aWire",ledger,sizeof(ledger));
            {   // The second's limits of the airtime budget, in microseconds.
                const uint64_t limits[]{awdl_data::DataBudget::secondLimitUs,KGP_BE200_ROUTE_SECOND_MS*1000u};
                bins("T2fDataSecondLimits",limits,sizeof(limits));
            }
            for (unsigned i=0; i<2; ++i) {
                uint64_t link[L::Fields+1]{flight.links[i].cooldown};
                for (unsigned j=0; j<L::Fields; ++j) link[j+1] = flight.links[i].n[j];
                bins(i ? "T2aPipeX" : "T2aPipe44",link,sizeof(link));
                const auto &g = flight.gapsByUnit[i];
                uint64_t gaps[12]{g.invalid,g.overlap};
                for (unsigned j=0; j<5; ++j) { gaps[2+j] = g.counts[j]; gaps[7+j] = g.sums[j]; }
                bins(i ? "T2aGapPair" : "T2aGapNext",gaps,sizeof(gaps));
            }
        }
        {   // Answers to a held flush that released nothing while frames were queued; releases refused.
            const auto &flight = flightBoot;
            uint64_t note[1+FlightBoot::NoteWords+5]{flight.answersKept};
            for (unsigned i = 0; i < FlightBoot::NoteWords; ++i) note[1+i] = flight.answerNote[i];
            for (unsigned i = 0; i < 5; ++i) note[1+FlightBoot::NoteWords+i] = flight.releaseRefused[i];
            bins("T2aFlushNote",note,sizeof(note));
        }
        {   // The reports against the frames given, the frames left open, and the speed.
            const auto &flight = flightBoot;
            uint64_t rep[4+FlightBoot::RepKinds+FlightBoot::OpenWords+FlightBoot::OneKinds+4]{flight.framesGiven,flight.lastSsn,flight.lastEndedSeq,flight.lastEndedPos};
            unsigned at = 4;
            for (unsigned i = 0; i < FlightBoot::RepKinds; ++i) rep[at++] = flight.rep[i];
            for (unsigned i = 0; i < FlightBoot::OpenWords; ++i) rep[at++] = flight.open[i];
            for (unsigned i = 0; i < FlightBoot::OneKinds; ++i) rep[at++] = flight.one[i];
            rep[at++] = flight.ackedBytes; rep[at++] = flight.ackedFrames; rep[at++] = flight.unitOutUs; rep[at++] = flight.unitsTimed;
            bins("T2aReports",rep,sizeof(rep));
        }
        {   // The host's waits of 10 to 40 ms by cause, and the ramp; late sync frames by window,
            // the longest time between two sync frames, the ladder's folded ends.
            const auto &flight = flightBoot;
            const auto &syncGap = flight.syncGap;
            uint64_t gap[2*FlightBoot::GapKinds+2+4+awdl_flight::LateWindows::Bins+11+awdl_flight::SyncGap::Exits]{};
            unsigned at = 0;
            for (unsigned i = 0; i < FlightBoot::GapKinds; ++i) { gap[at++] = flight.gaps[i]; gap[at++] = flight.gapNs[i]/1000; }
            gap[at++] = flight.depth.first; gap[at++] = flight.depth.need;
            gap[at++] = flight.late.windows; gap[at++] = flight.late.total; gap[at++] = flight.late.most;
            gap[at++] = activeTx.planner.late+activeTx.owner.lateSubmissions+activeTx.finalLate;
            for (unsigned i = 0; i < awdl_flight::LateWindows::Bins; ++i) gap[at++] = flight.late.bins[i];
            gap[at++] = syncGap.sent; gap[at++] = syncGap.longestAnyNs/1000; gap[at++] = syncGap.longest.ns/1000; gap[at++] = syncGap.longest.units;
            gap[at++] = syncGap.longest.passes; gap[at++] = syncGap.longest.held; gap[at++] = syncGap.longest.fence; gap[at++] = syncGap.longest.notLive;
            gap[at++] = syncGap.longest.trip; gap[at++] = flight.ladderFolded; gap[at++] = flight.watch.sync;
            for (unsigned i = 0; i < awdl_flight::SyncGap::Exits; ++i) gap[at++] = syncGap.longest.exits[i];
            bins("T2aGaps",gap,sizeof(gap));
        }
        {   // Arms that ended for a flush, and where a kept status of the close came from.
            uint64_t ends[FlushEndKinds+1];
            for (unsigned i = 0; i < FlushEndKinds; ++i) ends[i] = flushEnds[i];
            ends[FlushEndKinds] = closeStatusFrom;
            bins("T2aFlushEnds",ends,sizeof(ends));
        }
        {   // Our multicast DNS questions and the answers by unicast.
            const auto &q = dataInput.mdns;
            uint64_t mdns[5+unsigned(awdl_mdns::Qu::Count)]{uint64_t(KGP_BE200_AWDL_MDNS_QU),q.seen,q.answers,q.withTxt,q.withSrv};
            for (unsigned i = 0; i < unsigned(awdl_mdns::Qu::Count); ++i) mdns[5+i] = q.by[i];
            bins("T2cMdns",mdns,sizeof(mdns));
            // Multicast DNS traffic by direction; and the peer sending without a session.
            const auto &mdnsTraffic = dataInput.mdnsTraffic;
            const uint64_t traffic[8]{mdnsTraffic.ours[0][0],mdnsTraffic.ours[0][1],mdnsTraffic.ours[1][0],mdnsTraffic.ours[1][1],mdnsTraffic.peers[0][0],mdnsTraffic.peers[0][1],mdnsTraffic.peers[1][0],mdnsTraffic.peers[1][1]};
            bins("T2cMdnsTraffic",traffic,sizeof(traffic));
            const auto &o = nanRxBaOrphan;
            const uint64_t orphan[6]{o.byRequest,o.byAggregate,o.byRepeats,o.sent,o.notSent,o.gaveUp};
            bins("NanRxBaOrphan",orphan,sizeof(orphan));
            uint64_t switches[9];
            for (unsigned i = 0; i < 8; ++i) switches[i] = nanPeerSwitches.word[i];
            switches[8] = nanPeerSwitches.count;
            bins("NanPeerSwitches",switches,sizeof(switches));
            // AirDrop answers made for the host, and our own repeated.
            // In a block of their own: this function is on the arm path, whose frames may
            // hold 1024 octets, and the blocks here share their room on the stack.
            {
                const auto &made = nanPeerAnswers;
                const uint64_t answers[9]{made.made,made.again,made.ranOut,made.noAddress,made.notHandedUp,
                    made.liveNow,dataInput.madeHanded,dataInput.madeRefused,made.withoutText};
                bins("NanPeerAnswers",answers,sizeof(answers));
                uint64_t announce[5]{};
                withIntake([&] {
                    const auto &own = nanOwnAnnounce;
                    const uint64_t copy[5]{own.kept,own.withdrawn,own.repeated,own.notTaken,own.size};
                    memcpy(announce,copy,sizeof(announce));
                });
                bins("NanOwnAnnounce",announce,sizeof(announce));
            }
            // The two peers of the link and their receive sessions.
            {
                const auto &second = nanSecond;
                const auto &log = second.log;
                const uint64_t now = iwx_boot_time_ns();
                auto tids = [&](unsigned data, bool published) {
                    const auto &ba = baStations[data - awdl_ba::station];
                    uint64_t mask = 0;
                    for (unsigned tid = 0; ba.stationOwned && tid < 8; ++tid)
                        if (ba.sessions[tid].allocationOwned && (!published || ba.sessions[tid].published)) mask |= 1u << tid;
                    return mask;
                };
                // Bulk data with the second peer now: bit 0 ours to it, bit 1 its to us.
                const uint64_t bulkNow = uint64_t(second.bulk(now)) | uint64_t(second.bulkHeard(now)) << 1;
                const uint64_t peers[25]{2,nanPeerState,second.state,second.steps,
                    log.taken,log.replaced,log.madeLinkPeer,log.swapsAvoided,log.full,log.heldOff,log.putOff,
                    log.refused,log.refusedStep,log.refusedError,log.faults,log.removalErrors,
                    second.held(now) ? (second.heldUntilNs-now)/1000000000ull+1 : 0,
                    tids(kgp_bz::NanPeerDataStation,false),tids(kgp_bz::NanPeerDataStation,true),
                    tids(kgp_bz::NanSecondDataStation,false),tids(kgp_bz::NanSecondDataStation,true),
                    bulkNow,log.sessionsEndedForX,log.refusedForX,log.deviceWentUnder};
                bins("NanSecondPeer",peers,sizeof(peers));
            }
        }
        // Packets kept from the stack: no header, freed, linked, short, wrong length, more than
        // one buffer; ten bits each.
        { uint64_t n = 0; for (unsigned i = 1; i < unsigned(awdl_data::HandUp::Count); ++i) n = n << 10 | (dataInput.unsound[i] > 1023 ? 1023 : dataInput.unsound[i]); number("T2cDataUnsound",n); number("T2cDataUnsoundKinds",unsigned(awdl_data::HandUp::Count)-1); }
        // Distinguish all RX rejections while preserving the malformed sum.
        bins("T2cDataDropReason",dataInput.reasons,sizeof(dataInput.reasons));
        number("T2cDataMalformed",dataInput.malformed);
        number("T2cAmsduSubframes",dataInput.subframes);
        number("T2cAmsduComplete",dataInput.aggregates);
        number("T2cAmsduDuplicates",dataInput.subDuplicates);
        bins("T2cAmsduRejected",dataInput.subRejects,sizeof(dataInput.subRejects));
        // Count the layout of each admitted split buffer.
        bins("T2cAmsduLayout",dataInput.subLayouts,sizeof(dataInput.subLayouts));
        number("T2cDataQueueDrops",dataInput.drops);
        bins("T2cDataInputTypes",dataInput.types,sizeof(dataInput.types));
        withPeer([&](auto &p) { scratch.follower.output = p.dataOutput; });
}

// Copy the follower, election and report diagnostics under the peer lock.
__attribute__((noinline)) void ItlIwx::snapshotFollowerState(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
        scratch.follower.restartRows = static_cast<awdl_air::Election::RestartRecord *>(IOMalloc(sizeof(awdl_air::Election::restartRecords)));
        withPeer([&](auto &p) {
            scratch.follower.followMs = p.air.followMs(iwx_boot_time_ns());
            scratch.follower.lastRootChangeNs = p.lastRootChange();
            scratch.follower.switches = p.air.switches;
            memcpy(scratch.follower.lost,p.air.losses,sizeof(scratch.follower.lost));
            memcpy(scratch.follower.longestLossNs,p.air.longestLossNs,sizeof(scratch.follower.longestLossNs));
            scratch.follower.prevented = p.air.floorPrevented;
            scratch.follower.search[1] = p.familyRoot.unprovenVetoes;
            scratch.follower.search[2] = p.familyRoot.vetoesUnfollowed;
            scratch.follower.search[3] = p.air.sparseSilenceKept;
            scratch.follower.search[6] = p.air.dataParentPreferred;
            memcpy(scratch.follower.lostBeside,p.air.lossesPartial,sizeof(scratch.follower.lostBeside));
            scratch.follower.listenedSpans = p.air.listening.next;
            scratch.follower.sessionProven = p.shadow.sessionProven;
            for (unsigned i=0; i<3; ++i) scratch.follower.proofRefused[i] = p.shadow.proofRefused[i+1];
            scratch.follower.profile = p.profile;
            scratch.follower.validProfile = p.txTrial && p.rootProfileValid;
            memcpy(scratch.follower.waitMs,p.templateWaitMs,sizeof(scratch.follower.waitMs));
            memcpy(scratch.follower.responseMs,p.report.familyResponseMs,sizeof(scratch.follower.responseMs));
            memcpy(scratch.follower.prior151,p.report.silentPrior151,sizeof(scratch.follower.prior151));
            scratch.follower.unanswered = p.report.unanswered41;
            scratch.follower.lateFamily = p.report.lateFamilyResponses;
            scratch.follower.silentAtG = p.report.familySilentAtG;
            scratch.follower.staleReopens = p.staleReopens;
            scratch.follower.scanNo46 = p.scanWithout46;
            memcpy(scratch.follower.staleMs,p.staleMs,sizeof(scratch.follower.staleMs));
            memcpy(scratch.follower.rearmMs,p.rearmTo41Ms,sizeof(scratch.follower.rearmMs));
            memcpy(scratch.follower.deferred,p.miDeferred,sizeof(scratch.follower.deferred));
            memcpy(scratch.follower.deferredMs,p.miDeferredMs,sizeof(scratch.follower.deferredMs));
            memcpy(scratch.follower.paused225,p.pausedMiCounts,sizeof(scratch.follower.paused225));
            memcpy(scratch.follower.paused225Ms,p.pausedMiWaitMs,sizeof(scratch.follower.paused225Ms));
            memcpy(scratch.follower.verification,p.verificationWithdraw,sizeof(scratch.follower.verification));
            memcpy(scratch.follower.rootAge,p.verificationRootAgeMs,sizeof(scratch.follower.rootAge));
            scratch.follower.silentInArm = p.silentInArm;
            scratch.follower.verificationNo46 = p.verificationWithout46;
            memcpy(scratch.follower.mifBlocked,p.mifBlocked,sizeof(scratch.follower.mifBlocked));
            memcpy(scratch.follower.phases,p.shadow.phaseNs,sizeof(scratch.follower.phases));
            if (p.shadow.phaseClock && scratch.snapshotNs >= p.shadow.phaseSince)
                scratch.follower.phases[p.shadow.phase] += scratch.snapshotNs-p.shadow.phaseSince;
            for (auto &ns : scratch.follower.phases) ns /= 1000000;
            memcpy(scratch.follower.disableAfter,p.disableAfter,sizeof(scratch.follower.disableAfter));
            memcpy(scratch.follower.reenableMs,p.reenableMs,sizeof(scratch.follower.reenableMs));
            scratch.follower.reenables = p.reenables;
            scratch.follower.recovered = p.report.inArmRecoveries;
            scratch.follower.carries = p.templateBridges;
            scratch.follower.disabledCount = p.disabledIntervals;
            scratch.follower.disabledMax = p.longestDisabledNs;
            memcpy(scratch.follower.liveTrips,p.report.liveTrips,sizeof(scratch.follower.liveTrips));
            memcpy(scratch.follower.tripEndMs,p.report.tripEndMs,sizeof(scratch.follower.tripEndMs));
            if (scratch.follower.validProfile) scratch.follower.profile.attemptInterval(scratch.snapshotNs,true);
            memcpy(scratch.follower.restartBins,p.air.restarts,sizeof(scratch.follower.restartBins));
            if (scratch.follower.restartRows) memcpy(scratch.follower.restartRows,p.air.restartRecords,sizeof(p.air.restartRecords));
            memcpy(scratch.follower.bridges,p.air.bridges,sizeof(scratch.follower.bridges));
            memcpy(scratch.follower.decisions,p.planDecisions,sizeof(scratch.follower.decisions));
            memcpy(scratch.follower.airRejects,p.air.rejects,sizeof(scratch.follower.airRejects));
            memcpy(scratch.follower.rejected,p.rejectedRoam,sizeof(scratch.follower.rejected));
            memcpy(scratch.follower.resets,p.selfResets,sizeof(scratch.follower.resets));
            memcpy(scratch.follower.reportResets,p.reportResets,sizeof(scratch.follower.reportResets));
            scratch.follower.breaker = p.reason;
            if (scratch.follower.breaker && scratch.snapshotNs >= p.breakerSince) {
                scratch.follower.breakerAge = scratch.snapshotNs-p.breakerSince;
                const auto stableNs = p.rearm.timing && scratch.snapshotNs >= p.rearm.stableSince ?
                    scratch.snapshotNs-p.rearm.stableSince : 0;
                scratch.follower.quiet = p.quietLeft(scratch.snapshotNs);
                if (stableNs < 5000000000ULL && scratch.follower.quiet < 5000000000ULL-stableNs)
                    scratch.follower.quiet = 5000000000ULL-stableNs;
            }
            scratch.follower.driver = p.confirmDriver;
            scratch.follower.agrees = p.confirmFamilyAgrees;
            if (p.air.following()) scratch.follower.masterMetric = p.air.master.a.metric;
            const auto *tree = p.mi.election151(p.current151());
            if (tree) scratch.follower.selfMetric = awdl_prediction::u32(tree+24);
            scratch.follower.family[0] = p.air.familySelf;
            scratch.follower.family[1] = p.air.familyMissing;
            scratch.follower.family[2] = p.air.familyAgrees;
            memcpy(scratch.follower.paths,p.followerOutput,sizeof(scratch.follower.paths));
            memcpy(scratch.follower.peerChanged,p.peerChangedCause,sizeof(scratch.follower.peerChanged));
            memcpy(scratch.follower.hostRotations,p.dataPeers.hostRotations,sizeof(scratch.follower.hostRotations));
            memcpy(scratch.follower.adoptMs,p.air.planAdoptMs,sizeof(scratch.follower.adoptMs));
            memcpy(scratch.follower.resumeMs,p.air.presenceResumeMs,sizeof(scratch.follower.resumeMs));
            memcpy(scratch.follower.unexpected,p.air.notExpectedBins,sizeof(scratch.follower.unexpected));
            scratch.follower.tx = dataStats;
        });
}

// The held-frame record. In a function of its own: inside publishTransportAndBlockAck the
// array left only 8 bytes of the stack frame limit.
__attribute__((noinline)) void ItlIwx::publishHeldFrame(DiagnosticsDictionary &publication)
{
    const auto &away = activeTx.coverageTrial.channelSwitch;
    const auto &lift = away.recovery;
    // A frame the device held past its session: the flush with the radio off 44
    // and its outcome, and the restarts of the device for a frame never returned.
    // The values are written into storage of the driver, one after the other, and not built
    // on this stack frame. The publication is serialized by the command gate.
    struct Writer {
        uint64_t *at, *const end;
        Writer &operator,(uint64_t value) { if (at < end) *at++ = value; return *this; }
    } heldFrame{heldFramePublishedValues,heldFramePublishedValues+sizeof(heldFramePublishedValues)/sizeof(heldFramePublishedValues[0])};
    heldFrame,away.counters.heldFlush[0],away.counters.heldFlush[1],away.counters.heldFlush[2],
        away.counters.heldFlush[3],away.counters.heldFlush[4],away.counters.heldFlush[5],away.counters.heldFlush[6],
        lift.heldRestarts,lift.heldRestartsRefused,
        away.counters.heldFlush[7],away.counters.heldFlush[8],away.counters.heldFlush[9],
        away.counters.heldFlush[10],away.counters.heldFlush[11],
        away.counters.heldFailedInSession,
        completionProof.proved,completionProof.wrong,completionProof.off,
        completionProof.refused[0],completionProof.refused[1],completionProof.refused[2],
        completionProof.refused[3],completionProof.refused[4],completionProof.refused[5],
        completionProof.refused[6],completionProof.refused[7],completionProof.refused[8],
        peerQueue.restLiftedByAck,
        // The TCP segments of the followed flow.
        dataSegments.data,dataSegments.handedAgain,dataSegments.againWhileWaiting,
        dataSegments.leftBehind,dataSegments.otherFlow,
        // Every packet by its order of arrival.
        dataSegments.packets,dataSegments.packetsLeftBehind,
        // Re-sent packets, packets held back for the order, bundles
        // ended for it, and the depth of the data queue behind each frame.
        dataSegments.packetsResent,dataSegments.heldBack,dataSegments.bundlesEnded,
        dataSegments.depths[0],dataSegments.depths[1],dataSegments.depths[2],
        dataSegments.depths[3],dataSegments.depths[4],dataSegments.depths[5],
        // Held back by cause, the shorter ones, and the stops before a sync pass.
        dataSegments.heldBy[0],dataSegments.heldBy[1],dataSegments.heldBy[2],dataSegments.heldBy[3],
        dataSegments.heldShorter,dataSegments.guardStops,dataSegments.guardStoppedUs,
        dataSegments.guardStopsWithSync,
        // Why a unicast data packet had no room with the radio on 44.
        dataSegments.noRoom[0],dataSegments.noRoom[1],dataSegments.noRoom[2],dataSegments.noRoom[3],
        dataSegments.noRoom[4],dataSegments.noRoom[5],dataSegments.noRoom[6],dataSegments.noRoom[7],
        dataSegments.noRoom[8],
        // The edges of the sessions on 44 in which unicast data waited.
        dataSegments.edgeSessions,dataSegments.edgeWithData,dataSegments.edgeEmpty,dataSegments.edgeHeadUs,
        dataSegments.edgeCarriedUs,dataSegments.edgeTailUs,dataSegments.edgeEmptyUs,
        dataSegments.edgeHeadBins[0],dataSegments.edgeHeadBins[1],dataSegments.edgeHeadBins[2],
        dataSegments.edgeHeadBins[3],dataSegments.edgeHeadBins[4],
        dataSegments.edgeTailBins[0],dataSegments.edgeTailBins[1],dataSegments.edgeTailBins[2],
        dataSegments.edgeTailBins[3],dataSegments.edgeTailBins[4],
#define AWDL_EDGE_BY(a) a[0],a[1],a[2],a[3],a[4],a[5],a[6],a[7],a[8],a[9],a[10]
        AWDL_EDGE_BY(dataSegments.edgeHeadBy),AWDL_EDGE_BY(dataSegments.edgeTailBy),
        AWDL_EDGE_BY(dataSegments.edgeEmptyBy);
#undef AWDL_EDGE_BY
    static_assert(awdl_data::SegmentOrder::EdgeCauses == 11 && awdl_data::SegmentOrder::edgeBins == 5 &&
                  awdl_data::SegmentOrder::edgeValues == 50, "every edge value is published");
    static_assert(awdl_data::SegmentOrder::NoRooms == 9, "every cause is published");
    static_assert(awdl_peerq::CompletionProof::Refusals == 9, "every refusal is published");
    static_assert(awdl_switch::Counters::HeldFlushKinds == 12, "every outcome is published");
    static constexpr unsigned heldFrameValues = 111;
    if (heldFrame.at != heldFramePublishedValues+heldFrameValues) return;
    publication.bins(publication.dictionary,"T2hHeldFrame",heldFramePublishedValues,heldFrameValues*sizeof(uint64_t));
}

// Air restarts, held TX events, data transport and block-ack agreements.
__attribute__((noinline)) void ItlIwx::publishTransportAndBlockAck(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
        // Count successful sync publications and matched late-fence holds.
        bins("T2fAirRestart",scratch.follower.restartBins,sizeof(scratch.follower.restartBins));
        if (scratch.follower.restartRows) {
            bins("T2fAirRestartRecords",scratch.follower.restartRows,sizeof(awdl_air::Election::restartRecords));
            IOFree(scratch.follower.restartRows,sizeof(awdl_air::Election::restartRecords));
            scratch.follower.restartRows = nullptr;
        }
        number("T2fSyncFromRetained",arm.retainedSync);
        number("T2fRetainedAgeMaxMs",arm.retainedMaxMs);
        bins("T2fRetainedAgeMs",arm.retainedAge,sizeof(arm.retainedAge));
        number("T2fDataLifetimeDrops",scratch.follower.tx.lifetimeDrops);
        number("T2fDataRetryDrops",scratch.follower.tx.retryDrops);
        number("T2fDataFlushReports",scratch.follower.tx.flushed);
        number("T2fDataHeld",arm.owner.held);
        number("T2fDataRecoveries",arm.owner.recoveries);
        number("T2fDataProofMaxUs",arm.owner.proofMaxUs);
        bins("T2fDataProofUs",arm.owner.proofUs,sizeof(arm.owner.proofUs));
        // Keep the original ten-word rows consumable by the installed reader.
        constexpr unsigned prefix = offsetof(HeldEvent,kind);
        if (auto *legacy = OSData::withCapacity(nitems(heldEvents)*prefix)) {
            for (const auto &event : heldEvents) legacy->appendBytes(&event,prefix);
            dictionary->setObject("T2fDataHeldEvents",legacy);
            legacy->release();
        }
        bins("T2fHeldEvents",heldEvents,sizeof(heldEvents));
        bins("T2fEvents",arm.events,sizeof(arm.events));
        bins("T2fLateOnAir",arm.owner.lateOnAir,sizeof(arm.owner.lateOnAir));
        bins("T2fGp2Failures",arm.clockFailures,sizeof(arm.clockFailures));
        number("T2fLongScanPauses",arm.pause.longScans);
        number("T2fLongestScanPauseUs",arm.pause.longestScanUs);
        bins("T2fHeld",arm.owner.byHeld,sizeof(arm.owner.byHeld));
        bins("T2fRecoveries",arm.owner.byRecovery,sizeof(arm.owner.byRecovery));
        bins("T2fHeldInFence",arm.owner.heldInFence,sizeof(arm.owner.heldInFence));
        bins("T2fHeldBySessionEnd",arm.heldBySessionEnd,sizeof(arm.heldBySessionEnd));
        bins("T2fDispatchLeadUs",arm.owner.dispatchLead,sizeof(arm.owner.dispatchLead));
        bins("T2fShortLeadDeferred",arm.owner.shortLead,sizeof(arm.owner.shortLead));
        bins("T2fShortFenceDeferred",arm.owner.shortFence,sizeof(arm.owner.shortFence));
        bins("T2fOverduePsf",arm.planner.overdue,sizeof(arm.planner.overdue));
        bins("T2fHeldLeadUs",arm.heldLeadUs,sizeof(arm.heldLeadUs));
        bins("T2fCloseResets",closeResets,sizeof(closeResets));
        number("T2fCloseHeldRecovered",closeHeldRecovered);
        number("T2fFlushQuarantines",arm.owner.quarantines);
        bins("T2fSettlePaid",arm.owner.settlePaid,sizeof(arm.owner.settlePaid));
        bins("T2fSettleAvoided",arm.owner.settleAvoided,sizeof(arm.owner.settleAvoided));
        number("T2fRotations",arm.owner.rotations);
        number("T2fRetiredIndices",arm.owner.retiredIndices);
        number("T2fDrainMaxUs",arm.owner.drainMaxUs);
        bins("T2fDrainUs",arm.owner.drainUs,sizeof(arm.owner.drainUs));
        number("T2fDrainExpired",scratch.follower.tx.expired[awdl_data::Drain]);
        bins("T2fFollowerOutputPaths",scratch.follower.paths,sizeof(scratch.follower.paths));
        bins("T2fDataExpiredCause",scratch.follower.tx.expired,sizeof(scratch.follower.tx.expired));
        // Service and rate diagnostics carry counts only.
        bins("T2fDataPublicationRefusals",scratch.follower.tx.publication,sizeof(scratch.follower.tx.publication));
        bins("T2fDataBudgetRefusals",scratch.follower.tx.budgets,sizeof(scratch.follower.tx.budgets));
        bins("T2fDataBudgetWait",scratch.follower.tx.budgetWait,sizeof(scratch.follower.tx.budgetWait));
        bins("T2fDataBudgetWaitUs",&scratch.follower.tx.budgetWaits,sizeof(scratch.follower.tx.budgetWaits));
        number("T2fDataBudgetQueuePeak",scratch.follower.tx.budgetQueuePeak);
        bins("T2fDataCycleUs",scratch.follower.tx.cycle,sizeof(scratch.follower.tx.cycle));
        number("T2fDataWalksSkipped",scratch.follower.tx.walksSkipped);
        number("T2fDataSyncGuardLifted",scratch.follower.tx.syncGuardLifted);
        number("T2fDataSyncGuardLiftedByPeriod",scratch.follower.tx.syncGuardLiftedByPeriod);
        number("T2fDataExpiredInSettle",scratch.follower.tx.expiredInSettle);
        bins("T2fDataUnicastRates",scratch.follower.tx.rates[0],sizeof(scratch.follower.tx.rates[0]));
        bins("T2fDataMulticastRates",scratch.follower.tx.rates[1],sizeof(scratch.follower.tx.rates[1]));
        bins("T2fDataRateTransitions",scratch.follower.tx.transitions,sizeof(scratch.follower.tx.transitions));
        number("T2fDataFramesThisSecond",scratch.follower.tx.fpsSecond == iwx_boot_time_ns()/1000000000 ? scratch.follower.tx.fpsCount : 0);
        bins("T2fDataNoWindowReasons",scratch.follower.tx.noWindowReasons,sizeof(scratch.follower.tx.noWindowReasons));
        bins("T2fDataNoWindowQueue44",scratch.follower.tx.queuePlan44,sizeof(scratch.follower.tx.queuePlan44));
        bins("T2fDataNoWindowExpiry44",scratch.follower.tx.expiryPlan44,sizeof(scratch.follower.tx.expiryPlan44));
        bins("T2fDataNoWindowCandidates",scratch.follower.tx.candidateWindows,sizeof(scratch.follower.tx.candidateWindows));
        // Only counts, accepted station type/ID and elapsed time leave the private context.
        // Agreement outcomes and GP2 window counts contain no peer identifiers.
        number("T2gBaFreshAfterOwnRemoval",baStats.freshAfterOwnRemoval);
        // Export agreement outcomes and owner discrepancies as counts only.
        number("T2cUnknownWithStation",baStats.unknownWithStation);
        // RX acceptance under the recently heard peer model, and the peer table.
        {
            uint64_t evictions[awdl_data::PeerTable::EvictionCount]{}, tableSize = 0;
            withPeer([&](auto &p) {
                memcpy(evictions,p.dataPeers.evictions,sizeof(evictions));
                tableSize = p.dataPeers.size();
            });
            const uint64_t accepted[]{rxPeerStats.accepted,rxPeerStats.acceptedByStation};
            bins("T2cRxPeerAccepted",accepted,sizeof(accepted));
            bins("T2cRxPeerUnknown",rxPeerStats.unknown,sizeof(rxPeerStats.unknown));
            bins("T2cRxPeerEvictions",evictions,sizeof(evictions));
            number("T2cRxPeerTableSize",tableSize);
        }
        number("T2gRepeatedAddba",baStats.repeatedAddba); // Repeats seen, not failures.
        bins("T2gBaReinstall",baStats.reinstall,sizeof(baStats.reinstall));
        number("T2gBaStaleBar",baStats.staleBar);
        number("T2gBaLastStaleBarNs",baStats.lastStaleBarNs);
        number("T2gBaClockReinstall",baStats.clockReinstall);
        bins("T2gBaAcceptReuse",&baStats.reused,sizeof(baStats.reused));
        number("T2cDuplicateStorm",dataInput.duplicateStorms);
        number("T2cDuplicateStormResets",dataInput.duplicateResets);
        number("T2gBaIdleAgreement",baStats.idleAgreements);
        bins("T2gBaFailedClears",baStats.clears,sizeof(baStats.clears));
        bins("T2gBaDeclineRun",baStats.declineRuns,sizeof(baStats.declineRuns));
        bins("T2fOwnerTokenMismatch",activeTx.owner.tokenMismatch,sizeof(activeTx.owner.tokenMismatch));
        bins("T2gBaFailed",baStats.failed,sizeof(baStats.failed));
        bins("T2gFirstReleaseUs",baStats.firstRelease,sizeof(baStats.firstRelease));
        number("T2gBaFallbackDeclines",baStats.fallbackDeclines);
        number("T2gReAddbaReused",baStats.reused);
        const char *windowNames[] = {"T2gRtsWindow","T2gBarWindow","T2gAmpduWindow","T2gSingleQosWindow"};
        for (unsigned kind = 0; kind < awdl_ba::RxFrames; ++kind)
            bins(windowNames[kind],baStats.rxWindows[kind],sizeof(baStats.rxWindows[kind]));
        number("T2gPeerStationRootChange",baStats.stationRootChange);
        number("T2gPeerStations",baCurrent);
        number("T2gPeerStationPeak",baPeak);
        // Export bounded retirement, churn, and per-adoption-run evidence.
        bins("T2gEvictionEvidence",evictionEvidence,sizeof(evictionEvidence));
        number("T2gPeerStationEvictDeferredActive",activeDeferred);
        // Serialize only bucket totals for stale and replaced destinations.
        bins("T2fPeerHostRotations",scratch.follower.hostRotations,sizeof(scratch.follower.hostRotations));
        bins("T2fPlanAdoptMs",scratch.follower.adoptMs,sizeof(scratch.follower.adoptMs));
        bins("T2fPresenceResumeAfterPlanMs",scratch.follower.resumeMs,sizeof(scratch.follower.resumeMs));
        bins("T2fNotExpectedRun",scratch.follower.unexpected,sizeof(scratch.follower.unexpected));
        bins("T2fAckLike",scratch.follower.tx.ackLike,sizeof(scratch.follower.tx.ackLike));
        bins("T2fAckLikeAgeUs",scratch.follower.tx.ackAge,sizeof(scratch.follower.tx.ackAge));
        bins("T2fAckKept",scratch.follower.tx.keptAck,sizeof(scratch.follower.tx.keptAck));
        bins("T2fAckKeptWaitMs",scratch.follower.tx.keptAckWaitMs,sizeof(scratch.follower.tx.keptAckWaitMs));
        number("T2fDestQueuePeak",scratch.follower.tx.destQueuePeak);
        bins("T2gWindowMemory",baStats.windowMemory,sizeof(baStats.windowMemory));
        uint32_t windowPeaks[IWX_MAX_BAID]{};
        for (unsigned id=0; id<nitems(windowPeaks); ++id) windowPeaks[id] = baWindows[id].peakHeldMemory;
        bins("T2gWindowMemoryPeakBytes",windowPeaks,sizeof(windowPeaks));
        number("T2gWindowMemoryPeak",baStats.windowPeak);
        bins("T2gPeerUnknown",baStats.peerUnknown,sizeof(baStats.peerUnknown));
        bins("T2fStaleTarget",scratch.follower.tx.staleTarget,sizeof(scratch.follower.tx.staleTarget));
        bins("T2fPeerChangedCause",scratch.follower.peerChanged,sizeof(scratch.follower.peerChanged));
        bins("T2fGateDropContext",scratch.follower.tx.gateContext,sizeof(scratch.follower.tx.gateContext));
        bins("T2gPeerStationEvict",baEvictions+1,sizeof(baEvictions)-sizeof(baEvictions[0]));
        bins("T2gDelbaSkipped",baSkipped,sizeof(baSkipped));
        bins("T2gPeerStation",baStats.station,sizeof(baStats.station));
        if (baStats.station[0]) {
            number("T2gPeerStationId",baLastId);
            number("T2gPeerStationType",IWX_STATION_TYPE_PEER);
        }
        bins("T2gBaid",baStats.allocation,sizeof(baStats.allocation));
        bins("T2gAddba",baStats.response,sizeof(baStats.response));
        const uint64_t amsdu[]{baStats.amsduMpdus,baStats.amsduSubframes,dataInput.baDelivered,
                               baStats.amsduDuplicates,baStats.amsduIncomplete};
        // Only fixed numeric classes and cumulative counts leave the RX path.
        const auto &census = dataInput.census;
        bins("T2gRxShape", &census.refused, sizeof(census.refused));
        bins("T2gRxShapeAccepted", &census.accepted, sizeof(census.accepted));
        number("T2aArmSessionWaits", txSession.armSessionWaits);
        bins("T2aArmSessionWaitMs", txSession.armSessionWaitMs, sizeof(txSession.armSessionWaitMs));
        bins("T2gRealigned", census.realigned, sizeof(census.realigned));
        number("T2gRxNull", census.nulls);
        bins("T2gAmsduRx",amsdu,sizeof(amsdu));
        bins("T2gAddbaFailures",baStats.failures,sizeof(baStats.failures));
        bins("T2gAmpduRx",baStats.amps,sizeof(baStats.amps));
        bins("T2fCapabilityRequests",&scratch.capabilityRequests,sizeof(scratch.capabilityRequests));
        // The builder's answer for each template set, and for the one retained now.
        bins("T2aTemplateDryRun",scratch.templateDryRun.results,sizeof(scratch.templateDryRun.results));
        bins("T2aTemplateHtTail",scratch.templateDryRun.tails,sizeof(scratch.templateDryRun.tails));
        number("T2aTemplateLast",scratch.templateDryRun.lastResult);
        number("T2aTemplateHtLength",scratch.templateDryRun.lastHtLength);
        number("T2aTemplateRootBytes",scratch.templateDryRun.lastRootBytes);
        number("T2aTemplateFollowerBytes",scratch.templateDryRun.lastFollowerBytes);
        bins("T2aTemplateRefusedForms",scratch.templateDryRun.refused,sizeof(scratch.templateDryRun.refused));
        number("T2aTemplateRefusedOverflow",scratch.templateDryRun.refusedOverflow);
        number("T2aTemplateBuild",scratch.templateBuild);
        bins("T2cDataSessionEdge",baStats.sessionEdge,sizeof(baStats.sessionEdge));
        bins("T2cDataTailHandoff",dataInput.tailHandoff,sizeof(dataInput.tailHandoff));
        bins("T2cDataLateHandoff",dataInput.lateHandoff,sizeof(dataInput.lateHandoff));
        using In = decltype(dataInput);
        bins("T2cOutsideIngressLate",dataInput.outsideLate[In::OutsideAtIngress],sizeof(dataInput.outsideLate[0]));
        bins("T2cOutsideIngressState",dataInput.outsideState[In::OutsideAtIngress],sizeof(dataInput.outsideState[0]));
        bins("T2cOutsideQueueLate",dataInput.outsideLate[In::OutsideAtQueue],sizeof(dataInput.outsideLate[0]));
        bins("T2cOutsideQueueState",dataInput.outsideState[In::OutsideAtQueue],sizeof(dataInput.outsideState[0]));
        {
            const auto &away = arm.coverageTrial.channelSwitch;
            const uint64_t host = iwx_boot_time_ns();
            const uint64_t values[] = {away.linked,away.counters.requested,away.counters.done,away.counters.slotsMissed,
                away.counters.absentUs,away.counters.stationFailed,away.counters.stationWaiting,away.radio,
                away.backoff.holds(host) ? (away.backoff.until-host)/1000000 : 0,away.counters.lateStarts,away.counters.cappedRuns,
                away.counters.lostWithFrame};
            bins("T2hSwitch",values,sizeof(values));
            bins("T2hSwitchTime",away.counters.switchTime,sizeof(away.counters.switchTime));
            bins("T2hSwitchFailed",away.backoff.failed,sizeof(away.backoff.failed));
            const auto &lastFault = away.lastFault;
            const auto &lift = away.recovery;
            const uint64_t fault[] = {lastFault.count,lastFault.why,lastFault.error,lastFault.step,lastFault.command,lastFault.stage,lastFault.replies,lastFault.replyType,lastFault.replyCommand,
                lift.kind,lift.faults,lift.restarts,lift.lifted,lift.refused,lift.off(),
                lift.due(host) || !lift.stoppedNs ? 0 : (lift.stoppedNs+lift.delayNs-host)/1000000};
            bins("T2hSwitchFault",fault,sizeof(fault));
            bins("T2hSwitchSessions",&away.sessions,sizeof(away.sessions));
            const uint64_t heard[] = {away.counters.received[0],away.counters.received[1],away.counters.received[2],
                away.counters.received[3],away.counters.cycle[0],away.counters.cycle[1],away.counters.cycle[2]};
            bins("T2hSwitchRx",heard,sizeof(heard));
            // What the following and the data path did beside 44: masters given up by cause,
            // the radio's times on 44, data sent to one peer and to a group, and data that
            // found no window because the following was not confirmed or not ready.
            uint64_t unicast = 0, group = 0;
            for (unsigned i=0; i<awdl_data::RateCount; ++i) {
                unicast += scratch.follower.tx.rates[0][i];
                group += scratch.follower.tx.rates[1][i];
            }
            const uint64_t follow[] = {scratch.follower.lostBeside[0],scratch.follower.lostBeside[1],
                scratch.follower.lostBeside[2],scratch.follower.listenedSpans,unicast,group,
                scratch.follower.tx.noWindowReasons[awdl_data::FollowLost],scratch.follower.tx.noWindowReasons[awdl_data::DataNotReady]};
            bins("T2hSwitchFollow",follow,sizeof(follow));
            const uint64_t sent[] = {away.counters.sent[0],away.counters.sent[1],scratch.follower.sessionProven,
                scratch.follower.proofRefused[0],scratch.follower.proofRefused[1],scratch.follower.proofRefused[2]};
            bins("T2hSwitchSent",sent,sizeof(sent));
            // Where a peer can reach us beside 44: the slots our last frame named on 44, the
            // slots of the plan it was built from and the slots of the last request, frames
            // for us alone inside and outside those slots, and the starts of sessions by
            // the length asked for.
            const uint64_t reach[] = {away.advertised44,away.advertisedPlan44,away.radio,
                away.counters.unicastBySlot[0],away.counters.unicastBySlot[1],
                away.counters.startsByLength[0],away.counters.startsByLength[1],
                away.counters.startsByLength[2],away.counters.startsByLength[3],
                // The data peer's announced slots and the presence while data waits.
                away.peer44,uint64_t(away.presence.live(iwx_boot_time_ns()) ? away.presence.extra : 0),away.presence.activations,
                away.presence.slotsAdded,away.presence.sessionsAdded,away.presence.addedUs,
                away.presence.steppedBackStation,away.presence.offByRate,away.presence.baselinePerSecond,
                away.presence.lastPerSecond,away.presence.notWithin,away.presence.off,
                // The presence as follower.
                away.presence.followerActivations,away.presence.followerNoMaster,
                uint64_t(away.presence.followerLimit(iwx_boot_time_ns())),
                // The rate guard by medians.
                away.presence.windowsVoid,away.presence.rateChecks,away.presence.rateBackNs/1000000000ULL,
                // The times the measure started anew.
                away.presence.baselineResets,
                // Data frames of a peer that arrived.
                away.presence.dataArrived};
            bins("T2hSwitchReach",reach,sizeof(reach));
            bins("T2hSwitchRequestSlip",away.counters.requestSlip,sizeof(away.counters.requestSlip));
            bins("T2hSwitchPeer",away.counters.toPeer,sizeof(away.counters.toPeer));
            publishHeldFrame(publication);
            // The search for a master and the following of a sparse one: the double turns of
            // our own cycle, the higher roots that did not end the root role for want of
            // votes, the role spans that began after a higher root was not followed, the
            // silences of a sparse master that did not end the following, the requests with
            // a slot of the master's own sequence, and the data frames given a whole cycle.
            scratch.follower.search[0] = away.cycle.slides;
            scratch.follower.search[4] = away.counters.masterSlotsJoined;
            scratch.follower.search[5] = dataStats.cycleWaits;
            bins("T2hFollowSearch",scratch.follower.search,sizeof(scratch.follower.search));
            // The lift of the latch: the tick passes in which it was due and refused, the
            // last reason, and the frames and sessions that the stop of the device ended.
            // Then the ticks made for the lift, what is asked for, and the lifts done.
            const uint64_t liftState[] = {lift.blockedPasses,lift.lastBlocker,lift.stopReleases,lift.stopSessions,
                                          lift.ticksMade,lift.kind,lift.restarts,lift.lifted};
            bins("T2hLift",liftState,sizeof(liftState));
            // The hold after a restart or a fault of the device, for the reader: whether its
            // calm stretch runs, how long that is, and how much of it is left. Kept in the
            // driver object: as an array here it put this function's frame over its limit.
            restartHoldPublished[0] = lift.waiting();
            restartHoldPublished[1] = lift.delayNs;
            restartHoldPublished[2] = lift.calmLeftNs(iwx_boot_time_ns());
            bins("T2hHold",restartHoldPublished,sizeof(restartHoldPublished));
            {   // Hand-over times of received frames, the wake, the retired rotations.
                // Kept in the driver object: the frame of this function is near its limit.
                auto &link = dataLinkTimes;
                for (unsigned i = 0; i < 8; ++i) { link[i] = dataInput.handoffUs[0][i]; link[8+i] = dataInput.handoffUs[1][i]; }
                link[16] = dataInput.handoffMaxUs[0]; link[17] = dataInput.handoffMaxUs[1];
                link[18] = dataInput.smallHanded; link[19] = dataInput.smallWhileQueued;
                withIntake([&] { link[20] = dataWakes[0]; link[21] = dataWakes[1]; });
                link[22] = dataWakes[2];
                link[23] = arm.owner.rotationsRetiredByStop;
                bins("T2hLinkTimes",link,sizeof(link));
            }
            // Settles not paid for frames acknowledged after their fence, inside their window.
            bins("T2hSettleInWindow",arm.owner.settleInWindow,sizeof(arm.owner.settleInWindow));
            // The width of the context on 44: whether it is 80 MHz now and whether that is
            // given up for the boot, the contexts set at each width, the refusals and faults,
            // our data frames sent at 80 MHz with those acknowledged at the first try, and
            // the accepted contexts withdrawn because their receive chains could not be set.
            // The values are gathered in the width's own state, not on the stack of the publication.
            const auto &wide = away.width;
            bins("T2hWide",wide.publish(),sizeof(wide.published));
            // Frames of several packets: whether they are given up (for a hold) and why, the
            // frames by their number of packets from two to eight, the packets and octets in
            // them, the frames acknowledged and not, the packets no longer queued when their
            // frame was sent, the bundles given up for a single packet, and the two runs that
            // lead to giving them up.
            bins("T2hBundle",dataBundling.publish(),sizeof(dataBundling.published));
            // The rules for devices that name 44 once or twice a cycle.
            bins("T2hSparse",dataSparse.publish(),sizeof(dataSparse.published));
            // The peer queue: openings, removals, refusals and failures, the rate
            // configurations, the device's notes and its word, changes of the data peer, data
            // sent and acknowledged on it, data for the data peer sent on the queue of station 3,
            // openings refused for a report still owed, faults, retirements; then why it is off,
            // whether it is open and configured, the width stated, the device's length and TIDs;
            // then removals of a queue that carried frames and of one that carried none, done
            // and failed, and the failed commands with the last one's id, operation, error and status;
            // then its held frames, back to back and spaced, the last one's gap, and frames for the
            // data peer kept on station 3 because the session ended too late or the link was not beside 44;
            // then frames kept on station 3 within 2 ms of a completion, the flushes before a
            // removal asked, answered, proving the queue empty and not, queues left to the
            // device stop, and whether the queue is retired for the arm; then data-peer changes
            // that did not happen, times the queue was used again for its peer, whether it is
            // retired only for its peer, the payload length of the last reply to a peer-queue
            // command, and the last flush answer: queues named, read positions before and
            // after, producer, frames queued, and the station/TID/queue match bits.
            bins("T2hPeerQueue",peerQueue.publish(),sizeof(peerQueue.published));
            // Reports still owed per queue id: late reports consumed, records cleared by a later
            // completion, carried across a removal, queue ids opened again with a record, of those
            // at the owed position, device restarts that ended records, records superseded; then
            // the records outstanding and the longest time one was.
            bins("T2hOwedReports",owedReports.publish(),sizeof(owedReports.published));
        }
        bins("T2gHoldAge",baStats.holds.ages,sizeof(baStats.holds.ages));
        number("T2gHoldLongestUs",baStats.holds.longestNs/1000);
        const uint64_t holdTimeouts[5] = {baStats.holds.timeouts,baStats.holds.timeoutFrames,baStats.holds.holes,
            baStats.holds.refusedPassed,baStats.holds.lateBelowHead};
        bins("T2gHoldTimeout",holdTimeouts,sizeof(holdTimeouts));
        bins("T2gHoldTimeoutNssn",baStats.holds.nssn,sizeof(baStats.holds.nssn));
        bins("T2gReleaseOutcome",baStats.releaseOutcome,sizeof(baStats.releaseOutcome));
        number("T2gRefusedOutside",baStats.refusedOutside);
        bins("T2gAmpduFrames",baStats.ampFrames,sizeof(baStats.ampFrames));
        bins("T2gRxFormat",baStats.rates.format,sizeof(baStats.rates.format));
        bins("T2gRxWidth",baStats.rates.width,sizeof(baStats.rates.width));
        bins("T2gRxStreams",baStats.rates.streams,sizeof(baStats.rates.streams));
        bins("T2gRxMcs",baStats.rates.mcs,sizeof(baStats.rates.mcs));
        bins("T2gRxGuard",baStats.rates.guard,sizeof(baStats.rates.guard));
        bins("T2gRxCoding",baStats.rates.coding,sizeof(baStats.rates.coding));
        bins("T2gRxWidthStreams",baStats.rates.widthStreams,sizeof(baStats.rates.widthStreams));
        bins("T2gDelba",baStats.delba,sizeof(baStats.delba));
        number("T2gBarRx",baStats.bar);
        number("T2gBaTimeout",baTimeout);
        number("T2gReorderReleased",baStats.released);
}

// Plan transfer, tree decisions, takeover, presence and TX-block attribution.
__attribute__((noinline)) void ItlIwx::publishTreeAndPresence(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
        withPeer([&](auto &p) {
            const auto now = iwx_boot_time_ns();
            scratch.tree.silence = p.silence;
            scratch.tree.presenceTerms = p.presenceDiagnostics;
            scratch.tree.retainedMifTx = p.retainedMifTx;
            memcpy(scratch.tree.miWaitMs,p.miWaitMs,sizeof(scratch.tree.miWaitMs));
            if (p.miWaitStart && now >= p.miWaitStart) ++scratch.tree.miWaitMs[awdl_report::State::waitBin(now-p.miWaitStart)];
            memcpy(scratch.tree.presenceFailures,p.presenceFailures,sizeof(scratch.tree.presenceFailures));
            memcpy(scratch.tree.filtered,p.familyFiltered,sizeof(scratch.tree.filtered));
            scratch.tree.foreignDelivered = p.foreignDelivered;
            scratch.tree.familyPeers = p.familyPeerCount(now);
            p.wideNow(now);
            memcpy(scratch.tree.parentReroot,p.air.parentReroot,sizeof(scratch.tree.parentReroot));
            scratch.tree.shorterPathRefused = p.air.shorterPathRefused;
            scratch.tree.treeSplits = p.treeView.splits;
            scratch.tree.treeCounters = p.treeCounters;
            scratch.tree.takeoverCounts = p.takeoverHold.counts;
            memcpy(scratch.tree.parking,p.silentParking,sizeof(scratch.tree.parking));
            memcpy(scratch.tree.planTransfer44,p.planTransfer44,sizeof(p.planTransfer44));
            scratch.tree.planWide[0] = p.wide.entered;
            scratch.tree.planWide[1] = p.wide.exited;
            scratch.tree.planWide[2] = p.wide.duration(now)/1000000;
        });
        // Takeover RX, first-hop endorsement and recovery under the peer lock.
        bins("T2fTxBlocked",scratch.tree.silence.blocked,sizeof(scratch.tree.silence.blocked));
        bins("T2fTxBlockedRun",scratch.tree.silence.runs,sizeof(scratch.tree.silence.runs));
        bins("T2fReportPlanFail",scratch.tree.silence.planSeconds,sizeof(scratch.tree.silence.planSeconds));
        // Seconds blocked by each builder refusal, prefix details then the root builder.
        bins("T2fTxBlockedBuild",scratch.tree.silence.buildSeconds,sizeof(scratch.tree.silence.buildSeconds));
        // Seconds of the root role without a sync frame, by the furthest step the frame reached.
        bins("T2fRootBlocked",scratch.tree.silence.rootSeconds,sizeof(scratch.tree.silence.rootSeconds));
        number("T2fMifFromRetained225",scratch.tree.retainedMifTx);
        bins("T2fMif225WaitMs",scratch.tree.miWaitMs,sizeof(scratch.tree.miWaitMs));
        number("T2fPresenceDuringSilentReset",scratch.tree.presenceTerms.duringReset);
        bins("T2fContextFail",scratch.tree.presenceTerms.context,sizeof(scratch.tree.presenceTerms.context));
        bins("T2fAnchorSource",scratch.tree.presenceTerms.source,sizeof(scratch.tree.presenceTerms.source));
        bins("T2fPresenceCurrentPlanFail",scratch.tree.presenceFailures,sizeof(scratch.tree.presenceFailures));
        bins("T2fFamilyFiltered",scratch.tree.filtered,sizeof(scratch.tree.filtered));
        number("T2fFamilyForeignDelivered",scratch.tree.foreignDelivered);
        number("T2fFamilyPeers",scratch.tree.familyPeers);
        number("T2fTakeoverHoldDelivered",scratch.tree.takeoverCounts.delivered);
        number("T2fTakeoverEndorsed",scratch.tree.takeoverCounts.endorsed);
        number("T2fElectionEndorsedSwitches",scratch.tree.takeoverCounts.endorsedSwitches);
        number("T2fTakeoverFallbackRelock",scratch.tree.takeoverCounts.fallbackRelocks);
        // Identify the successor path without exporting the peer.
        bins("T2fTakeoverNo46",scratch.tree.takeoverCounts.no46,sizeof(scratch.tree.takeoverCounts.no46));
        bins("T2fTakeoverHold",scratch.tree.takeoverCounts.events,sizeof(scratch.tree.takeoverCounts.events));
        bins("T2fTakeoverHoldMs",scratch.tree.takeoverCounts.duration,sizeof(scratch.tree.takeoverCounts.duration));
        bins("T2fSilentParking",scratch.tree.parking,sizeof(scratch.tree.parking));
        bins("T2fParentReroot",scratch.tree.parentReroot,sizeof(scratch.tree.parentReroot));
        number("T2fShorterPathRefused",scratch.tree.shorterPathRefused);
        number("T2fTreeSplit",scratch.tree.treeSplits);
        bins("T2fTreeGate",scratch.tree.treeCounters.gate,sizeof(scratch.tree.treeCounters.gate));
        bins("T2fTreeVotesFresh",scratch.tree.treeCounters.voters,sizeof(scratch.tree.treeCounters.voters));
        bins("T2gPlanWide",scratch.tree.planWide,sizeof(scratch.tree.planWide));
        bins("T2gPlanTransfer44",scratch.tree.planTransfer44,sizeof(scratch.tree.planTransfer44));
        number("T2fPlanRewrites",arm.prefix.planRewrites);
        number("T2fPlanStaleTemplates",arm.prefix.stalePlans);
        bins("T2fAdvertisedPlan",arm.prefix.advertisedPlan,sizeof(arm.prefix.advertisedPlan));
        bins("T2fFramesPerWindow",scratch.follower.tx.windowFrames,sizeof(scratch.follower.tx.windowFrames));
        number("T2fWindowUnusedUs",scratch.follower.tx.windowUnusedUs);
        number("T2fFollowMs",scratch.follower.followMs);
        number("T2fLastRootChangeNs",scratch.follower.lastRootChangeNs);
        bins("T2fMasterLossMaxNs",scratch.follower.longestLossNs,sizeof(scratch.follower.longestLossNs));
        number("T2fMasterLossFloorPrevented",scratch.follower.prevented);
        number("T2fBreakerReason",scratch.follower.breaker);
        number("T2fBreakerAgeMs",scratch.follower.breakerAge/1000000);
        number("T2fBreakerQuietLeftMs",(scratch.follower.quiet+999999)/1000000);
        bins("T2fBreakerSelfResets",scratch.follower.resets,sizeof(scratch.follower.resets));
        const auto serviceFrom = arm.serviceNs ? arm.serviceNs : arm.liveSinceNs;
        number("T2fServiceAgeMs",serviceFrom && scratch.snapshotNs >= serviceFrom ? (scratch.snapshotNs-serviceFrom)/1000000 : 0);
        number("T2fServiceExit",arm.serviceExit);
        number("T2fTxTimerFailures",arm.timerFailures);
        bins("T2fWindowWatchdog",txSession.windowWatchdog,sizeof(txSession.windowWatchdog));
        bins("T2fWatchdogSelfResets",txSession.watchdogResets,sizeof(txSession.watchdogResets));
        bins("T2fLiveReportTrips",scratch.follower.liveTrips,sizeof(scratch.follower.liveTrips));
        number("T2fTemplateBridges",scratch.follower.carries);
        number("T2fInArmRecoveries",scratch.follower.recovered);
        number("T2fUnanswered41",scratch.follower.unanswered);
        number("T2fLateFamilyResponses",scratch.follower.lateFamily);
        number("T2fFamilySilentAtG",scratch.follower.silentAtG);
        number("T2fStaleConfirmedReopen",scratch.follower.staleReopens);
        number("T2fScanWithout46",scratch.follower.scanNo46);
        bins("T2fStaleConfirmedMs",scratch.follower.staleMs,sizeof(scratch.follower.staleMs));
        bins("T2fRearmTo41Ms",scratch.follower.rearmMs,sizeof(scratch.follower.rearmMs));
        bins("T2fClockReanchors",txSession.reanchors,sizeof(txSession.reanchors));
        uint64_t skippedClose[awdl_report::State::EndCloseCauses]{};
        withPeer([&](auto &p) { memcpy(skippedClose,p.report.skippedEndClose,sizeof(skippedClose)); });
        bins("T2f43Skipped",skippedClose,sizeof(skippedClose));
        bins("T2fStationEndSite",txSession.stationSites,sizeof(txSession.stationSites));
        bins("T2fStationEnds",txSession.stationEnds,sizeof(txSession.stationEnds));
}

// Report decisions, waits, recovery and profile timing.
__attribute__((noinline)) void ItlIwx::publishReportTiming(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
        if (scratch.reports) {
            // Publish numeric decisions only.
            number("T2fChurnBlocked",scratch.reports->churnBlocked);
            bins("T2f43Cause",scratch.reports->closeCauses,sizeof(scratch.reports->closeCauses));
            bins("T2aPeerReasonRefusal",scratch.reports->peerRefusals,sizeof(scratch.reports->peerRefusals));
            const auto &wait = scratch.reports->wait151;
            number("T2fNo151Runs",wait.runs);
            bins("T2fNo151RunLength",wait.runBins,sizeof(wait.runBins));
            bins("T2fNo151Cause",wait.refusalCause,sizeof(wait.refusalCause));
            bins("T2fWait151Ms", wait.durations, sizeof(wait.durations));
            bins("T2fWait151Gate", wait.gates, sizeof(wait.gates));
            number("T2fWait151Reads", wait.reads);
            number("T2fWait151Unavailable", wait.unavailable);
            number("T2fWait151LastSync", wait.lastSync);
            number("T2fWait151GateNow", wait.gate);
            number("T2fWait151CauseNow", wait.cause);
            number("T2fWait151ActiveMs", wait.gate != awdl_report::Wait151::Gates && scratch.reportSample >= wait.since ?
                   (scratch.reportSample-wait.since)/1000000 : 0);
            // Publish covered-close waits and per-cause projection counts.
            number("T2f43ThenWait",wait.closeThenWait);
            bins("T2fResumeLatest151",scratch.reports->resumeLatest151,sizeof(scratch.reports->resumeLatest151));
            bins("T2fSuccessorAdopt",scratch.reports->adoption,sizeof(scratch.reports->adoption));
            number("T2fPresenceCurrentPlan",scratch.reports->presenceCurrentPlan);
            number("T2fPlanDriverConfirmed",scratch.reports->planDriverConfirmed);
            number("T2fRearmCurrentTree",scratch.reports->rearmCurrentTree);
            bins("T2fDriverProfileFail",scratch.reports->profileFail,sizeof(scratch.reports->profileFail));
            number("T2fSuccessorDriverTx",scratch.reports->driverEntries);
            bins("T2fSuccessorDriverTxMs",scratch.reports->driverMs,sizeof(scratch.reports->driverMs));
            bins("T2fSuccessorDriverTxEnded",scratch.reports->driverEnded,sizeof(scratch.reports->driverEnded));
            bins("T2fRootChanges",scratch.reports->rootChanges,sizeof(scratch.reports->rootChanges));
            bins("T2fDataAtRootChange",scratch.reports->dataAtChange,sizeof(scratch.reports->dataAtChange));
            number("T2fServedRootRepeat41",scratch.reports->servedRootRepeat41);
            number("T2fFamilyStall",scratch.reports->familyStall);
            bins("T2fFamilyStallDuration",scratch.reports->stallDuration,sizeof(scratch.reports->stallDuration));
            // Numeric snapshot of the report and private TX clocks.
            number("T2fBridgeWindows",scratch.reports->bridgeWindows);
            bins("T2fBridgeMs",scratch.reports->bridgeMs,sizeof(scratch.reports->bridgeMs));
            number("T2fTxGapMax",scratch.reports->txGapMax);
            bins("T2fTxGapMs",scratch.reports->txGapMs,sizeof(scratch.reports->txGapMs));
            bins("T2fOpeningDueToListenMs",scratch.reports->dueToListenMs,sizeof(scratch.reports->dueToListenMs));
            bins("T2fPlannerStuck",scratch.reports->plannerStuck,sizeof(scratch.reports->plannerStuck));
            bins("T2fPeerBreakerCause",scratch.reports->peerBreaker,sizeof(scratch.reports->peerBreaker));
            bins("T2f41Records",scratch.reports->records,sizeof(scratch.reports->records));
            const auto &opening = scratch.reports->opening;
            bins("T2fGuardFail",opening.guardFail,sizeof(opening.guardFail));
            bins("T2fShadowPhaseGate",opening.shadowPhaseGate,sizeof(opening.shadowPhaseGate));
        }
        bins("T2fMiDeferred",scratch.follower.deferred,sizeof(scratch.follower.deferred));
        bins("T2fMiDeferredMs",scratch.follower.deferredMs,sizeof(scratch.follower.deferredMs));
        bins("T2bPaused225",scratch.follower.paused225,sizeof(scratch.follower.paused225));
        bins("T2bPaused225WaitMs",scratch.follower.paused225Ms,sizeof(scratch.follower.paused225Ms));
        bins("T2fVerificationWithdraw",scratch.follower.verification,sizeof(scratch.follower.verification));
        bins("T2fVerificationRootAgeMs",scratch.follower.rootAge,sizeof(scratch.follower.rootAge));
        number("T2fSilentInArm",scratch.follower.silentInArm);
        number("T2fVerificationWithout46",scratch.follower.verificationNo46);
        bins("T2fShadowPhaseMs",scratch.follower.phases,sizeof(scratch.follower.phases));
        bins("T2fMifBlocked",scratch.follower.mifBlocked,sizeof(scratch.follower.mifBlocked));
        bins("T2fFamilyDisableAfter",scratch.follower.disableAfter,sizeof(scratch.follower.disableAfter));
        number("T2fFamilyReenables",scratch.follower.reenables);
        bins("T2fFamilyReenableMs",scratch.follower.reenableMs,sizeof(scratch.follower.reenableMs));
        number("T2fNativeDisabledIntervals",scratch.follower.disabledCount);
        number("T2fNativeDisabledMaxMs",scratch.follower.disabledMax/1000000);
        bins("T2fTemplateWaitMs",scratch.follower.waitMs,sizeof(scratch.follower.waitMs));
        bins("T2fFamilyResponseMs",scratch.follower.responseMs,sizeof(scratch.follower.responseMs));
        bins("T2fFamilySilentPrior151",scratch.follower.prior151,sizeof(scratch.follower.prior151));
        bins("T2fArmEnds",txSession.armEnds,sizeof(txSession.armEnds));
        bins("T2fReportTripEndMs",scratch.follower.tripEndMs,sizeof(scratch.follower.tripEndMs));
        bins("T2fReportSelfResets",scratch.follower.reportResets,sizeof(scratch.follower.reportResets));
        bins("T2fRejectedRoam",scratch.follower.rejected,sizeof(scratch.follower.rejected));
        number("T2fRootProfileValid",scratch.follower.validProfile);
        number("T2fProfileWatchdog",scratch.follower.profile.watchdog);
        number("T2fLongestAttemptGapMs",scratch.follower.profile.longestAttemptGap/1000000);
        bins("T2fResumeDecisions",scratch.follower.bridges,sizeof(scratch.follower.bridges));
        bins("T2fPlanDecisions",scratch.follower.decisions,sizeof(scratch.follower.decisions));
        bins("T2fSyncUsageCauses",arm.owner.syncUsage,sizeof(arm.owner.syncUsage));
        bins("T2fSyncBudgetSkips",arm.owner.syncSkips,sizeof(arm.owner.syncSkips));
        // Root sync frames refused from the reservation on, by step, and openings one sync
        // frame type left to the other after it was refused.
        bins("T2fRootRefusals",arm.owner.rootRefusals,sizeof(arm.owner.rootRefusals));
        bins("T2fSyncYields",arm.owner.syncYield.yields,sizeof(arm.owner.syncYield.yields));
        const auto stop = arm.live ? arm.lastClock : arm.owner.fence.completed;
        const auto start = arm.owner.budgetPsfFrom;
        number("T2fBudgetPsfGapUs",MAX(arm.owner.longestBudgetPsfUs,start && stop > start ? stop-start : 0));
        bins("T2fDataDropPhases",scratch.follower.tx.phaseDrops,sizeof(scratch.follower.tx.phaseDrops));
        bins("T2fIdleDropReasons",scratch.follower.tx.idleReasons,sizeof(scratch.follower.tx.idleReasons));
        bins("T2fReplyDelayUs",scratch.follower.tx.replyDelay.bins,sizeof(scratch.follower.tx.replyDelay.bins));
        number("T2fReactiveReplies",scratch.follower.tx.reactiveSent);
        number("T2fReactiveDeferred",scratch.follower.tx.reactiveDeferred);
        const auto invalidAge = scratch.follower.profile.age(scratch.snapshotNs);
        number("T2fProfileInvalidMs",invalidAge/1000000);
        number("T2fProfileInvalidMaxMs",MAX(scratch.follower.profile.longest,invalidAge)/1000000);
        bins("T2fProfileInvalidDurations",scratch.follower.profile.invalidDurations,sizeof(scratch.follower.profile.invalidDurations));
        bins("T2fProfileRecoveryMs",scratch.follower.profile.latency,sizeof(scratch.follower.profile.latency));
        bins("T2fObserveAirSkipped",scratch.follower.profile.skips,sizeof(scratch.follower.profile.skips));
        bins("T2fElectionRejects",scratch.follower.airRejects,sizeof(scratch.follower.airRejects));
}

// Election acquisition, the root role, family requests and data TX outcomes.
__attribute__((noinline)) void ItlIwx::publishElectionAndDataTx(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
    auto &trial = arm.coverageTrial;
        // Election acquisition, root role and the family's SET 116/129 view.
        {
            const unsigned stationPrimaryNow = awdlStationPrimary();
            withPeer([&](auto &p) {
                memcpy(scratch.electionTables.acquisition,p.air.acquisitionMs,sizeof(scratch.electionTables.acquisition));
                memcpy(scratch.electionTables.offSlot,p.air.offSlotFrames,sizeof(scratch.electionTables.offSlot));
                // Published as a positive magnitude: 78 means a floor of -78 dBm.
                scratch.electionTables.threshold[0] = uint64_t(-p.air.rssiThreshold);
                scratch.electionTables.threshold[1] = p.air.familyRssiThreshold;
                scratch.electionTables.threshold[2] = p.air.rssiThresholdSets;
                const auto &rx = p.familyRoot;
                const uint64_t roleRow[7]{rx.transmitting,rx.entries,rx.totalExits(),rx.silentAvoided,rx.followingBlocked,
                                          rx.selfMetric,p.followingBelowFamilySelf()};
                memcpy(scratch.electionTables.roleExits,rx.exits,sizeof(scratch.electionTables.roleExits));
                memcpy(scratch.electionTables.roleHeldBy,rx.heldBy,sizeof(scratch.electionTables.roleHeldBy));
                memcpy(scratch.electionTables.roleFrames,rx.txFrames,sizeof(scratch.electionTables.roleFrames));
                scratch.electionTables.roleGuards[0] = rx.weakVetoes;
                scratch.electionTables.roleGuards[1] = rx.framesRefused;
                scratch.electionTables.roleGuards[2] = rx.mastersReleased;
                scratch.electionTables.roleGuards[3] = rx.noSlotVetoes;
                scratch.electionTables.roleBesideRecovery = rx.besideRecovery;
                scratch.electionTables.roleGenerationDeferred = rx.generationDeferred;
                scratch.electionTables.roleYields = rx.yields;
                scratch.electionTables.roleDeadlinesKept = rx.deadlinesKept;
                memcpy(scratch.electionTables.roleSyncGaps,rx.syncGapMs,sizeof(rx.syncGapMs));
                scratch.electionTables.roleSyncGaps[5] = rx.syncGapMaxMs;
                scratch.electionTables.roleMifCounter = rx.mifCounterProjected;
                memcpy(scratch.electionTables.candidateRssi,p.air.candidateRssi,sizeof(p.air.candidateRssi));
                // Signal levels are published as positive numbers of dB below 0 dBm.
                scratch.electionTables.candidateRssi[5] = p.air.candidateRssiMin < 0 ? uint64_t(-p.air.candidateRssiMin) : 0;
                scratch.electionTables.candidateRssi[6] = p.air.candidateRssiMax < 0 ? uint64_t(-p.air.candidateRssiMax) : 0;
                scratch.electionTables.candidateRssi[7] = p.air.weakOnFamilyTree;
                memcpy(nanWeakKept,p.air.weakKept,sizeof(nanWeakKept));
                scratch.electionTables.scanLockWithheld = p.scanLockWithheld;
                {
                    const auto &report = p.rootReport;
                    const uint64_t row[12]{report.posted41,report.posted43,report.withdrawn46,report.missedOpening,report.canceled,report.lateReturn,
                                           report.unanswered,report.lastReturnUs,uint64_t(report.phase),uint64_t(report.current),
                                           report.orphaned,report.addressMismatch};
                    memcpy(scratch.electionTables.rootReport,row,sizeof(row));
                    for (unsigned path=0; path<awdl_peer::Outputs; ++path) {
                        scratch.electionTables.outputPeak[path] = p.outputLoad.peak[path];
                        scratch.electionTables.demandTripPaths[path] = p.outputLoad.atTrip[path];
                    }
                    scratch.electionTables.stackCallPeak = p.stackCalls.peak;
                }
                scratch.electionTables.requestLedger = p.requestLedger;
                {   /* Who is heard, and where each says it is. No address. */
                    const uint64_t heardNow = iwx_boot_time_ns();
                    const auto ago = [heardNow](uint64_t t) { return t && heardNow >= t ? (heardNow-t)/1000000 : UINT32_MAX; };
                    unsigned row = 0;
                    memset(scratch.electionTables.heardPlans,0,sizeof(scratch.electionTables.heardPlans));
                    for (const auto &t : p.air.peers) {
                        if (row >= kgp_bz::HeardRows) break;
                        if (!t.seen || ago(t.seen) >= 60000) continue;
                        const unsigned flags = (t.follower ? kgp_bz::HeardFollowsUs : 0)|(t.belowRssiFloor ? kgp_bz::HeardWeak : 0)|
                            (p.air.master.seen && !memcmp(t.a.sender,p.air.master.a.sender,6) ? kgp_bz::HeardMaster : 0);
                        kgp_bz::heardRow(scratch.electionTables.heardPlans[row++],t.channels,stationPrimaryNow,ago(t.seen),flags,
                            ago(t.lastDataRx),ago(t.lastAckRx),ago(t.lastRequestRx));
                    }
                }
                scratch.electionTables.followerTracks[0] = p.air.followerFrames;
                scratch.electionTables.followerTracks[1] = p.air.followerTracks;
                scratch.electionTables.followerTracks[2] = p.air.followerExpired;
                scratch.electionTables.roleCounter[0] = rx.counter.advances;
                scratch.electionTables.roleCounter[1] = rx.counter.familyAdopted;
                scratch.electionTables.roleCounter[2] = rx.counter.running ? rx.counter.value : 0;
                scratch.electionTables.roleYield[0] = rx.silentYields;
                scratch.electionTables.roleYield[1] = rx.yieldReportsWithdrawn;
                memcpy(scratch.electionTables.roleYield+2,rx.yieldEnds,sizeof(rx.yieldEnds));
                scratch.electionTables.roleBuildEmpty = rx.buildsWithoutTemplate;
                memcpy(scratch.electionTables.role,roleRow,sizeof(scratch.electionTables.role));
                memcpy(scratch.electionTables.roleDurations,rx.durationMs,sizeof(scratch.electionTables.roleDurations));
                memcpy(scratch.electionTables.sets,p.familySets.sets,sizeof(scratch.electionTables.sets));
                memcpy(scratch.electionTables.selfMetric,p.familySets.selfMetric,sizeof(scratch.electionTables.selfMetric));
                memcpy(scratch.electionTables.rootMetric,p.familySets.rootMetric,sizeof(scratch.electionTables.rootMetric));
                scratch.electionTables.afChanges[0] = p.familySets.afChanges;
                scratch.electionTables.afChanges[1] = p.familySets.afChangesActive;
            });
            bins("T2fElectionAcquireMs",scratch.electionTables.acquisition,sizeof(scratch.electionTables.acquisition));
            bins("T2fElectionOffSlot",scratch.electionTables.offSlot,sizeof(scratch.electionTables.offSlot));
            bins("T2fElectionRssiThreshold",scratch.electionTables.threshold,sizeof(scratch.electionTables.threshold));
            bins("T2fRootRole",scratch.electionTables.role,sizeof(scratch.electionTables.role));
            bins("T2fRootRoleMs",scratch.electionTables.roleDurations,sizeof(scratch.electionTables.roleDurations));
            bins("T2fRootRoleExits",scratch.electionTables.roleExits,sizeof(scratch.electionTables.roleExits));
            // Seconds of root TX by the strongest fresh sign of a running family.
            bins("T2fRootRoleHeldBy",scratch.electionTables.roleHeldBy,sizeof(scratch.electionTables.roleHeldBy));
            bins("T2fRootRoleTx",scratch.electionTables.roleFrames,sizeof(scratch.electionTables.roleFrames));
            bins("T2fRootRoleGuards",scratch.electionTables.roleGuards,sizeof(scratch.electionTables.roleGuards));
            number("T2fRootBesideRecovery",scratch.electionTables.roleBesideRecovery);
            number("T2fRootRoleBuildEmpty",scratch.electionTables.roleBuildEmpty);
            number("T2fRootRoleGenerationDeferred",scratch.electionTables.roleGenerationDeferred);
            number("T2fRootRoleYields",scratch.electionTables.roleYields);
            number("T2fRootDeadlinesKept",scratch.electionTables.roleDeadlinesKept);
            bins("T2fRootRoleYield",scratch.electionTables.roleYield,sizeof(scratch.electionTables.roleYield));
            bins("T2fRootRoleSyncGapMs",scratch.electionTables.roleSyncGaps,sizeof(scratch.electionTables.roleSyncGaps));
            number("T2fRootRoleMifCounterProjected",scratch.electionTables.roleMifCounter);
            bins("T2fRootCounter",scratch.electionTables.roleCounter,sizeof(scratch.electionTables.roleCounter));
            bins("T2fFollowerTracks",scratch.electionTables.followerTracks,sizeof(scratch.electionTables.followerTracks));
            bins("T2fHeardPlans",scratch.electionTables.heardPlans,sizeof(scratch.electionTables.heardPlans));
            bins("T2fElectionCandidateRssi",scratch.electionTables.candidateRssi,sizeof(scratch.electionTables.candidateRssi));
            bins("T2fElectionWeakKept",nanWeakKept,sizeof(nanWeakKept));
            number("T2cAnswerGroup",nanAnswerGroup);
            bins("T2fRolelessSync",nanRoleless,sizeof(nanRoleless));
            bins("T2fHeardOn44",nanHeardOn44,sizeof(nanHeardOn44));
            bins("T2fRolelessHeard",nanRolelessHeard,sizeof(nanRolelessHeard));
            bins("T2cXAlone",nanXAlone,sizeof(nanXAlone));
            bins("T2cXRuns",nanXRuns,sizeof(nanXRuns));
            bins("T2cMasterRx",nanMasterRx,sizeof(nanMasterRx));
            bins("T2cReplyBesideAcks",nanReplyBesideAcks,sizeof(nanReplyBesideAcks));
            bins("T2cReturnWhy",nanReturnWhy,sizeof(nanReturnWhy));
            bins("T2cReturnOff",nanReturnOff,sizeof(nanReturnOff));
            bins("T2cReturnSync",nanReturnSync,sizeof(nanReturnSync));
            bins("T2cXEnded",nanX.ended,sizeof(nanX.ended));
            bins("T2cFollowWhy",nanFollowWhy,sizeof(nanFollowWhy));
            bins("T2cXWhy",nanXWhy,sizeof(nanXWhy));
            bins("T2cBulkBegun",nanBulkBegun,sizeof(nanBulkBegun));
            {
                const uint64_t hold[]{nanRouteHold.log.ends,nanRouteHold.log.lifted,nanRouteHold.log.lastHoldUs,
                    nanRouteHold.noted,nanRouteHold.until};
                bins("T2cRouteHold",hold,sizeof(hold));
            }
            number("T2fScanLockWithheld",scratch.electionTables.scanLockWithheld);
            bins("T2fRootReport",scratch.electionTables.rootReport,sizeof(scratch.electionTables.rootReport));
            bins("T2fOutputPeakPerSecond",scratch.electionTables.outputPeak,sizeof(scratch.electionTables.outputPeak));
            bins("T2fDemandTripPaths",scratch.electionTables.demandTripPaths,sizeof(scratch.electionTables.demandTripPaths));
            number("T2fStackCallPeak",scratch.electionTables.stackCallPeak);
            bins("T2fRequestLedger",scratch.electionTables.requestLedger.row,sizeof(scratch.electionTables.requestLedger.row));
            number("T2fRequestLedgerOverflow",scratch.electionTables.requestLedger.overflow);
            bins("T2fFamilySetRole",scratch.electionTables.sets,sizeof(scratch.electionTables.sets));
            bins("T2fFamilySetSelfMetric",scratch.electionTables.selfMetric,sizeof(scratch.electionTables.selfMetric));
            bins("T2fFamilySetRootMetric",scratch.electionTables.rootMetric,sizeof(scratch.electionTables.rootMetric));
            bins("T2fFamilySetAfChanges",scratch.electionTables.afChanges,sizeof(scratch.electionTables.afChanges));
        }
        number("T2fCompletionDispatches",scratch.follower.tx.completionDispatches);
        bins("T2fDataTriesByRate",scratch.follower.tx.tries,sizeof(scratch.follower.tx.tries));
        bins("T2fDataGateWaitUs",scratch.follower.tx.waits,sizeof(scratch.follower.tx.waits));
        number("T2fMasterSwitches",scratch.follower.switches);
        number("T2fMasterLost",scratch.follower.lost[0]+scratch.follower.lost[1]);
        bins("T2fMasterLostCause",scratch.follower.lost,sizeof(scratch.follower.lost));
        number("T2fConfirmDriver",scratch.follower.driver);
        number("T2fConfirmFamilyAgrees",scratch.follower.agrees);
        number("T2fConfirmDespiteFamilyView",scratch.follower.driver-scratch.follower.agrees);
        number("T2fMasterMetric",scratch.follower.masterMetric);
        number("T2fFamilySelfMetric",scratch.follower.selfMetric);
        bins("T2fFirstFollowerReject",trial.firstReject,sizeof(trial.firstReject));
        number("FamilySelfView",scratch.follower.family[0]);
        number("FamilyElectionMissing",scratch.follower.family[1]);
        number("FamilyViewAgrees",scratch.follower.family[2]);
        number("T2fDataQueued",scratch.follower.tx.queued);
        number("T2fDataSent",scratch.follower.tx.sent);
        number("T2fDataAcked",scratch.follower.tx.acked);
        number("T2fDataAirtimeUs",scratch.follower.tx.airtime);
        bins("T2fDataFailed",scratch.follower.tx.failed,sizeof(scratch.follower.tx.failed));
        bins("T2fDataCompleted",scratch.follower.tx.completed,sizeof(scratch.follower.tx.completed));
        bins("T2fDataRetries",scratch.follower.tx.retries,sizeof(scratch.follower.tx.retries));
        bins("T2fDataDropped",scratch.follower.tx.dropped,sizeof(scratch.follower.tx.dropped));
        bins("T2fDataInputForms",scratch.follower.output.forms,sizeof(scratch.follower.output.forms));
}

// Classes and types of the data the family handed us.
__attribute__((noinline)) void ItlIwx::publishDataOutput(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
        bins("T2cDataOutputClasses",scratch.follower.output.classes,sizeof(scratch.follower.output.classes));
        bins("T2cDataOutputLlc",scratch.follower.output.llc.entries,sizeof(scratch.follower.output.llc.entries));
        bins("T2cDataOutputDestinations",scratch.follower.output.destinations,sizeof(scratch.follower.output.destinations));
        // Published here, after the census was copied; before the copy it is always zero.
        bins("T2cDataOutputMdns",scratch.follower.output.mdns,sizeof(scratch.follower.output.mdns));
        bins("T2cDataOutputSizes",scratch.follower.output.sizes,sizeof(scratch.follower.output.sizes));
        number("T2cDataOutputShortLlc",scratch.follower.output.shortLlc);
        number("T2cDataOutputLlcOverflow",scratch.follower.output.llcOverflow);
        bins("T2cDataOutputOtherEtherTypes",scratch.follower.output.other.entries,sizeof(scratch.follower.output.other.entries));
        bins("T2cDataInputEtherTypes",dataInput.deliveredTypes.entries,sizeof(dataInput.deliveredTypes.entries));
        bins("T2cDataOutputTypes",scratch.follower.output.types,sizeof(scratch.follower.output.types));
}

// The coverage trial of a consumed arm: window rejects, relock and reactive budget.
__attribute__((noinline)) void ItlIwx::publishCoverageTrial(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
    if (arm.retired) {
        auto &trial = arm.coverageTrial;
        auto &coverage = trial.coverage;
        uint64_t stamp = arm.lastClock;
        if (arm.live) readExtendedGP2(arm.lastClock,stamp);
        trial.budget.expire(iwx_boot_time_ns()/1000);
        // Each reject property contains root then follower counts.
        for (unsigned i=0; i<unsigned(awdl_session::WindowReject::Count); ++i)
            bins(awdl_session::windowRejectKeys[i],trial.rejects[i],sizeof(trial.rejects[i]));
        number("T2cTripScanSource",unsigned(trial.scanSource));
        number("T2cPauseSource",unsigned(trial.pauseSource));
        number("T2cScanPauses",arm.pause.scans);
        bins("T2cScanCoalesced",arm.pause.coalesced,sizeof(arm.pause.coalesced));
        number("T2cPauseLastUs",arm.pause.lastUs);
        number("T2cPauseCurrentUs",arm.pause.scanning() ? (iwx_boot_time_ns()-arm.pause.since)/1000 : 0);
        number("T2cResumeBlockReason",arm.pause.resumeBlock);
        number("T2cResumeLatencyUs",arm.pause.resumeUs);
        number("T2cQuarantineHits",rx.quarantineHits);
        number("T2cQuarantineUntilNs",rx.quarantineUntil);
        number("T2cLateNotifications",rx.lateNotifs);
        number("T2cLastGuardFailure",unsigned(trial.lastGuard));
        bins("T2aModeAnnounced",trial.announced,sizeof(trial.announced));
        bins("T2aModeCauses",trial.causes,sizeof(trial.causes));
        bins("T2cFollowerAdmission",&trial.follower,sizeof(trial.follower));
        number("T2cShadowDeferred",trial.deferred);
        number("T2cShadowGapStraddles",trial.gapStraddles);
        number("T2cShadowEarlyEnds",trial.earlyEnds);
        awdl_session::Relock lock{};
        awdl_session::RootBeacons beacons{};
        // Boot totals survive replacement of the arm-local coverage trial.
        uint32_t bootstrapReasons[awdl_session::BootstrapReasons]{};
        unsigned retries = 0;
        bool limited = false;
        withPeer([&](auto &p) {
            lock = p.relock;
            beacons = p.rootBeacons;
            memcpy(bootstrapReasons,p.bootstrapReasons,sizeof(bootstrapReasons));
            retries = p.reportRetries;
            limited = p.retryLimited;
        });
        number("T2cExpected44Misses",beacons.expected);
        number("T2cNeutralMisses",beacons.neutral);
        number("T2cConsecutiveMissMax",beacons.maximum);
        number("T2cReportRebootstraps",retries);
        number("T2cReportRetryLimited",limited);
        number("T2cNoBootstrapReason",trial.bootstrapReason);
        bins("T2cBootstrapReasons",bootstrapReasons,sizeof(bootstrapReasons));
        bins("T2cFollowLockRelation",trial.followLockRelation,sizeof(trial.followLockRelation));
        bins("T2cFollowLockTerm",trial.followLockTerms,sizeof(trial.followLockTerms));
        bins("T2cNoBootstrapCounts",trial.bootstrapCounts,sizeof(trial.bootstrapCounts));
        number("T2cRelockGraceMs",awdl_session::relockGraceMs);
        number("T2cRelockSkippedUnannounced",lock.skippedUnannounced);
        number("T2cRelockEntered",lock.entered);
        number("T2cRelockSucceeded",lock.succeeded);
        number("T2cRelockExpired",lock.expired);
        number("T2cRelockRootChanged",lock.rootChanged);
        number("T2cRelockReacquireNs",lock.reacquireNs);
        number("T2cRelockReturnedRoot",lock.returnedRoot);
        number("T2cRelockAwReset",lock.awReset);
        number("T2cRelockFlaps",lock.flaps);
        number("T2cRelockLastMs",lock.lastMs);
        number("T2cDurationTU",awdl_session::durationTU);
        number("T2cSampleGP2",stamp);
        number("T2cIdentityUp",arm.live && coverage.measured(stamp));
        number("T2cFullSeconds",coverage.seconds);
        bins("T2cSecondsUs",coverage.secondsUs,sizeof(coverage.secondsUs));
        number("T2cCoverageUs",coverage.coveredUs(stamp));
        number("T2cCoveragePercent",coverage.coveredUs(stamp)/10000);
        number("T2cTransitions",coverage.written);
        bins("T2cHistory",coverage.history,sizeof(coverage.history));
        number("T2cGapMinUs",coverage.gapMin);
        number("T2cGapMaxUs",coverage.gapMax);
        bins("T2cGapHistogram",coverage.gaps,sizeof(coverage.gaps));
        number("T2cStationRx",trial.station.rx);
        number("T2cStationTx",trial.station.tx);
        number("T2cStationFailed",trial.station.failed);
        number("T2cReactiveUs",trial.budget.us);
        number("T2fReactiveOverrun",trial.budget.overruns);
        number("T2fReactiveOverrunUs",trial.budget.overrunUs);
        number("T2fAnchorRingFull",arm.anchorCount == nitems(arm.anchors));
        number("T2fAnchorRingDropped",arm.anchorRingDropped);
        number("T2cReactivePeakUs",trial.budget.peak);
        number("T2cAckEligiblePerSecond",trial.budget.acks);
        bins("T2cAddressedByKind",trial.kinds,sizeof(trial.kinds));
        number("T2cAddressedOutsideSlot",trial.outside);
        number("T2cAddressedIdentityDown",trial.down);
        number("T2cAddbaRequests",trial.declines.requests);
        number("T2cAddbaResponses",trial.declines.responses);
        number("T2cAddbaSkips",trial.declines.skips);
        bins("T2cAddbaRefusals",trial.declines.refusals,sizeof(trial.declines.refusals));
        number("T2cAddbaSuperseded",trial.declines.superseded);
        number("T2cAddbaCompletions",trial.declines.completed);
        number("T2cDataFrames",trial.frames);
        number("T2cDataBytes",trial.bytes);
        number("T2cDataRetries",trial.retries);
    }
}

// The TX owner, flush statistics and the sync prefix builders.
__attribute__((noinline)) void ItlIwx::publishOwnerAndPrefix(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    auto &arm = activeTx;
    (void)arm;
    number("T2aAttempts",arm.totalAttempts());
    number("T2aReservedUs",arm.reservedUs);
    number("T2aUsedUs",arm.usedUs);
    const auto &flush = arm.owner.flushStats;
    number("T2aFlushLate",flush.late);
    bins("T2aFlushCauses",flush.causes,sizeof(flush.causes));
    bins("T2aFlushLeadUs",flush.leadUs,sizeof(flush.leadUs));
    number("T2aBudgetRefusals",arm.reason == awdl_tx::Trip::Budget);
    if (arm.retired) number("T2aAckReserve1sUs",0);
    else
    number("T2aAckReserve1sUs",awdl_tx::ackLimit*awdl_tx::ackUs);
    number("T2aAddressed",arm.addressed.seen);
    number("T2aControls",arm.controls);
    number("T2aSkipped",arm.skipped);
    number("T2aLate",arm.planner.late+arm.owner.lateSubmissions+arm.finalLate);
    // Keep each role's first failing stage and signed GP2 deltas.
    const auto &follower = arm.planner.followerStats, &root = arm.planner.rootStats;
    bins("T2aFollowerLateCauses",follower.causes,sizeof(follower.causes));
    bins("T2aTickFromOpeningUs",&follower.tickFromOpening,sizeof(follower.tickFromOpening));
    bins("T2aNowFromTickUs",&follower.nowFromTick,sizeof(follower.nowFromTick));
    bins("T2aRootLateCauses",root.causes,sizeof(root.causes));
    bins("T2aRootTickFromOpeningUs",&root.tickFromOpening,sizeof(root.tickFromOpening));
    bins("T2aRootNowFromTickUs",&root.nowFromTick,sizeof(root.nowFromTick));
    bins("T2aAnchors",arm.anchors,arm.anchorCount*sizeof(arm.anchors[0]));
    number("T2aDuplicate",arm.duplicates);
    number("T2aRetiredReplies",arm.stale);
    number("T2aOmitted7",arm.prefix.omitted7);
    // Every successful follower prefix now carries the normalized tree.
    number("T2aOmitted20",0);
    bins("T2aTreeRefusals",arm.prefix.treeRefusals.bins,sizeof(arm.prefix.treeRefusals.bins));
    // Follower prefix evidence is independent of local root builds.
    number("T2aFollowerZeroedSlots",arm.prefix.zeroedSlots);
    number("T2aSlotDisagree",arm.prefix.slotDisagree);
    number("T2aPlanMask44",arm.prefix.planMask44);
    number("T2aSeqMask44",arm.prefix.seqMask44);
    number("T2aAfFamily",arm.prefix.afFamily);
    number("T2aAfRoot",arm.prefix.afRoot);
    number("T2aAfFollowRoot",arm.prefix.afFollowRoot);
    number("T2aLegacyPadNonZero",arm.prefix.legacyPadNonZero);
    bins("T2aLegacyRefusals",arm.prefix.legacyRefusals,sizeof(arm.prefix.legacyRefusals));
    bins("T2aSlotRefusals",arm.prefix.slotRefusals,sizeof(arm.prefix.slotRefusals));
    number("T2aSlotPriorMask",arm.prefix.slotPriorMask);
    number("T2aSlotTarget",arm.prefix.slotTarget);
    bins("T2aPlanChannels",arm.prefix.planChannels,sizeof(arm.prefix.planChannels));
    bins("T2aSeqChannels",arm.prefix.seqChannels,sizeof(arm.prefix.seqChannels));
    bins("T2aRefusedMasterChannel",arm.prefix.refusedMasterChannel,sizeof(arm.prefix.refusedMasterChannel));
    bins("T2aPrefixDetail",arm.prefix.detail,sizeof(arm.prefix.detail));
    bins("T2aPrefixResults",arm.prefix.byResult,sizeof(arm.prefix.byResult));
    // Root content replaced in our own sync copy instead of refused.
    bins("T2aPrefixSanitised",arm.prefix.sanitised,sizeof(arm.prefix.sanitised));
    bins("T2aCompletionStatus",arm.completions,sizeof(arm.completions));
    // Preserve the original row ABI for older ledger readers.
    number("T2aMode",unsigned(arm.mode));
    number("T2aModeSwitches",arm.switches);
    bins("T2aModeLocks",arm.modeLocks,sizeof(arm.modeLocks));
    bins("T2aModeLog",arm.modeLog,sizeof(arm.modeLog));
    number("T2aRootAttempts",arm.rootAttempts);
    number("T2aRootCompletions",arm.rootCompletions);
    number("T2aRootSkips",arm.rootSkips);
    // Address-free first reason the mode owner selected idle.
    number("T2aRootBlockMetric",arm.rootBlocks.metric);
    number("T2aRootBlockAnnounced",arm.rootBlocks.announced);
    number("T2aRootBlockOther",arm.rootBlocks.other);
    number("T2aZeroedSlots",arm.rootPrefix.zeroedSlots);
    number("T2aAnchorGP2",arm.timeline.gp2);
    number("T2aAnchorAW",arm.timeline.aw);
    bins("T2aRoleRows",arm.roleRows,arm.attempts*sizeof(arm.roleRows[0]));
    bins("T2aRootWindows",arm.rootWindows,arm.rootWindowsUsed*sizeof(arm.rootWindows[0]));
    number("T2aRootWindowsRetired",arm.rootWindowsRetired);
    bins("T2aRootPrefix",arm.rootPrefix.bins,sizeof(arm.rootPrefix.bins));
    // Export only the four aggregate root counter decisions.
    bins("T2aRootCounter",arm.rootPrefix.counter,sizeof(arm.rootPrefix.counter));
    bins("T2aBeaconAnchors",arm.beaconAnchors,arm.beaconCount*sizeof(arm.beaconAnchors[0]));
    bins("T2aWindows",arm.rows,arm.attempts*sizeof(arm.rows[0]));
}

// Regulatory worker, channel profile, template summaries and the prediction series.
__attribute__((noinline)) void ItlIwx::publishChannelsAndPrediction(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    mccWorker.publish(number, bins, mccPending, mccRetryAfterLeave);
    if (scratch.countrySeen) number("Country51", scratch.country51);
    bins("Channel207History", scratch.channelHistory, sizeof(scratch.channelHistory));
    // The link's channel and the record of its choices (AwdlLink.hpp): numbers only.
    number("LinkChannel", awdl_link::channel());
    number("LinkChannelWanted", linkChoices.last.wanted);
    number("LinkChannelWhy", linkChoices.last.why);
    number("LinkChannelChoices", linkChoices.count);
    number("LinkChannelChanges", linkChannelChanges);
    number("LinkChannelHeld", linkChannelHeld);
    number("LinkChannelWaits", linkChannelWaits);
    number("LinkChannelTest", linkTest149);
    number("LinkWire", awdl_link::wire());
    number("LinkAlias", awdl_link::alias());
    number("LinkAliasKey", awdlChannels.aliasOffer);
    number("LinkAlias6Key", awdlChannels.alias6Offer);
    number("LinkList149", linkList149);
    number("LinkList149Frames", linkList149Tx);
    number("LinkLow6", awdlChannels.low6);
    number("LinkAliasChanges", linkAliasChanges);
    number("LinkAliasRxFrames", linkAliasRx);
    number("LinkAliasTxFrames", linkAliasTx);
    bins("LinkChannelLog", linkChoices.rows, sizeof(linkChoices.rows));
    if (scratch.channelInfo.seen) {
        number("Channel207Status", scratch.channelInfo.status);
        number("Channel207Count", scratch.channelInfo.count);
        if (scratch.channelInfo.used) bins("Channel207Records", scratch.channelInfo.selected, scratch.channelInfo.used * sizeof(awdl_channels::Record));
    }
    if (scratch.sampled) {
        scratch.profile.publish(number, bins);
        // Snapshot only measured intervals under the same lock as ScanRequests.
        bins("ScanGapsNs", scratch.evidence.scanGapsNs, scratch.evidence.scanGapCount * sizeof(uint64_t));
        bins("T0Templates", scratch.templates, sizeof(scratch.templates));
        bins("T0Sets", &scratch.sets, sizeof(scratch.sets));
        bins("T0PreDeliverySets", &scratch.preDelivery, sizeof(scratch.preDelivery));
    }
    if (scratch.series) {
        if (scratch.sampled) {
            // Publish only the accepted plan prefix and scalar slot witnesses.
            const auto &plan = scratch.series->nativePlan;
            if (plan.observed) {
                bins("T0NativePlan", plan.bytes, plan.size());
                number("T0NativePaddingOmitted", plan.paddingOmitted);
            }
            number("T0Written", scratch.series->written);
            number("T0Locks", scratch.series->locks);
            const uint64_t churn[] = {scratch.series->churn.maximum,scratch.series->churn.bins3};
            bins("T2fLockChurn",churn,sizeof(churn));
            bins("T0LockEnds",scratch.series->lockEnds,sizeof(scratch.series->lockEnds));
            bins("T0LockLifetime",scratch.series->lifetimeBins,sizeof(scratch.series->lifetimeBins));
            bins("T0AnchorsPerPulse",scratch.series->pulseAnchors,sizeof(scratch.series->pulseAnchors));
            // Publish address-free evidence even before acquisition.
            const auto &stats = scratch.series->decode;
            number("T0ConflictStarts", stats.conflicts);
            number("T0LowerRoots", stats.lowerRoots); // Ignored direct-root frames.
            number("T0LowerRootsUndecoded", stats.lowerRootsUndecoded); // Ignored named roots.
            bins("T0DecodeResults", stats.results, sizeof(stats.results));
            bins("T0TLVLengths", stats.lengths, sizeof(stats.lengths));
            bins("T0OpClass44", stats.opclass44, sizeof(stats.opclass44));
            bins("T0SequenceEntries", stats.entryCounts, sizeof(stats.entryCounts));
            bins("T0SequenceStep", stats.steps, sizeof(stats.steps));
            bins("T0HeldRejects", scratch.series->heldRejects, sizeof(scratch.series->heldRejects));
            bins("T0Losses", scratch.series->losses, sizeof(scratch.series->losses));
            bins("T0Series", scratch.series->rows, sizeof(scratch.series->rows));
        }
        IOFree(scratch.series, sizeof(*scratch.series));
        scratch.series = nullptr;
    }
}

// The report evidence ledger.
__attribute__((noinline)) void ItlIwx::publishReportEvidence(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    if (scratch.reports) {
        if (scratch.sampled) {
            // Publish the retry counters from the locked report snapshot.
            bins("T2f41Rate",&scratch.reports->rate41.maximum,sizeof(scratch.reports->rate41.maximum));
            number("T2fSilentWithout46",scratch.reports->silentWithout46);
            bins("T2fConfirmFail",scratch.reports->confirmFail,sizeof(scratch.reports->confirmFail));
            bins("T2fConfirmEarly",scratch.reports->confirmEarly,sizeof(scratch.reports->confirmEarly));
            bins("T2fOpeningAnswered",scratch.reports->openingAnswered,sizeof(scratch.reports->openingAnswered));
            bins("T2fBootstrap41",scratch.reports->bootstrap41,sizeof(scratch.reports->bootstrap41));
            bins("T2fBootstrapBackoffMs",scratch.reports->bootstrapBackoffMs,sizeof(scratch.reports->bootstrapBackoffMs));
            bins("T2fBootstrapRenewals",scratch.reports->bootstrapRenewals,sizeof(scratch.reports->bootstrapRenewals));
            number("T2fQuickRetries",scratch.reports->quickRetries);
            number("T2fQuickPastClose",scratch.reports->quickPastClose);
            bins("T2fWithdrawToAnsweredMs",scratch.reports->withdrawToAnsweredMs,sizeof(scratch.reports->withdrawToAnsweredMs));
            const auto &open = scratch.reports->opening;
            bins("T1ReportOpenGates",open.counts,sizeof(open.counts));
            number("T1ReportLastOpenGate",open.last);
            number("T1ReportLastOpenGateNs",open.lastNs);
            number("T1ReportLastSyncValue",open.syncValue);
            number("T1ReportNo41Episodes",open.episodes);
            number("T1ReportNo41DominantGate",open.dominant);
            number("ReportEnabled", AWDL_T1_REPORT_ONLY);
            number("PlanAdopted", scratch.reports->planAdopted);
            // Separate additions and removals across adopted SETs.
            number("PlanSlotsAdded", scratch.reports->planSlotsAdded);
            number("PlanSlotsRemoved", scratch.reports->planSlotsRemoved);
            number("ReportWritten", scratch.reports->written);
            number("Posted41", scratch.reports->opens);
            number("Posted43", scratch.reports->closes);
            number("Posted46", scratch.reports->withdrawals);
            number("BootstrapLive", scratch.reports->bootstrapLive); // Live self-root witness.
            number("ReannounceLive", scratch.reports->reannounceLive); // Live follower openings.
            number("ReannounceFollowing", scratch.reports->reannounceFollowing);
            bins("ReportGates", scratch.reportGates.counts, sizeof(scratch.reportGates.counts));
            // Publish units and histograms together from the locked snapshot.
            const auto &wake = scratch.reports->wake;
            auto timing = [&](const char *hist, const char *last, const awdl_report::WakeTiming &v) {
                bins(hist, v.bins, sizeof(v.bins));
                number(last, uint64_t(v.lastNs));
            };
            number("OpeningLeadUs", wake.leadNs() / 1000);
            bins("SpinUs", scratch.reportGates.spinUs, sizeof(scratch.reportGates.spinUs));
            timing("OpeningTimer", "LastOpeningTimerNs", wake.timer);
            timing("OpeningEdge", "LastOpeningEdgeNs", wake.edge);
            timing("SharedArm", "LastSharedArmNs", wake.sharedArm);
            timing("PeerClock", "LastPeerClockNs", wake.peerClock);
            timing("RxClock", "LastRxClockNs", wake.rxClock);
            timing("ShadowClock", "LastShadowClockNs", wake.shadowClock);
            bins("OpeningResults", wake.results, sizeof(wake.results));
            number("LastOpeningResult", unsigned(wake.lastResult));
            number("OpeningArmErrors", wake.armErrors);
            bins("ReportGuards", scratch.reportGates.guards, sizeof(scratch.reportGates.guards));
            number("LastOpeningGuard", unsigned(scratch.reportGates.lastGuard));
            number("LastReportGate", unsigned(scratch.reportGates.last));
            number("LastGateRaw", scratch.reportGates.raw);
            bins("DispatchLatency", scratch.reportGates.latency, sizeof(scratch.reportGates.latency));
            number("LastDispatchBound", scratch.reportGates.dispatchBound);
            number("ReportTrips", scratch.reports->trips);
            number("SyncPeriodChanges", scratch.reports->syncPeriodChanges); // Boot total.
            // Boot totals and the cause committed with the last 46.
            number("ReportWithdrawCause", unsigned(scratch.reports->withdrawCause));
            bins("ReportWithdrawCounts", scratch.reports->withdrawCounts, sizeof(scratch.reports->withdrawCounts));
            number("SkippedOpenings", scratch.reports->skippedOpenings);
            number("ReportReason", scratch.reports->reason);
            // Publish independent comparisons, never election addresses.
            number("ReportParent134", scratch.reports->parent134);
            number("ReportRoot151", scratch.reports->root151);
            number("ReportParent151", scratch.reports->parent151);
            number("ReportHops151", scratch.reports->hops151);
            number("ReportCounter151", scratch.reports->counter151);
            number("Counter151Delta", uint64_t(scratch.reports->counter151Delta)); // Signed 64-bit difference.
            number("ReportMetric151", scratch.reports->metric151);
            number("ReportFirst151", scratch.reports->first151);
            number("ReportSyncConsistent", scratch.reports->syncConsistent);
            number("ReportConfirmed", scratch.reports->confirmed);
            number("ReportConfirmedOpenings", scratch.reports->confirmedOpenings);
            number("ReportWithdrawn", scratch.reports->withdrawn);
            number("ReportSampleNs", scratch.reportSample);
            bins("ReportPosts", scratch.reports->posts, sizeof(scratch.reports->posts));
        }
        IOFree(scratch.reports, sizeof(*scratch.reports));
        scratch.reports = nullptr;
    }
}

// The shadow series, peer statistics and the phase samples.
__attribute__((noinline)) void ItlIwx::publishShadowAndSamples(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    const auto &gate = scratch.evidence.gate;
    if (scratch.shadow) {
        if (scratch.sampled) {
            number("T0NativeTargetsWritten", scratch.shadow->targetsWritten);
            bins("T0NativeTargets", scratch.shadow->targets, sizeof(scratch.shadow->targets));
        }
        auto *dict = scratch.sampled ? OSDictionary::withCapacity(10) : nullptr;
        if (dict) {
            auto *parent = dictionary;
            dictionary = dict;
            number("Written", scratch.shadow->written);
            number("PayloadPairs", scratch.shadow->pairs);
            number("Lock", scratch.shadowLock);
            number("Phase", scratch.shadowPhase);
            number("Reject225", awdl_shadow::reject225); // Pinned at build time
            number("NativeEnableObserved", gate.enableObserved);
            bins("Election", &scratch.election, sizeof(scratch.election));
            number("nativeMatch", scratch.shadow->nativeMatch);
            number("nativeMismatch", scratch.shadow->nativeMismatch);
            number("nativeZero", scratch.shadow->nativeZero);
            number("BeaconStride", scratch.shadow->beaconStride);
            number("BeaconIntervalTU", scratch.shadow->beaconIntervalTU);
            bins("StartsBySlot", scratch.shadow->startsBySlot, sizeof(scratch.shadow->startsBySlot));
            uint32_t outcomes[awdl_shadow::Outcomes + 3];
            memcpy(outcomes, scratch.shadow->counts, sizeof(scratch.shadow->counts));
            outcomes[awdl_shadow::Outcomes] = scratch.shadow->coveredMatch;
            outcomes[awdl_shadow::Outcomes+1] = scratch.shadow->coveredMismatch;
            outcomes[awdl_shadow::Outcomes+2] = scratch.shadow->coveredZero;
            bins("Outcomes", outcomes, sizeof(outcomes));
            // Reasons are cumulative, address-free counters.
            bins("IneligibleReasons", scratch.shadow->ineligibleReasons, sizeof(scratch.shadow->ineligibleReasons));
            bins("Windows", scratch.shadow->rows, sizeof(scratch.shadow->rows));
            dictionary = parent;
            dictionary->setObject("T1Shadow", dict);
            dict->release();
        }
        IOFree(scratch.shadow, sizeof(*scratch.shadow));
        scratch.shadow = nullptr;
    }
    bins("TLVPresence", scratch.evidence.tlv, sizeof(scratch.evidence.tlv));
    bins("BreakerTrips", scratch.evidence.trips, sizeof(scratch.evidence.trips));
    bins("TXAttempts", scratch.evidence.tx, sizeof(scratch.evidence.tx));
    bins("RequestHistogram", scratch.evidence.ioctl, sizeof(scratch.evidence.ioctl));
    number("AOutsideZeroPadded", rx.zeroPadded);
    const char *keys[] = {"AOutside", "BOutside", "BInside"};
    for (unsigned i = 0; i < 3; ++i) {
        auto *data = OSData::withBytes(&rx.sample[i], sizeof(rx.sample[i]));
        if (data) { dictionary->setObject(keys[i], data); data->release(); }
    }
}

// Uptime and publication cadence of a consumed arm.
__attribute__((noinline)) void ItlIwx::publishUptime(DiagnosticsDictionary &publication)
{
    auto &rx = privateRx;
    auto &scratch = publication.scratch;
    auto *dictionary = publication.dictionary;
    // Counters go into `d`. A helper that fills a nested dictionary points `d` at it first.
    auto number = [&publication,&dictionary](const char *key, uint64_t value, unsigned bits = 64) {
        publication.number(dictionary,key,value,bits);
    };
    auto bins = [&publication,&dictionary](const char *key, const void *bytes, size_t size) {
        publication.bins(dictionary,key,bytes,size);
    };
    (void)rx; (void)scratch; (void)dictionary; (void)number; (void)bins;
    // Uptime lets the reader age even a registry dictionary that stops changing.
    if (activeTx.retired) {
        auto &state = activeTx.coverageTrial;
        const uint64_t now = iwx_boot_time_ns();
        scratch.publishedAtNs = now;
        number("T2cPublishNs",now);
        number("T2cPublishIntervalMs",state.publishedNs ? (now-state.publishedNs)/1000000 : 0);
        number("T2cPublishAgeMs",0); // Age at sampling. Reader advances it from T2cPublishNs.
        number("T2cLastTickAgeMs",state.lastTickNs ? (now-state.lastTickNs)/1000000 : 0);
        number("T2cTimerErrors",state.timerErrors);
    }
}

// Publish the address-free diagnostics dictionary. The work is split into helpers that each
// keep a small stack frame and never run nested, and every snapshot lives in a heap scratch.
void ItlIwx::rxPublish()
{
    auto *d = OSDictionary::withCapacity(29);
    if (!d) return;
    auto *memory = IOMallocZero(sizeof(PublishScratch));
    if (!memory) {
        // Never fall back to the stack: skip this publication and count it.
        ++publishSkippedNoMemory;
        d->release();
        return;
    }
    auto *scratch = new (memory) PublishScratch;
    DiagnosticsDictionary publication{d,*scratch};
    publishSessionState(publication);

    snapshotPeerState(publication);

    publishDeliveryEvidence(publication);

    publishTemplateCensus(publication);

    publishArmState(publication);
    publishCommandsAndDataInput(publication);
    snapshotFollowerState(publication);
    publishTransportAndBlockAck(publication);
    publishTreeAndPresence(publication);
    publishReportTiming(publication);
    publishElectionAndDataTx(publication);
    publishDataOutput(publication);
    publishCoverageTrial(publication);
    publishOwnerAndPrefix(publication);
    publishChannelsAndPrediction(publication);

    publishReportEvidence(publication);
    publishShadowAndSamples(publication);

    publishUptime(publication);
    publication.number(d,"T2fPublishSkippedNoMemory",publishSkippedNoMemory);
    const auto publishedAtNs = scratch->publishedAtNs;
    scratch->~PublishScratch();
    IOFree(memory,sizeof(PublishScratch));
    const bool published = com.sc_pcitag->setProperty("AWDLPrivateRx", d);
    if (published && activeTx.retired) activeTx.coverageTrial.publishedNs = publishedAtNs;
    d->release();
}
