// SPDX-License-Identifier: GPL-2.0
// The X service, member functions of ItlIwx (state nanX). X is the run in which the driver
// also serves the peer on the station's primary channel, with a link, a station and a
// queue of its own.
// The file holds what RX and the firmware's notes feed into it, the admission check, the
// command of one step and its undo, the transaction of the peer worker, and the ending of
// receive sessions that must not stand across a change of X.
// The peer worker owns commands. RX can withdraw a lease immediately, including while a
// command is asleep. A session's stations are never changed; see
// nan_service::SessionTurnover. Included by ItlIwxBz.inc.
void ItlIwx::nanXPublish()
{
    auto &record = activeTx.coverageTrial.channelSwitch.recovery.record;
    if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_NAN_RESTART",&record,sizeof(record));
    if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_NAN_BA",&nanX.ba,sizeof(nanX.ba));
    if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_NAN_SESSION_TURN",&nanXSessions.log,sizeof(nanXSessions.log));
    if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_NAN_X",&nanX.log,sizeof(nanX.log));
}

void ItlIwx::nanXObserve(const uint8_t *frame, size_t size, uint32_t gp2)
{
    using namespace nan_service;
    // Hear service announcements before the
    // installed-station filter. This does not grant X eligibility.
    if (size>=40 && frame[0]==0xd0 && frame[30]==3 && nanGeneration==com.sc_generation &&
        nanState==kgp_bz::NanRunning && kgp_bz::nanAwdlShape(frame,size)) {
        awdl_air::Beacon heard{};
        if (heard.decode(frame,size,nanOwnData,kgp_bz::AwdlBssid,true)) {
            nanResolve.observe(frame+10,frame+40,size-40,iwx_boot_time_ns()/1000);
            // AirDrop's discovery without group frames (NanAnnounce.hpp).
            nanPeerAnswerHeard(frame+10,frame+40,size-40);
            // Peers' action frames are the clock of the repeat: no peer, no repeat.
            nanOwnAnnounceRepeat();
        }
    }
    if (nanPeerState != kgp_bz::NanPeerAdded || size<40 || frame[0]!=0xd0 ||
        !kgp_bz::peerSame(frame+10,nanPeerAddress,6) || !kgp_bz::nanAwdlShape(frame,size)) return;
    auto &x = nanX;
    awdl_air::Beacon decoded{};
    const auto now = iwx_boot_time_ns()/1000;
    const unsigned primary = awdlStationPrimary();
    // Wake on the second valid offer, even between notes. Disappearing bits close only TX.
    const auto role = nanTimingRole();
    // Only a complete decode can renew
    // either clock or establish a change of primary.
    Offer offer{};
    x.slots44 = 255;
    if (decoded.decode(frame,size,nanOwnData,kgp_bz::AwdlBssid,true) && decoded.a.channelsKnown) {
        // Count only decoded MIFs from the installed peer.
        if (frame[30]==3 && nanGroupPeer(frame+10) && activeTx.live && !activeTx.pause.active()) {
            const auto hostNs = iwx_boot_time_ns();
            // Track the same peer without issuing a MAC command.
            const uint8_t *id=nullptr;
            const auto offerKind=nan_group::service(frame+40,size-40,&id);
            dataInput.groupRx.stream.bind(frame+10,id,offerKind==nan_group::Missing,hostNs/1000);
            dataInput.groupRx.slots.observe(offerKind,hostNs/1000,nanBulk.active(nanBulk.token,hostNs));
        }
        // Sample the wire before any candidate filtering.
        nanPlan.offers.observe(decoded.channels.p+6,primary,now);
        x.slots44 = __builtin_popcount(decoded.a.channelMask);
        ++x.log.phone[role][x.slots44];
        offer.read(primary,decoded.channels.p+6,decoded.sync.p+39,x.running() && x.plan.primary==primary ? x.plan.legacy : 0);
    } else if (KGP_BE200_NAN_FIXED) return;
    offer.mask = nan_return::candidates(primary,offer.mask,llwSocialSlots);
    const auto pendingBefore = x.pending;
    const bool changed = x.observe(role,primary,offer.legacy,offer.mask,gp2,
        gp2+decoded.a.until-uint32_t(decoded.a.target/4)*eaw,now,nanStationAddedNs,offer.full,offer.own);
    if (x.pending==nan_probe::Clock && pendingBefore!=nan_probe::Clock) nanXAt(9,nan_probe::Clock);
    if (x.settling && !x.pendingGrowth()) getMainCommandGate()->commandWakeup(&x.settling);
    if (!nanPeerTaskBusy && (x.pending || changed)) iwx_add_task(&com,systq,&nanPeerTask);
}

void ItlIwx::nanXNote(unsigned id, size_t bytes)
{
    using namespace nan_service;
    auto &x = nanX;
    if (id == kgp_bz::NanClusterNote) {
        x.cancel(nan_probe::Cluster);
        x.seen = 0;
    } else if (id == kgp_bz::NanWindowEndNote) {
        const auto role = nanTimingRole();
        const auto &roleReport = nanTiming.report.role[role];
        const auto hostUs = iwx_boot_time_ns()/1000;
        withPeer([&](auto &) {
            nanPlan.offers.end(returns.active(hostUs) || nan_plan::Demand::recent(hostUs,nanBulk.log.last),
                               awdlStationPrimary());
        });
        x.traffic.sample(hostUs,__atomic_load_n(&fTx5Telemetry[1],__ATOMIC_RELAXED));
        if (roleReport.windows) {
            const auto &lastWindow = roleReport.ends[(roleReport.windows-1)%depth];
            if (x.seen || x.running())
                x.record(SampleNote,nan_probe::Keep,role,hostUs,(lastWindow.flags&Clock) ? uint32_t(lastWindow.gp2) : 0);
            if (lastWindow.flags&Pair) ++x.log.phase[role][lastWindow.tsfPhase%slot/1024];
        }
        if (!bytes) x.cancel(nanXAt(0,nan_probe::Clock));
        // Renew in the note, before the
        // sleeping worker. Recheck both maps and the live role together.
        if (x.running() && !x.pending)
            withPeer([&](auto &p) { x.cancel(nanXCheck(p,iwx_boot_time_ns()/1000)); });
    } else return;
    nanXPublish();
    if (!nanPeerTaskBusy && (x.running() || (nanPeerState==kgp_bz::NanPeerAdded && x.observed)))
        iwx_add_task(&com,systq,&nanPeerTask);
}

nan_probe::Reason ItlIwx::nanXCheck(const awdl_peer::Input &p, uint64_t hostUs)
{
    using namespace nan_service;
    auto &x = nanX;
    const auto role = nanTimingRole();
    const auto primary = awdlStationPrimary();
    if (auto why = nanXStationReady(p,hostUs,primary)) return why;
    const auto *peer = p.air.transmitter(nanPeerAddress);
    if (auto why = nanXPeerReady(p,hostUs,role,primary,peer)) return why;
    Anchor gridAnchor{};
    // Four votes within 512 us, as for the plan's own slots.
    if (auto why = anchor(nanTiming.report,role,hostUs,gridAnchor,4)) {
        if (why==nan_probe::NoAnchor)
            x.detail = nanTiming.report.role[role].rxClock.periods<8 ? FewVotes : Expired;
        if (why==nan_probe::Clock) nanXAt(3,why);
        if (why==nan_probe::Drift) nanXAt(10,why);
        return why;
    }
    uint32_t origin;
    if (auto why = role==Root ? nanXOriginAsRoot(p,hostUs,*peer,gridAnchor,origin) : nanXOriginAsFollower(p,hostUs,*peer,gridAnchor,origin)) return why;
    const auto delta = distance(origin,gridAnchor.opening,cycle);
    if (delta < -1024 || delta > 1024) return nanXAt(11,nan_probe::Drift);
    gridAnchor.opening = origin;
    unsigned track = 0;
    for (unsigned i=0; i<16; ++i) if (peer->channels[i]==primary) track |= 1u<<i;
    if (auto why = x.qualify(gridAnchor,track)) return why;
    // Never borrow a promised slot, even on renewal.
    // A qualified X request also evicts a rearmed busy fill.
    if (!x.running() && nanPlan.nanFill.owns()) {
        nanPlan.nanFill.yieldUntil=hostUs+nan_plan::Shape::quietUs;
        iwx_add_task(&com,systq,&nanPlanTask);
    }
    // X takes its entry only after 6 has left it.
    // The link on 6 stays; its windows leave the schedule
    // first, by the plan worker's one command. X waits for that for twenty
    // seconds by the clock (nanSixTend), then the restart is asked.
    if (!x.running() && nanSixHoldsX(hostUs)) return nan_probe::Plan;
    if (nanRestBusy || !nanPlan.allowX(gridAnchor,role,x.plan)) {
        ++nanPlan.log.xRefused;
        return nan_probe::Plan;
    }
    if (!x.running()) {
        x.stationEpoch = nanStationAddedNs;
        x.role = role;
    }
    return nan_probe::Keep;
}

/* The station's side of the admission: our own link, the last station beacon, the bulk
 * run that asks for X and the state of the device. It first clears what the last check
 * noted. Keep: nothing here stands against X. */
nan_probe::Reason ItlIwx::nanXStationReady(const awdl_peer::Input &p, uint64_t hostUs, unsigned primary)
{
    using namespace nan_service;
    auto &x = nanX;
    // Allow a missed station beacon during a programmed X run.
    const auto beaconLimit = KGP_BE200_NAN_FIXED && x.open ? lifetime : period;
    // Fixed X uses the joined PHY. Do not apply the
    // non-fixed block-cover test or reuse a previous anchor detail.
    using S = StationChecks;
    x.detail=nan_service::None;
    x.common=0;
    x.checks.until=0;
    auto fail=[&](S::Cause why) { return x.checks.fail(why,x.running()); };
    if (!nan_probe::primary(primary)) return fail(S::Primary);
    if (!nanLinkWide) return fail(S::Narrow);
    if (x.log.links<=nan_probe::link) return fail(S::Links);
    if (!nanBeaconUs) return fail(S::NoBeacon);
    if (hostUs<nanBeaconUs) return fail(S::FutureBeacon);
    if (hostUs-nanBeaconUs>=beaconLimit) {
        if (!x.running() && returns.active(hostUs) && returns.log.run==nanBulk.log.run)
            x.checks.missed(hostUs,nanBeaconUs,nanStationAddedNs);
        return fail(S::OldBeacon);
    }
    if (nanBlock.gate.resume) return fail(S::BlockHold);
    if (!returns.active(hostUs) && !(realTimeHeldNow && x.running())) return fail(S::NoBulk);
    if (returns.log.primary!=primary) return fail(S::ReturnChannel);
    if (returns.log.run!=nanBulk.log.run) return fail(S::Run);
    if (hostUs<returns.gate.retry) return fail(S::Retry);
    if (x.open && returns.gate.lost(x,hostUs)) {
        returns.gate.lose(hostUs);
        ++returns.live.losses;
        return nan_probe::Stale;
    }
    x.detail = nan_service::None;
    x.common = 0;
    if (fBzFault || nanGeneration!=com.sc_generation || (com.sc_flags&IWX_FLAG_SHUTDOWN)) return nan_probe::Fault;
    if (nanState!=kgp_bz::NanRunning || nanLinkState!=kgp_bz::NanLinkUp || !activeTx.live ||
        activeTx.pause.active() || !p.unicastGateOpen()) return nan_probe::Stop;
    if (primary!=x.declared) return fail(S::Declared);
    if (!rxHealthy()) return fail(S::Health);
    if (!rxShadowChannel()) return fail(S::Shadow);
    if (!awdlChannels.freshConcurrent44()) return fail(S::Concurrent);
    if (!isset(com.sc_ic.ic_chan_active,primary) || !awdlChannels.direct(primary)) return fail(S::Inactive);
    if (!com.sc_ic.ic_bss || com.sc_ic.ic_bss->ni_chw!=IEEE80211_CHAN_WIDTH_80) return fail(S::Width);
    if (x.offerStation!=nanStationAddedNs) return fail(S::OfferEpoch);
    if (x.running() && x.stationEpoch!=nanStationAddedNs) return fail(S::LiveEpoch);
    return nan_probe::Keep;
}

/* The peer's side: it is the peer the route carries and the one the bulk run names, it
 * was heard lately, and our role is still the one the offer was made in. */
nan_probe::Reason ItlIwx::nanXPeerReady(const awdl_peer::Input &p, uint64_t hostUs, unsigned role, unsigned primary, const awdl_air::Track *peer)
{
    using namespace nan_service;
    auto &x = nanX;
    using S = StationChecks;
    auto fail=[&](S::Cause why) { return x.checks.fail(why,x.running()); };
    if (nanPeerSwap || !nanRouteCarries(nanPeerAddress)) return nan_probe::Peer;
    const auto &recipient = p.dataPeers.peers[nanBulk.token%32];
    if (!nanBulk.token || recipient.token!=nanBulk.token || recipient.generation!=p.generation ||
        !kgp_bz::peerSame(recipient.ta,nanPeerAddress,6)) return nan_probe::Peer;
    const auto peerLimit = x.open ? Service::peerTimeout : fresh;
    if (!peer || !peer->a.channelsKnown || !x.seen || hostUs<x.seen || hostUs-x.seen>=peerLimit ||
        hostUs*1000+999<peer->seen || hostUs-peer->seen/1000>=peerLimit) return nan_probe::Stale;
    if (role!=x.offerRole) return nanXAt(1,nan_probe::Clock);
    // While we receive, our queue holds acknowledgements; the arrival is the load.
    if (!realTimeHeldNow && x.traffic.yieldStation(hostUs,dataQueue.bytes+dataQueue.reservedBytes>1000 || nanRxHeavy(hostUs))) {
        x.detail = StationTraffic;
        return fail(S::Upload);
    }
    if (x.running() && (role!=x.role || x.plan.primary!=primary)) return nanXAt(2,nan_probe::Clock);
    return nan_probe::Keep;
}

/* Where the slot grid begins when we are root: our own timeline, if it is the one the
 * anchor was measured in and the peer names us as its root. */
nan_probe::Reason ItlIwx::nanXOriginAsRoot(const awdl_peer::Input &p, uint64_t hostUs, const awdl_air::Track &peer,
                                           const nan_service::Anchor &gridAnchor, uint32_t &origin)
{
    using namespace nan_service;
    const auto &timeline = activeTx.timeline;
    // Observe only the foreign-root branch
    // of Clock. Repeated checks of one frame cannot extend a spell.
    if (timeline.valid && timeline.gp2==gridAnchor.generation && timeline.aw==gridAnchor.timeline) {
        auto &spells=continuity.spells;
        if (!awdl_air::same(peer.a.root,nanOwnData)) {
            const auto &own=p.familyRoot;
            const bool higher=p.air.outranksSelf(peer.a.metric,peer.a.root,own.selfMetric,own.local);
            const bool eligible=higher && peer.seen>p.air.retiredVoteNs && peer.a.channelMask &&
                !peer.belowRssiFloor && !p.air.declinesMaster(peer,hostUs*1000+999) &&
                (!AWDL_PART_VETO_NEEDS_VOTES || !own.vetoNeedsVotes || peer.streak>=awdl_air::acquireVotes);
            spells.refused(peer.seen,peer.a.metric,own.selfMetric,higher,eligible,
                      continuity.dualToken!=nanBulk.token);
            continuity.dualToken=nanBulk.token;
        } else spells.active=0;
    }
    if (!timeline.valid || timeline.gp2!=gridAnchor.generation || timeline.aw!=gridAnchor.timeline ||
        !awdl_air::same(peer.a.root,nanOwnData)) return nanXAt(4,nan_probe::Clock);
    origin = uint32_t(timeline.gp2)-timeline.aw*slot;
    return nan_probe::Keep;
}

/* Where the slot grid begins when we follow: the predicted timeline of the peer, if the
 * peer is the root itself and the prediction is locked, managed and fresh. */
nan_probe::Reason ItlIwx::nanXOriginAsFollower(const awdl_peer::Input &p, uint64_t hostUs, const awdl_air::Track &peer,
                                               const nan_service::Anchor &gridAnchor, uint32_t &origin)
{
    using namespace nan_service;
    const auto &pred = p.prediction;
    // The first part that fails names the place.
    if (!p.rootProfileValid || pred.anchors!=3 || !pred.airManaged) return nanXAt(12,nanXAt(5,nan_probe::Clock));
    if (pred.series.locks!=gridAnchor.timeline || p.generation!=gridAnchor.generation) return nanXAt(13,nanXAt(5,nan_probe::Clock));
    if (!awdl_air::same(pred.last.sender,nanPeerAddress) ||
        !awdl_air::same(pred.last.sender,pred.last.root) || peer.distance) return nanXAt(14,nanXAt(5,nan_probe::Clock));
    if (hostUs<pred.observedNs/1000 || hostUs-pred.observedNs/1000>=fresh) return nanXAt(15,nanXAt(5,nan_probe::Clock));
    origin = pred.gp2+pred.last.until-uint32_t(pred.last.target/4)*eaw;
    return nan_probe::Keep;
}

/* Before X begins: the second peer's receive sessions go (see
 * kgp_bz::NanSecondPeer). Each is ended as a session of ours is ended, with the deleting
 * frame, by the block-ack service; X tries again and begins once none is left. True: one
 * still stands, X must wait. */
bool ItlIwx::nanSecondSessionsEnd()
{
    auto &baStation = baStations[kgp_bz::NanSecondDataStation-awdl_ba::station];
    if (!baStation.stationOwned) return false;
    bool standing = false;
    for (unsigned tid = 0; tid < 8; ++tid) {
        auto &session = baStation.sessions[tid];
        if (!session.allocationOwned) continue;
        standing = true;
        if (session.retiring) continue;
        nanRxBaRetire(baStation,tid);
        ++nanSecond.log.sessionsEndedForX;
    }
    if (standing) nanSecond.clearForXUntilNs = iwx_boot_time_ns()+kgp_bz::NanSecondPeer::ClearForXNs;
    return standing;
}

/* The link's peer's receive sessions that do not fit the edge are
 * removed at the device now, and the peer is told with the deleting frame (see
 * nan_service::SessionTurnover). 0: none is left. EBUSY: the device could not take the
 * command now, nothing is lost by trying again. Another error: a removal failed. */
int ItlIwx::nanLinkSessionsEnd(nan_service::SessionTurnover::Edge edge)
{
    using Turn = nan_service::SessionTurnover;
    constexpr auto owner = kgp_bz::NanPeerDataStation;
    auto &baStation = baStations[owner-awdl_ba::station];
    if (!baStation.stationOwned) return 0;
    if (privateRx.busy || activeTx.coverageTrial.timing.step) return EBUSY;
    const auto fitting = awdl_ba::Session::mask(owner,Turn::namesXStation(edge));
    const auto began = iwx_boot_time_ns();
    bool tried = false;
    int result = 0;
    for (unsigned tid = 0; tid < 8 && !result; ++tid) {
        auto &session = baStation.sessions[tid];
        if (!session.allocationOwned || session.stations(owner) == fitting) continue;
        tried = true;
        // What the reorder window holds in order is handed on before the session goes.
        nanRxBaRetire(baStation,tid);
        rxBusy(awdl_session::PeerBa);
        result = removeRxBaSession(baStation,tid,true);
        rxBusy(0);
        getMainCommandGate()->commandWakeup(&privateRx.busy);
        if (result == EBUSY) ++nanXSessions.log.notRemoved[edge];
        else if (result) ++nanXSessions.log.failed[edge];
        else {
            ++nanXSessions.log.ended[edge];
            baStation.barRepair[tid] = {};
            nanRxBaOrphan.removedByUs(tid);
        }
    }
    if (tried) nanXSessions.took(edge,(iwx_boot_time_ns()-began)/1000);
    return result;
}

// Whether a session of the link's peer made now is made for the X station too.
bool ItlIwx::nanXStationStands() const
{
    return nanX.running() && !nanX.pending && nanX.log.depth > nan_service::DataStation;
}

int ItlIwx::nanXCommand(unsigned step, bool undo)
{
    using namespace nan_service;
    auto &x = nanX;
    auto &arm = activeTx;
    x.commandSent = false;
    uint8_t bytes[kgp_bz::LinkConfigBytes], data[6];
    auto send = [&](unsigned cmd, unsigned size, unsigned group=IWX_MAC_CONF_GROUP) {
        return iwx_send_cmd_pdu(&com,iwx_cmd_id(cmd,group,0),0,size,bytes,&x.commandSent);
    };
    switch (step) {
    case AddLink:
    case ActivateLink: {
        kgp_bz::nanAddress(com.sc_ic.ic_myaddr,data);
        const auto form = step==AddLink ? (undo?kgp_bz::NanLinkFormRemove:kgp_bz::NanLinkFormAdd) :
                                       (undo?kgp_bz::NanLinkFormInactive:kgp_bz::NanLinkFormActive);
        kgp_bz::nanLinkConfig(bytes,form,data,nan_probe::link,0);
        return send(IWX_LINK_CONFIG_CMD,kgp_bz::LinkConfigBytes);
    }
    case LocalMap:
        if (undo) nan_plan::schedule(nanPlan.log.map,bytes);
        else x.plan.schedule(bytes,nanPlan.log.map);
        // Through the one sender and handler of schedules.
        return nanSixSchedule(bytes,&x.commandSent);
    case Management:
    case DataStation:
        if (step==DataStation && undo) {
            iwx_sta_remove_cmd remove{};
            remove.sta_id = htole32(station);
            return iwx_send_cmd_pdu(&com,iwx_cmd_id(IWX_STA_REMOVE_CMD,IWX_MAC_CONF_GROUP,0),0,sizeof(remove),&remove,&x.commandSent);
        }
        nanDataOwn(data);
        kgp_bz::nanPeerStation(bytes,step==DataStation,nanPeerAddress,false,data);
        if (step==DataStation) kgp_bz::store32(bytes,station);
        // X binds the same authorized peer to PHY 0.
        if (step==DataStation) nanAmpdu.profile.station(bytes,false);
        if (!undo) kgp_bz::store32(bytes+4,(1u<<nan_probe::link)|(step==Management?1u<<kgp_bz::NanLink:0));
        return send(IWX_STA_CONFIG_CMD,kgp_bz::StaConfigBytesV3);
    case PeerMap:
        if (undo) kgp_bz::nanPeerSchedule(bytes); else x.plan.peerSchedule(bytes);
        return send(kgp_bz::NanPeerCommand,kgp_bz::NanPeerBytes);
    case Rates:
        if (undo) return 0; // removed with station
        nanAmpdu.profile.rates(bytes,station,0,false,true,!peerQueue.sizeCap);
        return send(IWX_TLC_MNG_CONFIG_CMD,kgp_bz::TlcBytesV6,IWX_DATA_PATH_GROUP);
    case Queue:
        if (undo) {
            if (x.queue<0 || com.txq[x.queue].queued || !arm.owner.closeX()) return EBUSY;
            const int error = iwx_mld_disable_txq(&com,station,0,&x.commandSent);
            if (!error) {
                owedReports.removed(unsigned(x.queue));
                arm.xTx.qid = x.queue = -1;
            }
            return error;
        }
        peerQueueCommand = true;
        x.queue = iwx_tvqm_enable_txq(&com,0,0,arm.capacity,true,station);
        peerQueueCommand = false;
        return x.queue<0 ? -x.queue : 0;
    }
    return EINVAL;
}

void ItlIwx::nanXService(nan_probe::Reason why)
{
    using namespace nan_service;
    if (!getMainWorkLoop()->inGate()) {
        getMainCommandGate()->runAction([](OSObject *,void *owner,void *arg,void *,void *) -> IOReturn {
            static_cast<ItlIwx *>(owner)->nanXService(*static_cast<Reason *>(arg));
            return kIOReturnSuccess;
        },this,&why);
        return;
    }
    auto &x = nanX;
    x.cancel(why);
    if (why==nan_probe::Peer) x.seen = 0;
    if (nanPeerTaskBusy) return;
    if (why!=nan_probe::Fault && (privateRx.busy || activeTx.coverageTrial.timing.step ||
        nanRxBaLeaving)) return;
    XRun run{com.sc_generation};
    if (!x.running()) {
        if (!nanXStartRun(why,run)) return;
    } else {
        if (!x.pending) x.cancel(nanXCheckNow());
        if (!x.pending) return;
    }
    nanPeerTaskBusy = true;
    nanPeerAbort = false;
    if (x.running() && !x.pending && !x.log.depth && nanSix.owns()) nanXRemoveSix(run);
    nanXBuildUp(run);
    // The X station stands; X opens with no session of the peer lacking
    // it. A session that does not go costs this try of X, not a restart: X is taken down
    // in order below and tried again.
    if (x.running() && !x.pending) {
        if (const int ended = nanLinkSessionsEnd(SessionTurnover::BeforeOpen)) {
            x.busyBeforeOpen = ended==EBUSY;
            x.cancel(run.generation!=com.sc_generation || fBzFault ? nan_probe::Fault : nan_probe::Command);
        }
    }
    if (x.running() && !x.pending) nanXOpen();
    // A step that must wait for the tick has ended the pass itself.
    if (x.running() && x.pending && !nanXDismantle(run)) return;
    nanXPublish();
    nanPeerTaskDone();
    if (!x.running() && ((nanPeerSwap && why!=nan_probe::Peer) || (run.recheck && why==nan_probe::Keep)))
        iwx_add_task(&com,systq,&nanPeerTask);
}

/* The admission check of X for the peer as it stands now. */
nan_probe::Reason ItlIwx::nanXCheckNow()
{
    nan_probe::Reason result = nan_probe::Stop;
    withPeer([&](auto &p) { result = nanXCheck(p,iwx_boot_time_ns()/1000); });
    return result;
}

/* Decides whether a run of X begins in this pass, and marks it begun. False: not now; a
 * refusal is counted and published. */
bool ItlIwx::nanXStartRun(nan_probe::Reason why, XRun &run)
{
    using namespace nan_service;
    auto &x = nanX;
    if (why || peerQueueCommand || iwx_boot_time_ns()/1000<x.retry ||
        (x.log.links && x.log.links<=nan_probe::link) ||
        baStations[station-awdl_ba::station].stationOwned) return false;
    // The peer worker sleeps with the gate released. RX may confirm
    // the wider plan or revoke it. Never extend the original deadline.
    if (x.pendingGrowth() && !nanXAwaitGrowth(run)) return false;
    if (auto blocked = nanXCheckNow()) {
        if (returns.active(iwx_boot_time_ns()/1000)) {
            ++returns.live.refused;
            returns.live.reason = blocked;
        }
        ++x.log.refused[blocked];
        x.record(Refusal,blocked,nanTimingRole(),iwx_boot_time_ns()/1000,0);
        nanXPublish();
        return false;
    }
    // No session of the second peer stands while X changes sessions.
    if (nanSecondSessionsEnd()) return false;
    ++x.log.attempts;
    x.started = true;
    nanXRunStart = iwx_boot_time_ns()/1000;
    return true;
}

/* The peer offered more slots than it has confirmed. Waits, with the gate released, until
 * it confirms or revokes them or the settle time ends. False: the pass must not go on,
 * because this is the workloop's own thread or the state changed during the wait. */
bool ItlIwx::nanXAwaitGrowth(XRun &run)
{
    auto &x = nanX;
    auto &arm = activeTx;
    if (getMainWorkLoop()->onThread()) return false;
    const auto prior = x.observed;
    nanPeerTaskBusy = x.settling = true;
    nanPeerAbort = false;
    ++x.ba.waits;
    const auto end = mach_absolute_time()+x.settleUs*1000ull;
    while (x.pendingGrowth() && !nanPeerAbort && mach_absolute_time()<end)
        if (getMainCommandGate()->commandSleep(&x.settling,end,THREAD_UNINT)!=THREAD_AWAKENED) break;
    x.settling = false;
    x.surviving = 0;
    nanPeerTaskDone();
    if (nanPeerAbort || run.generation!=com.sc_generation || peerQueueCommand ||
        privateRx.busy || arm.coverageTrial.timing.step || nanRxBaLeaving) return false;
    if (x.observed & ~prior) ++x.ba.confirmed;
    return true;
}

/* Before X's first command the link on 6 goes: its windows, its activation, the link. A
 * removal that does not go leaves X unstarted and asks for the restart, as the NAN link's
 * own teardown does. */
void ItlIwx::nanXRemoveSix(XRun &run)
{
    auto &x = nanX;
    NanSixIo io(*this);
    ++nanXAlone[0];
    const bool gone = nanSix.down(io);
    if (run.generation!=com.sc_generation || fBzFault) x.cancel(nan_probe::Fault);
    else if (!gone) {
        ++nanXAlone[1];
        x.cancel(nan_probe::Command);
        nanSixRestart(uint32_t(run.generation));
    }
    if (nanPeerAbort) x.cancel(nan_probe::Stop);
    if (!x.pending) x.cancel(nanXCheckNow());
}

/* Sends the commands that build X up, one step per command, and checks after each that
 * X may still go on. A command of unknown fate asks for the device restart. */
void ItlIwx::nanXBuildUp(XRun &run)
{
    using namespace nan_service;
    auto &x = nanX;
    using R = awdl_switch::Recovery;
    // Station 9 owns a TID 0 queue only in TX arms.
    constexpr unsigned steps = AWDL_PART_NAN_X_QUEUE ? Operations : Queue;
    while (x.running() && !x.pending && x.log.depth<steps) {
        const unsigned step = unsigned(x.log.depth);
        const int error = nanXCommand(step,false);
        if (!x.running()) break;
        if (error) {
            ++x.log.errors[step];
            x.cancel(nan_probe::Command);
            run.recover = (x.commandSent && error==ETIMEDOUT) || (step==Queue && peerQueueUncertain);
            run.cause = step==Queue ? R::XQueue : R::XTimeout;
        } else {
            ++x.log.depth;
            if (step==AddLink) ++x.linkAdds;
        }
        if (run.generation!=com.sc_generation || fBzFault) x.cancel(nan_probe::Fault);
        if (nanPeerAbort) x.cancel(nan_probe::Stop);
        if (!x.pending) x.cancel(nanXCheckNow());
    }
}

/* Opens X for data: binds its transmit queue to the owner and starts the plan's clock at
 * a device time read now. */
void ItlIwx::nanXOpen()
{
    using namespace nan_service;
    auto &x = nanX;
    auto &arm = activeTx;
    uint64_t stamp = 0;
    if (!readExtendedGP2(arm.lastClock,stamp)) x.cancel(nanXAt(6,nan_probe::Clock));
    auto &xQueue = arm.xTx;
    auto &ring = com.txq[x.queue];
    if (!x.pending && (ring.queued || !ring.ring_count || owedReports.reopenAtOwed(x.queue,ring.cur) ||
             !arm.owner.openX(x.queue,station))) {
        x.busyBeforeOpen = ring.queued || !ring.ring_count;
        x.cancel(nan_probe::Command);
    }
    if (!x.pending) {
        xQueue.qid = x.queue;
        xQueue.baseIndex = ring.cur;
        xQueue.previousLength = xQueue.given = 0;
        xQueue.lifetime = ++queueLifetimes;
        memset(xQueue.slots,0,sizeof(xQueue.slots));
        memset(xQueue.positions,0,sizeof(xQueue.positions));
    }
    if (!x.pending) {
        const auto hostUs = iwx_boot_time_ns()/1000;
        x.begin(uint32_t(stamp),hostUs);
        returns.gate.begin(hostUs,uint32_t(stamp));
    }
}

/* Dismantles X, the last step built first. False: a step must wait for the tick; the pass
 * has ended and the worker is released. */
bool ItlIwx::nanXDismantle(XRun &run)
{
    using namespace nan_service;
    auto &x = nanX;
    auto &arm = activeTx;
    uint64_t stamp = 0;
    const bool valid = x.open && x.pending!=nan_probe::Fault && readExtendedGP2(arm.lastClock,stamp);
    x.close(valid,uint32_t(stamp),iwx_boot_time_ns()/1000);
    // No rebind, SSN reuse or DMA release before this queue's last fence.
    if (x.pending!=nan_probe::Fault && (arm.owner.xBusy() ||
        (x.queue>=0 && com.txq[x.queue].queued) || arm.owner.rotationUnproved())) {
        nanPeerTaskDone();
        return false;
    }
    if (!nanXUndoCommands(run)) return false;
    // Never reuse an invalid bit. Re-admit
    // the surviving intersection only after both maps and the queue
    // have been retired. A failed new attempt waits for fresh input.
    if (!run.recover) {
        run.recheck = x.pending==nan_probe::Plan && Plan::paired(x.observed) &&
            (x.hadEpisode || (KGP_BE200_NAN_HEAL && x.detail==Wider));
        nanPlan.nanFill.yieldUntil=iwx_boot_time_ns()/1000+nan_plan::Shape::quietUs;
        nanXRunEnd(iwx_boot_time_ns()/1000);
        x.finish(iwx_boot_time_ns());
        // X has left the device whole; the link on 6 comes back.
        if (run.generation==com.sc_generation && !fBzFault && nanGeneration==com.sc_generation &&
            nanLinkState==kgp_bz::NanLinkUp && !nanSix.owns() && !(com.sc_flags&IWX_FLAG_SHUTDOWN)) {
            ++nanXAlone[2];
            nanSixUp();
            nanXAlone[3]+=nanSix.depth==2;
        }
    } else if (run.generation==com.sc_generation && !(com.sc_flags&IWX_FLAG_SHUTDOWN)) {
        arm.coverageTrial.channelSwitch.recovery.mark(run.cause);
        task_add(systq,&com.init_task);
    }
    return true;
}

/* Undoes the commands of X, last first. False: a session of the peer still stands or a
 * command did not leave the host; depth and reason stay, and the tick comes back. */
bool ItlIwx::nanXUndoCommands(XRun &run)
{
    using namespace nan_service;
    auto &x = nanX;
    using R = awdl_switch::Recovery;
    while (!run.recover && x.log.depth && x.pending!=nan_probe::Fault) {
        const unsigned step = unsigned(x.log.depth-1);
        // The X station does not go from under a session that names it.
        if (step==DataStation) {
            const int error = nanLinkSessionsEnd(SessionTurnover::BeforeEnd);
            if (!x.running() || run.generation!=com.sc_generation || fBzFault) break;
            if (error == EBUSY) {
                // Depth and the pending reason stay; the tick comes back.
                ++x.ba.deferred;
                nanXPublish();
                nanPeerTaskDone();
                return false;
            }
            if (error) {
                run.cause = R::XSessionEnd;
                run.recover = true;
                break;
            }
        }
        const int error = nanXCommand(step,true);
        if (!x.running() || run.generation!=com.sc_generation || fBzFault) break;
        if (error && !x.commandSent) {
            ++x.ba.undoLocal;
            nanXPublish();
            nanPeerTaskDone();
            return false;
        }
        if (error) {
            run.cause = R::XUndo;
            ++x.log.errors[step+Operations];
            run.recover = true;
            break;
        }
        --x.log.depth;
    }
    return true;
}
