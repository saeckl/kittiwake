// SPDX-License-Identifier: GPL-2.0
// The commands of the channel-6 schedule entry, member functions of ItlIwx and of its
// NanSixIo. The paths are in NanSix.hpp; this file is the driver's side of them: results
// by kind, admission asked again after every sleep, scans and departures drained first,
// one recovery path.
// The link on 6 comes up with the NAN link and goes with it; the worker, a scan and a
// departure change only the schedule. The first fault of a running device asks for its
// restart here (nanSixRestart), and the NAN link's teardown stops at the first child that
// does not go (nanSixUnwind).
// Included by ItlIwxBz.inc.

// The third channel context, on 6 at 20 MHz. The first use adds it, later
// ones name the same channel again. It stays, as the link's does.
int ItlIwx::nanSixContext(bool *published)
{
    auto *sc=&com;
    auto &context=sc->sc_phyctxt[nan_six::context];
    auto *channel=&sc->sc_ic.ic_channels[nan_six::channel];
    if (context.id!=nan_six::context || !IEEE80211_IS_CHAN_2GHZ(channel)) return ENOTSUP;
    auto &cmd=channelContextCommand;
    cmd={};
    cmd.id_and_color=htole32(IWX_FW_CMD_ID_AND_COLOR(context.id,context.color));
    cmd.action=htole32(!fBzSixPhyAdded ? IWX_FW_CTXT_ACTION_ADD : IWX_FW_CTXT_ACTION_MODIFY);
    cmd.ci.band=IWX_PHY_BAND_24;
    cmd.ci.channel=htole32(nan_six::channel);
    cmd.reserved=htole32(kgp_bz::phySecondary(0));
    const int error=iwx_send_cmd_pdu(sc,IWX_PHY_CONTEXT_CMD,0,sizeof(cmd),&cmd,published);
    if (!error) { fBzSixPhyAdded=true; context.channel=channel; sixContextSent=cmd; }
    return error;
}

// The master this station follows names 6 in slot 0 or 8, read now.
bool ItlIwx::nanSixNamed()
{
    bool named=false;
    withPeer([&](const auto &p) {
        named=p.air.master.a.channelsKnown && nan_six::masterNames(p.air.master.channels);
    });
    return named;
}

// Everything that can change while one of our commands sleeps. Only beside a
// station in the block 36 to 48, under a narrow plan with a clock, and never
// beside X, the fill, a scan or a hold. beforeFill: whether it would be
// admitted once the fill has left, which is what makes the fill leave.
// And only while the link on 6 is active and not changing.
// rising: the entry does not stand yet. Then the caller's pass must have
// measured a follower (evidence), and the role and the master are read again
// here. A standing entry keeps three seconds of grace.
bool ItlIwx::nanSixAdmit(uint64_t us, bool beforeFill, bool rising, bool evidence)
{
    auto &plan=nanPlan;
    auto &ic=com.sc_ic;
    const unsigned station=awdlStationPrimary();
    const bool behind=rising ? evidence && nanTimingRole()==nan_timing::Follower && nanSixNamed() :
        us<nanSix.freshUntil;
    return nanSix.depth==2 && !nanSixSetup && plan.since && plan.anchored && plan.log.kind==nan_plan::Shape::Idle && behind &&
        !nanSix.held(us) && !nanX.running() && !nanX.pending && !returns.active(us) &&
        us>=plan.nanFill.yieldUntil && (beforeFill || !plan.nanFill.owns()) &&
        (station==36 || station==40 || station==44 || station==48) && ic.ic_state==IEEE80211_S_RUN &&
        !privateRx.scanCalls && !(com.sc_flags & (IWX_FLAG_SCANNING | IWX_FLAG_BGSCAN | IWX_FLAG_SHUTDOWN)) &&
        isset(ic.ic_chan_active,nan_six::channel) &&
        IEEE80211_IS_CHAN_2GHZ(&ic.ic_channels[nan_six::channel]) &&
        !(ic.ic_channels[nan_six::channel].ic_flags & (IEEE80211_CHAN_PASSIVE | IEEE80211_CHAN_DFS));
}

// The windows the entry would have under the plan as it is, 0 without a narrow plan.
uint32_t ItlIwx::nanSixWould()
{
    const auto &plan=nanPlan;
    if (!plan.since || !plan.anchored || plan.log.kind!=nan_plan::Shape::Idle) return 0;
    return nan_six::windows(uint32_t(plan.log.map),unsigned(plan.log.phase));
}

// evidence: this pass measured a follower's clock and its master names 6.
// A local root, a remembered role and a master with another plan give none.
uint32_t ItlIwx::nanSixWant(uint64_t us, bool evidence)
{
    if (evidence) nanSix.follower(us);
    if (nanPlan.sending || !nanSixAdmit(us,false,!nanSix.standing(),evidence)) return 0;
    return nanSixWould();
}

// Name the standing windows in a schedule another owner is about to send.
uint32_t ItlIwx::nanSixName(uint8_t *schedule)
{
    return nanLinkState==kgp_bz::NanLinkUp ? nan_six::apply(schedule,nanSix.standing()) : 0;
}

// The schedule slot of a reception, 32 without a clock.
unsigned ItlIwx::nanSixSlot(uint32_t gp2)
{
    if (!nanPlan.since || !nanPlan.anchored) return 32;
    return unsigned(nanPlan.clock.at(gp2)%nan_timing::period/nan_timing::slot)%32;
}

ItlIwx::NanSixIo::NanSixIo(ItlIwx &driver, bool measured) : h(driver), started(driver.nanPlan.since), evidence(measured) {}
uint32_t ItlIwx::NanSixIo::generation() { return uint32_t(h.com.sc_generation); }
bool ItlIwx::NanSixIo::fault() { return h.fBzFault!=0; }
uint64_t ItlIwx::NanSixIo::now() { return iwx_boot_time_ns()/1000; }
bool ItlIwx::NanSixIo::onThread() { return h.getMainWorkLoop()->onThread(); }
bool ItlIwx::NanSixIo::live()
{
    return h.nanGeneration==h.com.sc_generation && started==h.nanPlan.since &&
        h.nanLinkState==kgp_bz::NanLinkUp && !h.nanPlan.nanFill.changing;
}
// Read now: the role and the master for a rise, three seconds of grace for
// windows that stand. evidence is the caller's own pass.
bool ItlIwx::NanSixIo::admit()
{
    return live() && !h.nanPlan.sending && h.nanSixAdmit(now(),false,!h.nanSix.standing(),evidence);
}
// The link is added only beside a station in the block 36 to 48 and where
// the regulatory domain lets us listen on 6 without asking.
bool ItlIwx::NanSixIo::eligible()
{
    auto &ic=h.com.sc_ic;
    const unsigned station=h.awdlStationPrimary();
    return (station==36 || station==40 || station==44 || station==48) && ic.ic_state==IEEE80211_S_RUN &&
        isset(ic.ic_chan_active,nan_six::channel) && IEEE80211_IS_CHAN_2GHZ(&ic.ic_channels[nan_six::channel]) &&
        !(ic.ic_channels[nan_six::channel].ic_flags & (IEEE80211_CHAN_PASSIVE | IEEE80211_CHAN_DFS));
}
// The fence of the plan and rest workers, for at most two seconds.
bool ItlIwx::NanSixIo::claim()
{
    if (!h.getMainWorkLoop()->inGate()) return false;
    const auto limit=mach_absolute_time()+2000000000ULL;
    while (h.nanRestBusy && !h.getMainWorkLoop()->onThread() && mach_absolute_time()<limit)
        h.getMainCommandGate()->commandSleep(&h.nanRestBusy,limit,THREAD_UNINT);
    if (h.nanRestBusy) return false;
    return h.nanRestBusy=true;
}
void ItlIwx::NanSixIo::release()
{
    h.nanRestBusy=false;
    h.getMainCommandGate()->commandWakeup(&h.nanRestBusy);
}
// The deferred scan goes back to the replay the private path already has:
// its timer starts it on the work loop's thread, and the request then finds
// the windows gone.
void ItlIwx::NanSixIo::rescan(bool cache)
{
    auto &rx=h.privateRx;
    rx.cacheScan=cache && (!rx.deferredScan || rx.cacheScan);
    rx.deferredScan=true;
    if (h.rxTimer) h.rxTimer->setTimeoutMS(1);
}
// Every schedule command of the driver is sent here, and nowhere else:
// the entry's own (the plan's schedule with these windows) and,
// with `given`, the fill's, the plan's, the link's and X's.
nan_six::Six::Result ItlIwx::NanSixIo::send(nan_six::Six::Command op, uint32_t bits)
{
    using S=nan_six::Six;
    auto &plan=h.nanPlan;
    published=false;
    if (op==S::Phy) error=h.nanSixContext(&published);
    else if (op==S::Map) {
        uint8_t own[kgp_bz::NanScheduleBytes];
        uint8_t *bytes=given;
        uint32_t map=0;
        if (!bytes) {
            bytes=own;
            map=plan.sending ? plan.request : uint32_t(plan.log.map);
            nan_plan::schedule(map,bytes);
            // A map that leaves the entry no room is sent nowhere.
            if (bits && nan_six::apply(bytes,bits)!=bits) { error=ENOSPC; return S::Unsent; }
        }
        error=h.iwx_send_cmd_pdu(&h.com,iwx_cmd_id(kgp_bz::NanScheduleCommand, IWX_MAC_CONF_GROUP, 0),
                                 0,kgp_bz::NanScheduleBytes,bytes,&published);
        if (!given && !error && live()) {
            if (plan.sending) plan.answer(now(),true);
            else if (map!=nan_plan::full) ++plan.log.narrowSent;
        }
    } else {
        uint8_t bytes[kgp_bz::LinkConfigBytes], address[6];
        kgp_bz::nanAddress(h.com.sc_ic.ic_myaddr,address);
        const auto form=op==S::Add ? kgp_bz::NanLinkFormAdd : op==S::Remove ? kgp_bz::NanLinkFormRemove :
            op==S::Activate ? kgp_bz::NanLinkFormActive : kgp_bz::NanLinkFormInactive;
        kgp_bz::nanLinkConfig(bytes,form,address,nan_six::link,nan_six::context);
        error=h.iwx_send_cmd_pdu(&h.com,iwx_cmd_id(IWX_LINK_CONFIG_CMD,IWX_MAC_CONF_GROUP,0),0,sizeof(bytes),bytes,
                                 &published);
    }
    return !error ? S::Acked : published ? S::Unsure : S::Unsent;
}

// The link of a stopped device is retired, with its context.
void ItlIwx::nanSixSettle()
{
    if (nanSix.settle(uint32_t(com.sc_generation))) fBzSixPhyAdded=false;
}
// A proven stop of the device, or a new life of NAN on a new device.
void ItlIwx::nanSixRetire()
{
    nanSix.retire();
    fBzSixPhyAdded=false;
    nanSixSetup=nanSixLeaving=false;
}

// One restart for the first fault of a running device, and for a teardown
// or a deadline that cannot go on. generation: the device the caller began
// on. Work that slept through a reset asks nothing of the new device, and a
// device that is starting or stopping is its starter's or stopper's.
bool ItlIwx::nanSixRestart(uint32_t generation)
{
    auto *sc=&com;
    if (generation!=uint32_t(sc->sc_generation)) return false;
    if (!nanSixRecovery.first(generation,(sc->sc_ic.ic_if.if_flags & IFF_RUNNING)!=0,
                              (sc->sc_flags & IWX_FLAG_SHUTDOWN)!=0)) return false;
    ++nanSix.log.restarts;
    task_add(systq,&sc->init_task);
    return true;
}

// The last two steps of the NAN link's setup: the context on 6, and the link
// on it, added and activated. The caller is the link's task, after its own
// steps, with nanSixSetup set. A refusal leaves NAN as it is without the link.
void ItlIwx::nanSixUp()
{
    NanSixIo io(*this);
    nanSix.up(io);
    if (!nanSix.lived) fBzSixPhyAdded=false;
}

// The NAN link's teardown while the device lives. Everyone who could still
// send must be idle; then the link on 6 goes, then the peer's and the link's
// children, the last added first. Each one is taken off the books when its
// removal is acknowledged. The first that does not go stops the teardown:
// what still stands stays owned, the restart is asked for, and the caller
// keeps the parents. True: nothing of the link is left.
bool ItlIwx::nanSixUnwind()
{
    using R=awdl_switch::Recovery;
    auto *sc=&com;
    const uint32_t generation=uint32_t(sc->sc_generation);
    const auto alive=[&] { return generation==uint32_t(sc->sc_generation) && !fBzFault; };
    const auto stop=[&](unsigned what, int err, int cause) {
        // A reset or a fault during the command: the stopped device is not ours to tidy.
        if (!alive()) return false;
        if (!fNan[kgp_bz::NanLinkStopError])
            fNan[kgp_bz::NanLinkStopError]=(uint64_t(what)<<32) | uint64_t(err<0 ? -err : err);
        ++nanSix.log.teardownStops;
        activeTx.coverageTrial.channelSwitch.recovery.mark(R::Cause(cause));
        nanSixRestart(generation);
        return false;
    };
    const auto gone=[&](unsigned station) {
        struct iwx_sta_remove_cmd cmd={};
        cmd.sta_id=htole32(station);
        return iwx_send_cmd_pdu(sc,iwx_cmd_id(IWX_STA_REMOVE_CMD,IWX_MAC_CONF_GROUP,0),0,sizeof(cmd),&cmd);
    };
    // A second stop does not enter while the first sleeps in a command.
    if (nanSixLeaving) return false;
    struct Fence {
        bool &flag;
        explicit Fence(bool &f) : flag(f) { flag=true; }
        ~Fence() { flag=false; }
    } fence(nanSixLeaving);
    ++fNan[kgp_bz::NanLinkStops];
    if (nanSixSetup || nanSix.changing || nanX.running() || privateRx.busy || nanPeerTaskBusy)
        return stop(500,EBUSY,R::XDrain);
    NanSixIo io(*this);
    if (!nanSix.down(io)) return stop(600+nanSix.depth,EIO,R::StateChange);
    if (!alive()) return false;
    // The second peer, added last, goes first: sessions, then its two stations.
    if (nanSecond.steps) {
        const int err=nanSecondOut();
        if (err || !alive()) return stop(400+kgp_bz::NanSecondDataStation,err,R::PeerRemove);
    }
    unsigned peerSteps=unsigned(fNan[kgp_bz::NanPeerSteps]);
    // The receive sessions on the data station go first.
    if (peerSteps>=5) {
        const int err=nanRxBaOut();
        if (err || !alive()) return stop(400+kgp_bz::NanPeerDataStation,err,R::LinkBa);
    }
    // The queue of the route goes before its station, and not with a frame at the device.
    if (nanRouteQueue>=0) {
        const int err=com.txq[nanRouteQueue].queued ? EBUSY : iwx_mld_disable_txq(sc,kgp_bz::NanPeerDataStation,0);
        if (err && alive() && !fNan[kgp_bz::NanRouteOff]) fNan[kgp_bz::NanRouteOff]=kgp_bz::NanRouteRemoval;
        if (err || !alive()) return stop(300+kgp_bz::NanPeerDataStation,err,R::LinkRoute);
        nanRouteQueue=-1;
        fNan[kgp_bz::NanRouteQueue]=0;
    }
    if (nanPeerQueueStands && peerSteps>=5) {
        const int err=iwx_mld_disable_txq(sc,kgp_bz::NanPeerDataStation,0);
        if (err || !alive()) return stop(200+kgp_bz::NanPeerDataStation,err,R::LinkQueue);
        nanPeerQueueStands=false;
        fNan[kgp_bz::NanPeerQueue]=0;
    }
    // The data station exists from the peer's fifth command on, the management station from the first.
    if (peerSteps>=5) {
        const int err=gone(kgp_bz::NanPeerDataStation);
        if (err || !alive()) return stop(100+kgp_bz::NanPeerDataStation,err,R::PeerRemove);
        fNan[kgp_bz::NanPeerSteps]=peerSteps=4;
    }
    if (peerSteps>=1) {
        const int err=gone(kgp_bz::NanPeerManagementStation);
        if (err || !alive()) return stop(100+kgp_bz::NanPeerManagementStation,err,R::PeerRemove);
        fNan[kgp_bz::NanPeerSteps]=0;
    }
    const unsigned left=nan_six::unwind(unsigned(fNan[kgp_bz::NanLinkSteps]),kgp_bz::NanLinkContext,[&](unsigned back) {
        const int err=nanLinkCommand(back,true);
        if (err || !alive()) { stop(back,err,R::StateChange); return false; }
        fNan[kgp_bz::NanLinkSteps]=back-1;
        return true;
    });
    return left<kgp_bz::NanLinkContext && alive();
}

// Before the access point's first flush the windows leave the schedule; the
// link itself goes in nanStop. 0: they are out. ENXIO: the device was
// stopped meanwhile. EBUSY: they could not be taken out; the restart is asked.
int ItlIwx::nanSixLeave()
{
    const uint32_t generation=uint32_t(com.sc_generation);
    NanSixIo io(*this);
    const int busy=nanSix.scan(io,false,false,EBUSY,ENXIO,false);
    if (!nanSix.lived) fBzSixPhyAdded=false;
    if (busy==EBUSY) nanSixRestart(generation);
    return busy;
}

// Before a scan: the link stays and only its windows leave the schedule.
// Whether c109 scans beside a schedule that names a 2.4 GHz link is not
// known, and a refusal there would be a device fault. 0: the scan may start.
// ENXIO: the device was stopped while the command slept, and the scan was the
// old device's. EBUSY: not now. On the work loop's own thread nothing is
// sent: with mayDefer the request is kept, and the worker replays it.
int ItlIwx::nanSixScan(bool mayDefer, bool cache)
{
    NanSixIo io(*this);
    const int busy=nanSix.scan(io,mayDefer,cache,EBUSY,ENXIO);
    if (!nanSix.lived) fBzSixPhyAdded=false;
    return busy;
}

// Every pass of the plan worker, before anything may keep it from its work,
// and every request of X: the deadlines by the clock, and the deferred scan.
void ItlIwx::nanSixTend()
{
    nanSixSettle();
    NanSixIo io(*this);
    if (nanSix.tend(io.now(),nanX.running() || nanX.pending)) nanSixRestart(io.generation());
    nanSix.replay(io);
}

// Every schedule that is not the entry's own: the fill's, the plan's, the
// link's and X's. Same sender, same handler, same counters.
int ItlIwx::nanSixSchedule(uint8_t *schedule, bool *published)
{
    NanSixIo io(*this);
    io.given=schedule;
    const uint32_t named=nanSixName(schedule);
    const auto result=nanSix.command(io,io.generation(),nan_six::Six::Map,named);
    if (published) *published=io.published;
    return result==nan_six::Six::Stale ? ENXIO : io.error;
}

// The schedule with no entry at all, before the rest takes the link down.
int ItlIwx::nanSixEmpty()
{
    uint8_t empty[kgp_bz::NanScheduleBytes];
    nan_plan::scheduleNone(empty);
    return nanSixSchedule(empty);
}

// In bzFail, for the first fault of a device's life. A fault while the link
// on 6 stands, changes, or left within the last five seconds is laid to it
// and holds it for an hour; the hold outlasts the restart. And the first
// fault of a running device asks for that restart here, once for its
// generation, whether a command waits for the answer or not and whether an
// interrupt follows or not. onX: X ran. Returns whether it was laid to 6.
bool ItlIwx::nanSixFaulted(bool onX)
{
    const uint64_t us=iwx_boot_time_ns()/1000;
    const bool onSix=nanSix.exposed(us);
    if (onSix) nanSix.fault(us);
    // X beside the link on 6: the hold keeps the link away, so X wins.
    if (onSix && onX) ++nanSix.log.besideX;
    nanSixRestart(uint32_t(com.sc_generation));
    return onSix;
}

// NAN's own steps in nanStop, the last added first, after the link has gone.
// The first that does not go stops the removal: it and those before it stay
// on the books, the parents stay (nanStopHeld), and the restart is asked of
// the device the stop began on. False: stopped there, or the device was
// stopped meanwhile; the caller touches nothing more.
bool ItlIwx::nanSixOuter(unsigned steps, uint8_t state, uint32_t began)
{
    auto *sc=&com;
    for (unsigned back=steps; back>=kgp_bz::NanStepBroadcast; --back) {
        const int err=nanCommand(back,true);
        // The device was stopped during the command: the books are a new life's now.
        if (began!=uint32_t(sc->sc_generation)) return false;
        if (err && !fNan[kgp_bz::NanStopError])
            fNan[kgp_bz::NanStopError]=(uint64_t(back)<<32) | uint64_t(err<0 ? -err : err);
        if (fBzFault) {
            // A fault here closes NAN. And the steps stay on the
            // books of the faulted device until its stop; the restart was
            // asked for where the fault was taken.
            ++fNan[kgp_bz::NanFaults];
            fNan[kgp_bz::NanClosed]=1; selfResetBegin(self_reset::NanClosed);
            fNan[kgp_bz::NanSteps]=back;
            nanState=state;
            nanStopHeld=true;
            return false;
        }
        if (err) {
            fNan[kgp_bz::NanSteps]=back;
            nanState=state;
            nanStopHeld=true;
            ++nanSix.log.teardownStops;
            nanSixRestart(began);
            return false;
        }
        fNan[kgp_bz::NanSteps]=back-1;
    }
    return true;
}

// The plan worker's pass, after its plan is chosen: name, move or drop the
// windows with one schedule command. measured: this pass measured a
// follower's clock. waits: the fill must stay away. False: the worker ends
// its pass (a new device, a new life of the plan, or a fault).
bool ItlIwx::nanSixWork(uint64_t us, bool measured, bool &waits)
{
    auto &plan=nanPlan;
    auto &six=nanSix;
    const auto generation=com.sc_generation;
    const auto started=plan.since;
    // Evidence is of this pass only. It evicts the fill, and the pass that
    // names the windows needs it again.
    const bool evidence=measured && nanSixNamed();
    six.account(us,nanSixWould());
    // While a request of the plan is out the windows are left alone: the
    // request's own schedule keeps those 44 does not take.
    const uint32_t want=plan.sending && six.standing() ? six.standing() : nanSixWant(us,evidence);
    // Two entries: the fill leaves first, and stays away while 6 is named.
    waits=six.named() || (!plan.sending && nanSixWould() && nanSixAdmit(us,true,!six.standing(),evidence));
    if (six.due(us,want) && !plan.nanFill.changing) {
        nanRestBusy=true;
        NanSixIo io(*this,evidence);
        six.toggle(io,want);
        nanRestBusy=false;
        getMainCommandGate()->commandWakeup(&nanRestBusy);
        if (generation!=com.sc_generation || started!=plan.since) return false;
        // The restart was asked for where the fault was taken.
        if (fBzFault) { ++fNan[kgp_bz::NanFaults]; return false; }
    }
    nanSixTend(); // the scan that waited for the windows to leave
    return true;
}

// X asks for its entry. While the windows on 6 are named it waits: the
// worker takes them out with its one command. The link itself stays beside
// X. True: X waits. Twenty seconds by the clock, then the restart is asked.
bool ItlIwx::nanSixHoldsX(uint64_t us)
{
    if (!nanSix.named() && !nanSix.changing) return false;
    nanPlan.nanFill.yieldUntil=us+nan_plan::Shape::quietUs;
    iwx_add_task(&com,systq,&nanPlanTask);
    ++nanPlan.log.xRefused;
    if (nanSix.tend(us,true)) nanSixRestart(uint32_t(com.sc_generation));
    return true;
}

// A scan is requested on the work loop's own thread, where nothing can be
// sent. True: no scan starts now; the request is kept with its kind, and the
// worker takes the windows out and hands it to the private path's replay.
bool ItlIwx::nanSixDefer(bool cache)
{
    if (!getMainWorkLoop()->inGate() || !getMainWorkLoop()->onThread() || !nanSixScan(true,cache)) return false;
    iwx_add_task(&com,systq,&nanPlanTask);
    return true;
}
