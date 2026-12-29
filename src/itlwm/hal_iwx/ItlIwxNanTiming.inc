// SPDX-License-Identifier: GPL-2.0
// Timing and receive taps of the NAN path, member functions of ItlIwx.
// The file holds the role of the AWDL timeline, the taps a received frame of the peer
// passes (timing of action frames, path ingress, return proof, bulk counters) and the
// handler of the firmware's window end note. That handler reads the hardware clock, closes
// the window record and publishes the records as properties of the device.
// Timestamps are delivered independently of link 3.
// Included by ItlIwxBz.inc; the receive path there and in ItlIwxAwdlSession.inc calls the taps.
unsigned ItlIwx::nanTimingRole() const
{
    if (!activeTx.live) return nan_timing::Other;
    return activeTx.mode == awdl_tx::Mode::Root ? nan_timing::Root :
           activeTx.mode == awdl_tx::Mode::Follower ? nan_timing::Follower : nan_timing::Other;
}

void ItlIwx::nanTimingAction(const uint8_t *f, size_t n, const iwx_rx_mpdu_desc &desc)
{
    if (nanGeneration != com.sc_generation || nanState != kgp_bz::NanRunning ||
        !kgp_bz::nanAwdlShape(f,n)) return;
    nan_timing::Rx r{};
    r.hostUs = iwx_boot_time_ns()/1000;
    r.gp2 = le32toh(desc.v3.gp2_on_air_rise);
    // Read the MAC mask at the RX notification version's offset.
    // Wake the worker before decoding or pairing.
    if (nanPlan.hear(r.hostUs)) iwx_add_task(&com,systq,&nanPlanTask);
    r.context = kgp_bz::rxLink(desc) | (kgp_bz::rxPhy(desc)<<4);
    r.macPhy = desc.mac_phy_idx;
    r.sequence = awdl_prediction::u16(f+22)>>4;
    r.phy = awdl_prediction::u32(f+32);
    r.target = awdl_prediction::u32(f+36);
    r.correction = uint32_t(r.phy-r.target);
    awdl_air::Beacon b{};
    if (b.decode(f,n,nanOwnData,kgp_bz::AwdlBssid) && !b.distance) {
        r.direct = 1;
        r.aw = b.a.aw;
        r.countdown = awdl_prediction::u16(b.sync.p+1);
        r.alignment = awdl_prediction::u16(b.sync.p+31);
    }
    const bool overload = le16toh(desc.phy_info)&IWX_RX_MPDU_PHY_TSF_OVERLOAD;
    // Local hardware clocks on 44 only.
    if (!overload) nanPlan.pair(r.hostUs,r.gp2,le64toh(desc.v3.tsf_on_air_rise),r.context);
    nanTiming.receive(nanTimingRole(),r,overload,overload ? 0 : le64toh(desc.v3.tsf_on_air_rise));
}

// Distinguish the receiver's reported channel from the sender's advertised primary.
// Neither alone identifies the RF source. This tap sits at the descriptor boundary, before
// BA and admission. A split MPDU contributes one receipt per hardware subframe.
void ItlIwx::nanPathIngress(const uint8_t *f, unsigned n, bool pad, bool split, const iwx_rx_mpdu_desc &desc)
{
    if (n < 26 || f[0] != 0x88 || memcmp(f+10,nanPeerAddress,6) ||
        memcmp(f+16,kgp_bz::AwdlBssid,6) || nanGeneration != com.sc_generation) return;
    awdl_data::Msdu m{};
    uint32_t flow = 0;
    if (awdl_data::decodeFrame(f,n,pad,privateRx.vif,m,false,split || (f[24]&0x80)) == awdl_data::DecodeError::None &&
        m.ethernet[12] == 0x86 && m.ethernet[13] == 0xdd)
        flow = nan_bulk::ports(f+m.offset,m.length,true);
    withPeer([&](auto &p) {
        const auto *peer = p.dataPeers.observed(f+10,p.generation);
        if (!peer) return;
        const auto host = iwx_boot_time_ns();
        nanPath.signal.select(peer->token);
        nanPath.signal.heardAt(host,desc.v3.energy_a,desc.v3.energy_b);
        if (!nanBulk.active(peer->token,host)) return;
        nanRx.select(nanBulk.log.run);
        nanRx.last = host;
        nanIngress = {&nanRx,nanRx.run,flow && flow == nanBulk.pair};
        nanIngress.note(nan_path::Hardware);
    });
}
// CRC and overrun checks and padding removal precede this tap.
// A phone declaration alone proves nothing about reception on its other primary.
void ItlIwx::nanReturnRx(const uint8_t *f, size_t n, const iwx_rx_mpdu_desc &desc)
{
    const auto host = iwx_boot_time_ns();
    const auto us = host/1000;
    const auto gp2 = le32toh(desc.v3.gp2_on_air_rise);
    // Each check below counts where a frame of the peer stops (nanReturnWhy). Only frames
    // heard on the primary of the bulk run count.
    if (n<24 || !returns.active(us)) return;
    const bool ofPeer = desc.v3.channel==returns.log.primary &&
        kgp_bz::peerSame(f+10,nanPeerAddress,6) && kgp_bz::nanAwdlShape(f,n);
    auto stop = [&](unsigned place) { if (ofPeer) ++nanReturnWhy[place]; };
    stop(0);
    if (!nanX.serving(us)) return stop(1);
    if (nanPeerSwap || nanGeneration!=com.sc_generation) return stop(2);
    if (nanTimingRole()!=nanX.role) return stop(3);
    if (nanX.stationEpoch!=nanStationAddedNs) return stop(4);
    if (awdlStationPrimary()!=nanX.plan.primary) return stop(5);
    if (!nanX.plan.remaining(nanX.clock.at(gp2))) return stop(6);
    auto &row = returns.live;
    const auto *ap = com.sc_ic.ic_bss->ni_bssid;
    if (kgp_bz::peerSame(f+10,ap,6)) {
        if (f[0]==0x80 && n>=36 && kgp_bz::peerSame(f+16,ap,6)) ++row.beacons;
        if ((f[0]==0x88 || f[0]==0x08) && (f[1]&3)==2 &&
            kgp_bz::peerSame(f+4,com.sc_ic.ic_myaddr,6)) ++row.apData;
        return;
    }
    if (!kgp_bz::peerSame(f+10,nanPeerAddress,6) || !kgp_bz::nanAwdlShape(f,n)) return;
    const unsigned i = (gp2-nanX.peerOpening)%nan_service::cycle/nan_service::eaw;
    const bool narrow = !(le32toh(desc.v3.rate_n_flags)&IWX_RATE_MCS_CHAN_WIDTH_MSK);
    const bool action = f[0]==0xd0;
    if (action) {
        awdl_air::Beacon b{};
        // The proof that we hear the peer on the station's primary. The peer sends its
        // sync frames as legacy duplicates over the whole 80 MHz block, so the firmware
        // reports nearly all of them as wide; asking for a narrow one left X without a
        // proof for whole transfers. A duplicate is physically present on our primary: we
        // receive it with the radio on that primary (the caller's check), in an X slot of
        // ours. A primary in the same block as 44 hears the peer's copies from its 44
        // slots too, so the content decides where the peer is: its own slot index must be
        // our X slot, its channel list must name our primary for exactly that slot, and
        // the frame must lie inside the slot. A copy from a 44 slot names 44 there and
        // stops below. So a channel we cannot hear is never advertised.
        // Troubleshooting: transfers at a third of the speed with "proof 0" in every
        // ReturnRX window mean no sync frame passed here; the reader's line "Sync frames
        // of the peer for the proof of X" tells whether the modulation stopped them.
        const bool legacy = rxFramePhy(desc)==awdl_data::Phy::Legacy;
        if (ofPeer) ++nanReturnSync[(narrow ? 0 : 1) + (legacy ? 0 : 2)];
        if (!legacy) return stop(7);
        if (!b.decode(f,n,nanOwnData,kgp_bz::AwdlBssid,true)) return stop(8);
        if (!b.a.channelsKnown) return stop(9);
        if ((uint16_t(b.a.target-4)/4)%16!=i) {
            if (ofPeer) ++nanReturnOff[((uint16_t(b.a.target-4)/4)%16+16-i)%16];
            return stop(10);
        }
        if (b.channels.p[6+2*i]!=nanX.plan.primary) return stop(11);
        if (b.a.until<2048 || b.a.until>awdl_air::slotUs-2048) return stop(12);
    } else {
        awdl_data::Msdu m{};
        if (f[0]!=0x88 || !kgp_bz::nanAwdlToUs(f,n,nanOwnData) ||
            awdl_data::decodeFrame(f,unsigned(n),false,privateRx.vif,m,false,
                (desc.mac_flags2&IWX_RX_MPDU_MFLG2_AMSDU) || (f[24]&0x80))!=awdl_data::DecodeError::None) return stop(13);
    }
    if (!returns.gate.receive(nanX,i,gp2,us,action || narrow)) return stop(14);
    stop(15);
    if (action) {
        ++row.legacy;
        row.legacyMask |= 1u<<i;
    } else {
        ++row.data;
        row.dataMask |= 1u<<i;
        row.narrowData += narrow;
    }
}
void ItlIwx::nanBulkRx(const uint8_t *f, size_t n, const iwx_rx_mpdu_desc &desc)
{
    if ((f[0] != 0xd0 && f[0] != 0x88) || !kgp_bz::peerSame(f+10,nanPeerAddress,6) ||
        nanGeneration != com.sc_generation || !kgp_bz::peerSame(f+16,kgp_bz::AwdlBssid,6)) return;
    const auto flags = le32toh(desc.v3.rate_n_flags);
    const auto bw = (flags & IWX_RATE_MCS_CHAN_WIDTH_MSK) >> IWX_RATE_MCS_CHAN_WIDTH_POS;
    const auto host = iwx_boot_time_ns();
    const auto raw = le32toh(desc.v3.gp2_on_air_rise);
    unsigned channel = 0;
    if (f[0] == 0xd0) {
        awdl_air::Beacon b{};
        if (bw || rxFramePhy(desc) != awdl_data::Phy::Legacy || !kgp_bz::nanAwdlShape(f,n) ||
            !b.decode(f,n,nanOwnData,kgp_bz::AwdlBssid,true) || !b.a.channelsKnown ||
            b.a.until < 2048 || b.a.until > awdl_air::slotUs-2048) return;
        channel = b.channels.p[6+2*((uint16_t(b.a.target-4)/4)%16)];
    } else if (!kgp_bz::nanAwdlToUs(f,n,nanOwnData)) return;
    // Count peer data before the width and bulk filters. Snapshot bulk under the output lock.
    if (f[0]==0x88 && nanPlan.since) withPeer([&](auto &) {
        nanPlanDemand(host/1000,nanPlan.demand.rx(host/1000,unsigned(n)));
    });
    // Count a split QoS MPDU once, before duplicate rejection. The slot comes from the
    // transmitter's clock.
    if (f[0]==0x88 && nanPeerState==kgp_bz::NanPeerAdded && !nanPeerSwap &&
        (!(desc.mac_flags2 & IWX_RX_MPDU_MFLG2_AMSDU) ||
         !(desc.amsdu_info & IWX_RX_MPDU_AMSDU_SUBFRAME_IDX_MASK))) {
        const auto status = le32toh(desc.status);
        const auto station = status & IWX_RX_MPDU_RES_STATUS_SRC_STA_FOUND ?
            (status & IWX_RX_MPDU_RES_STATUS_STA_ID_MSK)>>24 : 0;
        const auto id = (le32toh(desc.reorder_data)&IWX_RX_MPDU_REORDER_BAID_MASK)>>IWX_RX_MPDU_REORDER_BAID_SHIFT;
        const auto &ba = baStations[kgp_bz::NanPeerDataStation-awdl_ba::station];
        const unsigned tid = f[24]&15;
        const bool assigned = tid<8 && ownsRxBaSession(ba,tid) && ba.sessions[tid].published &&
            ba.sessions[tid].routed(id) && ba.sessions[tid].accepts(kgp_bz::NanPeerDataStation,station);
        const unsigned primary = awdlStationPrimary();
        static_assert(nan_bulk::Classes==4,"retry slot classes");
        withPeer([&](auto &p) {
            continuity.receive(nan_bulk::slot(p.air.transmitter(f+10),primary,host,raw,true),
                               f[1]&8,station,assigned);
        });
    }
    if (f[0]==0x88 && bw!=2) return;
    withPeer([&](auto &p) {
        const auto *peer = p.dataPeers.observed(f+10,p.generation);
        if (!peer || !nanBulk.active(peer->token,host)) return;
        const auto primary = unsigned(nanBulk.log.primary);
        if (f[0] == 0xd0) {
            const auto k = nan_bulk::classify(channel,primary);
            if (desc.v3.channel == kgp_bz::nanChannel()) nanBulk.receive(k,&nan_bulk::Rx::legacy44);
            else if (primary && desc.v3.channel == primary) nanBulk.receive(k,&nan_bulk::Rx::legacyX);
        } else {
            const auto k = nan_bulk::slot(p.air.transmitter(f+10),primary,host,raw,true);
            nanBulk.receive(k,&nan_bulk::Rx::wideData);
        }
    });
}

void ItlIwx::nanTimingEnd(const uint8_t *data, size_t bytes)
{
    using namespace nan_timing;
    Window w{};
    const auto now = iwx_boot_time_ns();
    w.hostUs = now/1000;
    w.firmware = com.sc_generation;
    w.start = fNan[kgp_bz::NanStarts];
    w.cluster = fNan[kgp_bz::NanClusterNotes];
    w.mode = activeTx.live ? unsigned(activeTx.mode) : 0;
    w.switches = activeTx.switches;
    if (bytes) { w.band = data[0]; w.flags |= Band; }

    // Same register as rxClock, without its TX failure side effects or
    // dependency on the private RX epoch. Count even an unreadable note.
    uint32_t gp2 = UINT32_MAX;
    if (nanGeneration == com.sc_generation && fBzHardwareOwned && !fBzFault &&
        !fPc1Fault && !fPc1Suspended && !(com.sc_flags&IWX_FLAG_SHUTDOWN) && iwx_nic_lock(&com)) {
        gp2 = iwx_read_prph(&com,0xd02c68);
        iwx_nic_unlock(&com);
        w.readUs = (iwx_boot_time_ns()-now+999)/1000;
        w.gp2 = gp2;
        if (gp2 != UINT32_MAX && w.readUs < awdl_shadow::guard) w.flags |= Clock;
    }
    const auto role = nanTimingRole();
    const auto &local = activeTx.timeline;
    if (role == Root && local.valid) {
        w.generation = local.gp2;
        w.timeline = local.aw;
        if (w.flags&Clock) {
            w.opening = cycleAt(gp2,uint32_t(local.gp2)-local.aw*slot);
            w.flags |= Opening;
        }
    } else if (role == Follower) {
        withPeer([&](const auto &p) {
            const auto &prediction = p.prediction;
            w.generation = p.generation;
            w.timeline = prediction.series.locks;
            // Each condition counts where a follower's opening fails (nanFollowWhy). The
            // master's last frame may be one cycle and 0.15 s old (1.2 s); index 14 counts
            // the openings that a limit of 0.6 s would refuse.
            const auto no = [&](unsigned part, bool failed) { nanFollowWhy[part] += failed; return failed; };
            if (no(0,!(w.flags&Clock)) || no(1,prediction.anchors != 3) || no(2,!prediction.airManaged) || no(3,!p.rootProfileValid) ||
                no(4,!awdl_air::same(prediction.last.sender,prediction.last.root)) || no(5,prediction.last.period != 16 ||
                prediction.last.presence != 4 || prediction.last.entries != 16 || prediction.last.step != 3) ||
                no(6,now < prediction.observedNs || now-prediction.observedNs > 1200000000) ||
                no(7,gp2-prediction.gp2 > 1200000)) return;
            const auto countdown = awdl_prediction::u16(p.syncProfile+1);
            if (no(8,countdown > 64 || !prediction.last.until || countdown*1024u < prediction.last.until)) return;
            ++nanFollowWhy[9];
            nanFollowWhy[14] += now-prediction.observedNs > 600000000 || gp2-prediction.gp2 > 600000;
            const auto correction = countdown*1024u-prediction.last.until;
            w.masterRx = prediction.gp2;
            w.masterAw = prediction.last.aw;
            w.masterCountdown = countdown;
            w.masterCorrection = correction;
            w.opening = cycleAt(gp2,directOrigin(prediction.gp2,prediction.last.aw,countdown,correction));
            w.flags |= Opening;
        });
    }
    nanTiming.end(role,w);
    // Snapshots share the passive meter's cadence.
    if (pci.pa_tag) {
        // Output can arrive outside the workloop. Sample association here.
        const unsigned joined = awdlStationPrimary();
        withPeer([&](auto &p) {
            nanBulk.joined = joined;
            bulkSnapshot = nanBulk.log;
            auto &log = nanPath.log;
            const auto &tracked = p.dataPeers.peers[nanBulk.token%32];
            if (nanBulk.token && tracked.token == nanBulk.token && tracked.heardNs > log.heard)
                log.heard = tracked.heardNs;
            log.depth = dataQueue.depth;
            log.bytes = dataQueue.bytes;
            log.reserved = dataQueue.reservedBytes;
            log.parked = 0;
            for (const auto &area : peerParkedBy) log.parked += area.count;
            log.input = dataInput.depth;
            nanPath.snapshot(nanRx,iwx_boot_time_ns());
            pathSnapshot = log;
        });
        // Take a coherent boot sample outside peerLock.
        nan_intake::Record sample;
        withIntake([&] {
            sample = intake.log;
            // Boot closure counters and bulk gap evidence.
            pauses.log.closed = intake.closed;
        });
        pci.pa_tag->setProperty("KGP_BE200_NAN_PAUSE",&pauses.log,sizeof(pauses.log));
        pci.pa_tag->setProperty("KGP_BE200_NAN_INTAKE",&sample,sizeof(sample));
        pci.pa_tag->setProperty("KGP_BE200_NAN_PATH",&pathSnapshot,sizeof(pathSnapshot));
        // Cumulative counts survive the idle tail.
        // Station ends, replay publications and RX attribution.
        pci.pa_tag->setProperty("KGP_BE200_NAN_REPLAY",&replayLog,sizeof(replayLog));
        if (activeTx.live) continuity.sample(iwx_boot_time_ns());
        pci.pa_tag->setProperty("KGP_BE200_NAN_CONTINUITY",&continuity.log,sizeof(continuity.log));
        withPeer([&](auto &p) {
            auto &spells=continuity.spells;
            spells.sample(iwx_boot_time_ns());
            spells.staleByListen=p.air.staleByListen;
            spells.staleByTime=p.air.staleByTime;
        });
        pci.pa_tag->setProperty("KGP_BE200_NAN_SPELLS",&continuity.spells,sizeof(continuity.spells));
        auto &dup = dataInput.recent.log;
        dup.capacity = dataInput.capacity;
        dup.duplicates = dataInput.reasons[unsigned(awdl_data::RxDrop::Duplicate)];
        dup.full = dataInput.reasons[unsigned(awdl_data::RxDrop::QueueFull)];
        pci.pa_tag->setProperty("KGP_BE200_NAN_DUPLICATES",&dup,sizeof(dup));
        // Same snapshot cadence as the return record.
        pci.pa_tag->setProperty("KGP_BE200_NAN_FIXED_STATS",&returns.fixed.log,sizeof(returns.fixed.log));
        pci.pa_tag->setProperty("KGP_BE200_NAN_RETURN",&returns.log,sizeof(returns.log));
        pci.pa_tag->setProperty("KGP_BE200_NAN_BULK",&bulkSnapshot,sizeof(bulkSnapshot));
        nanBlock.log.now = now/1000;
        pci.pa_tag->setProperty("KGP_BE200_NAN_BLOCK",&nanBlock.log,sizeof(nanBlock.log));
    }
    if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_NAN_TIMING",&nanTiming.report,sizeof(nanTiming.report));
}
