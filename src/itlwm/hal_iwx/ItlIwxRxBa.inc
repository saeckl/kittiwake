// SPDX-License-Identifier: GPL-2.0
// The peer stations of the AWDL path, member functions of ItlIwx; included by ItlIwx.cpp.
// The file holds four parts: the private peer stations with their receive block-ack
// sessions and reorder windows (the peerStation and rxBa functions), the transmit queue of the data peer's
// station (servicePeerQueue and its helpers), the route through the NAN peer's data station
// with its rate ladder (nanRoute), and block ack towards us on the NAN link (nanRxBa).
// All private peer stations use link 1. All mutations run in the command gate. Only the
// sleepable owner issues commands.
//
// Troubleshooting. A receive that stays at a few megabit: read "Receive sessions by TID".
// "holds 0x00" during a transfer means the sender has no block-ack session with us and
// sends frame by frame; "T2gAddba: declined" and "T2gAddbaFailures" name the refusal.
// "peer sending without a session" counts a sender that still uses a session we ended;
// "told with a deleting frame" is our answer, after which it asks anew. "not sent" beside
// it counts every pass in which that frame was owed and the peer was not on 44 to hear
// it: hundreds are normal, and it is a fault only when "told" stays 0 with sessions stuck.
// A send that stays slow: read "route through the peer's station". "acknowledged" far
// below "frames given" is a poor radio link; "the route's rate" names the rate in words.
namespace {
static_assert(awdl_ba::station != IWX_STATION_ID && awdl_ba::station != IWX_AUX_STA_ID &&
              awdl_ba::station != 3, "private RX station must be disjoint");
}

// Match the on-air transmitter to its installed STA_CONFIG identity.
ItlIwx::BaStation *ItlIwx::peerStationFor(const uint8_t *address)
{
    for (auto &station : baStations)
        if (station.stationOwned && !memcmp(address,station.peer,sizeof(station.peer))) return &station;
    return nullptr;
}

// Firmware release notifications carry the global BAID, independently of the last dialog.
ItlIwx::BaStation *ItlIwx::peerStationOfBaid(unsigned id,unsigned *tid)
{
    if (id >= IWX_MAX_BAID) return nullptr;
    for (auto &station : baStations) {
        if (!station.stationOwned) continue;
        for (unsigned index=0; index<8; ++index) {
            if (!station.sessions[index].routed(id)) continue;
            if (tid) *tid = index;
            return &station;
        }
    }
    return nullptr;
}

// IDs below the private range belong to infrastructure, auxiliary, monitor and broadcast stations.
ItlIwx::BaStation *ItlIwx::unusedPeerStation()
{
    for (auto &station : baStations) {
        if (int(peerStationId(station)) >= int(com.sc_capa_num_stations)) break;
        if (!station.stationOwned) return &station;
    }
    return nullptr;
}

// Bind 802.11 BA history to the data-peer token and the operator arm.
awdl_ba::PeerHealth &ItlIwx::peerBlockAckHealth(uint64_t token)
{
    auto &record = baPeers[token % (sizeof(baPeers)/sizeof(baPeers[0]))];
    if (record.token != token || record.arm != baArmEpoch) {
        if (record.arm == baArmEpoch) record.clear(awdl_ba::GenerationClear,baStats.clears);
        record = {};
        record.token = token;
        record.arm = baArmEpoch;
    }
    return record;
}

// Evaluate the observed peer generation and clock even after station eviction.
void ItlIwx::refreshBlockAckHealth(uint64_t now)
{
    for (auto &health : baPeers) {
        if (!health.failed || health.arm != baArmEpoch) continue;
        withPeer([&](auto &input) {
            const auto &peer = input.dataPeers.peers[health.token % 32];
            if (health.generation != input.generation || peer.token != health.token)
                health.clear(awdl_ba::GenerationClear,baStats.clears);
            else {
                const auto *track = input.air.transmitter(peer.ta);
                if (track && track->clockStart > health.failureNs && track->clockStart <= now)
                    health.clear(awdl_ba::ClockClear,baStats.clears);
                else if (now >= health.failureNs && now-health.failureNs >= 10*awdl_ba::secondNs)
                    health.clear(awdl_ba::TimeoutClear,baStats.clears);
            }
        });
    }
}

// Record the most recent failure and let the fenced BAID REMOVE worker retire this TID.
void ItlIwx::noteRxBaFailure(uint64_t token,unsigned tid, awdl_ba::Fallback cause)
{
    if (!token) return;
    auto &record = peerBlockAckHealth(token);
    record.failureNs = iwx_boot_time_ns();
    withPeer([&](auto &input) { record.generation = input.generation; });
    record.failureMask |= 1u<<cause;
    if (!record.failed || cause == awdl_ba::NoRelease) ++baStats.failed[cause];
    record.failed = true;
    for (auto &station : baStations)
        if (station.arm == activeTx.epoch && station.token == token && tid < 8) station.sessions[tid].retiring = true;
}

// Reorder slots prove a hold. Discards and the delivery FIFO do not.
void ItlIwx::noteRxBaReleaseTime(BaStation &ba,unsigned tid,uint64_t now, bool release, bool closing)
{
    auto &session = ba.sessions[tid];
    if (!session.published) return;
    if (closing && !session.stuck) ++baStats.idleAgreements;
    if (session.releaseSampled) return;
    const auto oldest = session.baid < IWX_MAX_BAID ? baWindows[session.baid].oldestHeld() : 0;
    if (!closing && oldest && now >= oldest && now-oldest >= awdl_ba::secondNs &&
        ba.arm == activeTx.epoch) {
        session.stuck = true;
        noteRxBaFailure(ba.token,tid,awdl_ba::NoRelease);
    } else if (release) {
        const auto start = session.completionNs;
        const auto ms = start && now >= start ? (now-start)/1000000 : 0;
        ++baStats.firstRelease[!start || now < start ? 6 :
            ms < 1 ? 0 : ms < 10 ? 1 : ms < 100 ? 2 : ms < 1000 ? 3 : 5];
        session.releaseSampled = true;
        return;
    } else if (!closing) return;
    ++baStats.firstRelease[4];
    session.releaseSampled = true;
}

// Validate ownership before reusing the private RX_BAID_ALLOCATION_CONFIG_CMD result.
bool ItlIwx::ownsRxBaSession(const BaStation &ba,unsigned tid) const
{
    if (tid >= 8) return false;
    const auto &session = ba.sessions[tid];
    return ba.stationOwned && session.allocationOwned && !session.retiring && session.baid < IWX_MAX_BAID &&
        com.sc_rxba_data[session.baid].baid == IWX_RX_REORDER_DATA_INVALID_BAID &&
        ba.arm == activeTx.epoch && ba.generation == com.sc_generation && ba.reset == fPc1ResetEpoch;
}

// A command whose reply is a structure of its own (replySize bytes)
// gets a reply buffer for it; that payload is copied to reply. The payload length is given
// to replyLen (UINT32_MAX when no reply was kept).
int ItlIwx::sendPeerStationCommand(bool removing,unsigned id, const void *data, unsigned size, bool statusRequired, uint32_t &status,
                   void *reply, unsigned replySize, uint32_t *replyLen, bool *published)
{
    // Validation and timing refusal can precede the send.
    if (published) *published = false;
    iwx_host_cmd cmd{};
    cmd.id = id;
    cmd.flags = IWX_CMD_WANT_RESP;
    cmd.len[0] = size;
    cmd.data[0] = data;
    /* A peer station goes out in the c107 form (v3: a mask of links, sixteen more bytes). */
    uint8_t stationV3[kgp_bz::StaConfigBytesV3];
    if (id == iwx_cmd_id(IWX_STA_CONFIG_CMD,IWX_MAC_CONF_GROUP,0)) {
        if (size != kgp_bz::StaConfigBytesV1) return EINVAL;
        kgp_bz::staConfigV3(static_cast<const uint8_t *>(data),stationV3);
        cmd.len[0] = sizeof(stationV3);
        cmd.data[0] = stationV3;
    }
    cmd.resp_pkt_len = sizeof(iwx_rx_packet)+MAX(unsigned(sizeof(iwx_cmd_response)),replySize);
    if (replyLen) *replyLen = UINT32_MAX;
    const int generation = com.sc_generation;
    const unsigned reset = fPc1ResetEpoch;
    baCommand = &cmd;
    baCommandIndex = -1;
    const int err = sendTimedCommand(awdl_session::PeerBa,id,removing,[&] { return iwx_send_cmd(&com,&cmd); });
    baCommand = nullptr;
    baCommandIndex = -1;
    if (published) *published = cmd.published;
    int result = err;
    const auto *pkt = cmd.resp_pkt;
    if (generation != com.sc_generation || reset != fPc1ResetEpoch) {
        ++baStats.failures[awdl_ba::Generation];
        result = ENXIO;
    } else if (!rxLifetime() || fBzFault) {
        ++baStats.failures[awdl_ba::Lifetime];
        result = ENXIO;
    } else if (!err) {
        if (!pkt) result = EPROTO;
        else if (pkt->hdr.group_id & IWX_CMD_FAILED_MSK) result = EACCES;
        else {
            const auto n = iwx_rx_packet_payload_len(pkt);
            if (replyLen) *replyLen = uint32_t(n);
            status = 0;
            // With the confirmation part a caller with a reply buffer
            // reads any answer that fits it by itself.
            if (AWDL_PART_PEER_QUEUE_CONFIRM_REMOVE && reply && replySize && !statusRequired)
                memcpy(reply,pkt->data,MIN(unsigned(n),replySize));
            else if (n == sizeof(iwx_cmd_response)) {
                auto *resp = reinterpret_cast<const iwx_cmd_response *>(pkt->data);
                status = le32toh(resp->status);
            } else if (reply && replySize && n == replySize && !statusRequired) memcpy(reply,pkt->data,replySize);
            else if (statusRequired || n) result = EPROTO;
        }
        if (result || (!statusRequired && status)) {
            ++baStats.failures[awdl_ba::Status];
            if (!result) result = EACCES;
        }
    }
    iwx_free_resp(&com,&cmd);
    return result;
}

// The peer queue is opened after the data peer's station and removed before it, only in
// the close and only with nothing at the device. One peer queue per arm: a queue that goes
// off or loses its data peer is retired, stays installed and carries nothing until the
// close; a new data peer stays on station 3 for the rest of the arm.
bool ItlIwx::servicePeerQueue()
{
    using PQ = awdl_peerq::State;
    auto &arm = activeTx;
    auto &queue = peerQueue;
    /* No peer queue where the firmware refuses AWDL; data stays on the queue of station 3.
     * Not reached in that case: the service above it returns first. */
    if (bzC107AwdlRefused()) return false;
    if (!AWDL_PART_PEER_QUEUE || armTxPending() || privateRx.busy || !rxLifetime() || fBzFault) return false;
    if (queue.open()) {
        const unsigned slot = queue.station-awdl_ba::station;
        const auto *station = slot < nitems(baStations) ? &baStations[slot] : nullptr;
        const bool present = station && station->stationOwned && station->removal == awdl_ba::Evict::None &&
            station->generation == com.sc_generation && station->reset == fPc1ResetEpoch;
        // Retired, not removed: no command in the middle of the arm. It is used again when
        // its own station is the data peer again. A queue that carries nothing may be set
        // aside for the data peer's own.
        if (queue.follow(present,present ? station->token : 0)) return switchPeerQueue();
        // The rate configuration is sent only with its part.
        const bool wide = arm.coverageTrial.channelSwitch.width.sends(true);
        // The rate question is asked once, of a queue that is quiet, and between transfers
        // only, of a peer that is here.
        const uint64_t trialNow = iwx_boot_time_ns();
        if (queue.rateTrialDue(trialNow) && arm.live && !arm.pause.active() && arm.coverageTrial.coverage.up &&
            !privateRx.windowsRetired && !arm.owner.drainSinceNs && present &&
            queue.rateTrialBetween(trialNow,MAX(station->lastQueuedNs,station->lastDataNs),station->heardNs,station->queued))
            return askPeerQueueRate(wide);
        if (!AWDL_PART_PEER_QUEUE_RATE_CONFIG || !queue.configDue(wide) || !arm.coverageTrial.coverage.up || privateRx.windowsRetired || arm.owner.drainSinceNs)
            return false;
        // The station is bound to link 1, the link of station 3 and of our frames, by its
        // STA_CONFIG; the configuration goes only to such a present station of the live arm,
        // after its queue exists. The chain our frames leave on, the width of the context as
        // it is now, and the longest MPDU the peer receives.
        unsigned mpduCode = 0;
        withPeer([&](auto &input) {
            if (const auto *track = input.air.heardTrack(queue.peer,iwx_boot_time_ns())) mpduCode = track->rate.caps.mpduCode;
        });
        const unsigned antennas = iwx_fw_valid_tx_ant(&com);
        const awdl_peerq::RateConfig config(queue.station,antennas & -antennas & 3,wide,mpduCode);
        rxBusy(awdl_session::PeerBa);
        peerQueueCommand = true;
        uint32_t status = UINT32_MAX;
        const unsigned command = iwx_cmd_id(IWX_TLC_MNG_CONFIG_CMD,IWX_DATA_PATH_GROUP,0);
        const int err = sendPeerStationCommand(false,command,config.bytes,sizeof(config.bytes),false,status);
        peerQueueCommand = false;
        if (err) queue.commandFailed(command,awdl_peerq::Rates,err,status);
        queue.configAnswered(!err,wide);
        rxBusy(0);
        getMainCommandGate()->commandWakeup(&privateRx.busy);
        return true;
    }
    if (!queue.havePeer) return false;
    // The data peer's queue set aside earlier comes back before any opening.
    if (switchPeerQueue()) return true;
    auto *station = peerStationFor(queue.dataPeer);
    const bool ready = station && station->stationOwned && station->arm == arm.epoch &&
        station->removal == awdl_ba::Evict::None && station->generation == com.sc_generation &&
        station->reset == fPc1ResetEpoch;
    // An opening that only waits for demand is counted once a data peer.
    if (!queue.demanded() && queue.wantsOpen(ready,ready ? station->token : 0,AWDL_PART_PEER_QUEUE,false)) queue.holdForDemand();
    if (!queue.wantsOpen(ready,ready ? station->token : 0) || !arm.live || arm.pause.active() || arm.qid < 0 ||
        !arm.coverageTrial.coverage.up || privateRx.windowsRetired || arm.owner.drainSinceNs) return false;
    const unsigned id = peerStationId(*station);
    const auto generation = com.sc_generation;
    const auto reset = fPc1ResetEpoch;
    rxBusy(awdl_session::PeerBa);
    peerQueueCommand = true;
    int q = -EIO;
    sendTimedCommand(awdl_session::PeerBa,iwx_cmd_id(IWX_SCD_QUEUE_CONFIG_CMD,IWX_DATA_PATH_GROUP,0),false,[&] {
        q = iwx_tvqm_enable_txq(&com,awdl_peerq::dataTid,0,arm.capacity,true,id);
        return q < 0 ? -q : 0;
    });
    peerQueueCommand = false;
    rxBusy(0);
    getMainCommandGate()->commandWakeup(&privateRx.busy);
    if (q < 0) {
        // Refused for certain (-EACCES: the device marked the ADD failed; -EINVAL:
        // not asked): the ring is freed and station TX untouched. Failed before the command
        // (no memory, a ring still held): nothing reached the device. Either way data stays
        // on the queue of station 3 and the peer queue is off for the boot. An ADD that
        // ended uncertain kept its ring and closed admission; the device is restarted so
        // that nothing stays blocked.
        const bool uncertain = peerQueueUncertain;
        peerQueueUncertain = false;
        const bool refused = !uncertain && (q == -EINVAL || q == -EACCES);
        // The ADD returns no status word of its own.
        queue.commandFailed(iwx_cmd_id(IWX_SCD_QUEUE_CONFIG_CMD,IWX_DATA_PATH_GROUP,0),awdl_peerq::Add,q,UINT32_MAX);
        ++queue.counts[refused ? PQ::OpenRefused : PQ::OpenFailed];
        // Beside another queue a refusal, or an ADD that never
        // reached the device, leaves the other queues in service: this peer stays on
        // station 3 while a queue of the arm is installed, and is not tried again. An ADD
        // that ended uncertain is no refusal: the device holds a ring the driver cannot
        // account for, so the existing restart follows and no further queue opens this boot.
        if (queue.asideCount() && !uncertain) {
            queue.refusePeer(queue.dataPeer);
            return true;
        }
        if (queue.asideCount()) queue.perPeerOff = true;
        queue.closeForBoot(refused ? awdl_peerq::QueueRefused : awdl_peerq::QueueFailed);
        if (uncertain) restartDeviceForPeerQueue();
        return true;
    }
    if (generation != com.sc_generation || reset != fPc1ResetEpoch || !rxLifetime()) return true;
    auto &ring = com.txq[q];
    auto &record = arm.peerTx;
    record.qid = q;
    record.baseIndex = ring.cur;
    record.previousLength = record.given = 0;
    record.lifetime = ++queueLifetimes;
    memset(record.slots,0,sizeof(record.slots));
    memset(record.positions,0,sizeof(record.positions));
    queue.opened(q,id,station->token,station->peer);
    if (queue.asideCount()) ++queue.perPeer[PQ::OpenedBeside];
    // A report still owed at the position this lifetime starts at: no frame here, the queue
    // goes again, and this station gets no further opening.
    const bool atOwed = owedReports.reopenAtOwed(unsigned(q),unsigned(ring.cur));
    if (atOwed) {
        ++queue.counts[PQ::ReopenAtOwed];
        queue.refusedToken = station->token;
    }
    // The queue stays until the close and carries nothing.
    if (atOwed || !arm.owner.openPeer(unsigned(q),id)) queue.retire(false);
    return true;
}

// TXPATH_FLUSH for the peer station and TID 0 before its queue is
// removed, as a station's queues are flushed before they go. Nothing of the queue is at the
// device when it is sent. Returns whether the answer names this queue with both read
// positions at the producer and nothing queued.
bool ItlIwx::flushPeerQueue()
{
    auto &queue = peerQueue;
    const auto &ring = com.txq[activeTx.peerTx.qid];
    iwx_tx_path_flush_cmd flush{};
    flush.sta_id = htole32(queue.station);
    flush.tid_mask = htole16(1u<<awdl_peerq::dataTid);
    iwx_host_cmd cmd{};
    cmd.id = IWX_TXPATH_FLUSH;
    cmd.flags = IWX_CMD_WANT_RESP;
    cmd.len[0] = sizeof(flush);
    cmd.data[0] = &flush;
    cmd.resp_pkt_len = sizeof(iwx_rx_packet)+sizeof(iwx_tx_path_flush_cmd_rsp);
    const auto generation = com.sc_generation;
    const auto reset = fPc1ResetEpoch;
    baCommand = &cmd;
    baCommandIndex = -1;
    peerQueueCommand = true;
    const int err = sendTimedCommand(awdl_session::PeerBa,IWX_TXPATH_FLUSH,true,[&] { return iwx_send_cmd(&com,&cmd); });
    peerQueueCommand = false;
    baCommand = nullptr;
    baCommandIndex = -1;
    const auto *pkt = cmd.resp_pkt;
    queue.lastReplyLen = pkt ? uint32_t(iwx_rx_packet_payload_len(pkt)) : UINT32_MAX;
    const bool answered = !err && generation == com.sc_generation && reset == fPc1ResetEpoch && rxLifetime() &&
        !fBzFault && pkt && !(pkt->hdr.group_id & IWX_CMD_FAILED_MSK) &&
        iwx_rx_packet_payload_len(pkt) == sizeof(iwx_tx_path_flush_cmd_rsp);
    bool empty = false;
    if (answered) {
        const auto *reply = reinterpret_cast<const iwx_tx_path_flush_cmd_rsp *>(pkt->data);
        const auto &q = reply->queues[0];
        empty = queue.flushProves(true,le16toh(reply->num_flushed_queues),
                               ring.ring_count ? le16toh(reply->sta_id) : UINT32_MAX,le16toh(q.tid),le16toh(q.queue_num),
                               le16toh(q.read_before_flush),le16toh(q.read_after_flush),uint16_t(ring.cur),
                               unsigned(ring.queued));
    } else {
        queue.flushProves(false,0,0,0,0,0,0,0,0);
        if (err) queue.commandFailed(IWX_TXPATH_FLUSH,awdl_peerq::Flush,err,UINT32_MAX);
    }
    iwx_free_resp(&com,&cmd);
    return empty;
}

// Only with nothing of the peer queue at the device. Data falls back to the queue of
// station 3 at once; a report still owed by the queue stays recorded for its id.
// It goes only in the close with the session removed, as the queue of station 3 does, and
// only after a flush proved the queue empty. A queue not proved empty is left to the device
// stop, which the existing restart brings.
int ItlIwx::removePeerQueue()
{
    auto &arm = activeTx;
    auto &queue = peerQueue;
    if (!queue.open() || arm.peerTx.qid < 0) return 0;
    // Or in the arm to make room, with no session at the device.
    const bool evicting = peerQueueEvicting && !privateRx.closing;
    if (evicting ? privateRx.session != 0 : !awdl_peerq::State::removable(privateRx.closing,privateRx.session)) return EBUSY;
    queue.retire();
    // After a refused removal the next try waits a second; after the last one
    // the device restart that was asked ends the queue.
    const auto now = iwx_boot_time_ns();
    if (queue.removeFailures >= awdl_peerq::removeTries || queue.removeWaits(now)) return EAGAIN;
    if (armTxPending() || !arm.owner.closePeer()) return EBUSY;
    const auto generation = com.sc_generation;
    const auto reset = fPc1ResetEpoch;
    iwx_scd_queue_cfg_cmd command{};
    command.operation = htole32(IWX_SCD_QUEUE_REMOVE);
    command.u.remove.sta_mask = htole32(1u<<queue.station);
    command.u.remove.tid = htole32(awdl_peerq::dataTid);
    uint32_t status = UINT32_MAX;
    const bool busy = privateRx.busy;
    if (!busy) rxBusy(awdl_session::PeerBa);
    const bool empty = flushPeerQueue();
    // The device names no queue for the station: the queue is gone, by a REMOVE whose
    // answer we did not accept or by the device itself. Nothing is sent and nothing restarts.
    const auto gone = [&] {
        ++queue.removedByAnswer;
        owedReports.removed(unsigned(arm.peerTx.qid));
        arm.peerTx.qid = -1;
        queue.closed(true);
        settleParkedPackets(-1,false); // Of every area.
    };
    if (!empty && queue.goneByAnswer()) {
        if (!busy) {
            rxBusy(0);
            getMainCommandGate()->commandWakeup(&privateRx.busy);
        }
        gone();
        return 0;
    }
    if (!empty) {
        if (!busy) {
            rxBusy(0);
            getMainCommandGate()->commandWakeup(&privateRx.busy);
        }
        // In the arm a queue not proved empty just stays.
        if (evicting) return EAGAIN;
        ++queue.leftForStop;
        queue.closeForBoot(awdl_peerq::QueueFailed);
        if (generation == com.sc_generation && reset == fPc1ResetEpoch && !fBzFault) {
            queue.removeFailures = awdl_peerq::removeTries; // Nothing is sent again before the stop.
            restartDeviceForPeerQueue();
        }
        return EAGAIN;
    }
    peerQueueCommand = true;
    const unsigned id = iwx_cmd_id(IWX_SCD_QUEUE_CONFIG_CMD,IWX_DATA_PATH_GROUP,0);
    // The REMOVE answers with no payload or with the queue
    // configuration reply; with that reply it is accepted only without failure flags.
    static_assert(sizeof(iwx_tx_queue_cfg_rsp) == 8, "TX_QUEUE_CFG_RSP_API_S_VER_2");
    iwx_tx_queue_cfg_rsp reply{};
    uint32_t replyLen = UINT32_MAX;
    // The answer is kept as it came. Accepted as read: no payload, or the reply with a
    // zero second word. Any other payload, and an answer too long to be kept, leaves the
    // outcome to the device: one more flush at once. No queue named there: removed. The
    // queue still named and empty: refused, tried again later. Neither: nothing is known.
    uint8_t answer[64]{};
    int err = sendPeerStationCommand(true,id,&command,sizeof(command),false,status,answer,sizeof(answer),&replyLen);
    queue.lastReplyLen = replyLen;
    bool confirmed = false;
    if (err == EPROTO || (!err && !awdl_peerq::State::removeAccepted(answer,replyLen))) {
        queue.noteRemoveReply(answer,replyLen,privateRx.vif,queue.peer,com.sc_ic.ic_myaddr,privateRx.ap);
        memcpy(&reply,answer,sizeof(reply));
        status = le16toh(reply.flags);
        const bool stillEmpty = flushPeerQueue();
        confirmed = queue.goneByAnswer();
        err = confirmed ? 0 : stillEmpty ? EACCES : EPROTO;
    }
    peerQueueCommand = false;
    if (!busy) {
        rxBusy(0);
        getMainCommandGate()->commandWakeup(&privateRx.busy);
    }
    // Every failed removal is counted by whether the queue carried a frame,
    // and published with its error and status word.
    if (err) {
        queue.removeFailed();
        queue.commandFailed(id,awdl_peerq::Remove,err,status);
    }
    // In the arm a failed removal restarts nothing and closes nothing:
    // the queue stays as it is for the close, which removes it by its own rules.
    if (err && evicting) {
        ++queue.counts[awdl_peerq::State::RemoveFailed];
        return err;
    }
    if (err == ENXIO) {
        // The device went, and its stop ends the queue. If it is still the same device and
        // no fault is on its way, the private path ended under the queue: restart it, so
        // that the stop does follow.
        if (generation == com.sc_generation && reset == fPc1ResetEpoch && !fBzFault) {
            queue.removeFailures = awdl_peerq::removeTries; // Nothing is sent again before the stop.
            restartDeviceForPeerQueue();
        }
        return err;
    }
    if (err == EPROTO) {
        // A reply that cannot be read leaves the outcome open: the
        // removal is not sent again, and the queue is left to the device stop.
        ++queue.leftForStop;
        queue.closeForBoot(awdl_peerq::QueueFailed);
        if (generation == com.sc_generation && reset == fPc1ResetEpoch && !fBzFault) {
            queue.removeFailures = awdl_peerq::removeTries;
            restartDeviceForPeerQueue();
        }
        return err;
    }
    if (err) {
        if (queue.removeRefused(now)) restartDeviceForPeerQueue();
        return err;
    }
    if (confirmed) ++queue.removedByAnswer;
    owedReports.removed(unsigned(arm.peerTx.qid));
    arm.peerTx.qid = -1;
    queue.closed(true);
    settleParkedPackets(-1,false); // Of every area.
    return 0;
}

// Nothing of the current peer queue is reserved, at the device or
// kept for a frame of it, and its ring stands empty at its producer.
bool ItlIwx::peerQueueIsQuiet()
{
    auto &arm = activeTx;
    if (armTxPending() || arm.owner.peerBusy() || peerParkedCount() || arm.owner.drainSinceNs) return false;
    if (arm.peerTx.qid < 0) return true;
    const auto &ring = com.txq[arm.peerTx.qid];
    return ring.ring_count && !ring.queued &&
        unsigned(ring.cur) == (arm.peerTx.baseIndex+arm.peerTx.given)%getTxQueueSize() &&
        unsigned(ring.tail) == (unsigned(ring.cur) & (ring.ring_count-1));
}

// The data peer is not the current queue's peer. The current queue
// stays installed and is set aside with its state and its ring record; the data peer's own
// queue comes back if it has one, else the next pass opens one by the ADD. No command is
// sent here and nothing is removed. Only with the current queue quiet, so no frame, hold
// or flush of one queue ever meets the state of another.
bool ItlIwx::switchPeerQueue()
{
    using PQ = awdl_peerq::State;
    auto &arm = activeTx;
    auto &queue = peerQueue;
    const auto step = queue.switchFor();
    if (step == PQ::Stay || !arm.live || arm.pause.active() || privateRx.windowsRetired || !peerQueueIsQuiet()) return false;
    if (step == PQ::OpenBeside || step == PQ::Evict) {
        // Only when the opening can follow: the data peer's station is in service.
        const auto *station = peerStationFor(queue.dataPeer);
        if (!station || !station->stationOwned || station->arm != arm.epoch || station->removal != awdl_ba::Evict::None ||
            station->generation != com.sc_generation || station->reset != fPc1ResetEpoch || !station->token ||
            station->token == queue.refusedToken) return false;
    }
    // Every place is used: one is freed first; the opening follows
    // on later passes as for any queue beside.
    if (step == PQ::Evict) return evictIdlePeerQueue();
    if (queue.open()) {
        if (queue.freeAside() < 0 || !arm.owner.closePeer()) return false;
        const int place = queue.setAside(completionProof);
        arm.peerAside[place] = arm.peerTx;
        arm.peerTx.qid = -1;
    }
    if (step == PQ::TakeBack) {
        const int from = queue.asideFor(queue.dataPeer);
        arm.peerTx = arm.peerAside[from];
        arm.peerAside[from].qid = -1;
        queue.takeBack(from,completionProof);
        // Retired until the worker's step finds its station in service for the data peer.
        if (!arm.owner.openPeer(unsigned(queue.qid),queue.station)) queue.retire(false);
    }
    return true;
}

// With every place of the arm used, the queue set aside longest
// unused is removed to make room for the data peer. The two removals in the middle of an
// arm that met a device fault came with a session up or starting and
// with no flush before. This one keeps the conditions of the close, which has not failed:
// no session at the device and none pending, the worker marked busy for the whole of it so
// that none is asked, nothing of any queue at the device, the flush first and the removal
// only of a queue its answer proves empty. A removal that fails or cannot be read leaves
// the queue installed and carrying nothing, restarts nothing and ends the removals in the
// arm for the boot; the data peer stays on station 3.
bool ItlIwx::evictIdlePeerQueue()
{
    auto &arm = activeTx;
    auto &queue = peerQueue;
    auto &rx = privateRx;
    const auto &cover = arm.coverageTrial.coverage;
    if (!AWDL_PART_PEER_QUEUE_EVICT_IDLE || rx.session || rx.closing || rx.busy || cover.up || cover.pending || cover.probe ||
        !rxLifetime() || fBzFault) return false;
    const int victim = queue.evictVictim();
    if (victim < 0 || !queue.open() || queue.freeAside() < 0 || !arm.owner.closePeer()) return false;
    // The victim becomes the current queue, so the flush, its answer and the removal are its own.
    const int place = queue.setAside(completionProof);
    arm.peerAside[place] = arm.peerTx;
    arm.peerTx = arm.peerAside[victim];
    arm.peerAside[victim].qid = -1;
    queue.takeBack(victim,completionProof);
    arm.owner.openPeer(unsigned(queue.qid),queue.station);
    rxBusy(awdl_session::PeerBa);
    peerQueueEvicting = true;
    const int err = removePeerQueue();
    peerQueueEvicting = false;
    rxBusy(0);
    getMainCommandGate()->commandWakeup(&rx.busy);
    queue.evictEnded(!err && !queue.open(),&completionProof);
    return true;
}

// The rate configuration for the station of the current peer queue, asked once a boot as
// a question. The answer is recorded as it came: the
// device's failed mark, the length of the answer and its first word. Nothing follows it:
// no removal, no closing, no restart, and the data path does not read it.
bool ItlIwx::askPeerQueueRate(bool wide)
{
    auto &queue = peerQueue;
    if (!AWDL_PART_PEER_QUEUE_RATE_TRIAL || !queue.open() || privateRx.busy || armTxPending()) return false;
    awdl_data::RxRates caps{};
    withPeer([&](auto &input) {
        if (const auto *track = input.air.heardTrack(queue.peer,iwx_boot_time_ns())) caps = track->rate.caps;
    });
    // Without the peer's fields there is nothing to state: the
    // question waits until the peer is heard with them.
    if (AWDL_PART_PEER_RATE_CAPS && !caps.vht && !caps.ht) { queue.rateWaits(); return false; }
    const unsigned antennas = iwx_fw_valid_tx_ant(&com);
    // Every valid chain with the configuration from the peer's fields.
    const unsigned chains = AWDL_PART_PEER_RATE_CAPS ? antennas & 3 : antennas & -antennas & 3;
    rxBusy(awdl_session::PeerBa);
    peerQueueCommand = true;
    uint32_t status = UINT32_MAX, word = 0, replyLen = UINT32_MAX;
    int err = 0;
    // A command sleeps: the next one goes only to the queue and station the first went to.
    const unsigned asked = queue.station;
    const auto still = [&] { return queue.open() && queue.station == asked; };
    bool interrupted = false;
    // The link is stated again with the AWDL BSSID, in the form of
    // its binding to the channel context (a modification that names no field to apply) and
    // with the one address field the link configuration has for a BSSID the driver gives.
    // On hardware the device's own block acknowledgement request carried a zero third
    // address. A refusal ends the question: no station, no rate configuration.
    if (AWDL_PART_LINK_STATES_BSSID) {
        iwx_link_config_cmd link{};
        link.mac_id = link.link_id = htole32(awdl_ba::link);
        link.phy_id = htole32(activeTx.coverageTrial.channelSwitch.linked ? 1 : 0);
        link.action = htole32(IWX_FW_CTXT_ACTION_MODIFY);
        memcpy(link.local_link_addr,privateRx.address,6);
        link.active = htole32(1);
        memcpy(link.ibss_bssid_addr,activeTx.bssid,6);
        const unsigned stating = iwx_cmd_id(IWX_LINK_CONFIG_CMD,IWX_MAC_CONF_GROUP,0);
        err = sendPeerStationCommand(false,stating,&link,sizeof(link),false,status);
        queue.linkStated(err);
        if (err) queue.commandFailed(stating,awdl_peerq::Link,err,status);
        else if (!still()) { err = ENXIO; interrupted = true; }
    }
    // The station is stated again in full, as Linux states an
    // access point's at association: with the peer's A-MPDU parameters. Its addresses,
    // link and type are those it was created with. A refusal ends the question.
    if (AWDL_PART_PEER_STATION_CAPS) {
        const awdl_peerq::StationParams params(caps,(chains&3) == 3);
        iwx_sta_cfg_cmd cmd{};
        cmd.sta_id = htole32(queue.station);
        cmd.link_id = htole32(awdl_ba::link);
        cmd.station_type = htole32(IWX_STATION_TYPE_PEER);
        memcpy(cmd.peer_link_address,queue.peer,6);
        memcpy(cmd.peer_mld_address,queue.peer,6);
        cmd.mimo = htole32(params.mimo);
        cmd.tx_ampdu_spacing = htole32(params.spacing);
        cmd.tx_ampdu_max_size = htole32(params.maxSize);
        cmd.sp_length = htole32(params.spLength);
        const unsigned stating = iwx_cmd_id(IWX_STA_CONFIG_CMD,IWX_MAC_CONF_GROUP,0);
        if (!err) {
            status = UINT32_MAX;
            err = sendPeerStationCommand(false,stating,&cmd,sizeof(cmd),false,status);
            queue.stationStated(err,params);
            if (err) queue.commandFailed(stating,awdl_peerq::Station,err,status);
        }
    }
    const unsigned command = iwx_cmd_id(IWX_TLC_MNG_CONFIG_CMD,IWX_DATA_PATH_GROUP,0);
    if (!err && !still()) { err = ENXIO; interrupted = true; }
    if (!err) {
        queue.rateTrialBegins(); // A rate note may come before the answer.
        // First at 20 MHz, then at the width the context sends at.
        if (AWDL_PART_PEER_RATE_CAPS && AWDL_PART_PEER_RATE_WIDTH_UPDATE && wide && caps.vht) {
            const awdl_peerq::RateConfig first(queue.station,chains,false,caps);
            status = UINT32_MAX;
            err = sendPeerStationCommand(false,command,first.bytes,sizeof(first.bytes),false,status,&word,sizeof(word),&replyLen);
            queue.rateSent(first,true,err);
            if (!err && !still()) { err = ENXIO; interrupted = true; }
        }
        if (!err) {
            const awdl_peerq::RateConfig config = AWDL_PART_PEER_RATE_CAPS ?
                awdl_peerq::RateConfig(queue.station,chains,wide,caps) :
                awdl_peerq::RateConfig(queue.station,chains,wide,caps.mpduCode);
            status = UINT32_MAX;
            word = 0;
            replyLen = UINT32_MAX;
            err = sendPeerStationCommand(false,command,config.bytes,sizeof(config.bytes),false,status,&word,sizeof(word),&replyLen);
            queue.rateSent(config,false,err);
        }
        if (err) queue.commandFailed(command,awdl_peerq::Rates,err,status);
    }
    peerQueueCommand = false;
    // Read means a packet of the device was copied: its length is that
    // of an answer and not of the empty buffer.
    // A queue change during the commands leaves the question due.
    if (interrupted) queue.rateTrialInterrupted();
    else queue.rateTrialAnswered(err,err == EACCES,replyLen,word,replyLen <= awdl_peerq::State::answerMax);
    rxBusy(0);
    getMainCommandGate()->commandWakeup(&privateRx.busy);
    return true;
}

// The peer queue on this station is removed, in the close: the
// current one, or one set aside, which becomes the current one first so that the flush,
// its answer and the removal are its own.
int ItlIwx::removePeerQueueOnStation(unsigned station)
{
    auto &arm = activeTx;
    auto &queue = peerQueue;
    if (queue.open() && queue.station == station) return removePeerQueue();
    const int from = queue.asideOn(station);
    if (from < 0) return 0;
    if (!awdl_peerq::State::removable(privateRx.closing,privateRx.session)) return EBUSY;
    if (queue.open()) {
        if (armTxPending() || queue.freeAside() < 0 || !arm.owner.closePeer()) return EBUSY;
        releaseParkedPackets();
        const int place = queue.setAside(completionProof);
        arm.peerAside[place] = arm.peerTx;
        arm.peerTx.qid = -1;
    }
    arm.peerTx = arm.peerAside[from];
    arm.peerAside[from].qid = -1;
    queue.takeBack(from,completionProof);
    arm.owner.openPeer(unsigned(queue.qid),queue.station);
    return removePeerQueue();
}

// An ADD of the peer queue that ended uncertain, a removal refused on every
// try, or a removal that lost the private path: the existing device restart ends the
// queue, frees what was retained and reopens admission. Asked once per cause; the peer
// queue is off for the boot afterwards, so it cannot ask again.
void ItlIwx::restartDeviceForPeerQueue()
{
    if (resetScheduled || (com.sc_flags & IWX_FLAG_SHUTDOWN)) return;
    activeTx.coverageTrial.channelSwitch.recovery.mark(awdl_switch::Recovery::PeerQueue);
    ++peerQueue.counts[awdl_peerq::State::RestartAsked];
    countDeviceReset(Other);
    rxRestartDevice();
}

// The device stopped: the peer queue and every report it owed went with it.
void ItlIwx::forgetPeerQueues()
{
    activeTx.owner.dropPeer();
    activeTx.peerTx.qid = -1;
    // And every queue set aside.
    for (auto &aside : activeTx.peerAside) aside.qid = -1;
    peerQueue.closedAll();
    settleParkedPackets(-1,false); // Of every area.
    owedReports.deviceRestarted();
}

// The device reports the longest A-MSDU of the data peer's station and the TIDs it enables.
void ItlIwx::notePeerQueueRate(const struct iwx_tlc_update_notif &notif)
{
    // The layout of the configuration is asserted against the driver's structure in ItlIwx.cpp.
    auto &queue = peerQueue;
    if (!AWDL_PART_PEER_QUEUE || !queue.open() || notif.sta_id != queue.station) return;
    queue.note(le32toh(notif.flags) & IWX_TLC_NOTIF_FLAG_AMSDU,le32toh(notif.amsdu_size),le32toh(notif.amsdu_enabled),
            le32toh(notif.flags) & IWX_TLC_NOTIF_FLAG_RATE,le32toh(notif.rate));
}

void ItlIwx::forgetPeerStations()
{
    for (auto &ba : baStations) {
        if (!ba.stationOwned) continue;
        for (unsigned tid=0; tid<8; ++tid) {
            const auto &session = ba.sessions[tid];
            if (!session.allocationOwned) continue;
            if (session.published && !session.delbaSent) ++baSkipped[2];
            noteRxBaReleaseTime(ba,tid,iwx_boot_time_ns(),false,true);
            if (session.baid < IWX_MAX_BAID)
                baWindows[session.baid].clear(freeRxBaFrame);
        }
        withPeer([&](auto &p) { p.dataPeers.ownStation(ba.token,false); });
        ++baEvictions[unsigned(awdl_ba::Evict::Firmware)];
        awdl_tx::resetInPlace(ba);
    }
    baStats.endAmp();
    baCurrent = 0;
    forgetPeerQueues();
}

// Retire every private station before removing link 1, retrying from the first owned ID.
int ItlIwx::removePeerStation()
{
    for (auto &station : baStations) {
        if (!station.stationOwned) continue;
        if (armTxPending()) return EBUSY;
        if (!activeTx.live) station.removal = activeTx.reason == Trip::Firmware ?
            awdl_ba::Evict::Firmware : awdl_ba::Evict::ArmEnd;
        const int error = removePeerStation(station);
        if (error) return error;
    }
    return 0;
}

// Retire a single immediate BA agreement, retaining the station and other TIDs.
int ItlIwx::removeRxBaSession(BaStation &station,unsigned tid,bool replacing)
{
    auto &session = station.sessions[tid];
    if (!session.allocationOwned) { session = {}; return 0; }
    if (!rxLifetime() || fBzFault || armTxPending() || station.generation != com.sc_generation ||
        station.reset != fPc1ResetEpoch) return EBUSY;
    if (session.published && !session.delbaSent && activeTx.live &&
        !session.skipNoWindow && !replacing) return EAGAIN;
    uint32_t status = 0;
    iwx_rx_baid_cfg_cmd command{};
    command.action = htole32(IWX_RX_BAID_ACTION_REMOVE);
    command.u.remove.sta_id_mask = htole32(session.stations(peerStationId(station)));
    command.u.remove.tid = htole32(tid);
    const auto id = iwx_cmd_id(IWX_RX_BAID_ALLOCATION_CONFIG_CMD,IWX_DATA_PATH_GROUP,0);
    const int error = sendPeerStationCommand(true,id,&command,sizeof(command),true,status);
    if (error) {
        ++baStats.allocation[2];
        ++baStats.failures[awdl_ba::Removal];
        station.retryNs = iwx_boot_time_ns()+100000000;
        return error;
    }
    if (session.published && !session.delbaSent && !activeTx.live)
        ++baSkipped[activeTx.reason == Trip::Disarm ? 0 : activeTx.reason == Trip::Firmware ? 2 : 1];
    else if (session.published && !session.delbaSent && session.skipNoWindow)
        ++baSkipped[station.removal == awdl_ba::Evict::Silent ? 3 : 4];
    noteRxBaReleaseTime(station,tid,iwx_boot_time_ns(),false,true);
    if (session.baid < IWX_MAX_BAID)
        baWindows[session.baid].clear(freeRxBaFrame);
    baStats.endAmp();
    ++baStats.allocation[1];
    auto &health = peerBlockAckHealth(station.token);
    if (!replacing) {
        if (!session.delbaSent || health.removalNs < health.failureNs) health.removalNs = iwx_boot_time_ns();
        health.ownRemoval = true;
        station.barRepair[tid] = {};
        memcpy(health.removedRoot,station.root,sizeof(health.removedRoot));
    }
    health.acceptedNs[tid] = 0;
    if (station.removal != awdl_ba::Evict::None) station.removalStarted = true;
    session = {};
    return 0;
}

// STA_REMOVE follows the last private BAID REMOVE on the same firmware incarnation.
int ItlIwx::removePeerStation(BaStation &station)
{
    if (!station.stationOwned) return 0;
    if (armTxPending() || !rxLifetime() || fBzFault || station.generation != com.sc_generation ||
        station.reset != fPc1ResetEpoch) return EBUSY;
    // The peer queue goes before its station: the current one or one set aside.
    if (const int error = removePeerQueueOnStation(peerStationId(station))) return error;
    for (unsigned tid=0; tid<8; ++tid) {
        const int error = removeRxBaSession(station,tid);
        if (error) return error;
    }
    iwx_sta_remove_cmd command{};
    command.sta_id = htole32(peerStationId(station));
    uint32_t status = 0;
    int error = 0;
    if (!nanRxBaOf(station)) // A NAN peer's station, either peer's, is not ours to remove.
    error = sendPeerStationCommand(true,iwx_cmd_id(IWX_STA_REMOVE_CMD,IWX_MAC_CONF_GROUP,0),
                              &command,sizeof(command),false,status);
    if (error) {
        ++baStats.station[1];
        ++baStats.failures[awdl_ba::Removal];
        station.retryNs = iwx_boot_time_ns()+100000000;
        return error;
    }
    const auto cause = station.removal == awdl_ba::Evict::None ? awdl_ba::Evict::Other : station.removal;
    withPeer([&](auto &p) {
        if (cause == awdl_ba::Evict::Silent || cause == awdl_ba::Evict::Idle) {
            auto &bins = evictionEvidence[station.tablePressure ? 2 : cause == awdl_ba::Evict::Silent ? 0 : 1];
            const auto now = iwx_boot_time_ns();
            const uint64_t stamps[] = {station.heardNs,station.deliveredNs,station.ackedNs};
            for (unsigned i=0; i<3; ++i) {
                const auto ms = (now-stamps[i])/1000000;
                ++bins[i][!stamps[i] ? 5 : ms < 1000 ? 0 : ms < 5000 ? 1 : ms < 10000 ? 2 : ms < 30000 ? 3 : 4];
            }
            const auto queued = queuedDataForPeerStation(station);
            ++bins[3][!queued ? 0 : queued == 1 ? 1 : queued < 8 ? 2 : queued < 32 ? 3 : queued < 128 ? 4 : 5];
            const auto roots = p.recentRoots(now);
            ++bins[4][roots < 4 ? roots : roots < 8 ? 4 : 5];
        }
        p.dataPeers.ownStation(station.token,false);
    });
    ++baEvictions[unsigned(cause)];
    ++baStats.station[2];
    peerBlockAckHealth(station.token).lastProbe = iwx_boot_time_ns();
    --baCurrent;
    awdl_tx::resetInPlace(station);
    return 0;
}

bool ItlIwx::dialogMatchesRxBaSession(const awdl_session::Dialog &d)
{
    auto *station = peerStationFor(d.peer);
    if (!station) return false;
    const auto &ba = *station;
    return ownsRxBaSession(ba,d.tid()) && !peerBlockAckHealth(ba.token).blocks(d.tid()) &&
        !ba.barRepair[d.tid()].parameter() && !ba.sessions[d.tid()].clockDetached && ba.sessions[d.tid()].matches(d) &&
        ba.sessions[d.tid()].request == d.received && !memcmp(ba.peer,d.peer,6) &&
        rxLifetime() && !fBzFault && dialogPeerToken(d.peer) == ba.token;
}

// Every BA decision uses the same "recently heard peer" lookup as data RX.
uint64_t ItlIwx::dialogPeerToken(const uint8_t *peer)
{
    uint64_t token = 0;
    withPeer([&](auto &input) { token = input.knownDataPeer(peer,privateRx.vif,iwx_boot_time_ns()); });
    return token;
}

// Select the ADDBA requester, or keep serving the installed station between requests.
// Admission needs a live, unpaused arm and a recently heard transmitter. It does not
// depend on the followed tree, the report, relock, txPaused or the TX mode.
uint64_t ItlIwx::selectAddbaRequester(BaStation &ba,const uint8_t *wanted,const awdl_peer::Input &input, uint64_t now, uint8_t *address)
{
    if (!activeTx.live || activeTx.pause.active() || privateRx.closing) return 0;
    const auto *candidate = wanted;
    auto token = input.knownDataPeer(candidate,privateRx.vif,now);
    if (!token && ba.stationOwned) {
        candidate = ba.peer;
        token = input.knownDataPeer(candidate,privateRx.vif,now);
    }
    memcpy(address,candidate,sizeof(ba.peer));
    return token;
}

// Revalidate the peer and dialog after a sleeping STA_CONFIG or BAID allocation command.
bool ItlIwx::peerStationStillCurrent(BaStation &ba,const uint8_t *peer, uint64_t token, uint64_t arm, uint64_t request)
{
    const auto &health = peerBlockAckHealth(token);
    const auto &waiting = activeTx.coverageTrial.declines.waiting;
    const bool permitted = !health.failed || (request && !health.blocks(waiting.tid())) || health.canReinstall(ba.root);
    return token && permitted && ba.arm == arm && ba.token == token &&
        ba.generation == com.sc_generation && ba.reset == fPc1ResetEpoch && rxLifetime() && !fBzFault && activeTx.live && activeTx.identity &&
        arm == activeTx.epoch && !activeTx.pause.active() && !privateRx.closing &&
        dialogPeerToken(peer) == token && (!request || request == waiting.received);
}

// Bound the addressed DELBA by the last measured channel-44 window of this transmitter.
uint64_t ItlIwx::delbaReplyWindowEnd(const awdl_peer::Input &input,const BaStation &station,
                                 uint64_t stamp,uint64_t host) const
{
    // The station follows its transmitter across trees. As root we follow no tree at all.
    const auto *track = input.air.heardTrack(station.peer,host);
    if (!track) return 0;
    const auto left = track->window(uint32_t(stamp),host,true);
    return left ? stamp+left : 0;
}

// Reuse only the original admitted transmitter and the current VIF generation, whatever tree it announces.
bool ItlIwx::stationReturningData(BaStation &station)
{
    if (station.arm != activeTx.epoch || !activeTx.live || activeTx.pause.active() ||
        station.removal == awdl_ba::Evict::Left || station.removal == awdl_ba::Evict::Delba ||
        station.removalStarted || privateRx.closing || !rxLifetime() || fBzFault) return false;
    bool accepted = false;
    withPeer([&](auto &p) {
        auto &peer = p.dataPeers.peers[station.token%32];
        if (peer.departed || !peer.stationOwned || peer.token != station.token || p.generation != peer.generation ||
            !p.txTrial || p.demandTrip) return;
        const auto host = iwx_boot_time_ns();
        const auto last = MAX(station.heardNs,MAX(station.installedNs,station.lastDataNs));
        const auto transfer = MAX(station.deliveredNs,station.ackedNs);
        const auto activeEnd = transfer ? transfer+10*awdl_ba::secondNs : 0;
        // Silence and the pending DELBA each have a five-second bound.
        const auto until = MAX(MAX(last,activeEnd),station.lastQueuedNs)+10*awdl_ba::secondNs;
        if (host < last || (!queuedDataForPeerStation(station) && host > until)) return;
        peer.lastDataNs = host;
        accepted = true;
    });
    return accepted;
}

// Validated peer data can cancel a silent retirement before DELBA or firmware REMOVE.
void ItlIwx::notePeerStationData(BaStation &station,uint64_t host)
{
    station.lastDataNs = host;
    if (station.removal == awdl_ba::Evict::Silent || station.removal == awdl_ba::Evict::Idle)
        cancelPeerStationRetirement(station);
}

void ItlIwx::cancelPeerStationRetirement(BaStation &station)
{
    if (privateRx.busy || station.removalStarted) return;
    if (activeTx.owner.fence.pending && activeTx.coverageTrial.reply &&
        activeTx.frame.bytes[25] == 2 && !memcmp(station.peer,activeTx.frame.bytes+4,6)) return;
    for (const auto &session : station.sessions) if (session.delbaSent) return;
    station.tablePressure = false;
    station.removal = awdl_ba::Evict::None;
    for (auto &session : station.sessions) {
        if (session.retiring) continue;
        session.delbaDueNs = 0;
        session.skipNoWindow = false;
    }
}

// Reclaim a silent station early only for a known, different data peer with no available ID.
bool ItlIwx::peerStationSlotNeeded(uint64_t host)
{
    if (unusedPeerStation()) return false;
    bool needed = false;
    withPeer([&](auto &input) {
        const auto &dialog = activeTx.coverageTrial.declines.waiting;
        if (dialog.received && !dialog.considered && dialog.tid() < 8 &&
            (dialog.parameter()&2) && !peerStationFor(dialog.peer) &&
            input.knownDataPeer(dialog.peer,privateRx.vif,host)) { needed = true; return; }
        for (const auto &peer : input.dataPeers.peers) {
            if (peer.lastDataNs && host >= peer.lastDataNs && host-peer.lastDataNs <= awdl_data::PeerTable::activeNs &&
                !peerStationFor(peer.ta) && input.knownDataPeer(peer.ta,privateRx.vif,host)) { needed = true; return; }
        }
    });
    return needed;
}

// Sample queued copies under the producer lock; multicast has no peer lease.
unsigned ItlIwx::queuedDataForPeerStation(const BaStation &station) {
    unsigned count = 0;
    for (unsigned i=0; i<dataQueue.depth; ++i)
        if (!memcmp(dataSlots[dataQueue.at(i).packet].raw,station.peer,6)) ++count;
    return count;
}

// Capacity pressure can reclaim the longest idle station, never an active transfer.
// While the peer queue is installed its station stays in service for
// receive BA: no DELBA, departure, silence, idleness or table pressure evicts it in the arm;
// a DELBA retires only that TID's session, which may be added again. The close removes it
// after its queue. Chosen over returning a station to service after its sessions are gone:
// the station never enters removal, so the peer queue and its gates stay usable.
bool ItlIwx::stationKeptForPeerQueue(const BaStation &station) const
{
    // The same for the station of a queue set aside.
    return AWDL_PART_PEER_QUEUE && station.stationOwned && peerQueue.installedOn(peerStationId(station),station.token) &&
        activeTx.live && station.arm == activeTx.epoch;
}

ItlIwx::BaStation *ItlIwx::oldestIdlePeerStation(uint64_t host)
{
    BaStation *oldest = nullptr;
    uint64_t oldestNs = host;
    for (auto &station : baStations) {
        if (!station.stationOwned || stationKeptForPeerQueue(station)) continue;
        bool queued = false;
        withPeer([&](auto &) { queued = queuedDataForPeerStation(station) != 0; });
        const auto recent = MAX(station.ackedNs,station.deliveredNs);
        if (queued || (recent && host-recent < 10*awdl_ba::secondNs)) continue;
        const auto data = MAX(MAX(station.lastQueuedNs,recent),MAX(station.lastDataNs,station.installedNs));
        if (data && data < oldestNs && host-data > awdl_data::PeerTable::activeNs) {
            oldest = &station;
            oldestNs = data;
        }
    }
    return oldest;
}

// Hold the station ID until its final recipient DELBA and empty-queue fence complete.
bool ItlIwx::maintainPeerStation(BaStation &station,uint64_t host)
{
    using Cause = awdl_ba::Evict;
    if (!activeTx.live || station.arm != activeTx.epoch) station.removal = Cause::ArmEnd;
    // Presence includes transmitter-bearing MPDUs received on every channel in BZ RX.
    withPeer([&](auto &p) {
        const auto queued = queuedDataForPeerStation(station);
        if (queued) station.lastQueuedNs = host;
        station.queued = queued;
        const auto &peer = p.dataPeers.peers[station.token%32];
        if (peer.generation != p.generation || memcmp(peer.ta,station.peer,6)) return;
        if (peer.token == station.token) {
            station.deliveredNs = MAX(station.deliveredNs,peer.deliveredNs);
            station.ackedNs = MAX(station.ackedNs,peer.ackedNs);
            station.lastQueuedNs = MAX(station.lastQueuedNs,peer.lastQueueNs);
        }
        station.heardNs = MAX(station.heardNs,peer.seen);
        if (peer.token == station.token && peer.departed && activeTx.live &&
            station.arm == activeTx.epoch && !stationKeptForPeerQueue(station)) station.removal = Cause::Left;
    });
    const auto transfer = MAX(station.deliveredNs,station.ackedNs);
    const uint64_t activeUntil = transfer ? transfer+10*awdl_ba::secondNs : 0;
    const auto activity = MAX(MAX(station.lastDataNs,station.installedNs),MAX(transfer,station.lastQueuedNs));
    const bool active = station.queued || host < activeUntil;
    const uint64_t heard = MAX(station.heardNs,activity);
    const auto retireAt = MAX(heard,activeUntil)+5*awdl_ba::secondNs;
    const bool silent = !active && heard && host >= retireAt;
    if ((station.removal == Cause::Silent && !silent) || (station.removal == Cause::Idle && active))
        cancelPeerStationRetirement(station);
    const auto lastAir = MAX(station.installedNs,MAX(station.heardNs,station.lastDataNs));
    const bool defer = station.removal == Cause::None && active && host >= lastAir &&
        host-lastAir >= 5*awdl_ba::secondNs;
    if (defer && !station.deferredActive) ++activeDeferred;
    station.deferredActive = defer;
    if (station.removal == Cause::None && !active && activity && host >= activity && !stationKeptForPeerQueue(station)) {
        if (silent) station.removal = Cause::Silent;
        else if (host-activity >= 30*awdl_ba::secondNs) station.removal = Cause::Idle;
        else if (peerStationSlotNeeded(host) && oldestIdlePeerStation(host) == &station) {
            station.tablePressure = true;
            station.removal = Cause::Idle;
        }
    }
    if (station.retryNs > host) return false;
    for (unsigned tid=0; tid<8; ++tid) {
        auto &session = station.sessions[tid];
        if (!session.allocationOwned) continue;
        if (session.published && station.removal == Cause::None && !session.retiring && !activeTx.pause.active()) {
            if (ownsRxBaSession(station,tid)) {
                auto &window = baWindows[session.baid];
                window.holds = &baStats.holds;
                // All BA releases share the input queue limit.
                while (window.waiting && dataInput.depth < dataInput.capacity)
                    deliverReorderedFrame(station,tid,window.pop());
                window.expire(host,[&](BaFrame *frame,bool incomplete) {
                    emitReleasedFrame(station,tid,frame,incomplete);
                });
            }
            noteRxBaReleaseTime(station,tid,host,false,false);
            if (!session.retiring && (!ownsRxBaSession(station,tid) || !rxLifetime() || fBzFault))
                noteRxBaFailure(station.token,tid,awdl_ba::Teardown);
        }
        if (!session.retiring && session.published && session.expired(host)) {
            ++baTimeout;
            session.retiring = true;
        }
        if (!session.published && session.request != activeTx.coverageTrial.declines.waiting.received) session.retiring = true;
        if (station.removal == Cause::None && !session.retiring) continue;
        if (activeTx.live && session.published && !session.delbaSent) {
            constexpr uint64_t maxWaitNs = 5*awdl_ba::secondNs;
            if (!session.delbaDueNs) {
                auto since = host;
                if (station.removal == Cause::Silent) since = retireAt;
                else if (session.expired(host)) since = session.lastRx+session.timeoutNs;
                session.delbaDueNs = since+maxWaitNs;
            }
            const bool pressure = station.removal == Cause::Silent && peerStationSlotNeeded(host);
            uint64_t gp2;
            if ((!activeTx.coverageTrial.declines.waiting.received || station.removal == Cause::Idle || pressure) &&
                readExtendedGP2(activeTx.lastClock,gp2) && sendDelba(station,tid,gp2)) return true;
            if (pressure) station.tablePressure = true;
            if (!pressure && host < session.delbaDueNs) continue;
            session.skipNoWindow = true;
        }
        rxBusy(awdl_session::PeerBa);
        const int error = removeRxBaSession(station,tid);
        rxBusy(0);
        getMainCommandGate()->commandWakeup(&privateRx.busy);
        return error != EBUSY && error != EAGAIN;
    }
    if (station.removal == Cause::None) return false;
    for (const auto &session : station.sessions) if (session.allocationOwned) return false;
    rxBusy(awdl_session::PeerBa);
    const auto error = removePeerStation(station);
    rxBusy(0);
    getMainCommandGate()->commandWakeup(&privateRx.busy);
    return error != EBUSY;
}

// Attribute the failed identity lookup at the dialog, without exporting a TA.
void ItlIwx::countUnknownDialogPeer(const uint8_t *address) {
    enum { NotInTable, PlanTransition, WrongGeneration };
    auto failure = awdl_ba::PeerUnknown;
    unsigned cause = NotInTable;
    withPeer([&](auto &input) {
        const auto now = iwx_boot_time_ns();
        const auto *station = peerStationFor(address);
        for (const auto &peer : input.dataPeers.peers) {
            if (!peer.token || memcmp(peer.ta,address,6)) continue;
            if (peer.generation != input.generation || (station && (station->arm != activeTx.epoch ||
                station->generation != com.sc_generation || station->reset != fPc1ResetEpoch ||
                station->token != peer.token))) cause = WrongGeneration;
            else if (input.dataPeers.known(address,input.generation,now)) {
                // Preserve independent lifetime and negotiation failures in their existing buckets.
                if (!activeTx.live || privateRx.closing || !rxLifetime() || fBzFault) failure = awdl_ba::Lifetime;
                else if (input.air.changedAt || input.clockProbeSince || input.planPending ||
                         (!input.confirmedContext() && input.air.presenceDue)) cause = PlanTransition;
                else failure = awdl_ba::Busy;
            }
            break;
        }
    });
    if (failure == awdl_ba::PeerUnknown) ++baStats.peerUnknown[cause];
    ++baStats.failures[failure];
}

/* The route through the peer's data station on the NAN link.
 * The queue is asked for once in a life of the link, by the arm, after the peer's commands
 * went through, and is used again by every later arm. It is removed with the link, before
 * its station. Returns whether a command went to the device. */
void ItlIwx::nanRouteEnd(unsigned why)
{
    if (fNan[kgp_bz::NanRouteOff]) return;
    fNan[kgp_bz::NanRouteOff] = why;
    txIdleDrop(); // No frame of the route ends the wait that runs.
    nanPublish();
}

bool ItlIwx::nanRouteCarries(const uint8_t *dest)
{
    return !fNan[kgp_bz::NanRouteOff] && nanRouteQueue >= 0 && activeTx.peerTx.qid == nanRouteQueue &&
        nanPeerState == kgp_bz::NanPeerAdded && nanLinkState == kgp_bz::NanLinkUp && !memcmp(dest,nanPeerAddress,6);
}

// The positions the route's rate may take now (kgp_bz::nanRouteAllowed).
unsigned ItlIwx::nanRouteAllowedNow()
{
    const auto mask = kgp_bz::nanRouteAllowed(KGP_BE200_NAN_ROUTE_VHT,KGP_BE200_NAN_ROUTE_VHT_UP,nanLinkWide,nanRoutePeerVht,nanRoutePeerMap,nanRouteBoth());
    // X cannot fall through to an unsendable HT rung.
    return linkRates.allowed(mask);
}

// The ladder's position, written to the three values the frames are sized and built from.
// While one frame at the robust position is due, that position.
void ItlIwx::nanRouteMoved()
{
    if (nanLadder.probe >= nanLadder.pos || !(nanRouteAllowedNow() >> nanLadder.probe & 1)) nanLadder.probe = kgp_bz::NanRoutePositions;
    const unsigned place = nanLadder.probe < kgp_bz::NanRoutePositions ? nanLadder.probe : nanLadder.pos;
    nanRouteStep = kgp_bz::nanRoutePosStep(place);
    nanRouteVht = kgp_bz::nanRoutePosVht(place);
    nanRouteVhtLevel = kgp_bz::nanRoutePosLevel(place);
    fNan[kgp_bz::NanRouteStep] = nanRouteStep;
}

// The outcome of the frame of the route that ends with these facts (kgp_bz::nanTxOutcome).
// An end made from the answer to our flush alone carries no report of the device.
unsigned ItlIwx::nanRouteOutcome(bool acked, unsigned status, unsigned dataTries, unsigned flush)
{
    return kgp_bz::nanTxOutcome(acked,nanRouteGivenNs != 0,flush != kgp_bz::NanFlushAnswer,
                                status == IWX_TX_STATUS_FAIL_SHORT_LIMIT || status == IWX_TX_STATUS_FAIL_LONG_LIMIT,dataTries);
}

/* The end of a frame of the route: counted by the position it was given at, recorded when
 * it was not acknowledged, and passed to the ladder, which alone moves the rate. An end at a position the route has
 * left already (the queue opened anew meanwhile) is counted and moves nothing. */
void ItlIwx::nanRouteDone(unsigned outcome, const NanRouteEndFacts &facts, bool last)
{
    const uint64_t now = iwx_boot_time_ns();
    const bool acked = outcome == kgp_bz::NanTxAcked;
    txIdleEndNs = now; // A pause before the next frame begins here.
    txIdleStampNs = now;
    fNan[kgp_bz::NanRouteRate] = facts.rate;
    ++fNan[acked ? kgp_bz::NanRouteAcked : kgp_bz::NanRouteUnacked];
    nanFlowLog.left(now/1000000,fNan[kgp_bz::NanRouteSent],fNan[kgp_bz::NanRouteAcked],dataStats.sent,dataStats.acked); // A record only.
    if (outcome == kgp_bz::NanTxUntried) ++fNan[kgp_bz::NanRouteHeld];
    const unsigned asked = nanRoutePosAtDevice;
    const uint64_t givenNs = nanRouteGivenNs;
    const uint64_t atDeviceUs = givenNs && now > givenNs ? (now-givenNs)/1000 : 0;
    // The time with the device of a frame that was acknowledged; the host's time begins.
    nanTimes.ended(acked,givenNs,now,facts.media,dataQueue.depth != 0);
    // The watch of the depth counts the ends the device reported.
    if (acked || outcome == kgp_bz::NanTxFailed) flightBoot.watch.end(!acked);
    const bool probe = nanRouteProbeAtDevice;
    // The place on the ladder and the time of the hand-over are those of the unit;
    // they go with its last frame.
    if (last && asked >= kgp_bz::NanRoutePositions) nanRouteUnitNoReport = false; // The unit ends where the ladder is not asked.
    if (last) {
        nanRoutePosAtDevice = 0xff;
        nanRouteGivenNs = 0;
        nanRouteProbeAtDevice = false;
        nanBadAt[1] = 0; // no frame at the device
    }
    // A firmware-selected frame cannot train the named-rate ladder.
    if (nanAmpdu.selected) {
        if (!acked) nanAmpdu.rest(now/1000);
        if (last) nanAmpdu.selected=false;
        return;
    }
    if (asked >= kgp_bz::NanRoutePositions) return;
    if (outcome >= kgp_bz::NanTxOutcomes) outcome = kgp_bz::NanTxUnknown;
    ++nanRouteEndsBy[asked][outcome];
    // The word reported is compared in the driver's own format (c109 reports format v3).
    const uint32_t reported = KGP_BE200_ROUTE_RATE_V3 ? kgp_bz::rateV3toV2(facts.rate) : facts.rate;
    if (acked) {
        const bool same = asked >= 2 ? (asked == 2 ? kgp_bz::nanRouteVhtSame(reported) : kgp_bz::nanRouteVhtLevelSame(reported,asked-2)) :
            kgp_bz::nanRouteRateSame(reported,asked);
        if (linkRates.x) ++(same ? pauses.log.matched : pauses.log.other);
        if (!same) { ++nanRouteOtherRate; ++fNan[kgp_bz::NanRouteRateOther]; }
        if (asked) ++fNan[kgp_bz::NanRouteTopAcked];
    }
    // The radio heard 44 while the frame was with the device; where the hand-over lay against the absences we know.
    const bool hearing = givenNs && nanChainNs > givenNs;
    const uint64_t givenUs = (givenNs ? givenNs : now)/1000;
    const uint32_t toWindow = kgp_bz::nanUsToNext(givenUs,nanWindowUs,kgp_bz::NanWindowPeriodUs);
    const uint32_t toBeacon = kgp_bz::nanUsToNext(givenUs,nanBeaconUs,nanBeaconPeriodUs);
    if (outcome == kgp_bz::NanTxUnknown) ++nanRouteNoReportBy[hearing][kgp_bz::nanAbsence(toWindow,toBeacon,nanBeaconPeriodUs)];
    unsigned move = kgp_bz::NanMoveStay;
    const unsigned allowed = nanRouteAllowedNow();
    // A position the link or the peer no longer takes (the link grew narrow) is left for the next one below.
    if (!(allowed >> nanLadder.pos & 1)) {
        nanLadder.pos = uint8_t(kgp_bz::nanRouteBelow(allowed,nanLadder.pos) % kgp_bz::NanRoutePositions);
        nanLadder.fresh();
        nanRouteMoved();
    }
    // The ladder hears of a unit's ends without a report once (kgp_bz::nanRouteUnitOutcome).
    const unsigned told = kgp_bz::nanRouteUnitOutcome(nanRouteUnitNoReport,outcome);
    if (told != outcome) ++flightBoot.ladderFolded;
    if (last) nanRouteUnitNoReport = false;
    if (told >= kgp_bz::NanTxOutcomes) {
        // a further end without a report of a unit already counted: it moves nothing
    } else if (probe) {
        ++nanRouteProbes[acked ? 1 : 2];
        move = kgp_bz::nanRouteProbeEnd(nanLadder,outcome,asked);
    } else if (asked == nanLadder.pos) {
        const uint64_t nowUs = now/1000;
        const bool quiet = kgp_bz::nanAbsence(kgp_bz::nanUsToNext(nowUs,nanWindowUs,kgp_bz::NanWindowPeriodUs),
                                              kgp_bz::nanUsToNext(nowUs,nanBeaconUs,nanBeaconPeriodUs),nanBeaconPeriodUs) == kgp_bz::NanAbsenceNone;
        move = kgp_bz::nanRouteLadderEnd(nanLadder,told,allowed,hearing,quiet);
    }
    ++nanRouteMoves[move];
    nanRouteMoved();
    // The sizes: a failure that moved the rate down is the rate's; else the frame's class takes it (kgp_bz::NanRouteSize).
    if (move == kgp_bz::NanMoveDown || move == kgp_bz::NanMoveProbed) nanRouteSize.rateMoved();
    else if (!probe) nanRouteSize.end(facts.sizeClass,outcome);
    peerQueue.sizeCap = nanRouteSize.cap;
    if (!acked) {
        const unsigned chains = kgp_bz::nanChains(nanChainA,nanChainB,now > nanChainNs ? now-nanChainNs : 0);
        if (kgp_bz::nanRoutePosStreams(asked) == 2) ++nanRouteChains[chains];
        uint64_t *b = nanBad + (nanBadCount % kgp_bz::NanBadEnds)*kgp_bz::NanBadWords;
        const uint64_t ageMs = nanChainNs && now > nanChainNs ? (now-nanChainNs)/1000000 : 0xffff;
        b[0] = nanRouteAskedWord | uint64_t(facts.rate) << 32;
        b[1] = kgp_bz::nanBadWord1(facts.status,facts.tries,facts.rts,facts.flush,outcome,asked,nanLadder.pos,move,
                                   // Record the queue of this unit.
                                   activeTx.owner.fence.owner.queue,nanRouteAllAntennas,iwx_mimo_enabled(&com) != 0,hearing,probe);
        b[2] = uint64_t(facts.bytes & 0xffff) | uint64_t(facts.seq & 0xffff) << 16 | uint64_t(facts.media) << 32;
        b[3] = uint64_t(atDeviceUs > 0xffffffffull ? 0xffffffffull : atDeviceUs) |
            uint64_t(asked >= 2 ? kgp_bz::nanRouteVhtLevelAirUs(asked-2,facts.bytes) : kgp_bz::nanRouteAirUs(asked,facts.bytes)) << 32;
        b[4] = now;
        b[5] = uint64_t(nanChainA) | uint64_t(nanChainB) << 8 | uint64_t(ageMs > 0xffff ? 0xffff : ageMs) << 16 | uint64_t(++nanBadCount & 0xffffffffull) << 32;
        b[6] = uint64_t(toWindow) | uint64_t(toBeacon) << 32;
    }
    fNan[kgp_bz::NanRouteBundles] = peerQueue.longSent;
    fNan[kgp_bz::NanRouteBundlesAcked] = peerQueue.longAcked;
    fNan[kgp_bz::NanRouteBundleOff] = peerQueue.probeEnd();
    nanWide[0] = peerQueue.wideSent; nanWide[1] = peerQueue.wideAcked; nanWide[2] = peerQueue.wideBad;
    nanWide[3] = peerQueue.sizeCap < 2; nanWide[4] = peerQueue.wideLargestAcked;
}

// The frame being built leaves on the route. It names its rate, that of the route's step.
void ItlIwx::nanRoutePlaces(struct iwx_tx_cmd_gen3 *tx, bool onRoute, uint32_t antennaBits, unsigned route)
{
    nanRouteCostLevel = 0xff; // Only a frame at the VHT rung is charged by its word.
    nanRoutePosAtDevice = 0xff; // The position of the frame being built, and no hand-over yet.
    nanRouteGivenNs = 0;
    if (!onRoute) return;
    // Leave the firmware choice out of named-rate samples.
    if (nanAmpdu.selected) {
        nanRouteProbeAtDevice=false;
        tx->flags=0;
        tx->rate_n_flags=0;
        nanRouteAskedWord=nanBadAt[0]=0;
        nanBadAt[1]=0;
        ++fNan[kgp_bz::NanRouteSent];
        return;
    }
    // While the ladder asks for one frame at the robust position, the three values are
    // those of that position (nanRouteMoved), so the frame was sized for it; this frame is that one.
    const bool tried = nanLadder.probe < kgp_bz::NanRoutePositions;
    nanRouteProbeAtDevice = tried;
    if (tried) ++nanRouteProbes[0];
    tx->flags = htole16(IWX_TX_FLAGS_CMD_RATE | IWX_TX_FLAGS_ENCRYPT_DIS);
    tx->rate_n_flags = htole32(IWX_RATE_MCS_HT_MSK | kgp_bz::nanRouteMcs(nanRouteStep) | antennaBits);
    unsigned pos = nanRouteStep ? 1 : 0;
    // At the VHT rung the frame names VHT MCS 4 at 80 MHz.
    if (nanRouteVht && nanRouteStep == 1 && nanLinkWide) {
        tx->rate_n_flags = htole32(kgp_bz::nanRouteVhtWord() | antennaBits);
        pos = 2;
        // The word of the level; two streams leave by both antennas.
        pos = kgp_bz::nanRoutePos(1,true,nanRouteVhtLevel);
        if (KGP_BE200_ROUTE_AIR_COST) nanRouteCostLevel = uint8_t(pos-2);
        if (pos > 2)
            tx->rate_n_flags = htole32(kgp_bz::nanRouteVhtLevelWord(pos-2) |
                (kgp_bz::nanRoutePosStreams(pos) == 2 ? (nanRouteAllAntennas & 3) << IWX_RATE_MCS_ANT_POS : antennaBits));
        ++nanRouteVhtSent;
    }
    nanRoutePosAtDevice = uint8_t(pos);
    ++fNan[kgp_bz::NanRouteSent];
    // The device takes format v3.
    tx->rate_n_flags = htole32(kgp_bz::rateV2toV3(le32toh(tx->rate_n_flags)));
    // The frame at the device, in the words of the record; a fault leaves it standing.
    nanRouteAskedWord = le32toh(tx->rate_n_flags);
    nanBadAt[0] = nanRouteAskedWord;
    nanBadAt[1] = kgp_bz::nanBadWord1(0,0,0,0,0,nanRoutePosAtDevice,nanLadder.pos,0,route,
                                      nanRouteAllAntennas,iwx_mimo_enabled(&com) != 0);
    nanBadAt[2] = le16toh(tx->len);
    nanBadAt[3] = 0;
    nanBadAt[4] = iwx_boot_time_ns();
    nanBadAt[5] = uint64_t(nanChainA) | uint64_t(nanChainB) << 8;
    nanBadAt[6] = 0;
    if (tried) { nanLadder.probe = kgp_bz::NanRoutePositions; nanRouteMoved(); } // the next frame is of the ladder's position again
}

// Two streams need both antennas and the driver's own MIMO permission.
bool ItlIwx::nanRouteBoth()
{
    return (nanRouteAllAntennas & 3) == 3 && iwx_mimo_enabled(&com);
}

// The frame built last was handed to the device: the time with the device counts from here.
void ItlIwx::nanRouteGiven()
{
    if (nanAmpdu.selected) { nanRouteGivenNs=iwx_boot_time_ns(); return; }
    if (nanRoutePosAtDevice >= kgp_bz::NanRoutePositions || nanRouteGivenNs) return;
    nanRouteGivenNs = iwx_boot_time_ns();
    nanBadAt[3] = nanRouteGivenNs;
    nanTimes.given(nanRouteGivenNs); // The host's time since the end before.
}

// The time a frame of the route is bounded by is that of its
// named rate where that is longer (a frame at MCS 3 lasts twice as long as at 54 Mbit/s).
unsigned ItlIwx::nanRouteBound(bool onRoute, unsigned bytes, unsigned nominal)
{
    if (onRoute) {
        // At the VHT rung by its own time on the air.
        const unsigned named = KGP_BE200_NAN_ROUTE_VHT && nanRouteVht && nanRouteStep == 1 && nanLinkWide ? kgp_bz::nanRouteVhtAirUs(bytes) : kgp_bz::nanRouteAirUs(nanRouteStep,bytes);
        // At the VHT rung the frame leaves at the word of its level and at no other.
        if (KGP_BE200_NAN_ROUTE_VHT && nanRouteVht && nanRouteStep == 1 && nanLinkWide && nanRouteVhtLevel < kgp_bz::NanRouteVhtLevels)
            return kgp_bz::nanRouteVhtLevelAirUs(nanRouteVhtLevel,bytes);
        return named > nominal ? named : nominal;
    }
    return nominal;
}

// The time on the air of a frame of this size at the level the route names now; zero
// while the route does not stand at a named level.
unsigned ItlIwx::nanRouteNamedUs(unsigned bytes)
{
    if (KGP_BE200_NAN_ROUTE_VHT && nanRouteVht && nanRouteStep == 1 && nanLinkWide && nanRouteVhtLevel < kgp_bz::NanRouteVhtLevels &&
        nanRouteCarries(nanPeerAddress)) return kgp_bz::nanRouteVhtLevelAirUs(nanRouteVhtLevel,bytes);
    (void)bytes;
    return 0;
}

// The body two packets may have as one A-MSDU on the route; zero
// when none may leave.
uint32_t ItlIwx::nanRouteBody(bool onRoute, uint32_t peerBody)
{
    // At the VHT rung a tall one may leave; with the trial switch for small bundles
    // no frame is longer than the body of two full packets, as a Mac sends them
    // (none above 3104 octets).
    if (KGP_BE200_NAN_ROUTE_VHT && nanRouteVht && nanRouteStep == 1 && nanLinkWide)
        return peerQueue.routeBody(onRoute && fNan[kgp_bz::NanRouteTopAcked] >= kgp_bz::NanRouteProof,peerBody,
                                   AWDL_PART_NAN_ROUTE_BUNDLE,AWDL_PART_NAN_ROUTE_BUNDLE_WIDE && !llwSmallBundles,true,
                                   KGP_BE200_NAN_ROUTE_TALL && !llwSmallBundles);
    return peerQueue.routeBody(onRoute && nanRouteStep && fNan[kgp_bz::NanRouteTopAcked] >= kgp_bz::NanRouteProof,peerBody);
}


bool ItlIwx::nanRouteService()
{
    auto &arm = activeTx;
    // A record of a queue that went with its link is given up once nothing of it is held.
    if (arm.peerTx.qid >= 0 && arm.peerTx.qid != nanRouteQueue && !armTxPending() && arm.owner.closePeer()) arm.peerTx.qid = -1;
    // On another device than the one the route ended on, after its hold,
    // the route is asked again. The queue of the old device went with it.
    if (fNan[kgp_bz::NanRouteOff] && nanGeneration == com.sc_generation && nanRouteQueue < 0 &&
        nanRouteHold.lift(uint32_t(nanGeneration),iwx_boot_time_ns()/1000,fNan[kgp_bz::NanRouteOff] == kgp_bz::NanRouteRefused)) {
        fNan[kgp_bz::NanRouteOff] = 0;
        nanPublish();
    }
    if (fNan[kgp_bz::NanRouteOff] || arm.peerTx.qid >= 0 || !arm.live || arm.pause.active() || arm.qid < 0 || armTxPending() ||
        privateRx.busy || privateRx.closing || !rxLifetime() || fBzFault || nanPeerState != kgp_bz::NanPeerAdded ||
        nanLinkState != kgp_bz::NanLinkUp || nanGeneration != com.sc_generation) return false;
    int q = nanRouteQueue;
    bool asked = false;
    if (q >= 0) {
        if (com.txq[q].queued || !com.txq[q].ring_count) return false; // a frame of an earlier arm is still at the device
    } else {
        const auto generation = com.sc_generation;
        asked = true;
        rxBusy(awdl_session::PeerBa);
        peerQueueCommand = true;
        q = -EIO;
        sendTimedCommand(awdl_session::PeerBa,iwx_cmd_id(IWX_SCD_QUEUE_CONFIG_CMD,IWX_DATA_PATH_GROUP,0),false,[&] {
            // Dedicated 256-descriptor station 10 / TID 0 ring.
            static_assert(nan_ampdu::Trial::descriptors<=ActiveTx::Queue::capacity,"queue storage");
            q = iwx_tvqm_enable_txq(&com,awdl_peerq::dataTid,0,nan_ampdu::Trial::descriptors,true,kgp_bz::NanPeerDataStation);
            return q < 0 ? -q : 0;
        });
        peerQueueCommand = false;
        rxBusy(0);
        getMainCommandGate()->commandWakeup(&privateRx.busy);
        const bool uncertain = peerQueueUncertain;
        peerQueueUncertain = false;
        if (q < 0 || q == arm.qid) {
            // Refused, or never sent: data stays on the link's queue. An ADD that ended
            // uncertain left a ring the driver cannot account for: the device is restarted.
            fNan[kgp_bz::NanRouteError] = uint64_t(q < 0 ? -q : EPROTO);
            nanRouteEnd(kgp_bz::NanRouteRefused);
            if (uncertain) restartDeviceForPeerQueue();
            return true;
        }
        if (generation != com.sc_generation || !rxLifetime() || fBzFault) return true;
        // The peer or the link may have gone while the command slept: the queue is then
        // one of a station that is being removed, and the device is restarted to be sure.
        if (nanPeerState != kgp_bz::NanPeerAdded || nanLinkState != kgp_bz::NanLinkUp) {
            nanRouteEnd(kgp_bz::NanRouteRemoval);
            activeTx.coverageTrial.channelSwitch.recovery.mark(awdl_switch::Recovery::RouteOrphan);
            if (!(com.sc_flags & IWX_FLAG_SHUTDOWN)) task_add(systq,&com.init_task);
            return true;
        }
        nanRouteQueue = q;
        fNan[kgp_bz::NanRouteQueue] = unsigned(q);
        // A new queue begins with nothing counted against a position, at HT MCS 3 until
        // the peer's word is read with the first frame; then at the start position (nanRouteStartPos).
        linkRates = {};
        nanLadder = kgp_bz::NanRouteLadder();
        nanRouteMoved();
        nanRoutePosAtDevice = 0xff;
        nanRouteGivenNs = 0;
        nanRouteProbeAtDevice = false;
        txIdleDrop(); // a wait that ran into the old queue's end is not one of this queue
        nanRouteVhtStartDue = KGP_BE200_NAN_ROUTE_VHT_START; // Decided with the first frame, when the peer's word is read.
        fNan[kgp_bz::NanRouteStep] = fNan[kgp_bz::NanRouteTopAcked] = 0;
    }
    if (!arm.live || arm.qid < 0 || arm.peerTx.qid >= 0) return asked;
    auto &ring = com.txq[q];
    auto &record = arm.peerTx;
    record.qid = q;
    record.baseIndex = ring.cur;
    record.previousLength = record.given = 0;
    record.lifetime = ++queueLifetimes;
    memset(record.slots,0,sizeof(record.slots));
    memset(record.positions,0,sizeof(record.positions));
    // A report still owed at the position this lifetime starts at, or an owner that does
    // not take the queue: no frame leaves on it.
    if (owedReports.reopenAtOwed(unsigned(q),unsigned(ring.cur)) || !arm.owner.openPeer(unsigned(q),kgp_bz::NanPeerDataStation)) {
        record.qid = -1;
        nanRouteEnd(kgp_bz::NanRouteRefused);
        return asked;
    }
    ++fNan[kgp_bz::NanRouteOpened];
    nanPublish();
    return asked;
}

/* Block ack towards us, for the declared peer only, on the peer's
 * data station (kgp_bz::NanPeerDataStation), which the block-ack path borrows. A standing
 * session is maintained first, whatever else holds. A request of another device, or one
 * that comes while the peer is being chosen or while block ack is held, is refused
 * (status 37). The device refusing a session, or an agreed session under which no
 * frame comes for three seconds, ends it for a hold (SelfReset.hpp, RxBlockAck); the
 * session is then removed by the usual way, with its DELBA. */
/* The upkeep of one NAN peer's sessions, TID by TID: a repair nothing served, a session
 * under which no frame comes, the end for a hold. */
void ItlIwx::nanRxBaMaintain(unsigned data, NanRxBaState &state, uint64_t host)
{
    auto &ba = baStations[data - awdl_ba::station];
    for (unsigned tid = 0; tid < 8; ++tid) {
        auto &session = ba.sessions[tid];
        if (!ba.stationOwned || !session.allocationOwned) {
            state.since[tid] = 0;
            state.heard &= uint8_t(~(1u << tid));
            state.repairSince[tid] = 0;
            state.oldRun[tid] = 0;
            state.passSn[tid] = 0xffff;
            continue;
        }
        // While block ack is held no session stands. A repair
        // that nothing served for half a second costs the session, not the frames.
        if (fNan[kgp_bz::NanRxBaOff]) { nanRxBaRetire(ba,tid); continue; }
        if (!ba.barRepair[tid].parameter()) state.repairSince[tid] = 0;
        else if (!state.repairSince[tid]) state.repairSince[tid] = host;
        else if (kgp_bz::nanRxBaRepairLate(state.repairSince[tid],host)) {
            ++fNan[kgp_bz::NanRxBaRepairLate];
            ba.barRepair[tid] = {};
            nanRxBaRetire(ba,tid);
            continue;
        }
        if (!session.published || session.retiring) continue;
        if (!state.since[tid]) state.since[tid] = host;
        if ((state.heard >> tid) & 1) state.silentRun = 0;
        if (kgp_bz::nanRxBaSilent(state.since[tid],host,(state.heard >> tid) & 1)) {
            // The silent session goes alone. Only three in a row with no frame ever under
            // any session end block ack for a hold; the next pass removes the rest.
            ++fNan[kgp_bz::NanRxBaSilentTids];
            if (state.silentRun < 255) ++state.silentRun;
            if (kgp_bz::nanRxBaSilentEnds(state.silentRun,fNan[kgp_bz::NanRxBaFrames]) && !fNan[kgp_bz::NanRxBaOff]) {
                fNan[kgp_bz::NanRxBaOff] = kgp_bz::NanRxBaSilent;
                selfResetBegin(self_reset::RxBlockAck);
            }
            nanRxBaRetire(ba,tid);
        }
    }
}

bool ItlIwx::nanRxBaService()
{
    auto &arm = activeTx;
    auto &ba = baStations[kgp_bz::NanPeerDataStation - awdl_ba::station];
    // The second peer's sessions are kept as the link's peer's are.
    auto &second = baStations[kgp_bz::NanSecondDataStation - awdl_ba::station];
    const uint64_t host = iwx_boot_time_ns();
    refreshBlockAckHealth(host);
    if (armTxPending() || privateRx.busy || arm.coverageTrial.timing.step || nanRxBaLeaving) return false;
    // Serialize all maintenance with the sleeping X worker.
    if (nanPeerTaskBusy) return false;
    if (ba.stationOwned && maintainPeerStation(ba,host)) return true;
    if (second.stationOwned && maintainPeerStation(second,host)) return true;
    nanRxBaMaintain(kgp_bz::NanPeerDataStation,nanRxBa[NanRxBaLinkPeer],host);
    nanRxBaMaintain(kgp_bz::NanSecondDataStation,nanRxBa[NanRxBaSecondPeer],host);
    if (arm.live && (arm.pause.active() || arm.syncDisabled || !awdlStationPrimary() || !rxHealthy())) return false;
    const bool taken = nanPeerState == kgp_bz::NanPeerAdded && nanLinkState == kgp_bz::NanLinkUp &&
        !nanPeerSwap && !nanPeerTaskBusy && !fNan[kgp_bz::NanRxBaOff];
    auto &dialog = arm.coverageTrial.declines.waiting;
    // The peer sends under a session we do not hold; it is told once.
    // A request that waits for its answer goes first.
    unsigned orphanTid = 0;
    if (taken && !dialog.received && nanRxBaOrphan.wants(orphanTid,host)) {
        uint64_t gp2;
        const bool sent = readExtendedGP2(arm.lastClock,gp2) && nanRxBaTell(orphanTid,gp2);
        nanRxBaOrphan.told(orphanTid,host,sent);
        if (sent) return true;
    }
    if (dialog.received && !dialog.considered) {
        // A request of a device that is being chosen as the peer,
        // or is chosen for this request, gets no answer; the device asks again.
        if (nanRxBaEarly(dialog.peer)) {
            arm.coverageTrial.declines.discard();
            return false;
        }
        // The second peer asks. Its sessions stand on its stations and are
        // served by the same code; nothing of the link's peer is touched.
        const bool fromSecond = nanSecond.added() && nanLinkState == kgp_bz::NanLinkUp && !fNan[kgp_bz::NanRxBaOff] &&
            nanSecond.is(dialog.peer) && (!second.stationOwned || kgp_bz::peerSame(second.peer,nanSecond.address,6));
        // Not while X stands or is about to begin; the request is then
        // refused below as that of any device that is not the link's peer.
        const bool secondTaken = fromSecond &&
            kgp_bz::NanSecondPeer::sessionAllowed(nanX.running() || nanX.settling,host,nanSecond.clearForXUntilNs);
        if (fromSecond && !secondTaken) ++nanSecond.log.refusedForX;
        if (secondTaken) {
            const auto refusedBefore = baStats.failures[awdl_ba::Allocation] + baStats.failures[awdl_ba::Status];
            const auto asked = dialog.received;
            const unsigned askedTid = dialog.tid();
            const bool served = servicePeerStation(second,dialog.peer);
            // As for the link's peer: a standing session the decided request did not make or renew goes.
            if (dialog.considered && dialog.received == asked && askedTid < 8 && second.stationOwned &&
                second.sessions[askedTid].allocationOwned && second.sessions[askedTid].request != asked) nanRxBaRetire(second,askedTid);
            // The device refusing a session of the second peer speaks against the second peer, not against block ack.
            if (baStats.failures[awdl_ba::Allocation] + baStats.failures[awdl_ba::Status] != refusedBefore) {
                nanSecond.hold(host);
                ++nanSecond.log.refused;
                nanSecond.log.refusedStep = kgp_bz::NanSecondPeer::SessionStep;
            }
            return served;
        }
        if (!taken || !kgp_bz::peerSame(dialog.peer,nanPeerAddress,6) ||
            (ba.stationOwned && !kgp_bz::peerSame(ba.peer,nanPeerAddress,6))) {
            if (taken) ++fNan[kgp_bz::NanRxBaOther];
            // The session the refused request is about does not stay.
            if (ba.stationOwned && dialog.tid() < 8 && kgp_bz::peerSame(dialog.peer,ba.peer,6)) nanRxBaRetire(ba,dialog.tid());
            dialog.structural = true;
            dialog.considered = true;
            return false;
        }
        const auto refused = baStats.failures[awdl_ba::Allocation] + baStats.failures[awdl_ba::Status];
        const auto asked = dialog.received;
        const unsigned askedTid = dialog.tid();
        const bool served = servicePeerStation(ba,dialog.peer);
        if (baStats.failures[awdl_ba::Allocation] + baStats.failures[awdl_ba::Status] != refused && !fNan[kgp_bz::NanRxBaOff]) {
            fNan[kgp_bz::NanRxBaOff] = kgp_bz::NanRxBaRefused;
            selfResetBegin(self_reset::RxBlockAck);
        }
        // The request was decided and the standing session of its
        // TID is not the one it made or renewed, so it was refused: that session goes.
        if (dialog.considered && dialog.received == asked && askedTid < 8 && ba.stationOwned &&
            ba.sessions[askedTid].allocationOwned && ba.sessions[askedTid].request != asked) nanRxBaRetire(ba,askedTid);
        return served;
    }
    if (ba.stationOwned && taken && servicePeerStation(ba,ba.peer)) return true;
    // Nothing of the second peer's sessions is renewed while X stands.
    return second.stationOwned && nanSecond.added() && nanLinkState == kgp_bz::NanLinkUp &&
        kgp_bz::NanSecondPeer::sessionAllowed(nanX.running() || nanX.settling,host,nanSecond.clearForXUntilNs) &&
        servicePeerStation(second,second.peer);
}

/* One session of the NAN peer's station goes: what its window
 * holds in order is handed on, and the usual way removes it, with its DELBA. The station
 * and the other sessions stay, and the peer is not marked as failed. */
void ItlIwx::nanRxBaRetire(BaStation &ba, unsigned tid)
{
    if (tid >= 8) return;
    auto &session = ba.sessions[tid];
    if (!session.allocationOwned || session.retiring) return;
    if (session.published && session.baid < IWX_MAX_BAID)
        baWindows[session.baid].flushOrdered([&](BaFrame *frame,bool incomplete) { emitReleasedFrame(ba,tid,frame,incomplete); });
    session.retiring = true;
    if (auto *state = nanRxBaOf(ba)) state->passSn[tid] = 0xffff;
    ++fNan[kgp_bz::NanRxBaRetired];
}

/* A frame under a session that is being removed, awaits a repair or is not yet published.
 * The device acknowledged it, so it is handed on in the order of arrival, behind what the
 * window still has to hand on. The repeat of the frame before it is dropped. Always true:
 * the frame is consumed. */
bool ItlIwx::nanRxBaPass(BaStation &ba, unsigned tid, const uint8_t *f, unsigned n, bool pad, uint64_t air, const iwx_rx_mpdu_desc &desc)
{
    using Drop = awdl_data::RxDrop;
    auto &session = ba.sessions[tid];
    if (n > IWX_RBUF_SIZE) { dataInput.reject(Drop::Oversize,true); return true; }
    const bool split = (desc.mac_flags2 & IWX_RX_MPDU_MFLG2_AMSDU) || (f[24]&0x80);
    const awdl_data::Subframe part{split,split && bool(desc.amsdu_info & IWX_RX_MPDU_AMSDU_LAST_SUBFRAME),
        split ? unsigned(desc.amsdu_info & IWX_RX_MPDU_AMSDU_SUBFRAME_IDX_MASK) : 0,
        bool(desc.mac_flags2 & IWX_RX_MPDU_MFLG2_AMSDU), rxFramePhy(desc)};
    const unsigned sn = (f[22]>>4)|(unsigned(f[23])<<4);
    auto *state = nanRxBaOf(ba);
    if (!state) { dataInput.reject(Drop::Tid); return true; } // only a NAN peer's station passes frames
    if (kgp_bz::nanRxBaRepeat(f[1]&8,sn,part.index,state->passSn[tid],state->passPart[tid])) {
        ++fNan[kgp_bz::NanRxBaPassRepeats];
        ++dataInput.duplicate;
        dataInput.reject(Drop::Duplicate);
        return true;
    }
    state->passSn[tid] = uint16_t(sn);
    state->passPart[tid] = uint8_t(part.index);
    auto *copy = static_cast<BaFrame *>(IOMalloc(sizeof(BaFrame)+n));
    if (!copy) { dataInput.reject(Drop::WindowMemory,true); return true; }
    // Distinguish BA bypass from actual window insertion.
    copy->receipt = nanIngress.take();
    copy->receipt.note(nan_path::Bypass);
    copy->air = air;
    copy->grant = activeTx.coverageTrial.coverage.request;
    copy->arrivedNs = iwx_boot_time_ns();
    copy->pad = pad;
    copy->size = n;
    copy->sub = part;
    memcpy(copy->bytes,f,n);
    ++fNan[kgp_bz::NanRxBaPassed];
    if (session.baid < IWX_MAX_BAID) {
        auto &window = baWindows[session.baid];
        while (window.waiting && dataInput.depth < dataInput.capacity) deliverReorderedFrame(ba,tid,window.pop());
        if (window.waiting || dataInput.depth == dataInput.capacity) { window.defer(copy); return true; }
    }
    deliverReorderedFrame(ba,tid,copy);
    return true;
}

/* The frame that deletes the peer's session for one TID, sent the way a
 * session of ours is deleted. No station of ours stands for the TID, so the sender gets a
 * record that carries only the peer's address. */
bool ItlIwx::nanRxBaTell(unsigned tid, uint64_t gp2)
{
    // Only the address is ever written: a fresh record here would cost 1.6 kB of kernel stack.
    memcpy(nanRxBaOrphanPeer.peer,nanPeerAddress,sizeof(nanRxBaOrphanPeer.peer));
    return sendDelba(nanRxBaOrphanPeer,tid,gp2);
}

/* A frame addressed to us, before the sessions see it. A data frame or a
 * block-ack request of the link's peer for a TID with no session of ours is counted
 * (NanRxBaOrphan); with a session the count is cleared. */
void ItlIwx::nanRxBaOrphanSeen(const uint8_t *f, unsigned n, bool aggregated)
{
    if (n < 26 || nanPeerState != kgp_bz::NanPeerAdded || nanPeerSwap || nanLinkState != kgp_bz::NanLinkUp ||
        !kgp_bz::peerSame(f+10,nanPeerAddress,6)) return;
    const bool request = f[0] == 0x84 && !(f[16]&2);
    const bool data = f[0] == 0x88 && !(f[1]&0x40) && kgp_bz::peerSame(f+16,kgp_bz::AwdlBssid,6);
    if (!request && !data) return;
    const unsigned tid = request ? f[17]>>4 : f[24]&15;
    if (tid >= 8) return;
    const auto &ba = baStations[kgp_bz::NanPeerDataStation - awdl_ba::station];
    if (ba.stationOwned && kgp_bz::peerSame(ba.peer,nanPeerAddress,6) && ba.sessions[tid].allocationOwned) { nanRxBaOrphan.held(tid); return; }
    if (request) nanRxBaOrphan.request(tid);
    else nanRxBaOrphan.data(tid,aggregated,f[1]&8,iwx_boot_time_ns());
}

/* In the gate, after the device removed the sessions (or went): what the block-ack path
 * holds of the borrowed station is dropped, as forgetPeerStations() does for every station. */
void ItlIwx::nanRxBaForget(unsigned data)
{
    auto &ba = baStations[data - awdl_ba::station];
    nanRxBaLeaving = false;
    if (data == kgp_bz::NanPeerDataStation) nanRxBaOrphan.forget(); // The count was about the peer that goes.
    if (!ba.stationOwned) return;
    for (unsigned tid = 0; tid < 8; ++tid) {
        const auto &session = ba.sessions[tid];
        if (!session.allocationOwned) continue;
        noteRxBaReleaseTime(ba,tid,iwx_boot_time_ns(),false,true);
        if (session.baid < IWX_MAX_BAID) baWindows[session.baid].clear(freeRxBaFrame);
    }
    withPeer([&](auto &p) { p.dataPeers.ownStation(ba.token,false); });
    ++baEvictions[unsigned(awdl_ba::Evict::Other)];
    awdl_tx::resetInPlace(ba);
    baStats.endAmp();
    if (baCurrent) --baCurrent;
}

// Service admitted dialogs first, then maintain each independent station.
bool ItlIwx::servicePeerStations()
{
    if (nanRouteService()) return true; // The route's own queue, before the refusal below.
    // With a NAN link, or a session still standing, the declared
    // peer's sessions are served; the refusal below stays for everything else.
    if (nanLinkState != kgp_bz::NanLinkIdle || baCurrent) return nanRxBaService();
    /* Without a NAN link there is no peer station and no RX block-ack session. On
     * firmware c107 the device took both, and then answered neither a peer's request to send nor its
     * block-ack request during a hold (two captures); a peer granted a session sent
     * aggregates into silence and lost sight of us. A declined peer sends single frames,
     * which the device acknowledges. */
    ++fBzArm[kgp_bz::ArmPeerRefused];
    return false;
}

// Validate this peer after each sleeping firmware command. Other peers retain their grants.
bool ItlIwx::servicePeerStation(BaStation &ba,const uint8_t *candidate)
{
    auto &a = activeTx;
    auto &waiting = a.coverageTrial.declines.waiting;
    StationService service{};
    service.station = &ba;
    service.candidate = candidate;
    service.host = iwx_boot_time_ns();
    if (ba.removal != awdl_ba::Evict::None) return false;
    if (!chooseDialogTid(service)) return false;
    auto &session = ba.sessions[service.tid < 8 ? service.tid : 0];
    service.session = &session;
    findRequester(service);
    if (!peerHealthAllows(service) || !stationCanBeServed(service) || !requestNeedsService(service)) return false;
    nameReinstallCause(service);
    service.addTimeUs = session.addTimeUs;
    if (service.replace && !drainBeforeReplace(service)) return false;
    service.arm = a.epoch;
    if (service.pending) waiting.considered = true;
    rxBusy(awdl_session::PeerBa);
    service.newStation = !ba.stationOwned;
    if (service.replace && !retireReplacedSession(service)) return true;
    if (service.newStation) installPeerStation(service);
    service.requestStamp = service.pending ? service.request.received : 0;
    confirmStationAfterSleep(service);
    const bool haveTime = !service.replace || !service.pending || timeForCommands(service,1);
    if ((service.pending || service.repairing) && haveTime && ba.stationOwned && ba.removal == awdl_ba::Evict::None && !session.retiring)
        allocateRxBa(service);
    if (ba.removal != awdl_ba::Evict::None) removePeerStation(ba);
    else if (session.retiring && !session.published) removeRxBaSession(ba,service.tid,service.repairing);
    rxBusy(0);
    getMainCommandGate()->commandWakeup(&privateRx.busy);
    return true; // Resample GP2, the slot, the request deadline and all TX fences after sleeping.
}

/* Which TID this service is for: the dialog that waits, or else the first repair a BAR
 * left. False: the waiting dialog names no TID we serve. */
bool ItlIwx::chooseDialogTid(StationService &service)
{
    auto &ba = *service.station;
    auto &waiting = activeTx.coverageTrial.declines.waiting;
    // Raw BARs and release notifications only queue work. A wire dialog takes priority.
    service.tid = waiting.tid();
    service.pending = waiting.received && !waiting.considered;
    if (!waiting.received && ba.stationOwned) {
        for (unsigned i=0; i<8; ++i) {
            if (!ba.barRepair[i].parameter()) continue;
            service.repairing = true;
            service.tid = i;
            break;
        }
    }
    if (service.tid >= 8 && waiting.received && !waiting.considered) {
        waiting.considered = true;
        waiting.structural = true;
        ++baStats.failures[awdl_ba::Capability];
        ++baStats.failures[awdl_ba::Parameters];
        return false;
    }
    return true;
}

/* Under the peer lock: who asked, when its data was last heard and where its clock
 * started; then whether that is the peer this station is for. */
void ItlIwx::findRequester(StationService &service)
{
    auto &ba = *service.station;
    auto &waiting = activeTx.coverageTrial.declines.waiting;
    withPeer([&](auto &input) {
        service.token = selectAddbaRequester(ba,service.candidate,input,service.host,service.peer);
        memcpy(service.root,input.air.master.a.root,sizeof(service.root));
        const auto &heard = input.dataPeers.peers[service.token%32];
        if (service.token && heard.token == service.token) {
            service.received = heard.lastDataNs;
            // The same lookup as at the doorbell: the transmitter's own clock, in any tree.
            if (const auto *track = input.air.transmitter(heard.ta)) service.clockStart = track->clockStart;
        }
        // The station follows its transmitter across root changes. The root is diagnostic.
        if (service.token && ba.stationOwned && service.token == ba.token && !awdl_air::same(service.root,ba.root)) {
            memcpy(ba.root,service.root,sizeof(ba.root));
            ba.rootSinceNs = iwx_boot_time_ns();
            ++baStats.stationRootChange;
        }
    });
    service.samePeer = service.token && (!ba.stationOwned || ba.token == service.token) && !(service.peer[0]&1) && memcmp(service.peer,privateRx.ap,6) &&
        memcmp(service.peer,privateRx.vif,6) && memcmp(service.peer,com.sc_ic.ic_myaddr,6) && (!service.pending || !memcmp(waiting.peer,service.peer,6));
}

/* A peer whose agreements failed is served again only when a reinstall is allowed. A
 * repeated ADDBA is counted here. */
bool ItlIwx::peerHealthAllows(StationService &service)
{
    auto &ba = *service.station;
    auto &session = *service.session;
    auto &waiting = activeTx.coverageTrial.declines.waiting;
    if (service.samePeer) {
        auto &health = peerBlockAckHealth(service.token);
        if (service.pending) {
            if (health.removalNs && health.removalNs >= health.failureNs && service.host >= health.removalNs &&
                service.host-health.removalNs >= 2*awdl_ba::secondNs)
                health.clear(awdl_ba::FreshClear,baStats.clears);
            // A repeated ADDBA is normally the peer retrying a response it did not
            // receive. Only a third repeat within 10 s without a published agreement is a failure.
            if (!session.published && health.declineRun[service.tid] < health.maxDeclines && health.acceptedNs[service.tid] >= service.clockStart &&
                health.repeated(service.tid,service.host)) {
                ++baStats.repeatedAddba;
                if (health.noteRepeat(service.tid,service.host)) noteRxBaFailure(service.token,service.tid,awdl_ba::ReAddba);
            }
        }
        const bool reinstall = !ba.stationOwned && health.canReinstall(service.root);
        if (health.failed && !reinstall && (!service.pending || health.blocks(service.tid))) {
            if (service.pending) waiting.considered = true;
            return false;
        }
    }
    return true;
}

/* The station can take commands now: the right peer, past its retry time, and a device
 * that has room for the station. A waiting dialog is counted by what stood in the way. */
bool ItlIwx::stationCanBeServed(StationService &service)
{
    auto &ba = *service.station;
    auto &waiting = activeTx.coverageTrial.declines.waiting;
    if (!service.samePeer || service.host < ba.retryNs || !rxLifetime() || fBzFault ||
        com.sc_capa_num_stations <= int(peerStationId(ba)) ||
        !isset(com.sc_enabled_capa,IWX_UCODE_TLV_CAPA_BAID_ML_SUPPORT)) {
        if (service.pending) {
            waiting.structural = !service.samePeer || service.host >= ba.retryNs;
            if (!service.samePeer) {
                countUnknownDialogPeer(waiting.peer);
                ++baStats.failures[awdl_ba::Lifetime];
            } else ++baStats.failures[service.host < ba.retryNs ? awdl_ba::Busy :
                !rxLifetime() || fBzFault ? awdl_ba::Lifetime : awdl_ba::Capability];
            waiting.considered = true;
        }
        return false;
    }
    return true;
}

/* Whether the request needs commands at all: an agreement that already matches is only
 * noted, a request we cannot serve is counted, and nothing is sent while the arm drains,
 * pauses or lacks coverage. */
bool ItlIwx::requestNeedsService(StationService &service)
{
    auto &ba = *service.station;
    auto &session = *service.session;
    auto &a = activeTx;
    auto &waiting = activeTx.coverageTrial.declines.waiting;
    service.replace = (service.pending || service.repairing) && session.published && ba.token == service.token &&
        ownsRxBaSession(ba,service.tid) && (service.repairing || (waiting.parameter() & 2));
    if (service.repairing && session.allocationOwned && !service.replace) return false;
    if (service.replace && service.pending && session.request && !ba.barRepair[service.tid].parameter() && session.matches(waiting) &&
        !session.clockDetached && service.clockStart <= session.clockStart) {
        session.request = waiting.received;
        waiting.considered = true;
        return false;
    }
    if (service.pending && (!(waiting.parameter()&2) || waiting.tid() > 7 || (session.allocationOwned && !service.replace))) {
        waiting.structural = !(waiting.parameter()&2);
        if (waiting.structural) ++baStats.failures[awdl_ba::Capability];
        ++baStats.failures[session.allocationOwned ? awdl_ba::Busy : awdl_ba::Parameters];
        waiting.considered = true;
        return false;
    }
    if (!service.pending && !service.repairing && (ba.stationOwned || waiting.considered || (peerBlockAckHealth(service.token).lastProbe && service.received <= peerBlockAckHealth(service.token).lastProbe)))
        return false;
    if (a.owner.drainSinceNs || a.owner.settleUntilUs) return false;
    if (!a.coverageTrial.coverage.up || a.pause.active() || privateRx.windowsRetired) return false;
    return true;
}

/* Why an agreement is installed again, for the counters. Changes that come together are
 * counted as the sequence number first, then the dialog, then the parameters. */
void ItlIwx::nameReinstallCause(StationService &service)
{
    auto &ba = *service.station;
    auto &session = *service.session;
    auto &waiting = activeTx.coverageTrial.declines.waiting;
    service.request = service.repairing ? ba.barRepair[service.tid] : waiting;
    // Attribute simultaneous changes to SSN first, then dialog, then negotiated parameters.
    service.cause = StationService::ClockReset;
    if (service.repairing) service.cause = StationService::BarReset;
    else if (session.ssn != service.request.ssn) service.cause = StationService::SsnChange;
    else if (session.dialogToken != service.request.token || !session.request) service.cause = StationService::DialogChange;
    else if (!session.matches(service.request)) service.cause = StationService::ParameterChange;
    else if (ba.barRepair[service.tid].parameter()) service.cause = StationService::BarReset;
}

/* True while the given number of commands, at the duration of the last ADD, and the
 * reply still fit into the time the peer waits for its answer. */
bool ItlIwx::timeForCommands(StationService &service, unsigned commands)
{
    auto &a = activeTx;
    uint64_t now;
    if (!readExtendedGP2(a.lastClock,now) || now < service.request.received) return false;
    const auto replyUs = 1024 + 2*awdl_tx::ofdm6(33,0).us + awdl_tx::flushMarginUs;
    return now-service.request.received + commands*service.addTimeUs + replyUs <= 10000;
}

/* Before an agreement is replaced its window is emptied in order. False: frames still
 * wait, or the reply would come too late. */
bool ItlIwx::drainBeforeReplace(StationService &service)
{
    auto &ba = *service.station;
    auto &session = *service.session;
    auto &waiting = activeTx.coverageTrial.declines.waiting;
    // Reserve response airtime and use the previous successful ADD duration for command headroom.
    if (service.pending && !timeForCommands(service,2)) { waiting.considered = true; return false; }
    auto &window = baWindows[session.baid];
    window.flushOrdered([&](BaFrame *frame,bool incomplete) { emitReleasedFrame(ba,service.tid,frame,incomplete); });
    while (window.waiting && dataInput.depth < dataInput.capacity) deliverReorderedFrame(ba,service.tid,window.pop());
    if (window.waiting || session.retiring) return false;
    return true;
}

/* Removes the agreement that is replaced. False: its removal is under way and this
 * service ends; the next one goes on. */
bool ItlIwx::retireReplacedSession(StationService &service)
{
    auto &ba = *service.station;
    auto &session = *service.session;
    session.retiring = true; // Reject old descriptors while REMOVE sleeps.
    if (removeRxBaSession(ba,service.tid,true)) {
        rxBusy(0);
        getMainCommandGate()->commandWakeup(&privateRx.busy);
        return false;
    }
    if (service.pending) ba.barRepair[service.tid] = {};
    return true;
}

/* Adds the peer's station on the device, or adopts the one the NAN link holds. */
void ItlIwx::installPeerStation(StationService &service)
{
    auto &ba = *service.station;
    peerBlockAckHealth(service.token).lastProbe = service.host;
    ba.generation = com.sc_generation;
    ba.reset = fPc1ResetEpoch;
    iwx_sta_cfg_cmd cmd{};
    cmd.sta_id = htole32(peerStationId(ba));
    cmd.link_id = htole32(awdl_ba::link);
    cmd.station_type = htole32(IWX_STATION_TYPE_PEER);
    memcpy(cmd.peer_link_address,service.peer,6);
    memcpy(cmd.peer_mld_address,service.peer,6);
    int err = 0;
    // The NAN peer's data station stands already.
    if (nanRxBaOf(ba)) ++fNan[kgp_bz::NanRxBaAdopted];
    else
    err = sendPeerStationCommand(false,iwx_cmd_id(IWX_STA_CONFIG_CMD,IWX_MAC_CONF_GROUP,0),
                           &cmd,sizeof(cmd),false,service.status);
    if (err) {
        if (err == EPROTO && rxLifetime()) {
            ba.stationOwned = true;
            ba.removal = awdl_ba::Evict::Rollback;
            ++baCurrent;
        }
        ++baStats.station[1];
        ++baStats.failures[awdl_ba::Station];
        ba.retryNs = service.host+1000000000ULL;
    } else {
        ++baStats.station[0];
        if (++baCurrent > baPeak) baPeak = baCurrent;
        baLastId = peerStationId(ba);
        ba.stationOwned = true;
        ba.installedNs = service.host;
        memcpy(ba.root,service.root,sizeof(ba.root));
        ba.rootSinceNs = iwx_boot_time_ns();
        ba.token = service.token;
        withPeer([&](auto &input) { input.dataPeers.ownStation(service.token,true,service.host); });
        ba.arm = service.arm;
        memcpy(ba.peer,service.peer,6);
    }
}

/* The command slept: the station must still belong to the same peer, root and arm. */
void ItlIwx::confirmStationAfterSleep(StationService &service)
{
    auto &ba = *service.station;
    auto &session = *service.session;
    auto &a = activeTx;
    if (ba.stationOwned && !peerStationStillCurrent(ba,service.peer,service.token,service.arm,service.requestStamp)) {
        if (session.published && ba.arm == a.epoch) noteRxBaFailure(ba.token,service.tid,awdl_ba::Teardown);
        session.retiring = true;
        if (service.newStation) ba.removal = awdl_ba::Evict::Rollback;
        ++baStats.failures[awdl_ba::Generation];
    } else if (service.newStation && ba.stationOwned && ba.removal == awdl_ba::Evict::None && !session.retiring) {
        // The same peer, root and arm still own the successful STA_CONFIG after the sleep.
        auto &health = peerBlockAckHealth(service.token);
        health.clear(awdl_ba::ReinstallClear,baStats.clears);
    }
}

/* Asks the device for the agreement and judges its answer. An answer that cannot be
 * used retires the session, and a station added for it is rolled back. */
void ItlIwx::allocateRxBa(StationService &service)
{
    auto &ba = *service.station;
    auto &session = *service.session;
    iwx_rx_baid_cfg_cmd cmd{};
    cmd.action = htole32(IWX_RX_BAID_ACTION_ADD);
    // For both stations as soon as the X station stands, so that X opens
    // with sessions that fit (nan_service::SessionTurnover).
    session.stationMask = session.mask(peerStationId(ba),nanXStationStands());
    cmd.u.alloc.sta_id_mask = htole32(session.stations(peerStationId(ba)));
    cmd.u.alloc.tid = service.request.tid();
    cmd.u.alloc.ssn = htole16(service.request.ssn);
    cmd.u.alloc.win_size = htole16(service.request.window());
    const auto addStart = iwx_boot_time_ns();
    const int err = sendPeerStationCommand(false,iwx_cmd_id(IWX_RX_BAID_ALLOCATION_CONFIG_CMD,IWX_DATA_PATH_GROUP,0),
                           &cmd,sizeof(cmd),true,service.status);

    if (!err && service.status < IWX_RX_REORDER_DATA_INVALID_BAID) {
        // REMOVE addresses the private (station,TID), even on a conflicting reply.
        session.allocationOwned = true;
        ++baStats.allocation[0];
    }
    if (err == EPROTO && rxLifetime()) session.allocationOwned = true; // unknown ID, REMOVE by mask/TID
    const bool stillCurrent = peerStationStillCurrent(ba,service.peer,service.token,service.arm,service.requestStamp);
    if (err || service.status >= IWX_MAX_BAID || !session.allocationOwned ||
        peerStationOfBaid(service.status) || com.sc_rxba_data[service.status].baid != IWX_RX_REORDER_DATA_INVALID_BAID || !stillCurrent) {
        ++baStats.allocation[2];
        ++baStats.failures[err ? awdl_ba::Allocation : !stillCurrent ? awdl_ba::Generation : awdl_ba::Status];
        ba.retryNs = service.host+1000000000ULL;
        session.retiring = true;
        if (service.newStation) ba.removal = awdl_ba::Evict::Rollback;
    } else adoptAllocation(service,addStart);
}

/* The device gave a usable agreement: the session takes the request's values. */
void ItlIwx::adoptAllocation(StationService &service, uint64_t addStart)
{
    auto &ba = *service.station;
    auto &session = *service.session;
    if (session.stationMask==session.mask(10,true)) ++continuity.log.dualAdds;
    session.baid = service.status;
    session.request = service.requestStamp;
    session.dialogToken = service.request.token;
    session.parameters = service.request.parameter();
    session.clockStart = service.clockStart;
    session.addTimeUs = (iwx_boot_time_ns()-addStart+999)/1000;
    dataInput.resetTid(service.token,service.tid);
    if (service.replace || service.repairing) {
        if (service.cause == StationService::ClockReset) ++baStats.clockReinstall;
        else ++baStats.reinstall[service.cause];
    }
    ba.barRepair[service.tid] = {};
    session.published = service.repairing; // BAR repairs continue the already published agreement.
    session.ssn = baWindows[service.status].head = service.request.ssn;
    session.window = baWindows[service.status].size = service.request.window();
    session.timeoutNs = uint64_t(service.request.timeout)*1024000;
    session.lastRx = service.host;
}

// Release exactly the storage allocated for one RX_MPDU descriptor.
void ItlIwx::freeRxBaFrame(BaFrame *frame)
{
    frame->receipt.note(nan_path::BaDrop); // Unconsumed on discard or teardown.
    IOFree(frame,sizeof(*frame)+frame->size);
}

// Preserve BA release order while the bounded ifnet FIFO drains.
void ItlIwx::emitReleasedFrame(BaStation &ba,unsigned tid,BaFrame *frame,bool incomplete)
{
    noteRxBaReleaseTime(ba,tid,iwx_boot_time_ns(),true,false);
    if (incomplete) ++baStats.amsduIncomplete;
    auto &window = baWindows[ba.sessions[tid].baid];
    if (window.waiting || dataInput.depth == dataInput.capacity) window.defer(frame);
    else deliverReorderedFrame(ba,tid,frame);
}

// Validate the original grant at delivery. Each split body is decoded independently.
void ItlIwx::deliverReorderedFrame(BaStation &ba,unsigned tid,BaFrame *frame)
{
    const auto &session = ba.sessions[tid];
    using Reason = awdl_data::RxDrop;
    const auto &coverage = activeTx.coverageTrial.coverage;
    // The frame waited across a renewal of the coverage session.
    auto prior = awdl_ba::Prior::Other;
    if (frame->grant != coverage.request)
        prior = awdl_ba::priorSession(frame->grant,coverage.previousRequest,frame->arrivedNs,iwx_boot_time_ns(),ba.rootSinceNs);
    unsigned outcome = 8;
    // On the NAN peer's station a frame is handed on while its
    // session is being removed or is not yet published.
    const bool passes = nanRxBaOf(ba) != nullptr;
    // A frame of the link is not bound to the session it came in.
    if (passes && activeTx.live) prior = awdl_ba::Prior::Accept;
    if (session.retiring && !passes) { outcome = 1; dataInput.reject(Reason::Retiring); }
    else if (!session.published && !passes) { outcome = 2; dataInput.reject(Reason::Unpublished); }
    else if (!activeTx.live) { outcome = 3; dataInput.reject(Reason::Inactive); }
    else if (ba.arm != activeTx.epoch) { outcome = 4; dataInput.reject(Reason::ArmEpoch); }
    else if (frame->grant != coverage.request && prior != awdl_ba::Prior::Accept) {
        if (prior != awdl_ba::Prior::Other) ++baStats.sessionEdge[prior == awdl_ba::Prior::Root ? 2 : 3];
        outcome = 5;
        dataInput.reject(Reason::Grant);
    }
    else if (!rxLifetime()) { outcome = 6; dataInput.reject(Reason::Lifetime); }
    else if (!dataPeerToken(ba.peer,ba.token,DataCheck::Recheck)) { outcome = 7; dataInput.reject(Reason::Unknown); }
    else if (queueReceivedData(frame->bytes,frame->size,frame->pad,frame->air,frame->sub,true,
                          frame->grant != coverage.request)) {
        outcome = 0;
        ++baStats.released;
    }
    frame->receipt.note(nan_path::Released);
    if (!outcome) dataInput.admitted(frame->receipt.take());
    else if (outcome == 8) frame->receipt.take().note(nan_path::QueueDrop);
    ++baStats.releaseOutcome[outcome];
    freeRxBaFrame(frame);
}

// Hand on what the windows released while the queue was full, and age every window that
// holds frames. Runs in the handoff pass, which the receive path wakes for the next timeout.
// The work is bounded by the queue depth and by one pass over each owned window.
void ItlIwx::ageReorderWindows()
{
    if (!activeTx.live || activeTx.pause.active() || !rxLifetime()) return;
    const auto host = iwx_boot_time_ns();
    uint64_t due = 0;
    for (auto &station : baStations) {
        if (!station.stationOwned || station.removal != awdl_ba::Evict::None) continue;
        for (unsigned tid=0; tid<8; ++tid) {
            auto &session = station.sessions[tid];
            if (!session.allocationOwned || !session.published || session.retiring || !ownsRxBaSession(station,tid)) continue;
            auto &window = baWindows[session.baid];
            window.holds = &baStats.holds;
            while (window.waiting && dataInput.depth < dataInput.capacity) deliverReorderedFrame(station,tid,window.pop());
            if (AWDL_PART_REORDER_TIMEOUT)
                window.expire(host,[&](BaFrame *frame,bool incomplete) { emitReleasedFrame(station,tid,frame,incomplete); });
            const auto next = window.nextTimeout();
            if (next && (!due || next < due)) due = next;
        }
    }
    if (due && AWDL_PART_REORDER_TIMEOUT)
        awdl_peer::wakePeer(*this,host,due > host ? unsigned((due-host+999)/1000) : 1000);
}

// Coalesce both BAR observations until the worker can replace the firmware window.
void ItlIwx::noteBlockAckRequest(BaStation &ba,unsigned tid,unsigned ssn,bool notification)
{
    if (!ownsRxBaSession(ba,tid) || !ba.sessions[tid].published || ba.removal != awdl_ba::Evict::None ||
        !activeTx.live || activeTx.pause.active() || !rxLifetime()) return;
    auto &session = ba.sessions[tid];
    auto &repair = ba.barRepair[tid];
    if (repair.parameter()) return;
    const unsigned firmwareHead = session.clockDetached ? session.previousHead : baWindows[session.baid].head;
    const unsigned behind = (firmwareHead-ssn)&4095;
    if (behind >= 64 && behind < 2048) {
        ++baStats.staleBar;
        baStats.lastStaleBarNs = iwx_boot_time_ns();
        repair.ssn = ssn;
        repair.token = session.dialogToken;
        repair.params[0] = uint8_t(session.parameters);
        repair.params[1] = uint8_t(session.parameters>>8);
        repair.timeout = unsigned(session.timeoutNs/1024000);
        return;
    }
    // Only repeated BARs without sequence progress vote for the old burst fallback.
    auto &times = session.barTimes[notification];
    if (session.lastBar[notification] != ssn) times[0] = times[1] = 0;
    session.lastBar[notification] = ssn;
    const auto now = iwx_boot_time_ns();
    if (times[0] && now >= times[0] && now-times[0] <= 2*awdl_ba::secondNs)
        noteRxBaFailure(ba.token,tid,awdl_ba::BarBurst);
    times[0] = times[1];
    times[1] = now;
}

bool ItlIwx::advanceRxBaWindow(unsigned id,unsigned nssn,bool bar,unsigned sta,unsigned tid)
{
    unsigned assignedTid = 0;
    auto *station = peerStationOfBaid(id,&assignedTid);
    if (!station || id >= IWX_MAX_BAID ||
        com.sc_rxba_data[id].baid != IWX_RX_REORDER_DATA_INVALID_BAID) return false;
    auto &ba = *station;
    auto &session = ba.sessions[assignedTid];
    if (bar && (!session.accepts(peerStationId(ba),sta) || tid != assignedTid)) return false;
    if (session.published && !session.retiring && rxLifetime() && activeTx.live && !activeTx.pause.active()) {
        noteRxBaReleaseTime(ba,assignedTid,iwx_boot_time_ns(),false,false);
        if (session.retiring) return true;
        if (bar) {
            ++baStats.bar;
            noteBlockAckRequest(ba,assignedTid,nssn,true);
        }
        if (ba.barRepair[assignedTid].parameter() || session.retiring || (session.clockDetached && !bar)) return true;
        auto emit = [&](BaFrame *frame,bool incomplete) { emitReleasedFrame(ba,assignedTid,frame,incomplete); };
        baWindows[id].holds = &baStats.holds;
        baWindows[id].clock = iwx_boot_time_ns();
        baWindows[id].advance(nssn,emit);
        baWindows[id].ready(emit);
    }
    return true;
}

// Classify addressed RX_MPDU descriptors at their on-air GP2. One PPDU contributes one aggregate sample.
void ItlIwx::classifyRxFrameWindow(const uint8_t *frame, unsigned length, const iwx_rx_mpdu_desc &desc,
                              uint64_t air, bool served)
{
    if (length < 16) return; // RTS, BAR and QoS all carry a transmitter address.
    awdl_ba::RxFrame kind;
    const auto host = iwx_boot_time_ns();
    switch (frame[0]) {
    case 0xb4: kind = awdl_ba::Rts; break; // 802.11 RTS
    case 0x84: // BAR includes the BAR control and starting sequence fields.
        if (length < 20) return;
        kind = awdl_ba::Bar;
        break;
    case 0x88: { // QoS data
        if (length < 26) return;
        const unsigned phy = le16toh(desc.phy_info);
        if (phy & IWX_RX_MPDU_PHY_AMPDU) {
            const bool toggle = phy & IWX_RX_MPDU_PHY_AMPDU_TOGGLE;
            if (rxAggregateSeen && rxAggregateArm == activeTx.epoch &&
                rxAggregateGp2 == uint32_t(air) && rxAggregateToggle == toggle) return;
            rxAggregateSeen = true;
            rxAggregateArm = activeTx.epoch;
            rxAggregateGp2 = uint32_t(air);
            rxAggregateToggle = toggle;
            kind = awdl_ba::AggregateFirst;
        } else {
            if ((desc.mac_flags2 & IWX_RX_MPDU_MFLG2_AMSDU) &&
                !(desc.amsdu_info & IWX_RX_MPDU_AMSDU_LAST_SUBFRAME)) return;
            kind = awdl_ba::SingleQos;
        }
        break;
    }
    default: return;
    }
    const int64_t offsetNs = int64_t(int32_t(uint32_t(air)-uint32_t(activeTx.lastClock)))*1000;
    const auto sampleNs = activeTx.clockSampleNs && int64_t(activeTx.clockSampleNs)+offsetNs > 0 ?
        uint64_t(int64_t(activeTx.clockSampleNs)+offsetNs) : host;
    bool rootAw = false, replySlot = false;
    withPeer([&](auto &peer) {
        rootAw = peer.air.master.window(uint32_t(air),sampleNs,false) != 0;
        auto advertised = activeTx.coverageTrial.advertised;
        if (advertised.role != Mode::Follower || !advertised.opening || air < advertised.opening) return;
        const auto native = servedSlots(peer.txPlan(sampleNs));
        const bool bridge = peer.txTransition(sampleNs);
        advertised.mask &= bridge ? native : uint16_t(peer.retainedSlots & native);
        const auto *sender = peer.air.peer(frame+10);
        replySlot = native && sender && sender->window(uint32_t(air),sampleNs,true) &&
            (advertised.replySlots(bridge,peer.removedSlots) & (1u<<advertised.slotAt(air)));
    });
    ++baStats.rxWindows[kind][awdl_ba::classify(served,rootAw,replySlot)];
}

unsigned ItlIwx::aggregateAckCost(const uint8_t *f,unsigned n,const iwx_rx_mpdu_desc &desc,unsigned conservative)
{
    const unsigned word = le32toh(desc.reorder_data);
    const unsigned id = (word & IWX_RX_MPDU_REORDER_BAID_MASK)>>IWX_RX_MPDU_REORDER_BAID_SHIFT;
    const unsigned phy = le16toh(desc.phy_info);
    const unsigned status = le32toh(desc.status);
    unsigned tid = 0;
    const auto *station = peerStationOfBaid(id,&tid);
    if (!station) return conservative;
    const auto &ba = *station;
    const auto &session = ba.sessions[tid];
    if (!(phy & IWX_RX_MPDU_PHY_AMPDU) || !session.published || session.retiring || !session.routed(id) ||
        !(status & IWX_RX_MPDU_RES_STATUS_SRC_STA_FOUND) ||
        !session.accepts(peerStationId(ba),(status & IWX_RX_MPDU_RES_STATUS_STA_ID_MSK)>>24) ||
        n < 26 || f[0] != 0x88 || (f[24]&15) != tid || memcmp(f+10,ba.peer,6) ||
        memcmp(f+16,activeTx.bssid,6) || (desc.mac_flags2 & IWX_RX_MPDU_MFLG2_AMSDU))
        return conservative;
    const auto gp2 = le32toh(desc.v3.gp2_on_air_rise);
    const bool toggle = phy & IWX_RX_MPDU_PHY_AMPDU_TOGGLE;
    if (baStats.ampGp2 != gp2 || baStats.toggle != toggle || baStats.ampCount == 64)
        baStats.endAmp();
    baStats.ampGp2 = gp2;
    baStats.toggle = toggle;
    baStats.rates.note(rxFrameRate(desc));
    return ++baStats.ampCount == 1 ? conservative : 0;
}

bool ItlIwx::takePeerStationFrame(const uint8_t *f,unsigned n,bool pad,uint64_t air,const iwx_rx_mpdu_desc &desc)
{
    StationFrame incoming{};
    incoming.f = f;
    incoming.n = n;
    incoming.pad = pad;
    incoming.air = air;
    incoming.desc = &desc;
    // Orphaned private BA descriptors must never fall through to the unordered path.
    incoming.owner = le32toh(desc.status);
    incoming.rxId = (le32toh(desc.reorder_data) & IWX_RX_MPDU_REORDER_BAID_MASK)>>IWX_RX_MPDU_REORDER_BAID_SHIFT;
    incoming.station = incoming.n >= 16 ? peerStationFor(incoming.f+10) : nullptr;
    incoming.stationId = (incoming.owner & IWX_RX_MPDU_RES_STATUS_STA_ID_MSK)>>24;
    if (!descriptorMatchesStation(incoming)) return incoming.taken;
    if (!incoming.station) return false;
    if (!frameIsNoDelba(incoming)) return incoming.taken;
    if (incoming.f[0] != 0x88 || incoming.n < 26) return false;
    incoming.tid = incoming.f[24]&15;
    incoming.word = le32toh(desc.reorder_data);
    incoming.id = incoming.rxId;
    if (!frameRoutedToSession(incoming)) return incoming.taken;
    judgeFrame(incoming);
    ageWindowOfRefused(incoming);
    if (!refusalLeavesFrame(incoming) || !frameFitsWindow(incoming)) return incoming.taken;
    incoming.now = iwx_boot_time_ns();
    if (!clockRestartAllowsFrame(incoming) || !frameIsNotOld(incoming)) return incoming.taken;
    insertIntoWindow(incoming);
    return true;
}

/* Notes whether takePeerStationFrame took the frame, where a step decides it. Always
 * false, so a step can return with it. */
bool ItlIwx::frameEnds(StationFrame &incoming, bool taken)
{
    incoming.taken = taken;
    return false;
}

/* A descriptor that names an agreement of ours must belong to the station of its sender;
 * an orphaned one is rejected and never reaches the unordered path. */
bool ItlIwx::descriptorMatchesStation(StationFrame &incoming)
{
    using Reason = awdl_data::RxDrop;
    if (incoming.f[0] == 0x88 && incoming.rxId != IWX_RX_REORDER_DATA_INVALID_BAID &&
        (incoming.owner & IWX_RX_MPDU_RES_STATUS_SRC_STA_FOUND) && incoming.stationId >= awdl_ba::station) {
        if (!incoming.station) { dataInput.reject(Reason::OrphanStation); return frameEnds(incoming,true); }
        unsigned assigned = 0;
        if (peerStationOfBaid(incoming.rxId,&assigned) != incoming.station) { dataInput.reject(Reason::OrphanBaid); return frameEnds(incoming,true); }
        if (!incoming.station->sessions[assigned].accepts(peerStationId(*incoming.station),incoming.stationId)) {
            dataInput.reject(Reason::StationId);
            return frameEnds(incoming,true);
        }
    }
    return true;
}

/* A DELBA from the peer ends the agreement it names. */
bool ItlIwx::frameIsNoDelba(StationFrame &incoming)
{
    auto &ba = *incoming.station;
    const unsigned offset = 24+((incoming.f[1]&0x80) ? 4 : 0)+(incoming.pad ? 2 : 0);
    if (incoming.f[0] == 0xd0 && !(incoming.f[1]&0x47) && incoming.n >= offset+6 && !(incoming.f[22]&15) &&
        !memcmp(incoming.f+16,activeTx.bssid,6) && incoming.f[offset]==3 && incoming.f[offset+1]==2 &&
        (incoming.f[offset+3]&8) && (incoming.f[offset+3]>>4)<8 && ba.sessions[incoming.f[offset+3]>>4].allocationOwned) {
        ++baStats.delba[0];
        // The station of the peer queue loses only this session.
        if (stationKeptForPeerQueue(ba)) ba.sessions[incoming.f[offset+3]>>4].retiring = true;
        else ba.removal = awdl_ba::Evict::Delba;
        return frameEnds(incoming,true);
    }
    return true;
}

/* Finds the station's agreement for the frame's TID. Plain data without an agreement of
 * ours is left to the caller. */
bool ItlIwx::frameRoutedToSession(StationFrame &incoming)
{
    auto &ba = *incoming.station;
    using Reason = awdl_data::RxDrop;
    if (incoming.tid >= 8 || !ba.sessions[incoming.tid].routed(incoming.id)) {
        if (peerStationOfBaid(incoming.id) != incoming.station) return frameEnds(incoming,false); // Plain data has no private BAID.
        dataInput.reject(Reason::Tid);
        return frameEnds(incoming,true);
    }
    incoming.session = &ba.sessions[incoming.tid];
    incoming.nanState = nanRxBaOf(ba);
    if (auto *nanState = incoming.nanState) { ++fNan[kgp_bz::NanRxBaFrames]; nanState->heard |= uint8_t(1u << incoming.tid); }
    return true;
}

/* Names the first reason to refuse the frame, or none. */
void ItlIwx::judgeFrame(StationFrame &incoming)
{
    auto &ba = *incoming.station;
    auto &session = *incoming.session;
    auto *nanState = incoming.nanState;
    using Reason = awdl_data::RxDrop;
    if (session.retiring || ba.barRepair[incoming.tid].parameter()) incoming.refusal = Reason::Retiring;
    else if (!session.published) incoming.refusal = Reason::Unpublished;
    else if (!rxLifetime()) incoming.refusal = Reason::Lifetime;
    else if (privateRx.closing) incoming.refusal = Reason::Closing;
    else if (activeTx.pause.active()) incoming.refusal = Reason::Paused;
    else if (!activeTx.coverageTrial.coverage.live(incoming.air) &&
             !(AWDL_PART_PRIOR_SESSION && activeTx.coverageTrial.coverage.tail(incoming.air))) incoming.refusal = Reason::Outside;
    // On the link the device receives and acknowledges between two
    // sessions of the host as well; the frame is taken.
    if (incoming.refusal == Reason::Outside && nanState && activeTx.live) {
        incoming.refusal = Reason::Count;
        ++fNan[kgp_bz::NanRxBaBetween];
    }
    else if (!(incoming.owner & IWX_RX_MPDU_RES_STATUS_SRC_STA_FOUND)) incoming.refusal = Reason::StationMissing;
    else if (!session.accepts(peerStationId(ba),incoming.stationId)) incoming.refusal = Reason::StationId;
    else if (memcmp(incoming.f+16,activeTx.bssid,6)) incoming.refusal = Reason::Bssid;
}
/* The receive path ages the window as well, with or without a coverage session, and a
 * frame refused for arriving outside one leaves no hole: the device acknowledged it and
 * the peer will not send it again. */
void ItlIwx::ageWindowOfRefused(StationFrame &incoming)
{
    auto &ba = *incoming.station;
    auto &session = *incoming.session;
    using Reason = awdl_data::RxDrop;
    if ((incoming.refusal == Reason::Count || incoming.refusal == Reason::Outside) && ownsRxBaSession(ba,incoming.tid) &&
        (AWDL_PART_REORDER_TIMEOUT || AWDL_PART_REFUSED_PASSED)) {
        auto &held = baWindows[incoming.id];
        auto emit = [&](BaFrame *frame,bool incomplete) { emitReleasedFrame(ba,incoming.tid,frame,incomplete); };
        held.holds = &baStats.holds;
        if (AWDL_PART_REORDER_TIMEOUT) held.expire(iwx_boot_time_ns(),emit);
        const unsigned refused = (incoming.word & IWX_RX_MPDU_REORDER_SN_MASK)>>IWX_RX_MPDU_REORDER_SN_SHIFT;
        if (AWDL_PART_REFUSED_PASSED && incoming.refusal == Reason::Outside &&
            (session.clockDetached || !(incoming.word & IWX_RX_MPDU_REORDER_BA_OLD_SN)) && refused == ((incoming.f[22]>>4)|(unsigned(incoming.f[23])<<4))) {
            held.clock = iwx_boot_time_ns();
            held.refuse(refused,emit,freeRxBaFrame);
            ++baStats.refusedOutside;
        }
    }
}

/* A refused frame ends here: counted and rejected, or passed on unordered where the NAN
 * peer's agreement is not in a state to order it. */
bool ItlIwx::refusalLeavesFrame(StationFrame &incoming)
{
    const auto &desc = *incoming.desc;
    auto &ba = *incoming.station;
    auto *nanState = incoming.nanState;
    using Reason = awdl_data::RxDrop;
    // No frame is dropped for the state of its session.
    if ((incoming.refusal == Reason::Retiring || incoming.refusal == Reason::Unpublished) && nanState)
        return frameEnds(incoming,nanRxBaPass(ba,incoming.tid,incoming.f,incoming.n,incoming.pad,incoming.air,desc));
    if (incoming.refusal != Reason::Count) {
        if (incoming.refusal == Reason::Outside) countDataOutsideSession(decltype(dataInput)::OutsideAtIngress,incoming.air);
        dataInput.reject(incoming.refusal);
        return frameEnds(incoming,true);
    }
    return true;
}

/* Reads the frame's place in an aggregate and its sequence number, and checks that the
 * window can hold it and that its sender is a known data peer. */
bool ItlIwx::frameFitsWindow(StationFrame &incoming)
{
    const auto &desc = *incoming.desc;
    auto &ba = *incoming.station;
    incoming.split = (desc.mac_flags2 & IWX_RX_MPDU_MFLG2_AMSDU) || (incoming.f[24]&0x80);
    incoming.part = awdl_data::Subframe{incoming.split,incoming.split && bool(desc.amsdu_info & IWX_RX_MPDU_AMSDU_LAST_SUBFRAME),
        incoming.split ? unsigned(desc.amsdu_info & IWX_RX_MPDU_AMSDU_SUBFRAME_IDX_MASK) : 0,
        bool(desc.mac_flags2 & IWX_RX_MPDU_MFLG2_AMSDU), rxFramePhy(desc)}; // Preserve the descriptor shape.
    incoming.sn = (incoming.word & IWX_RX_MPDU_REORDER_SN_MASK)>>IWX_RX_MPDU_REORDER_SN_SHIFT;
    if (incoming.split) ++baStats.amsduSubframes;
    if (incoming.sn != ((incoming.f[22]>>4)|(unsigned(incoming.f[23])<<4))) {
        dataInput.reject(awdl_data::RxDrop::Sequence);
        ++dataInput.duplicate;
        return frameEnds(incoming,true);
    }
    incoming.window = &baWindows[incoming.id];
    auto &window = *incoming.window;
    static_assert(awdl_ba::Window<BaFrame *>::rxBufferBytes == IWX_RBUF_SIZE, "BA receive size");
    if (incoming.n > IWX_RBUF_SIZE) {
        window.discard(incoming.sn,freeRxBaFrame);
        dataInput.reject(awdl_data::RxDrop::Oversize,true);
        return frameEnds(incoming,true);
    }
    if (!dataPeerToken(ba.peer,ba.token,DataCheck::Ingress)) {
        dataInput.reject(awdl_data::RxDrop::Unknown);
        return frameEnds(incoming,true);
    }
    return true;
}
/* A peer clock restart invalidates firmware old-SN/NSSN evidence from the previous space.
 * Use the host reorder cursor until ADDBA binds the firmware again. A BAR supplies its own SSN. */
bool ItlIwx::clockRestartAllowsFrame(StationFrame &incoming)
{
    auto &ba = *incoming.station;
    auto &session = *incoming.session;
    auto &window = *incoming.window;
    using Reason = awdl_data::RxDrop;
    uint64_t clockStart = 0;
    withPeer([&](auto &input) {
        if (const auto *track = input.air.transmitter(ba.peer)) clockStart = track->clockStart;
    });
    if (clockStart > session.clockStart && clockStart > ba.installedNs) {
        if (!session.clockDetached) session.previousHead = window.head;
        window.flushOrdered([&](BaFrame *frame,bool incomplete) { emitReleasedFrame(ba,incoming.tid,frame,incomplete); });
        if (window.waiting || session.retiring) { dataInput.reject(Reason::Retiring); return frameEnds(incoming,true); }
        memset(window.discarded,0,sizeof(window.discarded));
        window.head = incoming.sn;
        session.clockStart = clockStart;
        session.clockDetached = true;
        dataInput.resetTid(ba.token,incoming.tid);
    }
    return true;
}

/* A frame the device marks as old is a repeat, unless a run of them says the peer
 * numbers anew. */
bool ItlIwx::frameIsNotOld(StationFrame &incoming)
{
    const auto &desc = *incoming.desc;
    auto &ba = *incoming.station;
    auto &session = *incoming.session;
    auto *nanState = incoming.nanState;
    if (!session.clockDetached && (incoming.word & IWX_RX_MPDU_REORDER_BA_OLD_SN)) {
        // Old frames are counted by TID. Eight in a row that are
        // not repeats say the peer numbers anew without having asked: the session goes.
        if (nanState) {
            ++fNan[kgp_bz::NanRxBaOld];
            fNan[kgp_bz::NanRxBaOldTids] |= 1u << incoming.tid;
            if (!(incoming.f[1]&8) && ++nanState->oldRun[incoming.tid] >= kgp_bz::NanRxBaOldRun) {
                ++fNan[kgp_bz::NanRxBaOldRuns];
                nanRxBaRetire(ba,incoming.tid);
                return frameEnds(incoming,nanRxBaPass(ba,incoming.tid,incoming.f,incoming.n,incoming.pad,incoming.air,desc));
            }
        }
        ++dataInput.duplicate;
        dataInput.noteDuplicate(ba.token,incoming.tid,iwx_boot_time_ns());
        if (incoming.split) ++baStats.amsduDuplicates;
        dataInput.reject(awdl_data::RxDrop::Duplicate);
        return frameEnds(incoming,true);
    }
    return true;
}

/* Copies the frame into the reorder window, which releases what is in order. */
void ItlIwx::insertIntoWindow(StationFrame &incoming)
{
    auto &ba = *incoming.station;
    auto &session = *incoming.session;
    auto &window = *incoming.window;
    bool first = false;
    // Charge queued releases as well as out-of-order slots across all negotiated BAIDs.
    unsigned otherMemory = 0;
    for (const auto &other : baWindows) if (&other != &window) otherMemory += other.memory;
    window.holds = &baStats.holds;
    window.firmwareNssn = incoming.word & IWX_RX_MPDU_REORDER_NSSN_MASK;
    window.detached = session.clockDetached;
    const auto result = window.insert(incoming.sn,session.clockDetached ? window.head : incoming.word & IWX_RX_MPDU_REORDER_NSSN_MASK,incoming.part,incoming.n,incoming.now,[&]() -> BaFrame * {
        auto *copy = static_cast<BaFrame *>(IOMalloc(sizeof(BaFrame)+incoming.n));
        if (copy) {
            copy->receipt = nanIngress.take();
            copy->receipt.note(nan_path::Reorder);
            copy->air = incoming.air;
            copy->grant = activeTx.coverageTrial.coverage.request;
            copy->arrivedNs = incoming.now;
            copy->pad = incoming.pad;
            copy->size = incoming.n;
            copy->sub = incoming.part;
            memcpy(copy->bytes,incoming.f,incoming.n);
        }
        return copy;
    },[&](BaFrame *frame,bool incomplete) { emitReleasedFrame(ba,incoming.tid,frame,incomplete); },freeRxBaFrame,first,otherMemory);
    if (window.peakHeldMemory > baStats.windowPeak) baStats.windowPeak = window.peakHeldMemory;
    if (incoming.split && first) ++baStats.amsduMpdus;
    // A sequence number that stays in the window is released by the handoff pass when due.
    if (AWDL_PART_REORDER_TIMEOUT && AWDL_PART_DRAIN_PACE)
        if (const auto due = window.nextTimeout())
            awdl_peer::wakePeer(*this,incoming.now,due > incoming.now ? unsigned((due-incoming.now+999)/1000) : 1000);
    countInsertResult(incoming,result);
}

/* Counts what the window did with the frame. */
void ItlIwx::countInsertResult(StationFrame &incoming, awdl_ba::Insert result)
{
    auto &ba = *incoming.station;
    auto &session = *incoming.session;
    auto *nanState = incoming.nanState;
    using Result = awdl_ba::Insert;
    using Drop = awdl_data::RxDrop;
    switch (result) {
    case Result::Accepted:
        if (nanState) nanState->oldRun[incoming.tid] = 0;
        dataInput.peerHistory(ba.token).endRun();
        session.lastRx = incoming.now;
        notePeerStationData(ba,incoming.now);
        break;
    case Result::Duplicate:
        ++dataInput.duplicate;
        dataInput.noteDuplicate(ba.token,incoming.tid,iwx_boot_time_ns());
        if (incoming.split) ++baStats.amsduDuplicates;
        dataInput.reject(Drop::Duplicate);
        break;
    case Result::SubBounds: dataInput.reject(Drop::SubBounds,true); break;
    case Result::SubIndex: dataInput.reject(Drop::SubIndex,true); break;
    case Result::HeldBytes: dataInput.reject(Drop::HeldBytes,true); break;
    // Attribute each refused allocation once while retaining the aggregate reason.
    case Result::PerWindow:
    case Result::Global:
    case Result::Alloc:
        ++baStats.windowMemory[unsigned(result)-unsigned(Result::PerWindow)];
        dataInput.reject(Drop::WindowMemory,true);
        break;
    }
}
