// SPDX-License-Identifier: GPL-2.0
// The device's side of the probe in GroupProbe.hpp, member functions of ItlIwx.
// One task does everything, in the command gate: the key sets what is wanted and queues
// it. A step that fails takes back what stands, last added first. A device that was
// restarted holds nothing of the probe, and the probe does not come back on its own:
// it may have been the cause.
// Included by ItlIwxBz.inc.

void ItlIwx::groupProbeAsk(unsigned order)
{
    if (order == group_probe::HoldNan || order == group_probe::FreeNan) {
        // Freed only with nothing of the probe in the device: NAN's start would add the context again.
        if (order == group_probe::HoldNan) groupProbe.holdNan = true;
        else if (!groupProbe.standing && !groupProbe.context) groupProbe.holdNan = false;
        groupProbePublish();
        return;
    }
    groupProbe.wanted = order != 0;
    if (order) groupProbe.asked = order - 1;
    iwx_add_task(&com, systq, &groupTask);
}

void ItlIwx::groupProbeTask(void *arg)
{
    auto *that = static_cast<ItlIwx *>(arg);
    auto *sc = &that->com;
    int s = splnet();
    if (!that->getMainWorkLoop()->inGate()) {
        that->getMainCommandGate()->runAction([](OSObject *,void *owner,void *,void *,void *) -> IOReturn {
            groupProbeTask(owner);
            return kIOReturnSuccess;
        },that);
        splx(s);
        return;
    }
    auto &g = that->groupProbe;
    if (g.standing && g.generation != sc->sc_generation) {
        g.standing = 0; g.wanted = false; g.queues[0] = g.queues[1] = -1; ++g.lost; g.narrowed = g.context = 0;
    }
    if (g.wanted && !g.standing) that->groupProbeUp();
    else if (!g.wanted && g.standing) that->groupProbeDown();
    that->groupProbePublish();
    splx(s);
}

/* A queue for one of the group's stations, in memory of its own that nothing is ever
 * written to (as nanQueueAdd does for the NAN stations). */
int ItlIwx::groupProbeQueue(unsigned which)
{
    auto *sc = &com;
    auto &descriptors = groupDescriptors[which], &counts = groupCounts[which];
    auto prepare = [&](iwx_dma_info &dma, bus_size_t bytes, bus_size_t alignment) {
        if (dma.cmd) return true;
        if (iwx_tx_control_alloc(&dma, bytes, alignment)) return false;
        memset(dma.vaddr, 0, bytes);
        return dma.cmd->synchronize(kIODirectionOut) == kIOReturnSuccess;
    };
    constexpr unsigned size = IWX_MIN_256_BA_QUEUE_SIZE_GEN3;
    if (!prepare(descriptors, size * sizeof(iwx_tfh_tfd), 256) || !prepare(counts, sizeof(iwx_bz_bc_tbl), 0))
        return ENOMEM;
    iwx_scd_queue_cfg_cmd cmd = {};
    cmd.operation = htole32(IWX_SCD_QUEUE_ADD);
    cmd.u.add.sta_mask = htole32(1U << (which ? group_probe::managementId(groupProbe.order) : group_probe::groupStation));
    cmd.u.add.tid = uint8_t(which ? group_probe::managementTid : group_probe::groupTid);
    cmd.u.add.cb_size = htole32(IWX_TFD_QUEUE_CB_SIZE(size));
    cmd.u.add.bc_dram_addr = htole64(counts.paddr);
    cmd.u.add.tfdq_dram_addr = htole64(descriptors.paddr);
    iwx_host_cmd hcmd = {};
    hcmd.id = iwx_cmd_id(IWX_SCD_QUEUE_CONFIG_CMD, IWX_DATA_PATH_GROUP, 0);
    hcmd.flags = IWX_CMD_WANT_RESP;
    hcmd.data[0] = &cmd;
    hcmd.len[0] = sizeof(cmd);
    hcmd.resp_pkt_len = sizeof(iwx_rx_packet) + sizeof(iwx_tx_queue_cfg_rsp);
    iwx_dma_queue_publish_barrier();
    const int generation = sc->sc_generation;
    int err = iwx_send_cmd(sc, &hcmd);
    auto *pkt = hcmd.resp_pkt;
    if (!err && (generation != sc->sc_generation || !pkt || (pkt->hdr.group_id & IWX_CMD_FAILED_MSK) ||
                 iwx_rx_packet_payload_len(pkt) != sizeof(iwx_tx_queue_cfg_rsp))) err = EPROTO;
    if (!err) {
        const unsigned q = le16toh(reinterpret_cast<iwx_tx_queue_cfg_rsp *>(pkt->data)->queue_number);
        groupProbe.queues[which] = int(q);
        // A queue the driver owns, or none, is not an answer we can use.
        if (!q || q >= 32 || q >= nitems(com.txq) || q == unsigned(com.first_data_qid) || (fBzQueueOwned & (1U << q))) err = EPROTO;
    }
    iwx_free_resp(sc, &hcmd);
    return err;
}

int ItlIwx::groupProbeStep(unsigned step, bool undo)
{
    using namespace group_probe;
    auto *sc = &com;
    auto &g = groupProbe;
    static_assert(mac != IWX_MLD_MAC_ID && mac != unsigned(kgp_bz::NanMac) && link != IWX_MLD_LINK_ID && link != nan_six::link &&
        link != unsigned(kgp_bz::NanLink) && groupStation > IWX_MONITOR_STA_ID && managementStation > IWX_MONITOR_STA_ID &&
        managementStation < unsigned(kgp_bz::NanPeerDataStation) && groupStation != managementStation &&
        managementStationOther < unsigned(kgp_bz::NanPeerDataStation) && managementStationOther > managementStation &&
        macBytes == kgp_bz::MacConfigBytesV4 && linkBytes == kgp_bz::LinkConfigBytes && stationBytes == kgp_bz::StaConfigBytesV3 &&
        add == kgp_bz::ContextAdd && removal == kgp_bz::ContextRemove && noContext == kgp_bz::NoPhyC107, "the probe's ids");
    const uint32_t macId = iwx_cmd_id(IWX_MAC_CONFIG_CMD, IWX_MAC_CONF_GROUP, 0);
    const uint32_t linkId = iwx_cmd_id(IWX_LINK_CONFIG_CMD, IWX_MAC_CONF_GROUP, 0);
    uint8_t bytes[beaconMax > linkBytes ? beaconMax : linkBytes];
    const auto sendLink = [&](unsigned form) {
        linkConfig(bytes, form, g.own, kgp_bz::NanContext);
        return iwx_send_cmd_pdu(sc, linkId, 0, linkBytes, bytes);
    };
    switch (step) {
    case MacAdd:
        macConfig(bytes, undo ? removal : add, g.own);
        return iwx_send_cmd_pdu(sc, macId, 0, macBytes, bytes);
    case LinkAdd: return sendLink(undo ? FormRemove : FormAdd);
    case LinkAccess: return undo ? 0 : sendLink(FormAccess);
    case LinkContext: return undo ? 0 : sendLink(FormContext);
    case LinkActive: return sendLink(undo ? FormInactive : FormActive);
    case LinkTimes: return undo ? 0 : sendLink(FormTimes);
    case GroupStation:
    case ManagementStation: {
        const bool management = step == ManagementStation;
        if (undo) {
            struct iwx_sta_remove_cmd gone = {};
            gone.sta_id = htole32(management ? managementId(g.order) : groupStation);
            return iwx_send_cmd_pdu(sc, iwx_cmd_id(IWX_STA_REMOVE_CMD, IWX_MAC_CONF_GROUP, 0), 0, sizeof(gone), &gone);
        }
        station(bytes, management, g.order, g.own);
        return iwx_send_cmd_pdu(sc, iwx_cmd_id(IWX_STA_CONFIG_CMD, IWX_MAC_CONF_GROUP, 0), 0, stationBytes, bytes);
    }
    case GroupQueue:
    case ManagementQueue: {
        const unsigned which = step == ManagementQueue;
        if (!undo) return groupProbeQueue(which);
        g.queues[which] = -1;
        return iwx_mld_disable_txq(sc, which ? managementId(g.order) : groupStation, which ? managementTid : groupTid);
    }
    case Beacon: {
        if (undo) return 0; // goes with the link
        static const char name[] = "Kittiwake-Probe";
        const size_t length = beacon(bytes, sizeof(bytes), g.own, name, sizeof(name) - 1);
        if (!length) return EINVAL;
        g.beaconBytes = uint32_t(length);
        return iwx_send_cmd_pdu(sc, IWX_BEACON_TEMPLATE_CMD, 0, uint16_t(length), bytes);
    }
    case LinkSlot: return undo ? 0 : sendLink(FormSlot);
    case LinkPower: {
        if (undo) return 0; // goes with the link
        power(bytes);
        return iwx_send_cmd_pdu(sc, IWX_REDUCE_TX_POWER_CMD, 0, powerBytes, bytes);
    }
    }
    return EINVAL;
}

/* Begun only where everything it rests on stands: the station, the NAN link, the link's
 * channel context on 149, and a profile that releases 149 for sending. */
void ItlIwx::groupProbeUp()
{
    using namespace group_probe;
    auto *sc = &com;
    auto *ic = &sc->sc_ic;
    auto &g = groupProbe;
    ++g.asks;
    auto *on149 = &ic->ic_channels[channel];
    g.beaconVersion = iwx_lookup_cmd_ver(sc, IWX_LONG_GROUP, IWX_BEACON_TEMPLATE_CMD);
    Refusal why = Begun;
    if (fBzFault || (sc->sc_flags & IWX_FLAG_SHUTDOWN)) why = Faulted;
    else if (ic->ic_state != IEEE80211_S_RUN || !ic->ic_bss) why = NoStation;
    else if (alone(g.asked < Orders ? g.asked : 0)) {
        // Without NAN: held off, out of the device, and its context's place free.
        if (!g.holdNan || nanState != kgp_bz::NanIdle || fBzC107Phy1Added || fBzSixPhyAdded || g.context ||
            sc->sc_phyctxt[kgp_bz::NanContext].id != kgp_bz::NanContext) why = NoLink;
    }
    else if (nanState != kgp_bz::NanRunning || nanLinkState != kgp_bz::NanLinkUp || nanGeneration != sc->sc_generation) why = NoLink;
    else if (awdl_link::wire() != channel || !fBzC107Phy1Added || sc->sc_phyctxt[kgp_bz::NanContext].channel != on149) why = NotOn149;
    if (why != Begun) {}
    else if (!IEEE80211_IS_CHAN_5GHZ(on149) || (on149->ic_flags & IEEE80211_CHAN_PASSIVE)) why = Passive;
    else if (iwx_lookup_cmd_ver(sc, IWX_MAC_CONF_GROUP, IWX_MAC_CONFIG_CMD) != 4 ||
             iwx_lookup_cmd_ver(sc, IWX_MAC_CONF_GROUP, IWX_LINK_CONFIG_CMD) != 9) why = Versions;
    ++g.refused[why];
    if (why != Begun) { g.wanted = false; return; }
    g.generation = sc->sc_generation;
    g.order = g.asked < Orders ? g.asked : 0;
    address(ic->ic_myaddr, g.own);
    g.failedStep = g.undoStep = Steps;
    g.failedError = g.undoError = 0;
    g.beaconNotes = g.framesDropped = 0;
    g.narrowError = g.widenError = g.contextError = 0;
    int err = 0;
    if (alone(g.order)) {
        err = groupProbeContext(false);
        if (g.generation != sc->sc_generation || fBzFault) { g.wanted = false; ++g.lost; g.contextError = uint32_t(err < 0 ? -err : err ? err : EIO); return; }
        if (err) { g.wanted = false; g.contextError = uint32_t(err < 0 ? -err : err); return; }
        g.context = 1;
    }
    if (narrow(g.order) && nanLinkWide) {
        err = groupProbeWidth(false);
        if (g.generation != sc->sc_generation || fBzFault) { g.wanted = false; ++g.lost; g.narrowError = uint32_t(err < 0 ? -err : err ? err : EIO); return; }
        if (err) { g.wanted = false; g.narrowError = uint32_t(err < 0 ? -err : err); return; }
        g.narrowed = 1;
    }
    for (unsigned at = 0; at < length(g.order); ++at) {
        const unsigned step = orders[g.order][at];
        err = groupProbeStep(step, false);
        if (g.generation != sc->sc_generation || fBzFault) {
            // The device went during this step and holds nothing of the probe any more.
            g.standing = 0; g.wanted = false; g.queues[0] = g.queues[1] = -1; ++g.lost; g.narrowed = g.context = 0;
            g.failedStep = step; g.failedError = uint32_t(err < 0 ? -err : err ? err : EIO);
            return;
        }
        if (err) { g.failedStep = step; g.failedError = uint32_t(err < 0 ? -err : err); break; }
        g.standing = at + 1;
    }
    if (err) { g.wanted = false; groupProbeDown(); return; }
    ++g.ups;
    g.upUs = iwx_boot_time_ns() / 1000;
}

/* Takes back what stands, last added first. A step that does not go is noted and the
 * rest is still taken back; a device that went ends it. */
void ItlIwx::groupProbeDown()
{
    using namespace group_probe;
    auto *sc = &com;
    auto &g = groupProbe;
    if (!g.standing && !g.narrowed && !g.context) return;
    if (g.generation != sc->sc_generation || fBzFault) {
        g.standing = 0; g.queues[0] = g.queues[1] = -1; ++g.lost; g.narrowed = g.context = 0;
        return;
    }
    const bool stood = g.standing != 0;
    while (g.standing) {
        const unsigned step = orders[g.order][g.standing - 1];
        const int err = groupProbeStep(step, true);
        if (g.generation != sc->sc_generation || fBzFault) {
            g.standing = 0; g.queues[0] = g.queues[1] = -1; ++g.lost; g.narrowed = g.context = 0;
            return;
        }
        if (err && g.undoStep == Steps) { g.undoStep = step; g.undoError = uint32_t(err < 0 ? -err : err); }
        --g.standing;
    }
    if (g.narrowed) {
        // The context back to what the NAN link's start gave it.
        const int err = groupProbeWidth(true);
        g.narrowed = 0;
        if (g.generation != sc->sc_generation || fBzFault) { ++g.lost; return; }
        if (err) g.widenError = uint32_t(err < 0 ? -err : err);
    }
    if (g.context) {
        // The probe's own context, after its link and MAC have gone. One that will not go stays
        // on the books, and NAN stays held off beside it.
        const int err = groupProbeContext(true);
        if (g.generation != sc->sc_generation || fBzFault) { g.context = 0; ++g.lost; return; }
        if (err) g.contextError = uint32_t(err < 0 ? -err : err); else g.context = 0;
    }
    if (stood) ++g.downs;
}

/* The probe's own channel context on 149, 20 MHz, in the place of NAN's (orders 13, 14):
 * the command the NAN link's start sends at 20 MHz, for the probe's channel. */
int ItlIwx::groupProbeContext(bool remove)
{
    auto *sc = &com;
    const auto &context = sc->sc_phyctxt[kgp_bz::NanContext];
    struct iwx_phy_context_cmd cmd = {};
    cmd.id_and_color = htole32(IWX_FW_CMD_ID_AND_COLOR(context.id, context.color));
    cmd.action = htole32(remove ? IWX_FW_CTXT_ACTION_REMOVE : IWX_FW_CTXT_ACTION_ADD);
    cmd.ci.band = IWX_PHY_BAND_5;
    cmd.ci.channel = htole32(group_probe::channel);
    cmd.reserved = htole32(kgp_bz::phySecondary(0));
    return iwx_send_cmd_pdu(sc, IWX_PHY_CONTEXT_CMD, 0, sizeof(cmd), &cmd);
}

/* The NAN link's channel context at 20 MHz for the probe, and back: the command the link's
 * start last sent, as a modification. The books of the link keep what its start wrote. */
int ItlIwx::groupProbeWidth(bool wide)
{
    auto cmd = nanContextSent;
    cmd.action = htole32(IWX_FW_CTXT_ACTION_MODIFY);
    if (!wide) { cmd.ci.width = 0; cmd.ci.ctrl_pos = 0; cmd.reserved = htole32(kgp_bz::phySecondary(0)); }
    return iwx_send_cmd_pdu(&com, IWX_PHY_CONTEXT_CMD, 0, sizeof(cmd), &cmd);
}

/* Read with `ioreg -l -w0 | grep KittiwakeGroupProbeNotes`. */
void ItlIwx::groupProbePublish()
{
    using namespace group_probe;
    const auto &g = groupProbe;
    char text[512];
    snprintf(text, sizeof(text),
        "probe=nan5e4q54 order=%u wanted=%u standing=%u/%u asks=%llu ups=%llu downs=%llu lost=%llu "
        "refused=station:%llu,link:%llu,not149:%llu,passive:%llu,versions:%llu,fault:%llu "
        "failedStep=%u failedError=%u undoStep=%u undoError=%u beaconVersion=%u beaconBytes=%u "
        "beaconNotes=%llu framesToGroup=%llu queues=%d,%d wire=%u narrowed=%u narrowError=%u widenError=%u linkWide=%u holdNan=%u nan=%u ownContext=%u contextError=%u",
        g.order + 1, g.wanted ? 1 : 0, g.standing, length(g.order), g.asks, g.ups, g.downs, g.lost,
        g.refused[NoStation], g.refused[NoLink], g.refused[NotOn149], g.refused[Passive], g.refused[Versions], g.refused[Faulted],
        g.failedStep, g.failedError, g.undoStep, g.undoError, g.beaconVersion, g.beaconBytes,
        g.beaconNotes, g.framesDropped, g.queues[0], g.queues[1], awdl_link::wire(),
        g.narrowed, g.narrowError, g.widenError, nanLinkWide ? 1 : 0,
        g.holdNan ? 1 : 0, unsigned(nanState), g.context, g.contextError);
    com.sc_pcitag->setProperty(notesKey, text);
}
