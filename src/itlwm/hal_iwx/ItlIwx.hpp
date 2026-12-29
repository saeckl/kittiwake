// Modified for BE200 AWDL support, 2026. Changes: git history and docs/PROVENANCE.md.
/*
* Copyright (C) 2020  钟先耀
*
* This program is free software; you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation; either version 2 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*/
/*    $OpenBSD: if_iwx.c,v 1.43 2020/08/02 11:11:07 stsp Exp $    */

/*
 * Copyright (c) 2014, 2016 genua gmbh <info@genua.de>
 *   Author: Stefan Sperling <stsp@openbsd.org>
 * Copyright (c) 2014 Fixup Software Ltd.
 * Copyright (c) 2017, 2019, 2020 Stefan Sperling <stsp@openbsd.org>
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */

/*-
 * Based on BSD-licensed source modules in the Linux iwlwifi driver,
 * which were used as the reference documentation for this implementation.
 *
 ******************************************************************************
 *
 * This file is provided under a dual BSD/GPLv2 license.  When using or
 * redistributing this file, you may do so under either license.
 *
 * GPL LICENSE SUMMARY
 *
 * Copyright(c) 2017 Intel Deutschland GmbH
 * Copyright(c) 2018 - 2019 Intel Corporation
 *
 * This program is free software; you can redistribute it and/or modify
 * it under the terms of version 2 of the GNU General Public License as
 * published by the Free Software Foundation.
 *
 * This program is distributed in the hope that it will be useful, but
 * WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * General Public License for more details.
 *
 * BSD LICENSE
 *
 * Copyright(c) 2017 Intel Deutschland GmbH
 * Copyright(c) 2018 - 2019 Intel Corporation
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 *  * Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *  * Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 *  * Neither the name Intel Corporation nor the names of its
 *    contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR
 * A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
 * OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
 * SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT
 * LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE,
 * DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY
 * THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT
 * (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 *
 *****************************************************************************
 */

/*-
 * Copyright (c) 2007-2010 Damien Bergamini <damien.bergamini@free.fr>
 *
 * Permission to use, copy, modify, and distribute this software for any
 * purpose with or without fee is hereby granted, provided that the above
 * copyright notice and this permission notice appear in all copies.
 *
 * THE SOFTWARE IS PROVIDED "AS IS" AND THE AUTHOR DISCLAIMS ALL WARRANTIES
 * WITH REGARD TO THIS SOFTWARE INCLUDING ALL IMPLIED WARRANTIES OF
 * MERCHANTABILITY AND FITNESS. IN NO EVENT SHALL THE AUTHOR BE LIABLE FOR
 * ANY SPECIAL, DIRECT, INDIRECT, OR CONSEQUENTIAL DAMAGES OR ANY DAMAGES
 * WHATSOEVER RESULTING FROM LOSS OF USE, DATA OR PROFITS, WHETHER IN AN
 * ACTION OF CONTRACT, NEGLIGENCE OR OTHER TORTIOUS ACTION, ARISING OUT OF
 * OR IN CONNECTION WITH THE USE OR PERFORMANCE OF THIS SOFTWARE.
 */
#ifndef _ITLWMX_H
#define _ITLWMX_H
// Keep data copies, sequence spaces and TX lease measurements off the kernel stack.
// Unicast service without our sync frame, requester windows for block-ack replies.
#include <compat.h>
#include <linux/kernel.h>

#include <sys/param.h>
#include <sys/conf.h>
#include <sys/kernel.h>
#include <sys/malloc.h>
#include <sys/mbuf.h>
#include <sys/proc.h>
#include <sys/socket.h>
#include <sys/sockio.h>
#include <sys/systm.h>
#include <sys/endian.h>
#include <sys/kpi_mbuf.h>

#include "if_iwxreg.h"
#include "ItlIwxBzContracts.hpp"
#include "if_iwxvar.h"
#include <sys/pcireg.h>

#include <IOKit/network/IOEthernetController.h>
#include <IOKit/IOWorkLoop.h>
#include <IOKit/network/IOGatedOutputQueue.h>
#include <libkern/c++/OSString.h>
#include <IOKit/IOService.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/IOLib.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <IOKit/IOFilterInterruptEventSource.h>

#include <HAL/ItlHalService.hpp>
#include <HAL/ItlDriverInfo.hpp>
#include <HAL/ItlDriverController.hpp>

#include "AwdlRx.hpp"
#include "AwdlCapability.hpp"
#include "AwdlPeerInput.hpp"
#include "NanLinkRest.hpp"
#include "NanStationProbe.hpp"
#include "NanTiming.hpp"
#include "NanBulk.hpp"
#include "NanIntake.hpp"
#include "NanA3Probe.hpp"
#include "NanResolve.hpp"
#include "NanService.hpp"
#include "NanAnnounce.hpp"
#include "StationLink.hpp"
#include "Diagnostics.hpp"
#include "NanPlan.hpp"
#include "NanSilence.hpp"
#include "NanSix.hpp"
#include "GroupProbe.hpp"
#include "NanRouteHold.hpp"
#include "BzCommandTrail.hpp"
#include "SelfReset.hpp"
#include "CountPerStretch.hpp"
#include "NanReturn.hpp"
#include "NanReplay.hpp"
#include "NanContinuity.hpp"
#include "AwdlArmSetter.hpp"
#include "AwdlTxOwner.hpp"
#include "AwdlTxFlight.hpp"
#include "AwdlPeerQueue.hpp"
// Firmware-rate trial on the installed 44 route only.
#include "NanAmpdu.hpp"
#include "AwdlCoverage.hpp" // Armed renewal and response ledgers.
#include "AwdlPsfPrefix.hpp"
#include "AwdlChannels.hpp" // Bounded role-6 channel profile

class IOMapper;
class KgpRxZcPool;
class KgpRxZcLife;

class ItlIwx : public ItlHalService, ItlDriverInfo, ItlDriverController {
    OSDeclareDefaultStructors(ItlIwx)
    
public:
    
    //kext
    void free() override;
    virtual bool attach(IOPCIDevice *device) override;
    virtual void detach(IOPCIDevice *device) override;
    IOReturn enable(IONetworkInterface *netif) override;
    IOReturn disable(IONetworkInterface *netif) override;
    virtual struct ieee80211com *get80211Controller() override;
    
    static bool intrFilter(OSObject *object, IOFilterInterruptEventSource *src);
    static IOReturn _iwx_start_task(OSObject *target, void *arg0, void *arg1, void *arg2, void *arg3);
    
    virtual ItlDriverInfo *getDriverInfo() override;
    
    virtual ItlDriverController *getDriverController() override;
    
    //driver info
    virtual const char *getFirmwareVersion() override;
    
    virtual int16_t getBSSNoise() override;
    
    virtual bool is5GBandSupport() override;
    
    virtual int getTxNSS() override;
    virtual bool getHeTxReport(ItlHeTxReport &) override;
    
    virtual const char *getFirmwareName() override;
    
    virtual UInt32 supportedFeatures() override;

    virtual const char *getFirmwareCountryCode() override;

    virtual uint32_t getTxQueueSize() override;
    
    //driver controller
    virtual void clearScanningFlags() override;
    
    virtual IOReturn setMulticastList(IOEthernetAddress *addr, int count) override;
    
    void releaseAll();
    void joinSSID(const char *ssid, const char *pwd);
    
    //utils
    static void *mallocarray(size_t, size_t, int, int);
    
//    static void onLoadFW(OSKextRequestTag requestTag, OSReturn result, const void *resourceData, uint32_t resourceDataLength, void *context);
    
    uint8_t    iwx_lookup_cmd_ver(struct iwx_softc *, uint8_t, uint8_t);
    uint8_t    iwx_lookup_notif_ver(struct iwx_softc *, uint8_t, uint8_t);
    uint32_t    iwx_lmac_id(struct iwx_softc *, ieee80211_channel *);
    int    iwx_store_cscheme(struct iwx_softc *, uint8_t *, size_t);
    int    iwx_alloc_fw_monitor_block(struct iwx_softc *, uint8_t, uint8_t);
    int    iwx_alloc_fw_monitor(struct iwx_softc *, uint8_t);
    int    iwx_apply_debug_destination(struct iwx_softc *);
    int    iwx_ctxt_info_init(struct iwx_softc *, const struct iwx_fw_sects *);
    int    iwx_ctxt_info_gen3_init(struct iwx_softc *, const struct iwx_fw_sects *);
    void iwx_ctxt_info_free_fw_img(struct iwx_softc *sc);
    int iwx_ctxt_info_alloc_dma(struct iwx_softc *sc,
                                const struct iwx_fw_onesect *sec, struct iwx_dma_info *dram);
    void    iwx_ctxt_info_free_paging(struct iwx_softc *);
    int iwx_get_num_sections(const struct iwx_fw_sects *fws, int start);
    int    iwx_init_fw_sec(struct iwx_softc *, const struct iwx_fw_sects *,
            struct iwx_context_info_dram *);
    void    iwx_fw_version_str(char *, size_t, uint32_t, uint32_t, uint32_t);
    int    iwx_firmware_store_section(struct iwx_softc *, enum iwx_ucode_type,
            uint8_t *, size_t);
    int    iwx_set_default_calib(struct iwx_softc *, const void *);
    void    iwx_fw_info_free(struct iwx_fw_info *);
    void    iwx_pnvm_free(struct iwx_fw_info *);
    int    iwx_read_firmware(struct iwx_softc *);
    int    iwx_read_pnvm(struct iwx_softc *);
    int     iwx_load_pnvm(struct iwx_softc *);
    int     iwx_pnvm_handle_section(struct iwx_softc *, const uint8_t *, size_t);
    uint32_t iwx_read_prph_unlocked(struct iwx_softc *, uint32_t);
    uint32_t iwx_read_prph(struct iwx_softc *, uint32_t);
    uint32_t iwx_read_umac_prph(struct iwx_softc *, uint32_t);
    void    iwx_write_prph(struct iwx_softc *, uint32_t, uint32_t);
    void    iwx_write_prph_unlocked(struct iwx_softc *, uint32_t, uint32_t);
    void    iwx_write_umac_prph(struct iwx_softc *, uint32_t, uint32_t);
    void iwx_write_prph64(struct iwx_softc *sc, uint64_t addr, uint64_t val);
    int    iwx_read_mem(struct iwx_softc *, uint32_t, void *, int);
    int    iwx_write_mem(struct iwx_softc *, uint32_t, const void *, int);
    int    iwx_write_mem32(struct iwx_softc *, uint32_t, uint32_t);
    int    iwx_poll_bit(struct iwx_softc *, int, uint32_t, uint32_t, int);
    int    iwx_nic_lock(struct iwx_softc *);
    void    iwx_nic_assert_locked(struct iwx_softc *);
    void    iwx_nic_unlock(struct iwx_softc *);
    void    iwx_set_bits_mask_prph(struct iwx_softc *, uint32_t, uint32_t,
            uint32_t);
    void    iwx_set_bits_prph(struct iwx_softc *, uint32_t, uint32_t);
    void    iwx_clear_bits_prph(struct iwx_softc *, uint32_t, uint32_t);
    int    iwx_dma_contig_alloc(bus_dma_tag_t, struct iwx_dma_info *, bus_size_t,
            bus_size_t);
    int    iwx_tx_control_alloc(struct iwx_dma_info *, bus_size_t, bus_size_t);
    void    iwx_dma_contig_free(struct iwx_dma_info *);
    int    iwx_alloc_rx_ring(struct iwx_softc *, struct iwx_rx_ring *);
    void    iwx_disable_rx_dma(struct iwx_softc *);
    void    iwx_reset_rx_ring(struct iwx_softc *, struct iwx_rx_ring *);
    void    iwx_free_rx_ring(struct iwx_softc *, struct iwx_rx_ring *);
    void    iwx_tx_ring_init(struct iwx_softc *, struct iwx_tx_ring *, int);
    int    iwx_alloc_tx_ring(struct iwx_softc *, struct iwx_tx_ring *, int);
    void    iwx_reset_tx_ring(struct iwx_softc *, struct iwx_tx_ring *);
    void    iwx_free_tx_ring(struct iwx_softc *, struct iwx_tx_ring *);
    void    iwx_enable_rfkill_int(struct iwx_softc *);
    int    iwx_check_rfkill(struct iwx_softc *);
    void    iwx_enable_interrupts(struct iwx_softc *);
    void    iwx_enable_fwload_interrupt(struct iwx_softc *);
    void    iwx_restore_interrupts(struct iwx_softc *);
    void    iwx_disable_interrupts(struct iwx_softc *);
    void    iwx_ict_reset(struct iwx_softc *);
    int    iwx_set_hw_ready(struct iwx_softc *);
    int    iwx_prepare_card_hw(struct iwx_softc *);
    void    iwx_force_power_gating(struct iwx_softc *);
    void    iwx_clear_persistence_bit(struct iwx_softc *);
    void    iwx_apm_config(struct iwx_softc *);
    int    iwx_apm_init(struct iwx_softc *);
    bool    iwx_apm_stop(struct iwx_softc *);
    int    iwx_allow_mcast(struct iwx_softc *);
    void    iwx_init_msix_hw(struct iwx_softc *);
    void    iwx_conf_msix_hw(struct iwx_softc *, int);
    int    iwx_start_hw(struct iwx_softc *);
    void    iwx_stop_device(struct iwx_softc *, unsigned origin2J = 0);
    void    iwx_nic_config(struct iwx_softc *);
    int    iwx_nic_rx_init(struct iwx_softc *);
    int    iwx_nic_init(struct iwx_softc *);
    int    iwx_enable_txq(struct iwx_softc *, int, int, int, int);
    // ZC21 TVQM contract: nonnegative firmware QID or negative errno;
    // command errors never escape as successful queue IDs.
    int     iwx_tvqm_alloc_txq(struct iwx_softc *, int, int);
    // A private queue is on station 3 with the management TID, or with TID 0
    // on the data peer's station.
    int     iwx_tvqm_enable_txq(struct iwx_softc *, int, int, uint32_t, bool privateMgmt = false,
                                unsigned privateStation = 3);
    void    iwx_post_alive(struct iwx_softc *);
    int iwx_send_time_event_cmd(struct iwx_softc *sc,
                            const struct iwx_time_event_cmd *cmd);
    void    iwx_protect_session(struct iwx_softc *, struct iwx_node *, uint32_t,
            uint32_t);
    int    iwx_schedule_protect_session(struct iwx_softc *, struct iwx_node *, uint32_t);
    int     iwx_cancel_session_protection(struct iwx_softc *, struct iwx_node *);
    void    iwx_unprotect_session(struct iwx_softc *, struct iwx_node *);
    uint8_t iwx_fw_valid_tx_ant(struct iwx_softc *sc);
    uint8_t iwx_fw_valid_rx_ant(struct iwx_softc *sc);
    void    iwx_init_channel_map(struct iwx_softc *, uint16_t *, uint32_t *, int);
    void    iwx_setup_ht_rates(struct iwx_softc *);
    void    iwx_setup_vht_rates(struct iwx_softc *);
    void    iwx_setup_he_rates(struct iwx_softc *);
    int     iwx_config_he_sta(struct iwx_softc *, struct ieee80211_node *);
    int    iwx_mimo_enabled(struct iwx_softc *);
    static void    iwx_mac_ctxt_task(void *);
    static void    iwx_chan_ctxt_task(void *);
    static void    iwx_updateprot(struct ieee80211com *);
    static void    iwx_updateslot(struct ieee80211com *);
    static void    iwx_updateedca(struct ieee80211com *);
    static void    iwx_updatedtim(struct ieee80211com *);
    void    iwx_init_reorder_buffer(struct iwx_reorder_buffer *, uint16_t,
            uint16_t);
    void    iwx_clear_reorder_buffer(struct iwx_softc *, struct iwx_rxba_data *);
    static int    iwx_ampdu_rx_start(struct ieee80211com *, struct ieee80211_node *,
            uint8_t);
    static void    iwx_ampdu_rx_stop(struct ieee80211com *, struct ieee80211_node *,
            uint8_t);
    static void    iwx_rx_ba_session_expired(void *);
    static void    iwx_reorder_timer_expired(void *);
    void zc16ArmReorder(struct iwx_rxba_data *);
    static void    iwx_update_chw(struct ieee80211com *);
    int     iwx_sta_rx_agg(struct iwx_softc *, struct ieee80211_node *, uint8_t,
                           uint16_t, uint16_t, int, int);
    static int    iwx_ampdu_tx_start(struct ieee80211com *, struct ieee80211_node *,
            uint8_t);
    static void    iwx_ampdu_tx_stop(struct ieee80211com *, struct ieee80211_node *,
            uint8_t);
    static void    iwx_ba_task(void *);

    int    iwx_set_mac_addr_from_csr(struct iwx_softc *, struct iwx_nvm_data *);
    int    iwx_is_valid_mac_addr(const uint8_t *);
    int    iwx_nvm_get(struct iwx_softc *);
    int    iwx_load_firmware(struct iwx_softc *);
    void   iwx_set_ltr(struct iwx_softc *);
    int    iwx_start_fw(struct iwx_softc *);
    int    iwx_send_tx_ant_cfg(struct iwx_softc *, uint8_t);
    int    iwx_send_phy_cfg_cmd(struct iwx_softc *);
    int    iwx_load_ucode_wait_alive(struct iwx_softc *);
    int    iwx_send_dqa_cmd(struct iwx_softc *);
    int    iwx_run_init_mvm_ucode(struct iwx_softc *, int);
    int    iwx_config_ltr(struct iwx_softc *);
    void    iwx_update_rx_desc(struct iwx_softc *, struct iwx_rx_ring *, int);
    int    iwx_rx_addbuf(struct iwx_softc *, int, int);
    int    iwx_rxmq_get_signal_strength(struct iwx_softc *, struct iwx_rx_mpdu_desc *);
    void    iwx_rx_rx_phy_cmd(struct iwx_softc *, struct iwx_rx_packet *,
            struct iwx_rx_data *);
    int    iwx_get_noise(const uint8_t *);
    int    iwx_rx_hwdecrypt(struct iwx_softc *, mbuf_t, uint32_t,
            struct ieee80211_rxinfo *);
    int    iwx_ccmp_decap(struct iwx_softc *, mbuf_t,
                          struct ieee80211_node *, struct ieee80211_rxinfo *);
    void    iwx_rx_frame(struct iwx_softc *, mbuf_t, int, uint32_t, int, int,
           uint32_t, struct ieee80211_rxinfo *, struct mbuf_list *);
    void iwx_rx_mpdu_mq(struct iwx_softc *sc, mbuf_t m, void *pktdata,
                        size_t maxlen, struct mbuf_list *ml);
    void    iwx_rx_tx_cmd_single(struct iwx_softc *, struct iwx_rx_packet *,
            struct iwx_tx_data *);
    void iwx_txd_done(struct iwx_softc *sc, struct iwx_tx_data *txd);
    void iwx_clear_oactive(struct iwx_softc *sc, struct iwx_tx_ring *ring);
    void iwx_ampdu_txq_advance(struct iwx_softc *sc, struct iwx_tx_ring *ring, int idx, bool normalCompletion2I = false);
    void iwx_rx_tx_ba_notif(struct iwx_softc *sc, struct iwx_rx_packet *pkt, struct iwx_rx_data *data);
    void    iwx_rx_tx_cmd(struct iwx_softc *, struct iwx_rx_packet *,
            struct iwx_rx_data *);
    void    iwx_rx_bmiss(struct iwx_softc *, struct iwx_rx_packet *,
            struct iwx_rx_data *);
    int    iwx_binding_cmd(struct iwx_softc *, struct iwx_node *, uint32_t);
    int    iwx_phy_ctxt_cmd_uhb(struct iwx_softc *, struct iwx_phy_ctxt *, uint8_t,
                                uint8_t, uint32_t, uint32_t);
    int    iwx_phy_ctxt_cmd_v3(struct iwx_softc *, struct iwx_phy_ctxt *, uint8_t,
                                uint8_t, uint32_t, uint32_t);
    int    iwx_phy_ctxt_cmd(struct iwx_softc *, struct iwx_phy_ctxt *, uint8_t,
            uint8_t, uint32_t, uint32_t);
    int    iwx_send_cmd(struct iwx_softc *, struct iwx_host_cmd *);
    int    iwx_send_cmd_pdu(struct iwx_softc *, uint32_t, uint32_t, uint16_t,
            const void *, bool *published = nullptr); // Lets the caller distinguish a local refusal.
    int    iwx_send_cmd_status(struct iwx_softc *, struct iwx_host_cmd *,
            uint32_t *);
    int    iwx_send_cmd_pdu_status(struct iwx_softc *, uint32_t, uint16_t,
            const void *, uint32_t *);
    void    iwx_free_resp(struct iwx_softc *, struct iwx_host_cmd *);
    void    iwx_cmd_done(struct iwx_softc *, int, int, int);
    const struct iwx_rate *iwx_tx_fill_cmd(struct iwx_softc *, struct iwx_node *,
            struct ieee80211_frame *, uint32_t *, uint32_t *);
    uint32_t iwx_get_tx_ant(struct iwx_softc *sc, struct ieee80211_node *ni,
                            const struct iwx_rate *rinfo, int type, struct ieee80211_frame *wh);
    void    iwx_toggle_tx_ant(struct iwx_softc *sc, uint8_t *ant);
    void    iwx_tx_update_byte_tbl(struct iwx_softc *, struct iwx_tx_ring *, int, uint16_t, uint16_t);
    int    iwx_tx(struct iwx_softc *, mbuf_t, struct ieee80211_node *, int);
    int    iwx_flush_sta_tids(struct iwx_softc *, int, uint16_t);
    int    iwx_flush_sta(struct iwx_softc *, struct iwx_node *);
    int    iwx_drain_sta(struct iwx_softc *sc, struct iwx_node *, int);
    int    iwx_beacon_filter_send_cmd(struct iwx_softc *,
            struct iwx_beacon_filter_cmd *);
    int    iwx_update_beacon_abort(struct iwx_softc *, struct iwx_node *, int);
    void    iwx_power_build_cmd(struct iwx_softc *, struct iwx_node *,
            struct iwx_mac_power_cmd *);
    int    iwx_power_mac_update_mode(struct iwx_softc *, struct iwx_node *);
    int    iwx_power_update_device(struct iwx_softc *);
    int    iwx_enable_beacon_filter(struct iwx_softc *, struct iwx_node *);
    int    iwx_disable_beacon_filter(struct iwx_softc *);
    int    iwx_add_sta_cmd(struct iwx_softc *, struct iwx_node *, int);
    int    iwx_add_aux_sta(struct iwx_softc *);
    int    iwx_rm_sta_cmd(struct iwx_softc *, struct iwx_node *);
    int    iwx_rm_sta(struct iwx_softc *, struct iwx_node *);
    uint8_t iwx_umac_scan_fill_channels(struct iwx_softc *sc,
                                struct iwx_scan_channel_cfg_umac *chan, int n_ssids, int bgscan);
    int iwx_fill_probe_req_v1(struct iwx_softc *sc, struct iwx_scan_probe_req_v1 *preq1);
    int    iwx_fill_probe_req(struct iwx_softc *, struct iwx_scan_probe_req *);
    int    iwx_config_umac_scan(struct iwx_softc *);
    int    iwx_config_legacy_umac_scan(struct iwx_softc *);
    int iwx_umac_scan_size(struct iwx_softc *sc);
    struct iwx_scan_umac_chan_param *iwx_get_scan_req_umac_chan_param(struct iwx_softc *sc, struct iwx_scan_req_umac *req);
    void *iwx_get_scan_req_umac_data(struct iwx_softc *sc, struct iwx_scan_req_umac *req);
    int    iwx_umac_scan(struct iwx_softc *, int);
    int    iwx_umac_scan_v12(struct iwx_softc *, int);
    int    iwx_umac_scan_v14(struct iwx_softc *, int);
    void    iwx_mcc_update(struct iwx_softc *, struct iwx_mcc_chub_notif *);
    uint8_t    iwx_ridx2rate(struct ieee80211_rateset *, int);
    int    iwx_rval2ridx(int);
    int    iwx_rate2idx(int);
    void    iwx_ack_rates(struct iwx_softc *, struct iwx_node *, int *, int *);
    void    iwx_mac_ctxt_cmd_common(struct iwx_softc *, struct iwx_node *,
            struct iwx_mac_ctx_cmd *, uint32_t);
    void    iwx_mac_ctxt_cmd_fill_sta(struct iwx_softc *, struct iwx_node *,
            struct iwx_mac_data_sta *, int);
    int    iwx_mac_ctxt_cmd(struct iwx_softc *, struct iwx_node *, uint32_t, int);
    int    iwx_clear_statistics(struct iwx_softc *);
    int    iwx_update_quotas(struct iwx_softc *, struct iwx_node *, int);
    void    iwx_add_task(struct iwx_softc *, struct taskq *, struct task *);
    void    iwx_del_task(struct iwx_softc *, struct taskq *, struct task *);
    int    iwx_scan(struct iwx_softc *);
    static int    iwx_bgscan(struct ieee80211com *);
    int    iwx_umac_scan_abort(struct iwx_softc *);
    int    iwx_scan_abort(struct iwx_softc *);
    int    iwx_rs_rval2idx(uint8_t);
    uint16_t iwx_rs_ht_rates(struct iwx_softc *, struct ieee80211_node *, int);
    uint16_t iwx_rs_fw_get_config_flags(struct iwx_softc *sc);
    int    iwx_rs_init(struct iwx_softc *, struct iwx_node *, bool update);
    void iwx_rs_update(struct iwx_softc *sc, struct iwx_tlc_update_notif *notif);
    int    iwx_enable_mgmt_queue(struct iwx_softc *);
    int    iwx_apply_phy_update(struct iwx_softc *, struct iwx_phy_ctxt *, struct ieee80211_channel *,
                                uint8_t, uint8_t, uint32_t);
    int    iwx_phy_ctxt_update(struct iwx_softc *, struct iwx_phy_ctxt *,
                               struct ieee80211_channel *, uint8_t, uint8_t, uint32_t);
    int    iwx_auth(struct iwx_softc *);
    int    iwx_deauth(struct iwx_softc *);
    int    iwx_run(struct iwx_softc *);
    int    iwx_run_stop(struct iwx_softc *);
    static struct ieee80211_node *iwx_node_alloc(struct ieee80211com *);
    static int    iwx_set_key(struct ieee80211com *, struct ieee80211_node *,
           struct ieee80211_key *);
    static void    iwx_delete_key(struct ieee80211com *,
           struct ieee80211_node *, struct ieee80211_key *);
    int    iwx_media_change(struct _ifnet *);
    static void    iwx_newstate_task(void *);
    static int    iwx_newstate(struct ieee80211com *, enum ieee80211_state, int);
    void    iwx_endscan(struct iwx_softc *);
    void    iwx_fill_sf_command(struct iwx_softc *, struct iwx_sf_cfg_cmd *,
            struct ieee80211_node *);
    int    iwx_sf_config(struct iwx_softc *, int);
    int    iwx_send_bt_init_conf(struct iwx_softc *);
    int    iwx_send_soc_conf(struct iwx_softc *);
    int    iwx_send_update_mcc_cmd(struct iwx_softc *, const char *);
    int    iwx_send_temp_report_ths_cmd(struct iwx_softc *);
    int    iwx_init_hw(struct iwx_softc *);
    int    iwx_init(struct _ifnet *);
    static void    iwx_start(struct _ifnet *);
    void    iwx_stop(struct _ifnet *, unsigned origin2J = 0);
    static void    iwx_watchdog(struct _ifnet *);
    static int    iwx_ioctl(struct _ifnet *, u_long, caddr_t);
    const char *iwx_desc_lookup(uint32_t);
    void    iwx_nic_error(struct iwx_softc *);
    void    iwx_nic_umac_error(struct iwx_softc *);
    void    iwx_flip_address(uint8_t *);
    int    iwx_detect_duplicate(struct iwx_softc *, mbuf_t,
            struct iwx_rx_mpdu_desc *, struct ieee80211_rxinfo *);
    int    iwx_is_sn_less(uint16_t, uint16_t, uint16_t);
    void    iwx_release_frames(struct iwx_softc *, struct ieee80211_node *,
            struct iwx_rxba_data *, struct iwx_reorder_buffer *, uint16_t,
            struct mbuf_list *);
    int    iwx_oldsn_workaround(struct iwx_softc *, struct ieee80211_node *,
            int, struct iwx_reorder_buffer *, uint32_t, uint32_t);
    int    iwx_rx_reorder(struct iwx_softc *, mbuf_t, int,
            struct iwx_rx_mpdu_desc *, int, int, uint32_t,
            struct ieee80211_rxinfo *, struct mbuf_list *);
    int    iwx_rx_pkt_valid(struct iwx_rx_packet *);
    void    iwx_rx_pkt(struct iwx_softc *, struct iwx_rx_data *,
            struct mbuf_list *);
    void    iwx_notif_intr(struct iwx_softc *);
    static int    iwx_intr(OSObject *object, IOInterruptEventSource* sender, int count);
    static int    iwx_intr_msix(OSObject *object, IOInterruptEventSource* sender, int count);
    static int    iwx_match(IOPCIDevice *);
    int    iwx_preinit(struct iwx_softc *);
    void    iwx_attach_hook(struct device *);
    bool    iwx_attach(struct iwx_softc *, struct pci_attach_args *);
    static void    iwx_init_task(void *);
    int    iwx_activate(struct iwx_softc *, int);
    int    iwx_resume(struct iwx_softc *);
    
public:
    IOInterruptEventSource* fInterrupt;
    struct pci_attach_args pci;
    struct iwx_softc com;
    // The command that puts the second channel context on 44, kept off the stack.
    struct iwx_phy_context_cmd channelContextCommand = {};

    // 2F: appended local diagnostic storage; no base/com offsets or vtable changes.
    struct Alive2FData {
        uint32_t word[60];
        uint64_t address[11];
    } fAlive2F = {};
    static_assert(sizeof(Alive2FData) == 328, "2F wire schema size");
    uint32_t fAlive2FEvents[12] = {};
    uint32_t fAlive2FPhase = 0;
    thread_t fAlive2FOwner = nullptr;
    bool alive2FOwned() const;
    void alive2FStep(uint32_t stage);
    int alive2FResult(uint32_t stage, int result);
    void alive2FEvent(unsigned index);
    void alive2FSnapshot(unsigned offset);
    uint16_t alive2FStatus(uint16_t status);
    void alive2FTerminal(IOPCIDevice *provider, bool attached);
    struct Rx2GRecord { uint32_t word[32]; uint64_t address[2]; };
    struct Rx2GData { uint32_t header[4]; Rx2GRecord record[16]; };
    static_assert(sizeof(Rx2GRecord) == 144 && sizeof(Rx2GData) == 2320, "2G RX wire layout");
    Rx2GData fRx2GLive = {}, fRx2GWire = {};
    uint32_t fRx2GTotal = 0, fRx2GHw = 0;
    uint64_t fTime2G[16] = {};
    static uint64_t time2GNow();
    void time2GMark(unsigned index);
    int rx2GBegin(struct iwx_softc *, struct iwx_rx_data *, mbuf_t);
    void rx2GHeader(int, struct iwx_rx_packet *, uint32_t, int);
    void rx2GWord(int, unsigned, uint32_t);
    void rx2GFinish(int, uint32_t);
    void rx2GSnapshot();
    // 2H mapped packet backing uses the same iwx_dma_info ownership representation
    // as persistent ring DMA. RX slot policy is separate from future TX/command policy.
    // Pinned Dexter methods; only method names differ, not packet algorithms.
    int  dexterOriginal_iwx_alloc_rx_ring(struct iwx_softc *sc, struct iwx_rx_ring *ring);
    void  dexterOriginal_iwx_update_rx_desc(struct iwx_softc *sc, struct iwx_rx_ring *ring, int idx);
    int  dexterOriginal_iwx_rx_addbuf(struct iwx_softc *sc, int size, int idx);
    void  dexterOriginal_iwx_rx_pkt(struct iwx_softc *sc, struct iwx_rx_data *data, struct mbuf_list *ml);
    void  dexterOriginal_iwx_notif_intr(struct iwx_softc *sc);
    int  dexterOriginal_iwx_tx(struct iwx_softc *sc, mbuf_t m, struct ieee80211_node *ni, int ac);
    void  dexterOriginal_iwx_rx_tx_ba_notif(struct iwx_softc *sc, struct iwx_rx_packet *pkt, struct iwx_rx_data *data);
    void  dexterOriginal_iwx_rx_tx_cmd(struct iwx_softc *sc, struct iwx_rx_packet *pkt,               struct iwx_rx_data *data);
    void  dexterOriginal_iwx_ampdu_txq_advance(struct iwx_softc *sc, struct iwx_tx_ring *ring, int idx);
    static IOReturn  dexterOriginal__iwx_start_task(OSObject *target, void *arg0, void *arg1, void *arg2, void *arg3);
    static void  dexterOriginal_iwx_start(struct _ifnet *ifp);
    static int  dexterOriginal_iwx_intr(OSObject *object, IOInterruptEventSource* sender, int count);
    static bool  dexterOriginal_intrFilter(OSObject *object, IOFilterInterruptEventSource *src);
    // 2I: ordinary TX only. Tokens fit pre-existing iwx_tx_data tail padding.
    enum { kTx2ICount = 1024, kTx2ISize = 8192 };
    enum { Tx2IEmpty = 0, Tx2IFree, Tx2ICopying, Tx2IInflight, Tx2IQuarantined };
    struct Tx2IBacking {
        struct iwx_dma_info dma;
        struct iwx_tx_data *owner;
        uint32_t state;
        uint32_t length;
    } fTx2I[kTx2ICount] = {};
    // ZC5: immutable attach-time mapper selection; never a physical fallback.
    IOMapper *fDma5Mapper = nullptr;
    IOPCIDevice *fDma5Provider = nullptr;
    bool fDma5Selected = false, fDma5Published = false, fDma5UseMapped = false;
    bool fBoot5InterruptAdded = false, fBoot5TaskqInitialized = false, fBoot5IfAttached = false;
    unsigned fBoot5Stage = 0;
    void boot5Mark(unsigned, const char *, int error = 0);
    void boot5RemoveInterrupt();
    void boot5ConventionalStop();
    void boot5ConventionalFault();
    static IOReturn boot5ConventionalRun(OSObject *, void *, void *, void *, void *);
    static IOReturn zc16PublishRun(OSObject *, void *, void *, void *, void *);
    static void boot5ClosedInterrupt(OSObject *, IOInterruptEventSource *, int);
    bool dma5Select();
    bool dma5Mapped() const { return fDma5Selected && fDma5UseMapped; }
    bool dma5Terminal() const;
    void dma5Report(bool force = false);
    uint64_t fDma5LastReport = 0, fDma5Reports = 0, fDma5Notifs = 0;
    // Prepared reserve: a ring slot exclusively owns its lease until retirement.
    uint16_t fTx5Free[kTx2ICount] = {};
    unsigned fTx5FreeCount = 0;
    uint64_t fTx5Telemetry[32] = {}, fTx5Stamp[kTx2ICount] = {};
    bool fTx5Published[kTx2ICount] = {};
    void tx5Return(unsigned token);
    bool tx5Release(struct iwx_dma_info *);
    bool tx5RingReleasable(const struct iwx_tx_ring *) const;
    uint32_t fTx2IStats[32] = {};
    uint64_t fTx2IFirst[4] = {};
    uint32_t fTx2INext = 0;
    uint32_t fTx2IBlocked = 0;
    uint32_t fTx2IReady = 0;
    bool tx2IAllocate();
    void tx2IError(unsigned, unsigned, uint32_t);
    void tx2IReport(unsigned);
    int tx2IPrepare(struct iwx_tx_data *, mbuf_t, int, int, IOPhysicalSegment *);
    void tx2IPublished(struct iwx_tx_data *);
    void tx2IRetire(struct iwx_tx_data *, bool);
    // One atomic word serializes admission with nested stop windows. Low 16
    // bits count active iwx_tx calls; bits 16..30 count stop scopes; bit 31
    // remains closed for an unresolved ownership boundary. No waiting/lock.
    enum : uint32_t { kTx2JStop = 0x10000U, kTx2JClosed = 0x80000000U };
    uint32_t fTx2JAdmission = 0;
    bool tx2JEnter();
    void tx2JLeave();
    bool tx2IStop(unsigned);
    void tx2JStopEnd(bool, unsigned);
    struct Tx2JScope {
        ItlIwx *owner;
        ~Tx2JScope() { if (owner) owner->tx2JLeave(); }
    };
    struct Flow2JRecord {
        uint64_t ns;
        uint32_t event, code, a, b, c, status;
        uint64_t address, extra;
    };
    struct Flow2JData {
        uint32_t schema, capacity, count, dropped, snapshots, failures, overflow, firstValid;
        Flow2JRecord firstFailure;
        Flow2JRecord records[128];
    } fFlow2J = {};
    uint32_t fFlow2JBusy = 0, fFlow2JDropped = 0;
    static_assert(sizeof(Flow2JRecord) == 48 && sizeof(Flow2JData) == 6224, "2J wire layout");
    void flow2J(unsigned, unsigned, uint32_t = 0, uint32_t = 0, uint32_t = 0,
                uint32_t = 0, uint64_t = 0, uint64_t = 0);
    void flow2JPublish();
    void tx2IFree();

    // 2L observes only the unresolved management queue -> gated drain -> TX path.
    struct Start2LContext { bool entered; uint32_t reason; };
    struct Path2LRecord {
        uint64_t ns;
        uint32_t event, result, state, ifflags, driverflags, qfull;
        uint32_t mgtlen, mgtdrops, qid, ringcount, ringqueued;
        uint32_t blocked, oactive, generation, detail, fc0;
    };
    struct Path2LData {
        uint32_t word[32];
        Path2LRecord firstAttempt, firstFailure, firstTx, latest;
    } fPath2L = {};
    static_assert(sizeof(Path2LRecord) == 72 && sizeof(Path2LData) == 416, "2L wire layout");
    uint32_t fPath2LBusy = 0, fPath2LDropped = 0;
    void path2L(unsigned event, uint32_t result = 0, uint32_t detail = 0, uint32_t fc0 = 0);
    void path2LPublish();

    // ZC19 retains the bounded BA correctness counters from KGP
    // f92775e65f743e3a84d9cd3634fd8c955125bc78 and
    // 177d39aa865e6ac6d45127bc4f50c0f1a9ceb5c6, without the ZC10/ZC18
    // packet observers. Gate-only except atomic BA-task setup slots 6/7/11.
    // They do not control packet processing and are not a public wire schema.
    uint64_t fZc18Stats[12]={};
    struct AxRateSample { uint64_t seq=0, stamp=0, identity=0; uint32_t raw=0, epoch=0; };
    AxRateSample fAxRate[2]; // TLC / successful BA; one RX workloop writer
    uint32_t fAxRateEpoch=0, fAxBaEpoch=0;
    uint64_t fAxBaTicket=0, fAxBaEvents[16][8]={}, fAxBaWire[152]={}, fAxRateWire[17]={};
    void axTxRateNote(uint32_t raw, unsigned source);
    void axBaEvent(unsigned event,unsigned tid,unsigned start,int error,uint32_t status);
    void axExtraCapture();
    // AX HE only: passive small TCP/5201 handoff timing. No packet mutation.
    uint64_t fAxInputTicket=0, fAxInputEvents[64][10]={}, fAxInputWire[656]={};
    int axInputHandoff(struct iwx_softc *, struct mbuf_list *, unsigned path);

    // ZC19 watchdog-owned copy, schema 19/1; no hot-path instrumentation.
    uint64_t fZc19Health[32]={}, fZc19Miss=0, fZc19PublishFail=0;
    static IOReturn zc19Snapshot(OSObject*,void*,void*,void*,void*);
    void zc19Publish();

    // 2M: a coalesced software event on the SAME workloop as mainCommandGate.
    // The lock protects event lifetime/signalling only; never held across gates.
    IOSimpleLock *fDrain2MLock = nullptr;
    IOInterruptEventSource *fDrain2MEvent = nullptr;
    bool fDrain2MPending = false, fDrain2MPaused = true, fDrain2MClosed = false;
    uint32_t fDrain2MEpoch = 0;
    uint32_t fDrain2MStats[24] = {}, fDrain2MWire[24] = {};
    bool drain2MSetup();
    void drain2MRequest();
    uint32_t drain2MPause();
    void drain2MArm(uint32_t);
    void drain2MRemove();
    static IOReturn drain2MFence(OSObject *, void *, void *, void *, void *);
    static void drain2MAction(OSObject *, IOInterruptEventSource *, int);

    enum { kCmd2KCount = IWX_CMD_QUEUE_SIZE_GEN3, kCmd2KSize = 4096 };
    enum { Cmd2KFree = 0, Cmd2KCopying, Cmd2KInflight, Cmd2KCompleting, Cmd2KDone, Cmd2KQuarantined };
    struct Cmd2KBacking {
        iwx_dma_info dma;
        uint32_t state, serial, code, generation, callerDone, length;
        mbuf_t packet;
        uint64_t observedAddress;
    } fCmd2K[kCmd2KCount] = {};
    uint32_t fCmd2KFrozen = 0, fCmd2KResetDepth = 0, fCmd2KEpoch = 0;
    uint32_t fCmd2KStats[32] = {};
    uint64_t fCmd2KFirst[8] = {}, fCmd2KLast[8] = {};
    uint32_t fCmd2KDiagBusy = 0;
    bool cmd2KAvailable(unsigned);
    bool cmd2KClaim(unsigned, uint32_t, uint32_t, uint32_t, uint32_t *);
    int cmd2KPrepare(unsigned, uint32_t, uint32_t, mbuf_t, size_t, iwx_tx_data *, bool *, uint64_t *, void **);
    void cmd2KFinish(unsigned, uint32_t, bool, int);
    int cmd2KDone(unsigned, int, iwx_tx_data *);
    void cmd2KDoneEnd(unsigned);
    void cmd2KResetBegin();
    void cmd2KResetEnd();
    void cmd2KThaw();
    void cmd2KQuarantine(unsigned);
    void cmd2KError(unsigned, unsigned, uint32_t);
    void cmd2KObserve(unsigned, unsigned, uint32_t = 0);
    void cmd2KReport(unsigned);
    void cmd2KFree();

    struct iwx_dma_info fRxBacking2H[IWX_RX_MQ_RING_COUNT] = {};
    uint32_t fRxMap2H[16] = {}, fRxMapWire2H[16] = {};
    uint64_t fDetach2H[10] = {};
    void rx2HError(unsigned, unsigned, IOReturn);
    bool rx2HAllocate(unsigned);
    bool rx2HCopy(unsigned, mbuf_t);

    // B1-ZC4: prepared replacement supply is independent of stack retention.
    enum { kRxZcCount = IWX_RX_MQ_RING_COUNT * 4, kRxZcNone = kRxZcCount };
    KgpRxZcPool *fRxZcPool = nullptr;
    KgpRxZcLife *fRxZcLife = nullptr;
    unsigned fRxZcSlot[IWX_RX_MQ_RING_COUNT] = {};
    bool fRxZcPublished=false, fRxZcTerminal=false, fRxZcRunning=false, fRxZcCleanHandoff=false;
    uint32_t fRxZcClosing=0, fRxZcFault=0, fRxZcGeneration=0, fRxZcEpoch=0;
    uint64_t fRxZcSynced=0, fRxZcReplaced=0, fRxZcStarved=0, fRxZcNotif=0;
    uint64_t fRxZcLastReport=0, fRxZcSnapshots=0, fRxZcPropertyFailures=0;
    bool fRxZcReportedFault=false, fRxZcPressure=false;
    uint64_t fRxZcEpisodes=0, fRxZcRecoveries=0, fRxZcBatchQueued=0, fRxZcBatchMax=0;
    uint64_t fRxZcFirstPressure[24]={}, fRxZcLastRecovery[24]={};
    bool rxZcSetup();
    void rxZcTelemetry(const uint64_t *);
    bool rxZcReplace(unsigned);
    bool rxZcArm();
    static IOReturn rxZcArmAction(OSObject *,void *,void *,void *,void *);
    static IOReturn rxZcCloseAction(OSObject *,void *,void *,void *,void *);
    bool rxZcFailed() const;
    void rxZcFail(uint32_t);
    bool rxZcSync(unsigned,mbuf_t);
    bool rxZcRepost(unsigned);
    void rxZcTerminal();
    bool rxZcFree();
    void rxZcPressureRecord(uint64_t *,unsigned);
    void rxZcReport(unsigned);
    // ZC25 watchdog-owned immutable-after-capture publication buffers.
    // Never written by notification paths; no retained pool/mbuf/DMA pointer.
    uint64_t fRxZcPeriodic[64]={};
    uint64_t fRxZcPeriodicFirstPressure[24]={}, fRxZcPeriodicLastRecovery[24]={};
    bool fRxZcPeriodicReady=false;
    void rxZcCapturePeriodic();
    void rxZcPublishPeriodic();

    // Fixed-size counters: the watchdog-owned wire, and rare atomic error/rate summaries.
    uint64_t fZc28Rare[8]={}, fZc28Wire[32]={}, fZc28PubFail=0;
    void zc28Note(unsigned,uint64_t=0,uint64_t=0,uint64_t=0);
    void zc28Aggregate(const struct iwx_rx_packet *);
    void zc28Capture();
    void zc28Publish();

    // P10R4D: AX-only passive TLC/BA/RX diagnostic, published by the
    // existing watchdog. No packet-path logging, allocation or registry IO.
    uint64_t fAxHeDiagStats[88]={}, fAxHeDiagWire[96]={};
    bool axHeDiagActive(struct iwx_softc *);
    void axHeDiagRx(struct iwx_softc *, uint32_t, bool, bool);
    void axHeDiagBa(struct iwx_softc *, const struct iwx_compressed_ba_notif *);
    void axHeDiagSingle(struct iwx_softc *, const struct iwx_tx_resp *, int, int);
    void axHeDiagCapture();
    void axHeDiagPublish();

    // PC1 control is serialized by the existing main workloop, not a new worker.
    struct Pc1Advance { iwx_tx_ring *ring; int index; unsigned generation; };
    uint32_t fPc1ResetEpoch=0, fPc1TerminalEpoch=0, fPc1ExpectedGeneration=0;
    uint32_t fPc1LastMaster=0, fPc1Fault=0, fPc1Recoveries=0, fPc1QuarantineCount=0;
    uint32_t fPc1Suspended=0, fPc1DroppedCompletion=0, fPc1StaleFlush=0;
    uint32_t fPc1LastRefusal=0, fPc1PublishFailures=0, fPc1Snapshots=0;
    void pc1Report();
    static IOReturn pc1StopAction(OSObject *,void *,void *,void *,void *);
    static IOReturn pc1RingAction(OSObject *,void *,void *,void *,void *);
    static IOReturn pc1AdvanceAction(OSObject *,void *,void *,void *,void *);
    static IOReturn pc1StopEndAction(OSObject *,void *,void *,void *,void *);
    static IOReturn pc1RecoverAction(OSObject *,void *,void *,void *,void *);


    // Private BE200 GL-C0/FM-C0 transport and single-link experiment.
    // Separate GL92 receive-only ownership from every station TX ring.
    IOTimerEventSource *rxTimer = nullptr;
    bool rxTimerRemoved = false;
    void rxArm(unsigned delay);
    void rxRemoveTimer();
    // The HAL owns the port through final release. Only RX arms
    // the controller timer; all timer pointer changes use the main gate.
    awdl_peer::Input *peerInput = nullptr;
    IOSimpleLock *peerLock = nullptr;
    awdl_channels::Profile awdlChannels; // protected by withPeer
    struct task awdlMccTask = {};
    // The main workloop owns the last CHUB request in this firmware lifetime.
    awdl_channels::MccWorker mccWorker; // Lifetime apply diagnostics
    uint64_t mccRevision = 0;
    uint16_t mccCountry = 0;
    int mccSource = -1;
    bool mccPending = false, mccRetryAfterLeave = false;
    // A country event held for the worker, and the count of those held and posted.
    bool mccEventOwed = false;
    uint64_t mccEventsHeld = 0, mccEventsLate = 0;
    static void refreshAwdlMcc(void *);
    void applyPendingMcc(iwx_softc *, bool enteringScan);
    void resetMccNotification(iwx_softc *);
    bool recordMccNotification(iwx_softc *, uint16_t, uint8_t);
    uint8_t awdlStationPrimary(); // Exact associated primary for GET 207
    void captureAwdlProfile(iwx_softc *, const uint16_t *, const uint32_t *, unsigned,
                            uint16_t domain, uint64_t generation);
    // Only the dedicated source consumes the pending opening.
    IOTimerEventSource *openingTimer = nullptr;
    uint64_t openingEdgeNs = 0, openingDeadlineNs = 0;
    bool armOpeningAt(uint64_t ns) {
        // The target is x86_64. Verify the Mach deadline maps to the exact
        // requested uptime ns using the conversion already in the pinned ABI.
        const uint64_t absoluteDeadline = ns;
        uint64_t uptimeNs;
        absolutetime_to_nanoseconds(absoluteDeadline, &uptimeNs);
        return uptimeNs == ns &&
            openingTimer->wakeAtTime(kIOTimeOptionsWithLeeway, absoluteDeadline, 0) == kIOReturnSuccess;
    }
    uint64_t peerWakeNs = 0; // Earliest pending wake under the main gate.
    IOTimerEventSource *peerTimer = nullptr;
    template<class Action> void withPeer(Action action) {
        if (!peerInput || !peerLock) return;
        auto flags = IOSimpleLockLockDisableInterrupt(peerLock);
        action(*peerInput);
        IOSimpleLockUnlockEnableInterrupt(peerLock, flags);
    }
    void peerRevoke();
    void peerScan(bool roaming = false); // Carry the origin through the workloop gate.
    void peerStationChange();
    // Controller validates the VIF for each gated registry sample.
    awdl_peer::FamilySnapshot (*sampleFamily)(IOEthernetController *) = nullptr;
    awdl_peer::RearmRefusal stationRearmStatus(); // Gated reassociation check
    enum RxReason { RxIdle, RxEnabled, RxScan, RxStation, RxPower, RxDisabled,
        RxVersion, RxCommand, RxDeadline, RxFirmware, RxLimit, RxAddress, RxHealth, RxPhaseA, RxPhaseB, RxSession, RxInfraMacRemoved, RxRestart };
    struct PrivateRx {
        bool epoch = false, wanted = false, busy = false, closing = false;
        // Fence untagged private notifications across REMOVE.
        bool windowsRetired = false;
        // Zero deadline with a closed fence means unconfirmed REMOVE.
        uint64_t quarantineUntil = 0, quarantineHits = 0, lateNotifs = 0;
        bool deferredScan = false, cacheScan = false;
        bool needsTick() const { return stage || busy || deferredScan ||
            quarantineUntil ||
            (wanted && !latch); }
        uint64_t syncTrue = 0, syncFalse = 0, lastGateChange = 0;
        unsigned nextTickMS = 1000; // Qualified shadow ADD deadline
        uint64_t lastPublish = 0;
        unsigned scanCalls = 0, firmwareStatus = UINT32_MAX;
        unsigned holds = 0, stage = 0, phase = 0, session = 0;
        unsigned reason = RxIdle, latch = 0, channel = 0, activations = 0, abandoned = 0;
        uint32_t submissions = 0;
        // Chained ADDs have a distinct owner and lifetime budget.
        unsigned chainedRequests = 0;
        unsigned sparseRequests() const {
            return requested-chainedRequests;
        }
        unsigned requested = 0, accepted = 0, started = 0, ended = 0;
        unsigned failures = 0, timeouts = 0, mismatches = 0;
        int status = 0, generation = 0, queue = -1;
        uint32_t reset = 0;
        uint64_t transition = 0, phaseStart = 0, lastStart = 0, requestTime = 0;
        uint8_t vif[6] = {}, address[6] = {}, ap[6] = {};
        uint32_t zeroPadded = 0; // Newly admitted phase A actions.
        struct Sample {
            uint32_t management[5] = {}, accepted[2] = {}, rejects[awdl_rx::ReasonCount] = {};
            uint32_t rssi[4] = {}, positive = 0;
        } sample[3]; // A outside, B outside, B inside
        iwx_dma_info descriptors = {}, byteCounts = {};
    } privateRx;
    int switchChannelContext();
    void liftRestartLatch();
    // Openings of the private path, limited per stretch of time and not per boot.
    awdl_switch::OpeningLimit rxOpenings;
    void rxOpeningGivenUp();
    void liftOpeningLimit();
    // Holds are stack-owned across command sleeps, including a concurrent reset.
    struct RxHold {
        unsigned &count;
        explicit RxHold(unsigned &n) : count(n) { ++count; }
        ~RxHold() { --count; }
    };
    bool rxDeferScan(bool cacheOnly);
    void rxWanted(bool enable, const uint8_t *vif, int syncSet = -1);
    void rxTick();
    bool sampleClockOnTick();
    void superviseLiveArm();
    bool receivePathSettled();
    void openReceivePath();
    bool receivePathMayOpen();
    bool takeReceiveIdentity();
    bool addReceiveSteps();
    void armGoesLive();
    void beginArmSupervision(awdl_peer::Input &p, int managerEnable);
    void serviceReceiveWindows(uint64_t now);
    bool planShadowRequest(uint64_t now);
    bool admitPlannedWindow(awdl_peer::Input &p, uint64_t now, bool valid, uint32_t raw, uint32_t readUs);
    void requestReceiveWindow(uint64_t now);
    int rxClose(RxReason,bool firmwareScan = false);
    /* One close of the private receive path, and what its steps work out. */
    struct PathClose {
        RxReason why{};                 // why the path closes
        bool firmwareScan = false;      // a scan the firmware started, not the driver
        int generation = 0;             // the device's generation and reset epoch at the start;
        uint32_t epoch = 0;             //   a change means the device was restarted under the close
        int drainError = 0;             // the wait for a held frame failed
        int err = 0;                    // the first error of the removal
        bool heldFrameUnreturned = false; // the device never returned a frame it holds
        int result = 0;                 // what rxClose returns where a step ended the close
    };
    bool closeEnds(PathClose &close, int result);
    bool armAllowsClose(PathClose &close);
    bool pauseAllowsClose(PathClose &close);
    void *closeWaitsFor();
    bool waitForBusyPath(PathClose &close);
    void countFlushEnd();
    bool drainHeldFrame(PathClose &close);
    bool removeArmIdentity(PathClose &close);
    void removeInstalledStages(PathClose &close);
    void releaseArmQueue(PathClose &close);
    void rxStopped();
    bool rxShadowChannel();
    bool rxPeerChannel(unsigned channel);
    bool rxClock(uint32_t &, uint32_t &);
    bool rxNotification(const void *, size_t);
    bool noteCoverageProbe(unsigned start, unsigned status);
    void tripOnEarlyEnd(bool localGrant);
    void noteRootGrant(unsigned start, unsigned status);
    void noteShadowWindow(unsigned start);
    void settleSessionState(unsigned start, unsigned status);
    void rxRocNote(const void *, size_t); // Firmware c107 only.
    /* The link of our own in place of the hold. Gate-serialized. */
    int c0Join(unsigned context, uint32_t &failed);
    int c0ChannelContext();
    void c0LinkFields(iwx_link_config_cmd &link);
    int c1Associate(bool on);
    /* One peer station for the test sender. The address is
     * kept here only. */
    uint64_t fPeer[kgp_bz::PeerWords] = {};
    uint8_t peerAddress[6] = {};
    volatile uint8_t peerState = kgp_bz::PeerIdle;
    int peerGeneration = 0;
    struct task peerTask = {};
    void peerPublish() { fPeer[kgp_bz::PeerVersion] = 1; fPeer[kgp_bz::PeerStateWord] = peerState;
        if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_PEER", fPeer, sizeof(fPeer)); }
    void peerProbeSeen(const uint8_t *frame, size_t bytes);
    void peerProbeRemove();
    int peerProbeStep(unsigned step);
    static void peerProbeTask(void *arg);
    // NAN start and stop beside the station, published as KGP_BE200_NAN.
    uint64_t fNan[kgp_bz::NanWords] = {};
    uint64_t nanWindowUs = 0, nanNextNs = 0;
    volatile bool nanWanted = false; // Asked for at the run state, tried from the receive path.
    void nanAsk();
    void nanPoll();
    volatile uint8_t nanState = kgp_bz::NanIdle;
    int nanGeneration = 0;
    struct task nanTask = {};
    void nanPublish() { fNan[kgp_bz::NanVersion] = 1; fNan[kgp_bz::NanStateWord] = nanState;
        if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_NAN", fNan, sizeof(fNan)); }
    int nanCommand(unsigned step, bool remove);
    void nanStop();
    // The holds that took the place of ends "for the boot" (SelfReset.hpp, ItlIwxSelfReset.inc).
    self_reset::Holds selfReset;
    uint64_t selfResetLookNs = 0, receiveLatchWaits = 0; // the next look, one a second; lifts put off
    uint64_t selfResetRecord[self_reset::Holds::Words] = {}; // as published; kept off the receive path's stack
    void selfResetPublish();
    void selfResetBegin(self_reset::Latch latch);
    bool selfResetLift(self_reset::Latch latch);
    bool selfResetTend(self_reset::Latch latch, bool ended);
    void selfResetTick();
    void liftNanStartHolds();
    void liftNanHolds();
    void liftTransmitHolds();
    bool receiveLatchLifts() const;
    void liftReceiveLatch();
    bool nanLinkLeftSteps = false; // the link's failed start could not remove all it had added
    // The channel contexts of the NAN link and of the link on 6, as last given to the
    // device, and their removal when NAN has left (nanContextsRelease).
    struct iwx_phy_context_cmd nanContextSent = {}, sixContextSent = {};
    struct ContextRemovals { uint64_t link = 0, six = 0, refused = 0, lastError = 0, leftDuringHold = 0; } nanContextRemovals;
    void nanContextsRelease();
    int nanContextRemove(struct iwx_phy_context_cmd &sent, bool &added);
    // Counters only. Published from here: the block of NAN commands publishes nothing itself.
    void nanContextsPublish() {
        if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_NAN_CONTEXTS", &nanContextRemovals, sizeof(nanContextRemovals)); }
    // The multicast filter of the NAN MAC: at most four in ten minutes (CountPerStretch.hpp).
    // The wake of a rest is not bound by it: its new MAC has no filter, and the rest is
    // bound by NanLinkRest.hpp.
    count_per_stretch::Counter<4, 600000000> nanMcastWindow;
    void nanNote(unsigned id, const uint8_t *data, size_t bytes);
    void nanForget(); // After a restart of the device nothing of NAN stands.
    int nanQueueAdd(unsigned station, unsigned tid, iwx_dma_info &descriptors, iwx_dma_info &counts, unsigned word);
    bool nanCarries(); // Whether the AWDL path may open on the NAN link.
    void nanDataOwn(uint8_t *out);
    uint8_t nanOwnData[6] = {}; // the link's data address: the AWDL interface's; memory only
    kgp_bz::NanSenders nanSenders = {}; // Who sends AWDL frames at a share sheet's rate; memory only.
    // The NAN link's width. Kept over a restart of the device.
    bool nanMacGroupOff = false; uint64_t nanMacGroupSent = 0, nanMacGroupRefused = 0;
    bool nanMcastOff = false; uint64_t nanMcastSent = 0, nanMcastRefused = 0; uint16_t dataGroupSequence = 0;
    bool nanLinkWide = false; kgp_bz::NanWideHold nanWideHold; uint64_t nanWideSince = 0, nanWideSet = 0, nanWideNarrow = 0, nanWideError = 0;
    int nanPathQueue = -1; // The arm's queue on the multicast data station, kept while the link stands.
    // The station and NAN outlive a resting link.
    nan_rest::Rest nanRest;
    // Exclude other issuers during command sleep.
    thread_t nanStopThread = nullptr;
    nan_rest::Beacons nanRestBeacons;
    uint64_t nanRestPublishedUs = 0;
    bool nanRestBusy = false;
    IOTimerEventSource *nanRestTimer = nullptr;
    struct task nanRestTask = {};
    void nanRestArm();
    void nanRestFire();
    nan_silence::PlanHold nanRestHeldBy();
    bool nanRestClear();
    bool nanRestFree();
    static void nanRestRunTask(void *arg);
    // Serialize local schedule changes on systq.
    nan_plan::Shape nanPlan;
    // Where our sync frames stop and what holds the plan worker (NanSilence.hpp).
    nan_silence::Watch nanSilence;
    uint64_t nanSilenceWords[nan_silence::Words]{}; // the snapshot's copy, kept off the stack
    uint64_t nanQuestionWide[2]{}; // Rounds of questions to one peer, and those met outside the full shape.
    uint64_t nanMasterAlive[2]{}; // Frames of the master heard away from 44, and times they kept it.
    uint64_t nanWeakKept[2]{}; // Faint frames of a candidate that left its votes alone.
    uint64_t nanOpenWide[2]{}; // TCP opens of ours to one peer, and those met outside the full shape.
    uint64_t nanAnswerGroup = 0; // Answers of a peer to us alone, handed up as sent to the group.
    // 250,000 octets of peers' data in the last quarter second and the one before.
    bool nanRxHeavy(uint64_t us) const {
        const auto &inbound = nanPlan.demand.inbound;
        return us/250000-inbound.bin <= 1 && inbound.current.octets+inbound.previous.octets >= 250000;
    }
    uint64_t nanBulkBegun[3]{}; // Runs of the bulk meter begun; by a small packet; within 30 s of the last.
    // Answers to a request for a session that the airtime of the
    // acknowledgements would have held: 0 at the request, 1 at the doorbell.
    uint64_t nanReplyBesideAcks[2]{};
    // The peer sending under a session we do not hold, and the frame
    // that tells it (NanRxBaOrphan). The record beside it only carries the peer's address
    // to the sender of that frame; no station of the device stands behind it.
    kgp_bz::NanRxBaOrphan nanRxBaOrphan;
    kgp_bz::NanPeerSwitchLog nanPeerSwitches;
    bool nanRxBaTell(unsigned tid, uint64_t gp2);
    void nanRxBaOrphanSeen(const uint8_t *frame, unsigned bytes, bool aggregated);
    void nanPeerSwitchNote(bool byRequest);
    // Frames of the peer heard on the station's primary in a bulk run.
    // 0 all, 1 X not serving, 2 the peer being chosen or a restart, 3 our role, 4 the
    // station added anew, 5 the primary, 6 no slot left in the plan, 7 a sync frame not
    // legacy, 8 not decoded, 9 no channel list, 10 ITS SLOT NOT OURS, 11 its
    // list not on the primary there, 12 the edge of the slot, 13 data not for us or not
    // decoded, 14 the gate, 15 counted as heard. nanReturnOff: for place 10, its slot
    // less ours, modulo 16.
    uint64_t nanReturnWhy[16]{}, nanReturnOff[16]{};
    // Sync frames of the peer that reached the proof of X, by what the firmware reported:
    // 0 narrow and legacy, 1 wide and legacy (a duplicate over the block), 2 narrow and
    // not legacy, 3 wide and not legacy.
    uint64_t nanReturnSync[4]{};
    // Sync frames of the master we follow. 0 arrived, 1 no acquisition,
    // 2 the receive state, 3 the channel, 4 past those three, 5 given to the observer;
    // 6 to 12 the observer's skips (paused, scan, breaker, demand, withdrawal, decode,
    // election); 13 to 19 the election's refusals (repeat, no 44 slot, not eligible, votes,
    // clock, weak, below the family); 20 the prediction renewed; 21 none of these.
    uint64_t nanMasterRx[24]{};
    // A follower's window ends, by the first part that kept the opening
    // away: 0 no device clock, 1 fewer than three anchors, 2 the prediction not managed by
    // the air, 3 the master's profile not valid, 4 the sender not the root, 5 the shape of
    // its sequence, 6 its last frame older than 0.6 s, 7 the device clock more than 0.6 s
    // past it, 8 its count to the window; 9 an opening. A follower's sync frames at their gate:
    // 10 our mode not the peer's, 11 the profile not valid, 12 the master lost, 13 passed.
    uint64_t nanFollowWhy[16]{};
    // The place that refused X (first row) or ended a run (second) for
    // the clock or for drift. 0 a note without octets, 1 the role of the offer, 2 the role
    // or primary of the run, 3 the anchor's clock (no role, or the last window incomplete),
    // 4 the root's timeline, 5 the follower's prediction (12 not ready, 13 another lock or
    // generation, 14 another sender or root, 15 older than 0.6 s), 6 no device clock,
    // 7 no note for 0.75 s, 8 the mode check, 9 the offer's role in a run, 10 the anchor's
    // drift, 11 the opening more than 1 TU from the anchor.
    uint64_t nanXWhy[2][16]{};
    nan_probe::Reason nanXAt(unsigned place, nan_probe::Reason why) {
        ++nanXWhy[nanX.running()][place];
        return why;
    }
    // Runs of X under 1 s, 4 s, 16 s, 64 s and longer; the longest and
    // the sum in microseconds; runs that ended with the device faulted or restarted.
    uint64_t nanXRunStart = 0, nanXRuns[8]{};
    void nanXRunEnd(uint64_t now) {
        if (!nanXRunStart) return;
        const uint64_t us = now-nanXRunStart;
        nanXRunStart = 0;
        ++nanXRuns[us < 1000000 ? 0 : us < 4000000 ? 1 : us < 16000000 ? 2 : us < 64000000 ? 3 : 4];
        if (us > nanXRuns[5]) nanXRuns[5] = us;
        nanXRuns[6] += us;
        nanXRuns[7] += fBzFault || nanGeneration != com.sc_generation;
    }
    uint64_t nanXAlone[4]{}; // The link on 6 removed for X, of those not gone; set up again after X, of those active.
    nan_route::Hold nanRouteHold;
    uint64_t nanRolelessHeard[2]{}; // Sync frames with no role given to the election, and those met outside the full shape.
    uint64_t nanHeardOn44[2][4]{}; // Frames outside a session, without and with a role, by the part that failed.
    // Sync frames of other devices while we follow nobody: heard, held by the
    // acquisition gate, by the receive state, by the channel, by the coverage rule, given to the election.
    uint64_t nanRoleless[6]{};
    mutable uint64_t nanPlanAged = 0; // Counted in the room check, which reads only.
    bool nanFillRun(unsigned primary);
    bool nanFillStop();
    // The channel-6 entry. Same gate as the fill.
    nan_six::Six nanSix;
    nan_six::Recovery nanSixRecovery; // One restart per faulted generation.
    bool fBzSixPhyAdded = false; // the third channel context exists in the firmware
    bool nanStopHeld = false;    // the last departure could not release our links
    bool nanSixLinkGone = false; // the last link stop removed everything it had
    bool nanSixSetup = false;    // the link's task is between its first step and its last
    bool nanSixLeaving = false;  // a stop of the link sleeps in a command
    // The driver's side of the paths in NanSix.hpp, for the fixed-link form.
    struct NanSixIo {
        ItlIwx &h;
        uint64_t started;
        bool evidence;             // this pass measured a follower whose master names 6
        uint8_t *given = nullptr;  // a schedule of the fill, the plan, the link or X, sent as it is
        int error = 0;             // of the last command
        bool published = false;    // it was handed to the device
        explicit NanSixIo(ItlIwx &driver, bool measured = false);
        uint32_t generation();
        bool fault();
        bool live();
        uint64_t now();
        nan_six::Six::Result send(nan_six::Six::Command op, uint32_t bits);
        bool admit();
        bool eligible();
        bool onThread();
        bool claim();
        void release();
        void rescan(bool cache);
    };
    int nanSixEmpty();
    int nanSixSchedule(uint8_t *schedule, bool *published = nullptr);
    int nanSixContext(bool *published);
    bool nanSixNamed();
    bool nanSixAdmit(uint64_t us, bool beforeFill, bool rising, bool evidence);
    uint32_t nanSixWould();
    uint32_t nanSixWant(uint64_t us, bool evidence);
    bool nanSixRestart(uint32_t generation);
    bool nanSixFaulted(bool onX);
    bool nanSixOuter(unsigned steps, uint8_t state, uint32_t began);
    bool nanSixWork(uint64_t us, bool measured, bool &waits);
    bool nanSixHoldsX(uint64_t us);
    bool nanSixDefer(bool cache);
    void nanSixUp();
    bool nanSixUnwind();
    int nanSixLeave();
    int nanSixScan(bool mayDefer, bool cache);
    void nanSixTend();
    void nanSixSettle();
    void nanSixRetire();
    uint32_t nanSixName(uint8_t *schedule);
    unsigned nanSixSlot(uint32_t gp2);
    struct task nanPlanTask = {};
    static void nanPlanRunTask(void *arg);
    // Caller holds peerLock for the bulk timestamp.
    bool nanPlanAnchor(unsigned role, uint64_t us, nan_service::Anchor &a);
    void nanPlanDemand(uint64_t us, nan_plan::Demand::Cause frame);
    void nanPlanSearch(uint64_t us, bool brief = false);
    unsigned nanPlanRoom(const awdl_peer::Input &p, uint32_t stamp, uint64_t hostUs, uint8_t *why = nullptr) const;
    IOTimerEventSource *nanHoldTimer = nullptr;
    bool nanHoldPending = false, nanHoldOpen = false;
    uint32_t nanHoldUs = 0;
    int nanHold(bool remove, unsigned durationTU);
    void nanHoldFire();
    void nanAddressSet();
    // The NAN MAC, link and schedule, and the test sender as a peer.
    volatile uint8_t nanLinkState = kgp_bz::NanLinkIdle, nanPeerState = kgp_bz::NanPeerNone;
    uint8_t nanPeerAddress[6] = {}; // memory only: never logged or published
    struct task nanLinkTask = {}, nanPeerTask = {};
    iwx_dma_info nanDataDescriptors = {}, nanDataCounts = {};
    iwx_dma_info nanPeerDescriptors = {}, nanPeerCounts = {};
    bool nanPeerQueueStands = false;
    // The peer chosen again. The sender counted, memory only.
    uint8_t nanPeerNext[6] = {};
    uint8_t nanSenderFrames = 0;
    unsigned nanRechoicesMade = 0;
    uint64_t nanRechoiceSinceNs = 0, nanRechoicesBack = 0; void nanRechoiceRefill(uint64_t now);
    uint64_t nanBusySinceNs = 0, nanRechoiceQuiets = 0; uint32_t nanBusyPeer = 0, nanBusySender = 0; bool nanPeerQuiet = false;
    uint64_t nanPeerToUsNs = 0;
    bool nanPeerSwap = false;
    void nanRechoiceSeen(const uint8_t *sender, bool data);
    // A frame of ours leaves, on the route or beside it; the route begins at the rung.
    void nanRechoiceOurs(const uint8_t *dest, bool onRoute);
    // The body of a frame in cached memory; the parts of a hand-over, in ns:
    // choosing and building, the command, the copy, the synchronising; hand-overs and their octets.
    int iwx_tx_body_alloc(struct iwx_dma_info *dma, bus_size_t size);
    uint64_t txTimes[4]{}, txTimesCount = 0, txTimesBytes = 0;
    uint64_t nanPeerFromUsNs = 0, nanRechoiceTargets = 0, nanRouteVhtStarts = 0; bool nanRouteVhtStartDue = false;
    int nanPeerSwapOut(bool secondLeavesToo);
    void nanPeerTaskDone();
    // X state belongs to this device generation.
    nan_service::Service nanX{};
    // The peer's sessions are ended and made anew around X (SessionTurnover).
    nan_service::SessionTurnover nanXSessions;
    int nanLinkSessionsEnd(nan_service::SessionTurnover::Edge edge);
    bool nanXStationStands() const;
    bool nanSecondSessionsEnd(); // Before X begins.
    // RX proof on the workloop and bulk windows.
    nan_return::Meter returns{};
    // A single unit in flight, one ladder per link.
    nan_return::LinkRates linkRates{};
    nan_pause::Meter pauses{};
    void nanReturnRx(const uint8_t *, size_t, const iwx_rx_mpdu_desc &);
    nan_probe::Reason nanXCheck(const awdl_peer::Input &, uint64_t hostUs);
    nan_probe::Reason nanXStationReady(const awdl_peer::Input &p, uint64_t hostUs, unsigned primary);
    nan_probe::Reason nanXPeerReady(const awdl_peer::Input &p, uint64_t hostUs, unsigned role, unsigned primary, const awdl_air::Track *peer);
    nan_probe::Reason nanXOriginAsRoot(const awdl_peer::Input &p, uint64_t hostUs, const awdl_air::Track &peer,
                                       const nan_service::Anchor &gridAnchor, uint32_t &origin);
    nan_probe::Reason nanXOriginAsFollower(const awdl_peer::Input &p, uint64_t hostUs, const awdl_air::Track &peer,
                                           const nan_service::Anchor &gridAnchor, uint32_t &origin);
    int nanXCommand(unsigned step, bool undo);
    void nanXObserve(const uint8_t *, size_t, uint32_t);
    // Keep the samples outside both admission and TX state.
    nan_timing::Meter nanTiming{};
    unsigned nanTimingRole() const;
    void nanTimingAction(const uint8_t *, size_t, const iwx_rx_mpdu_desc &);
    void nanTimingEnd(const uint8_t *, size_t);
    /* What one pass of the X service carries from step to step. */
    struct XRun {
        int generation;                 // the device generation the pass began in; a restart changes it
        bool recover = false;           // a command may or may not have reached the device: only its restart clears that
        awdl_switch::Recovery::Cause cause = awdl_switch::Recovery::XUndo; // what that restart is counted as
        bool recheck = false;           // X ended for the plan alone and may be tried again at once
    };
    void nanXService(nan_probe::Reason reason);
    nan_probe::Reason nanXCheckNow();
    bool nanXStartRun(nan_probe::Reason why, XRun &run);
    bool nanXAwaitGrowth(XRun &run);
    void nanXRemoveSix(XRun &run);
    void nanXBuildUp(XRun &run);
    void nanXOpen();
    bool nanXDismantle(XRun &run);
    bool nanXUndoCommands(XRun &run);
    void nanXNote(unsigned id, size_t bytes);
    void nanXPublish();
    // Receive sessions on the NAN peer's data station, which the
    // block-ack path borrows: it neither adds nor removes that station.
    // The same for a second peer, each with its state by TID.
    struct NanRxBaState {
        uint64_t since[8]{}, repairSince[8]{};
        uint16_t passSn[8]{};
        uint8_t passPart[8]{}, oldRun[8]{}, heard = 0, silentRun = 0;
    } nanRxBa[2];
    enum { NanRxBaLinkPeer, NanRxBaSecondPeer };
    bool nanRxBaLeaving = false;
    bool nanRxBaService();
    void nanRxBaMaintain(unsigned data, NanRxBaState &state, uint64_t host);
    void nanRxBaForget(unsigned data = kgp_bz::NanPeerDataStation);
    int nanRxBaOut(unsigned data = kgp_bz::NanPeerDataStation);
    // A second peer beside the link's peer (kgp_bz::NanSecondPeer).
    kgp_bz::NanSecondPeer nanSecond{};
    struct task nanSecondTask = {};
    static void nanSecondStartTask(void *arg);
    int nanSecondCommand(unsigned step);
    int nanSecondOut();
    void nanSecondGone();
    bool nanSecondConsider(const uint8_t *sender, bool byRequest);
    void nanSecondSentTo(const uint8_t *raw, unsigned size);
    nan_ampdu::Profile nanSecondProfile{}; // what its station was told of its rates; never the wide link
    // The queue of the route while the link stands, and the hold after its end (NanRouteHold.hpp).
    int nanRouteQueue = -1;
    bool nanRouteService();
    bool nanRouteCarries(const uint8_t *dest);
    void nanRoutePlaces(struct iwx_tx_cmd_gen3 *tx, bool onRoute, uint32_t antennaBits, unsigned route);
    void nanRouteEnd(unsigned why);
    /* The end of a frame of the route. `outcome` is a kgp_bz::NanTxOutcome; the facts
     * are those of the record of ends not acknowledged. */
    struct NanRouteEndFacts { uint32_t rate; unsigned status, tries, rts, media, flush, seq, bytes, sizeClass; };
    void nanRouteDone(unsigned outcome, const NanRouteEndFacts &facts, bool last = true);
    // The outcome from what the device reported; `flush` is a kgp_bz::NanTxFlush.
    unsigned nanRouteOutcome(bool acked, unsigned status, unsigned dataTries, unsigned flush);
    // The route's rate is a position of kgp_bz::NanRouteLadder, held as these three: the step of HT (MCS 3 or 7),
    // the VHT rung, and the level above it. nanRouteMoved() writes them from the ladder and nothing else moves them
    // but the start at the rung.
    unsigned nanRouteStep = 0;
    bool nanRouteVht = false, nanRoutePeerVht = false;
    unsigned nanRouteVhtLevel = 0, nanRoutePeerMap = 3, nanRouteAllAntennas = 0;
    uint8_t nanRoutePosAtDevice = 0xff; // the position of the frame built last for the route; 0xff none
    kgp_bz::NanRouteLadder nanLadder;
    unsigned nanRouteAllowedNow();
    void nanRouteMoved();
    // Counts: ends by position and outcome, the moves, ends acknowledged at another rate than asked, frames given
    // at the VHT rung or above, chains heard at an unacknowledged frame with two streams; the record (see the contract).
    uint64_t nanRouteEndsBy[kgp_bz::NanRoutePositions][kgp_bz::NanTxOutcomes] = {}, nanRouteMoves[kgp_bz::NanMoves] = {},
        nanRouteOtherRate = 0, nanRouteVhtSent = 0, nanRouteChains[kgp_bz::NanChainsKinds] = {};
    uint64_t nanBad[kgp_bz::NanBadEnds*kgp_bz::NanBadWords] = {}, nanBadAt[kgp_bz::NanBadWords] = {}, nanBadCount = 0;
    uint32_t nanRouteAskedWord = 0;
    // Evidence lives only for one published body.
    nan_replay::Record replayLog{};
    nan_replay::Evidence replayEvidence[awdl_flight::AreasMost]{};
    // Per-body packet totals, never a route constraint.
    nan_replay::Batch replayOrigin[awdl_flight::AreasMost]{};
    nan_continuity::Watch continuity{};
    void nanReplayBa(const iwx_compressed_ba_notif &);
    bool routeFlushAnswered = false; // an end made from the flush's answer is being completed
    uint64_t nanRouteGivenNs = 0;
    kgp_bz::NanTimes nanTimes = {};
    /* The frame at the device is one tried at the robust position. Counts: such frames
     * given, acknowledged, ended otherwise; frames sent again by outcome; ends without a report by whether the
     * radio heard 44 meanwhile (0 silent, 1 hearing) and by the absence the hand-over lay in (kgp_bz::NanAbsence). The time
     * of the last beacon of the station and its interval, in us; the end of the last discovery window is nanWindowUs. */
    bool nanRouteProbeAtDevice = false;
    uint64_t nanRouteProbes[3] = {}, nanRouteAgain[kgp_bz::NanTxOutcomes] = {}, nanRouteNoReportBy[2][kgp_bz::NanAbsences] = {};
    uint64_t nanBeaconUs = 0, nanBeaconPeriodUs = 0, nanBeacons = 0;
    kgp_bz::NanRouteSize nanRouteSize;
    nan_ampdu::Trial nanAmpdu;
    void nanTxBa(const iwx_compressed_ba_notif &, size_t);
    bool nanAmpduDue(awdl_data::RxRates &caps);
    void nanAmpduRefresh(int generation);
    // The signal of the last frame heard on the route's channel, by chain, and when.
    uint8_t nanChainA = 0, nanChainB = 0;
    uint64_t nanChainNs = 0;
    // The pauses between frames of the route: ns with no packet waiting, such pauses of 20 ms or more and their ns;
    // ns a packet waited, such pauses of 20 ms or more and their ns.
    uint64_t txIdle[6] = {}, txIdleEndNs = 0;
    // The level whose time a frame at the device is charged by (none: 0xff), the frames
    // charged so and their time, what the ladder would have charged; and the wait for the driver by cause.
    bool nanRouteUnitNoReport = false; // The unit that is out has had an end without a report.
    uint8_t nanRouteCostLevel = 0xff;
    uint64_t nanRouteCost[3] = {};
    // Four more causes, of a pass that ends before the walk or under the guard by the
    // named rate; hand-overs refused as "lease changed" by step; the passes and frames under that guard.
    enum TxIdleWhy : unsigned { IdleUnheard, IdleBehind, IdleNoRoom, IdleBudget, IdleReply, IdleNotReached,
                                IdleGuard, IdleStation, IdleOwner, IdleDrain, IdleWhys };
    enum { LeaseSteps = 24 };
    uint64_t leaseBy[LeaseSteps] = {}, namedGuardBy[4] = {};
    uint8_t dataLeaseStep = 0, dataLeaseSub = 0;
    bool dataNamedGuard = false;
    unsigned nanRouteNamedUs(unsigned bytes);
    // Two streams need both antennas and the MIMO permission of the driver.
    bool nanRouteBoth();
    void nanRouteGiven();
    /* The causes of a wait are kept apart until the frame that ends the wait leaves on the
     * route, and only then added; a wait no frame of the route ends (the route ended, closed or went beside) is
     * dropped. Otherwise the causes run on after the route's end: 107 s of causes against 9.3 s of waits were measured. */
    uint64_t txIdleBy[IdleWhys] = {}, txIdleOpen[IdleWhys] = {}, txIdleStampNs = 0, txIdleDropped = 0;
    void txIdleSaw(unsigned why, uint64_t queuedNs, uint64_t nowNs) {
        if (!txIdleEndNs) return;
        const uint64_t from = txIdleStampNs > queuedNs ? txIdleStampNs : queuedNs;
        if (nowNs > from && nowNs-from < 2000000000ull) txIdleOpen[why] += nowNs-from;
        txIdleStampNs = nowNs;
    }
    void txIdleTake() { for (unsigned i = 0; i < IdleWhys; ++i) { txIdleBy[i] += txIdleOpen[i]; txIdleOpen[i] = 0; } }
    void txIdleDrop() {
        for (auto &open : txIdleOpen) { txIdleDropped += open; open = 0; }
        txIdleEndNs = 0;
    }
    unsigned nanRouteBound(bool onRoute, unsigned bytes, unsigned nominal);
    uint32_t nanRouteBody(bool onRoute, uint32_t peerBody = 0);
    uint64_t nanWide[5] = {}; // Given, acknowledged, held or failed, ended, largest acknowledged.
    bool nanRxBaEarly(const uint8_t *sender);
    // Frames for the declared peer that left as data outside the slots of the sync frame.
    uint64_t nanPeerDirect = 0;
    // The profile asked of the device, and the last arm refused for the station.
    void nanProfileAsk();
    uint64_t nanProfileAskAt = 0;
    uint32_t nanProfileAsked = 0, nanProfileTaken = 0, nanProfileStatus = 0, nanProfileError = 0;
    uint8_t nanArmStation = 0, nanArmScan = 0;
    // The state of a flush, and the peer's task as the stop of the link sees it.
    uint64_t nanStationAddedNs = 0, nanFlushLastNs = 0;
    uint8_t nanFlushCaller = 0;
    bool nanPeerTaskBusy = false, nanPeerAbort = false;
    void nanPeerTaskWait();
    uint64_t nanToUsNs = 0, nanScanHeldSinceNs = 0;
    bool nanScanPass = false; // A scan is let pass and has not started yet.
    bool nanScanHeld(bool origin);
    void nanScanReset() { nanToUsNs = nanScanHeldSinceNs = 0; nanScanPass = false; }
    // The wake of the transmit service for an empty data queue that got a packet.
    IOInterruptEventSource *dataWakeEvent = nullptr;
    bool dataWakePending = false;
    uint64_t dataWakes[3] = {}; // asked, of those already pending, timer set
    uint64_t dataLinkTimes[24] = {}; // the published row, written in the gate
    uint64_t restartHoldPublished[3] = {}; // the hold after a device stop as published, written in the gate
    void serviceDataWake(IOInterruptEventSource *sender);
    int nanLinkCommand(unsigned step, bool remove);
    int nanLinkContextCommand(bool remove);
    int nanLinkMacCommand(unsigned step, bool remove, const uint8_t *management, const uint8_t *data);
    bool nanLinkAllowedHere();
    // The link's channel follows the family's plan and the profile (AwdlLink.hpp).
    uint8_t nanLinkChannelWanted(awdl_link::Choice &choice);
    void nanLinkChannelTend();
    void nanLinkChannelAdopt();
    awdl_link::ChoiceLog linkChoices;
    uint64_t linkChannelChanges = 0, linkChannelHeld = 0, linkChannelWaits = 0;
    uint64_t linkAliasChanges = 0, linkAliasRx = 0, linkAliasTx = 0, linkList149Tx = 0; // Frames whose channels changed places
    bool linkWaitsForPlan = false; // set and read under the gate, by the start of the link and its tick
    // Held here, not in a function's static: each translation unit of the kext
    // has a separate copy of such a static, and the setter is not in the HAL's unit.
    uint8_t linkList149 = 0;
    bool linkTest149 = false; // the registry key of a test: ask for 149 where the profile releases it
    void nanLinkAddSteps(int generation, unsigned &at, int &err);
    void nanLinkSettle(int generation, unsigned at, int err);
    void nanLinkFaultDuringStart(int generation, unsigned at);
    int nanPeerCommand(unsigned step);
    void nanLinkStop(bool live);
    void nanPeerSeen(const uint8_t *frame, size_t bytes);
    static void nanLinkStartTask(void *arg);
    static void nanPeerStartTask(void *arg);
    static void nanStartTask(void *arg);
    // The probe of a group on 149 (GroupProbe.hpp, ItlIwxGroupProbe.inc).
    group_probe::State groupProbe;
    iwx_dma_info groupDescriptors[2] = {}, groupCounts[2] = {};
    struct task groupTask = {};
    void groupProbeAsk(unsigned order);
    int groupProbeWidth(bool wide);
    int groupProbeContext(bool remove);
    static void groupProbeTask(void *arg);
    void groupProbeUp();
    void groupProbeDown();
    int groupProbeStep(unsigned step, bool undo);
    int groupProbeQueue(unsigned which);
    void groupProbePublish();
    int c0Window(bool remove, unsigned durationTU);
    void c0Fire();
    void c0Publish() { if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_C0", fC0, sizeof(fC0)); }
    uint64_t fC0[kgp_bz::C0Words] = {};
    uint64_t c0UpSinceNs = 0; // When the link of c0Join() became active, 0 while it is not.
    IOTimerEventSource *c0Timer = nullptr;
    bool c0Pending = false, c0Open = false, c0RefusedNoted = false;
    uint32_t c0WindowUs = 0;
    iwx_link_config_cmd c0LinkCommand = {};
    bool rxConsume(mbuf_t, iwx_rx_mpdu_desc *);
    /* A frame the private receive path took, and what the steps of rxConsume find out
     * about it. */
    struct ReceivedFrame {
        mbuf_t m = nullptr;
        iwx_rx_mpdu_desc *desc = nullptr;   // the device's description: channel, time on air
        const uint8_t *frame = nullptr;     // its bytes
        awdl_rx::Result result{};           // whose frame it is and of what kind
        bool scanning = false;              // a scan is running and no session holds the radio
        bool beside44 = false;              // the radio shares its time between 44 and the station's channel
        int dbm = 0;                        // signal strength
        bool foreign = false;               // an action frame that is not from an address of ours
        uint64_t now = 0;                   // host time of the observation
        bool acquire = false;               // a root may be acquired passively now
        bool roleless = false;              // foreign, while we neither follow nor are root
        bool ofMaster = false;              // from the master we follow
        bool arm = false;                   // the peer input asks for its service to be woken
        bool schedule = false;              // the shadow planned a window; the receive timer must run
        uint64_t oldTime = 0;               // the prediction's last observation before this frame
        uint64_t oldLocks = 0;              // and its count of locks
    };
    void noteStationFrame(ReceivedFrame &received);
    void noteStationBeacon(awdl_peer::Input &p, ReceivedFrame &received);
    // The station's link judged by the frames of its access point, and the firmware's
    // messages without a handler. The rules and the troubleshooting are in StationLink.hpp.
    station_link::Watch stationLink;
    station_link::UnhandledNotes unhandledNotes;
    void watchStationLink();
    void probeSilentAccessPoint(struct iwx_softc *);
    // The station leaves a device NAN was started on by a restart (station_link::LeaveAfterNan).
    station_link::LeaveAfterNan leaveAfterNan;
    int nanStartedGeneration = -1; // the life of the device in which a start of NAN last sent a command
    bool nanLeaveByRestart(uint32_t began);
    // Diagnostics for testers: the journal of events and one row per transfer, kept until
    // the build's end date (Diagnostics.hpp). The wiring is in ItlIwxDiagnostics.inc.
    diagnostics::Journal diagnosticsJournal;
    diagnostics::Transfers diagnosticsTransfers;
    diagnostics::Octets diagnosticsOctets;
    diagnostics::Watched diagnosticsWatched;
    uint64_t diagnosticsPeerChanges = 0;
    uint64_t diagnosticsStopsNoted = 0;         // rows of the restart record that are in the journal
    uint64_t diagnosticsHoldNotedForStopNs = 0; // the stop whose overdue hold is in the journal
    struct { uint64_t state = ~0ull, events = ~0ull, leftOut = ~0ull; bool transfers = false; } diagnosticsPublished;
    static uint64_t diagnosticsUtcSeconds();
    void diagnosticsNote(diagnostics::Journal::Kind kind, uint64_t first = 0, uint64_t second = 0);
    void diagnosticsStartFailed(int error, int deviceLife);
    void diagnosticsArmed(uint64_t armsSoFar);
    void diagnosticsArmRefused(uint64_t reason, uint64_t refusalsInRow);
    void diagnosticsStopped(const awdl_switch::Recovery &recovery);
    void diagnosticsHoldOverdue(const awdl_switch::Recovery &recovery);
    void diagnosticsPeerChanged(uint64_t how);
    void diagnosticsHeard(const uint8_t *sender, size_t octets);
    void diagnosticsSent(const uint8_t *receiver, size_t octets);
    void diagnosticsAirDropAnswers();
    void diagnosticsTick();
    void diagnosticsPublish(uint64_t utcSeconds, bool transfersChanged);
    // A change of the link's peer that waits for the device (kgp_bz::NanPeerSwapRetry),
    // and the second peer's bulk data to us (kgp_bz::NanSecondPeer).
    kgp_bz::NanPeerSwapRetry nanPeerSwapRetry;
    IOTimerEventSource *nanPeerSwapTimer = nullptr;
    bool nanPeerSwapClear();
    void nanPeerSwapWait();
    void nanPeerSwapPutOff();
    bool nanPeerSwapAskLater();
    void nanPeerSwapAskAgain();
    void nanSecondHeardFrom(const uint8_t *frame, size_t bytes);
    void passScanFrame(ReceivedFrame &received);
    void countBeside44(const ReceivedFrame &received);
    void observeAwdlAction(ReceivedFrame &received);
    void observeActionFrame(awdl_peer::Input &p, ReceivedFrame &received);
    void countRolelessAndMaster(awdl_peer::Input &p, ReceivedFrame &received);
    void measureSender(awdl_peer::Input &p, ReceivedFrame &received);
    void planShadowAfterAnchor(awdl_peer::Input &p, ReceivedFrame &received);
    bool rxHealthy();
    bool rxLifetime();
    // Reset the arm in place only after complete queue and MAC retirement.
    const awdl_tx::SetterDiagnostics *setterDiagnostics = nullptr; // Owned by controller.
    awdl_tx::ArmSession txSession;
    uint64_t pastAttempts = 0, pastUsedUs = 0;

    struct ActiveTx {
        // Keep each transmit ring's coordinates and slot tokens together.
        struct Queue {
            static constexpr unsigned capacity = IWX_MIN_256_BA_QUEUE_SIZE_GEN3;
            int qid = -1;
            unsigned baseIndex = 0;
            unsigned previousLength = 0;
            // Frames given to this ring since its base, and the ring position of
            // each slot's frame. With one queue these equal the arm's attempts and its base
            // plus the token index. The lifetime names one opening of the queue id.
            unsigned given = 0;
            uint64_t lifetime = 0;
            uint16_t positions[capacity]{};
            awdl_tx::Token slots[capacity]{};
        };
        // Frames over both queues in this owner epoch: the token index of the next frame.
        uint32_t attempts = 0;
        // The queue of TID 0 on the data peer's station, when open.
        Queue peerTx;
        Queue xTx;
        bool dataQueueId(int id) const {
            if (id >= 0 && id == xTx.qid) return true;
            return id >= 0 && id == peerTx.qid;
        }
        // The records of the peer queues set aside, by their place in
        // the peer queue's state. Nothing of such a queue is at the device.
        Queue peerAside[awdl_peerq::peerQueuesMax];
        bool asideQueueId(int id) const {
            if (id < 0) return false;
            for (const auto &q : peerAside)
                if (q.qid == id) return true;
            return false;
        }
        // Any peer queue of the arm: no other path may use its id.
        bool peerQueueId(int id) const { return id >= 0 && (dataQueueId(id) || asideQueueId(id)); }
        bool preparing = false, identity = false, live = false, retired = false;
        uint64_t epoch = 0, opening = 0, tripGP2 = 0, removeGP2 = 0;
        uint64_t tripNs = 0, removalUs = 0, lastClock = 0;
        uint8_t bssid[6]{}, armedVif[6]{};
        uint64_t anchors[2048][3]{};
        unsigned anchorCount = 0;
        uint64_t anchorRingDropped = 0, lastDroppedAnchor = 0; // Preserve the first 2048 samples.
        // Both modes use one clock, owner, dispatch history and flush timer.
        awdl_tx::Mode mode = awdl_tx::Mode::Idle;
        awdl_tx::LocalTimeline timeline;
        awdl_tx::RootCounts rootPrefix;
        uint16_t followerGrantMask = 0; // TX coverage frozen at follower ADD.
        awdl_tx::RootBlocks rootBlocks; // Active owner decisions only.
        struct RootGrant {
            awdl_shadow::Window w{};
            awdl_shadow::BeaconAudit audit{};
            awdl_shadow::Phase phase = awdl_shadow::Idle;
            uint64_t timingRevision = 0;
            bool afAllowed = false;
            bool planReplaced = false;
            uint32_t mask = 0;
        } rootGrant;
        unsigned switches = 0, rootAttempts = 0, rootCompletions = 0, rootSkips = 0;
        // Preserve short-lived transitions between the operator's checkpoints.
        struct ModeChange { uint64_t ordinal, hostNs, mode; } modeLog[64]{};
        struct ModeLock { uint64_t generation, reportLock, predictionLock; } modeLocks[64]{};
        uint64_t clockSampleNs = 0;
        uint64_t beaconAnchors[2048][3]{};
        unsigned beaconCount = 0;
        struct RootWindow { uint64_t opening, counter, slot, mask, tick, submission; };
        RootWindow rootWindows[600]{};
        unsigned rootWindowsUsed = 0;
        // The root window ledger is a diagnostic record, never a budget. Each row names
        // its attempt row by index, and the attempt rows restart with the TX ring.
        uint64_t rootWindowsRetired = 0; // Rows dropped with their ring or to make room.
        // A full ledger drops its older half, so a long root role keeps recording.
        void rootWindowRoom() {
            constexpr unsigned rows = sizeof(rootWindows)/sizeof(rootWindows[0]), keep = rows/2;
            if (rootWindowsUsed < rows) return;
            memmove(rootWindows,rootWindows+rootWindowsUsed-keep,keep*sizeof(rootWindows[0]));
            rootWindowsRetired += rootWindowsUsed-keep;
            rootWindowsUsed = keep;
        }
        // The attempt rows restart: rows of the old ring would name the wrong attempts.
        // A window still waiting for its submission stays, as the only row.
        void retireRootWindows() {
            const bool waiting = rootWindowsUsed && !rootWindows[rootWindowsUsed-1].submission;
            if (waiting) rootWindows[0] = rootWindows[rootWindowsUsed-1];
            rootWindowsRetired += rootWindowsUsed-waiting;
            rootWindowsUsed = waiting;
        }
        uint64_t clockLock = 0, finalLate = 0;
        awdl_tx::Trip reason = awdl_tx::Trip::None;
        awdl_tx::PauseHistory pause; // Within this queue and ticket lifetime.
        awdl_tx::TxOwner owner;
        // Count failed relative and absolute TX timer arms alike.
        int timerResult(int status) {
            if (status) ++timerFailures;
            return status;
        }
        // Ordered numeric observations, including synchronous re-entry.
        enum ServiceExit { Never, BusyService, Health, Fence, Paused, Settle,
            Drain, ModeCheck, IdleService, Admission, SyncSent, DataSent, DeclineSent, NoWorker,
            WaitingReport }; // Timer polling during in-arm report recovery.
        ServiceExit serviceExit = Never;
        bool syncDisabled = false;
        uint64_t watchdogRecoveryNs = 0; // A recovery is not a serviced window.
        uint64_t liveSinceNs = 0, serviceNs = 0, windowNs = 0, listenSinceNs = 0, timerFailures = 0;
        enum Event { Dispatch, V7, Held, FlushRequest, FlushAck, FlushReport,
            QuarantineStart, QuarantineEnd, Report, Native, Gp2Failure, ScanPause,
            ScanResume, Session, ArmTrip, ScanBlock };
        enum ClockFailure { Stage, SessionClock, Lifetime, Uncertainty, NicAccess, ClockEpoch, ClockFailures };
        struct Context {
            uint64_t session, timeEvent, rootSlot, rootChannel, completionAgeUs;
        } dispatchContext{};
        struct EventRow { uint64_t ordinal, hostNs, type, arg, detail; Context context; } events[64]{};
        static_assert(sizeof(EventRow) == 10*sizeof(uint64_t),"snapshot row");
        uint64_t eventCount = 0, lastCompletionNs = 0, quarantineEndNs = 0;
        // Held frames by where their window ended: inside a session, or with the session.
        uint64_t heldBySessionEnd[2]{};
        // The same split by the lead of the held frame at its dispatch.
        uint64_t heldLeadUs[2][5]{};
        bool dispatchEndsSession = false;
        uint64_t clockFailures[ClockFailures]{};
        ClockFailure clockFailure = Uncertainty;
        unsigned reactiveDebitSlot = 0;
        uint64_t reactiveDebitUs = 0;
        unsigned lastNative = 2, scanBlock = 0;
        void event(uint64_t ns, Event type, unsigned arg = 0, uint64_t detail = 0,
                   Context context = {0,0,16,0,UINT64_MAX}) {
            auto &row = events[eventCount%64];
            row = {++eventCount,ns,type,arg,detail,context};
        }
        void observeNative(uint64_t ns, unsigned enabled, bool withdrawing = false) {
            if ((live || (retired && withdrawing)) && lastNative != enabled) {
                event(ns,Native,enabled);
                lastNative = enabled;
            }
        }
        awdl_tx::Planner planner{};
        // The MI slot owner shares the existing queue, fence and arm.
        awdl_mif::Scheduler mi;
        uint32_t unicast[unsigned(awdl_mif::Unicast::Count)]{};
        uint64_t miSerial = 0;
        uint16_t miBytes[IWX_MIN_256_BA_QUEUE_SIZE_GEN3]{};
        // The indication to the family's real-time peer that is with the device, by its
        // place in the record of attempts (AwdlRealTimePeer.hpp).
        bool startOut = false;
        unsigned startIndex = 0;
        // MIF spacing is at least 64 TU. Preserve one second across rotations.
        struct MiSample { uint64_t ns; unsigned bytes; } recentMi[16]{};
        awdl_session::State coverageTrial;
        awdl_tx::AddressedFrames addressed;
        awdl_tx::PrefixCounts prefix;
        awdl_tx::Mpdu frame;
        /* The bodies of the frames given to the device. An area has
         * a page, and a region of three pages for the body of a frame of several packets when
         * that could be had. `bodies` says which area is free, filled or with the device and
         * is the only thing that frees one; `flights` holds, by area, the record of the frame
         * in it. See AwdlTxFlight.hpp. The memory is freed by freeBodyAreas() alone. */
        struct BodyMemory { iwx_dma_info small{}, tall{}; } bodyMemory[awdl_flight::AreasMost];
        awdl_flight::Bodies bodies;
        awdl_flight::Record flights[awdl_flight::AreasMost]{};
        uint64_t flightMissing = 0, flightDiffers = 0;
        // A frame of several packets may be longer than one page.
        bool bundleRegion() const { return bodies.tallAreas != 0; }
        // A frame is named by its place in its ring. The frames of a train
        // share the owner's token.
        static awdl_flight::Key flightKey(const awdl_tx::Token &t, unsigned position) { return {t.epoch,uint32_t(position),uint32_t(t.queue)}; }
        awdl_flight::Train train;   // the frames out, in the order given (for the count of the order only)
        awdl_flight::Unit unit;     // what belongs to the train and not to one frame
        bool trainFollow = false;   // the publication adds a frame to the unit that is out
        struct Row {
            uint64_t target, opening, closing, guard, tick, dispatch, sequence;
            uint64_t request, published, response, completion, status;
        } rows[Queue::capacity]{};
        struct RoleRow { uint64_t mode, localAw, slot, mask; } roleRows[Queue::capacity]{};
        uint32_t completions[256]{}, skipped = 0, duplicates = 0, stale = 0;
        // Sample the retained 151 only at a successful sync doorbell.
        // Detect phase-locked PSF/MIF alternation on a two-slot master plan.
        uint16_t lastPsfSlot = 0, repeatedPsfSlot = 0;
        // Interval between our last two sync frame openings, for the data sync guard.
        uint64_t syncIntervalUs = 0;
        awdl_tx::Revision dataSyncRevision{};
        // Only the matched data v7 can request a post-fence dispatch.
        bool completionService = false;
        uint64_t dataSyncObservation = 0, dataSyncSerial = 0;
        // Count published sync frames using a 151 at least a minute old.
        uint64_t retainedSync = 0, retainedMaxMs = 0, retainedAge[6]{};
        void recordSyncAge(uint64_t ns) {
            const auto ms = ns/1000000;
            if (ms > retainedMaxMs) retainedMaxMs = ms;
            ++retainedAge[ms < 1000 ? 0 : ms < 5000 ? 1 : ms < 15000 ? 2 : ms < 30000 ? 3 : ms < 60000 ? 4 : 5];
            ++retainedSync;
        }
        uint64_t reservedUs = 0, usedUs = 0, controls = 0;
    };
    // One sync queue per arm. Inherited queue fields keep the single-queue callers
    // and their host fixtures on the same storage, including in-place arm resets.
    struct TxArm : ActiveTx, ActiveTx::Queue {
        static void *operator new(size_t, TxArm *storage) { return storage; }
        // The record of the queue a token, a v7 or a flush names: the queue of
        // station 3, the peer queue while open, or none.
        Queue *queueOf(unsigned id) {
            if (Queue::qid >= 0 && unsigned(Queue::qid) == id) return this;
            if (peerTx.qid >= 0 && unsigned(peerTx.qid) == id) return &peerTx;
            if (xTx.qid >= 0 && unsigned(xTx.qid) == id) return &xTx;
            return nullptr;
        }
        // The record a report of the device names: also a queue set
        // aside, whose late report must not reach the station's path. Nothing is given to
        // the device by this record.
        Queue *reportQueueOf(unsigned id) {
            if (auto *q = queueOf(id)) return q;
            for (auto &q : peerAside)
                if (q.qid >= 0 && unsigned(q.qid) == id) return &q;
            return nullptr;
        }
        // Rows are sub-epoch local. MAC sequences and totals span the arm.
        uint64_t totalAttempts() const {
            return owner.retiredIndices + attempts;
        }
    } activeTx;
    IOTimerEventSource *txTimer = nullptr;
    // Independent deadline, same serialized TX worker.
    IOTimerEventSource *blockTimer = nullptr;
    nan_block::Service nanBlock{};
    uint64_t blockDueNs = 0;
    void nanBlockVisit();
    // Supply the passive report owner for an admitted operator ticket.
    IOReturn handleArmRequest(bool arm, uint64_t nonce, uint64_t sequence, awdl_tx::ArmNotReady &predicate,
                    awdl_tx::PassiveReportOwner owner = {});
    // Common admission and private identity construction.
    bool waitPassiveSessionEnd(unsigned &elapsedMs);
    IOReturn startArm(awdl_tx::ArmNotReady &, bool automatic, awdl_tx::PassiveReportOwner owner = {});
    IOReturn keepEndedArm(bool automatic);
    void resetPeerStateForArm(awdl_peer::Input &p, bool automatic, bool newCleanArm);
    IOReturn createArmEventSources();
    bool tryAutoRearm();
    // The arm the driver starts by itself (see AwdlParts.hpp).
    bool startSelfArm();
    void remindChannelList();
    awdl_tx::PassiveReportOwner selfArmOwner;
    uint64_t selfArmNextNs = 0, selfArms = 0, selfArmRefused = 0;
    unsigned selfArmTries = 0;
    uint8_t selfArmLast = 0;
    bool selfArmBusy = false;
    awdl_tx::ArmNotReady armReadiness(bool resume, bool operatorArm = false, bool skipSession = false); // Probe other gates before waiting.
    void tripArm(awdl_tx::Trip, awdl_tx::ScanSource = awdl_tx::ScanSource::Internal);
    void endArmForStationRemoval(awdl_tx::ArmSession::StationSite);
    void endActiveArm(awdl_tx::Trip);
    // Share pause readiness with the real successor opening.
    bool armResumeReady(uint64_t now);
    void checkArmPause();
    bool armTxPending() const {
        if (activeTx.owner.rotationUnproved()) return true;
        return activeTx.owner.fence.pending || activeTx.owner.dmaOutstanding() || flushInProgress.command;
    }
    awdl_tx::RxStreams deviceRxStreams();
    void serviceArm();
    /* What one pass of the arm service carries from the admission of a sync frame to the
     * frame it hands to the device. */
    struct ArmPass {
        bool continuous = false;        // a coverage session is up
        bool continueData = false;      // the pass goes on under the gate that proved the last frame
        bool local = false;             // we are root: the frame is built from our timeline
        uint64_t sampleTime = 0;        // Mach time of the device clock read; the next timer counts from it
        uint32_t raw = 0;               // the device clock as read
        uint32_t uncertainty = 0;       // how long that read may be off, in microseconds
        uint64_t now = 0;               // the device clock, extended to 64 bits
        uint64_t next = 0;              // microseconds until the next pass; 0: none asked
        awdl_tx::Trip trip = awdl_tx::Trip::None; // set when the arm must end
        awdl_tx::Token token{};         // the reservation of the frame
        awdl_tx::DispatchWindow admitted{}; // the window the planner admitted the frame to
        bool reserved = false;          // a frame is reserved and is to be built
        bool dataOpportunity = false;   // group data may go out in this pass
        bool syncRefusedAfterReserve = false; // a reserved sync frame was refused by its builder or its final checks
        bool syncPlanned = false;       // `next` is the time of a planned sync frame, not the next slot opening
        unsigned syncSpacingTu = 0;     // the period the planner spaced by; 0 when the pass ended before it
        uint64_t syncSerial = 0;        // the serial of the master indication the plan was made with
        ActiveTx::Row row{};            // the frame's row in the record of sent frames
        awdl_tx::Revision revision{};   // the family state the plan was made in; the build checks it again
        bool mif = false;               // the frame is a master indication, not a periodic sync frame
        unsigned miSize = 0;            // its size
        bool start = false;             // it carries the family's fields for its real-time peer and goes to that peer
        uint32_t startSerial = 0;       // the request those fields came with
        awdl_tx::Charge charge{};       // the airtime the frame is charged
        ActiveTx::RoleRow roleRow{};    // role, slot and mask for the record
        uint64_t rootRx = 0;            // the root's frame the follower's timing rests on
        uint64_t observation = 0;       // the prediction the plan was made with
    };
    bool beginArmPass();
    bool rejectSyncWindow(bool continuous, awdl_session::WindowReject why);
    bool serveXInterval(ArmPass &pass);
    /* What the steps of planSyncFrame work out between them. */
    struct SyncPlan {
        const awdl_shadow::Window *w = nullptr;            // the window: the root grant's, or the one the shadow listens in
        const awdl_prediction::NativePlan *plan = nullptr; // the channel plan in force, the confirmed one while bridging trees
        uint64_t serviceTime = 0;   // host time the family's state was read at
        bool bridge = false;        // the family changes its tree and may bridge the change
        bool lone = false;          // Alone before the family's election, for its frame to the real-time peer
        uint64_t offset = 0;        // from the shadow's clock into the device's
        unsigned guard = 0;         // microseconds kept free at the window's edges
        unsigned period = 0;        // the sync period the family set, in TU
        awdl_tx::Slot slot{};       // the window as the planner is asked about it
        unsigned spacing = 0;       // TU a sync frame keeps to the one before
        uint64_t previousPsf = 0;   // when the last periodic sync frame went out
        awdl_tx::Plan decision = awdl_tx::Plan::Skip; // the planner's answer for the frame chosen
        uint32_t served = 0;        // the slots of the period we may send in
        bool psfFirst = false;      // the periodic sync frame is asked before the master indication
    };
    void planSyncFrame(awdl_peer::Input &p, ArmPass &pass);
    bool syncFrameMayBePlanned(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync);
    bool admitSyncWindow(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync);
    bool describeSyncSlot(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync);
    awdl_tx::Plan pollSyncFrame(ArmPass &pass, SyncPlan &sync);
    void chooseSyncFrameKind(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync);
    void offerMasterIndication(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync);
    bool syncFrameIsDue(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync);
    bool reserveSyncFrame(awdl_peer::Input &p, ArmPass &pass, SyncPlan &sync);
    bool sendDataAfterSync(ArmPass &pass);
    void submitSyncFrame(ArmPass &pass);
    bool buildSyncFrame(awdl_peer::Input &p, ArmPass &pass, uint64_t stamp, bool read);
    bool buildRootSyncFrame(awdl_peer::Input &p, ArmPass &pass, uint64_t stamp, awdl_tx::FamilySchedule &family,
                            awdl_tx::Template151 &bytes, awdl_tx::Launch &launch);
    bool buildFollowerSyncFrame(awdl_peer::Input &p, ArmPass &pass, awdl_tx::FamilySchedule &family,
                                awdl_tx::Template151 &bytes, awdl_tx::Launch &launch);
    bool fitPlanIntoSyncFrame(awdl_peer::Input &p, ArmPass &pass, bool built);
    bool finishMasterIndication(awdl_peer::Input &p, ArmPass &pass, bool built, awdl_tx::FamilySchedule &family, awdl_tx::Launch &launch);
    bool stampRootCounter(awdl_peer::Input &p, uint64_t opening, bool start = false);
    void noteSyncFrameSent(ArmPass &pass, uint64_t dispatch);
    void noteSyncFrameRefused(ArmPass &pass, uint64_t dispatch, uint64_t lateBefore);
    void trackFollowedOpening();
    bool armHealthAllowsPass();
    bool serviceHeldFence();
    bool heldFlushDueNow(uint64_t now);
    bool servicePeerStationsInPass();
    bool waitOutPauseSettleAndDrain();
    bool serveReportRecovery(bool continuous);
    bool pollWhileCovered();
    void qualifyLocalTimeline(bool continuous);
    bool advanceArmClock(uint32_t raw, uint64_t &now);
    bool requestRootWindow(uint64_t host, bool &issue);
    void updateArmMode();
    // Only the armed tick owner programs tickTimer.
    IOTimerEventSource *tickTimer = nullptr, *hardTimer = nullptr;
    bool startSessionTimers();
    void scheduleSessionTick(unsigned delayUs);
    void handleSessionTickTimer();
    /* What the tick reads from the peer state for the watch that follows. */
    struct TickPulse {
        bool wakeReport = false;    // The report owner has to be woken.
        uint64_t reportTripNs = 0;  // When the live report tripped,
        uint64_t reconfirmedNs = 0; // when the peer was confirmed again,
        uint64_t familyWaitNs = 0;  // and when the wait for the family ended: no window is expected before these.
        bool audible = false;       // The master was heard within the last second.
        bool retryDelay = false;    // A bounded retry delay runs: time without windows is intended.
    };
    void samplePeerOnTick(awdl_peer::Input &p, uint64_t now, TickPulse &pulse);
    void noteWaitingUnicast(awdl_peer::Input &p, uint64_t now);
    void watchServiceAndWindows(uint64_t now, TickPulse &pulse);
    bool superviseScanPause(uint64_t now);
    void handleSessionWatchdogTimer();
    void handleStationRoamRequest();
    void endArmOnTimeout();
    bool sessionRemovalSettling(uint64_t);
    // Distinguish firmware, station and net80211 scan ownership.
    awdl_tx::PauseHistory::Block stationScanBlock();
    int removeAwdlSession(), removeAwdlSessionForScan();
    void finishScanPause(uint64_t);
    void serviceScanPause(uint64_t);
    awdl_tx::Trip stationChangeTrip();
    void serviceShadowOpening(uint32_t raw, uint64_t now, uint64_t sampleNs);
    void runSessionTick(uint64_t host);
    bool stationOrSessionOverdue(uint64_t now, uint64_t host, bool queued);
    bool planSessionBeside44(uint64_t now, uint64_t host, uint32_t &sessionUs);
    void requestSession(uint64_t now, uint64_t host, uint32_t sessionUs);
    void retireSessionAtArmEnd(awdl_tx::Trip);
    bool handleSessionNotification(unsigned start, unsigned status);
    void closeSessionWithoutClock(uint64_t &now);
    void sessionRefusedBeside44(uint64_t now, uint64_t sampleNs);
    void countSessionBeside44(bool start, bool lateStart, uint64_t now, uint64_t sampleNs);
    bool sessionStarted(uint32_t raw, uint32_t uncertainty, uint64_t now, uint64_t sampleNs);
    void sessionEnded(uint32_t raw, uint32_t uncertainty, uint64_t now);
    bool admitTxWindow(awdl_peer::Input &, uint64_t now, uint64_t &rootRx, uint64_t &next, bool rootProbe = false, bool *alreadyServed = nullptr); // Probe the local successor window.
    void receiveAddressedFrame(const uint8_t *, unsigned, const iwx_rx_mpdu_desc &);
    bool answerBlockAckRequest(uint64_t now);
    bool advertisedSlotCovers(uint64_t stamp, uint64_t &end);
    void recordBeaconAnchor(const awdl_shadow::Beacon &b);
    void recordFenceInRow();
    int drainTxBeforeRemove();
    /* One frame on its way to the device: what publishTxFrame was asked, what the frame is,
     * the ring entry it takes, and what the last checks found for the records. */
    struct OutgoingFrame {
        awdl_tx::Token token;           // the reservation; names the queue and the attempt
        uint64_t latest;                // the device time after which the frame may no longer leave
        uint64_t dispatch;              // the device time the frame was built for
        awdl_tx::Revision revision;     // the family state a sync frame was planned in
        uint64_t observation;           // the prediction a sync frame was planned with
        bool response = false;          // an answer to a block-ack request
        bool data = false;              // a data frame; neither: a sync frame of ours
        bool unicastData = false;       // a data frame for one peer
        bool independent = false;       // a reply or unicast data: leased by its peer's window, not by our sync or mode
        bool rootSync = false;          // a sync frame we send as root
        uint64_t timePublish = 0;       // host time on entry, for the parts of a data hand-over
        int dataFrameArea = -1;         // the body area the data frame's choice took
        bool bundled = false;           // several packets in one A-MSDU
        const uint8_t *airBytes = nullptr;  // the frame as it goes on the air
        unsigned airSize = 0;
        const uint8_t *airHeader = nullptr; // the header the device sends; a bundle has one of its own
        bool longBody = false;          // the body is longer than a page
        uint16_t frameAw = 0;           // the availability window a sync frame names
        bool mif = false;               // a master indication
        awdl_tx::RootBlock step = awdl_tx::RootBlock::Size;    // the step that refuses, for the root and for data
        nan_silence::Gate gate = nan_silence::Gate::FrameSize; // the single check that stops a sync frame
        ActiveTx::Queue *queue = nullptr;   // the queue the token names
        bool onPeer = false;            // it is a queue for unicast data to one peer
        unsigned index = 0;             // the entry of its ring the frame takes
        bool follow = false;            // a further frame of the unit that is out
        mbuf_t m = nullptr;             // the copy of the frame kept with the ring entry
        bool ownArea = false;           // the body area was taken here, not by a data frame's choice
        int area = -1;                  // the body area
        bool ready = false;             // command, descriptor and body are in the device's memory
        uint64_t stamp = 0;             // the device time read before the last checks
        uint64_t beforeClock = 0;       // Mach time of that read
        bool haveStamp = false;         // the read succeeded
        const awdl_air::Track *blockPeer = nullptr; // the peer whose block the frame is counted for
        nan_block::Kind blockKind = nan_block::Outside;
        uint64_t syncCheckNs = 0;       // host time of the last checks
        bool transition = false;        // the family changes its tree
        uint64_t published151Ns = 0;    // when the template an answer rests on was set
        bool onX = false;               // the frame goes out on the X link
        unsigned announced = 0;         // the X slots a sync frame names
        uint64_t checkUs = 0;           // how long the last checks took
        awdl_tx::TxOwner::Kind kind = awdl_tx::TxOwner::Psf;
        uint64_t publicationNs = 0;     // host time of the publication
        uint64_t direct = 0;            // the resolver question a data frame answers, if any
        uint64_t publicationNsOrNow = 0;
    };
    bool publishTxFrame(awdl_tx::Token, uint64_t, uint64_t, awdl_tx::Revision, uint64_t);
    nan_silence::Gate armStateGate();
    bool publicationRefused(const OutgoingFrame &out);
    bool describePublishedFrame(OutgoingFrame &out);
    bool claimRingEntry(OutgoingFrame &out);
    bool nameDataRate(OutgoingFrame &out, iwx_tx_cmd_gen3 *tx, unsigned antennas);
    bool takeBodyArea(OutgoingFrame &out, unsigned hdrLen);
    bool buildTxCommand(OutgoingFrame &out);
    bool passDoorbellChecks(awdl_peer::Input &p, OutgoingFrame &out);
    bool familyStateAllowsFrame(awdl_peer::Input &p, OutgoingFrame &out);
    bool rootElectionNamesUs(awdl_peer::Input &p, OutgoingFrame &out);
    bool replyStillOwed(awdl_peer::Input &p, OutgoingFrame &out);
    bool frameHasSourceAndClock(awdl_peer::Input &p, OutgoingFrame &out);
    bool xRouteAllowsFrame(awdl_peer::Input &p, OutgoingFrame &out);
    bool armReadyForFrame(awdl_peer::Input &p, OutgoingFrame &out);
    bool leaseStillHolds(awdl_peer::Input &p, OutgoingFrame &out);
    bool coverageAndRoleHold(awdl_peer::Input &p, OutgoingFrame &out);
    bool dataLeaseHolds(awdl_peer::Input &p, OutgoingFrame &out);
    bool replyWindowHolds(awdl_peer::Input &p, OutgoingFrame &out);
    bool syncGrantHolds(awdl_peer::Input &p, OutgoingFrame &out);
    bool ungrantedFrameAllowed(awdl_peer::Input &p, OutgoingFrame &out);
    bool publicationInTime(awdl_peer::Input &p, OutgoingFrame &out);
    bool planHasRoom(awdl_peer::Input &p, OutgoingFrame &out);
    void ringDoorbell(awdl_peer::Input &p, OutgoingFrame &out);
    void noteUnitBoundary(const OutgoingFrame &out);
    void countOnLink(awdl_peer::Input &p, const OutgoingFrame &out);
    void logDispatch(awdl_peer::Input &p, const OutgoingFrame &out);
    void countPublishedFrame(awdl_peer::Input &p, const OutgoingFrame &out);
    /* The end of an arm: why it ends and what the steps of endActiveArm work out. */
    struct ArmEnd {
        awdl_tx::Trip why = awdl_tx::Trip::None;
        uint64_t host = 0;              // host time of the end
        bool unproved = false;          // a frame is at the device and its flush was not proven
        bool deviceFault = false;       // the device itself is at fault; no arm follows in this session
        unsigned detail = 0;            // the source of a scan or roam, or the first flush cause, for the log
        bool recoveryWithSync = false;  // a report trip is recovering while the family still asks for sync
        bool rootReportEnds = false;    // the report's owner has a root report to settle
    };
    void noteFlushTrip(const ArmEnd &end);
    void judgeDeviceFault(ArmEnd &end);
    void countArmEnd(ArmEnd &end);
    void settleReportAtArmEnd(awdl_peer::Input &p, ArmEnd &end);
    void releaseArmOwnership(const ArmEnd &end);
    void clearPeerStateAfterArm(awdl_peer::Input &p, const ArmEnd &end);
    /* One pass of updateArmMode: the mode it chooses and what goes into the log with it. */
    struct ModeChoice {
        awdl_tx::Mode wanted = awdl_tx::Mode::Idle;
        bool deferForFence = false;     // a flush is pending; the change waits for it
        ActiveTx::ModeLock locks{};     // the locks the choice was made under
        bool announced = false;         // a report was announced at the choice
        bool skipped = false;           // a relock asked to skip the reserved window
        awdl_tx::ModeCause cause = awdl_tx::ModeCause::Paused;
        awdl_tx::Trip terminal = awdl_tx::Trip::None; // not None: the arm ends
        uint64_t host = 0;              // host time of the pass
        bool noRole = false;            // neither followed nor root: the report still needs its passes
    };
    void judgeRelock(awdl_peer::Input &p, ModeChoice &choice);
    void chooseArmMode(awdl_peer::Input &p, ModeChoice &choice);
    bool pauseForRelock(const ModeChoice &choice);
    void switchArmMode(const ModeChoice &choice);
    /* A frame whose end the device reported: the report, what the frame was, and what the
     * steps of finishTxFrame work out about it. */
    struct EndedFrame {
        awdl_tx::Token token;           // the reservation the end names
        unsigned index;                 // the entry of the ring
        uint64_t now;                   // the device time of the report
        unsigned status;                // the device's status of the transmission
        unsigned media;                 // microseconds on the air, as the device says; 0: not said
        unsigned frameRetries;          // tries of the frame beyond the first
        unsigned rtsRetries;            // tries of an RTS
        awdl_tx::Charge charge{};       // what was reserved for the frame
        bool response = false;          // an answer to a block-ack request
        bool data = false;              // a data frame
        bool sync = false;              // a sync frame of ours
        awdl_flight::Key flightKey{};   // names the frame by its place in the ring
        int flightArea = -1;            // its body area; below 0: none is recorded
        bool last = false;              // the last frame of its unit that is out
        bool readable = false;          // the ring entry's copy could be read
        awdl_flight::Record flight{};   // the record of the frame, or what the copy says
        bool bundleOk = true;           // record and copy agree on the bundle
        bool matches = false;           // record and copy are the same frame
        bool sent = false;              // the device says it was transmitted
        bool failed = false;            // the device says it was not
        awdl_tx::Completion verdict = awdl_tx::Completion::Unknown;
        unsigned triesUsed = 1;         // tries to debit
        unsigned used = 0;              // microseconds to debit
        bool accountingFault = false;   // the debit cannot be known; the arm ends
        bool heldFlushed = false;       // its flush was asked while the device held it
        bool heldFlushRefused = false;  // and its end does not excuse that
        unsigned routeFlush = 0;        // where a flush of the frame came from
        uint64_t blockDuration = 0;     // microseconds the unit was with the device
        // A data frame only:
        unsigned group = 0;             // addressed to a group
        unsigned retries = 0;           // all its retries
        bool bundle = false;            // an A-MSDU
        unsigned actual = 0;            // microseconds charged to data
        bool ack = false;               // acknowledged by its one receiver
        bool movedOn = false;           // its packets go back to the queue
        bool longProbeDone = false;     // it was a long-probe frame
    };
    void finishTxFrame(awdl_tx::Token, unsigned index, uint64_t now, unsigned status,
                        unsigned media, unsigned frameRetries, unsigned rtsRetries);
    void identifyEndedFrame(EndedFrame &frame);
    void chargeEndedFrame(EndedFrame &frame);
    bool frameLeftDevice(EndedFrame &frame);
    void releaseRingEntry(EndedFrame &frame);
    void judgeHeldFlush(EndedFrame &frame);
    void dataFrameEnded(EndedFrame &frame);
    void peerQueueFrameEnded(EndedFrame &frame);
    void dataUnitEnded(EndedFrame &frame);
    void replyFrameEnded(EndedFrame &frame);
    bool handleTxResponsePacket(iwx_rx_packet *);
    bool handleTxReport(const struct iwx_tx_resp &report, uint32_t after, size_t payload);
    /* A transmit report of the device, and the frame it names. */
    struct ReportedEnd {
        const struct iwx_tx_resp *v7 = nullptr; // the report
        unsigned qid = 0;               // the queue the report names
        ActiveTx::Queue *queue = nullptr; // our record of that queue
        uint32_t ssn = 0;               // the reclaim point: one past the frame the report is for
        unsigned index = 0;             // that frame's ring entry
        awdl_tx::Token token{};         // the reservation that entry was given under
        unsigned passed = 0;            // frames of a train before it that end with it
    };
    bool reportOfEarlierFrame(ReportedEnd &reported);
    bool reportNamesFrameOut(ReportedEnd &reported);
    bool reportIsInOrder(ReportedEnd &reported);
    void endReportedFrames(ReportedEnd &reported);
    void serviceArmAtOpening(const uint8_t *bssid);
    int openArmTxQueue();
    int allocateBodyAreas();
    bool freeBodyAreas(bool stopped);
    /* What of the trains belongs to the boot and not to one arm. The
     * transmit state above is built anew for every arm; with the depth, the watch and the
     * counts kept in it, a new arm would begin at depth 1 with empty counts and a
     * stop "for the boot" would last one arm. Here they outlive the arms. `past` is the ledger of
     * the arms that ended (flightArmEnded()). */
    struct FlightBoot {
        // Wire ledger checks and pipeline evidence.
        awdl_flight::Boundary boundary[awdl_flight::AreasMost]{};
        awdl_flight::LinkProof links[2]{};
        awdl_flight::Gaps gapsByUnit[2]{}; // next reservation / pre-submitted
        uint64_t lastPlan = 0, lastEpoch = 0, lastQueue = 0, lastTrack = 0;
        uint64_t checked = 0, unreadable = 0, wrongHeader = 0, wrongBundle = 0, refusedSecond = 0;
        awdl_flight::Depth depth;
        awdl_flight::Depth::Counts seen;
        awdl_flight::Watch watch;
        bool opened = false;
        uint64_t sizes[awdl_flight::AreasMost+1]{}, planned[awdl_flight::AreasMost+1]{}, heldBack = 0, stops[5]{}, gapUs[14]{},
            gapCount = 0, gapSumUs = 0, inOrder = 0, outOfOrder = 0, notOurs = 0, stale = 0, arms = 0;
        enum Past { Taken, Gave, Unsent, Released, StopReleased, NoArea, WrongRelease, WrongGive, Missing, Differs, PastCounts };
        uint64_t past[PastCounts]{}, pastUsedBy[awdl_flight::AreasMost]{};
        // The last answer to a held flush that released nothing while frames were queued, and why a release was refused.
        enum Note { Before, After, Producer, Queued, UnitGiven, UnitEnded, TrainOut, WithDevice, NoteWords };
        uint64_t answersKept = 0, answerNote[NoteWords]{}, releaseRefused[5]{};
        /* The reports of the device for our queues, against the frames given. `Spared`: a report the
         * check of the interval before would have dropped although it named a frame queued now.
         * `Passed`: a report whose reclaim point lay behind the oldest frame queued. */
        enum Rep { RepSeen, RepEnded, RepDead, RepInterval, RepLate, RepDuplicate, RepRefused, RepSpared, RepPassed, RepPassedFrames, RepKinds };
        uint64_t rep[RepKinds]{}, framesGiven = 0, lastSsn = 0, lastEndedSeq = 0, lastEndedPos = 0;
        // The frames an arm left open at its end: how often, and of the last time their count, the oldest three by
        // sequence number and ring position, and what the last report before had named.
        enum Open { OpenTimes, OpenCount, OpenSeq0, OpenPos0, OpenSeq1, OpenPos1, OpenSeq2, OpenPos2, OpenLastSsn, OpenLastSeq,
                    OpenBase, OpenPrevious, OpenGiven, OpenWords };
        uint64_t open[OpenWords]{}, openNoted = 0; // openNoted: the arm (its epoch plus one) the note was last taken for
        // Why a data frame of the route was planned alone, the bytes acknowledged, and the time units were out.
        enum One { OneSingle, OneAck, OneDepth, OneProbe, OneFit, OneKinds };
        uint64_t one[OneKinds]{}, ackedBytes = 0, ackedFrames = 0, unitOutUs = 0, unitsTimed = 0, unitGivenNs = 0;
        // The host's waits of 10 to 40 ms by their cause.
        // Late sync frames by window; the longest time between two sync frames of ours.
        awdl_flight::LateWindows late;
        awdl_flight::SyncGap syncGap;
        uint64_t ladderFolded = 0; // ends without a report that were a further frame of a unit already counted
        enum Gap { GapFence, GapNoWalk, GapSync, GapOther, GapKinds };
        uint64_t gaps[GapKinds]{}, gapNs[GapKinds]{};
    } flightBoot;
    void flightNoteOpen();
    void flightArmEnded();
    uint64_t flightTotal(unsigned which) const;
    // Arms that ended for a flush, by what the close found; the first two lift the latch.
    enum FlushEnd : unsigned { FlushEndNothingPending, FlushEndByCompletion, FlushEndQueued, FlushEndAreas, FlushEndWithDevice,
        FlushEndCommand, FlushEndFence, FlushEndKinds };
    uint64_t flushEnds[FlushEndKinds] = {}, flushEndCounted = 0;
    unsigned closeStatusFrom = 0; // 1 the wait for a pending fence, 2 a frame still pending at the close
    uint64_t bodiesHeldAtEnd = 0; // An arm ended with an area the ledger did not call free.
    int sendAcknowledgedCommand(uint32_t id, const void *bytes, size_t size);
    void recordPeerClockAnchor(const awdl_peer::Input &);
    void detachArmTimers();
    // Sample only the specific private flush command at its doorbell.
    struct FlushClock {
        const iwx_host_cmd *command = nullptr;
        bool rotation = false, proved = false;
        int commandIndex = -1;
        awdl_tx::TxOwner *owner = nullptr;
        awdl_tx::Token token{};
    } flushInProgress;
    bool readFenceTime(awdl_tx::TxOwner &, uint64_t &);
    void sampleFlushAtDoorbell(bool published);
    bool readExtendedGP2(uint64_t base, uint64_t &stamp);
    // The root's own schedule, for the report owner: the extended device clock, and the
    // first whole EAW at or after `earliest` in a slot the plan holds on the AWDL channel.
    bool extendDeviceClock(uint32_t raw, uint64_t &stamp);
    bool nextRootWindow(uint64_t earliest, const awdl_prediction::NativePlan &plan, uint16_t afTu,
                           uint64_t &opening, uint32_t &aw);
    int sendArmFlushBody(awdl_tx::TxOwner &, awdl_tx::Token);
    int sendArmFlush(awdl_tx::TxOwner &, awdl_tx::Token);
    // Account every private busy interval and firmware operation.
    void rxBusy(unsigned step);
    int rxStepBody(unsigned step, bool remove);
    awdl_data::Queue<mbuf_t> dataInput;
    // The peer lock owns queued copies. Only the gate owns DMA.
    struct DataSlot {
        uint8_t raw[awdl_tx::maxMpdu];
        uint64_t bulkRun;
        uint64_t serviceAt;
        nan_intake::Credits::Node *credit;
        uint64_t resolveId;
        bool ce;
        awdl_data::Body body;
        awdl_data::Form form;
        awdl_data::WindowHistory history;
        uint64_t queuePeer;
        // Release the exact peer token that owned this copy, even after an address rotation.
        void dequeued(awdl_peer::Input &input,uint64_t now) {
            auto &peer = input.dataPeers.peers[queuePeer%32];
            if (queuePeer && peer.token == queuePeer && peer.queued) {
                --peer.queued;
                peer.lastQueueNs = now;
            }
            queuePeer = 0;
        }
        uint64_t edgeCursor;
        uint64_t budgetSince; // Start of the present wait for the airtime budget, zero while none.
        bool budgetCounted; // This frame is in the count of frames that waited.
        awdl_data::AckFlow flow; // Cached for per-destination and per-flow admission.
        bool peerSending; // Phase at enqueue for eventual drops.
        bool busy;
        nan_replay::Origin origin;
        bool viaSync; // Released untried from the peer queue: leaves on the queue of station 3. With the NAN route: sent again, on the route.
        awdl_data::Segment segment; // Its TCP data segment, if it is one.
        uint32_t ordinal; // Its place in the order of arrival.
    } dataSlots[awdl_data::TxQueue<unsigned>::capacity]{};
    uint8_t dataInspect[awdl_tx::maxMpdu]{};
    awdl_data::TxQueue<unsigned> dataQueue;
    // No per-packet allocations or stack arrays.
    static_assert(sizeof(dataSlots)+sizeof(dataQueue) <= 16*1024*1024, "queue storage budget");
    nan_bulk::Delay dataDelay[32]{};
    nan_bulk::Meter nanBulk{};
    // The gate owns RX and snapshots, withPeer owns path and delay.
    nan_path::Ledger nanRx{};
    nan_path::Receipt nanIngress{};
    nan_path::Path nanPath{};
    uint32_t nanOutputErrors = 0;
    nan_path::Record pathSnapshot{};
    // Lock order: peer -> intake only. Never call into
    // the peer, run the sender or wait for the gate under intakeLock.
    IOSimpleLock *intakeLock = nullptr;
    template<class Action> void withIntake(Action action) {
        auto flags = IOSimpleLockLockDisableInterrupt(intakeLock);
        action();
        IOSimpleLockUnlockEnableInterrupt(intakeLock,flags);
    }
    nan_intake::Ring intake{};
    nan_a3::Meter nanA3{};
    uint64_t nanA3Session() const {
        return nanGeneration==com.sc_generation &&
            (nanState==kgp_bz::NanStarting || nanState==kgp_bz::NanRunning) ?
            fNan[kgp_bz::NanStarts] : 0;
    }
    nan_resolve::Resolver nanResolve{};
    // AirDrop's discovery without group frames, see NanAnnounce.hpp.
    nan_announce::PeerAnswers nanPeerAnswers{};
    nan_announce::OwnAnnounce nanOwnAnnounce{};   // only under the intake's lock
    nan_announce::Entry nanPeerAnswerEntry{};     // kept off the kernel stack
    uint8_t nanPeerAnswerFrame[512]{};
    void nanPeerAnswerHeard(const uint8_t *peer, const uint8_t *elements, size_t size);
    bool nanPeerAnswerHandUp(const nan_announce::PeerAnswers::Row &row);
    void nanOwnAnnounceRepeat();
    void wakeWorkerForIntake();
    uint64_t resolveFlight[awdl_flight::AreasMost]{};
    static_assert(sizeof(intake)+sizeof(dataSlots)+sizeof(dataQueue) <= 16*1024*1024, "intake storage budget");
    struct OutputBatch {
        uint32_t calls[awdl_peer::Kick+1]{};
        uint64_t last = 0;
        bool runaway = false;
    } intakeOutput{};
    awdl_tx::CallRate intakeRate{};
    void countStackOutputCall(awdl_peer::Output path, uint64_t now);
    void drainDataIntake(bool retire);
    bool admitIntakePacket(const nan_intake::Packet &);
    struct IntakeFlowNote;
    /* One packet of the stack on its way into the data queue. */
    struct IntakeAdmission {
        const nan_intake::Packet *packet = nullptr; // the packet as the stack handed it
        decltype(nan_intake::Packet::size) size = 0; // its length
        uint64_t host = 0;                      // host time of the admission
        uint64_t arrived = 0;                   // when the stack handed the packet over
        uint8_t dest[6]{};                      // its destination
        bool peerSending = false;               // the destination is a peer that sends now
        unsigned index = 0;                     // the slot it is copied into; nitems(dataSlots): none free yet
        uint8_t *raw = nullptr;                 // the copy that is worked on
        awdl_data::Body body{};                 // where its payload lies
        awdl_data::Form form{};                 // the form the stack gave it
        const awdl_data::PeerTable::Peer *recipient = nullptr; // the data peer it goes to, if known
        uint64_t run = 0;                       // the bulk run it belongs to; 0: none
        bool unicastDest = false;               // it goes to one peer, not to the group
        awdl_data::AckFlow flow{};              // set for a short acknowledgement of a flow
        unsigned destCount = 0;                 // packets already queued for the destination
        bool accepted = false;                  // the queue took it
    };
    bool classifyIntakePacket(awdl_peer::Input &p, IntakeAdmission &admission);
    void offerToBulkRun(awdl_peer::Input &p, IntakeAdmission &admission);
    bool gatesAllowPacket(awdl_peer::Input &p, IntakeAdmission &admission);
    bool placePacketInSlot(awdl_peer::Input &p, IntakeAdmission &admission);
    void queueIntakePacket(awdl_peer::Input &p, IntakeAdmission &admission);
    unsigned claimFreeDataSlot();
    void numberGroupPacketFromStack(uint8_t *raw, unsigned size, awdl_data::Body &body);
    void beginSlotForNewPacket(const awdl_peer::Input &p, DataSlot &slot, uint64_t host, const awdl_data::Body &body,
                               awdl_data::Form form, const awdl_data::AckFlow &flow, bool peerSending);
    void noteQueuedDataPacket(awdl_peer::Input &p, DataSlot &slot, const uint8_t *dest, uint64_t host, uint64_t arrived,
                              uint64_t run, unsigned destCount, const awdl_data::AckFlow &flow);
    void releaseIntakeCharge(const awdl_data::TxQueue<unsigned>::Entry &e) {
        withIntake([&] { intake.release(e.key,e.bytes); });
    }
    void nanPathIngress(const uint8_t *, unsigned, bool, bool, const iwx_rx_mpdu_desc &);
    nan_bulk::Record bulkSnapshot{};
    using DataEntry = awdl_data::TxQueue<unsigned>::Entry;
    void markCongestionOnHead(const DataEntry &, uint64_t, awdl_tx::Mpdu &);
    void recordDataPublished(const awdl_peer::Input &, const DataEntry &, uint64_t);
    void countDroppedDataPacket(const awdl_peer::Input &, const DataSlot &, uint64_t, bool);
    void nanBulkRx(const uint8_t *, size_t, const iwx_rx_mpdu_desc &);
    awdl_data::TxStats dataStats;
    awdl_data::CycleMarks dataCycle;
    awdl_data::SessionGap dataGap;
    awdl_data::SegmentOrder dataSegments;
    awdl_peerq::CompletionProof completionProof;
    bool completionProvesFlush(awdl_tx::TxOwner &owner, awdl_tx::Token token, uint64_t now);
    static constexpr uint64_t dataWalkNsMin = 1000000;
    uint64_t dataWalkNs = 0; // Last walk of the whole queue for expiry and window history.
    uint64_t dataLiftedSyncUs = 0; // Distance to the slot opening whose guard this pass lifted.
    bool dataLiftedByPeriod = false; // Only the PSF period excluded a sync frame at that opening.
    // Workloop-owned held-event history, independent of the peer queue lock.
    struct HeldEvent {
        uint64_t ordinal, observedGP2, beaconAgeUs, completionAgeUs;
        uint64_t powerSave, macPowerFlags, stationQueued, scanPending, timeEvent, queueDepth;
        // Extend the prefix with private fence metadata.
        uint64_t kind, leadUs, sessionStartAgeUs, alreadyRecovering;
    } heldEvents[16]{};
    int stationPowerGeneration = -1;
    uint16_t stationPowerFlags = 0;
    uint64_t lastDataCompletion = 0;
    void recordHeldFrame(uint64_t now, bool closing = false);
    enum CloseReset { FlushUnacked, FirmwareError, NicError, Other };
    uint64_t closeResets[4]{}, closeHeldRecovered = 0;
    bool resetScheduled = false, firmwareErrorSeen = false;
    // The restart for the frame the device holds now was asked for, and was granted.
    bool heldRestartAsked = false, heldRestartGranted = false;
    void restartDeviceForHeldFrame(bool unreturned);
    void releaseFlushedFrame(awdl_tx::Token, uint64_t now, uint16_t before = 0, uint16_t after = 0);
    void reportCloseFault(int error);
    void countDeviceReset(CloseReset cause) {
        if (!resetScheduled) ++closeResets[cause];
        resetScheduled = true;
    }
    void observeStationScan(uint64_t now);
    void startTxQuarantine();
    void handleArmFlushAnswer(int commandIndex, const iwx_rx_packet *packet);
    // The peer queue: its state, the reports still owed per queue id for the
    // boot, and the worker steps that open, configure and remove it.
    awdl_peerq::State peerQueue;
    awdl_peerq::OwedReports owedReports;
    uint64_t queueLifetimes = 0;
    bool peerQueueCommand = false;
    // The last ADD of the peer queue ended in a state the driver cannot know.
    bool peerQueueUncertain = false;
    void restartDeviceForPeerQueue();
    // The queue record a v7 or a flush names, or none.
    bool servicePeerQueue();
    int removePeerQueue();
    bool flushPeerQueue();
    // The current queue set aside and the data peer's own taken back.
    bool switchPeerQueue();
    bool peerQueueIsQuiet();
    // A queue set aside removed in the arm to make room.
    bool evictIdlePeerQueue();
    bool askPeerQueueRate(bool wide);
    bool completeFromPeerBlockAck(const struct iwx_compressed_ba_notif &ba);
    bool peerQueueEvicting = false;
    int removePeerQueueOnStation(unsigned station);
    void forgetPeerQueues();
    // The packets of the frame on the peer queue keep their copies until the frame ends,
    // so that a frame released untried can go back to the data queue.
    // They are kept by the body area of the frame that carries them (activeTx.bodies).
    struct PeerParked {
        awdl_data::TxQueue<unsigned>::Entry entries[awdl_data::Bundle::maxPackets];
        unsigned count;
    } peerParkedBy[awdl_flight::AreasMost]{};
    unsigned peerParkedCount() const { unsigned n = 0; for (const auto &p : peerParkedBy) n += p.count; return n; }
    bool settleParkedPackets(int area, bool move);
    // The frame at the device carries a packet that was released untried before.
    bool dataResent = false;
    // The frame at the device left on the peer queue with its peer not just heard.
    bool dataNotHeard = false;
    // Where in its peer's slot the frame was chosen, and when (host time).
    uint32_t dataIntoSlotUs = 0;
    uint64_t dataSelectedNs = 0;
    void releaseParkedPackets();
    void releaseParkedPackets(int area); // Of one area.
    void notePeerQueueRate(const struct iwx_tlc_update_notif &notif);
    // Private station and BAID ownership survives an arm until teardown.
    // KnownDataPeer tokens encode their peer-table slot in the low five bits.
    // The firmware BAID command has a 32-bit station mask. Admission uses the device capability.
    // A firmware split buffer retains its descriptor metadata until BA release.
    struct BaFrame {
        BaFrame *next;
        nan_path::Receipt receipt;
        uint64_t air, grant, arrivedNs;
        unsigned size;
        awdl_data::Subframe sub;
        bool pad;
        uint8_t bytes[1];
    };
    struct BaStation {
        awdl_ba::Session sessions[8]{}; // A distinct ADDBA agreement for each supported QoS TID.
        // Defer a BAR repair from RX to the fenced command worker.
        awdl_session::Dialog barRepair[8]{};
        uint8_t peer[6]{}, root[6]{};
        uint64_t rootSinceNs = 0; // When this station came under its present root.
        uint64_t token = 0, arm = 0, installedNs = 0, lastDataNs = 0, retryNs = 0;
        // Successful data activity and queue tail are separate from ingress.
        uint64_t heardNs = 0, deliveredNs = 0, ackedNs = 0, lastQueuedNs = 0;
        bool tablePressure = false, deferredActive = false;
        unsigned queued = 0;
        bool removalStarted = false;
        unsigned reset = 0;
        int generation = 0;
        bool stationOwned = false;
        awdl_ba::Evict removal = awdl_ba::Evict::None;
    };
    awdl_ba::Window<BaFrame *> baWindows[IWX_MAX_BAID]; // Indexed only after firmware ID validation.
    static constexpr unsigned baMaskBits = sizeof(uint32_t)*8;
    BaStation baStations[baMaskBits-awdl_ba::station]{};
    BaStation nanRxBaOrphanPeer{}; // See nanRxBaOrphan.
    unsigned peerStationId(const BaStation &station) const { return unsigned(&station-baStations)+awdl_ba::station; }
    // The state of a NAN peer's data station, or null for any other station.
    NanRxBaState *nanRxBaOf(const BaStation &station) {
        const unsigned id = peerStationId(station);
        return id == kgp_bz::NanPeerDataStation ? &nanRxBa[NanRxBaLinkPeer] :
            id == kgp_bz::NanSecondDataStation ? &nanRxBa[NanRxBaSecondPeer] : nullptr;
    }
    BaStation *peerStationFor(const uint8_t *address);
    BaStation *peerStationOfBaid(unsigned id,unsigned *tid = nullptr);
    BaStation *unusedPeerStation();
    bool servicePeerStation(BaStation &,const uint8_t *candidate);
    /* One service of a peer's station for block acknowledgement: the request it works on
     * and what its steps find out. */
    struct StationService {
        enum Cause { SsnChange, DialogChange, ParameterChange, BarReset, ClockReset };
        BaStation *station = nullptr;        // the station that is served
        const uint8_t *candidate = nullptr;  // a peer the caller proposes for a free station
        uint64_t host = 0;                   // host time of this service
        unsigned tid = 0;                    // the TID of the request; 8 and above: none
        bool pending = false;                // a dialog from the air waits for its answer
        bool repairing = false;              // the request is a repair a BAR left
        awdl_ba::Session *session = nullptr; // the station's agreement for the TID
        uint8_t peer[6]{}, root[6]{};        // who asked, and the root it follows
        uint64_t token = 0;                  // the peer's token in the data-peer table
        uint64_t received = 0;               // when the peer's data was last heard
        uint64_t clockStart = 0;             // the start of the peer's clock
        bool samePeer = false;               // the requester is the peer this station is for
        bool replace = false;                // a published agreement is replaced
        awdl_session::Dialog request{};      // the request that is served
        unsigned cause = ClockReset;         // why the agreement is installed again
        uint64_t addTimeUs = 0;              // how long the last ADD of this session took
        uint64_t arm = 0;                    // the arm the commands belong to
        uint32_t status = UINT32_MAX;        // the device's answer to the last command
        bool newStation = false;             // the station is added by this service
        uint64_t requestStamp = 0;           // when the waiting dialog arrived; 0 for a repair
    };
    bool chooseDialogTid(StationService &service);
    void findRequester(StationService &service);
    bool peerHealthAllows(StationService &service);
    bool stationCanBeServed(StationService &service);
    bool requestNeedsService(StationService &service);
    void nameReinstallCause(StationService &service);
    bool timeForCommands(StationService &service, unsigned commands);
    bool drainBeforeReplace(StationService &service);
    bool retireReplacedSession(StationService &service);
    void installPeerStation(StationService &service);
    void confirmStationAfterSleep(StationService &service);
    void allocateRxBa(StationService &service);
    void adoptAllocation(StationService &service, uint64_t addStart);
    int removePeerStation(BaStation &);
    int removeRxBaSession(BaStation &,unsigned,bool replacing=false);
    void noteBlockAckRequest(BaStation &,unsigned,unsigned,bool);
    bool maintainPeerStation(BaStation &,uint64_t);
    bool stationReturningData(BaStation &);
    void notePeerStationData(BaStation &,uint64_t);
    bool peerStationSlotNeeded(uint64_t);
    unsigned queuedDataForPeerStation(const BaStation &);
    BaStation *oldestIdlePeerStation(uint64_t);
    // The station of the installed peer queue is not evicted in the arm.
    bool stationKeptForPeerQueue(const BaStation &) const;
    void cancelPeerStationRetirement(BaStation &);
    uint64_t delbaReplyWindowEnd(const awdl_peer::Input &,const BaStation &,uint64_t,uint64_t) const;
    bool sendDelba(BaStation &,unsigned,uint64_t);
    bool sendBlockAckReply(uint64_t,BaStation *,unsigned);
    uint64_t baEvictions[unsigned(awdl_ba::Evict::Count)]{}, baSkipped[5]{};
    // Silent, audible idle, and table pressure; five measurements with six bins each.
    uint64_t evictionEvidence[3][5][6]{}, activeDeferred = 0;
    uint64_t baTimeout = 0;
    unsigned baCurrent = 0, baPeak = 0, baLastId = 0;
    awdl_ba::PeerHealth baPeers[32]{};
    uint64_t baArmEpoch = 0; // Initial TX epoch, unchanged across in-arm ring rotations.
    awdl_ba::PeerHealth &peerBlockAckHealth(uint64_t token);
    // Refresh failed peers before the next BA decision.
    void refreshBlockAckHealth(uint64_t now);
    void noteRxBaFailure(uint64_t token,unsigned tid, awdl_ba::Fallback cause);
    void noteRxBaReleaseTime(BaStation &,unsigned,uint64_t now, bool release, bool closing);
    bool ownsRxBaSession(const BaStation &,unsigned) const;
    // One "recently heard peer" lookup for data, BA admission and replies.
    enum class DataCheck { Ingress, Recheck };
    uint64_t dataPeerToken(const uint8_t *,uint64_t expected,DataCheck);
    void countUnknownDialogPeer(const uint8_t *);
    uint64_t dialogPeerToken(const uint8_t *);
    // Aggregate RX acceptance outcomes of decoded data frames, address-free.
    struct RxPeerStats {
        enum Unknown { Unheard, WithStation, UnknownCount };
        uint64_t accepted = 0, acceptedByStation = 0, unknown[UnknownCount]{};
    } rxPeerStats;
    uint64_t selectAddbaRequester(BaStation &,const uint8_t *,const awdl_peer::Input &,uint64_t,uint8_t *);
    bool peerStationStillCurrent(BaStation &,const uint8_t *,uint64_t,uint64_t,uint64_t);
    void classifyRxFrameWindow(const uint8_t *, unsigned, const iwx_rx_mpdu_desc &, uint64_t, bool);
    uint64_t rxAggregateArm = 0;
    uint32_t rxAggregateGp2 = 0;
    bool rxAggregateSeen = false, rxAggregateToggle = false;

    struct BaStats {
        uint64_t station[3]{}, allocation[3]{}, response[2]{}, failures[awdl_ba::FailureCount]{},
                 released = 0, bar = 0, delba[2]{}, amps[4]{};
        uint64_t failed[awdl_ba::FallbackCount]{}, fallbackDeclines = 0, reused = 0, firstRelease[7]{};
        uint64_t clears[awdl_ba::ClearCount]{}, declineRuns[awdl_ba::PeerHealth::maxDeclines]{}, idleAgreements = 0;
        uint64_t reinstall[4]{}, staleBar = 0, lastStaleBarNs = 0, clockReinstall = 0;
        uint64_t windowMemory[3]{}, windowPeak = 0, peerUnknown[3]{};
        uint64_t amsduMpdus = 0, amsduSubframes = 0, amsduDuplicates = 0, amsduIncomplete = 0;
        uint64_t amsduAnswers = 0; // Answers of ours that stated A-MSDU.
        uint64_t freshAfterOwnRemoval = 0; // First new status-zero agreement after local REMOVE.
        // Private RX admission outcomes, exported only as aggregate counts.
        uint64_t unknownWithStation = 0;
        uint64_t stationRootChange = 0;  // The same station seen under a new root.
        uint64_t repeatedAddba = 0;      // A repeated ADDBA within 10 s, not a failure by itself.
        uint64_t rxWindows[awdl_ba::RxFrames][awdl_ba::RxWindows]{};
        // Frames taken at a session edge: in the tail of a session, from the session before,
        // and refused from it for a changed root or for age.
        uint64_t sessionEdge[4]{};
        // Waits in the reorder windows, and what became of a frame at its release: taken,
        // or refused as retiring, unpublished, inactive, of another arm, of an older
        // session, past the lifetime, from an unknown peer, or by the admission.
        awdl_ba::HoldStats holds{};
        uint64_t releaseOutcome[9]{};
        uint64_t refusedOutside = 0; // Sequence numbers marked as passed for a frame outside a session.
        // Rate classes of the frames counted into aggregates, and the frames per aggregate.
        awdl_cap::RxRates rates{};
        uint64_t ampFrames[awdl_cap::aggregateBins]{};
        unsigned ampCount = 0;
        uint32_t ampGp2 = 0;
        bool toggle = false;
        void endAmp() {
            if (ampCount) {
                ++amps[ampCount == 1 ? 0 : ampCount <= 8 ? 1 : ampCount <= 32 ? 2 : 3];
                ++ampFrames[awdl_cap::aggregateBin(ampCount)];
            }
            ampCount = 0;
        }
    } baStats;
    // Guarded by the peer lock.
    const iwx_host_cmd *baCommand = nullptr;
    int baCommandIndex = -1;
    int sendPeerStationCommand(bool removing,unsigned,const void *,unsigned,bool,uint32_t &,void *reply = nullptr,
               unsigned replySize = 0,uint32_t *replyLen = nullptr,bool *published = nullptr);
    bool servicePeerStations();
    int removePeerStation();
    void forgetPeerStations();
    bool dialogMatchesRxBaSession(const awdl_session::Dialog &);
    unsigned aggregateAckCost(const uint8_t *,unsigned,const iwx_rx_mpdu_desc &,unsigned);
    // BZ RX_MPDU uses the v3 descriptor and v2 rate_n_flags modulation field.
    static awdl_cap::RxRate rxFrameRate(const iwx_rx_mpdu_desc &desc) {
        const unsigned flags = le32toh(desc.v3.rate_n_flags);
        return {(flags & IWX_RATE_MCS_MOD_TYPE_MSK) >> IWX_RATE_MCS_MOD_TYPE_POS,
                (flags & IWX_RATE_MCS_CHAN_WIDTH_MSK) >> IWX_RATE_MCS_CHAN_WIDTH_POS,
                flags & IWX_RATE_MCS_CODE_MSK, bool(flags & IWX_RATE_MCS_NSS_MSK),
                bool(flags & IWX_RATE_MCS_SGI_MSK), bool(flags & IWX_RATE_MCS_LDPC_MSK)};
    }
    static awdl_data::Phy rxFramePhy(const iwx_rx_mpdu_desc &desc) {
        const unsigned flags = le32toh(desc.v3.rate_n_flags);
        return awdl_data::rxPhy((flags & IWX_RATE_MCS_MOD_TYPE_MSK) >> IWX_RATE_MCS_MOD_TYPE_POS);
    }
    bool takePeerStationFrame(const uint8_t *,unsigned,bool,uint64_t,const iwx_rx_mpdu_desc &);
    /* One received frame of a peer's station on its way into the reorder window. */
    struct StationFrame {
        const uint8_t *f = nullptr;             // the frame, from its 802.11 header
        unsigned n = 0;                         // its length
        bool pad = false;                       // the device padded the header
        uint64_t air = 0;                       // when it was on the air, on the device's clock
        const iwx_rx_mpdu_desc *desc = nullptr; // the device's descriptor of the frame
        uint32_t owner = 0;                     // the descriptor's status word, which names the station
        uint32_t rxId = 0;                      // the agreement the descriptor names
        BaStation *station = nullptr;           // the station of the frame's sender
        unsigned stationId = 0;                 // the station the device found for the frame
        unsigned tid = 0;                       // the frame's TID
        unsigned word = 0;                      // the descriptor's reorder word
        unsigned id = 0;                        // the agreement, as index of its window
        awdl_ba::Session *session = nullptr;    // the station's agreement for the TID
        NanRxBaState *nanState = nullptr;       // set for the station of a NAN peer
        awdl_data::RxDrop refusal = awdl_data::RxDrop::Count; // why the frame is refused; Count: it is not
        bool split = false;                     // the frame is part of an aggregate
        awdl_data::Subframe part{};             // its place in the aggregate
        unsigned sn = 0;                        // its sequence number
        awdl_ba::Window<BaFrame *> *window = nullptr; // the reorder window of the agreement
        uint64_t now = 0;                       // host time of the insert
        bool taken = false;                     // what takePeerStationFrame returns where a step decided
    };
    bool frameEnds(StationFrame &incoming, bool taken);
    bool descriptorMatchesStation(StationFrame &incoming);
    bool frameIsNoDelba(StationFrame &incoming);
    bool frameRoutedToSession(StationFrame &incoming);
    void judgeFrame(StationFrame &incoming);
    void ageWindowOfRefused(StationFrame &incoming);
    bool refusalLeavesFrame(StationFrame &incoming);
    bool frameFitsWindow(StationFrame &incoming);
    bool clockRestartAllowsFrame(StationFrame &incoming);
    bool frameIsNotOld(StationFrame &incoming);
    void insertIntoWindow(StationFrame &incoming);
    void countInsertResult(StationFrame &incoming, awdl_ba::Insert result);
    void emitReleasedFrame(BaStation &,unsigned,BaFrame *,bool);
    void deliverReorderedFrame(BaStation &,unsigned,BaFrame *);
    void nanRxBaRetire(BaStation &ba, unsigned tid);
    bool nanRxBaPass(BaStation &ba, unsigned tid, const uint8_t *f, unsigned n, bool pad, uint64_t air, const iwx_rx_mpdu_desc &desc);
    void ageReorderWindows();
    static void freeRxBaFrame(BaFrame *);
    bool advanceRxBaWindow(unsigned,unsigned,bool,unsigned,unsigned);
    awdl_data::DataBudget dataBudget;
    awdl_data::Sequences dataSequences;
    unsigned dataReservedSlot = 0; // Valid while dataQueue.reservedBytes is nonzero.
    uint64_t dataRevision = 0, dataExpiryNs = 0, dataFenceEnd = 0;
    // The data frame with the device was given to it at 80 MHz.
    bool dataWide = false;
    uint32_t dataReportedRate = 0;
    bool dataByDevice = false; // The frame at the device carries no command rate.
    uint64_t heldFramePublishedValues[128]; // The held-frame publication, off the stack.
    // One opportunity per tracked destination, plus the multicast AW.
    static constexpr unsigned multicastTrack = sizeof(awdl_air::Election::peers)/sizeof(awdl_air::Track);
    awdl_data::Opportunity dataWindows[multicastTrack+1]{};
    static_assert(multicastTrack+2 == awdl_data::TxStats::budgetRows, "one budget row per destination kind");
    // Bind rate feedback to the published destination and plan lease.
    awdl_data::Rate dataRate = awdl_data::Legacy24;
    unsigned dataTrack = multicastTrack;
    awdl_data::PublicationRefusal dataRefusal = awdl_data::Transport;
    uint64_t dataPlanSince = 0;
    uint64_t dataStationStamp[kTx2ICount]{};
    bool dataPending = false, dataReactive = false;
    // The frame of several packets that is with the device, when the data frame is one,
    // the storage one further packet is built in, and whether such frames are used.
    // There is one for each body area, by the area's index: the packets of the
    // frame whose body is in that area. dataArea is the area of the data frame being chosen and
    // built, -1 when none; the choice takes it and gives it back if the frame is not published.
    awdl_data::Bundle dataBundles[awdl_flight::AreasMost]{};
    int dataArea = -1;
    awdl_tx::Mpdu dataBundlePacket{};
    awdl_data::Bundling dataBundling{};
    awdl_data::SparseSlots dataSparse{};
    bool sparsePeerOnChannelNow(const awdl_peer::Input &, uint64_t, uint64_t) const;
    bool trackHasSparsePlan(const awdl_peer::Input &, unsigned track) const;
    unsigned dataBundleExtra[awdl_data::Bundle::maxPackets]{};
    uint64_t dataBundleExtraAt[awdl_data::Bundle::maxPackets]{};
    // How long before its dispatch the peer of the current data frame was last heard.
    uint64_t peerHeardAgoNs = 0;
    unsigned replyReserveUs = 0;
    bool rotateTxQueueIndices();
    void carryEntryAcrossRootEdge(const awdl_peer::Input &,const DataSlot &,awdl_data::TxQueue<unsigned>::Entry &);
    bool keepNewestAckForWindow(awdl_data::TxQueue<unsigned>::Entry &, uint64_t now);
    bool makeRoomInDataQueue(awdl_peer::Input &,unsigned bytes,unsigned &index,uint64_t now,
                     const uint8_t *dest,const awdl_data::AckFlow &flow,unsigned &destCount);
    bool offerDataPacket(mbuf_t packet);
    // A packet of the native low-latency interface, which hands octets and no mbuf.
    bool offerDataOctets(const uint8_t *frame, size_t size);
    // How the stream's packets leave (awdl_data::Stream). Written under the controller's gate.
    // Priority 0 first: every data frame of this queue had it so far, so the device is known
    // to take it. A real Mac sends the stream with priority 7; that is form 1, for a trial.
    unsigned llwStream = awdl_data::StreamPlain0;
    // Whether the slots 0 and 8 may go to the station's channel where the peer
    // names it there (nan_return::candidates). Off unless an administrator sets it; read
    // with each sync frame of the peer, so a change shows within its next frames.
    bool llwSocialSlots = false;
    // A trial switch (the same key, value 2 or 3): data bundles stay at the base
    // body of 3,839 octets. A Mac with Apple's own hardware sends Sidecar's picture in
    // frames of about 2.7 kB; without the switch ours are 9.8 kB.
    bool llwSmallBundles = false;
    // A trial, and the passes in which it kept the master.
    bool startFollows = false;
    uint64_t startFollowKept = 0;
    // While the family's frame for its real-time peer waits: the sending
    // windows refused in that time, by reason. Only counted, read by the registry note.
    bool startWaitsNow = false;
    // Passes that chose no role while that frame waited, and the parts missing then.
    uint32_t startIdle = 0, startIdleTerms = 0;
    // The family holds a real-time peer. Its picture comes in small amounts
    // with pauses: X neither yields to the station's traffic nor ends for a pause then.
    bool realTimeHeldNow = false;
    uint32_t startRefused[unsigned(awdl_session::WindowReject::Count)] = {};
    bool sendAwdlData(uint64_t now, uint64_t nextSync, bool unicastOnly = false);
    /* What one pass of sendAwdlData knows before it looks at the queue. */
    struct DataPass {
        uint64_t host = 0;          // The host's clock at the start of the pass.
        uint64_t nextSync = 0;      // Time until our next sync frame is due.
        bool unicastOnly = false;   // The caller serves unicast data only.
        bool xWindow = false;       // The X link has room now.
        bool chained = false;       // This pass follows the last frame at once.
        uint64_t ampduSync = 0;     // The sync deadline before a lifted guard changed it.
        bool guardLifted = false, liftedByPeriod = false; // The sync guard was lifted for this pass, and by which rule.
        bool walked = false;        // The whole queue was walked for expired frames.
        uint64_t syncDueUs = 0;     // When our sync frame is due, for the guard by the named rate.
        unsigned extraSyncUs = 0;   // The guard kept before that sync frame.
        bool namedGuard = false;    // Inside the sync guard a frame of the route at a named rate may still leave.
        bool sparseOnly = false;    // Only frames for a peer with a sparse plan leave in this pass.
    };
    /* The frame the walk of the queue chose, and how it leaves. */
    struct DataFrameChoice {
        bool ready = false;                     // A frame is built in arm.frame and its body area.
        bool budgetFull = false;                // The data budget refused a frame; later ones keep their order.
        DataEntry entry{};                      // The first packet of the frame.
        unsigned track = 0;                     // The track of its destination.
        awdl_data::Sequences::Entry *sequence = nullptr; // The sequence counter of its destination, if it has one.
        awdl_tx::DispatchWindow window{};       // The window the owner reserves for it.
        awdl_tx::Charge cost{};                 // Its tries and airtime.
        unsigned reserveUs = 0;                 // The time charged to the data budget.
        uint64_t windowEnd = 0;                 // The end of the chosen window before the data fence cuts it.
        unsigned bundleExtras = 0;              // Further packets that ride in the same frame.
        unsigned bundleLimit = awdl_data::Bundle::baseBody; // The longest body this frame may have.
        bool longFrame = false;                 // The frame is a long-probe frame.
        bool toPeer = false, toX = false;       // It leaves on the peer queue; on the queue of the X link.
        unsigned trainFrames = 1;               // How many frames this unit is planned to be,
        unsigned trainPacketLimit = 0;          // and how many packets a further one may hold.
        uint32_t trainLongBody = 0;             // The long body of the train's frames, if any.
        awdl_peerq::State::Gate peerGate = awdl_peerq::State::Open; // Why the peer queue did or did not take it.
    };
    /* What one walk of the queue remembers from packet to packet. */
    struct DataWalk {
        bool unheardBehind = false;     // A packet for the data peer was left waiting for the peer to be heard.
        awdl_data::PassedOver passed;   // The destinations of the packets this walk passed over.
    };
    /* One packet of the queue while chooseDataFrame decides whether it leaves now. */
    struct DataCandidate {
        DataEntry entry;                // Its entry, taken from the queue; put back if it stays.
        DataSlot &slot;                 // Its packet.
        bool unicastDest = false;       // It has a unicast destination.
        unsigned track = 0;             // The track of its destination.
        bool reactive = false;          // It would leave as a reply outside our own slots.
        awdl_data::WindowBlock closedBy{}; // Why the destination has no window now.
        uint64_t end = 0;               // The end of the destination's window, later of the frame's fence; 0: none.
        bool windowClosed = false;      // The destination had no window.
        uint64_t uncut = 0;             // The window's end before a fence cut it.
        unsigned size = 0;              // Its bytes on the air when it leaves alone.
        unsigned airSize = 0;           // The bytes of the frame with the packets that ride with it.
        awdl_data::RateControl groupRate{}; // The rates of a frame without a peer.
        const awdl_data::RateControl *rate = nullptr; // The rates of its destination.
        awdl_peerq::State::Gate gate = awdl_peerq::State::Open; // Whether the peer queue is open for it.
        bool peerFrame = false;         // It leaves on the route to the declared peer.
        bool notHeard = false;          // Its peer was not just heard.
        uint32_t longBody = 0;          // The body of a long-probe frame, if it may be one.
        bool aggregate = false;         // It is the first frame of an aggregate of two.
    };
    void closeBudgetWait(const awdl_peer::Input &p, DataSlot &slot, uint64_t host);
    uint64_t dataFenceEndFor(const DataCandidate &candidate, uint64_t now, const DataPass &pass, unsigned air);
    bool candidateStillWanted(awdl_peer::Input &p, const DataPass &pass, const DataFrameChoice &choice, DataCandidate &candidate);
    void openCandidateWindow(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataCandidate &candidate);
    bool candidateMayLeaveNow(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataWalk &walk, DataCandidate &candidate);
    void growCandidateBundle(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate);
    void chooseAggregateTrial(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate);
    bool fitCandidateBeforeFence(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataWalk &walk, DataFrameChoice &choice, DataCandidate &candidate);
    void planCandidateTrain(uint64_t now, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate);
    bool chargeDataBudget(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataWalk &walk, DataFrameChoice &choice, DataCandidate &candidate);
    bool buildChosenFrame(awdl_peer::Input &p, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate);
    void recordChosenFrame(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataFrameChoice &choice, DataCandidate &candidate);
    bool beginDataPass(uint64_t now, DataPass &pass);
    void chooseDataFrame(awdl_peer::Input &p, uint64_t now, const DataPass &pass, DataFrameChoice &choice);
    bool submitDataFrame(uint64_t now, const DataPass &pass, DataFrameChoice &choice, awdl_tx::Token &token);
    void nameDataRefusal(uint64_t now, const DataFrameChoice &choice, bool clock, uint64_t dispatch);
    bool newerAcksSupersede(awdl_peer::Input &peer, const DataEntry &selected, uint64_t failedAt);
    void putBackRefusedPacket(awdl_peer::Input &peer, const DataPass &pass, DataFrameChoice &choice, uint64_t failedAt);
    void settleSentPackets(const DataFrameChoice &choice, int builtArea);
    void countSentFrame(uint64_t now, const DataPass &pass, const DataFrameChoice &choice, int builtArea);
    /* Why a train ended before all its frames were given; the index of flightBoot.stops. */
    struct TrainStop { enum Cause { Whole, NoPacket, NoArea, NotBuilt, NotPublished }; };
    /* One further frame of a train while it is built and published. */
    struct TrainFrame {
        unsigned picks[awdl_data::Bundle::maxPackets];   // The slots of its packets, in queue order.
        uint64_t picksAt[awdl_data::Bundle::maxPackets]; // When each was queued; with the slot it names the packet.
        unsigned count = 0;     // How many packets it has.
        unsigned grown = 0;     // Its bytes on the air.
        int area = -1;          // Its body area, or -1.
    };
    void sendTrainFollowers(uint64_t now, const DataFrameChoice &choice, const awdl_tx::Token &token);
    unsigned buildTrainFrame(awdl_peer::Input &peer, const DataFrameChoice &choice, const uint8_t *dest, awdl_data::Form form, TrainFrame &frame);
    void settleTrainFrame(awdl_peer::Input &peer, const DataFrameChoice &choice, const TrainFrame &frame);
    bool stationFrameWaiting(uint64_t host);
    unsigned trackForDestination(const awdl_peer::Input &, const uint8_t *);
    // Unknown unicast can share the multicast track.
    uint64_t dataWindowEnd(const awdl_peer::Input &, unsigned track, uint64_t now, uint64_t host,
                       awdl_data::WindowBlock *reason = nullptr, bool *reactive = nullptr, bool group = false);
    uint64_t xLinkWindowEnd(const awdl_peer::Input &p, unsigned track, uint64_t now, uint64_t host, awdl_data::WindowBlock *reason);
    uint64_t unicastDataWindowEnd(const awdl_peer::Input &p, unsigned track, uint64_t now, uint64_t host,
                                  awdl_data::WindowBlock *reason, bool *reactive);
    uint64_t rootGroupWindowEnd(const awdl_peer::Input &p, uint64_t now, awdl_data::WindowBlock *reason, bool heardKnown, uint64_t groupEnd);
    uint64_t followerGroupWindowEnd(const awdl_peer::Input &p, uint64_t now, uint64_t host, awdl_data::WindowBlock *reason,
                                    bool heardKnown, uint64_t groupEnd);
    void sampleDataWindow(const awdl_peer::Input &, unsigned track, uint64_t now, uint64_t end);
    uint64_t unicastWindowEnd(const awdl_peer::Input &, const awdl_air::Track &, uint64_t now, uint64_t host,
                              awdl_data::WindowBlock *reason, bool answersRequest = false,
                              bool dataFrame = false);
    bool sendingSyncFrames(uint64_t now) const;
    bool syncExcludedAtOpening(const awdl_peer::Input &, uint64_t opening, unsigned periodTu = 0,
                           bool *byPeriod = nullptr) const;
    bool sendUnicastWithoutSync();
    int sampleManagerSyncEnable();
    bool requesterReplyWindow(const uint8_t *requester, uint64_t stamp, uint64_t &end,
                            awdl_data::WindowBlock *why = nullptr, bool answersRequest = true);
    bool slotAdvertisedNow(const awdl_peer::Input &, uint64_t now, uint64_t host) const;
    void expireQueuedData(awdl_peer::Input &, uint64_t now, uint64_t host, bool retire,
                   uint64_t nextSync = UINT64_MAX);
    /* What one walk of expireQueuedData knows for every packet it looks at. */
    struct ExpiryWalk {
        awdl_data::DataBudget::Usage usage;  // The data budget's use now.
        unsigned secondUs = 0;          // The second's limit the sender uses.
        unsigned masterSlots = 0;       // How many slots the master serves on 44.
        uint16_t localMask = 0;         // The slots we serve on 44.
        bool candidate = false;         // The current slot is one of ours.
        bool ownerBusy = false, stationWaiting = false, syncGuarded = false; // What would stop a send now.
        // Consecutive packets for one destination share one sample of its window.
        unsigned sampledTrack = multicastTrack+2; // Neither a destination nor the unknown-peer sentinel.
        uint64_t sampledEnd = 0;
        awdl_data::WindowBlock sampledReason{};
    };
    void askWideSlotsForWaitingUnicast(awdl_peer::Input &p, const DataSlot &slot, const DataEntry &entry, uint64_t now, uint64_t host);
    void noteWhyPacketWaits(awdl_peer::Input &p, DataSlot &slot, uint64_t now, uint64_t host, ExpiryWalk &walk);
    awdl_data::Expiry expiryCause(awdl_peer::Input &p, const DataSlot &slot, const DataEntry &entry, uint64_t now, uint64_t host, const ExpiryWalk &walk);
    uint64_t knownDataPeerToken(const uint8_t *ta);
    void countDataOutsideSession(unsigned site, uint64_t air);
    // Check the declaration at intake and again after queueing.
    bool nanGroupPeer(const uint8_t *sender) const {
        return nan_group::declared(nanGeneration==com.sc_generation && nanLinkState==kgp_bz::NanLinkUp &&
            nanPeerState==kgp_bz::NanPeerAdded && !nanPeerSwap,nanPeerAddress,sender);
    }
    void receiveGroupFrame(const uint8_t *, unsigned, const iwx_rx_mpdu_desc &, unsigned bin = 15);
    bool queueReceivedData(const uint8_t *, unsigned, bool, uint64_t, awdl_data::Subframe, bool reordered = false,
                      bool priorSession = false);
    thread_t privateCommandThread = nullptr;
    template<class F> int sendTimedCommand(unsigned step, unsigned id, bool closing, F send);
    int rxStep(unsigned step, bool remove);
    int rxStepSend(unsigned step, bool remove);
    void rxFault(RxReason, int);
    void rxRestartDevice();
    void rxLatch(RxReason why);
    void rxTransition(RxReason);
    void rxPublish();
    // rxPublish is split into helpers that each keep a small stack frame. Their snapshots
    // live in one heap scratch per publication, never on the kernel stack.
    struct PublishScratch;
    struct DiagnosticsDictionary;
    uint64_t publishSkippedNoMemory = 0; // Publications skipped because the scratch could not be allocated.
    // Build storage for publishTxFrame, kept off the kernel stack.
    iwx_device_cmd publishTxCommand;
    iwx_tfh_tfd publishTxDescriptor;
    void publishSessionState(DiagnosticsDictionary &);

    void snapshotPeerState(DiagnosticsDictionary &);

    void publishDeliveryEvidence(DiagnosticsDictionary &);

    void publishTemplateCensus(DiagnosticsDictionary &);

    void publishArmState(DiagnosticsDictionary &);
    void publishCommandsAndDataInput(DiagnosticsDictionary &);
    void snapshotFollowerState(DiagnosticsDictionary &);
    void publishTransportAndBlockAck(DiagnosticsDictionary &);
    void publishHeldFrame(DiagnosticsDictionary &);
    void publishTreeAndPresence(DiagnosticsDictionary &);
    void publishReportTiming(DiagnosticsDictionary &);
    void publishElectionAndDataTx(DiagnosticsDictionary &);
    void publishDataOutput(DiagnosticsDictionary &);
    void publishCoverageTrial(DiagnosticsDictionary &);
    void publishOwnerAndPrefix(DiagnosticsDictionary &);
    void publishChannelsAndPrediction(DiagnosticsDictionary &);

    void publishReportEvidence(DiagnosticsDictionary &);
    void publishShadowAndSamples(DiagnosticsDictionary &);

    void publishUptime(DiagnosticsDictionary &);
    bool fBzDevice = false, fBzAdmitted = false;
    uint32_t fBzFault = 0, fBzError = 0;
    bool fBzHardwareOwned = false;
    uint32_t fBzQueueOwned=0;
    // The management queue is free again after a confirmed removal.
    kgp_bz::ManagementQueueLedger fBzManagementQueue;
    void bzManagementQueueRemoved(struct iwx_softc *sc);
    // Gate-owned control predicates; these are NOT DMA ownership/completion proofs.
    bool fBzScanStarted=false;
    uint32_t fBzScanGeneration=0,fBzScanEpoch=0;
    bool bzCommandReady(struct iwx_softc *);
    bool bzStateCurrent(struct iwx_softc *,int,uint32_t);
    int bzWaitForScan(struct iwx_softc *,int,uint32_t);
    kgp_bz::ConnectionTrace fBzConnection;
    uint64_t fBzConnectionWire[kgp_bz::ConnectionTrace::Words]={};
    uint32_t fBzScanBeacons=0,fBzScanProbes=0;
    void bzConnectionEvent(unsigned,uint64_t,uint64_t,uint64_t);
    void bzObserveMgmt(const void *,size_t);
    kgp_bz::ReplyRoute bzRouteReply(struct iwx_softc *,unsigned,unsigned,int *,unsigned);
    kgp_bz::PnvmLedger fBzPnvm;
    kgp_bz::CommandLedger fBzCommands;
    kgp_bz::RxLedger fBzRx;
    uint64_t fBzStats[32] = {}, fBzWire[48] = {};
    uint32_t fFrameReleaseCount = 0; // firmware FRAME_RELEASE notifications handled
    /*
     * Received MPDU rate histogram: [0,24) HE nss*12+mcs, [24,44) VHT nss*10+mcs,
     * 44 HT, 45 legacy, [46,51) bandwidth 20/40/80/160/320, 51 total.
     */
    uint32_t fRxRateHist[52] = {};
    int bzValidateFirmware();
    /* How far the c107 start got (docs/PLAN-FW-MLD.md, S2). The
     * stage is stored from any context and published from a thread only. */
    /* Only firmware c107 fills the records below. */
    uint64_t fBzFlow[kgp_bz::FlowWords] = {}, fBzFlowWire[kgp_bz::FlowWords] = {}; // Throughput record, gate-serialized.
    uint64_t fBzArm[kgp_bz::ArmWords] = {}; // The arm's steps, gate-serialized.
    uint64_t fBzHealth[kgp_bz::HealthWords] = {}; // False station health at a decision, gate-serialized.
    unsigned rxHealthCode();
    void rxHealthNote(unsigned site);
    bool fBzC107Phy1Added = false; // the second channel context exists in the firmware
    void bzC107ArmPublish() { if (pci.pa_tag) pci.pa_tag->setProperty("KGP_BE200_C107_ARM", fBzArm, sizeof(fBzArm)); }
    uint64_t fBzC107[kgp_bz::C107Stages] = {};
    uint32_t fBzC107Starts = 0;
    bool fBzC107PhyAdded = false; // The join adds the channel context once per start.
    bool fBzC107LinkMissing = false; // a leave removed the link and could not put one back
    uint32_t fBzC107AwdlRefused = 0, fBzC107WrongDevice = 0;
    int bzC107InterfaceUp(struct iwx_softc *);
    int bzC107LinkUp(struct iwx_softc *);
    void bzFlowPublish(struct iwx_softc *);
    /* What the device said when it raised a fatal interrupt. */
    uint32_t fBzLastCmdId = 0, fBzLastCmdLen = 0, fBzCmdCount = 0, fBzC107Faults = 0, fBzC107Timeouts = 0;
    uint64_t fBzFaultLog[4*8] = {}; // The last four faults of the device.
    // The last eight commands given to the device, each as its time in us
    // since boot << 16 | group << 8 | opcode. A fault copies them out, oldest first.
    uint64_t fBzCmdTrail[8] = {};
    bz_trail::CommandTrail fBzCommandTrail; // the last 32, with what each asked for
    bz_trail::JoinNote fBzJoinNote;         // the station's newest join, for the fault record
    uint64_t fBzFaultTrailOut[bz_trail::FaultTrailWords] = {}; // the record of the newest fault, as published
    kgp_bz::NanRoleLog nanRoleLog; kgp_bz::NanFlowLog nanFlowLog; // Records by time, read by the tool only.
    uint64_t nanGoneNs = 0; // When NAN was last removed in order, for the record of a fault.
    void bzC107FaultCapture(struct iwx_softc *, uint32_t fh, uint32_t hw);
    /* The private peer-queue path builds firmware 92 commands and is refused: this counts
     * the refusal and always returns true. The arm itself is admitted; the refusal is left
     * for the peer stations, peer queues and their flush. */
    bool bzC107AwdlRefused() { __atomic_fetch_add(&fBzC107AwdlRefused, 1U, __ATOMIC_RELAXED); ++fBzArm[kgp_bz::ArmPeerRefused]; return true; }
    void bzC107Stage(struct iwx_softc *, uint32_t stage, uint64_t value) {
        if (stage >= kgp_bz::C107Stages) return;
        __atomic_store_n(&fBzC107[stage], value, __ATOMIC_RELEASE);
        if (stage > __atomic_load_n(&fBzC107[0], __ATOMIC_ACQUIRE))
            __atomic_store_n(&fBzC107[0], uint64_t(stage), __ATOMIC_RELEASE);
    }
    void bzC107Publish(struct iwx_softc *sc);
    int bzWaitFailure(struct iwx_softc *, int, uint32_t);
    void bzPnvmComplete(struct iwx_softc *, const void *, size_t);
    void bzPublishInitCounters(struct iwx_softc *);
    int bzSyncBootMemory(struct iwx_softc *);
    void bzStoppedCleanup(struct iwx_softc *);
    int bzInterrupt(struct iwx_softc *);
    bool bzDevice() const { return fBzDevice; }
    bool dma5Leased() const { return dma5Mapped() || (fDma5Selected && fBzAdmitted); }
    void bzFail(uint32_t, int);
    bool bzAdmit();
    bool bzMasterStop(struct iwx_softc *);
    void bzUpdateRxDesc(struct iwx_softc *, struct iwx_rx_ring *, unsigned, unsigned);
    void bzNotif(struct iwx_softc *);
    void bzResetRx(struct iwx_softc *);
    void bzPublishRx(struct iwx_softc *,bool force=false);
    void bzCapture();
    bool  iwx_has_new_station_api(struct iwx_softc *sc);
    bool  iwx_use_mld_api(struct iwx_softc *sc);
    int  iwx_bz_port_init_fw_sec(struct iwx_softc *sc, const struct iwx_fw_sects *fws,                 struct iwx_context_info_dram *ctxt_dram);
    void  iwx_record_boot_dma(struct iwx_softc *sc, const struct iwx_fw_sects *fws);
    int  iwx_bz_port_ctxt_info_gen3_init(struct iwx_softc *sc, const struct iwx_fw_sects *fws);
    int  iwx_bz_port_read_firmware(struct iwx_softc *sc);
    int  iwx_bz_port_pnvm_handle_section(struct iwx_softc *sc, const uint8_t *data, size_t len);
    int  iwx_bz_port_read_pnvm(struct iwx_softc *sc);
    int  iwx_bz_port_load_pnvm(struct iwx_softc *sc);
    int  iwx_bz_port_nic_lock(struct iwx_softc *sc);
    void  iwx_bz_port_nic_unlock(struct iwx_softc *sc);
    void  iwx_bz_port_enable_fwload_interrupt(struct iwx_softc *sc);
    void  iwx_bz_restore_boot_interrupts(struct iwx_softc *sc);
    void  iwx_bz_port_ict_reset(struct iwx_softc *sc);
    int  iwx_bz_port_apm_init(struct iwx_softc *sc);
    int  iwx_bz_port_init_msix_hw(struct iwx_softc *sc);
    int  iwx_bz_config_msi(struct iwx_softc *sc, uint32_t *before, uint32_t *after);
    int  iwx_bz_port_conf_msix_hw(struct iwx_softc *sc, int stopped);
    int  iwx_bz_port_start_hw(struct iwx_softc *sc);
    void  iwx_bz_port_nic_config(struct iwx_softc *sc);
    int  iwx_bz_port_nic_rx_init(struct iwx_softc *sc);
    int  iwx_bz_port_nic_init(struct iwx_softc *sc);
    int  iwx_bz_port_schedule_protect_session(struct iwx_softc *sc, struct iwx_node *in,                     uint32_t duration);
    int  iwx_bz_port_cancel_session_protection(struct iwx_softc *sc, struct iwx_node *in);
    void  iwx_bz_port_setup_he_rates(struct iwx_softc *sc);
    int  iwx_bz_port_sta_rx_agg(struct iwx_softc *sc, struct ieee80211_node *ni, uint8_t tid,                uint16_t ssn, uint16_t winsize, int timeout_val, int start);
    static void  iwx_bz_port_mac_ctxt_task(void *arg);
    static void  iwx_bz_port_chan_ctxt_task(void *arg);
    static void  iwx_bz_port_ba_task(void *arg);
    int  iwx_bz_port_set_mac_addr_from_csr(struct iwx_softc *sc, struct iwx_nvm_data *data);
    int  iwx_bz_port_nvm_get(struct iwx_softc *sc);
    int  iwx_gate_sleep(struct iwx_softc *sc, void *event, uint32_t *budget_ms, int wait);
    int  iwx_wait_notification(struct iwx_softc *sc, int *value, int bits, uint32_t milliseconds);
    int  iwx_bz_poll_msix_causes(struct iwx_softc *sc);
    int  iwx_wait_alive_poll(struct iwx_softc *sc, int *value, int bits, uint32_t milliseconds);
    int  iwx_bz_port_load_firmware(struct iwx_softc *sc);
    int  iwx_bz_port_start_fw(struct iwx_softc *sc);
    int  iwx_bz_port_load_ucode_wait_alive(struct iwx_softc *sc);
    int  iwx_bz_port_run_init_mvm_ucode(struct iwx_softc *sc, int readnvm);
    int  iwx_bz_port_oldsn_workaround(struct iwx_softc *sc, struct ieee80211_node *ni, int tid,     struct iwx_reorder_buffer *buffer, uint32_t reorder_data, uint32_t gp2);
    void  iwx_bz_port_rx_mpdu_mq(struct iwx_softc *sc, mbuf_t m, void *pktdata,                size_t maxlen, struct mbuf_list *ml);
    void  iwx_bz_port_rx_tx_cmd_single(struct iwx_softc *sc, struct iwx_rx_packet *pkt,                      struct iwx_tx_data *txd);
    void  iwx_bz_port_clear_oactive(struct iwx_softc *sc, struct iwx_tx_ring *ring);
    int  iwx_send_rlc_config(struct iwx_softc *sc, struct iwx_phy_ctxt *ctxt,                     uint32_t rx_chain_info);
    int  iwx_bz_port_phy_ctxt_cmd_v3(struct iwx_softc *sc, struct iwx_phy_ctxt *ctxt,     uint8_t chains_static, uint8_t chains_dynamic, uint32_t action,     uint32_t apply_time);
    int  iwx_bz_port_phy_ctxt_cmd(struct iwx_softc *sc, struct iwx_phy_ctxt *ctxt,                  uint8_t chains_static, uint8_t chains_dynamic, uint32_t action,                  uint32_t apply_time);
    const struct iwx_rate * iwx_bz_port_tx_fill_cmd(struct iwx_softc *sc, struct iwx_node *in,                 struct ieee80211_frame *wh, uint32_t *flags, uint32_t *rate_n_flags);
    void  iwx_bz_port_tx_update_byte_tbl(struct iwx_softc *sc, struct iwx_tx_ring *txq, int idx, uint16_t byte_cnt,                        uint16_t num_tbs);
    int  iwx_bz_port_flush_sta_tids(struct iwx_softc *sc, int sta_id, uint16_t tids);
    int  iwx_bz_port_flush_sta(struct iwx_softc *sc, struct iwx_node *in);
    int  iwx_bz_port_add_sta_cmd(struct iwx_softc *sc, struct iwx_node *in, int update);
    int  iwx_bz_port_add_aux_sta(struct iwx_softc *sc);
    int  iwx_bz_port_rm_sta_cmd(struct iwx_softc *sc, struct iwx_node *in);
    uint8_t  iwx_bz_port_umac_scan_fill_channels(struct iwx_softc *sc,                             struct iwx_scan_channel_cfg_umac *chan, int n_ssids, int bgscan);
    int  iwx_bz_port_config_umac_scan(struct iwx_softc *sc);
    int  iwx_bz_port_umac_scan_size(struct iwx_softc *sc);
    int  iwx_bz_port_umac_scan(struct iwx_softc *sc, int bgscan);
    int  iwx_bz_port_umac_scan_v12(struct iwx_softc *sc, int bgscan);
    int  iwx_umac_scan_v14_and_above(struct iwx_softc *sc, int bgscan, uint8_t scan_ver);
    int  iwx_bz_port_scan(struct iwx_softc *sc);
    int  iwx_bz_port_scan_abort(struct iwx_softc *sc);
    int  iwx_bz_port_enable_mgmt_queue(struct iwx_softc *sc);
    uint16_t  iwx_bz_port_rs_fw_get_config_flags(struct iwx_softc *sc);
    int  iwx_bz_port_rs_init(struct iwx_softc *sc, struct iwx_node *in, bool update);
    void  iwx_bz_port_rs_update(struct iwx_softc *sc, struct iwx_tlc_update_notif *notif);
    int  iwx_bz_port_auth(struct iwx_softc *sc);
    int  iwx_bz_port_deauth(struct iwx_softc *sc);
    void  iwx_mld_probe(struct iwx_softc *sc, uint32_t step, int err);
    int  iwx_mld_mac_config_cmd(struct iwx_softc *sc, struct iwx_node *in,                        uint32_t action, int assoc);
    int  iwx_mld_link_config_cmd(struct iwx_softc *sc, struct iwx_node *in,                         uint32_t action, uint32_t modify_mask, int active);
    int  iwx_mld_sta_config_cmd(struct iwx_softc *sc, struct iwx_node *in, int assoc);
    int  iwx_mld_sta_remove_cmd(struct iwx_softc *sc);
    int  iwx_mld_disable_txq(struct iwx_softc *sc, int sta_id, int tid, bool *published = nullptr);
    int  iwx_mld_rm_sta(struct iwx_softc *sc, struct iwx_node *in);
    int  iwx_mld_auth(struct iwx_softc *sc, struct iwx_node *in);
    int  iwx_mld_deauth(struct iwx_softc *sc, struct iwx_node *in);
    int  iwx_wait_txq_empty(struct iwx_softc *sc, int qid);
    void  iwx_mld_send_leave(struct iwx_softc *sc, enum ieee80211_state ostate);
    int  iwx_mld_run(struct iwx_softc *sc, struct iwx_node *in);
    int  iwx_mld_run_stop(struct iwx_softc *sc, struct iwx_node *in);
    int  iwx_mld_sec_key_cmd(struct iwx_softc *sc, struct ieee80211_node *ni,                     struct ieee80211_key *k, uint32_t action);
    int  iwx_bz_port_run(struct iwx_softc *sc);
    int  iwx_bz_port_run_stop(struct iwx_softc *sc);
    static int  iwx_bz_port_set_key(struct ieee80211com *ic, struct ieee80211_node *ni,             struct ieee80211_key *k);
    static void  iwx_bz_port_delete_key(struct ieee80211com *ic, struct ieee80211_node *ni,                struct ieee80211_key *k);
    int  iwx_bz_port_media_change(struct _ifnet *ifp);
    void  iwx_bz_port_endscan(struct iwx_softc *sc);
    int  iwx_bz_port_send_soc_conf(struct iwx_softc *sc);
    int  iwx_bz_port_send_update_mcc_cmd(struct iwx_softc *sc, const char *alpha2, int notifiedSource = -1, bool enteringScan = false);
    int  iwx_bz_port_init_hw(struct iwx_softc *sc);
    int  iwx_read_error_table(struct iwx_softc *sc, uint32_t base, void *table,                      size_t size, bool supplied_by_tlv);
    void  iwx_bz_capture_error_tables(struct iwx_softc *sc);
    void  iwx_bz_port_nic_umac_error(struct iwx_softc *sc);
    void  iwx_nic_lmac_error(struct iwx_softc *sc);
    void  iwx_bz_port_nic_error(struct iwx_softc *sc);

};

#endif
