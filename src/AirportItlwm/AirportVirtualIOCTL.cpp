// Modified for BE200 AWDL support, 2026. Changes: git history and docs/PROVENANCE.md.
//
//  AirportVirtualIOCTL.cpp
//  AirportItlwm
//
//  Created by qcwap on 2020/9/4.
//  Copyright © 2020 钟先耀. All rights reserved.
//

#include "AirportItlwm.hpp"
#include "../itlwm/hal_iwx/AwdlTrafficRegistration.hpp"


// Observe the family boundary and the virtual callback independently.
#if defined(AIRPORT_TAHOE_LEGACY_ABI)
SInt32 AirportItlwm::apple80211_ioctl(IO80211Interface *sta, IO80211VirtualInterface *vif,
                                      ifnet_t net, unsigned long command, void *data)
{
    int number = 0;
    if (vif && data && (command == SIOCGA80211 || command == SIOCSA80211) &&
        vif->getInterfaceRole() == APPLE80211_VIF_AWDL)
        number = static_cast<apple80211req *>(data)->req_type;
    auto result = IO80211Controller::apple80211_ioctl(sta, vif, net, command, data);
    if (awdlRequestNumber(number)) withAwdlGate([&]() -> IOReturn {
        char label[80];
        snprintf(label, sizeof(label), "FAMILY_%s", virtualRequestName(number));
        // Family completion is distinct from driver dispatch.
        bootNote(command == SIOCGA80211 ? awdl::Boot::FamilyGet : awdl::Boot::FamilySet,number,result);
        traceAwdl(label, command == SIOCGA80211 ? "get" : "set", result);
        return kIOReturnSuccess;
    });
    return result;
}
#endif

const char *AirportItlwm::virtualRequestName(int number)
{
    switch (number) {
        case APPLE80211_IOC_AWDL_CCA: return "AWDL_CCA";
        case APPLE80211_IOC_AWDL_SIDECAR_STATISTICS: return "AWDL_SIDECAR_STATISTICS";
        case APPLE80211_IOC_AWDL_CAPABILITIES: return "AWDL_CAPABILITIES";
        case APPLE80211_IOC_AWDL_SIDECAR_DIAGNOSTICS: return "AWDL_SIDECAR_DIAGNOSTICS";
        default: return unsigned(number) < ARRAY_SIZE(IOCTL_NAMES) ? IOCTL_NAMES[number] : "UNKNOWN";
    }
}

bool AirportItlwm::awdlRequestNumber(int number)
{
    return strncmp(virtualRequestName(number), "AWDL_", 5) == 0 ||
           number == APPLE80211_IOC_PEER_CACHE_MAXIMUM_SIZE || number == APPLE80211_IOC_PEER_CACHE_CONTROL;
}

// AwdlTrafficRegistration.hpp reads the request by the older form's offsets.
static_assert(offsetof(apple80211_awdl_peer_traffic_registration, version) == awdl_traffic::versionAt &&
              offsetof(apple80211_awdl_peer_traffic_registration, name_len) == awdl_traffic::nameLengthAt &&
              offsetof(apple80211_awdl_peer_traffic_registration, name) == awdl_traffic::nameAt &&
              sizeof(apple80211_awdl_peer_traffic_registration::name) == awdl_traffic::nameRoom &&
              offsetof(apple80211_awdl_peer_traffic_registration, active) == awdl_traffic::beginAt &&
              sizeof(apple80211_awdl_peer_traffic_registration) <= awdl_traffic::requestOctets,
              "the request for real-time traffic has another form than AwdlTrafficRegistration.hpp reads");

/* The requests of the AWDL interface. After the dispatch this function is a list of
 * what the driver notes for a request, one block per request number, and dispatchVirtual
 * below is the table of the requests. Both are flat on purpose: a request seen in the
 * log is found here by its number or name. */
SInt32 AirportItlwm::
apple80211VirtualRequest(UInt request_type, int request_number, IO80211VirtualInterface *interface, void *data)
{
    if (!interface) return kIOReturnBadArgument;
    // The family's services ask the AWDL interface for its low-latency companion.
    if (request_number == awdl_llw::companionRequest && request_type == SIOCSA80211 &&
        interface->getInterfaceRole() == APPLE80211_VIF_AWDL)
        return lowLatencyRequest(data);
    if (interface->getInterfaceRole() != APPLE80211_VIF_AWDL) {
        if (awdlRequestNumber(request_number)) {
            withAwdlGate([&]() -> IOReturn {
                char label[80];
                snprintf(label, sizeof(label), "OTHER_VIF_%s", virtualRequestName(request_number));
                traceAwdl(label, request_type == SIOCGA80211 ? "get" : "set", kIOReturnUnsupported);
                return kIOReturnSuccess;
            });
            return kIOReturnUnsupported;
        }
        const SInt32 answer = dispatchVirtual(request_type, request_number, interface, data);
        // What the family's services ask of the low-latency interface itself.
        if (interface == fLlwInterface) noteLowLatencyRequest(request_number, request_type == SIOCSA80211, answer);
        return answer;
    }
    return withAwdlGate([&]() -> IOReturn {
        const char *name = virtualRequestName(request_number);
        char unknown[32];
        if (strcmp(name, "UNKNOWN") == 0) {
            snprintf(unknown, sizeof(unknown), "UNKNOWN(%d)", request_number);
            name = unknown;
        }
        IOReturn result = kIOReturnNotReady;
        // Account at terminal dispatch for both native and external requests.
        bool record = false;
        bool set = request_type == SIOCSA80211;
        // A sleeping native SET cannot answer a 41 posted after entry.
        uint64_t replyEntryNs = 0;
        uint64_t entryArm = 0; // A 151 belongs to the arm that entered its setter.
        uint32_t entryRelockRevision = 0;
        uint64_t entryWithdrawal = 0; // Fence descriptors crossing or nested in 46.
        uint64_t entrySyncEpoch = 0; // Fence 151 across reentrant SET 117.
        uint64_t entryGeneration = 0; // Discard retired election callbacks
        // Observe the native descriptor before its original answer.
        if (set && data && peerHal)
            peerHal->withPeer([&](awdl_peer::Input &p) {
                entrySyncEpoch = p.syncEpoch;
                entryGeneration = p.generation;
                entryRelockRevision = p.relock.revision;
                entryArm = p.liveServiceArm();
                // Order native contact against the actual close, including re-entry.
                if (request_number == 117 || request_number == 134 || request_number == 151)
                    absolutetime_to_nanoseconds(mach_absolute_time(),&replyEntryNs);
                // A newer SET, even in flight or refused, supersedes the earlier witness.
                if (request_number == 151 && interface == fAWDLInterface)
                    p.enter151(replyEntryNs);
                if (!p.report.postingWithdrawal) entryWithdrawal = p.report.evidence.withdrawals;
                p.sets.observe(request_number, data);
                if (!p.started) p.preDeliverySets.observe(request_number, data);
            });
        // Compare 225 against the current direct lock at acceptance.
        // Count native SET layouts before the normal demand/policy answer.
        if (set && peerHal && (request_number == 225 || request_number == 229))
            peerHal->withPeer([&](auto &p) {
                if (request_number == 229) p.miCensus.advertiser(data != nullptr);
                else {
                    const auto *identity = interface == constructingAwdl || interface == fAWDLInterface ?
                        static_cast<LifecycleAwdlInterface *>(interface)->requestedAddress.octet : nullptr;
                    p.miCensus.observe(awdl_mif::Descriptor(data),identity);
                }
            });
        // A request on the AWDL interface shows a running family. The station and Skywalk
        // paths reach the same policy with the same request numbers and say nothing about it.
        if (peerHal && interface->getInterfaceRole() == APPLE80211_VIF_AWDL) {
            uint64_t now = 0;
            absolutetime_to_nanoseconds(mach_absolute_time(),&now);
            peerHal->withPeer([&](auto &p) { p.noteAwdlRequest(now); });
        }
        // The one SET of 143 that is accepted: it names the peer the family set up for
        // real-time traffic (AwdlRealTimePeer.hpp). The policy below refuses it like every
        // 143; the answer is changed after it, so that the request is counted as before.
        // The same for the one SET of 149 that is accepted: the frame for that peer, while
        // the driver transmits.
        bool realTimeEntry = false, realTimeLive = false;
        if (set && data && peerHal && interface->getInterfaceRole() == APPLE80211_VIF_AWDL &&
            (request_number == APPLE80211_IOC_PEER_CACHE_CONTROL || request_number == APPLE80211_IOC_AWDL_OOB_REQUEST))
            peerHal->withPeer([&](awdl_peer::Input &p) {
                realTimeLive = peerHal->activeTx.live && p.txTrial && !p.txPaused && !p.demandTrip &&
                    p.reason == awdl_peer::Armed && interface == fAWDLInterface;
                realTimeEntry = p.realTime.accepts(request_number, data, realTimeLive);
            });
        if (peerDeny(request_number, set, record) ||
            (set && request_number == 225 && peerHal && awdl_shadow::reject225))
        {
            result = kIOReturnError;
            if (realTimeEntry && awdl::acceptsRequest(awdlState, awdlStopping, interface, constructingAwdl, fAWDLInterface))
                result = kIOReturnSuccess;
            if (set && request_number == 225 && peerHal)
                peerHal->withPeer([&](auto &p) {
                    const bool live = p.txTrial && !awdlStopping && interface == fAWDLInterface;
                    uint64_t now = 0;
                    if (live) absolutetime_to_nanoseconds(mach_absolute_time(),&now);
                    const bool paused = p.txPaused || p.demandTrip || p.reason != awdl_peer::Armed;
                    // Use the same projected 151 revision as the private PSF.
                    if (p.acceptMi(awdl_mif::Descriptor(data),live,paused,now))
                        result = kIOReturnSuccess;
                });
        }
        else if (awdl::acceptsRequest(awdlState, awdlStopping, interface, constructingAwdl, fAWDLInterface)) {
#ifdef AIRPORT_TAHOE_LEGACY_ABI
            if (request_type == SIOCGA80211 && request_number == APPLE80211_IOC_CHANNELS_INFO && peerHal) {
                // Role 6 on the matched Tahoe family supplies a 0x1a9c-byte
                // kernel reply for 207, including the external bounded-copy wrapper.
                result = kIOReturnNotReady;
                peerHal->withPeer([&](awdl_peer::Input &) {
                    auto &profile = peerHal->awdlChannels;
                    // Evaluate concurrent rows at every actual family query.
                    result = profile.reply(data, sizeof(awdl_channels::Reply), peerHal->awdlStationPrimary()) ? kIOReturnSuccess : kIOReturnBadArgument;
                });
            } else
#endif
                result = data ? dispatchVirtual(request_type, request_number, interface, data) : kIOReturnBadArgument;
        }
        if (peerHal && set && result == kIOReturnSuccess && interface == fAWDLInterface &&
            (request_number == 125 || request_number == 134))
            peerHal->withPeer([&](awdl_peer::Input &p) {
                if (request_number == 125) memcpy(p.configBssid,awdlBSSID,6);
                ++p.txRevision;
            });
        auto currentFollowerSet = [&](const awdl_peer::Input &p) {
            return entryWithdrawal && entryWithdrawal == p.report.evidence.withdrawals &&
                p.report.evidence.withdrawn && !p.report.postingWithdrawal && rxSyncConfirmed &&
                entryGeneration == p.generation && p.report.lifetime == p.generation &&
                entrySyncEpoch && entrySyncEpoch == p.syncEpoch && peerHal->rxLifetime() &&
                p.report.window.generation == unsigned(peerHal->privateRx.generation);
        };
        // Observe only accepted role descriptors after family dispatch.
        if (peerHal && set && request_number == 134 && interface == fAWDLInterface && result == kIOReturnSuccess) {
            peerHal->withPeer([&](awdl_peer::Input &p) {
                if (data && entryGeneration == p.generation && entrySyncEpoch == p.syncEpoch &&
                    !p.report.postingWithdrawal && entryWithdrawal == p.report.evidence.withdrawals) {
                    uint64_t now;
                    absolutetime_to_nanoseconds(mach_absolute_time(),&now);
                    p.acceptedRole(static_cast<const uint8_t *>(data),now,replyEntryNs);
                }
                if (currentFollowerSet(p))
                    p.report.freshRole = awdl_shadow::accept134(static_cast<const uint8_t *>(data), 24, p.report.root, true);
            });
            observeReportRole(data, entryGeneration);
        }
        // Record the response without servicing the report in SET 117.
        if (peerHal && set && request_number == 117 && interface == fAWDLInterface &&
            result == kIOReturnSuccess)
            peerHal->withPeer([&](awdl_peer::Input &p) {
                // Retain the actual accepted request independently of post-46 manager flags.
                p.syncRequested = awdlSyncEnable;
                uint64_t now = 0;
                absolutetime_to_nanoseconds(mach_absolute_time(), &now);
                p.acceptedSyncSet(now,replyEntryNs);
                // Time only a real accepted enable on the current VIF.
                if (awdlSyncEnable) p.report.nativeEnable(now);
                if (!awdlSyncEnable) p.disableNative(); // A family disable ends passive eligibility.
                p.report.config(117, static_cast<const uint8_t *>(data), p.report.announced && !awdlSyncEnable, now);
            });
        if (peerHal && request_type == SIOCGA80211 && request_number == APPLE80211_IOC_CHANNELS_INFO &&
            result != kIOReturnSuccess)
            peerHal->withPeer([&](awdl_peer::Input &) { peerHal->awdlChannels.last207.clear(result); });
        // Note when the family reads the two capability replies of the AWDL interface:
        // HT_CAPABILITY is request 154, VHT_CAPABILITY is 214.
        if (peerHal && request_type == SIOCGA80211 && result == kIOReturnSuccess && interface == fAWDLInterface &&
            (request_number == 154 || request_number == 214))
            peerHal->withPeer([&](awdl_peer::Input &p) {
                uint64_t now = 0;
                absolutetime_to_nanoseconds(mach_absolute_time(), &now);
                p.capabilityRequests.note(request_number == 154 ?
                    awdl_cap::Requests::HtReply : awdl_cap::Requests::VhtReply, now);
            });
        if (peerHal && set && result == kIOReturnSuccess &&
            (request_number == 116 || request_number == 129 || request_number == 136))
            peerHal->withPeer([&](awdl_peer::Input &p) {
                uint64_t now = 0;
                absolutetime_to_nanoseconds(mach_absolute_time(), &now);
                auto *vif = static_cast<LifecycleAwdlInterface *>(interface);
                if (request_number == 129) vif->hasReportPlan = true;
                if (request_number == 136) vif->hasReportPresence = true;
                p.acceptedConfig(request_number, data, now); // Also rechecks the pending shadow grant.
                // Family role, metrics and traffic at each SET 116/129.
                if (p.txTrial && interface == fAWDLInterface && (request_number == 116 || request_number == 129))
                    p.observeFamilySet(request_number, data,
                                       static_cast<LifecycleAwdlInterface *>(interface)->requestedAddress.octet, now);
            });
        // The family's election RSSI thresholds are observed, never answered differently.
        // Only the AWDL interface's accepted request counts. The request is a fixed
        // structure with no length of its own; the decoder checks its version word.
        if (peerHal && set && result == kIOReturnSuccess && data && request_number == 135 &&
            interface == fAWDLInterface)
            peerHal->withPeer([&](awdl_peer::Input &p) {
                p.air.observeRssiThresholds(static_cast<const uint8_t *>(data));
            });
        // Inspect borrowed TLVs only during successful template SETs.
        if (peerHal && set && result == kIOReturnSuccess &&
            (request_number == 151
             )) {
            auto *vif = static_cast<LifecycleAwdlInterface *>(interface);
            // Compare this accepted borrowed template in the same lock epoch.
            const bool sync = reportSyncConsistent(vif);
            peerHal->withPeer([&](awdl_peer::Input &p) {
                // The request is stored only if it still belongs to the state it entered in.
                // The peer input decides, and marks a sync template that is dropped here.
                awdl_peer::Input::TemplateEntry entry{};
                entry.request = request_number;
                entry.generation = entryGeneration;
                entry.syncEpoch = entrySyncEpoch;
                entry.awdlInterface = vif == fAWDLInterface;
                entry.relockRevision = entryRelockRevision;
                entry.arm = entryArm;
                entry.withdrawals = entryWithdrawal;
                if (!p.admitEnteredTemplate(entry)) return;
                if (request_number == 151)
                    p.templateEpoch = vif == fAWDLInterface && rxSyncConfirmed ? entrySyncEpoch : 0;
                const auto match = p.templates.observe(request_number, data, vif->requestedAddress.octet, p.report.root);
                if (request_number == 151 && vif == fAWDLInterface) {
                    uint64_t now;
                    absolutetime_to_nanoseconds(mach_absolute_time(), &now);
                    // Inspect only the accepted copy belonging to this VIF.
                    // Date the native election at its accepted SET.
                    p.store151(static_cast<const uint8_t *>(syncFrameTemplate),syncFrameTemplateLength,now,replyEntryNs);
                    if (p.txTrial) {
                        p.air.family(p.mi.election151(p.current151()),vif->requestedAddress.octet);
                        // Follow the family's own election in this accepted template.
                        p.observeFamilyElection(now);
                        return;
                    }
                    if (p.report.switchNs && p.templateEpoch == p.report.switchEpoch) {
                        const auto &t = p.templates.summary[0];
                        p.report.successor151 = !p.report.outstanding && t.lastValid && t.hasElection &&
                            match.root && match.parent && !t.topIsLocal && t.hops == 1 && match.metric;
                        if (t.lastValid && t.hops == 2) ++p.report.switches.relayRefused;
                    }
                    // Store151 also fences a newly self-elected report.
                    if (!p.txTrial)
                        p.census.observe(static_cast<const uint8_t *>(syncFrameTemplate),
                                         syncFrameTemplateLength,vif->requestedAddress.octet);
                    // Save only identity comparisons from the last borrowed 151.
                    p.report.last151NamesRoot = match.root && match.parent;
                    if (currentFollowerSet(p)) p.report.followerTopology(p.templates.summary[0], match);
                    else p.report.freshTopology = false;
                    p.report.topology(p.templates.summary[0], match, vif == reportVif && p.follows() &&
                        peerHal->rxLifetime() && p.report.window.generation == unsigned(peerHal->privateRx.generation), sync, now);
                }
            });
        }
        if (peerHal && peerHal->activeTx.live && set && (request_number == 134 || request_number == 151))
            peerHal->updateArmMode();
        if (record) peerResult(request_number, set, result == kIOReturnSuccess);
        // Real-time traffic to a peer is accepted and not served yet. The journal says what
        // was asked, or shows the form of a request it could not read.
        if (peerHal && set && data && request_number == APPLE80211_IOC_AWDL_PEER_TRAFFIC_REGISTRATION) {
            using diagnostics::Journal;
            const awdl_traffic::Asked asked = awdl_traffic::read(data);
            const uint64_t answer = result == kIOReturnSuccess ? 0 : awdl_traffic::notAccepted;
            peerHal->diagnosticsNote(Journal::RealTimeTrafficAsked, asked.what + answer, asked.service);
            if (asked.what == awdl_traffic::Asked::FormNotRead) {
                const awdl_traffic::Form picture = awdl_traffic::form(data);
                peerHal->diagnosticsNote(Journal::RealTimeTrafficForm, picture.firstWords, picture.laterWords);
            }
        }
        // What the family asks of the driver while it sets a peer up for real-time traffic
        // (AwdlRealTimePeer.hpp). An accepted entry is told to the family on the owner
        // tick; while one is owed, every SET asks for the tick again.
        if (peerHal && set && data && interface->getInterfaceRole() == APPLE80211_VIF_AWDL) {
            awdl_realtime::Note note, picture;
            bool owed = false, waits = false, windows = false;
            uint64_t now = 0;
            absolutetime_to_nanoseconds(mach_absolute_time(), &now);
            peerHal->withPeer([&](awdl_peer::Input &p) {
                note = p.realTime.answered(request_number, data, result == kIOReturnSuccess, now, realTimeLive);
                if (request_number == awdl_realtime::sendAtOnce) picture = p.realTime.startPicture(data, now);
                owed = p.realTime.owed != 0;
                waits = p.realTime.start.state != awdl_realtime::Start::None;
                windows = p.realTime.windowsWanted(now);
                // The low-latency interface's neighbour answer gives this address.
                if ((p.realTime.held || p.realTime.named) && awdl_realtime::Setup::anyPeer(p.realTime.peer))
                    keepLowLatencyPeer(p.realTime.peer);
            });
            if (note.kept) peerHal->diagnosticsNote(diagnostics::Journal::RealTimeSetupAsked, note.first, note.second);
            if (picture.kept) peerHal->diagnosticsNote(diagnostics::Journal::RealTimeSetupAsked, picture.first, picture.second);
            // So do windows that are wanted for the peer: the report plans the next one.
            if (owed || windows) awdl_peer::wakePeer(*peerHal, now, 1000);
            // A frame that waits is looked after again when its time is over.
            else if (waits) awdl_peer::wakePeer(*peerHal, now, unsigned(awdl_realtime::startNs / 1000));
        }
        if (!awdlBoot.enabled || request_number == APPLE80211_IOC_AWDL_SYNC_ENABLED) {
            uint64_t value = 0;
            if (!result && data && !set) {
                switch (request_number) {
                    case APPLE80211_IOC_CARD_CAPABILITIES:
                        memcpy(&value,static_cast<apple80211_capability_data *>(data)->capabilities,sizeof(value));
                        break;
                    case APPLE80211_IOC_AWDL_CAPABILITIES: value = static_cast<apple80211_awdl_cap *>(data)->cap; break;
                    case APPLE80211_IOC_STATE: value = static_cast<apple80211_state_data *>(data)->state; break;
                    case APPLE80211_IOC_POWER: value = static_cast<apple80211_power_data *>(data)->power_state[0]; break;
                    case APPLE80211_IOC_SUPPORTED_CHANNELS: value = static_cast<apple80211_sup_channel_data *>(data)->num_channels; break;
                    case APPLE80211_IOC_CHANNELS_INFO: value = static_cast<awdl_channels::Reply *>(data)->count; break;
                    case APPLE80211_IOC_AWDL_SYNC_STATE: value = static_cast<apple80211_awdl_sync_state *>(data)->state; break;
                    case APPLE80211_IOC_AWDL_SYNC_ENABLED: value = static_cast<apple80211_awdl_sync_enabled *>(data)->enabled; break;
                }
            }
            if (!result && set && request_number == APPLE80211_IOC_AWDL_SYNC_ENABLED)
                value = interface == fAWDLInterface ? unsigned(awdlSyncEnable) : 2;
            bootNote(set ? awdl::Boot::Set : awdl::Boot::Get,request_number,result,value);
        }
        // Only a successful SET on the attached role-6 VIF arms reception.
        if (result == kIOReturnSuccess && request_type == SIOCSA80211 &&
            request_number == APPLE80211_IOC_AWDL_SYNC_ENABLED && interface == fAWDLInterface) {
            rxSyncConfirmed = awdlSyncEnable;
            updateRxWanted(rxSyncConfirmed ? 1 : 0); // Count repeated successful SETs too.
        }
        if (interface == constructingAwdl && !constructingAwdl->sawInitCapabilities &&
            request_type == SIOCGA80211 && request_number == APPLE80211_IOC_CARD_CAPABILITIES) {
            constructingAwdl->sawInitCapabilities = true;
            constructingAwdl->initCapabilities = result;
        }
        traceAwdl(name, request_type == SIOCGA80211 ? "get" :
                  request_type == SIOCSA80211 ? "set" : "other", result);
        return result;
    });
}

SInt32 AirportItlwm::dispatchVirtual(UInt request_type, int request_number,
                                     IO80211VirtualInterface *interface, void *data)
{
    if (request_type != SIOCGA80211 && request_type != SIOCSA80211)
        return kIOReturnError;
    IOReturn ret = kIOReturnError;
    // Never answer peer queries with infrastructure BSS data.
    if (interface->getInterfaceRole() == APPLE80211_VIF_AWDL &&
        (request_number == APPLE80211_IOC_RSSI || request_number == APPLE80211_IOC_RATE)) {
        if (request_type != SIOCGA80211) return kIOReturnUnsupported;
        if (!peerHal || !data || interface != fAWDLInterface) return kIOReturnNotReady;
        ret = kIOReturnNotReady;
        peerHal->withPeer([&](auto &p) {
            uint64_t now;
            absolutetime_to_nanoseconds(mach_absolute_time(),&now);
            auto &path = peerHal->nanPath;
            const bool rssi = request_number == APPLE80211_IOC_RSSI;
            ++(rssi ? path.rssiGets : path.rateGets);
            const auto *peer = p.dataPeers.observed(peerHal->nanPeerAddress,p.generation);
            if (!p.txTrial || !peer || peer->token != path.signal.token) return;
            if (rssi) {
                const auto energy = path.signal.rssi(now);
                if (!energy) return;
                auto &rd = *static_cast<apple80211_rssi_data *>(data);
                rd = {};
                rd.version = APPLE80211_VERSION;
                rd.num_radios = 1;
                rd.rssi_unit = APPLE80211_UNIT_DBM;
                rd.rssi[0] = rd.aggregate_rssi = -int(energy);
            } else {
                const auto rate = path.signal.mbps(now);
                if (!rate) return;
                auto &rd = *static_cast<apple80211_rate_data *>(data);
                rd = {};
                rd.version = APPLE80211_VERSION;
                rd.num_radios = 1;
                rd.rate[0] = rate;
            }
            ret = kIOReturnSuccess;
        });
        return ret;
    }
    switch (request_number) {
        case APPLE80211_IOC_CARD_CAPABILITIES:
#ifdef AIRPORT_TAHOE_LEGACY_ABI
            // The family init caller reserves a version word and 12 capability bytes.
            static_assert(sizeof(apple80211_capability_data) == 16, "Tahoe family init reply size");
#endif
            IOCTL_GET(request_type, CARD_CAPABILITIES, apple80211_capability_data);
            break;
        case APPLE80211_IOC_POWER:
            IOCTL_GET(request_type, POWER, apple80211_power_data);
            break;
        case APPLE80211_IOC_SUPPORTED_CHANNELS:
            IOCTL_GET(request_type, SUPPORTED_CHANNELS, apple80211_sup_channel_data);
            break;
        case APPLE80211_IOC_DRIVER_VERSION:
            IOCTL_GET(request_type, DRIVER_VERSION, apple80211_version_data);
            break;
        case APPLE80211_IOC_OP_MODE:
            IOCTL_GET(request_type, OP_MODE, apple80211_opmode_data);
            break;
        case APPLE80211_IOC_PHY_MODE:
            IOCTL_GET(request_type, PHY_MODE, apple80211_phymode_data);
            break;
        case APPLE80211_IOC_RSSI:
            IOCTL_GET(request_type, RSSI, apple80211_rssi_data);
            break;
        case APPLE80211_IOC_STATE:
            IOCTL_GET(request_type, STATE, apple80211_state_data);
            break;
        case APPLE80211_IOC_BSSID:
            if (request_type == SIOCSA80211 && interface->getInterfaceRole() == APPLE80211_VIF_AWDL)
                return kIOReturnSuccess; // Original setter only logged the address.
            IOCTL(request_type, BSSID, apple80211_bssid_data);
            break;
        case APPLE80211_IOC_RATE:
            IOCTL_GET(request_type, RATE, apple80211_rate_data);
            break;
        case APPLE80211_IOC_CHANNEL:
            IOCTL(request_type, CHANNEL, apple80211_channel_data);
            break;
        case APPLE80211_IOC_AUTH_TYPE:
            IOCTL(request_type, AUTH_TYPE, apple80211_authtype_data);
            break;
        case APPLE80211_IOC_ROAM_PROFILE:
            IOCTL(request_type, ROAM_PROFILE, apple80211_roam_profile_band_data);
            break;
        case APPLE80211_IOC_SSID:
            IOCTL(request_type, SSID, apple80211_ssid_data);
            break;
        case APPLE80211_IOC_AWDL_PEER_TRAFFIC_REGISTRATION:
            IOCTL(request_type, AWDL_PEER_TRAFFIC_REGISTRATION, apple80211_awdl_peer_traffic_registration);
            break;
        case APPLE80211_IOC_AWDL_SYNC_ENABLED:
            IOCTL(request_type, SYNC_ENABLED, apple80211_awdl_sync_enabled);
            break;
        case APPLE80211_IOC_AWDL_SYNC_FRAME_TEMPLATE:
            IOCTL(request_type, SYNC_FRAME_TEMPLATE, apple80211_awdl_sync_frame_template);
            break;
        case APPLE80211_IOC_HT_CAPABILITY:
            IOCTL_GET(request_type, AWDL_HT_CAPABILITY, apple80211_ht_capability);
            break;
        case APPLE80211_IOC_VHT_CAPABILITY:
            IOCTL_GET(request_type, AWDL_VHT_CAPABILITY, apple80211_vht_capability);
            break;
        case APPLE80211_IOC_AWDL_ELECTION_METRIC:
            IOCTL(request_type, AWDL_ELECTION_METRIC, apple80211_awdl_election_metric);
            break;
        case APPLE80211_IOC_AWDL_BSSID:
            IOCTL(request_type, AWDL_BSSID, apple80211_awdl_bssid);
            break;
        case APPLE80211_IOC_CHANNELS_INFO:
            IOCTL_GET(request_type, CHANNELS_INFO, apple80211_channels_info);
            break;
        case APPLE80211_IOC_PEER_CACHE_MAXIMUM_SIZE:
            IOCTL(request_type, PEER_CACHE_MAXIMUM_SIZE, apple80211_peer_cache_maximum_size);
            break;
        case APPLE80211_IOC_AWDL_ELECTION_ID:
            IOCTL(request_type, AWDL_ELECTION_ID, apple80211_awdl_election_id);            
            break;
        case APPLE80211_IOC_AWDL_MASTER_CHANNEL:
            IOCTL(request_type, AWDL_MASTER_CHANNEL, apple80211_awdl_master_channel);
            break;
        case APPLE80211_IOC_AWDL_SECONDARY_MASTER_CHANNEL:
            IOCTL(request_type, AWDL_SECONDARY_MASTER_CHANNEL, apple80211_awdl_secondary_master_channel);
            break;
        case APPLE80211_IOC_AWDL_MIN_RATE:
            IOCTL(request_type, AWDL_MIN_RATE, apple80211_awdl_min_rate);
            break;
        case APPLE80211_IOC_AWDL_ELECTION_RSSI_THRESHOLDS:
            IOCTL(request_type, AWDL_ELECTION_RSSI_THRESHOLDS, apple80211_awdl_election_rssi_thresholds);
            break;
        case APPLE80211_IOC_AWDL_SYNCHRONIZATION_CHANNEL_SEQUENCE:
            IOCTL(request_type, AWDL_SYNCHRONIZATION_CHANNEL_SEQUENCE, apple80211_awdl_sync_channel_sequence);
            break;
        case APPLE80211_IOC_AWDL_PRESENCE_MODE:
            IOCTL(request_type, AWDL_PRESENCE_MODE, apple80211_awdl_presence_mode);
            break;
        case APPLE80211_IOC_AWDL_EXTENSION_STATE_MACHINE_PARAMETERS:
            IOCTL(request_type, AWDL_EXTENSION_STATE_MACHINE_PARAMETERS, apple80211_awdl_extension_state_machine_parameter);
            break;
        case APPLE80211_IOC_AWDL_SYNC_STATE:
            IOCTL(request_type, AWDL_SYNC_STATE, apple80211_awdl_sync_state);
            break;
        case APPLE80211_IOC_AWDL_SYNC_PARAMS:
            IOCTL(request_type, AWDL_SYNC_PARAMS, apple80211_awdl_sync_params);
            break;
        case APPLE80211_IOC_AWDL_CAPABILITIES:
            IOCTL_GET(request_type, AWDL_CAPABILITIES, apple80211_awdl_cap);
            break;
        case APPLE80211_IOC_AWDL_AF_TX_MODE:
            IOCTL(request_type, AWDL_AF_TX_MODE, apple80211_awdl_af_tx_mode);
            break;
        case APPLE80211_IOC_AWDL_OOB_AUTO_REQUEST:
            IOCTL_SET(request_type, AWDL_OOB_AUTO_REQUEST, apple80211_awdl_oob_request);
            break;
        case APPLE80211_IOC_IE:
            IOCTL(request_type, IE, apple80211_ie_data);
            break;
        case APPLE80211_IOC_P2P_LISTEN:
            IOCTL_SET(request_type, P2P_LISTEN, apple80211_p2p_listen_data);
            break;
        case APPLE80211_IOC_P2P_SCAN:
            IOCTL_SET(request_type, P2P_SCAN, apple80211_scan_data);
            break;
        case APPLE80211_IOC_P2P_GO_CONF:
            IOCTL_SET(request_type, P2P_GO_CONF, apple80211_p2p_go_conf_data);
            break;
        default:
        unhandled:
            if (interface->getInterfaceRole() != APPLE80211_VIF_AWDL && !ml_at_interrupt_context())
                XYLog("%s Unhandled IOCTL %s (%d) %s\n", __FUNCTION__, IOCTL_NAMES[request_number >= ARRAY_SIZE(IOCTL_NAMES) ? 0: request_number],
                      request_number, request_type == SIOCGA80211 ? "get" : (request_type == SIOCSA80211 ? "set" : "other"));
            break;
    }
    
    return ret;
}

IOReturn AirportItlwm::
setAWDL_PEER_TRAFFIC_REGISTRATION(OSObject *object, struct apple80211_awdl_peer_traffic_registration *data)
{
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_PEER_TRAFFIC_REGISTRATION(OSObject *object, struct apple80211_awdl_peer_traffic_registration *)
{
    return fAWDLInterface ? 45 : 22;
}

IOReturn AirportItlwm::
setAWDL_ELECTION_METRIC(OSObject *object, struct apple80211_awdl_election_metric *data)
{
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_ELECTION_METRIC(OSObject *object, struct apple80211_awdl_election_metric *data)
{
    return kIOReturnError;
}

IOReturn AirportItlwm::
getSYNC_ENABLED(OSObject *object, struct apple80211_awdl_sync_enabled *data)
{
    data->version = APPLE80211_VERSION;
    // The legacy cache starts true. Only the attached VIF can have
    // accepted a sync request. Preserve the other virtual roles.
    data->enabled = object == fAWDLInterface || object == constructingAwdl ? rxSyncConfirmed : awdlSyncEnable;
    data->unk1 = 0;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setSYNC_ENABLED(OSObject *object, struct apple80211_awdl_sync_enabled *data)
{
    this->awdlSyncEnable = data->enabled;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getSYNC_FRAME_TEMPLATE(OSObject *object, struct apple80211_awdl_sync_frame_template *data)
{
    if (!syncFrameTemplate || !syncFrameTemplateLength)
        return kIOReturnError;
    const uint32_t capacity = data->payload_len;
    data->version = APPLE80211_VERSION;
    data->payload_len = syncFrameTemplateLength;
    if (!data->payload || capacity < syncFrameTemplateLength) return kIOReturnNoSpace;
    memcpy(data->payload, syncFrameTemplate, syncFrameTemplateLength);
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setSYNC_FRAME_TEMPLATE(OSObject *object, struct apple80211_awdl_sync_frame_template *data)
{
    if (!data->payload || !data->payload_len || data->payload_len > IEEE80211_MAX_LEN)
        return kIOReturnBadArgument;
    auto *replacement = static_cast<uint8_t *>(IOMalloc(data->payload_len));
    if (!replacement) return kIOReturnNoMemory;
    memcpy(replacement, data->payload, data->payload_len);
    if (syncFrameTemplate) IOFree(syncFrameTemplate, syncFrameTemplateLength);
    syncFrameTemplate = replacement;
    syncFrameTemplateLength = data->payload_len;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_HT_CAPABILITY(OSObject *object, struct apple80211_ht_capability *data)
{
    memset(data, 0, sizeof(*data));
    data->version = APPLE80211_VERSION;
    data->hc_id = IEEE80211_ELEMID_HTCAPS;
    // The family copies the capability word and the A-MPDU parameters into its TLV 7.
    // The MCS octets of that TLV come from the frame builder, so the set stays empty here.
    const auto reply = awdl_cap::ht();
    data->hc_cap = reply.cap;
    data->hc_param = reply.ampdu;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_VHT_CAPABILITY(OSObject *object, struct apple80211_vht_capability *data)
{
    memset(data, 0, sizeof(*data));
    data->version = APPLE80211_VERSION;
    // The family copies the fourteen octets after the version into its TLV 17: the element
    // header (191, length 12), the capability word, and the receive and transmit MCS maps,
    // each followed by a highest rate that stays zero.
    data->cap = 3263;
    const auto reply = awdl_cap::vht();
    data->unk1 = reply.cap;
    data->unk2 = reply.rxMap;
    data->unk4 = reply.txMap;

    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_BSSID(OSObject *object, struct apple80211_awdl_bssid *data)
{
    data->version = APPLE80211_VERSION;
    memcpy(data->bssid, awdlBSSID, 6);
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_BSSID(OSObject *object, struct apple80211_awdl_bssid *data)
{
    memcpy(awdlBSSID, data->bssid, 6);
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getCHANNELS_INFO(OSObject *object, struct apple80211_channels_info *data)
{
    struct ieee80211com *ic = fHalService->get80211Controller();
    memset(data, 0, sizeof(*data));
    data->version = APPLE80211_VERSION;
    for (int i = 0; i < IEEE80211_CHAN_MAX; i++) {
        struct ieee80211_channel *channel = &ic->ic_channels[i];
        if (channel->ic_freq != 0) {
            int chanNum = ieee80211_chan2ieee(ic, channel);
            data->chan_num[data->num_chan_specs] = chanNum;
            data->support_80Mhz[data->num_chan_specs] = IEEE80211_IS_CHAN_VHT80(channel);
            data->support_40Mhz[data->num_chan_specs] = IEEE80211_IS_CHAN_HT40(channel) || IEEE80211_IS_CHAN_VHT40(channel);
            data->num_chan_specs++;
            if (data->num_chan_specs >= APPLE80211_MAX_CHANNELS)
                break;
        }
    }
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_ELECTION_ID(OSObject *object, struct apple80211_awdl_election_id *data)
{
    data->version = APPLE80211_VERSION;
    data->election_id = awdlElectionId;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_ELECTION_ID(OSObject *object, struct apple80211_awdl_election_id *data)
{
    awdlElectionId = data->election_id;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getPEER_CACHE_MAXIMUM_SIZE(OSObject *object, struct apple80211_peer_cache_maximum_size *data)
{
    data->version = APPLE80211_VERSION;
    data->max_peers = 255;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setPEER_CACHE_MAXIMUM_SIZE(OSObject *object, struct apple80211_peer_cache_maximum_size *data)
{
    
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_MASTER_CHANNEL(OSObject *object, struct apple80211_awdl_master_channel *data)
{
    data->version = APPLE80211_VERSION;
    data->master_channel = awdlMasterChannel;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_MASTER_CHANNEL(OSObject *object, struct apple80211_awdl_master_channel *data)
{
    awdlMasterChannel = data->master_channel;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_SECONDARY_MASTER_CHANNEL(OSObject *object, struct apple80211_awdl_secondary_master_channel *data)
{
    data->version = APPLE80211_VERSION;
    data->secondary_master_channel = awdlSecondaryMasterChannel;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_SECONDARY_MASTER_CHANNEL(OSObject *object, struct apple80211_awdl_secondary_master_channel *data)
{
    awdlSecondaryMasterChannel = data->secondary_master_channel;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_MIN_RATE(OSObject *object, struct apple80211_awdl_min_rate *data)
{
    
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_MIN_RATE(OSObject *object, struct apple80211_awdl_min_rate *data)
{
    data->version = APPLE80211_VERSION;
    
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_ELECTION_RSSI_THRESHOLDS(OSObject *object, struct apple80211_awdl_election_rssi_thresholds *data)
{
    return kIOReturnError;
}

IOReturn AirportItlwm::
setAWDL_ELECTION_RSSI_THRESHOLDS(OSObject *object, struct apple80211_awdl_election_rssi_thresholds *data)
{
    
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_SYNCHRONIZATION_CHANNEL_SEQUENCE(OSObject *object, struct apple80211_awdl_sync_channel_sequence *data)
{
    data->version = APPLE80211_VERSION;
    
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_SYNCHRONIZATION_CHANNEL_SEQUENCE(OSObject *object, struct apple80211_awdl_sync_channel_sequence *data)
{
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_PRESENCE_MODE(OSObject *object, struct apple80211_awdl_presence_mode *data)
{
    data->version = APPLE80211_VERSION;
    data->mode = awdlPresenceMode;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_PRESENCE_MODE(OSObject *object, struct apple80211_awdl_presence_mode *data)
{
    awdlPresenceMode = data->mode;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_EXTENSION_STATE_MACHINE_PARAMETERS(OSObject *object, struct apple80211_awdl_extension_state_machine_parameter *data)
{
    data->version = APPLE80211_VERSION;
    
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_EXTENSION_STATE_MACHINE_PARAMETERS(OSObject *object, struct apple80211_awdl_extension_state_machine_parameter *data)
{
    
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_SYNC_STATE(OSObject *object, struct apple80211_awdl_sync_state *data)
{
    data->version = APPLE80211_VERSION;
    data->state = awdlSyncState;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_SYNC_STATE(OSObject *object, struct apple80211_awdl_sync_state *data)
{
    awdlSyncState = data->state;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_SYNC_PARAMS(OSObject *object, struct apple80211_awdl_sync_params *data)
{
    // The family adopts every timing word of a successful GET.
    if (peerHal) {
        const auto *vif = static_cast<const LifecycleAwdlInterface *>(object);
        if (!vif->hasSyncParams) return kIOReturnNotReady;
        *data = vif->acceptedSyncParams;
    }
    data->version = APPLE80211_VERSION;

    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_SYNC_PARAMS(OSObject *object, struct apple80211_awdl_sync_params *data)
{
    if (peerHal) {
        auto *vif = static_cast<LifecycleAwdlInterface *>(object);
        vif->acceptedSyncParams = *data;
        vif->hasSyncParams = true;
    }
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_CAPABILITIES(OSObject *object, struct apple80211_awdl_cap *data)
{
    data->version = APPLE80211_VERSION;
    data->cap = APPLE80211_AWDL_CAP_CCA_STATS;
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
getAWDL_AF_TX_MODE(OSObject *object, struct apple80211_awdl_af_tx_mode *data)
{
    data->version = APPLE80211_VERSION;

    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_AF_TX_MODE(OSObject *object, struct apple80211_awdl_af_tx_mode *data)
{

    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setAWDL_OOB_AUTO_REQUEST(OSObject *object, struct apple80211_awdl_oob_request *data)
{
    return kIOReturnSuccess;
}
