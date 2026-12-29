// Modified for BE200 AWDL support, 2026. Changes: git history and docs/PROVENANCE.md.
//
//  AirportAWDL.cpp
//  AirportItlwm
//
//  Created by qcwap on 2020/9/4.
//  Copyright © 2020 钟先耀. All rights reserved.
//

#include "AirportItlwm.hpp"
#include <sys/kern_event.h>
#include <net/kpi_interfacefilter.h>
#include <net/if_dl.h>
#include <net/if_var.h>
#include <netinet/in.h>
#include <net/net_kev.h>

// A link-layer node absence on this VIF is positive evidence from the family.
// No packet filter callback, private manager field, or firmware command runs on this path.
// Tahoe DLIL event payload: net interface identity followed by the IPv6 and link addresses.
// The build SDK exposes the component ABIs but omits the private kev_dl_node_absence typedef.
struct AwdlNodeAbsence {
    net_event_data link;
    sockaddr_in6 ipv6;
    sockaddr_dl address;
};
static void observePeerAbsence(ItlIwx &hal, LifecycleAwdlInterface &vif)
{
    auto net = vif.getIfnet();
    if (!net || vif.observingAbsence || ifnet_softc(net) != &vif) return;
    iff_filter filter{};
    filter.iff_cookie = &hal;
    filter.iff_name = "AirportItlwm.awdl.absence";
    filter.iff_event = [](void *cookie, ifnet_t interface, protocol_family_t, const kev_msg *message) {
        if (!message || message->vendor_code != KEV_VENDOR_APPLE || message->kev_class != KEV_NETWORK_CLASS ||
            message->kev_subclass != KEV_DL_SUBCLASS || message->event_code != KEV_DL_NODE_ABSENCE ||
            !message->dv[0].data_ptr || message->dv[0].data_length != sizeof(AwdlNodeAbsence)) return;
        const auto *event = static_cast<const AwdlNodeAbsence *>(message->dv[0].data_ptr);
        const auto &address = event->address;
        if (address.sdl_family != AF_LINK || address.sdl_alen != 6 || address.sdl_len > sizeof(address) ||
            offsetof(sockaddr_dl,sdl_data)+address.sdl_nlen+6 > address.sdl_len) return;
        const auto *ta = reinterpret_cast<const uint8_t *>(address.sdl_data)+address.sdl_nlen;
        static_cast<ItlIwx *>(cookie)->withPeer([&](auto &p) {
            if (p.familyIfnet == interface && p.txTrial) p.dataPeers.departed(ta,p.generation);
        });
    };
    // DLIL detaches its filters with the ifnet. This reference covers all outstanding callbacks.
    filter.iff_detached = [](void *cookie, ifnet_t) { static_cast<ItlIwx *>(cookie)->release(); };
    interface_filter_t handle{};
    hal.retain();
    if (iflt_attach(net,&filter,&handle)) { hal.release(); return; }
    vif.observingAbsence = true;
    hal.withPeer([&](auto &p) { p.familyIfnet = net; });
}

#include <net80211/ieee80211_priv.h>
#include <net80211/ieee80211_var.h>

IOReturn AirportItlwm::
getIE(OSObject *object, struct apple80211_ie_data *data)
{
    return kIOReturnError;
}

IOReturn AirportItlwm::
setIE(OSObject *object, struct apple80211_ie_data *data)
{
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setP2P_SCAN(OSObject *object, struct apple80211_scan_data *data)
{
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setP2P_LISTEN(OSObject *object, struct apple80211_p2p_listen_data *data)
{
    return kIOReturnSuccess;
}

IOReturn AirportItlwm::
setP2P_GO_CONF(OSObject *object, struct apple80211_p2p_go_conf_data *data)
{
    return kIOReturnSuccess;
}

OSDefineMetaClassAndStructors(LifecycleAwdlInterface, IO80211P2PInterface)

#ifdef AIRPORT_TAHOE_LEGACY_ABI
// The peer-manager dispatch and the VIF's gated queues use this
// same virtual slot. Keep the role identity even across attach and detach.
UInt32 LifecycleAwdlInterface::outputPacket(mbuf_t packet, void *)
{
    // A retiring sender cannot enqueue for its successor.
    if (peerOwner && (this != __atomic_load_n(&peerOwner->fAWDLInterface,__ATOMIC_ACQUIRE) || retiring)) {
        if (packet) mbuf_freem(packet);
        return kIOReturnOutputDropped;
    }
    if (peerOwner) {
        if (packet) peerOwner->peerOutput(awdl_peer::Vif);
        return peerOwner->outputFrom(awdl::OutputSource::Awdl, packet);
    }
    if (packet) mbuf_freem(packet);
    return kIOReturnOutputDropped;
}
#endif

// The low-latency interface (AwdlLowLatency.hpp).
OSDefineMetaClassAndStructors(LowLatencyInterface, IO80211P2PInterface)

// The family makes a peer manager for the AWDL role only and takes none for a failure of
// init. Like the family's own P2P roles this interface runs without one.
bool LowLatencyInterface::createPeerManager(ether_addr *, IO80211PeerManager **manager)
{
    if (manager) *manager = nullptr;
    return true;
}

// The family enters the interface's address as its unique identifier. The AWDL interface
// has that one already, so this interface gets its own (awdl_llw::uniqueId).
bool LowLatencyInterface::initIfnetEparams(ifnet_init_eparams *params)
{
    const bool ok = IO80211P2PInterface::initIfnetEparams(params);
    if (params) awdl_llw::enterUniqueId(params, stackId);
    return ok;
}

UInt32 LowLatencyInterface::outputPacket(mbuf_t packet, void *)
{
    auto *ctl = owner;
    if (!ctl || retiring || this != __atomic_load_n(&ctl->fLlwInterface, __ATOMIC_ACQUIRE)) {
        if (packet) mbuf_freem(packet);
        return kIOReturnOutputDropped;
    }
    return ctl->outputFromLowLatency(this, packet);
}

void LowLatencyInterface::detach(IOService *provider)
{
    auto *ctl = OSDynamicCast(AirportItlwm, provider);
    if (ctl) {
        ctl->withAwdlGate([&]() -> IOReturn {
            retiring = true;
            if (ctl->fLlwInterface == this) ctl->forgetLowLatency();
            return kIOReturnSuccess;
        });
        // Where the gate could not be taken the pointer is still not left behind.
        auto *expected = this;
        __atomic_compare_exchange_n(&ctl->fLlwInterface, &expected, static_cast<LowLatencyInterface *>(nullptr),
                                    false, __ATOMIC_RELEASE, __ATOMIC_RELAXED);
    }
    IO80211P2PInterface::detach(provider);
}

void LowLatencyInterface::free()
{
    auto *ctl = owner;
    owner = nullptr;
    IO80211P2PInterface::free();
    if (ctl) ctl->release();
}

#include "AirportLowLatencyNative.inc"

void AirportItlwm::publishLowLatency()
{
    auto &n = llwNotes;
    if (auto *native = fLlwNative) {
        n.nativeOffered = __atomic_load_n(&native->offered, __ATOMIC_RELAXED);
        n.enables = __atomic_load_n(&native->enables, __ATOMIC_RELAXED);
        n.disables = __atomic_load_n(&native->disables, __ATOMIC_RELAXED);
        n.up = __atomic_load_n(&native->up, __ATOMIC_RELAXED);
        native->hookPush(); // again where the rings were not there yet
        n.pushState = native->pushState;
        n.pushCalls = __atomic_load_n(&native->pushCalls, __ATOMIC_RELAXED);
        n.pushBad = __atomic_load_n(&native->pushBad, __ATOMIC_RELAXED);
        n.nativeIn = native->in;
        n.nativeInFailed = native->inFailed;
        n.nativeInWhy = native->inWhy;
    }
    if (peerHal) n.form = peerHal->llwStream;
    if (peerHal) n.slots = (peerHal->llwSocialSlots ? 1 : 0) | (peerHal->llwSmallBundles ? 2 : 0);
    // What the station sent and what failed on it since the trial's key was set.
    auto *stationStats = fHalService ? fHalService->get80211Controller()->ic_ac.ac_if.netStat : nullptr;
    const uint32_t stationSentNow = stationStats ? stationStats->outputPackets : 0;
    const uint32_t stationFailedNow = stationStats ? stationStats->outputErrors : 0;
    // Under the gate, so one text for the driver; it is too long for the stack.
    char *text = llwText;
    int used = snprintf(text, sizeof(llwText),
             "allowed=%u asked=%u lastCode=%u refusedOff=%u refusedOther=%u lastWhy=%u made=%u removed=%u "
             "present=%u up=%u name=%s enables=%u disables=%u out=%llu outTaken=%llu in=%llu inCopies=%llu copyFailed=%llu "
             "mtu=%u peer=%u asks=%llu answers=%llu noPeer=%llu answerFailed=%llu native=%u nativeStep=%u nativeResult=%x "
             "nativeOffered=%llu push=%u pushCalls=%llu pushBad=%llu form=%u slots=%u nativeIn=%llu nativeInFailed=%llu "
             "nativeInWhy=%u station=%u via=%llu viaRefused=%llu staSent=%u staFailed=%u reqSet=%u reqGet=%u reqMore=%u reqs=",
             unsigned(n.allowed), n.asked, n.lastCode, n.refusedOff, n.refusedOther, n.lastWhy, n.made, n.removed,
             unsigned(n.present), unsigned(n.up), n.name[0] ? n.name : "-", n.enables, n.disables,
             static_cast<unsigned long long>(__atomic_load_n(&n.out, __ATOMIC_RELAXED)),
             static_cast<unsigned long long>(__atomic_load_n(&n.outTaken, __ATOMIC_RELAXED)),
             static_cast<unsigned long long>(n.in), static_cast<unsigned long long>(n.inCopies),
             static_cast<unsigned long long>(n.copyFailed), n.mtuSet,
             unsigned(__atomic_load_n(&llwPeer, __ATOMIC_RELAXED) != 0),
             static_cast<unsigned long long>(__atomic_load_n(&n.asks, __ATOMIC_RELAXED)),
             static_cast<unsigned long long>(__atomic_load_n(&n.answers, __ATOMIC_RELAXED)),
             static_cast<unsigned long long>(__atomic_load_n(&n.noPeer, __ATOMIC_RELAXED)),
             static_cast<unsigned long long>(__atomic_load_n(&n.answerFailed, __ATOMIC_RELAXED)),
             unsigned(awdl_llw::native), n.nativeStep, n.nativeResult,
             static_cast<unsigned long long>(n.nativeOffered), n.pushState,
             static_cast<unsigned long long>(n.pushCalls), static_cast<unsigned long long>(n.pushBad), n.form, n.slots,
             static_cast<unsigned long long>(n.nativeIn), static_cast<unsigned long long>(n.nativeInFailed),
             n.nativeInWhy, unsigned(__atomic_load_n(&llwStation, __ATOMIC_RELAXED) != 0),
             static_cast<unsigned long long>(__atomic_load_n(&n.viaStation, __ATOMIC_RELAXED)),
             static_cast<unsigned long long>(__atomic_load_n(&n.viaStationRefused, __ATOMIC_RELAXED)),
             stationSentNow - n.stationSent, stationFailedNow - n.stationFailed,
             n.requests.sets, n.requests.gets, n.requests.more);
    // Each kind of request made on the interface: number, s or g, how often, the last result.
    for (const auto &k : n.requests.kind) {
        if (!k.count || used < 0 || size_t(used) + 40 >= sizeof(llwText)) break;
        used += snprintf(text + used, sizeof(llwText) - used, "%u%c*%u:%x,", unsigned(k.number), k.set ? 's' : 'g',
                         k.count, k.result);
    }
    n.written();
    setProperty(awdl_llw::notesKey, text);
}

void AirportItlwm::forgetLowLatency()
{
    __atomic_store_n(&fLlwInterface, static_cast<LowLatencyInterface *>(nullptr), __ATOMIC_RELEASE);
    llwNotes.present = llwNotes.up = false;
    ++llwNotes.removed;
    publishLowLatency();
}

/* Makes the interface with the address of the AWDL one, names its role for the services
 * that look for it, and registers it. Under the gate, with an AWDL interface present. */
IOReturn AirportItlwm::makeLowLatency()
{
    using Why = awdl_llw::Notes;
    auto &n = llwNotes;
    auto fail = [&](uint32_t why, IOReturn result) { ++n.refusedOther; n.lastWhy = why; return result; };
    auto *vif = new LowLatencyInterface;
    if (!vif) return fail(Why::NoMemory, kIOReturnNoMemory);
    retain();
    vif->owner = this;
    ether_addr address = fAWDLInterface->requestedAddress;
    awdl_llw::uniqueId(address.octet, vif->stackId);
    if (!vif->init(this, &address, awdl_llw::role, awdl_llw::prefix)) {
        // Whether the stack had taken the interface says which half of init failed.
        const bool taken = vif->getIfnet() != nullptr;
        vif->release();
        return fail(taken ? Why::InitFailedWithIfnet : Why::InitFailed, kIOReturnError);
    }
    // The family sets a packet size for the AWDL role only. Without one nothing leaves.
    n.mtuSet = vif->getIfnet() && ifnet_set_mtu(vif->getIfnet(), awdl_llw::mtu) == 0 ? awdl_llw::mtu : 0;
    vif->setProperty("IO80211VirtualInterfaceRole", awdl_llw::roleName);
    vif->setProperty("IOInterfaceNamePrefix", awdl_llw::prefix);
    __atomic_store_n(&fLlwInterface, vif, __ATOMIC_RELEASE);
    if (!vif->attach(this)) {
        __atomic_store_n(&fLlwInterface, static_cast<LowLatencyInterface *>(nullptr), __ATOMIC_RELEASE);
        vif->release();
        return fail(Why::AttachFailed, kIOReturnError);
    }
    const char *name = vif->getBSDName();
    strlcpy(n.name, name ? name : "", sizeof(n.name));
    n.present = true;
    ++n.made;
    vif->registerService();
    vif->release(); // The registry owns an attached interface.
    return kIOReturnSuccess;
}

/* The native interface (AirportLowLatencyNative.hpp), with the address of the AWDL one.
 * Under the gate, with an AWDL interface present. */
IOReturn AirportItlwm::makeLowLatencyNative()
{
    using Why = awdl_llw::Notes;
    auto &n = llwNotes;
    auto fail = [&](uint32_t why, IOReturn result) { ++n.refusedOther; n.lastWhy = why; return result; };
    auto *vif = new LowLatencyNative;
    if (!vif) return fail(Why::NoMemory, kIOReturnNoMemory);
    if (!vif->init(static_cast<OSDictionary *>(nullptr))) {
        vif->release();
        return fail(Why::InitFailed, kIOReturnError);
    }
    ether_addr address = fAWDLInterface->requestedAddress;
    uint8_t id[awdl_llw::idOctets];
    awdl_llw::uniqueId(address.octet, id);
    const IOReturn result = vif->bringUp(this, awdlWorkLoop, address, id);
    n.nativeStep = vif->step;
    n.nativeResult = vif->result;
    if (result != kIOReturnSuccess) {
        vif->release();
        return fail(Why::NativeFailed, result);
    }
    fLlwNative = vif; // keeps the reference of `new`; removeLowLatency gives it back
    strlcpy(n.name, awdl_llw::nativeName, sizeof(n.name));
    n.mtuSet = awdl_llw::nativeMtu;
    n.present = true;
    ++n.made;
    return kIOReturnSuccess;
}

/* Request 293 on the AWDL interface: the family's services ask for the companion of that
 * interface, or give it back. The answer to `create` carries the interface's name. */
IOReturn AirportItlwm::lowLatencyRequest(void *data)
{
    using Why = awdl_llw::Notes;
    if (!data) return kIOReturnBadArgument;
    bool remove = false;
    IOReturn result = withAwdlGate([&]() -> IOReturn {
        auto &n = llwNotes;
        auto fail = [&](uint32_t why, IOReturn status) { ++n.refusedOther; n.lastWhy = why; return status; };
        ++n.asked;
        n.lastCode = awdl_llw::codeOf(data);
        IOReturn status = kIOReturnSuccess;
        if (n.lastCode == 0 && fLlwNative) {
            if (awdl_llw::namesInterface(data, awdl_llw::nativeName)) remove = true;
            else status = fail(Why::OtherName, kIOReturnNotFound);
        } else if (n.lastCode == 0 && fLlwInterface) {
            // The request that gives the interface back names it.
            if (awdl_llw::namesInterface(data, fLlwInterface->getBSDName())) remove = true;
            else status = fail(Why::OtherName, kIOReturnNotFound);
        } else if (n.lastCode != awdl_llw::create) {
            status = fail(Why::UnknownCode, kIOReturnUnsupported);
        } else if (awdlStopping || isInactive()) {
            status = fail(Why::Stopping, kIOReturnNotReady);
        } else if (!fAWDLInterface || awdlState == awdl::State::Absent || awdlState == awdl::State::Removing) {
            status = fail(Why::NoAwdl, kIOReturnNotReady);
        } else if (!n.allowed) {
            ++n.refusedOff;
            status = kIOReturnUnsupported;
        } else if (awdl_llw::native) {
            if (!fLlwNative) status = makeLowLatencyNative();
            if (status == kIOReturnSuccess && !awdl_llw::answerName(data, awdl_llw::nativeName))
                status = fail(Why::NoName, kIOReturnError);
        } else {
            if (!fLlwInterface) status = makeLowLatency();
            if (status == kIOReturnSuccess && !awdl_llw::answerName(data, fLlwInterface->getBSDName()))
                status = fail(Why::NoName, kIOReturnError);
        }
        publishLowLatency();
        return status;
    });
    if (remove) result = removeLowLatency();
    return result;
}

IOReturn AirportItlwm::removeLowLatency()
{
    LowLatencyNative *native = nullptr;
    withAwdlGate([&]() -> IOReturn {
        native = fLlwNative;
        if (!native) return kIOReturnNotFound;
        fLlwNative = nullptr;
        llwNotes.nativeOffered = __atomic_load_n(&native->offered, __ATOMIC_RELAXED);
        llwNotes.present = llwNotes.up = false;
        ++llwNotes.removed;
        publishLowLatency();
        return kIOReturnSuccess;
    });
    if (native) {
        native->retire();
        native->release();
        return kIOReturnSuccess;
    }
    LowLatencyInterface *vif = nullptr;
    withAwdlGate([&]() -> IOReturn {
        vif = fLlwInterface;
        if (!vif || vif->retiring) { vif = nullptr; return kIOReturnNotFound; }
        vif->retiring = true;
        llwNotes.up = false;
        vif->retain();
        return kIOReturnSuccess;
    });
    if (!vif) return kIOReturnNotFound;
    const bool ok = vif->terminate();
    vif->release();
    return ok ? kIOReturnSuccess : kIOReturnError;
}

IOReturn AirportItlwm::changeLowLatencyPower(IO80211VirtualInterface *vif, bool enable)
{
    return withAwdlGate([&]() -> IOReturn {
        if (awdlStopping || vif != fLlwInterface || fLlwInterface->retiring) return kIOReturnNotReady;
        const IOReturn result = enable ? IO80211Controller::enableVirtualInterface(vif)
                                       : IO80211Controller::disableVirtualInterface(vif);
        if (result == kIOReturnSuccess && vif == fLlwInterface) {
#if __IO80211_TARGET >= __MAC_13_0
            vif->setEnabledBySystem(enable);
#endif
            vif->setLinkState(enable ? kIO80211NetworkLinkUp : kIO80211NetworkLinkDown, 0);
            llwNotes.up = enable;
            ++(enable ? llwNotes.enables : llwNotes.disables);
            vif->postMessage(APPLE80211_M_LINK_CHANGED);
        }
        publishLowLatency();
        return result;
    });
}

/* A request the family's services make on the low-latency interface itself. */
void AirportItlwm::noteLowLatencyRequest(int number, bool set, IOReturn result)
{
    withAwdlGate([&]() -> IOReturn {
        const bool first = llwNotes.requests.sets + llwNotes.requests.gets == 0;
        llwNotes.requests.note(number, set, uint32_t(result));
        if (first || llwNotes.due()) publishLowLatency();
        return kIOReturnSuccess;
    });
}

/* The real-time peer the family named: the neighbour answer below gives its address. */
void AirportItlwm::keepLowLatencyPeer(const uint8_t *peer)
{
    __atomic_store_n(&llwPeer, awdl_llw::packPeer(peer), __ATOMIC_RELEASE);
}

/* The stack asks who has a unique local address on the interface; nobody on the air
 * answers that (AwdlLowLatency.hpp). The driver answers into the interface's own input
 * with the address of the real-time peer. The question itself goes on as it was. */
void AirportItlwm::answerLowLatencyNeighbour(LowLatencyInterface *llw, mbuf_t packet)
{
    uint8_t frame[awdl_llw::etherOctets + awdl_llw::ipv6Octets + awdl_llw::solicitOctets];
    if (mbuf_pkthdr_len(packet) < sizeof(frame) || mbuf_copydata(packet, 0, sizeof(frame), frame)) return;
    uint8_t peer[6], answer[awdl_llw::answerOctets];
    const bool known = awdl_llw::unpackPeer(__atomic_load_n(&llwPeer, __ATOMIC_ACQUIRE), peer);
    if (awdl_llw::neighbourAnswer(frame, sizeof(frame), peer, answer) != awdl_llw::Asked::Answered) return;
    auto &n = llwNotes;
    __atomic_add_fetch(&n.asks, 1, __ATOMIC_RELAXED);
    if (!known) { __atomic_add_fetch(&n.noPeer, 1, __ATOMIC_RELAXED); return; }
    auto own = llw->getIfnet();
    mbuf_t reply = nullptr;
    unsigned chunks = 1;
    if (!own || mbuf_allocpacket(MBUF_DONTWAIT, sizeof(answer), &chunks, &reply) || !reply ||
        mbuf_copyback(reply, 0, sizeof(answer), answer, MBUF_DONTWAIT) || mbuf_len(reply) < sizeof(answer)) {
        if (reply) mbuf_freem(reply);
        __atomic_add_fetch(&n.answerFailed, 1, __ATOMIC_RELAXED);
        return;
    }
    struct ifnet_stat_increment_param stats{};
    stats.packets_in = 1;
    stats.bytes_in = sizeof(answer);
    mbuf_pkthdr_setrcvif(reply, own);
    mbuf_pkthdr_setheader(reply, mbuf_data(reply));
    mbuf_adj(reply, awdl_llw::etherOctets);
    __atomic_add_fetch(ifnet_input(own, reply, &stats) == 0 ? &n.answers : &n.answerFailed, 1, __ATOMIC_RELAXED);
}

UInt32 AirportItlwm::outputFromLowLatency(LowLatencyInterface *llw, mbuf_t packet)
{
    if (!packet) return kIOReturnOutputDropped;
    __atomic_add_fetch(&llwNotes.out, 1, __ATOMIC_RELAXED);
    if (!peerHal || awdlStopping) {
        mbuf_freem(packet);
        return kIOReturnOutputDropped;
    }
    answerLowLatencyNeighbour(llw, packet);
    // The way of the AWDL interface's packets; it frees the packet.
    const UInt32 result = outputFrom(awdl::OutputSource::Awdl, packet);
    if (result == kIOReturnOutputSuccess) __atomic_add_fetch(&llwNotes.outTaken, 1, __ATOMIC_RELAXED);
    return result;
}

void AirportItlwm::outputFromLowLatencyNative(const uint8_t *frame, size_t length)
{
    __atomic_add_fetch(&llwNotes.out, 1, __ATOMIC_RELAXED);
    if (!peerHal || awdlStopping) return;
    if (outputViaStation(frame, length)) return;
    // The way of the AWDL interface's packets; the data path forms the frame (awdl_data::Stream).
    if (peerHal->offerDataOctets(frame, length)) __atomic_add_fetch(&llwNotes.outTaken, 1, __ATOMIC_RELAXED);
}

/* A frame of the stream as a packet of the station,
 * for the address the peer has in the station's network. The station's own output takes it,
 * so it goes to the access point as every packet of the station does. */
bool AirportItlwm::outputViaStation(const uint8_t *frame, size_t length)
{
    uint8_t to[6];
    if (!awdl_llw::unpackPeer(__atomic_load_n(&llwStation, __ATOMIC_ACQUIRE), to) || !awdl_llw::forStation(frame, length)) return false;
    // The frame names the station as its sender: the access point takes no other.
    const uint8_t *from = fHalService ? fHalService->get80211Controller()->ic_myaddr : nullptr;
    mbuf_t packet = nullptr;
    unsigned chunks = 1;
    if (!from || mbuf_allocpacket(MBUF_DONTWAIT, length, &chunks, &packet) || !packet ||
        mbuf_copyback(packet, 0, length, frame, MBUF_DONTWAIT) || mbuf_copyback(packet, 0, sizeof(to), to, MBUF_DONTWAIT) ||
        mbuf_copyback(packet, sizeof(to), 6, from, MBUF_DONTWAIT) || mbuf_len(packet) < length) {
        if (packet) mbuf_freem(packet);
        __atomic_add_fetch(&llwNotes.viaStationRefused, 1, __ATOMIC_RELAXED);
        return true;
    }
    const bool sent = outputFrom(awdl::OutputSource::Station, packet) == kIOReturnOutputSuccess;
    __atomic_add_fetch(sent ? &llwNotes.viaStation : &llwNotes.viaStationRefused, 1, __ATOMIC_RELAXED);
    return true;
}

awdl_llw::Way AirportItlwm::lowLatencyWay(uint16_t type, const uint8_t *ipv6)
{
    auto *llw = fLlwInterface;
    auto *native = fLlwNative;
    const bool up = (llw && llwNotes.up && !llw->retiring) || (native && __atomic_load_n(&native->up, __ATOMIC_RELAXED));
    return awdl_llw::wayIn(up, type, ipv6);
}

/* Under the gate, with a whole frame that still has its Ethernet header. For a frame of
 * the low-latency interface alone `net` becomes that interface's. For a group frame both
 * take, a copy goes to the low-latency interface here and the frame itself goes on. */
template<class Net> void AirportItlwm::lowLatencyTake(mbuf_t packet, awdl_llw::Way way, Net &net)
{
    auto *llw = fLlwInterface;
    if (!llw || way == awdl_llw::Way::Awdl) return;
    auto own = llw->getIfnet();
    if (!own) return;
    if (way == awdl_llw::Way::LowLatency) {
        net = own;
        ++llwNotes.in;
        return;
    }
    mbuf_t copy = nullptr;
    if (mbuf_dup(packet, MBUF_DONTWAIT, &copy) || !copy) { ++llwNotes.copyFailed; return; }
    if (mbuf_len(copy) < 14) { mbuf_freem(copy); ++llwNotes.copyFailed; return; }
    struct ifnet_stat_increment_param stats{};
    stats.packets_in = 1;
    stats.bytes_in = static_cast<u_int32_t>(mbuf_pkthdr_len(copy));
    mbuf_pkthdr_setrcvif(copy, own);
    mbuf_pkthdr_setheader(copy, mbuf_data(copy));
    mbuf_adj(copy, 14);
    if (ifnet_input(own, copy, &stats) == 0) ++llwNotes.inCopies; // consumed either way
    else ++llwNotes.copyFailed;
}

// Capture only request metadata and safe numeric replies.
void AirportItlwm::bootNote(awdl::Boot::Kind kind, unsigned number, unsigned result, uint64_t value)
{
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    if (awdlBoot.note(ns,awdlState,kind,number,result,value))
        setProperty("AWDLBootSync",&awdlBoot,sizeof(awdlBoot));
}

bool LifecycleAwdlInterface::attach(IOService *provider)
{
    auto *ctl = OSDynamicCast(AirportItlwm, provider);
    if (!ctl) return false;
    return ctl->withAwdlGate([&]() -> IOReturn {
        if (ctl->awdlStopping || ctl->awdlState != awdl::State::Absent ||
            (ctl->constructingAwdl && ctl->constructingAwdl != this))
            return kIOReturnBusy;
        ctl->awdlState = awdl::next(ctl->awdlState, awdl::Event::Attach);
        __atomic_store_n(&ctl->fAWDLInterface, this, __ATOMIC_RELEASE); // Borrowed while attached. Cleared by detach.
        bool ok = IO80211P2PInterface::attach(provider);
        if (!ok || ctl->fAWDLInterface != this) {
            if (ctl->fAWDLInterface == this) ctl->clearAwdl();
            ctl->traceAwdl("ATTACH", "event", kIOReturnError, true);
            return kIOReturnError;
        }
        ctl->awdlState = awdl::next(ctl->awdlState, awdl::Event::Attached);
        ctl->bootNote(awdl::Boot::Attach);
        ctl->traceAwdl("ATTACH", "event", kIOReturnSuccess, true);
        return kIOReturnSuccess;
    }) == kIOReturnSuccess;
}

void LifecycleAwdlInterface::detach(IOService *provider)
{
    auto *ctl = OSDynamicCast(AirportItlwm, provider);
    retain();
    bool detached = false;
    if (ctl) ctl->withAwdlGate([&]() -> IOReturn {
        if (ctl->fAWDLInterface == this) ctl->awdlState = awdl::State::Removing;
        if (ctl->fAWDLInterface == this) {
            if (ctl->peerHal) ctl->peerHal->withPeer([](auto &p) { p.familyIfnet = nullptr; });
            ctl->updateRxWanted(-2);
        }
#ifdef AIRPORT_TAHOE_LEGACY_ABI
        if (ctl->reportVif == this) ctl->withdrawReport();
        if (familyDetachStarted) { detached = true; return kIOReturnSuccess; }
        retiring = true;
        if (ctl->fAWDLInterface == this && !ctl->peerJoin()) {
            if (!ctl->deferredDetach) { retain(); ctl->deferredDetach = this; }
            detached = true; // drain completes superclass detach after native return
            return kIOReturnSuccess;
        }
        familyDetachStarted = true;
#endif
        IO80211P2PInterface::detach(provider);
        detached = true;
        if (ctl->fAWDLInterface == this) {
            ctl->clearAwdl();
            ctl->traceAwdl("DETACH", "event", kIOReturnSuccess, true);
        }
        return kIOReturnSuccess;
    });
    if (!detached) IO80211P2PInterface::detach(provider);
    release();
}

// Revoke private admission as soon as the VIF starts going down.
// Power changes and SET 117 both pass through this admission path.
void AirportItlwm::updateRxWanted(int syncSet)
{
#ifdef AIRPORT_TAHOE_LEGACY_ABI
    if (auto *iwx = OSDynamicCast(ItlIwx, fHalService))
        iwx->rxWanted(fAWDLInterface && rxSyncConfirmed && awdlState == awdl::State::Up && !awdlStopping,
                      fAWDLInterface ? fAWDLInterface->requestedAddress.octet : nullptr, syncSet);
#endif
}

void AirportItlwm::clearAwdl()
{
    rxSyncConfirmed = false;
    updateRxWanted(fAWDLInterface ? -2 : -1); // Detach retires even an already sync-disabled VIF.
    constructingAwdl = nullptr;
    __atomic_store_n(&fAWDLInterface, nullptr, __ATOMIC_RELEASE);
    awdlState = awdl::next(awdlState, awdl::Event::Detached);
    bootNote(awdl::Boot::Detach);
    if (syncFrameTemplate) IOFree(syncFrameTemplate, syncFrameTemplateLength);
    syncFrameTemplate = nullptr;
    syncFrameTemplateLength = 0;
    bzero(awdlBSSID, sizeof(awdlBSSID));
    awdlSyncEnable = true;
    awdlSyncState = awdlElectionId = awdlPresenceMode = 0;
    awdlMasterChannel = awdlSecondaryMasterChannel = 0;
}

IOReturn AirportItlwm::createAwdl(apple80211_virt_if_create_data *data)
{
    return withAwdlGate([&]() -> IOReturn {
        int initialized = -1, attached = -1; // -1 means this request skipped the call.
        bool conflict = false;
        char capabilities[16] = "unseen";
        IOReturn result = kIOReturnSuccess;
        if (awdlStopping || isInactive()) result = kIOReturnNotReady;
        else if (constructingAwdl) result = kIOReturnBusy;
        else if (awdlState == awdl::State::Absent) {
            ether_addr address;
            memcpy(address.octet, data->mac, sizeof(address.octet));
#ifdef AIRPORT_TAHOE_LEGACY_ABI
            // Only the station CREATE handler publishes role 6 on Tahoe.
            auto *vif = new LifecycleAwdlInterface;
            if (vif) {
                // 2.0.0 continued to attach even when family init returned false.
                retain();
                vif->peerOwner = this;
                if (peerHal) peerHal->withPeer([&](awdl_peer::Input &) {
                    vif->nextPeerSender = peerSenders;
                    peerSenders = vif;
                });
                // Reentrant template SETs need the role-6 CREATE address.
                vif->requestedAddress = address;
                constructingAwdl = vif;
                initialized = vif->init(this, &address, APPLE80211_VIF_AWDL, "awdl");
                if (vif->sawInitCapabilities)
                    snprintf(capabilities, sizeof(capabilities), "0x%x", unsigned(vif->initCapabilities));
                vif->requestedAddress = address;
            }
#else
            auto *vif = createVirtualInterface(&address, APPLE80211_VIF_AWDL);
#endif
            if (!vif) result = kIOReturnNoMemory;
            else {
                if (!awdlStopping && !isInactive()) attached = vif->attach(this);
                if (constructingAwdl == vif) {
                    if (attached == 1) constructingAwdl = nullptr;
                    else clearAwdl();
                }
                // Registration can reenter. A late completion owns no successor state.
                if (attached == 1 && fAWDLInterface == vif) vif->registerService();
                if (attached != 1 || fAWDLInterface != vif) result = kIOReturnError;
                else bootNote(awdl::Boot::Registered);
                vif->release(); // IORegistry now owns a successfully attached VIF.
            }
        } else if (awdlState != awdl::State::Down && awdlState != awdl::State::Up) {
            result = kIOReturnBusy;
        } else {
            if (memcmp(fAWDLInterface->requestedAddress.octet, data->mac, sizeof(data->mac))) {
                result = kIOReturnBusy;
                conflict = true;
            }
        }
        if (result == kIOReturnSuccess && fAWDLInterface) {
            const char *name = fAWDLInterface->getBSDName();
            if (name) strlcpy(reinterpret_cast<char *>(data->bsd_name), name, sizeof(data->bsd_name));
        }
        traceAwdlCreate(initialized, attached, result, conflict, capabilities);
        return result;
    });
}

IOReturn AirportItlwm::removeAwdl(const char *name)
{
    IO80211P2PInterface *vif = nullptr;
    awdl::State previous = awdl::State::Absent;
    IOReturn result = withAwdlGate([&]() -> IOReturn {
        if (!fAWDLInterface) return kIOReturnNotFound;
        const char *actual = fAWDLInterface->getBSDName();
        if (name && (!actual || strcmp(name, actual))) return kIOReturnNotFound;
        if (awdlState == awdl::State::Removing) return kIOReturnSuccess;
        previous = awdlState;
        awdlState = awdl::next(previous, awdl::Event::Remove);
        updateRxWanted();
        if (awdlState != awdl::State::Removing) return kIOReturnBusy;
        if (peerThread) {
            // The issuer can retry DELETE. Revoke pending copies immediately.
            awdlState = previous;
            updateRxWanted();
            return kIOReturnBusy;
        }
        vif = fAWDLInterface;
        vif->retain();
        return kIOReturnSuccess;
    });
    if (vif && !vif->terminate()) result = kIOReturnError;
    withAwdlGate([&]() -> IOReturn {
        if (result != kIOReturnSuccess && vif && fAWDLInterface == vif &&
            awdlState == awdl::State::Removing) awdlState = previous;
        updateRxWanted();
        traceAwdl(name ? "VIRTUAL_IF_DELETE" : "STOP", name ? "set" : "event", result, true);
        return kIOReturnSuccess;
    });
    if (vif) vif->release();
    return result;
}

IOReturn AirportItlwm::changeAwdlPower(IO80211VirtualInterface *vif, bool enable)
{
    return withAwdlGate([&]() -> IOReturn {
        auto previous = awdlState;
        auto target = enable ? awdl::State::Up : awdl::State::Down;
        auto pending = awdl::next(previous, enable ? awdl::Event::Enable : awdl::Event::Disable);
        IOReturn result = kIOReturnSuccess;
        if (awdlStopping || vif != fAWDLInterface) result = kIOReturnNotReady;
        else if (previous != target) {
            if (pending == previous) result = kIOReturnBusy;
            else {
                awdlState = pending;
                updateRxWanted();
                if (!enable && peerThread) {
                    awdlState = previous;
                    updateRxWanted();
                    return kIOReturnBusy;
                }
                result = enable ? IO80211Controller::enableVirtualInterface(vif)
                                : IO80211Controller::disableVirtualInterface(vif);
                if (result == kIOReturnSuccess && fAWDLInterface == vif && awdlState == pending) {
#if __IO80211_TARGET >= __MAC_13_0
                    vif->setEnabledBySystem(enable);
                    if (enable && peerHal && fAWDLInterface == vif && awdlState == pending)
                        observePeerAbsence(*peerHal,*static_cast<LifecycleAwdlInterface *>(vif));
#endif
                    if (fAWDLInterface == vif && awdlState == pending)
                        vif->setLinkState(enable ? kIO80211NetworkLinkUp : kIO80211NetworkLinkDown, 0);
                }
                if (fAWDLInterface != vif || awdlState != pending) result = kIOReturnNotReady;
                else awdlState = result ? previous : awdl::next(pending, enable ? awdl::Event::Enabled : awdl::Event::Disabled);
            }
        }
        // Retire the interface clock on a completed down edge, including a VIF with SET 117 off.
        updateRxWanted(!result && previous == awdl::State::Up && awdlState == awdl::State::Down ? -2 : -1);
        // Publish the one real edge only after admission sees the committed
        // state. A synchronous GET or SET from the post sees this epoch.
        if (!result && previous != target && fAWDLInterface == vif && awdlState == target && !awdlStopping) {
            bootNote(enable ? awdl::Boot::Up : awdl::Boot::Down);
            bootNote(awdl::Boot::LinkPost,APPLE80211_M_LINK_CHANGED);
            vif->postMessage(APPLE80211_M_LINK_CHANGED);
            if (fAWDLInterface != vif || awdlState != target) result = kIOReturnNotReady;
        }
        traceAwdl(enable ? "ENABLE" : "DISABLE", "event", result, true);
        return result;
    });
}

// All callers hold the controller gate. Build a new snapshot so IORegistry
// readers never traverse a collection being modified by a later request.
static void publishTrace(AirportItlwm *ctl, const char *request, const char *entry,
                         const char *create, const char *detailKey = nullptr)
{
    const char *key = "AWDLLifecycle";
    auto *property = ctl->copyProperty(key);
    auto *old = OSDynamicCast(OSDictionary, property);
    auto *snapshot = old ? OSDictionary::withDictionary(old) : OSDictionary::withCapacity(3);
    auto *oldCounts = old ? OSDynamicCast(OSDictionary, old->getObject("Counts")) : nullptr;
    auto *oldRecent = old ? OSDynamicCast(OSArray, old->getObject("Recent")) : nullptr;
    auto *counts = oldCounts ? OSDictionary::withDictionary(oldCounts) : OSDictionary::withCapacity(8);
    auto *recent = oldRecent ? OSArray::withArray(oldRecent) : OSArray::withCapacity(12);
    // Only driver-defined request labels become keys. Keep unknown numbers
    // in the ring and aggregate their count under a single key.
    const char *counter = strncmp(request, "UNKNOWN(", 8) == 0 ? "UNKNOWN" : request;
    if (create) counter = "VIRTUAL_IF_CREATE"; // Includes busy address conflicts.
    auto *previous = counts ? OSDynamicCast(OSNumber, counts->getObject(counter)) : nullptr;
    uint64_t value = previous ? previous->unsigned64BitValue() : 0;
    auto *number = OSNumber::withNumber(value == UINT64_MAX ? value : value + 1, 64);
    auto *line = OSString::withCString(entry);
    auto *latest = create ? OSString::withCString(create) : nullptr;
    if (recent && recent->getCount() == 12) recent->removeObject(0);
    if (snapshot && counts && recent && number && line &&
        counts->setObject(counter, number) && recent->setObject(line) &&
        snapshot->setObject("Counts", counts) && snapshot->setObject("Recent", recent) &&
        (!create || (latest && snapshot->setObject("LatestCreate", latest))) &&
        (!detailKey || snapshot->setObject(detailKey, line)))
        ctl->setProperty(key, snapshot);
    OSSafeReleaseNULL(latest);
    OSSafeReleaseNULL(line);
    OSSafeReleaseNULL(number);
    OSSafeReleaseNULL(recent);
    OSSafeReleaseNULL(counts);
    OSSafeReleaseNULL(snapshot);
    OSSafeReleaseNULL(property);
}

void AirportItlwm::traceAwdlCreate(int initialized, int attached, IOReturn result, bool conflict, const char *capabilities)
{
    auto outcome = [](int value) { return value < 0 ? "skipped" : value ? "true" : "false"; };
    char create[96];
    snprintf(create, sizeof(create), "init=%s attach=%s result=0x%x state=%s initCaps=%s",
             outcome(initialized), outcome(attached), unsigned(result), awdl::name(awdlState), capabilities);
    traceAwdl(conflict ? "VIRTUAL_IF_CREATE_ADDRESS_CONFLICT" : "VIRTUAL_IF_CREATE",
              "set", result, true, create);
}

void AirportItlwm::traceStation(const char *event, bool primary, const char *reason)
{
    withAwdlGate([&]() -> IOReturn {
        auto *ic = fHalService && !awdlStopping ? fHalService->get80211Controller() : nullptr;
        char counter[48];
        snprintf(counter, sizeof(counter), "%s_%s", event, primary ? "PRIMARY" : "OTHER");
        char entry[128];
        snprintf(entry, sizeof(entry), "%s primary=%u power_state=%u ic_state=%d reason=%s",
                 event, unsigned(primary), unsigned(power_state), ic ? int(ic->ic_state) : -1,
                 reason ? reason : "none");
        publishTrace(this, counter, entry, nullptr, reason ? "LatestScanReject" : "LatestControllerCall");
        return kIOReturnSuccess;
    });
}

void AirportItlwm::traceAwdl(const char *request, const char *direction, IOReturn result,
                            bool event, const char *create)
{
    char entry[144];
    snprintf(entry, sizeof(entry), "request=%s dir=%s result=0x%x state=%s",
             request, direction, unsigned(result), awdl::name(awdlState));
    publishTrace(this, request, entry, create);
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    auto &budget = event ? awdlEventBudget : awdlIoctlBudget;
    const auto second = ns / 1000000000;
    if (budget.second != second) {
        budget.second = second;
        budget.used = 0;
    }
    if (budget.used >= (event ? 16U : 64U)) return;
    ++budget.used;
    const bool sync = rxSyncConfirmed;
    IOLog("AWDL-LC request=%s dir=%s result=0x%x state=%s sync=%u\n",
          request, direction, unsigned(result), awdl::name(awdlState), unsigned(sync));
}

// Keep native input, including its reentrant requests, on the
// passive controller gate. R49 caller reference, Copyright (c) 2026 KGP.
// See docs/PROVENANCE.md. No queue lock, DMA pointer or HAL command is lent.
static uint64_t peerTimeNs()
{
    uint64_t ns;
    absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
    return ns;
}

/* The family takes a peer for held by the device's peer list when its request succeeded
 * and the driver then said so. The driver says so here, never inside the request: the
 * family marks its request as waiting only after the request returned. The caller owns
 * the family calls (peerThread), as for a report, so a teardown that enters during the
 * post is deferred to finishPeerCalls. The end of the frame the family asked to send to
 * that peer is told here in the same way (message 69), and a frame that found no place in
 * its time is dropped here. */
void AirportItlwm::serviceRealTimeEntry()
{
    if (awdlStopping || !peerHal) return;
    auto *vif = fAWDLInterface;
    if (!vif || vif->retiring || awdlState != awdl::State::Up) return;
    uint32_t opcode = 0;
    awdl_realtime::Note note;
    const auto now = peerTimeNs();
    awdl_realtime::Note ended, dropped, statusNote;
    uint8_t status[awdl_realtime::statusOctets];
    bool statusOwed = false, waits = false;
    peerHal->withPeer([&](awdl_peer::Input &p) {
        ended = p.realTime.windowsEnded(now);
        dropped = p.realTime.startExpired(now);
        statusOwed = p.realTime.tellStatus(status, now, statusNote);
        waits = p.realTime.start.state != awdl_realtime::Start::None;
        opcode = p.realTime.tell(realTimeMessage, now, note);
    });
    if (ended.kept) peerHal->diagnosticsNote(diagnostics::Journal::RealTimeSetupAsked, ended.first, ended.second);
    if (dropped.kept) peerHal->diagnosticsNote(diagnostics::Journal::RealTimeSetupAsked, dropped.first, dropped.second);
    if (statusOwed) {
        vif->retain();
        vif->postMessage(awdl_realtime::statusMessage, status, sizeof(status));
        vif->release();
        bzero(status, sizeof(status));
        if (statusNote.kept) peerHal->diagnosticsNote(diagnostics::Journal::RealTimeSetupAsked, statusNote.first, statusNote.second);
    }
    if (waits && !awdlStopping && peerHal->peerTimer) awdl_peer::wakePeer(*peerHal, peerTimeNs(), 500000);
    if (!opcode) return;
    vif->retain();
    vif->postMessage(awdl_realtime::listMessage, realTimeMessage, sizeof(realTimeMessage));
    vif->release();
    bzero(realTimeMessage, sizeof(realTimeMessage));
    if (note.kept) peerHal->diagnosticsNote(diagnostics::Journal::RealTimeSetupAsked, note.first, note.second);
    // The windows of ours that the family now needs are reported by the report's next pass.
    if (opcode == awdl_realtime::entered && !awdlStopping && peerHal->peerTimer) awdl_peer::wakePeer(*peerHal, peerTimeNs(), 1000);
}

void AirportItlwm::peerOutput(awdl_peer::Output path)
{
    // Neither the packet nor its kick waits for peerLock.
    if (peerHal && (path == awdl_peer::Push || path == awdl_peer::Vif || path == awdl_peer::Kick)) {
        peerHal->countStackOutputCall(path,peerTimeNs());
        return;
    }
    if (peerHal) peerHal->withPeer([&](awdl_peer::Input &p) { p.output(path, peerTimeNs()); });
}

bool AirportItlwm::peerDeny(int number, bool set, bool &record)
{
    bool deny = false;
    if (peerHal) peerHal->withPeer([&](awdl_peer::Input &p) {
        // Keep observing dispatch during a recoverable scan pause.
        record = p.monitoring();
        deny = p.deny(number, set, peerTimeNs());
    });
    if (peerHal && set && awdl_peer::Input::bootDenied(number)) return true;
    return deny;
}

void AirportItlwm::peerResult(int number, bool set, bool ok)
{
    peerHal->withPeer([&](awdl_peer::Input &p) { p.request(number, set, ok); });
}

bool AirportItlwm::peerJoin()
{
    if (peerThread == current_thread()) return false;
    while (peerThread) getCommandGate()->commandSleep(&peerThread, THREAD_UNINT);
    return true;
}

#ifdef AIRPORT_TAHOE_LEGACY_ABI
extern "C" bool nativeActionInput(OSObject *, mbuf_t, unsigned, void *, unsigned long)
    __asm__("__ZN22IO80211AWDLPeerManager23actionFrameProcessInputEP6__mbufjPvm");
extern "C" ifnet_t nativeManagerIfnet(OSObject *)
    __asm__("__ZN18IO80211PeerManager8getIfNetEv");

void LifecycleAwdlInterface::free()
{
    if (peerOwner && peerOwner->peerHal)
        peerOwner->peerHal->withPeer([&](awdl_peer::Input &) {
            auto **link = &peerOwner->peerSenders;
            while (*link && *link != this) link = &(*link)->nextPeerSender;
            if (*link) *link = nextPeerSender;
        });
    auto *owner = peerOwner;
    peerOwner = nullptr;
    IO80211P2PInterface::free();
    if (owner) owner->release();
}

// IOService termination can call back while native input owns the gate.
// Retain the VIF until that owner unwinds; another thread can sleep on the
// gate condition. Both continuations run before deferred detach and stop.
bool LifecycleAwdlInterface::terminate(IOOptionBits options)
{
    if (peerOwner) {
        bool deferred = false;
        auto status = peerOwner->withAwdlGate([&]() -> IOReturn {
            if (peerOwner->fAWDLInterface == this) peerOwner->updateRxWanted(-2);
            if (peerOwner->reportVif == this) peerOwner->withdrawReport();
            retiring = true;
            if (peerOwner->fAWDLInterface == this && peerOwner->peerHal) {
                peerOwner->peerHal->peerRevoke();
                if (!peerOwner->peerJoin()) {
                    if (!peerOwner->deferredTerminate) { retain(); peerOwner->deferredTerminate = this; }
                    pendingTerminate = deferred = true;
                    terminateOptions |= options;
                }
            }
            return kIOReturnSuccess;
        });
        if (status != kIOReturnSuccess || deferred) return false;
    }
    return IO80211P2PInterface::terminate(options);
}

bool LifecycleAwdlInterface::willTerminate(IOService *provider, IOOptionBits options)
{
    if (peerOwner && provider == peerOwner) {
        bool deferred = false;
        auto status = peerOwner->withAwdlGate([&]() -> IOReturn {
            if (peerOwner->fAWDLInterface == this) peerOwner->updateRxWanted(-2);
            if (peerOwner->reportVif == this) peerOwner->withdrawReport();
            retiring = true;
            if (peerOwner->fAWDLInterface == this && peerOwner->peerHal) {
                peerOwner->peerHal->peerRevoke();
                if (!peerOwner->peerJoin()) {
                    if (!peerOwner->deferredTerminate) { retain(); peerOwner->deferredTerminate = this; }
                    pendingWillTerminate = deferred = true;
                    willTerminateOptions |= options;
                }
            }
            return kIOReturnSuccess;
        });
        if (status != kIOReturnSuccess || deferred) return false;
    }
    return IO80211P2PInterface::willTerminate(provider, options);
}

int AirportItlwm::outputActionFrame(IO80211Interface *, mbuf_t packet)
{
    peerOutput(awdl_peer::Typed);
    if (packet) mbuf_freem(packet);
    return 1;
}

SInt32 AirportItlwm::apple80211SkywalkRequest(UInt type, int number,
                                             IO80211SkywalkInterface *interface, void *data)
{
    if (number == APPLE80211_IOC_ROAM && type == SIOCSA80211 && peerHal)
        // Serialize same-BSS SET ROAM with private session removal.
        peerHal->handleStationRoamRequest();
    if (number == 189 || number == 349 || number == 167 || number == 262 || number == 263) {
        bool record = false;
        bool set = type == SIOCSA80211;
        if (peerDeny(number, set, record)) {
            if (record) peerResult(number, set, false);
            return kIOReturnError;
        }
    }
    return IO80211Controller::apple80211SkywalkRequest(type, number, interface, data);
}

static OSObject *peerManager(LifecycleAwdlInterface *vif)
{
    if (!vif || vif->retiring || vif->isInactive() || vif->getInterfaceRole() != APPLE80211_VIF_AWDL ||
        IO80211P2PInterface::metaClass->getClassSize() != 0x220 ||
        vif->getMetaClass()->getClassSize() < 0xb8) return nullptr;
    OSObject *manager = nullptr;
    memcpy(&manager, reinterpret_cast<const uint8_t *>(vif) + 0xb0, sizeof(manager));
    if (!manager || !manager->metaCast("IO80211AWDLPeerManager") ||
        manager->getMetaClass()->getClassSize() != 0xc528) return nullptr;
    // The pinned accessor resolves the manager's VIF back-pointer to its ifnet.
    auto *net = vif->getIfnet();
    return net && nativeManagerIfnet(manager) == net && ifnet_softc(net) == vif ? manager : nullptr;
}

// Borrow the validated manager only for this address-free snapshot.
awdl_peer::FamilySnapshot AirportItlwm::sampleReportFamily()
{
    const bool available = !awdlStopping && (awdlState == awdl::State::Up || awdlState == awdl::State::Down);
    return awdl_peer::FamilySnapshot::read(available ?
        reinterpret_cast<const uint8_t *>(peerManager(fAWDLInterface)) : nullptr);
}

// Poll even with no peer frames or native enable after a toggle.
void AirportItlwm::serviceStationRearm()
{
    const auto now = peerTimeNs();
    bool active = false, due = false;
    peerHal->withPeer([&](awdl_peer::Input &p) {
        if (p.needsRecovery()) p.rearm.tracking = true;
        active = p.rearm.tracking || p.rearm.used;
        due = active && (!p.redraw.sampleNs || now - p.redraw.sampleNs >= 1000000000ULL);
    });
    if (!active) return;
    awdl_peer::wakePeer(*peerHal, now, 1000000);
    if (!due) return;
    const auto *manager = (awdlState == awdl::State::Up || awdlState == awdl::State::Down)
        ? reinterpret_cast<const uint8_t *>(peerManager(fAWDLInterface)) : nullptr;
    uint64_t elapsed = 0;
    if (manager) {
        uint64_t stamp;
        memcpy(&stamp, manager + 0x3c50, sizeof(stamp));
        absolutetime_to_nanoseconds(mach_absolute_time() - stamp, &elapsed);
    }
    bool rxPublishes = false;
    peerHal->withPeer([&](awdl_peer::Input &p) {
        rxPublishes = p.started || peerHal->privateRx.needsTick();
        const auto before = p.rearm.used;
        if (p.rearm.tracking)
            p.tryRearm(peerHal->stationRearmStatus(), peerHal->awdlChannels.generation, now);
        p.redraw.sample(manager, now, uint32_t(elapsed / 1000000), before != p.rearm.used);
    });
    if (!rxPublishes) peerHal->rxPublish();
}
#include "AwdlReport.inc"

void AirportItlwm::peerDeliver()
{
    auto &f = peerScratch;
    auto *vif = fAWDLInterface;
    auto *manager = awdlState == awdl::State::Up ? peerManager(vif) : nullptr;
    if (!manager) {
        peerHal->withPeer([](awdl_peer::Input &p) { awdl_peer::count(p.stats.noManager); });
        return;
    }
    vif->retain();
    manager->retain();
    mbuf_t body = nullptr;
    unsigned segments = 1;
    if (mbuf_allocpacket(MBUF_DONTWAIT, f.length, &segments, &body) || !body ||
        segments != 1 || !(mbuf_flags(body) & MBUF_PKTHDR) ||
        mbuf_next(body) || mbuf_nextpkt(body) || mbuf_maxlen(body) < f.length ||
        mbuf_copyback(body, 0, f.length, f.body, MBUF_DONTWAIT) || mbuf_next(body)) {
        peerHal->withPeer([](awdl_peer::Input &p) { awdl_peer::count(p.stats.allocation); });
    } else {
        mbuf_setlen(body, f.length);
        mbuf_pkthdr_setlen(body, f.length);
        bool live = !awdlStopping && !isInactive() && fAWDLInterface == vif && awdlState == awdl::State::Up &&
            peerManager(vif) == manager && peerHal->privateRx.epoch &&
            peerHal->privateRx.stage == 6 && peerHal->privateRx.phase == 1 && peerHal->rxHealthy();
        // The frame came from the channel the private link receives on: the station's, or
        // 44 beside it.
        const bool channel = peerHal->rxPeerChannel(f.meta.channel);
        bool enter = false;
        // Reserve census space before native delivery, outside the peer lock.
        if (live) awdl_report::State::reserveRootAlias(*peerHal,f.meta.sender,peerTimeNs());
        peerHal->withPeer([&](awdl_peer::Input &p) { enter = p.enter(f, live, channel); });
        if (enter) {
            // PeerManager checked class/size under this gate.
            // Keep the pre-call values across re-entry. Time only the native borrow.
            const auto *bytes = reinterpret_cast<const uint8_t *>(manager);
            awdl_peer::GateSample sample;
            memcpy(&sample.state, bytes + 0xcd4, sizeof(sample.state));
            sample.flags = bytes[0x8528];
            uint64_t start = peerTimeNs();
            // Timestamp the manager bit before the reentrant family call and any response to it.
            peerHal->withPeer([&](auto &p) {
                if (f.generation == p.generation) p.sampleNativeEnable(sample.flags & 2,start);
            });
            peerHal->activeTx.observeNative(start,!!(sample.flags&2));
            bool result = nativeActionInput(manager, body, 12, &f.meta, sizeof(f.meta));
            uint64_t ns = peerTimeNs() - start;
            peerHal->withPeer([&](awdl_peer::Input &p) {
                p.recordGate(sample, f.generation); // Bind enable to the live port
                // Timestamp a slow native return at its actual exit.
                if (ns > awdl_peer::callLimitNs) p.trip(awdl_peer::CalleeTime,false,start+ns);
                p.returned(result, ns);
                // The family took a peer frame in with its sync enabled and in a sync state.
                // Its return value says nothing about that: it was false for every frame of
                // an arm in which all transfers arrived.
                if (p.txTrial && sample.state && (sample.flags & 2))
                    p.noteFamilyActivity(start+ns,awdl_peer::Input::FamilyRootRole::FrameSign);
            });
        }
    }
    if (body) mbuf_freem(body);
    manager->release();
    vif->release();
}

// A standalone withdrawal can reenter the same teardown callbacks as input.
void AirportItlwm::finishPeerCalls()
{
    peerThread = nullptr;
    getCommandGate()->commandWakeup(&peerThread);
    if (deferredTerminate) {
        auto *vif = deferredTerminate;
        deferredTerminate = nullptr;
        if (vif->pendingWillTerminate) {
            vif->pendingWillTerminate = false;
            vif->IO80211P2PInterface::willTerminate(this, vif->willTerminateOptions);
        }
        if (vif->pendingTerminate) {
            vif->pendingTerminate = false;
            vif->IO80211P2PInterface::terminate(vif->terminateOptions);
        }
        vif->release();
    }
    if (deferredDetach) {
        auto *vif = deferredDetach;
        deferredDetach = nullptr;
        vif->detach(this);
        vif->release();
    }
    if (deferredStop) {
        auto *provider = deferredStop;
        deferredStop = nullptr;
        finishPeerStop(provider);
        provider->release();
    }
}

bool AirportItlwm::drainAwdlData(uint64_t start)
{
    // The gated current VIF owns Ethernet demux. ifnet_input
    // consumes the packet on both success and error.
    auto &queue = peerHal->dataInput;
    // Batch only terminal MPDU failures on the gated VIF.
    if (peerHal->nanOutputErrors && fAWDLInterface && peerManager(fAWDLInterface)) {
        const auto errors = peerHal->nanOutputErrors;
        if (!ifnet_stat_increment_out(fAWDLInterface->getIfnet(),0,0,errors))
            peerHal->nanOutputErrors -= errors;
    }
    // Frames the reorder windows released while the queue was full follow at the pace of
    // this pass, and a window that only waits is aged here.
    if (AWDL_PART_DRAIN_PACE) peerHal->ageReorderWindows();
    const unsigned budget = AWDL_PART_DRAIN_PACE ? awdl_peer::dataDrainBudget : awdl_peer::drainBudget;
    for (unsigned i=0; i<budget && queue.depth && !awdlStopping; ++i) {
        DataHandoff handoff{};
        handoff.item = queue.pop();
        handoff.packet = handoff.item.packet;
        if (!packetIsWhole(handoff) || !sessionAllowsHandoff(handoff) || !senderStillKnown(handoff)) continue;
        handUpToStack(handoff);
        if (peerTimeNs()-start >= awdl_peer::sliceNs) break;
    }
    if (AWDL_PART_DRAIN_PACE) peerHal->ageReorderWindows();
    if (llwNotes.due()) publishLowLatency();
    return queue.depth != 0;
}

/* Only a whole packet with its header goes to the stack. Any other is counted and, where
 * that is safe, freed. */
bool AirportItlwm::packetIsWhole(DataHandoff &handoff)
{
    auto &queue = peerHal->dataInput;
    const bool freed = !handoff.packet || mbuf_type(handoff.packet) == MBUF_TYPE_FREE;
    const bool headed = !freed && (mbuf_flags(handoff.packet) & MBUF_PKTHDR);
    size_t chain = 0;
    unsigned parts = 0;
    if (headed) for (auto part = handoff.packet; part && parts < 64; part = mbuf_next(part), ++parts) chain += mbuf_len(part);
    const auto sound = awdl_data::handUp(headed,freed,headed && mbuf_nextpkt(handoff.packet),headed ? mbuf_pkthdr_len(handoff.packet) : 0,
                                         parts < 64 ? chain : size_t(-1),parts);
    if (sound != awdl_data::HandUp::Sound) {
        ++queue.unsound[unsigned(sound)];
        queue.finish(handoff.item,false);
        if (awdl_data::handUpFree(sound)) { mbuf_setnextpkt(handoff.packet,nullptr); mbuf_freem(handoff.packet); }
        ++queue.drops;
        queue.reject(awdl_data::RxDrop::Handoff);
        return false;
    }
    return true;
}

/* A frame is handed on while the session it was taken in still counts: inside it, within
 * the bounds of its tail, or, on the NAN link, while the arm is up. It must be for the
 * interface that is current now. */
bool AirportItlwm::sessionAllowsHandoff(DataHandoff &handoff)
{
    auto &queue = peerHal->dataInput;
    handoff.header = static_cast<uint8_t *>(mbuf_data(handoff.packet));
    auto &activeTx = peerHal->activeTx;
    auto &coverage = activeTx.coverageTrial.coverage;
    uint64_t stamp = 0;
    handoff.vif = fAWDLInterface;
    // The device clock is read once, and only for a frame whose session can still count.
    bool read = false, stamped = false;
    auto clock = [&] {
        if (!read) {
            read = true;
            stamped = activeTx.live && !activeTx.pause.active() && !peerHal->privateRx.closing &&
                peerHal->readExtendedGP2(activeTx.lastClock,stamp);
        }
        return stamped;
    };
    const bool known = handoff.item.session && (handoff.item.session == coverage.request || handoff.item.session == coverage.previousRequest);
    handoff.current = peerHal->privateRx.session == 2 && handoff.item.session == coverage.request && clock() && coverage.live(stamp);
    // A frame taken in the tail of its session is handed on within the bounds of that
    // session, which has ended by now and may have a successor.
    const bool tail = !handoff.current && handoff.item.tail && known && clock() && coverage.tailHandoff(handoff.item.session,stamp);
    // A frame taken inside its session and still queued when the session ended was
    // acknowledged on the air like the others. It is handed on by the same bounds.
    handoff.late = AWDL_PART_LATE_HANDOFF && !handoff.current && !handoff.item.tail && known && clock() &&
        coverage.tailHandoff(handoff.item.session,stamp);
    // On the NAN link a frame the firmware acknowledged is handed
    // on while the arm is up, whatever became of the session it was taken in.
    const bool link = AWDL_PART_NAN_AWDL && !(handoff.current || tail || handoff.late) && activeTx.live && !activeTx.pause.active() &&
        !peerHal->privateRx.closing && !peerHal->privateRx.latch;
    if (link) ++queue.linkHanded;
    const bool sessionCounts = handoff.current || tail || handoff.late || link;
    const bool interfaceCurrent = handoff.vif && peerManager(handoff.vif) &&
        !memcmp(handoff.vif->requestedAddress.octet,peerHal->privateRx.vif,6);
    // Our address, a group for a frame taken for its group, or the group the driver gave a
    // peer's answer to us alone: awdl_data::handoffOwner() has the rule.
    const bool takenForGroup = handoff.item.aggregate || handoff.item.baSubframe || handoff.item.group;
    const auto owner = interfaceCurrent ?
        awdl_data::handoffOwner(handoff.header,handoff.vif->requestedAddress.octet,takenForGroup) : awdl_data::HandoffOwner::Foreign;
    if (!sessionCounts || !interfaceCurrent || owner == awdl_data::HandoffOwner::Foreign) {
        if (sessionCounts && interfaceCurrent) ++queue.handoffForeign;
        // Finish split SNs only after successful ifnet handoff.
        queue.finish(handoff.item,false);
        mbuf_freem(handoff.packet);
        ++queue.outside;
        queue.reject(awdl_data::RxDrop::Outside); // The saved grant expired before handoff.
        countHandoffDropped(handoff);
        return false;
    }
    handoff.answerSentToGroup = owner == awdl_data::HandoffOwner::AnswerSentToGroup;
    return true;
}

/* Counts a refused frame by what it was: one taken in the tail of its session, or one
 * that waited past its session. */
void AirportItlwm::countHandoffDropped(DataHandoff &handoff)
{
    auto &queue = peerHal->dataInput;
    if (handoff.item.tail) ++queue.tailHandoff[2];
    else if (!handoff.current) ++queue.lateHandoff[1];
}

/* The sender must still be the data peer the frame was taken from. */
bool AirportItlwm::senderStillKnown(DataHandoff &handoff)
{
    auto &queue = peerHal->dataInput;
    // Include deferred handoff in the per-station Unknown accounting.
    const auto source = peerHal->dataPeerToken(handoff.header+6,handoff.item.peer,ItlIwx::DataCheck::Recheck);
    // A peer swap can invalidate a queued group frame. An answer the driver built stands
    // for any peer it knows, not for the link's alone.
    const bool changedPeer = handoff.item.group && !handoff.item.made && !peerHal->nanGroupPeer(handoff.header+6);
    if (source != handoff.item.peer || changedPeer) {
        queue.finish(handoff.item,false);
        mbuf_freem(handoff.packet);
        ++queue.unknown;
        queue.reject(awdl_data::RxDrop::Unknown);
        countHandoffDropped(handoff);
        return false;
    }
    return true;
}

/* Gives the frame to the interface. The stack consumes the packet on success and on
 * error, so what is needed afterwards is read before. */
void AirportItlwm::handUpToStack(DataHandoff &handoff)
{
    auto &queue = peerHal->dataInput;
    if (handoff.item.tail) ++queue.tailHandoff[handoff.current ? 0 : 1];
    else if (handoff.late) ++queue.lateHandoff[0];
    auto net = handoff.vif->getIfnet();
    // Save only the numeric type before ifnet consumes the mbuf.
    const uint16_t type = (handoff.header[12]<<8)|handoff.header[13];
    // Snapshot the IPv6 header before ifnet consumes the validated Ethernet frame.
    uint8_t ipv6[40]{};
    const bool hasIPv6 = type == 0x86dd && mbuf_pkthdr_len(handoff.packet) >= 14+sizeof(ipv6) &&
        mbuf_copydata(handoff.packet,14,sizeof(ipv6),ipv6) == 0;
    // A frame for an address of the low-latency interface goes to that one.
    const auto way = lowLatencyWay(type,hasIPv6 ? ipv6 : nullptr);
    // The native interface takes a copy. A frame that is its alone ends here.
    if (auto *native = fLlwNative; native && way != awdl_llw::Way::Awdl) {
        const bool given = native->deliver(handoff.packet);
        if (way == awdl_llw::Way::LowLatency) {
            struct ifnet_stat_increment_param stats{};
            stats.packets_in = 1;
            stats.bytes_in = static_cast<u_int32_t>(mbuf_pkthdr_len(handoff.packet));
            queue.finish(handoff.item,given);
            mbuf_freem(handoff.packet);
            if (!given) { ++queue.drops; queue.reject(awdl_data::RxDrop::Handoff); }
            else noteHandedUp(handoff,stats,type,hasIPv6,ipv6); // the peer was heard, whichever interface took it
            return;
        }
    } else
    if (way != awdl_llw::Way::Awdl) lowLatencyTake(handoff.packet,way,net);
    struct ifnet_stat_increment_param stats{};
    stats.packets_in = 1;
    stats.bytes_in = mbuf_pkthdr_len(handoff.packet);
    mbuf_pkthdr_setrcvif(handoff.packet,net);
    mbuf_pkthdr_setheader(handoff.packet,handoff.header);
    mbuf_adj(handoff.packet,14);
    const bool accepted = ifnet_input(net,handoff.packet,&stats) == 0;
    queue.finish(handoff.item,accepted);
    if (!accepted) { ++queue.drops; queue.reject(awdl_data::RxDrop::Handoff); }
    else noteHandedUp(handoff,stats,type,hasIPv6,ipv6);
}

/* The stack took the frame: counted, timed, and noted for the peer that sent it. */
void AirportItlwm::noteHandedUp(DataHandoff &handoff, const ifnet_stat_increment_param &stats, uint16_t type, bool hasIPv6, const uint8_t *ipv6)
{
    auto &queue = peerHal->dataInput;
    ++queue.delivered;
    queue.bytes += stats.bytes_in;
    if (handoff.item.group) ++queue.groupRx.handed;
    if (handoff.answerSentToGroup) ++queue.answersHandedAsGroup;
    if (handoff.item.at) { // How long the frame waited for this hand-over.
        const uint64_t handed = peerTimeNs();
        bool waiting = false;
        peerHal->withPeer([&](auto &) { waiting = peerHal->dataQueue.depth != 0; });
        queue.handoff(unsigned(stats.bytes_in),handed > handoff.item.at ? (handed-handoff.item.at)/1000 : 0,waiting);
    }
    // Timestamp only bytes accepted by awdl0 on the current arm.
    peerHal->withPeer([&](auto &peer) {
        if (!peer.txTrial) return;
        if (handoff.item.group) return; // A group frame says nothing of data for us.
        // Attribute a successful ifnet handoff using the validated token.
        const auto now = peerTimeNs();
        peer.recentDelivery.add(now,stats.bytes_in);
        auto &sender = peer.dataPeers.peers[handoff.item.peer%32];
        if (sender.token == handoff.item.peer) {
            sender.deliveredNs = now;
            if (hasIPv6) peer.dataPeers.noteIdentity(sender,ipv6,peer.armEpoch,now);
            if (auto *station = peerHal->peerStationFor(sender.ta))
                if (station->token == handoff.item.peer) station->deliveredNs = now;
        }
    });
    ++queue.types[awdl_data::typeBin(type)];
    queue.deliveredTypes.record(type);
}
void AirportItlwm::peerDrain(IOTimerEventSource *sender)
{
    // Opening work precedes recovery publication and never drains frames.
    const auto entry = peerTimeNs();
    if (peerHal && peerHal->openingTimer == sender) {
        using Result = awdl_report::WakeResult;
        const bool gated = awdlWorkLoop->inGate();
        const auto result = !gated ? Result::OutsideGate : awdlStopping ? Result::Stopping :
            awdlWorkLoop->onThread() ? Result::WorkLoopThread : peerThread ? Result::OwnerInFamily : Result::Serviced;
        const auto deadline = gated ? peerHal->openingDeadlineNs : 0;
        const auto edge = gated ? peerHal->openingEdgeNs : 0;
        uint64_t spinOpening = 0;
        bool spinRootOpening = false;
        peerHal->withPeer([&](auto &p) {
            // Only the unowned gated timer can spend this grant's spin.
            const auto &shadow = p.shadow;
            if (result == Result::Serviced && deadline && awdl_peer::nearOpening(entry, edge) &&
                shadow.phase == awdl_shadow::Listening && shadow.reportGates.openingScheduled &&
                !shadow.reportGates.spinNs && !shadow.reportGates.posted)
                spinOpening = shadow.w.opening;
            // The root's own report is posted at the true opening of its window as well.
            spinRootOpening = result == Result::Serviced && deadline && awdl_peer::nearOpening(entry, edge) &&
                p.rootReport.phase == awdl_peer::Input::RootReport::Scheduled && p.rootReport.openingHostNs == edge;
            auto &wake = p.report.evidence.wake;
            wake.lastResult = result;
            awdl_prediction::increment(wake.results[unsigned(result)]);
            if (deadline) {
                wake.timer.sample(int64_t(entry) - int64_t(deadline));
                wake.edge.sample(int64_t(entry) - int64_t(edge));
            }
        });
        if (!deadline) return;
        peerHal->openingDeadlineNs = 0;
        if (result == Result::OwnerInFamily) {
            const auto retry = awdl_peer::openingRetry(entry, edge, entry < edge ? edge : entry + 32000);
            if (retry) awdl_peer::armOpening(*peerHal, edge, retry);
        }
        if (result != Result::Serviced) return;
        if (spinRootOpening && !spinOpening) {
            uint64_t stop;
            do { stop = peerTimeNs(); } while (stop < edge);
        }
        if (spinOpening) {
            // The work-loop gate excludes a new family owner. Hold no peer lock here.
            const auto start = peerTimeNs();
            if (start < edge) {
                uint64_t stop;
                do { stop = peerTimeNs(); } while (stop < edge);
                peerHal->withPeer([&](auto &p) {
                    if (p.shadow.w.opening == spinOpening && p.shadow.reportGates.openingScheduled)
                        p.shadow.reportGates.spinNs = stop - start;
                });
            }
        }
        peerThread = current_thread();
        serviceReport(edge);
        publishNoRole();
        finishPeerCalls();
        return;
    }
    if (peerHal && peerHal->peerTimer == sender && awdlWorkLoop->inGate()) peerHal->peerWakeNs = 0;
    // If this wake fires while the owner sleeps in the family, retry on this timer.
    if (peerThread && !awdlStopping && peerHal && peerHal->peerTimer == sender &&
        awdlWorkLoop->inGate() && !awdlWorkLoop->onThread()) {
        bool active = false;
        peerHal->withPeer([&](awdl_peer::Input &p) { active = p.rearm.tracking || p.rearm.used; });
        if (active) awdl_peer::wakePeer(*peerHal, peerTimeNs(), 1000000);
    }
    if (awdlStopping || !peerHal || peerHal->peerTimer != sender || peerThread ||
        !awdlWorkLoop->inGate() || awdlWorkLoop->onThread()) return;
    peerThread = current_thread();
    serviceStationRearm();
    serviceReport();
    publishNoRole();
    serviceRealTimeEntry();
    // The native interface's sending place, while its rings were not there yet.
    if (auto *native = fLlwNative; native && __atomic_load_n(&native->up, __ATOMIC_RELAXED) &&
        (native->pushState == awdl_llw::PushNotTried || native->pushState == awdl_llw::PushNoRing)) {
        native->hookPush();
        if (native->pushState == awdl_llw::PushHooked) publishLowLatency();
    }
    uint64_t start = peerTimeNs();
    const bool moreData = peerHal->activeTx.live && drainAwdlData(start);
    for (unsigned i = 0; i < awdl_peer::drainBudget && !awdlStopping; ++i) {
        bool popped = false;
        peerHal->withPeer([&](awdl_peer::Input &p) { popped = p.pop(peerScratch); });
        if (!popped) break;
        peerDeliver();
        bzero(&peerScratch, sizeof(peerScratch));
        if (deferredTerminate || deferredDetach || peerTimeNs() - start >= awdl_peer::sliceNs) break;
    }
    // A teardown may have entered while native input temporarily opened the gate.
    if (reportVif) {
        bool pending = false;
        peerHal->withPeer([&](awdl_peer::Input &p) { pending = p.report.withdraw; });
        if (pending) withdrawReport();
    }
    finishPeerCalls();
    if (awdlStopping || !peerHal) return;
    bool more = false;
    peerHal->withPeer([&](awdl_peer::Input &p) { more = p.depth != 0; });
    more |= moreData;
    if (more && !awdlStopping && peerHal->peerTimer == sender) awdl_peer::wakePeer(*peerHal, peerTimeNs(), 1000);
}
#endif

/* What the report without a role did, for the registry: one line, at most once a second
 * and only when a number changed. Read with `ioreg -l | grep KittiwakeNoRoleNotes`. */
void AirportItlwm::publishNoRole()
{
    uint64_t why[8]{}, blocked[10]{}, start[16]{}, lone[3]{}, named[3]{};
    uint64_t released = 0;
    peerHal->withPeer([&](awdl_peer::Input &p) {
        memcpy(why,p.rootReport.noRoleWhy,sizeof(why));
        memcpy(blocked,p.rootReport.noRoleBlocked,sizeof(blocked));
        memcpy(start,p.rootReport.startSlots,sizeof(start));
        memcpy(lone,p.familyRoot.loneStarts,sizeof(lone));
        memcpy(named,p.familyRoot.loneNamed,sizeof(named));
        released = p.followingMasterReleased;
    });
    const auto now = peerTimeNs();
    uint64_t sum = released;
    for (auto n : why) sum += n;
    for (auto n : blocked) sum += n;
    for (auto n : start) sum += n;
    for (auto n : lone) sum += n;
    const unsigned reasons = unsigned(awdl_session::WindowReject::Count);
    for (unsigned i=0; i<reasons; ++i) sum += peerHal->startRefused[i];
    sum += peerHal->startIdle;
    if (sum == noRolePublished || (noRolePublishedNs && now-noRolePublishedNs < 1000000000ULL)) return;
    noRolePublished = sum;
    noRolePublishedNs = now;
    char text[512];
    int used = snprintf(text,sizeof(text),"due=%llu noFamily=%llu noClock=%llu notLive=%llu address=%llu noWindow=%llu scheduled=%llu posted=%llu released=%llu blocked=",
             why[0]+why[1]+why[2]+why[3],why[1],why[2],why[3],why[4],why[5],why[6],why[7],released);
    for (unsigned i=0; i<10 && used > 0 && size_t(used)+24 < sizeof(text); ++i)
        used += snprintf(text+used,sizeof(text)-used,"%llu,",blocked[i]);
    if (used > 0 && size_t(used)+16 < sizeof(text)) used += snprintf(text+used,sizeof(text)-used," start=");
    for (unsigned i=0; i<16 && used > 0 && size_t(used)+24 < sizeof(text); ++i)
        used += snprintf(text+used,sizeof(text)-used,"%llu,",start[i]);
    // The refused windows by reason, only the reasons met: index:count.
    if (used > 0 && size_t(used)+16 < sizeof(text)) used += snprintf(text+used,sizeof(text)-used," refused=");
    for (unsigned i=0; i<reasons && used > 0 && size_t(used)+24 < sizeof(text); ++i)
        if (peerHal->startRefused[i]) used += snprintf(text+used,sizeof(text)-used,"%u:%u,",i,peerHal->startRefused[i]);
    if (used > 0 && size_t(used)+40 < sizeof(text))
        used += snprintf(text+used,sizeof(text)-used," idle=%u terms=0x%x",peerHal->startIdle,peerHal->startIdleTerms);
    // Frames for the real-time peer built alone, slots that took one, slots that did not.
    if (used > 0 && size_t(used)+72 < sizeof(text))
        used += snprintf(text+used,sizeof(text)-used," lone=%llu,%llu,%llu",static_cast<unsigned long long>(lone[0]),
                         static_cast<unsigned long long>(lone[1]),static_cast<unsigned long long>(lone[2]));
    // Whom the family's entry named in those frames: the peer as root, as master, another.
    if (used > 0 && size_t(used)+72 < sizeof(text))
        used += snprintf(text+used,sizeof(text)-used," named=%llu,%llu,%llu",static_cast<unsigned long long>(named[0]),
                         static_cast<unsigned long long>(named[1]),static_cast<unsigned long long>(named[2]));
    // The trial's switch and the passes in which it kept the master.
    if (used > 0 && size_t(used)+48 < sizeof(text))
        used += snprintf(text+used,sizeof(text)-used," follow=%u,%llu",peerHal->startFollows ? 1 : 0,
                         static_cast<unsigned long long>(peerHal->startFollowKept));
    setProperty("KittiwakeNoRoleNotes",text);
}
