// SPDX-License-Identifier: GPL-2.0
// Operator control of the AWDL arm through registry properties.
// Holds AirportItlwm::setProperties(), which takes an "arm" or "disarm" request from an
// administrator, validates it and passes it to the HAL, and the helper that compares the
// requested UUID with the one of this loaded image. Included at the end of AirportItlwm.cpp.
#include "AwdlArmRequest.hpp"
extern "C" kmod_info_t kmod_info;

// Match the operator request to the UUID of this loaded image: walk the Mach-O load
// commands of the kext to its LC_UUID.
static bool loadedImageMatches(const OSData *uuid)
{
    if (!uuid || uuid->getLength() != 16 || !kmod_info.address ||
        kmod_info.size < sizeof(mach_header_64)) return false;
    const auto *image = reinterpret_cast<const mach_header_64 *>(kmod_info.address);
    if (image->magic != MH_MAGIC_64 || image->sizeofcmds > kmod_info.size-sizeof(*image)) return false;
    auto *cursor = reinterpret_cast<const uint8_t *>(image+1);
    size_t left = image->sizeofcmds;
    for (unsigned i = 0; i < image->ncmds && left >= sizeof(load_command); ++i) {
        const auto *command = reinterpret_cast<const load_command *>(cursor);
        if (command->cmdsize < sizeof(*command) || command->cmdsize > left) return false;
        if (command->cmd == LC_UUID && command->cmdsize == sizeof(uuid_command))
            return !memcmp(reinterpret_cast<const uuid_command *>(cursor)->uuid,uuid->getBytesNoCopy(),16);
        cursor += command->cmdsize;
        left -= command->cmdsize;
    }
    return false;
}

IOReturn AirportItlwm::setProperties(OSObject *properties)
{
    // Userland checks boot identity; the kernel binds each arm to its challenge.
    using Stage = awdl_tx::SetterRefusal;
    auto *dict = OSDynamicCast(OSDictionary, properties);
    // An administrator switches the low-latency interface on or off for this
    // boot (AwdlLowLatency.hpp). The interface itself is made when the family's services
    // ask for it the next time, and one that exists stays until they give it back.
    if (dict && dict->getCount() == 1 && dict->getObject(awdl_llw::switchKey)) {
        auto *on = OSDynamicCast(OSBoolean, dict->getObject(awdl_llw::switchKey));
        if (!on) return kIOReturnBadArgument;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            llwNotes.allowed = on->isTrue();
            publishLowLatency();
            return kIOReturnSuccess;
        });
    }
    // A test asks for the AWDL link on 149 where the profile releases the channel
    // for sending, whatever the family plans. The link takes it when it next starts.
    if (dict && dict->getCount() == 1 && dict->getObject(awdl_llw::link149Key)) {
        auto *on = OSDynamicCast(OSBoolean, dict->getObject(awdl_llw::link149Key));
        if (!on) return kIOReturnBadArgument;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            if (!peerHal) return kIOReturnNotReady;
            peerHal->linkTest149 = on->isTrue();
            return kIOReturnSuccess;
        });
    }
    // A trial. Beside a station outside 36 to 48 the family is told 44 and the
    // radio does on 149 what the family plans for 44, where the profile releases 149 for
    // sending. Off after every start. The family asks for the channels again by the reminder.
    if (dict && dict->getCount() == 1 && dict->getObject(awdl_llw::alias149Key)) {
        auto *on = OSDynamicCast(OSBoolean, dict->getObject(awdl_llw::alias149Key));
        if (!on) return kIOReturnBadArgument;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            if (!peerHal) return kIOReturnNotReady;
            peerHal->withPeer([&](awdl_peer::Input &) { peerHal->awdlChannels.aliasOffer = on->isTrue(); });
            return kIOReturnSuccess;
        });
    }
    // A second trial on the alias. The link on 6 beside a station outside 36 to 48,
    // where the device holds 6 as a channel to send on. Off after every start.
    if (dict && dict->getCount() == 1 && dict->getObject(awdl_llw::alias6Key)) {
        auto *on = OSDynamicCast(OSBoolean, dict->getObject(awdl_llw::alias6Key));
        if (!on) return kIOReturnBadArgument;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            if (!peerHal) return kIOReturnNotReady;
            peerHal->withPeer([&](awdl_peer::Input &) { peerHal->awdlChannels.alias6Offer = on->isTrue(); });
            return kIOReturnSuccess;
        });
    }
    // The slots in which the sequence of that trial names 149. Takes effect with the next frame.
    if (dict && dict->getCount() == 1 && dict->getObject(awdl_llw::list149Key)) {
        auto *slots = OSDynamicCast(OSNumber, dict->getObject(awdl_llw::list149Key));
        if (!slots || slots->unsigned32BitValue() > 15) return kIOReturnBadArgument;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            if (!peerHal) return kIOReturnNotReady;
            peerHal->linkList149 = uint8_t(slots->unsigned32BitValue());
            return kIOReturnSuccess;
        });
    }
    // A trial. The stream's packets leave over the station for the address the peer
    // has in the station's network; 0 ends it. Off after every start.
    if (dict && dict->getCount() == 1 && dict->getObject(awdl_llw::stationKey)) {
        auto *to = OSDynamicCast(OSNumber, dict->getObject(awdl_llw::stationKey));
        if (!to || (to->unsigned64BitValue() && !awdl_llw::stationAddress(to->unsigned64BitValue()))) return kIOReturnBadArgument;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            uint8_t octets[6];
            for (unsigned i = 0; i < 6; ++i) octets[i] = uint8_t(to->unsigned64BitValue() >> (8 * i));
            auto *stats = fHalService ? fHalService->get80211Controller()->ic_ac.ac_if.netStat : nullptr;
            llwNotes.stationSent = stats ? stats->outputPackets : 0;
            llwNotes.stationFailed = stats ? stats->outputErrors : 0;
            __atomic_store_n(&llwNotes.viaStation, uint64_t(0), __ATOMIC_RELAXED);
            __atomic_store_n(&llwNotes.viaStationRefused, uint64_t(0), __ATOMIC_RELAXED);
            __atomic_store_n(&llwStation, to->unsigned64BitValue() ? awdl_llw::packPeer(octets) : uint64_t(0), __ATOMIC_RELEASE);
            publishLowLatency();
            return kIOReturnSuccess;
        });
    }
    // A probe. A group of ours on 149 beside the station and the link, beacon
    // only (GroupProbe.hpp). Off after every start.
    if (dict && dict->getCount() == 1 && dict->getObject(group_probe::key)) {
        // A number names the order of the steps (1 is the record's), 0 or false ends it.
        auto *on = OSDynamicCast(OSBoolean, dict->getObject(group_probe::key));
        auto *number = OSDynamicCast(OSNumber, dict->getObject(group_probe::key));
        if ((!on && !number) || (number && number->unsigned32BitValue() > group_probe::Orders && number->unsigned32BitValue() != group_probe::HoldNan && number->unsigned32BitValue() != group_probe::FreeNan)) return kIOReturnBadArgument;
        const unsigned order = number ? number->unsigned32BitValue() : on->isTrue() ? 1 : 0;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            if (!peerHal) return kIOReturnNotReady;
            peerHal->groupProbeAsk(order);
            return kIOReturnSuccess;
        });
    }
    // How the stream's packets leave (awdl_data::Stream), for a trial.
    if (dict && dict->getCount() == 1 && dict->getObject(awdl_llw::formKey)) {
        auto *form = OSDynamicCast(OSNumber, dict->getObject(awdl_llw::formKey));
        if (!form || form->unsigned32BitValue() >= awdl_data::Streams) return kIOReturnBadArgument;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            if (!peerHal) return kIOReturnNotReady;
            peerHal->llwStream = form->unsigned32BitValue();
            publishLowLatency();
            return kIOReturnSuccess;
        });
    }
    // Whether the slots 0 and 8 follow the peer to the station's channel.
    if (dict && dict->getCount() == 1 && dict->getObject(awdl_llw::slotsKey)) {
        auto *slots = OSDynamicCast(OSNumber, dict->getObject(awdl_llw::slotsKey));
        if (!slots || slots->unsigned32BitValue() > 3) return kIOReturnBadArgument;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            if (!peerHal) return kIOReturnNotReady;
            peerHal->llwSocialSlots = (slots->unsigned32BitValue() & 1) != 0;
            peerHal->llwSmallBundles = (slots->unsigned32BitValue() & 2) != 0;
            publishLowLatency();
            return kIOReturnSuccess;
        });
    }
    // A trial (awdl_llw::startFollowsKey), off after every start.
    if (dict && dict->getCount() == 1 && dict->getObject(awdl_llw::startFollowsKey)) {
        auto *on = OSDynamicCast(OSNumber, dict->getObject(awdl_llw::startFollowsKey));
        if (!on || on->unsigned32BitValue() > 1) return kIOReturnBadArgument;
        if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess)
            return kIOReturnNotPrivileged;
        return withAwdlGate([&]() -> IOReturn {
            if (!peerHal) return kIOReturnNotReady;
            peerHal->startFollows = on->unsigned32BitValue() != 0;
            publishNoRole();
            return kIOReturnSuccess;
        });
    }
    if (!dict || !ArmSetterRequest::addressed(*dict)) return super::setProperties(properties);
    if (IOUserClient::clientHasPrivilege(current_task(),kIOClientPrivilegeAdministrator) != kIOReturnSuccess) {
        // Leave publication to the next snapshot for unprivileged callers.
        setterDiagnostics.record(Stage::Session);
        return kIOReturnNotPrivileged;
    }

    bool entered = false;
    const auto result = withAwdlGate([&]() -> IOReturn {
        entered = true;
        const ArmSetterRequest request(*dict);
        auto stage = request.validate(loadedImageMatches);
        // Publish the HAL predicate only with the request that produced it.
        auto predicate = awdl_tx::ArmNotReady::None;
        IOReturn status = kIOReturnBadArgument;
        if (stage == Stage::None) {
            status = kIOReturnNotReady;
            if (!awdlStopping && peerHal)
                status = peerHal->handleArmRequest(request.action->isEqualTo("arm"),
                                         request.nonce->unsigned64BitValue(),
                                         request.sequence->unsigned64BitValue(),predicate
                                         // The HAL invokes this after validating the ticket.
                                         ,{this,[](void *ctx) { static_cast<AirportItlwm *>(ctx)->takePassiveReport(); }}
                                         );
            if (status != kIOReturnSuccess)
                stage = status == kIOReturnNotPermitted ? Stage::Session : Stage::NotReady;
        }
        if (stage != Stage::None) setterDiagnostics.record(stage,predicate);
        if (!awdlStopping && peerHal && peerHal->com.sc_pcitag) peerHal->rxPublish();
        return status;
    });
    if (!entered) setterDiagnostics.record(Stage::NotReady);
    return result;
}
