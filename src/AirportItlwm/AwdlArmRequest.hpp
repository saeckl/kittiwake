// SPDX-License-Identifier: GPL-2.0
// Decode and validate the operator's five typed property-list keys.
// ArmSetterRequest reads the keys from a property dictionary, tells whether a dictionary is
// meant for this setter at all, and names the first check a request fails.
// AirportItlwm::setProperties() in AwdlArmControl.inc uses it.
#pragma once
#include "../itlwm/hal_iwx/AwdlArmSetter.hpp"

struct ArmSetterRequest {
    const OSString *action;
    const OSData *image;
    const OSNumber *nonce;
    const OSData *boot;
    const OSNumber *sequence;
    unsigned count;

    explicit ArmSetterRequest(const OSDictionary &dict)
        : action(OSDynamicCast(OSString, dict.getObject("T2aAction"))),
          image(OSDynamicCast(OSData, dict.getObject("T2aUUID"))),
          nonce(OSDynamicCast(OSNumber, dict.getObject("T2aBootNonce"))),
          boot(OSDynamicCast(OSData, dict.getObject("T2aBootUUID"))),
          sequence(OSDynamicCast(OSNumber, dict.getObject("T2aArmSequence"))),
          count(dict.getCount()) {}

    static bool addressed(const OSDictionary &dict) {
        return dict.getObject("T2aAction") || dict.getObject("T2aUUID") ||
               dict.getObject("T2aBootNonce") || dict.getObject("T2aBootUUID") ||
               dict.getObject("T2aArmSequence");
    }

    awdl_tx::SetterRefusal validate(bool (*imageMatches)(const OSData *)) const {
        using Stage = awdl_tx::SetterRefusal;
        if (!action || !image || !nonce || !boot || !sequence) return Stage::Key;
        // The boot UUID has the text form 8-4-4-4-12 hexadecimal digits.
        if (boot->getLength() != 36) return Stage::BootForm;
        const auto *bytes = static_cast<const uint8_t *>(boot->getBytesNoCopy());
        for (unsigned i = 0; i < 36; ++i) {
            const auto c = bytes[i];
            if (i == 8 || i == 13 || i == 18 || i == 23) {
                if (c != '-') return Stage::BootForm;
            } else if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
                         (c >= 'A' && c <= 'F'))) return Stage::BootForm;
        }
        if (count != 5) return Stage::KeyCount;
        if (!nonce->unsigned64BitValue() || !(action->isEqualTo("arm") || action->isEqualTo("disarm")))
            return Stage::ActionNonce;
        return imageMatches(image) ? Stage::None : Stage::Image;
    }
};
