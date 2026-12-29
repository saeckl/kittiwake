// SPDX-License-Identifier: GPL-2.0
// Why the controller refused a request to arm the AWDL path.
// Holds the refusal stages, the readiness predicates behind a NotReady refusal, the owner
// that settles passive reports, and SetterDiagnostics: one atomic word with the last stage,
// its predicate and a count, so that refusals are counted even before the AWDL workloop is
// ready. The controller in AirportItlwm.hpp owns the diagnostics; ItlIwx.hpp and
// AwdlArmRequest.hpp include this file.
#pragma once
#include <stdint.h>

namespace awdl_tx {
enum class SetterRefusal : uint8_t {
    None = 0, Key = 1, BootForm = 2, BootCaptureMismatch = 3, KeyCount = 4,
    ActionNonce = 5, Image = 6, Session = 7, NotReady = 8
};

// The first failed HAL readiness predicate is recorded with its setter refusal.
// The retained VIF owner settles passive indications only after ticket admission.
struct PassiveReportOwner {
    void *context = nullptr;
    void (*settle)(void *) = nullptr;
};
enum class ArmNotReady : uint8_t {
    None, Worker, Vif, Timers, RxHealth, Lifetime, ShadowChannel, Stage, Session,
    Busy, Retired, Dma, StationRearm, TxVersions, PeerReason, RemovalWait
};

struct SetterDiagnostics {
    // Publish stage, predicate and count from one load, including refusals outside the gate.
    uint64_t packed = 0;
    uint64_t snapshot() const { return __atomic_load_n(&packed, __ATOMIC_RELAXED); }

    void record(SetterRefusal stage, ArmNotReady predicate = ArmNotReady::None) {
        auto old = snapshot();
        uint64_t next;
        do {
            next = ((old >> 16) + 1) << 16 | uint64_t(predicate) << 8 | uint8_t(stage);
        } while (!__atomic_compare_exchange_n(&packed, &old, next, false,
                                               __ATOMIC_RELAXED, __ATOMIC_RELAXED));
    }
};
}
