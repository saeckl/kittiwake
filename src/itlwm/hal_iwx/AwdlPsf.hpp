// SPDX-License-Identifier: GPL-2.0
// Build the frame of a PSF, the AWDL sync action frame, around a TLV stream.
// Holds the types that describe one launch (revision, identities, the common window, the
// dispatch time and the sequence number) and finishFrame(), which checks them and writes
// the 802.11 header, the AWDL action header and the countdown fields of the sync TLV in
// front of and into a stream that the prefix builder has placed at byte 40. Also holds
// resetInPlace() for large records. Included by AwdlRootClock.hpp, AwdlAirElection.hpp and
// AwdlDataTx.hpp, and through them by the whole AWDL transmit path.
#pragma once
#include "AwdlPrediction.hpp"

namespace awdl_tx {
constexpr unsigned tu = 1024, maxMpdu = 2304;
// Return an object to its default state without a temporary. `object = {}` first builds
// the default value on the stack, which for our larger records is kilobytes of a 16 KB
// kernel stack.
struct InPlace { void *storage; };
}
inline void *operator new(size_t, awdl_tx::InPlace where) noexcept { return where.storage; }
namespace awdl_tx {
template<class T> inline void resetInPlace(T &object) {
    object.~T();
    new (InPlace{&object}) T{};
}
// SET 129 byte 6 was 1 across four boots. Its meaning is unknown.
constexpr uint8_t observedPlanByte6 = 1;
struct Identity { uint8_t bytes[6]; };
inline bool individual(const Identity &a) {
    const Identity zero{};
    return !(a.bytes[0] & 1) && memcmp(a.bytes, zero.bytes, 6);
}
struct Revision {
    uint64_t generation, epoch, replacement;
    bool matches(const Revision &r) const {
        return generation && epoch && replacement && generation == r.generation &&
            epoch == r.epoch && replacement == r.replacement;
    }
};
struct Template151 {
    const uint8_t *bytes;  // Synchronous view of the caller's validated, owned copy.
    size_t size;
    Revision revision;
};
struct CommonWindow {
    uint64_t opening; // EAW opening on the extended, same-generation GP2 timeline
    uint16_t firstAw, periodTu, commonTu, afTu;
    uint8_t presence;
};
enum class Timing { Undecided, DispatchLocal };
struct Launch {
    Revision revision;
    Identity local, bssid, root;
    CommonWindow window;
    uint64_t dispatch, anchor;
    uint16_t sequence; // allocated by caller on submission, modulo 4096
    Timing timing = Timing::Undecided;
    // A verified MI slot may continue past the common AW.
    bool slotTiming = false;
    bool measuredPresence = false; // Presence-only dispatch on a measured root slot.
};
struct Mpdu { uint8_t bytes[maxMpdu]; size_t size = 0; };
enum class Build { Ok, Policy, Size, Variant, Identity,
                   Countdown, Clock };
inline void put16(uint8_t *p, uint16_t x) { p[0] = uint8_t(x); p[1] = uint8_t(x >> 8); }
inline void put32(uint8_t *p, uint32_t x) { put16(p, uint16_t(x)); put16(p+2, uint16_t(x >> 16)); }

// Require the role-specific relationship between sender and master.
// The prefix builder has populated the native TLV stream at byte 40.
inline Build finishFrame(size_t streamSize, const Launch &l, Mpdu &out, bool selfRoot = false) {
    out.size = 0;
    if (l.timing != Timing::DispatchLocal) return Build::Policy;
    if (streamSize < 76 || streamSize > maxMpdu - 40) return Build::Size;
    if (!individual(l.local) || !individual(l.root) || !individual(l.bssid) ||
        (memcmp(l.local.bytes, l.root.bytes, 6) == 0) != selfRoot) return Build::Identity;

    const auto &window = l.window;
    const unsigned span = unsigned(window.periodTu) * window.presence;
    if (!window.presence || 65536 % window.presence || window.firstAw % window.presence || !window.commonTu ||
        !window.afTu || window.commonTu > span || span > 1024) return Build::Countdown;
    if (l.dispatch < l.anchor || l.dispatch - l.anchor >= (1ull << 31) ||
        l.dispatch < window.opening || !uint32_t(l.dispatch))
        return Build::Clock;
    const uint64_t elapsed = l.dispatch - window.opening;
    if (elapsed >= (l.slotTiming ? span : window.commonTu) * tu) return Build::Countdown;
    if (l.sequence >= 4096) return Build::Variant;

    uint8_t *p = out.bytes;
    memset(p, 0, 40);
    p[0] = 0xd0;
    memset(p+4, 255, 6);
    memcpy(p+10, l.local.bytes, 6);
    memcpy(p+16, l.bssid.bytes, 6);
    put16(p+22, l.sequence << 4);
    const uint8_t action[] = {127, 0, 0x17, 0xf2, 8, 0x10, 0, 0};
    memcpy(p+24, action, sizeof(action));
    put32(p+32, uint32_t(l.dispatch));
    put32(p+36, uint32_t(l.dispatch));
    p += 43; // first value is always the native sync TLV
    put16(p+1, uint16_t(span - elapsed / tu));
    put16(p+15, uint16_t(elapsed < window.commonTu * tu ? (window.commonTu * tu - elapsed) / tu : 0));
    put16(p+29, uint16_t(window.firstAw + elapsed / (window.periodTu * tu)));
    out.size = 40 + streamSize;
    return Build::Ok;
}
}
