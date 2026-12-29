// SPDX-License-Identifier: GPL-2.0
// Sort received frames for the private receive path. classify() takes one validated,
// unpadded MPDU and says whether it belongs to the station path, to the scan path, to the
// AWDL action path or is discarded, and for which reason. Holds the result types and the
// check of the TLV lengths of an AWDL action frame. Included by ItlIwx.hpp,
// AwdlPeerInput.hpp and AwdlPrediction.hpp.
// Wire-format reference: R49 AwdlP9.hpp, Copyright (c) 2026 KGP.
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>

namespace awdl_rx {
enum Path { Station, Scan, Discard, Action };
enum Reason { None, Foreign, Short, TooLarge, Invalid, Encrypted, OtherVendor, ReasonCount };
enum Kind { Beacon, ProbeResponse, ProbeRequest, ManagementAction, OtherManagement, Control, Data };
struct Result { Path path; Kind kind; Reason reason; unsigned subtype; bool zeroPadded = false; };

// Only start an AWDL action TLV if some nonzero byte remains.
// A value can end in zeros, so validate its length against the full MPDU.
inline size_t actionHeaderLimit(const uint8_t *frame, size_t size)
{
    constexpr size_t actionHeaderBytes = 40;
    while (size > actionHeaderBytes && frame[size-1] == 0) --size;
    return size;
}

inline Result classify(const uint8_t *p, size_t n, const uint8_t *ap, const uint8_t *local,
                       bool home, bool contradictory, bool scanning)
{
    if (!p || n < 24) return {Discard, OtherManagement, Short, 0};
    unsigned type = p[0] & 12, sub = p[0] >> 4;
    Kind kind = type == 8 ? Data : type == 4 ? Control :
        sub == 8 ? Beacon : sub == 5 ? ProbeResponse : sub == 4 ? ProbeRequest :
        sub == 13 ? ManagementAction : OtherManagement;
    const bool fromAP = ap && !memcmp(p + 10, ap, 6);
    const bool receiver = (p[4] & 1) || !memcmp(p + 4, local, 6);
    if ((p[0] & 3) || type == 12) return {Discard, kind, Invalid, 0};
    // These control headers contain an actual transmitter at octet 10.
    // ACK, CTS and Control Wrapper have no transmitter field there.
    const bool twoAddressControl = sub == 2 || sub == 4 || sub == 5 ||
        (sub >= 8 && sub <= 11) || sub == 14 || sub == 15;
    if (home && fromAP && receiver && !contradictory &&
        (type == 8 || (type == 4 && twoAddressControl) ||
         (type == 0 && !(p[1] & 3) && !memcmp(p + 16, ap, 6))))
        return {Station, kind, None, 0};
    if (type != 0) return {Discard, kind, Foreign, 0};
    if (n > 24 + 2304) return {Discard, kind, TooLarge, 0};
    static const uint8_t zero[6] = {};
    if ((p[1] & 7) || (p[10] & 1) || !memcmp(p + 10, zero, 6) || (p[22] & 15))
        return {Discard, kind, Invalid, 0};
    if (p[1] & 0x40) return {Discard, kind, Encrypted, 0};
    if (scanning && !fromAP && receiver && !memcmp(p + 10, p + 16, 6) &&
        (kind == Beacon || kind == ProbeResponse) && n >= 36)
        return {Scan, kind, None, 0};
    if (kind != ManagementAction) return {Discard, kind, Foreign, 0};
    if (p[1] & 0x80) return {Discard, kind, Invalid, 0};
    if (n < 29) return {Discard, kind, Short, 0};
    static const uint8_t vendor[] = {0x7f, 0, 0x17, 0xf2, 8};
    if (memcmp(p + 24, vendor, sizeof(vendor))) return {Discard, kind, OtherVendor, 0};
    if (n < 40) return {Discard, kind, Short, 0};
    if (p[29] != 0x10 || (p[30] != 0 && p[30] != 3) || p[31])
        return {Discard, kind, Invalid, 0};
    const auto limit = actionHeaderLimit(p,n);
    size_t offset = 40;
    while (offset < limit) {
        if (n - offset < 3) return {Discard, kind, Short, 0};
        const size_t bytes = p[offset+1] | (unsigned(p[offset+2]) << 8);
        offset += 3;
        if (bytes > n - offset) return {Discard, kind, Short, 0};
        offset += bytes;
    }
    // Trailing zeros that form whole three-byte empty TLVs do not count as padding.
    return {Action, kind, None, p[30], (n-offset)%3 != 0};
}
}
