// SPDX-License-Identifier: GPL-2.0
// What a request for real-time traffic to one AWDL peer asks for (request 164 on the AWDL
// interface, "peer traffic registration").
//
// Why it exists. A service that needs low delay to one peer, Sidecar for its picture,
// registers that traffic before it sends. If the driver refuses the request, the
// system calls the AWDL link "degraded" and Sidecar ends its session with an alert
// about other sessions. The driver accepts the request and notes it in
// the journal of Diagnostics.hpp. It does not change the plan for it: the slots on the
// peer's channel stay as the plan gives them. This file only tells the journal what was asked.
//
// The form of the request. Known: the system states 184 octets for it (the host log of
// macOS 26.7.3, the line of the wrapper that sets request 164). Assumed: it begins like
// the older form of 172 octets in include/Airport/apple80211_ioctl.h, with newer fields
// behind it. So nothing of it is trusted: each field is read only after the one before
// it looked right, and a request that does not fit is noted with a picture of its form
// in place of its content (`form`).
//
// What never leaves this file: the peer's address in the request, which is not read,
// and the service's name. The journal gets a number for a name known here, or "another
// service". The picture of the form says of each four octets only whether they are
// zero, one, a small number or something else.
//
// Troubleshooting
//   "its form was not read", every time   The request has another form than assumed
//                                         above. The picture noted with it shows where
//                                         its numbers stand; a request to begin and one
//                                         to end differ in the word that says which.
//   "another service" for Sidecar         Its name here is another than `sidecarName`;
//                                         the host log's line "starting traffic
//                                         registration for ..." names it.
//   No note although Sidecar was tried    The request did not reach the driver: the
//                                         system gave up before it, the host log says
//                                         where. Or the diagnostics of the build ended.
#pragma once
#include <stdint.h>
#include <string.h>

namespace awdl_traffic {

constexpr unsigned requestOctets = 184;
// The older form's fields. AirportVirtualIOCTL.cpp checks them against its structure.
constexpr unsigned versionAt = 0, nameLengthAt = 12, nameAt = 16, nameRoom = 152, beginAt = 168;
constexpr uint32_t versionMost = 16;
constexpr char sidecarName[] = "sidecar";
// Added to the first value of the journal's event when the driver did not accept.
constexpr uint64_t notAccepted = 256;

struct Asked {
    enum What : uint64_t { End, Begin, FormNotRead };
    enum Service : uint64_t { NoService, Sidecar, AnotherService };
    What what = FormNotRead;
    Service service = NoService;
};

inline uint32_t wordAt(const uint8_t *request, unsigned at) {
    uint32_t value;
    memcpy(&value, request + at, sizeof(value));
    return value;
}

// The length of the name without a closing zero, or 0 if the field holds no plain name.
inline unsigned plainNameLength(const uint8_t *name, uint32_t stated) {
    if (!stated || stated > nameRoom) return 0;
    const unsigned length = name[stated - 1] ? stated : stated - 1;
    for (unsigned i = 0; i < length; ++i)
        if (name[i] < 0x20 || name[i] > 0x7e) return 0;
    return length;
}

// Letters compare without their case.
inline bool isName(const uint8_t *name, unsigned length, const char *wanted) {
    if (length != strlen(wanted)) return false;
    for (unsigned i = 0; i < length; ++i)
        if ((name[i] | 0x20) != uint8_t(wanted[i])) return false;
    return true;
}

inline Asked read(const void *descriptor) {
    Asked asked;
    auto *request = static_cast<const uint8_t *>(descriptor);
    const uint32_t version = wordAt(request, versionAt);
    if (!version || version > versionMost) return asked;
    const unsigned nameLength = plainNameLength(request + nameAt, wordAt(request, nameLengthAt));
    if (!nameLength) return asked;
    const uint32_t begin = wordAt(request, beginAt);
    if (begin > 1) return asked;
    asked.what = begin ? Asked::Begin : Asked::End;
    asked.service = isName(request + nameAt, nameLength, sidecarName) ? Asked::Sidecar : Asked::AnotherService;
    return asked;
}

/* A picture of a request that was not read: two bits for each four octets, the first
 * four in the lowest bits of `firstWords`. It shows where numbers stand and where a name
 * or an address does, and nothing of what they are. */
struct Form {
    enum Sign : uint64_t { Zero, One, Small, Other };
    static constexpr unsigned words = requestOctets/4, wordsInFirst = 32;
    uint64_t firstWords = 0, laterWords = 0;
    static constexpr Sign signOf(uint32_t word) {
        return !word ? Zero : word == 1 ? One : word < 256 ? Small : Other;
    }
};

inline Form form(const void *descriptor) {
    Form picture;
    auto *request = static_cast<const uint8_t *>(descriptor);
    for (unsigned i = 0; i < Form::words; ++i) {
        const uint64_t sign = Form::signOf(wordAt(request, 4*i));
        if (i < Form::wordsInFirst) picture.firstWords |= sign << (2*i);
        else picture.laterWords |= sign << (2*(i - Form::wordsInFirst));
    }
    return picture;
}

}
