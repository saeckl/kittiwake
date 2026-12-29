// SPDX-License-Identifier: GPL-2.0
// What the AWDL interface announces as its receive capability, and what it then receives.
// Holds the HT and VHT capability values the family copies into TLV 7 and TLV 17, a record
// of when the family asked for the two, and counters that sort received data frames by
// format, width, streams, MCS, guard interval and coding, and received aggregates by their
// number of frames. The driver class in ItlIwx.hpp counts received frames with it; the AWDL
// peer state in AwdlPeerInput.hpp keeps the record of the family's requests.
#pragma once
#include <stdint.h>
#include "AwdlParts.hpp"

namespace awdl_cap {
// HT capability word and A-MPDU parameters as the family copies them into TLV 7.
// The receive MCS octets of that TLV are written by the frame builder from the card's streams.
struct Ht {
    uint16_t cap;
    uint8_t ampdu;
};
// The VHT capabilities element body as the family copies it into TLV 17.
struct Vht {
    uint32_t cap;
    uint16_t rxMap, txMap;
};

constexpr uint16_t htLdpc = 0x0001, htWidth40 = 0x0002, htSmPsDisabled = 0x000c, htShortGi20 = 0x0020, htShortGi40 = 0x0040;
// Reorder windows hold 64 frames. 65,535 octets are at most 42 frames of 1,540 octets,
// so a full-size aggregate cannot exceed a window. HT cannot state more than this.
constexpr unsigned ampduExponent = 3;
constexpr unsigned ampduOctets = (8192u << ampduExponent)-1;
// Four microseconds between MPDU starts, the value the station path announces for this card.
constexpr uint8_t htSpacing4us = 5 << 2;
constexpr unsigned vhtAmpduShift = 23;
// The VHT element may state up to 1,048,575 octets, the value the station path announces
// for this card. The agreed reorder window still holds 64 frames, and a sender may not
// put more frames into one aggregate than that window holds, so the longer statement
// lets a peer fill the window and nothing more.
constexpr unsigned vhtAmpduExponent = 7;
constexpr uint32_t vhtRxLdpc = 0x00000010, vhtShortGi80 = 0x00000020;
// Two bits per stream: 0 is MCS 0 to 7, 2 is MCS 0 to 9, 3 is not supported.
constexpr uint16_t vhtMcs0to7(unsigned streams) { return uint16_t(0xffffu << (2*streams)); }
constexpr uint16_t vhtMcs0to9(unsigned streams) {
    return uint16_t(vhtMcs0to7(streams) | (0xaaaau & ~vhtMcs0to7(streams)));
}

// A peer was seen to choose its width with these width bits; this reply adds no width
// claim. LDPC is what the card decodes on any path; the transmit side announces nothing
// beyond that.
constexpr Ht ht(bool truthful = AWDL_PART_CAPABILITY, bool fullReceive = AWDL_PART_CAPABILITY_FULL_RECEIVE) {
    return truthful ? Ht{uint16_t(htWidth40|htSmPsDisabled|htShortGi20|htShortGi40|(fullReceive ? htLdpc : 0)),
                         uint8_t(ampduExponent|htSpacing4us)}
                    : Ht{uint16_t(htWidth40|htShortGi20|htShortGi40),0};
}
// Receive: two streams, MCS 0 to 9, LDPC and the short guard interval at 80 MHz, as the
// station path of this card announces them. Transmit: one stream, MCS 0 to 7, which is
// what this path sends. No MPDU above 3,895 octets, no beamforming, no STBC.
constexpr Vht vht(bool truthful = AWDL_PART_CAPABILITY, bool fullReceive = AWDL_PART_CAPABILITY_FULL_RECEIVE) {
    return !truthful ? Vht{0,0,0}
         : fullReceive ? Vht{vhtRxLdpc|vhtShortGi80|uint32_t(vhtAmpduExponent) << vhtAmpduShift,vhtMcs0to9(2),vhtMcs0to7(1)}
                       : Vht{uint32_t(ampduExponent) << vhtAmpduShift,vhtMcs0to7(2),vhtMcs0to7(1)};
}

// When the family asked for the two replies. A reply read once cannot follow the station.
struct Requests {
    enum Which { HtReply, VhtReply, Count };
    uint64_t count[Count]{}, firstNs[Count]{}, lastNs[Count]{};
    void note(Which which, uint64_t now) {
        if (!count[which]++) firstNs[which] = now;
        lastNs[which] = now;
    }
};

// One received data frame of a peer's block-ack session, as the firmware reports its rate.
struct RxRate {
    unsigned format, widthCode, mcs;
    bool secondStream, shortGuard, ldpc;
};
// Cumulative classes only. The format index is 0 legacy, 1 HT, 2 VHT, 3 HE and later.
struct RxRates {
    static constexpr unsigned formats = 4, widths = 4, mcsCount = 12;
    uint64_t format[formats]{}, width[widths]{}, streams[2]{}, mcs[mcsCount]{}, guard[2]{}, coding[2]{};
    uint64_t widthStreams[widths][2]{};
    void note(const RxRate &r) {
        const unsigned f = r.format <= 1 ? 0 : r.format >= 4 ? 3 : r.format-1;
        const unsigned w = r.widthCode < widths ? r.widthCode : widths-1;
        ++format[f];
        ++width[w];
        // A legacy frame has one stream and neither index nor options.
        const bool second = f && r.secondStream;
        ++streams[second];
        ++widthStreams[w][second];
        if (!f) return;
        ++mcs[r.mcs < mcsCount ? r.mcs : mcsCount-1];
        ++guard[r.shortGuard];
        ++coding[r.ldpc];
    }
};

// Frames per received aggregate: one to eight each, then up to 16, 32, 48 and 64.
constexpr unsigned aggregateBins = 12;
constexpr unsigned aggregateBin(unsigned frames) {
    return frames <= 1 ? 0 : frames <= 8 ? frames-1 : frames <= 16 ? 8 : frames <= 32 ? 9 : frames <= 48 ? 10 : 11;
}
}
