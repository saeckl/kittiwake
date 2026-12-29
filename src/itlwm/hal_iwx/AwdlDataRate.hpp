// SPDX-License-Identifier: GPL-2.0
// The rate of unicast data frames to one AWDL peer: a fixed 20 MHz, one-stream rate chosen
// from what the peer says it receives.
// Holds the rates and the airtime of a frame at each of them, RxRates (the HT and VHT
// fields a peer announces, kept for its station and rate configuration) and RateControl,
// which steps up after 32 frames acknowledged at the first try and down after failures.
// Included by AwdlDataTx.hpp, AwdlPeerQueue.hpp and AwdlAirElection.hpp.
#pragma once
#include <stdint.h>
#include "AwdlParts.hpp"

namespace awdl_data {
enum Rate : unsigned { Legacy24, Legacy54, Ht4, Vht4, Ht7, Vht7, RateCount };

inline unsigned duration(Rate rate, unsigned bytes) {
    // Long GI, BCC, one encoder. Include SERVICE, FCS and tail bits.
    static constexpr unsigned bitsPerSymbol[] = {96,216,156,156,260,260};
    static constexpr unsigned preamble[] = {20,20,36,40,36,40};
    const auto bits = bitsPerSymbol[rate];
    return preamble[rate]+4*((16+8*(bytes+4)+6+bits-1)/bits);
}
struct RxRates {
    unsigned ht = 0;
    bool vht = false;
    // The longest MPDU a VHT peer says it receives: code 0 is 3,895 octets, 1 is 7,991, 2 is 11,454.
    unsigned mpduCode = 0;
    // What the peer announces beside its MCS: the HT capability word
    // and A-MPDU octet, the MCS octet of a second stream, the VHT capability word and its
    // receive MCS map. Zero where the peer sent no such field.
    bool htValid = false;
    uint16_t htInfo = 0, vhtRxMap = 0xffff;
    uint8_t htAmpdu = 0, ht2 = 0;
    uint32_t vhtInfo = 0;
    void readHt(const uint8_t *p, unsigned n) {
        htValid = n >= 8 && n <= 11;
        ht = htValid ? p[5] : 0;
        htInfo = htValid ? uint16_t(p[2] | p[3]<<8) : 0;
        htAmpdu = htValid ? p[4] : 0;
        ht2 = htValid ? p[6] : 0;
    }
    void readContainer(const uint8_t *p, unsigned n) {
        // TLV 17 carries an IEEE element including its ID and octet length.
        vht = n == 14 && p[0] == 191 && p[1] == 12 && (p[6]&3) != 3;
        mpduCode = vht && (p[2]&3) != 3 ? p[2]&3 : 0;
        vhtInfo = vht ? uint32_t(p[2]) | uint32_t(p[3])<<8 | uint32_t(p[4])<<16 | uint32_t(p[5])<<24 : 0;
        vhtRxMap = vht ? uint16_t(p[6] | p[7]<<8) : 0xffff;
    }
    Rate at(unsigned step) const {
        if (!step || !(ht || vht)) return Legacy24;
        // Every step above the lowest is legacy OFDM 54 Mbit/s: on firmware c107 no step
        // goes above it.
        return Legacy54;
    }
};
struct RateControl {
    RxRates caps{};
    unsigned step = 0, good = 0, bad = 0;
    bool first = true;
    bool begun = false;
    Rate selected() const { return caps.at(step); }
    // Take what the peer announces. A control that has not sent to this peer yet, or whose
    // peer changed what it receives, begins at the MCS 4 step when the peer receives HT or
    // VHT, and at the lowest step otherwise. Its first frame is still bounded by the legacy
    // duration, and two failures lead down to the legacy steps.
    void announce(const RxRates &announced, bool fromCapabilities = AWDL_PART_RATE_FROM_CAPABILITIES) {
        const bool changed = caps.ht != announced.ht || caps.vht != announced.vht;
        caps = announced;
        if (!fromCapabilities || (begun && !changed)) return;
        begun = true;
        step = caps.at(2) == Legacy54 || caps.at(2) == Legacy24 ? 0 : 2;
        good = bad = 0;
        first = true;
    }
    // The peer announced a new plan. What it receives did not change, so the step is kept;
    // only the bound of the next frame is the conservative one again.
    void planChanged() { first = true; good = bad = 0; }
    unsigned bound(unsigned bytes) const {
        const auto nominal = duration(selected(),bytes);
        const auto legacy = duration(Legacy24,bytes);
        return first && legacy > nominal ? legacy : nominal;
    }
    // A frame the flush took back says nothing about the rate.
    uint64_t flushedSkipped = 0;
    bool counts(bool flushed, bool part = AWDL_PART_RATE_SKIPS_FLUSHED) {
        if (!part || !flushed) return true;
        ++flushedSkipped;
        return false;
    }
    // A long retry train consumes one downward step on this completion.
    void complete(bool firstAck, unsigned tries = 1) {
        first = false;
        const auto old = selected();
        if (firstAck) {
            if (++good < 32) return;
            good = 0;
            while (step < 3 && selected() == old) ++step;
        } else {
            good = 0;
            if (tries <= 2 && ++bad < 2) return;
            bad = 0;
            while (step && selected() == old) --step;
        }
        first = selected() != old;
        if (first) bad = 0;
    }
};
}
