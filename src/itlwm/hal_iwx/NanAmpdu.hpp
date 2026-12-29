// SPDX-License-Identifier: GPL-2.0
// Rates and aggregation for the data station of a peer. Profile is a snapshot of the
// capabilities the peer announced and fills the station and rate commands from it. Trial
// bounds the use of the aggregating firmware queue: a lease of time and frames, then a rest,
// and a repeat of station and rates when the peer's capabilities change. Used by the station
// setup in ItlIwxBz.inc and by the data transmit path in ItlIwxArm.inc and ItlIwxAwdlSession.inc.
#pragma once
#include "ItlIwxBzContracts.hpp"
#include "AwdlPeerQueue.hpp"

namespace nan_ampdu {
using awdl_data::RxRates;
using awdl_peerq::RateConfig;
using namespace kgp_bz;

// One immutable snapshot from the installed peer across all three STA/TLC
// pairs. No guessed HT spacing, EHT modes or extra receive streams.
struct Profile {
    RxRates caps{};
    unsigned chains=0;
    bool wide=false, both=false;
    void read(const RxRates &heard, unsigned antennas, bool mimo, bool width) {
        chains=antennas&3;
        caps=heard.htValid && heard.ht && !(heard.htAmpdu&0xe0) ? heard : RxRates{};
        if (caps.vht && ((caps.vhtRxMap&3)==3 || (caps.vhtInfo&3)==3)) {
            caps.vht=false;
            caps.vhtInfo=0;
        }
        wide=width && caps.vht;
        both=chains==3 && mimo;
    }
    bool matches(const RxRates &live) const {
        return caps.htValid && live.htValid && caps.ht==live.ht && caps.ht2==live.ht2 &&
            caps.htInfo==live.htInfo && caps.htAmpdu==live.htAmpdu && caps.vht==live.vht &&
            caps.vhtInfo==live.vhtInfo && caps.vhtRxMap==live.vhtRxMap;
    }
    void station(uint8_t *sta, bool initial) const {
        const awdl_peerq::StationParams p(initial ? RxRates{} : caps,both,true);
        store32(sta+40,p.mimo);
        store32(sta+56,p.spacing);
        store32(sta+60,p.maxSize);
        store32(sta+64,initial || !caps.htValid ? 0 : p.spLength);
    }
    void rates(uint8_t *out, unsigned id, unsigned phy, bool initial, bool authorized,
               bool limited) const {
        const RateConfig cfg(id,chains,wide && authorized,initial ? RxRates{} : caps,both);
        tlcV6(cfg.bytes,out,phy);
        // No A-MSDU grant at setup. Keep the known short limit and
        // ordinary queue size checks independent of A-MPDU length.
        if (initial || !caps.htValid) store16(out+40,0);
        else if (limited) store16(out+40,2304);
        if (!authorized || !wide) out[11]&=1;
    }
};

struct Trial {
    static constexpr unsigned maxFrame=1600, fenceUs=26000, descriptors=256;
    static constexpr uint64_t leaseUs=1000000, restUs=60000000;
    Profile profile{};
    struct Record {
        uint64_t configured=0, missing=0, width=0, mode=0, spacing=0, exponent=0,
                 starts=0, given=0, pairs=0, notes=0, multi=0, sent=0, done=0,
                 prefixes=0, completed=0, unclear=0, rests=0;
    } log;
    uint64_t until=0, retry=0;
    unsigned left=0;
    bool selected=false;
    void install() {
        until=retry=left=0;
        selected=false;
        refreshAfter=0;
        settling=false;
        ++log.configured;
        log.missing+=!profile.caps.htValid;
        const awdl_peerq::StationParams p(profile.caps,profile.both,true);
        log.spacing=p.spacing;
        log.exponent=p.maxSize;
        log.width=profile.wide ? 80 : 20;
        log.mode=profile.caps.vht ? 2 : profile.caps.htValid ? 1 : 0;
    }
    // The peer's capabilities often arrive after its
    // station was added. Then the station and its rates are sent again,
    // once per change, with what the peer itself announced. A peer whose
    // capabilities are still unheard, or the same, is left alone.
    struct Refresh {
        uint64_t asked=0, done=0, errors=0, lastStep=0, lastError=0, lastUs=0, width=0, mode=0;
    } refresh;
    static constexpr uint64_t refreshGapUs=10000000, refreshRestUs=60000000;
    uint64_t refreshAfter=0;
    bool settling=false;
    static bool usable(const RxRates &live) {
        return live.htValid && live.ht && !(live.htAmpdu&0xe0);
    }
    bool due(const RxRates &live, uint64_t us) const {
        return us>=refreshAfter && !settling && !selected && !until && usable(live) && !profile.matches(live);
    }
    void refreshed(uint64_t us, unsigned step, int error) {
        settling=false;
        refresh.lastUs=us;
        refresh.lastStep=step;
        refresh.lastError=uint64_t(error<0 ? -error : error);
        refreshAfter=us+(error ? refreshRestUs : refreshGapUs);
        if (error) { ++refresh.errors; return; }
        ++refresh.done;
        const awdl_peerq::StationParams p(profile.caps,profile.both,true);
        log.spacing=p.spacing;
        log.exponent=p.maxSize;
        refresh.width=log.width=profile.wide ? 80 : 20;
        refresh.mode=log.mode=profile.caps.vht ? 2 : profile.caps.htValid ? 1 : 0;
    }
    void rest(uint64_t us) {
        if (!until) return;
        ++log.rests;
        retry=us+restUs;
        until=left=0;
    }
    bool ready(uint64_t us) {
        if (until && (us>=until || left<2)) rest(us);
        if (settling) return false; // The station and its rates are on their way.
        return us>=retry;
    }
    void given(uint64_t us, bool follow) {
        if (!until) {
            ++log.starts;
            until=us+leaseUs;
            left=64;
        }
        if (left) --left;
        ++log.given;
        log.pairs+=follow;
    }
    // A real multi-MPDU prefix buys one more bounded sample.
    void proved(uint64_t us, unsigned count) {
        ++log.prefixes;
        if (count>1 && until && us<until) { until=us+leaseUs; left=64; }
    }
    static constexpr unsigned charge() { return 4*awdl_peerq::State::floorUs(maxFrame); }
    static constexpr bool fits(unsigned length, uint64_t room, uint64_t sync) {
        return length>1000 && length<=maxFrame && room>=fenceUs+1000 &&
            sync>=fenceUs+1000;
    }
    // Observed v7 flags include metadata in the high byte. Only accept
    // observed clean low words, one TFD and one RA/TID tail. Require the
    // full 16-bit producer position. No bitmap can identify a hole.
    static unsigned prefix(uint32_t flags, unsigned tfds, unsigned ra, unsigned wanted,
                           unsigned qid, unsigned tid, unsigned next, unsigned tail,
                           unsigned live, unsigned sent, unsigned done) {
        const unsigned status=flags&0xffffff;
        if ((status!=1 && status!=0x41) || tfds!=1 || ra!=1 || wanted!=qid || tid ||
            !sent || sent!=done || sent>live || live>2 || uint16_t(tail+sent)!=next) return 0;
        return sent;
    }
};
static_assert(Trial::fenceUs >= 1024+2048+4096+2*Trial::charge(),"pair at 6 Mbps with retries");
static_assert(sizeof(Trial::Record)==17*8,"TX aggregation reader");
}
