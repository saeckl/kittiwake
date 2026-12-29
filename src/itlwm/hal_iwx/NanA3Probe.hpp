// SPDX-License-Identifier: GPL-2.0
// Passive count of received data frames, taken before the AWDL BSSID and RX status gates.
// The Meter sorts each data frame by its destination (mDNS group, other group, local data
// address), by QoS and by the network its third address names, and keeps the receive
// details of the last frame per cell. ItlIwxBz.inc feeds it from the receive path and from
// the NAN cluster notification; ItlIwxPrivateRx.inc exports the Report.
#pragma once
#include "AwdlLink.hpp"
#include "ItlIwxBzContracts.hpp"

namespace nan_a3 {
enum Address { Mdns, OtherGroup, Local, Addresses };
enum Network { Awdl, Cluster, Other, Unconfirmed, Networks };
struct Cell {
    uint64_t seen=0, on44=0, good44=0;
    uint64_t seq=0, gp2=0, length=0, channel=0, phy=0, link=0, mask=0, status=0;
};
struct Report {
    uint64_t version=1, notes=0, noteUs=0, state=0, shortDesc=0, badExtent=0;
    uint64_t before[Addresses][2]{};
    Cell cells[Addresses][2][Networks]{};
};
static_assert(sizeof(Report)==(12+24*11)*8, "T2cA3 ABI v1");

struct Meter {
    Report log{};
private:
    uint64_t start=0;
    uint8_t suffix[2]{};
public:
    // The NAN cluster notification carries its two octets in network order.
    // The suffix stays private and is valid only for this NAN start.
    void note(const uint8_t *p, size_t n, uint64_t session, uint64_t us) {
        ++log.notes;
        log.noteUs=us;
        start=(p && n==4) ? session : 0;
        suffix[0]=start ? p[0] : 0;
        suffix[1]=start ? p[1] : 0;
    }
    unsigned state(uint64_t session) const {
        if (!session || session!=start) return 0;
        return suffix[0] || suffix[1] ? 2 : 1;
    }
    // A snapshot spans the lifetime of the meter. Compare only equal note epochs.
    const Report &snapshot(uint64_t session) {
        log.state=state(session);
        return log;
    }
    template<class Desc>
    void observe(const uint8_t *f, size_t available, unsigned n, const Desc &d,
                 unsigned status, uint32_t gp2, const uint8_t *ndi, uint64_t session) {
        if (n>available) { ++log.badExtent; return; }
        if (n<24 || (f[1]&3) || (f[0]!=0x08 && f[0]!=0x88)) return;
        static constexpr uint8_t mdns[6]={0x33,0x33,0,0,0,0xfb};
        unsigned a;
        if (f[4]&1) a=kgp_bz::nanSame6(f+4,mdns) ? Mdns : OtherGroup;
        else if (session && ndi && !kgp_bz::nanZero6(ndi) && kgp_bz::nanSame6(f+4,ndi)) a=Local;
        else return;
        const unsigned qos=f[0]==0x88;
        ++log.before[a][qos]; // No access to A3 until this point.
        unsigned network=Other;
        if (kgp_bz::nanSame6(f+16,kgp_bz::AwdlBssid)) network=Awdl;
        else if (f[16]==0x50 && f[17]==0x6f && f[18]==0x9a && f[19]==1) {
            if (!state(session)) network=Unconfirmed;
            else if (f[20]==suffix[0] && f[21]==suffix[1]) network=Cluster;
        }
        auto &c=log.cells[a][qos][network];
        ++c.seen;
        if (d.v3.channel==awdl_link::wire()) {
            ++c.on44;
            if ((status&3)==3) ++c.good44;
        }
        c.seq=(f[22]>>4) | (unsigned(f[23])<<4);
        c.gp2=gp2;
        c.length=n;
        c.channel=d.v3.channel;
        c.phy=kgp_bz::rxPhy(d);
        c.link=kgp_bz::rxLink(d);
        c.mask=kgp_bz::rxMacContext(d);
        c.status=status&3;
    }
};
}
