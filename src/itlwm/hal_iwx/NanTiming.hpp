// SPDX-License-Identifier: GPL-2.0
// Timing of the NAN window-end notes. Observes two possible references, the delivery time
// of a note and the TSF of a received frame, without steering either clock. Window and Rx
// are the samples, Series::fit fits phase and drift per role, and Meter pairs each window
// end with the last received frame and fills the Report for the reader. Used by
// ItlIwxNanTiming.inc, ItlIwxBz.inc, ItlIwxNanSix.inc, ItlIwxAwdlSession.inc, NanPlan.hpp and
// NanService.hpp.
#pragma once
#include <stdint.h>

namespace nan_timing {
constexpr unsigned depth = 64, slot = 16*1024, period = 32*slot, cycle = 2*period;
enum Role : unsigned { Other, Follower, Root, Roles };
enum Valid : unsigned { Clock = 1, Opening = 2, Band = 4, Pair = 8 };
constexpr unsigned complete = Clock | Opening | Band;

// GP2 and cycle origins are raw modulo 2^32. The cycle divides the wrap exactly.
inline uint32_t cycleAt(uint32_t stamp, uint32_t origin) {
    return stamp - (stamp-origin)%cycle;
}
inline uint32_t directOrigin(uint32_t rx, unsigned aw, unsigned countdown, uint32_t correction) {
    return rx + countdown*1024 - correction - ((aw/4+1)%16)*4*slot;
}
inline unsigned contained(unsigned offset) {
    return (4*slot - (slot-offset%slot)%slot)/slot;
}

// Registry ABI. Only scalar measurements leave the driver. Each RX is also
// retained separately so a later overloaded descriptor cannot erase a pair.
struct Rx {
    uint64_t hostUs, gp2, tsfValid, tsf, context, macPhy, sequence, direct,
             aw, countdown, phy, target, correction, alignment;
};
struct Window {
    uint64_t ordinal, mode, hostUs, firmware, start, cluster, switches, generation,
             timeline, band, flags, readUs, gp2, opening, masterRx, rxNumber,
             rxGp2, rxTsf, deliveryPhase, tsfPhase, masterAw, masterCountdown, masterCorrection,
             rxContext, rxSequence, rxPhy;
    // On hardware one or two entire DWs were skipped.
    // Bridge only an integer cadence on both clocks within one epoch.
    // A missing opening or RX pair is not a clock discontinuity.
    unsigned stepsFrom(const Window &w, bool rx = false) const {
        if ((flags & w.flags & (Clock|Band)) != (Clock|Band) ||
            ordinal != w.ordinal+1 || mode != w.mode || firmware != w.firmware ||
            start != w.start || cluster != w.cluster || switches != w.switches ||
            generation != w.generation || timeline != w.timeline || band != w.band ||
            hostUs <= w.hostUs) return 0;
        const uint32_t gap = uint32_t(gp2-w.gp2);
        const uint64_t host = hostUs-w.hostUs;
        // A delayed delivery can move both
        // samples by up to one EAW during setup. It cannot move RX TSF.
        // Keep delivery diagnostics strict and require the two elapsed
        // clocks to agree before bridging a delivery outlier in the RX fit.
        const unsigned tolerance = rx && gap <= host+1024 && host <= uint64_t(gap)+1024 ? 4*slot : slot/2;
        for (unsigned n=1; n<=3; ++n) {
            const unsigned lo = n*period-tolerance, hi = n*period+tolerance;
            if (gap >= lo && gap <= hi && host >= lo && host <= hi) return n;
        }
        return 0;
    }
};
struct Fit {
    uint64_t periods, medianUs, spreadUs;
    int64_t ppm;
    uint64_t fullSlots, lastNote, consecutive;
};

struct Series {
    uint64_t windows, actions, overloaded, invalid, breaks, missed;
    Fit delivery, rxClock;
    Window ends[depth];
    Rx frames[depth];
    // Each new TSF boundary counts once, even across unpaired notes. Band changes stay out
    // of the fit boundary.
    uint64_t contextBreaks, links[4], phys[3];

    // Latest epoch, one vote per observed sample. Unwrap adjacent phases
    // across zero before sorting. Regress against actual GP2 elapsed time
    // in TU to keep the products in signed 64 bits, even for 64 half-turns.
    __attribute__((noinline)) Fit fit(bool useTsf, uint64_t *changes=nullptr) const {
        int32_t sorted[depth];
        int64_t sx = 0, sy = 0, sxx = 0, sxy = 0, n = 0;
        int32_t phase = 0;
        const Window *later = nullptr, *paired = nullptr;
        const Window *last = nullptr;
        unsigned consecutive = 0, elapsedPeriods = 0;
        for (unsigned i=0; i<depth && i<windows; ++i) {
            const auto &w = ends[(windows-1-i)%depth];
            const unsigned steps = later ? later->stepsFrom(w,useTsf) : 1;
            if (!steps) break;
            if (useTsf && later) {
                // A series of late deliveries must not walk into a new period.
                elapsedPeriods += steps;
                const auto &newest = ends[(windows-1)%depth];
                const unsigned expected = elapsedPeriods*period;
                const unsigned span = uint32_t(newest.gp2-w.gp2);
                if (span+4*slot < expected || span > expected+4*slot) break;
            }
            later = &w;
            if ((w.flags&complete) != complete || (useTsf && !(w.flags&Pair))) continue;
            if (!last) last = &w;
            if (useTsf) {
                if (paired) {
                    const auto elapsed = uint32_t(paired->rxGp2-w.rxGp2);
                    const auto tsf = paired->rxTsf-w.rxTsf;
                    if (paired->rxContext != w.rxContext) {
                        if (changes && paired->ordinal == ends[(windows-1)%depth].ordinal) ++*changes;
                        break;
                    }
                    if (paired->rxTsf <= w.rxTsf || tsf > elapsed+slot/2 || tsf+slot/2 < elapsed) break;
                }
                paired = &w;
            }
            // Only an uninterrupted tail through the newest note can
            // count toward the minimum. Never fill gaps with synthetic votes.
            if (consecutive == i && steps == 1 && (i==0 || ends[(windows-i)%depth].stepsFrom(w)==1)) ++consecutive;
            const unsigned raw = (useTsf ? w.tsfPhase : w.deliveryPhase)%slot;
            const int32_t delta = int32_t((raw-uint32_t(phase)+slot/2)%slot)-int32_t(slot/2);
            phase = n ? phase+delta : int32_t(raw);
            const int64_t x = -int64_t(uint32_t(last->gp2-w.gp2)/1024);
            sx += x; sy += phase; sxx += x*x; sxy += x*phase;
            unsigned j = unsigned(n++);
            while (j && sorted[j-1] > phase) { sorted[j] = sorted[j-1]; --j; }
            sorted[j] = phase;
        }
        if (!n) return {};
        const unsigned median = (uint32_t(sorted[(n-1)/2]+sorted[n/2]+1)%(2*slot))/2;
        // 1,000,000 us per second / 1024 us per TU = 15625/16.
        const int64_t den = (n*sxx-sx*sx)*16;
        const int64_t num = (n*sxy-sx*sy)*15625;
        const int64_t ppm = den ? (num+(num<0 ? -den : den)/2)/den : 0;
        return {uint64_t(n),median,uint64_t(sorted[n-1]-sorted[0]),ppm,contained(median),last->ordinal,consecutive};
    }
};

struct Report {
    uint64_t version = 4, notes = 0;
    // v1 supplies only the band. RXv3 supplies no clock id. Neither
    // reference has an absolute error bound, even for a perfect fit.
    int64_t delayBoundUs = -1;
    uint64_t tsfDomain = 0;
    enum Block { NoBound = 1, TooShort = 2, TooWide = 4, Empty = NoBound|TooShort|(TooShort<<2) };
    uint64_t proven[Roles]{};
    uint64_t blocked[Roles] = {Empty,Empty,Empty};
    Series role[Roles]{};
};
static_assert(sizeof(Report) == (10+Roles*(28+depth*(26+14)))*8, "timing v4 reader ABI");

struct Meter {
    Report report{};
    uint64_t pending = 0;
    unsigned pendingRole = Other;
    void receive(unsigned role, Rx frame, bool overload, uint64_t tsf) {
        auto &s = report.role[role];
        const unsigned link=frame.context&15, phy=(frame.context>>4)&3;
        ++s.links[link==0 ? 0 : link==2 ? 1 : link==3 ? 2 : 3];
        ++s.phys[phy<2 ? phy : 2];
        frame.tsfValid = !overload;
        frame.tsf = overload ? 0 : tsf;
        s.frames[s.actions++%depth] = frame;
        if (overload) ++s.overloaded;
        else { pending = s.actions; pendingRole = role; }
    }
    void end(unsigned role, Window &w) {
        auto &s = report.role[role];
        w.ordinal = ++report.notes;
        if ((w.flags&complete) == complete) {
            w.deliveryPhase = uint32_t(w.opening-w.gp2)%period;
            if (pending && pendingRole == role && s.actions-pending < depth) {
                const auto &r = s.frames[(pending-1)%depth];
                if (w.hostUs >= r.hostUs && w.hostUs-r.hostUs <= 600000 &&
                    uint32_t(w.gp2-r.gp2) <= 600000) {
                    w.flags |= Pair;
                    w.rxNumber = pending;
                    w.rxGp2 = r.gp2;
                    w.rxTsf = r.tsf;
                    w.rxContext = r.context;
                    w.rxSequence = r.sequence;
                    w.rxPhy = r.phy;
                    w.tsfPhase = (r.tsf+w.opening-r.gp2)%period;
                }
            }
        } else ++s.invalid;
        pending = 0;
        if (s.windows) {
            const unsigned steps = w.stepsFrom(s.ends[(s.windows-1)%depth]);
            if (steps) s.missed += steps-1;
            else ++s.breaks;
        }
        s.ends[s.windows++%depth] = w;
        s.delivery = s.fit(false);
        s.rxClock = s.fit(true,&s.contextBreaks);
        // Necessary checks for each candidate, never sufficient to remove
        // NoBound. Even zero spread cannot exclude a constant clock bias.
        const auto candidate = [](const Fit &f) -> unsigned {
            return (f.consecutive < 8 ? Report::TooShort : 0) | (f.spreadUs > 4*1024 ? Report::TooWide : 0);
        };
        report.blocked[role] = Report::NoBound | candidate(s.delivery) | (candidate(s.rxClock)<<2);
        report.proven[role] = report.blocked[role] == 0;
    }
};
}
