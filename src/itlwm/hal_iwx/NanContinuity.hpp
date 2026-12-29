// SPDX-License-Identifier: GPL-2.0
// Continuity of our AWDL sync frames. Watch measures the time since a sync frame of ours
// was last handed to the device (urgent after three periods of 64 TU, a miss after eight),
// records every change of role with its cause and evidence, and counts received frames per
// slot class. Spells keeps boot totals of the times spent as a follower and of the times a
// peer named a root other than ours. The wait is bounded independently of who owns the
// report. Used by ItlIwxArm.inc, ItlIwxNanService.inc, ItlIwxNanTiming.inc and
// AwdlPeerInput.hpp.
#pragma once
#include <stdint.h>

namespace nan_continuity {
constexpr uint64_t eaw = 4ull*16*1024000;
constexpr uint64_t wait = 3*eaw, limit = 8*eaw;
constexpr bool fresh(uint64_t now, uint64_t heard) {
    return heard && now>=heard && now-heard<wait;
}

enum Role { Idle, Follower, Root, Recovery, Relocking, Down };
enum Cause { ModeChange, ReportTrip, FamilyWait, Deadline, Resumed, StaleMaster, ArmEnd };
struct Evidence {
    uint64_t heard, metric, votes, self, refusal, trip;
};
struct Event {
    uint64_t at, from, to, cause, mode, choice;
    Evidence evidence;
};
struct Slot {
    uint64_t frames, retries, ten, nine, baTen, baNine;
};
struct Record {
    static constexpr unsigned depth = 128;
    uint64_t version = 1, total = 0, last = 0, gap = 0, peak = 0, misses = 0;
    // These three words are unused and stay zero. They keep the record's layout for the reader.
    uint64_t formerSessionChanges[3]{};
    uint64_t dualAdds = 0;
    Slot slots[4]{};
    Event events[depth]{};
};
// Boot totals survive ring wrap. No peer identities.
struct Spells {
    static constexpr unsigned depth=64;
    static constexpr uint64_t silence=1050000000ull;
    struct Follow { uint64_t start, length, cause; };
    struct Dual { uint64_t start, length, peer, self, higher, eligible; };
    uint64_t version=1, staleByListen=0, staleByTime=0;
    uint64_t started=0, count=0, shortest=0, sum=0, longest=0;
    uint64_t dualCount=0, active=0, nowNs=0;
    Follow follow[depth]{};
    Dual dual[depth]{};
    void transition(uint64_t now, unsigned old, unsigned next, unsigned cause) {
        if (next!=Root) active=0;
        if (old==next) return;
        if (started && old==Follower && now>=started) {
            const auto length=now-started;
            if (!count || length<shortest) shortest=length;
            if (length>longest) longest=length;
            sum+=length;
            follow[count++%depth]={started,length,cause};
            started=0;
        }
        if (next==Follower) started=now;
    }
    void sample(uint64_t now) {
        nowNs=now;
        if (active && now>=active && now-active>=silence) active=0;
    }
    void refused(uint64_t seen, unsigned peer, unsigned self, bool higher, bool eligible, bool changed) {
        if (active && seen<active) return;
        if (!active || changed || seen-active>=silence) {
            dual[dualCount++%depth]={seen,0,peer,self,higher,eligible};
        }
        auto &d=dual[(dualCount-1)%depth];
        d.length=seen-d.start;
        d.peer=peer;
        d.self=self;
        d.higher=higher;
        d.eligible=eligible;
        active=seen;
    }
};
static_assert(sizeof(Spells)==(11+9*Spells::depth)*8,"spells reader ABI");
struct Watch {
    Spells spells{};
    uint64_t dualToken=0, reportedLosses=0;
    Record log{};
    uint64_t since = 0;
    unsigned role = Down, mode = Down;
    bool missed = false;
    void sample(uint64_t now) {
        if (!since) since = now;
        log.gap = now>=since ? now-since : 0;
        if (log.gap>log.peak) log.peak = log.gap;
        if (!missed && log.gap>limit) { ++log.misses; missed = true; }
    }
    void handed(uint64_t now) {
        sample(now);
        since = log.last = now;
        log.gap = 0;
        missed = false;
    }
    bool urgent(uint64_t now) const { return since && now>=since && now-since>=wait; }
    // Never reset the deadline on a mode change, report retry, or incoming frame.
    void transition(uint64_t now, unsigned next, unsigned cause, Evidence e,
                    unsigned actual = Down, unsigned choice = 0) {
        if (actual==Down) actual = next;
        if (role==next && mode==actual) return;
        spells.transition(now,role,next,cause);
        log.events[log.total++%Record::depth] = {now,role,next,cause,actual,choice,e};
        mode = actual;
        role = next;
        if (next==Down) { since = 0; missed = false; }
    }
    void receive(unsigned slot, bool retry, unsigned station, bool underBa) {
        auto &s = log.slots[slot];
        ++s.frames;
        s.retries += retry;
        s.ten += station==10;
        s.nine += station==9;
        s.baTen += station==10 && underBa;
        s.baNine += station==9 && underBa;
    }
};
static_assert(sizeof(Record)==(34+12*Record::depth)*8,"continuity record");
}
