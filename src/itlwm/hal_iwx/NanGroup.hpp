// SPDX-License-Identifier: GPL-2.0
// Group (multicast) data on the AWDL link. Holds the sorting of received group frames by
// MAC context and slot, the parser for the compact service list of a peer (PTR and TXT of
// the stream service), the Meter that counts offers and hypothetical listening starts, and
// Window, the state machine of a listening window and of the proof that acknowledgements
// work again after it. Nothing here sends a radio command; the caller acts on what Window
// returns. Used by AwdlDataInput.hpp, NanAnnounce.hpp, ItlIwxBz.inc and
// ItlIwxNanService.inc; Window is exercised by the host tests.
#pragma once
#include "AwdlMdns.hpp"
#include <string.h>

namespace nan_group {
// RXv3 reports a mask. Do not equate the PHY index or channel with a MAC.
enum Context : unsigned { Station, Nan, Both, Other };
// This mapping needs the link id before it is reused for anything else.
constexpr Context context(unsigned mask) {
    return mask==1 ? Station : mask==2 ? Nan : mask==3 ? Both : Other;
}
constexpr unsigned bucket(unsigned mask, unsigned slot) {
    return 4*context(mask)+(slot<4 ? slot : 3);
}
inline bool declared(bool ready, const uint8_t *peer, const uint8_t *sender) {
    static constexpr uint8_t zero[6]{};
    return ready && !(sender[0]&1) && memcmp(sender,zero,6) && !memcmp(peer,sender,6);
}
inline bool eligible(unsigned mask, bool xSlot, bool onPrimary) {
    return context(mask)!=Station || (xSlot && onPrimary);
}
inline bool answer(const uint8_t *ip, unsigned n) {
    using namespace awdl_mdns;
    Udp6 u{};
    return udp6(ip,n,Port,Port,u)==Qu::Modified && toMdnsGroup(ip) &&
        (u.dns[2]&0xf8)==0x80 && be16(ip+46) && udp6Sum(ip,u.udpLength)==0xffff;
}

enum Offer { None, Missing, Complete };
// The captured PTR and TXT spell the same instance with different case.
inline bool sameLabel(const uint8_t *a, const uint8_t *b, unsigned count) {
    auto fold = [](unsigned c) { return c>='A' && c<='Z' ? c+32 : c; };
    for (unsigned i=0; i<count; ++i) if (fold(a[i])!=fold(b[i])) return false;
    return true;
}
// Observed compact UDP form only. Match TXT to the PTR's instance even
// when TXT comes first. Reject ambiguous owners and truncated TLVs.
// The validated compact PTR label goes only to the local observer, through instance.
inline Offer service(const uint8_t *p, size_t n, const uint8_t **instance=nullptr) {
    if (instance) *instance=nullptr;
    static constexpr uint8_t suffix[]{7,'_','a','s','q','u','i','c',0xc0,11};
    const uint8_t *ptr = nullptr, *txt = nullptr;
    while (n>=3) {
        const unsigned len = p[1] | unsigned(p[2])<<8;
        if (len>n-3) return None;
        const auto *v = p+3;
        if (*p==2 && len>=17) {
            if (v[0]==11 && !v[1] && sameLabel(v+2,suffix,10) && v[12]==12) {
                if (len!=56 || v[13]!=39 || v[14] || v[17]!=36 || v[54]!=0xc0 || v[55] ||
                    (ptr && !sameLabel(ptr,v+18,36))) return None;
                ptr = v+18;
            } else if (len>=54 && v[0]==48 && !v[1] && v[2]==36 &&
                       sameLabel(v+39,suffix,10) && v[49]==16) {
                if ((v[50] | unsigned(v[51])<<8)!=len-54 || (txt && !sameLabel(txt,v+3,36))) return None;
                txt = v+3;
            }
        }
        p += 3+len;
        n -= 3+len;
    }
    if (n || !ptr) return None;
    if (instance) *instance=ptr-1;
    return txt && sameLabel(ptr,txt,36) ? Complete : Missing;
}

struct Row { uint64_t seen, handed, answers; };
struct Record {
    Row rows[16]{};
    uint64_t controls[4]{};
    uint64_t wrongPeer = 0, outsideX = 0, complete = 0, missing = 0, bulk = 0;
    uint64_t overlap = 0, backoff = 0, limited = 0, candidates = 0, lastUs = 0;
};
static_assert(sizeof(Record)==62*8,"group reader ABI");
struct Meter {
    Record log{};
    // Hypothetical starts only. Reserve the full 2 s plus 10 s quiet
    // even if TXT appears earlier. No active flag, timer or MAC change.
    uint64_t starts[3]{};
    // True when this offer starts a candidate, so that the listening window below can ask
    // for it.
    bool observe(Offer offer, uint64_t us, bool busy) {
        if (offer==None) return false;
        if (offer==Complete) { ++log.complete; return false; }
        ++log.missing;
        if (busy) { ++log.bulk; return false; }
        if (log.candidates) {
            if (us<log.lastUs || us-log.lastUs<2000000) { ++log.overlap; return false; }
            if (us-log.lastUs<12000000) { ++log.backoff; return false; }
        }
        auto &oldest = starts[log.candidates%3];
        if (log.candidates>=3 && us-oldest<60000000) { ++log.limited; return false; }
        oldest = log.lastUs = us;
        ++log.candidates;
        return true;
    }
};

/* The listening window.
 *
 * Facts it rests on (docs/REVIEW-FW-NAN-N3.md): the device hands us group data with the
 * AWDL BSSID only while a MAC carries the flag for all data frames (on hardware: 18 frames
 * to the interface); with that flag it neither sends nor recognises acknowledgements on any
 * MAC, also when the flag sits on a MAC of its own. No other filter of the command set
 * delivered one frame.
 *
 * A missing TXT in the declared peer's service list can precede a multicast
 * answer. The window also requires an outstanding local question and quiet
 * traffic. It is limited to one attempt with a 16 ms timer. It is taken back by a
 * timer whatever happens, at once when the answer came. Our frames to single devices wait
 * meanwhile. After it the acknowledgements are proved again from frames that ended; when
 * they do not come back, or the flag cannot be taken back, the device is restarted, and
 * no window is asked for ten minutes. Nothing here is kept beyond a restart of the device
 * except counters and that time.
 *
 * An ANY probe is not a reply. On hardware a probe was taken for one; the actual TXT
 * followed 233 us later on air, after the probe had asked for closure. No frame to a single
 * device went either way afterwards; 0.48 s later the X link was brought up, 0.22 s after
 * that our address sent nothing any more while the device still received, and the X link's
 * end 2 s later faulted the device before the proof was due. So: no X link is begun from
 * the opening command until the proof is over; the proof looks every 100 ms and ends at the first frame of the route
 * that was acknowledged; four that failed, or three given and none returned in 1.5 s,
 * restart the device at once, once, by the recovery's own rules; a window that was cut by
 * a restart of the device holds the next for ten minutes; one that took its answer holds
 * the next for a minute, one that took none for half a minute. */
struct Window {
    enum Phase : uint8_t { Closed, Wanted, Opening, Open, Closing, Proving };
    enum End : unsigned { Answer, TimeUp, LinkWent, Restarted, Ends };
    enum Do : unsigned { Nothing, SendOpen, SendClose, Judge, Restart };
    // One attempt for this driver lifetime, nominally 16 ms including
    // command latency. Timer scheduling and command completion can overrun it.
    static constexpr uint64_t openUs=2000000;
    static constexpr uint64_t proveUs = 3000000, holdUs = 600000000,
        muteUs = 1500000, tickUs = 100000, answerHoldUs = 60000000, emptyHoldUs = 30000000,
        retryUs = 50000, lateUs = 500000, graceUs = 200000, staleUs = 3000000, sampleUs = 250000,
        askUs = 10000000;
    static constexpr unsigned closeTries = 4, failedMost = 4, sentLeast = 3, busyPerSecond = 40;
    struct Record {
        uint64_t version = 2, wanted = 0, held = 0, notClosed = 0, notReady = 0, late = 0;
        uint64_t opened = 0, refused = 0, ended[Ends]{}, closeErrors = 0, restarts = 0;
        // Group frames with the AWDL BSSID that the device gave inside a window.
        uint64_t seen = 0, fromPeer = 0, taken = 0, answers = 0;
        uint64_t heldFrames = 0, stationFailed = 0;
        uint64_t healed = 0, unproven = 0, notHealed = 0;
        uint64_t lastOpenUs = 0, lastCloseUs = 0, lastOkay = 0, lastFailed = 0, openTotalUs = 0;
        // Our own questions that named the stream service, and offers without one before them.
        uint64_t asks = 0, notAsked = 0;
        // Proofs cut by a restart of the device, restarts for a route that
        // returned nothing, X links not begun for the window, the time to the first
        // acknowledged frame, and the last proof's sums: route frames given, station
        // frames acknowledged and failed.
        uint64_t cut = 0, mute = 0, xRefused = 0, healUs = 0, lastSent = 0, lastStationOkay = 0, lastStationFailed = 0;
    };
    static_assert(sizeof(Record)==37*8,"window reader ABI");
    Record log{};
    uint8_t phase = Closed, tries = 0;
    bool answered = false, busyNow = true;
    uint64_t wantedUs = 0, openedUs = 0, closedUs = 0, holdUntil = 0, generation = 0;
    uint64_t okAt = 0, failedAt = 0, sampledUs = 0, sampledFrames = 0;
    uint64_t sentAt = 0, stationOkAt = 0, stationFailedAt = 0;
    bool holdNext = false; // A restart of the device cut a window: the next want starts the hold.
    uint64_t stationOkay = 0; // Station frames that ended acknowledged, whenever.
    uint64_t askedUs = 0;
    // The window is for an answer our own stack waits for: one of its multicast DNS
    // questions named the stream service within the last ten seconds. Without that the
    // peer's list alone (it also stands while another device sends to the peer) asks nothing.
    constexpr void ask(uint64_t us) { askedUs = us ? us : 1; ++log.asks; }
    constexpr bool asked(uint64_t us) const { return askedUs && us>=askedUs && us-askedUs<askUs; }

    // Data frames counted by the caller, sampled as the peer's frames come. Busy until a
    // fresh sample says otherwise.
    constexpr bool traffic(uint64_t us, uint64_t frames) {
        if (!sampledUs || us<sampledUs || us-sampledUs>staleUs || frames<sampledFrames) {
            busyNow = true; sampledUs = us; sampledFrames = frames;
        } else if (us-sampledUs>=sampleUs) {
            busyNow = (frames-sampledFrames)*1000000>=busyPerSecond*(us-sampledUs);
            sampledUs = us; sampledFrames = frames;
        }
        return busyNow;
    }
    constexpr bool want(uint64_t us, uint64_t life) {
        if (phase!=Closed) { ++log.notClosed; return false; }
        if (holdNext) { holdNext = false; if (holdUntil<us+holdUs) holdUntil = us+holdUs; }
        if (us<holdUntil) { ++log.held; return false; }
        phase = Wanted; wantedUs = us; generation = life; ++log.wanted;
        return true;
    }
    // The flag stands or is being changed: group frames on the link's channel are ours to
    // judge, and our frames to single devices wait.
    constexpr bool listening() const { return phase==Opening || phase==Open || phase==Closing; }
    // A frame that ended without acknowledgement now says nothing about its receiver.
    constexpr bool covers(uint64_t us) const {
        return listening() || (phase==Proving && us>=closedUs && us-closedUs<graceUs);
    }
    // From the opening command to the end of the proof no X link is begun.
    constexpr bool settled() const { return phase<Opening; }
    constexpr void gone(End why) {
        if (phase==Closed) return;
        if (phase!=Wanted && phase!=Proving) ++log.ended[why];
        if (phase==Proving) ++log.cut;
        if (phase!=Wanted && why==Restarted) holdNext = true;
        phase = Closed;
    }
    constexpr uint64_t startUs() const {
        return openedUs;
    }
    constexpr Do next(uint64_t us, bool ready, uint64_t life) {
        if (phase!=Closed && life!=generation) { gone(Restarted); return Nothing; }
        switch (phase) {
        case Wanted:
            if (!ready) { ++log.notReady; phase = Closed; return Nothing; }
            if (us<wantedUs || us-wantedUs>lateUs) { ++log.late; phase = Closed; return Nothing; }
            answered=false;
            phase = Opening;
            return SendOpen;
        case Open:
            if (!answered && us>=startUs() && us-startUs()<openUs) return Nothing;
            phase = Closing; tries = 0;
            return SendClose;
        case Closing: return SendClose;
        case Proving: return Judge;
        default: return Nothing;
        }
    }
    // The command that set the flag came back. A refusal is answered by taking the flag
    // back all the same: what the device did with a failed command is not known.
    constexpr void opened(uint64_t us, bool ok) {
        if (phase!=Opening) return;
        openedUs = us; // Preserve a validated TXT received while the command slept.
        if (ok) { phase = Open; ++log.opened; log.lastOpenUs = us; }
        else { phase = Closing; tries = 0; ++log.refused; holdUntil = us+holdUs; }
    }
    constexpr Do closed(uint64_t us, bool ok, uint64_t okay, uint64_t failed, uint64_t sent = 0,
                        uint64_t stationOkay_ = 0, uint64_t stationFailed = 0) {
        if (phase!=Closing) return Nothing;
        if (!ok) {
            ++log.closeErrors;
            if (++tries<closeTries) return Nothing;
            phase = Closed; ++log.restarts; holdUntil = us+holdUs;
            return Restart;
        }
        ++log.ended[answered ? Answer : TimeUp];
        if (us>=openedUs) log.openTotalUs += us-openedUs;
        phase = Proving; closedUs = log.lastCloseUs = us; okAt = okay; failedAt = failed;
        sentAt = sent; stationOkAt = stationOkay_; stationFailedAt = stationFailed;
        // One window per need: none again while the stack has its answer, and not at once
        // when none came.
        const uint64_t until = us+(answered ? answerHoldUs : emptyHoldUs);
        if (holdUntil<until) holdUntil = until;
        return Nothing;
    }
    // The proof, asked every tick: frames of the route (to the one peer) that ended since
    // the close. The station's are recorded beside them and decide nothing.
    constexpr Do judge(uint64_t us, uint64_t okay, uint64_t failed, uint64_t sent = 0,
                       uint64_t stationOkay_ = 0, uint64_t stationFailed = 0) {
        if (phase!=Proving) return Nothing;
        const uint64_t since = us>=closedUs ? us-closedUs : 0;
        log.lastOkay = okay>=okAt ? okay-okAt : 0;
        log.lastFailed = failed>=failedAt ? failed-failedAt : 0;
        log.lastSent = sent>=sentAt ? sent-sentAt : 0;
        log.lastStationOkay = stationOkay_>=stationOkAt ? stationOkay_-stationOkAt : 0;
        log.lastStationFailed = stationFailed>=stationFailedAt ? stationFailed-stationFailedAt : 0;
        if (log.lastOkay) { phase = Closed; ++log.healed; log.healUs = since; return Nothing; }
        const bool mute = since>=muteUs && log.lastSent>=sentLeast && !log.lastFailed;
        if (log.lastFailed>=failedMost || mute) {
            phase = Closed; ++(mute ? log.mute : log.notHealed); ++log.restarts; holdUntil = us+holdUs;
            return Restart;
        }
        if (since<proveUs) return Nothing;
        phase = Closed; ++log.unproven;
        return Nothing;
    }
    // Microseconds until the next call is due; 0: none.
    static constexpr uint64_t left(uint64_t us, uint64_t from, uint64_t span) {
        return us>=from && us-from<span ? span-(us-from) : 1;
    }
    constexpr uint64_t due(uint64_t us) const {
        return phase==Wanted ? 1 : phase==Open ? (answered ? 1 : left(us,startUs(),openUs)) : phase==Closing ? retryUs :
               phase==Proving ? tickUs : 0;
    }
    // A group frame with the AWDL BSSID given by the device while the flag stood.
    constexpr void frame(bool peer, bool taken, bool answer) {
        ++log.seen;
        if (peer) ++log.fromPeer;
        if (taken) ++log.taken;
        if (peer && taken && answer && (phase==Opening || phase==Open)) { ++log.answers; answered = true; }
    }
};

}
