// SPDX-License-Identifier: GPL-2.0
// Take the family's automatic broadcast master indication (MI) and send it as a frame in
// a verified slot on channel 44.
// Holds Descriptor, the view of one indication set of the family; Census, the address-free
// counts of layouts, offsets and refusals; Template, the accepted payload, whose tail()
// writes the fields behind a stamped PSF and leaves out a field with an unknown tag; and
// Scheduler, which admits one MI per window, at least 64 TU after the last one.
// Included by AwdlCoverage.hpp and AwdlPeerInput.hpp.
#pragma once
#include "AwdlLink.hpp"
#include "AwdlRxShape.hpp"
#include "AwdlShadow.hpp"
#include "AwdlRootPsf.hpp"
#include "AwdlTemplateCensus.hpp"
#include "AwdlPsfPlanner.hpp"
#include "AwdlParts.hpp"

namespace awdl_mif {
using namespace awdl_tx;
enum class Accept { Disarmed, Paused, Stale151, Destination, Layout, Prefix, Unknown,
                    Duplicate, Length, Missing24, Election, Count };
enum class Recovery { Owner, Generation, Lock, Conflict, Scan, Demand, Enable, Missing151,
                      Root151, Parent151, Election151, Count };
enum class BuildMi { Prefix, Ht, Tree, Size, Ok };
enum class Skip { Window, Grant, Budget, Spacing, PsfConflict, StaleTemplate, Count };

// Compare only direct one-hop family elections to a direct radio lock.
inline bool directElection(const uint8_t *e, const awdl_prediction::Anchor &a) {
    return e && !memcmp(e,a.root,6) && !memcmp(e+6,a.root,6) &&
        awdl_prediction::u32(e+16) == 1 && awdl_prediction::u32(e+12) &&
        awdl_prediction::u32(e+20) == a.metric && a.metric > awdl_prediction::u32(e+24);
}
struct ElectionLock {
    const awdl_prediction::Anchor *anchor = nullptr;
    uint32_t lock = 0;
};

enum class Unicast { QosSnap, Addba, OtherBlockAck, OtherAction, Other, AmsduData, Count };
inline Unicast unicastKind(const uint8_t *f, unsigned n, bool padded, bool descriptorAmsdu = false) {
    if (n < 24 || (f[0]&3) || (f[1]&0x40)) return Unicast::Other;
    const unsigned pad = padded ? 2 : 0;
    if (f[0] == 0x88) {
        // Use the RX decoder's bounded SNAP and fragment rules.
        const auto kind = awdl_data::qosClass(f, n, padded, descriptorAmsdu);
        if (kind == awdl_data::QosClass::Aggregate) return Unicast::AmsduData;
        if (kind == awdl_data::QosClass::Snap) return Unicast::QosSnap;
    }
    if (f[0] == 0xd0) {
        const unsigned body = 24 + ((f[1]&0x80) ? 4 : 0) + pad;
        if (n > body && f[body] == 3)
            return n > body+1 && !f[body+1] ? Unicast::Addba : Unicast::OtherBlockAck;
        return Unicast::OtherAction;
    }
    return Unicast::Other;
}

struct Descriptor {
    const uint8_t *bytes = nullptr;
    unsigned length = 0, offset = 0, bitmap = 0;
    bool broadcast = false;
    explicit Descriptor(const void *descriptor) {
        const auto *p = static_cast<const uint8_t *>(descriptor);
        if (!p) return;
        length = awdl_prediction::u16(p+40);
        memcpy(&bytes,p+48,sizeof(bytes));
        offset = awdl_prediction::u32(p+12);
        bitmap = awdl_prediction::u32(p+16);
        broadcast = awdl_prediction::u32(p+4) == UINT32_MAX && awdl_prediction::u16(p+8) == UINT16_MAX;
    }
};

// The tags of an indication the driver knows how to send or to refuse.
inline bool knownTag(unsigned tag) { return knownTemplateTag(tag); }

// Only this structure may be copied to the registry publisher.
struct Census {
    // The layout result of every master indication set, armed or not; the last bin is a good layout.
    uint32_t layoutDryRun[unsigned(Accept::Count)+1]{};
    LayoutCensus<32> layouts;
    uint32_t rootChanges = 0, rearmGates[unsigned(awdl_shadow::ReportGate::Count)]{};
    uint32_t rearmPolicy[12]{}, electionOrder[3]{}; // 151 newer, 225 newer, unresolved
    uint32_t recovery[unsigned(Recovery::Count)]{};
    uint64_t rearmUs = 0;
    struct Bin { uint32_t ms, count; } offsets[128]{};
    unsigned offsetBins = 0, offsetOverflow = 0, lastBitmap = 0, lastLength = 0;
    uint32_t calls229 = 0, length229 = 0, accepted = 0, refusals[unsigned(Accept::Count)]{};
    // Fields with a tag the driver does not know, over every indication set, and the last tag.
    uint32_t unknownFields = 0, lastUnknownTag = 0;
    void observe(const Descriptor &d, const uint8_t *vif) {
        layouts.observe(d.bytes,d.length,vif);
        for (unsigned i = 0; d.bytes && d.length-i >= 3;) {
            const unsigned n = awdl_prediction::u16(d.bytes+i+1);
            if (n > d.length-i-3) break;
            if (!knownTag(d.bytes[i])) { awdl_prediction::increment(unknownFields); lastUnknownTag = d.bytes[i]; }
            i += 3+n;
        }
        lastBitmap = d.bitmap;
        lastLength = d.length;
        unsigned i = 0;
        const unsigned ms = d.offset/1000;
        while (i < offsetBins && offsets[i].ms != ms) ++i;
        if (i == sizeof(offsets)/sizeof(offsets[0])) {
            awdl_prediction::increment(offsetOverflow);
            return;
        }
        if (i == offsetBins) { ++offsetBins; offsets[i].ms = ms; }
        awdl_prediction::increment(offsets[i].count);
    }
    void advertiser(bool present) {
        // Matched programChipWithNewMaster constructs a fixed 44-byte record.
        // The virtual callback has no length argument. Never inspect the record.
        length229 = present ? 44 : 0;
        awdl_prediction::increment(calls229);
    }
};

struct Template {
    uint8_t payload[maxMpdu]{};
    unsigned length = 0, offset = 0, bitmap = 0, electionIndex = 0;
    uint64_t generation = 0, epoch = 0, serial = 0;
    // A 225 may arrive on either side of the 151 service update.
    unsigned serviceOffset = 0;
    uint32_t raceLock = 0;
    uint64_t raceRevision = 0;
    void invalidate() { length = 0; ++serial; }
    static bool electionMatches(const uint8_t *a, const uint8_t *b) {
        return b && !memcmp(a,b,12) && !memcmp(a+16,b+16,12);
    }
    static const uint8_t *election151(const Template151 &psf) {
        awdl_prediction::Slice tree{};
        return familyElection(psf,&tree);
    }
    bool current(const Template151 &psf, ElectionLock lock = {}) const {
        const auto *family = election151(psf);
        if (!length || !family || generation != psf.revision.generation || epoch != psf.revision.epoch)
            return false;
        (void)lock;
        if (!serviceOffset) return true;
        const auto *service = payload+serviceOffset;
        const unsigned n = awdl_prediction::u16(service-2);
        // The group mask and its packed service bytes belong to the latest offer.
        return n >= serviceHeader && n == awdl_prediction::u16(psf.bytes+1) &&
            !memcmp(service+5,psf.bytes+8,n-5);
    }
    // The tags of an indication the driver knows how to send or to refuse.
    static bool knownTag(unsigned tag) { return awdl_mif::knownTag(tag); }
    // A deferred 225 must pass the same structural checks as a live SET.
    static Accept descriptorLayout(const Descriptor &d, unsigned &election, unsigned &service) {
        if (!d.broadcast) return Accept::Destination;
        if (!d.length || !d.bytes || d.length > maxMpdu) return Accept::Layout;
        unsigned seen = 0;
        (void)service;
        for (unsigned i = 0; i < d.length;) {
            if (d.length-i < 3) return Accept::Layout;
            const auto tag = d.bytes[i];
            const unsigned n = awdl_prediction::u16(d.bytes+i+1);
            i += 3;
            if (n > d.length-i) return Accept::Layout;
            unsigned fixed = 0;
            switch (tag) {
            case 4: case 5: case 18: return Accept::Prefix;
            case 6:
                if (service) return Accept::Duplicate;
                service = i;
                break;
            case 2: case 7: case 20: case 33: break;
            case 12: fixed = 47; break;
            case 16: fixed = 40; break;
            case 17: fixed = 14; break;
            case 21: fixed = 2; break;
            case 24: fixed = 40; election = i; break;
            default:
                // Left out of the frame by tail(); the rest of the indication stands.
                if (!AWDL_PART_TEMPLATE_OMITS_UNKNOWN) return Accept::Unknown;
                break;
            }
            if (fixed) {
                if (seen & (1u << tag)) return Accept::Duplicate;
                if (n != fixed) return Accept::Length;
                seen |= 1u << tag;
            }
            i += n;
        }
        if (!election) return Accept::Missing24;
        return Accept::Count;
    }
    // A native SET refused for its layout before any other check was made.
    void refuseLayout(Accept cause, Census &c) {
        awdl_prediction::increment(c.refusals[unsigned(cause)]);
        if (length) invalidate();
    }
    // Restoring accepted bytes does not count as another native SET.
    bool accept(const Descriptor &d, bool live, bool paused, const Template151 &psf, Census &c,
                ElectionLock lock = {}, Accept *refusal = nullptr, bool nativeSet = true) {
        auto refuse = [&](Accept cause) {
            if (refusal) *refusal = cause;
            if (nativeSet) awdl_prediction::increment(c.refusals[unsigned(cause)]);
            if (length) invalidate();
            return false;
        };
        if (!live) return refuse(Accept::Disarmed);
        if (paused) return refuse(Accept::Paused);
        const auto *expected = election151(psf);
        if (!expected || !psf.revision.generation || !psf.revision.epoch) return refuse(Accept::Stale151);
        unsigned election = 0, service = 0;
        const auto layout = descriptorLayout(d,election,service);
        if (layout != Accept::Count) return refuse(layout);
        (void)lock;
        raceLock = 0;
        serviceOffset = service;
        memcpy(payload,d.bytes,d.length);
        length = d.length;
        bitmap = d.bitmap;
        offset = d.offset;
        electionIndex = election;
        generation = psf.revision.generation;
        epoch = psf.revision.epoch;
        ++serial;
        if (nativeSet) awdl_prediction::increment(c.accepted);
        return true;
    }

    // A dry run computes the exact OFDM charge before reserving the shared queue.
    // The caller supplies the already stamped PSF for this instant on the write pass.
    BuildMi tail(Mode mode, const Identity &local, RxStreams streams, unsigned &size, Mpdu *frame) const {
        return tailOf(payload,length,mode,local,streams,size,frame);
    }
    // The same for any fields of the family's. `alsoTag`: one tag the driver does not know
    // that is written as the family set it (the real-time group of AwdlRealTimePeer.hpp).
    static BuildMi tailOf(const uint8_t *payload, unsigned length, Mode mode, const Identity &local, RxStreams streams,
                          unsigned &size, Mpdu *frame, unsigned alsoTag = 0) {
        size = 40+76+24+44;
        if (frame && frame->size < size) return BuildMi::Prefix;
        for (unsigned i = 0; i < length;) {
            const auto *field = payload+i;
            const unsigned n = awdl_prediction::u16(field+1);
            unsigned wire = n;
            const auto *value = field+3;
            uint8_t normalized[12];
            if (omittedTemplateTag(field[0]) && !(alsoTag && field[0] == alsoTag)) { i += 3+n; continue; }
            if (field[0] == 7) {
                wire = htPlaceholder({value,n},streams,normalized);
                if (!wire) return BuildMi::Ht;
                value = normalized;
            } else if (field[0] == 20) {
                TreeRefusals ignored{};
                if (!treePlaceholder({value,n},local,normalized,ignored) ||
                    (mode == Mode::Root && n != 6)) return BuildMi::Tree;
                wire = mode == Mode::Root ? 6 : 12;
                value = normalized;
            }
            if (3+wire > maxMpdu-size) return BuildMi::Size;
            if (frame) {
                auto *dest = frame->bytes+size;
                dest[0] = field[0];
                put16(dest+1,wire);
                memcpy(dest+3,value,wire);
            }
            size += 3+wire;
            i += 3+n;
        }
        if (frame) { frame->bytes[30] = 3; frame->size = size; }
        return BuildMi::Ok;
    }
};

struct Scheduler {
    uint64_t consumed = 0, lastMi = 0, lastPsf = 0;
    uint64_t waitingOpening = 0, waitingSerial = 0;
    unsigned skips[unsigned(Skip::Count)]{}, builds[unsigned(BuildMi::Ok)]{};
    uint32_t attempts = 0, completions = 0, errors[5]{};
    uint64_t airtime = 0;
    // Only one session START per second is admitted. Keep the last two event times
    // for boundary jitter and report counts over the trailing host second.
    struct Rate {
        uint64_t recent[2]{};
        void add(uint64_t ns) { recent[1] = recent[0]; recent[0] = ns; }
        unsigned count(uint64_t ns) const {
            unsigned n = 0;
            for (auto t : recent) if (t && ns >= t && ns-t < 1000000000ULL) ++n;
            return n;
        }
    } requests, grants, opportunities;
    uint64_t opportunityOpening = 0;
    bool psfFirst(uint64_t now) const {
        if (lastPsf && now >= lastPsf && now-lastPsf < 1500000 &&
            (!lastMi || (now >= lastMi && now-lastMi >= 1000000))) return false;
        return lastPsf <= lastMi;
    }
    static constexpr uint64_t minSpacingUs = 64*tu;
    // A window opening at `opening` cannot hold the MIF at this offset: there is no template,
    // or its place is closer to the last one than the smallest spacing.
    bool spacingExcludes(uint64_t opening, const Template &mi) const {
        if (!mi.length) return true;
        const uint64_t target = opening+mi.offset;
        return lastMi && target >= lastMi && target-lastMi < minSpacingUs;
    }
    void skip(uint64_t opening, Skip why) {
        if (opening <= consumed) return;
        consumed = opening;
        awdl_prediction::increment(skips[unsigned(why)]);
    }

    Plan poll(const Slot &s, const awdl_prediction::NativePlan &plan, uint16_t aw, uint16_t served,
              const Template &mi, uint64_t now, bool conflict, DispatchWindow &out, bool measuredPresence = false,
              bool single = false) {
        if (s.opening <= consumed) return Plan::Skip;
        auto reject = [&](Skip why) { skip(s.opening,why); return Plan::Skip; };
        if (!mi.length || (waitingOpening == s.opening && waitingSerial != mi.serial))
            return reject(Skip::StaleTemplate);
        const unsigned index = plan.slot(aw);
        if (!rootPlanHeader(plan) || index >= 16 ||
            (!measuredPresence && plan.channel(plan.bytes,index) != awdl_link::channel()) || // Root-proven presence EAW.
            !(mi.bitmap & served & (1u << index)) ||
            s.nativePrimary != awdl_link::channel() || s.rootPrimary != awdl_link::channel()) return reject(Skip::Window);
        if (conflict) return reject(Skip::PsfConflict);
        if (!s.confirmed || s.grantEnd <= s.confirmedOpening) return reject(Skip::Grant);
        if (mi.offset >= LocalTimeline::eawUs || s.opening > UINT64_MAX-LocalTimeline::eawUs)
            return reject(Skip::Window);
        // The single frame goes at the series' place in the window or, when that has
        // passed, at once. It does not go at the window's first moment: the peer is not
        // listening yet, and the frame is not acknowledged there (device status 0x83).
        uint64_t offset = mi.offset;
        if (single && now > s.opening && now-s.opening > offset && now-s.opening < LocalTimeline::eawUs)
            offset = now-s.opening;
        const auto target = s.opening+offset;
        // `single`: one frame the family waits for, not one of the periodic series. The
        // series' spacing does not hold it back.
        if (!single && lastMi && (target < lastMi || target-lastMi < minSpacingUs)) return reject(Skip::Spacing);
        // The current plan proves channel 44 for the EAW. A matched START proves
        // local coverage only up to the conservative request-relative END.
        const uint64_t need = s.guardUs+s.maxLaunchDelayUs+2*s.airtimeUs+flushMarginUs;
        if (offset < s.guardUs || LocalTimeline::eawUs-offset < need)
            return reject(Skip::Window);
        if (target < s.confirmedOpening || target-s.confirmedOpening < s.guardUs ||
            s.grantEnd < target || s.grantEnd-target < need) return reject(Skip::Grant);
        const auto slotEnd = s.opening+LocalTimeline::eawUs;
        const auto end = (slotEnd < s.grantEnd ? slotEnd : s.grantEnd)-s.guardUs;
        out = {target,end,s.maxLaunchDelayUs,end-s.airtimeUs,end-s.airtimeUs-flushMarginUs};
        if (now < target) {
            waitingOpening = s.opening;
            waitingSerial = mi.serial;
            return Plan::Wait;
        }
        if (now-target > out.slack()) return reject(Skip::Window);
        consumed = s.opening;
        return Plan::Dispatch;
    }
};
}
