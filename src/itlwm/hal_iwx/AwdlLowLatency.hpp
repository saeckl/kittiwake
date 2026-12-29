// SPDX-License-Identifier: GPL-2.0
// The low-latency interface beside the AWDL one (llw0).
//
// Why. Sidecar sends its picture as a UDP stream to an address the iPad gives for it. The
// services of macOS want a second interface for that stream. Without it they log "Server
// ignoring low latency without local llw0", the stream's connection finds no route, and
// Sidecar ends with its error 32002 before a frame of the stream is sent.
//
// How the family's services ask for it. wifip2pd makes request 293 as a SET on the AWDL
// interface at every start of its own. The request carries companionOctets octets: a code
// at codeAt, which is `create` there, and room for the name of the interface at nameAt,
// which the driver fills in. wifip2pd then waits for an interface of that name whose
// registry role reads `roleName`.
//
// What the driver does. It makes an interface with the address of the AWDL interface, as
// on Apple's own hardware. What the stack sends on it takes the way of every packet of
// the AWDL interface. What a peer sends us goes to it by the destination of the IPv6
// packet (wayIn below). There is no separate link, no low-latency mode of the device and
// no schedule of its own.
//
// The stack knows an interface by a unique identifier, and the family gives it the
// address for one. Two interfaces of one address are refused: the family's init fails.
// So this interface is entered with uniqueId(): the address and one octet more.
//
// The interface is allowed from the start of the driver. The boot argument kittiwakellw=0
// keeps it off until an administrator sets the registry property `switchKey`.
//
// What the stream needs of the interface, from the kernel's source (xnu: nx_netif.c,
// nx_netif_netagent.c, nd6.c) and the family's code:
//   1. On Apple's hardware llw0 is a low-latency interface of the kernel's own kind (a
//      native Skywalk interface named "llw"): no IP routing, the stream's two addresses are
//      made up by the kernel (fd..::b, fd..::c) and name the flow. The native form is in
//      AirportLowLatencyNative.hpp. An interface of the legacy 802.11 family is an ordinary
//      one, for which the stack wants a route to that address (fc00::/7 on llw0).
//   2. The stack then asks who has the address (a neighbour solicitation). The iPad's
//      interface does not answer such questions. The driver answers in its place with the
//      address of the real-time peer the family named (neighbourAnswer below).
//   3. The family sets a packet size for the AWDL role only. The driver sets `mtu`;
//      without it nothing leaves the interface.
// The iPad's packets come from its made-up address to our link-local one; wayIn gives
// them to this interface by their source.
// and the notes the driver keeps about the interface. AirportItlwm uses it (AirportAWDL.cpp).
#pragma once
#include <stdint.h>
#include <string.h>

namespace awdl_llw {

constexpr int companionRequest = 293;
constexpr unsigned companionOctets = 24, codeAt = 4, nameAt = 8, nameOctets = 16;
constexpr uint32_t create = 1;
constexpr unsigned role = 2;
constexpr char roleName[] = "LowLatency", prefix[] = "llw";
constexpr char switchKey[] = "KittiwakeLowLatency", notesKey[] = "KittiwakeLowLatencyNotes";
// How the stream's packets leave (awdl_data::Stream), for a trial without a new build.
constexpr char formKey[] = "KittiwakeLowLatencyForm";
// A test asks for the link on 149 where the profile releases it (AwdlLink.hpp).
constexpr char link149Key[] = "KittiwakeLinkTest149";
constexpr char alias149Key[] = "KittiwakeLinkAlias149"; // awdl_link::alias, a trial
// The alias on 6 (a boolean), and in how many slots of sixteen our sequence then names 149 (0 to 15).
constexpr char alias6Key[] = "KittiwakeLinkAlias6", list149Key[] = "KittiwakeLinkList149";
// A trial. The stream's packets for the peer leave over the station to the access
// point, for the address the peer has in that network (48 bits, first octet lowest; 0 is off).
// Nothing goes to the peer directly on the station's channel. Off after every start.
constexpr char stationKey[] = "KittiwakeStreamViaStation";
// Whether the slots 0 and 8 follow the peer to the station's channel (0 or 1).
constexpr char slotsKey[] = "KittiwakeLowLatencySlots";
// A trial, off after every start (0 or 1). While the family sets its real-time peer
// up the Mac keeps the master it follows, if that master's root is the root the family names.
constexpr char startFollowsKey[] = "KittiwakeStartFollows";
// The packet size of the interface: that of the AWDL interface, whose way its packets take.
constexpr uint32_t mtu = 1484;

// The identifier the stack knows the interface by: the address and `idMark`. It differs
// from every identifier of six octets, so from that of the AWDL interface.
constexpr unsigned idOctets = 7;
constexpr uint8_t idMark = 'L';
inline void uniqueId(const uint8_t address[6], uint8_t id[idOctets])
{
    memcpy(id, address, 6);
    id[6] = idMark;
}
// Where the identifier and its length stand in the parameters the family hands to the
// stack (ifnet_init_eparams of the SDK's net/kpi_interface.h; the family writes the
// address and 6 to the same places). The tree's own headers leave that structure empty.
constexpr unsigned idAt = 0x10, idLengthAt = 0x18;
inline void enterUniqueId(void *eparams, const uint8_t *id)
{
    const uint32_t length = idOctets;
    memcpy(static_cast<uint8_t *>(eparams) + idAt, &id, sizeof(id));
    memcpy(static_cast<uint8_t *>(eparams) + idLengthAt, &length, sizeof(length));
}

inline uint32_t codeOf(const void *request)
{
    uint32_t code;
    memcpy(&code, static_cast<const uint8_t *>(request) + codeAt, sizeof(code));
    return code;
}

// Writes the name of the interface into the answer. False if it does not fit with its end.
inline bool answerName(void *request, const char *name)
{
    const size_t length = name ? strlen(name) : 0;
    if (!length || length >= nameOctets) return false;
    auto *out = static_cast<uint8_t *>(request) + nameAt;
    memset(out, 0, nameOctets);
    memcpy(out, name, length);
    return true;
}

// Whether the request names this interface (for a code that is not `create`). A request
// that names none is taken as one for the interface that exists.
inline bool namesInterface(const void *request, const char *name)
{
    const auto *asked = static_cast<const uint8_t *>(request) + nameAt;
    if (!asked[0]) return true;
    if (!name) return false;
    for (unsigned i = 0; i < nameOctets; ++i) {
        if (asked[i] != uint8_t(name[i])) return false;
        if (!asked[i]) return true;
    }
    return false; // a name without its end names nothing
}

// Where a received frame goes. `ipv6` is its IPv6 header of 40 octets, or null.
//   Awdl: everything while the low-latency interface is not up, everything that is not
//     IPv6, and IPv6 between link-local addresses: those are the AWDL interface's.
//   LowLatency: IPv6 for any other single address, and IPv6 from a unique local address
//     (fc00::/7) for a single address: the stream's packets come from the address the
//     peer made up for it and go to our link-local one, which both interfaces have.
//   Both: neighbour discovery and its like for a group (ICMPv6): a question for an
//     address of the low-latency interface is asked of a group that both are in.
enum class Way { Awdl, LowLatency, Both };
constexpr unsigned nextHeaderAt = 6, hopLimitAt = 7, sourceAt = 8, destinationAt = 24, icmpv6 = 58;
inline bool uniqueLocal(const uint8_t *address) { return (address[0] & 0xfe) == 0xfc; }
// The trial of stationKey: the frames of the low-latency interface that take the
// way over the station. IPv6 for a single address of a single station; the questions for a
// group (neighbour discovery) keep the way of the AWDL interface.
inline bool forStation(const uint8_t *frame, size_t length)
{
    if (!frame || length < 14 + 40 || (frame[0] & 1) || frame[12] != 0x86 || frame[13] != 0xdd) return false;
    return frame[14 + 24] != 0xff;
}
// The address an administrator gave: one of a single station, and not none.
inline bool stationAddress(uint64_t value) { return value && value < (uint64_t(1) << 48) && !(value & 1); }
inline bool linkLocal(const uint8_t *address) { return address[0] == 0xfe && (address[1] & 0xc0) == 0x80; }
inline Way wayIn(bool up, uint16_t etherType, const uint8_t *ipv6)
{
    if (!up || etherType != 0x86dd || !ipv6) return Way::Awdl;
    const uint8_t *to = ipv6 + destinationAt;
    if (to[0] == 0xff) return ipv6[nextHeaderAt] == icmpv6 ? Way::Both : Way::Awdl;
    if (linkLocal(to)) return uniqueLocal(ipv6 + sourceAt) ? Way::LowLatency : Way::Awdl;
    return Way::LowLatency;
}

// The answer to the stack's question who has a unique local address on this interface.
// `frame` is what the stack sends: Ethernet header, IPv6 header, neighbour solicitation.
// Answered is a solicitation that asks from an address of ours (not the one that tests an
// address before its use, which comes from "::") for a unique local address. The answer
// says the address is at `peer`. It is written to `answer` as a whole frame for the
// interface's input; the result is its length, 0 where nothing is to be answered.
constexpr unsigned etherOctets = 14, ipv6Octets = 40, solicitOctets = 24, answerOctets = etherOctets + ipv6Octets + 32;
constexpr uint8_t solicitation = 135, advertisement = 136;
enum class Asked { NotOne, Answered, NotForUs };
inline uint16_t icmpv6Sum(const uint8_t *source, const uint8_t *destination, const uint8_t *body, unsigned length)
{
    uint32_t sum = length + icmpv6;
    for (unsigned i = 0; i < 16; i += 2) sum += (source[i] << 8 | source[i + 1]) + (destination[i] << 8 | destination[i + 1]);
    for (unsigned i = 0; i + 1 < length; i += 2) sum += body[i] << 8 | body[i + 1];
    if (length & 1) sum += body[length - 1] << 8;
    while (sum >> 16) sum = (sum & 0xffff) + (sum >> 16);
    return uint16_t(~sum);
}
inline Asked neighbourAnswer(const uint8_t *frame, size_t length, const uint8_t peer[6], uint8_t answer[answerOctets])
{
    if (length < etherOctets + ipv6Octets + solicitOctets || frame[12] != 0x86 || frame[13] != 0xdd) return Asked::NotOne;
    const uint8_t *ip = frame + etherOctets, *ask = ip + ipv6Octets;
    if ((ip[0] >> 4) != 6 || ip[nextHeaderAt] != icmpv6 || ip[hopLimitAt] != 255 || ask[0] != solicitation || ask[1])
        return Asked::NotOne;
    const uint8_t *target = ask + 8, *from = ip + sourceAt;
    bool unspecified = true;
    for (unsigned i = 0; i < 16; ++i) if (from[i]) unspecified = false;
    if (unspecified || !uniqueLocal(target)) return Asked::NotForUs;
    memset(answer, 0, answerOctets);
    memcpy(answer, frame + 6, 6);          // to the address the question came from
    memcpy(answer + 6, peer, 6);
    answer[12] = 0x86; answer[13] = 0xdd;
    uint8_t *out = answer + etherOctets, *body = out + ipv6Octets;
    out[0] = 0x60;
    out[5] = 32;                           // payload: the advertisement and one option
    out[nextHeaderAt] = icmpv6;
    out[hopLimitAt] = 255;
    memcpy(out + sourceAt, target, 16);
    memcpy(out + destinationAt, from, 16);
    body[0] = advertisement;
    body[4] = 0x60;                        // solicited, override
    memcpy(body + 8, target, 16);
    body[24] = 2; body[25] = 1;            // option: the target's link-layer address
    memcpy(body + 26, peer, 6);
    const uint16_t sum = icmpv6Sum(out + sourceAt, out + destinationAt, body, 32);
    body[2] = uint8_t(sum >> 8); body[3] = uint8_t(sum);
    return Asked::Answered;
}

// The peer whose address answers: kept as one number so that the interface's output reads
// it without a lock. 0 is none; else the six octets and a mark above them.
constexpr uint64_t peerKnown = 1ull << 48;
inline uint64_t packPeer(const uint8_t peer[6])
{
    uint64_t packed = peerKnown;
    for (unsigned i = 0; i < 6; ++i) packed |= uint64_t(peer[i]) << (8 * i);
    return packed;
}
inline bool unpackPeer(uint64_t packed, uint8_t peer[6])
{
    for (unsigned i = 0; i < 6; ++i) peer[i] = uint8_t(packed >> (8 * i));
    return (packed & peerKnown) != 0;
}

// The requests the family's services make on the interface itself: how many, the last,
// and the first `kinds` different numbers with the last result of each.
struct Requests {
    static constexpr unsigned kinds = 12;
    struct Kind { uint16_t number = 0; bool set = false; uint32_t count = 0, result = 0; };
    uint32_t sets = 0, gets = 0, more = 0; // more: requests of a kind there was no room for
    Kind kind[kinds];
    void note(int number, bool set, uint32_t result)
    {
        ++(set ? sets : gets);
        for (auto &k : kind) {
            if (k.count && (k.number != uint16_t(number) || k.set != set)) continue;
            k.number = uint16_t(number); k.set = set; k.result = result; ++k.count;
            return;
        }
        ++more;
    }
};

// The interface as a native Skywalk interface (AirportLowLatencyNative.hpp).
// `native` chooses it over the interface of the legacy family, which no stream can use.
constexpr bool native = true;
// The family registers the interface with the stack after the request has been answered,
// so the answer names it by its prefix and the unit it registers with.
constexpr char nativeName[] = "llw0";
constexpr uint32_t nativeUnit = 0;
// One pool for both directions, as the legacy family's own driver for this interface has
// it: kind 1, buffers of 2048 octets, one buffer to a packet.
constexpr uint32_t poolKind = 1, poolPackets = 1024, bufferOctets = 2048, segmentOctets = 4096;
constexpr uint32_t sendQueue = 512, receiveQueue = 128;
// The registration of IOSkywalkEthernetInterface in the loaded family: 0x130 octets, the
// family fills it (initRegistrationInfo) and these fields are then set.
constexpr size_t registrationOctets = 0x130;
constexpr size_t regSubFamilyAt = 0x0c, regKindAt = 0x10, regCountAt = 0x14, regMediaAt = 0x24,
                 regMediaNowAt = 0x28, regPrefixAt = 0x30, regUnitAt = 0x38, regMtuAt = 0x48,
                 regMaxMtuAt = 0x4c, regAddressAt = 0x108;
constexpr uint32_t regSubFamilyWifi = 3, regKind = 1, regCount = 2, regMedia80211 = 0x80;
// The packet size a real Mac shows on this interface.
constexpr uint32_t nativeMtu = 1500;
inline void fillRegistration(uint8_t *info, const char *namePrefix, const uint8_t address[6])
{
    auto put = [&](size_t at, uint32_t value) { memcpy(info + at, &value, sizeof(value)); };
    put(regSubFamilyAt, regSubFamilyWifi);
    put(regKindAt, regKind);
    put(regCountAt, regCount);
    put(regMediaAt, regMedia80211);
    put(regMediaNowAt, regMedia80211);
    memcpy(info + regPrefixAt, &namePrefix, sizeof(namePrefix));
    put(regUnitAt, nativeUnit);
    put(regMtuAt, nativeMtu);
    put(regMaxMtuAt, nativeMtu);
    memcpy(info + regAddressAt, address, 6);
}
// The 802.11 requests of the stack (SIOCSA80211, SIOCGA80211 and their wider forms).
inline bool is80211Request(uint32_t command)
{
    return command == 0x802069c8U || command == 0x802869c8U || command == 0xc02069c8U ||
           command == 0xc02069c9U || command == 0xc02869c9U;
}
/* Sending. The kernel of macOS 26 hands the packets of a low-latency interface to
 * its provider through a call of its own (xnu, nx_netif_vp.c: nxnpi_queue_tx_push), which
 * the loaded IOSkywalkFamily of macOS 13 does not have. That family registers the older
 * set of calls, where the same place holds the "doorbell", and in the family this Mac
 * loads the doorbell is a stub that answers 0: the kernel asks it, is told that nothing
 * was taken, and frees every packet.
 * The driver puts its own function in that one place of its own interface's provider
 * and puts the stub back before the interface ends.
 *
 * The way to the place, read from the kernel of macOS 26.7.5 (Darwin 25.6): the family's
 * queue holds its ring, the ring its adapter, the adapter its nexus, the nexus its
 * provider. Each step is checked before the next, and nothing is written unless the
 * place holds exactly that stub. On any other build of the kernel nothing is tried. */
constexpr int pushKernelMajor = 25, pushKernelMinor = 6;
// The one build of the kernel the way was read from, as its version text names it.
constexpr char pushKernelBuild[] = "xnu-12377.161.15.702.20~3/RELEASE_X86_64";
inline bool pushKernel(int major, int minor, const char *text)
{
    if (major != pushKernelMajor || minor != pushKernelMinor || !text) return false;
    const size_t length = sizeof(pushKernelBuild) - 1;
    // The build's name anywhere in the text. Written out: the kernel's headers declare no search.
    for (size_t at = 0; at < 512 && text[at]; ++at) {
        size_t same = 0;
        while (same < length && text[at + same] == pushKernelBuild[same]) ++same;
        if (same == length) return true;
    }
    return false;
}
constexpr size_t queueRingAt = 0xc8;          // IOSkywalkPacketQueue of the loaded family
constexpr size_t ringAdapterAt = 0xb0, adapterNexusAt = 0x70, nexusProviderAt = 0x18;
constexpr size_t providerCallsAt = 0x48;      // the calls a provider registered, their version first
constexpr size_t callsSyncAt = 0x48, callsPushAt = 0x58;
constexpr uint32_t callsVersion = 1;
constexpr uint8_t pushStub[11] = {0x48, 0xb8, 0, 0, 0, 0, 0, 0, 0, 0, 0xc3}; // mov $0,%rax; ret
constexpr uint64_t kernelFloor = 0xffffff8000000000ull;
inline bool kernelPointer(uint64_t value) { return value >= kernelFloor && !(value & 7); }
inline bool kernelCode(uint64_t value) { return value >= kernelFloor; }
// The stub and the family's other calls lie within one megabyte of each other.
inline bool sameImage(uint64_t one, uint64_t other) { return (one > other ? one - other : other - one) < (1ull << 20); }
inline bool pushPlaceFits(uint32_t version, uint64_t now, uint64_t sync, const uint8_t *code)
{
    return version == callsVersion && kernelCode(now) && kernelCode(sync) && sameImage(now, sync) && code &&
           !memcmp(code, pushStub, sizeof(pushStub));
}
enum PushState : uint32_t { PushNotTried = 0, PushHooked = 1, PushOtherKernel = 2, PushNoRing = 3, PushBadRing = 4,
                            PushBadAdapter = 5, PushBadNexus = 6, PushBadProvider = 7, PushOtherCode = 8,
                            PushRestored = 9, PushBusy = 10 };
// What the kernel hands: one buffer with a whole Ethernet frame.
constexpr unsigned pushChainLimit = 256;
inline bool frameFits(uint32_t offset, uint32_t length)
{
    return length >= etherOctets && length <= nativeMtu + etherOctets && offset <= bufferOctets && length <= bufferOctets - offset;
}
// The kernel's two uses of the place: the old doorbell names a ring, the new call names
// no queue (the family registered none) and brings the address of the first packet.
inline bool isPush(const void *ringOrNone, uint64_t chainAt) { return !ringOrNone && kernelPointer(chainAt); }

// How far the making of the native interface came.
enum NativeStep : uint32_t { NotTried = 0, Attach = 1, Pools = 2, Queues = 3, Info = 4, Register = 5, Up = 6, Done = 7 };

// What the driver notes about the interface. AirportItlwm writes it as one line of text
// into the registry (notesKey).
struct Notes {
    bool allowed = false;        // switched on for this boot
    uint32_t asked = 0;          // requests 293
    uint32_t lastCode = 0;       // the code of the last one
    uint32_t refusedOff = 0;     // refused because it is not switched on
    uint32_t refusedOther = 0;   // refused for another reason; lastWhy names the last
    uint32_t lastWhy = 0;
    uint32_t made = 0, removed = 0;
    uint32_t enables = 0, disables = 0;
    bool present = false, up = false;
    char name[nameOctets] = {};
    uint64_t out = 0, outTaken = 0;   // packets of the stack on it, and those the data path took
    // Packets given to the station's queue, and those it did not take.
    // stationSent and stationFailed are the station's own counts at the moment the key was set.
    uint64_t viaStation = 0, viaStationRefused = 0;
    uint32_t stationSent = 0, stationFailed = 0;
    uint64_t in = 0;                  // received frames given to it
    uint64_t inCopies = 0, copyFailed = 0; // group frames given to it as well; copies that failed
    uint32_t mtuSet = 0;              // the packet size the stack took, 0 if it took none
    uint64_t asks = 0, answers = 0;   // neighbour questions for a unique local address; answered
    uint64_t noPeer = 0, answerFailed = 0; // not answered: no peer known; the answer could not be given
    Requests requests;
    uint32_t nativeStep = 0, nativeResult = 0; // the native interface: NativeStep, and what it stopped with
    uint64_t nativeOffered = 0;                // packets the stack offered it for sending
    uint32_t pushState = 0, form = 0;          // PushState; awdl_data::Stream
    uint32_t slots = 0;                        // 1: the slots 0 and 8 may follow the peer (slotsKey)
    uint64_t pushCalls = 0, pushBad = 0;       // calls of the kernel with packets; packets that were not one frame
    uint64_t nativeIn = 0, nativeInFailed = 0; // received frames given to the native interface; not given
    uint32_t nativeInWhy = 0;                  // what the last one failed with
    uint64_t published = 0;           // the sum below when the text was last written

    enum Why : uint32_t { None = 0, NoAwdl = 1, Stopping = 2, NoMemory = 3, InitFailed = 4, AttachFailed = 5,
                          NoName = 6, UnknownCode = 7, OtherName = 8,
                          InitFailedWithIfnet = 9, // init failed after the stack took the interface
                          NativeFailed = 10 };     // the native interface; nativeStep says where

    // The packet counts are written again when their sum has doubled.
    uint64_t sum() const { return out + in + inCopies + asks + requests.sets + requests.gets + nativeOffered + enables + disables +
                                  nativeIn + nativeInFailed; }
    bool due() const { return sum() && sum() >= 2 * published; }
    void written() { published = sum(); }
};

}
