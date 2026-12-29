// SPDX-License-Identifier: GPL-2.0
/*
 * The low-latency interface as a native Skywalk interface.
 *
 * The stream of a second display does not use a socket on llw0. It opens a channel on the
 * interface's own netif nexus ("channel-flow"). The kernel gives that kind of nexus only to
 * a native Skywalk interface whose name starts with "llw" (xnu, nx_netif_flags_init). An
 * interface of the legacy 802.11 family never gets it.
 *
 * This class is the skeleton of that interface: it registers with the stack and has its
 * pools and queues, and it carries no data yet. It derives from IOSkywalkEthernetInterface
 * as the IOSkywalkFamily that this build loads declares it (include/Airport; the order of
 * the virtual functions and the sizes 0xd0 and 0x110 were compared with that binary). It
 * does not derive from IO80211SkywalkInterface: the header of that class in this tree is
 * for a later family and does not fit the legacy one.
 *
 * The order of the steps follows ItlLLWInterface of ForbiddenItlwm (retropineaple, commit
 * 3caa21b, GPL-2.0; docs/PROVENANCE.md), which reports the same interface on the current
 * 802.11 family. The numbers of the registration are what the loaded family was read to
 * take. No code of Apple is in it.
 */
#ifndef AirportLowLatencyNative_hpp
#define AirportLowLatencyNative_hpp

#include <IOKit/IOWorkLoop.h>
#include <IOKit/IOEventSource.h>
#include <Airport/IOSkywalkEthernetInterface.h>
#include <Airport/IOSkywalkPacketBufferPool.h>
#include <libkern/version.h>

class AirportItlwm;

// The queues of the loaded IOSkywalkFamily, declared by the functions it exports and no
// more. They are event sources; nothing of their layout is used here.
class IOSkywalkPacketQueue;
// A packet of the family's pool, by the functions the family exports for it.
class IOSkywalkPacket {
public:
    IOReturn prepareWithQueue(IOSkywalkPacketQueue *, unsigned int direction, unsigned int options);
    IOReturn setDataLength(unsigned int);
    unsigned int getDataLength() const;
    unsigned short getDataOffset() const;
    unsigned int getPacketBufferCount() const;
    void *getDataVirtualAddress() const;
};
class IOSkywalkNetworkPacket : public IOSkywalkPacket {
public:
    IOReturn setHeadroom(unsigned char);
    IOReturn setLinkHeaderLength(unsigned char);
};
class IOSkywalkTxSubmissionQueue {
public:
    static IOSkywalkTxSubmissionQueue *withPool(IOSkywalkPacketBufferPool *, unsigned int capacity,
        unsigned int id, OSObject *owner,
        unsigned int (*action)(OSObject *, IOSkywalkTxSubmissionQueue *, IOSkywalkPacket *const *, unsigned int, void *),
        void *refCon, unsigned int options);
};
class IOSkywalkTxCompletionQueue {
public:
    static IOSkywalkTxCompletionQueue *withPool(IOSkywalkPacketBufferPool *, unsigned int capacity,
        unsigned int id, OSObject *owner,
        unsigned int (*action)(OSObject *, IOSkywalkTxCompletionQueue *, IOSkywalkPacket **, unsigned int, void *),
        void *refCon, unsigned int options);
};
class IOSkywalkRxCompletionQueue {
public:
    static IOSkywalkRxCompletionQueue *withPool(IOSkywalkPacketBufferPool *, unsigned int capacity,
        unsigned int id, OSObject *owner,
        unsigned int (*action)(OSObject *, IOSkywalkRxCompletionQueue *, IOSkywalkPacket **, unsigned int, void *),
        void *refCon, unsigned int options);
    // Asks the queue to fetch what was received; it calls `action` for the packets.
    IOReturn requestEnqueue(void *refCon, unsigned int options);
};

/* The kernel's own functions for a packet it hands over (awdl_llw::pushStub):
 * declared as xnu declares them (bsd/skywalk/packet/os_packet.h, nexus/os_nexus.h), in
 * the library com.apple.kpi.private. The loaded IOSkywalkFamily uses the same ones. */
extern "C" {
typedef uint64_t kern_packet_t;
struct __kern_buflet;
struct __kern_channel_ring;
struct kern_nexus;
struct kern_nexus_provider;
kern_packet_t kern_packet_get_next(kern_packet_t);
struct __kern_buflet *kern_packet_get_next_buflet(kern_packet_t, const struct __kern_buflet *);
void *kern_buflet_get_data_address(const struct __kern_buflet *);
uint32_t kern_buflet_get_data_offset(const struct __kern_buflet *);
uint32_t kern_buflet_get_data_length(const struct __kern_buflet *);
void *kern_nexus_get_context(const struct kern_nexus *);
void *kern_channel_ring_get_context(const struct __kern_channel_ring *);
}

class LowLatencyNative : public IOSkywalkEthernetInterface {
    OSDeclareDefaultStructors(LowLatencyNative)
public:
    void free() override;
    void stop(IOService *) override;
    bool willTerminate(IOService *, IOOptionBits) override;
    IOReturn setPowerState(unsigned long, IOService *) override;
    SInt32 initBSDInterfaceParameters(ifnet_init_eparams *, sockaddr_dl **) override;
    IOReturn processBSDCommand(ifnet_t, UInt, void *) override;
    SInt32 setInterfaceEnable(bool) override;
    const char *getBSDNamePrefix(void) override;

    // Under the controller's gate. Leaves nothing behind where it fails.
    IOReturn bringUp(AirportItlwm *controller, IOWorkLoop *loop, const ether_addr &address,
                     const uint8_t *uniqueId);
    void retire(); // not under the gate

    // A received frame with its Ethernet header, under the controller's gate.
    // The packet stays the caller's. False where the stack did not get it; inWhy says why.
    bool deliver(mbuf_t packet);
    // Takes the kernel's call for sending (awdl_llw::pushStub). Tried again where it could
    // not be done yet; does nothing once it is done.
    void hookPush();
    uint32_t pushState = 0;                // awdl_llw::PushState
    uint64_t pushCalls = 0, pushBad = 0;
    uint64_t in = 0, inFailed = 0;
    uint32_t inWhy = 0;

    uint32_t step = 0;      // how far bringUp came (awdl_llw::NativeStep)
    uint32_t result = 0;    // what the step it stopped at answered
    uint64_t offered = 0;   // packets the stack offered for sending; none is taken yet
    uint32_t enables = 0, disables = 0;
    bool up = false;

private:
    static UInt32 offeredForSending(OSObject *owner, IOSkywalkTxSubmissionQueue *,
                                    IOSkywalkPacket *const *, UInt32 count, void *);
    void releaseAll();
    static UInt32 receivedForStack(OSObject *owner, IOSkywalkRxCompletionQueue *, IOSkywalkPacket **packets,
                                   UInt32 room, void *);
    static errno_t pushed(struct kern_nexus_provider *, struct kern_nexus *, void *ringOrNone,
                          kern_packet_t *chain, uint32_t *, uint32_t *);
    void takePushed(kern_packet_t first);
    void unhookPush();
    uint64_t *pushPlace = nullptr;         // where our function stands; null while it does not
    uint64_t pushWas = 0;                  // what stood there
    bool pushTrying = false;
    IOSkywalkPacket *received = nullptr;   // made and filled, until the queue fetches it

    IOWorkLoop *loop = nullptr;
    IOSkywalkPacketBufferPool *pool = nullptr;
    // Sending, sent, received: the three the legacy family's own driver registers.
    static constexpr unsigned queueCount = 3;
    IOEventSource *queue[queueCount] = {};
    unsigned queuesAdded = 0;
    bool attached = false, registered = false;
    uint8_t stackId[8] = {};
    AirportItlwm *owner = nullptr; // retained until free
};

#endif
