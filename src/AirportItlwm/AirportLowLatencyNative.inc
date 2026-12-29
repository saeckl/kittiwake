// SPDX-License-Identifier: GPL-2.0
// The native low-latency interface (AirportLowLatencyNative.hpp). Included by AirportAWDL.cpp.

OSDefineMetaClassAndStructors(LowLatencyNative, IOSkywalkEthernetInterface)

const char *LowLatencyNative::getBSDNamePrefix(void) { return awdl_llw::prefix; }

// The registration runs inside request 293, under the controller's gate. A power change
// that waited for an acknowledgement there would wait for that gate.
IOReturn LowLatencyNative::setPowerState(unsigned long, IOService *) { return IOPMAckImplied; }

// The stack knows an interface by a unique identifier, and the family enters the address.
// The AWDL interface has that address already, so this one gets its own (awdl_llw::uniqueId).
SInt32 LowLatencyNative::initBSDInterfaceParameters(ifnet_init_eparams *params, sockaddr_dl **address)
{
    const SInt32 answer = IOSkywalkEthernetInterface::initBSDInterfaceParameters(params, address);
    if (answer == 0 && params) awdl_llw::enterUniqueId(params, stackId);
    return answer;
}

// The 802.11 requests are made on the AWDL interface. This one answers none of them.
IOReturn LowLatencyNative::processBSDCommand(ifnet_t net, UInt command, void *data)
{
    if (awdl_llw::is80211Request(command)) return EINVAL;
    return IOSkywalkEthernetInterface::processBSDCommand(net, command, data);
}

// The family's sending queue. The kernel of macOS 26 does not come this way for a
// low-latency interface (awdl_llw::pushStub), so nothing is taken here. Counted.
UInt32 LowLatencyNative::offeredForSending(OSObject *owner, IOSkywalkTxSubmissionQueue *,
                                           IOSkywalkPacket *const *, UInt32 count, void *)
{
    if (auto *self = OSDynamicCast(LowLatencyNative, owner))
        __atomic_fetch_add(&self->offered, count, __ATOMIC_RELAXED);
    return 0;
}

// The stack switches the interface on and off (ifconfig up, or the services). The link
// is reported with it: 1 says the report is valid, 2 that the link is active.
SInt32 LowLatencyNative::setInterfaceEnable(bool enable)
{
    const SInt32 answer = IOSkywalkEthernetInterface::setInterfaceEnable(enable);
    reportLinkStatus(enable ? 3 : 1, awdl_llw::regMedia80211);
    // The family enables the interface when a program has connected, after the rings were made.
    if (enable) hookPush();
    __atomic_store_n(&up, enable, __ATOMIC_RELAXED);
    __atomic_fetch_add(enable ? &enables : &disables, 1, __ATOMIC_RELAXED);
    return answer;
}

IOReturn LowLatencyNative::bringUp(AirportItlwm *controller, IOWorkLoop *workLoop, const ether_addr &address,
                                   const uint8_t *uniqueId)
{
    using Step = awdl_llw::NativeStep;
    // Nothing is registered with the stack before the last step, so every earlier way out
    // only has to give back what was made.
    auto stop = [&](IOReturn why) {
        result = uint32_t(why);
        releaseAll();
        if (attached) { attached = false; detach(controller); }
        return why;
    };
    if (!controller || !workLoop || !uniqueId || attached) return kIOReturnBadArgument;
    memcpy(stackId, uniqueId, awdl_llw::idOctets);
    controller->retain();
    owner = controller;

    step = Step::Attach;
    if (!attach(controller)) return stop(kIOReturnError);
    attached = true;
    if (!start(controller)) return stop(kIOReturnError);
    setProperty("IO80211InterfaceRole", awdl_llw::roleName);
    setProperty("IO80211VirtualInterfaceRole", awdl_llw::roleName);
    loop = workLoop;
    loop->retain();

    step = Step::Pools;
    const IOSkywalkPacketBufferPool::PoolOptions options = {
        awdl_llw::poolPackets, awdl_llw::poolPackets, awdl_llw::bufferOctets, 1, awdl_llw::segmentOctets, 0, 0
    };
    pool = IOSkywalkPacketBufferPool::withName("Kittiwake LL Pool", this, awdl_llw::poolKind, &options);
    if (!pool) return stop(kIOReturnNoMemory);

    step = Step::Queues;
    queue[0] = reinterpret_cast<IOEventSource *>(IOSkywalkTxSubmissionQueue::withPool(
        pool, awdl_llw::sendQueue, 0, this, offeredForSending, nullptr, 0));
    queue[1] = reinterpret_cast<IOEventSource *>(IOSkywalkTxCompletionQueue::withPool(
        pool, awdl_llw::sendQueue, 0, this, nullptr, nullptr, 0));
    queue[2] = reinterpret_cast<IOEventSource *>(IOSkywalkRxCompletionQueue::withPool(
        pool, awdl_llw::receiveQueue, 0, this, receivedForStack, nullptr, 0));
    for (auto *q : queue) if (!q) return stop(kIOReturnNoMemory);
    for (auto *q : queue) {
        const IOReturn added = loop->addEventSource(q);
        if (added != kIOReturnSuccess) return stop(added);
        ++queuesAdded;
    }

    step = Step::Info;
    IOSkywalkEthernetInterface::RegistrationInfo info;
    static_assert(sizeof(info) == awdl_llw::registrationOctets, "the registration the loaded family takes");
    bzero(&info, sizeof(info));
    if (!initRegistrationInfo(&info, 1, sizeof(info))) return stop(kIOReturnBadArgument);
    awdl_llw::fillRegistration(reinterpret_cast<uint8_t *>(&info), awdl_llw::prefix, address.octet);

    step = Step::Register;
    IOSkywalkPacketQueue *queues[queueCount];
    for (unsigned i = 0; i < queueCount; ++i) queues[i] = reinterpret_cast<IOSkywalkPacketQueue *>(queue[i]);
    // The family undoes its own half where this fails.
    const IOReturn taken = registerEthernetInterface(&info, queues, queueCount, pool, pool, 0);
    if (taken != kIOReturnSuccess) return stop(taken);
    registered = true;

    step = Step::Up;
    for (auto *q : queue) q->enable();
    // The family does not publish the interface itself. Its client, which makes the
    // stack's interface, matches only on a registered service.
    registerService();
    step = Step::Done;
    result = 0;
    return kIOReturnSuccess;
}

/* Sending (awdl_llw::pushStub). One interface at a time has its function in
 * the kernel's place; `pushRunning` counts the calls that are inside it. */
static LowLatencyNative *pushOwner;
static int32_t pushRunning;

errno_t LowLatencyNative::pushed(struct kern_nexus_provider *, struct kern_nexus *, void *ringOrNone,
                                 kern_packet_t *chain, uint32_t *, uint32_t *)
{
    // The old doorbell: answered as the stub answered it.
    if (!awdl_llw::isPush(ringOrNone, reinterpret_cast<uint64_t>(chain))) return 0;
    __atomic_fetch_add(&pushRunning, 1, __ATOMIC_ACQ_REL);
    if (auto *self = __atomic_load_n(&pushOwner, __ATOMIC_ACQUIRE)) self->takePushed(*chain);
    __atomic_fetch_sub(&pushRunning, 1, __ATOMIC_ACQ_REL);
    // Nothing is taken out of the chain: every packet was copied, and the kernel frees what
    // is left, as it did with the stub. It counts them as dropped; `pushCalls` and the
    // controller's `out` say what was really sent on.
    return 0;
}

void LowLatencyNative::takePushed(kern_packet_t first)
{
    __atomic_fetch_add(&pushCalls, 1, __ATOMIC_RELAXED);
    unsigned walked = 0;
    for (kern_packet_t packet = first; packet && walked < awdl_llw::pushChainLimit;
         packet = kern_packet_get_next(packet), ++walked) {
        const auto *buffer = kern_packet_get_next_buflet(packet, nullptr);
        const auto *base = buffer ? static_cast<const uint8_t *>(kern_buflet_get_data_address(buffer)) : nullptr;
        const uint32_t offset = buffer ? kern_buflet_get_data_offset(buffer) : 0;
        const uint32_t length = buffer ? kern_buflet_get_data_length(buffer) : 0;
        if (!base || !awdl_llw::frameFits(offset, length)) {
            __atomic_fetch_add(&pushBad, 1, __ATOMIC_RELAXED);
            continue;
        }
        if (owner) owner->outputFromLowLatencyNative(base + offset, length);
    }
}

void LowLatencyNative::hookPush()
{
    using namespace awdl_llw;
    if (pushPlace || __atomic_exchange_n(&pushTrying, true, __ATOMIC_ACQ_REL)) return;
    auto done = [&](uint32_t state) {
        pushState = state;
        __atomic_store_n(&pushTrying, false, __ATOMIC_RELEASE);
    };
    if (!pushKernel(version_major, version_minor, version)) return done(PushOtherKernel);
    auto at = [](uint64_t address) { return *reinterpret_cast<const uint64_t *>(address); };
    if (!registered || !queue[0]) return done(PushNoRing);
    const uint64_t ring = at(reinterpret_cast<uint64_t>(queue[0]) + queueRingAt);
    if (!ring) return done(PushNoRing);
    // The ring knows the queue it was made for.
    if (!kernelPointer(ring) ||
        kern_channel_ring_get_context(reinterpret_cast<const __kern_channel_ring *>(ring)) != queue[0])
        return done(PushBadRing);
    const uint64_t adapter = at(ring + ringAdapterAt);
    if (!kernelPointer(adapter)) return done(PushBadAdapter);
    const uint64_t nexus = at(adapter + adapterNexusAt);
    if (!kernelPointer(nexus)) return done(PushBadNexus);
    // The nexus knows the family's client of this interface.
    const void *client = kern_nexus_get_context(reinterpret_cast<const kern_nexus *>(nexus));
    bool ours = false;
    if (auto *clients = getClientIterator()) {
        while (auto *one = clients->getNextObject()) if (one == client) ours = true;
        clients->release();
    }
    if (!client || !ours) return done(PushBadNexus);
    const uint64_t provider = at(nexus + nexusProviderAt);
    if (!kernelPointer(provider)) return done(PushBadProvider);
    const uint64_t calls = provider + providerCallsAt;
    auto *place = reinterpret_cast<uint64_t *>(calls + callsPushAt);
    const uint64_t now = *place, sync = at(calls + callsSyncAt);
    const uint32_t version = *reinterpret_cast<const uint32_t *>(calls);
    if (version != callsVersion || !kernelCode(sync) || !kernelCode(now) || !sameImage(now, sync))
        return done(PushBadProvider);
    if (!pushPlaceFits(version, now, sync, reinterpret_cast<const uint8_t *>(now))) return done(PushOtherCode);
    LowLatencyNative *none = nullptr;
    if (!__atomic_compare_exchange_n(&pushOwner, &none, this, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE))
        return done(PushBusy);
    pushWas = now;
    pushPlace = place;
    __atomic_store_n(place, reinterpret_cast<uint64_t>(&LowLatencyNative::pushed), __ATOMIC_RELEASE);
    done(PushHooked);
}

// Before the family's client ends: with it ends the provider the place is in.
void LowLatencyNative::unhookPush()
{
    auto *place = pushPlace;
    if (!place) return;
    pushPlace = nullptr;
    uint64_t ours = reinterpret_cast<uint64_t>(&LowLatencyNative::pushed);
    __atomic_compare_exchange_n(place, &ours, pushWas, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    auto *self = this;
    __atomic_compare_exchange_n(&pushOwner, &self, nullptr, false, __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
    for (unsigned waited = 0; waited < 500 && __atomic_load_n(&pushRunning, __ATOMIC_ACQUIRE); ++waited) IOSleep(1);
    pushState = awdl_llw::PushRestored;
}

bool LowLatencyNative::willTerminate(IOService *provider, IOOptionBits options)
{
    unhookPush();
    return IOSkywalkEthernetInterface::willTerminate(provider, options);
}

/* Receiving. The pool's functions are called by their names, not through its
 * table of virtual functions, so that nothing here rests on that table's order.
 * The frame is copied into a packet of the pool, and the family's
 * queue is asked to fetch it: it calls receivedForStack and gives the packet to the
 * kernel, which finds the program by the packet's addresses. */
enum : uint32_t { InNotUp = 1, InLength = 2, InWaiting = 3, InNoPacket = 4, InPrepare = 5, InCopy = 6, InQueue = 7 };

UInt32 LowLatencyNative::receivedForStack(OSObject *owner, IOSkywalkRxCompletionQueue *, IOSkywalkPacket **packets,
                                          UInt32 room, void *)
{
    auto *self = OSDynamicCast(LowLatencyNative, owner);
    if (!self || !packets || !room || !self->received) return 0;
    packets[0] = self->received;
    self->received = nullptr;
    return 1;
}

bool LowLatencyNative::deliver(mbuf_t packet)
{
    auto fail = [&](uint32_t why) { inWhy = why; ++inFailed; return false; };
    auto *queueIn = reinterpret_cast<IOSkywalkRxCompletionQueue *>(queue[2]);
    if (!packet || !registered || !pool || !queueIn || !__atomic_load_n(&up, __ATOMIC_RELAXED)) return fail(InNotUp);
    const size_t length = mbuf_pkthdr_len(packet);
    if (length < awdl_llw::etherOctets || length > awdl_llw::nativeMtu + awdl_llw::etherOctets) return fail(InLength);
    if (received) return fail(InWaiting);
    IOSkywalkPacket *made = nullptr;
    if (pool->IOSkywalkPacketBufferPool::allocatePacket(1, &made, 1) != kIOReturnSuccess || !made) return fail(InNoPacket);
    auto *network = static_cast<IOSkywalkNetworkPacket *>(made);
    uint8_t *bytes = nullptr;
    /* Prepared with NO queue of its own. The queue named here is the packet's
     * source: when the receiving queue completes the packet, the family tells the source
     * (`packetCompletion`), and only a submission queue has that function. The receiving
     * queue has the family's default, which stops the Mac ("default packetCompletion()")
     * at the first frame given. This interface has no receiving
     * submission queue; without a source the family tells nobody. The same holds for a
     * packet given back to the pool after a failure. */
    const bool ready = made->prepareWithQueue(nullptr, 2, 0) == kIOReturnSuccess &&
        made->getPacketBufferCount() == 1 && made->setDataLength(unsigned(length)) == kIOReturnSuccess &&
        made->getDataLength() == length &&
        (bytes = static_cast<uint8_t *>(made->getDataVirtualAddress())) != nullptr;
    // The address is the buffer's; the data begin at the packet's offset in it. The family
    // took the length only where offset and length fit the buffer.
    const unsigned offset = ready ? made->getDataOffset() : 0;
    if (!ready || offset > 255) { pool->IOSkywalkPacketBufferPool::deallocatePacket(made); return fail(InPrepare); }
    // The kernel reads the frame where the headroom ends.
    if (mbuf_copydata(packet, 0, length, bytes + offset) || network->setHeadroom(uint8_t(offset)) != kIOReturnSuccess ||
        network->setLinkHeaderLength(awdl_llw::etherOctets) != kIOReturnSuccess) {
        pool->IOSkywalkPacketBufferPool::deallocatePacket(made);
        return fail(InCopy);
    }
    received = made;
    queueIn->requestEnqueue(nullptr, 0);
    if (received) { // the queue did not fetch it: not enabled, no ring, no room
        received = nullptr;
        pool->IOSkywalkPacketBufferPool::deallocatePacket(made);
        return fail(InQueue);
    }
    ++in;
    return true;
}

void LowLatencyNative::releaseAll()
{
    if (received && pool) pool->IOSkywalkPacketBufferPool::deallocatePacket(received);
    received = nullptr;
    for (unsigned i = queuesAdded; i; --i) {
        queue[i - 1]->disable();
        if (loop) loop->removeEventSource(queue[i - 1]);
    }
    queuesAdded = 0;
    for (auto &q : queue) OSSafeReleaseNULL(q);
    OSSafeReleaseNULL(pool);
    OSSafeReleaseNULL(loop);
}

// Not under the controller's gate. The registry ends the stack's client first and then
// calls stop, where the queues and the pool are given back.
void LowLatencyNative::retire()
{
    unhookPush();
    if (attached) {
        attached = false;
        terminate();
    } else {
        releaseAll();
    }
}

void LowLatencyNative::stop(IOService *provider)
{
    unhookPush();
    if (queueCount && queue[0]) queue[0]->disable();
    if (registered) {
        registered = false;
        deregisterEthernetInterface(0);
    }
    releaseAll();
    IOSkywalkEthernetInterface::stop(provider);
}

void LowLatencyNative::free()
{
    releaseAll();
    auto *ctl = owner;
    owner = nullptr;
    IOSkywalkEthernetInterface::free();
    if (ctl) ctl->release();
}
