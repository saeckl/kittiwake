// SPDX-License-Identifier: GPL-2.0
// The steps of drainAwdlData and the record they share. Included into the class that owns
// the hand-over to the stack: AirportItlwm, and the class the host test builds in its place.

    /* One received frame on its way from the data queue to the stack. */
    struct DataHandoff {
        awdl_data::Queue<mbuf_t>::Entry item{}; // the queue's entry for the frame
        mbuf_t packet = nullptr;                // the frame; the stack consumes it
        uint8_t *header = nullptr;              // its Ethernet header
        LifecycleAwdlInterface *vif = nullptr;  // the interface it is handed to
        bool current = false;                   // taken in the session that is still live
        bool late = false;                      // taken inside a session that has ended since
        bool answerSentToGroup = false;         // a peer's answer to us alone, readdressed to the group
    };
    bool packetIsWhole(DataHandoff &handoff);
    bool sessionAllowsHandoff(DataHandoff &handoff);
    void countHandoffDropped(DataHandoff &handoff);
    bool senderStillKnown(DataHandoff &handoff);
    void handUpToStack(DataHandoff &handoff);
    // Which interface a received frame is for (AwdlLowLatency.hpp), and the
    // hand-over to the low-latency one: `net` is replaced, or a copy of the frame is given.
    awdl_llw::Way lowLatencyWay(uint16_t type, const uint8_t *ipv6);
    template<class Net> void lowLatencyTake(mbuf_t packet, awdl_llw::Way way, Net &net);
    void noteHandedUp(DataHandoff &handoff, const ifnet_stat_increment_param &stats, uint16_t type, bool hasIPv6, const uint8_t *ipv6);
