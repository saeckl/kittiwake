// Modified for BE200 AWDL support, 2026. Changes: git history and docs/PROVENANCE.md.
/*
* Copyright (C) 2020  钟先耀
*
* This program is free software; you can redistribute it and/or modify
* it under the terms of the GNU General Public License as published by
* the Free Software Foundation; either version 2 of the License, or
* (at your option) any later version.
*
* This program is distributed in the hope that it will be useful,
* but WITHOUT ANY WARRANTY; without even the implied warranty of
* MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
* GNU General Public License for more details.
*/
#include "Apple80211.h"

#include "IOKit/network/IOGatedOutputQueue.h"
#include <libkern/c++/OSString.h>
#include <IOKit/IOService.h>
#include <IOKit/pci/IOPCIDevice.h>
#include <IOKit/IOLib.h>
#include <libkern/OSKextLib.h>
#include <libkern/c++/OSMetaClass.h>
#include <IOKit/IOFilterInterruptEventSource.h>

#include "ItlIwm.hpp"
#include "ItlIwx.hpp"
#include "ItlIwn.hpp"

#include "AirportItlwmInterface.hpp"
#include "AwdlLifecycle.hpp"
// Controller-gated boot observations.
#include "AwdlBoot.hpp"
#include "AwdlOutput.hpp"
#include "../itlwm/hal_iwx/AwdlLowLatency.hpp"
#include "AirportLowLatencyNative.hpp"


class LifecycleAwdlInterface : public IO80211P2PInterface {
    OSDeclareDefaultStructors(LifecycleAwdlInterface)
public:
    ether_addr requestedAddress;
    bool observingAbsence = false; // One DLIL event observer per attached AWDL ifnet.
    // Return only timing accepted on this role-6 interface.
    apple80211_awdl_sync_params acceptedSyncParams = {};
    bool hasSyncParams = false;
    bool hasReportPlan = false, hasReportPresence = false;
#ifdef AIRPORT_TAHOE_LEGACY_ABI
    UInt32 outputPacket(mbuf_t packet, void *param) override;
    bool terminate(IOOptionBits options = 0) override;
    bool willTerminate(IOService *provider, IOOptionBits options) override;
    void free() override;
    class AirportItlwm *peerOwner = nullptr; // retained through final output
    bool retiring = false, familyDetachStarted = false;
    LifecycleAwdlInterface *nextPeerSender = nullptr;
    bool pendingTerminate = false, pendingWillTerminate = false;
    IOOptionBits terminateOptions = 0, willTerminateOptions = 0;
#endif
    bool sawInitCapabilities = false;
    IOReturn initCapabilities = 0;
    bool attach(IOService *provider) override;
    void detach(IOService *provider) override;
};

// The low-latency interface beside the AWDL one (AwdlLowLatency.hpp). It has no peer
// manager; what the stack sends on it goes the way of the AWDL interface's packets.
class LowLatencyInterface : public IO80211P2PInterface {
    OSDeclareDefaultStructors(LowLatencyInterface)
public:
    UInt32 outputPacket(mbuf_t packet, void *param) override;
    bool createPeerManager(ether_addr *, IO80211PeerManager **) override;
    bool initIfnetEparams(ifnet_init_eparams *params) override;
    void detach(IOService *provider) override;
    void free() override;
    uint8_t stackId[awdl_llw::idOctets] = {}; // what the stack knows it by; set before init
    class AirportItlwm *owner = nullptr; // retained until free
    bool retiring = false;               // set under the controller's gate
};

enum
{
    kPowerStateOff = 0,
    kPowerStateOn,
    kPowerStateCount
};

#define kWatchDogTimerPeriod 1000

class AirportItlwm : public IO80211Controller {
    OSDeclareDefaultStructors(AirportItlwm)
#define IOCTL(REQ_TYPE, REQ, DATA_TYPE) \
if (REQ_TYPE == SIOCGA80211) { \
ret = get##REQ(interface, (struct DATA_TYPE* )data); \
} else { \
ret = set##REQ(interface, (struct DATA_TYPE* )data); \
}
    
#define IOCTL_GET(REQ_TYPE, REQ, DATA_TYPE) \
if (REQ_TYPE == SIOCGA80211) { \
ret = get##REQ(interface, (struct DATA_TYPE* )data); \
}
#define IOCTL_SET(REQ_TYPE, REQ, DATA_TYPE) \
if (REQ_TYPE == SIOCSA80211) { \
ret = set##REQ(interface, (struct DATA_TYPE* )data); \
}
#define FUNC_IOCTL(REQ, DATA_TYPE) \
FUNC_IOCTL_GET(REQ, DATA_TYPE) \
FUNC_IOCTL_SET(REQ, DATA_TYPE)
#define FUNC_IOCTL_GET(REQ, DATA_TYPE) \
IOReturn get##REQ(OSObject *object, struct DATA_TYPE *data);
#define FUNC_IOCTL_SET(REQ, DATA_TYPE) \
IOReturn set##REQ(OSObject *object, struct DATA_TYPE *data);
    
public:
    // Privileged, one-boot control on the registered controller.
    IOReturn setProperties(OSObject *properties) override;
    awdl_tx::SetterDiagnostics setterDiagnostics; // Per-controller, across all arms.
    virtual bool init(OSDictionary *properties) override;
    virtual void free() override;
    virtual IOService* probe(IOService* provider, SInt32* score) override;
    virtual bool start(IOService *provider) override;
    virtual void stop(IOService *provider) override;
    virtual IOReturn getHardwareAddress(IOEthernetAddress* addrP) override;
    virtual IOReturn setHardwareAddress(const IOEthernetAddress * addrP) override;
    virtual IOReturn enable(IONetworkInterface *netif) override;
    virtual IOReturn disable(IONetworkInterface *netif) override;
    virtual UInt32 outputPacket(mbuf_t, void * param) override;
    // Count packet ownership at the controller and role-6 boundary.
    awdl::OutputCounts outputCounts;
    UInt32 outputFrom(awdl::OutputSource source, mbuf_t packet);
    UInt32 outputReservedPacket(mbuf_t, struct ifq_reservation *);
    UInt32 outputReservedBatch(mbuf_t, struct ifq_reservation *);
    virtual IOReturn setPromiscuousMode(IOEnetPromiscuousMode mode) override;
    virtual IOReturn setMulticastMode(IOEnetMulticastMode mode) override;
    virtual IOReturn setMulticastList(IOEthernetAddress* addr, UInt32 len) override;
    virtual bool configureInterface(IONetworkInterface *netif) override;
    virtual bool createWorkLoop() override;
    virtual IOWorkLoop* getWorkLoop() const override;
    virtual const OSString * newVendorString() const override;
    virtual const OSString * newModelString() const override;
    virtual IONetworkInterface * createInterface() override;
    virtual bool setLinkStatus(
                               UInt32                  status,
                               const IONetworkMedium * activeMedium = 0,
                               UInt64                  speed        = 0,
                               OSData *                data         = 0) override;
    
    struct LinkStatusRequest {
        UInt32 status;
        const IONetworkMedium *medium;
        UInt64 speed;
        OSData *data;
        bool result;
    };
    static IOReturn setLinkStatusGated(OSObject *target, void *arg0, void *arg1, void *arg2, void *arg3);
    bool setLinkStatusInGate(UInt32 status, const IONetworkMedium *medium, UInt64 speed, OSData *data);
    
#ifdef __PRIVATE_SPI__
    virtual IOReturn outputStart(IONetworkInterface *interface, IOOptionBits options) override;
#endif
    
    void releaseAll();
    void associateSSID(uint8_t *ssid, uint32_t ssid_len, const struct ether_addr &bssid, uint32_t authtype_lower, uint32_t authtype_upper, uint8_t *key, uint32_t key_len, int key_index);
    void setPTK(const u_int8_t *key, size_t key_len);
    void setGTK(const u_int8_t *key, size_t key_len, u_int8_t kid, u_int8_t *rsc);
    void watchdogAction(IOTimerEventSource *timer);
    bool initPCIPowerManagment(IOPCIDevice *provider);
    static IOReturn tsleepHandler(OSObject* owner, void* arg0 = 0, void* arg1 = 0, void* arg2 = 0, void* arg3 = 0);
    static void eventHandler(struct ieee80211com *, int, void *);
    IOReturn enableAdapter(IONetworkInterface *netif);
    void disableAdapter(IONetworkInterface *netif);
    
    //IO80211
    virtual IOReturn getHardwareAddressForInterface(IO80211Interface* netif,
                                            IOEthernetAddress* addr) override;
    virtual SInt32 monitorModeSetEnabled(IO80211Interface* interface, bool enabled,
                                 UInt32 dlt) override;
    virtual SInt32 apple80211Request(unsigned int request_type, int request_number,
                             IO80211Interface* interface, void* data) override;
    //scan
    static void fakeScanDone(OSObject *owner, IOTimerEventSource *sender);
    //authentication
    virtual bool useAppleRSNSupplicant(IO80211Interface *interface) override;
    virtual int outputRaw80211Packet(IO80211Interface *interface, mbuf_t m) override;
    //virtual interface
    virtual SInt32 enableVirtualInterface(IO80211VirtualInterface *interface) override;
    virtual SInt32 disableVirtualInterface(IO80211VirtualInterface *interface) override;
    virtual IO80211VirtualInterface* createVirtualInterface(ether_addr *eth,uint role) override;
    virtual SInt32 apple80211VirtualRequest(uint request_type, int request_number,IO80211VirtualInterface *interface,void *data) override;
#if defined(AIRPORT_TAHOE_LEGACY_ABI)
    SInt32 apple80211_ioctl(IO80211Interface *, IO80211VirtualInterface *, ifnet_t,
                            unsigned long, void *) override;
#endif
    virtual SInt32 stopDMA() override;
    virtual UInt32 hardwareOutputQueueDepth(IO80211Interface* interface) override;
    virtual SInt32 performCountryCodeOperation(IO80211Interface* interface, IO80211CountryCodeOp op) override;
    virtual SInt32 enableFeature(IO80211FeatureCode code, void* data) override;
    virtual void requestPacketTx(void*, UInt) override;
    virtual int bpfOutputPacket(OSObject *,UInt,mbuf_t) override;
    // Exact family dispatch slots and passive input owner.
#ifdef AIRPORT_TAHOE_LEGACY_ABI
    int outputActionFrame(IO80211Interface *, mbuf_t) override;
    SInt32 apple80211SkywalkRequest(UInt, int, IO80211SkywalkInterface *, void *) override;
#endif
    ItlIwx *peerHal = nullptr; // retained until free for late output callbacks
    thread_t peerThread = nullptr;
    LifecycleAwdlInterface *peerSenders = nullptr; // identity only, protected by peerLock
    LifecycleAwdlInterface *deferredTerminate = nullptr, *deferredDetach = nullptr;
    void finishPeerStop(IOService *);
    IOService *deferredStop = nullptr;
    awdl_peer::Frame peerScratch = {};
    // Scoped native report ownership for the two trial pins.
    bool reportSyncConsistent(LifecycleAwdlInterface *, bool *selfMaster = nullptr); // Sample the current election
    void observeReportRole(const void *, uint64_t); // Successful SET 134
    bool reportPosting = false;
    LifecycleAwdlInterface *reportVif = nullptr;
    void serviceReport(uint64_t edgeNs = 0); // Dedicated timer edge on uptime.
    void publishNoRole(); // The registry line of the report without a role.
    uint64_t noRolePublished = 0, noRolePublishedNs = 0;
#include "AwdlReportSteps.inc"
    void takePassiveReport(); // Settle a retained passive VIF at operator admission.
    void withdrawReport();
    awdl_peer::FamilySnapshot sampleReportFamily(); // Publication-time manager reads
    void serviceStationRearm(); // Gated station recovery and metric sample
    // Tells the family that its real-time peer is entered in or removed from the peer
    // list, on the owner tick after the request that asked for it (AwdlRealTimePeer.hpp).
    void serviceRealTimeEntry();
    uint8_t realTimeMessage[awdl_realtime::listOctets];
    // Enter the current AWDL ifnet only from the gated drain.
    bool drainAwdlData(uint64_t start);
#include "AwdlHandoffSteps.inc"
    void peerDrain(IOTimerEventSource *);
    void peerDeliver();
    void finishPeerCalls();
    void peerOutput(awdl_peer::Output);
    bool peerDeny(int number, bool set, bool &record);
    void peerResult(int number, bool set, bool ok);
    bool peerJoin();
    int outputActionFrame(OSObject *, mbuf_t m);
    int bpfOutput80211Radio(OSObject *, mbuf_t m);
    
    
    
    //AirportSTAIOCTL
    FUNC_IOCTL(SSID, apple80211_ssid_data)
    FUNC_IOCTL(AUTH_TYPE, apple80211_authtype_data)
    FUNC_IOCTL(CHANNEL, apple80211_channel_data)
    FUNC_IOCTL(PROTMODE, apple80211_protmode_data)
    FUNC_IOCTL_GET(TXPOWER, apple80211_txpower_data)
    FUNC_IOCTL_GET(RATE, apple80211_rate_data)
    FUNC_IOCTL(BSSID, apple80211_bssid_data)
    FUNC_IOCTL_SET(SCAN_REQ, apple80211_scan_data)
    FUNC_IOCTL_SET(SCAN_REQ_MULTIPLE, apple80211_scan_multiple_data)
    FUNC_IOCTL_GET(SCAN_RESULT, apple80211_scan_result*)
    FUNC_IOCTL_GET(CARD_CAPABILITIES, apple80211_capability_data)
    FUNC_IOCTL_GET(STATE, apple80211_state_data)
    FUNC_IOCTL_GET(PHY_MODE, apple80211_phymode_data)
    FUNC_IOCTL_GET(OP_MODE, apple80211_opmode_data)
    FUNC_IOCTL_GET(RSSI, apple80211_rssi_data)
    FUNC_IOCTL_GET(NOISE, apple80211_noise_data)
    FUNC_IOCTL_GET(INT_MIT, apple80211_intmit_data)
    FUNC_IOCTL(POWER, apple80211_power_data)
    FUNC_IOCTL_SET(ASSOCIATE, apple80211_assoc_data)
    FUNC_IOCTL_GET(ASSOCIATE_RESULT, apple80211_assoc_result_data)
    IOReturn setDISASSOCIATE(OSObject *);
    FUNC_IOCTL_GET(RATE_SET, apple80211_rate_set_data)
    FUNC_IOCTL_GET(MCS_INDEX_SET, apple80211_mcs_index_set_data)
    FUNC_IOCTL_GET(VHT_MCS_INDEX_SET, apple80211_vht_mcs_index_set_data)
    FUNC_IOCTL(MCS_VHT, apple80211_mcs_vht_data)
    FUNC_IOCTL_GET(SUPPORTED_CHANNELS, apple80211_sup_channel_data)
    FUNC_IOCTL_GET(LOCALE, apple80211_locale_data)
    FUNC_IOCTL(DEAUTH, apple80211_deauth_data)
    FUNC_IOCTL_GET(TX_ANTENNA, apple80211_antenna_data)
    FUNC_IOCTL_GET(ANTENNA_DIVERSITY, apple80211_antenna_data)
    FUNC_IOCTL_GET(DRIVER_VERSION, apple80211_version_data)
    FUNC_IOCTL_GET(HARDWARE_VERSION, apple80211_version_data)
    FUNC_IOCTL(RSN_IE, apple80211_rsn_ie_data)
    FUNC_IOCTL_GET(AP_IE_LIST, apple80211_ap_ie_data)
    FUNC_IOCTL_GET(LINK_CHANGED_EVENT_DATA, apple80211_link_changed_event_data)
    FUNC_IOCTL_GET(ASSOCIATION_STATUS, apple80211_assoc_status_data)
    FUNC_IOCTL(COUNTRY_CODE, apple80211_country_code_data)
    FUNC_IOCTL_GET(RADIO_INFO, apple80211_radio_info_data)
    FUNC_IOCTL_GET(MCS, apple80211_mcs_data)
    FUNC_IOCTL_SET(VIRTUAL_IF_CREATE, apple80211_virt_if_create_data)
    FUNC_IOCTL_SET(VIRTUAL_IF_DELETE, apple80211_virt_if_delete_data)
    FUNC_IOCTL_GET(ROAM_THRESH, apple80211_roam_threshold_data)
    FUNC_IOCTL_GET(POWERSAVE, apple80211_powersave_data)
    FUNC_IOCTL_SET(CIPHER_KEY, apple80211_key)
    FUNC_IOCTL_SET(SCANCACHE_CLEAR, apple80211req)
    FUNC_IOCTL(TX_NSS, apple80211_tx_nss_data)
    FUNC_IOCTL_GET(NSS, apple80211_nss_data)
    FUNC_IOCTL_SET(ROAM, apple80211_sta_roam_data);
    
    //AirportVirtualIOCTL
    FUNC_IOCTL(AWDL_PEER_TRAFFIC_REGISTRATION, apple80211_awdl_peer_traffic_registration)
    FUNC_IOCTL(AWDL_ELECTION_METRIC, apple80211_awdl_election_metric)
    FUNC_IOCTL(SYNC_ENABLED, apple80211_awdl_sync_enabled)
    FUNC_IOCTL(SYNC_FRAME_TEMPLATE, apple80211_awdl_sync_frame_template)
    FUNC_IOCTL_GET(AWDL_HT_CAPABILITY, apple80211_ht_capability)
    FUNC_IOCTL_GET(AWDL_VHT_CAPABILITY, apple80211_vht_capability)
    
    //AWDL
    FUNC_IOCTL(AWDL_BSSID, apple80211_awdl_bssid)
    FUNC_IOCTL_GET(CHANNELS_INFO, apple80211_channels_info)
    FUNC_IOCTL(PEER_CACHE_MAXIMUM_SIZE, apple80211_peer_cache_maximum_size)
    FUNC_IOCTL(AWDL_ELECTION_ID, apple80211_awdl_election_id)
    FUNC_IOCTL(AWDL_MASTER_CHANNEL, apple80211_awdl_master_channel)
    FUNC_IOCTL(AWDL_SECONDARY_MASTER_CHANNEL, apple80211_awdl_secondary_master_channel)
    FUNC_IOCTL(AWDL_MIN_RATE, apple80211_awdl_min_rate)
    FUNC_IOCTL(AWDL_ELECTION_RSSI_THRESHOLDS, apple80211_awdl_election_rssi_thresholds)
    FUNC_IOCTL(AWDL_SYNCHRONIZATION_CHANNEL_SEQUENCE, apple80211_awdl_sync_channel_sequence)
    FUNC_IOCTL(AWDL_PRESENCE_MODE, apple80211_awdl_presence_mode)
    FUNC_IOCTL(AWDL_EXTENSION_STATE_MACHINE_PARAMETERS, apple80211_awdl_extension_state_machine_parameter)
    FUNC_IOCTL(AWDL_SYNC_STATE, apple80211_awdl_sync_state)
    FUNC_IOCTL(AWDL_SYNC_PARAMS, apple80211_awdl_sync_params)
    FUNC_IOCTL_GET(AWDL_CAPABILITIES, apple80211_awdl_cap)
    FUNC_IOCTL(AWDL_AF_TX_MODE, apple80211_awdl_af_tx_mode)
    FUNC_IOCTL_SET(AWDL_OOB_AUTO_REQUEST, apple80211_awdl_oob_request)
    FUNC_IOCTL(ROAM_PROFILE, apple80211_roam_profile_band_data)
    FUNC_IOCTL(WOW_PARAMETERS, apple80211_wow_parameter_data)
    FUNC_IOCTL(IE, apple80211_ie_data)
    FUNC_IOCTL_SET(P2P_SCAN, apple80211_scan_data)
    FUNC_IOCTL_SET(P2P_LISTEN, apple80211_p2p_listen_data)
    FUNC_IOCTL_SET(P2P_GO_CONF, apple80211_p2p_go_conf_data)
    FUNC_IOCTL(BTCOEX_PROFILES, apple80211_btc_profiles_data)
    FUNC_IOCTL(BTCOEX_CONFIG, apple80211_btc_config_data)
    FUNC_IOCTL(BTCOEX_OPTIONS, apple80211_btc_options_data)
    FUNC_IOCTL(BTCOEX_MODE, apple80211_btc_mode_data)
    
    
    //-----------------------------------------------------------------------
    // Power management support.
    //-----------------------------------------------------------------------
    virtual IOReturn registerWithPolicyMaker( IOService * policyMaker ) override;
    virtual IOReturn setPowerState( unsigned long powerStateOrdinal,
                                    IOService *   policyMaker) override;
    virtual IOReturn setWakeOnMagicPacket( bool active ) override;
    void setPowerStateOff(void);
    void setPowerStateOn(void);
    static IOReturn zc16SetPowerGated(OSObject *, void *, void *, void *, void *);
    static IOReturn zc16AdapterPowerGated(OSObject *, void *, void *, void *, void *);
    void unregistPM();
    
    bool createMediumTables(const IONetworkMedium **primary);
    virtual IOReturn getPacketFilters(const OSSymbol *group, UInt32 *filters) const override;
    virtual IOReturn selectMedium(const IONetworkMedium *medium) override;
    virtual UInt32 getFeatures() const override;
    
public:
    IOInterruptEventSource* fInterrupt;
    IOTimerEventSource *watchdogTimer;
    IOPCIDevice *pciNub;
    IONetworkStats *fpNetStats;
    AirportItlwmInterface *fNetIf;
    IOWorkLoop *fWatchdogWorkLoop;
    ItlHalService *fHalService;
    
    //pm
    thread_call_t powerOnThreadCall;
    thread_call_t powerOffThreadCall;
    UInt32 pmPowerState;
    IOService *pmPolicyMaker;
    UInt8 pmPCICapPtr;
    bool magicPacketEnabled;
    bool magicPacketSupported;
    
    //IO80211
    uint8_t power_state;
    struct ieee80211_node *fNextNodeToSend;
    bool fScanResultWrapping;
    IOTimerEventSource *scanSource;
    
    u_int32_t current_authtype_lower;
    u_int32_t current_authtype_upper;
    UInt64 currentSpeed;
    UInt32 currentStatus;
    // Gate-owned, synchronous primary-interface transition only; no DMA lease.
    bool fLinkStateHandoff;
    bool fLinkStateCallbackSeen;
    bool fLinkStateCallbackOK;
    bool disassocIsVoluntary;
    char geo_location_cc[3];
    
    IO80211P2PInterface *fP2PDISCInterface;
    IO80211P2PInterface *fP2PGOInterface;
    LifecycleAwdlInterface *fAWDLInterface;
    // The low-latency interface: borrowed while attached, cleared by its detach. Written
    // under the gate; its own output reads it without.
    LowLatencyInterface *fLlwInterface = nullptr;
    awdl_llw::Notes llwNotes;
    IOReturn lowLatencyRequest(void *data);       // request 293 on the AWDL interface
    IOReturn makeLowLatency();                    // under the gate
    IOReturn removeLowLatency();
    LowLatencyNative *fLlwNative = nullptr;       // the native interface (awdl_llw::native)
    IOReturn makeLowLatencyNative();              // under the gate
    void forgetLowLatency();                      // under the gate, from the interface's detach
    void publishLowLatency();                     // under the gate
    char llwText[1088];                           // its text
    IOReturn changeLowLatencyPower(IO80211VirtualInterface *interface, bool enable);
    UInt32 outputFromLowLatency(LowLatencyInterface *llw, mbuf_t packet);
    // A frame the kernel handed the native interface for sending. Any thread.
    void outputFromLowLatencyNative(const uint8_t *frame, size_t length);
    // The peer's address in the station's network, packed as
    // llwPeer, 0 while the trial is off. True where the frame took the way over the station.
    uint64_t llwStation = 0;
    bool outputViaStation(const uint8_t *frame, size_t length);
    // The neighbour answer, its peer, and the requests made on the interface.
    uint64_t llwPeer = 0;                         // awdl_llw::packPeer, read by the output without a lock
    void keepLowLatencyPeer(const uint8_t *peer);
    void answerLowLatencyNeighbour(LowLatencyInterface *llw, mbuf_t packet);
    void noteLowLatencyRequest(int number, bool set, IOReturn result);
    
    IOWorkLoop *awdlWorkLoop; // Retained until free, including asynchronous detach after stop.
    awdl::State awdlState;
    awdl::Boot awdlBoot{};
    void bootNote(awdl::Boot::Kind kind, unsigned number = 0, unsigned result = 0, uint64_t value = 0);
    bool awdlStopping;
    template <typename Action>
    IOReturn withAwdlGate(Action action) {
        auto *loop = awdlWorkLoop;
        if (!loop || ml_at_interrupt_context()) return kIOReturnNotReady;
        if (loop->inGate()) return action();
        return loop->runAction([](OSObject *, void *arg, void *, void *, void *) -> IOReturn {
            return (*static_cast<Action *>(arg))();
        }, this, &action);
    }
    static const char *virtualRequestName(int number);
    static bool awdlRequestNumber(int number);
    IOReturn createAwdl(apple80211_virt_if_create_data *data);
    IOReturn removeAwdl(const char *name);
    IOReturn changeAwdlPower(IO80211VirtualInterface *interface, bool enable);
    // Borrow the CREATE-owned reference across synchronous family init.
    LifecycleAwdlInterface *constructingAwdl = nullptr;
    void clearAwdl();
    bool rxSyncConfirmed = false; // Explicit SET on this VIF
    void updateRxWanted(int syncSet = -1); // Admission only, including reentrant power SETs
    SInt32 dispatchVirtual(UInt, int, IO80211VirtualInterface *, void *);
    struct TraceBudget { uint64_t second; unsigned used; };
    TraceBudget awdlIoctlBudget, awdlEventBudget;
    // Publish gate-serialized, bounded controller diagnostics.
    void traceAwdl(const char *request, const char *direction, IOReturn result,
                   bool event = false, const char *create = nullptr);
    void traceStation(const char *event, bool primary, const char *reason = nullptr);
    void traceAwdlCreate(int initialized, int attached, IOReturn result, bool conflict, const char *capabilities);
    //AWDL
    uint8_t *syncFrameTemplate;
    uint32_t syncFrameTemplateLength;
    uint8_t awdlBSSID[6];
    uint32_t awdlSyncState;
    uint32_t awdlElectionId;
    uint32_t awdlPresenceMode;
    uint16_t awdlMasterChannel;
    uint16_t awdlSecondaryMasterChannel;
    uint8_t *roamProfile;
    struct apple80211_btc_profiles_data *btcProfile;
    struct apple80211_btc_config_data btcConfig;
    uint32_t btcMode;
    uint32_t btcOptions;
    bool awdlSyncEnable;
};
