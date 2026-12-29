/* Private BZ/GL contracts, KGP 2026. GPL-2.0-or-later.
 * Hardware definitions derive from pinned Intel iwlwifi/AirportBZ references;
 * these ownership helpers are shared verbatim by the Kext and host tests. */
#ifndef ITL_IWX_BZ_CONTRACTS_HPP
#define ITL_IWX_BZ_CONTRACTS_HPP
#include <stdint.h>
#include <stddef.h>
#include "AwdlParts.hpp"
namespace kgp_bz {
// The private GL92 baseline is an explicit firmware/PNVM pair. Do not use
// the compatibility strrchr macro (it returns AFTER the last delimiter).
// Modified for BE200 AWDL support, 2026. Changes: git history and docs/PROVENANCE.md.
/* KGP_BE200_FW_C107 names firmware c107 and its version contract in place of the GL92
 * baseline. KGP_BE200_FW_C109 builds the c107 path for firmware c109 (109.b165461c.0).
 * It needs KGP_BE200_FW_C107 and changes three things: the firmware named and loaded,
 * two versions of the contract (link configuration 9, received-frame note 10) and four
 * bytes of the link configuration. */
constexpr char FirmwareName92[] = "iwlwifi-gl-c0-fm-c0-92.ucode";
constexpr char FirmwareNameC107[] = "iwlwifi-gl-c0-fm-c0-c107.ucode";
constexpr char FirmwareNameC109[] = "iwlwifi-gl-c0-fm-c0-c109.ucode";
constexpr char FirmwareName[] = "iwlwifi-gl-c0-fm-c0-c109.ucode";
constexpr char PnvmName[] = "iwlwifi-gl-c0-fm-c0.pnvm";
inline const char *pnvmForFirmware(const char *name) {
    if (!name) return nullptr;
    for (size_t i=0; i<sizeof(FirmwareName); ++i)
        if (name[i]!=FirmwareName[i]) return nullptr;
    return PnvmName;
}
constexpr unsigned RxCount = 512; // One coherent 512-entry Gen3 CB, log2=9.
constexpr unsigned CompletionBytes = 4, TransferBytes = 16, RxBytes = 4096;
constexpr uint32_t BusMasterDisabled = 1U << 28;
inline bool ioValid(uint32_t v) { return v != UINT32_MAX && (v & 0xfffffff0U) != 0xa5a5a5a0U; }
inline bool msixAccepted(int setup,int discovered,bool message,bool msixEnabled) {
    return setup==0 && discovered>=0 && message && msixEnabled;
}
inline bool masterStopped(uint32_t v) { return ioValid(v) && (v & BusMasterDisabled); }
inline bool deviceAllowed(uint16_t vendor,uint16_t dev,unsigned mac,unsigned macStep,unsigned rf,unsigned rfStep) {
    return vendor==0x8086 && dev==0x272b && mac==0x47 && macStep==2 && rf==0x112 && rfStep==2;
}
inline bool dmaFits(uint64_t a,uint64_t n,uint64_t align) {
    return n && align && !(align & (align-1)) && !(a & (align-1)) &&
        a <= UINT64_MAX-n && (a>>32)==((a+n)>>32);
}
inline bool version(unsigned got,unsigned expected,bool implicitV1=false) {
    return got==expected || (implicitV1 && expected==1 && got==99);
}
/* The versions the c107 path is written for, as the firmware file's own
 * version table states them (group, id, version; notification; implicit v1).
 * Numbers, not names, so that host tests read the same table as the kext. */
struct FirmwareVersion { uint8_t group,id,version;bool notification,implicit; };
constexpr FirmwareVersion FirmwareC107[] = {
    {0x00,0x01,8,true,false},   // ALIVE
    {0x01,0x0d,18,false,false}, // SCAN_REQ_UMAC
    {0x03,0x08,4,false,false},  // MAC_CONFIG
    {0x03,0x09,8,false,false},  // LINK_CONFIG
    {0x03,0x0a,3,false,false},  // STA_CONFIG
    {0x03,0x0c,1,false,true},   // STA_REMOVE
    {0x03,0x05,2,false,false},  // SESSION_PROTECTION
    {0x03,0xfb,3,true,false},   // SESSION_PROTECTION note
    {0x03,0x0e,6,false,false},  // ROC
    {0x03,0x0b,1,false,true},   // AUX_STA
    {0x03,0xf8,1,true,false},   // ROC note
    {0x01,0x08,6,false,false},  // PHY_CONTEXT
    {0x05,0x08,3,false,false},  // RLC_CONFIG
    {0x05,0x0f,6,false,false},  // TLC_MNG_CONFIG
    {0x05,0xf7,4,true,false},   // TLC_MNG_UPDATE note
    {0x05,0x16,2,false,false},  // RX_BAID_ALLOCATION_CONFIG
    {0x05,0x17,3,false,false},  // SCD_QUEUE_CONFIG
    {0x05,0x18,1,false,false},  // SEC_KEY
    {0x01,0x1c,12,false,false}, // TX_CMD
    {0x01,0x1c,9,true,false},   // TX response
    {0x01,0x1e,2,false,false},  // TXPATH_FLUSH
    {0x01,0xa9,3,false,false},  // MAC_PM_POWER_TABLE
    {0x01,0xc8,10,true,false},  // MCC_UPDATE response
    {0x00,0xc1,9,true,false},   // REPLY_RX_MPDU
    {0x00,0xc5,7,true,false},   // BA_NOTIF
    {0x0c,0x02,5,true,false},   // NVM_GET_INFO response
    {0x0c,0xfe,1,true,false},   // PNVM_INIT_COMPLETE
};
/* The versions the AWDL arm's own path is admitted for on
 * c107, read from the table above and not written a second time. Group and id
 * as numbers: MAC_CONFIG, LINK_CONFIG, SCD_QUEUE_CONFIG, ROC and its note
 * open the private path; TX_CMD and its response admit the arm.
 * The hold is remain-on-channel (0x0e, note 0xf8); session
 * protection with the P2P-device conf made c107 assert. */
struct ArmNeed { uint8_t group,id;bool notification; };
constexpr ArmNeed ArmPathNeeds[] = { {0x03,0x08,false},{0x03,0x09,false},{0x05,0x17,false},{0x03,0x0e,false},{0x03,0xf8,true} };
constexpr ArmNeed ArmTxNeeds[] = { {0x01,0x1c,false},{0x01,0x1c,true} };
/* The version a row of a contract asks for. On c109 the
 * link configuration is version 9 and the received-frame note version 10; every
 * other row is the c107 row, as the two files' version tables state. */
template<class Row> constexpr uint8_t contractVersion(const Row &v) {
    return !KGP_BE200_FW_C109 ? v.version :
        v.group==0x03 && v.id==0x09 && !v.notification ? 9 :
        v.group==0x00 && v.id==0xc1 && v.notification ? 10 : v.version;
}
/* Link configuration 9 marks four fields of version 8 removed; they are sent as
 * zero. Offsets in the command, checked against the struct where it is built. */
constexpr size_t LinkTrigPktExtAt=100, LinkRandEcwMinAt=101, LinkRandEcwMaxAt=102, LinkRtsThresholdAt=146;
inline void linkConfigV9(uint8_t *cmd) {
    cmd[LinkTrigPktExtAt]=cmd[LinkRandEcwMinAt]=cmd[LinkRandEcwMaxAt]=0;
    cmd[LinkRtsThresholdAt]=cmd[LinkRtsThresholdAt+1]=0;
}
constexpr uint8_t c107Version(uint8_t group,uint8_t id,bool notification) {
    for (const auto &v : FirmwareC107)
        if (v.group==group && v.id==id && v.notification==notification) return contractVersion(v);
    return 0; // not in the table: nothing matches
}
// RX_MPDU v10 moved the MAC mask from DW12 to DW10.
// Intel iwlwifi fw/api/rx.h, iwl_rx_mpdu_desc_v3. DW2 starts the descriptor.
// Keep the shared legacy layout. DW12's last byte now describes the RU.
constexpr size_t rxMacContextAt(unsigned version) { return version < 10 ? 43 : 35; }
// Link and PHY share DW3 with the band.
template<class Desc> inline uint8_t rxLink(const Desc &d) {
    static_assert(offsetof(Desc, mac_phy_idx)==7, "RX link and PHY");
    return d.mac_phy_idx & 15;
}
template<class Desc> inline uint8_t rxPhy(const Desc &d) { return (d.mac_phy_idx>>4)&3; }
// Reads zero on c109. Retain for duplicate diagnostics.
template<class Desc> inline uint8_t rxMacContext(const Desc &d) {
    static_assert(offsetof(Desc, v3.mac_context) == 43, "legacy MAC mask");
    static_assert(offsetof(Desc, v3.reserved_xsum) + 1 == 35, "v10 MAC mask");
    static_assert(offsetof(Desc, v3.rate_n_flags) == 36, "RX rate");
    static_assert(offsetof(Desc, v3.channel) == 42, "RX channel");
    static_assert(offsetof(Desc, v3.gp2_on_air_rise) == 44, "RX GP2");
    static_assert(offsetof(Desc, v3.tsf_on_air_rise) == 48, "RX TSF");
    constexpr size_t offset = rxMacContextAt(c107Version(0x00,0xc1,true));
    return reinterpret_cast<const unsigned char *>(&d)[offset];
}
/* got(group,id,notification) is the version the loaded firmware states. */
template<class F,size_t N> inline bool armVersionsC107(const ArmNeed (&needs)[N],F got) {
    for (const auto &n : needs) {
        const uint8_t want=c107Version(n.group,n.id,n.notification);
        if (!want || got(n.group,n.id,n.notification)!=want) return false;
    }
    return true;
}
inline uint16_t le16(const void *p) { auto b=static_cast<const uint8_t *>(p);return b[0]|(uint16_t(b[1])<<8); }
inline uint32_t le32(const void *p) { auto b=static_cast<const uint8_t *>(p);return le16(b)|(uint32_t(le16(b+2))<<16); }
/* The c107 forms of the join commands, written from the field
 * facts in docs/PROVENANCE.md and checked against a c107 trace. The driver
 * builds the firmware 92 form and these turn it into the c107 form, so that
 * the two cannot drift apart. All little endian. */
constexpr size_t MacConfigBytesV2=52, MacConfigBytesV4=56, LinkConfigBytes=208,
    StaConfigBytesV1=96, StaConfigBytesV3=112, TlcBytesV4=28, TlcBytesV6=44,
    MacPowerBytesV1=40, MacPowerBytesV3=20, PhyContextBytes=32;
constexpr uint32_t ContextAdd=1, ContextModify=2, ContextRemove=3;
constexpr uint32_t NoPhyC107=0xff;          // a link without a channel context
constexpr uint8_t ControlAbove=4;           // control-position bit: above the centre
/* PHY context v6: the last word names a second control channel. Without one,
 * it is the control position on the other side of the centre. */
constexpr uint8_t phySecondary(uint8_t controlPosition) { return controlPosition ^ ControlAbove; }
inline void store16(uint8_t *p,uint16_t v) { p[0]=uint8_t(v);p[1]=uint8_t(v>>8); }
inline void store32(uint8_t *p,uint32_t v) { store16(p,uint16_t(v));store16(p+2,uint16_t(v>>16)); }
inline void fill(uint8_t *p,size_t n,uint8_t v=0) { for(size_t i=0;i<n;++i) p[i]=v; }
inline void copy(uint8_t *to,const uint8_t *from,size_t n) { for(size_t i=0;i<n;++i) to[i]=from[i]; }
/* MAC context v4: the v2 bytes, four more at the end, and the device answers
 * no-ack frames. A removal carries the id and the action only. */
inline void macConfigV4(const uint8_t *v2,uint8_t *out) {
    fill(out,MacConfigBytesV4);
    if(le32(v2+4)==ContextRemove) { copy(out,v2,8);return; }
    copy(out,v2,MacConfigBytesV2);store32(out+32,1);
}
/* Station v3: the link id became a mask of links, sixteen more bytes follow. */
inline void staConfigV3(const uint8_t *v1,uint8_t *out) {
    fill(out,StaConfigBytesV3);copy(out,v1,StaConfigBytesV1);store32(out+4,1u<<(le32(v1+4)&31));
}
/* Rate scaling v6: a station mask and the PHY context instead of a station
 * id; the six rate masks are 32 bits wide. */
inline void tlcV6(const uint8_t *v4,uint8_t *out,uint32_t phy) {
    fill(out,TlcBytesV6);store32(out,1u<<(v4[0]&31));store32(out+4,phy);copy(out+8,v4+4,8);
    for(unsigned i=0;i<6;++i) store32(out+16+4*i,le16(v4+12+2*i));
    copy(out+40,v4+24,4);
}
/* Station power v3: the first sixteen bytes, then four single bytes. */
inline void macPowerV3(const uint8_t *v1,uint8_t *out) {
    copy(out,v1,16);out[16]=v1[24];out[17]=v1[25];out[18]=v1[31];out[19]=v1[32];
}
/* What the interface sends before its first scan: a station MAC, a link
 * without a channel, station power, and the four transmit queues' masks. */
inline void interfaceMac(uint8_t *out,uint32_t mac,const uint8_t *address) {
    fill(out,MacConfigBytesV4);store32(out,mac);store32(out+4,ContextAdd);store32(out+8,5);
    copy(out+12,address,6);store32(out+20,0xc);store32(out+32,1);
}
inline void interfaceLink(uint8_t *out,bool queues,uint32_t link,uint32_t mac,const uint8_t *address) {
    fill(out,LinkConfigBytes);store32(out,queues?ContextModify:ContextAdd);store32(out+4,link);
    store32(out+8,mac);store32(out+12,NoPhyC107);copy(out+16,address,6);
    if(queues) { store32(out+24,6);for(unsigned i=0;i<4;++i) out[60+8*i+5]=uint8_t(1u<<i); }
}
inline void interfacePower(uint8_t *out,uint32_t mac) {
    fill(out,MacPowerBytesV3);store32(out,mac);store16(out+4,1);store16(out+6,25);
    store32(out+8,100000);store32(out+12,100000);
}
/* Bounds envelope used before the production GL92 TLV decoder. */
inline bool validTlvs(const uint8_t *p,size_t n) {
    if(!p || !n) return false;
    while(n) {
        if(n<8) return false;
        size_t len=le32(p+4);p+=8;n-=8;
        if(len>n || len>SIZE_MAX-3) return false;
        size_t padded=(len+3)&~size_t(3);
        if(padded>n) return false;
        p+=padded;n-=padded;
    }
    return true;
}
/* Field facts from
 * the public iwlwifi headers, written anew: the alive note v8 is v6 plus one
 * 64-bit word; NVM info v5 is v4 plus five channel words; the file carries its
 * own PNVM as header record 74. */
constexpr size_t AliveBytesV6 = 144, AliveBytesV8 = 152;
constexpr size_t NvmInfoBytesV4 = 468, NvmInfoBytesV5 = 488;
constexpr uint32_t PnvmRecord = 74;
constexpr size_t UcodeHeaderBytes = 88;
constexpr size_t aliveBytes(bool c107) { return c107 ? AliveBytesV8 : AliveBytesV6; }
constexpr size_t nvmInfoBytes(bool c107) { return c107 ? NvmInfoBytesV5 : NvmInfoBytesV4; }
/* The one record of this type in a bounds-checked record list; null if it is
 * absent, empty or present twice. */
inline const uint8_t *oneRecord(const uint8_t *p,size_t n,uint32_t type,size_t *length) {
    if(!length || !validTlvs(p,n)) return nullptr;
    const uint8_t *found=nullptr;
    while(n) {
        const uint32_t t=le32(p);const size_t len=le32(p+4);p+=8;n-=8;
        if(t==type) { if(found || !len) return nullptr; found=p;*length=len; }
        const size_t padded=(len+3)&~size_t(3);p+=padded;n-=padded;
    }
    return found;
}
/* How far a c107 start got; published so that a trial can read it. The
 * start ends configured for scanning (6) and a completed scan is stage 7. A
 * join is refused, not attempted. */
enum C107Stage : uint32_t { C107None=0, C107Alive=1, C107Pnvm=2, C107InitComplete=3,
    C107Nvm=4, C107Regulatory=5, C107ScanReady=6, C107ScanDone=7,
    C107JoinReady=8, C107Run=9, C107Stages=12 };
/* Rate words: firmware 92 speaks format v2 (second stream in
 * bit 4), c107 format v3 (bit 5; bit 4 is the fifth MCS bit, unused up to EHT).
 * The driver keeps v2 inside and converts at the firmware boundary. */
constexpr uint32_t RateStreamV2 = 0x10, RateStreamV3 = 0x20;
constexpr uint32_t rateV3toV2(uint32_t r) {
    return (r & ~(RateStreamV2|RateStreamV3)) | ((r & RateStreamV3) ? RateStreamV2 : 0);
}
constexpr uint32_t rateV2toV3(uint32_t r) {
    return (r & ~(RateStreamV2|RateStreamV3)) | ((r & RateStreamV2) ? RateStreamV3 : 0);
}
constexpr bool rateV3Plain(uint32_t r) { return !(r & RateStreamV2); } // a v3 word we can carry
/* Scan request v18 is v17 with room for one more channel entry: everything
 * behind the channel list moves up by one entry, and the new entry is zero. */
constexpr size_t ScanChannelEntryBytes = 8;
/* The throughput record, KGP_BE200_C107_FLOW. Sixty-four-bit
 * words, counts and codes only. Rate words are as the firmware reports them
 * (format v3). Counters run from the kext's load and are not reset by a join. */
enum FlowWord : unsigned {
    FlowVersion, FlowWidth, FlowNodeMode, FlowNodeWidth, FlowNodeStreams,
    FlowTlcRate, FlowTlcNotes, FlowAmsduBytes, FlowAmsduTids,
    FlowBaNotes, FlowBaSent, FlowBaDone, FlowBaRetries, FlowBaRate, FlowBaTids, FlowBaMost,
    FlowSingle, FlowSingleFailed,
    FlowRxRate, FlowRxFrames, FlowRxAmsdu, FlowRxBaTids, FlowRxBaStarts, FlowRxBaStops,
    FlowTlcWidthSent, FlowTlcModeSent, FlowWords = 32
};
/* What one block-ack note adds. Pure, so the host can test it. */
inline void flowBlockAck(uint64_t *w,uint32_t sent,uint32_t done,uint32_t retries,uint32_t rate,uint32_t tidMask) {
    ++w[FlowBaNotes];w[FlowBaSent]+=sent;w[FlowBaDone]+=done;w[FlowBaRetries]+=retries;
    w[FlowBaRate]=rate;w[FlowBaTids]|=tidMask;if(done>w[FlowBaMost])w[FlowBaMost]=done;
}
/* The private (AWDL) arm on c107. Step codes 1 to 7 add, 8 to
 * 14 remove: MAC, link, link to channel, link active, station 3, queue,
 * the hold (remain-on-channel). KGP_BE200_C107_ARM: words 0 to 13 one per step code
 * (count in the low 32 bits, failures in the next 16, last error on top),
 * then the fields below. Counts and codes only. */
enum ArmWord : unsigned {
    ArmSteps = 14, ArmFailedStep = 14, ArmFailedCommand, ArmFailedError, ArmFailures,
    ArmContextAdds, ArmContextChanges, ArmContextError, ArmPeerRefused, ArmWanted,
    ArmRocStarts, ArmRocEnds, ArmRocFailed, ArmRocStray, ArmRocLast, ArmFlushAnswers, ArmFlushLast, ArmFlushOdd, ArmWords = 32
};
static_assert(ArmWanted == 22 && ArmRocStarts == 23 && ArmRocLast == 27, "arm record layout");
inline void armNote(uint64_t *w,unsigned step,bool remove,uint32_t command,int error) {
    if(!step || step>7) return;
    const unsigned code=step+(remove?7:0);uint64_t &slot=w[code-1];
    const uint64_t count=(slot&0xffffffffULL)+1,failed=((slot>>32)&0xffff)+(error?1:0);
    const uint64_t last=error?uint64_t(uint16_t(error<0?-error:error)):(slot>>48);
    slot=(count&0xffffffffULL)|((failed&0xffff)<<32)|(last<<48);
    if(error) { w[ArmFailedStep]=code;w[ArmFailedCommand]=command;w[ArmFailedError]=uint64_t(error<0?-error:error);++w[ArmFailures]; }
}
/* Remain-on-channel, the hold of the private path on c107
 * (MAC group 0x03, command 0x0e version 6, note 0xf8 version 1). Field facts,
 * in our own words, from the description of the command set: action, activity,
 * station id, channel (number, band, width, control position, one reserved
 * byte), an address for receive filtering and two reserved bytes, the latest
 * start in TU, the duration in TU, the interval between repetitions, the
 * repetition count in one byte and three reserved. The note: success, started
 * (1 start, 0 end), activity. A removal names its action and activity alone.
 * No recorded bytes of this command exist; the reference trace lost it. */
constexpr unsigned RocBytes=44,RocActionAt=0,RocActivityAt=4,RocStationAt=8,RocChannelAt=12,RocBandAt=16,
    RocWidthAt=17,RocPositionAt=18,RocAddressAt=20,RocDelayAt=28,RocDurationAt=32,RocIntervalAt=36,
    RocRepeatAt=40,RocNoteBytes=12;
/* The hold is asked as activity 3 (negotiation, the one the reference asks in
 * order to send). During activity 1 (discoverability) c107 answered no request to send. */
constexpr uint32_t RocAdd=1,RocRemove=3,RocDiscovery=1,RocNegotiation=3,RocActivity=RocNegotiation,RocDelayTU=195; // 200 ms, as the reference
constexpr uint8_t RocBand5=0,RocWidth20=0;
inline void rocC107(uint8_t *roc,bool remove,uint32_t station,uint32_t channel,const uint8_t *address,uint32_t durationTU) {
    fill(roc,RocBytes);
    store32(roc+RocActionAt,remove?RocRemove:RocAdd);store32(roc+RocActivityAt,RocActivity);
    if(remove) return;
    store32(roc+RocStationAt,station);store32(roc+RocChannelAt,channel);
    roc[RocBandAt]=RocBand5;roc[RocWidthAt]=RocWidth20;
    copy(roc+RocAddressAt,address,6);
    store32(roc+RocDelayAt,RocDelayTU);store32(roc+RocDurationAt,durationTU);
}
/* A link of our own in place of the hold. Field facts, in our own words,
 * from the description of the command set (docs/PROVENANCE.md): an IBSS MAC is type 4 and
 * receives beacons, probe requests and group frames; its link names the BSSID in the IBSS
 * field of the link command at the add and at every change; once the link is active one
 * change states rates, protection, QoS and beacon timing; its broadcast-management
 * station has the BSSID as its address, is marked for management-frame protection and
 * has a queue of TID 15; and from version 15 of the beacon template command (0x91, 32
 * bytes before the frame, the link at 12) a template of length zero stops the link's
 * beacon. The BSSID is the one every AWDL frame carries. */
/* A bare link opens beside a station on any channel;
 * it uses the second channel context unless the station is on the link's own channel. */
constexpr bool C0AnyStation=KGP_BE200_C0_FULL!=0 && KGP_BE200_C0_CHANNEL!=0 && KGP_BE200_C0_CHANNEL!=44;
constexpr bool c0OwnContext(unsigned stationChannel) { return stationChannel!=KGP_BE200_C0_CHANNEL; }
constexpr unsigned C0Channel=KGP_BE200_C0_CHANNEL;
/* The MAC of a second client (5) or listener (2), passive like a bare link. */
constexpr uint32_t C1Mac=KGP_BE200_C1_MAC,MacTypeClient=5,MacTypeListener=2,FilterPromiscuous=1;
constexpr bool C0Bare=(C0Channel && C0Channel!=44) || C1Mac, C0Conf3=KGP_BE200_C0_CONF3!=0;
constexpr uint32_t MacTypeIbss=4,MacTypeP2pDevice=6,FilterControlAndManagement=2,FilterGroup=4,FilterBeacon=8,
    FilterProbeRequest=32,FilterIbss=FilterGroup|FilterBeacon|FilterProbeRequest;
/* A client MAC is added as the reference adds one: group frames, and beacons while it is not
 * associated. Associated it hears group frames; that it also passes all management frames,
 * which AWDL's action frames need, is our addition. A listener has the monitor's filter. */
constexpr uint32_t FilterClientAdd=FilterGroup|FilterBeacon,FilterClientAssociated=FilterGroup|FilterControlAndManagement,
    FilterListener=FilterPromiscuous|FilterControlAndManagement|FilterGroup|FilterBeacon|FilterProbeRequest;
constexpr uint32_t armMacType() { return C1Mac?C1Mac:C0Channel?MacTypeIbss:MacTypeP2pDevice; }
constexpr uint32_t armMacFilter() { return C1Mac==MacTypeClient?FilterClientAdd:C1Mac==MacTypeListener?FilterListener:C0Channel?FilterIbss:FilterControlAndManagement; }
constexpr uint32_t StationPeer=0,StationBroadcastManagement=1;
constexpr unsigned MacClientAt=36,C1AssociationId=1;
/* One peer station on the station link for the test sender.
 * Its frame: plain data, no distribution bits, to our address, the BSSID field our address
 * too, and a payload that starts with the local experimental EtherType. */
constexpr unsigned PeerProbeStation=15,PeerProbeFrameMin=32;
constexpr uint8_t PeerProbeLlc[8]={0xaa,0xaa,0x03,0,0,0,0x88,0xb5};
enum PeerWord : unsigned { PeerVersion, PeerSeen, PeerSeenOffBand, PeerLearned, PeerAddSent, PeerAddError,
    PeerRemoved, PeerRemoveError, PeerForgotten, PeerStateWord,
    /* The authorised form */
    PeerSteps, PeerUpdates, PeerUpdateError, PeerMacSent, PeerMacError, PeerRatesSent, PeerRatesError, PeerRateNotes,
    PeerPowerFlags, PeerPowerOn, PeerForm, PeerWords };
/* The six steps of the authorised form, in the reference's order: the add; the station
 * again, the MAC's context again and the rates at the association; the station without MFP
 * and the rates again at the authorisation. */
enum PeerStep : uint8_t { PeerStepAdd=1, PeerStepUpdate, PeerStepMac, PeerStepRates, PeerStepAuthorise, PeerStepRatesAgain, PeerStepCount=PeerStepRatesAgain };
constexpr bool peerStepIsStation(unsigned step) { return step==PeerStepAdd || step==PeerStepUpdate || step==PeerStepAuthorise; }
constexpr bool peerStepIsRates(unsigned step) { return step==PeerStepRates || step==PeerStepRatesAgain; }
constexpr uint32_t peerStepMfp(unsigned step) { return step==PeerStepAuthorise?0:1; }
constexpr uint16_t PeerPowerManagement=2; // the bit our station's power command never sets
enum PeerState : uint8_t { PeerIdle, PeerKnown, PeerAdding, PeerAdded, PeerFailed };
inline bool peerSame(const uint8_t *a,const uint8_t *b,size_t n) { for(size_t i=0;i<n;++i) if(a[i]!=b[i]) return false; return true; }
inline bool peerProbeFrame(const uint8_t *f,size_t n,const uint8_t *own) {
    return f && own && n>=PeerProbeFrameMin && f[0]==0x08 && !(f[1]&0x43) && peerSame(f+4,own,6) && peerSame(f+16,own,6) &&
        !(f[10]&1) && !peerSame(f+10,own,6) && peerSame(f+24,PeerProbeLlc,8);
}
/* What the removal of the access point's station does with ours: a station that was added,
 * or whose add is under way, is removed in the same life of the device; every state ends idle. */
constexpr bool peerRemoveSends(uint8_t state,bool sameLife) { return sameLife && (state==PeerAdding || state==PeerAdded); }
constexpr uint8_t AwdlBssid[6]={0x00,0x25,0x00,0xff,0x94,0x73};
constexpr unsigned LinkIbssAt=168,LinkBeaconIntervalAt=136,LinkDtimAt=140;
constexpr uint32_t LinkModifyProtection=4,LinkModifyQos=8,LinkModifyBeaconTiming=16,
    IbssJoinMask=2|LinkModifyProtection|LinkModifyQos|LinkModifyBeaconTiming,IbssBeaconTU=100;
constexpr bool c0Band24(unsigned channel) { return channel>=1 && channel<=14; }
/* The basic rates of the join: 6, 12 and 24 Mbit/s, and on 2.4 GHz the four CCK rates, so
 * that a request sent at 1 Mbit/s has a rate to be answered at. */
constexpr uint32_t c0CckRates(unsigned channel) { return c0Band24(channel)?0xf:0; }
constexpr unsigned BeaconHeadBytes=32,BeaconLinkAt=12,BeaconStopVersion=15;
/* A minimal IBSS beacon as the link's template. The command's
 * head: the frame's length (16 bit), a word whose low bits index the legacy rate (0 is the
 * lowest of its kind) with bit 5 for CCK, and the link at 12; no TIM and no switch offsets.
 * The frame: a beacon to everyone from the link's own address in the AWDL BSSID, interval
 * 100 TU, capability IBSS, an empty SSID, the basic rates of the band, the channel, and an
 * IBSS parameter set without ATIM window. Nothing else. Returns the command's length. */
constexpr unsigned BeaconCommandMax=96,BeaconRateCck=1u<<5;
inline unsigned c0Beacon(uint8_t *cmd,uint32_t link,unsigned channel,const uint8_t *own) {
    for(unsigned i=0;i<BeaconCommandMax;++i) cmd[i]=0;
    const bool low=channel<=14;
    uint8_t *f=cmd+BeaconHeadBytes;unsigned n=0;
    f[n++]=0x80;f[n++]=0;n+=2;                       /* beacon, no duration */
    for(unsigned i=0;i<6;++i) f[n++]=0xff;
    for(unsigned i=0;i<6;++i) f[n++]=own[i];
    for(unsigned i=0;i<6;++i) f[n++]=AwdlBssid[i];
    n+=2;                                            /* sequence: the device's */
    n+=8;                                            /* timestamp: the device's */
    f[n++]=uint8_t(IbssBeaconTU);f[n++]=uint8_t(IbssBeaconTU>>8);
    f[n++]=0x02;f[n++]=0;                            /* capability: IBSS */
    f[n++]=0;f[n++]=0;                               /* SSID, empty */
    if(low) { f[n++]=1;f[n++]=4;f[n++]=0x82;f[n++]=0x84;f[n++]=0x8b;f[n++]=0x96; }
    else { f[n++]=1;f[n++]=3;f[n++]=0x8c;f[n++]=0x98;f[n++]=0xb0; }
    f[n++]=3;f[n++]=1;f[n++]=uint8_t(channel);
    f[n++]=6;f[n++]=2;f[n++]=0;f[n++]=0;             /* IBSS parameter set, no ATIM window */
    cmd[0]=uint8_t(n);cmd[1]=uint8_t(n>>8);
    cmd[2]=uint8_t(low?BeaconRateCck:0);cmd[3]=0;    /* 1 Mb/s CCK, or 6 Mb/s OFDM */
    cmd[BeaconLinkAt]=uint8_t(link);cmd[BeaconLinkAt+1]=uint8_t(link>>8);cmd[BeaconLinkAt+2]=uint8_t(link>>16);cmd[BeaconLinkAt+3]=uint8_t(link>>24);
    return BeaconHeadBytes+n;
}
inline void beaconStop(uint8_t *cmd,uint32_t link) {
    for(unsigned i=0;i<BeaconHeadBytes;++i) cmd[i]=0;
    cmd[BeaconLinkAt]=uint8_t(link);cmd[BeaconLinkAt+1]=uint8_t(link>>8);cmd[BeaconLinkAt+2]=uint8_t(link>>16);cmd[BeaconLinkAt+3]=uint8_t(link>>24);
}
/* The configuration a hold's note names: 2 (discoverability) as the path always asked,
 * 3 (negotiation) when the build asks for it. */
constexpr uint32_t HoldConfDiscovery=2,HoldConfNegotiation=3;
constexpr uint32_t holdConf() { return C0Conf3?HoldConfNegotiation:HoldConfDiscovery; }
/* A virtual window's start or end in the words of the session handler: link 1,
 * success, started, and the configuration the path knows. Nothing came from the firmware. */
inline void virtualNote(uint8_t *session,bool started) {
    const uint32_t words[4]={1,1,started?1u:0u,HoldConfDiscovery};
    for(unsigned i=0;i<4;++i) for(unsigned b=0;b<4;++b) session[4*i+b]=uint8_t(words[i]>>(8*b));
}
/* KGP_BE200_C0: counts and codes only. */
enum C0Word : unsigned {
    C0Version, C0ChannelWord, C0BareWord, C0JoinSent, C0JoinError, C0BeaconSent, C0BeaconError,
    C0WindowStarts, C0WindowEnds, C0WindowCancelled, C0NotBesideStation, C0RxOnChannel, C0RxAction,
    C0RxData, C0RxDataForUs, C0RxOther, C0Opens /* Times the link became active and joined */,
    C0ActiveMs /* Time active in all, lives that have ended */,
    C0BeaconNotes /* Beacon notifications of the device */,
    C1AssocSent, C1AssocError /* The change that marks the client MAC associated */,
    C1MissedNotes, C1MissedLast /* Missed-beacon notes that name our link, and the last count in one */,
    C1AssocBack /* The association taken back before the station is removed */,
    C0Words = 24, C0FullWord = C0BareWord /* bit 1: every field in the activation; bit 2: the plain station */
};
inline void c0Head(uint64_t *w) { w[C0Version]=1;w[C0ChannelWord]=C0Channel;w[C0BareWord]=(C0Bare?1:0)|(KGP_BE200_C0_FULL?2:0)
        |(KGP_BE200_C0_STA_PLAIN?4:0)
        |(KGP_BE200_C0_FULL_OFF?16:0)
        |(KGP_BE200_C0_BEACON?32:0)
        |(C1Mac==MacTypeClient?64:0)|(C1Mac==MacTypeListener?128:0) /* Bits 6 and 7 */
        |(KGP_BE200_C0_NO_STATION?8:0)
        ; }
inline void c0Sub(uint64_t *w,bool beacon,int error) {
    c0Head(w);++w[beacon?C0BeaconSent:C0JoinSent];
    if(error) w[beacon?C0BeaconError:C0JoinError]=uint64_t(error<0?-error:error);
}
/* A frame received on the link's channel, by its first two octets and whether its
 * receiver is the link's own address. */
inline void c0Received(uint64_t *w,const uint8_t *frame,size_t length,const uint8_t *own) {
    if(!frame || length<10) return;
    c0Head(w);++w[C0RxOnChannel];
    const unsigned type=(frame[0]>>2)&3,subtype=frame[0]>>4;
    if(type==0 && subtype==13) ++w[C0RxAction];
    else if(type==2) {
        ++w[C0RxData];bool ours=true;
        for(unsigned i=0;i<6;++i) if(frame[4+i]!=own[i]) ours=false;
        if(ours) ++w[C0RxDataForUs];
    } else ++w[C0RxOther];
}
/* The auxiliary station (MAC group, command 0x0b, 16 bytes,
 * version 1 and not in the firmware's table): station id, a radio index (0),
 * an unused address and two reserved bytes. Its queue is an ordinary queue ADD
 * for the station's mask with TID 8. Both as the reference's P2P search sends
 * them before every remain-on-channel. */
constexpr unsigned AuxStaBytes=16,AuxQueueTid=8;
inline void auxStaC107(uint8_t *aux,uint32_t station) { fill(aux,AuxStaBytes);store32(aux,station); }
/* One heard peer in four words, without its address. Word 0: age of
 * its last frame in ms (low 32), flags (from 32), and of its sixteen announced slots how
 * many are on 44 (from 40), on the access point's channel (from 48), elsewhere (from 56).
 * Word 1 and 2: the sixteen channels, a byte each. Word 3: ms since its last data frame
 * for us (low 21 bits), since its last acknowledgement (from 21), since its last request
 * (from 42); all ones where never. */
constexpr unsigned HeardRows=8,HeardWords=4,HeardFollowsUs=1,HeardWeak=2,HeardMaster=4,HeardNever=0x1fffff;
inline void heardRow(uint64_t *w,const uint8_t *channels,unsigned station,uint64_t ageMs,unsigned flags,
                     uint64_t dataMs,uint64_t ackMs,uint64_t requestMs) {
    unsigned on44=0,onStation=0,other=0;uint64_t lo=0,hi=0;
    for(unsigned i=0;i<16;++i) {
        const unsigned c=channels[i];
        if(c==awdl_link::channel()) ++on44; else if(c && c==station) ++onStation; else if(c) ++other;
        (i<8?lo:hi)|=uint64_t(c)<<(8*(i&7));
    }
    const auto cap=[](uint64_t v) { return v<HeardNever?v:uint64_t(HeardNever); };
    w[0]=(ageMs&0xffffffffu)|(uint64_t(flags&0xff)<<32)|(uint64_t(on44)<<40)|(uint64_t(onStation)<<48)|(uint64_t(other)<<56);
    w[1]=lo;w[2]=hi;w[3]=cap(dataMs)|(cap(ackMs)<<21)|(cap(requestMs)<<42);
}
/* The answer to a flush of the arm as it came (132 bytes: station,
 * number of queues, then per queue TID, queue, read position before and after). The
 * last answer in one word: bit 63 a failed answer, bit 62 another size, then station
 * (8 bits from 48), queues (from 40), TID (from 32), queue number (from 16), frames
 * the flush moved (low 16). Odd counts answers that are failed, of another size or do
 * not name exactly one queue. */
constexpr unsigned FlushAnswerBytes=132;
inline void flushNote(uint64_t *w,const uint8_t *answer,size_t length,bool failed) {
    ++w[ArmFlushAnswers];
    const bool sized=answer && length==FlushAnswerBytes;
    uint64_t last=(failed?1ull<<63:0)|(sized?0:1ull<<62);unsigned queues=0;
    if(sized) {
        queues=le16(answer+2);
        last|=(uint64_t(le16(answer)&0xff)<<48)|(uint64_t(queues&0xff)<<40)|(uint64_t(le16(answer+4)&0xff)<<32)|
            (uint64_t(le16(answer+6))<<16)|uint16_t(le16(answer+10)-le16(answer+8));
    }
    w[ArmFlushLast]=last;
    if(failed || !sized || queues!=1) ++w[ArmFlushOdd];
}
/* The note as the session handler's words: link 1, status, start, conf. False
 * for a note of another size or activity, which is counted and goes nowhere. */
inline bool rocNote(uint64_t *w,const uint8_t *note,size_t length,uint32_t conf,uint8_t *session) {
    const auto word=[&](unsigned at) { return uint32_t(note[at])|(uint32_t(note[at+1])<<8)|(uint32_t(note[at+2])<<16)|(uint32_t(note[at+3])<<24); };
    if(!note || length!=RocNoteBytes || word(8)!=RocActivity) { ++w[ArmRocStray];return false; }
    const uint32_t success=word(0),started=word(4);
    w[ArmRocLast]=(uint64_t(success)<<32)|started;
    if(!success) ++w[ArmRocFailed]; else if(started) ++w[ArmRocStarts]; else ++w[ArmRocEnds];
    store32(session,1);store32(session+4,success);store32(session+8,started);store32(session+12,conf);
    return true;
}
/* The private link on c107, written over the firmware 92 form of the same
 * command (both 208 bytes). Offsets: 12 channel context, 16 address, 24 modify
 * mask, 28 active, 36 CCK rates, 40 OFDM rates.
 * The forms follow the link MODIFYs of the c107 reference
 * (its station link; its P2P device link is never bound). Step 2 names no
 * context, and its removal names the link alone. Step 3 binds the context with
 * the rates group, not active. Step 4 changes the active state alone and
 * carries the same context and rates, on activation and on deactivation.
 * With the OFDM mask 0x15 written into the CCK word at 36 the device asserted. */
constexpr unsigned LinkPhyAt=12,LinkAddressAt=16,LinkMaskAt=24,LinkActiveAt=28,LinkCckAt=36,LinkOfdmAt=40;
constexpr uint32_t LinkModifyActive=1,LinkModifyRates=2,ArmOfdmRates=0x15; // 6, 12 and 24 Mbit/s
inline void armLinkC107(uint8_t *link,unsigned step,bool remove,uint32_t context) {
    if(step==2) {
        if(remove) { fill(link+8,LinkConfigBytes-8); } // action and link id stay
        store32(link+LinkPhyAt,NoPhyC107);return;
    }
    store32(link+LinkPhyAt,context);
    store32(link+LinkCckAt,0);store32(link+LinkOfdmAt,ArmOfdmRates);
    if(step==3) { store32(link+LinkMaskAt,LinkModifyRates);store32(link+LinkActiveAt,0); }
    if(step==4) { store32(link+LinkMaskAt,LinkModifyActive);store32(link+LinkActiveAt,remove?0:1); }
}
/* Which condition of the station health check was false when
 * a decision depended on it. KGP_BE200_C107_HEALTH, 64-bit words, counts and
 * codes only. The codes number the conditions of rxHealthy() in their order;
 * the sites are 1 arm readiness, 2 timer with the path up, 3 after the steps,
 * 4 after one step. Close counts are per reason of the private path. */
enum HealthWord : unsigned {
    HealthVersion, HealthFirstCode, HealthFirstSite, HealthFirstFlags, HealthLastCode, HealthLastSite,
    HealthLastFlags, HealthFalse, HealthCodeBase = 8, HealthCodes = 32, HealthCloseBase = 40,
    HealthCloseReasons = 17, HealthLastClose = 57, HealthWords = 64
};
inline void healthNote(uint64_t *w,unsigned code,unsigned site,uint32_t flags) {
    w[HealthVersion]=1;
    if(!code || code>=HealthCodes) return;
    /* Code 1 is the family's own disable: counted, never the first false. */
    if(!w[HealthFirstCode] && code!=1) { w[HealthFirstCode]=code;w[HealthFirstSite]=site;w[HealthFirstFlags]=flags; }
    w[HealthLastCode]=code;w[HealthLastSite]=site;w[HealthLastFlags]=flags;
    ++w[HealthFalse];++w[HealthCodeBase+code];
}
inline void healthClose(uint64_t *w,unsigned reason) {
    w[HealthVersion]=1;
    if(reason<HealthCloseReasons) ++w[HealthCloseBase+reason];
    w[HealthLastClose]=reason;
}
/* Node mode code: 0 legacy, 1 HT, 2 VHT, 3 HE. */
constexpr unsigned flowMode(bool ht,bool vht,bool he) { return he?3:vht?2:ht?1:0; }
/* From request v17 on, a channel entry names its band in the
 * top bits of the flags word, and the byte behind the channel number is a
 * power value. Treating v18 like v16 sends every channel out as 5 GHz. */
constexpr bool scanBandInFlags(unsigned version) { return version >= 17 && version != 0xff; }
inline bool scanWiden(uint8_t *request,size_t capacity,size_t bytesV17,size_t channelsEnd) {
    if(!request || channelsEnd>bytesV17 || capacity<bytesV17+ScanChannelEntryBytes) return false;
    for(size_t i=bytesV17;i>channelsEnd;--i) request[i-1+ScanChannelEntryBytes]=request[i-1];
    for(size_t i=0;i<ScanChannelEntryBytes;++i) request[channelsEnd+i]=0;
    return true;
}
struct Completion { uint16_t rbid;uint8_t flags,reserved; } __attribute__((packed));
static_assert(sizeof(Completion)==CompletionBytes,"BZ completion ABI");
// Gate-serialized connection-control history, no pointers or packet payloads.
// One record per rare transition/pre-RUN TX response; never bulk data packets.
struct ConnectionTrace {
    static constexpr unsigned Count=64,Words=8+Count*8;
    uint64_t total=0,record[Count][8]={};
    void add(uint64_t ns,uint32_t g,uint32_t e,unsigned event,uint64_t a,uint64_t b,uint64_t c) {
        auto *r=record[total%Count];++total;
        r[0]=total;r[1]=ns;r[2]=g;r[3]=e;r[4]=event;r[5]=a;r[6]=b;r[7]=c;
    }
    void snapshot(uint64_t *out) const {
        out[0]=201;out[1]=1;out[2]=Words*sizeof(uint64_t);out[3]=total;
        out[4]=total<Count?total:Count;out[5]=total>Count?total-Count:0;
        out[6]=Count;out[7]=0;
        for(unsigned i=0;i<Count;++i)for(unsigned j=0;j<8;++j)out[8+i*8+j]=record[i][j];
    }
};
/* The station's management queue across a leave and a new join with no
 * restart of the device between them.
 *
 * The driver marks a queue as the device's from the command that enables it. If only a
 * stop of the device took the mark away, a join after a leave would find the management
 * queue "busy" (error 16) and the driver would restart the device for it. On hardware
 * that doubled every restart: after a restart for AWDL the access point left the first
 * association unanswered, the driver left and joined again, met the busy queue and
 * restarted once more, 22 s after the first.
 *
 * So the mark goes when the device has confirmed the queue's removal and the ring holds
 * no frame. A ring with a frame left stays the device's: only a stop proves that memory
 * free, and the join that meets it is still answered with the restart.
 *
 * Troubleshooting. Wi-Fi dropping twice in a row about 20 s apart, with "Restart ...
 * reason state_change": read the line "management queue across a leave". "found busy at
 * a join" counting means a ring was kept; "kept, frames left" says how often. */
struct ManagementQueueLedger {
    uint64_t freed=0, keptWithFrames=0, busyAtJoin=0;
    // Whether the queue may be enabled again without a stop of the device.
    static constexpr bool reusable(bool removalConfirmed,unsigned framesInRing) {
        return removalConfirmed && !framesInRing;
    }
};
enum class ReplyRoute : int { Invalid=-1, Notification=0, Command=1, PacketTx=2 };
/* PNVM completion has no wire transaction/generation tag. Issue once per
 * positive-stop lifetime. A matched v1 notification completes the wait; status
 * remains opaque (Linux v6.9 fw/pnvm.c). Completion NEVER releases DMA backing. */
struct PnvmLedger {
    uint32_t generation=0,epoch=0,status=0;
    bool issued=false,published=false,received=false;
    bool arm(uint32_t g,uint32_t e) {
        if(issued)return false;
        generation=g;epoch=e;status=0;issued=true;published=received=false;return true;
    }
    bool publish(uint32_t g,uint32_t e) {
        if(!issued||published||generation!=g||epoch!=e)return false;
        published=true;return true;
    }
    bool complete(uint32_t g,uint32_t e,uint32_t raw) {
        if(!published||received||generation!=g||epoch!=e)return false;
        status=raw;received=true;return true;
    }
    bool reset(bool positiveTerminal) {
        if(issued&&!positiveTerminal)return false;
        generation=epoch=status=0;issued=published=received=false;return true;
    }
};
/* Command slot reuse requires BOTH firmware completion and caller release.
 * The wire carries an index, not this software serial. Reset finality remains
 * the positive hardware terminal + gate contract, not a serial comparison. */
struct CommandLedger {
    static constexpr unsigned Count=128;
    struct Entry {uint32_t serial=0,code=0,generation=0,epoch=0;bool active=false,done=false,caller=false,uncertain=false;} e[Count];
    bool available(unsigned i) const {return i<Count && !e[i].active;}
    uint32_t begin(unsigned i,uint32_t code,uint32_t g,uint32_t epoch,bool async) {
        if(!available(i))return 0;
        auto &x=e[i];if(!++x.serial)++x.serial;
        x.code=code;x.generation=g;x.epoch=epoch;x.active=true;x.done=false;x.caller=async;x.uncertain=false;
        return x.serial;
    }
    bool expected(unsigned i,uint32_t code,uint32_t g,uint32_t epoch) const {
        if(i>=Count)return false;const auto &x=e[i];
        return x.active&&!x.done&&!x.uncertain&&x.code==code&&x.generation==g&&x.epoch==epoch;
    }
    bool complete(unsigned i,uint32_t code,uint32_t g,uint32_t epoch) {
        if(!expected(i,code,g,epoch))return false;auto &x=e[i];x.done=true;
        if(x.caller)x.active=false;return true;
    }
    bool completed(unsigned i,uint32_t serial) const {return i<Count&&e[i].serial==serial&&e[i].done&&!e[i].uncertain;}
    void finish(unsigned i,uint32_t serial,bool success) {
        if(i>=Count || e[i].serial!=serial)return;auto &x=e[i];x.caller=true;
        if(!success){x.uncertain=true;x.active=true;}else if(x.done)x.active=false;
    }
    bool reset(bool positiveTerminal) {
        for(const auto &x:e)if(x.active&&!positiveTerminal)return false;
        for(auto &x:e){if(!++x.serial)++x.serial;x.active=x.done=x.caller=x.uncertain=false;}
        return true;
    }
};
/* A tag identifies a buffer, never a completion-ring position. Tags have no
 * hardware generation field. Cross-lifetime finality therefore additionally
 * requires positive DMA stop/reset, cleared ring memory and serialized IRQs. */
struct RxLedger {
    enum State : uint8_t { Unissued, Prepared, Posted, Completed };
    uint8_t state[RxCount] = {};
    uint16_t descriptorTag[RxCount] = {};
    uint32_t generation=0,epoch=0,serviceSerial=0;
    unsigned write=0,published=0,active=0;
    bool issued=false,closed=true,servicing=false;
    bool reset(uint32_t g,uint32_t e,bool positiveTerminal) {
        if (issued && !positiveTerminal) { closed=true;return false; }
        ++serviceSerial;generation=g;epoch=e;write=published=active=0;
        issued=false;closed=false;servicing=false;
        for(unsigned i=0;i<RxCount;++i){state[i]=Unissued;descriptorTag[i]=0;}
        return true;
    }
    bool current(uint32_t g,uint32_t e) const {return !closed && generation==g && epoch==e;}
    uint32_t begin(uint32_t g,uint32_t e) {
        if(!current(g,e)||servicing)return 0;
        servicing=true;if(!++serviceSerial)++serviceSerial;return serviceSerial;
    }
    bool serviceCurrent(uint32_t cookie,uint32_t g,uint32_t e) const {
        return cookie && cookie==serviceSerial && servicing && current(g,e);
    }
    void end(uint32_t cookie) {if(cookie && cookie==serviceSerial)servicing=false;}
    bool prepare(unsigned dataIndex,uint32_t g,uint32_t e) {
        if(!current(g,e)||dataIndex>=RxCount ||
           (state[dataIndex]!=Unissued && state[dataIndex]!=Completed))return false;
        if(state[dataIndex]==Unissued) {if(active>=RxCount-1)return false;++active;}
        descriptorTag[write]=uint16_t(dataIndex+1);state[dataIndex]=Prepared;
        write=(write+1)&(RxCount-1);return true;
    }
    bool publish(uint32_t g,uint32_t e,unsigned *doorbell) {
        if(!current(g,e)||!doorbell)return false;
        unsigned target=write & ~7U;
        for(unsigned i=published;i!=target;i=(i+1)&(RxCount-1)){
            unsigned tag=descriptorTag[i];if(!tag||tag>RxCount||state[tag-1]!=Prepared)return false;
        }
        for(unsigned i=published;i!=target;i=(i+1)&(RxCount-1))state[descriptorTag[i]-1]=Posted;
        published=target;issued=true;*doorbell=target;return true;
    }
    bool claim(unsigned tag,uint32_t g,uint32_t e,unsigned *dataIndex) {
        if(!current(g,e)||!dataIndex||!tag||tag>RxCount||state[tag-1]!=Posted)return false;
        state[tag-1]=Completed;*dataIndex=tag-1;return true;
    }
    void close() {closed=true;}
};
/* First candidate deliberately fails the entire generation on fragmented
 * notifications. It never dispatches a partial boot/key/command response as
 * complete. No discard-and-success policy; no unbounded fragment allocation. */
inline bool completeMessage(unsigned flags) {return !(flags&1U);}
// Use the completed notification's payload length, not spare DMA-buffer space.
inline bool mpduFits(size_t payload,size_t descriptor,size_t mpdu) {
    return payload>=descriptor && mpdu<=payload-descriptor;
}
/* NAN start and stop. Field
 * facts from the recorded Linux session and the public command headers; no code copied.
 * Two internal stations (broadcast: no queue; management: one queue), then the NAN
 * configuration: 2.4 GHz only, wake interval 1, no attributes. */
enum : unsigned { NanConfigCommand=0x12, NanUnavailableNote=0xf2, NanScheduleNote=0xf3, NanWindowEndNote=0xf4,
    NanClusterNote=0xf5, NanConfigVersion=2, NanConfigBytes=40, NanBroadcastStation=13, NanManagementStation=14,
    NanManagementTid=8, StationNanBroadcast=5, StationNanManagement=6, NanCapability=130,
    NanMasterPreference=128, NanBeaconInterval=512 };
/* Our NAN management address: the station's, made locally administered and different from it. */
inline void nanAddress(const uint8_t *own,uint8_t *out) { copy(out,own,6);out[0]=uint8_t((out[0]|2)^4); }
inline void nanConfig(uint8_t *out,bool add,const uint8_t *address) {
    fill(out,NanConfigBytes);store32(out,add?ContextAdd:ContextRemove);
    if(!add) return; // a removal carries the action only
    copy(out+4,address,6);store32(out+12,NanBeaconInterval);
    out[20]=NanMasterPreference; // cluster-id octets, 5 GHz channel, dwell, scan period and flags stay 0
    out[30]=1; // the 2.4 GHz band's wake interval; the 5 GHz band block stays 0
}
inline void nanStation(uint8_t *out,bool broadcast) {
    fill(out,StaConfigBytesV3);store32(out,broadcast?NanBroadcastStation:NanManagementStation);
    if(broadcast) { fill(out+8,6,0xff);fill(out+16,6,0xff); } // link mask 0 for both
    store32(out+24,broadcast?StationNanBroadcast:StationNanManagement);store32(out+36,1);
}
enum NanWord { NanVersion, NanStateWord, NanSupported, NanStarts, NanSteps, NanErrorStep, NanStartError, NanQueue,
    NanStops, NanStopError, NanClusterNotes, NanClusterFlags, NanWindowNotes, NanWindowLastUs, NanWindowMinUs,
    NanWindowMaxUs, NanUnavailableNotes, NanScheduleNotes, NanForgotten, NanPathRefused,
    // Why a start did not happen, counted
    NanRunSeen, NanWanted, NanQueued, NanTaskRuns, NanNotJoined, NanBlocked,
    // A device fault during a command of ours closes NAN, for a hold (SelfReset.hpp)
    NanFaults, NanClosed,
    // The link, the schedule and the peer
    NanStage, NanChannelWord, NanLinkStateWord, NanLinkSteps, NanLinkErrorStep, NanLinkError, NanDataQueue,
    NanToManagement, NanToData, NanPeerStateWord, NanPeerSteps, NanPeerErrorStep, NanPeerError, NanPeerLearned,
    NanPeerFrames, NanLinkStops, NanLinkStopError,
    // The slot map, and AWDL frames heard while the link is up
    NanSlotsWord, NanAwdlAction, NanAwdlData, NanLinkRefused,
    // The AWDL path on the link
    NanNoAddress, NanAddressChanged, NanPathAllowed, NanHoldStarts, NanHoldEnds, NanHoldCancelled, NanAwdlToUs,
    NanQueueReused /* arms that found the link's queue standing */,
    // A peer chosen by its rate of AWDL frames, and every flush of the transmit path
    NanPeerByRate, NanFlushes, NanFlushLast /* station << 16 | TID mask */, NanFlushErrors, NanFlushLastError,
    // What stood when an arm ended for a flush (trip 14)
    NanTrips, NanTripFence /* nanTripFence() */, NanTripElapsedUs /* since the frame was handed over */, NanTripKind,
    NanTripCauseFirst, NanTripCauseLast = NanTripCauseFirst + 9,
    NanHeldFlushInSession /* flushes asked for a frame 100 ms at the device, its session running */,
    NanSettlesSkipped /* settles of 300 ms not paid on the link */,
    // The queue asked for on the peer's data station (0: none), and the error of the asking
    NanPeerQueue, NanPeerQueueError,
    // Scan requests answered without a scan during a session, and those let pass after the limit
    NanScansHeld, NanScansPassed,
    // Flushes not sent, the state of the last flush and of the last failed one
    NanFlushSkipped, NanFlushState /* nanFlushState() */, NanFlushFailedState, NanPeerStopWaits,
    // The route through the peer's data station. Its queue, the
    // times it was opened, frames given, acknowledged and not, why it ended (NanRouteEnd),
    // the rate word of the last report, and the error of a refused queue.
    NanRouteQueue, NanRouteOpened, NanRouteSent, NanRouteAcked, NanRouteUnacked, NanRouteOff, NanRouteRate,
    NanRouteError,
    // The peer chosen again. Times done, why the choosing ended
    // (NanRechoiceEnd), times put off for a frame at the device, and the error that ended it.
    NanRechoices, NanRechoiceOff, NanRechoiceBusy, NanRechoiceError,
    // Block ack towards us on the peer's data station. Why it ended
    // (NanRxBaEnd), requests not of the declared peer, frames that came under a session,
    // times the station was taken for sessions, and sessions removed before the station.
    NanRxBaOff, NanRxBaOther, NanRxBaFrames, NanRxBaAdopted, NanRxBaTaken,
    // The route with named rates. Its step (0 MCS 3, 1 MCS 7), frames
    // acknowledged at MCS 7, frames the device kept without sending, block-ack notes of the
    // device for the peer's station, acknowledged frames whose reported rate was not the one
    // named, steps back to MCS 3; A-MSDUs of two given and acknowledged and why they ended
    // (the long-frame probe's end); requests for a session left unanswered for a new choice.
    NanRouteStep, NanRouteTopAcked, NanRouteHeld, NanRouteBaNotes, NanRouteRateOther, NanRouteStepBacks,
    NanRouteBundles, NanRouteBundlesAcked, NanRouteBundleOff, NanRxBaEarly,
    // Silent sessions removed alone, sessions retired in all,
    // frames handed on past the window, repeats dropped there, frames
    // the device called old, the TIDs of those (one bit each), sessions removed for a run
    // of old frames that were no repeats, and for a repair that waited too long.
    NanRxBaSilentTids, NanRxBaRetired, NanRxBaPassed, NanRxBaPassRepeats, NanRxBaOld, NanRxBaOldTids,
    NanRxBaOldRuns, NanRxBaRepairLate,
    // Rests of the route, and frames under a session taken though
    // they came between two sessions of the host.
    NanRouteRests, NanRxBaBetween, NanWords };
enum NanRxBaEnd : unsigned { NanRxBaOn, NanRxBaRefused, NanRxBaSilent, NanRxBaRemoval };
static constexpr uint64_t NanRxBaSilentNs = 3000000000ull;
/* Whether an agreed session counts as silent: three seconds since it was seen agreed, and
 * no frame came under it. */
constexpr bool nanRxBaSilent(uint64_t sinceNs,uint64_t nowNs,bool heard) {
    return !heard && sinceNs && nowNs>=sinceNs && nowNs-sinceNs>=NanRxBaSilentNs;
}
static constexpr unsigned NanRxBaSilentMost = 3, NanRxBaOldRun = 8;
static constexpr uint64_t NanRxBaRepairNs = 500000000ull;
/* Whether silent sessions end block ack, for a hold (SelfReset.hpp): three in a row, and
 * no frame ever came under any session. */
constexpr bool nanRxBaSilentEnds(unsigned silentRun,unsigned framesUnderSessions) {
    return silentRun>=NanRxBaSilentMost && !framesUnderSessions;
}
// Whether a repair of a session has waited too long.
constexpr bool nanRxBaRepairLate(uint64_t sinceNs,uint64_t nowNs) {
    return sinceNs && nowNs>=sinceNs && nowNs-sinceNs>=NanRxBaRepairNs;
}
/* Whether a frame handed on past the window repeats the last one: marked as a repeat, the
 * same sequence number, and not a later part of the same A-MSDU. */
constexpr bool nanRxBaRepeat(bool retry,unsigned sn,unsigned part,unsigned lastSn,unsigned lastPart) {
    return retry && sn==lastSn && part<=lastPart;
}
/* What the command of an A-MSDU says of its header: the length in
 * words of two octets (bits 8-12) and that it is an A-MSDU (bit 14), and not that padding
 * follows the header (bit 13). The command then ends with the header, at an odd word. */
constexpr uint32_t nanBundleAssist(unsigned headerBytes) { return ((headerBytes/2)<<8) | (1u<<14); }
constexpr unsigned nanBundleCommandBytes(unsigned commandBytes,unsigned headerBytes,bool plain) {
    return plain ? commandBytes+headerBytes : (commandBytes+headerBytes+3)&~3u;
}
static_assert(nanBundleAssist(26) == 0x4d00 && nanBundleCommandBytes(32,26,true) == 58 &&
              nanBundleCommandBytes(32,26,false) == 60, "the command of an A-MSDU");
/* Asking the device for the channel profile in force. It is asked
 * while the station is joined, no profile is in force, the device has named a country and no
 * update of the country waits; at most four times for a start of the device, five seconds
 * apart. The answer is taken when the device says the profile is new or the same (0 or 1)
 * and names the country it notified. */
static constexpr unsigned NanProfileAsksMost = 4;
static constexpr uint64_t NanProfileAskNs = 5000000000ull;
constexpr bool nanProfileAsks(bool joined,bool empty,bool country,bool waiting,unsigned asks,uint64_t lastNs,uint64_t nowNs) {
    return joined && empty && country && !waiting && asks < NanProfileAsksMost &&
        (!asks || (nowNs >= lastNs && nowNs-lastNs >= NanProfileAskNs));
}
constexpr bool nanProfileTakes(uint32_t status,uint16_t answered,uint16_t notified) {
    return status <= 1 && answered && answered == notified;
}
// What held the station's scan state when an arm was refused for it, as bits.
enum NanArmScan : unsigned { NanArmScanDeferred = 1, NanArmScanCall = 2, NanArmScanManagement = 4,
    NanArmScanFirmware = 8, NanArmScanNet = 16 };
// Whether data for a destination is a reply outside our own slots: not when it is the
// declared peer of the link that stands.
// The arm the driver starts by itself. The wait after a refusal (`refused`: the refusals
// in a row before it), the refusals in a row from which it tries only every ten minutes,
// and whether it tries now. It never stops for good: what refused it may have passed.
// The wait stops growing at 8 s: after the station joins another network the tries meet
// a peer not yet ready and then a background scan, and with a wait of up to 64 s the arm
// is back only after three and a half minutes.
// `admissible` is the arm session's own rule for an operator's arm.
static constexpr unsigned NanSelfArmTriesMost = 96;
static constexpr uint64_t NanSelfArmSlowNs = 600000000000ull;
static constexpr uint8_t NanSelfArmNoReason = 31; // a start that failed without a readiness reason
constexpr uint64_t nanSelfArmWaitNs(unsigned refused) {
    return refused + 1 >= NanSelfArmTriesMost ? NanSelfArmSlowNs : 2000000000ull << (refused < 2 ? refused : 2);
}
constexpr bool nanSelfArmTries(bool wanted,bool linkUp,bool peerAdded,bool admissible,uint64_t nextNs,uint64_t nowNs) {
    return wanted && linkUp && peerAdded && admissible && nowNs >= nextNs;
}
constexpr bool nanPeerReply(bool reactive,bool unicast,bool declared,bool peerAdded,bool linkUp) {
    return reactive && !(unicast && declared && peerAdded && linkUp);
}
enum NanRechoiceEnd : unsigned { NanRechoiceOn, NanRechoiceRemoval, NanRechoiceFault };
static constexpr unsigned NanRechoiceFrames = 4, NanRechoiceMost = 4;
static constexpr uint64_t NanRechoiceSilentNs = 3000000000ull;
/* Whether the link's peer is chosen again for a sender of unicast data to us: a peer stands
 * (added, or its add failed), it addressed nothing to us for three seconds, the sender sent
 * four such frames, and fewer than four choices were made in this life of the link. */
/* The choices used, after those that came back: one for every
 * refillNs since sinceNs. Zero refillNs leaves them as they are. */
constexpr unsigned nanRechoiceBack(unsigned made,uint64_t sinceNs,uint64_t nowNs,uint64_t refillNs) {
    return !refillNs || !made || nowNs<sinceNs ? 0 : (nowNs-sinceNs)/refillNs>=made ? made : unsigned((nowNs-sinceNs)/refillNs);
}
constexpr bool nanRechoiceDue(bool stands,uint64_t nowNs,uint64_t peerToUsNs,unsigned senderFrames,unsigned made) {
    return stands && nowNs>=peerToUsNs && nowNs-peerToUsNs>=NanRechoiceSilentNs &&
        senderFrames>=NanRechoiceFrames && made<NanRechoiceMost;
}
/* The peer is chosen again for a device we send data to: a peer
 * stands, it addressed nothing to us and we sent it nothing for one second, the device sent
 * us a data frame since, and fewer than four choices are in use. */
static constexpr uint64_t NanRechoiceTargetNs = 1000000000ull;
constexpr bool nanRechoiceTargetDue(bool stands,uint64_t nowNs,uint64_t peerToUsNs,uint64_t peerFromUsNs,unsigned senderFrames,unsigned made) {
    return stands && nowNs>=peerToUsNs && nowNs-peerToUsNs>=NanRechoiceTargetNs && nowNs>=peerFromUsNs &&
        nowNs-peerFromUsNs>=NanRechoiceTargetNs && senderFrames>=1 && made<NanRechoiceMost;
}
/* A declared peer that trickles. Three seconds in which other
 * devices sent us this many unicast data frames and the declared peer fewer than a trickle
 * count as the peer's silence. A span older than two such times says nothing. */
static constexpr unsigned NanRechoiceBusyFrames = 64, NanRechoiceTrickle = 16;
constexpr bool nanRechoiceQuiet(bool part,unsigned peerFrames,unsigned senderFrames,uint64_t spanNs) {
    return part && spanNs < 2*NanRechoiceSilentNs && senderFrames >= NanRechoiceBusyFrames && peerFrames < NanRechoiceTrickle;
}
/* The link's peer sends under a block-ack session that we do not hold.
 *
 * How it comes about: we serve one peer at a time. When the peer is chosen again for another
 * device, the sessions of the old peer are removed at our device, and the old peer is not
 * told. When it is chosen back, it still believes in its session: it sends aggregates and
 * asks for no new session, and we return no block ack. On hardware a receive ran at
 * 3.5 Mbit/s instead of 130 and was given up; every second frame was a repeat.
 *
 * What we do: count what only a sender with a session sends, and then send it the frame
 * that deletes the session. The peer asks anew, and the usual path agrees. Signs, by TID:
 * a block-ack request; sixteen frames inside an aggregate within a second; or sixty-four
 * repeated frames within a second, should a peer stop aggregating but go on repeating.
 * The frame is sent at most once a second and five times in a row for a TID; a session
 * that comes to stand clears the count.
 *
 * Troubleshooting. A slow receive with "frames under a session" not rising: read the line
 * "peer sending without a session". Signs seen but nothing sent: the frame found no window
 * of the peer on 44 (the count "not sent" rises). Sent five times with no new request:
 * the peer does not hear us, look at the route's acknowledgements instead. */
struct NanRxBaOrphan {
    static constexpr unsigned Aggregated = 16, Repeated = 64, MostTold = 5;
    static constexpr uint64_t SpanNs = 1000000000ull, AgainNs = 1000000000ull;
    struct Tid {
        uint64_t sinceNs = 0, toldNs = 0;
        uint16_t aggregated = 0, repeated = 0;
        uint8_t told = 0;
        bool due = false;
    } tid[8];
    uint64_t byRequest = 0, byAggregate = 0, byRepeats = 0, sent = 0, notSent = 0, gaveUp = 0;
    // A data frame of the peer for a TID with no session of ours.
    void data(unsigned t,bool aggregated,bool repeated,uint64_t nowNs) {
        if (t >= 8) return;
        auto &x = tid[t];
        if (!x.sinceNs || nowNs < x.sinceNs || nowNs-x.sinceNs > SpanNs) { x.sinceNs = nowNs; x.aggregated = x.repeated = 0; }
        if (x.due) return;
        if (aggregated && ++x.aggregated >= Aggregated) { x.due = true; ++byAggregate; }
        else if (repeated && ++x.repeated >= Repeated) { x.due = true; ++byRepeats; }
    }
    // A block-ack request of the peer for a TID with no session of ours.
    void request(unsigned t) {
        if (t >= 8 || tid[t].due) return;
        tid[t].due = true;
        ++byRequest;
    }
    // A session stands for the TID: the peer and we agree again.
    void held(unsigned t) { if (t < 8) tid[t] = {}; }
    // We removed our session for the TID ourselves (X begins or ends);
    // the peer is told at once, and as often as if it had been found sending.
    void removedByUs(unsigned t) { if (t < 8) { tid[t] = {}; tid[t].due = true; } }
    // Another peer, or none: what was counted was about the old one.
    void forget() { for (auto &x : tid) x = {}; }
    // A deleting frame is owed for the TID. The publication gate lets
    // such a frame out although no session stands: that there is none is what it says.
    bool owes(unsigned t) const { return t < 8 && tid[t].due; }
    // The TID whose deleting frame is due now, if any.
    bool wants(unsigned &t,uint64_t nowNs) const {
        for (unsigned i = 0; i < 8; ++i) {
            const auto &x = tid[i];
            if (!x.due || x.told >= MostTold || (x.toldNs && nowNs >= x.toldNs && nowNs-x.toldNs < AgainNs)) continue;
            t = i;
            return true;
        }
        return false;
    }
    // The outcome of the attempt to send it. Not sent: it stays due for the next service.
    void told(unsigned t,uint64_t nowNs,bool wasSent) {
        if (t >= 8) return;
        if (!wasSent) { ++notSent; return; }
        auto &x = tid[t];
        ++sent;
        x.toldNs = nowNs;
        x.due = false;
        x.sinceNs = 0;
        if (++x.told == MostTold) ++gaveUp;
    }
};
/* The last eight times the link's peer was given up for
 * another device. A word: ms since boot << 24 | tenths of a second the old peer had sent us
 * nothing (at most 0xffff) << 8 | bit 1, the old peer held a session | bit 0, the other
 * device's request for a session asked for the change (else its data frames did). */
struct NanPeerSwitchLog {
    uint64_t word[8]{}, count = 0;
    void note(uint64_t nowNs,uint64_t silentNs,bool heldSession,bool byRequest) {
        const uint64_t tenths = silentNs/100000000ull;
        word[count++%8] = (nowNs/1000000) << 24 | (tenths < 0xffff ? tenths : 0xffff) << 8 | (heldSession ? 2u : 0) | (byRequest ? 1u : 0);
    }
};
/* The ends 1, 5 and 7 (eight frames not acknowledged, eight kept, three steps back) are
 * not reached: an outcome moves the route's rate and nothing else (see nanRouteLadderEnd). */
enum NanRouteEnd : unsigned { NanRouteOn, NanRouteUnackedRun, NanRouteRefused, NanRouteFault, NanRouteRemoval,
    NanRouteKept, NanRouteBaNote, NanRouteSlow };
/* The route's named rates. HT, 20 MHz, one stream, long guard
 * interval: MCS 3 (26 Mbit/s), the rate the device chose itself on hardware, and
 * MCS 7 (65 Mbit/s), the top of the station's rate configuration. */
static constexpr unsigned NanRouteProof = 100;
constexpr unsigned nanRouteMcs(unsigned step) { return step ? 7 : 3; }
// The time on the air of a frame of that many octets before its checksum, in microseconds.
constexpr unsigned nanRouteAirUs(unsigned step,unsigned bytes) {
    return 36+4*((16+8*(bytes+4)+6+(step?260:104)-1)/(step?260:104));
}
// Whether a reported rate word is HT with the MCS named (modulation type in bits 8-10).
constexpr bool nanRouteRateSame(uint32_t reported,unsigned step) { return (reported&0x70f)==(0x200u|nanRouteMcs(step)); }
/* The rung above MCS 7 (see AwdlParts.hpp). The word is VHT
 * (modulation type 3), MCS 4, one stream (bit 4 clear), 80 MHz (width 2 in bits 11-13).
 * At 80 MHz a symbol of 4 us carries 234 subcarriers of 16-QAM at rate 3/4: 702 bits. */
static constexpr unsigned NanRouteVhtMcs = 4;
constexpr uint32_t nanRouteVhtWord() { return 0x300u | NanRouteVhtMcs | (2u << 11); }
constexpr bool nanRouteVhtSame(uint32_t reported) { return (reported & 0x3f1fu) == nanRouteVhtWord(); }
constexpr unsigned nanRouteVhtAirUs(unsigned bytes) { return 40+4*((16+8*(bytes+4)+6+702-1)/702); }
// The peer announces VHT and a first stream (its receive map's first two bits are not 3).
constexpr bool nanRouteVhtPeer(bool vht,unsigned rxMap) { return vht && (rxMap & 3) != 3; }
/* Levels above the rung (see AwdlParts.hpp). Level 0 is the rung
 * itself (MCS 4, one stream); 1 and 2 are MCS 7 and 9 with one stream, 3 and 4 the same with
 * two (bit 4 of the word). The peer's receive map has two bits a stream: 3 none, 2 up to
 * MCS 9, else up to MCS 7 or 8. `part` is the build's switch: 2 allows two streams. */
static constexpr unsigned NanRouteVhtLevels = 5;
constexpr unsigned nanRouteVhtLevelMcs(unsigned level) { return level == 0 ? 4 : (level == 1 || level == 3) ? 7 : 9; }
constexpr unsigned nanRouteVhtLevelStreams(unsigned level) { return level >= 3 ? 2 : 1; }
/* The time on the air of a frame at a level. At 80 MHz a symbol of
 * 4 us carries 234 subcarriers: 702 bits at MCS 4, 1,170 at MCS 7 and 1,560 at MCS 9, for
 * each stream. The preamble is 40 us, and 4 more for the second stream's training field. */
constexpr unsigned nanRouteVhtLevelBits(unsigned level) {
    return (nanRouteVhtLevelMcs(level) == 4 ? 702u : nanRouteVhtLevelMcs(level) == 7 ? 1170u : 1560u) * nanRouteVhtLevelStreams(level);
}
constexpr unsigned nanRouteVhtLevelAirUs(unsigned level,unsigned bytes) {
    return (nanRouteVhtLevelStreams(level) == 2 ? 44 : 40)+4*((16+8*(bytes+4)+6+nanRouteVhtLevelBits(level)-1)/nanRouteVhtLevelBits(level));
}
constexpr uint32_t nanRouteVhtLevelWord(unsigned level) {
    return 0x300u | nanRouteVhtLevelMcs(level) | (level >= 3 ? 0x10u : 0) | (2u << 11);
}
/* A VHT word in format v3 names an MCS we use (bits 4 to 0, at most 9); the word of a
 * level as the device of format v3 takes it. */
constexpr bool nanRouteWordValidV3(uint32_t w) { return (w & 0x700u) != 0x300u || (w & 0x1fu) <= 9; }
constexpr uint32_t nanRouteVhtLevelWordV3(unsigned level) { return rateV2toV3(0x300u | nanRouteVhtLevelMcs(level) | (level >= 3 ? 0x10u : 0) | (2u << 11)); }
constexpr bool nanRouteVhtLevelSame(uint32_t reported,unsigned level) { return (reported & 0x3f1fu) == nanRouteVhtLevelWord(level); }
constexpr bool nanRouteVhtLevelAllowed(unsigned part,unsigned rxMap,bool bothAntennas,unsigned level) {
    return level == 0 ? true : !part || level >= NanRouteVhtLevels ? false : level == 1 ? (rxMap & 3) != 3 : level == 2 ? (rxMap & 3) == 2 :
        part >= 2 && bothAntennas && (rxMap & 3) != 3 && (level == 3 ? (rxMap >> 2 & 3) != 3 : (rxMap & 3) == 2 && (rxMap >> 2 & 3) == 2);
}
// A new queue begins at the rung: the link at 80 MHz, the peer
// announces VHT, the rung not given up, and nothing proved yet.
constexpr bool nanRouteVhtStart(bool part,bool linkWide,bool peer,unsigned step,bool vht) {
    return part && linkWide && peer && step == 0 && !vht;
}
/* The outcome of a frame of the route, and the one ladder its rate moves on. One point needs care: an end the
 * driver makes itself when its flush is answered (status 0x8e, no try, no time: values the driver fills in, not a
 * report of the device) is no failure of the rate, however long the frame was with the device. On hardware,
 * counted as failures, those ends came twice every 512 TU and at beacons of the station, when the radio left 44
 * for about 19 ms, and took the rate to the bottom and the data beside the route (docs/FW-NAN-N4C-TEST.md).
 *
 * Outcomes. Acked: the device reports success. Failed: the device reports a retry limit, or an end with tries of
 * the data frame and no acknowledgement (tries of an RTS are not tries at the rate). Untried: never handed over, or
 * the device reports an end without a try. Unknown: the driver ended the frame from the answer to its flush and
 * the device reported nothing; whether it was on the air is not known. Only Acked and Failed say something of the
 * rate. The time a frame was with the device says nothing and is not asked.
 *
 * Positions, from the bottom: 0 HT MCS 3 and 1 HT MCS 7 at 20 MHz, 2 the VHT rung (MCS 4, 80 MHz), 3 and 4 MCS 7
 * and 9 with one stream, 5 and 6 the same with two. `allowed` has a bit a position the link and the peer take now.
 * A queue begins at MCS 7 with one stream, or the highest position allowed below it.
 *
 * The rate moves by the last 64 ends that say something of it, a window that slides. Up: the window is full, 62 of
 * it acknowledged, and the position was held for 64 such ends, doubled for each time the position above was
 * stepped down from (at most 64 times 64); a full window with 62 acknowledged clears the count of its position.
 * Down: 8 of the window failed, or two failed in a row. A move begins a new window. At the lowest position the
 * rate stays: nothing goes beside the route and nothing ends it.
 *
 * No progress. Unknown ends are not of the rate, but a rate that is dead gives nothing else (on hardware two streams
 * stopped being acknowledged and every end was Unknown). So four Unknown ends in a row, each with the radio still
 * hearing 44 while the frame was with the device, and no acknowledgement between, send one frame at the robust
 * position below: the top of one stream from two streams, the rung from a level of one stream, the position below
 * from the rung and from HT MCS 7. Acknowledged, the rate goes there. Any other end of it is taken as the radio or
 * the peer being away, and the rate stays. An Unknown end with the radio silent counts for nothing. */
enum NanTxOutcome : unsigned { NanTxAcked, NanTxFailed, NanTxUntried, NanTxUnknown, NanTxOutcomes };
// The bins of a time in microseconds; the last takes everything from the last edge on.
enum : unsigned { NanTimeBins=14 };
constexpr uint32_t NanTimeEdgesUs[NanTimeBins-1]={100,200,300,500,750,1000,1500,2000,3000,5000,10000,30000,100000};
constexpr unsigned nanTimeBin(uint64_t us) { unsigned i=0; while(i<NanTimeBins-1 && us>=NanTimeEdgesUs[i]) ++i; return i; }
struct NanTimes {
    uint64_t acked[NanTimeBins]{}, idleWaiting[NanTimeBins]{}, idleEmpty[NanTimeBins]{};
    uint64_t ackedCount=0, ackedUs=0, ackedAirUs=0, waitingCount=0, waitingUs=0, emptyCount=0, emptyUs=0, lastEndNs=0;
    bool waiting=false;
    // An end of a frame: `givenNs` 0 when the hand-over was not marked. `waitingNow`: a packet waits for the route.
    constexpr void ended(bool wasAcked,uint64_t givenNs,uint64_t nowNs,uint32_t airUs,bool waitingNow) {
        if(wasAcked && givenNs && nowNs>givenNs) {
            const uint64_t us=(nowNs-givenNs)/1000;
            ++acked[nanTimeBin(us)]; ++ackedCount; ackedUs+=us; ackedAirUs+=airUs;
        }
        lastEndNs=nowNs; waiting=waitingNow;
    }
    // The next hand-over: the time since the end before it, once.
    constexpr void given(uint64_t nowNs) {
        if(!lastEndNs || nowNs<lastEndNs) { lastEndNs=0; return; }
        const uint64_t us=(nowNs-lastEndNs)/1000;
        if(waiting) { ++idleWaiting[nanTimeBin(us)]; ++waitingCount; waitingUs+=us; }
        else { ++idleEmpty[nanTimeBin(us)]; ++emptyCount; emptyUs+=us; }
        lastEndNs=0;
    }
};
enum NanRouteMove : unsigned { NanMoveStay, NanMoveUp, NanMoveDown, NanMoveProbed, NanMoves };
// Where the flush that ended a frame came from: none, the owner's fence, a held frame, or the flush's answer alone.
// Reserve a distinct no-report code for an SCD reclaim gap.
enum NanTxFlush : unsigned { NanFlushNone, NanFlushFence, NanFlushHeld, NanFlushAnswer, NanSsnReclaim };
static constexpr unsigned NanRoutePositions = 7, NanRouteWindow = 64, NanRouteUpOf = 62, NanRouteDownOf = 8, NanRouteFailRun = 2,
    NanRouteStart = 3, NanRouteProbeRun = 4, NanRouteHoldShiftMost = 6;
// `reported`: the end came with a report of the device (not from the answer to a flush alone).
constexpr unsigned nanTxOutcome(bool acked,bool handedOver,bool reported,bool retryLimit,unsigned dataTries) {
    return acked ? NanTxAcked : !handedOver ? NanTxUntried : !reported ? NanTxUnknown : (retryLimit || dataTries) ? NanTxFailed : NanTxUntried;
}
// What becomes of the packets of a frame, decided from the same outcome as the rate: they are done with it when
// it was acknowledged or the device gave it up at its retry limit, and else they go back to the head of the queue
// and leave again on the route. After Unknown, or Failed by our own flush, the peer may have the packets already.
// The device numbers the frames on the air, so the copy has a new sequence number and is no duplicate to the
// peer's receiver; the layers above drop it. Such frames are counted (nanRouteAgain).
constexpr bool nanTxAgain(unsigned outcome,bool retryLimit) { return outcome != NanTxAcked && !(outcome == NanTxFailed && retryLimit); }
constexpr unsigned nanRoutePos(unsigned step,bool vht,unsigned level) { return !step ? 0 : !vht ? 1 : 2+(level < NanRouteVhtLevels ? level : 0); }
constexpr unsigned nanRoutePosStep(unsigned pos) { return pos ? 1 : 0; }
constexpr bool nanRoutePosVht(unsigned pos) { return pos >= 2; }
constexpr unsigned nanRoutePosLevel(unsigned pos) { return pos >= 2 ? pos-2 : 0; }
constexpr unsigned nanRoutePosStreams(unsigned pos) { return pos >= 5 ? 2 : 1; }
// The positions allowed: the two of HT always, the rung with a wide link and a VHT peer, a level by nanRouteVhtLevelAllowed().
constexpr unsigned nanRouteAllowed(bool vhtPart,unsigned upPart,bool linkWide,bool peerVht,unsigned rxMap,bool bothAntennas) {
    return 3u | (vhtPart && linkWide && peerVht ? 4u |
        (nanRouteVhtLevelAllowed(upPart,rxMap,bothAntennas,1) ? 8u : 0) | (nanRouteVhtLevelAllowed(upPart,rxMap,bothAntennas,2) ? 16u : 0) |
        (nanRouteVhtLevelAllowed(upPart,rxMap,bothAntennas,3) ? 32u : 0) | (nanRouteVhtLevelAllowed(upPart,rxMap,bothAntennas,4) ? 64u : 0) : 0);
}
constexpr unsigned nanRouteBelow(unsigned allowed,unsigned pos) {
    return !pos ? NanRoutePositions : (allowed >> (pos-1) & 1) ? pos-1 : nanRouteBelow(allowed,pos-1);
}
constexpr unsigned nanRouteAbove(unsigned allowed,unsigned pos) {
    return pos+1 >= NanRoutePositions ? NanRoutePositions : (allowed >> (pos+1) & 1) ? pos+1 : nanRouteAbove(allowed,pos+1);
}
// Where a queue begins, and the robust position a frame is tried at when a position makes no progress.
constexpr unsigned nanRouteStartPos(unsigned allowed) { return (allowed >> NanRouteStart & 1) ? NanRouteStart : nanRouteBelow(allowed,NanRouteStart); }
constexpr unsigned nanRouteRobust(unsigned allowed,unsigned pos) { return nanRouteBelow(allowed,pos >= 5 ? 5 : pos >= 3 ? 3 : pos); }
constexpr unsigned nanRouteHoldNeed(unsigned downs) { return NanRouteWindow << (downs < NanRouteHoldShiftMost ? downs : NanRouteHoldShiftMost); }
constexpr unsigned nanRouteBits(uint64_t v) { return v ? 1+nanRouteBits(v & (v-1)) : 0; }
struct NanRouteLadder {
    uint8_t pos = 0, downs[NanRoutePositions] = {};
    uint8_t n = 0, failRun = 0, unknownRun = 0;
    uint8_t probe = NanRoutePositions; // the position the next frame is tried at, when one is due
    uint32_t held = 0; // ends that say something of the rate, since the position was taken
    uint64_t window = 0; // the last n of them, newest in bit 0, a set bit failed
    void fresh() { n = failRun = unknownRun = 0; probe = NanRoutePositions; held = 0; window = 0; }
    unsigned failed() const { return nanRouteBits(window); }
};
/* The end of a frame given at l.pos. `hearing`: the radio heard 44 while the frame was with the device. `quiet`:
 * no absence of the radio we know of is due (nanAbsence). Returns the move. */
inline unsigned nanRouteLadderEnd(NanRouteLadder &l,unsigned outcome,unsigned allowed,bool hearing = false,bool quiet = true) {
    if (outcome == NanTxAcked || outcome == NanTxFailed) {
        const bool failed = outcome == NanTxFailed;
        l.window = l.window << 1 | (failed ? 1 : 0);
        if (l.n < NanRouteWindow) ++l.n;
        if (l.held < 0xffffffffu) ++l.held;
        l.unknownRun = 0;
        l.probe = NanRoutePositions;
        if (!failed) {
            l.failRun = 0;
            if (l.n < NanRouteWindow || NanRouteWindow-l.failed() < NanRouteUpOf) return NanMoveStay;
            l.downs[l.pos] = 0;
            const unsigned up = nanRouteAbove(allowed,l.pos);
            if (up >= NanRoutePositions || l.held < nanRouteHoldNeed(l.downs[up])) return NanMoveStay;
            l.pos = uint8_t(up);
            l.fresh();
            return NanMoveUp;
        }
        if (l.failRun < 0xff) ++l.failRun;
        if (l.failRun < NanRouteFailRun && l.failed() < NanRouteDownOf) return NanMoveStay;
        const unsigned down = nanRouteBelow(allowed,l.pos);
        if (down >= NanRoutePositions) { l.failRun = 0; return NanMoveStay; }
        if (l.downs[l.pos] < 0xff) ++l.downs[l.pos];
        l.pos = uint8_t(down);
        l.fresh();
        return NanMoveDown;
    }
    if (outcome != NanTxUnknown || !hearing) return NanMoveStay;
    if (l.unknownRun < 0xff) ++l.unknownRun;
    if (l.unknownRun >= NanRouteProbeRun && quiet && l.probe >= NanRoutePositions) l.probe = uint8_t(nanRouteRobust(allowed,l.pos));
    return NanMoveStay;
}
/* The ends of the frames of one unit, for the ladder. A flush takes back every
 * frame of a train that is still out, and each ends without a report. For one frame at a time, four such ends in
 * a row mean four frames given one after the other that made no progress; a train of four or more gives them at
 * once, and one held train sent the rate to a robust one (on hardware 81 times in two transfers). The ladder
 * therefore hears of a unit's ends without a report once. Returns the outcome the ladder is told: the outcome
 * itself, or NanTxOutcomes (which moves nothing and counts nothing) for a further such end of the unit.
 * `unitHadUnknown` is the unit's; the caller clears it when the unit ends. Ends with a report are told each. */
constexpr unsigned nanRouteUnitOutcome(bool &unitHadUnknown,unsigned outcome) {
    if (outcome != NanTxUnknown) return outcome;
    if (unitHadUnknown) return NanTxOutcomes;
    unitHadUnknown = true;
    return outcome;
}
/* The end of the frame that was tried at the robust position `at`. Acknowledged: the rate goes there, and the
 * position left counts one step down. Any other end: the rate stays and the count of Unknown ends begins anew. */
inline unsigned nanRouteProbeEnd(NanRouteLadder &l,unsigned outcome,unsigned at) {
    l.probe = NanRoutePositions;
    l.unknownRun = 0;
    if (outcome != NanTxAcked || at >= l.pos) return NanMoveStay;
    if (l.downs[l.pos] < 0xff) ++l.downs[l.pos];
    l.pos = uint8_t(at);
    l.fresh();
    return NanMoveProbed;
}
/* The two absences of the radio from 44 we know of: a discovery window of NAN every 512 TU, whose end the device
 * notes, and the beacon of the station. For the record, the time from the hand-over of a frame to the next of
 * each, counted on from the last one seen (0xffffffff: none seen). A hand-over up to NanAbsenceLeadUs before one
 * lies in that absence. */
static constexpr uint64_t NanWindowPeriodUs = 512ull*1024, NanAbsenceLeadUs = 30000;
constexpr uint32_t nanUsToNext(uint64_t nowUs,uint64_t lastUs,uint64_t periodUs) {
    return !lastUs || !periodUs || nowUs < lastUs ? 0xffffffffu : uint32_t(periodUs-(nowUs-lastUs)%periodUs);
}
enum NanAbsence : unsigned { NanAbsenceNone, NanAbsenceWindow, NanAbsenceBeacon, NanAbsenceBoth, NanAbsences };
/* The radio stays away for about 20 ms around a beacon it listens to, so a hand-over up
 * to NanAbsenceLagUs after the beacon's time lies in that absence too (on hardware 807 such ends were counted
 * as "neither"; in the capture they sit on the beacon's grid). */
static constexpr uint64_t NanAbsenceLagUs = 20000;
constexpr unsigned nanAbsence(uint32_t toWindowEndUs,uint32_t toBeaconUs,uint64_t beaconPeriodUs = 0) {
    return (toWindowEndUs <= NanAbsenceLeadUs ? 1u : 0) |
        (toBeaconUs <= NanAbsenceLeadUs || (beaconPeriodUs > NanAbsenceLagUs && toBeaconUs != 0xffffffffu && toBeaconUs >= beaconPeriodUs-NanAbsenceLagUs) ? 2u : 0);
}
/* Two records by time, read by tools/be200_arm.py. Nothing reads them in the driver.
 * The role: one entry for each change of what our sync frames leave as (the mode, the followed master's distance
 * from its root, the root's metric as that master names it, the family's own metric). Two words an entry: the ms
 * since boot in bits 0 to 39, the mode in 40 to 47, the distance in 48 to 55; the two metrics. */
struct NanRoleLog {
    static constexpr unsigned Entries = 32, Words = 2;
    uint64_t w[Entries*Words] = {}, count = 0, key[2] = {~0ull,~0ull}; // count follows w: both are published as one
    static constexpr uint64_t word0(uint64_t ms,unsigned mode,unsigned distance) {
        return (ms & 0xffffffffffull) | uint64_t(mode & 0xff) << 40 | uint64_t(distance > 255 ? 255 : distance) << 48;
    }
    bool note(uint64_t ms,unsigned mode,unsigned distance,uint32_t rootMetric,uint32_t selfMetric) {
        const uint64_t k0 = word0(0,mode,distance), k1 = rootMetric | uint64_t(selfMetric) << 32;
        if (k0 == key[0] && k1 == key[1]) return false;
        key[0] = k0; key[1] = k1;
        uint64_t *e = w+(count++ % Entries)*Words;
        e[0] = word0(ms,mode,distance); e[1] = k1;
        return true;
    }
};
/* What the stack handed us for single devices, by protocol, against what left: one entry for each run of TCP and
 * of UDP packets (a run ends after NanFlowQuietMs without one). On hardware three exchanges over TCP
 * were not followed by the UDP stream that carries the files, and the capture could not say whether the Mac sent
 * none or the driver kept it. Seven words an entry: the ms since boot of the first packet in bits 0 to 39, the
 * class (1 TCP, 2 UDP) in 40 to 47, what became of the first packet in 48 to 55 (0 taken, else 1 + the reason
 * it was dropped for, 0xff unknown); its octets in bits 0 to 15, then the packets handed, taken and dropped of
 * the run, 16 bits each, held at 0xffff; the route's frames sent at the first packet in bits 0 to 31 and those
 * sent since, up to NanFlowQuietMs after the last packet, in 32 to 63; the same of the route's frames
 * acknowledged; the ms from the first packet to the last; the same two words of all data frames. */
static constexpr uint64_t NanFlowQuietMs = 5000;
constexpr unsigned nanFlowClass(const uint8_t *f,unsigned have) {
    if (have < 14 || (f[0] & 1)) return 0;
    unsigned at = 0;
    if (f[12] == 0x86 && f[13] == 0xdd) at = 14;
    else for (unsigned i = 14; i+2 <= have && i < 44 && !at; ++i) if (f[i] == 0x86 && f[i+1] == 0xdd) at = i+2;
    if (!at || at+40 > have || f[at] >> 4 != 6) return 0;
    return f[at+6] == 6 ? 1u : f[at+6] == 17 ? 2u : 0u;
}
struct NanFlowLog {
    static constexpr unsigned Entries = 32, Words = 7;
    uint64_t w[Entries*Words] = {}, count = 0, lastMs[2] = {}; // count follows w: both are published as one
    int open[2] = {-1,-1};
    static constexpr uint64_t add16(uint64_t word,unsigned shift) { return ((word >> shift) & 0xffff) == 0xffff ? word : word+(1ull << shift); }
    static constexpr uint64_t since(uint64_t word,uint64_t now) { return (word & 0xffffffffull) | ((now-(word & 0xffffffffull)) & 0xffffffffull) << 32; }
    void left(uint64_t ms,uint64_t routeSent,uint64_t routeAcked,uint64_t sent,uint64_t acked) {
        for (unsigned c = 0; c < 2; ++c) {
            const int at = open[c];
            if (at < 0 || at >= int(Entries) || ms < lastMs[c] || ms-lastMs[c] > NanFlowQuietMs) continue;
            uint64_t *e = w+unsigned(at)*Words;
            e[2] = since(e[2],routeSent); e[3] = since(e[3],routeAcked); e[5] = since(e[5],sent); e[6] = since(e[6],acked);
        }
    }
    void handed(unsigned cls,uint64_t ms,unsigned octets,unsigned outcome,uint64_t routeSent,uint64_t routeAcked,uint64_t sent,uint64_t acked) {
        if (cls < 1 || cls > 2) return;
        const unsigned c = cls-1;
        if (open[c] < 0 || ms < lastMs[c] || ms-lastMs[c] > NanFlowQuietMs) {
            open[c] = int(count++ % Entries);
            if (open[c^1] == open[c]) open[c^1] = -1; // the other class's run was the oldest entry
            uint64_t *e = w+unsigned(open[c])*Words;
            e[0] = (ms & 0xffffffffffull) | uint64_t(cls) << 40 | uint64_t(outcome & 0xff) << 48;
            e[1] = octets > 0xffff ? 0xffff : octets;
            e[2] = routeSent & 0xffffffffull; e[3] = routeAcked & 0xffffffffull; e[4] = 0;
            e[5] = sent & 0xffffffffull; e[6] = acked & 0xffffffffull;
        }
        uint64_t *e = w+unsigned(open[c])*Words;
        e[1] = add16(add16(e[1],16),outcome ? 48 : 32);
        e[4] = ms-(e[0] & 0xffffffffffull);
        lastMs[c] = ms;
        left(ms,routeSent,routeAcked,sent,acked);
    }
};
/* The A-MSDUs of the route by size, with the same outcomes. Classes: 0 single packets, 1 the body of two full
 * packets, 2 a wide one, 3 a tall one. A class is closed when 8 of its last 64 ends that say something failed
 * while it stood open, which is a failure that comes with the length (a rate that fails fails the short frames
 * too, and the ladder moves). It opens again after 256 acknowledged frames of the route, doubled for each time it
 * was closed (at most 16 times 256). A step down of the rate clears the windows: that failure was the rate's.
 * There is no rest by the clock and no end. */
static constexpr unsigned NanSizeClasses = 4, NanSizeProof = 256, NanSizeShiftMost = 4;
struct NanRouteSize {
    uint8_t cap = NanSizeClasses-1, n[NanSizeClasses] = {}, closed[NanSizeClasses] = {};
    uint32_t ackedSince = 0;
    uint64_t window[NanSizeClasses] = {};
    uint64_t closes = 0, opens = 0;
    bool open(unsigned c) const { return c <= cap; }
    void rateMoved() { for (unsigned i = 0; i < NanSizeClasses; ++i) { window[i] = 0; n[i] = 0; } }
    // The end of a frame of class c (0 for a single packet). Returns true when the class was closed by it.
    bool end(unsigned c,unsigned outcome) {
        if (outcome == NanTxAcked && cap+1 < NanSizeClasses && ++ackedSince >= (NanSizeProof << (closed[cap+1] < NanSizeShiftMost ? closed[cap+1] : NanSizeShiftMost))) {
            ++cap; ++opens; ackedSince = 0; window[cap] = 0; n[cap] = 0;
        }
        if (!c || c >= NanSizeClasses || (outcome != NanTxAcked && outcome != NanTxFailed)) return false;
        window[c] = window[c] << 1 | (outcome == NanTxFailed ? 1 : 0);
        if (n[c] < NanRouteWindow) ++n[c];
        if (outcome == NanTxAcked) { if (n[c] == NanRouteWindow && !window[c]) closed[c] = 0; return false; }
        if (c > cap || nanRouteBits(window[c]) < NanRouteDownOf) return false;
        cap = uint8_t(c-1);
        if (closed[c] < 0xff) ++closed[c];
        ++closes; ackedSince = 0;
        for (unsigned i = c; i < NanSizeClasses; ++i) { window[i] = 0; n[i] = 0; }
        return true;
    }
};
/* The record of the route's ends that were not acknowledged: the last NanBadEnds of them, seven words each, and the
 * frame at the device now (the same words, the outcome not yet there), which a fault of the device leaves
 * standing. Word 0: the word asked, and the word reported << 32. Word 1: status (8 bits), tries of the data frame
 * << 8, RTS tries << 16, flush origin << 24, outcome << 28, position asked << 32, position after << 36, the move
 * << 40, queue << 44, antennas << 52, MIMO allowed << 60, the radio heard 44 while the frame was with the device
 * << 61, the frame was one tried at the robust position << 62, set << 63. Word 2: octets, sequence as the driver
 * wrote it << 16 (the device numbers the frames on the air itself), time on the air reported in us << 32. Word 3:
 * us with the device, and us of one try at the word asked << 32. Word 4: when it ended, ns since boot. Word 5:
 * the signal of the last frame heard on each chain, A and B << 8 (-dBm, 0 none), its age in ms << 16 (capped),
 * and the count of this record << 32. Word 6: us from the hand-over to the next end of a discovery window, and to
 * the next beacon of the station << 32 (nanUsToNext). For the frame at the device words 3 and 4 are when it was
 * handed over and when it was built (ns since boot), and word 1 is zero once it has ended. */
static constexpr unsigned NanBadEnds = 12, NanBadWords = 7;
constexpr uint64_t nanBadWord1(unsigned status,unsigned tries,unsigned rts,unsigned flush,unsigned outcome,unsigned asked,unsigned after,
                               unsigned move,unsigned queue,unsigned antennas,bool mimo,bool hearing = false,bool probe = false) {
    return uint64_t(status&0xff) | uint64_t(tries > 0xff ? 0xff : tries) << 8 | uint64_t(rts > 0xff ? 0xff : rts) << 16 | uint64_t(flush&15) << 24 |
        uint64_t(outcome&15) << 28 | uint64_t(asked&15) << 32 | uint64_t(after&15) << 36 | uint64_t(move&15) << 40 | uint64_t(queue&0xff) << 44 |
        uint64_t(antennas&0xff) << 52 | uint64_t(mimo) << 60 | uint64_t(hearing) << 61 | uint64_t(probe) << 62 | 1ull << 63;
}
/* What the chains heard when a frame with two streams was not acknowledged: both within a second, only A, only B,
 * or nothing heard in that second. Only a receive chain is seen here; the device says nothing of its transmit chains. */
enum NanChains : unsigned { NanChainsBoth, NanChainsOnlyA, NanChainsOnlyB, NanChainsUnheard, NanChainsKinds };
constexpr unsigned nanChains(unsigned a,unsigned b,uint64_t ageNs) {
    return ageNs >= 1000000000ull || (!a && !b) ? NanChainsUnheard : a && b ? NanChainsBoth : a ? NanChainsOnlyA : NanChainsOnlyB;
}
/* What stood when a flush of the transmit path was asked for. Bits
 * 0-3 the 802.11 state, 4 station there, 5 MAC there, 6 NAN running, 7 link up, 8 peer added,
 * 9-10 the caller (1 leaving the run state, 2 removing the station, 3 the older flush),
 * 11 management queue there, 12-23 time since the station was added and 24-35 since the
 * flush before, both in 0.1 s and capped, 36-39 data queues, 40 not sent, 41 set always. */
constexpr uint64_t nanFlushState(unsigned caller,unsigned state,bool station,bool mac,bool nan,bool link,bool peer,
                                 bool management,uint64_t sinceAddNs,uint64_t sincePreviousNs,unsigned queues,bool skipped) {
    return uint64_t(state&15) | (station?16u:0) | (mac?32u:0) | (nan?64u:0) | (link?128u:0) | (peer?256u:0) | ((caller&3)<<9) |
        (management?0x800u:0) | ((sinceAddNs/100000000ull>4095?4095:sinceAddNs/100000000ull)<<12) |
        ((sincePreviousNs/100000000ull>4095?4095:sincePreviousNs/100000000ull)<<24) | (uint64_t(queues>15?15:queues)<<36) |
        (skipped?1ull<<40:0) | 1ull<<41;
}
/* A flush names a station; one of the access point's is sent only while that station and a queue of it stand. */
constexpr bool nanFlushSent(bool accessPoint,bool station,bool management,unsigned queues) {
    return !accessPoint || (station && (management || queues));
}
/* What becomes of a scan request. A session is live while the arm is
 * and an AWDL frame addressed to us arrived a short time ago.
 * That time is 30 s, so the pause between two photos is covered too.
 * After the limit a scan passes in a quiet second, and at twice the limit in any case. */
enum NanScanChoice : uint8_t { NanScanFree, NanScanHold, NanScanPass };
constexpr uint64_t NanSessionIdleNs = 30000000000ULL, NanScanQuietNs = 1000000000ULL;
constexpr NanScanChoice nanScanChoice(bool live, uint64_t now, uint64_t lastToUs, uint64_t heldSince, uint64_t limitNs)
{
    return !live || !lastToUs || now - lastToUs > NanSessionIdleNs ? NanScanFree :
        heldSince && now - heldSince > limitNs && (now - lastToUs > NanScanQuietNs || now - heldSince > 2 * limitNs) ?
        NanScanPass : NanScanHold;
}
/* The state of the open frame at such an end, one bit each. */
constexpr uint64_t nanTripFence(bool pending, bool requested, bool answered, bool matched, bool recovering,
                                bool heldFlush, bool doorbell, bool transportReply, bool atDevice, bool unproved,
                                bool flushInFlight, unsigned session) {
    return uint64_t(pending) | uint64_t(requested) << 1 | uint64_t(answered) << 2 | uint64_t(matched) << 3 |
        uint64_t(recovering) << 4 | uint64_t(heldFlush) << 5 | uint64_t(doorbell) << 6 | uint64_t(transportReply) << 7 |
        uint64_t(atDevice) << 8 | uint64_t(unproved) << 9 | uint64_t(flushInFlight) << 10 | uint64_t(session & 3) << 12;
}
/* The start is asked for when the station reaches the run state and
 * is tried from the receive path: first after a pause that lets the key handshake finish, then
 * every two seconds while it is still wanted, a bounded number of times per association. */
constexpr uint64_t NanFirstTryNs=3000000000ull, NanRetryNs=2000000000ull;
constexpr unsigned NanTryLimit=8;
inline bool nanTryNow(bool wanted,unsigned state,uint64_t queued,uint64_t nowNs,uint64_t nextNs) {
    return wanted && state==0 && queued<NanTryLimit && nowNs>=nextNs;
}
enum NanState : uint8_t { NanIdle, NanStarting, NanRunning, NanFailed, NanStopping, NanUnsupported };
enum NanStep : unsigned { NanStepBroadcast=1, NanStepManagement, NanStepQueue, NanStepConfig, NanStepCount=NanStepConfig };
/* The bytes are those our
 * own Linux session recorded with the station on 5 GHz and NAN on a 2.4 GHz channel of its
 * own, with our ids, our addresses and the build's channel. All little endian. */
enum : unsigned { NanScheduleCommand=0x13, NanPeerCommand=0x14, NanScheduleVersion=2, NanPeerVersion=1,
    // Use the free second MAC for the second
    // filter port. Both link commands and MAC removal use the same id.
    NanMcastPort=1,
    McastFilterBytes=24,
    NanMac=NanMcastPort,
    NanScheduleBytes=96, NanPeerBytes=48, NanLink=2, NanContext=1, NanContexts=3,
    NanPeerDataStation=10, NanPeerManagementStation=11, NanDataStation=12, NanDataTid=0,
    StationNanPeerManagement=3, StationNanPeerData=4, StationNanData=7, MacNan=9, NanChannel=KGP_BE200_NAN_CHANNEL, // the channel at the start; nanChannel() is the one in use
    NanSlots=KGP_BE200_NAN_SLOTS, NanAttributeBytes=22 };
// The link's channel, chosen while the driver runs (AwdlLink.hpp).
inline unsigned nanChannel() { return awdl_link::wire(); } // the firmware's side: where the radio is
enum NanLinkState : uint8_t { NanLinkIdle, NanLinkStarting, NanLinkUp, NanLinkFailed };
enum NanLinkStep : unsigned { NanLinkContext=1, NanLinkMac, NanLinkAdd, NanLinkActive, NanLinkSchedule, NanLinkMacData,
    NanLinkDataStation, NanLinkDataQueue, NanLinkStepCount=NanLinkDataQueue };
enum NanPeerState : uint8_t { NanPeerNone, NanPeerKnown, NanPeerAdding, NanPeerAdded, NanPeerFailed };
/* The peer's ten commands: its management station three times (the third authorised), its
 * schedule, then its data station three times, each followed by its rates. */
constexpr unsigned NanPeerStepCount=10, NanPeerStepSchedule=4;
constexpr bool nanPeerStepManagement(unsigned s) { return s>=1 && s<=3; }
constexpr bool nanPeerStepData(unsigned s) { return s==5 || s==7 || s==9; }
constexpr bool nanPeerStepRates(unsigned s) { return s==6 || s==8 || s==10; }
constexpr bool nanPeerStepProtected(unsigned s) { return s<3 || (s>=5 && s<9); }
/* The data address: as the management address, another bit changed. */
inline void nanDataAddress(const uint8_t *own,uint8_t *out) { copy(out,own,6);out[0]=uint8_t((out[0]|2)^8); }
/* An address the link can carry as its data address: set, of one
 * device, and not the station's own. */
inline bool nanOwnUsable(const uint8_t *vif,const uint8_t *station) {
    static constexpr uint8_t none[6]={};
    return vif && station && !(vif[0]&1) && !peerSame(vif,none,6) && !peerSame(vif,station,6);
}
/* A frame of an AWDL device to our data address: the device to learn as the peer. */
/* The shape of a frame whose sender may be declared
 * the peer. An action frame of the AWDL vendor type, or a data frame that begins with the
 * AWDL protocol header, directly or behind a header with a length. Never between
 * distribution systems, fragmented, protected, or from a group or empty address. */
inline bool nanAwdlShape(const uint8_t *f,size_t n) {
    static constexpr uint8_t none[6]={},vendor[5]={0x7f,0,0x17,0xf2,8},awdl[8]={0xaa,0xaa,3,0,0x17,0xf2,8,0},length[6]={0xaa,0xaa,3,0,0,0};
    if(!f || n<40 || !peerSame(f+16,AwdlBssid,6) || (f[1]&0xc7) || (f[10]&1) || peerSame(f+10,none,6) || (f[22]&15)) return false;
    if(f[0]==0xd0) return peerSame(f+24,vendor,5) && f[29]==0x10 && (f[30]==0 || f[30]==3) && !f[31];
    const size_t h=f[0]==0x88?26:f[0]==0x08?24:0;
    if(!h || n<h+8) return false;
    return peerSame(f+h,awdl,8) || (n>=h+16 && peerSame(f+h,length,6) && peerSame(f+h+8,awdl,8));
}
inline bool nanAwdlToUs(const uint8_t *f,size_t n,const uint8_t *data) {
    return f && data && n>=24 && (f[0]==0xd0 || f[0]==0x08 || f[0]==0x88) && !(f[1]&3) && peerSame(f+16,AwdlBssid,6) &&
        peerSame(f+4,data,6) && !(f[10]&1) && !peerSame(f+10,data,6);
}
/* The AWDL senders heard in the running ten seconds, at
 * most eight. A phone with its share sheet open sends several AWDL frames a second; an idle
 * device one every few seconds. The sender that reaches the threshold inside one window is
 * the one to declare. Addresses stay in this table, in memory. */
/* The threshold is a build value, 32 unless a build names another.
 * On hardware a phone joined to the access point named 44 in one slot of sixteen and
 * stayed under 32 frames in ten seconds for minutes: no peer was declared and 263 of our
 * frames stayed at the device. In the same trial 8,408 frames were addressed to us and none
 * of them came from the declared peer: the link needs a declared peer to send at all, not the
 * peer the system then talks to. With 1 the first AWDL sender heard is declared. */
/* The first step of a data path of the peer's own. After the peer's
 * ten commands a queue is asked for on its data station, TID 0. Nothing is sent on it yet;
 * the step tells whether the device gives such a queue. Removed before the station. */
struct NanSenders {
    static constexpr unsigned Slots=8, Threshold=KGP_BE200_NAN_PEER_FRAMES;
    static constexpr uint64_t WindowNs=10000000000ull;
    uint8_t address[Slots][6]={};
    uint16_t count[Slots]={};
    uint64_t start=0;
    /* True once, when this sender's count in the window reaches the threshold. */
    bool note(const uint8_t *sender,uint64_t now) {
        if(!sender || (sender[0]&1)) return false;
        if(!start || now<start || now-start>WindowNs) { *this={};start=now?now:1; }
        unsigned free=Slots;
        for(unsigned i=0;i<Slots;++i) {
            if(count[i] && peerSame(address[i],sender,6)) return ++count[i]==Threshold;
            if(!count[i] && free==Slots) free=i;
        }
        if(free==Slots) return false;
        copy(address[free],sender,6);count[free]=1;
        return Threshold==1;
    }
};
/* A NAN channel entry: the operating class, the channel's bit in it, no primary-channel bitmap.
 * 2.4 GHz is class 81 (channels 1 to 13). On 5 GHz, class 115 holds 36
 * to 48 and class 124 holds 149 to 161, 20 MHz each, in steps of four channels. */
constexpr bool nanBand5(unsigned channel) { return channel>14; }
constexpr uint8_t nanOperatingClass(unsigned channel) { return channel<=14?81:channel<=48?115:124; }
constexpr uint16_t nanChannelBit(unsigned channel) {
    return uint16_t(1u<<(channel<=14?channel-1:channel<=48?(channel-36)/4:(channel-149)/4));
}
inline void nanChannelEntry(uint8_t *out,unsigned channel) {
    fill(out,6);out[0]=nanOperatingClass(channel);store16(out+1,nanChannelBit(channel));
}
/* Why the NAN link's 80 MHz is withheld, and the time after the
 * wide link came up within which a leaving station is laid to the width.
 * Withheld for a time (NanWideHold below), not for the boot. */
enum NanWideOff : uint8_t { NanWideOn, NanWideChannel, NanWideContextRefused, NanWideStepRefused, NanWideFault, NanWideStationLeft };
constexpr uint64_t NanWideStationNs = 60000000000ull;
constexpr bool nanWideAsk(bool part,unsigned off,bool channelAllows) { return part && !off && channelAllows; }
constexpr bool nanWideStationLeft(bool wide,uint64_t sinceNs,uint64_t nowNs) { return wide && nowNs-sinceNs < NanWideStationNs; }
/* Why the NAN link is not asked for 80 MHz right now, and for how long.
 *
 * Intent: 80 MHz is withheld after evidence that the wide link does harm (the device
 * refused it, the device failed with it, or the access point's station keeps leaving
 * right after it came up). The evidence can be wrong, so nothing is withheld for good:
 * a hold runs out, and the next start of the link asks for 80 MHz again. A hold that
 * trips again doubles, from 2 minutes up to 16.
 *
 * One early leave of the station is not evidence. The system itself leaves and joins
 * again when the user logs in, about 20 s after the first join. Only a second wide link
 * in a row that loses the station within a minute begins a hold.
 *
 * The channel not allowing 80 MHz is no hold at all: it is asked at every start.
 *
 * Troubleshooting: AirDrop receives three to ten times slower than usual and the reader
 * says "NAN link on 44: 20 MHz ... HELD OFF". The remaining time and the cause are on
 * that line. The link is not rebuilt when the hold runs out; it comes up wide at its
 * next start (the station joining again, or Wi-Fi off and on). If the hold returns
 * every time, the cause on the line is real and worth a look. */
struct NanWideHold {
    static constexpr uint64_t FirstNs = 120000000000ull;  // the first hold
    static constexpr uint64_t StableNs = 600000000000ull; // a wide link this old clears the doubling
    static constexpr unsigned MaxLevel = 3;               // 2, 4, 8, 16 minutes
    uint8_t cause = NanWideOn;  // NanWideOff while a hold runs
    uint8_t level = 0;          // doublings the next hold gets
    bool earlyLeave = false;    // the wide link before this one lost the station within a minute
    uint64_t untilNs = 0;
    uint64_t begun = 0, ranOut = 0, forgiven = 0, channelRefused = 0;

    void trip(NanWideOff why,uint64_t nowNs) {
        cause = why;
        untilNs = nowNs + (FirstNs << level);
        if (level < MaxLevel) ++level;
        earlyLeave = false;
        ++begun;
    }
    /* At a start of the link: whether 80 MHz is asked for. A hold that has run out ends here. */
    bool ask(bool part,bool channelAllows,uint64_t nowNs) {
        if (cause && nowNs >= untilNs) { cause = NanWideOn; untilNs = 0; ++ranOut; }
        if (part && !cause && !channelAllows) ++channelRefused;
        return part && !cause && channelAllows;
    }
    /* A wide link that stood long enough is evidence for the width. */
    void stood(uint64_t sinceNs,uint64_t nowNs) {
        if (nowNs-sinceNs >= NanWideStationNs) earlyLeave = false;
        if (nowNs-sinceNs >= StableNs) level = 0;
    }
    /* A wide link went because the station left, with the device alive. */
    void stationLeft(uint64_t sinceNs,uint64_t nowNs) {
        stood(sinceNs,nowNs);
        if (!nanWideStationLeft(true,sinceNs,nowNs)) return;
        if (earlyLeave) trip(NanWideStationLeft,nowNs);
        else { earlyLeave = true; ++forgiven; }
    }
    /* A wide link went with a failed device. */
    void fault(uint64_t sinceNs,uint64_t nowNs) {
        stood(sinceNs,nowNs);
        trip(NanWideFault,nowNs);
    }
    uint64_t leftNs(uint64_t nowNs) const { return cause && untilNs > nowNs ? untilNs-nowNs : 0; }
};
/* The link on 44 opens only while the station is on 36, 40 or 48, as every use of 44 so far. */
/* On 149 it opens beside every other 5 GHz channel of the station, and without a station:
 * the profile releases 149 by itself there (Profile::linkChannel chose it for that). */
constexpr bool nanChannelAllowed(unsigned link,unsigned station) {
    return link==44 ? station==36 || station==40 || station==48 :
           link==149 ? !station || awdl_link::beside(149,station) : true;
}
/* A frame of an AWDL device: an action or data frame whose third address is the AWDL BSSID.
 * 1 action, 2 data, else 0. Counted only; nothing follows from it in this stage. */
inline unsigned nanAwdlFrame(const uint8_t *f,size_t n) {
    if(!f || n<24 || !peerSame(f+16,AwdlBssid,6)) return 0;
    return f[0]==0xd0?1:(f[0]==0x08 || f[0]==0x88)?2:0;
}
/* With the flag for all data frames (KGP_BE200_NAN_MAC_GROUP 2) the
 * device gives us the data frames of every device on the link's channel. What a data frame is
 * to us, by its header alone: addressed to one of `owns` addresses of ours (an address of six
 * zero octets is none); a group frame with the AWDL BSSID; a group frame of the station's
 * network (`bssid` as sender or third address; null: no network); or another's. Frames that
 * are no data frames, and frames too short to say, are kept. */
enum NanData : unsigned { NanDataKeep, NanDataAwdlGroup, NanDataToOther, NanDataGroupOther };
constexpr bool nanSame6(const uint8_t *a,const uint8_t *b) { for(unsigned i=0;i<6;++i) if(a[i]!=b[i]) return false; return true; }
constexpr bool nanZero6(const uint8_t *a) { for(unsigned i=0;i<6;++i) if(a[i]) return false; return true; }
constexpr unsigned nanDataClass(const uint8_t *f,size_t n,const uint8_t *const *own,unsigned owns,const uint8_t *bssid) {
    if(!f || n<24 || (f[0]&0x0c)!=0x08) return NanDataKeep;
    if(f[4]&1) {
        if(nanSame6(f+16,AwdlBssid)) return NanDataAwdlGroup;
        return bssid && (nanSame6(f+10,bssid) || nanSame6(f+16,bssid)) ? NanDataKeep : NanDataGroupOther;
    }
    for(unsigned i=0;i<owns;++i) if(own[i] && !nanZero6(own[i]) && nanSame6(f+4,own[i])) return NanDataKeep;
    return NanDataToOther;
}
/* The NAN MAC: type 9 with the management address; with a data address, that and the count 1.
 * A removal carries the id and the action only. */
// With `group` the filter flags also accept group-addressed frames (4).
// `group` 2 adds the flag for all data frames (1).
inline void nanMacConfig(uint8_t *out,uint32_t action,const uint8_t *management,const uint8_t *data,unsigned group=0) {
    fill(out,MacConfigBytesV4);store32(out,NanMac);store32(out+4,action);
    if(action==ContextRemove) return;
    store32(out+8,MacNan);copy(out+12,management,6);store32(out+20,group==2?7:group?6:2);store32(out+32,1);
    if(data) { copy(out+36,data,6);store32(out+52,1); }
}
/* The multicast filter command for the second port: our own frames
 * out, no list, every address passing, the AWDL BSSID. The station's is the first port. */
inline void nanMcastFilter(uint8_t *out) {
    fill(out,McastFilterBytes);out[0]=1;out[1]=NanMcastPort;copy(out+4,AwdlBssid,6);
    // Two exact destinations on the same port.
    static constexpr uint8_t MdnsV6[6]={0x33,0x33,0,0,0,0xfb};
    static constexpr uint8_t MdnsV6Qu[6]={0x33,0x33,0x80,0,0,0xfb};
    out[2]=2;
    copy(out+12,MdnsV6,6);
    copy(out+18,MdnsV6Qu,6);
}
enum NanLinkForm : unsigned { NanLinkFormAdd, NanLinkFormActive, NanLinkFormInactive, NanLinkFormRemove };
/* The NAN link. Added inactive with the eight OFDM rates, short slot and the four access
 * categories as recorded; then one change that makes it active. A removal: action and id. */
// Allow a second link of the same NAN MAC on a borrowed PHY.
inline void nanLinkConfig(uint8_t *out,unsigned form,const uint8_t *management,
                          unsigned id=NanLink,unsigned phy=NanContext) {
    static constexpr uint8_t access[32]={0x0f,0x00,0xff,0x03,0x07,0x01,0x00,0x00, 0x0f,0x00,0xff,0x03,0x03,0x02,0x00,0x00,
        0x07,0x00,0x0f,0x00,0x02,0x04,0xc0,0x0b, 0x03,0x00,0x07,0x00,0x02,0x08,0xe0,0x05};
    fill(out,LinkConfigBytes);
    store32(out,form==NanLinkFormAdd?ContextAdd:form==NanLinkFormRemove?ContextRemove:ContextModify);store32(out+4,id);
    if(form==NanLinkFormRemove) return;
    store32(out+8,NanMac);store32(out+LinkPhyAt,phy);copy(out+LinkAddressAt,management,6);
    if(form!=NanLinkFormAdd) { store32(out+LinkMaskAt,LinkModifyActive);store32(out+LinkActiveAt,form==NanLinkFormActive?1:0);return; }
    store32(out+LinkMaskAt,0x0a);store32(out+LinkOfdmAt,0xff);store32(out+48,1);store32(out+56,1);copy(out+60,access,32);
}
/* The local schedule: every slot on the build's channel, on our link; the two other entries
 * unset; the availability attribute that says the same to peers; not deferred. */
inline void nanSchedule(uint8_t *out) {
    fill(out,NanScheduleBytes);
    store32(out,NanSlots);nanChannelEntry(out+4,nanChannel());out[10]=NanLink;
    out[22]=out[34]=0xff;
    store16(out+36,NanAttributeBytes);
    static constexpr uint8_t head[18]={0x12,0x13,0x00, 0x01, 0x00,0x00, 0x0e,0x00, 0x01,0x11, 0x18,0x00, 0x04, 0xff,0xff,0xff,0xff, 0x11};
    copy(out+38,head,18);store32(out+51,NanSlots); // the attribute's time bitmap is the same map
    out[56]=nanOperatingClass(nanChannel());store16(out+57,nanChannelBit(nanChannel()));
}
/* The peer's schedule: its management station, sequence 1, committed window 1; the entry of
 * our channel context says every slot on the same channel and link; the others are unset. */
inline void nanPeerSchedule(uint8_t *out,unsigned managementStation=NanPeerManagementStation) {
    fill(out,NanPeerBytes);out[0]=uint8_t(managementStation);out[1]=1;store16(out+2,1);
    for(unsigned i=0;i<NanContexts;++i) {
        uint8_t *e=out+8+12*i;
        if(i==NanContext) { store32(e,NanSlots);nanChannelEntry(e+4,nanChannel());e[10]=NanLink; }
        else e[10]=e[11]=0xff;
    }
}
/* The multicast data station of the link: no address of its own, our data address last. */
inline void nanDataStation(uint8_t *out,const uint8_t *data) {
    fill(out,StaConfigBytesV3);store32(out,NanDataStation);store32(out+4,1u<<NanLink);store32(out+24,StationNanData);copy(out+104,data,6);
}
/* A station of the peer: for management (type 3) or for data (type 4, with the recorded
 * aggregation fields, its management station's id and our data address). */
inline void nanPeerStation(uint8_t *out,bool forData,const uint8_t *peer,bool protect,const uint8_t *data,
                           unsigned dataStation=NanPeerDataStation,unsigned managementStation=NanPeerManagementStation) {
    fill(out,StaConfigBytesV3);
    store32(out,forData?dataStation:managementStation);store32(out+4,1u<<NanLink);
    copy(out+8,peer,6);copy(out+16,peer,6);store32(out+24,forData?StationNanPeerData:StationNanPeerManagement);
    store32(out+36,protect?1:0);
    if(!forData) return;
    store32(out+40,1);store32(out+56,5);store32(out+60,3);store32(out+64,0x80);
    out[103]=uint8_t(managementStation);copy(out+104,data,6);
}
/* The peer's rates as recorded: HT, 20 MHz, both chains, the OFDM rates and MCS 0 to 7. */
inline void nanPeerRates(uint8_t *out,unsigned dataStation=NanPeerDataStation) {
    static constexpr uint8_t body[8]={0x00,0x01,0x03,0x01,0x00,0x00,0xf0,0x0f};
    fill(out,TlcBytesV6);store32(out,1u<<dataStation);store32(out+4,NanContext);copy(out+8,body,8);
    out[16]=0xff;store16(out+40,0x0eff);
}
/* A second peer beside the link's peer.
 *
 * Why: with one peer every other device was refused a receive session (status 37) until
 * the peer had been silent for three seconds, and then the peer was given up for it. With
 * twelve devices that was 23 changes of the peer in twelve minutes, 14 of them with
 * sessions thrown away. The second peer gets its two stations beside the first's, and
 * with them its receive sessions; no device has to wait for the other to fall silent.
 *
 * What the second peer has and has not. It has the stations and the receive sessions. It
 * has no queue of the route and no X link: what we send to it goes the way of every device
 * that is not the link's peer, without aggregation. So it is made the link's peer once
 * the link's peer has fallen silent and bulk data passes between us and the second, in
 * either direction, or once the link's peer has said nothing for thirty seconds and is
 * taken to be gone. A quiet link's peer in a crowd keeps its place and is not given up for
 * every pause.
 *
 * Bulk data the second sends us counts like bulk data we send it. If only our own
 * sending counted, we would answer a sending phone on the second place without the route
 * and our plan would keep half its slots: such a transfer runs at 1.4 to 6.2 MB/s, where
 * the link's peer gets 11 to 16. A sender needs the route
 * for our answers as much as a receiver needs it for our data.
 *
 * The device's table has 16 stations. In use: the station's own, 1 to 3 auxiliary, 9 for
 * X, 10 and 11 the link's peer, 12 to 15 the link's own. 7 and 8 are taken here; 4 to 6
 * stay free. Two peers is what was tried, not what the table would hold.
 *
 * The second peer holds no receive session while X runs. On hardware
 * X ended while a session of the second peer stood: the device answered the
 * narrowing of the link's peer's session with another session id, and the driver had to
 * restart the device. X began with no other session standing and was answered rightly;
 * the same happened with two sessions of one peer. (A) The device names another
 * standing session in its answer; what it did with the change is not known. So no change
 * of a session's stations is sent while a session of the second peer stands: before X
 * begins its sessions are ended, with the frame that tells the peer, and until X is gone
 * its requests are refused as those of any other device. Its stations stay.
 *
 * Troubleshooting. The device refusing a command of the second peer, or failing or being
 * restarted while one stands, holds the second peer off for ten minutes (a time, not the boot);
 * the driver then behaves as with one peer. Read "Second peer" in the reader: "REFUSED BY
 * THE DEVICE at step n" names the command (1 to 3 management station, 4 schedule, 5, 7, 9
 * data station, 6, 8, 10 rates). "no free place" rising with devices waiting means two
 * places are too few for the crowd, not a fault. */
enum : unsigned { NanSecondManagementStation=7, NanSecondDataStation=8 };
struct NanSecondPeer {
    enum Verdict : unsigned { Ignore, Serve, MakeLinkPeer, SwapLinkPeer, HeldOff, Take, Replace, Full };
    static constexpr uint64_t HoldNs=600ull*1000000000ull, BulkWindowNs=1000000000ull, GoneNs=30ull*1000000000ull;
    // After X asked for the second peer's sessions to end, none is given for this long: X begins
    // within it, and from then on X itself keeps them away.
    static constexpr uint64_t ClearForXNs=2000000000ull;
    // Whether a request of the second peer for a receive session may be served.
    static constexpr bool sessionAllowed(bool xStands,uint64_t nowNs,uint64_t clearUntilNs) {
        return !xStands && nowNs>=clearUntilNs;
    }
    static constexpr unsigned BulkFrames=16, BulkOctets=1000;
    static constexpr unsigned SessionStep=16;     // in Log::refusedStep: not a command of the ten, a receive session
    /* What becomes of a device that is not the link's peer and has sent us enough.
     * swapDue: the rule that gives the link's peer up for a sender holds (it is silent).
     * linkPeerGone: it has addressed nothing to us for GoneNs. */
    static constexpr Verdict decide(bool isSecond,bool swapDue,bool bulkToSecond,bool linkPeerGone,
                                    bool heldOff,bool free,bool secondSilent) {
        if(isSecond) return swapDue && (bulkToSecond || linkPeerGone) ? MakeLinkPeer : Serve;
        if(swapDue) return SwapLinkPeer;         // a silent link's peer gives its place first
        if(heldOff) return HeldOff;
        if(free) return Take;
        return secondSilent ? Replace : Full;
    }
    uint8_t address[6]={}, next[6]={};            // memory only: never logged or published
    uint8_t state=NanPeerNone;                    // a NanPeerState
    bool asked=false, avoiding=false;
    unsigned steps=0;                             // of its ten commands, those the device took
    uint64_t toUsNs=0, heldUntilNs=0, bulkSinceNs=0, clearForXUntilNs=0;
    unsigned bulkCount=0;
    uint64_t heardBulkSinceNs=0;                  // as bulkSinceNs and bulkCount, for its data frames to us
    unsigned heardBulkCount=0;
    struct Log {
        uint64_t taken=0, replaced=0, madeLinkPeer=0, swapsAvoided=0, full=0, heldOff=0, putOff=0,
                 refused=0, refusedStep=0, refusedError=0, faults=0, removalErrors=0;
        // Sessions ended for X to begin, requests refused while X stood, and the times
        // the device stopped or was restarted under a second peer.
        uint64_t sessionsEndedForX=0, refusedForX=0, deviceWentUnder=0;
    } log;
    bool is(const uint8_t *sender) const { return state!=NanPeerNone && peerSame(sender,address,6); }
    bool added() const { return state==NanPeerAdded; }
    bool held(uint64_t nowNs) const { return nowNs<heldUntilNs; }
    bool stands() const { return steps || state!=NanPeerNone; }
    bool silent(uint64_t nowNs) const { return nowNs>=toUsNs && nowNs-toUsNs>=NanRechoiceSilentNs; }
    void hold(uint64_t nowNs) { heldUntilNs=nowNs+HoldNs; }
    // A packet of ours for it. Sixteen large ones within a second are bulk data.
    void sentTo(unsigned octets,uint64_t nowNs) {
        if(octets<BulkOctets) return;
        if(nowNs-bulkSinceNs>=BulkWindowNs) { bulkSinceNs=nowNs;bulkCount=0; }
        if(bulkCount<BulkFrames) ++bulkCount;
    }
    bool bulk(uint64_t nowNs) const { return bulkCount>=BulkFrames && nowNs-bulkSinceNs<2*BulkWindowNs; }
    // A data frame of it for us, counted by the same measure.
    void heardFrom(unsigned octets,uint64_t nowNs) {
        if(octets<BulkOctets) return;
        if(nowNs-heardBulkSinceNs>=BulkWindowNs) { heardBulkSinceNs=nowNs;heardBulkCount=0; }
        if(heardBulkCount<BulkFrames) ++heardBulkCount;
    }
    bool bulkHeard(uint64_t nowNs) const { return heardBulkCount>=BulkFrames && nowNs-heardBulkSinceNs<2*BulkWindowNs; }
    // Bulk data between us and it, whoever sends: its reason to need the route.
    bool bulkEitherWay(uint64_t nowNs) const { return bulk(nowNs) || bulkHeard(nowNs); }
    // The link or the device went: nothing of the peer stands. The hold and the counts stay.
    void forget() {
        fill(address,6);fill(next,6);
        state=NanPeerNone;asked=avoiding=false;steps=0;toUsNs=bulkSinceNs=clearForXUntilNs=0;bulkCount=0;
        heardBulkSinceNs=0;heardBulkCount=0;
    }
    // The device went from under the link. A second peer that still stood was not removed in
    // order: the device stopped, failed or was restarted with it, whatever the cause.
    void deviceGone(uint64_t nowNs) {
        if(stands()) { hold(nowNs);++log.deviceWentUnder; }
        forget();
    }
};
/* A change of the link's peer that cannot begin yet.
 *
 * The old peer can only go while no frame of ours is at the device and the receive path
 * is at rest. That is asked first, before anything is removed, and when it does not hold
 * the change is put off whole and asked again by a timer.
 *
 * Why: if the second peer's stations and the old peer's sessions are removed and a frame
 * at the device then puts the change off, nothing asks again until the other device has
 * sent more frames. A phone is then left with no place for tens of seconds after one
 * transfer, and the start of another loses seconds.
 *
 * The change stays asked for while it waits, so the route carries nothing new for the old
 * peer and the wait is short. After Tries askings in a row it is dropped, and the
 * device's next frames ask again as they always did.
 *
 * A put-off after the check is still possible: a frame of ours can reach the device
 * while the old peer's sessions are removed. The removal therefore keeps its order, and
 * the second peer's stations go only after the old peer's queue is closed.
 *
 * Troubleshooting. Read "change of the link's peer made to wait" in the reader. "asked
 * again by the timer" close to the waits is the rule at work. "GIVEN UP" rising means
 * frames of ours stay at the device for two seconds and more: look at the lines of the
 * arm's fence and of the receive path's stage for what holds them. */
struct NanPeerSwapRetry {
    static constexpr uint64_t AgainNs=40000000ull;   // a few frames of ours pass in this time
    static constexpr unsigned Tries=50;              // two seconds in all
    unsigned tried=0;
    struct Log { uint64_t waits=0, askedAgain=0, gaveUp=0, begunAfterWait=0; } log;
    // The change could not begin. True: it stays asked for and the timer asks again.
    bool wait() {
        ++log.waits;
        if(tried<Tries) { ++tried;return true; }
        ++log.gaveUp;
        tried=0;
        return false;
    }
    // The timer asked again.
    void askedAgain() { ++log.askedAgain; }
    // The change began, or nothing is asked for any more.
    void settled(bool began) {
        if(began && tried) ++log.begunAfterWait;
        tried=0;
    }
    bool waiting() const { return tried!=0; }
};
/* A data frame addressed to one of our two NAN addresses: 1 management, 2 data, else 0. */
inline unsigned nanFrameTarget(const uint8_t *f,size_t n,const uint8_t *management,const uint8_t *data) {
    if(!f || n<PeerProbeFrameMin+2 || (f[0]!=0x08 && f[0]!=0x88) || (f[1]&0x43)) return 0;
    return peerSame(f+4,management,6)?1:peerSame(f+4,data,6)?2:0;
}
/* Such a frame in the test sender's form, from an individual address that is none of ours. */
inline bool nanPeerFrame(const uint8_t *f,size_t n,const uint8_t *own,const uint8_t *management,const uint8_t *data) {
    if(!nanFrameTarget(f,n,management,data)) return false;
    const size_t body=f[0]==0x88?26:24;
    return n>=body+8 && !(f[10]&1) && !peerSame(f+10,own,6) && !peerSame(f+10,management,6) && !peerSame(f+10,data,6) &&
        peerSame(f+body,PeerProbeLlc,8);
}
/* What a note adds to the record. The cluster id itself is never kept. */
inline void nanNote(uint64_t *w,unsigned id,const uint8_t *data,size_t bytes,uint64_t nowUs,uint64_t *lastUs) {
    if(id==NanClusterNote) { ++w[NanClusterNotes];if(bytes>=3) w[NanClusterFlags]=data[2]; }
    else if(id==NanWindowEndNote) {
        if(w[NanWindowNotes]++ && nowUs>*lastUs) {
            const uint64_t d=nowUs-*lastUs;w[NanWindowLastUs]=d;
            if(!w[NanWindowMinUs]||d<w[NanWindowMinUs]) w[NanWindowMinUs]=d;
            if(d>w[NanWindowMaxUs]) w[NanWindowMaxUs]=d;
        }
        *lastUs=nowUs;
    }
    else if(id==NanUnavailableNote) ++w[NanUnavailableNotes];
    else if(id==NanScheduleNote) ++w[NanScheduleNotes];
}
}
#endif
