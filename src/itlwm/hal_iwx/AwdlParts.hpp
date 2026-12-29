// SPDX-License-Identifier: GPL-2.0
// Fixed build constants of the BE200 AWDL path.
//
// The values the code reads by name. None of them is a switch: changing one gives a
// configuration that was never run on hardware.
#pragma once
#ifdef __cplusplus
#include "AwdlLink.hpp"
#endif

// Values the build once took from its command line or from a default.
#define AWDL_PART_ACK_COUNTS_AS_HEARD             1
#define AWDL_PART_ACQUIRE_DATA_PARENT             1
#define AWDL_PART_BUNDLE_ANY_FORM                 1
#define AWDL_PART_BUNDLE_HEADER                   1
#define AWDL_PART_BUNDLE_LONG                     1
#define AWDL_PART_BUNDLE_PACKETS                  1
#define AWDL_PART_BUNDLE_RISE_BY_ACKS             1
#define AWDL_PART_BUNDLE_SMALLEST_FIRST           1
#define AWDL_PART_CAPABILITY                      1
#define AWDL_PART_CAPABILITY_FULL_RECEIVE         1
#define AWDL_PART_CHANNEL_SWITCH                  1
#define AWDL_PART_DATA_IN_NAMED_SLOTS             1
#define AWDL_PART_DATA_ORDER_BY_DESTINATION       1
#define AWDL_PART_DATA_STOPS_COUNTED              1
#define AWDL_PART_DATA_WAITS_ONE_CYCLE            1
#define AWDL_PART_DATA_WAITS_TWO_CYCLES           1
#define AWDL_PART_DATA_WALK_KEEPS_ORDER           1
#define AWDL_PART_DELIVER_BESIDE_44               1
#define AWDL_PART_DEVICE_HELD_PAUSES_AT_ONCE      1
#define AWDL_PART_DEVICE_RATE_PAUSE               1
#define AWDL_PART_DRAIN_PACE                      1
#define AWDL_PART_EVICT_OFF_ENDS_WITH_QUEUES      1
#define AWDL_PART_FLUSH_HELD_OFF_44               1
#define AWDL_PART_HELD_FAILED_IN_SESSION          1
#define AWDL_PART_HELD_FRAME_RESTART              1
#define AWDL_PART_HELD_SUCCESS_KEEPS_ARM          1
#define AWDL_PART_JOINED_RUNS                     1
#define AWDL_PART_LATE_HANDOFF                    1
#define AWDL_PART_LINK_STATES_BSSID               0
#define AWDL_PART_LISTENED_MISSES                 1
#define AWDL_PART_LISTEN_MASTER_SLOTS             1
#define AWDL_PART_NO_ROOM_CAUSES_COUNTED          1
#define AWDL_PART_PEER_BA_COMPLETES               1
#define AWDL_PART_PEER_COMPLETION_PROVES          1
#define AWDL_PART_PEER_HEARD_NOW                  1
#define AWDL_PART_PEER_QUEUE                      1
#define AWDL_PART_PEER_QUEUE_CONFIRM_REMOVE       1
#define AWDL_PART_PEER_QUEUE_DEMAND               1
#define AWDL_PART_PEER_QUEUE_DEVICE_RATE          0
#define AWDL_PART_PEER_QUEUE_EVICT_CLEAN          1
#define AWDL_PART_PEER_QUEUE_EVICT_IDLE           1
#define AWDL_PART_PEER_QUEUE_HOLDS_A_SESSION      1
#define AWDL_PART_PEER_QUEUE_HOLDS_IN_ROW         1
#define AWDL_PART_PEER_QUEUE_LONG_PROBE           1
#define AWDL_PART_PEER_QUEUE_MOVE_HELD            1
#define AWDL_PART_PEER_QUEUE_NO_SETTLE            1
#define AWDL_PART_PEER_QUEUE_PER_PEER             1
#define AWDL_PART_PEER_QUEUE_RATE_CONFIG          0
#define AWDL_PART_PEER_QUEUE_RATE_TRIAL           1
#define AWDL_PART_PEER_QUEUE_REST_ENDS_BY_ACK     1
#define AWDL_PART_PEER_QUEUE_REST_UNTIL_HEARD     1
#define AWDL_PART_PEER_QUEUE_SINGLE_PACKETS       1
#define AWDL_PART_PEER_QUEUE_UNHEARD              1
#define AWDL_PART_PEER_RATE_ANSWER_READ           1
#define AWDL_PART_PEER_RATE_CAPS                  1
#define AWDL_PART_PEER_RATE_TWO_STREAMS           0
#define AWDL_PART_PEER_RATE_WIDTH_UPDATE          1
#define AWDL_PART_PEER_REFUSALS_CAPPED            1
#define AWDL_PART_PEER_STATION_CAPS               1
#define AWDL_PART_PRESENCE_AS_FOLLOWER            1
#define AWDL_PART_PRESENCE_ON_RECEIVED_DATA       1
#define AWDL_PART_PRESENCE_RATE_MEDIAN            1
#define AWDL_PART_PRESENCE_RATE_RESET             1
#define AWDL_PART_PRESENCE_RESET_KEEPS_SLOTS      1
#define AWDL_PART_PRESENCE_WHILE_DATA             1
#define AWDL_PART_PRIOR_SESSION                   1
#define AWDL_PART_PROFILE_OF_RESTARTED_DEVICE     1
#define AWDL_PART_PROOF_RING_BY_LENGTH            1
#define AWDL_PART_RATE_FROM_CAPABILITIES          1
#define AWDL_PART_RATE_QUESTION_BETWEEN_TRANSFERS 1
#define AWDL_PART_RATE_QUESTION_KEEPS             1
#define AWDL_PART_RATE_SKIPS_FLUSHED              1
#define AWDL_PART_REFUSED_PASSED                  1
#define AWDL_PART_RELEASE_FLUSHED_FRAME           1
#define AWDL_PART_REORDER_TIMEOUT                 1
#define AWDL_PART_REPORT_BESIDE_44                1
#define AWDL_PART_REQUEST_ON_TIME                 1
#define AWDL_PART_SEARCH_SLIDES                   1
#define AWDL_PART_SEGMENT_ORDER_COUNTED           1
#define AWDL_PART_SEND_GAPS                       1
#define AWDL_PART_SESSION_EDGES_COUNTED           1
#define AWDL_PART_SESSION_LOST_KEEPS_PROOF        1
#define AWDL_PART_SESSION_PROOF                   1
#define AWDL_PART_SETTLE_BY_WINDOW                1
#define AWDL_PART_SPARSE_MASTER_SILENCE           1
#define AWDL_PART_STOP_RELEASES_OWNER             1
#define AWDL_PART_TEMPLATE_OMITS_UNKNOWN          1
#define AWDL_PART_UNHEARD_STOPS                   1
#define AWDL_PART_VETO_NEEDS_VOTES                1
#define AWDL_PART_WIDE_44                         1
#define AWDL_PART_WIDE_NEEDS_CHAINS               1
#define AWDL_PART_WIDE_TX                         1
#define AWDL_PART_WIDTH_KEPT_AFTER_BUNDLE_FAULT   1
#define AWDL_T1_REJECT_225                        1
#define AWDL_T1_REPORT_ONLY                       1
#define AWDL_SESSION_DURATION_TU                      512
#define AWDL_RELOCK_GRACE_MS                        3000
#define KGP_BE200_AWDL_FAMILY_ROOT                0
#define KGP_BE200_AWDL_MASTER_USEFUL              0
#define KGP_BE200_AWDL_MDNS_QU                    1
#define KGP_BE200_AWDL_TX_GROUP_ENCAP             1
#define KGP_BE200_AWDL_TX_GROUP_MAP               1
#define KGP_BE200_C0_BEACON                       0
#define KGP_BE200_C0_CHANNEL                      0
#define KGP_BE200_C0_CONF3                        0
#define KGP_BE200_C0_FULL                         0
#define KGP_BE200_C0_FULL_OFF                     0
#define KGP_BE200_C0_NO_STATION                   0
#define KGP_BE200_C0_STA_PLAIN                    0
#define KGP_BE200_C1_MAC                          0
#define KGP_BE200_FW_C107                         1
#define KGP_BE200_FW_C109                         1
#define KGP_BE200_NAN                             3
#define KGP_BE200_NAN_ALL_SLOTS                   1
#define KGP_BE200_NAN_BASELINE_44                 1
#define KGP_BE200_NAN_BLOCK                       1
#define KGP_BE200_NAN_BUNDLE                      0
#define KGP_BE200_NAN_CHANNEL                     44
#define KGP_BE200_NAN_CLASS44                     115
#define KGP_BE200_NAN_ECN                         0
#define KGP_BE200_NAN_ECN_BYTES                   600
#define KGP_BE200_NAN_FIXED                       1
#define KGP_BE200_NAN_GROUP_PORT                  1
#define KGP_BE200_NAN_HEAL                        1
#define KGP_BE200_NAN_HEARD_TU                    512
#define KGP_BE200_NAN_INTAKE                      1
#define KGP_BE200_NAN_MAC_GROUP                   1
#define KGP_BE200_NAN_MCAST_PASS                  1
#define KGP_BE200_NAN_PEER_FRAMES                 1
#define KGP_BE200_NAN_PLAN_ALONE                  9
#define KGP_BE200_NAN_PLAN_BUSY                   0xff
#define KGP_BE200_NAN_PLAN_FRESH                  1
#define KGP_BE200_NAN_PLAN_IDLE                   0x06
#define KGP_BE200_NAN_PLAN_STAGE                  4
#define KGP_BE200_NAN_PRESENCE                    0
#define KGP_BE200_NAN_PROOF                       1
#define KGP_BE200_NAN_QUEUE                       1536
#define KGP_BE200_NAN_RECHOICE_REFILL             15
#define KGP_BE200_NAN_RECHOICE_TARGET             0
#define KGP_BE200_NAN_REPLAY                      2
#define KGP_BE200_NAN_REPLY_EIGHT                 1
#define KGP_BE200_NAN_REPLY_FOUR                  1
#define KGP_BE200_NAN_REST                        1
#define KGP_BE200_NAN_REVIEW                      1
#define KGP_BE200_NAN_ROOT_OVERDUE                1
#define KGP_BE200_NAN_ROUTE                       1
#define KGP_BE200_NAN_ROUTE_RATE                  4
#define KGP_BE200_NAN_ROUTE_TALL                  1
#define KGP_BE200_NAN_ROUTE_VHT                   1
#define KGP_BE200_NAN_ROUTE_VHT_START             1
#define KGP_BE200_NAN_ROUTE_VHT_UP                2
#define KGP_BE200_NAN_RXBA_AMSDU                  1
#define KGP_BE200_NAN_SCAN_HOLD                   90
#define KGP_BE200_NAN_SIX                         4
#define KGP_BE200_NAN_SLOTS                       0xffffffff
#define KGP_BE200_NAN_SOJOURN                     2
#define KGP_BE200_NAN_SPARSE                      1
#define KGP_BE200_NAN_STATION_GAP                 0
#define KGP_BE200_NAN_STATION_HOLD                0
#define KGP_BE200_NAN_STATION_PROBE               2
#define KGP_BE200_NAN_TIMING                      2
#define KGP_BE200_NAN_WIDE                        1
#define KGP_BE200_NAN_X                           2
#define KGP_BE200_NAN_X_TX                        2
#define KGP_BE200_PEER_PROBE                      0
#define KGP_BE200_ROUTE_AIR_COST                  1
#define KGP_BE200_ROUTE_RATE_V3                   1
#define KGP_BE200_ROUTE_SECOND_MS                 600
#define KGP_BE200_TX_BODY_CACHED                  1
#define KGP_BE200_TX_FLIGHT_AREAS                 8
#define KGP_BE200_TX_FLIGHT_DEPTH                 4
#define KGP_BE200_TX_FLIGHT_RAMP                  1

// Values that follow from the ones above.
#define AWDL_PART_NAN_AWDL                        (KGP_BE200_NAN >= 3)
#define AWDL_PART_NAN_ALL_SLOTS                   (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_ALL_SLOTS)
#define AWDL_PART_NAN_WIDE                        (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_WIDE)
#define AWDL_PART_STATION_GAP                     (!AWDL_PART_NAN_AWDL || KGP_BE200_NAN_STATION_GAP)
#define AWDL_PART_STATION_HOLD                    (!AWDL_PART_NAN_AWDL || KGP_BE200_NAN_STATION_HOLD)
#define AWDL_PART_NAN_SCAN_HOLD                   (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_SCAN_HOLD != 0)
#define AWDL_PART_NAN_REVIEW                      (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_REVIEW)
#define AWDL_PART_NAN_REST                        (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_REST)
#define AWDL_PART_PRESENCE_ON_LINK                (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_PRESENCE)
#define AWDL_PART_NAN_ROUTE                       (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_ROUTE)
#define AWDL_PART_NAN_ROUTE_RATE                  (AWDL_PART_NAN_ROUTE && KGP_BE200_NAN_ROUTE_RATE)
#define AWDL_PART_NAN_ROUTE_BUNDLE                (AWDL_PART_NAN_ROUTE && KGP_BE200_NAN_ROUTE_RATE >= 2)
#define AWDL_PART_NAN_ROUTE_BUNDLE_WIDE           (AWDL_PART_NAN_ROUTE && KGP_BE200_NAN_ROUTE_RATE == 4)
#define AWDL_PART_SPARSE_SLOT                     (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_SPARSE)
#define AWDL_PART_CONGESTION_MARK                 (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_ECN != 0)
#define AWDL_PART_LINK_COMPLETION_PROVES          (AWDL_PART_NAN_AWDL && KGP_BE200_NAN_PROOF)
#define AWDL_PART_NAN_X_QUEUE                     (KGP_BE200_NAN_X == 1 || KGP_BE200_NAN_X_TX)
#define AWDL_PART_NAN_IDLE_PROBE                  (KGP_BE200_NAN_STATION_PROBE && KGP_BE200_NAN_TIMING != 2)
#define AWDL_PART_BUNDLE_LEGACY                   (AWDL_PART_NAN_AWDL ? KGP_BE200_NAN_BUNDLE : 0)
