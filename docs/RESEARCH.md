# What we learned: research notes

Kittiwake brings Apple's AWDL to an Intel BE200. Most of the work was finding out how Apple
devices behave on the air and what the Intel card and its firmware allow. This page collects the
findings that may help others: what worked, what did not, and what is still open.

**How to read this.** *Measured* means we saw it in the driver's own counters or in packet captures
taken with real Macs as sniffers. *Assumed* means it fits everything we saw, but we could not prove
it. Everything was measured on one test machine (Intel BE200, firmware c109, macOS 26.7.5), with the
router set to Germany, with one iPhone 17 Pro, one iPad and one Intel MacBook Pro as the other
side. Other countries, cards and devices may behave differently.

## 1. AWDL rides on the firmware's Wi-Fi Aware (NAN) scheduler

*Measured.* Intel's firmware has no AWDL. It does have Wi-Fi Aware (NAN), and NAN brings what AWDL
needs from the radio: a second channel beside the Wi-Fi network, visited by a schedule the firmware
keeps with its own clock. Kittiwake starts NAN in the firmware, gives it a schedule, and sends and
receives Apple's AWDL frames in the NAN time slots. On the air there is only AWDL; other devices
never see NAN from us.

- The firmware's schedule has 32 slots of about 16 ms. An AWDL cycle is 16 windows of 64 TU (about
  one second), so the schedule repeats twice per cycle.
- macOS's own AWDL stack still decides everything above the radio: who leads the group, which
  channels are planned, what is offered. The driver answers its questions and follows its plan.
- The schedule is widened and narrowed by need. Idle, the radio is on the AWDL channel in about a
  fifth of the slots; during a transfer in nearly all of them.

## 2. Three channels at the same time

*Measured.* The firmware offers three channel contexts, and Kittiwake uses all three:

| Context | Channel | What runs there |
|---|---|---|
| Station | your router's channel | normal Wi-Fi; also the direct real-time stream of Sidecar |
| AWDL link | 44, 80 MHz | AirDrop data and the AWDL sync frames |
| Social channel | 6 (2.4 GHz) | the slot in which every Apple device listens on 2.4 GHz |

The radio is on one channel at a time; the firmware moves it by the schedule. Every slot on 44 or 6
is a slot the router does not get, and that is where every speed trade-off in this driver comes
from:

- With AirDrop idle, internet speed stays close to normal (about 240 Mbit/s against 258 with
  AirDrop off, on a 867 Mbit/s link).
- During a transfer the radio is almost only on 44, and the internet is slow until it ends.
- *Open:* after a transfer the driver goes fully to 44 for 7 to 8 seconds about every 20 seconds
  for a while, although no data moves. Internet speed drops to 10 to 20 Mbit/s in those phases.
  This is the first thing to fix after the beta.

Because all three contexts are in use, nothing else fits beside them. See section 6.

## 3. Why the router has to be on channel 36, 40 or 48

*Measured.* The Intel card carries a regulatory profile: for each channel and country it says
whether the card may start sending there by itself. With the country set to Germany the profile says
this about the channels AWDL uses:

- **Channel 44:** the card may send peer-to-peer only *beside* its own connection to an access
  point in the same block, that is with the router on 36, 40 or 48. (A router on 44 itself is not
  supported yet: the driver expects the AWDL link and the network on two different channels.)
- **Channels 52 to 144 (radar channels, DFS):** the card may talk to its access point there, but it
  may not start a peer-to-peer link. So beside a router on channel 104 we may send neither on 104
  nor on 44.
- **Channel 6:** free to send on.
- **Channel 149:** released for sending under Germany too, but see section 5.

Kittiwake never overrides this profile and never pretends another country.

*Assumed, about the reason:* on radar channels a device may transmit by itself only if it can
detect radar. A Wi-Fi client leaves that to its access point. The Intel firmware does not offer
radar detection for peer-to-peer use, so it keeps those channels closed for anything but the
connection to the access point. We read this from the profile's behaviour, not from Intel
documentation.

*Measured, for comparison:* a real Mac beside a router on channel 104 keeps using 44 for AirDrop and
puts the Sidecar picture directly on 104. Apple's own cards may do what the Intel profile forbids.

**What this means in practice (Germany and countries with the same rules):**

| Router channel | Wi-Fi | AirDrop, Sidecar |
|---|---|---|
| 36 (tested), 40, 48 | ✅ | ✅ |
| 104 (tested), other radar channels | ✅ about 260 Mbit/s, no slow phases | ❌ |

For the USA the profile is different: it releases 44 and 149 outright, and macOS then plans AWDL on
149 beside a router outside 36 to 48. The driver follows that. Nobody has tried it in the USA yet.

## 4. What Apple devices do beside a radar channel, and the channel 6 experiment

*Measured in captures.* With the router on 104, an iPhone or iPad announces this plan for the 16
AWDL windows: one window on 104, two on 44, **one on channel 6**, the rest asleep. Channel 6 is the
only place where we are allowed to send and they are listening: one sixteenth of the time.

We tried to run the whole AWDL link on channel 6 beside a router on 104 (a test switch, off by
default):

- One day 2 MB went from the iPhone to the Mac at 0.7 MB/s, and nothing the other way.
- Another day 10 MB went from the Mac to the iPhone at 0.4 MB/s and then stalled, and nothing came
  the other way.
- While the switch was on, the radio sat on channel 6 nearly all the time and the internet stopped
  (at most 2 Mbit/s, 14 to 31 of 98 router beacons heard in ten seconds).

So this is not in the beta. Two more findings make a better design likely:

- *Measured:* devices find each other over Bluetooth, even with no AWDL at all. Beside 104 the
  other device appears in AirDrop at once; only the transfer does not start.
- *Measured:* on channel 36, one 504 MB AirDrop from the iPhone ran over the router, not over
  AWDL, after the two devices had met over AWDL.
- *Measured:* without AWDL, macOS asks for the other device's AirDrop service over the router and
  gets no answer (the router itself passes multicast; 30 other service types were visible).
- *Assumed:* Apple devices announce AirDrop only over AWDL and agree on the transfer there;
  afterwards the data may take the router. If so, channel 6 would only have to carry the short
  setup, and one window in sixteen could be enough for that.

*Planned after the beta:* channel 6 as a real channel of the link, visited only in the planned
window, with the data over the router.

## 5. Channel 149 is not a way out in Germany

*Measured.* The profile lets the card send on 149 under Germany, so we tried to move the AWDL link
there beside a router on 104.

- Apple devices set to Germany name 149 in one window of sixteen at most; the iPad in our tests
  never names it.
- When our frames announced 149 in more windows than we really used, the other devices did not change
  their own plans. Each device announces its own plan; data flows only where plans overlap.
- A real Mac connected to an access point on 149 still planned AWDL only on 44 and 6 and put the
  Sidecar picture on 44. We saw no AWDL frame on 149 at all.

*Open.* These runs were made mostly with an iPad. Older captures show an iPhone naming 149 in up to three windows,
and in five while its own network was on 149. A test series for the iPhone: [channel-149/PLAN.md](channel-149/PLAN.md).

## 6. A hotspot and NAN at the same time

The idea: beside a router on a radar channel, open our own small network on 149 and let the iPad
join it, so both sides share a channel we may send on.

- *Measured under Linux, same card and firmware:* a station on 104 and a Wi-Fi Direct group owner
  (a small access point) on 149 run at the same time, and an iPad joined and exchanged traffic.
  NAN was not running there.
- *Measured in Kittiwake:* with NAN running, the firmware accepts the group but sends no beacon,
  and it crashes when the group's management station is added. Order of commands, address,
  protection flag, station number, transmit power and channel width made no difference.
- *Measured:* with NAN held back, the same commands work: 1601 beacons in a capture, about one
  every 102 ms, and the iPad listed the network for a moment.
- This matches the combinations Linux's iwlwifi driver declares for this firmware: an access point
  beside NAN only if everything is on one channel.

So it is a limit of the firmware: station + NAN + own network does not fit, and without NAN there is
no AWDL. Two more observations closed this path:

- *Observed by the tester:* an iPad on a personal hotspot leaves it the moment Sidecar starts and
  goes back to its home network.
- *Assumed, from a test on Linux we did not check ourselves:* even where NAN and a hotspot can
  coexist, NAN takes nearly all of the send time.

## 7. Sidecar without a cable

*Measured.*

- The Sidecar picture does not travel on AWDL channel 44 if the iPad shares the Mac's Wi-Fi
  channel. Both sides then use that channel directly, and the driver opens a direct route beside
  its connection to the router. That is allowed only on non-radar channels, hence the same router
  channels as for AirDrop.
- If the iPad's Wi-Fi is on but not connected to any network, the iPad follows the plan and takes
  the picture on 44. In our tests this connected more reliably and ran with less loss (0 lost
  packets in one run, against 269 in 3.5 minutes with the iPad in the network; single runs).
- An iPad connected to a 2.4 GHz network puts the picture on 44 as well.
- macOS asks for a second interface (`llw0`, "low latency") before it starts the stream. The driver
  provides it by itself since this beta.
- With an NVIDIA card the picture also needs the hardware encoder to work; see the README.

*Open.*

- Connecting with the iPad in the same network often needs several tries. *Assumed:* Mac and iPad
  both try to lead the AWDL group in the first seconds, and the driver's window reports go out only
  while it leads.
- The picture stutters. Pauses of about 60 ms in the driver's send path and the switching between
  44 and the Wi-Fi channel are the candidates.
- With a cable the iPad stays black.

## 8. Smaller findings

- *Measured:* macOS asks the driver for its channel list when Wi-Fi connects. After moving to
  another router channel it asks again, so the plan follows the new channel.
- *Measured:* the driver's AWDL send path already uses about 14 of 15 possible windows per second
  where the other side is on 44. More windows would not make Sidecar smoother.
- *Reported by the tester:* AirPlay works beside router channels 36 and 104, with a stuttering
  picture. A capture of a real Mac sending to a TV showed no AWDL data, so *assumed:* AirPlay runs
  over the router and does not need the AWDL channels.
- *Measured:* a Mac with an Apple card and Kittiwake show the same on-air encoding of the channel
  plan (checked field by field in captures).

## 9. Still to be explored

1. No slow internet phases after AirDrop.
2. AirDrop beside radar channels: setup on channel 6, data over the router.
3. Sidecar: reliable connecting with the iPad in the network, then a smooth picture.
4. Proof in the USA, where the card's profile allows more.
5. Router on channel 44, on 2.4 GHz, or no network at all.
6. Continuity Camera, Universal Clipboard and Universal Control: not looked into yet.

## Method and sources

- Packet captures were taken with up to three real Macs as sniffers on the channels in question.
  They stay local; nothing from them is published.
- Published research on AWDL by the Secure Mobile Networking Lab (SEEMOO), TU Darmstadt, made the
  protocol readable. No OWL source code was used.
- Linux's iwlwifi driver was read as a reference for the firmware's commands and interface
  combinations.
- The card's regulatory profile and country were never changed or faked.
