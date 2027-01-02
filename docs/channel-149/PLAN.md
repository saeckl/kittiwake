# Can an iPhone be brought to answer on channel 149?

A test series. It starts without assuming an answer, and it is rewritten as results come in: every run
is entered under [Results](#results), and the [decision table](#what-happens-next) says what it changes.

*Status: plan written, no run done yet.*

## The problem

With the router set to Germany, the BE200 may send on AWDL channel 44 only beside its own network on
36, 40 or 48. Beside any other router channel, 104 for example, AirDrop does not work. Channel 149 is
released for sending there ([research notes, sections 3 and 5](../RESEARCH.md)). It would solve the problem
if the other device also listened on 149 and sent its data there.

**Question:** what, if anything, makes an iPhone under German rules name 149 in more of its 16 windows
and exchange data there?

**Success** has three steps, and only the last one counts as solved:

1. *Plan:* the iPhone names 149 in at least 4 windows, in its own frames, because of something we changed.
2. *Data:* direct data frames from the iPhone to the Mac are heard on 149.
3. *File:* a file arrives complete, in a stated direction.

## Limits that stay

- The card's regulatory profile and country are not changed. We send on 149 only while the profile
  releases it, and on 44 only where it allows that.
- Our frames say only what is true. The country field stays as macOS writes it. 149 is named only in
  windows in which the radio really is on 149, and our own network only as it is. An earlier trial named windows we
  did not serve; that is not repeated.
- Only our own devices take part. Captures stay local; only the output of the script, which holds
  no addresses or names, goes into this file.
- Open before the first run that sends: in Germany channel 149 belongs to a band for short-range
  devices with at most 25 mW. The firmware is expected to keep that limit; we have not verified it.

## What is known already

*Measured by us* unless marked otherwise. The iPad and the iPhone behave differently, so the device is named.

| # | Observation | Says |
|---|---|---|
| E1 | iPhone beside router 104, idle and during AirDrop: 149 in one window, slot 2 | It does listen there, a little |
| E2 | iPhone with the AirDrop sheet open, test machine's router on 44: 149 in up to three windows, slots 2, 9 and 11 | The number is not fixed |
| E3 | iPhone **whose own network was on 149**, during AirDrop: 149 in **five** windows, slots 2, 6, 7, 14, 15, and 44 in ten | The strongest lead. One capture |
| E4 | iPad: never names 149. Not when we named it in 4 windows, and not when our radio really was on 149 (1353 frames sent, 82 heard, no data) | Poor test device for this question |
| E5 | Real Mac on a hotspot on 149, with an iPad without network: both stayed on 44 and 6 | A Mac's own network on 149 is not enough |
| E6 | Real Mac on 104, with an iPad without network: after 15 s both moved to 104 in 14 windows, in the same second | Plans can be moved by the other side's state |
| E7 | macOS does not choose 149 as its own AWDL channel in a list of European countries that includes Germany (read from its behaviour and code, not from a document) | iOS may do the same; then no field of ours helps |
| E8 | An iPhone hotspot ran on 149 here (reported by the tester) | The iPhone's radio may use 149; the limit would be AWDL's choice, not its approval |
| E9 | In the Data Path State, two flags are missing in ours: one that the real Mac, the iPhones and the iPad all set, and one that the real Mac sets only around the start of a session. macOS writes the field, the driver passes it on | Two differences we can test |

**Two weaknesses of our earlier trials**, found while writing this plan:

- **Wrong windows.** The trial switch puts the radio on 149 in the windows macOS plans for 44. In those, the
  other device is on 44 as well, so the two can miss each other all the time. A fair trial has to be on 149 in the
  iPhone's own 149 windows, slot 2 first.
- **Frames that contradict themselves.** The switch rewrites the channel sequence and the sync fields, but not the Data
  Path State. Our frames said 149 in one field and whatever macOS had planned in the other.

And the combination that matters most was never run: **an iPhone, AirDrop, our radio on 149.**

### From other sources

| Source | What it supports | What it does not |
|---|---|---|
| [Wireshark's AWDL dissector](https://github.com/wireshark/wireshark/blob/master/epan/dissectors/packet-awdl.c) | The fields exist: Social Channel Map (6, 44, 149), the flag Follow Channel Sequence (0x0080), country, own network channel | What a receiver does with them. Its reading of the map is marked as an unverified guess |
| [Samara's protocol notes](https://github.com/TurcanS/samara/blob/main/docs/PROTOCOL.md) (one iPhone 17, iOS 27.2) | Map bits 0/1/2 = 6/44/149; the layout of Preferred Channels (TLV 33, 0x21); after a peer on 6 appeared, the iPhone added a window on 6 | In every capture there, Preferred Channels held channel 17 at 6 GHz, never 44 or 149. That iPhone used 149 from the start, so its country is not like ours |
| [Samara's experiments](https://github.com/TurcanS/samara/blob/main/docs/EXPERIMENTS.md), entry E2.10 | With the **real-time flag (0x2000)** set, an iPhone gave their channel more windows (21 on 149 against 7 on 6) and the same file took 14.3 s instead of 17.6 s | One run each, and 149 was already its channel |
| [Project Zero, 2020](https://projectzero.google/2020/12/an-ios-zero-click-radio-proximity.html) | "Peers broadcast their channel sequences and adapt their own sequence to match peers with which they wish to communicate." | Nothing about 149 in the part we read |
| [Apple's patent on cooperative channel switching](https://patents.justia.com/patent/20160007167) (a later application of the same family) | A device can announce a switching plan and *invite* the other to follow | The other side decides. A patent does not show that a product does it. We read the description, not the claims |

Nobody we found has shown a European iPhone moving its AWDL data from 44 to 149.

## Competing explanations

| | Explanation | Predicts |
|---|---|---|
| H0 | The iPhone's country rule fixes its plan | Nothing we send changes the 149 count, even when its own network is on 149 |
| H1 | It follows its **own** network's channel | 149 rises when the iPhone's network is on 149, whoever the peer is |
| H2 | It adapts to the peer's announced windows | 149 rises when we are truly on 149 in windows it can use |
| H3 | It adapts only to a peer whose fields agree | 149 rises only once the Data Path State matches our sequence |
| H4 | It adapts only for a real-time or active session | 149 rises only during a transfer, or with the real-time flag |

## Set-up

| Role | Device |
|---|---|
| Partner | iPhone (the main device). The iPad only as a second check at the end |
| Test machine | BE200 with Kittiwake, router on 104 |
| Reference | A real Mac with an Apple card |
| Sniffers | Other Macs, Wireless Diagnostics → Window → Sniffer: **149 at 80 MHz** and **6 at 20 MHz** first, **44 at 80 MHz** third |

Every device repeats its plan on each channel it visits, so the sniffer on 6 alone shows the plans. The
other two show where the data goes. Both Macs take their time from the network, so captures can be joined.

**Same in every run:** devices within 2 m, iPhone unlocked, AirDrop *Everyone*, screen on, other Apple devices off or out of range,
iPhone set to Germany, iOS version noted. Change one thing at a time.

**One run** is 3 minutes: 60 s idle, 60 s with the AirDrop sheet open, 60 s with a transfer of the same
50 MB file. Write a mark at each step:

```sh
mark() { python3 -c 'import sys,time; print("%.3f %s" % (time.time(), " ".join(sys.argv[1:])))' "$@" >> marks.txt; }
mark idle      # then: mark sheet, mark transfer, mark end
```

**Evaluate** all captures of the run together:

```sh
python3 docs/channel-149/awdl_plan.py --marks marks.txt ch6.pcap ch149.pcap ch44.pcap
```

It prints, for each device, the windows named on 149, 44 and 6 in every step, what the Data Path State and Preferred
Channels say, and the data frames per channel. It was tested on frames made up for the test, not yet on a real capture;
stage 0 is also its first real use.

**Repeats.** iPhones change their plan by themselves, so one run proves nothing. Try each arm once. If
149 rises by at least 2 windows, repeat it to five runs, alternating with five control runs. An effect counts when at least four of five runs show it and no control does (by chance: about 2 %). An arm without
any change after three runs is dropped.

## Stages

### Stage 0: read the captures we already have

No radio, no new build. Run the script on the captures of 27 to 29 December and on the older one behind E3.

- Which two flags are missing in ours (E9)? For the one set around the start of a session, real-time (0x2000) is the candidate.
- What do our own frames say in the Social Channel Map, and what do the iPhone, the iPad and the real Mac say?
- Does any device here ever set Follow Channel Sequence, or send TLV 32 or 33?
- Does E3 hold, and what was different there?

A field that no device uses in our captures moves to the end of stage 3.

### Stage 1: two Apple devices, Kittiwake off

The upper limit: what Apple's own devices do between each other.

| Run | Real Mac's network | iPhone's network |
|---|---|---|
| 1a | 104 | 104 |
| 1b | 104 | none (Wi-Fi on) |
| 1c | 104 | **149** |
| 1d | **149** | **149** |

The network on 149 must come from an ordinary access point, for example a Linux machine, since our router does not offer 149 under
Germany and an Apple device may leave a personal hotspot. If not even 1d puts AWDL data on 149, H0 is likely, and stage 3
is cut down to one run with all fields together.

### Stage 2: Kittiwake on 149, today's driver

The existing trial switch `KittiwakeLinkAlias149`, off after every start. An administrator sets it; it takes effect when the
link next starts. Before each run, check in the driver's diagnostics that the link is on 149, and in the capture that **our
slots on 149 include slot 2**.

| Run | Switch | iPhone's network | Asks |
|---|---|---|---|
| 2a | off | 104 | Control |
| 2b | on | 104 | Is one shared window enough to start a transfer? (H2) |
| 2c | on | none | Does it adapt when it has no network to follow? (H2) |
| 2d | on | **149** | E3 with our radio really there (H1). **The most promising run** |

If our plan does not hold slot 2, the run says nothing about the iPhone. Then the first change to the driver is to hold
the iPhone's own 149 windows, and stage 2 is repeated.

### Stage 3: one field at a time

Needs a test build. Each change gets its own administrator's switch, off after every start, and works only while the radio is
on 149. The best set-up from stage 2 is the control.

| Run | Change in our frames | Why in this place |
|---|---|---|
| 3a | Social Channel Map: 6 and 149, as we really use them | Removes the contradiction (H3) |
| 3b | Real-time flag 0x2000, only while a transfer is running | Missing in ours, and the only field with a measured effect elsewhere (H4) |
| 3c | Preferred Channels (TLV 33): our real network, and 149 | Real devices send it, but never seen with 149 |
| 3d | Follow Channel Sequence 0x0080 | Meaning unknown; may describe the sender only |
| 3e | Everything that helped, together | Interaction |

If 3a to 3d each do nothing, 3e is still run once with all four, because H3 predicts exactly that.

### Stage 4: does it carry files?

Only with an arm that passed step 1. Five files of 50 MB in each direction, then one of 500 MB. Record speed, retries,
internet speed beside it, and faults of the card. Last, the iPad and Sidecar.

## What happens next

| Result | Then |
|---|---|
| Stage 0: one of the flags missing in ours is 0x2000 | 3b moves before 3a |
| Stage 0: the other missing flag is none of 3a to 3d | It gets a run of its own in stage 3, if it is true of us |
| 1c or 1d: AWDL data on 149 between Apple devices | H0 is refuted. Copy what the real Mac sends there, field by field |
| 1c and 1d: nothing on 149 | Stage 2 as planned; stage 3 only as 3e |
| 2b moves a file | One window is enough to start. Widen from there; stage 3 becomes tuning |
| 2d works, 2b and 2c do not | H1. AirDrop beside 104 then needs the iPhone on a network on 149. Useful to know, but not a general fix |
| 2b to 2d: the iPhone hears us (acknowledges) but keeps its plan | Stage 3 |
| 2b to 2d: the iPhone does not hear us | Check windows and signal first; not a result about the iPhone |
| Stage 3: no arm passes | 149 is closed for AWDL data here. Record it, and go on with channel 6 for the set-up and the router for the data ([section 4](../RESEARCH.md)) |

**Stop a run at once** if the card faults twice in the same arm, the network on 104 is lost for more than a minute, or the profile no longer
releases 149.

## Results

One line per run. Averages are windows of 16, from the script.

| Date | Run | iOS | iPhone on 149: idle / sheet / transfer | Data on 149, iPhone to Mac | File | Changed in the plan |
|---|---|---|---|---|---|---|
| – | – | – | – | – | – | – |

## Kurz auf Deutsch

**Frage:** Lässt sich ein iPhone unter deutschen Regeln dazu bringen, auf Kanal 149 zu antworten, wenn der
Router zum Beispiel auf 104 steht?

1. **Vorhandene Mitschnitte neu lesen**, ohne zu funken: Was steht in Social Channel Map, Echtzeit-Merkmal und Preferred Channels?
2. **Echter Mac und iPhone**, Kittiwake aus: Nutzen Apple-Geräte untereinander 149, wenn ihr WLAN dort liegt?
3. **Kittiwake auf 149** mit dem vorhandenen Versuchsschalter und dem iPhone: im WLAN auf 104, ohne WLAN, im WLAN auf 149.
4. **Erst danach ein Testtreiber**, der je ein Feld ändert.
5. **Übertragungen** in beide Richtungen, nur mit dem, was gewirkt hat.

Land und Funkregeln bleiben unangetastet, und unsere Rahmen nennen nur, was stimmt.
