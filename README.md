<p align="center">
  <img src="Assets/kittiwake-wordmark.svg" alt="Kittiwake — wireless driver for macOS" width="420">
</p>

<p align="center">
  <b>AirDrop and Wi-Fi at the same time, on an Intel Wi-Fi 7 card, on macOS Tahoe.</b><br>
  Intel BE200 · macOS 26 Tahoe · AWDL on channel 44 at 80 MHz beside your Wi-Fi network<br>
  <b>Planned:</b> macOS Golden Gate, more Intel cards, Wi-Fi 7 · <a href="#roadmap">see what is coming</a>
</p>

<p align="center">
  <img alt="status" src="https://img.shields.io/badge/status-Beta%201%2C%20private%20test-orange">
  <img alt="macOS" src="https://img.shields.io/badge/macOS-26.7.3%20(25G342)-blue">
  <img alt="card" src="https://img.shields.io/badge/card-Intel%20BE200-blue">
  <img alt="license" src="https://img.shields.io/badge/license-GPL--2.0-green">
</p>

> [!NOTE]
> **Thank you, NullMoth.** Kittiwake was developed on a laptop with an NVIDIA RTX 5090, and that
> machine runs macOS only because of the
> [NullMoth NVIDIA driver for macOS](https://github.com/nullmoth). Without that
> work there would be no Mac here to bring Wi-Fi and AirDrop to, and no Sidecar picture to send.

---

> [!IMPORTANT]
> **Beta 1, private test.** Everything below was measured on one test machine, in small
> tests. Your hardware may behave differently.

Kittiwake is a kernel extension for Intel Wi-Fi cards on macOS. It builds on
[AirportItlwm](https://github.com/OpenIntelWireless/itlwm) and adds **AWDL**, the
peer-to-peer Wi-Fi link that AirDrop runs on, on the **Intel BE200**.

The hard part is that the card has to serve two channels: your Wi-Fi network and AWDL
channel 44. The card's firmware switches between them by a schedule that Kittiwake sets.
While AirDrop is idle, about a fifth of the time goes to channel 44; during a transfer,
nearly all of it.

**What Kittiwake is not:** it is not an Apple driver, not a replacement for root
patching, and not yet a Wi-Fi 7 (802.11be / 6 GHz / MLO) driver.

The driver was developed with the help of AI.

**Contents:** [Read this first](#read-this-first) · [What works](#what-works) ·
[Known limitations](#known-limitations) · [Hardware and networks](#supported-hardware-and-networks) ·
[Requirements](#requirements) · [Install](#install) ·
[Reporting a problem](#reporting-a-problem) · [How it works](#how-it-works-in-short) ·
[Roadmap](#roadmap) · [Credits](#credits)

What we found out along the way, what worked and what did not: [docs/RESEARCH.md](docs/RESEARCH.md).

## Read this first

> [!WARNING]
> Kittiwake runs in the kernel. A bug can cause a kernel panic, a boot loop, or loss
> of Wi-Fi or Bluetooth. Always keep a known-good EFI on a USB stick and know how to
> boot it. Use at your own risk. There is no warranty of any kind (see [LICENSE](LICENSE)).

- **Do not load Kittiwake together with another Intel Wi-Fi kext** (itlwm, AirportItlwm
  or forks).
- **Test from a USB EFI first** before you replace your main EFI.
- **Before a macOS update**, switch back to your known-good EFI. Afterwards apply the OCLP
  root patches again; the installer stops until you have.

## What works

Measured on an Intel BE200 with macOS 26.7.3 (25G342), beside a Wi-Fi network on channel 36
at 80 MHz. **These are small tests:** single transfers, most of them 56 to 350 MB, mainly
with an iPhone 17 Pro. Short transfers are accurate to about ±15 %.

| Feature | Status | Notes |
|---|---|---|
| Finding devices, both directions | ✅ Works | Usually within seconds; up to about 25 s was measured. The phone must be unlocked. |
| Receiving from an iPhone | ✅ Works | 172 MB in 6 s (about 29 MB/s); 352 MB in 25 s (about 14 MB/s) |
| Sending to an iPhone | ✅ Works, slower than receiving | 56 MB in 10 s (about 6 MB/s); 310 MB in about 30 s (about 10 MB/s); 1.18 GB in about 105 s (about 11 MB/s) to a second phone |
| Sidecar without a cable | ✅ Works, experimental | An iPad as a second display. The picture can stutter, and connecting can take several tries. |
| AirPlay | ✅ Works, experimental | Tried beside router channels 36 and 104; the picture stutters |
| Handoff | ✅ Works | A web page open on the iPhone was taken over on the Mac |
| Photos and scans from the iPhone | ✅ Works | *Import from iPhone or iPad* on the Mac: take a photo, scan a document |
| Instant Hotspot | ✅ Works | |
| Continuity Camera (iPhone as a webcam) | ❌ Not yet | The iPhone did not appear as a camera in FaceTime |
| Universal Clipboard | ❌ Not yet | Copying on one device and pasting on the other did not work |
| Universal Control | ❌ Not yet | An iPad could not be used with the Mac's mouse and keyboard |
| Starts by itself after boot | ✅ Works | No helper tool and no terminal: the driver starts AirDrop when macOS asks for it |
| Wi-Fi stays connected | ✅ Works | It stayed up in the transfers of the release trials. With AirDrop on and idle: 227 Mbit/s down and 33.5 up, against 258 and 40.4 with AirDrop off |
| Wi-Fi off and on again | ✅ Works, slowly | It takes a while until the Mac is connected again |
| Wi-Fi 7 and 6 GHz | ❌ Not yet | The BE200 is a Wi-Fi 7 card, but this driver connects it with Wi-Fi 5 (802.11ac), on the test Mac with 80 MHz and a link rate of 867 Mbit/s |
| 80 MHz on AWDL | ✅ Works | Up to VHT MCS 9 with 2 streams |
| Recovery without a reboot | ✅ Works | After a fault of the card, the driver restarts it, joins the network again and brings AirDrop back, after a pause of 3 to 60 s |
| Several Apple devices nearby | 🧪 Partial | Two can exchange data with the Mac at a time; a third waits. Two phones sending at once worked |

**Compared with a Mac with an Apple card:** both were last compared on the same test set with
an earlier build. Kittiwake reached about half the speed in both directions. Sending
has become faster since; the comparison was not repeated.

## Known limitations

**Speed**

- **Wi-Fi 7 does not work yet,** although the card can do it. The driver uses Wi-Fi 5 (802.11ac).
- Wi-Fi is slow during a transfer: the network gets only the time AirDrop leaves. That is little
  until the transfer ends.
- **For the fastest internet, switch AirDrop off** in Control Center while you do not need it; the card then
  stays with your network. Measured with an earlier build: 258 Mbit/s with AirDrop off, 227 with
  it on and idle. With this release on channel 36: about 240 with the AirDrop window closed, about
  165 with it open. These are single tests.
- After AirDrop the internet can be slower for a few seconds at a time. This is the first thing to be
  fixed after the beta.
- Sending is slower than receiving. It packs several packets into one frame, but does not use
  A-MPDU aggregation yet.
- A second device reaches full speed only a few seconds after the first has gone quiet.
- When a phone leads both the Mac and a third device, sending to that third device starts
  slowly (4 to 9 MB/s was seen).

**Finding devices**

- The Mac lists fewer devices than a Mac with an Apple card: 7 against 11 in a room with twelve
  (measured on an earlier build). The card does not deliver the group messages of other
  devices, so a device is listed only once it has answered the Mac directly.
- With several devices nearby, the Mac and a phone can lose each other for a while when
  they swap roles. Turning AirDrop in Finder to *No One* and back to *Everyone* brings them back.
- An iPhone set to *Contacts Only* may not appear. Set it to *Everyone*.
- An entry in Finder can come and go about every 30 seconds, because macOS restarts its search.
- A phone was sometimes listed twice in Finder, mostly in the first half hour after a restart of
  the Mac. Transfers work.

**Wi-Fi interruptions**

- After AirDrop has run, leaving a network or moving to another access point restarts the
  Wi-Fi device: about five seconds without Wi-Fi. A transfer running at that moment ends.
  Devices are back in Finder within about a minute.
- In about half of the recorded boots (17 of 30) the first start of the card failed. It is
  repeated by itself, and Wi-Fi then comes up about 19 seconds later.

**Sidecar**

- An iPad as a second display, without a cable, is **experimental**. The driver has it switched on.
  The picture can stutter.
- It can take several tries to connect. Tip: leave Wi-Fi on the iPad switched on, but not connected to
  any network, for example with the Wi-Fi button in Control Center. The picture is better then, too.
- With a cable the iPad stays black.
- With an NVIDIA card it needs [NullMoth's driver](https://github.com/nullmoth) and an add-on,
  [LYSidecarFix-NV](https://github.com/KSLengYu/LYSidecarFix-NV), which the installer puts in place
  if you choose it, and takes out again. With other graphics cards it was not tested.

**AirPlay**

- **Experimental.** It worked beside router channels 36 and 104, but the picture stutters.

**Bluetooth**

- If Bluetooth finds nothing, switch it off and on again once. This was needed once in each of two starts
  with the bundled BlueToolFixup 2.7.9.

**After a macOS update**

- The bundled BlueToolFixup 2.7.9 fits only macOS 26.7.5 (25G450). On a newer build AirDrop will
  probably not work until there is a new version.

**Do not work yet:** Continuity Camera, Universal Clipboard and Universal Control. The causes have not been
looked into.

**Sleep and wake are not tested,** because the test Mac cannot sleep. If your Mac can: please tell us
whether Wi-Fi, Bluetooth and AirDrop are back after waking it. Save your open files first.

**Also not tested:** phone calls on the Mac. Mac to Mac was tried only in passing.

## Supported hardware and networks

| Card | PCI ID | Status |
|---|---|---|
| **Intel BE200** | 8086:272B | ✅ Wi-Fi and AirDrop |
| Intel AX210 | 8086:2725 | ⏳ AirDrop planned; Wi-Fi code inherited from upstream, not tested here |
| Intel BE202 | — | ⏳ AirDrop planned; Wi-Fi code inherited from upstream, not tested here |
| Other Intel cards | — | Inherited from upstream, not tested here |

| macOS | Status |
|---|---|
| 26.7.3 (25G342) | ✅ Tested |
| 26.7.5 (25G450) | ✅ Wi-Fi, and AirDrop in both directions; speed not measured again |
| Newer builds of macOS 26 | ⚠️ Accepted, not tested |
| Older builds, other macOS versions | ❌ Refused by the installer |

AirDrop, and Sidecar without a cable, need your router on **channel 36, 40 or 48 with at most 80 MHz**.
Normal Wi-Fi works on other channels too. The limit comes from the radio approval stored in the Intel
card, not only from this driver: in Germany the card may send on AirDrop's channel 44 only beside a
network on these channels. AirPlay also worked beside channel 104.

**Set your router to the country you are in.** The card takes the country from there. Only the German
setting was tried, and there only channels 36 and 104 (see the table below). Support for the USA is built in, but has
not been tried there yet. If something does not work, please send the logs with **Send logs…** in the
installer app, right after the problem and before a restart.

**In the USA** channels 36, 40 and 48 are the safe choice too. By calculation more should work there, but
nobody has tried it yet:

- AirDrop: every 5 GHz router channel except 149.
- Sidecar without a cable: router channels 36 to 48 or 153 to 161 with 80 MHz. Not 52 to 144, 165 or
  160 MHz.
- Not with a router on 2.4 or 6 GHz.

With other country settings than the USA:

| Your Wi-Fi network | AirDrop and Sidecar without a cable |
|---|---|
| Channel 36, 80 MHz | ✅ Tested |
| Channels 40 and 48; 20 or 40 MHz wide | ⏳ Expected from the code, not tested |
| Channel 44 | ❌ Not supported yet |
| Channels 52 and up | ❌ Does not work in this release. Tried on channel 104: Wi-Fi ran at about 260 Mbit/s, AirDrop did not work |
| Wider than 80 MHz | ❌ Not supported yet |
| 2.4 GHz | ❌ Does not start in this release; Wi-Fi works |
| Not connected to a network | ❌ Does not start in this release |
| 6 GHz, Wi-Fi 7, WPA3-SAE | ❌ Not supported yet |

### Firmware

Kittiwake loads Intel firmware **c109** (109.b165461c.0, `iwlwifi-gl-c0-fm-c0-c109.ucode`)
for the BE200, shipped unmodified inside the driver together with its PNVM file
(`iwlwifi-gl-c0-fm-c0.pnvm`).

## Requirements

An OpenCore setup that already runs macOS Tahoe, plus these:

| What | Why | From version |
|---|---|---|
| **[OCLP-CustoMac](https://github.com/kgp-macPro/OCLP-CustoMac)**, *Modern Wireless* root patches | macOS Tahoe no longer ships the Wi-Fi stack this driver plugs into. Without the patches Wi-Fi stays off. | 3.0.3 |
| **IOSkywalkFamily and IO80211FamilyLegacy**, from [OCLP-CustoMac](https://github.com/kgp-macPro/OCLP-CustoMac), with a Kernel → Block entry for Apple's `com.apple.iokit.IOSkywalkFamily` | The two older Wi-Fi kexts the driver links against. Both come before the driver in Kernel → Add. | 1.2.0, 1.0.0 |
| **[Lilu](https://github.com/acidanthera/Lilu)** | IntelBTPatcher and BlueToolFixup are Lilu plugins. Lilu comes before them in Kernel → Add. | 1.7.3 |
| **[IntelBluetoothFirmware and IntelBTPatcher](https://github.com/lshbluesky/IntelBluetoothFirmware)** | They load the Intel Bluetooth firmware and adapt macOS's Bluetooth driver to the chip. | 2.5.4 |
| **[BlueToolFixup](https://github.com/kgp-macPro/AirportItlwm-Tahoe/releases/tag/v2.1.0-beta.1)**, the Tahoe hotfix. On macOS build 25G450 the installer brings [version 2.7.9](docs/bluetooth/README.md), made for it, with the boot argument `-kgpble`; version 2.7.6 with that argument made a Mac hang at the start there. On 25G342 it adds the argument to 2.7.6, as a precaution not beside `NMTrust.kext` (NullMoth 3.4.1 or newer). On other builds it leaves the argument out | It lets macOS accept a Bluetooth controller that is not Apple's. | 2.7.6, on 25G450 2.7.9 |

Bluetooth must work for AirDrop to find devices. If it finds nothing, switch Bluetooth off and on again once.

The installer checks all of them before it writes anything. Missing or outdated root patches,
and missing Wi-Fi support kexts, stop the install. A missing or older Lilu or Bluetooth kext,
or an OpenCore older than 1.0.9, is a warning.

It offers to add the Wi-Fi support kexts, the Bluetooth kexts, the Block entries and the boot
argument itself. If you agree, it downloads the kexts from the projects above, accepts only
the exact files this release was tested with, and installs them together with the driver, after
the backup. You can leave out parts; without the Bluetooth parts AirDrop will probably not work,
and without the Wi-Fi support kexts Kittiwake is not installed. The root patches you apply yourself with OCLP-CustoMac; Lilu and OpenCore you
update yourself.

## If the Mac does not start

The installer adds **Start without Kittiwake** to the OpenCore menu. The Mac then starts with the
OpenCore configuration from before the installation, but without any Intel Wi-Fi driver: no Wi-Fi
and no AirDrop; Ethernet works as before. It stays that way until you choose **Start with
Kittiwake again** in the same menu. The OCLP root patches stay as they are.

## Install

Download the installer from the [Releases page](https://github.com/saeckl/kittiwake/releases).
Have a known-good EFI on a USB stick first, and know how to boot it.

### With the installer app

1. **Unzip the installer you received and open it.** It is not notarized by Apple, so macOS blocks
   it the first time. Allow it in System Settings → Privacy & Security with **Open Anyway**.
2. **Welcome** and **Read me:** see what Kittiwake needs, and accept the license.
3. **System check:** the app checks macOS, your Wi-Fi card, the requirements above, your
   OpenCore EFI and the free space. If the EFI is not mounted, macOS asks for your administrator
   password. With several OpenCore EFIs, you choose one; the app never guesses.
   - If Kittiwake is already installed, you see both builds and can update, repair or remove it.
   - If another Intel Wi-Fi driver is installed, nothing happens unless you choose **Overwrite**.
4. **Choose:** the beta has one driver, the beta driver, so there is nothing to pick. The finished
   release will offer a normal and a debug driver.
5. **Review:** look at every planned change, then click **Install**.
6. **Install:** the app backs up your whole `EFI` folder and compares the copy with the original.
   Only then does it add the driver and update `config.plist`.
7. **Done:** click **Close and Restart**; macOS may ask once whether Kittiwake may do that. Then set AirDrop in Finder to *Everyone* and check that nearby devices
   appear.

**To undo it:** **Rollback…** in the **Installer** menu restores a backup of the EFI. **Remove…** on
the **System check** page removes only Kittiwake and its entries in `config.plist`, and switches the
Wi-Fi driver you had before on again. After **Start without Kittiwake** the installer offers that
by itself when you open it. If the Mac
no longer starts, boot from your USB stick and use **Rollback…** there.

### In the terminal

The app contains the same installer as a script. Look first; this writes nothing:

```sh
cd Kittiwake-Installer-0.1.0.app/Contents/Resources
sudo ./kittiwake-install --dry-run
```

Then install, and restart the Mac:

```sh
sudo ./kittiwake-install
```

| Command | What it does |
|---|---|
| `sudo ./kittiwake-install --rollback` | Restores the newest verified backup |
| `sudo ./kittiwake-install --rollback --original` | Restores the state before Kittiwake |
| `sudo ./kittiwake-install --remove` | Backs up the EFI, removes Kittiwake and switches the earlier Wi-Fi driver on again |
| `./kittiwake-install --check-deps` | Checks the requirements only |

Backups are in `/Library/Application Support/Kittiwake/backups/`. `./kittiwake-install --help`
lists every option. What it does for Sidecar with an NVIDIA card:
[`docs/SIDECAR-NVIDIA.md`](docs/SIDECAR-NVIDIA.md).

### By hand, without the installer

`Kittiwake-0.1.0-manual.zip` on the release page holds the driver, the adapted BlueToolFixup, and the
Sidecar add-on for NVIDIA cards with its script. `README.txt` in it explains each step, in German in
`LIESMICH.txt`.

### Building the driver

This repository holds the source of the driver, in [`src/`](src/). Run [`./build.sh`](build.sh) with a
full Xcode. The source of the installer app is not published yet.

## Reporting a problem

**Save or send the logs right after the problem, before restarting the Mac.** A restart
deletes the driver's diagnostic data. Until 15 January 2027 this beta keeps data about transfers and
restarts in memory, without addresses or names; after that it keeps errors only. If the Sidecar picture
froze or stuttered, send the logs on the same day: macOS keeps its own notes about it for about a day only.

1. In the installer app, click **Send logs…**, or **Save logs…** to get a zip on your Desktop. If
   you know when the problem happened, set the time. Under **What happened?** you can describe it.
2. Look through the zip. You can add up to four screenshots.
3. Report what you did, your access point's channel and width, your **tester ID**
   (`KW-XXXX-XXXX`) and, if you sent the logs, the **receipt** (`KWR-XXXX-XXXX`), as an
   [issue on GitHub](https://github.com/saeckl/kittiwake/issues) or on Discord.

**No internet on this Mac?** **Save logs…** also writes an encrypted `.kwlog` file. Upload it from
another device at [kittiwake-wifi.de](https://kittiwake-wifi.de).

### What happens to your data

- **What is in the logs:** macOS version, Mac model, card ID, start and login time, the
  driver's version, status values and diagnostic data, your AirDrop setting, whether an Apple
  Account is signed in (yes or no), when macOS found or lost devices for AirDrop (times only),
  when the Sidecar picture stood still or was slow in the last 24 hours (times and numbers only; a
  FaceTime call can show up there too),
  what the installer checked and did, and your note.
- **What is removed on your Mac:** known forms of addresses, network and device names, serial
  numbers, user names and Apple IDs. No filter knows every form, so look before you share.
- **Screenshots are not filtered.** Hidden data such as the place is removed and only the time
  the file was made is kept, but names and
  pictures in them stay visible.
- **Sending is your choice, every time.** Nothing is sent until you agree. The logs are encrypted on
  your Mac, and only the maintainer can read them. The app cannot take back what was sent.
- **The server deletes uploaded logs after 90 days.** It keeps your IP address for one hour, in memory only,
  to limit the number of uploads.
- **The tester ID** is derived one-way from the Mac's hardware ID and cannot be turned back into it. It
  stays the same, so it links your reports to each other.

Technical details: [`docs/LOG-UPLOAD.md`](docs/LOG-UPLOAD.md). In the terminal:
`./kittiwake-install --save-logs`.

### Auf Deutsch

**Sichere oder sende die Logs direkt nach dem Problem, noch vor dem Neustart.** Ein Neustart des
Mac löscht die Diagnosedaten. Bis zum 15. Januar 2027 behält diese Beta Daten über Übertragungen
und Neustarts im Arbeitsspeicher, ohne Adressen oder Namen; danach nur noch Fehler. Ist das Bild bei
Sidecar stehen geblieben oder hat geruckelt, dann sende die Logs noch am selben Tag: macOS behält
seine eigenen Notizen dazu nur etwa einen Tag.

- **Senden oder sichern:** Klicke in der App auf **Logs senden …** oder auf **Logs sichern …**.
  Unter **Was ist passiert?** kannst du das Problem beschreiben. Gesendet wird erst, wenn du zustimmst.
- **Vorher ansehen:** Bekannte persönliche Daten werden entfernt, aber kein Filter kennt jede Form.
  **Bildschirmfotos werden nicht gefiltert:** Namen und Bilder bleiben sichtbar.
- **Verschlüsselt:** Nur der Maintainer kann die Logs lesen. Der Server löscht sie nach 90 Tagen und
  behält deine IP-Adresse eine Stunde lang, nur im Arbeitsspeicher. Zurückholen kann die App
  Gesendetes nicht.
- **Kein Internet auf diesem Mac?** Lade die `.kwlog`-Datei auf einem anderen Gerät unter
  [kittiwake-wifi.de](https://kittiwake-wifi.de) hoch.
- **Im Bericht angeben:** deine Tester-ID (`KW-XXXX-XXXX`) und die Quittung (`KWR-XXXX-XXXX`). Die
  Tester-ID bleibt gleich und verbindet so deine Berichte.

**Security problems:** please report them privately, not as a public issue, with GitHub's
[private report form](https://github.com/saeckl/kittiwake/security/advisories/new). Only the maintainer sees it.
You need a GitHub account.

## How it works, in short

- **AWDL on the air.** Kittiwake speaks Apple's AWDL protocol to other devices, and nothing else.
  macOS's own AWDL stack decides who leads and what is offered; the driver supplies the radio side.
- **The firmware keeps the time.** The carrier is the firmware's Wi-Fi Aware (NAN) scheduling
  function. The driver gives it a schedule of 32 slots (about half a second) that says when the
  radio is on channel 44, and widens or narrows it by need. An AWDL cycle is 16 slots of 64 TU
  (about one second), so the schedule repeats twice in each.
- **Wide where it can be.** The AWDL link runs at 80 MHz. It falls back to 20 MHz for a
  time when the card refuses the wide setting or after the network was left.
- **Only at the right time.** A frame goes out only in a slot that the other device announced and
  the Mac's own schedule holds.
- **Only what was really heard.** The system is handed only what a device really sent, and for two
  minutes at most.

What we found out along the way, what worked and what did not: [docs/RESEARCH.md](docs/RESEARCH.md).

## Roadmap

What we want to work on, roughly in this order. None of it is finished, and there are no dates.

1. No slower internet for a few seconds at a time after AirDrop
2. macOS Golden Gate: Wi-Fi and AirDrop there too. The driver has not been tried on it yet
3. AirDrop with the router on channels such as 104, by way of channel 6. First trials moved some
   data, but not reliably; see [the research notes](docs/RESEARCH.md)
4. Faster and more reliable reconnecting after Wi-Fi was switched off and on: report a network
   search as finished only when it is, take over a new Wi-Fi address without restarting the card,
   and sign off from the router before switching off. Two things seen when joining belong here too:
   macOS sometimes asks again for the password of a known network, and the Mac sometimes picks
   2.4 GHz although 5 GHz is in range
5. Sidecar: connect at the first try, a smooth picture, and Sidecar with a cable
6. AirPlay: a smooth picture
7. More Apple devices at once: list and serve as many as a Mac does
8. Keep Wi-Fi connected without a device restart when the Mac moves to another access point
   after AirDrop
9. Faster sending with A-MPDU aggregation
10. Start at boot without the failed first attempt
11. Continuity Camera, Universal Clipboard and Universal Control
12. AirDrop and Sidecar: prove them in the USA, and more router channels
13. Other cards: AX210 and BE202 first
14. Later: Wi-Fi 7, 6 GHz and WPA3

## Credits

- **[NullMoth](https://github.com/nullmoth)**: made macOS run on this Intel hardware with NVIDIA graphics in the
  first place. Without that work there would be no Mac here to bring Wi-Fi and
  AirDrop to. Thank you.
- **[zxystd and OpenIntelWireless](https://github.com/OpenIntelWireless/itlwm)**: itlwm
  and AirportItlwm, the foundation of this driver.
- **[AirportItlwm-Tahoe](https://github.com/kgp-macPro/AirportItlwm-Tahoe)** by KGP
  and contributors: the Tahoe port, BE200 support and AppleVTD DMA paths that
  Kittiwake starts from.
- **[ForbiddenItlwm](https://github.com/retropineaple/ForbiddenItlwm)**: showed that
  AWDL on Intel cards is possible. It was studied as a reference; no code was copied.
- **[Secure Mobile Networking Lab (SEEMOO), TU Darmstadt](https://owlink.org)**:
  the published research on AWDL and AirDrop that made the protocol understandable.
  No OWL source code was used.
- **Linux iwlwifi, OpenBSD iwx/net80211, Acidanthera**, and everyone credited in the
  [upstream README](docs/UPSTREAM_README.md).
- Made possible with AI.

## License

- **Kittiwake:** [GPL-2.0](LICENSE). Some new files are GPL-2.0-or-later; see their headers.
- **Intel Wi-Fi firmware:** Intel's redistribution license. It is shipped unmodified,
  with its license text.
- **Bluetooth kexts** (separate projects): IntelBluetoothFirmware/IntelBTPatcher are
  GPL-3.0; BlueToolFixup is under its own project's license. They are not part of
  this repository.

Kittiwake is not affiliated with or endorsed by Apple Inc. or Intel Corporation.
AirDrop, Mac, macOS and iPhone are trademarks of Apple Inc. Intel is a trademark of
Intel Corporation.
