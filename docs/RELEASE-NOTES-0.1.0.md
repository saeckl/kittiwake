# Kittiwake 0.1.0, Beta 1

Wi-Fi and AirDrop for the Intel BE200 on macOS Tahoe. This is a beta: keep a USB stick with an
EFI that starts your Mac.

**Tested on** an Intel BE200 with macOS 26.7.5 (25G450): Wi-Fi, Bluetooth, and AirDrop in both
directions.

**Set up your router**

- AirDrop, and Sidecar without a cable, need the router on **channel 36, 40 or 48 with at most 80 MHz**.
  Channel 44 is not supported yet. Normal Wi-Fi works on other channels too. The limit comes from the
  radio approval of the Intel card, not only from this driver.
- Set the router to the country you are in. The card takes the country from there.
- Only the German setting was tried: AirDrop works on channel 36, and not on channel 104, where Wi-Fi itself is fine. Channels 40 and 48 should work, but were not tested.
  Support for the USA is built in, but has not been tried there yet. By calculation AirDrop should
  also work there with other 5 GHz router channels, except 149. If something does not work,
  please send the logs with **Send logs…** in the installer, right after the problem and before a restart.

**Also works:** Handoff of web pages, photos and document scans from the iPhone on the Mac, and Instant
Hotspot. **Not yet:** Continuity Camera, Universal Clipboard and Universal Control.

**Wi-Fi 7 does not work yet,** although the card can do it. The driver uses Wi-Fi 5 (802.11ac).

**Not tested: sleep and wake,** because our test Mac cannot sleep. If yours can, please tell us whether
Wi-Fi, Bluetooth and AirDrop are back after waking it. Save your open files first.

**If Bluetooth finds nothing,** switch it off and on again once. AirDrop needs Bluetooth to find devices.

**Project page and reports:** [github.com/saeckl/kittiwake](https://github.com/saeckl/kittiwake)

**Experimental**

- **Sidecar:** an iPad as a second display, without a cable. It can take several tries to
  connect, and the picture can stutter. It works better with Wi-Fi on the iPad switched on, but not
  connected to any network, for example with the Wi-Fi button in Control Center. With a cable the iPad
  stays black. With an NVIDIA card, choose the add-on for Sidecar in the installer.
- **AirPlay:** it works, also beside router channel 104, but the picture stutters.

Both are on the list of open work. More in [Known limitations](https://github.com/saeckl/kittiwake#known-limitations).

**For the fastest internet,** switch AirDrop off in Control Center while you do not need it.

**Known:** after AirDrop the internet can be slower for a few seconds at a time. This is the first thing
to be fixed after the beta.

**Do not update macOS yet** if you need AirDrop. The Bluetooth kext in this release fits only
macOS 26.7.5 (25G450).

**Files**

| File | What for |
|---|---|
| `Kittiwake-Installer-0.1.0.zip` | The installer. This is all most people need. |
| `Kittiwake-0.1.0-manual.zip` | For an installation by hand, without the installer: the driver, the adapted Bluetooth kext (only for macOS 26.7.5, 25G450), the Sidecar add-on for NVIDIA cards with its script, and instructions |
| `BlueToolFixup-2.7.9-25G450-source.zip` | The source code of the adapted Bluetooth kext (GPL-2.0) |

The source code of the driver is in this repository, in `src/`. A build from it gives the same code as
the driver in this release, with a UUID of its own.

If the Mac hangs at the start, choose **Start without Kittiwake** in the OpenCore menu. When you
open the installer then, it offers to remove Kittiwake and to switch your earlier Wi-Fi driver on
again.

## Auf Deutsch

WLAN und AirDrop für die Intel BE200 unter macOS Tahoe. Das ist eine Beta: Halte einen USB-Stick
mit einer EFI bereit, von der dein Mac startet.

**Getestet** mit einer Intel BE200 unter macOS 26.7.5 (25G450): WLAN, Bluetooth und AirDrop in beide
Richtungen.

**Router einstellen**

- AirDrop und Sidecar ohne Kabel brauchen den Router auf **Kanal 36, 40 oder 48 mit höchstens 80 MHz**.
  Kanal 44 wird noch nicht unterstützt. Normales WLAN geht auch auf anderen Kanälen. Der Grund ist die
  Funkzulassung der Intel-Karte, nicht nur unser Treiber.
- Stell im Router das Land ein, in dem du bist. Die Karte übernimmt es von dort.
- Erprobt ist nur die deutsche Einstellung: AirDrop geht auf Kanal 36 und nicht auf Kanal 104, WLAN selbst läuft dort gut. Kanal 40 und 48 müssten gehen, sind aber nicht
  getestet. Die Unterstützung für die USA ist eingebaut, aber dort noch nicht erprobt. Rechnerisch
  müsste AirDrop dort auch mit anderen 5-GHz-Kanälen des Routers gehen, außer 149. Wenn etwas
  nicht geht, schick uns bitte die Logs mit **Logs senden…** im Installer, gleich nach dem Problem und
  noch vor einem Neustart.

**Geht auch:** Webseiten vom iPhone übernehmen (Handoff), Fotos und Dokumentenscans vom iPhone am Mac
und Instant Hotspot. **Geht noch nicht:** Integrationskamera, gemeinsame Zwischenablage und das iPad mit
Maus und Tastatur des Mac steuern.

**Wi-Fi 7 geht noch nicht,** obwohl die Karte es kann. Der Treiber nutzt Wi-Fi 5 (802.11ac).

**Nicht getestet: der Ruhezustand,** weil unser Testrechner keinen kann. Wenn deiner es kann, sag uns bitte,
ob WLAN, Bluetooth und AirDrop nach dem Aufwachen wieder da sind. Sichere vorher offene Dateien.

**Falls Bluetooth nichts findet,** schalte es einmal aus und wieder ein. AirDrop braucht Bluetooth, um Geräte
zu finden.

**Projektseite und Meldungen:** [github.com/saeckl/kittiwake](https://github.com/saeckl/kittiwake)

**Experimentell**

- **Sidecar:** ein iPad als zweiter Bildschirm, ohne Kabel. Der Aufbau kann mehrere Anläufe
  brauchen, und das Bild kann ruckeln. Es läuft besser, wenn das WLAN am iPad eingeschaltet, aber mit
  keinem Netz verbunden ist, etwa über das WLAN-Symbol im Kontrollzentrum. Mit Kabel bleibt das iPad
  schwarz. Mit einer NVIDIA-Karte wählst du im Installer den Zusatz für Sidecar aus.
- **AirPlay:** Es funktioniert, auch neben Router-Kanal 104, das Bild ruckelt aber.

An beidem wird weiter gearbeitet. Mehr dazu unter [Known limitations](https://github.com/saeckl/kittiwake#known-limitations) (auf Englisch).

**Für das schnellste Internet** schalte AirDrop im Kontrollzentrum aus, solange du es nicht brauchst.

**Bekannt:** Nach AirDrop kann das Internet zeitweise für einige Sekunden langsamer werden. Das wird nach
der Beta als Erstes behoben.

**Mach noch kein macOS-Update**, wenn du AirDrop brauchst. Der Bluetooth-Kext in diesem Release passt
nur zu macOS 26.7.5 (25G450).

**Dateien**

| Datei | Wofür |
|---|---|
| `Kittiwake-Installer-0.1.0.zip` | Der Installer. Mehr brauchen die meisten nicht. |
| `Kittiwake-0.1.0-manual.zip` | Für die Installation von Hand, ohne Installer: der Treiber, der angepasste Bluetooth-Kext (nur für macOS 26.7.5, 25G450), der Sidecar-Zusatz für NVIDIA-Karten mit seinem Skript und eine Anleitung |
| `BlueToolFixup-2.7.9-25G450-source.zip` | Der Quellcode des angepassten Bluetooth-Kexts (GPL-2.0) |

Der Quellcode des Treibers liegt in diesem Repository im Ordner `src/`. Ein Bau daraus ergibt denselben
Code wie der Treiber in diesem Release, nur mit einer eigenen UUID.

Bleibt der Mac beim Start hängen, wähle im OpenCore-Menü **Start without Kittiwake**. Öffnest du
danach den Installer, bietet er an, Kittiwake zu entfernen und deinen früheren WLAN-Treiber wieder
einzuschalten.
