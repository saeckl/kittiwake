# Credits

Kittiwake stands on the work of many people. This list matches the credits in the
[README](README.md) and adds where each part of this repository comes from.

## Special thanks

- **[NullMoth](https://github.com/nullmoth)**: made macOS run on this Intel hardware with NVIDIA graphics in the
  first place. Without that work there would be no Mac here to bring Wi-Fi and
  AirDrop to.

## Foundation

- **[zxystd and OpenIntelWireless](https://github.com/OpenIntelWireless/itlwm)**:
  itlwm and AirportItlwm, the foundation of this driver. The source in [`src/`](src/)
  keeps their copyright headers, and the bundle identifier `com.zxystd.AirportItlwm`.
- **[AirportItlwm-Tahoe](https://github.com/kgp-macPro/AirportItlwm-Tahoe)** by KGP
  and contributors: the Tahoe port, BE200 support and AppleVTD DMA paths that
  Kittiwake starts from, including the work of its contributors (among them gsfront
  for BE200 HE support and laobamac for the HE reference). Their full credits are in
  [their repository](https://github.com/kgp-macPro/AirportItlwm-Tahoe).

## References

- **[ForbiddenItlwm](https://github.com/retropineaple/ForbiddenItlwm)**: showed that
  AWDL on Intel cards is possible. It was studied as a reference; no code was copied.
- **[Secure Mobile Networking Lab (SEEMOO), TU Darmstadt](https://owlink.org)**: the
  published research on AWDL and AirDrop that made the protocol understandable. No
  OWL source code was used.

## Inherited code and notices

- **[LYSidecarFix-NV](https://github.com/KSLengYu/LYSidecarFix-NV)** by KSLengYu, Apache License 2.0:
  the installer carries a build with one changed line, for Sidecar with an NVIDIA card. It is a program
  of its own and not part of the driver, see [`docs/SIDECAR-NVIDIA.md`](docs/SIDECAR-NVIDIA.md).
- **BlueToolFixup** (Acidanthera, with the Intel changes of AirportItlwm-Tahoe): the installer
  carries a build for macOS 25G450, see [`docs/bluetooth/`](docs/bluetooth/README.md).

- **Linux iwlwifi, OpenBSD iwx/net80211, Acidanthera** (MacKernelSDK, with Apple headers under the
  [APSL 2.0](src/MacKernelSDK/LICENSE.txt)), and everyone
  credited in the [upstream README](docs/UPSTREAM_README.md).
- **Intel** for the Wi-Fi firmware in `src/itlwm/firmware/`, shipped unmodified under
  [Intel's redistribution license](src/iwlwifi-firmware-license)
  (BE200: [`LICENSE.Intel`](src/itlwm/firmware/be200-gl92/LICENSE.Intel)).

## Development

- Made possible with AI.

Kittiwake is not affiliated with or endorsed by Apple Inc., Intel Corporation, or any
of the projects named here.
