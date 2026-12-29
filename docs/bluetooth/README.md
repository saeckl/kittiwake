# BlueToolFixup 2.7.9 for macOS 26.7.5 (25G450)

A Lilu plugin by Acidanthera, with the Intel changes of
[AirportItlwm-Tahoe](https://github.com/kgp-macPro/AirportItlwm-Tahoe), GPL-2.0. This build
differs from theirs in one point: what `-kgpble` changes in `bluetoothd` was worked out
beforehand for macOS build 25G450, so the kext no longer reads that file from disk early in the
start of the Mac. A Mac on 25G450 with version 2.7.6 hung while starting; with this build it starts.

Every change is bound to the code signature hash of `bluetoothd` and to the hash of each page. On
another macOS build they do not match, and the kext leaves these changes out; the rest of
BlueToolFixup works as before. That follows from the source and has not been tried on a Mac.
Each further macOS build needs a new plan and a new build.

- `BlueToolFixup-2.7.9-25G450.zip`: the kext with its licenses. The installer app has it built in, and the
  release page has it in `Kittiwake-<version>-manual.zip`.
- `BlueToolFixup-2.7.9-25G450-source.zip`: its complete source, on the same release page. A
  build from this archive gives the same kext apart from its random UUID.
- `BlueToolFixup-2.7.9-25G450.patch`: the changes to the source, on commit
  `4f9bcf863fee87c34de1c4c0f00cbde317e9cbdc` (tag `v2.1.0-beta.1`) of the repository above.
- `make-plan.cpp`: prints `plan25G450.inc` from `/usr/sbin/bluetoothd`. Compile it with
  `clang++ -std=c++17 -I bluetooth/BlueToolFixup-Intel`.

Build, in a checkout of that commit with the patch applied and committed:

```sh
python3 tools/bluetooth-intel/BUILD_BLE_PROFILES.py \
  --lilu-sdk third_party/Lilu-1.7.2-SDK/Lilu.kext --out <new folder>
```
