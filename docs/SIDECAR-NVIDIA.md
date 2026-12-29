# Sidecar with an NVIDIA card (experimental)

The installer brings a small library that lets Sidecar use the video
encoder of an NVIDIA card with NullMoth's driver. It is work of
[KSLengYu](https://github.com/KSLengYu/LYSidecarFix-NV) under the Apache License 2.0, with one
changed line, and stays separate from the driver, which is under GPL-2.0. The library, its source and
its license are in the folder `Sidecar-NVIDIA` of `Kittiwake-<version>-manual.zip`, with a script and
instructions for doing the same by hand.

What the installer does with `--sidecar`, and takes back without it, with `--remove`, and with a
rollback to a state without it:

- the boot argument in `config.plist`. The driver does not need it: it has
  Sidecar switched on, and only `kittiwakellw=0` keeps it off. The installer uses it to tell whether a
  backup had the add-on. The app offers `--sidecar` only on a Mac that the add-on is for;
- only with an NVIDIA card, NullMoth's driver and the `libnvencvt.dylib` this release knows: that file
  is replaced by the library, the original stays beside it as `libnvencvt_user.dylib`, and a copy goes
  to `/Library/Application Support/Kittiwake/sidecar`;
- with it, `NVMTL_NVENCVT=1` in `/Library/GPUBundles/nvmtl/nvrm610.conf`, and
  `/Library/LaunchDaemons/de.kittiwake.sidecar-nv.plist`, which sets one switch of the graphics driver
  (`debug.nvaccel_pageoff_unlocked_wait=1`) at each start.

An update of NullMoth's driver can replace the library. Install Kittiwake with Sidecar again then.
