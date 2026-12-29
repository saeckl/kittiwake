#!/bin/zsh
# SPDX-License-Identifier: GPL-2.0
#
# build.sh - build the Kittiwake kext (release and/or debug) from src/.
#
# Usage:
#   ./build.sh [release|debug|all] [--dry-run]
#
# Output:
#   build/<variant>/products/Release/Tahoe/AirportItlwm.kext
#   build/<variant>/Kittiwake-<version>-<variant>.zip and build/SHA256SUMS
#
# The build flags and MODULE_VERSION come from driver.json, which also names the kext
# of the release. A build with the same toolchain gives the same code as that kext and
# a UUID of its own.
#
# Requirements: a full Xcode with the macOS 26 SDK (xcode-select must point at it).
# The firmware is already embedded in src/include/FwBinary.cpp, so the fw_gen step
# is a no-op and no Python is needed for a normal build.
#
# This script never installs or loads anything. It writes under build/ only.

set -euo pipefail

repo=${0:A:h}
cd -- "$repo"
build_info=driver.json

variant=${1:-all}
dry_run=false
for arg in "$@"; do
  [[ $arg == --dry-run ]] && dry_run=true
done
[[ $variant == --dry-run ]] && variant=all

case $variant in
  release|debug|all) ;;
  *) print -u2 "usage: $0 [release|debug|all] [--dry-run]"; exit 2 ;;
esac

# build_value KEY: print a value of driver.json, or fail when it is absent.
build_value() { plutil -extract "$1" raw -o - "$build_info"; }
release_version=$(build_value version)
[[ $release_version =~ '^[0-9]+(\.[0-9]+){1,2}$' ]] || { print -u2 "Invalid release version"; exit 1; }

# Build flags of the released driver. The AWDL feature switches live in the
# source; changing these flags changes the driver.
# @SRCROOT@ stands for the source root of the build; xcodebuild wants its spaces escaped.
released_cflags=(${=$(build_value other_cflags)})
released_cflags=("${released_cflags[@]//@SRCROOT@/${repo// /\\ }/src}")
module_version=$(build_value module_version)

# The debug variant keeps the optimised Release configuration (the kernel stack
# budget is checked against optimised frames) and adds KITTIWAKE_DEBUG for the source.
debug_defines=(
  -DKITTIWAKE_DEBUG=1
)

# build_one NAME FLAG...: build the kext with these compiler flags into build/NAME.
build_one() {
  local name=$1; shift
  local out="$repo/build/$name"
  local cflags="${(j: :)@}"
  local cmd=(
    xcodebuild -project src/itlwm.xcodeproj
    -scheme AirportItlwm-Tahoe -derivedDataPath "$out/DerivedData"
    -disableAutomaticPackageResolution -skipPackageUpdates -configuration Release ARCHS=x86_64
    MODULE_VERSION="$module_version"
    "OTHER_CFLAGS=$cflags"
    SYMROOT="$out/products" OBJROOT="$out/intermediates"
    SHARED_PRECOMPS_DIR="$out/precompiled"
    MODULE_CACHE_DIR="$out/module-cache" CLANG_MODULE_CACHE_PATH="$out/module-cache"
    CODE_SIGNING_ALLOWED=NO CODE_SIGNING_REQUIRED=NO
    build
  )
  print "==> $name"
  print -r -- "   " ${(q-)cmd}
  $dry_run && return 0

  mkdir -p "$out"
  if ! "${cmd[@]}" > "$out/build.log" 2>&1; then
    tail -n 40 "$out/build.log" >&2
    print -u2 "build failed: see $out/build.log"
    return 1
  fi
  local executable="$out/products/Release/Tahoe/AirportItlwm.kext/Contents/MacOS/AirportItlwm"
  [[ -f $executable ]] || { print -u2 "no kext produced at $executable"; return 1; }
  # Debugging symbols name the folders of this Mac, and a release goes without them.
  strip -S "$executable"
  print "    $(shasum -a 256 "$executable" | cut -d' ' -f1)  $name"
}

# Sanity checks before spending minutes in xcodebuild.
[[ -f src/itlwm.xcodeproj/project.pbxproj ]] || { print -u2 "src/ is missing"; exit 1; }
[[ -s src/include/FwBinary.cpp ]] || print -u2 "warning: src/include/FwBinary.cpp missing; fw_gen will need python3"
if ! $dry_run; then
  command -v xcodebuild >/dev/null || { print -u2 "xcodebuild not found"; exit 1; }
fi

if [[ $variant == release || $variant == all ]]; then build_one release "${released_cflags[@]}"; fi
if [[ $variant == debug   || $variant == all ]]; then build_one debug "${released_cflags[@]}" $debug_defines; fi

if ! $dry_run; then
  # Package each kext like a release asset, beside its build, and list the hashes.
  : > build/SHA256SUMS
  for edition in release debug; do
    kext="build/$edition/products/Release/Tahoe/AirportItlwm.kext"
    [[ -d $kext ]] || continue
    zip="build/$edition/Kittiwake-$release_version-$edition.zip"
    rm -f "$zip"
    ditto -c -k --keepParent "$kext" "$zip"
    shasum -a 256 "$zip" "$kext/Contents/MacOS/AirportItlwm" >> build/SHA256SUMS
  done
  cat build/SHA256SUMS
  print "The kext of the release is named in $build_info. A build differs from it in the UUID."
fi
