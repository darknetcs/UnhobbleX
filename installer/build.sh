#!/usr/bin/env bash
# Builds the UnhobbleX setup program with NSIS. It runs on Linux, and on macOS or Windows with makensis installed.
# Usage: installer/build.sh <package folder> [output file]
#   The package folder has the layout of the release ZIP: UnhobbleX.exe, LICENSE, README.md,
#   THIRD_PARTY_NOTICES.txt and the UnhobbleX-files folder.
#   The version comes from release.json in the package folder. Without that file, set VERSION and FILE_VERSION
#   (for example VERSION=0.0.1 FILE_VERSION=0.0.1.0).
#   The default output file is UnhobbleX-Setup-<version>.exe in the current folder.
# Needs: makensis (NixOS: nix-shell -p nsis).
set -euo pipefail

if [ $# -lt 1 ] || [ $# -gt 2 ]; then
    echo "Usage: $0 <package folder> [output file]" >&2
    exit 2
fi
here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
package="$(cd "$1" && pwd)"

command -v makensis >/dev/null || { echo "makensis is missing. Install NSIS first (NixOS: nix-shell -p nsis)." >&2; exit 1; }

for file in UnhobbleX.exe LICENSE README.md THIRD_PARTY_NOTICES.txt \
            UnhobbleX-files/SceneCatalog.json UnhobbleX-files/loader/PhysXLoader.dll UnhobbleX-files/assets/branding/unhobblex.ico; do
    [ -f "$package/$file" ] || { echo "The package folder has no $file." >&2; exit 1; }
done

info="$package/release.json"
if [ -f "$info" ]; then
    : "${VERSION:=$(sed -n 's/.*"version": *"\([^"]*\)".*/\1/p' "$info" | head -n 1)}"
    : "${FILE_VERSION:=$(sed -n 's/.*"file_version": *"\([^"]*\)".*/\1/p' "$info" | head -n 1)}"
fi
[ -n "${VERSION:-}" ] || { echo "The version is unknown. Put release.json in the package folder, or set VERSION." >&2; exit 1; }
: "${FILE_VERSION:=$VERSION.0}"

out="${2:-$PWD/UnhobbleX-Setup-$VERSION.exe}"
case "$out" in /*) ;; *) out="$PWD/$out" ;; esac

makensis -V2 -INPUTCHARSET UTF8 \
    "-DPACKAGE=$package" "-DVERSION=$VERSION" "-DFILE_VERSION=$FILE_VERSION" "-DOUTFILE=$out" \
    "$here/UnhobbleX-Setup.nsi"
echo "Built $out"
