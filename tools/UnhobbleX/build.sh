#!/usr/bin/env bash
# Builds UnhobbleX.exe on Linux with Mono, from the same sources and with the same switches as build.bat.
# This is for development and for building the setup program (installer/build.sh). Release builds stay on Visual Studio:
# the exe that mcs writes has not been compared with the one that Roslyn writes.
# Usage: build.sh [output file]    The default output file is UnhobbleX.exe next to this script.
# Needs: mcs from Mono (NixOS: nix-shell -p mono). Set CSC to use another compiler.
# Like build.bat, it uses the UNHOBBLEX_RELEASE_INFO environment variable (a source file with version attributes).
set -euo pipefail

here="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
root="$(cd "$here/../.." && pwd)"
out="${1:-$here/UnhobbleX.exe}"
case "$out" in /*) ;; *) out="$PWD/$out" ;; esac
compiler="${CSC:-mcs}"
command -v "$compiler" >/dev/null || { echo "$compiler is missing. Install Mono first (NixOS: nix-shell -p mono)." >&2; exit 1; }

sources=(UnhobbleX.cs LaunchGuard.cs Benchmarks.cs BenchmarkVideo.cs RunExplanation.cs Games.cs Cli.cs Mafia2Profile.cs Cores.cs Scenes.cs Overlay.cs OverlayPicker.cs Modes.cs Shortcuts.cs MiniGame.cs DataFolder.cs)
extra=()
[ -z "${UNHOBBLEX_RELEASE_INFO:-}" ] || extra=("$UNHOBBLEX_RELEASE_INFO")

# The panel embeds only its own icon and sounds. The loader, the scene scripts and the mini-game stay plain files (see build.bat).
cd "$here"
"$compiler" -nologo -target:winexe -optimize+ -platform:anycpu \
    "-win32icon:$root/assets/branding/unhobblex.ico" \
    "-resource:$root/assets/branding/unhobblex.ico,UnhobbleX.Icon" \
    "-out:$out" \
    "-resource:$root/assets/audio/deep-glide-off.wav,UnhobbleX.Sound.off" \
    "-resource:$root/assets/audio/deep-glide-exact.wav,UnhobbleX.Sound.exact" \
    "-resource:$root/assets/audio/deep-glide-enhanced.wav,UnhobbleX.Sound.enhanced" \
    -r:System.dll -r:System.Core.dll -r:System.Drawing.dll -r:System.Windows.Forms.dll -r:System.Web.Extensions.dll \
    ${extra[@]+"${extra[@]}"} "${sources[@]}"
echo "Built $out"
