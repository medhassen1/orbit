#!/usr/bin/env bash
# Regenerates the SVG gallery in docs/gallery from the shipped scenes.
# Usage: scripts/gallery.sh [path-to-orbit]   (default: build/orbit)
set -euo pipefail
cd "$(dirname "$0")/.."
ORBIT="${1:-build/orbit}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

# scene:step:width[:extra flags] -- the frame at that step is the picture
SHOTS=(
  "pendulums:100:720"
  "rope:260:720"
  "car:230:720"
  "ragdoll:150:560"
  "gate:110:560"
  "pile:400:640"
  "slider:200:720"
  "tower:300:420"
  "wall:300:640"
  "wall_shot:34:760"
  "ballbox:300:640"
  "cradle_tight:40:760"
  "bullet:2:760:--motion"
  "whip:70:720"
  "capsules:260:560"
  "jelly:200:720"
  "curtain:130:560"
  "hammock:200:560"
  "elevator:220:720"
  "compound:300:560"
  "character:230:900"
  "laser:90:760"
)
for shot in "${SHOTS[@]}"; do
  IFS=: read -r scene step width flags <<<"$shot"
  rm -rf "$TMP/$scene"
  "$ORBIT" "scenes/$scene.txt" --steps "$step" --every "$step" --width "$width" ${flags:-} --out "$TMP/$scene" >/dev/null
  last="$(ls "$TMP/$scene" | sort | tail -1)"
  cp "$TMP/$scene/$last" "docs/gallery/$scene.svg"
  echo "docs/gallery/$scene.svg ($(wc -c <"docs/gallery/$scene.svg") bytes)"
done
