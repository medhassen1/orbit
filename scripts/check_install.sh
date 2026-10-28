#!/usr/bin/env bash
# Installs Orbit into a scratch prefix and builds and runs examples/consumer against it, to
# prove the installed headers, library and CMake package work from outside the source tree.
# Usage: scripts/check_install.sh [build-dir]   (default: build)
set -euo pipefail
cd "$(dirname "$0")/.."
BUILD="${1:-build}"
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT
cmake --install "$BUILD" --prefix "$TMP/prefix" >/dev/null
cmake -S examples/consumer -B "$TMP/consumer" -DCMAKE_PREFIX_PATH="$TMP/prefix" >/dev/null
cmake --build "$TMP/consumer" >/dev/null
"$TMP/consumer/consumer"
"$TMP/prefix/bin/orbit" --version
