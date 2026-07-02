#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
BUILD_DIR="$ROOT/build"

BUILD_ARGS=()
REBUILD=false

while [[ $# -gt 0 ]]; do
    case "$1" in
        -r)
            REBUILD=true
            shift
            ;;
        *)
            BUILD_ARGS+=("$1")
            shift
            ;;
    esac
done

build() {
    if [[ ! -d "$BUILD_DIR" ]]; then
        rebuild
    else
        cmake --build "$BUILD_DIR" "${BUILD_ARGS[@]}"
    fi
}

rebuild() {
    if [[ -d "$BUILD_DIR" ]]; then
        rm -rf "$BUILD_DIR"
    fi
    cmake -B "$BUILD_DIR" -S "$ROOT" -G "Ninja Multi-Config"
    build
}

if [[ "$REBUILD" == true ]]; then
    rebuild
else
    build
fi
