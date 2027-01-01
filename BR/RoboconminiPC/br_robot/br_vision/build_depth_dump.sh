#!/usr/bin/env bash
# Build depth_dump from either an extracted Orbbec SDK root or its sdk/ folder.
set -euo pipefail

SDK_ROOT="${1:-${BR_OPENNI2_PATH:-${BR_SDK:-}}}"
if [[ -z "$SDK_ROOT" ]]; then
    echo "Usage: $0 <Orbbec SDK root or folder containing Include/ and libs/>" >&2
    exit 2
fi

if [[ -f "$SDK_ROOT/Include/OpenNI.h" && -f "$SDK_ROOT/libs/libOpenNI2.so" ]]; then
    SDK_DIR="$SDK_ROOT"
elif [[ -f "$SDK_ROOT/sdk/Include/OpenNI.h" && -f "$SDK_ROOT/sdk/libs/libOpenNI2.so" ]]; then
    SDK_DIR="$SDK_ROOT/sdk"
else
    echo "OpenNI SDK headers/libraries not found under: $SDK_ROOT" >&2
    exit 1
fi

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
cd "$SCRIPT_DIR"
g++ -O2 -Wall -Wextra -o depth_dump depth_dump.cpp \
    -I"$SDK_DIR/Include" -L"$SDK_DIR/libs" \
    -lOpenNI2 -Wl,-rpath,"$SDK_DIR/libs"
echo "Built $SCRIPT_DIR/depth_dump using $SDK_DIR"
