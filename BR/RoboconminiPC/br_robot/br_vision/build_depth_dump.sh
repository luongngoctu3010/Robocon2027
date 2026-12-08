#!/bin/bash
# Build depth_dump from an Orbbec SDK root or the system OpenNI2 development package.
set -e
SDK="${1:?Usage: ./build_depth_dump.sh <Orbbec SDK root or /usr>}"
SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
cd "$SCRIPT_DIR"
if [ -f "$SDK/Include/OpenNI.h" ] && [ -f "$SDK/libs/libOpenNI2.so" ]; then
    g++ -O2 -o depth_dump depth_dump.cpp -I"$SDK/Include" -L"$SDK/libs" -lOpenNI2 -Wl,-rpath,"$SDK/libs"
elif [ -f "$SDK/sdk/Include/OpenNI.h" ] && [ -f "$SDK/sdk/libs/libOpenNI2.so" ]; then
    g++ -O2 -o depth_dump depth_dump.cpp -I"$SDK/sdk/Include" -L"$SDK/sdk/libs" -lOpenNI2 -Wl,-rpath,"$SDK/sdk/libs"
elif [ -f "$SDK/include/openni2/OpenNI.h" ] && [ -f "$SDK/lib/x86_64-linux-gnu/libOpenNI2.so" ]; then
    g++ -O2 -o depth_dump depth_dump.cpp -I"$SDK/include/openni2" -L"$SDK/lib/x86_64-linux-gnu" -lOpenNI2 -Wl,-rpath,/usr/lib/x86_64-linux-gnu
elif [ -f "$SDK/include/openni2/OpenNI.h" ] && [ -f "$SDK/lib/aarch64-linux-gnu/libOpenNI2.so" ]; then
    g++ -O2 -o depth_dump depth_dump.cpp -I"$SDK/include/openni2" -L"$SDK/lib/aarch64-linux-gnu" -lOpenNI2 -Wl,-rpath,/usr/lib/aarch64-linux-gnu
else
    echo "OpenNI2 headers/library not found under $SDK" >&2
    exit 1
fi
echo "Build complete: $SCRIPT_DIR/depth_dump"
