#!/bin/bash
# Build the depth helper and start the autonomous strategy with Astra's vendor driver.
set -e
SCRIPT_DIR="$(cd "$(dirname "$(readlink -f "$0")")" && pwd)"
source "$HOME/br_env/bin/activate"
PROJECT_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
SDK_ROOT="${BR_SDK:-$HOME/Downloads/Orbbec_OpenNI_v2.3.0.86-beta6_linux_release/OpenNI_2.3.0.86_202210111154_4c8f5aa4_beta6_linux_x64/OpenNI_2.3.0.86_202210111154_4c8f5aa4_beta6_linux}"
if [ -n "${BR_OPENNI2_PATH:-}" ]; then
    OPENNI_PATH="$BR_OPENNI2_PATH"
    DEPTH_SDK="$SDK_ROOT"
elif [ -f "$SDK_ROOT/libs/libOpenNI2.so" ]; then
    # BR_SDK may point directly to the SDK directory containing Include/ and libs/.
    OPENNI_PATH="$SDK_ROOT/libs"
    DEPTH_SDK="$SDK_ROOT"
elif [ -f "$SDK_ROOT/sdk/libs/libOpenNI2.so" ]; then
    # Or it may point to the extracted package root containing sdk/.
    OPENNI_PATH="$SDK_ROOT/sdk/libs"
    DEPTH_SDK="$SDK_ROOT"
elif [ -f "$SDK_ROOT/libOpenNI2.so" ]; then
    # Or BR_SDK may point directly to the runtime directory.
    OPENNI_PATH="$SDK_ROOT"
    DEPTH_SDK="$(dirname "$SDK_ROOT")"
else
    OPENNI_PATH="$SDK_ROOT/sdk/libs"
    DEPTH_SDK="$SDK_ROOT"
fi
DRIVER_DIR="$OPENNI_PATH/OpenNI2/Drivers"

if [ ! -f "$OPENNI_PATH/libOpenNI2.so" ] || [ ! -f "$DRIVER_DIR/liborbbec.so" ] || [ ! -f "$DRIVER_DIR/orbbec.ini" ]; then
    echo "[LOI] Thieu OpenNI SDK/driver Astra Pro tai: $OPENNI_PATH"
    echo "Can cac file: libOpenNI2.so, OpenNI2/Drivers/liborbbec.so, OpenNI2/Drivers/orbbec.ini"
    echo "OpenNI2 cua he thong chi co PS1080/PSLink, khong nhan camera Astra Pro 2bc5:0403."
    echo "Tai va giai nen OpenNI SDK Linux cua Orbbec, hoac dat BR_SDK/BR_OPENNI2_PATH."
    exit 1
fi

if [ ! -x "$SCRIPT_DIR/depth_dump" ]; then
    "$SCRIPT_DIR/build_depth_dump.sh" "$DEPTH_SDK"
fi
cd "$PROJECT_ROOT"
CAMERA="${CAM:-0}"
exec python "$PROJECT_ROOT/Robocon.py" --source "$CAMERA" --openni-path "$OPENNI_PATH" "$@"
