#!/usr/bin/env bash
# Camera/detector bench demo only. Full robot control starts with Robocon.py.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
VENV_ACTIVATE="${BR_VENV_ACTIVATE:-}"
if [[ -n "$VENV_ACTIVATE" && -f "$VENV_ACTIVATE" ]]; then
    # shellcheck disable=SC1090
    source "$VENV_ACTIVATE"
fi

SDK_ROOT="${BR_OPENNI2_PATH:-${BR_SDK:-}}"
if [[ -z "$SDK_ROOT" ]]; then
    echo "Set BR_OPENNI2_PATH or BR_SDK to the Orbbec OpenNI2 SDK." >&2
    exit 2
fi

if [[ -f "$SDK_ROOT/libOpenNI2.so" && -f "$SDK_ROOT/../Include/OpenNI.h" ]]; then
    OPENNI_PATH="$SDK_ROOT"
    SDK_DIR="$(cd -- "$SDK_ROOT/.." && pwd)"
elif [[ -f "$SDK_ROOT/libs/libOpenNI2.so" ]]; then
    OPENNI_PATH="$SDK_ROOT/libs"
    SDK_DIR="$SDK_ROOT"
elif [[ -f "$SDK_ROOT/sdk/libs/libOpenNI2.so" ]]; then
    OPENNI_PATH="$SDK_ROOT/sdk/libs"
    SDK_DIR="$SDK_ROOT/sdk"
else
    echo "OpenNI2 runtime not found under: $SDK_ROOT" >&2
    exit 1
fi

DRIVERS="$OPENNI_PATH/OpenNI2/Drivers"
for required in "$OPENNI_PATH/libOpenNI2.so" "$DRIVERS/liborbbec.so" "$DRIVERS/orbbec.ini"; do
    if [[ ! -f "$required" ]]; then
        echo "Missing Astra Pro runtime file: $required" >&2
        exit 1
    fi
done

if [[ ! -x "$SCRIPT_DIR/depth_dump" ]]; then
    "$SCRIPT_DIR/build_depth_dump.sh" "$SDK_DIR"
fi
exec python3 "$SCRIPT_DIR/run_demo.py" --astra --source "${CAM:-0}" \
    --openni-path "$OPENNI_PATH" "$@"
