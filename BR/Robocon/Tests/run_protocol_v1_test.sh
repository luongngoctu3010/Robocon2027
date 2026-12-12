#!/usr/bin/env sh
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_ROOT=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
CC=${CC:-cc}
BUILD_DIR=$(mktemp -d "${TMPDIR:-/tmp}/br-protocol-v1.XXXXXX")
trap 'rm -rf "$BUILD_DIR"' EXIT HUP INT TERM

"$CC" -std=c11 -Wall -Wextra -Werror \
    -I"$PROJECT_ROOT/Core/Inc" \
    "$PROJECT_ROOT/Core/Src/protocol.c" \
    "$SCRIPT_DIR/protocol_v1_test.c" \
    -o "$BUILD_DIR/protocol_v1_test"

"$BUILD_DIR/protocol_v1_test"
