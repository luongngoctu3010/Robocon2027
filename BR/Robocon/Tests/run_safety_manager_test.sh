#!/bin/sh
set -eu

SCRIPT_DIR=$(CDPATH= cd -- "$(dirname -- "$0")" && pwd)
PROJECT_DIR=$(CDPATH= cd -- "$SCRIPT_DIR/.." && pwd)
OUTPUT=${TMPDIR:-/tmp}/br_safety_manager_test

cc -std=c11 -Wall -Wextra -Werror -pedantic \
  -I"$PROJECT_DIR/Core/Inc" \
  "$PROJECT_DIR/Core/Src/safety.c" \
  "$SCRIPT_DIR/safety_manager_test.c" \
  -o "$OUTPUT"
"$OUTPUT"
