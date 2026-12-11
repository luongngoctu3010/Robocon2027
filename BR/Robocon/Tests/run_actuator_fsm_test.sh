#!/usr/bin/env bash
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
OUT="$(mktemp)"
trap 'rm -f "$OUT"' EXIT

build_and_run() {
  cc -std=c11 -Wall -Wextra -Werror -Wno-int-to-pointer-cast -Wno-pointer-to-int-cast \
    -DUSE_HAL_DRIVER -DSTM32F767xx -DPNEUMATIC_STROKE_TIMEOUT_MS=100 "$@" \
    -I"$ROOT/Core/Inc" \
    -I"$ROOT/Drivers/STM32F7xx_HAL_Driver/Inc" \
    -I"$ROOT/Drivers/CMSIS/Device/ST/STM32F7xx/Include" \
    -I"$ROOT/Drivers/CMSIS/Include" \
    "$ROOT/Core/Src/actuator.c" "$ROOT/Tests/actuator_fsm_test.c" \
    -o "$OUT"
  "$OUT"
}

build_and_run
build_and_run -DPNEUMATIC_IO_COMMISSIONED=1
