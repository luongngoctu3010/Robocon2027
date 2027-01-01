#!/bin/sh
set -eu
root="$(CDPATH= cd -- "$(dirname -- "$0")/.." && pwd)"
tmpdir="$(mktemp -d)"
trap 'rm -rf "$tmpdir"' EXIT HUP INT TERM
cc -std=c11 -Wall -Wextra -Werror -pedantic \
  -I"$root/Hardware" "$root/Hardware/BR_IO_Map.c" \
  "$root/Tests/io_map_test.c" -o "$tmpdir/io_map_test"
python3 "$root/Tests/check_pin_map_sources.py"
"$tmpdir/io_map_test"
python3 "$root/Tests/check_pin_map_sources.py"
python3 "$root/Tests/check_easyeda_pins.py"
