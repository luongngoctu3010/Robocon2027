#!/usr/bin/env bash
# Compatibility alias for the single Robocon.py full-mission entry point.
set -euo pipefail
SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
exec "$SCRIPT_DIR/run_robot.sh" "$@"
