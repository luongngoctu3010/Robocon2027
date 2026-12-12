#!/usr/bin/env bash
# Compatibility wrapper. Robocon.py is the only full-mission entry point.
set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
PROJECT_ROOT="$(cd -- "$SCRIPT_DIR/../.." && pwd)"
VENV_ACTIVATE="${BR_VENV_ACTIVATE:-$PROJECT_ROOT/.venv/bin/activate}"

if [[ -f "$VENV_ACTIVATE" ]]; then
    # shellcheck disable=SC1090
    source "$VENV_ACTIVATE"
fi

export BR_VISION_DIR="$SCRIPT_DIR"
export BR_VISION_CONFIG="$SCRIPT_DIR/config.yaml"
export BR_DEPTH_DUMP="$SCRIPT_DIR/depth_dump"
if [[ -z "${BR_STM32_PROJECT:-}" ]]; then
    BR_STM32_PROJECT="$(cd -- "$PROJECT_ROOT/../STM32CubeIDE/workspace_2.2.0/Robocon" 2>/dev/null && pwd || true)"
    if [[ -n "$BR_STM32_PROJECT" ]]; then export BR_STM32_PROJECT; fi
fi

exec python3 "$PROJECT_ROOT/Robocon.py" "$@"
