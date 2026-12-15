#!/usr/bin/env bash
set -eo pipefail
PROJECT_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
source /opt/ros/lyrical/setup.bash
set -u
export BR_AI_CPU_THREADS="${BR_AI_CPU_THREADS:-8}"
export BR_AI_INTEROP_THREADS="${BR_AI_INTEROP_THREADS:-4}"
"$PROJECT_ROOT/br_robot/ai_local/rl/run_rl_sim.sh" >/tmp/br_rl_sim.log 2>&1 &
SIM_LAUNCH_PID=$!
cleanup() { kill "$SIM_LAUNCH_PID" 2>/dev/null || true; }
trap cleanup EXIT INT TERM
sleep 5
"$PROJECT_ROOT/.venv-rl/bin/python" \
  "$PROJECT_ROOT/br_robot/ai_local/rl/train_navigation_ppo.py" "$@"
