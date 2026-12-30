#!/usr/bin/env bash
set -euo pipefail
if pgrep -x px4 >/dev/null || pgrep -f "[g]z sim" >/dev/null; then
  echo "PX4 or Gazebo is already running; refusing to start another simulation." >&2
  exit 1
fi
cd "$HOME/PX4-Autopilot"
export HEADLESS=1
exec make px4_sitl gz_x500
