#!/usr/bin/env bash
set -u
echo "Linux and Ubuntu:"
uname -sr; lsb_release -ds
echo "Storage and RAM:"
df -h "$HOME"; free -h
echo "Tools:"
git --version; node --version; npm --version; gz sim --version
echo "PX4 revision:"
git -C "$HOME/PX4-Autopilot" describe --tags --always
echo "Robotics Git status:"
git -C "$HOME/robotics" status --short
if gh auth status >/dev/null 2>&1; then echo "GitHub CLI authenticated"; else echo "GitHub CLI not verified"; fi
if [ -x "$HOME/robotics/.venv/bin/python" ]; then
  "$HOME/robotics/.venv/bin/python" -c "import mavsdk, numpy, scipy, matplotlib, pandas, pytest; print(\"Python imports OK\")"
else
  echo "Project .venv not found"
fi
echo "Running simulation processes:"
pgrep -a -x px4 || true
pgrep -af "[g]z sim" || true
