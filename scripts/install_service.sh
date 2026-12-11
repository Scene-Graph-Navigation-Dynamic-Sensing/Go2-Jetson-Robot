#!/usr/bin/env bash
# Start `scripts/start.sh robot` at boot. Remove with: sudo systemctl disable --now go2-robot
repo="$(cd "$(dirname "$0")/.." && pwd)"
sed -e "s#@USER@#$USER#g" -e "s#@REPO@#$repo#g" "$repo/systemd/go2-robot.service" |
  sudo tee /etc/systemd/system/go2-robot.service >/dev/null
sudo systemctl daemon-reload
sudo systemctl enable --now go2-robot
systemctl --no-pager status go2-robot | head -5
