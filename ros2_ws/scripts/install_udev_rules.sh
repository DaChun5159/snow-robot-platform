#!/usr/bin/env bash
set -euo pipefail

if (( EUID != 0 )); then
  echo "Run this installer with sudo: sudo $0" >&2
  exit 1
fi

script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace="$(cd -- "$script_dir/.." && pwd)"
source_rule="$workspace/config/udev/99-snow-robot.rules"
target_rule="/etc/udev/rules.d/99-snow-robot.rules"

if [[ ! -f "$source_rule" ]]; then
  echo "Rule file not found: $source_rule" >&2
  exit 1
fi

if [[ -f "$target_rule" ]] && ! cmp -s "$source_rule" "$target_rule"; then
  install -d -m 0755 /var/backups/snow_robot
  cp -a -- "$target_rule" "/var/backups/snow_robot/99-snow-robot.rules.$(date +%Y%m%d_%H%M%S).bak"
fi
install -m 0644 "$source_rule" "$target_rule"
udevadm control --reload-rules
udevadm trigger --subsystem-match=tty
udevadm settle --timeout=10

echo "Installed $target_rule"
for link in /dev/snow_robot_base /dev/snow_robot_imu /dev/snow_robot_gnss; do
  if [[ -e "$link" ]]; then
    printf '  %s -> %s\n' "$link" "$(readlink -f -- "$link")"
  else
    printf '  %s: not present; reconnect that device and check again\n' "$link"
  fi
done
