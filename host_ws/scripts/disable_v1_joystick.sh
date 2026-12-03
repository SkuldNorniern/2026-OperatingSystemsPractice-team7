#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
robot="${TB4_USER:-ubuntu}@${TB4_HOST:-192.168.185.3}"

scp -o ConnectTimeout=5 -- "$script_dir/configure_v1_joystick.py" "$robot:~/"
ssh -t -o ConnectTimeout=5 -- "$robot" \
  'systemctl cat turtlebot4.service >/dev/null &&
   sudo python3 "$HOME/configure_v1_joystick.py" disable &&
   sudo systemctl restart turtlebot4.service &&
   systemctl is-active --quiet turtlebot4.service'

printf '%s\n' 'Joystick velocity publisher disabled. TurtleBot 4 bringup restarted.'
