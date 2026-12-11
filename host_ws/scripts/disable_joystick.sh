#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
robot="${TB4_USER:-ubuntu}@${TB4_HOST:-192.168.185.3}"
export TB4_PW="${TB4_PW:-turtlebot4}"
# ssh/scp read the robot password (default turtlebot4, vendor default) from an askpass helper
askpass=$(mktemp)
trap 'rm -f "$askpass"' EXIT
printf '#!/bin/sh\nprintf "%%s\\n" "$TB4_PW"\n' > "$askpass"
chmod 700 "$askpass"
export SSH_ASKPASS="$askpass" SSH_ASKPASS_REQUIRE=force

scp -o ConnectTimeout=5 -- "$script_dir/configure_joystick.py" "$robot:~/"
printf '%s\n' "$TB4_PW" | ssh -o ConnectTimeout=5 -- "$robot" \
  "sudo -S -p '' bash -c 'systemctl cat turtlebot4.service >/dev/null &&
   python3 ~${TB4_USER:-ubuntu}/configure_joystick.py disable &&
   systemctl restart turtlebot4.service &&
   systemctl is-active --quiet turtlebot4.service'"

printf '%s\n' 'Joystick velocity publisher disabled. TurtleBot 4 bringup restarted.'
