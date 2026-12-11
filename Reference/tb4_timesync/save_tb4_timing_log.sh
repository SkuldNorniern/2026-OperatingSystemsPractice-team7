#!/usr/bin/env bash
set -euo pipefail

script_dir=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
robot_user=${TB4_USER:-ubuntu}
robot_host=${TB4_HOST:-192.168.185.3}
export ROS_DOMAIN_ID="${TB4_DOMAIN:-7}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export TB4_PW="${TB4_PW:-turtlebot4}"
# ssh/scp read the robot password (default turtlebot4, vendor default) from an askpass helper
askpass=$(mktemp)
trap 'rm -f "$askpass"' EXIT
printf '#!/bin/sh\nprintf "%%s\\n" "$TB4_PW"\n' > "$askpass"
chmod 700 "$askpass"
export SSH_ASKPASS="$askpass" SSH_ASKPASS_REQUIRE=force

desktop=$(xdg-user-dir DESKTOP 2>/dev/null || true)
if [[ "$desktop" != /* || "$desktop" == "$HOME" ]]; then
  desktop="$HOME/Desktop"
fi
mkdir -p -- "$desktop"
log_path="$desktop/sensor_timing.log"

collect_timing() {
  local result=0
  printf '== Laptop /odom and /scan timing (%s) ==\n' "$(date -u +%FT%TZ)"
  printf 'ROS_DOMAIN_ID=%s RMW_IMPLEMENTATION=%s\n' "$ROS_DOMAIN_ID" "$RMW_IMPLEMENTATION"
  bash "$script_dir/tb4_timecheck.sh" || result=1

  printf '\n== TurtleBot 4 Pi time sync (%s) ==\n' "$(date -u +%FT%TZ)"
  { printf '%s\n' "$TB4_PW"; cat "$script_dir/tb4_rpi_timesync.sh"; } |
    ssh -T -o ConnectTimeout=5 -o ServerAliveInterval=5 -o ServerAliveCountMax=1 \
      -- "$robot_user@$robot_host" "sudo -S -p '' bash -s -- status" || result=1
  return "$result"
}

if collect_timing 2>&1 | tee -- "$log_path"; then
  printf '\nTiming log saved to %s\n' "$log_path"
else
  printf '\nTiming check reported a problem. See %s\n' "$log_path" >&2
  exit 1
fi
