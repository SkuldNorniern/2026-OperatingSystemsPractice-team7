#!/usr/bin/env bash
# =====================================================================
#  tb4_push_timesync.sh — run on the host laptop before a robot run
#
#  One command that gets the TurtleBot4 clock chain ready:
#    1. makes sure this laptop serves NTP to the robot subnet
#       (tb4_host_timeserver.sh setup, skipped if already set up)
#    2. finds the laptop IP on the route to the robot
#    3. copies tb4_rpi_timesync.sh to the RPi (scp)
#    4. runs `setup` on the RPi with that IP (ssh, sudo)
#    5. sets the RPi's ROS_DOMAIN_ID to TB4_DOMAIN (default 7) in /etc/turtlebot4/setup.bash (backup .orig)
#    6. sets the Create3's ROS 2 domain to TB4_DOMAIN through its web UI (via the RPi),
#       keeping its namespace, RMW and discovery settings, and restarts the Create3 app
#       only if the domain changed. A Create3 factory reset puts it back to 0, and then
#       the RPi gets no /odom, /battery_state or /imu and the HMI lights stay off.
#    7. checks the RPi sync and the Create3 /odom clock
#
#  Usage:
#     ./tb4_push_timesync.sh                      default robot ubuntu@192.168.185.3
#     TB4_HOST=192.168.185.3 TB4_USER=ubuntu ./tb4_push_timesync.sh
#     ./tb4_push_timesync.sh status               only the RPi/Create3 check
#     ./tb4_push_timesync.sh create3-domain       only step 6 (Create3 domain)
#
#  Robot password: TB4_PW, default turtlebot4 (vendor default), used for ssh/scp
#  and sudo on the RPi. The laptop's own sudo (step 1) still asks.
# =====================================================================
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TB4_USER="${TB4_USER:-ubuntu}"
TB4_HOST="${TB4_HOST:-192.168.185.3}"
SUBNET="${TB4_SUBNET:-192.168.185.0/24}"
REMOTE_DIR="/home/$TB4_USER"
SSH_OPTS=(-o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new)
TB4_DOMAIN="${TB4_DOMAIN:-7}"
MODE="${1:-push}"
export TB4_PW="${TB4_PW:-turtlebot4}"

die() { echo "error: $*" >&2; exit 1; }

# ssh/scp read the password from an askpass helper, removed on exit
ASKPASS="$(mktemp)"
trap 'rm -f "$ASKPASS"' EXIT
printf '#!/bin/sh\nprintf "%%s\\n" "$TB4_PW"\n' > "$ASKPASS"
chmod 700 "$ASKPASS"
export SSH_ASKPASS="$ASKPASS" SSH_ASKPASS_REQUIRE=force

# run the script on stdin as root on the RPi; sudo reads the password from the first line
rsudo() {
  { printf '%s\n' "$TB4_PW"; cat; } | ssh "${SSH_OPTS[@]}" "$TB4_USER@$TB4_HOST" "sudo -S -p '' bash -s -- $*"
}

host_side() {
  local conf=/etc/chrony/conf.d/50-tb4-server.conf
  if [ ! -f "$conf" ]; then
    echo "[1] laptop NTP server not set up yet"
    sudo "$HERE/tb4_host_timeserver.sh" setup "$SUBNET"
  else
    echo "[1] laptop NTP server already set up ($conf)"
  fi
}

host_ip() {
  # source address this laptop uses to reach the robot
  ip -4 route get "$TB4_HOST" 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src"){print $(i+1); exit}}'
}

push() {
  ping -c1 -W2 "$TB4_HOST" >/dev/null 2>&1 \
    || die "robot $TB4_HOST does not answer ping. Power the TB4 and join its LAN first."

  host_side

  local ip
  ip="$(host_ip)"
  [ -n "$ip" ] || die "could not find this laptop's address toward $TB4_HOST"
  echo "[2] laptop address on the robot network: $ip"

  echo "[3] sending tb4_rpi_timesync.sh to $TB4_USER@$TB4_HOST:$REMOTE_DIR"
  scp "${SSH_OPTS[@]}" "$HERE/tb4_rpi_timesync.sh" "$TB4_USER@$TB4_HOST:$REMOTE_DIR/"

  echo "[4] setting up the RPi to follow $ip"
  ssh "${SSH_OPTS[@]}" "$TB4_USER@$TB4_HOST" \
    "sed -i 's/\r\$//' $REMOTE_DIR/tb4_rpi_timesync.sh && chmod +x $REMOTE_DIR/tb4_rpi_timesync.sh"
  echo "$REMOTE_DIR/tb4_rpi_timesync.sh setup $ip" | rsudo

  echo "[5] setting the RPi's ROS_DOMAIN_ID to $TB4_DOMAIN (the team domain; the factory value is 0)"
  case "$TB4_DOMAIN" in ''|*[!0-9]*) die "TB4_DOMAIN must be a number, got '$TB4_DOMAIN'" ;; esac
  rsudo "$TB4_DOMAIN" <<'EOF' || echo "warning: could not set ROS_DOMAIN_ID on the RPi; set it by hand in /etc/turtlebot4/setup.bash"
f=/etc/turtlebot4/setup.bash
cp -n "$f" "$f.orig"
if grep -q '^export ROS_DOMAIN_ID=' "$f"; then sed -i "s/^export ROS_DOMAIN_ID=.*/export ROS_DOMAIN_ID=$1/" "$f"; else echo "export ROS_DOMAIN_ID=$1" >> "$f"; fi
grep ROS_DOMAIN_ID "$f"
EOF

  echo "[6] setting the Create3's ROS 2 domain to $TB4_DOMAIN"
  create3_domain \
    || echo "warning: could not set the Create3 domain; set it in its web UI (tb4_ops.sh tunnel, Application > ROS config)"

  echo "[7] checking"
  check
}

# The Create3 web UI (192.168.186.2) is only reachable from the RPi's USB network,
# so the form is read and posted from the RPi. Only the domain changes; the other
# fields of the form are sent back with their current values.
create3_domain() {
  ssh "${SSH_OPTS[@]}" "$TB4_USER@$TB4_HOST" "bash -s -- $TB4_DOMAIN" <<'EOF'
set -u
want="$1"; C=http://192.168.186.2
page=$(curl -s -m 8 "$C/ros-config" | tr '\n' ' ') || true
[ -n "$page" ] || { echo "Create3 web UI at $C does not answer"; exit 1; }
attr() { printf '%s' "$page" | grep -oE "id=\"$1\"[^>]*value=\"[^\"]*\"" | head -1 | sed 's/.*value="//; s/"$//'; }
cur=$(attr ros_domain_id)
if [ "$cur" = "$want" ]; then echo "Create3 domain already $want"; exit 0; fi
ns=$(attr ros_namespace)
ds=$(attr fast_discovery_server_value)
rmw=$(printf '%s' "$page" | grep -oE '<option value="[^"]*" selected' | head -1 | sed 's/<option value="//; s/" selected//')
args=(--data-urlencode "ros_domain_id=$want" --data-urlencode "ros_namespace=$ns"
      --data-urlencode "rmw_implementation=${rmw:-rmw_fastrtps_cpp}" --data-urlencode "fast_discovery_server_value=$ds")
printf '%s' "$page" | grep -qE 'id="fast_discovery_server_enabled"[^>]*checked' \
  && args+=(--data-urlencode "fast_discovery_server_enabled=on")
curl -s -m 15 -o /dev/null -X POST "${args[@]}" "$C/ros-config-save-main" || { echo "save failed"; exit 1; }
page=$(curl -s -m 8 "$C/ros-config" | tr '\n' ' ')
now=$(attr ros_domain_id)
[ "$now" = "$want" ] || { echo "Create3 domain is still '$now' after saving"; exit 1; }
echo "Create3 domain $cur -> $want; restarting the Create3 app (about 2-3 min until /odom is back)"
# the app goes down while answering, so a timeout here is expected
curl -s -m 5 -o /dev/null -X POST "$C/api/restart-app" || true
EOF
}

check() {
  echo "$REMOTE_DIR/tb4_rpi_timesync.sh status" | rsudo || echo "warning: status check failed"
}

case "$MODE" in
  push)   push ;;
  status) check ;;
  create3-domain)
    case "$TB4_DOMAIN" in ''|*[!0-9]*) die "TB4_DOMAIN must be a number, got '$TB4_DOMAIN'" ;; esac
    create3_domain ;;
  *) sed -n '2,26p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
