#!/usr/bin/env bash
# =====================================================================
#  tb4_ops.sh — day-to-day TurtleBot4 checks and recovery steps, run on the laptop
#
#  Usage:
#    tb4_ops.sh status              clocks (laptop, Pi, Create3 stamps), key topic rates, dock state
#    tb4_ops.sh topics              list ROS topics on the robot (domain TB4_DOMAIN, default 7)
#    tb4_ops.sh set-domain          put the Pi's ROS_DOMAIN_ID in /etc/turtlebot4/setup.bash (TB4_DOMAIN, default 7),
#                                   restart the bringup and check /scan on that domain. Backup .orig kept.
#    tb4_ops.sh ssh [cmd ...]       ssh to the Pi (no cmd = interactive shell)
#    tb4_ops.sh restart-bringup     restart the Pi's turtlebot4.service (ROS bringup)
#    tb4_ops.sh logs [N]            last N bringup log lines from the Pi (default 60)
#    tb4_ops.sh tunnel [PORT]       open the Create3 web UI at http://localhost:PORT (default 8081)
#    tb4_ops.sh tunnel-stop         close that tunnel
#    tb4_ops.sh sensors [check|enable|restore]
#                                   bump (/hazard_detection) and IR (/ir_intensity) relay from the Create3.
#                                   enable uncomments them in the Pi's republisher.yaml (backup .orig kept,
#                                   copy in /etc/turtlebot4/) and restarts the bringup. Docs case 28.
#    tb4_ops.sh camera-preview [SIZE|check|restore]
#                                   OAK-D preview size in the Pi's oakd_pro.yaml (shipped 250). 500 doubles the
#                                   distance a marker is read at (small markers: ~0.8 m -> ~1.6 m). Backup .orig kept,
#                                   restarts the bringup. The detector reads the new size from camera_info.
#    tb4_ops.sh camera-queue [N|check]
#                                   OAK-D output queue (i_max_q_size, shipped 10) in the same file. At the 600 preview
#                                   the laptop got about 8 of the camera's 30 frames a second, 0.85 s old (12/09).
#                                   If the Pi falls behind, a full queue of 10 holds frames about 0.3 s old; 2 keeps
#                                   the newest (not measured on the robot yet). camera-preview restore puts both back.
#    tb4_ops.sh camera-mjpeg [SIZE [QUALITY]|check|off]   camera-side JPEG of the SIZE square centre, /oakd/rgb/image_raw/compressed
#    tb4_ops.sh net-buffers [check|set|restore]
#                                   Pi socket buffers (/etc/sysctl.d/60-team7-net.conf): 4 MB max, 1 MB default, so Fast
#                                   DDS on the Pi sends 30 x 96 kB camera frames a second without a full 208 kB buffer
#                                   (run 12-11 213520: odom, scan and camera stalled together 0.3-0.6 s a dozen times).
#                                   Applied now for new sockets; the bringup picks it up at its next start or boot.
#    tb4_ops.sh create3-off         ask the Create3 to power off (/robot_power). Needs a button press to boot again.
#
#  Environment (all optional):
#    TB4_HOST   default 192.168.185.3          TB4_USER  default ubuntu
#    TB4_PW     robot password, default turtlebot4 (vendor default). passed to ssh
#               through a temporary askpass helper that is deleted on exit.
#
#  The Create3 web UI lives on the Pi's private USB network (192.168.186.2),
#  so it is reached through an SSH tunnel, not the robot LAN address.
# =====================================================================
set -euo pipefail

TB4_HOST="${TB4_HOST:-192.168.185.3}"
TB4_USER="${TB4_USER:-ubuntu}"
CREATE3_IP="192.168.186.2"
SSH_OPTS=(-o ConnectTimeout=5 -o StrictHostKeyChecking=accept-new -o ServerAliveInterval=15)
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT

die() { echo "error: $*" >&2; exit 1; }

# --- password handling -------------------------------------------------
PW="${TB4_PW:-turtlebot4}"
cat > "$TMP/askpass.sh" <<'EOF'
#!/bin/sh
printf '%s\n' "$TB4_PW_INTERNAL"
EOF
chmod 700 "$TMP/askpass.sh"

# run ssh with the password supplied through askpass
rssh() {
  [ -n "$PW" ] || die "no password (set TB4_PW or run in a terminal)"
  TB4_PW_INTERNAL="$PW" SSH_ASKPASS="$TMP/askpass.sh" SSH_ASKPASS_REQUIRE=force \
    setsid ssh "${SSH_OPTS[@]}" "$TB4_USER@$TB4_HOST" "$@" </dev/null 2>/dev/null
}
# same, but the Pi is interactive-free: keep stdin for piped input
rssh_in() {
  [ -n "$PW" ] || die "no password (set TB4_PW or run in a terminal)"
  TB4_PW_INTERNAL="$PW" SSH_ASKPASS="$TMP/askpass.sh" SSH_ASKPASS_REQUIRE=force \
    setsid ssh "${SSH_OPTS[@]}" "$TB4_USER@$TB4_HOST" "$@" 2>/dev/null
}
# run a script (read from stdin) on the Pi with its ROS 2 environment and the team domain (TB4_DOMAIN, default 7)
ros_remote() {
  rssh_in "bash -lc 'source /opt/ros/jazzy/setup.bash; export ROS_DOMAIN_ID=${TB4_DOMAIN:-7} RMW_IMPLEMENTATION=rmw_fastrtps_cpp; bash -s'"
}
# sudo on the Pi: the password goes on stdin, not on the command line
sudo_remote() {
  printf '%s\n' "$PW" | rssh_in "sudo -S -p '' bash -c '$*'"
}

ros_local() {
  bash -c "source /opt/ros/jazzy/setup.bash && export ROS_DOMAIN_ID=${TB4_DOMAIN:-7} RMW_IMPLEMENTATION=rmw_fastrtps_cpp && $*"
}

# --- commands ----------------------------------------------------------
cmd_status() {
  echo "laptop  $(date +%s)"
  ros_remote <<'EOS' || echo "robot not reachable at $TB4_HOST"
echo "pi      $(date +%s)"
chronyc tracking | grep -E 'Reference|System time' | sed 's/^/  /'
timeout 12 ros2 topic echo /odom --once --field header.stamp 2>/dev/null | grep -m1 sec | sed 's/^/odom stamp /'
timeout 12 ros2 topic echo /scan --once --field header.stamp 2>/dev/null | grep -m1 sec | sed 's/^/scan stamp /'
timeout 8 ros2 topic echo /dock_status --once 2>/dev/null | grep -m1 is_docked | sed 's/^/dock /'
if timeout 3 bash -c 'echo > /dev/tcp/192.168.186.2/80' 2>/dev/null; then echo 'create3 web: up'; else echo 'create3 web: down'; fi
exit 0
EOS
  echo "laptop topic rates (robot on domain ${TB4_DOMAIN:-7}):"
  for t in /odom /scan /team7/aruco/debug /global_costmap/costmap; do
    printf '  %-28s ' "$t"; ros_local "timeout 12 ros2 topic hz $t --window 5 2>&1 | head -1" || true
    echo
  done
}

cmd_set_domain() {
  local dom="${TB4_DOMAIN:-7}"
  case "$dom" in ''|*[!0-9]*) die "TB4_DOMAIN must be a number, got '$dom'" ;; esac
  [ "$dom" -le 232 ] || die "TB4_DOMAIN $dom is out of range"
  echo "setting the Pi's ROS_DOMAIN_ID to $dom (file /etc/turtlebot4/setup.bash, backup .orig)"
  sudo_remote "cp -n /etc/turtlebot4/setup.bash /etc/turtlebot4/setup.bash.orig; if grep -q ^export.ROS_DOMAIN_ID= /etc/turtlebot4/setup.bash; then sed -i \"s/^export ROS_DOMAIN_ID=.*/export ROS_DOMAIN_ID=$dom/\" /etc/turtlebot4/setup.bash; else echo export ROS_DOMAIN_ID=$dom >> /etc/turtlebot4/setup.bash; fi; grep ROS_DOMAIN_ID /etc/turtlebot4/setup.bash" \
    || die "could not edit /etc/turtlebot4/setup.bash on the Pi"
  cmd_restart_bringup
  echo "checking /scan on domain $dom (the Create 3 domain is not set by this script: check its web UI or its config)"
  if ros_local "timeout 25 ros2 topic hz /scan --window 5 2>&1 | head -1" | grep -q 'average rate'; then
    echo "ok: /scan is published on domain $dom"
  else
    echo "warning: /scan not seen on domain $dom yet; wait for the bringup, then run: tb4_ops.sh status" >&2
  fi
}

cmd_topics() {
  ros_local "timeout 20 ros2 topic list"
}

cmd_ssh() {
  if [ "$#" -eq 0 ]; then
    TB4_PW_INTERNAL="$PW" SSH_ASKPASS="$TMP/askpass.sh" SSH_ASKPASS_REQUIRE=force \
      setsid ssh "${SSH_OPTS[@]}" "$TB4_USER@$TB4_HOST"
  else
    rssh "$@"
  fi
}

REPUB=/opt/ros/jazzy/share/turtlebot4_bringup/config/republisher.yaml

# root script on the Pi from stdin: the password is the first stdin line for sudo -S
sudo_script() {
  { printf '%s\n' "$PW"; cat; } | rssh_in "sudo -S -p '' bash -s"
}

cmd_sensors() {
  case "${1:-check}" in
    check)
      rssh "grep -nE '\"(hazard_detection|ir_intensity)\"' $REPUB" | sed 's/^/republisher.yaml:/' \
        || echo "republisher.yaml: no hazard_detection / ir_intensity lines (file differs from the jazzy repo?)"
      echo "laptop topics:"
      ros_local "timeout 20 ros2 topic list" | grep -xE '/(hazard_detection|ir_intensity)' | sed 's/^/  /' || echo "  none visible"
      ;;
    enable)
      sudo_script <<EOS
set -e
F=$REPUB
[ -f "\$F.orig" ] || cp "\$F" "\$F.orig"
sed -i -E 's/^(\s*)# ("(hazard_detection|ir_intensity)",)/\1  \2/' "\$F"
grep -nE '^\s*"(hazard_detection|ir_intensity)",' "\$F" || { echo "enable failed: lines not found"; exit 1; }
mkdir -p /etc/turtlebot4 && cp "\$F" /etc/turtlebot4/republisher.yaml
EOS
      cmd_restart_bringup
      cmd_sensors check
      ;;
    restore)
      sudo_script <<EOS
set -e
F=$REPUB
[ -f "\$F.orig" ] || { echo "no \$F.orig backup"; exit 1; }
cp "\$F.orig" "\$F"
EOS
      cmd_restart_bringup
      ;;
    boot-install)
      # copies team7_sensors.sh and its systemd unit to the Pi and enables the unit, so the lines are
      # re-applied at every boot (and after apt updates) before turtlebot4.service starts
      HERE_OPS="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
      [ -f "$HERE_OPS/robot/team7_sensors.sh" ] && [ -f "$HERE_OPS/robot/team7-sensors.service" ] \
        || die "missing robot/team7_sensors.sh or robot/team7-sensors.service"
      scp "${SSH_OPTS[@]}" "$HERE_OPS/robot/team7_sensors.sh" "$HERE_OPS/robot/team7-sensors.service" \
        "$TB4_USER@$TB4_HOST:/tmp/" >/dev/null 2>&1 || die "scp to the Pi failed"
      sudo_script <<EOS
set -e
install -m 755 /tmp/team7_sensors.sh /usr/local/bin/team7_sensors.sh
install -m 644 /tmp/team7-sensors.service /etc/systemd/system/team7-sensors.service
systemctl daemon-reload
systemctl enable team7-sensors.service
/usr/local/bin/team7_sensors.sh
systemctl is-enabled team7-sensors.service
EOS
      ;;
    boot-check)
      rssh "systemctl is-enabled team7-sensors.service; systemctl is-active team7-sensors.service; sudo -n true 2>/dev/null; grep -nE '^\s*\"(hazard_detection|ir_intensity)\",' $REPUB" \
        || echo "boot service not installed or no passwordless check"
      ;;
    *) die "sensors: check, enable, restore, boot-install or boot-check" ;;
  esac
}

OAKD=/opt/ros/jazzy/share/turtlebot4_bringup/config/oakd_pro.yaml

cmd_camera_preview() {
  case "${1:-check}" in
    check)
      rssh "grep -nE 'i_preview_size|i_width|i_height|i_set_isp_scale' $OAKD" || echo "oakd_pro.yaml: no i_preview_size line"
      ;;
    restore)
      sudo_script <<EOS
set -e
[ -f "$OAKD.orig" ] || { echo "no $OAKD.orig backup"; exit 1; }
cp "$OAKD.orig" "$OAKD"
EOS
      cmd_restart_bringup
      ;;
    ''|*[!0-9]*) die "camera-preview: SIZE (e.g. 500), check or restore" ;;
    *)
      local size="$1"
      sudo_script <<EOS
set -e
F=$OAKD
[ -f "\$F.orig" ] || cp "\$F" "\$F.orig"
sed -i -E 's/^(\s*i_preview_size:\s*)[0-9]+/\1$size/' "\$F"
# the square preview is cut from the i_width x i_height frame: over 720 it needs the full 1080P frame, and the
# driver's isp scale (2/3 by default, 1080P -> 720) off, else the camera dies: 'video' bigger than (1280, 720)
if [ $size -gt 720 ]; then
  sed -i -E 's/^(\s*i_width:\s*)[0-9]+/\11920/; s/^(\s*i_height:\s*)[0-9]+/\11080/' "\$F"
  grep -q 'i_set_isp_scale' "\$F" || sed -i -E 's/^(\s*)(i_preview_size:.*)$/\1\2\n\1i_set_isp_scale: false/' "\$F"
  sed -i -E 's/^(\s*i_set_isp_scale:\s*).*/\1false/' "\$F"
fi
grep -nE 'i_preview_size|i_width|i_height|i_set_isp_scale' "\$F"
EOS
      cmd_restart_bringup
      echo "the camera starts about 30 s after the bringup; check: ros2 topic hz /oakd/rgb/preview/image_raw/compressed"
      ;;
  esac
}

# the camera's own MJPEG of the square centre of the 1080P frame (same view as the square preview), published as
# /oakd/rgb/image_raw/compressed as it comes from the camera: no JPEG work on the Pi. The 900 preview, JPEG'd on the
# Pi, missed 1 frame in 12 and was 115 ms old (run 12-11 191412). off = publish the video stream no more
cmd_camera_mjpeg() {
  case "${1:-check}" in
    check)
      rssh "grep -nE 'i_publish_topic|i_publish_compressed|i_low_bandwidth|i_width|i_height|i_set_isp_scale' $OAKD"
      ;;
    off)
      sudo_script <<EOS
set -e
sed -i -E 's/^(\s*i_publish_topic:\s*).*/\1false/' $OAKD
grep -nE 'i_publish_topic' $OAKD
EOS
      cmd_restart_bringup
      ;;
    ''|*[!0-9]*) die "camera-mjpeg: SIZE [QUALITY] (e.g. 1056 80), check or off" ;;
    *)
      local size="$1" q="${2:-80}"
      [ "$size" -le 1080 ] || die "camera-mjpeg: SIZE at most 1080 (the 1080P frame's height)"
      # else the camera's encoder stops: 'Width must be multiple of 32 ... for MJPEG'. 1056 is the nearest to 1080
      [ $((size % 32)) -eq 0 ] || die "camera-mjpeg: SIZE must be a multiple of 32 (e.g. 1056, 896)"
      sudo_script <<EOS
set -e
F=$OAKD
[ -f "\$F.orig" ] || cp "\$F" "\$F.orig"
# rgb keys: set when there, else add under i_preview_size
for kv in i_width:$size i_height:$size i_set_isp_scale:false i_low_bandwidth:true i_low_bandwidth_quality:$q i_publish_topic:true i_publish_compressed:true; do
  k=\${kv%%:*}; v=\${kv#*:}
  if grep -qE "^\s*\$k:" "\$F"; then sed -i -E "s/^(\s*\$k:\s*).*/\1\$v/" "\$F"
  else sed -i -E "s/^(\s*)(i_preview_size:.*)$/\1\2\n\1\$k: \$v/" "\$F"; fi
done
grep -nE 'i_publish_topic|i_publish_compressed|i_low_bandwidth|i_width|i_height|i_set_isp_scale' "\$F"
EOS
      cmd_restart_bringup
      echo "the camera starts about 30 s after the bringup; check: ros2 topic hz /oakd/rgb/image_raw/compressed"
      ;;
  esac
}

cmd_camera_queue() {
  case "${1:-check}" in
    check)
      rssh "grep -n 'i_max_q_size' $OAKD" || echo "oakd_pro.yaml: no i_max_q_size line"
      ;;
    ''|*[!0-9]*|0) die "camera-queue: N (e.g. 2, at least 1) or check" ;;
    *)
      local n="$1"
      sudo_script <<EOS
set -e
F=$OAKD
[ -f "\$F.orig" ] || cp "\$F" "\$F.orig"
sed -i -E 's/^(\s*i_max_q_size:\s*)[0-9]+/\1$n/' "\$F"
grep -n 'i_max_q_size' "\$F"
EOS
      cmd_restart_bringup
      echo "the camera starts about 30 s after the bringup; image age: ros2 topic delay /oakd/rgb/preview/image_raw/compressed"
      ;;
  esac
}

cmd_net_buffers() {
  local f=/etc/sysctl.d/60-team7-net.conf
  case "${1:-check}" in
    check)
      rssh "sysctl net.core.rmem_max net.core.wmem_max net.core.rmem_default net.core.wmem_default; cat $f 2>/dev/null || echo 'no $f'"
      ;;
    set)
      sudo_script <<EOS
set -e
cat > $f <<'EOC'
# team7: room for 30 camera frames a second (96 kB each) through Fast DDS
net.core.rmem_max = 4194304
net.core.wmem_max = 4194304
net.core.rmem_default = 1048576
net.core.wmem_default = 1048576
EOC
sysctl -p $f
EOS
      echo "set; the bringup uses it from its next start (tb4_ops.sh restart-bringup) or the next boot"
      ;;
    restore)
      sudo_script <<EOS
rm -f $f
sysctl -w net.core.rmem_max=212992 net.core.wmem_max=212992 net.core.rmem_default=212992 net.core.wmem_default=212992
EOS
      ;;
    *) die "net-buffers: check, set or restore" ;;
  esac
}

cmd_restart_bringup() {
  echo "restarting turtlebot4.service on the Pi (ROS bringup; the Create3 is not restarted)"
  sudo_remote "systemctl restart turtlebot4.service"
  echo "waiting 40 s for the bringup to come up"
  sleep 40
  cmd_status
}

cmd_logs() {
  local n="${1:-60}"
  sudo_remote "journalctl -u turtlebot4 -n $n --no-pager | cut -c1-200"
}

cmd_tunnel() {
  local port="${1:-8081}"
  if curl -s -o /dev/null -m 3 "http://localhost:$port/"; then
    echo "already open: http://localhost:$port"
    return
  fi
  TB4_PW_INTERNAL="$PW" SSH_ASKPASS="$TMP/askpass.sh" SSH_ASKPASS_REQUIRE=force \
    setsid ssh -f -N "${SSH_OPTS[@]}" -o ExitOnForwardFailure=yes \
      -L "$port:$CREATE3_IP:80" "$TB4_USER@$TB4_HOST" 2>/dev/null \
    || die "tunnel failed (check the password and that the robot answers at $TB4_HOST)"
  sleep 2
  echo "Create3 web UI: http://localhost:$port  (log in in your browser)"
  echo "close it later with: $0 tunnel-stop"
}

cmd_tunnel_stop() {
  # close only the -L tunnels this script opened (matched by their forward spec)
  pkill -f -- "-L [0-9]+:$CREATE3_IP:80" 2>/dev/null || true
  echo "tunnel stopped (if one was running)"
}

cmd_create3_off() {
  echo "This cuts battery power to the Create3 (/robot_power). It only comes back"
  echo "when someone presses its power button."
  read -r -p "type yes to continue: " ans
  [ "$ans" = yes ] || die "cancelled"
  ros_remote <<'EOS'
timeout 20 ros2 service call /robot_power irobot_create_msgs/srv/RobotPower '{}'
EOS
}

case "${1:-}" in
  status)           cmd_status ;;
  topics)           cmd_topics ;;
  ssh)              shift; cmd_ssh "$@" ;;
  restart-bringup)  cmd_restart_bringup ;;
  logs)             shift; cmd_logs "$@" ;;
  tunnel)           shift; cmd_tunnel "$@" ;;
  tunnel-stop)      cmd_tunnel_stop ;;
  sensors)          shift; cmd_sensors "$@" ;;
  camera-preview)   shift; cmd_camera_preview "$@" ;;
  camera-mjpeg)     shift; cmd_camera_mjpeg "$@" ;;
  camera-queue)     shift; cmd_camera_queue "$@" ;;
  create3-off)      cmd_create3_off ;;
  net-buffers)      shift; cmd_net_buffers "$@" ;;
  set-domain)       cmd_set_domain ;;
  *) sed -n '2,28p' "$0" | sed 's/^# \{0,1\}//'; exit 1 ;;
esac
