#!/usr/bin/env bash
# usage: run_demo.sh [--stock] [--replay BAG_DIR [--start-offset SEC] [--rate X]] [--no-prepare] [--no-record]
#                        [--name value ...]
#   The core run script. `make run` and `make stock` (root Makefile) call this.
#   default: live robot, team7 navigation (Lazy Theta* + MPPI) with team7 SLAM.
#            Before launching: records the run, checks the robot topics, undocks if docked and
#            resets odometry (map origin = current pose). The robot must be on its start pose.
#   --stock: the committed HEAD of this repo (rust_base), built into a cache, with the stock
#            launch defaults (Nav2 navigation, slam_toolbox). set TEAM7_REV to pin another commit.
#            Same live preparation as the default.
#   --replay BAG_DIR: play a recorded run instead of the robot (bag clock, TF relayed). No preparation,
#            never records a bag; map/targets go to the replay log folder, not ~/team7_run.
#   --rate X: with --replay, play the bag X times as fast. The detector drops frames it can't keep up with
#   --start-offset SEC: with --replay, start the bag SEC seconds in. Default: just after the odometry
#            reset that the live run recorded during its preparation (0 = from the very start).
#   --graph: also open rqt_graph on the run's ROS domain (save the node graph from its window)
#   --viz: open team7_viz (read-only map viewer) instead of RViz, on the run's ROS domain, stopped with
#            the run. Built from the main workspace (colcon build --packages-select team7_viz), also for
#            --stock. Add --rviz true to get both.
#   --no-prepare: live only; skip undock and odometry reset (stationary diagnostics).
#   --no-record: live only. A replay never records (a bag of a bag only fills the disk).
#   --no-gpu-high: leave the GPU clock alone. By default (not --stock) gpu_clock.sh asks sudo once and pins it
#            high until the run ends, then auto: MPPI on the GPU 10.6 ms a call at the auto clock
# extra --name value go to team7.launch.py as its launch argument name, dashes as
#   underscores: --expected-targets 15, --nav lazy_nav2, --explorer none, --output-dir DIR
#   --overlay PATH loads an experiment parameter file after team7.yaml on every team7 node (values win),
#   e.g. --overlay host_ws/ros2_ws/src/team7_bringup/config/experiments/sched_gain_idle.yaml
#   Defaults stay in team7.yaml; an experiment is tested with the overlay, then committed as a default if it wins.
# ROS domain: live and --stock use the robot's, TB4_DOMAIN (default 7, the team live domain; the TB4 factory setting is 0), whatever the
#   shell's ROS_DOMAIN_ID is. A replay always uses TEAM7_REPLAY_DOMAIN (default 79), away from the robot.
set -euo pipefail

HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO="$(cd "$HERE/../.." && pwd)"
WS="$HERE/../ros2_ws"
BAG=""
OFFSET=""
RATE=""
STOCK=false
PREPARE=true
GRAPH=false
VIZ=false
RECORD=true
RECORD_SET=false
RUN_DIR=""
GPU_HIGH=true
EXTRA=()
LAUNCH_ARGS=(use_sim_time:=false nav:=team7 slam_backend:=team7 aruco:=team7)

while [ $# -gt 0 ]; do
  case "$1" in
    --stock) STOCK=true ;;
    --replay) BAG="${2:?--replay needs a bag directory}"; shift ;;
    --start-offset) OFFSET="${2:?--start-offset needs seconds}"; shift ;;
    --rate) RATE="${2:?--rate needs a factor}"; shift ;;
    --no-prepare) PREPARE=false ;;
    --experiment) EXPERIMENT="${2:?--experiment needs a name, e.g. lookahead_turn15}"; shift ;;
    --graph) GRAPH=true ;;
    --viz) VIZ=true ;;
    --no-record) RECORD=false; RECORD_SET=true ;;
    --no-gpu-high) GPU_HIGH=false ;;
    --help|-h) sed -n "2,/^set -euo/{/^#/p}" "$0"; exit 0 ;;
    output_dir:=*) RUN_DIR="${1#output_dir:=}" ;;
    record:=*) RECORD="${1#record:=}"; RECORD_SET=true ;;
    # any other --name value / --name=value is the launch argument name:=value (dashes become underscores), so
    # --expected-targets 15 is expected_targets:=15; the name:=value form still works
    --*=*) a="${1#--}"; k="${a%%=*}"; set -- "${k//-/_}:=${a#*=}" "${@:2}"; continue ;;
    --*) [ $# -ge 2 ] || { echo "$1 needs a value (or $1=VALUE)" >&2; exit 2; }
         k="${1#--}"; set -- "${k//-/_}:=$2" "${@:3}"; continue ;;
    *) EXTRA+=("$1") ;;
  esac
  shift
done

# the domain is set here, not inherited: a shell left on another domain made the robot invisible
if [ -n "$BAG" ]; then
  RUN_DOMAIN="${TEAM7_REPLAY_DOMAIN:-79}"
else
  RUN_DOMAIN="${TB4_DOMAIN:-7}"
fi
if [ -n "${ROS_DOMAIN_ID:-}" ] && [ "$ROS_DOMAIN_ID" != "$RUN_DOMAIN" ]; then
  echo "[*] ROS_DOMAIN_ID $ROS_DOMAIN_ID from the shell replaced by $RUN_DOMAIN (TB4_DOMAIN / TEAM7_REPLAY_DOMAIN to change)" >&2
fi
export ROS_DOMAIN_ID="$RUN_DOMAIN"
echo "[*] ROS_DOMAIN_ID=$ROS_DOMAIN_ID"

if [ "$STOCK" = true ]; then
  # build the pinned commit from git into a cache, so the working tree stays untouched
  REV="${TEAM7_REV:-HEAD}"
  SHA="$(git -C "$REPO" rev-parse --verify "$REV^{commit}")"
  CACHE="${XDG_CACHE_HOME:-$HOME/.cache}/team7_stock"
  if [ "$(cat "$CACHE/.sha" 2>/dev/null || true)" != "$SHA" ]; then
    echo "stock: building $SHA into $CACHE (first run takes a few minutes)"
    rm -rf "$CACHE" && mkdir -p "$CACHE"
    git -C "$REPO" archive "$SHA" | tar -x -C "$CACHE"
    (cd "$CACHE/host_ws/ros2_ws" && set +u && source /opt/ros/jazzy/setup.bash && set -u \
      && colcon build --packages-select team7_nodes team7_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release \
      >"$CACHE/build.log" 2>&1) \
      || { echo "stock build failed, see $CACHE/build.log" >&2; exit 1; }
    echo "$SHA" > "$CACHE/.sha"
  fi
  WS="$CACHE/host_ws/ros2_ws"
  # stock launch defaults: nav:=nav2 and slam_toolbox, not our team7 backends
  LAUNCH_ARGS=(use_sim_time:=false)
fi
LAUNCH_ARGS+=(${EXTRA[@]+"${EXTRA[@]}"})
# --experiment NAME[,NAME]: files in config/experiments (default-off features), in order; none = the committed defaults
if [ -n "${EXPERIMENT:-}" ]; then LAUNCH_ARGS+=("experiment:=$EXPERIMENT"); echo "[*] experiment: $EXPERIMENT"; fi
# --viz replaces RViz unless rviz:= was given
if [ "$VIZ" = true ] && ! printf '%s\n' ${EXTRA[@]+"${EXTRA[@]}"} | grep -q '^rviz:='; then
  LAUNCH_ARGS+=(rviz:=false)
fi

# one run at a time: replay, live and stock share this lock
exec 9>"${XDG_RUNTIME_DIR:-/tmp}/team7_demo_${UID}.lock"
flock -n 9 || { echo 'error: a Team7 run is already active; stop it before starting another' >&2; exit 1; }

set +u
source /opt/ros/jazzy/setup.bash
[ -f "$WS/install/setup.bash" ] || { echo "build first: cd $WS && colcon build" >&2; exit 1; }
source "$WS/install/setup.bash"
set -u

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"

PIDS=()
RECORDER_PID=""
cleanup() {
  for p in "${PIDS[@]:-}"; do kill -INT "$p" 2>/dev/null || true; done
  sleep 2
  for p in "${PIDS[@]:-}"; do kill -9 "$p" 2>/dev/null || true; done
  if [ -n "$RECORDER_PID" ] && kill -0 "$RECORDER_PID" 2>/dev/null; then
    # background jobs inherit ignored SIGINT; ros2 bag closes cleanly on SIGTERM and writes metadata
    kill -TERM "$RECORDER_PID" 2>/dev/null || true
    wait "$RECORDER_PID" || true
    if [ -n "$RUN_DIR" ]; then
      /usr/bin/python3 "$HERE/summarize_run.py" "$RUN_DIR" > "$RUN_DIR/summary.log" 2>&1 || true
    fi
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
# a closed terminal: without this the cleanup never ran and the recorder kept going (16:11 run, 30 min)
trap 'exit 129' HUP

# ---------------------------------------------------------------- live preparation
prepare_live() {
  # Prefer the configured robot cable without taking down Wi-Fi internet.
  if ip -4 -o addr show scope global | grep -q '192\.168\.185\.10/'; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$WS/src/team7_bringup/config/fastdds_wired.xml"
    echo '[*] ROS transport: wired 192.168.185.10 (Wi-Fi excluded from DDS)'
  fi

  # A partial colcon install can have setup.bash without the runnable packages.
  # ament index files, not ros2 pkg prefix: 0.4 s of python per package
  local package prefix found
  for package in team7_nodes team7_bringup turtlebot4_navigation aruco_opencv rosbag2_transport rosbag2_storage_mcap irobot_create_msgs; do
    found=false
    IFS=: read -ra prefix <<<"${AMENT_PREFIX_PATH:-}"
    for p in "${prefix[@]}"; do
      [ -e "$p/share/ament_index/resource_index/packages/$package" ] && { found=true; break; }
    done
    [ "$found" = true ] || {
      echo "error: $package missing; install dependencies and rebuild $WS" >&2
      exit 1
    }
  done

  [ -n "$RUN_DIR" ] || RUN_DIR="$HOME/team7_runs/$(date +%Y%m%d_%H%M%S_%N)"
  RUN_DIR=${RUN_DIR/#\~\//$HOME/}
  mkdir -p "$RUN_DIR/config"
  RUN_DIR=$(cd "$RUN_DIR" && pwd)
  cp -r "$WS/src/team7_bringup/config/." "$RUN_DIR/config/"
  export ROS_LOG_DIR="$RUN_DIR/ros_logs"
  {
    date -u
    uname -a
    git -C "$REPO" rev-parse HEAD
    git -C "$REPO" status --short
    printf 'launch argument: %s\n' ${LAUNCH_ARGS[@]+"${LAUNCH_ARGS[@]}"}
    printf 'ROS_DOMAIN_ID=%s\nRMW_IMPLEMENTATION=%s\nFASTRTPS_DEFAULT_PROFILES_FILE=%s\n' \
      "${ROS_DOMAIN_ID:-0}" "${RMW_IMPLEMENTATION:-}" "${FASTRTPS_DEFAULT_PROFILES_FILE:-}"
    ip -4 -br address
  } > "$RUN_DIR/run_info.txt"
  git -C "$REPO" diff -- host_ws crates > "$RUN_DIR/source_changes.patch"
  echo "[*] run artifacts: $RUN_DIR"

  if [ "$RECORD" = true ]; then
    # recording starts before any robot preparation, so the undock and reset are in the bag too
    bash "$HERE/record_run.sh" "$RUN_DIR" false > "$RUN_DIR/recorder.log" 2>&1 &
    RECORDER_PID=$!
  fi

  echo "[*] checking robot topics"
  # the stamp reads run beside the topic list (each CLI call is a second or two of discovery)
  local stamps
  stamps=$(mktemp)
  (timeout 8 ros2 topic echo /odom --once --field header.stamp 2>/dev/null | awk '/^sec:/{print "odom", $2; exit}' >>"$stamps" || true) &
  local odom_job=$!
  # the clock is read the moment the stamp arrives: after the CLI exits it was 0.2 s late (a false warning)
  (timeout 8 ros2 topic echo /scan --once --field header.stamp 2>/dev/null \
    | awk '/^sec:/{s=$2} /^nanosec:/{"date +%s.%N" | getline now; print "scan", s, $2, now; exit}' >>"$stamps" || true) &
  local scan_job=$!
  local topics
  topics=$(timeout 15 ros2 topic list --no-daemon --spin-time 3 || true)
  if [ -n "$RECORDER_PID" ] && ! kill -0 "$RECORDER_PID" 2>/dev/null; then
    cat "$RUN_DIR/recorder.log" >&2
    echo 'error: recording failed; robot preparation cancelled' >&2
    exit 1
  fi
  if ! grep -qx "/scan" <<<"$topics"; then
    echo "error: /scan not visible. Is the robot on, and are ROS_DOMAIN_ID / RMW_IMPLEMENTATION the same as on the Pi?" >&2
    exit 1
  fi
  # run still works without these, but no markers / no odom means wasted 10 min, so say it now
  for topic in /odom /oakd/rgb/image_raw/compressed /oakd/rgb/camera_info; do
    grep -qx "$topic" <<<"$topics" || echo "warning: $topic not visible; check the robot camera / create3 bridge" >&2
  done
  # bump and IR data for the later wall filling; none of the 2026-11-18 bags had them
  for topic in /hazard_detection /ir_intensity; do
    grep -qx "$topic" <<<"$topics" || echo "warning: $topic not visible, so it is not recorded; run tb4_ops.sh sensors enable once (Docs case 28)" >&2
  done

  # camera settings in the background, beside the clock checks and the undock. JPEG quality: a reboot puts the
  # OAK-D back to 95; 70 at 720 px gave 30 Hz, 1.5 MB/s wired (2026-12-10). JPEG_QUALITY=0 leaves it alone
  local jpeg="${JPEG_QUALITY:-${CAMERA_JPEG_QUALITY:-70}}"
  (
    if [ "$jpeg" != 0 ]; then
      if timeout 20 ros2 param set /oakd oakd.rgb.preview.image_raw.compressed.jpeg_quality "$jpeg" >/dev/null 2>&1; then
        echo "[*] camera jpeg quality $jpeg"
      else
        echo "warning: could not set the camera jpeg quality (is the camera up?)" >&2
      fi
    fi
  ) &

  # Create 3 clock: /odom stamps must be close to this laptop's time (case 25). Warning only,
  # because the laptop CLI can miss messages; the Pi check (tb4_rpi_timesync.sh check) is the reference.
  local odom_sec clock_off scan_age
  wait "$odom_job" "$scan_job" || true
  odom_sec=$(awk '$1=="odom"{print $2}' "$stamps")
  if [[ "$odom_sec" =~ ^[0-9]+$ ]]; then
    clock_off=$(( $(date +%s) - odom_sec ))
    if (( clock_off > 5 || clock_off < -5 )); then
      echo "warning: Create 3 /odom stamp is ${clock_off}s from laptop time. Check the clock first (docs/troubleshooting case 25, reboot the Create 3 if still off)." >&2
    else
      echo "[*] Create 3 clock ok (${clock_off}s from laptop time)"
    fi
  else
    echo "warning: no /odom stamp read; Create 3 clock not checked" >&2
  fi
  # lidar stamp age: a clock offset of half a second (seen on 2026-11-27: /scan and /odom about 0.5 s off) makes the
  # SLAM and TF lookups lag. Warning only; sync the clocks with Reference/tb4_timesync if it shows.
  scan_age=$(awk '$1=="scan"{printf "%.2f", $4 - ($2 + $3 / 1e9)}' "$stamps")
  rm -f "$stamps"
  if [ -n "$scan_age" ]; then
    if awk -v a="$scan_age" 'BEGIN{exit !(a > 0.2 || a < -0.2)}'; then
      echo "warning: /scan stamp is ${scan_age}s from laptop time (more than 0.2 s): SLAM and TF will lag; sync the clocks (Reference/tb4_timesync)" >&2
    else
      echo "[*] /scan stamp ${scan_age}s from laptop time"
    fi
  fi
  # camera exposure is a live setting too, and a bringup restart puts auto exposure back. Auto exposure ran about
  # 20 ms indoors (edge blur against the /imu yaw rate, 11/25 and 12/09 recordings), so a 10 cm marker at 3 m
  # (15 px at the 600 preview) smeared about 3 px while turning at 0.3 rad/s. CAMERA_EXPOSURE_US fixes it
  # (default 5000 us, 0.7 px there) at CAMERA_ISO (default 1600, the driver's maximum). The image is darker and
  # noisier than with auto exposure: look at the debug view. 0 leaves the camera as it is
  # (ros2 param set /oakd rgb.r_set_man_exposure false turns auto exposure back on). Warning only.
  if [ "${CAMERA_EXPOSURE_US:-5000}" != 0 ]; then
    # r_set_man_exposure last: the driver applies the stored r_exposure and r_iso when it is switched on.
    # In the background like the jpeg quality; the launch does not wait for either
    (
      if timeout 20 ros2 param set /oakd rgb.r_iso "${CAMERA_ISO:-1600}" >/dev/null 2>&1 \
        && timeout 20 ros2 param set /oakd rgb.r_exposure "${CAMERA_EXPOSURE_US:-5000}" >/dev/null 2>&1 \
        && timeout 20 ros2 param set /oakd rgb.r_set_man_exposure true >/dev/null 2>&1; then
        echo "[*] camera exposure ${CAMERA_EXPOSURE_US:-5000} us, ISO ${CAMERA_ISO:-1600}"
      else
        echo "warning: could not set the camera exposure (is the camera up?)" >&2
      fi
    ) &
  fi

  if [ "$PREPARE" = true ]; then
    if timeout 5 ros2 topic echo --once /dock_status 2>/dev/null | grep -q "is_docked: true"; then
      echo "[*] robot is docked: undocking"
      timeout 60 ros2 action send_goal /undock irobot_create_msgs/action/Undock "{}" >/dev/null \
        || echo "warning: undock failed" >&2
      sleep 3
    fi
    echo "[*] resetting odometry (map origin = current pose)"
    # ResetPose takes a pose. "{}" also works (the message defaults w to 1, checked against a mock service),
    # but the explicit identity pose does not depend on defaults.
    if ! timeout 10 ros2 service call /reset_pose irobot_create_msgs/srv/ResetPose \
        '{pose: {position: {x: 0.0, y: 0.0, z: 0.0}, orientation: {x: 0.0, y: 0.0, z: 0.0, w: 1.0}}}' >/dev/null; then
      echo "warning: /reset_pose failed; map origin will be wherever odom currently is" >&2
    fi
    sleep 1
  fi

  # the recorder is already running, so the launch itself must not record a second bag
  LAUNCH_ARGS+=("output_dir:=$RUN_DIR" record:=false)
}

# ---------------------------------------------------------------- replay
replay_relays() {
  RECORD=false
  [ "$RECORD_SET" = true ] && echo '[*] replay: recording option ignored, a replay never records' >&2
  # record:=false last, so it wins over anything passed through
  LAUNCH_ARGS=("${LAUNCH_ARGS[@]/use_sim_time:=false/use_sim_time:=true}" record:=false)
  # a run folder holds its bag in rosbag_*/: use that, or the offset and time limit below read nothing
  # (2026-12-04: replay of run 20261203_192924 got a 60 s mission limit and no start offset)
  REPLAY_NAME=$(basename "${BAG%/}")
  if [ ! -f "$BAG/metadata.yaml" ]; then
    INNER=$(find "$BAG" -mindepth 2 -maxdepth 2 -name metadata.yaml -path '*/rosbag_*' | head -1)
    [ -n "$INNER" ] && BAG=$(dirname "$INNER") && echo "[*] replay: bag $BAG"
  fi
  TMP="$(mktemp -d)"
  # A live bag starts before the robot preparation, so it holds the /reset_pose jump (in run
  # 20261118_185946 from (4.69, 2.18) to (0, 0)). Start after it unless an offset was given.
  if [ -z "$OFFSET" ]; then
    OFFSET=$(python3 - "$BAG" <<'PY' 2>/dev/null || true
import math, sys, rosbag2_py
from rclpy.serialization import deserialize_message
from nav_msgs.msg import Odometry
r = rosbag2_py.SequentialReader()
r.open(rosbag2_py.StorageOptions(uri=sys.argv[1], storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
r.set_filter(rosbag2_py.StorageFilter(topics=['/odom']))
t0 = prev = reset = None
while r.has_next():
    _, data, ts = r.read_next()
    t = ts / 1e9
    p = deserialize_message(data, Odometry).pose.pose.position
    t0 = t0 or t
    if t - t0 > 60:
        break
    # a jump onto the origin: the reset to the identity pose
    if prev and math.hypot(p.x - prev[0], p.y - prev[1]) > 0.02 and math.hypot(p.x, p.y) < 0.01:
        reset = t - t0
    prev = (p.x, p.y)
if reset is not None:
    print(f'{reset + 0.5:.1f}')
PY
)
    [ -n "$OFFSET" ] && echo "[*] replay: starting at ${OFFSET}s, after the recorded odometry reset (--start-offset 0 replays from the start)"
  fi
  # the recorded TF has map->odom from an old SLAM; relay it without the map frame
  # and forward the static TF, so the live SLAM owns map->odom.
  cat > "$TMP/tf_relay.py" <<'PY'
import rclpy
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
class Relay(Node):
    def __init__(self):
        super().__init__('bag_tf_relay')
        self.pub = self.create_publisher(TFMessage, '/tf', 100)
        self.create_subscription(TFMessage, '/old_tf', self.cb, 100)
    def cb(self, msg):
        keep = [t for t in msg.transforms if t.header.frame_id != 'map']
        if keep:
            out = TFMessage(); out.transforms = keep
            self.pub.publish(out)
rclpy.init(); rclpy.spin(Relay())
PY
  # the bag records static TF only at its start, so read it from the bag and keep it latched
  cat > "$TMP/static_relay.py" <<'PY'
import sys
import rclpy
import rosbag2_py
from rclpy.node import Node
from rclpy.serialization import deserialize_message
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from tf2_msgs.msg import TFMessage
latched = QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
def read_static(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    out = []
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/tf_static':
            out.append(deserialize_message(data, TFMessage))
    return out
class R(Node):
    def __init__(self, msgs):
        super().__init__('bag_static_relay')
        self.msgs = msgs
        self.pub = self.create_publisher(TFMessage, '/tf_static', latched)
        self.create_timer(1.0, self.publish_all)
    def publish_all(self):
        for m in self.msgs:
            self.pub.publish(m)
rclpy.init()
rclpy.spin(R(read_static(sys.argv[1])))
PY
  # only what the robot itself publishes. An exclude list let newer outputs of the recorded run through
  # (2026-12-04: its /team7/path, mppi trajectory, camera fog and marker_approach overlapped the replay's
  # own in the viewer, and the old marker_approach reached the new explorer).
  ros2 bag play "$BAG" --clock ${OFFSET:+--start-offset "$OFFSET"} ${RATE:+--rate "$RATE"} \
    --topics /scan /odom /imu /tf /tf_static /oakd/rgb/image_raw/compressed /oakd/rgb/camera_info \
      /hazard_detection /ir_intensity /wheel_status /battery_state /dock_status \
      --remap /tf:=/old_tf /tf_static:=/old_tf_static > "$TMP/bag.log" 2>&1 &
  BAG_PID=$!
  PIDS+=($!)
  python3 "$TMP/tf_relay.py" > "$TMP/tf_relay.log" 2>&1 & PIDS+=($!)
  python3 "$TMP/static_relay.py" "$BAG" > "$TMP/static_relay.log" 2>&1 & PIDS+=($!)
  # the replay ends by itself: when the bag ends, wait for the mission to save its map and targets
  # (REPLAY_GRACE seconds, default 30), then stop the launch with SIGINT like a live run. Without this a
  # replay keeps running after its mission is done (seen on 2026-11-23: about 8 min each).
  (
    while kill -0 "$BAG_PID" 2>/dev/null; do sleep 2; done
    sleep "${REPLAY_GRACE:-30}"
    LP=$(pgrep -f "ros2 launch team7_bringup" | head -1 || true)
    [ -n "$LP" ] && kill -INT "$LP" && echo "[*] replay: bag finished, launch stopped after the grace period" >&2
  ) & PIDS+=($!)
  echo "replay: $BAG on ROS_DOMAIN_ID=$ROS_DOMAIN_ID (logs in $TMP)"
  sleep 3
}

# ---------------------------------------------------------------- run
if [ "$GPU_HIGH" = true ] && [ "$STOCK" = false ]; then
  bash "$HERE/gpu_clock.sh" $$ || true
fi
if [ -n "$BAG" ]; then
  replay_relays
else
  prepare_live
fi

# every run keeps its logs: live runs in their run folder (next to the bag), replays in a replay_* folder.
# console.log is the launch output; ros_logs/ holds each node's own log. tee ignores Ctrl-C, so the
# file still gets the last lines when the run is stopped.
LOG_DIR="${RUN_DIR:-}"
if [ -n "$BAG" ]; then
  [ -n "$LOG_DIR" ] || LOG_DIR="$HOME/team7_runs/replay_${REPLAY_NAME}_$(date +%Y%m%d_%H%M%S_%N)"
  mkdir -p "$LOG_DIR"
  LOG_DIR=$(cd "$LOG_DIR" && pwd)
  export ROS_LOG_DIR="$LOG_DIR/ros_logs"
  # map, targets and autosaves of the replay stay with its logs instead of overwriting ~/team7_run
  LAUNCH_ARGS+=("output_dir:=$LOG_DIR")
  # the mission ends with the bag: its time limit is the bag length after the start offset, so it saves
  # map.pgm and targets.csv when the bag ends (the 590 s default outlasts a 533 s bag and saved nothing).
  # An explicit time_limit:= from the command line wins.
  case " ${EXTRA[*]:-} " in
    *" time_limit:="*) ;;
    *)
      NS=$(awk '/duration:/{getline; print $2; exit}' "$BAG/metadata.yaml" 2>/dev/null || true)
      LIMIT=$(python3 -c 'import sys; print(max(60.0, int(sys.argv[1]) / 1e9 - float(sys.argv[2])))' "${NS:-0}" "${OFFSET:-0}" 2>/dev/null || true)
      [ -n "$LIMIT" ] && LAUNCH_ARGS+=("time_limit:=$LIMIT") && echo "[*] replay: mission time limit ${LIMIT}s (bag length after the start offset)"
      ;;
  esac
fi
echo "[*] run logs: $LOG_DIR"

if [ "$GRAPH" = true ]; then
  # same ROS_DOMAIN_ID as the run (79 on replays); give the nodes time to come up, then refresh in the window.
  # A Nix glibc on LD_LIBRARY_PATH (desktop Mesa setup) breaks PySide2, so leave /nix paths out for it.
  (sleep 15; LD_LIBRARY_PATH="$(tr ':' '\n' <<<"${LD_LIBRARY_PATH:-}" | grep -v '^/nix/' | paste -sd: -)" \
    exec ros2 run rqt_graph rqt_graph) > "$LOG_DIR/rqt_graph.log" 2>&1 &
  PIDS+=($!)
fi
# team7.launch.py opens team7_viz itself (viewer:=true, the default): a second copy here drew everything twice
# (2026-12-04). Start it here only for --stock, or when the launch's viewer is off.
if [ "$VIZ" = true ] && [ "$STOCK" = false ] && ! printf '%s\n' ${EXTRA[@]+"${EXTRA[@]}"} | grep -q '^viewer:=false'; then
  VIZ=false
fi
if [ "$VIZ" = true ]; then
  # always the main workspace: the --stock cache builds only team7_nodes and team7_bringup
  VIZ_BIN="$HERE/../ros2_ws/install/team7_viz/lib/team7_viz/team7_viz"
  if [ -x "$VIZ_BIN" ]; then
    (set +u; source "$HERE/../ros2_ws/install/setup.bash"; exec "$VIZ_BIN") > "$LOG_DIR/team7_viz.log" 2>&1 &
    PIDS+=($!)
  else
    echo "warning: --viz: $VIZ_BIN not built (cd host_ws/ros2_ws && colcon build --packages-select team7_viz)" >&2
  fi
fi
echo "launch: team7.launch.py ${LAUNCH_ARGS[*]}"
# Started from a script or in the background, bash hands SIGINT down as ignored, and the documented
# stop (kill -INT on the launch) would do nothing. Reset it to the default for the launch and its nodes.
python3 -c 'import os, signal, sys; signal.signal(signal.SIGINT, signal.SIG_DFL); os.execvp(sys.argv[1], sys.argv[1:])' \
  ros2 launch team7_bringup team7.launch.py "${LAUNCH_ARGS[@]}" 2>&1 | (trap '' INT; exec tee -a "$LOG_DIR/console.log")
