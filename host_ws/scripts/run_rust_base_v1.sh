#!/usr/bin/env bash
set -euo pipefail
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)

if [[ "${1:-}" == --help || "${1:-}" == -h ]]; then
  printf '%s\n' 'Run with no arguments to start V1 using the marker settings in this script.' \
    'Set TB4_DOMAIN to match the robot ROS domain (default: 7).' \
    'Use --disable-joystick to update the Pi and check the connection without driving.' \
    'Example connection check: bash host_ws/scripts/run_rust_base_v1.sh --check'
  printf '\n'
  exec "${TEAM7_PYTHON:-python3}" "$HERE/../robot_runtime/run_rust_base_v1.py" --help
fi

if (( $# == 0 )) || [[ $# == 1 && $1 == --no-record ]]; then
  # The marker side length is in metres.
  set -- --execute \
    --marker-size 0.10 --marker-ids 8 19 29 "$@"
fi

if [[ "$(uname -s)" != Linux ]]; then
  echo 'Run this launcher on the Ubuntu ROS 2 Jazzy host connected to the TurtleBot4.' >&2
  exit 2
fi
ros_setup=/opt/ros/jazzy/setup.bash
[[ -f "$ros_setup" ]] || { echo "Missing $ros_setup" >&2; exit 2; }
set +u
source "$ros_setup"
set -u

if [[ "${1:-}" == --disable-joystick ]]; then
  if (( $# != 1 )); then
    echo 'Run --disable-joystick on its own. It applies the change and checks the connection.' >&2
    exit 2
  fi
  bash "$HERE/disable_v1_joystick.sh"
  set -- --check
fi

exec "${TEAM7_PYTHON:-/usr/bin/python3}" -u "$HERE/../robot_runtime/run_rust_base_v1.py" "$@"
