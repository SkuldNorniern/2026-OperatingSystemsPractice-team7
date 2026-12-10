#!/usr/bin/env bash
# usage: run_fast_search.sh [--reference MAP_YAML|none] [--prepare-only] [run_demo.sh options] [name:=value ...]
# Fast ArUco search in the known room from an unknown start pose (host_ws/fast_search/README.md).
# The rust_base branch is never changed: a detached work tree of the latest rust_base commit, 53d2b17
# is made next to this repository, host_ws/fast_search is copied into it on every run, it is built with
# colcon and its run_demo.sh is started with explorer:=fast_search.
#   --reference MAP_YAML  localize in a map saved in this room on an earlier run (better than the drawing model)
#   --reference none      no room reference: search on the live SLAM map only
#   --prepare-only        make, update and build the work tree, then stop
# Work tree: TEAM7_FAST_SEARCH_WS (default ../<repo name>-rust_base-fast_search). Ubuntu ROS 2 Jazzy host only.
# Examples:
#   bash host_ws/scripts/run_fast_search.sh
#   bash host_ws/scripts/run_fast_search.sh marker_dict:=6X6_250
#   bash host_ws/scripts/run_fast_search.sh --reference ~/team7_runs/<run>/map.yaml
set -euo pipefail
HERE=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
REPO=$(cd -- "$HERE/../.." && pwd)
OVERLAY="$REPO/host_ws/fast_search"
COMMIT=53d2b17dcff96e29ca4ed93e3d6f3d98f8acfb19
WS="${TEAM7_FAST_SEARCH_WS:-$(dirname "$REPO")/$(basename "$REPO")-rust_base-fast_search}"

args=()
prepare_only=false
speed_set=false
while (($#)); do
  case "$1" in
    --reference) args+=("search_reference:=${2:?--reference needs a map.yaml path or none}"); shift ;;
    --prepare-only) prepare_only=true ;;
    --help|-h) sed -n "2,/^set -euo/{/^#/p}" "$0"; exit 0 ;;
    nav2_speed:=*) speed_set=true; args+=("$1") ;;
    *) args+=("$1") ;;
  esac
  shift
done
$speed_set || args+=("nav2_speed:=0.28")

if [[ "$(uname -s)" != Linux ]]; then
  echo 'Run this on the Ubuntu ROS 2 Jazzy host connected to the TurtleBot 4.' >&2
  exit 2
fi

# work tree of rust_base at the pinned commit (detached: no branch is created or moved)
if [[ ! -e "$WS/.git" ]]; then
  git -C "$REPO" cat-file -e "$COMMIT^{commit}" 2>/dev/null || git -C "$REPO" fetch origin rust_base
  git -C "$REPO" worktree add --detach "$WS" "$COMMIT"
fi
[[ "$(git -C "$WS" rev-parse HEAD)" == "$COMMIT" ]] || { echo "$WS is not at rust_base $COMMIT; move it away or set TEAM7_FAST_SEARCH_WS" >&2; exit 2; }

# copy the overlay in fresh: tracked files back to the commit, then the patch and the new files
git -C "$WS" checkout -q -- .
git -C "$WS" apply "$OVERLAY/rust_base.patch"
mkdir -p "$WS/crates/tb4_search"
cp -R "$OVERLAY/tb4_search/." "$WS/crates/tb4_search/"
cp "$OVERLAY/fast_search.rs" "$WS/host_ws/ros2_ws/src/team7_nodes/src/bin/fast_search.rs"

set +u
source /opt/ros/jazzy/setup.bash
set -u
(cd "$WS/host_ws/ros2_ws" && colcon build --symlink-install --packages-select team7_nodes team7_bringup)
echo "[*] fast_search built in $WS"
$prepare_only && exit 0
exec bash "$WS/host_ws/scripts/run_demo.sh" explorer:=fast_search "${args[@]}"
