# fast_search: find 3 ArUco markers in the known room, unknown start pose

Runs on the rust_base stack (SLAM, MPPI navigator, ArUco detector, marker_mapper, mission) in place of its
explorer. The rust_base branch is not changed: `host_ws/scripts/run_fast_search.sh` makes a detached work tree of
rust_base `53d2b17` (latest rust_base) next to this repository, copies this folder into it, builds and runs.

```bash
bash host_ws/scripts/run_fast_search.sh                       # room drawing model, ARUCO_ORIGINAL
bash host_ws/scripts/run_fast_search.sh marker_dict:=6X6_250  # test prints
bash host_ws/scripts/run_fast_search.sh --reference ~/team7_runs/<run>/map.yaml   # map saved here earlier
```

## Algorithm

1. spin once in place (camera sweep; SLAM sees the room)
2. localize: the SLAM map is matched against the room reference over all headings and positions, coarse to
   fine (truncated distance-field score). The reference is the drawing model (`fast_search:` in team7.yaml), or a
   map saved in this room. Ambiguous match: move 1.5 m and match again (2 tries), then fall back to step 5
3. tour: camera-coverage viewpoints (greedy set cover of wall cells: range 2.3 m, field of view, incidence <= 62 deg,
   line of sight), visited as a loop entered where the expected time to a random marker is lowest. Looks whose
   wall was already seen on the way are skipped. Drawing room: 13 viewpoints, about 290 s for the whole loop
4. a marker seen but not confirmed: three close views (1 m, facing and +-0.4 rad), then back to the tour
5. tour done or no match: plan on the live map (walls not seen yet, then frontiers)

The mission node stops when 3 ids are confirmed. RViz: `/team7/fast_search/room` shows the reference walls where
localization put them, `/team7/frontiers` the remaining viewpoints.

## Files

| file | goes to (in the rust_base work tree) |
|---|---|
| `tb4_search/` | `crates/tb4_search`: localization, viewpoint planning, search policy (no ROS) |
| `fast_search.rs` | `host_ws/ros2_ws/src/team7_nodes/src/bin/`: ROS node |
| `rust_base.patch` | registers the crate and node, `explorer:=fast_search`, `search_reference:=`, `nav2_speed:=` launch args, `fast_search:` parameters |

Tests (in the work tree after `--prepare-only`): `cargo test --release -p tb4_search`.
The room model is read off the drawing (about +-0.2 m); the hatched centre is keep-out. Edit `room_*` in
team7.yaml (patch) if the room differs.
