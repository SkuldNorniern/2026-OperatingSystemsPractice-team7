//! Headless, deterministic, faster-than-real-time closed loop for the team7 TurtleBot 4 stack.
//!
//! The robot, lidar, camera and world are simulated in 2D; the decision code is the real one:
//! `tb4_slam` (scan matching map), the navigator logic (`nav`, a copy of the node's tick on
//! `tb4_planning` + `tb4_control`), the velocity chain, `tb4_explore::ExplorerPolicy` and the marker
//! fusion `tb4_markers::Tracker` fed with simulated detections (`vision`).
//! Everything runs on a simulated clock. `Sim::state` gives a snapshot for a later viewer.

pub mod chain;
pub mod drive;
pub mod metrics;
pub mod nav;
pub mod robot;
pub mod sensors;
pub mod sim;
pub mod vision;
pub mod world;
pub mod worlds;

pub use metrics::Metrics;
pub use sim::{SET_NAMES, Sim, SimConfig, SimState};
pub use world::World;

/// team7.yaml, the robot's config. The sim builds each node's params from its section with the node's own
/// mapping (`SlamParams::from_params`, ...), so a yaml change reaches the sim as it reaches the robot
pub const TEAM7_YAML: &str = include_str!("../../../host_ws/ros2_ws/src/team7_bringup/config/team7.yaml");

/// one node's section of team7.yaml
pub fn team7_section(node: &str) -> tb4_core::YamlSection {
    tb4_core::YamlSection::new(TEAM7_YAML, node)
}

#[cfg(test)]
mod tests {
    use super::*;
    use tb4_core::ParamGet;

    #[test]
    fn the_assumed_marker_size_is_the_launch_default() {
        let launch = std::fs::read_to_string(concat!(env!("CARGO_MANIFEST_DIR"), "/../../host_ws/ros2_ws/src/team7_bringup/launch/team7.launch.py")).unwrap();
        assert!(launch.contains(&format!("('marker_size', '{}'", crate::sim::ASSUMED_MARKER_SIZE)));
    }

    #[test]
    fn mixed_marker_sizes_stay_in_range_and_repeat_per_seed() {
        let sizes = |seed| {
            let mut c = crate::sim::SimConfig::team7(crate::worlds::lab_plus());
            c.seed = seed;
            c.marker_sizes = (0.08, 0.25);
            crate::sim::Sim::new(c).metrics().markers.iter().map(|m| m.size).collect::<Vec<_>>()
        };
        let a = sizes(3);
        assert!(a.iter().all(|s| (0.08..=0.25).contains(s)), "{a:?}");
        assert!(a.iter().any(|&s| (s - a[0]).abs() > 0.01), "{a:?}");
        assert_eq!(a, sizes(3));
        assert_ne!(a, sizes(4));
    }

    #[test]
    fn the_sim_config_is_team7_yaml() {
        let c = SimConfig::team7(worlds::small());
        let (ex, sl, nv, mm) = (team7_section("explorer"), team7_section("slam"), team7_section("navigator"), team7_section("marker_mapper"));
        let nan = f64::NAN;
        assert_eq!(c.slam.resolution, sl.f64("resolution", nan));
        assert_eq!(c.slam.max_range, sl.f64("max_range", nan));
        assert_eq!(c.slam.loop_robust_phi, sl.f64("loop_robust_phi", nan));
        assert_eq!(c.explorer.abort_ban_radius, ex.f64("abort_ban_radius", nan));
        assert_eq!(c.explorer.abort_ban_duration, ex.f64("abort_ban_duration", nan));
        assert_eq!(c.explorer.view_detour, ex.f64("view_detour", nan));
        assert_eq!(c.explorer.approach_budget, ex.f64("approach_budget", nan));
        assert_eq!(c.explorer.explore.min_frontier_cells as i64, ex.i64("min_frontier_cells", -1));
        assert_eq!(c.explorer_period, ex.f64("period", nan));
        let cov = c.explorer.coverage.as_ref().expect("camera_coverage");
        assert_eq!(cov.half_fov, ex.f64("camera_half_fov", nan));
        // the sim's camera width, as the robot's: camera_range scaled from camera_range_width, capped
        let cam = crate::sensors::CameraParams::default();
        assert_eq!(cam.fx, ex.f64("camera_fx", nan));
        assert_eq!(cam.fx, team7_section("aruco_detector").f64("camera_fx", nan));
        let width = (2.0 * cam.fx * (cam.hfov / 2.0).tan()).round();
        let want = (ex.f64("camera_range", nan) * width / ex.f64("camera_range_width", nan)).min(ex.f64("camera_range_max", nan));
        assert!((cov.range - want).abs() < 0.01, "{} vs {want}", cov.range);
        assert_eq!(c.nav.goal_timeout, nv.f64("goal_timeout", nan));
        assert_eq!(c.nav.cs.robot_radius, nv.f64("robot_radius", nan));
        assert_eq!(c.nav.mppi.vx_max, nv.f64("vx_max", nan));
        assert_eq!(c.vision.max_turn_rate, mm.f64("max_turn_rate", nan));
        assert_eq!(c.locate.max_range, mm.f64("max_range", nan));
    }

    #[test]
    fn small_world_closed_loop_maps_and_moves_without_collision() {
        let mut cfg = SimConfig::team7(worlds::small());
        cfg.nav.mppi.threads = 1;
        let mut sim = Sim::new(cfg);
        sim.run_until(60.0);
        let m = sim.metrics();
        assert!(m.distance > 1.0, "{}", m.table());
        assert!(m.final_area > 4.0, "{}", m.table());
        assert_eq!(m.collisions, 0, "{}", m.table());
        assert!(m.explorer.sent > 0);
        assert!(m.max_pose_error < 0.3, "{}", m.table());
    }

    #[test]
    fn same_seed_same_run() {
        let run = || {
            let mut cfg = SimConfig::team7(worlds::small());
            cfg.perfect_pose = true;
            let mut sim = Sim::new(cfg);
            sim.run_until(25.0);
            let s = sim.state();
            (s.truth, sim.metrics().final_area)
        };
        assert_eq!(run(), run());
    }
}
