#[derive(Debug, Clone, PartialEq)]
pub struct MppiParams {
    pub horizon: usize,
    pub dt: f64,
    pub samples: usize,
    pub iterations: usize,
    pub temperature: f64,
    pub noise_v: f64,
    pub noise_w: f64,
    pub vx_min: f64,
    pub vx_max: f64,
    pub wz_max: f64,
    pub ax_max: f64,
    pub aw_max: f64,
    /// 0 = available parallelism
    pub threads: usize,
    /// samples on the GPU (Vulkan, feature `gpu`); the CPU threads when there is none
    pub gpu: bool,
    pub seed: u64,
    pub robot_radius: f64,
    pub path_resolution: f64,

    pub path_distance_weight: f64,
    pub path_follow_weight: f64,
    pub follow_lookahead: f64,
    pub path_angle_weight: f64,
    pub heading_lookahead: f64,
    pub goal_weight: f64,
    pub goal_activate_dist: f64,
    pub goal_heading_weight: f64,
    /// distance at which goal heading is scored before xy tolerance is reached; 0 = only after
    pub goal_heading_activate: f64,
    /// a path end with less clearance than this (a frontier goal the map has since filled) is replaced by
    /// the last path point that has it, at most `goal_backoff` back along the path; 0 = off
    pub goal_clearance: f64,
    pub goal_backoff: f64,
    /// s standing still within goal_backoff of the goal that count as reaching it (it is as close as the
    /// obstacle cost lets the robot get); 0 = off
    pub goal_settle_time: f64,
    pub obstacle_weight: f64,
    /// soft obstacle cost band beyond robot_radius
    pub inflation: f64,
    pub collision_cost: f64,
    /// s: a sample hitting an obstacle within this time collides (collision_cost); a later hit ends the sample
    /// there with late_collision_cost x the share of the horizon it lost. 0 = the whole horizon. A long horizon
    /// needs it: in a tight room nearly every 6 s sample touches something and the robot stood still
    pub collision_horizon: f64,
    pub late_collision_cost: f64,
    pub smoothness_weight: f64,
    pub twirl_weight: f64,
    pub prefer_forward_weight: f64,

    /// heading error (rad) to the lookahead point that switches to rotate-in-place
    pub rotate_in_place_angle: f64,
    pub rotate_exit_angle: f64,
    /// a rotate-in-place does not start while the robot is closer than this to an obstacle (it then
    /// turns while creeping forward, with the obstacle cost); 0 = off
    pub rotate_min_clearance: f64,
    /// rad/s per rad of heading error: rotate-in-place and the final heading turn are commanded directly,
    /// the short way round, instead of sampled; 0 = sampled by MPPI (live 20261203_192924: the sampled turn
    /// kept its old direction and crept the long way at 0.26 rad/s, 210-345 deg turns of 10-16 s)
    pub direct_turn_gain: f64,
    /// rad/s, least turn rate of a direct turn, so the last degrees do not crawl
    pub direct_turn_min: f64,
    /// rad: the final heading turn goes in steps of this much with a still hold (`turn_hold`) between them, so the
    /// camera gets sharp frames on the way round (marker_mapper drops frames turning faster than 0.3 rad/s, so a
    /// smooth turn read nothing until it stopped). 0 = one smooth turn
    pub turn_step: f64,
    /// s standing still after each turn step
    pub turn_hold: f64,
    pub smoothing: bool,
    pub v_deadband: f64,
    pub w_deadband: f64,
    pub goal_tolerance_xy: f64,
    pub goal_tolerance_yaw: f64,
    /// cost penalty for a sample whose mean |v| lies in (0, deadband_v); 0 = off.
    /// Unlike `v_deadband`, which zeroes the output command, this only steers the choice of samples.
    pub deadband_v: f64,
    /// as `deadband_v`, for mean |w|; 0 = off
    pub deadband_w: f64,
}

impl Default for MppiParams {
    fn default() -> Self {
        Self {
            horizon: 40,
            dt: 0.05,
            samples: 1000,
            iterations: 1,
            temperature: 0.15,
            noise_v: 0.1,
            noise_w: 0.5,
            vx_min: 0.0,
            vx_max: 0.30,
            wz_max: 1.9,
            ax_max: 1.0,
            aw_max: 3.2,
            threads: 4,
            seed: 42,
            robot_radius: 0.18,
            path_resolution: 0.05,

            path_distance_weight: 4.0,
            path_follow_weight: 6.0,
            follow_lookahead: 0.7,
            path_angle_weight: 1.5,
            heading_lookahead: 0.4,
            goal_weight: 6.0,
            goal_activate_dist: 0.6,
            goal_heading_weight: 4.0,
            goal_heading_activate: 0.0,
            goal_clearance: 0.33,
            goal_backoff: 0.4,
            goal_settle_time: 0.0,
            obstacle_weight: 6.0,
            inflation: 0.30,
            collision_cost: 1e6,
            collision_horizon: 0.0,
            late_collision_cost: 5.0,
            smoothness_weight: 0.3,
            twirl_weight: 0.05,
            prefer_forward_weight: 5.0,

            rotate_in_place_angle: 1.2,
            rotate_exit_angle: 0.35,
            rotate_min_clearance: 0.0,
            direct_turn_gain: 1.5,
            direct_turn_min: 0.3,
            turn_step: 0.0,
            turn_hold: 0.5,
            smoothing: true,
            gpu: false,
            v_deadband: 0.005,
            w_deadband: 0.01,
            goal_tolerance_xy: 0.10,
            goal_tolerance_yaw: 0.15,
            deadband_v: 0.0,
            deadband_w: 0.0,
        }
    }
}

impl MppiParams {
    /// m the horizon covers at full speed
    pub fn reach(&self) -> f64 {
        self.vx_max.max(-self.vx_min) * self.horizon as f64 * self.dt
    }

    /// m round the robot a viewer shows the MPPI's cost in: its reach and a margin, at least 2 m
    pub fn local_view_radius(&self) -> f64 {
        (self.reach() + 0.5).max(2.0)
    }

    /// set one field by name (counts and flags from the number); for sweeps
    pub fn set(&mut self, name: &str, x: f64) -> Result<(), String> {
        let f = match name {
            "horizon" => {
                self.horizon = x as usize;
                return Ok(());
            }
            "samples" => {
                self.samples = x as usize;
                return Ok(());
            }
            "iterations" => {
                self.iterations = x as usize;
                return Ok(());
            }
            "threads" => {
                self.threads = x as usize;
                return Ok(());
            }
            "smoothing" => {
                self.smoothing = x != 0.0;
                return Ok(());
            }
            "gpu" => {
                self.gpu = x != 0.0;
                return Ok(());
            }
            "dt" => &mut self.dt,
            "temperature" => &mut self.temperature,
            "noise_v" => &mut self.noise_v,
            "noise_w" => &mut self.noise_w,
            "vx_min" => &mut self.vx_min,
            "deadband_v" => &mut self.deadband_v,
            "deadband_w" => &mut self.deadband_w,
            "ax_max" => &mut self.ax_max,
            "aw_max" => &mut self.aw_max,
            "robot_radius" => &mut self.robot_radius,
            "path_distance_weight" => &mut self.path_distance_weight,
            "path_follow_weight" => &mut self.path_follow_weight,
            "follow_lookahead" => &mut self.follow_lookahead,
            "path_angle_weight" => &mut self.path_angle_weight,
            "heading_lookahead" => &mut self.heading_lookahead,
            "goal_weight" => &mut self.goal_weight,
            "goal_activate_dist" => &mut self.goal_activate_dist,
            "goal_heading_weight" => &mut self.goal_heading_weight,
            "goal_heading_activate" => &mut self.goal_heading_activate,
            "goal_clearance" => &mut self.goal_clearance,
            "goal_backoff" => &mut self.goal_backoff,
            "goal_settle_time" => &mut self.goal_settle_time,
            "obstacle_weight" => &mut self.obstacle_weight,
            "inflation" => &mut self.inflation,
            "collision_cost" => &mut self.collision_cost,
            "collision_horizon" => &mut self.collision_horizon,
            "late_collision_cost" => &mut self.late_collision_cost,
            "smoothness_weight" => &mut self.smoothness_weight,
            "twirl_weight" => &mut self.twirl_weight,
            "prefer_forward_weight" => &mut self.prefer_forward_weight,
            "rotate_in_place_angle" => &mut self.rotate_in_place_angle,
            "rotate_exit_angle" => &mut self.rotate_exit_angle,
            "rotate_min_clearance" => &mut self.rotate_min_clearance,
            "direct_turn_gain" => &mut self.direct_turn_gain,
            "direct_turn_min" => &mut self.direct_turn_min,
            "turn_step" => &mut self.turn_step,
            "turn_hold" => &mut self.turn_hold,
            "goal_tolerance_xy" => &mut self.goal_tolerance_xy,
            "goal_tolerance_yaw" => &mut self.goal_tolerance_yaw,
            _ => return Err(format!("unknown MPPI parameter {name}")),
        };
        *f = x;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_local_view_follows_the_horizon() {
        let p = MppiParams::default();
        assert!((p.reach() - 0.6).abs() < 1e-9);
        assert_eq!(p.local_view_radius(), 2.0);
        let long = MppiParams { horizon: 160, ..p };
        assert!((long.local_view_radius() - 2.9).abs() < 1e-9);
    }

    #[test]
    fn set_by_name() {
        let mut p = MppiParams::default();
        p.set("temperature", 0.4).unwrap();
        p.set("samples", 500.0).unwrap();
        p.set("smoothing", 0.0).unwrap();
        assert_eq!((p.temperature, p.samples, p.smoothing), (0.4, 500, false));
        assert!(p.set("nope", 1.0).is_err());
    }
}

#[cfg(test)]
mod name_tests {
    use super::*;

    fn get(p: &MppiParams, name: &str) -> f64 {
        match name {
            "noise_v" => p.noise_v,
            "noise_w" => p.noise_w,
            "temperature" => p.temperature,
            "vx_min" => p.vx_min,
            "rotate_in_place_angle" => p.rotate_in_place_angle,
            "rotate_exit_angle" => p.rotate_exit_angle,
            "rotate_min_clearance" => p.rotate_min_clearance,
            "deadband_v" => p.deadband_v,
            "deadband_w" => p.deadband_w,
            _ => panic!("no getter for {name}"),
        }
    }

    #[test]
    fn stabilisation_knobs_round_trip_by_name() {
        let names = [
            "noise_v",
            "noise_w",
            "temperature",
            "vx_min",
            "rotate_in_place_angle",
            "rotate_exit_angle",
            "deadband_v",
            "deadband_w",
            "rotate_min_clearance",
        ];
        for (i, name) in names.iter().enumerate() {
            let mut p = MppiParams::default();
            let x = 0.01 * (i as f64 + 1.0) * if i == 3 { -1.0 } else { 1.0 };
            p.set(name, x).unwrap();
            assert_eq!(get(&p, name), x, "{name}");
            // no other knob moved
            for other in names.iter().filter(|n| *n != name) {
                assert_eq!(get(&p, other), get(&MppiParams::default(), other), "{name} leaked into {other}");
            }
        }
    }
}

impl MppiParams {
    /// the navigator node's MPPI (team7.yaml `navigator`, same keys and defaults)
    pub fn from_params(p: &impl tb4_core::ParamGet) -> Self {
        MppiParams {
            samples: p.i64("mppi_samples", 1000) as usize,
            horizon: p.i64("mppi_horizon", 40) as usize,
            threads: p.i64("mppi_threads", 4) as usize,
            gpu: p.bool("mppi_gpu", false),
            collision_horizon: p.f64("mppi_collision_horizon", 0.0),
            late_collision_cost: p.f64("mppi_late_collision_cost", 5.0),
            vx_max: p.f64("vx_max", 0.30),
            wz_max: p.f64("wz_max", 1.9),
            // the plan's accelerations: set them to what the velocity_smoother after the navigator lets through, or
            // MPPI plans turns the robot cannot follow and weaves
            ax_max: p.f64("ax_max", 1.0),
            aw_max: p.f64("aw_max", 3.2),
            goal_tolerance_xy: p.f64("goal_tolerance_xy", 0.15),
            goal_tolerance_yaw: p.f64("goal_tolerance_yaw", 0.3),
            // goal clearance was fixed at 0.33 m (more than the centre distance of a 0.6 m gap): a goal in a gap was
            // cut back to its mouth and counted as reached. 0.20 m is the robot radius plus 2 cm.
            goal_clearance: p.f64("goal_clearance", 0.20),
            goal_backoff: p.f64("goal_backoff", 0.4),
        // s standing still within goal_backoff of the goal that count as reached; 0 = off
        goal_settle_time: p.f64("goal_settle_time", 0.0),
            // heading error that starts a rotate-in-place, and the error that ends it (was fixed at 1.2 and 0.35 rad)
            rotate_in_place_angle: p.f64("rotate_in_place_angle", 1.2),
            rotate_exit_angle: p.f64("rotate_exit_angle", 0.35),
            // 0 = off; a rotate-in-place does not start closer than this to an obstacle
            rotate_min_clearance: p.f64("rotate_min_clearance", 0.0),
            // rad/s per rad: turns in place are commanded the short way, not sampled; 0 = sampled (old behaviour)
            direct_turn_gain: p.f64("direct_turn_gain", 1.5),
            direct_turn_min: p.f64("direct_turn_min", 0.3),
            turn_step: p.f64("turn_step", 0.0),
            turn_hold: p.f64("turn_hold", 0.5),
            ..MppiParams::default()
        }
    }
}
