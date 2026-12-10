//! Driving quality: speed while moving, time near the speed cap, stop-to-turn events, command jitter
//! (navigator output before the smoother) and jitter of the predicted MPPI trajectory.

use crate::metrics::{Motion, STILL_V};

/// share of the speed cap that counts as "at the cap"
pub const AT_CAP: f64 = 0.8;

#[derive(Debug, Clone, Default)]
pub struct DriveTracker {
    /// distance and time with |v| >= STILL_V (m, s)
    pub moving_distance: f64,
    pub moving_time: f64,
    /// time with |v| >= AT_CAP * cap
    pub time_at_cap: f64,
    /// in-place turns that follow driving (a stop, then turning, before driving again)
    pub stop_turns: u64,
    /// navigator entries into MPPI rotate-in-place mode
    pub rotate_entries: u64,
    /// navigator ticks in rotate-in-place mode (s)
    pub time_rotate_mode: f64,
    last_moving: Option<Motion>,
    rotating: bool,
    prev_cmd: Option<(f64, f64)>,
    /// |dv|, |dw| between consecutive navigator commands (20 Hz) while a goal is active
    pub dv: Vec<f64>,
    pub dw: Vec<f64>,
    prev_traj: Option<(Vec<(f64, f64)>, u64)>,
    /// endpoint movement between consecutive solves with the same path and goal (m)
    pub end_jump: Vec<f64>,
    /// same, time-aligned: this solve's pose at t+(H-1)dt vs the previous solve's at the same time (m)
    pub end_jitter: Vec<f64>,
    /// moving below AT_CAP * cap, per cause (s), sampled per navigator tick
    pub slow: std::collections::BTreeMap<&'static str, f64>,
    /// driving (|v| >= WEAVE_V) while turning faster than WEAVE_W: frames the camera drops (s)
    pub weave_time: f64,
    pub weave_drive_time: f64,
    /// turning direction changes (|w| past WEAVE_FLIP_W each way) while driving: a weaving path
    pub weave_flips: u64,
    weave_sign: f64,
}

/// driving at this speed or more counts for the weave numbers (m/s)
pub const WEAVE_V: f64 = 0.1;
/// marker_mapper drops frames turning faster than this (rad/s)
pub const WEAVE_W: f64 = 0.3;
pub const WEAVE_FLIP_W: f64 = 0.15;

/// what the sim knows at a navigator tick, to name why the robot moves below the cap
#[derive(Debug, Clone, Copy)]
pub struct SlowInput {
    /// measured base speed, navigator command
    pub v: f64,
    pub nav_cmd: (f64, f64),
    pub cap: f64,
    pub rotating: bool,
    /// /speed_limit active (marker_mapper slow_on_tentative)
    pub limited: bool,
    /// collision monitor scale
    pub monitor: f64,
    pub goal_dist: f64,
    /// obstacle field clearance at the robot, and robot_radius + inflation of MPPI
    pub clearance: f64,
    pub obstacle_band: f64,
}

impl SlowInput {
    /// first matching cause, in this order
    pub fn cause(&self) -> &'static str {
        if self.rotating {
            "rotate mode"
        } else if self.limited {
            "marker speed limit"
        } else if self.monitor < 1.0 {
            "collision monitor"
        } else if self.nav_cmd.0 >= AT_CAP * self.cap {
            "ramp (command at cap)"
        } else if self.goal_dist < 0.6 {
            "goal approach"
        } else if self.clearance < self.obstacle_band {
            "obstacle cost band"
        } else if self.nav_cmd.1.abs() > 0.35 {
            "curve (|w| > 0.35)"
        } else {
            "other"
        }
    }
}

impl DriveTracker {
    /// one physics step of `dt` with the measured base velocity and the distance it moved
    pub fn on_physics(&mut self, dt: f64, v: f64, w: f64, motion: Motion, ds: f64, cap: f64) {
        if v.abs() >= WEAVE_V {
            self.weave_drive_time += dt;
            if w.abs() > WEAVE_W {
                self.weave_time += dt;
            }
            if w.abs() > WEAVE_FLIP_W {
                if self.weave_sign != 0.0 && w.signum() != self.weave_sign {
                    self.weave_flips += 1;
                }
                self.weave_sign = w.signum();
            }
        }
        if v.abs() >= STILL_V {
            self.moving_distance += ds;
            self.moving_time += dt;
            if v.abs() >= AT_CAP * cap {
                self.time_at_cap += dt;
            }
        }
        if motion != Motion::Still {
            if motion == Motion::Turning && self.last_moving == Some(Motion::Driving) {
                self.stop_turns += 1;
            }
            self.last_moving = Some(motion);
        }
    }

    /// one navigator tick of `dt` with a goal active
    pub fn on_slow(&mut self, dt: f64, s: &SlowInput) {
        if s.v.abs() >= STILL_V && s.v.abs() < AT_CAP * s.cap {
            *self.slow.entry(s.cause()).or_default() += dt;
        }
    }

    /// one navigator tick: published command (None = nothing published or no goal), MPPI rotate mode,
    /// predicted trajectory and a key that changes whenever the goal or the path changes
    pub fn on_nav(&mut self, cmd: Option<(f64, f64)>, rotating: bool, dt: f64, traj: Vec<(f64, f64)>, path_key: u64) {
        if rotating {
            self.time_rotate_mode += dt;
            if !self.rotating {
                self.rotate_entries += 1;
            }
        }
        self.rotating = rotating;
        if let (Some(a), Some(b)) = (self.prev_cmd, cmd) {
            self.dv.push((b.0 - a.0).abs());
            self.dw.push((b.1 - a.1).abs());
        }
        self.prev_cmd = cmd;
        if let Some((prev, key)) = self.prev_traj.as_ref()
            && *key == path_key
            && prev.len() == traj.len()
            && traj.len() >= 2
        {
            let n = traj.len();
            let d = |a: (f64, f64), b: (f64, f64)| (a.0 - b.0).hypot(a.1 - b.1);
            self.end_jump.push(d(traj[n - 1], prev[n - 1]));
            self.end_jitter.push(d(traj[n - 2], prev[n - 1]));
        }
        self.prev_traj = (!traj.is_empty()).then_some((traj, path_key));
    }
}

/// what the metrics report
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DriveSummary {
    /// distance / time with |v| >= STILL_V (m/s)
    pub moving_speed: f64,
    /// share of moving time with |v| >= AT_CAP * cap
    pub at_cap_share: f64,
    pub stop_turns: u64,
    pub rotate_entries: u64,
    pub time_rotate_mode: f64,
    /// p95 of |dw| (rad/s) and |dv| (m/s) per navigator tick
    pub cmd_dw_p95: f64,
    pub cmd_dv_p95: f64,
    /// p95 of the trajectory endpoint movement per solve, raw and time-aligned (m)
    pub end_jump_p95: f64,
    pub end_jitter_p95: f64,
    pub slow: std::collections::BTreeMap<&'static str, f64>,
    /// share of driving time turning faster than WEAVE_W, and turning direction changes per metre driven
    pub weave_share: f64,
    pub weave_flips_per_m: f64,
}

impl DriveTracker {
    pub fn summary(&self) -> DriveSummary {
        DriveSummary {
            moving_speed: self.moving_distance / self.moving_time.max(1e-9),
            at_cap_share: self.time_at_cap / self.moving_time.max(1e-9),
            stop_turns: self.stop_turns,
            rotate_entries: self.rotate_entries,
            time_rotate_mode: self.time_rotate_mode,
            cmd_dw_p95: quantile(&self.dw, 0.95),
            cmd_dv_p95: quantile(&self.dv, 0.95),
            end_jump_p95: quantile(&self.end_jump, 0.95),
            end_jitter_p95: quantile(&self.end_jitter, 0.95),
            slow: self.slow.clone(),
            weave_share: self.weave_time / self.weave_drive_time.max(1e-9),
            weave_flips_per_m: self.weave_flips as f64 / self.moving_distance.max(1e-9),
        }
    }
}

/// changes whenever the path or the goal changes
pub fn path_key(path: &[(f64, f64)], goal: Option<(f64, f64)>) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut h = std::collections::hash_map::DefaultHasher::new();
    for &(x, y) in path.iter().chain(goal.as_slice()) {
        (x.to_bits(), y.to_bits()).hash(&mut h);
    }
    h.finish()
}

/// `q` quantile (0..1, nearest rank) of `v`; 0 for no samples
pub fn quantile(v: &[f64], q: f64) -> f64 {
    if v.is_empty() {
        return 0.0;
    }
    let mut s = v.to_vec();
    s.sort_by(f64::total_cmp);
    s[((q * s.len() as f64).ceil() as usize).clamp(1, s.len()) - 1]
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn quantiles() {
        assert_eq!(quantile(&[], 0.95), 0.0);
        let v: Vec<f64> = (1..=100).map(f64::from).collect();
        assert_eq!(quantile(&v, 0.95), 95.0);
        assert_eq!(quantile(&v, 1.0), 100.0);
    }

    #[test]
    fn stop_turns_and_cap() {
        let mut d = DriveTracker::default();
        let seq = [Motion::Driving, Motion::Still, Motion::Turning, Motion::Turning, Motion::Driving, Motion::Turning, Motion::Still, Motion::Turning];
        for m in seq {
            d.on_physics(0.1, if m == Motion::Driving { 0.25 } else { 0.0 }, 0.0, m, 0.025, 0.26);
        }
        assert_eq!(d.stop_turns, 2);
        assert!((d.moving_time - 0.2).abs() < 1e-12 && (d.time_at_cap - 0.2).abs() < 1e-12);
    }

    #[test]
    fn trajectory_jitter_only_on_the_same_path() {
        let mut d = DriveTracker::default();
        let tr = |x0: f64| (0..4).map(|i| (x0 + i as f64 * 0.1, 0.0)).collect::<Vec<_>>();
        d.on_nav(Some((0.2, 0.0)), false, 0.05, tr(0.0), 1);
        d.on_nav(Some((0.2, 0.1)), false, 0.05, tr(0.1), 1);
        d.on_nav(Some((0.2, 0.1)), true, 0.05, tr(0.5), 2);
        assert_eq!(d.end_jump.len(), 1);
        assert!((d.end_jump[0] - 0.1).abs() < 1e-12 && d.end_jitter[0].abs() < 1e-12);
        assert_eq!(d.dw.len(), 2);
        assert_eq!(d.rotate_entries, 1);
    }
}
