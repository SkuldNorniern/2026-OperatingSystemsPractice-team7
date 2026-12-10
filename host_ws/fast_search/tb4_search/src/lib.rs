//! Fast ArUco search in a known room (no ROS).
//!
//! 1. `localize`: the start pose is unknown, so the live SLAM map (built while the robot spins in place)
//!    is matched against a reference of the room (the drawing model in `room`, or a map saved on an
//!    earlier run) by coarse-to-fine correlative matching. The result is the rigid transform room <- map.
//! 2. `plan`: wall cells of the reference are the places a marker can be. A greedy set cover over free
//!    floor positions picks few viewpoints whose camera (range, field of view, incidence, line of sight)
//!    sees all of them, with the headings to look at at each one. The visiting order is a loop tour that
//!    starts and turns the way that sees the most wall soonest (lowest expected time to a random marker).
//! 3. `Seen`: wall cells the camera has already seen while driving, so looks that would see nothing new
//!    are skipped at run time.

pub mod localize;
pub mod plan;
pub mod room;
pub mod search;

pub use localize::{LocalizeParams, Match, localize, map_points};
pub use plan::{Look, Plan, PlanParams, Seen, Target, Viewpoint, plan, visible, wall_targets};
pub use room::{Rect, RoomModel, load_map_yaml, mask};
pub use search::{Action, Hint, Phase, Search, SearchParams};

/// 2D rigid transform: p' = R(th) p + (x, y)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Se2 {
    pub x: f64,
    pub y: f64,
    pub th: f64,
}

impl Se2 {
    pub const IDENTITY: Se2 = Se2 {
        x: 0.0,
        y: 0.0,
        th: 0.0,
    };

    pub fn new(x: f64, y: f64, th: f64) -> Self {
        Self { x, y, th }
    }

    pub fn apply(&self, (px, py): (f64, f64)) -> (f64, f64) {
        let (s, c) = self.th.sin_cos();
        (c * px - s * py + self.x, s * px + c * py + self.y)
    }

    /// a pose (x, y, yaw)
    pub fn apply_pose(&self, (px, py, yaw): (f64, f64, f64)) -> (f64, f64, f64) {
        let (x, y) = self.apply((px, py));
        (x, y, wrap(yaw + self.th))
    }

    pub fn inverse(&self) -> Se2 {
        let (s, c) = self.th.sin_cos();
        Se2 {
            x: -(c * self.x + s * self.y),
            y: -(-s * self.x + c * self.y),
            th: -self.th,
        }
    }
}

/// angle in (-pi, pi]
pub fn wrap(a: f64) -> f64 {
    let t = std::f64::consts::TAU;
    let r = (a + std::f64::consts::PI).rem_euclid(t) - std::f64::consts::PI;
    if r <= -std::f64::consts::PI { r + t } else { r }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn se2_inverse_roundtrip() {
        let t = Se2::new(3.0, -1.5, 2.2);
        let p = (0.7, 4.1);
        let q = t.inverse().apply(t.apply(p));
        assert!((q.0 - p.0).abs() < 1e-9 && (q.1 - p.1).abs() < 1e-9);
    }
}
