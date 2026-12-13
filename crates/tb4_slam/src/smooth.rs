use tb4_core::Pose2;

use crate::se2::{compose, inverse, wrap};

/// Blends a published map->odom towards the estimator's latest one, so the robot's map pose glides
/// instead of hopping on every scan. Corrections larger than the jump limits are applied at once.
#[derive(Debug, Clone)]
pub struct PoseSmoother {
    /// time constant (s), 0 = no smoothing
    pub tau: f64,
    pub jump_lin: f64,
    pub jump_ang: f64,
    cur: Option<Pose2>,
}

impl PoseSmoother {
    pub fn new(tau: f64, jump_lin: f64, jump_ang: f64) -> Self {
        Self { tau, jump_lin, jump_ang, cur: None }
    }

    /// advance by `dt` seconds towards `target`, the robot at `odom` (odom frame); returns the map->odom to
    /// publish. Judged and blended at the robot: 1 deg of map->odom moves its translation 12 cm with the robot
    /// 7 m from the odom origin, over the jump limit, and the turn jitter came through unsmoothed
    pub fn step(&mut self, target: Pose2, odom: Pose2, dt: f64) -> Pose2 {
        let cur = match self.cur {
            Some(c) if self.tau > 0.0 => {
                let (rc, rt) = (compose(c, odom), compose(target, odom));
                if rc.distance_to(rt.x, rt.y) <= self.jump_lin && wrap(rt.yaw - rc.yaw).abs() <= self.jump_ang {
                    let k = 1.0 - (-dt.max(0.0) / self.tau).exp();
                    let r = Pose2::new(rc.x + k * (rt.x - rc.x), rc.y + k * (rt.y - rc.y), wrap(rc.yaw + k * wrap(rt.yaw - rc.yaw)));
                    compose(r, inverse(odom))
                } else {
                    target
                }
            }
            _ => target,
        };
        self.cur = Some(cur);
        cur
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const O: Pose2 = Pose2 { x: 0.0, y: 0.0, yaw: 0.0 };

    #[test]
    fn a_small_turn_far_from_the_odom_origin_is_smoothed() {
        // robot 7 m out in odom; map->odom turns 1 deg about the robot: its translation moves 12 cm
        let mut s = PoseSmoother::new(0.3, 0.1, 0.03);
        let odom = Pose2::new(7.0, 0.0, 0.0);
        s.step(Pose2::default(), odom, 0.05);
        let d = 1f64.to_radians();
        let t = compose(compose(odom, Pose2::new(0.0, 0.0, d)), inverse(odom));
        assert!(t.x.hypot(t.y) > 0.1, "{t:?}");
        let r = compose(s.step(t, odom, 0.05), odom);
        // a part of the turn, and the robot stays where it is
        assert!(r.yaw > 0.0 && r.yaw < 0.5 * d, "{r:?}");
        assert!((r.x - 7.0).abs() < 1e-9 && r.y.abs() < 1e-9, "{r:?}");
    }

    #[test]
    fn blends_small_and_jumps_large() {
        let mut s = PoseSmoother::new(0.3, 0.2, 0.1);
        assert_eq!(s.step(Pose2::new(1.0, 0.0, 0.0), O, 0.05).x, 1.0);
        let t = Pose2::new(1.05, 0.0, 0.02);
        let p = s.step(t, O, 0.05);
        assert!(p.x > 1.0 && p.x < 1.02 && p.yaw > 0.0 && p.yaw < 0.01, "{p:?}");
        let mut p = p;
        for _ in 0..40 {
            p = s.step(t, O, 0.05);
        }
        assert!((p.x - 1.05).abs() < 1e-3 && (p.yaw - 0.02).abs() < 1e-3);
        let far = Pose2::new(2.0, 0.0, 0.02);
        assert_eq!(s.step(far, O, 0.05).x, 2.0);
        let mut off = PoseSmoother::new(0.0, 0.2, 0.1);
        off.step(Pose2::default(), O, 0.05);
        assert_eq!(off.step(t, O, 0.05).x, 1.05);
    }
}
