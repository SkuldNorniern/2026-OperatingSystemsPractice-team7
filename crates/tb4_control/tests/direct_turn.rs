// Live 20261203_192924: the robot was turning right when its new path lay ~100 deg to the left. The sampled
// rotate-in-place kept the old direction and crept the long way round (210-345 deg turns at 0.26 rad/s).
// A direct turn takes the short way at speed.
use tb4_control::{Mppi, MppiParams, RobotState};
use tb4_core::{DistanceField, Grid, GridMeta, Pose2};

fn open() -> DistanceField {
    let meta = GridMeta { width: 100, height: 100, resolution: 0.05, origin_x: -2.5, origin_y: -2.5 };
    DistanceField::from_grid(&Grid::filled(meta, 0), 65, false)
}

/// path from the origin toward `deg` (map frame)
fn toward(deg: f64) -> [(f64, f64); 2] {
    let a = deg.to_radians();
    [(0.0, 0.0), (1.5 * a.cos(), 1.5 * a.sin())]
}

/// turns until the controller leaves the rotation (or 200 ticks): (signed total turn, ticks, last state)
fn turn(p: &MppiParams, path: &[(f64, f64)], start: RobotState) -> (f64, usize, RobotState) {
    let mut m = Mppi::new(p.clone());
    turn_with(&mut m, p, path, start)
}

fn turn_with(m: &mut Mppi, p: &MppiParams, path: &[(f64, f64)], start: RobotState) -> (f64, usize, RobotState) {
    let df = open();
    m.set_path(path, None);
    let mut s = start;
    let mut total = 0.0;
    for i in 0..200 {
        let c = m.compute(&s, Some(&df));
        if i > 0 && !m.is_rotating() {
            return (total, i, s);
        }
        let next = tb4_control::simulate(&s, c.control(), p.dt);
        total += (next.pose.yaw - s.pose.yaw).sin().atan2((next.pose.yaw - s.pose.yaw).cos());
        s = next;
    }
    (total, 200, s)
}

/// The Create 3 turns at 0.26 rad/s for any small turn command (live 20261203_192924: commanded 0.05-0.10,
/// measured 0.22-0.29); faster commands are followed. The measured rate is what MPPI starts from.
fn create3(s: &RobotState, v: f64, w: f64, dt: f64) -> RobotState {
    let w = if w.abs() > 0.02 && w.abs() < 0.26 { 0.26 * w.signum() } else { w };
    tb4_control::simulate(s, tb4_control::Control::new(v, w), dt)
}

/// the live case on a Create 3 plant: turning right with a path 100 deg to the left. With the sampled turn the
/// robot went the long way round at the 0.26 floor. Returns (signed turn, seconds) until the heading is within
/// 20 deg of the path, or the limit.
fn create3_reversal(p: &MppiParams) -> (f64, f64) {
    let p = MppiParams { wz_max: 0.7, ..p.clone() };
    let df = open();
    let mut m = Mppi::new(p.clone());
    m.set_path(&toward(-170.0), None);
    let mut s = RobotState { pose: Pose2::new(0.0, 0.0, 0.0), v: 0.0, w: 0.0 };
    for _ in 0..25 {
        let c = m.compute(&s, Some(&df));
        s = create3(&s, c.v, c.w, p.dt);
    }
    let target = s.pose.yaw + 100f64.to_radians();
    m.set_path(&toward(target.to_degrees()), None);
    let mut total = 0.0;
    for i in 0..400 {
        let e = (target - s.pose.yaw).sin().atan2((target - s.pose.yaw).cos());
        if e.abs() < 20f64.to_radians() {
            return (total, i as f64 * p.dt);
        }
        let c = m.compute(&s, Some(&df));
        let next = create3(&s, c.v, c.w, p.dt);
        total += (next.pose.yaw - s.pose.yaw).sin().atan2((next.pose.yaw - s.pose.yaw).cos());
        s = next;
    }
    (total, 400.0 * p.dt)
}

#[test]
fn on_a_create3_plant_the_turn_takes_the_short_way() {
    let p = MppiParams { samples: 200, threads: 2, ..MppiParams::default() };
    let (total, secs) = create3_reversal(&p);
    let (old_total, old_secs) = create3_reversal(&MppiParams { direct_turn_gain: 0.0, ..p });
    eprintln!("create3 plant: direct {:+.0} deg in {secs:.1} s, sampled {:+.0} deg in {old_secs:.1} s", total.to_degrees(), old_total.to_degrees());
    // the old sampled turn reproduces the live failure: the long way round at the 0.26 floor
    assert!(old_total < 0.0, "sampled turn no longer shows the live failure: {:+.0} deg", old_total.to_degrees());
    assert!(total > 0.0 && total.to_degrees() < 110.0, "direct turn: {:+.0} deg", total.to_degrees());
    assert!(secs < 3.5, "direct turn took {secs:.1} s");
}

/// the live case: turning right toward one path (warm start full of right turns), then a new path ~100 deg
/// to the left. Returns the turn on the second path.
fn reversal(p: &MppiParams) -> (f64, usize, RobotState) {
    let p = MppiParams { wz_max: 0.7, ..p.clone() };
    let mut m = Mppi::new(p.clone());
    let df = open();
    // first path 170 deg to the right: 25 ticks (1.25 s) of turning right at speed
    m.set_path(&toward(-170.0), None);
    let mut s = RobotState { pose: Pose2::new(0.0, 0.0, 0.0), v: 0.0, w: 0.0 };
    for _ in 0..25 {
        let c = m.compute(&s, Some(&df));
        s = tb4_control::simulate(&s, c.control(), p.dt);
    }
    assert!(s.w < -0.3, "priming did not turn right: w = {}", s.w);
    // replanned: the path now leaves 100 deg to the left of where the robot faces
    let left = s.pose.yaw.to_degrees() + 100.0;
    turn_with(&mut m, &p, &toward(left), s)
}

#[test]
fn a_turn_in_progress_reverses_to_take_the_short_way() {
    // one smooth turn: the reversal, not the steps
    let p = MppiParams { samples: 200, threads: 2, turn_step: 0.0, ..MppiParams::default() };
    let (total, ticks, s) = reversal(&p);
    assert!(total > 0.0, "turned the long way (right): {:.0} deg", total.to_degrees());
    assert!(total.to_degrees() < 120.0, "turned {:.0} deg for a 100 deg error", total.to_degrees());
    // 100 deg at 0.7 rad/s is 2.5 s; allow the reversal and the slow-down
    assert!(ticks as f64 * 0.05 < 4.0, "took {:.1} s", ticks as f64 * 0.05);
    assert!(s.pose.x.abs() < 1e-9 && s.pose.y.abs() < 1e-9, "moved while turning");
}

#[test]
fn near_180_deg_the_current_direction_is_kept() {
    let p = MppiParams { samples: 200, threads: 2, wz_max: 0.7, ..MppiParams::default() };
    // path right behind, a hair to the left (+179 deg); the robot is already turning right
    let start = RobotState { pose: Pose2::new(0.0, 0.0, 0.0), v: 0.0, w: -0.5 };
    let (total, _, _) = turn(&p, &toward(179.0), start);
    assert!(total < 0.0, "flipped to the other way at 180 deg: {:.0} deg", total.to_degrees());
    assert!(total.to_degrees() > -200.0, "turned {:.0} deg", total.to_degrees());
}

#[test]
fn sampled_turn_is_still_there_with_gain_zero() {
    // direct_turn_gain 0 keeps the old sampled rotation (for A/B replays)
    let p = MppiParams { samples: 200, threads: 2, direct_turn_gain: 0.0, ..MppiParams::default() };
    let start = RobotState { pose: Pose2::new(0.0, 0.0, 0.0), v: 0.0, w: 0.0 };
    let (total, _, s) = turn(&p, &toward(100.0), start);
    assert!(total.abs() > 1.0, "never turned");
    assert!(s.pose.x.abs() < 0.02 && s.pose.y.abs() < 0.02, "moved while turning");
}

/// Live 20261209_184346: parked in the cost band 0.3 m short of a goal, MPPI's small turns came out at the Create 3's
/// 0.26 rad/s floor and the robot hunted left and right for 22 s; turning reset the settle count, so it never
/// counted as reached. Not moving forward is what counts: settled, the goal is reached.
#[test]
fn hunting_on_the_spot_next_to_a_goal_still_settles() {
    let p = MppiParams { samples: 100, threads: 1, goal_settle_time: 1.0, ..MppiParams::default() };
    let df = open();
    let mut m = Mppi::new(p.clone());
    m.set_path(&[(0.0, 0.0), (0.3, 0.0)], Some(0.0));
    let ticks = (p.goal_settle_time / p.dt).ceil() as usize + 2;
    let mut reached = false;
    for i in 0..ticks {
        // the robot does not get closer, and turns at the floor rate one way then the other
        let w = if (i / 5) % 2 == 0 { 0.26 } else { -0.26 };
        let s = RobotState { pose: Pose2::new(0.0, 0.0, 0.0), v: 0.0, w };
        reached |= m.compute(&s, Some(&df)).goal_reached;
    }
    assert!(reached, "hunting on the spot 0.3 m from the goal never settled");
}

/// turn_step: a half turn at the goal goes in steps with the robot still between them (sharp camera frames), and
/// still ends at the goal heading
#[test]
fn a_stepped_final_turn_holds_still_between_steps() {
    let p = MppiParams { samples: 100, threads: 1, turn_step: 0.6, turn_hold: 0.5, ..MppiParams::default() };
    let df = open();
    let mut m = Mppi::new(p.clone());
    m.set_path(&[(0.0, 0.0), (0.01, 0.0)], Some(std::f64::consts::PI));
    let mut s = RobotState { pose: Pose2::new(0.0, 0.0, 0.0), v: 0.0, w: 0.0 };
    let (mut held, mut run, mut holds) = (0.0, 0.0, 0);
    let mut reached = None;
    for i in 0..600 {
        let c = m.compute(&s, Some(&df));
        if c.goal_reached {
            reached = Some(i as f64 * p.dt);
            break;
        }
        s = create3(&s, c.v, c.w, p.dt);
        if s.w.abs() < 0.05 {
            run += p.dt;
        } else {
            if run >= 0.3 {
                holds += 1;
                held += run;
            }
            run = 0.0;
        }
    }
    let t = reached.expect("the turn ends at the goal heading");
    // pi in 0.6 rad steps: 5 steps, 4 holds before the last part
    assert!(holds >= 4, "{holds} still holds of >= 0.3 s in {t:.1} s");
    assert!(held >= 4.0 * 0.3 && t < 15.0, "held {held:.1} s, took {t:.1} s");
}
