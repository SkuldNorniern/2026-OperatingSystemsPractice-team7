use std::time::Instant;

use tb4_core::{DistanceField, Pose2};

use crate::model::{Control, RobotState, limit_control, step, wrap_angle};
use crate::params::MppiParams;
use crate::path::RefPath;
use crate::rng::Rng;

/// steps from the start a hit counts as a collision in (`MppiParams::collision_horizon`)
fn safe_steps(p: &MppiParams, h: usize) -> usize {
    if p.collision_horizon > 0.0 { ((p.collision_horizon / p.dt).ceil() as usize).min(h) } else { h }
}

/// the follow point sits at least this many times the horizon's full-speed reach ahead
const FOLLOW_PAST_REACH: f64 = 1.15;

/// cost added to a sample whose mean speed is inside a deadband band (see `MppiParams::deadband_v`)
const DEADBAND_COST: f64 = 1.0;

/// `DEADBAND_COST` when the mean magnitude lies in (0, band); 0 when the band is off (band <= 0)
fn deadband_penalty(mean_abs: f64, band: f64) -> f64 {
    if band > 0.0 && mean_abs > 0.0 && mean_abs < band { DEADBAND_COST } else { 0.0 }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Command {
    pub v: f64,
    pub w: f64,
    pub goal_reached: bool,
    pub best_cost: f64,
    pub collision_free: bool,
}

impl Command {
    fn stop(goal_reached: bool, collision_free: bool, best_cost: f64) -> Self {
        Self { v: 0.0, w: 0.0, goal_reached, best_cost, collision_free }
    }

    pub fn control(&self) -> Control {
        Control::new(self.v, self.w)
    }
}

#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Timing {
    pub calls: u64,
    pub last_ms: f64,
    pub mean_ms: f64,
    pub max_ms: f64,
}

impl Timing {
    fn record(&mut self, ms: f64) {
        self.calls += 1;
        self.last_ms = ms;
        self.mean_ms += (ms - self.mean_ms) / self.calls as f64;
        self.max_ms = self.max_ms.max(ms);
    }
}

#[derive(Debug, Clone)]
pub struct Mppi {
    params: MppiParams,
    path: RefPath,
    goal_yaw: Option<f64>,
    path_idx: Option<usize>,
    xy_reached: bool,
    /// control periods the robot has stood still within goal_backoff of the goal (goal_settle_time)
    settled: u32,
    rotating: bool,
    /// turn rate of the last returned command; a direct turn's acceleration limit counts from it (see `direct_turn`)
    last_w: f64,
    /// stepped final turn (turn_step): yaw where the current step began, and control periods of hold left
    step_from: Option<f64>,
    hold_left: u32,
    step: u64,
    u: Vec<Control>,
    ctrl: Vec<Control>,
    costs: Vec<f64>,
    collided: Vec<bool>,
    traj: Vec<Pose2>,
    timing: Timing,
    #[cfg(feature = "gpu")]
    gpu: Option<std::sync::Arc<std::sync::Mutex<crate::gpu::GpuRollouts>>>,
}

#[derive(Clone, Copy)]
struct Ctx<'a> {
    p: &'a MppiParams,
    path: &'a RefPath,
    u: &'a [Control],
    start: RobotState,
    v_lo: f64,
    v_hi: f64,
    step: u64,
    iter: u64,
    lo: usize,
    hi: usize,
    follow: (f64, f64),
    path_active: bool,
    s_follow: f64,
    goal: (f64, f64),
    goal_yaw: f64,
    goal_active: bool,
    heading_active: bool,
    angle_active: bool,
    /// clearance below which a pose collides: robot_radius, or less when the robot already starts closer
    collide_r: f64,
    df: Option<&'a DistanceField>,
}

impl Ctx<'_> {
    fn sample(&self, k: usize, out: &mut [Control]) -> (f64, bool) {
        let p = self.p;
        let mut rng = Rng::stream(p.seed, self.step, self.iter, k as u64);
        let inv_dv = 1.0 / (p.ax_max * p.dt);
        let inv_dw = 1.0 / (p.aw_max * p.dt);
        let r_infl = p.robot_radius + p.inflation;
        let mut prev = self.start.control();
        let mut pose = self.start.pose;
        let (mut pd, mut ang, mut gd, mut gh, mut obs, mut smooth, mut twirl, mut back) =
            (0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0);
        let (mut vabs, mut wabs) = (0.0, 0.0);
        let mut collided = false;
        let safe_steps = safe_steps(p, out.len());
        // share of the horizon lost to a late hit
        let mut late = 0.0;
        for t in 0..out.len() {
            let mut want = self.u[t];
            // sample 0 evaluates the warm-start sequence unperturbed
            if k != 0 {
                want.v += p.noise_v * rng.normal();
                want.w += p.noise_w * rng.normal();
            }
            let c = limit_control(prev, want, p, self.v_lo, self.v_hi);
            // store the unclamped perturbation so clamping at the bounds does not bias the mean
            out[t] = want;
            pose = step(&pose, c.v, c.w, p.dt);
            let (dv, dw) = ((c.v - prev.v) * inv_dv, (c.w - prev.w) * inv_dw);
            smooth += dv * dv + dw * dw;
            twirl += c.w.abs();
            vabs += c.v.abs();
            wabs += c.w.abs();
            back += (-c.v).max(0.0);
            prev = c;

            if let Some(df) = self.df {
                let clearance = df.at(pose.x, pose.y) as f64;
                if clearance < self.collide_r {
                    collided = t < safe_steps;
                    late = (out.len() - t) as f64 / out.len() as f64;
                    out[t + 1..].copy_from_slice(&self.u[t + 1..]);
                    break;
                }
                if clearance < r_infl {
                    let e = (r_infl - clearance) / p.inflation;
                    obs += e * e;
                }
            }
            let mut aim = self.follow;
            if self.path_active {
                let (j, d2) = self.path.nearest(pose.x, pose.y, self.lo, self.hi);
                pd += d2.sqrt();
                aim = self.path.pts[self.path.ahead[j]];
            }
            if self.angle_active {
                let (dx, dy) = (aim.0 - pose.x, aim.1 - pose.y);
                if dx * dx + dy * dy > 0.0025 {
                    ang += wrap_angle(dy.atan2(dx) - pose.yaw).abs();
                }
            }
            let dg = (pose.x - self.goal.0).hypot(pose.y - self.goal.1);
            if self.goal_active {
                gd += dg;
            }
            // the navigator stops here: the rest of the horizon is spent at the goal. Rolled on, the noise
            // (clamped at v >= 0) creeps every sample past it, 0.24 m in 6 s, and the cheapest plan was to
            // stay short of it (lab_plus sim, 120 steps: 30 s a run parked 0.1-0.8 m short)
            if dg < p.goal_tolerance_xy && !self.heading_active {
                out[t + 1..].copy_from_slice(&self.u[t + 1..]);
                break;
            }
            if self.heading_active {
                gh += wrap_angle(pose.yaw - self.goal_yaw).abs();
            }
        }
        if collided {
            return (p.collision_cost, true);
        }
        let follow = if self.path_active {
            (pose.x - self.follow.0).hypot(pose.y - self.follow.1)
        } else {
            let (j, _) = self.path.nearest(pose.x, pose.y, self.lo, self.hi);
            (self.s_follow - self.path.s[j]).max(0.0)
        };
        let stage = p.path_distance_weight * pd
            + p.path_angle_weight * ang
            + p.goal_weight * gd
            + p.goal_heading_weight * gh
            + p.obstacle_weight * obs
            + p.smoothness_weight * smooth
            + p.twirl_weight * twirl
            + p.prefer_forward_weight * back;
        let n = out.len() as f64;
        let dead = deadband_penalty(vabs / n, p.deadband_v) + deadband_penalty(wabs / n, p.deadband_w);
        let late = if late > 0.0 { p.late_collision_cost * late } else { 0.0 };
        (stage / n + p.path_follow_weight * follow + dead + late, false)
    }

    fn run(&self, first: usize, ctrl: &mut [Control], costs: &mut [f64], collided: &mut [bool]) {
        let h = self.u.len();
        for (i, (out, (c, col))) in ctrl.chunks_mut(h).zip(costs.iter_mut().zip(collided.iter_mut())).enumerate() {
            (*c, *col) = self.sample(first + i, out);
        }
    }
}

impl Mppi {
    pub fn new(params: MppiParams) -> Self {
        let mut m = Self {
            params,
            path: RefPath::default(),
            goal_yaw: None,
            path_idx: None,
            xy_reached: false,
            settled: 0,
            rotating: false,
            last_w: 0.0,
            step_from: None,
            hold_left: 0,
            step: 0,
            u: Vec::new(),
            ctrl: Vec::new(),
            costs: Vec::new(),
            collided: Vec::new(),
            traj: Vec::new(),
            timing: Timing::default(),
            #[cfg(feature = "gpu")]
            gpu: None,
        };
        m.open_gpu();
        m.reset();
        m
    }

    /// the GPU when `params.gpu` asks for one and there is one; None keeps the CPU threads
    fn open_gpu(&mut self) {
        #[cfg(feature = "gpu")]
        {
            if !self.params.gpu {
                self.gpu = None;
            } else if self.gpu.is_none() {
                self.gpu = crate::gpu::GpuRollouts::open().map(|g| std::sync::Arc::new(std::sync::Mutex::new(g)));
            }
        }
    }

    /// the GPU the samples run on, None on the CPU
    pub fn gpu_name(&self) -> Option<String> {
        #[cfg(feature = "gpu")]
        if let Some(g) = &self.gpu {
            return g.lock().ok().map(|g| g.name().to_owned());
        }
        None
    }

    pub fn params(&self) -> &MppiParams {
        &self.params
    }

    /// keeps the path; clears warm start and state
    pub fn set_params(&mut self, params: MppiParams) {
        self.params = params;
        self.open_gpu();
        let pts = std::mem::take(&mut self.path.pts);
        self.path = RefPath::new(&pts, self.params.path_resolution, self.params.heading_lookahead);
        self.reset();
    }

    pub fn set_path(&mut self, path: &[(f64, f64)], goal_yaw: Option<f64>) {
        self.path = RefPath::new(path, self.params.path_resolution, self.params.heading_lookahead);
        self.goal_yaw = goal_yaw;
        self.path_idx = None;
        self.xy_reached = false;
        self.settled = 0;
        self.rotating = false;
        self.step_from = None;
        self.hold_left = 0;
    }

    pub fn reset(&mut self) {
        let p = &self.params;
        let h = p.horizon.max(1);
        let k = p.samples.max(1);
        self.u = vec![Control::ZERO; h];
        self.ctrl = vec![Control::ZERO; h * k];
        self.costs = vec![0.0; k];
        self.collided = vec![false; k];
        self.traj.clear();
        self.path_idx = None;
        self.xy_reached = false;
        self.settled = 0;
        self.rotating = false;
        self.last_w = 0.0;
        self.step = 0;
        self.timing = Timing::default();
    }

    pub fn timing(&self) -> &Timing {
        &self.timing
    }

    pub fn control_sequence(&self) -> &[Control] {
        &self.u
    }

    /// predicted poses for the last returned control sequence
    pub fn optimal_trajectory(&self) -> &[Pose2] {
        &self.traj
    }

    pub fn is_rotating(&self) -> bool {
        self.rotating
    }

    pub fn path_points(&self) -> &[(f64, f64)] {
        &self.path.pts
    }

    pub fn compute(&mut self, state: &RobotState, obstacles: Option<&DistanceField>) -> Command {
        let t0 = Instant::now();
        let cmd = self.compute_inner(state, obstacles);
        self.last_w = cmd.w;
        self.step += 1;
        self.timing.record(t0.elapsed().as_secs_f64() * 1e3);
        cmd
    }

    fn track(&mut self, x: f64, y: f64) -> usize {
        let n = self.path.pts.len();
        if let Some(i) = self.path_idx {
            let hi = (self.path.index_at(self.path.s[i] + 1.0) + 1).min(n);
            let (j, d2) = self.path.nearest(x, y, i, hi);
            if d2 < 0.25 {
                self.path_idx = Some(j);
                return j;
            }
        }
        let (j, _) = self.path.nearest(x, y, 0, n);
        self.path_idx = Some(j);
        j
    }

    /// Frontier goals can end up inside a wall once it is mapped: MPPI then parks short of the goal
    /// (and in the collision monitor's range) until the explorer gives up, 15-35 s in the sim. End the
    /// path at the last point with `goal_clearance` instead, if there is one within `goal_backoff`.
    fn trim_blocked_goal(&mut self, df: &DistanceField) {
        let p = &self.params;
        let path = &self.path;
        let n = path.pts.len();
        let free = |i: usize| df.at(path.pts[i].0, path.pts[i].1) as f64 >= p.goal_clearance;
        if p.goal_backoff <= 0.0 || n < 2 || free(n - 1) {
            return;
        }
        let s_min = path.length() - p.goal_backoff;
        if let Some(i) = (0..n - 1).rev().take_while(|&i| path.s[i] >= s_min).find(|&i| free(i)) {
            self.path.truncate(i + 1);
            self.path_idx = self.path_idx.map(|j| j.min(i));
        }
    }

    /// Turn in place toward a signed heading error (rad): the short way round, at up to wz_max, slowing as
    /// the error closes, within the angular acceleration limit. A round base turning in place sweeps
    /// nothing, so no samples are needed. Near +-180 deg both ways are equally short, and the error's sign
    /// flips with noise: the direction the robot already turns is kept there. The warm start is set to the
    /// same turn, so MPPI goes on smoothly once the error is small.
    ///
    /// The acceleration limit counts from the last command, not the measured rate: the Create 3 turns any
    /// command under ~0.26 rad/s at 0.26, so a limit from the measured -0.26 capped every command at -0.10
    /// and the turn could never reverse (live 20261203_192924: 25 s of -0.07..-0.11 commands, turns the long
    /// way round). The velocity smoother still limits what reaches the base.
    fn direct_turn(&mut self, state: &RobotState, err: f64) -> Command {
        /// rad: past this the current turning direction is kept
        const KEEP: f64 = 2.8;
        let p = &self.params;
        let dir = if err.abs() > KEEP && state.w.abs() > 0.05 { state.w.signum() } else { err.signum() };
        let speed = (p.direct_turn_gain * err.abs()).clamp(p.direct_turn_min.min(p.wz_max), p.wz_max);
        let dw = p.aw_max * p.dt;
        let w = (dir * speed).clamp(self.last_w - dw, self.last_w + dw);
        self.u.fill(Control::new(0.0, w));
        self.traj.clear();
        let mut pose = state.pose;
        for _ in 0..self.u.len() {
            pose = step(&pose, 0.0, w, p.dt);
            self.traj.push(pose);
        }
        Command { v: 0.0, w, goal_reached: false, best_cost: 0.0, collision_free: true }
    }

    /// stepped final turn: after each `turn_step` of turning, stand still for `turn_hold`. A still command while
    /// holding, None to turn on. The last part of the turn (under half a step) goes in one
    fn turn_step_hold(&mut self, state: &RobotState, err: f64) -> Option<Command> {
        let p = &self.params;
        if p.turn_step <= 0.0 {
            return None;
        }
        // to a stop within aw_max: the hold counts once the base stands (a 0 command from 1.9 rad/s broke the limit)
        let dw = p.aw_max * p.dt;
        let w = self.last_w - self.last_w.clamp(-dw, dw);
        let still = Command { v: 0.0, w, goal_reached: false, best_cost: 0.0, collision_free: true };
        if self.hold_left > 0 {
            if w == 0.0 {
                self.hold_left -= 1;
            }
            self.last_w = w;
            self.u.fill(Control::ZERO);
            self.traj.clear();
            return Some(still);
        }
        if err.abs() <= 0.5 * p.turn_step {
            self.step_from = None;
            return None;
        }
        let from = *self.step_from.get_or_insert(state.pose.yaw);
        // brake early enough to stand still at the step: w^2 / (2 aw_max) more is turned while slowing
        let braking = self.last_w * self.last_w / (2.0 * p.aw_max);
        if wrap_angle(state.pose.yaw - from).abs() + braking >= p.turn_step {
            self.step_from = None;
            self.hold_left = (p.turn_hold / p.dt).ceil() as u32;
            self.last_w = w;
            self.u.fill(Control::ZERO);
            self.traj.clear();
            return Some(still);
        }
        None
    }

    fn halt(&mut self, cmd: Command) -> Command {
        self.u.fill(Control::ZERO);
        self.traj.clear();
        cmd
    }

    fn compute_inner(&mut self, state: &RobotState, df: Option<&DistanceField>) -> Command {
        if self.path.is_empty() {
            return self.halt(Command::stop(false, true, 0.0));
        }
        if let Some(df) = df {
            self.trim_blocked_goal(df);
        }
        let pose = state.pose;
        let goal = *self.path.pts.last().unwrap();
        let dgoal = pose.distance_to(goal.0, goal.1);
        if dgoal < self.params.goal_tolerance_xy {
            self.xy_reached = true;
        }
        // A goal with just enough clearance to keep (goal_clearance) can still sit in the obstacle cost band:
        // MPPI then parks short of it with a zero command until the explorer gives up and bans the spot
        // (sim studio_glass seed 1: 0.29 m short, 15 s, twice in the first minute). Standing still that close
        // for goal_settle_time is as close as it gets: reached.
        // still = not getting anywhere: a turn does not count. The Create 3 turns any command under ~0.26 rad/s at
        // 0.26, so the small turns MPPI samples next to a goal overshoot and it hunts left and right in the cost band
        // (live 20261209_184346: 22 s at 0.25 rad/s both ways, never "still"); reached, the direct turn (>= 0.3 rad/s)
        // takes the final heading in one go
        let still = state.v.abs() < 0.02;
        self.settled = if still && dgoal < self.params.goal_backoff.max(self.params.goal_tolerance_xy) { self.settled + 1 } else { 0 };
        if self.params.goal_settle_time > 0.0 && f64::from(self.settled) * self.params.dt >= self.params.goal_settle_time {
            self.xy_reached = true;
        }
        if self.xy_reached {
            let yaw_ok =
                self.goal_yaw.is_none_or(|gy| wrap_angle(gy - pose.yaw).abs() < self.params.goal_tolerance_yaw);
            if yaw_ok {
                return self.halt(Command::stop(true, true, 0.0));
            }
        }

        let idx = self.track(pose.x, pose.y);
        let p = &self.params;
        let path = &self.path;
        let s_r = path.s[idx];
        let h = self.u.len();
        let k = self.costs.len();
        let reach = p.vx_max.max(-p.vx_min) * h as f64 * p.dt + 0.3;
        // Map cells inside the footprint (a SLAM ghost cell, or the dock just behind after undocking)
        // would make every sample collide, standing still included, and the robot would stall for good.
        // Starting that close, a pose only collides if it gets closer than the start: turning in place
        // (round base) and driving away stay allowed.
        let collide_r = df.map_or(p.robot_radius, |df| p.robot_radius.min((df.at(pose.x, pose.y) as f64 - 0.01).max(0.0)));
        let lo = path.index_at(s_r - 0.2);
        let hi = (path.index_at(s_r + reach) + 1).min(path.pts.len());
        let clear = |i: usize, margin: f64| df.is_none_or(|df| df.at(path.pts[i].0, path.pts[i].1) as f64 >= margin);
        // blocked local path: drop path-shape critics, score arc-length progress to a free point past it
        let blocked = (idx..hi).any(|i| !clear(i, collide_r));
        // past what the horizon reaches at full speed: a follow point inside it pulls a long horizon back to it
        let follow_ahead = p.follow_lookahead.max(FOLLOW_PAST_REACH * p.vx_max * h as f64 * p.dt);
        let mut fi = path.index_at(s_r + follow_ahead);
        if blocked {
            while fi + 1 < path.pts.len() && !clear(fi, p.robot_radius + 0.5 * p.inflation) {
                fi += 1;
            }
        }
        let follow = path.pts[fi];

        let align = self.xy_reached;
        // signed heading error a direct turn works off (rotate-in-place toward the path, or the final heading)
        let mut turn_err = None;
        if align {
            self.rotating = false;
            turn_err = self.goal_yaw.map(|gy| wrap_angle(gy - pose.yaw));
        } else {
            let a = if blocked { follow } else { path.pts[path.ahead[idx]] };
            let (dx, dy) = (a.0 - pose.x, a.1 - pose.y);
            let signed = if dx * dx + dy * dy > 0.0025 { wrap_angle(dy.atan2(dx) - pose.yaw) } else { 0.0 };
            let err = signed.abs();
            // turning in place does not move the round base, so it is safe even on a blocked path or
            // with an obstacle already inside the footprint. Reverse stays off (vendor: it can damage the motors).
            // next to a wall the round base still sweeps the footprint into it on a turn: keep creeping
            // (with the obstacle cost) instead, so the heading error is worked off while moving away
            let near_wall = p.rotate_min_clearance > 0.0
                && df.is_some_and(|df| (df.at(pose.x, pose.y) as f64) < p.rotate_min_clearance);
            if err > p.rotate_in_place_angle && !near_wall {
                self.rotating = true;
            } else if err < p.rotate_exit_angle {
                self.rotating = false;
            }
            if self.rotating {
                turn_err = Some(signed);
            }
        }
        if p.direct_turn_gain > 0.0
            && let Some(e) = turn_err
        {
            // only the final heading steps: stepping the turn toward a new path too stood the robot beside chair legs
            // in the collision monitor's circle, 16 stops and 170 s still in 8 runs, no marker more (lab_plus sim)
            if align && let Some(cmd) = self.turn_step_hold(state, e) {
                return cmd;
            }
            return self.direct_turn(state, e);
        }
        let p = &self.params;
        let path = &self.path;
        let (v_lo, v_hi) = if align || self.rotating { (0.0, 0.0) } else { (p.vx_min, p.vx_max) };
        let heading_active = self.goal_yaw.is_some() && (align || dgoal < p.goal_heading_activate);
        let start = *state;

        let base = Ctx {
            p,
            path,
            u: &[],
            start,
            v_lo,
            v_hi,
            step: self.step,
            iter: 0,
            lo,
            hi,
            follow,
            goal,
            goal_yaw: self.goal_yaw.unwrap_or(0.0),
            path_active: !blocked,
            s_follow: path.s[fi],
            goal_active: path.length() - s_r < p.goal_activate_dist || dgoal < p.goal_activate_dist,
            heading_active,
            angle_active: !heading_active && !align && (!blocked || self.rotating),
            collide_r,
            df,
        };

        let threads = match p.threads {
            0 => std::thread::available_parallelism().map_or(1, |n| n.get()),
            n => n,
        }
        .min(k);
        let per = k.div_ceil(threads);
        let mut u_new = vec![Control::ZERO; h];
        let mut best_cost = 0.0;
        #[cfg(feature = "gpu")]
        let mut gpu = self.gpu.clone().filter(|_| hi > lo);
        #[cfg(not(feature = "gpu"))]
        let gpu: Option<()> = None;
        for it in 0..p.iterations.max(1) {
            let ctx = Ctx { u: &self.u, iter: it as u64, ..base };
            #[cfg(feature = "gpu")]
            if let Some(g) = &gpu
                && gpu_rollout(g, &ctx, it == 0, &mut self.costs, &mut self.collided).is_err()
            {
                gpu = None;
            }
            if gpu.is_some() {
            } else if threads <= 1 {
                ctx.run(0, &mut self.ctrl, &mut self.costs, &mut self.collided);
            } else {
                let ctx = &ctx;
                std::thread::scope(|s| {
                    let mut chunks = self
                        .ctrl
                        .chunks_mut(per * h)
                        .zip(self.costs.chunks_mut(per).zip(self.collided.chunks_mut(per)))
                        .enumerate();
                    let (_, (c0, (k0, l0))) = chunks.next().unwrap();
                    for (i, (c, (kc, lc))) in chunks {
                        s.spawn(move || ctx.run(i * per, c, kc, lc));
                    }
                    ctx.run(0, c0, k0, l0);
                });
            }

            let (kbest, cmin) = self
                .costs
                .iter()
                .copied()
                .enumerate()
                .fold((0, f64::INFINITY), |b, (i, c)| if c < b.1 { (i, c) } else { b });
            best_cost = cmin;
            if self.collided.iter().all(|&c| c) {
                self.u.fill(Control::ZERO);
                self.traj.clear();
                return Command::stop(false, false, cmin);
            }
            u_new.fill(Control::ZERO);
            #[cfg(feature = "gpu")]
            if let Some(g) = &gpu {
                let w: Vec<f64> = self.costs.iter().map(|c| (-(c - cmin) / p.temperature).exp()).collect();
                let wsum: f64 = w.iter().filter(|w| **w >= 1e-12).sum();
                let wts: Vec<f32> = w.iter().map(|w| if *w >= 1e-12 { (w / wsum) as f32 } else { 0.0 }).collect();
                match g.lock().map_err(|_| ()).and_then(|mut g| g.weighted(&wts).map_err(|_| ())) {
                    Ok(v) => u_new.copy_from_slice(&v[..h]),
                    Err(()) => {
                        self.gpu = None;
                        return Command::stop(false, true, cmin);
                    }
                }
            }
            if gpu.is_none() {
                let mut wsum = 0.0;
                for (c, seq) in self.costs.iter().zip(self.ctrl.chunks(h)) {
                    let w = (-(c - cmin) / p.temperature).exp();
                    if w < 1e-12 {
                        continue;
                    }
                    wsum += w;
                    for (u, s) in u_new.iter_mut().zip(seq) {
                        u.v += w * s.v;
                        u.w += w * s.w;
                    }
                }
                for u in u_new.iter_mut() {
                    u.v /= wsum;
                    u.w /= wsum;
                }
            }
            if p.smoothing {
                savgol(&mut u_new, start.control());
            }
            relimit(&mut u_new, start.control(), p, v_lo, v_hi);
            if df.is_some_and(|df| collides(&start.pose, &u_new, p, df, collide_r)) {
                #[cfg(feature = "gpu")]
                if let Some(g) = &gpu {
                    match g.lock().map_err(|_| ()).and_then(|mut g| g.sequence(kbest).map_err(|_| ())) {
                        Ok(v) => self.ctrl[kbest * h..(kbest + 1) * h].copy_from_slice(&v[..h]),
                        Err(()) => {
                            self.gpu = None;
                            return Command::stop(false, true, cmin);
                        }
                    }
                }
                u_new.copy_from_slice(&self.ctrl[kbest * h..(kbest + 1) * h]);
                relimit(&mut u_new, start.control(), p, v_lo, v_hi);
            }
            self.u.copy_from_slice(&u_new);
        }

        self.traj.clear();
        let mut pp = start.pose;
        for u in &self.u {
            pp = step(&pp, u.v, u.w, p.dt);
            self.traj.push(pp);
        }
        let mut c = self.u[0];
        if c.v.abs() < p.v_deadband {
            c.v = 0.0;
        }
        if c.w.abs() < p.w_deadband {
            c.w = 0.0;
        }
        self.u.rotate_left(1);
        if h > 1 {
            self.u[h - 1] = self.u[h - 2];
        }
        Command { v: c.v, w: c.w, goal_reached: false, best_cost, collision_free: true }
    }
}

/// `Ctx::run` for every sample on the GPU: costs and collisions back, the controls stay there
#[cfg(feature = "gpu")]
fn gpu_rollout(
    g: &std::sync::Mutex<crate::gpu::GpuRollouts>,
    c: &Ctx<'_>,
    upload_field: bool,
    costs: &mut [f64],
    collided: &mut [bool],
) -> Result<(), ()> {
    use crate::gpu::{PATH_STRIDE, PRM_LEN, RolloutIn};
    let mut g = g.lock().map_err(|_| ())?;
    let p = c.p;
    if upload_field && let Some(df) = c.df {
        g.set_field(df.meta.width, df.meta.height, &df.dist).map_err(|_| ())?;
    }
    let flag = |b: bool| if b { 1.0 } else { 0.0 };
    let (res, ox, oy) = c.df.map_or((1.0, 0.0, 0.0), |df| (df.meta.resolution, df.meta.origin_x, df.meta.origin_y));
    let prm: [f64; PRM_LEN] = [
        c.start.pose.x,
        c.start.pose.y,
        c.start.pose.yaw,
        c.start.v,
        c.start.w,
        p.dt,
        p.noise_v,
        p.noise_w,
        c.v_lo,
        c.v_hi,
        p.vx_min,
        p.vx_max,
        p.wz_max,
        p.ax_max * p.dt,
        p.aw_max * p.dt,
        1.0 / (p.ax_max * p.dt),
        1.0 / (p.aw_max * p.dt),
        c.collide_r,
        p.robot_radius + p.inflation,
        p.inflation,
        c.follow.0,
        c.follow.1,
        c.s_follow,
        c.goal.0,
        c.goal.1,
        c.goal_yaw,
        flag(c.path_active),
        flag(c.angle_active),
        flag(c.goal_active),
        flag(c.heading_active),
        flag(c.df.is_some()),
        res,
        ox,
        oy,
        p.path_distance_weight,
        p.path_angle_weight,
        p.goal_weight,
        p.goal_heading_weight,
        p.obstacle_weight,
        p.smoothness_weight,
        p.twirl_weight,
        p.prefer_forward_weight,
        p.path_follow_weight,
        p.collision_cost,
        p.deadband_v,
        p.deadband_w,
        DEADBAND_COST,
        safe_steps(p, c.u.len()) as f64,
        p.late_collision_cost,
        p.goal_tolerance_xy,
    ];
    let prm = prm.map(|v| v as f32);
    let u: Vec<f32> = c.u.iter().flat_map(|u| [u.v as f32, u.w as f32]).collect();
    let mut path = Vec::with_capacity((c.hi - c.lo) * PATH_STRIDE);
    for j in c.lo..c.hi {
        let (pt, aim) = (c.path.pts[j], c.path.pts[c.path.ahead[j]]);
        path.extend([pt.0, pt.1, aim.0, aim.1, c.path.s[j]].map(|v| v as f32));
    }
    let seed = (p.seed as u32) ^ (c.step as u32).wrapping_mul(0x9E37_79B9) ^ (c.iter as u32).wrapping_mul(0x85EB_CA6B);
    let r = RolloutIn { prm: &prm, u: &u, path: &path, n: costs.len() as u32, h: c.u.len() as u32, seed };
    g.rollout(&r, costs, collided).map_err(|_| ())
}

fn relimit(u: &mut [Control], mut prev: Control, p: &MppiParams, v_lo: f64, v_hi: f64) {
    for c in u.iter_mut() {
        *c = limit_control(prev, *c, p, v_lo, v_hi);
        prev = *c;
    }
}

fn collides(start: &Pose2, u: &[Control], p: &MppiParams, df: &DistanceField, collide_r: f64) -> bool {
    let mut pose = *start;
    u.iter().any(|c| {
        pose = step(&pose, c.v, c.w, p.dt);
        (df.at(pose.x, pose.y) as f64) < collide_r
    })
}

/// 5-point quadratic Savitzky-Golay; front padded with the current control, back with the last
fn savgol(u: &mut [Control], first: Control) {
    const C: [f64; 5] = [-3.0 / 35.0, 12.0 / 35.0, 17.0 / 35.0, 12.0 / 35.0, -3.0 / 35.0];
    let n = u.len();
    if n < 3 {
        return;
    }
    let last = u[n - 1];
    let mut ext = Vec::with_capacity(n + 4);
    ext.extend([first, first]);
    ext.extend_from_slice(u);
    ext.extend([last, last]);
    for (i, out) in u.iter_mut().enumerate() {
        let (mut v, mut w) = (0.0, 0.0);
        for (c, e) in C.iter().zip(&ext[i..i + 5]) {
            v += c * e.v;
            w += c * e.w;
        }
        *out = Control::new(v, w);
    }
}

#[cfg(test)]
mod rotate_clearance_tests {
    use super::*;
    use tb4_core::{Cell, Grid, GridMeta};

    // wall at x = -0.275 (cell column 14 centre), spanning y in [-0.5, 0.5]
    pub(super) fn wall_behind() -> DistanceField {
        let meta = GridMeta { width: 120, height: 60, resolution: 0.05, origin_x: -1.0, origin_y: -1.5 };
        let mut g = Grid::filled(meta, 0);
        for cy in 20..40 {
            g.set(Cell { x: 14, y: cy }, 100);
        }
        DistanceField::from_grid(&g, 65, false)
    }

    /// first compute from `x` with the goal behind the robot (heading error pi): did it start a rotation?
    fn starts_rotation(min_clearance: f64, x: f64) -> bool {
        let p = MppiParams { samples: 200, threads: 2, rotate_min_clearance: min_clearance, ..MppiParams::default() };
        let df = wall_behind();
        let mut m = Mppi::new(p);
        m.set_path(&[(x, 0.0), (x - 0.8, 0.0)], None);
        let s = RobotState { pose: Pose2::new(x, 0.0, 0.0), v: 0.0, w: 0.0 };
        m.compute(&s, Some(&df));
        m.is_rotating()
    }

    #[test]
    fn off_by_default_rotation_starts_next_to_wall() {
        // robot 0.2 m from the wall
        assert_eq!(MppiParams::default().rotate_min_clearance, 0.0);
        assert!(starts_rotation(0.0, -0.075));
    }

    #[test]
    fn no_rotation_started_within_min_clearance() {
        assert!(!starts_rotation(0.35, -0.075));
        // far from the wall the in-place turn still starts
        assert!(starts_rotation(0.35, 0.5));
    }
}

#[cfg(test)]
mod deadband_tests {
    use super::*;

    fn cost_of(p: &MppiParams, path: &RefPath, v: f64, w: f64) -> f64 {
        let u = vec![Control::new(v, w); p.horizon];
        let mut out = vec![Control::ZERO; p.horizon];
        let ctx = Ctx {
            p,
            path,
            u: &u,
            start: RobotState { pose: Pose2::new(0.0, 0.0, 0.0), v: 0.0, w: 0.0 },
            v_lo: 0.0,
            v_hi: p.vx_max,
            step: 0,
            iter: 0,
            lo: 0,
            hi: path.pts.len(),
            follow: (0.7, 0.0),
            path_active: true,
            s_follow: 0.7,
            goal: (3.0, 0.0),
            goal_yaw: 0.0,
            goal_active: false,
            heading_active: false,
            angle_active: false,
            collide_r: p.robot_radius,
            df: None,
        };
        // sample 0 is the unperturbed warm start, so the cost is deterministic
        let (cost, collided) = ctx.sample(0, &mut out);
        assert!(!collided);
        cost
    }

    fn straight_path(p: &MppiParams) -> RefPath {
        RefPath::new(&[(0.0, 0.0), (3.0, 0.0)], p.path_resolution, p.heading_lookahead)
    }

    /// costs recorded from the code before the deadband terms existed (defaults, sample 0)
    #[test]
    fn deadband_off_leaves_cost_unchanged() {
        let p = MppiParams::default();
        assert_eq!((p.deadband_v, p.deadband_w), (0.0, 0.0));
        let path = straight_path(&p);
        let baseline = [
            ((0.05, 0.0), 3.657500000000),
            ((0.2, 0.0), 1.972000000000),
            ((0.0, 0.05), 4.203232421875),
            ((0.0, 0.3), 4.228067187500),
            ((0.1, 0.02), 3.082409072537),
        ];
        for ((v, w), want) in baseline {
            let got = cost_of(&p, &path, v, w);
            assert!((got - want).abs() < 1e-9, "v={v} w={w}: got {got}, want {want}");
        }
    }

    #[test]
    fn slow_sample_penalised_only_when_band_on() {
        let base = MppiParams::default();
        let path = straight_path(&base);
        let off_slow = cost_of(&base, &path, 0.05, 0.0);
        let off_fast = cost_of(&base, &path, 0.2, 0.0);

        let on = MppiParams { deadband_v: 0.1, ..base.clone() };
        let on_slow = cost_of(&on, &path, 0.05, 0.0);
        let on_fast = cost_of(&on, &path, 0.2, 0.0);

        // the band adds exactly the constant to the slow sample and nothing to the fast one
        assert!((on_slow - off_slow - DEADBAND_COST).abs() < 1e-12);
        assert_eq!(on_fast, off_fast);
        assert!(on_slow > on_fast);
    }

    #[test]
    fn zero_speed_is_outside_the_band() {
        let base = MppiParams::default();
        let path = straight_path(&base);
        let on = MppiParams { deadband_v: 0.1, deadband_w: 0.1, ..base.clone() };
        assert_eq!(cost_of(&on, &path, 0.0, 0.0), cost_of(&base, &path, 0.0, 0.0));
    }

    #[test]
    fn slow_turn_penalised_only_when_angular_band_on() {
        let base = MppiParams::default();
        let path = straight_path(&base);
        let off = cost_of(&base, &path, 0.0, 0.05);
        let on = MppiParams { deadband_w: 0.1, ..base.clone() };
        let got = cost_of(&on, &path, 0.0, 0.05);
        assert!((got - off - DEADBAND_COST).abs() < 1e-12);
        // linear band does not touch a pure turn
        let lin = MppiParams { deadband_v: 0.1, ..base.clone() };
        assert_eq!(cost_of(&lin, &path, 0.0, 0.05), off);
    }

    /// sample 0 (no noise) costs the same on the GPU as on the CPU, every critic on and off; skipped without a GPU
    #[cfg(feature = "gpu")]
    #[test]
    fn gpu_sample_zero_costs_as_the_cpu() {
        let Some(g) = crate::gpu::GpuRollouts::open() else {
            eprintln!("no Vulkan GPU, skipped");
            return;
        };
        let g = std::sync::Mutex::new(g);
        let base = MppiParams { samples: 256, deadband_v: 0.05, deadband_w: 0.1, ..MppiParams::default() };
        // the whole horizon collides, and a hit after 0.3 s only ends the sample
        for p in [base.clone(), MppiParams { collision_horizon: 0.3, ..base.clone() }] {
        let path = RefPath::new(&[(0.0, 0.0), (1.0, 0.3), (2.0, -0.2), (3.0, 0.5)], p.path_resolution, p.heading_lookahead);
        let df = super::rotate_clearance_tests::wall_behind();
        // a turn toward the wall at x = -0.3: the far samples get into its cost band
        let u: Vec<Control> = (0..p.horizon).map(|t| Control::new(0.2, 0.4 - 0.02 * t as f64)).collect();
        let starts = [
            RobotState { pose: Pose2::new(0.0, 0.0, 0.3), v: 0.1, w: 0.2 },
            RobotState { pose: Pose2::new(0.2, -0.1, 2.8), v: 0.0, w: 0.0 },
        ];
        let flags = [(true, true, false, false), (false, true, true, true), (true, false, true, false), (false, false, false, true)];
        for start in starts {
            // sample 0's own pose after 15 steps: it stops there (at the goal)
            let mut on_track = (start.pose, start.control());
            for c in &u[..15] {
                let c = limit_control(on_track.1, *c, &p, p.vx_min, p.vx_max);
                on_track = (step(&on_track.0, c.v, c.w, p.dt), c);
            }
            for goal in [(3.0, 0.5), (on_track.0.x + 0.03, on_track.0.y)] {
            for (path_active, angle_active, goal_active, heading_active) in flags {
                for df in [None, Some(&df)] {
                    let ctx = Ctx {
                        p: &p,
                        path: &path,
                        u: &u,
                        start,
                        v_lo: p.vx_min,
                        v_hi: p.vx_max,
                        step: 3,
                        iter: 0,
                        lo: 2,
                        hi: path.pts.len() - 3,
                        follow: (1.2, 0.1),
                        path_active,
                        s_follow: 1.4,
                        goal,
                        goal_yaw: 1.0,
                        goal_active,
                        heading_active,
                        angle_active,
                        collide_r: p.robot_radius,
                        df,
                    };
                    let mut out = vec![Control::ZERO; p.horizon];
                    let (cpu, cpu_col) = ctx.sample(0, &mut out);
                    let mut costs = vec![0.0; p.samples];
                    let mut col = vec![false; p.samples];
                    gpu_rollout(&g, &ctx, true, &mut costs, &mut col).unwrap();
                    assert_eq!(col[0], cpu_col);
                    assert!((costs[0] - cpu).abs() <= 1e-3 * cpu.abs().max(1.0), "gpu {} cpu {cpu}", costs[0]);
                    // the noisy samples spread around it
                    assert!(costs.iter().any(|c| (c - cpu).abs() > 1e-3));
                }
            }
            }
        }
        }
        let p = base;
        let u: Vec<Control> = (0..p.horizon).map(|t| Control::new(0.2, 0.4 - 0.02 * t as f64)).collect();
        // sample 0's controls come back as sent
        let mut g = g.into_inner().unwrap();
        let seq = g.sequence(0).unwrap();
        assert!(seq.iter().zip(&u).all(|(a, b)| (a.v - b.v).abs() < 1e-6 && (a.w - b.w).abs() < 1e-6));
        // the weighted mean: half of sample 0 and half of sample 200 (in another chunk)
        let mut wts = vec![0.0f32; p.samples];
        (wts[0], wts[200]) = (0.5, 0.5);
        let s200 = g.sequence(200).unwrap();
        let mean = g.weighted(&wts).unwrap();
        for t in 0..p.horizon {
            assert!((mean[t].v - 0.5 * (seq[t].v + s200[t].v)).abs() < 1e-5);
            assert!((mean[t].w - 0.5 * (seq[t].w + s200[t].w)).abs() < 1e-5);
        }
    }

    /// a 6 s horizon rolled every sample on past the goal and parked short of it (lab_plus sim, 30 s a run)
    #[test]
    fn a_long_horizon_does_not_wait_short_of_the_goal() {
        let p = MppiParams { horizon: 120, ..MppiParams::default() };
        let mut m = Mppi::new(p.clone());
        m.set_path(&[(0.0, 0.0), (1.5, 0.0)], None);
        let mut s = RobotState::default();
        // 6 s: 1.5 m at 0.3 m/s is 5 s
        for _ in 0..120 {
            let c = m.compute(&s, None);
            if c.goal_reached {
                return;
            }
            s = crate::model::simulate(&s, c.control(), p.dt);
        }
        panic!("not at the goal: {:?}", s.pose);
    }

    /// on the GPU, a long horizon drives round a pillar to the goal without touching it
    #[cfg(feature = "gpu")]
    #[test]
    fn gpu_mppi_drives_round_a_pillar() {
        use tb4_core::{Cell, Grid, GridMeta};
        let p = MppiParams { samples: 4000, horizon: 80, gpu: true, ..MppiParams::default() };
        let mut m = Mppi::new(p.clone());
        if m.gpu_name().is_none() {
            eprintln!("no Vulkan GPU, skipped");
            return;
        }
        let meta = GridMeta { width: 160, height: 120, resolution: 0.05, origin_x: -1.0, origin_y: -3.0 };
        let mut g = Grid::filled(meta, 0);
        for cy in 54..62 {
            for cx in 48..56 {
                g.set(Cell { x: cx, y: cy }, 100);
            }
        }
        let df = DistanceField::from_grid(&g, 65, false);
        // straight through the pillar at (1.6, 0): MPPI goes round it
        m.set_path(&[(0.0, 0.0), (3.5, 0.0)], None);
        let mut s = RobotState::default();
        let mut min_clear = f64::INFINITY;
        for _ in 0..1500 {
            let c = m.compute(&s, Some(&df));
            if c.goal_reached {
                assert!(min_clear >= p.robot_radius, "{min_clear}");
                assert!(m.gpu_name().is_some(), "fell back to the CPU");
                return;
            }
            s = crate::model::simulate(&s, c.control(), p.dt);
            min_clear = min_clear.min(df.at(s.pose.x, s.pose.y) as f64);
        }
        panic!("not at the goal: {:?}", s.pose);
    }
}
