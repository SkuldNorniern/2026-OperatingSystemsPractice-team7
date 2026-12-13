//! The team7 navigator (host_ws/.../bin/navigator.rs, mode mppi) without ROS: same 20 Hz tick, obstacle
//! field from map + scan points every obstacle_period, CSpace rebuilt on map change, Lazy Theta* with
//! smoothing and the route hysteresis, MPPI, goal timeout. Keep this in step with the node.

use tb4_control::{Mppi, MppiParams, RobotState};
use tb4_core::{DistanceField, Grid, ParamGet, Pose2};
use tb4_planning::{CSpace, CSpaceParams, Planner, PlannerParams, VirtualObstacles, VirtualParams, RouteChoice, RouteRules, choose_route};

#[derive(Debug, Clone)]
pub struct NavParams {
    pub replan_period: f64,
    pub obstacle_period: f64,
    pub goal_timeout: f64,
    /// s more per m from the robot to the goal when it starts: 60 s did not cover an 11 m trip (real run 12-11
    /// 213520: the visit to 42 timed out and was given up); 0 = goal_timeout for every goal
    pub timeout_per_m: f64,
    pub cs: CSpaceParams,
    pub pp: PlannerParams,
    pub smooth_iterations: usize,
    pub use_scan_obstacles: bool,
    pub scan_obstacle_range: f64,
    pub path_switch_ratio: f64,
    /// rad and m: a blocked route is driven on while a new plan would set off further than route_hold_turn from the
    /// heading and route_hold_min_ahead m are still free (tb4_planning::choose_route); 0 = off
    pub route_hold_turn: f64,
    pub route_hold_min_ahead: f64,
    /// cost factor for crossing the explorer's banned areas (CSpace::penalize); <= 1 = off
    pub banned_cost_factor: f32,
    /// s a bumper mark lasts, 0 = the whole run
    pub bump_ttl: f64,
    /// plan on the SLAM map plus the latest scan points (rebuilds the cspace at every replan).
    /// Off: no measurable gain in the studio over 3 seeds (markers readable 6/9 both ways)
    pub plan_with_scan: bool,
    pub mppi: MppiParams,
}

impl NavParams {
    /// team7.yaml navigator section, read with the node's mapping (same keys and defaults)
    pub fn team7() -> Self {
        let p = crate::team7_section("navigator");
        Self {
            replan_period: p.f64("replan_period", 2.0),
            obstacle_period: p.f64("obstacle_period", 0.2),
            goal_timeout: p.f64("goal_timeout", 90.0),
            timeout_per_m: p.f64("timeout_per_m", 0.0),
            cs: CSpaceParams::from_params(&p),
            pp: PlannerParams::from_params(&p),
            smooth_iterations: p.i64("smooth_iterations", 2) as usize,
            use_scan_obstacles: p.bool("use_scan_obstacles", true),
            scan_obstacle_range: p.f64("scan_obstacle_range", 2.5),
            path_switch_ratio: p.f64("path_switch_ratio", 0.8),
            route_hold_turn: p.f64("route_hold_turn", 0.0),
            route_hold_min_ahead: p.f64("route_hold_min_ahead", 1.0),
            banned_cost_factor: p.f64("banned_cost_factor", 0.0) as f32,
            bump_ttl: p.f64("bump_ttl", VirtualParams::default().ttl),
            plan_with_scan: false,
            mppi: MppiParams::from_params(&p),
        }
    }}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum NavStatus {
    Succeeded,
    Canceled,
    Aborted,
}

/// why the navigator did what it did on the last tick (for stall causes)
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum NavState {
    Idle,
    /// goal active but no CSpace yet
    NoMap,
    /// planner failed, goal aborted
    NoPath,
    /// MPPI found no collision-free sample: zero command, replan
    AllColliding,
    /// MPPI rotating in place toward the path
    Rotating,
    Tracking,
}

impl NavState {
    pub fn name(self) -> &'static str {
        match self {
            Self::Idle => "idle",
            Self::NoMap => "no map",
            Self::NoPath => "no path",
            Self::AllColliding => "all samples colliding",
            Self::Rotating => "rotating",
            Self::Tracking => "tracking",
        }
    }
}

#[derive(Debug, Clone)]
pub struct Goal {
    pub x: f64,
    pub y: f64,
    /// None: xy_only goal, no final heading
    pub yaw: Option<f64>,
    pub started: f64,
    pub cancel: bool,
    /// s this goal may take: goal_timeout + timeout_per_m * its distance, set on the first tick with a pose
    pub limit: Option<f64>,
}

/// terminal result of a goal
#[derive(Debug, Clone, PartialEq)]
pub struct Finished {
    pub goal: (f64, f64),
    pub status: NavStatus,
    pub why: String,
}

#[derive(Debug, Clone, Default)]
pub struct NavOutput {
    /// a command was published (Some), or nothing this tick
    pub cmd: Option<(f64, f64)>,
    pub finished: Option<Finished>,
}

pub struct Navigator {
    pub p: NavParams,
    map: Option<Grid>,
    map_dirty: bool,
    /// bumper marks (glass, low objects the lidar misses), as the node's `bumps`: stamped into the planning
    /// map and the obstacle field until they expire
    bumps: VirtualObstacles,
    marks_seen: u64,
    /// the explorer's banned areas, as the node gets them on /team7/banned_grid
    banned: Option<Grid>,
    cspace: Option<CSpace>,
    obstacles: Option<DistanceField>,
    /// as the node's /global_costmap/costmap, from the same obstacle field
    global: Option<Grid>,
    last_obstacles: f64,
    scan_points: Vec<(f64, f64)>,
    goal: Option<Goal>,
    path: Vec<(f64, f64)>,
    last_plan: f64,
    replan_now: bool,
    /// driving the free part of a blocked route: its end is no goal
    held: bool,
    planner: Planner,
    mppi: Mppi,
    stopped: bool,
    /// from /speed_limit: (percentage?, value), value 0 = no limit
    pub speed_limit: (bool, f64),
    pub state: NavState,
    pub plans: u64,
    pub plan_failures: u64,
    pub route_kept: u64,
    pub route_held: u64,
}

const EPS: f64 = 1e-9;

impl Navigator {
    pub fn new(p: NavParams, now: f64) -> Self {
        let bump_ttl = p.bump_ttl;
        Self {
            mppi: Mppi::new(p.mppi.clone()),
            p,
            map: None,
            map_dirty: false,
            bumps: VirtualObstacles::new(VirtualParams { ttl: bump_ttl, ..VirtualParams::default() }),
            marks_seen: 0,
            banned: None,
            cspace: None,
            obstacles: None,
            global: None,
            last_obstacles: now - 10.0,
            scan_points: Vec::new(),
            goal: None,
            path: Vec::new(),
            last_plan: now,
            replan_now: false,
            held: false,
            planner: Planner::new(),
            stopped: true,
            speed_limit: (true, 0.0),
            state: NavState::Idle,
            plans: 0,
            plan_failures: 0,
            route_kept: 0,
            route_held: 0,
        }
    }

    /// /map callback: rebuild the CSpace only when the grid changed
    pub fn set_map(&mut self, g: &Grid) {
        if !self.map.as_ref().is_some_and(|o| o.meta == g.meta && o.data == g.data) {
            self.map = Some(g.clone());
            self.map_dirty = true;
        }
    }

    /// a bumper zone pressed (`angle`: tb4_planning::bump_zone_angle) at the estimated `pose`
    pub fn add_bump(&mut self, pose: Pose2, angle: f64, now: f64) {
        self.bumps.add_bump(pose, angle, now);
    }

    /// bumper marks in force (for drawing)
    /// the global costmap the explorer reads, None before the first map
    pub fn global_costmap(&self) -> Option<&Grid> {
        self.global.as_ref()
    }

    pub fn bump_marks(&self) -> Vec<(f64, f64)> {
        self.bumps.points().iter().map(|p| (p.x, p.y)).collect()
    }

    /// the explorer's banned_grid; a change rebuilds the planning space
    pub fn set_banned(&mut self, g: Grid) {
        if !self.banned.as_ref().is_some_and(|o| o.meta == g.meta && o.data == g.data) {
            self.banned = Some(g);
            self.map_dirty = true;
        }
    }

    /// a planning space on `g` with the banned areas costed
    fn cspace_for(&self, g: &Grid) -> CSpace {
        let mut cs = CSpace::new(g, &self.p.cs);
        if let Some(b) = self.banned.as_ref() {
            cs.penalize(b, self.p.banned_cost_factor);
        }
        cs
    }

    /// map with the bumper marks stamped in, as the node plans on
    fn marked(&self, m: &Grid) -> Grid {
        let mut g = m.clone();
        self.bumps.stamp(&mut g, 100);
        g
    }

    /// /scan callback: scan endpoints already in the map frame
    pub fn set_scan(&mut self, map_points: impl Iterator<Item = (f64, f64)>, robot: (f64, f64)) {
        if self.p.use_scan_obstacles {
            let r = self.p.scan_obstacle_range;
            self.scan_points = map_points.filter(|p| (p.0 - robot.0).hypot(p.1 - robot.1) <= r).collect();
        }
    }

    /// new NavigateToPose goal; the old one is aborted (returned) and the MPPI warm start kept
    pub fn set_goal(&mut self, x: f64, y: f64, yaw: Option<f64>, now: f64) -> Option<Finished> {
        let old = self.goal.take().map(|g| Finished { goal: (g.x, g.y), status: NavStatus::Aborted, why: "replaced".into() });
        self.goal = Some(Goal { x, y, yaw, started: now, cancel: false, limit: None });
        self.path.clear();
        self.held = false;
        old
    }

    pub fn cancel(&mut self) {
        if let Some(g) = self.goal.as_mut() {
            g.cancel = true;
        }
    }

    pub fn goal(&self) -> Option<&Goal> {
        self.goal.as_ref()
    }

    pub fn path(&self) -> &[(f64, f64)] {
        &self.path
    }

    pub fn trajectory(&self) -> Vec<(f64, f64)> {
        self.mppi.optimal_trajectory().iter().map(|p| (p.x, p.y)).collect()
    }

    pub fn obstacles(&self) -> Option<&DistanceField> {
        self.obstacles.as_ref()
    }

    fn finish(&mut self, ok: bool, why: &str) -> Option<Finished> {
        let g = self.goal.take()?;
        self.path.clear();
        self.held = false;
        let status = if g.cancel {
            NavStatus::Canceled
        } else if ok {
            NavStatus::Succeeded
        } else {
            NavStatus::Aborted
        };
        Some(Finished { goal: (g.x, g.y), status, why: why.into() })
    }

    fn stop(&mut self, out: &mut NavOutput) {
        if !self.stopped {
            out.cmd = Some((0.0, 0.0));
            self.stopped = true;
            self.mppi.reset();
        }
    }

    /// 20 Hz timer; `robot` is the map -> base_link pose, (v, w) the odometry twist
    pub fn tick(&mut self, now: f64, robot: Option<Pose2>, v: f64, w: f64) -> NavOutput {
        let mut out = NavOutput::default();
        // marks age out; a new or expired one rebuilds the planning map as a map change does
        self.bumps.expire(now);
        if self.bumps.revision() != self.marks_seen {
            self.marks_seen = self.bumps.revision();
            self.map_dirty = true;
        }
        if self.map_dirty
            && let Some(m) = self.map.as_ref()
        {
            self.cspace = Some(self.cspace_for(&self.marked(m)));
            self.map_dirty = false;
            // as the node: a new planning space replans at once
            self.replan_now = true;
        }
        if now - self.last_obstacles >= self.p.obstacle_period - EPS {
            self.last_obstacles = now;
            if let Some(m) = self.map.as_ref() {
                let mut g = self.marked(m);
                for &(x, y) in &self.scan_points {
                    if let Some(c) = g.world_to_cell(x, y) {
                        g.set(c, 100);
                    }
                }
                let df = DistanceField::from_grid(&g, self.p.cs.occupied_threshold, false);
                self.global = Some(tb4_planning::global_cost(m, &df));
                self.obstacles = Some(df);
            }
        }

        let Some(g) = self.goal.as_ref() else {
            self.state = NavState::Idle;
            self.stop(&mut out);
            return out;
        };
        let (gx, gy, gyaw, cancel, started) = (g.x, g.y, g.yaw, g.cancel, g.started);
        if cancel {
            out.finished = self.finish(false, "canceled");
            self.stop(&mut out);
            return out;
        }
        let (timeout, per_m) = (self.p.goal_timeout, self.p.timeout_per_m);
        let limit = match self.goal.as_mut() {
            Some(g) => *g.limit.get_or_insert_with(|| timeout + robot.map_or(0.0, |r| per_m * (gx - r.x).hypot(gy - r.y))),
            None => timeout,
        };
        if now - started > limit {
            out.finished = self.finish(false, "aborted: timeout (timeout)");
            self.stop(&mut out);
            return out;
        }
        let Some(robot) = robot else {
            self.stop(&mut out);
            return out;
        };

        let need_plan = self.path.is_empty() || self.replan_now || now - self.last_plan >= self.p.replan_period - EPS;
        // plan on the map plus the latest scan, like MPPI: thin chair legs barely reach the SLAM map
        if need_plan
            && self.p.plan_with_scan
            && let Some(m) = self.map.as_ref()
        {
            let mut g = self.marked(m);
            for &(x, y) in &self.scan_points {
                if let Some(c) = g.world_to_cell(x, y) {
                    g.set(c, 100);
                }
            }
            self.cspace = Some(self.cspace_for(&g));
        }
        if need_plan {
            let Some(cs) = self.cspace.take() else {
                self.state = NavState::NoMap;
                self.stop(&mut out);
                return out;
            };
            let res = self.planner.lazy_theta_star(&cs, (robot.x, robot.y), (gx, gy), &self.p.pp);
            self.last_plan = now;
            self.replan_now = false;
            self.plans += 1;
            match res {
                Ok(p) => {
                    let pts = if self.p.smooth_iterations > 0 {
                        tb4_planning::smooth(&cs, &p.points, self.p.smooth_iterations, 0.3)
                    } else {
                        p.points
                    };
                    // keep the route it is on while that is still free, unless the new one is clearly shorter; a
                    // blocked one is driven on while the new way turns back and the block is far
                    let rules = RouteRules {
                        switch_ratio: self.p.path_switch_ratio,
                        hold_turn: self.p.route_hold_turn,
                        hold_min_ahead: self.p.route_hold_min_ahead,
                    };
                    let (pts, how) = choose_route(&cs, &self.path, &pts, (robot.x, robot.y, robot.yaw), v.abs() > 0.1, &rules);
                    match how {
                        RouteChoice::Kept => self.route_kept += 1,
                        RouteChoice::Held => self.route_held += 1,
                        RouteChoice::New => {}
                    }
                    let held = how == RouteChoice::Held;
                    let changed = pts != self.path || held != self.held;
                    self.held = held;
                    self.path = pts;
                    if changed {
                        self.mppi.set_path(&self.path, if held { None } else { gyaw });
                    }
                }
                Err(e) => {
                    let cause = tb4_planning::failure_cause(&cs, (robot.x, robot.y), e, &self.p.pp);
                    self.cspace = Some(cs);
                    self.plan_failures += 1;
                    self.state = NavState::NoPath;
                    out.finished = self.finish(false, &format!("aborted: {e} ({cause})"));
                    self.stop(&mut out);
                    return out;
                }
            }
            self.cspace = Some(cs);
        }

        let st = RobotState { pose: robot, v, w };
        let cmd = self.mppi.compute(&st, self.obstacles.as_ref());
        // the end of a held route is not the goal: plan from here
        if cmd.goal_reached && self.held {
            self.replan_now = true;
        } else if cmd.goal_reached {
            out.finished = self.finish(true, "reached");
            self.state = NavState::Idle;
            self.stop(&mut out);
            return out;
        }
        self.state = if !cmd.collision_free {
            NavState::AllColliding
        } else if self.mppi.is_rotating() {
            NavState::Rotating
        } else {
            NavState::Tracking
        };
        if !cmd.collision_free {
            self.path.clear(); // force replan next tick
            self.held = false;
        }
        let (v, w) = apply_speed_limit(self.speed_limit, self.mppi.params().vx_max, cmd.v, cmd.w);
        out.cmd = Some((v, w));
        self.stopped = false;
        out
    }
}

/// same meaning as nav2 controller: percentage of max speed, or absolute m/s; angular scaled alike
pub fn apply_speed_limit((pct, lim): (bool, f64), vx_max: f64, v: f64, w: f64) -> (f64, f64) {
    if lim <= 0.0 || vx_max <= 0.0 {
        return (v, w);
    }
    let k = if pct { (lim / 100.0).min(1.0) } else { (lim / vx_max).min(1.0) };
    (v.clamp(-vx_max * k, vx_max * k), w * k)
}
