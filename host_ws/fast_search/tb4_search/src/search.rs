//! The search as a policy: inputs in (robot pose, live map, goal results, marker hints), actions out
//! (navigation goals, cancels, log lines). The ROS node only feeds it and carries out its actions.
//!
//! Phases: wait for inputs -> spin once in place (camera sweep, SLAM sees the whole room) -> localize in
//! the reference (moving up to `relocate_tries` times when the match is ambiguous) -> visit the coverage
//! viewpoints in tour order, skipping looks whose wall was already seen while driving -> after the tour,
//! or without a reference or a match, plan on the live map (walls not yet seen, then frontiers) one
//! viewpoint at a time. A marker the mapper has seen but not confirmed interrupts the tour for close
//! views from three angles so it confirms quickly.

use std::collections::{HashMap, VecDeque};

use tb4_core::{DistanceField, Grid};

use crate::localize::{LocalizeParams, Match, map_points};
use crate::plan::{Buckets, PlanParams, Seen, Target, in_fov, plan, visible, wall_targets};
use crate::{Se2, wrap};

#[derive(Debug, Clone)]
pub struct SearchParams {
    pub plan: PlanParams,
    pub localize: LocalizeParams,
    /// in-place turns of the start spin (each 360 / n degrees)
    pub spin_steps: usize,
    /// distance to move when the match is ambiguous (m), and how often to try
    pub relocate_dist: f64,
    pub relocate_tries: usize,
    /// skip a look when this share of its wall is already seen
    pub look_seen_skip: f64,
    /// goal timeout: base seconds plus path length / this speed
    pub goal_timeout_base: f64,
    pub goal_timeout_speed: f64,
    /// close views of an unconfirmed marker: distance, angles either side of its normal, time budget, pause
    pub approach: bool,
    pub approach_standoff: f64,
    pub approach_spread: f64,
    pub approach_timeout: f64,
    pub approach_dwell: f64,
    /// coverage counts only while turning slower than this (rad/s): blurred frames do not read markers
    pub max_seen_turn_rate: f64,
    /// map cells for the seen set (m)
    pub seen_cell: f64,
}

impl Default for SearchParams {
    fn default() -> Self {
        Self {
            plan: PlanParams::default(),
            localize: LocalizeParams::default(),
            spin_steps: 3,
            relocate_dist: 1.5,
            relocate_tries: 2,
            look_seen_skip: 0.7,
            goal_timeout_base: 20.0,
            goal_timeout_speed: 0.1,
            approach: true,
            approach_standoff: 1.0,
            approach_spread: 0.4,
            approach_timeout: 30.0,
            approach_dwell: 1.2,
            max_seen_turn_rate: 0.35,
            seen_cell: 0.1,
        }
    }
}

/// a marker seen but not confirmed (marker_mapper /team7/marker_approach), map frame
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Hint {
    pub id: i64,
    pub x: f64,
    pub y: f64,
    /// yaw of the marker's face normal, toward the free side
    pub facing: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub enum Action {
    /// navigation goal in the map frame
    Send {
        id: u64,
        x: f64,
        y: f64,
        yaw: f64,
    },
    Cancel {
        id: u64,
    },
    /// run `localize` on these map points (map frame) with the robot here, then call `localized`
    Localize {
        points: Vec<(f64, f64)>,
        robot: (f64, f64),
    },
    Info(String),
    Warn(String),
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Phase {
    Wait,
    Spin,
    Localizing,
    Relocate,
    Tour,
    Live,
    Exhausted,
    Done,
}

/// the frame the current plan is in, and what it covers
struct Ctx {
    grid: Grid,
    plan_from_map: Se2,
    targets: Vec<Target>,
    buckets: Buckets,
}

#[derive(Debug, Clone)]
enum Task {
    /// a viewpoint of the current plan: expanded into poses when it starts
    View(usize),
    Pose {
        x: f64,
        y: f64,
        yaw: f64,
        dwell: f64,
        why: &'static str,
        marker: Option<i64>,
    },
}

struct Active {
    id: u64,
    task: Task,
    deadline: f64,
    /// set once the goal succeeded: pause until then
    dwell_until: Option<f64>,
}

/// viewpoint of the plan with its looks (plan frame)
struct Vp {
    x: f64,
    y: f64,
    looks: Vec<(f64, Vec<usize>)>,
}

pub struct Search {
    p: SearchParams,
    phase: Phase,
    reference: Option<(Grid, Vec<bool>)>,
    ctx: Option<Ctx>,
    vps: Vec<Vp>,
    seen: Seen,
    tasks: VecDeque<Task>,
    active: Option<Active>,
    next_id: u64,
    tries: usize,
    room_from_map: Option<Se2>,
    /// marker id -> time first approached
    approached: HashMap<i64, f64>,
    hints: Vec<Hint>,
    started: Option<f64>,
    /// frontier goals that failed (map frame)
    failed: Vec<(f64, f64)>,
}

impl Search {
    /// `reference`: the room grid (room frame) and its keep-out mask, or None to search on the live map only
    pub fn new(p: SearchParams, reference: Option<(Grid, Vec<bool>)>) -> Self {
        let seen = Seen::new(p.seen_cell);
        Self {
            p,
            phase: Phase::Wait,
            reference,
            ctx: None,
            vps: Vec::new(),
            seen,
            tasks: VecDeque::new(),
            active: None,
            next_id: 1,
            tries: 0,
            room_from_map: None,
            approached: HashMap::new(),
            hints: Vec::new(),
            started: None,
            failed: Vec::new(),
        }
    }

    pub fn phase(&self) -> Phase {
        self.phase
    }

    pub fn room_from_map(&self) -> Option<Se2> {
        self.room_from_map
    }

    /// remaining viewpoints in the map frame, next first
    pub fn viewpoints_map(&self) -> Vec<(f64, f64)> {
        let Some(c) = &self.ctx else {
            return Vec::new();
        };
        let map_from_plan = c.plan_from_map.inverse();
        self.active
            .iter()
            .map(|a| &a.task)
            .chain(self.tasks.iter())
            .filter_map(|t| match t {
                Task::View(k) => Some(map_from_plan.apply((self.vps[*k].x, self.vps[*k].y))),
                _ => None,
            })
            .collect()
    }

    /// share of the current plan's wall targets seen
    pub fn coverage(&self) -> f64 {
        let Some(c) = &self.ctx else { return 0.0 };
        if c.targets.is_empty() {
            return 0.0;
        }
        let map_from_plan = c.plan_from_map.inverse();
        let n = c.targets.iter().filter(|t| {
            let (x, y) = map_from_plan.apply((t.x, t.y));
            self.seen.contains(x, y)
        });
        n.count() as f64 / c.targets.len() as f64
    }

    fn target_seen(&self, c: &Ctx, j: usize) -> bool {
        let (x, y) = c
            .plan_from_map
            .inverse()
            .apply((c.targets[j].x, c.targets[j].y));
        self.seen.contains(x, y)
    }

    /// camera at the robot pose (map frame): mark wall targets of the current plan in view as seen.
    /// Also marks walls of the live map when there is no plan yet (the start spin).
    pub fn observe(&mut self, robot: (f64, f64, f64), turn_rate: f64, live: Option<&Grid>) {
        if turn_rate.abs() > self.p.max_seen_turn_rate {
            return;
        }
        let pp = &self.p.plan;
        if let Some(c) = &self.ctx {
            let (x, y, yaw) = c.plan_from_map.apply_pose(robot);
            let map_from_plan = c.plan_from_map.inverse();
            let hits: Vec<usize> = c
                .buckets
                .near(x, y, pp.camera_range)
                .filter(|&j| {
                    in_fov(x, y, yaw, &c.targets[j], pp.half_fov)
                        && visible(&c.grid, x, y, &c.targets[j], pp)
                })
                .collect();
            for j in hits {
                let (mx, my) = map_from_plan.apply((c.targets[j].x, c.targets[j].y));
                self.seen.mark(mx, my);
            }
        } else if let Some(g) = live {
            for t in wall_targets_near(g, (robot.0, robot.1), pp) {
                if in_fov(robot.0, robot.1, robot.2, &t, pp.half_fov)
                    && visible(g, robot.0, robot.1, &t, pp)
                {
                    self.seen.mark(t.x, t.y);
                }
            }
        }
    }

    /// result of an Action::Localize
    pub fn localized(
        &mut self,
        now: f64,
        m: Option<Match>,
        robot: (f64, f64, f64),
        live: Option<&Grid>,
    ) -> Vec<Action> {
        let mut out = Vec::new();
        if self.phase != Phase::Localizing {
            return out;
        }
        match m {
            Some(m) if !m.ambiguous => {
                out.push(Action::Info(format!(
                    "localized: robot at ({:.2}, {:.2}) {:.0} deg in the room, score {:.2}{}",
                    m.tf.apply_pose(robot).0,
                    m.tf.apply_pose(robot).1,
                    m.tf.apply_pose(robot).2.to_degrees(),
                    m.score,
                    m.runner_up
                        .map_or(String::new(), |(_, s)| format!(", runner-up {s:.2}"))
                )));
                self.room_from_map = Some(m.tf);
                let (g, blocked) = self.reference.clone().expect("reference");
                self.start_plan(now, g, blocked, m.tf, robot, &mut out);
                self.phase = Phase::Tour;
            }
            m => {
                let why = m.map_or("no match".to_owned(), |m| {
                    format!(
                        "ambiguous: best {:.2}, runner-up {:.2}",
                        m.score,
                        m.runner_up.map_or(0.0, |r| r.1)
                    )
                });
                if self.tries < self.p.relocate_tries
                    && let Some(g) = live
                    && let Some((x, y)) =
                        open_spot(g, robot, self.p.relocate_dist, self.p.plan.occupied)
                {
                    self.tries += 1;
                    out.push(Action::Info(format!(
                        "localization {why}; moving to ({x:.2}, {y:.2}) and trying again"
                    )));
                    let yaw = (y - robot.1).atan2(x - robot.0);
                    self.tasks.push_back(Task::Pose {
                        x,
                        y,
                        yaw,
                        dwell: 0.5,
                        why: "relocate",
                        marker: None,
                    });
                    self.phase = Phase::Relocate;
                } else {
                    out.push(Action::Warn(format!(
                        "localization {why}; searching on the live map instead"
                    )));
                    self.phase = Phase::Live;
                }
            }
        }
        out
    }

    fn start_plan(
        &mut self,
        now: f64,
        g: Grid,
        blocked: Vec<bool>,
        plan_from_map: Se2,
        robot: (f64, f64, f64),
        out: &mut Vec<Action>,
    ) {
        let pp = &self.p.plan;
        let targets = wall_targets(&g, &blocked, pp.occupied, pp.target_step);
        let map_from_plan = plan_from_map.inverse();
        let seen = &self.seen;
        let skip = |j: usize| {
            let (x, y) = map_from_plan.apply((targets[j].x, targets[j].y));
            seen.contains(x, y)
        };
        let r = plan_from_map.apply_pose(robot);
        let pl = plan(&g, &blocked, targets.clone(), &skip, r, pp);
        out.push(Action::Info(format!(
            "plan: {} viewpoints, {} looks for {} wall cells ({} unreachable), about {:.0} s at t={now:.0} s",
            pl.viewpoints.len(),
            pl.viewpoints.iter().map(|v| v.looks.len()).sum::<usize>(),
            pl.targets.len(),
            pl.uncoverable,
            pl.est_secs
        )));
        self.vps = pl
            .viewpoints
            .iter()
            .map(|v| Vp {
                x: v.x,
                y: v.y,
                looks: v.looks.iter().map(|l| (l.yaw, l.targets.clone())).collect(),
            })
            .collect();
        self.tasks.retain(|t| !matches!(t, Task::View(_)));
        self.tasks.extend((0..self.vps.len()).map(Task::View));
        let buckets = Buckets::new(&targets);
        self.ctx = Some(Ctx {
            grid: g,
            plan_from_map,
            targets,
            buckets,
        });
    }

    /// one decision step. `result`: (goal id, succeeded) of a finished goal
    pub fn tick(
        &mut self,
        now: f64,
        robot: Option<(f64, f64, f64)>,
        live: Option<&Grid>,
        result: Option<(u64, bool)>,
        hints: &[Hint],
        done: bool,
    ) -> Vec<Action> {
        let mut out = Vec::new();
        self.hints = hints.to_vec();
        if done {
            if self.phase != Phase::Done {
                if let Some(a) = self.active.take() {
                    out.push(Action::Cancel { id: a.id });
                }
                self.tasks.clear();
                self.phase = Phase::Done;
                out.push(Action::Info(format!(
                    "mission done at t={:.0} s",
                    now - self.started.unwrap_or(now)
                )));
            }
            return out;
        }
        let Some(robot) = robot else { return out };

        // goal result
        if let (Some((id, ok)), Some(a)) = (result, self.active.as_mut())
            && a.id == id
            && a.dwell_until.is_none()
        {
            if ok {
                let dwell = match a.task {
                    Task::Pose { dwell, .. } => dwell,
                    Task::View(_) => 0.0,
                };
                a.dwell_until = Some(now + dwell);
            } else {
                if let Task::Pose { why, .. } = a.task {
                    out.push(Action::Warn(format!(
                        "goal {id} ({why}) failed, skipping it"
                    )));
                }
                let task = self.active.take().unwrap().task;
                self.give_up(&task);
            }
        }
        if let Some(a) = &self.active {
            if a.dwell_until.is_some_and(|t| now >= t) {
                self.active = None;
            } else if a.dwell_until.is_none() && now > a.deadline {
                out.push(Action::Warn(format!(
                    "goal {} timed out, skipping it",
                    a.id
                )));
                out.push(Action::Cancel { id: a.id });
                let task = self.active.take().unwrap().task;
                self.give_up(&task);
            }
        }

        // drop close views of markers that got confirmed (gone from the hints) or ran out of time
        let live_ids: Vec<i64> = hints.iter().map(|h| h.id).collect();
        let expired = |id: i64, ap: &HashMap<i64, f64>| {
            ap.get(&id)
                .is_some_and(|t0| now - t0 > self.p.approach_timeout)
                || !live_ids.contains(&id)
        };
        if let Some(Active {
            task: Task::Pose {
                marker: Some(m), ..
            },
            id,
            ..
        }) = self.active
            && expired(m, &self.approached)
        {
            out.push(Action::Cancel { id });
            self.active = None;
        }
        let approached = self.approached.clone();
        self.tasks.retain(
            |t| !matches!(t, Task::Pose { marker: Some(m), .. } if expired(*m, &approached)),
        );

        // a new unconfirmed marker: close views first
        if self.p.approach
            && matches!(self.phase, Phase::Tour | Phase::Live | Phase::Exhausted)
            && let Some(h) = hints.iter().find(|h| !self.approached.contains_key(&h.id))
        {
            self.approached.insert(h.id, now);
            let poses = approach_poses(live, h, &self.p);
            out.push(Action::Info(format!(
                "marker {} seen at ({:.2}, {:.2}): {} close views",
                h.id,
                h.x,
                h.y,
                poses.len()
            )));
            if !poses.is_empty() {
                if let Some(a) = self.active.take() {
                    out.push(Action::Cancel { id: a.id });
                    if a.dwell_until.is_none() {
                        self.tasks.push_front(a.task);
                    }
                }
                for (x, y, yaw) in poses.into_iter().rev() {
                    let dwell = self.p.approach_dwell;
                    self.tasks.push_front(Task::Pose {
                        x,
                        y,
                        yaw,
                        dwell,
                        why: "marker close view",
                        marker: Some(h.id),
                    });
                }
                if self.phase == Phase::Exhausted {
                    self.phase = Phase::Live;
                }
            }
        }

        if self.active.is_some() {
            return out;
        }
        match self.phase {
            Phase::Wait => {
                if live.is_some() {
                    self.started = Some(now);
                    let n = self.p.spin_steps.max(1);
                    for k in 1..=n {
                        let yaw = wrap(robot.2 + std::f64::consts::TAU * k as f64 / n as f64);
                        self.tasks.push_back(Task::Pose {
                            x: robot.0,
                            y: robot.1,
                            yaw,
                            dwell: 0.3,
                            why: "start spin",
                            marker: None,
                        });
                    }
                    out.push(Action::Info("start: spinning once in place".into()));
                    self.phase = Phase::Spin;
                }
            }
            Phase::Spin | Phase::Relocate if self.tasks.is_empty() => {
                match (live, self.reference.is_some()) {
                    (Some(g), true) => {
                        out.push(Action::Localize {
                            points: map_points(g, self.p.localize.occupied, 0.05),
                            robot: (robot.0, robot.1),
                        });
                        self.phase = Phase::Localizing;
                    }
                    _ => {
                        if self.reference.is_none() {
                            out.push(Action::Info(
                                "no room reference: searching on the live map".into(),
                            ));
                        }
                        self.phase = Phase::Live;
                    }
                }
            }
            Phase::Tour if self.tasks.is_empty() => {
                out.push(Action::Info(format!(
                    "tour finished at {:.0} % of the walls seen; searching the live map",
                    100.0 * self.coverage()
                )));
                self.phase = Phase::Live;
            }
            Phase::Live if self.tasks.is_empty() => {
                // one viewpoint at a time on the newest map
                if let Some(g) = live {
                    self.start_plan(now, g.clone(), Vec::new(), Se2::IDENTITY, robot, &mut out);
                    if self.vps.is_empty() {
                        if let Some((x, y)) = nearest_frontier(g, robot, &self.p.plan, &self.failed)
                        {
                            out.push(Action::Info(format!(
                                "all known walls seen; frontier at ({x:.2}, {y:.2})"
                            )));
                            let yaw = (y - robot.1).atan2(x - robot.0);
                            self.tasks.push_back(Task::Pose {
                                x,
                                y,
                                yaw,
                                dwell: 0.0,
                                why: "frontier",
                                marker: None,
                            });
                        } else {
                            out.push(Action::Warn(
                                "search exhausted: every wall seen and no frontier left".into(),
                            ));
                            self.phase = Phase::Exhausted;
                        }
                    } else {
                        self.tasks.truncate(1);
                    }
                }
            }
            _ => {}
        }

        // next task
        while self.active.is_none() {
            let Some(task) = self.tasks.pop_front() else {
                break;
            };
            match task {
                Task::View(k) => {
                    let poses = self.view_poses(k);
                    if poses.is_empty() {
                        out.push(Action::Info(format!(
                            "viewpoint {k}: wall already seen, skipped"
                        )));
                    }
                    for (i, (x, y, yaw)) in poses.into_iter().enumerate().rev() {
                        let why = if i == 0 { "viewpoint" } else { "look" };
                        self.tasks.push_front(Task::Pose {
                            x,
                            y,
                            yaw,
                            dwell: self.p.plan.look_dwell,
                            why,
                            marker: None,
                        });
                    }
                }
                Task::Pose { x, y, yaw, .. } => {
                    let id = self.next_id;
                    self.next_id += 1;
                    let dist = (x - robot.0).hypot(y - robot.1);
                    let turn = wrap(yaw - robot.2).abs() / self.p.plan.turn_rate;
                    let deadline = now
                        + self.p.goal_timeout_base
                        + 1.5 * dist / self.p.goal_timeout_speed.max(0.01)
                        + turn;
                    out.push(Action::Send { id, x, y, yaw });
                    self.active = Some(Active {
                        id,
                        task,
                        deadline,
                        dwell_until: None,
                    });
                }
            }
        }
        out
    }

    /// a pose that cannot be reached: its wall counts as seen (so the live replan does not pick it again),
    /// a frontier is not tried again
    fn give_up(&mut self, task: &Task) {
        let Task::Pose { x, y, yaw, why, .. } = *task else {
            return;
        };
        if why == "frontier" {
            self.failed.push((x, y));
            return;
        }
        if !matches!(why, "viewpoint" | "look") {
            return;
        }
        let Some(c) = &self.ctx else { return };
        let pp = &self.p.plan;
        let (px, py, pyaw) = c.plan_from_map.apply_pose((x, y, yaw));
        let map_from_plan = c.plan_from_map.inverse();
        let lost: Vec<(f64, f64)> = c
            .buckets
            .near(px, py, pp.camera_range)
            .filter(|&j| {
                in_fov(px, py, pyaw, &c.targets[j], pp.half_fov)
                    && visible(&c.grid, px, py, &c.targets[j], pp)
            })
            .map(|j| map_from_plan.apply((c.targets[j].x, c.targets[j].y)))
            .collect();
        for (mx, my) in lost {
            self.seen.mark(mx, my);
        }
    }

    /// map-frame poses for the looks of viewpoint k that still have unseen wall
    fn view_poses(&self, k: usize) -> Vec<(f64, f64, f64)> {
        let Some(c) = &self.ctx else {
            return Vec::new();
        };
        let v = &self.vps[k];
        let map_from_plan = c.plan_from_map.inverse();
        v.looks
            .iter()
            .filter(|(_, ts)| {
                let seen = ts.iter().filter(|&&j| self.target_seen(c, j)).count();
                (seen as f64) < self.p.look_seen_skip * ts.len() as f64
            })
            .map(|(yaw, _)| map_from_plan.apply_pose((v.x, v.y, *yaw)))
            .collect()
    }
}

/// wall targets of g within camera range of p (for the start spin, before there is a plan)
fn wall_targets_near(g: &Grid, p: (f64, f64), pp: &PlanParams) -> Vec<Target> {
    let r = pp.camera_range;
    let (x0, y0) = g.world_to_cell_signed(p.0 - r, p.1 - r);
    let (x1, y1) = g.world_to_cell_signed(p.0 + r, p.1 + r);
    let free = |cx: i64, cy: i64| {
        g.cell_checked(cx, cy)
            .is_some_and(|c| (0..pp.occupied).contains(&g.get(c)))
    };
    let mut out = Vec::new();
    for cy in y0..=y1 {
        for cx in x0..=x1 {
            let Some(c) = g.cell_checked(cx, cy) else {
                continue;
            };
            if g.get(c) < pp.occupied {
                continue;
            }
            let (mut nx, mut ny) = (0.0, 0.0);
            for (dx, dy) in [(1, 0), (-1, 0), (0, 1), (0, -1)] {
                if free(cx + dx, cy + dy) {
                    nx += dx as f64;
                    ny += dy as f64;
                }
            }
            let n = f64::hypot(nx, ny);
            if n > 0.0 {
                let (x, y) = g.cell_to_world(c);
                out.push(Target {
                    x,
                    y,
                    nx: nx / n,
                    ny: ny / n,
                });
            }
        }
    }
    out
}

/// a free spot about `dist` away in the most open direction (live map)
fn open_spot(g: &Grid, robot: (f64, f64, f64), dist: f64, occupied: i8) -> Option<(f64, f64)> {
    let clear = DistanceField::from_grid(g, occupied, true);
    (0..16)
        .filter_map(|k| {
            let a = k as f64 * std::f64::consts::TAU / 16.0;
            let range = g
                .raycast(robot.0, robot.1, a.cos(), a.sin(), 8.0, occupied)
                .map_or(8.0, |h| h.range);
            let d = dist.min(range - 0.6);
            if d < 0.5 {
                return None;
            }
            let (x, y) = (robot.0 + d * a.cos(), robot.1 + d * a.sin());
            (clear.at(x, y) >= 0.35).then_some((range, x, y))
        })
        .max_by(|a, b| a.0.total_cmp(&b.0))
        .map(|(_, x, y)| (x, y))
}

/// close views of a marker: in front of it and either side, on free floor with clearance (live map)
fn approach_poses(live: Option<&Grid>, h: &Hint, p: &SearchParams) -> Vec<(f64, f64, f64)> {
    let clear = live.map(|g| DistanceField::from_grid(g, p.plan.occupied, true));
    [0.0, p.approach_spread, -p.approach_spread]
        .iter()
        .filter_map(|da| {
            let a = h.facing + da;
            let (x, y) = (
                h.x + p.approach_standoff * a.cos(),
                h.y + p.approach_standoff * a.sin(),
            );
            let ok = clear
                .as_ref()
                .is_none_or(|c| c.at(x, y) as f64 >= p.plan.drive_clearance + 0.05);
            ok.then_some((x, y, wrap(a + std::f64::consts::PI)))
        })
        .collect()
}

/// nearest reachable free cell next to unknown space, with a few frontier cells around it
fn nearest_frontier(
    g: &Grid,
    robot: (f64, f64, f64),
    pp: &PlanParams,
    failed: &[(f64, f64)],
) -> Option<(f64, f64)> {
    let clear = DistanceField::from_grid(g, pp.occupied, true);
    let dist = crate::plan::path_dist(g, &clear, &[], (robot.0, robot.1), pp);
    let (w, h) = (g.meta.width as i64, g.meta.height as i64);
    let val = |cx: i64, cy: i64| g.cell_checked(cx, cy).map(|c| g.get(c));
    let is_frontier = |cx: i64, cy: i64| {
        val(cx, cy).is_some_and(|v| (0..pp.occupied).contains(&v))
            && [(1, 0), (-1, 0), (0, 1), (0, -1)]
                .iter()
                .any(|(dx, dy)| val(cx + dx, cy + dy) == Some(-1))
    };
    let mut best: Option<(f64, f64, f64)> = None;
    for cy in 0..h {
        for cx in 0..w {
            if !is_frontier(cx, cy) {
                continue;
            }
            let n = (-2..=2)
                .flat_map(|dy| (-2..=2).map(move |dx| (dx, dy)))
                .filter(|(dx, dy)| is_frontier(cx + dx, cy + dy))
                .count();
            if n < 4 {
                continue;
            }
            // stand back from the frontier on reachable floor: search the reachable cell nearest it
            let r = (0.4 / g.meta.resolution).ceil() as i64;
            let mut stand: Option<(f64, f64, f64)> = None;
            for dy in -r..=r {
                for dx in -r..=r {
                    if let Some(sc) = g.cell_checked(cx + dx, cy + dy) {
                        let d = dist[g.index(sc)];
                        if d.is_finite()
                            && clear.get(sc) as f64 >= pp.drive_clearance
                            && stand.is_none_or(|s| d < s.0)
                        {
                            let (sx, sy) = g.cell_to_world(sc);
                            stand = Some((d, sx, sy));
                        }
                    }
                }
            }
            if let Some(s) = stand
                && (s.1 - robot.0).hypot(s.2 - robot.1) > 0.5
                && failed.iter().all(|f| (f.0 - s.1).hypot(f.1 - s.2) > 1.0)
                && best.is_none_or(|b| s.0 < b.0)
            {
                best = Some(s);
            }
        }
    }
    best.map(|b| (b.1, b.2))
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::room::{RoomModel, mask};

    /// drive the policy against the drawing room with perfect goals: it must localize, tour and finish
    #[test]
    fn tour_runs_to_the_end() {
        let room = RoomModel::drawing();
        let g = room.grid(0.05);
        let blocked = mask(&g, &room.keepout);
        let start = (17.0, 6.0, 2.0);
        let room_from_map = Se2::new(start.0, start.1, start.2);
        let map_from_room = room_from_map.inverse();
        // the live map: the room itself seen from the map frame (identity is fine for the policy, the
        // matcher is tested on its own), here simply the room grid shifted into the map frame by translation
        let mut s = Search::new(SearchParams::default(), Some((g.clone(), blocked)));
        let mut robot = (0.0, 0.0, 0.0);
        let mut t = 0.0;
        let mut pending: Option<u64> = None;
        let mut sent = 0;
        let mut localized = false;
        for _ in 0..2000 {
            t += 0.5;
            let res = pending.take().map(|id| (id, true));
            let acts = s.tick(t, Some(robot), Some(&g), res, &[], false);
            for a in acts {
                match a {
                    Action::Send { id, x, y, yaw } => {
                        robot = (x, y, yaw);
                        pending = Some(id);
                        sent += 1;
                    }
                    Action::Localize { .. } => {
                        let m = Match {
                            tf: room_from_map,
                            score: 0.9,
                            runner_up: None,
                            ambiguous: false,
                        };
                        let more = s.localized(t, Some(m), robot, Some(&g));
                        assert!(
                            more.iter()
                                .any(|a| matches!(a, Action::Info(m) if m.starts_with("plan:")))
                        );
                        localized = true;
                    }
                    _ => {}
                }
            }
            s.observe(robot, 0.0, Some(&g));
            if s.phase() == Phase::Live {
                break;
            }
        }
        assert!(localized);
        assert_eq!(s.phase(), Phase::Live);
        assert!(s.coverage() > 0.9, "coverage {:.2}", s.coverage());
        assert!(sent > 10);
        let _ = map_from_room;
    }

    #[test]
    fn marker_hint_interrupts_and_is_dropped_when_confirmed() {
        let room = RoomModel::drawing();
        let g = room.grid(0.05);
        let blocked = mask(&g, &room.keepout);
        let mut s = Search::new(SearchParams::default(), Some((g.clone(), blocked)));
        let robot = (17.0, 6.0, 0.0);
        s.phase = Phase::Live;
        s.tasks.push_back(Task::Pose {
            x: 17.5,
            y: 2.0,
            yaw: 0.0,
            dwell: 0.0,
            why: "test",
            marker: None,
        });
        let a = s.tick(1.0, Some(robot), Some(&g), None, &[], false);
        let Action::Send { id: first, .. } = a
            .iter()
            .find(|a| matches!(a, Action::Send { .. }))
            .unwrap()
            .clone()
        else {
            panic!()
        };
        let hint = Hint {
            id: 7,
            x: 18.88,
            y: 6.0,
            facing: std::f64::consts::PI,
        };
        let a = s.tick(2.0, Some(robot), Some(&g), None, &[hint], false);
        assert!(a.contains(&Action::Cancel { id: first }));
        assert!(
            matches!(a.iter().find(|a| matches!(a, Action::Send { .. })), Some(Action::Send { x, .. }) if (*x - 17.88).abs() < 0.01)
        );
        // confirmed: the hint disappears, the close views are dropped and the old goal comes back
        let a = s.tick(3.0, Some(robot), Some(&g), None, &[], false);
        assert!(
            matches!(a.iter().find(|a| matches!(a, Action::Send { .. })), Some(Action::Send { x, y, .. }) if (*x - 17.5).abs() < 1e-9 && (*y - 2.0).abs() < 1e-9)
        );
    }
}
