//! Explorer decision logic without ROS: the explorer node and the simulator both drive this.
//! Time is passed in as seconds on any monotonic clock, nothing here reads the wall clock.

use tb4_core::grid::Cell;
use tb4_core::{DistanceField, Grid, Pose2};

use crate::approach::{self, Approach, ApproachParams, MarkerHint, Viewpoint};
use crate::regions::{QuadTree, Region, Work};
use crate::{Coverage, CoverageParams, ExploreParams, Frontier, View, find_frontiers, select_goal_with_heading};

/// a lookahead pick still counts when a frontier this close to it is open when its goal succeeds (m)
const CHAIN_RADIUS: f64 = 1.0;
/// rad: a view looking at a visited view's patch from further round than this is a different side
const VISITED_SIDE: f64 = 1.0;
/// bumps that give up a frontier goal (and ban it)
const FRONTIER_BUMPS: u32 = 2;
/// s an approach with every viewpoint done waits (the robot at its last view) before it is given up
const APPROACH_DWELL: f64 = 4.0;
const DWELL_GIVE_UP: &str = "all viewpoints done, still not confirmed";
/// m round a reached view's target: wall cells still unseen there are not targeted again
const RETIRE_RADIUS: f64 = 0.45;
/// s a turn in place may take (a full turn at the 0.26 rad/s floor is 24 s; look turns are at most half that)
const TURN_TIMEOUT: f64 = 15.0;
/// s a sent goal may wait for the navigator's accept reply; then it is dropped and a goal sent again. The goal timers
/// only run once a goal is accepted, so a lost reply (live 20261210_214110: "accept failed: RCL_RET_TIMEOUT" on the
/// first goal) left the robot standing for the whole run
const ACCEPT_TIMEOUT: f64 = 5.0;
/// s without a robot pose that counts as a gap rather than a slow tick
const POSE_GAP: f64 = 1.0;
/// m and count: at most LOOK_TURNS look turns within LOOK_SPOT of a spot (a view sees ~0.6 m of a 1.6 m wall piece
/// at 0.6 m; the second turn takes the rest instead of driving to the next viewpoint)
const LOOK_SPOT: f64 = 0.75;
const LOOK_TURNS: usize = 2;
/// m between trail points, and how near (m) and how long ago (s) a trail point must be for trail_skip_size
const TRAIL_STEP: f64 = 0.5;
const TRAIL_RADIUS: f64 = 1.5;
const TRAIL_AGE: f64 = 10.0;
/// rad: a mid-drive switch to a farther frontier is fine when it lies this close to the bearing of the current goal
const SAME_WAY: f64 = 0.5;
/// s: longest hold at a reached view for a frame the marker mapper keeps (see `await_still`)
const VIEW_HOLD: f64 = 1.5;

#[derive(Debug, Clone)]
pub struct ExplorerParams {
    /// s of approach-on-sight time allowed for the whole mission (0 = no cap). Once spent, no new
    /// approach goals start; frontier exploration carries on. Stops decoy markers eating the run.
    pub approach_budget: f64,
    /// s, a goal running longer than this is cancelled and blacklisted
    pub goal_timeout: f64,
    /// s more per m of straight distance to the goal when it was sent (the navigator does the same); 0 = off
    pub timeout_per_m: f64,
    /// s an approach viewpoint (1-2 m away) may take before it is given up as failed, under goal_timeout; 0 = off.
    /// Live 20261210_212807: single approach views took 44 s and 60 s, the robot held near the start for 3 min
    pub approach_view_timeout: f64,
    /// s without progress (progress_epsilon of movement or a 0.3 rad turn) before a goal is given up
    pub progress_timeout: f64,
    pub progress_epsilon: f64,
    /// s without getting `closing_epsilon` closer to the goal (best distance so far) before it is given
    /// up; 0 = off. Wiggling in front of a gap the robot cannot pass counts as movement, not as closing
    /// in (live 2026-11-25: three goals behind a half wall ran into the 60 s timeout)
    pub closing_timeout: f64,
    pub closing_epsilon: f64,
    /// s to wait after a failed or cancelled goal; a success chains on at once
    pub retry_delay: f64,
    pub blacklist_duration: f64,
    /// s, cap for a spot that keeps failing: its ban doubles with every failure up to this
    pub blacklist_max_duration: f64,
    /// m and s: a goal the navigator aborts (no path, goal blocked) bans every frontier and view goal
    /// this close for this long. One spot was not enough: behind glass the next frontier sat right
    /// beside the aborted one (live 2026-11-25, five goals outside the glass); 0 = off
    pub abort_ban_radius: f64,
    pub abort_ban_duration: f64,
    /// m, cap of the abort ban radius: an abort within 2 radii of active zones gets radius x (1 + their
    /// number), so a run of aborts in one area (outside the glass) covers it instead of leaving gaps
    pub abort_ban_max_radius: f64,
    /// s a single abort bans its 1 m zone (no other abort nearby). Short: a lone abort is often a false positive
    /// that would block a good frontier or marker for the whole run. Clustered aborts keep abort_ban_duration.
    pub abort_single_duration: f64,
    /// camera-view goals closer than this (m) are skipped unless the wall has many unseen cells: each short view
    /// costs a turn and a short drive (live logs: 97 of 250 view goals were under 0.5 m, the move-rotate-move pattern)
    pub view_min_distance: f64,
    pub view_min_cells: usize,
    /// costmap value: an aborted goal bans the region it reaches through cells below this, when that
    /// region does not reach the robot (behind glass or a gap the robot cannot pass), like fog;
    /// 0 = circles only. 95 on the team7 costmap = about 0.26 m clear of obstacles
    pub ban_region_cost: i8,
    /// cells, at most this many are banned per region
    pub ban_region_max_cells: usize,
    pub turn_weight: f64,
    /// s, exploration pauses when the costmap is older than this
    pub costmap_timeout: f64,
    pub explore: ExploreParams,
    /// after frontiers: go look at walls the camera has not seen, markers can be on any of them
    pub coverage: Option<CoverageParams>,
    /// take a camera view during frontier exploration if it is this close (m), 0 = only after frontiers
    pub view_detour: f64,
    /// a detour view needs at least this many unseen wall cells (tiny pieces pulled the robot about); floor views are
    /// never detours, they wait for the frontiers to finish
    pub view_detour_min_cells: usize,
    /// during mapping, an unseen wall with this many cells beats the next frontier when it is nearer: lidar maps a
    /// room's far half from across it, no frontier ever leads there and its walls wait for the end of mapping (real
    /// run 12-11 182039: the east half never visited in 394 s, the robot went to 0.6-1 m frontiers 7-8 m away).
    /// 0 = off
    pub view_over_frontier_cells: usize,
    /// m, and such a big wall at most this far off (straight line): at 7.9 m it took the robot back across the
    /// arena away from the frontier it was working on (real run 12-11 191412, 127 s); 0 = no cap
    pub view_over_frontier_max: f64,
    /// m: work (unseen wall views, frontiers) in a quadtree square this wide or less makes one place, and the robot
    /// stays with a place until region_done of its work is left (`regions`). Live 141551 flipped 4 m between two
    /// walls for 100 s and went to 3 frontiers in 373 s. 0 = off
    pub region_join: f64,
    /// share of a place's work at the pick below which the next place is chosen
    pub region_done: f64,
    /// m, wall views this close make one section (0 = off)
    pub view_region_radius: f64,
    /// a section with this many unseen wall cells counts as big and near even when each piece is small
    pub view_region_cells: usize,
    /// look-round turns within LOOK_SPOT of one spot (was 2: two at nearly every stop, ~7 a minute in run 191412)
    pub look_turns_per_spot: usize,
    /// 120 deg turns on the spot before the first goal: the camera sees all round once, the first plan knows it
    pub start_turns: u32,
    /// perimeter-first wall views (from mapping_algo_sj's wall survey): a wall view costs this many m per m of arc it
    /// lies behind the robot in one sweep direction round the room, so the views are taken in order round the walls
    /// instead of nearest first. The direction is set by the first wall view picked. 0 = off (nearest first)
    pub perimeter_weight: f64,
    /// m: a frontier smaller than this whose goal is within TRAIL_RADIUS of where the robot was TRAIL_AGE s or more
    /// ago is skipped: the lidar has looked at it from close by and it stayed open, so it is glass or a dark
    /// surface, not a way on (live 20261209_181052: sent 23.5 m back for a 1.2 m frontier it had driven past). 0 = off
    pub trail_skip_size: f64,
    /// a frontier of any size the robot passed that way (TRAIL_RADIUS, TRAIL_AGE) and that stayed open waits until
    /// nothing else is left, camera views included: going back cannot close it either (live 20261210_205355: sent
    /// 22.6 m and 26 m back across the map to frontiers it had driven by, before any camera view)
    pub trail_defer: bool,
    /// before driving to the next goal, turn on the spot toward what the camera has not seen yet when a turn alone shows
    /// at least this score (Coverage::look_turn: an unseen wall hit 6 a ray, unswept floor 1 per 0.2 m); at most LOOK_TURNS per spot (LOOK_SPOT
    /// m). 0 = off. Live 20261209: walls and floor in reach of a simple turn were driven away from unseen
    pub look_turn_min: usize,
    /// while mapping, a look turn may add at most this much turning (rad) to the turn toward the next frontier goal:
    /// a glance at a corner on the way, not a stop to look round (live 20261210_162834: 63 s of look turns). Large = any
    pub look_turn_max_extra: f64,
    /// in-place turns (120 deg each) when nothing is left to explore, so SLAM gets new keyframes
    pub look_around_turns: u32,
    /// s from the first decision before a "nothing to explore" turn: the map is still empty for a moment at the
    /// start, SLAM has no pose yet, and the turn cost 5 s for nothing (real run 12-11 205026: turned at 4.1 s,
    /// pose came at 5 s, frontiers right after); 0 = turn at once
    pub spin_grace: f64,
    /// s from the first decision after which unseen walls come before frontiers (see tour_time); 0 = off
    pub coverage_after: f64,
    /// m: after coverage_after a frontier this wide still comes before the tour; 0 = off
    pub tour_frontier_size: f64,
    /// unseen floor joins the tour: one planned route over box faces and floor (024254: south-west half waited)
    pub tour_with_floor: bool,
    /// s a planned tour is followed in its order before it is planned again; 0 = plan after every stop
    pub tour_replan: f64,
    /// wall views under this many unseen cells wait until no bigger one is left; 0 = all toured together
    pub tour_min_cells: usize,
    /// m: a new plan's first stop replaces the last plan's next one only when this much nearer; 0 = off
    pub tour_keep: f64,
    /// m: pick the next wall view by unseen cells within this radius per metre of path (+ turns, + tour_gain_cost)
    /// instead of the shortest round: 100+ views in one round always began with the slivers next to the robot and
    /// never reached the big unseen east wall (real 12-11 224112). 0 = shortest round
    pub tour_gain_radius: f64,
    /// m added to each stop's cost, so a near sliver does not win on a tiny path alone
    pub tour_gain_cost: f64,
    /// with tour_gain_radius: floor views join the pick at this weight a cell, so a big unseen floor area is not left
    /// until every wall sliver is done (real 12-11 235029: the south-east half never entered). 0 = walls first
    pub tour_floor_weight: f64,
    /// a frontier goal this close whose frontier has started to disappear is replaced by the next
    /// one, so the robot does not stop at it. With the frontier still open the goal is finished:
    /// switching then made two goals swap for 8 min in the sim studio.
    pub preempt_distance: f64,
    /// s a goal switched away from cannot be picked again
    pub switch_cooldown: f64,
    /// rad: a goal switched to while driving must lie within this of the robot's heading; with none, the current
    /// goal is finished and the next one picked from there. PI = off. Live 20261203_192924: switches flipped
    /// between frontiers 10 m apart on opposite sides (132-148 s), turning the robot round mid-drive each time.
    pub switch_max_turn: f64,
    /// m: a goal switched to while driving may be at most this much further (free-space path) than the robot is
    /// from the current goal, or lie within CHAIN_RADIUS of it; a farther frontier is picked only once the
    /// current goal is reached. Negative = off. Live 20261203_195150: after "its frontier is explored" the
    /// robot flipped between the ends of the map, 17-23 m each way ((-0.9, 1.5) -> (9.6, 15.7) -> (1.0, 16.8)
    /// -> (10.1, 0.0) -> (9.6, 15.7) -> (0.5, 17.1)), undoing each drive
    pub switch_max_extra: f64,
    /// approach on sight: markers the mapper holds but has not confirmed get close views from a few
    /// angles, before frontiers and camera views. None = off
    pub approach: Option<ApproachParams>,
    /// when no goal can be picked, try once more ignoring the bans on spots that failed only once
    /// and the recent switches (bans on spots with two or more failures still hold). Only changes
    /// the no-goal case, before the explorer waits for the map
    pub idle_fallback: bool,
    /// after mapping, with no frontier, view or turn left: patrol the wall cells seen from the fewest
    /// directions (ArUco hunt), each from marker reading distance, instead of waiting for the map
    pub patrol: bool,
    /// s a patrolled wall cell is not picked again, so the robot sweeps the room
    pub patrol_cooldown: f64,
    /// once an active frontier goal is half way there (distance below half the distance it was sent
    /// from), the next frontier goal is picked now and sent at once when this one succeeds, if it is
    /// still a frontier and not banned
    pub lookahead: bool,
}

impl Default for ExplorerParams {
    /// the explorer node's parameter defaults
    fn default() -> Self {
        Self {
            goal_timeout: 60.0,
            timeout_per_m: 0.0,
            approach_view_timeout: 0.0,
            progress_timeout: 15.0,
            progress_epsilon: 0.1,
            closing_timeout: 30.0,
            closing_epsilon: 0.25,
            retry_delay: 5.0,
            approach_budget: 0.0,
            blacklist_duration: 45.0,
            blacklist_max_duration: 300.0,
            abort_ban_radius: 2.0,
            abort_ban_duration: 120.0,
            abort_ban_max_radius: 6.0,
            abort_single_duration: 60.0,
            view_min_distance: 0.5,
            view_min_cells: 12,
            ban_region_cost: 0,
            ban_region_max_cells: 40_000,
            turn_weight: 0.5,
            costmap_timeout: 5.0,
            explore: ExploreParams {
                free_threshold: 50,
                min_frontier_cells: 8,
                size_weight: 1.0,
                distance_weight: 1.0,
                blacklist_radius: 0.5,
                min_goal_distance: 0.3,
                goal_standoff: 0.25,
                traversable_threshold: 99,
                frontier_segment_length: 1.2,
                min_unknown_area: 1.0,
                goal_max_unknown: 0.15,
                revisit_radius: 0.0,
                revisit_penalty: 0.0,
                min_free_fraction: 0.5,
                gain_weight: 0.0,
                gain_radius: 2.0,
                near_bonus: 0.0,
                near_radius: 2.5,
                clearance: 0.0,
            },
            coverage: Some({
                let mut c = CoverageParams::default();
                (c.half_fov, c.range, c.standoff, c.max_cluster_cells) = (0.52, 2.5, 1.6, 32);
                c
            }),
            view_detour: 0.0,
            view_detour_min_cells: 0,
            view_over_frontier_cells: 0,
            view_over_frontier_max: 0.0,
            region_join: 0.0,
            region_done: 0.2,
            view_region_radius: 0.0,
            view_region_cells: 0,
            look_turns_per_spot: LOOK_TURNS,
            start_turns: 0,
            perimeter_weight: 0.0,
            trail_skip_size: 0.0,
            trail_defer: false,
            look_turn_min: 0,
            look_turn_max_extra: std::f64::consts::TAU,
            look_around_turns: 3,
            spin_grace: 0.0,
            coverage_after: 0.0,
            tour_frontier_size: 0.0,
            tour_with_floor: false,
            tour_replan: 0.0,
            tour_min_cells: 0,
            tour_keep: 0.0,
            tour_gain_radius: 0.0,
            tour_gain_cost: 2.0,
            tour_floor_weight: 0.0,
            preempt_distance: 0.5,
            switch_cooldown: 20.0,
            switch_max_turn: std::f64::consts::PI,
            switch_max_extra: -1.0,
            approach: Some(ApproachParams::default()),
            idle_fallback: false,
            patrol: false,
            patrol_cooldown: 60.0,
            lookahead: false,
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GoalKind {
    Frontier,
    /// camera view of a wall piece the camera has not seen
    View,
    /// in-place look-around turn
    Turn,
    /// close view of a marker that is not confirmed yet
    Approach,
}

/// terminal state of a navigation goal; everything that is neither success nor cancel counts as aborted
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum NavStatus {
    Succeeded,
    Canceled,
    Aborted,
}

#[derive(Clone, Copy, PartialEq, Debug)]
pub struct GoalRequest {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    /// no final heading: the navigator may finish facing any way
    pub xy_only: bool,
    pub kind: GoalKind,
    /// replaces the active frontier goal without a cancel (the navigator aborts the old one)
    pub preempts: bool,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum CancelReason {
    MissionDone,
    CostmapStale,
    Timeout,
    NoProgress,
    WallSeen,
    /// the marker of an approach goal got confirmed
    MarkerConfirmed,
}

#[derive(Clone, PartialEq, Debug)]
pub enum Action {
    SendGoal(GoalRequest),
    /// cancel the active goal; its terminal result still has to come back through `TickInput::result`
    Cancel(CancelReason),
    Info(String),
    Warn(String),
}

/// what the explorer sees at one tick
pub struct TickInput<'a> {
    /// grid frontiers are searched in (team7 mode: the SLAM map)
    pub costmap: Option<&'a Grid>,
    /// when `costmap` was last received (s)
    pub costmap_stamp: f64,
    /// grid the camera coverage works on
    pub map: Option<&'a Grid>,
    /// robot in the map frame, or why there is none
    pub robot: Result<Pose2, String>,
    /// latest terminal result from the navigator: (goal, status)
    pub result: Option<((f64, f64), NavStatus)>,
    /// mission finished: cancel and stop
    pub done: bool,
    /// markers seen but not confirmed (empty when none, or approach is off)
    pub markers: &'a [MarkerHint],
}

#[derive(Debug, Clone, Default, PartialEq)]
pub struct ExplorerStats {
    pub sent: u64,
    pub sent_frontier: u64,
    pub sent_view: u64,
    pub sent_turn: u64,
    pub sent_approach: u64,
    /// approach goals cancelled because their marker got confirmed
    pub approach_confirmed: u64,
    /// markers given up (timeout, failed viewpoints, all viewpoints done)
    pub approach_given_up: u64,
    /// frontier goals replaced by a new goal without stopping
    pub switched: u64,
    /// goals sent straight from the lookahead pick when the goal before them succeeded
    pub lookahead_chained: u64,
    pub succeeded: u64,
    /// results of the active goal that came back cancelled
    pub canceled: u64,
    pub aborted: u64,
    pub cancel_timeout: u64,
    pub cancel_no_progress: u64,
    pub cancel_wall_seen: u64,
    pub cancel_other: u64,
}

#[derive(Debug, Clone)]
struct Active {
    goal: (f64, f64),
    kind: GoalKind,
    /// ticks in a row without a frontier at this goal (frontier goals)
    frontier_missing: u32,
    /// camera view goal: wall point it looks at
    view_target: Option<(f64, f64)>,
    /// approach goal: the marker's serial and the viewpoint slot
    approach: Option<(u64, usize)>,
    /// new bumper marks while this goal was active
    bumps: u32,
    /// the navigator accepted it (cancel is possible from then on)
    accepted: bool,
    started: f64,
    /// distance to the goal when it was sent (lookahead point: below half of it)
    start_dist: f64,
    /// x, y, yaw where progress was last seen
    progress_pose: (f64, f64, f64),
    last_progress: f64,
    /// best distance to the goal so far and when it last improved by closing_epsilon
    closest: f64,
    last_closer: f64,
    cancelling: bool,
    /// cancelled for a reason that is not a failure (its wall got seen on the way)
    cancel_ok: bool,
}

/// active goal as seen from outside
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ActiveGoal {
    pub goal: (f64, f64),
    pub kind: GoalKind,
    pub view_target: Option<(f64, f64)>,
    pub accepted: bool,
    pub cancelling: bool,
    pub started: f64,
}

/// one quadtree place with work: its square and cells of work; `held` is the one the robot works in
#[derive(Debug, Clone, Copy)]
pub struct Place {
    pub min: (f64, f64),
    pub side: f64,
    pub mass: f64,
    pub held: bool,
}

pub struct ExplorerPolicy {
    p: ExplorerParams,
    /// bumper marks from the navigator (glass, low obstacles the lidar misses): walls in every grid the
    /// explorer reads, so frontiers and views behind them are not chased again
    marks: Vec<(f64, f64)>,
    coverage: Coverage,
    /// targets of view goals reached, with the direction the view looked at them (rad): a view of the same patch
    /// from the same side is not sent again
    visited_views: Vec<((f64, f64), f64)>,
    /// wall cells sent on a patrol goal, with the time their cooldown ends
    patrolled: Vec<((f64, f64), f64)>,
    /// goals that were reached (for the revisit penalty)
    reached: Vec<(f64, f64)>,
    /// where the robot has been: a point every TRAIL_STEP m, with the time
    trail: Vec<(f64, f64, f64)>,
    /// spots a look turn was made from
    look_spots: Vec<(f64, f64)>,
    /// time of the last tick with a robot pose, and whether its loss was reported
    pose_at: Option<f64>,
    pose_lost: bool,
    /// approach-on-sight seconds spent this mission (see ExplorerParams::approach_budget)
    approach_spent: f64,
    last_tick: Option<f64>,
    active: Option<Active>,
    /// banned goals with the time the ban ends
    blacklist: Vec<((f64, f64), f64)>,
    /// areas around goals the navigator aborted, with the time the ban ends
    zones: Vec<((f64, f64), f64, f64)>,
    /// why the navigator aborted the last goal (set_abort_cause)
    abort_cause: Option<String>,
    /// cut-off regions behind aborted goals: cells (costmap index space at `region_res`) and ban end
    regions: Vec<(std::collections::HashSet<(i64, i64)>, f64)>,
    region_res: f64,
    /// failures per spot over the run, so a spot that keeps failing is banned longer
    strikes: Vec<((f64, f64), u32)>,
    /// goals switched away from, with the time
    recent: Vec<((f64, f64), f64)>,
    next_goal_after: f64,
    /// a view was reached while the camera turned too fast to read (coverage max_turn_rate / exposure):
    /// hold until a coverage update with a usable frame, at most VIEW_HOLD s
    await_still: bool,
    still_frame: bool,
    costmap_stale: bool,
    finished_exploring: bool,
    /// look-around turns left before waiting for the map (reset when a real goal is found)
    spins_left: u32,
    /// time of the first decision (spin_grace)
    first_decide: Option<f64>,
    /// the planned tour: wall targets in order, and when it was planned
    tour_plan: Vec<(f64, f64)>,
    tour_planned_at: f64,
    /// the place being worked on: its centre and its work when picked (`ExplorerParams::region_join`)
    region: Option<((f64, f64), f64)>,
    /// goals the robot drove toward without getting closer, the rest of the run: no frontier or view this close
    unreachable: Vec<((f64, f64), f64)>,
    /// places with work for the display, the held one marked
    places: Vec<Place>,
    /// start_turns still to do
    start_left: u32,
    frontiers: Vec<Frontier>,
    views: Vec<View>,
    viz_seq: u64,
    stats: ExplorerStats,
    /// markers seen but not confirmed, and the ones given up
    approaches: Vec<Approach>,
    /// approach serials with every viewpoint done, and when that was first seen: given up only APPROACH_DWELL later
    approach_done_at: Vec<(u64, f64)>,
    next_serial: u64,
    /// lookahead: the next frontier goal picked while the active one runs, with its heading
    pending_next: Option<((f64, f64), f64)>,
    /// perimeter_weight: +1 counterclockwise / -1 clockwise round the room, set by the first wall view picked
    sweep: Option<f64>,
    blocked_logged: std::cell::Cell<usize>,
    frontier_audit: std::cell::Cell<usize>,
}

impl ExplorerPolicy {
    pub fn new(p: ExplorerParams, now: f64) -> Self {
        Self {
            marks: Vec::new(),
            coverage: Coverage::new(),
            visited_views: Vec::new(),
            sweep: None,
            patrolled: Vec::new(),
            reached: Vec::new(),
            trail: Vec::new(),
            look_spots: Vec::new(),
            pose_at: None,
            pose_lost: false,
            approach_spent: 0.0,
            last_tick: None,
            active: None,
            blacklist: Vec::new(),
            strikes: Vec::new(),
            zones: Vec::new(),
            abort_cause: None,
            regions: Vec::new(),
            region_res: 0.0,
            recent: Vec::new(),
            next_goal_after: now,
            await_still: false,
            still_frame: false,
            costmap_stale: false,
            finished_exploring: false,
            spins_left: p.look_around_turns,
            first_decide: None,
            tour_plan: Vec::new(),
            tour_planned_at: f64::NEG_INFINITY,
            region: None,
            unreachable: Vec::new(),
            places: Vec::new(),
            start_left: p.start_turns,
            frontiers: Vec::new(),
            views: Vec::new(),
            viz_seq: 0,
            stats: ExplorerStats::default(),
            approaches: Vec::new(),
            approach_done_at: Vec::new(),
            next_serial: 0,
            pending_next: None,
            blocked_logged: std::cell::Cell::new(0),
            frontier_audit: std::cell::Cell::new(0),
            p,
        }
    }

    /// markers the approach tracks: (position, given up)
    pub fn approach_markers(&self, now: f64) -> impl Iterator<Item = ((f64, f64), bool)> + '_ {
        self.approaches.iter().map(move |a| (a.pos, now < a.ignore_until))
    }

    /// camera reading distance for the coverage (the node scales it with the camera image width)
    /// camera reading distance for the coverage; with `standoff_ratio` > 0 the view points move with
    /// it (standoff = ratio x range), so a bigger preview also stands further back and sees more wall
    pub fn set_camera_range(&mut self, range: f64, standoff_ratio: f64) {
        if let Some(c) = self.p.coverage.as_mut() {
            c.range = range;
            if standoff_ratio > 0.0 {
                c.standoff = standoff_ratio * range;
            }
        }
    }

    /// the camera image's half field of view (rad, from camera_info), for the near-wall readability rule
    /// (CoverageParams::image_half_fov); kept off when the marker half width is 0
    pub fn set_image_half_fov(&mut self, half: f64) {
        if let Some(c) = self.p.coverage.as_mut().filter(|c| c.marker_half_width > 0.0) {
            c.image_half_fov = half;
        }
    }

    pub fn params(&self) -> &ExplorerParams {
        &self.p
    }

    pub fn stats(&self) -> &ExplorerStats {
        &self.stats
    }

    pub fn coverage(&self) -> &Coverage {
        &self.coverage
    }

    /// frontiers and camera views of the last tick that got that far, and a counter that changes with them
    /// quadtree places with work, for the display (empty when region_join is 0)
    pub fn places(&self) -> &[Place] {
        &self.places
    }

    pub fn viz(&self) -> (&[Frontier], &[View], u64) {
        (&self.frontiers, &self.views, self.viz_seq)
    }

    /// outline of the floor the camera reads from `pose` now (Coverage::reading_area); empty with the camera
    /// coverage off
    pub fn camera_area(&self, m: &Grid, pose: Pose2) -> Vec<(f64, f64)> {
        self.params().coverage.as_ref().map_or_else(Vec::new, |p| Coverage::reading_area(m, (pose.x, pose.y, pose.yaw), p))
    }

    /// the explorer's orange dots: unseen free floor (camera fog over free map cells) on a `spacing` m lattice.
    /// Display only: view goals go to unseen walls (Coverage::views)
    pub fn unseen_floor_dots(&self, m: &Grid, spacing: f64, occupied_threshold: i8) -> Vec<(f64, f64)> {
        let step = ((spacing / m.meta.resolution).round() as usize).max(1);
        let mut pts = Vec::new();
        for y in (0..m.meta.height).step_by(step) {
            for x in (0..m.meta.width).step_by(step) {
                let c = tb4_core::Cell { x, y };
                if m.get(c) < occupied_threshold && self.coverage().fog_at(m, c, occupied_threshold) == 100 {
                    pts.push(m.cell_to_world(c));
                }
            }
        }
        pts
    }

    /// why the navigator aborted the goal that just finished (NavigateToPose result error_msg,
    /// tb4_planning::failure_cause); read by the next tick
    pub fn set_abort_cause(&mut self, cause: Option<String>) {
        self.abort_cause = cause;
    }

    /// the goal picked during the current goal (lookahead), sent as soon as the current one finishes
    pub fn next_goal(&self) -> Option<(f64, f64)> {
        self.pending_next.map(|(g, _)| g)
    }

    /// Bans a failed goal. Three goals failing in turn outlasted a fixed 45 s ban and cycled
    /// to the end of the 183647 replay, so each new failure at the same spot doubles the ban.
    fn ban(&mut self, goal: (f64, f64), now: f64) {
        let r = self.p.explore.blacklist_radius;
        let n = match self.strikes.iter_mut().find(|(g, _)| dist(*g, goal) < r) {
            Some((_, n)) => {
                *n += 1;
                *n
            }
            None => {
                self.strikes.push((goal, 1));
                1
            }
        };
        let cap = self.p.blacklist_max_duration.max(self.p.blacklist_duration);
        let secs = (self.p.blacklist_duration * 2f64.powi(n as i32 - 1)).min(cap);
        self.blacklist.push((goal, now + secs));
    }

    /// areas no goal is sent to now: (centre, radius m, true = navigator abort zone, false = failed spot)
    pub fn banned(&self) -> Vec<((f64, f64), f64, bool)> {
        let spot = self.p.explore.blacklist_radius;
        self.zones
            .iter()
            .map(|(c, r, _)| (*c, *r, true))
            .chain(self.blacklist.iter().map(|(c, _)| (*c, spot, false)))
            .collect()
    }

    /// centres of the cells in the banned regions (world xy)
    /// banned areas as a 0..100 grid over `m`: abort zones 100, failed spots 60, cut-off region cells 100
    /// (what the explorer node publishes on /team7/banned_grid and the sim viewer tints)
    pub fn banned_grid(&self, m: &Grid) -> Grid {
        let mut g = Grid::new(m.meta, vec![0; m.data.len()]);
        let res = m.meta.resolution;
        for ((cx, cy), r, zone) in self.banned() {
            let v = if zone { 100 } else { 60 };
            let k = (r / res).ceil() as i64;
            let Some(c) = m.world_to_cell(cx, cy) else { continue };
            for dy in -k..=k {
                for dx in -k..=k {
                    if (dx * dx + dy * dy) as f64 * res * res <= r * r
                        && let Some(n) = g.cell_checked(c.x as i64 + dx, c.y as i64 + dy)
                        && g.get(n) < v
                    {
                        g.set(n, v);
                    }
                }
            }
        }
        for (x, y) in self.banned_cells() {
            if let Some(c) = g.world_to_cell(x, y) {
                g.set(c, 100);
            }
        }
        g
    }

    pub fn banned_cells(&self) -> Vec<(f64, f64)> {
        let r = self.region_res;
        self.regions
            .iter()
            .flat_map(|(cells, _)| cells.iter().map(move |(x, y)| ((*x as f64 + 0.5) * r, (*y as f64 + 0.5) * r)))
            .collect()
    }

    fn in_region(&self, pt: (f64, f64)) -> bool {
        self.region_res > 0.0 && {
            let k = ((pt.0 / self.region_res).floor() as i64, (pt.1 / self.region_res).floor() as i64);
            self.regions.iter().any(|(cells, _)| cells.contains(&k))
        }
    }

    pub fn blacklist(&self) -> impl Iterator<Item = (f64, f64)> + '_ {
        self.blacklist.iter().map(|(g, _)| *g)
    }

    pub fn active(&self) -> Option<ActiveGoal> {
        self.active.as_ref().map(|a| ActiveGoal {
            goal: a.goal,
            kind: a.kind,
            view_target: a.view_target,
            accepted: a.accepted,
            cancelling: a.cancelling,
            started: a.started,
        })
    }

    /// mark wall cells the camera sees from `pose` (x, y, yaw) while turning at `turn_rate` rad/s (motion
    /// blur, `CoverageParams::exposure`); the node calls this at 5 Hz
    pub fn update_coverage(&mut self, map: &Grid, pose: (f64, f64, f64), turn_rate: f64) {
        // the camera does not see through what the bumper found (and the marks count as wall to look at)
        let marked = (!self.marks.is_empty()).then(|| self.with_marks(map));
        let map = marked.as_ref().unwrap_or(map);
        if let Some(cp) = self.p.coverage.as_ref() {
            if Coverage::blur_depth(turn_rate, cp) > 0.0 {
                self.still_frame = true;
            }
            self.coverage.update_turning(map, pose, turn_rate, cp);
        }
    }

    /// the navigator accepted the goal sent for `goal`
    pub fn goal_accepted(&mut self, goal: (f64, f64)) {
        if let Some(a) = self.active.as_mut().filter(|a| a.goal == goal) {
            a.accepted = true;
        }
    }

    /// sending the last goal failed outright: forget it and wait retry_delay
    pub fn goal_send_failed(&mut self, now: f64) {
        self.active = None;
        self.pending_next = None;
        self.next_goal_after = now + self.p.retry_delay;
    }

    pub fn tick(&mut self, now: f64, input: TickInput) -> Vec<Action> {
        let mut out = Vec::new();
        if self.marks.is_empty() {
            self.tick_inner(now, input, &mut out);
        } else {
            let cm = input.costmap.map(|g| self.with_marks(g));
            let m = input.map.map(|g| self.with_marks(g));
            self.tick_inner(now, TickInput { costmap: cm.as_ref(), map: m.as_ref(), ..input }, &mut out);
        }
        out
    }

    /// the navigator's bumper marks (map frame), all of them in force now
    pub fn set_marks(&mut self, marks: Vec<(f64, f64)>) {
        if marks.len() > self.marks.len()
            && let Some(a) = self.active.as_mut()
        {
            a.bumps += (marks.len() - self.marks.len()) as u32;
        }
        self.marks = marks;
    }

    pub fn marks(&self) -> &[(f64, f64)] {
        &self.marks
    }

    /// `g` with the bumper marks as occupied cells, and the panes they line up on (`mark_panes`) as walls
    fn with_marks(&self, g: &Grid) -> Grid {
        let mut out = g.clone();
        for &(x, y) in &self.marks {
            if let Some(c) = out.world_to_cell(x, y) {
                out.set(c, 100);
            }
        }
        let step = 0.5 * out.meta.resolution;
        for (a, b) in mark_panes(&self.marks) {
            let n = (dist(a, b) / step).ceil() as usize;
            for i in 0..=n {
                let t = i as f64 / n.max(1) as f64;
                if let Some(c) = out.world_to_cell(a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t) {
                    out.set(c, 100);
                }
            }
        }
        out
    }

    fn cancel_active(&mut self, why: CancelReason, out: &mut Vec<Action>) {
        if let Some(a) = self.active.as_mut()
            && a.accepted
        {
            a.cancelling = true;
            a.cancel_ok = matches!(why, CancelReason::WallSeen | CancelReason::MarkerConfirmed);
            out.push(Action::Cancel(why));
            let s = &mut self.stats;
            match why {
                CancelReason::Timeout => s.cancel_timeout += 1,
                CancelReason::NoProgress => s.cancel_no_progress += 1,
                CancelReason::WallSeen => s.cancel_wall_seen += 1,
                CancelReason::MarkerConfirmed => s.approach_confirmed += 1,
                _ => s.cancel_other += 1,
            }
        }
    }

    fn approach_entry(&mut self, serial: u64) -> Option<&mut Approach> {
        self.approaches.iter_mut().find(|a| a.serial == serial)
    }

    /// keep only the views and frontiers of the place being worked on: the held one while region_done of its work is
    /// left, else the one with the most work for its path distance (its own work plus the Barnes-Hut pull of the rest)
    fn hold_region(&mut self, views: Vec<View>, frontiers: Vec<Frontier>, p: &ExplorerParams, out: &mut Vec<Action>) -> (Vec<View>, Vec<Frontier>) {
        let mut work: Vec<Work> = views
            .iter()
            .map(|v| Work { at: v.target, mass: v.cells as f64 * if v.floor { REGION_FLOOR_WEIGHT } else { 1.0 }, distance: v.distance })
            .collect();
        let nv = work.len();
        work.extend(frontiers.iter().map(|f| Work { at: f.centroid, mass: f.cells as f64 * REGION_FRONTIER_WEIGHT, distance: f.distance }));
        self.places.clear();
        if work.is_empty() {
            self.region = None;
            return (views, frontiers);
        }
        let tree = QuadTree::new(&work);
        let regions = tree.squares(p.region_join);
        let held = self.region.and_then(|(c, m0)| {
            regions
                .iter()
                .filter(|r| dist(r.center, c) <= p.region_join && r.mass >= p.region_done * m0)
                .min_by(|a, b| dist(a.center, c).total_cmp(&dist(b.center, c)))
                .map(|r| (r, m0))
        });
        let (r, m0) = match held {
            Some(h) => h,
            None => {
                let score = |r: &Region| (r.mass + tree.pull(r.center, 0.5)) / (1.0 + r.distance);
                let Some(r) = regions.iter().max_by(|a, b| score(a).total_cmp(&score(b))) else {
                    return (views, frontiers);
                };
                out.push(Action::Info(format!(
                    "place ({:.1}, {:.1}): {:.0} cells of work, {:.1} m away, {} places with work",
                    r.center.0,
                    r.center.1,
                    r.mass,
                    r.distance,
                    regions.len()
                )));
                (r, r.mass)
            }
        };
        self.region = Some((r.center, m0));
        self.places = regions
            .iter()
            .filter_map(|q| q.square.map(|(min, side)| Place { min, side, mass: q.mass, held: std::ptr::eq(q, r) }))
            .collect();
        let keep: std::collections::HashSet<usize> = r.members.iter().copied().collect();
        let v = views.into_iter().enumerate().filter(|(i, _)| keep.contains(i)).map(|(_, v)| v).collect();
        let f = frontiers.into_iter().enumerate().filter(|(i, _)| keep.contains(&(nv + i))).map(|(_, f)| f).collect();
        (v, f)
    }

    fn give_up(&mut self, serial: u64, now: f64, why: &str, out: &mut Vec<Action>) {
        let Some(ap) = self.p.approach.clone() else { return };
        if let Some(a) = self.approach_entry(serial) {
            a.ignore_until = if ap.once { f64::INFINITY } else { now + ap.blacklist_duration };
            a.started = None;
            a.tried = [false; 4];
            a.failures = 0;
            let label = a.label();
            self.stats.approach_given_up += 1;
            let span = if ap.once { "for good".to_owned() } else { format!("for {:.0} s", ap.blacklist_duration) };
            out.push(Action::Info(format!("approach: giving up on {label} {span}: {why}")));
        }
    }

    /// outcome of an approach goal for its marker
    fn approach_result(&mut self, serial: u64, slot: usize, at: (f64, f64), status: NavStatus, cancel_ok: bool, now: f64, out: &mut Vec<Action>) {
        let max_failures = self.p.approach.as_ref().map_or(0, |a| a.max_failures);
        let once = self.p.approach.as_ref().is_some_and(|a| a.once);
        let Some(a) = self.approach_entry(serial) else { return };
        if status == NavStatus::Succeeded {
            a.tried[slot] = true;
            // still listed means not visited yet (the mapper drops a marker once the camera came within visit_radius):
            // look once more, also when it did not move. 817 and 920 were stood at 0.84 m, 0.85 counts, and left
            // (150819). One second look at most: a box marker's estimate jumped 1.2 m and 817 was driven to 4 times
            // (141551)
            if once && a.relooked {
                a.ignore_until = f64::INFINITY;
                out.push(Action::Info(format!("approach: looked at {} twice, done", a.label())));
            } else if once {
                a.tried = [false; 4];
                a.relooked = true;
                let moved = dist(at, a.pos);
                let why = if moved > ONCE_NEAR { format!("moved {moved:.1} m since") } else { "not visited yet".to_owned() };
                out.push(Action::Info(format!("approach: {} {why}, looking once more", a.label())));
            }
        } else if !cancel_ok {
            a.tried[slot] = true;
            a.failures += 1;
            if a.failures >= max_failures {
                self.give_up(serial, now, "viewpoints failed", out);
            }
        }
    }

    /// approach on sight: update the markers from the hints, cancel an approach whose marker got
    /// confirmed or timed out, and return the best viewpoint to go to next with its marker
    fn approach_step(
        &mut self,
        now: f64,
        markers: &[MarkerHint],
        grid: Option<&Grid>,
        robot: Pose2,
        out: &mut Vec<Action>,
    ) -> Option<(Viewpoint, u64)> {
        let ap = self.p.approach.clone()?;
        // the budget only stops new approach trips: an approach already running is still cancelled when its
        // marker is confirmed or times out (returning here used to leave a confirmed marker's goal running)
        let budget_spent = self.p.approach_budget > 0.0 && self.approach_spent >= self.p.approach_budget;
        approach::sync(&mut self.approaches, markers, &ap, now, &mut self.next_serial, (robot.x, robot.y));
        let active = self.active.as_ref().filter(|a| a.accepted && !a.cancelling).and_then(|a| a.approach);
        if let Some((serial, _)) = active
            && self.approach_entry(serial).is_none()
        {
            out.push(Action::Info("approach: marker confirmed, cancelling its view".into()));
            self.cancel_active(CancelReason::MarkerConfirmed, out);
        }
        // time out, or every viewpoint done without a confirmation for APPROACH_DWELL: the last viewpoint counts done
        // the moment the robot stands at it, and giving up on that tick left the camera no still frame from it (lab
        // sim: marker 16 given up 300 s at its last view, confirmed 3 s after arriving there on the next visit)
        let done_at = &mut self.approach_done_at;
        done_at.retain(|(s, _)| self.approaches.iter().any(|a| a.serial == *s && a.tried.iter().all(|t| *t)));
        let expired: Vec<(u64, &str)> = self
            .approaches
            .iter()
            .filter(|a| a.present && now >= a.ignore_until)
            .filter_map(|a| {
                if a.started.is_some_and(|s| now - s > ap.timeout) {
                    Some((a.serial, "timeout"))
                } else if a.tried.iter().all(|t| *t) {
                    let since = match done_at.iter().find(|(s, _)| *s == a.serial) {
                        Some((_, t)) => *t,
                        None => {
                            done_at.push((a.serial, now));
                            now
                        }
                    };
                    (now - since >= APPROACH_DWELL).then_some((a.serial, DWELL_GIVE_UP))
                } else {
                    None
                }
            })
            .collect();
        for (serial, why) in expired {
            if active.is_some_and(|(s, _)| s == serial) {
                self.cancel_active(CancelReason::Timeout, out);
            }
            // stood at every view and still listed: one nearer look first, as after a view reached. 133743: 1 got
            // confirmed while the robot stood there, its spot moved 0.14 m, visit missed by 5 cm, given up for good
            if ap.once
                && why == DWELL_GIVE_UP
                && let Some(a) = self.approach_entry(serial).filter(|a| !a.relooked)
            {
                a.tried = [false; 4];
                a.relooked = true;
                out.push(Action::Info(format!("approach: {} {why}, looking once more", a.label())));
                continue;
            }
            self.give_up(serial, now, why, out);
        }
        let grid = grid?;
        if budget_spent {
            return None;
        }
        let open: Vec<usize> = (0..self.approaches.len())
            .filter(|&i| self.approaches[i].present && now >= self.approaches[i].ignore_until)
            .collect();
        if open.is_empty() {
            return None;
        }
        let clearance = DistanceField::cached(grid, ap.occupied_threshold, true);
        let mut best: Option<(Viewpoint, u64)> = None;
        let cost = |v: &Viewpoint| robot.distance_to(v.x, v.y);
        for i in open {
            let a = &mut self.approaches[i];
            let mut vps = approach::viewpoints(a, grid, &clearance, &ap);
            // close by, where the map is known: a slot with no clear spot will not get one, count it done so the
            // approach ends (or goes on to the next slot) instead of waiting for its timeout
            if robot.distance_to(a.pos.0, a.pos.1) < 3.0 {
                for slot in 0..a.tried.len() {
                    // the seen-from slot opens only once the others are done: before that it has no spot by design
                    // (counted done here at once, it never opened: real run 12-11 183056, 920 and 42 given up as before)
                    let waiting = slot == approach::SEEN_SLOT && !a.tried[..approach::SEEN_SLOT].iter().all(|t| *t);
                    if !waiting && !vps.iter().any(|v| v.slot == slot) {
                        a.tried[slot] = true;
                    }
                }
            }
            // standing at one already: it counts as done
            let mut stood = false;
            for v in vps.iter().filter(|v| robot.distance_to(v.x, v.y) < 0.25 && (robot.yaw - v.yaw).sin().atan2((robot.yaw - v.yaw).cos()).abs() < 0.35) {
                a.tried[v.slot] = true;
                stood = true;
            }
            if ap.once && stood {
                a.ignore_until = f64::INFINITY;
                continue;
            }
            vps.retain(|v| !a.tried[v.slot]);
            // straight on when it has a spot
            if ap.once && vps.iter().any(|v| v.slot == 0) {
                vps.retain(|v| v.slot == 0);
            }
            if let Some(v) = approach::nearest(&vps, robot, self.p.turn_weight)
                && best.is_none_or(|(b, _)| cost(&v) < cost(&b))
            {
                best = Some((v, a.serial));
            }
        }
        best
    }

    fn tick_inner(&mut self, now: f64, input: TickInput, out: &mut Vec<Action>) {
        if self.await_still && (self.still_frame || now >= self.next_goal_after) {
            self.await_still = false;
            self.next_goal_after = self.next_goal_after.min(now);
        }
        // mission-wide approach time: count the time since the last tick while an approach goal is accepted
        if let Some(prev) = self.last_tick
            && self.active.as_ref().is_some_and(|a| a.kind == GoalKind::Approach && a.accepted && !a.cancelling)
        {
            self.approach_spent += (now - prev).clamp(0.0, 1.0);
        }
        self.last_tick = Some(now);
        if input.done {
            if self.active.as_ref().is_some_and(|a| !a.cancelling) {
                out.push(Action::Info("mission done, cancelling navigation".into()));
                self.cancel_active(CancelReason::MissionDone, out);
            }
            return;
        }

        // lookahead goal to send at once, when the goal it was picked during succeeded
        let mut chain_goal = None;
        if let Some((goal, status)) = input.result
            && self.active.as_ref().is_some_and(|a| a.goal == goal)
        {
            let cancel_ok = self.active.as_ref().is_some_and(|a| a.cancel_ok);
            let ok = status == NavStatus::Succeeded || (status == NavStatus::Canceled && cancel_ok);
            let finished = self.active.take();
            let pending = self.pending_next.take();
            if status == NavStatus::Succeeded {
                chain_goal = pending;
            }
            // a reached view whose wall still counts as unseen must not be picked again
            if ok {
                self.reached.push(goal);
            }
            // only a reached view counts: one cancelled as "wall seen" only lost its view in the list (the wall
            // re-split as coverage grew), and counting it hid that wall for the rest of the run (sim seed 7: a
            // marker never seen, 237 s with no goal). 30 sim seeds against counting every finished view: no
            // goal 174 -> 104 s (median), all-confirmed 23 -> 24 of 30, mean 387 -> 391 s (no clear change).
            // Retrying reached views after 60 s was slower.
            let view_reached = status == NavStatus::Succeeded && finished.as_ref().is_some_and(|a| a.view_target.is_some());
            if status == NavStatus::Succeeded
                && let Some(a) = finished.as_ref()
                && let Some(t) = a.view_target
            {
                self.visited_views.push((t, (t.1 - a.goal.1).atan2(t.0 - a.goal.0)));
                if let (Some(cp), Some(m)) = (self.p.coverage.as_ref(), input.map) {
                    self.coverage.retire_near(m, a.goal, t, RETIRE_RADIUS, cp.occupied_threshold);
                }
            }
            let was_turn = finished.as_ref().is_some_and(|a| a.kind == GoalKind::Turn);
            let was_approach = finished.as_ref().is_some_and(|a| a.approach.is_some());
            if let Some((key, slot)) = finished.and_then(|a| a.approach) {
                self.approach_result(key, slot, goal, status, cancel_ok, now, out);
            }
            // the navigator found the robot sealed in its planning space: every goal fails from there, no goal is
            // to blame (live 192924: 38 of 43 bans came in bursts, a goal every 1.5-2 s while the robot stood still)
            let cause = if status == NavStatus::Aborted { self.abort_cause.take() } else { None };
            let robot_side = cause.as_deref() == Some("robot_enclosed");
            // the goal took longer than the navigator's goal_timeout: slow, not proven unreachable (replays: every
            // goal the bag robot does not drive to). Only the spot is blacklisted, no abort zone
            let timed_out = cause.as_deref() == Some("timeout");
            let p = &self.p;
            // field runs lost about 5 s at every goal: chain straight on after a success,
            // wait only after a failure so the map / blacklist can change first
            // a view cancelled because its wall got seen on the way is done, not failed (sim studio:
            // 23 such cancels cost 5 s each)
            self.next_goal_after = if ok { now } else { now + p.retry_delay };
            // a reached view counts as visited, so its wall must get one frame the mapper keeps: the arrival
            // turn is often faster than marker_mapper's max_turn_rate, and chaining straight on left the wall
            // unread for good (sim 1.3 rad/s, mapper filter: 11/20 confirmed vs 17/20 not modelling it)
            // one look at a marker: hold for its still frame too
            let looked = status == NavStatus::Succeeded && was_approach && p.approach.as_ref().is_some_and(|a| a.once);
            if (view_reached || looked) && p.coverage.as_ref().is_some_and(|c| c.max_turn_rate > 0.0 || c.exposure > 0.0) {
                self.await_still = true;
                self.still_frame = false;
                self.next_goal_after = now + VIEW_HOLD;
                chain_goal = None;
            }
            out.push(Action::Info(format!("goal ({:.2}, {:.2}) finished: {status:?}", goal.0, goal.1)));
            match status {
                NavStatus::Succeeded => self.stats.succeeded += 1,
                NavStatus::Canceled => self.stats.canceled += 1,
                NavStatus::Aborted if was_turn => {
                    self.stats.aborted += 1;
                    out.push(Action::Info("turn in place failed; nothing banned".into()));
                }
                NavStatus::Aborted if p.ban_region_cost > 0 && input.costmap.is_some() && input.robot.is_ok() => {
                    self.stats.aborted += 1;
                    let g = input.costmap.unwrap();
                    let robot = input.robot.as_ref().unwrap();
                    let (secs, thr, max) = (p.abort_ban_duration, p.ban_region_cost, p.ban_region_max_cells);
                    self.ban(goal, now);
                    match cut_off_region(g, goal, (robot.x, robot.y), thr, max) {
                        Some(cells) => {
                            let n = cells.len();
                            self.region_res = g.meta.resolution;
                            self.regions.push((cells, now + secs));
                            out.push(Action::Info(format!(
                                "navigator aborted ({:.2}, {:.2}): its region is cut off from the robot, {n} cells banned for {secs:.0} s",
                                goal.0, goal.1
                            )));
                        }
                        None => out.push(Action::Info(format!(
                            "navigator aborted ({:.2}, {:.2}): reachable area, only the spot is banned",
                            goal.0, goal.1
                        ))),
                    }
                }
                NavStatus::Aborted if timed_out => {
                    self.stats.aborted += 1;
                    self.ban(goal, now);
                    out.push(Action::Info(format!(
                        "navigator timed out on ({:.2}, {:.2}): the spot is blacklisted, no abort zone",
                        goal.0, goal.1
                    )));
                }
                NavStatus::Aborted if robot_side => {
                    self.stats.aborted += 1;
                    out.push(Action::Info(format!(
                        "navigator aborted ({:.2}, {:.2}): the robot is sealed in its planning space, not the goal's fault; no ban",
                        goal.0, goal.1
                    )));
                }
                NavStatus::Aborted => {
                    self.stats.aborted += 1;
                    let (base, secs0) = (p.abort_ban_radius, p.abort_ban_duration);
                    let near = self.zones.iter().filter(|(c, _, _)| dist(*c, goal) <= 2.0 * base).count();
                    let secs = if near == 0 { p.abort_single_duration.min(secs0) } else { secs0 };
                    let radius = (base * (1 + near) as f64).min(p.abort_ban_max_radius.max(base));
                    self.ban(goal, now);
                    if base > 0.0 {
                        self.zones.push((goal, radius, now + secs));
                        out.push(Action::Info(format!(
                            "navigator aborted ({:.2}, {:.2}): no goals within {radius:.1} m for {secs:.0} s",
                            goal.0, goal.1
                        )));
                    }
                }
            }
        }

        let p = &self.p;
        self.blacklist.retain(|(_, until)| now < *until);
        self.zones.retain(|(_, _, until)| now < *until);
        self.regions.retain(|(_, until)| now < *until);
        // Do not navigate using a costmap that stopped updating.
        if now - input.costmap_stamp > p.costmap_timeout {
            if !self.costmap_stale {
                self.costmap_stale = true;
                out.push(Action::Warn(format!("no costmap for {:.0} s, exploration paused", p.costmap_timeout)));
            }
            if self.active.as_ref().is_some_and(|a| !a.cancelling && a.accepted) {
                self.cancel_active(CancelReason::CostmapStale, out);
                out.push(Action::Warn("costmap stale: cancelling goal and waiting for fresh data".into()));
            }
            return;
        }
        if self.costmap_stale {
            self.costmap_stale = false;
            out.push(Action::Info("costmap back, exploration resumed".into()));
        }

        let Some(grid) = input.costmap else {
            out.push(Action::Warn("waiting for costmap".into()));
            return;
        };
        let robot = match input.robot {
            Ok(r) => r,
            Err(e) => {
                if !self.pose_lost {
                    out.push(Action::Warn(format!("no robot pose: {e}; waiting")));
                    self.pose_lost = true;
                }
                return;
            }
        };
        // a gap without a pose (robot silent) is no time the goal had: its timers move on by it, or the goal would fail
        // "no progress" the moment the robot is back
        if std::mem::take(&mut self.pose_lost)
            && let Some(prev) = self.pose_at
            && now - prev > POSE_GAP
        {
            let gap = now - prev;
            if let Some(a) = self.active.as_mut() {
                a.started += gap;
                a.last_progress += gap;
                a.last_closer += gap;
            }
            out.push(Action::Info(format!("robot pose back after {gap:.1} s; the goal's timers moved on by it")));
        }
        self.pose_at = Some(now);
        let p = self.p.clone();
        // frontiers come from the SLAM map: the planner costmap has no unknown cells, so it removed them (9cf4788).
        // The costmap still vetoes frontier goals it blocks (bumps, forbidden zones, live scan obstacles).
        let mut frontiers = match input.map {
            Some(m) => find_frontiers(m, (robot.x, robot.y), &p.explore)
                .into_iter()
                .filter(|f| {
                    let blocked = grid.world_to_cell(f.goal.0, f.goal.1).is_some_and(|c| grid.get(c) >= p.explore.traversable_threshold);
                    !blocked
                })
                .collect(),
            None => find_frontiers(grid, (robot.x, robot.y), &p.explore),
        };
        if self.trail.last().is_none_or(|t| dist((t.0, t.1), (robot.x, robot.y)) >= TRAIL_STEP) {
            self.trail.push((robot.x, robot.y, now));
        }
        let mut deferred: Vec<Frontier> = Vec::new();
        if p.trail_skip_size > 0.0 || p.trail_defer {
            let trail = &self.trail;
            let passed = |g: (f64, f64)| trail.iter().any(|t| now - t.2 >= TRAIL_AGE && dist((t.0, t.1), g) <= TRAIL_RADIUS);
            frontiers.retain(|f| f.size_m >= p.trail_skip_size || !passed(f.goal));
            if p.trail_defer {
                let (d, keep): (Vec<Frontier>, Vec<Frontier>) = frontiers.drain(..).partition(|f| passed(f.goal));
                deferred = d;
                frontiers = keep;
            }
        }
        // revisit penalty: frontiers near a goal already reached score lower, so new places come first
        if p.explore.revisit_radius > 0.0 && p.explore.revisit_penalty > 0.0 && !self.reached.is_empty() {
            for f in frontiers.iter_mut() {
                if self.reached.iter().any(|r| dist(*r, f.goal) < p.explore.revisit_radius) {
                    f.score -= p.explore.revisit_penalty;
                }
            }
            frontiers.sort_by(|a, b| b.score.total_cmp(&a.score));
        }
        self.recent.retain(|(_, at)| now - at < p.switch_cooldown);
        // goals switched away from lately are skipped like blacklisted ones (no ping-pong)
        let blacklist: Vec<_> = self.blacklist.iter().chain(&self.recent).map(|(goal, _)| *goal).collect();
        let in_zone = |pt: (f64, f64)| {
            self.zones.iter().any(|(z, r, _)| dist(*z, pt) <= *r)
                || self.unreachable.iter().any(|(z, r)| dist(*z, pt) <= *r)
                || self.in_region(pt)
        };
        let pickable: Vec<Frontier> = frontiers.iter().filter(|f| !in_zone(f.goal)).cloned().collect();
        let deferred: Vec<Frontier> = deferred.into_iter().filter(|f| !in_zone(f.goal)).collect();
        // ban audit: how many frontiers the ban zones are removing right now, logged when the number changes,
        // so a replay shows whether a ban removes good frontiers (false positive) or only bad ones
        let blocked_now = frontiers.iter().filter(|f| in_zone(f.goal)).count();
        // frontier audit: why frontiers are not picked (in a ban zone, blacklisted, or not chosen by the scorer)
        let in_black = frontiers.iter().filter(|f| blacklist.iter().any(|b| dist(*b, f.goal) <= p.explore.blacklist_radius)).count();
        let no_pick = select_goal_with_heading(&pickable, &blacklist, &p.explore, (robot.x, robot.y), robot.yaw, p.turn_weight).is_none();
        if !frontiers.is_empty() && no_pick && self.frontier_audit.get() != frontiers.len() {
            self.frontier_audit.set(frontiers.len());
            out.push(Action::Info(format!(
                "frontier audit: {} frontiers, {blocked_now} in ban zones, {in_black} blacklisted, none picked (scorer)",
                frontiers.len()
            )));
        }
        if blocked_now != self.blocked_logged.get() {
            self.blocked_logged.set(blocked_now);
            out.push(Action::Info(format!(
                "ban audit: {blocked_now} of {} frontiers blocked by {} zone(s)",
                frontiers.len(),
                self.zones.len()
            )));
        }
        // lookahead pick still valid: no ban covers it and it is still a frontier (not seen yet)
        // the frontier it was picked for is often seen on the way, so a frontier within CHAIN_RADIUS of it still counts
        let chained: Option<Frontier> = chain_goal.filter(|_| self.active.is_none()).and_then(|(g, _)| {
            let banned = blacklist.iter().any(|b| dist(*b, g) <= p.explore.blacklist_radius) || in_zone(g);
            if banned {
                out.push(Action::Info(format!("lookahead dropped: ({:.2}, {:.2}) is banned", g.0, g.1)));
                return None;
            }
            let near = frontiers
                .iter()
                .filter(|f| dist(f.goal, g) < CHAIN_RADIUS)
                .min_by(|a, b| dist(a.goal, g).total_cmp(&dist(b.goal, g)))
                .cloned();
            if near.is_none() {
                out.push(Action::Info(format!("lookahead dropped: no frontier within {CHAIN_RADIUS} m of ({:.2}, {:.2})", g.0, g.1)));
            }
            near
        });
        let pick = || select_goal_with_heading(&pickable, &blacklist, &p.explore, (robot.x, robot.y), robot.yaw, p.turn_weight);
        let need_views = p.view_detour > 0.0
            || self.active.as_ref().is_some_and(|a| a.view_target.is_some())
            || pick().is_none();
        // cells the robot can drive to through known space (costmap under lethal): a view's distance is a straight
        // line, and views in a pocket behind a 0.3 m gap looked 3.6 m away while the planner went 33 m round
        // (155851: the room's other half never seen)
        let reach = input.costmap.zip(input.robot.as_ref().ok()).and_then(|(g, r)| reachable(g, (r.x, r.y)));
        let can_reach = |pt: (f64, f64)| match (&reach, input.costmap) {
            (Some(ok), Some(g)) => near_cells(g, pt, REACH_SLACK).iter().any(|c| ok[c.y as usize * g.meta.width as usize + c.x as usize]),
            _ => true,
        };
        let views: Vec<View> = match (p.coverage.as_ref(), input.map) {
            (Some(cp), Some(m)) if need_views => self
                .coverage
                .views(m, (robot.x, robot.y), cp)
                .into_iter()
                .chain(self.coverage.floor_views(m, (robot.x, robot.y), cp))
                // by side, not only by place: the faces of a 0.4 m pillar or box are under 0.6 m apart, and one
                // view of the front hid the sides for the rest of the run (lab sim: two markers on such faces
                // never seen, all wall views done)
                .filter(|v| {
                    self.visited_views.iter().all(|(t, dir)| {
                        let turn = v.yaw - dir;
                        dist(*t, v.target) > 0.6 || turn.sin().atan2(turn.cos()).abs() > VISITED_SIDE
                    })
                })
                .filter(|v| v.distance >= p.view_min_distance || v.cells >= p.view_min_cells || v.object)
                .filter(|v| blacklist.iter().all(|b| dist(*b, (v.x, v.y)) > p.explore.blacklist_radius))
                .filter(|v| self.unreachable.iter().all(|(z, r)| dist(*z, (v.x, v.y)) > *r))
                .filter(|v| can_reach((v.x, v.y)))
                // abort zones are for frontiers past glass / gaps; camera views stand inside the room
                .collect(),
            _ => Vec::new(),
        };
        // nearest first doubled back along the walls (sim studio); like frontiers, prefer views
        // ahead: cost = distance + turn_weight * |turn to the view| (m-equivalent)
        let mut views = views;
        let base = |v: &View| {
            let ang = (v.y - robot.y).atan2(v.x - robot.x) - robot.yaw;
            v.distance + p.turn_weight * ang.sin().atan2(ang.cos()).abs()
        };
        // perimeter first: wall views in order round the room in one direction, as a wall follower takes them
        let centre = (p.perimeter_weight > 0.0 && views.iter().any(|v| !v.floor))
            .then(|| input.map.and_then(|m| free_centre(m, p.explore.free_threshold)))
            .flatten();
        if let Some(c) = centre
            && self.sweep.is_none()
            && let Some(first) = views.iter().filter(|v| !v.floor).min_by(|a, b| base(a).total_cmp(&base(b)))
        {
            let turn = polar(c, first.target) - polar(c, (robot.x, robot.y));
            let s = if turn.sin() < 0.0 { -1.0 } else { 1.0 };
            self.sweep = Some(s);
            out.push(Action::Info(format!(
                "perimeter: wall views {} round the room centre ({:.1}, {:.1})",
                if s > 0.0 { "counterclockwise" } else { "clockwise" }, c.0, c.1
            )));
        }
        let arc = |v: &View| match (centre, self.sweep) {
            (Some(c), Some(s)) if !v.floor => perimeter_arc(c, (robot.x, robot.y), v.target, s),
            _ => 0.0,
        };
        views.sort_by(|a, b| (base(a) + p.perimeter_weight * arc(a)).total_cmp(&(base(b) + p.perimeter_weight * arc(b))));

        if let Some(g) = self.active.as_ref().filter(|a| !a.accepted && !a.cancelling && now - a.started > ACCEPT_TIMEOUT).map(|a| a.goal) {
            out.push(Action::Warn(format!(
                "goal ({:.2}, {:.2}) not accepted in {ACCEPT_TIMEOUT:.0} s (navigator reply lost?): sending a goal again",
                g.0, g.1
            )));
            self.active = None;
            self.pending_next = None;
            self.next_goal_after = now + p.retry_delay;
        }
        let mut abandon = None;
        let mut away = false;
        if let Some(a) = self.active.as_mut() {
            // Moving around a wall can increase distance to the goal. Measure real
            // displacement instead of treating a valid detour as lack of progress.
            // turning counts as progress too: a look-around turn, or the turn toward a goal behind
            let turned = (robot.yaw - a.progress_pose.2).sin().atan2((robot.yaw - a.progress_pose.2).cos()).abs() > 0.3;
            if robot.distance_to(a.progress_pose.0, a.progress_pose.1) > p.progress_epsilon || turned {
                a.progress_pose = (robot.x, robot.y, robot.yaw);
                a.last_progress = now;
            }
            let d = robot.distance_to(a.goal.0, a.goal.1);
            if d < a.closest - p.closing_epsilon {
                a.closest = d;
                a.last_closer = now;
            }
            // a turn in place has its goal under the robot: only goals that need driving
            let closing_stalled = p.closing_timeout > 0.0
                && a.kind != GoalKind::Turn
                && a.closest > p.closing_epsilon
                && now - a.last_closer > p.closing_timeout;
            // a turn in place has the robot's own spot as its goal: it gets TURN_TIMEOUT, and failing bans nothing (a
            // ban there blacklisted where the robot stood; replay of 185031: five 60 s waits on turns)
            let turn = a.kind == GoalKind::Turn;
            if !a.cancelling && a.accepted {
                // a far goal gets more time, as in the navigator (timeout_per_m)
                let far = p.timeout_per_m * a.start_dist;
                let limit = if turn {
                    TURN_TIMEOUT
                } else if a.kind == GoalKind::Approach && p.approach_view_timeout > 0.0 {
                    p.approach_view_timeout.min(p.goal_timeout) + far
                } else {
                    p.goal_timeout + far
                };
                if now - a.started > limit {
                    abandon = Some((a.goal, CancelReason::Timeout, !turn));
                } else if now - a.last_progress > p.progress_timeout || closing_stalled {
                    abandon = Some((a.goal, CancelReason::NoProgress, !turn));
                    away = closing_stalled && !turn;
                // a frontier the bumper keeps finding something on the way to is behind glass or a low obstacle:
                // each bump marks one cell, and the robot slid along the pane re-planning past each mark (lab sim:
                // 4 bumps in 50 s on the glass before "no progress")
                } else if matches!(a.kind, GoalKind::Frontier | GoalKind::View) && a.bumps >= FRONTIER_BUMPS {
                    abandon = Some((a.goal, CancelReason::NoProgress, true));
                // a view goal is only cancelled for "wall seen" while the robot is still away from it: in tight space the
                // wall is visible from the spot before the view is reached, and cancelling then made the robot never move
                } else if d > 0.5 && a.view_target.is_some_and(|t| !views.iter().any(|v| dist(v.target, t) < 0.6)) {
                    abandon = Some((a.goal, CancelReason::WallSeen, false));
                // chained: at the view (sent from further off, so the robot did move) with its wall already seen, the
                // goal is done; finishing the stepped turn and the hold only lost time before the next stop
                } else if d <= 0.5
                    && a.start_dist > 0.5
                    && let Some(t) = a.view_target
                    && !views.iter().any(|v| dist(v.target, t) < 0.6)
                {
                    self.visited_views.push((t, (t.1 - a.goal.1).atan2(t.0 - a.goal.0)));
                    abandon = Some((a.goal, CancelReason::WallSeen, false));
                }
            }
        }
        if away && let Some((goal, _, _)) = abandon {
            // moving all the time and never closer: the planner's way there is not the one the explorer priced
            // (155851: 3.6 m by the explorer, 33 m round the room by the planner past a gap it will not take, and
            // three goals in that pocket at 30 s each)
            self.unreachable.push((goal, UNREACHABLE_RADIUS));
            out.push(Action::Info(format!(
                "({:.2}, {:.2}) never came closer: no goals within {UNREACHABLE_RADIUS:.1} m for the rest of the run",
                goal.0, goal.1
            )));
        }
        if let Some((goal, why, bad)) = abandon {
            let text = match why {
                CancelReason::Timeout => "timeout",
                CancelReason::NoProgress => "no progress",
                _ => "wall seen",
            };
            out.push(Action::Info(format!("cancelling goal ({:.2}, {:.2}): {text}; waiting for terminal result", goal.0, goal.1)));
            if bad {
                self.ban(goal, now);
            }
            self.cancel_active(why, out);
        }
        // lookahead: a frontier goal half way there gets its successor picked now, so it can go out the
        // moment this one succeeds (a new goal sent later clears it)
        if p.lookahead
            && self.pending_next.is_none()
            && abandon.is_none()
            && let Some(a) = self.active.as_ref().filter(|a| a.kind == GoalKind::Frontier && a.accepted && !a.cancelling)
            && robot.distance_to(a.goal.0, a.goal.1) < 0.5 * a.start_dist
        {
            let mut exclude = blacklist.clone();
            exclude.push(a.goal);
            if let Some(f) = select_goal_with_heading(&pickable, &exclude, &p.explore, (robot.x, robot.y), robot.yaw, p.turn_weight) {
                let yaw = (f.centroid.1 - f.goal.1).atan2(f.centroid.0 - f.goal.0);
                out.push(Action::Info(format!(
                    "lookahead: next goal ({:.2}, {:.2}) picked while ({:.2}, {:.2}) runs",
                    f.goal.0, f.goal.1, a.goal.0, a.goal.1
                )));
                self.pending_next = Some((f.goal, yaw));
            }
        }
        // Approach on sight comes first: a marker the mapper holds but has not confirmed is looked at
        // from close by and from a few angles. It replaces a frontier, view or turn goal at once.
        let approach_choice = self.approach_step(now, input.markers, input.map.or(Some(grid)), robot, out);
        let mut approach_goal = None;
        if abandon.is_none()
            && let Some((vp, key)) = approach_choice
        {
            let replace = self.active.as_ref().is_some_and(|a| a.kind != GoalKind::Approach && a.accepted && !a.cancelling);
            if replace || (self.active.is_none() && now >= self.next_goal_after) {
                approach_goal = Some((vp, key, replace));
            }
        }
        // Keep moving: a frontier goal whose frontier was already seen on the way, or one that is almost
        // reached, is replaced by the next goal at once. The navigator takes the new goal without
        // stopping (it keeps the MPPI warm start), so the robot does not halt at every frontier.
        let mut preempt = None;
        if abandon.is_none()
            && approach_goal.is_none()
            && let Some(a) = self.active.as_mut().filter(|a| a.kind == GoalKind::Frontier && !a.cancelling && a.accepted)
        {
            if frontiers.iter().any(|f| dist(f.goal, a.goal) < p.explore.blacklist_radius) {
                a.frontier_missing = 0;
            } else {
                a.frontier_missing += 1;
            }
            if a.frontier_missing >= 2 {
                preempt = Some((a.goal, "its frontier is explored"));
            } else if a.frontier_missing >= 1 && robot.distance_to(a.goal.0, a.goal.1) < p.preempt_distance {
                preempt = Some((a.goal, "almost there"));
            }
        }
        let choice = if let Some((vp, key, replace)) = approach_goal {
            let label = self.approach_entry(key).map_or_else(String::new, |a| {
                a.started.get_or_insert(now);
                a.label()
            });
            let view = match approach::OFFSETS.get(vp.slot) {
                Some(k) => format!("view at {:+.0} deg", (k * p.approach.as_ref().map_or(0.0, |a| a.spread)).to_degrees()),
                None => "back where it was seen".to_owned(),
            };
            out.push(Action::Info(format!(
                "new goal ({:.2}, {:.2}) yaw={:.2}: approach {label}, {view}{}",
                vp.x,
                vp.y,
                vp.yaw,
                if replace { ", replacing the current goal" } else { "" }
            )));
            ((vp.x, vp.y), vp.yaw, None, GoalKind::Approach)
        } else if let Some((current, why)) = preempt {
            let mut exclude = blacklist.clone();
            exclude.push(current);
            // only frontiers ahead: no turning round mid-drive (see ExplorerParams::switch_max_turn), and none
            // much farther than the goal being driven to (switch_max_extra)
            let remaining = robot.distance_to(current.0, current.1);
            let ahead: Vec<Frontier> = frontiers
                .iter()
                .filter(|f| {
                    let a = (f.goal.1 - robot.y).atan2(f.goal.0 - robot.x) - robot.yaw;
                    a.sin().atan2(a.cos()).abs() <= p.switch_max_turn
                })
                .filter(|f| {
                    let toward = |g: (f64, f64)| (g.1 - robot.y).atan2(g.0 - robot.x);
                    let d = toward(f.goal) - toward(current);
                    // further on the same way (a corridor going on) is fine; only turning to another part of the map is not
                    let same_way = remaining > 1.0 && d.sin().atan2(d.cos()).abs() <= SAME_WAY;
                    p.switch_max_extra < 0.0 || same_way || f.distance <= remaining + p.switch_max_extra || dist(f.goal, current) <= CHAIN_RADIUS
                })
                .cloned()
                .collect();
            let next = select_goal_with_heading(&ahead, &exclude, &p.explore, (robot.x, robot.y), robot.yaw, p.turn_weight);
            let Some(f) = next else {
                self.set_viz(frontiers, views);
                return; // nothing else to go to: finish this one
            };
            let yaw = (f.centroid.1 - f.goal.1).atan2(f.centroid.0 - f.goal.0);
            out.push(Action::Info(format!(
                "switching goal ({:.2}, {:.2}) -> ({:.2}, {:.2}): {why}; frontier {:.1} m, free-space path {:.1} m, score {:.2}",
                current.0, current.1, f.goal.0, f.goal.1, f.size_m, f.distance, f.score
            )));
            (f.goal, yaw, None, GoalKind::Frontier)
        } else if let Some(f) = chained {
            let yaw = (f.centroid.1 - f.goal.1).atan2(f.centroid.0 - f.goal.0);
            self.stats.lookahead_chained += 1;
            out.push(Action::Info(format!(
                "new goal ({:.2}, {:.2}) yaw={yaw:.2}, picked during the last goal (lookahead), frontier {:.1} m, score {:.2}",
                f.goal.0, f.goal.1, f.size_m, f.score
            )));
            (f.goal, yaw, None, GoalKind::Frontier)
        } else {
            // an approach dwelling at its last view holds the robot there (a new goal drove it off at once)
            let dwelling = self.approach_done_at.iter().any(|(_, t)| now - t < APPROACH_DWELL);
            if self.active.is_some() || now < self.next_goal_after || dwelling {
                self.set_viz(frontiers, views);
                return;
            }
            // the place steers the long trips only (frontier, big wall, tour): look-round turns, near detours and
            // approaches work everywhere. Hiding everything else stopped the look turns while the place had no
            // frontier (sim lab_plus: 49 -> 27 of 120 confirmed)
            let (pviews, ppickable) = if p.region_join > 0.0 {
                // only frontiers the picker takes: a place of blacklisted frontiers had no goal and the robot turned
                // on the spot for 50 s (150819, 347-400 s)
                let takes = |f: &&Frontier| {
                    f.distance >= p.explore.min_goal_distance && blacklist.iter().all(|b| dist(*b, f.goal) > p.explore.blacklist_radius)
                };
                self.hold_region(views.clone(), pickable.iter().filter(takes).cloned().collect(), &p, out)
            } else {
                (views.clone(), pickable.clone())
            };
            let ppick = || select_goal_with_heading(&ppickable, &blacklist, &p.explore, (robot.x, robot.y), robot.yaw, p.turn_weight);
            let start_turn = self.start_left > 0;
            // detours and look-round turns are for the mapping phase, while frontiers remain: after it, checked before
            // the tour, they crawled the walls ~1 m per stop with one or two turns between (lab sim, 600 px camera:
            // 160-415 s along the south wall), and the tour hardly chose
            // coverage first: after coverage_after s the lidar has the room, and the camera still has to see its walls.
            // Small frontiers in the clutter kept the robot in one half until 235 s and the tour never started (real run
            // 12-11 211947: the west half never driven, 723 there missed). Frontiers wait until no unseen wall is left
            let t_start = *self.first_decide.get_or_insert(now);
            let tour_time = p.coverage_after > 0.0 && now - t_start >= p.coverage_after && views.iter().any(|v| !v.floor);
            // wide frontier still first: slivers kept coming and the unmapped west waited (sim lab_plus seed 1)
            let wide: Vec<Frontier> = if tour_time && p.tour_frontier_size > 0.0 {
                pickable.iter().filter(|f| f.size_m >= p.tour_frontier_size).cloned().collect()
            } else {
                Vec::new()
            };
            let next = if !tour_time {
                pick()
            } else {
                select_goal_with_heading(&wide, &blacklist, &p.explore, (robot.x, robot.y), robot.yaw, p.turn_weight)
            };
            let mapping = next.is_some();
            // the heading the robot turns to anyway for the next frontier goal
            let toward = next.map(|f| ((f.goal.1 - robot.y).atan2(f.goal.0 - robot.x), p.look_turn_max_extra));
            // unseen wall cells round each view
            let region: Vec<usize> = if mapping && p.view_region_radius > 0.0 && p.view_region_cells > 0 {
                views
                    .iter()
                    .map(|v| {
                        views
                            .iter()
                            .filter(|w| !w.floor && dist(w.target, v.target) <= p.view_region_radius)
                            .map(|w| w.cells)
                            .sum()
                    })
                    .collect()
            } else {
                Vec::new()
            };
            let in_section = |i: usize| region.get(i).is_some_and(|&c| c >= p.view_region_cells);
            let near = |i: usize, v: &View| {
                !v.floor && v.distance <= p.view_detour && (v.cells >= p.view_detour_min_cells || in_section(i))
            };
            // a big unseen wall nearer by path than the next frontier; the straight line first, it is never longer
            let big_walls: Vec<&View> = pviews
                .iter()
                .enumerate()
                .filter(|&(i, v)| {
                    !v.floor
                        && ((p.view_over_frontier_cells > 0 && v.cells >= p.view_over_frontier_cells) || in_section(i))
                        && (p.view_over_frontier_max <= 0.0 || v.distance <= p.view_over_frontier_max)
                        && next.is_some_and(|f| v.distance < f.distance)
                })
                .map(|(_, v)| v)
                .collect();
            let big = (!big_walls.is_empty())
                .then(|| input.map.map(|m| CoarsePaths::new(m, p.explore.free_threshold, TOUR_CELLS)))
                .flatten()
                .and_then(|pp| {
                    let field = pp.from(pp.cell((robot.x, robot.y))?);
                    let limit = next.map_or(0.0, |f| f.distance);
                    big_walls
                        .iter()
                        .map(|v| (*v, pp.cell((v.x, v.y)).map_or(f64::INFINITY, |c| field[c])))
                        .filter(|(_, d)| *d < limit)
                        .min_by(|a, b| a.1.total_cmp(&b.1))
                        .map(|(v, _)| v)
                });
            let detour = if mapping {
                views.iter().enumerate().find(|&(i, v)| near(i, v)).map(|(_, v)| v).or(big)
            } else {
                None
            };
            let turns_here = self.look_spots.iter().filter(|s| dist(**s, (robot.x, robot.y)) <= LOOK_SPOT).count();
            let look = (mapping && p.look_turn_min > 0 && turns_here < p.look_turns_per_spot)
                .then(|| p.coverage.as_ref().zip(input.map))
                .flatten()
                .and_then(|(cp, m)| self.coverage.look_turn_toward(m, (robot.x, robot.y, robot.yaw), toward, cp))
                .filter(|(_, score)| *score >= p.look_turn_min);
            if start_turn {
                self.start_left -= 1;
                let yaw = robot.yaw + std::f64::consts::TAU / 3.0;
                let yaw = yaw.sin().atan2(yaw.cos());
                out.push(Action::Info(format!(
                    "start: turning to {:.0} deg to see all round ({} turns left)",
                    yaw.to_degrees(),
                    self.start_left
                )));
                self.look_spots.push((robot.x, robot.y));
                ((robot.x, robot.y), yaw, None, GoalKind::Turn)
            } else if let Some((yaw, score)) = look {
                self.look_spots.push((robot.x, robot.y));
                out.push(Action::Info(format!(
                    "looking round: turning to {:.0} deg, {score} unseen in reach of the camera from here",
                    yaw.to_degrees()
                )));
                ((robot.x, robot.y), yaw, None, GoalKind::Turn)
            } else if let Some(v) = detour {
                out.push(Action::Info(format!(
                    "new goal ({:.2}, {:.2}) camera view detour, {} unseen wall cells, {:.1} m away",
                    v.x, v.y, v.cells, v.distance
                )));
                ((v.x, v.y), v.yaw, Some(v.target), GoalKind::View)
            } else if let Some(f) = (!tour_time).then(ppick).flatten() {
                let yaw = (f.centroid.1 - f.goal.1).atan2(f.centroid.0 - f.goal.0);
                out.push(Action::Info(format!(
                    "new goal ({:.2}, {:.2}) yaw={yaw:.2}, frontier {:.1} m, free-space path {:.1} m, score {:.2}",
                    f.goal.0, f.goal.1, f.size_m, f.distance, f.score
                )));
                (f.goal, yaw, None, GoalKind::Frontier)
            } else if let Some(v) = {
                // walls first, floor once no wall view is left: a marker hangs on something the lidar maps, and
                // a wall view covers that. Toured together, floor squares filled the round (lab sim: 300 s of
                // floor views across the desks after mapping, the alcove marker never visited)
                let walls: Vec<View> = pviews.iter().filter(|v| !v.floor).cloned().collect();
                // slivers last: 6-cell views had the robot crawl the walls a metre a stop (real 12-11 224112)
                let big: Vec<View> = walls.iter().filter(|v| v.cells >= p.tour_min_cells || v.object).cloned().collect();
                let round = if p.tour_with_floor {
                    let mut r = if big.is_empty() { walls.clone() } else { big };
                    r.extend(pviews.iter().filter(|v| v.floor).cloned());
                    r
                } else if !big.is_empty() {
                    big
                } else if walls.is_empty() {
                    pviews.clone()
                } else {
                    walls
                };
                // keep to the plan: planned again at every stop its first stop flipped side to side (224112, 500-570 s)
                let planned = (p.tour_replan > 0.0 && now - self.tour_planned_at < p.tour_replan)
                    .then(|| {
                        self.tour_plan.iter().find_map(|t| round.iter().find(|v| dist(v.target, *t) <= TOUR_SAME).cloned())
                    })
                    .flatten();
                // the last plan's next stop, still unseen
                let kept = self.tour_plan.first().and_then(|t| round.iter().find(|v| dist(v.target, *t) <= TOUR_SAME).cloned());
                let gain = (p.tour_gain_radius > 0.0)
                    .then(|| {
                        let paths = input.map.map(|m| CoarsePaths::new(m, p.explore.free_threshold, TOUR_CELLS));
                        let pose = (robot.x, robot.y, robot.yaw);
                        let pool = if p.tour_floor_weight > 0.0 { &pviews } else { &round };
                        gain_first(pool, pose, p.turn_weight, paths.as_ref(), p.tour_gain_radius, p.tour_gain_cost, p.tour_floor_weight)
                            .map(|i| pool[i].clone())
                    })
                    .flatten();
                gain.or(planned).or_else(|| {
                    let paths = input.map.map(|m| CoarsePaths::new(m, p.explore.free_threshold, TOUR_CELLS));
                    let order = tour_order(&round, (robot.x, robot.y, robot.yaw), p.turn_weight, paths.as_ref());
                    let first = order.first().map(|&i| round[i].clone());
                    let keep = kept.filter(|k| p.tour_keep > 0.0 && first.as_ref().is_some_and(|f| k.distance <= f.distance + p.tour_keep));
                    self.tour_plan = order.iter().map(|&i| round[i].target).collect();
                    if let Some(k) = &keep {
                        self.tour_plan.insert(0, k.target);
                    }
                    self.tour_planned_at = now;
                    keep.or(first)
                })
            } {
                out.push(Action::Info(format!(
                    "new goal ({:.2}, {:.2}) camera view of {} unseen {} cells at ({:.2}, {:.2}), {:.1} m away (first of a {}-view tour)",
                    v.x,
                    v.y,
                    v.cells,
                    if v.floor { "floor" } else { "wall" },
                    v.target.0,
                    v.target.1,
                    v.distance,
                    views.len().min(TOUR_MAX)
                )));
                ((v.x, v.y), v.yaw, Some(v.target), GoalKind::View)
            } else if let Some(f) =
                select_goal_with_heading(&deferred, &blacklist, &p.explore, (robot.x, robot.y), robot.yaw, p.turn_weight)
            {
                let yaw = (f.centroid.1 - f.goal.1).atan2(f.centroid.0 - f.goal.0);
                out.push(Action::Info(format!(
                    "new goal ({:.2}, {:.2}) yaw={yaw:.2}, frontier {:.1} m passed before and left for last, free-space path {:.1} m",
                    f.goal.0, f.goal.1, f.size_m, f.distance
                )));
                (f.goal, yaw, None, GoalKind::Frontier)
            } else if self.spins_left > 0 && now - *self.first_decide.get_or_insert(now) < p.spin_grace {
                // the map is still coming in: wait for it before turning
                self.set_viz(frontiers, views);
                return;
            } else if self.spins_left > 0 {
                // Standing still, SLAM adds no keyframes and the map never grows, so the explorer would wait
                // forever (field run 20261118_184838 sat 75 s at the start). Turn in place to see more.
                self.spins_left -= 1;
                let yaw = robot.yaw + 2.0 * std::f64::consts::FRAC_PI_3;
                out.push(Action::Info(format!(
                    "nothing to explore yet: turning in place to look around ({} turns left)",
                    self.spins_left
                )));
                ((robot.x, robot.y), yaw, None, GoalKind::Turn)
            } else if p.idle_fallback
                && let Some(f) = self.idle_fallback_pick(&frontiers, robot, &p)
            {
                let yaw = (f.centroid.1 - f.goal.1).atan2(f.centroid.0 - f.goal.0);
                out.push(Action::Info(format!(
                    "idle fallback: new goal ({:.2}, {:.2}) yaw={yaw:.2}, frontier {:.1} m, free-space path {:.1} m; \
                     ignored bans with one failure and recent switches",
                    f.goal.0, f.goal.1, f.size_m, f.distance
                )));
                (f.goal, yaw, None, GoalKind::Frontier)
            } else if p.patrol
                && frontiers.is_empty()
                && let Some(v) = self.patrol_pick(input.map, input.markers, robot, now, &blacklist)
            {
                self.patrolled.push((v.target, now + p.patrol_cooldown));
                out.push(Action::Info(format!(
                    "new goal ({:.2}, {:.2}) patrol: wall at ({:.2}, {:.2}) seen from few directions, {:.1} m away",
                    v.x, v.y, v.target.0, v.target.1, v.distance
                )));
                ((v.x, v.y), v.yaw, None, GoalKind::View)
            } else {
                if !self.finished_exploring {
                    out.push(Action::Info(format!(
                        "no reachable frontiers or unseen walls ({} wall cells seen); waiting for map updates / blacklist expiry",
                        self.coverage.seen_count()
                    )));
                    self.finished_exploring = true;
                }
                self.set_viz(frontiers, views);
                return;
            }
        };
        self.set_viz(frontiers, views);
        let (goal, yaw, view_target, kind) = choice;
        self.finished_exploring = false;
        if kind != GoalKind::Turn {
            self.spins_left = p.look_around_turns;
        }
        // a preempted goal is simply replaced: the navigator aborts it when it takes the new one,
        // and its result no longer matches the active goal, so it is not blacklisted
        self.pending_next = None;
        self.active = Some(Active {
            goal,
            kind,
            frontier_missing: 0,
            view_target,
            approach: approach_goal.map(|(vp, key, _)| (key, vp.slot)),
            bumps: 0,
            accepted: false,
            started: now,
            start_dist: robot.distance_to(goal.0, goal.1),
            progress_pose: (robot.x, robot.y, robot.yaw),
            last_progress: now,
            closest: robot.distance_to(goal.0, goal.1),
            last_closer: now,
            cancelling: false,
            cancel_ok: false,
        });
        let s = &mut self.stats;
        s.sent += 1;
        match kind {
            GoalKind::Frontier => s.sent_frontier += 1,
            GoalKind::View => s.sent_view += 1,
            GoalKind::Turn => s.sent_turn += 1,
            GoalKind::Approach => s.sent_approach += 1,
        }
        if let Some((current, _)) = preempt {
            s.switched += 1;
            self.recent.push((current, now));
        }
        out.push(Action::SendGoal(GoalRequest {
            x: goal.0,
            y: goal.1,
            yaw,
            // the lidar sees all round: no stop to turn to a heading at a frontier
            xy_only: kind == GoalKind::Frontier,
            kind,
            preempts: preempt.is_some() || approach_goal.is_some_and(|(_, _, replace)| replace),
        }));
    }

    /// the no-goal fallback: frontiers that pass the bans on spots with two or more failures, ignoring
    /// the other bans and the recent switches
    fn idle_fallback_pick<'a>(&self, frontiers: &'a [Frontier], robot: Pose2, p: &ExplorerParams) -> Option<&'a Frontier> {
        let r = p.explore.blacklist_radius;
        let kept: Vec<(f64, f64)> = self
            .blacklist
            .iter()
            .map(|(goal, _)| *goal)
            .filter(|goal| self.strikes.iter().find(|(g, _)| dist(*g, *goal) < r).is_some_and(|(_, n)| *n >= 2))
            .collect();
        select_goal_with_heading(frontiers, &kept, &p.explore, (robot.x, robot.y), robot.yaw, p.turn_weight)
    }

    /// the patrol goal: a wall cell off cooldown, banned and in zone are skipped
    fn patrol_pick(
        &self,
        map: Option<&Grid>,
        hints: &[MarkerHint],
        robot: Pose2,
        now: f64,
        blacklist: &[(f64, f64)],
    ) -> Option<View> {
        let (m, cp) = (map?, self.p.coverage.as_ref()?);
        let r = self.p.explore.blacklist_radius;
        let from = self.reached.last().copied().unwrap_or((robot.x, robot.y));
        let markers: Vec<(f64, f64)> = hints.iter().map(|h| (h.x, h.y)).collect();
        let skip = |pt: (f64, f64)| {
            self.patrolled.iter().any(|(c, until)| now < *until && dist(*c, pt) < 0.05)
                || blacklist.iter().any(|b| dist(*b, pt) <= r)
                || self.zones.iter().any(|(z, r, _)| dist(*z, pt) <= *r)
                || self.in_region(pt)
        };
        self.coverage.patrol_view(m, (robot.x, robot.y), from, &markers, &skip, cp)
    }

    fn set_viz(&mut self, frontiers: Vec<Frontier>, views: Vec<View>) {
        self.frontiers = frontiers;
        self.views = views;
        self.viz_seq += 1;
    }
}

/// lethal cost in the team7 global costmap: the robot's centre does not fit there
const LETHAL: i8 = 100;
/// m: a view this close to a reachable cell counts as reachable (views stand by walls)
const REACH_SLACK: f64 = 0.15;

/// cells within `r` m of `pt` (in the grid)
fn near_cells(g: &Grid, pt: (f64, f64), r: f64) -> Vec<Cell> {
    let n = (r / g.meta.resolution).ceil() as i64;
    let Some(c) = g.world_to_cell(pt.0, pt.1) else { return Vec::new() };
    let (w, h) = (g.meta.width as i64, g.meta.height as i64);
    let mut out = Vec::new();
    for dy in -n..=n {
        for dx in -n..=n {
            let (x, y) = (c.x as i64 + dx, c.y as i64 + dy);
            if dx * dx + dy * dy <= n * n && (0..w).contains(&x) && (0..h).contains(&y) {
                out.push(Cell { x: x as u32, y: y as u32 });
            }
        }
    }
    out
}

/// flood from the robot through known cells under LETHAL, one flag per cell (row major). None when the robot
/// has no such cell within 0.3 m (no filter then)
fn reachable(g: &Grid, robot: (f64, f64)) -> Option<Vec<bool>> {
    let (w, h) = (g.meta.width as i64, g.meta.height as i64);
    let pass = |c: Cell| (0..LETHAL).contains(&g.get(c));
    let mut ok = vec![false; (w * h) as usize];
    let mut q: std::collections::VecDeque<Cell> = near_cells(g, robot, 0.3).into_iter().filter(|&c| pass(c)).collect();
    if q.is_empty() {
        return None;
    }
    for c in &q {
        ok[(c.y as i64 * w + c.x as i64) as usize] = true;
    }
    while let Some(c) = q.pop_front() {
        for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
            let (x, y) = (c.x as i64 + dx, c.y as i64 + dy);
            if !(0..w).contains(&x) || !(0..h).contains(&y) || ok[(y * w + x) as usize] {
                continue;
            }
            let n = Cell { x: x as u32, y: y as u32 };
            if pass(n) {
                ok[(y * w + x) as usize] = true;
                q.push_back(n);
            }
        }
    }
    Some(ok)
}

/// Cells reachable from `goal` through costmap cells below `thr` (clear of obstacles by a margin).
/// None when that region reaches the robot (the goal is in reachable space). Keys are cell
/// indices in world units of the grid resolution (floor(x / res)).
fn cut_off_region(g: &Grid, goal: (f64, f64), robot: (f64, f64), thr: i8, max_cells: usize) -> Option<std::collections::HashSet<(i64, i64)>> {
    let res = g.meta.resolution;
    let start = g.world_to_cell(goal.0, goal.1)?;
    let target = g.world_to_cell(robot.0, robot.1)?;
    let pass = |c: Cell| (0..thr).contains(&g.get(c));
    let mut seen = std::collections::HashSet::new();
    let mut q = std::collections::VecDeque::from([start]);
    seen.insert((start.x, start.y));
    while let Some(c) = q.pop_front() {
        if c == target {
            return None;
        }
        // the search was too big to finish: that does not show the region is cut off, so ban nothing
        // (a 40000-cell region was banned for a whole mission on a partial search in run 153117)
        if seen.len() >= max_cells {
            return None;
        }
        for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
            if let Some(n) = g.cell_checked(c.x as i64 + dx, c.y as i64 + dy)
                && pass(n)
                && seen.insert((n.x, n.y))
            {
                q.push_back(n);
            }
        }
    }
    Some(
        seen.into_iter()
            .map(|(x, y)| {
                let (wx, wy) = g.cell_to_world(Cell { x, y });
                ((wx / res).floor() as i64, (wy / res).floor() as i64)
            })
            .collect(),
    )
}

/// most views a tour orders (the nearest by the greedy cost). 40 kept every tour to the robot's end of the room (lab
/// sim: all 40 of 40 tours at the cap, the far half never in the plan), so the whole list, within reason
const TOUR_MAX: usize = 200;

/// map cells per side of a tour cell: 4 at 0.04 m is 0.16 m, ~8k cells for the lab, a few ms for a 200-stop tour
const TOUR_CELLS: usize = 4;

/// Path lengths over a coarse copy of the map, for ordering a tour: a straight line from a view on one side of a desk
/// row to one on the other was 2 m, the drive 10 m, and the tour crossed the room back and forth (lab_plus sim).
/// A coarse cell is open when none of its map cells is occupied and one is known free.
struct CoarsePaths {
    w: usize,
    h: usize,
    size: f64,
    origin: (f64, f64),
    open: Vec<bool>,
}

impl CoarsePaths {
    fn new(m: &Grid, free_threshold: i8, k: usize) -> Self {
        let (fw, fh) = (m.meta.width as usize, m.meta.height as usize);
        let (w, h) = (fw.div_ceil(k), fh.div_ceil(k));
        let (mut blocked, mut free) = (vec![false; w * h], vec![false; w * h]);
        for y in 0..fh {
            let row = &m.data[y * fw..(y + 1) * fw];
            for (x, &v) in row.iter().enumerate() {
                let c = (y / k) * w + x / k;
                if v >= free_threshold {
                    blocked[c] = true;
                } else if v >= 0 {
                    free[c] = true;
                }
            }
        }
        let open = blocked.iter().zip(&free).map(|(&b, &f)| f && !b).collect();
        let size = m.meta.resolution * k as f64;
        Self { w, h, size, origin: (m.meta.origin_x, m.meta.origin_y), open }
    }

    /// the open cell at or next to world point `p` (a view stands near a wall, its own cell may be blocked)
    fn cell(&self, p: (f64, f64)) -> Option<usize> {
        let (cx, cy) = (((p.0 - self.origin.0) / self.size).floor() as i64, ((p.1 - self.origin.1) / self.size).floor() as i64);
        (0..=2i64).find_map(|r| {
            (-r..=r).flat_map(|dy| (-r..=r).map(move |dx| (dx, dy))).find_map(|(dx, dy)| {
                let (x, y) = (cx + dx, cy + dy);
                let ok = x >= 0 && y >= 0 && (x as usize) < self.w && (y as usize) < self.h;
                let i = ok.then(|| y as usize * self.w + x as usize)?;
                self.open[i].then_some(i)
            })
        })
    }

    /// path length (m) from `from` to every cell, f64::INFINITY where there is none: Dijkstra with a bucket queue,
    /// steps of 2 (straight) and 3 (diagonal) half cells
    fn from(&self, from: usize) -> Vec<f64> {
        let mut d = vec![u32::MAX; self.w * self.h];
        let mut buckets: Vec<Vec<usize>> = vec![vec![from]];
        d[from] = 0;
        let mut c = 0usize;
        while c < buckets.len() {
            while let Some(i) = buckets[c].pop() {
                if d[i] as usize != c {
                    continue;
                }
                let (x, y) = ((i % self.w) as i64, (i / self.w) as i64);
                for (dx, dy, step) in [(1, 0, 2), (-1, 0, 2), (0, 1, 2), (0, -1, 2), (1, 1, 3), (1, -1, 3), (-1, 1, 3), (-1, -1, 3)] {
                    let (nx, ny) = (x + dx, y + dy);
                    if nx < 0 || ny < 0 || nx as usize >= self.w || ny as usize >= self.h {
                        continue;
                    }
                    let j = ny as usize * self.w + nx as usize;
                    // a diagonal step only between two open sides: no squeezing through a corner
                    let corner = dx != 0 && dy != 0 && !(self.open[y as usize * self.w + nx as usize] && self.open[ny as usize * self.w + x as usize]);
                    let nd = c as u32 + step;
                    if self.open[j] && !corner && nd < d[j] {
                        d[j] = nd;
                        if buckets.len() <= nd as usize {
                            buckets.resize_with(nd as usize + 1, Vec::new);
                        }
                        buckets[nd as usize].push(j);
                    }
                }
            }
            c += 1;
        }
        d.into_iter().map(|v| if v == u32::MAX { f64::INFINITY } else { v as f64 * 0.5 * self.size }).collect()
    }
}

/// Index of the first stop of a short open tour through the views, from the robot's pose. Picking the cheapest
/// next view each time left far patches behind and doubled back for them (lab sim: walls crawled, a pillar face
/// reached last); a tour plans the whole round. Leg cost: straight distance + `turn_weight` * the turn from the
/// heading the last stop ended at (its view yaw) to the leg, + the turn at the stop to its view yaw. The order
/// starts nearest neighbour and improves by 2-opt over a precomputed (direction dependent) leg matrix. `views` comes
/// sorted by the greedy cost: the first TOUR_MAX are toured. With `paths` a leg's distance is the path round walls
/// and desks; a stop with no path costs 3x the straight line, so it goes last rather than out of the tour.
#[cfg(test)]
fn tour_first(views: &[View], robot: (f64, f64, f64), turn_weight: f64, paths: Option<&CoarsePaths>) -> Option<usize> {
    tour_order(views, robot, turn_weight, paths).first().copied()
}

/// the view with the most unseen wall cells round it (its section, within `radius`) per metre of cost: path length
/// (3x the straight line without a path), `turn_weight` per rad of turning, `stop_cost` for stopping there
fn gain_first(
    views: &[View],
    robot: (f64, f64, f64),
    turn_weight: f64,
    paths: Option<&CoarsePaths>,
    radius: f64,
    stop_cost: f64,
    floor_weight: f64,
) -> Option<usize> {
    let worth = |w: &View| if w.floor { floor_weight * w.cells as f64 } else { w.cells as f64 };
    let turn = |a: f64, b: f64| (b - a).sin().atan2((b - a).cos()).abs();
    let field = paths.and_then(|pp| pp.cell((robot.0, robot.1)).map(|c| pp.from(c)));
    let score = |v: &View| {
        let section: f64 = views.iter().filter(|w| dist(w.target, v.target) <= radius).map(worth).sum();
        let straight = (v.x - robot.0).hypot(v.y - robot.1);
        let walked = match (paths, field.as_ref()) {
            (Some(pp), Some(f)) => pp.cell((v.x, v.y)).map(|c| f[c]).filter(|d| d.is_finite()).map_or(3.0 * straight, |d| d.max(straight)),
            _ => straight,
        };
        let heading = if straight > 1e-6 { (v.y - robot.1).atan2(v.x - robot.0) } else { robot.2 };
        section / (walked + turn_weight * (turn(robot.2, heading) + turn(heading, v.yaw)) + stop_cost)
    };
    (0..views.len()).max_by(|&a, &b| score(&views[a]).total_cmp(&score(&views[b])))
}

/// m: an approach_once look counts done only when it ended this near the marker's estimate (the 1 m visit rule)
const ONCE_NEAR: f64 = 1.5;
/// a frontier cell counts as this many cells of work: the unknown behind it is more than its edge
/// m around a goal the robot never came closer to
const UNREACHABLE_RADIUS: f64 = 1.5;
const REGION_FRONTIER_WEIGHT: f64 = 3.0;
/// an unswept floor cell counts this much: walls first, as the tour takes them
const REGION_FLOOR_WEIGHT: f64 = 0.1;

/// m: a view whose wall target is this close to a planned stop is that stop (targets move a little as the map grows)
const TOUR_SAME: f64 = 0.3;

/// the tour's stops in order (indices into `views`, at most TOUR_MAX)
fn tour_order(views: &[View], robot: (f64, f64, f64), turn_weight: f64, paths: Option<&CoarsePaths>) -> Vec<usize> {
    let n = views.len().min(TOUR_MAX);
    if n <= 1 {
        return (0..n).collect();
    }
    let turn = |a: f64, b: f64| (b - a).sin().atan2((b - a).cos()).abs();
    // pose before each stop: robot for the start (index n), the view pose for a stop
    let pose = |i: usize| if i == n { robot } else { (views[i].x, views[i].y, views[i].yaw) };
    let m = n + 1;
    // path lengths from each stop (and the robot) to each stop's cell
    let cells: Option<Vec<Option<usize>>> = paths.map(|pp| (0..m).map(|i| pp.cell((pose(i).0, pose(i).1))).collect());
    let walked: Option<Vec<Vec<f64>>> = paths.zip(cells.as_ref()).map(|(pp, cells)| {
        cells
            .iter()
            .map(|c| match c {
                Some(c) => {
                    let field = pp.from(*c);
                    cells[..n].iter().map(|t| t.map_or(f64::INFINITY, |t| field[t])).collect()
                }
                None => vec![f64::INFINITY; n],
            })
            .collect()
    });
    let mut legs = vec![0.0; m * m];
    for from in 0..m {
        for to in 0..n {
            let (a, b) = (pose(from), pose(to));
            let straight = (b.0 - a.0).hypot(b.1 - a.1);
            let d = match &walked {
                Some(wk) if wk[from][to].is_finite() => wk[from][to].max(straight),
                Some(_) => 3.0 * straight,
                None => straight,
            };
            let heading = if straight > 1e-6 { (b.1 - a.1).atan2(b.0 - a.0) } else { a.2 };
            legs[from * m + to] = d + turn_weight * (turn(a.2, heading) + turn(heading, b.2));
        }
    }
    let leg = |from: usize, to: usize| legs[from * m + to];
    let mut order: Vec<usize> = Vec::with_capacity(n);
    let mut left: Vec<usize> = (0..n).collect();
    let mut at = n;
    while !left.is_empty() {
        let Some((k, _)) = left.iter().enumerate().map(|(k, &j)| (k, leg(at, j))).min_by(|a, b| a.1.total_cmp(&b.1)) else {
            break;
        };
        at = left.swap_remove(k);
        order.push(at);
    }
    // 2-opt, each reversal priced from prefix sums of the legs both ways: the whole route summed per try was
    // n^3 and the slowest part of a decision on a big map
    let sums = |o: &[usize]| {
        let (mut fwd, mut bwd) = (vec![0.0; n], vec![0.0; n]);
        for k in 1..n {
            fwd[k] = fwd[k - 1] + leg(o[k - 1], o[k]);
            bwd[k] = bwd[k - 1] + leg(o[k], o[k - 1]);
        }
        (fwd, bwd)
    };
    let (mut fwd, mut bwd) = sums(&order);
    for _ in 0..10 {
        let mut improved = false;
        for i in 0..n - 1 {
            for j in i + 1..n {
                let prev = if i == 0 { n } else { order[i - 1] };
                let (a, b) = (order[i], order[j]);
                let mut delta = leg(prev, b) - leg(prev, a) + (bwd[j] - bwd[i]) - (fwd[j] - fwd[i]);
                if j + 1 < n {
                    let next = order[j + 1];
                    delta += leg(a, next) - leg(b, next);
                }
                if delta < -1e-9 {
                    order[i..=j].reverse();
                    (fwd, bwd) = sums(&order);
                    improved = true;
                }
            }
        }
        if !improved {
            break;
        }
    }
    order
}

/// m: bumper marks this close join into one pane when a third lines up with them
const PANE_JOIN: f64 = 1.0;
/// m: how far off the line through two marks a third may be to count as the same pane
const PANE_OFF_LINE: f64 = 0.08;

/// Segments between bumper marks that line up: glass is a line the lidar does not see, and the robot hit it again
/// 0.4 m along after each single-cell mark, re-planning past it (lab sim: 6 bumps on the west glass per run, the
/// views it chased stood in the corridor behind). A pair under PANE_JOIN apart joins when a third mark within
/// PANE_JOIN of either lies within PANE_OFF_LINE of their line; two lone bumps (chair legs either side of an aisle)
/// do not seal anything
fn mark_panes(marks: &[(f64, f64)]) -> Vec<((f64, f64), (f64, f64))> {
    let mut out = Vec::new();
    for (i, &a) in marks.iter().enumerate() {
        for &b in &marks[i + 1..] {
            let d = dist(a, b);
            if !(1e-6..=PANE_JOIN).contains(&d) {
                continue;
            }
            let (ux, uy) = ((b.0 - a.0) / d, (b.1 - a.1) / d);
            let third = marks.iter().any(|&c| {
                c != a
                    && c != b
                    && (dist(c, a) <= PANE_JOIN || dist(c, b) <= PANE_JOIN)
                    && ((c.0 - a.0) * uy - (c.1 - a.1) * ux).abs() <= PANE_OFF_LINE
            });
            if third {
                out.push((a, b));
            }
        }
    }
    out
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

/// m of arc round `centre` from the robot to `target` going the `sweep` way (+1 counterclockwise), at the robot's
/// radius (at least 1 m). A view just behind (up to 0.3 rad, the robot passed it) costs nothing, one further behind
/// almost a whole lap
fn perimeter_arc(centre: (f64, f64), robot: (f64, f64), target: (f64, f64), sweep: f64) -> f64 {
    const BEHIND: f64 = 0.3;
    let d = sweep * (polar(centre, target) - polar(centre, robot));
    let d = d.sin().atan2(d.cos());
    let ahead = if d >= -BEHIND { d.max(0.0) } else { d + std::f64::consts::TAU };
    ahead * (robot.0 - centre.0).hypot(robot.1 - centre.1).max(1.0)
}

fn polar(centre: (f64, f64), p: (f64, f64)) -> f64 {
    (p.1 - centre.1).atan2(p.0 - centre.0)
}

/// middle of the known free cells' bounding box (the room as mapped so far)
fn free_centre(m: &Grid, free_threshold: i8) -> Option<(f64, f64)> {
    let w = m.meta.width as usize;
    let (mut x0, mut x1, mut y0, mut y1) = (usize::MAX, 0, usize::MAX, 0);
    for (i, &v) in m.data.iter().enumerate() {
        if v >= 0 && v < free_threshold {
            let (x, y) = (i % w, i / w);
            (x0, x1, y0, y1) = (x0.min(x), x1.max(x), y0.min(y), y1.max(y));
        }
    }
    (x0 <= x1).then(|| {
        let a = m.cell_to_world(Cell { x: x0 as u32, y: y0 as u32 });
        let b = m.cell_to_world(Cell { x: x1 as u32, y: y1 as u32 });
        ((a.0 + b.0) / 2.0, (a.1 + b.1) / 2.0)
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use tb4_core::grid::{Cell, GridMeta, UNKNOWN};

    #[test]
    fn perimeter_arc_counts_the_way_round_in_the_sweep_direction() {
        let c = (0.0, 0.0);
        let robot = (5.0, 0.0);
        let left = (0.0, 5.0); // a quarter turn counterclockwise
        let right = (0.0, -5.0);
        let quarter = 5.0 * std::f64::consts::FRAC_PI_2;
        assert!((perimeter_arc(c, robot, left, 1.0) - quarter).abs() < 1e-9);
        assert!((perimeter_arc(c, robot, right, 1.0) - 3.0 * quarter).abs() < 1e-9);
        assert!((perimeter_arc(c, robot, right, -1.0) - quarter).abs() < 1e-9);
        // just passed (0.2 rad behind): free, it is still beside the robot
        let passed = (5.0 * (-0.2f64).cos(), 5.0 * (-0.2f64).sin());
        assert_eq!(perimeter_arc(c, robot, passed, 1.0), 0.0);
        // near the centre the radius counts as 1 m
        assert!((perimeter_arc(c, (0.1, 0.0), (0.0, 0.1), 1.0) - std::f64::consts::FRAC_PI_2).abs() < 1e-9);
    }

    #[test]
    fn free_centre_is_the_middle_of_the_mapped_room() {
        let meta = GridMeta { width: 20, height: 10, resolution: 0.5, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, UNKNOWN);
        for y in 2..8u32 {
            for x in 4..16u32 {
                g.set(Cell { x, y }, 0);
            }
        }
        let (cx, cy) = free_centre(&g, 50).unwrap();
        assert!((cx - 5.0).abs() < 1e-9 && (cy - 2.5).abs() < 1e-9, "{cx} {cy}");
        assert!(free_centre(&Grid::filled(meta, UNKNOWN), 50).is_none());
    }

    #[test]
    fn bumps_in_a_line_join_into_a_pane_and_lone_ones_do_not() {
        // three bumps 0.45 m apart along glass at x = 0: two segments, the pane sealed from 3.4 to 4.3
        let glass = [(0.0, 3.4), (0.01, 3.85), (0.0, 4.3)];
        let panes = mark_panes(&glass);
        assert_eq!(panes.len(), 3, "{panes:?}");
        // a bump on a chair leg each side of a 0.7 m aisle: no third mark on their line, the aisle stays open
        assert!(mark_panes(&[(5.0, 2.0), (5.0, 2.7)]).is_empty());
        // three that do not line up (legs of a chair) stay single marks
        assert!(mark_panes(&[(5.0, 2.0), (5.4, 2.0), (5.2, 2.4)]).is_empty());
        // far apart in a line: separate bumps, no pane across the room
        assert!(mark_panes(&[(0.0, 0.0), (0.0, 3.0), (0.0, 6.0)]).is_empty());
    }

    #[test]
    fn gain_picks_the_big_unseen_section_over_the_sliver_next_door() {
        let v = |x: f64, cells: usize| View { x, y: 0.0, yaw: 0.0, target: (x, 1.0), cells, distance: 0.0, floor: false, object: false };
        // a 6-cell sliver 0.5 m ahead, a 3 x 40 cell wall section 6 m ahead
        let views = [v(0.5, 6), v(6.0, 40), v(6.8, 40), v(7.6, 40)];
        let robot = (0.0, 0.0, 0.0);
        assert_eq!(tour_first(&views, robot, 0.5, None), Some(0), "the round starts next door");
        let first = gain_first(&views, robot, 0.5, None, 2.0, 2.0, 0.0).unwrap();
        assert!(first >= 1, "picked {first}");
        // alone, the sliver is still taken
        assert_eq!(gain_first(&views[..1], robot, 0.5, None, 2.0, 2.0, 0.0), Some(0));
        assert_eq!(gain_first(&[], robot, 0.5, None, 2.0, 2.0, 0.0), None);
    }

    #[test]
    fn the_view_tour_goes_round_a_wall_not_through_it() {
        // 10 x 6 m room, a wall from the south up to y = 4.5 at x = 5. Robot at (4, 1) facing east: B at (5.5, 1) is
        // 1.5 m straight ahead but ~8 m round the wall's end, A at (2, 1) 2 m behind
        let meta = GridMeta { width: 250, height: 150, resolution: 0.04, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 0);
        for y in 0..113u32 {
            for x in 124..127u32 {
                g.set(Cell { x, y }, 100);
            }
        }
        let v = |x: f64, y: f64| View { x, y, yaw: 0.0, target: (x, y + 0.5), cells: 20, distance: 0.0, floor: false, object: false };
        let views = [v(5.5, 1.0), v(2.0, 1.0)];
        let robot = (4.0, 1.0, 0.0);
        // straight lines: B first (just ahead, through the wall), then back to A
        assert_eq!(tour_first(&views, robot, 0.5, None), Some(0));
        // paths: A on this side first, then round the wall's end to B once
        let paths = CoarsePaths::new(&g, 50, TOUR_CELLS);
        assert_eq!(tour_first(&views, robot, 0.5, Some(&paths)), Some(1));
        let d = paths.from(paths.cell((4.0, 1.0)).unwrap())[paths.cell((5.5, 1.0)).unwrap()];
        assert!((7.0..9.5).contains(&d), "path round the wall {d}");
    }

    #[test]
    fn the_view_tour_takes_the_one_behind_before_running_off_ahead() {
        let v = |x: f64| View { x, y: 0.0, yaw: 0.0, target: (x + 0.5, 0.0), cells: 20, distance: x.abs(), floor: false, object: false };
        // sorted by the greedy cost: 1 m ahead first, the one 1.2 m behind (a half turn) after the far one
        let views = [v(1.0), v(6.0), v(-1.2)];
        assert_eq!(tour_first(&views, (0.0, 0.0, 0.0), 0.5, None), Some(2), "behind first, then the two ahead in one run");
        assert_eq!(tour_first(&views[..1], (0.0, 0.0, 0.0), 0.5, None), Some(0));
        assert_eq!(tour_first(&[], (0.0, 0.0, 0.0), 0.5, None), None);
    }

    /// 4 x 4 m known free square in an 8 x 8 m unknown map, walls on the left and bottom
    fn map() -> Grid {
        let meta = GridMeta { width: 80, height: 80, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, UNKNOWN);
        for y in 0..40 {
            for x in 0..40 {
                g.set(Cell { x, y }, 0);
            }
        }
        for i in 0..40 {
            g.set(Cell { x: 0, y: i }, 100);
            g.set(Cell { x: i, y: 0 }, 100);
        }
        g
    }

    fn params() -> ExplorerParams {
        ExplorerParams { coverage: None, ..ExplorerParams::default() }
    }

    fn input(g: &Grid, robot: Pose2, result: Option<((f64, f64), NavStatus)>, now: f64) -> TickInput<'_> {
        TickInput { costmap: Some(g), costmap_stamp: now, map: Some(g), robot: Ok(robot), result, done: false, markers: &[] }
    }

    fn sent(actions: &[Action]) -> Option<GoalRequest> {
        actions.iter().find_map(|a| match a {
            Action::SendGoal(r) => Some(*r),
            _ => None,
        })
    }

    #[test]
    fn sends_xy_only_frontier_goal_and_chains_after_success() {
        let g = map();
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let r = Pose2::new(1.0, 1.0, 0.0);
        let goal = sent(&e.tick(0.0, input(&g, r, None, 0.0))).expect("first goal");
        assert!(goal.xy_only && goal.kind == GoalKind::Frontier);
        // not accepted yet: no second goal while one is active
        assert!(sent(&e.tick(1.0, input(&g, r, None, 1.0))).is_none());
        e.goal_accepted((goal.x, goal.y));
        // success: the next goal goes out in the same tick, no retry delay
        let next = e.tick(2.0, input(&g, r, Some(((goal.x, goal.y), NavStatus::Succeeded)), 2.0));
        assert!(sent(&next).is_some());
        assert_eq!(e.stats().succeeded, 1);
    }

    /// 5 x 1.9 m known free strip in a 6 x 6 m map, walls on the bottom and left: frontiers at its far end and top side
    fn strip_map() -> Grid {
        let meta = GridMeta { width: 120, height: 120, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, UNKNOWN);
        for y in 1..40 {
            for x in 1..100 {
                g.set(Cell { x, y }, 0);
            }
        }
        for i in 0..120 {
            g.set(Cell { x: 0, y: i }, 100);
            g.set(Cell { x: i, y: 0 }, 100);
        }
        g
    }

    #[test]
    fn lookahead_picks_the_next_goal_half_way_and_sends_it_on_success() {
        let g = strip_map();
        let mut e = ExplorerPolicy::new(ExplorerParams { lookahead: true, ..params() }, 0.0);
        let r = Pose2::new(1.0, 1.0, 0.0);
        let goal = sent(&e.tick(0.0, input(&g, r, None, 0.0))).expect("first goal");
        e.goal_accepted((goal.x, goal.y));
        // 60 % of the way there: the next goal is picked and stored, nothing is sent
        let at = |f: f64| Pose2::new(r.x + f * (goal.x - r.x), r.y + f * (goal.y - r.y), 0.0);
        assert!(sent(&e.tick(1.0, input(&g, at(0.6), None, 1.0))).is_none());
        let pending = e.pending_next.map(|p| p.0).expect("next goal picked");
        assert!(dist(pending, (goal.x, goal.y)) > 0.5);
        // success: the picked goal goes out in the same tick
        let done = Some(((goal.x, goal.y), NavStatus::Succeeded));
        let next = sent(&e.tick(2.0, input(&g, at(0.6), done, 2.0))).expect("next goal sent at once");
        assert_eq!((next.x, next.y), pending);
        assert_eq!(e.stats().lookahead_chained, 1);
        assert!(e.pending_next.is_none());
    }

    #[test]
    fn without_lookahead_nothing_is_picked_early() {
        let g = strip_map();
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let r = Pose2::new(1.0, 1.0, 0.0);
        let goal = sent(&e.tick(0.0, input(&g, r, None, 0.0))).expect("first goal");
        e.goal_accepted((goal.x, goal.y));
        let at = |f: f64| Pose2::new(r.x + f * (goal.x - r.x), r.y + f * (goal.y - r.y), 0.0);
        assert!(sent(&e.tick(1.0, input(&g, at(0.6), None, 1.0))).is_none());
        assert!(e.pending_next.is_none());
        let done = Some(((goal.x, goal.y), NavStatus::Succeeded));
        assert!(sent(&e.tick(2.0, input(&g, at(0.6), done, 2.0))).is_some());
        assert_eq!(e.stats().lookahead_chained, 0);
    }

    #[test]
    fn a_cut_off_region_is_banned_like_fog_and_the_robot_side_is_not() {
        use tb4_core::grid::GridMeta;
        // 6 x 4 m, wall at x = 3 m with a gap too narrow to pass cleanly (cost 96 >= 95)
        let meta = GridMeta { width: 120, height: 80, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 0);
        for y in 0..80 {
            g.set(Cell { x: 60, y }, if (38..42).contains(&y) { 96 } else { 100 });
        }
        let robot = (1.0, 2.0);
        let outside = cut_off_region(&g, (5.0, 2.0), robot, 95, 40_000).expect("cut off");
        let key = |x: f64, y: f64| ((x / 0.05).floor() as i64, (y / 0.05).floor() as i64);
        assert!(outside.contains(&key(5.5, 3.5)) && outside.contains(&key(3.2, 0.2)));
        assert!(!outside.contains(&key(1.0, 2.0)) && !outside.contains(&key(2.5, 2.0)));
        // an abort on the robot's side bans no region
        assert!(cut_off_region(&g, (2.0, 1.0), robot, 95, 40_000).is_none());
    }

    #[test]
    fn aborts_in_one_area_grow_the_ban() {
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let base = e.params().abort_ban_radius;
        let g = map();
        let r = Pose2::new(1.0, 1.0, 0.0);
        let abort = |e: &mut ExplorerPolicy, at: (f64, f64), t: f64| {
            e.active = Some(Active {
                goal: at, kind: GoalKind::Frontier, frontier_missing: 0, view_target: None, approach: None, bumps: 0,
                accepted: true, started: t, progress_pose: (r.x, r.y, r.yaw), last_progress: t, closest: 9.0,
                last_closer: t, cancelling: false, cancel_ok: false, start_dist: 9.0,
            });
            e.tick(t, input(&g, r, Some((at, NavStatus::Aborted)), t));
        };
        abort(&mut e, (5.0, 5.0), 1.0);
        abort(&mut e, (6.0, 5.5), 2.0);
        abort(&mut e, (7.0, 6.0), 3.0);
        let radii: Vec<f64> = e.banned().iter().filter(|b| b.2).map(|b| b.1).collect();
        assert_eq!(radii, vec![base, 2.0 * base, 3.0 * base]);
        // far away: the base radius again
        abort(&mut e, (-20.0, -20.0), 4.0);
        assert_eq!(e.banned().iter().filter(|b| b.2).map(|b| b.1).next_back(), Some(base));
    }

    #[test]
    fn an_aborted_goal_bans_the_area_around_it() {
        let g = map();
        let r = Pose2::new(1.0, 1.0, 0.0);
        // all goals the policy offers on this map, without any ban
        let mut free = ExplorerPolicy::new(params(), 0.0);
        let first = sent(&free.tick(0.0, input(&g, r, None, 0.0))).unwrap();
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let goal = sent(&e.tick(0.0, input(&g, r, None, 0.0))).unwrap();
        assert_eq!((goal.x, goal.y), (first.x, first.y));
        e.goal_accepted((goal.x, goal.y));
        e.tick(1.0, input(&g, r, None, 1.0));
        let acts = e.tick(2.0, input(&g, r, Some(((goal.x, goal.y), NavStatus::Aborted)), 2.0));
        assert!(acts.iter().any(|a| matches!(a, Action::Info(t) if t.contains("no goals within"))));
        let radius = e.params().abort_ban_radius;
        for k in 3..200 {
            // a look-around turn in place is fine; a frontier or view goal must be outside the zone
            // the navigator accepts what it is sent (an unaccepted goal is dropped after ACCEPT_TIMEOUT)
            let next = sent(&e.tick(k as f64, input(&g, r, None, k as f64)));
            if let Some(n) = next {
                e.goal_accepted((n.x, n.y));
            }
            if let Some(next) = next
                && next.kind != GoalKind::Turn
            {
                assert!((next.x - goal.x).hypot(next.y - goal.y) > radius, "{next:?} too close to {goal:?}");
            }
        }
    }

    #[test]
    fn failure_waits_retry_delay_and_blacklists() {
        let g = map();
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let r = Pose2::new(1.0, 1.0, 0.0);
        let goal = sent(&e.tick(0.0, input(&g, r, None, 0.0))).unwrap();
        e.goal_accepted((goal.x, goal.y));
        let a = e.tick(1.0, input(&g, r, Some(((goal.x, goal.y), NavStatus::Aborted)), 1.0));
        assert!(sent(&a).is_none());
        assert_eq!(e.blacklist().count(), 1);
        assert!(sent(&e.tick(5.5, input(&g, r, None, 5.5))).is_none());
        let again = sent(&e.tick(6.5, input(&g, r, None, 6.5))).expect("goal after retry_delay");
        assert!((again.x - goal.x).hypot(again.y - goal.y) > e.params().explore.blacklist_radius);
    }

    #[test]
    fn repeated_failures_at_one_spot_ban_longer() {
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let d = e.params().blacklist_duration;
        e.ban((1.0, 1.0), 0.0);
        assert!((e.blacklist[0].1 - d).abs() < 1e-9);
        e.blacklist.clear();
        e.ban((1.1, 1.0), 100.0);
        assert!((e.blacklist[0].1 - (100.0 + 2.0 * d)).abs() < 1e-9);
        for t in 0..5 {
            e.ban((1.0, 1.1), 200.0 + t as f64);
        }
        let cap = e.params().blacklist_max_duration;
        assert!(e.blacklist.iter().all(|(_, until)| *until <= 204.0 + cap + 1e-9));
        // another spot starts at the base ban again
        e.ban((5.0, 5.0), 300.0);
        assert!((e.blacklist.last().unwrap().1 - (300.0 + d)).abs() < 1e-9);
    }

    #[test]
    fn a_pocket_behind_a_gap_too_narrow_is_not_reachable() {
        // free 4 x 2 m, a lethal wall at x = 2 m with a gap of `gap` cells (0.05 m each) at y = 1 m
        let room = |gap: u32| {
            let meta = GridMeta { width: 80, height: 40, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
            let mut g = Grid::filled(meta, 0);
            for y in 0..40 {
                if !(20..20 + gap).contains(&y) {
                    g.set(Cell { x: 40, y }, LETHAL);
                }
            }
            g
        };
        let at = |g: &Grid, ok: &[bool], x: f64, y: f64| {
            let c = g.world_to_cell(x, y).unwrap();
            ok[c.y as usize * g.meta.width as usize + c.x as usize]
        };
        let g = room(0);
        let ok = reachable(&g, (0.5, 1.0)).unwrap();
        assert!(at(&g, &ok, 1.5, 1.5) && !at(&g, &ok, 3.0, 1.0));
        let g = room(16);
        let ok = reachable(&g, (0.5, 1.0)).unwrap();
        assert!(at(&g, &ok, 3.0, 1.0));
    }

    #[test]
    fn wiggling_without_closing_in_is_given_up() {
        let g = map();
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let start = Pose2::new(1.0, 1.0, 0.0);
        let goal = sent(&e.tick(0.0, input(&g, start, None, 0.0))).unwrap();
        e.goal_accepted((goal.x, goal.y));
        // back and forth 0.3 m across the line to the goal: moving, never closer
        let (dx, dy) = (goal.x - start.x, goal.y - start.y);
        let n = dx.hypot(dy);
        let (px, py) = (-dy / n, dx / n);
        let mut cancelled = None;
        for k in 1..60 {
            let s = if k % 2 == 0 { 0.15 } else { -0.15 };
            let r = Pose2::new(start.x + px * s, start.y + py * s, (k as f64 * 0.5).sin());
            if e.tick(k as f64, input(&g, r, None, k as f64)).contains(&Action::Cancel(CancelReason::NoProgress)) {
                cancelled = Some(k);
                break;
            }
        }
        assert!(cancelled.is_some_and(|k| (30..=32).contains(&k)), "{cancelled:?}");
        // and nothing near that goal is picked again for the run
        assert!(e.unreachable.iter().any(|(z, r)| dist(*z, (goal.x, goal.y)) < 1e-9 && *r == UNREACHABLE_RADIUS));
        // driving at the goal steadily is never cut off
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let goal = sent(&e.tick(0.0, input(&g, start, None, 0.0))).unwrap();
        e.goal_accepted((goal.x, goal.y));
        let n = (goal.x - start.x).hypot(goal.y - start.y);
        for k in 1..(n / 0.02) as i32 {
            let f = 0.02 * k as f64 / n;
            let r = Pose2::new(start.x + (goal.x - start.x) * f, start.y + (goal.y - start.y) * f, 0.0);
            let a = e.tick(k as f64, input(&g, r, None, k as f64));
            assert!(!a.iter().any(|a| matches!(a, Action::Cancel(_))), "cancelled at {k}");
        }
    }

    #[test]
    fn no_progress_cancels_but_a_turn_counts_as_progress() {
        let g = map();
        // the closing check would end this turn-in-place goal at 30 s; this test is about movement
        let mut e = ExplorerPolicy::new(ExplorerParams { closing_timeout: 0.0, ..params() }, 0.0);
        let goal = sent(&e.tick(0.0, input(&g, Pose2::new(1.0, 1.0, 0.0), None, 0.0))).unwrap();
        e.goal_accepted((goal.x, goal.y));
        let mut t = 0.0;
        let mut yaw = 0.0;
        // turning 0.4 rad every 10 s: never stalls
        while t < 40.0 {
            t += 1.0;
            if t % 10.0 == 0.0 {
                yaw += 0.4;
            }
            let a = e.tick(t, input(&g, Pose2::new(1.0, 1.0, yaw), None, t));
            assert!(!a.iter().any(|a| matches!(a, Action::Cancel(_))), "cancelled at {t}");
        }
        // standing still: cancelled after progress_timeout
        let mut cancelled = None;
        for k in 1..20 {
            let a = e.tick(t + k as f64, input(&g, Pose2::new(1.0, 1.0, yaw), None, t + k as f64));
            if a.contains(&Action::Cancel(CancelReason::NoProgress)) {
                cancelled = Some(k);
                break;
            }
        }
        assert_eq!(cancelled, Some(16));
    }

    #[test]
    fn stale_costmap_pauses() {
        let g = map();
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let mut inp = input(&g, Pose2::new(1.0, 1.0, 0.0), None, 0.0);
        inp.costmap_stamp = -10.0;
        let a = e.tick(0.0, inp);
        assert!(sent(&a).is_none());
        assert!(a.iter().any(|a| matches!(a, Action::Warn(_))));
    }

    /// fully known free map with one unknown column on the east side: a single frontier
    fn one_frontier_map() -> Grid {
        let meta = GridMeta { width: 80, height: 80, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 0);
        for y in 0..80 {
            g.set(Cell { x: 79, y }, UNKNOWN);
        }
        g
    }

    #[test]
    fn idle_fallback_sends_goal_when_only_candidate_has_one_strike() {
        let g = one_frontier_map();
        let robot = Pose2::new(0.5, 0.5, 0.0);
        let p = ExplorerParams { look_around_turns: 0, idle_fallback: true, ..params() };
        let goal = find_frontiers(&g, (robot.x, robot.y), &p.explore)[0].goal;
        let mut e = ExplorerPolicy::new(p.clone(), 0.0);
        e.ban(goal, 0.0);
        assert_eq!(e.strikes.iter().map(|(_, n)| *n).collect::<Vec<_>>(), vec![1]);
        // fallback off: the banned spot is the only candidate and the explorer waits
        let mut off = ExplorerPolicy::new(ExplorerParams { idle_fallback: false, ..p.clone() }, 0.0);
        off.ban(goal, 0.0);
        let acts = off.tick(10.0, input(&g, robot, None, 10.0));
        assert!(sent(&acts).is_none());
        assert!(acts.iter().any(|a| matches!(a, Action::Info(t) if t.contains("waiting for map updates"))));
        // fallback on: one strike is ignored and the goal goes out, logged as an idle fallback
        let acts = e.tick(10.0, input(&g, robot, None, 10.0));
        let req = sent(&acts).expect("idle fallback goal");
        assert_eq!(req.kind, GoalKind::Frontier);
        assert!((req.x - goal.0).hypot(req.y - goal.1) < 1e-9);
        assert!(acts.iter().any(|a| matches!(a, Action::Info(t) if t.contains("idle fallback"))));
    }

    #[test]
    fn idle_fallback_keeps_spots_with_two_strikes_banned() {
        let g = one_frontier_map();
        let robot = Pose2::new(0.5, 0.5, 0.0);
        let p = ExplorerParams { look_around_turns: 0, ..params() };
        let goal = find_frontiers(&g, (robot.x, robot.y), &p.explore)[0].goal;
        let mut e = ExplorerPolicy::new(p, 0.0);
        e.ban(goal, 0.0);
        e.ban(goal, 0.0);
        let acts = e.tick(10.0, input(&g, robot, None, 10.0));
        assert!(sent(&acts).is_none(), "two failures keep the spot banned: {acts:?}");
    }

    #[test]
    fn look_around_turn_when_nothing_to_explore() {
        let meta = GridMeta { width: 40, height: 40, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let g = Grid::filled(meta, 0);
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let r = Pose2::new(1.0, 1.0, 0.0);
        let turn = sent(&e.tick(0.0, input(&g, r, None, 0.0))).unwrap();
        assert_eq!(turn.kind, GoalKind::Turn);
        assert!(!turn.xy_only);
        assert!((turn.yaw - 2.0 * std::f64::consts::FRAC_PI_3).abs() < 1e-9);
    }

    #[test]
    fn a_turn_in_place_that_fails_bans_nothing() {
        let meta = GridMeta { width: 40, height: 40, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let g = Grid::filled(meta, 0);
        let r = Pose2::new(1.0, 1.0, 0.0);
        // timed out (the robot never turned, as in a replay): cancelled after TURN_TIMEOUT, not the goal timeout
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let turn = sent(&e.tick(0.0, input(&g, r, None, 0.0))).unwrap();
        assert_eq!(turn.kind, GoalKind::Turn);
        e.goal_accepted((turn.x, turn.y));
        let mut cancelled_at = None;
        for k in 1..=80 {
            let t = k as f64 * 0.25;
            if e.tick(t, input(&g, r, None, t)).iter().any(|a| matches!(a, Action::Cancel(_))) {
                cancelled_at = Some(t);
                break;
            }
        }
        let at = cancelled_at.expect("the turn is given up");
        assert!(at <= TURN_TIMEOUT + 0.5 && at < params().goal_timeout, "cancelled at {at}");
        assert!(e.banned().is_empty(), "{:?}", e.banned());
        // aborted by the navigator
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let turn = sent(&e.tick(0.0, input(&g, r, None, 0.0))).unwrap();
        e.goal_accepted((turn.x, turn.y));
        e.set_abort_cause(Some("timeout".into()));
        e.tick(1.0, input(&g, r, Some(((turn.x, turn.y), NavStatus::Aborted)), 1.0));
        assert!(e.banned().is_empty(), "{:?}", e.banned());
    }

    #[test]
    fn a_frontier_goal_that_bumps_twice_is_given_up_and_banned() {
        let g = map();
        let r = Pose2::new(1.0, 1.0, 0.0);
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let goal = sent(&e.tick(0.0, input(&g, r, None, 0.0))).unwrap();
        assert_eq!(goal.kind, GoalKind::Frontier);
        e.goal_accepted((goal.x, goal.y));
        let cancels = |a: &[Action]| a.iter().any(|a| matches!(a, Action::Cancel(_)));
        e.set_marks(vec![(1.3, 1.0)]);
        assert!(!cancels(&e.tick(0.5, input(&g, r, None, 0.5))), "one bump keeps the goal");
        e.set_marks(vec![(1.3, 1.0), (1.3, 1.3)]);
        assert!(cancels(&e.tick(1.0, input(&g, r, None, 1.0))), "the second bump gives it up");
        assert!(e.banned().iter().any(|b| dist(b.0, (goal.x, goal.y)) < 1e-6), "and bans it: {:?}", e.banned());
    }

    #[test]
    fn frontier_goal_is_finished_while_its_frontier_is_open_then_switched_once_it_goes() {
        let mut g = map();
        let mut e = ExplorerPolicy::new(params(), 0.0);
        let goal = sent(&e.tick(0.0, input(&g, Pose2::new(1.0, 1.0, 0.0), None, 0.0))).unwrap();
        e.goal_accepted((goal.x, goal.y));
        // almost there but the frontier is still open: keep the goal (sim studio ping-pong)
        let near = Pose2::new(goal.x - 0.1, goal.y, 0.0);
        assert!(sent(&e.tick(1.0, input(&g, near, None, 1.0))).is_none(), "no switch while the frontier is open");
        assert_eq!(e.stats().switched, 0);
        // the frontier at the goal gets mapped (free all round it): switch on, and not back for a while
        let (cx, cy) = ((goal.x / 0.05) as i64, (goal.y / 0.05) as i64);
        for y in (cy - 30).max(1)..(cy + 30).min(80) {
            for x in (cx - 30).max(1)..(cx + 30).min(80) {
                g.set(Cell { x: x as u32, y: y as u32 }, 0);
            }
        }
        let mut next = None;
        for k in 2..5 {
            next = next.or(sent(&e.tick(k as f64, input(&g, near, None, k as f64))));
        }
        let next = next.expect("switch once the frontier is explored");
        assert!(next.preempts);
        assert_eq!(e.stats().switched, 1);
        assert!((next.x - goal.x).hypot(next.y - goal.y) > 0.5, "a different goal");
    }

    /// corridor y 1-2 m, known free from x = `west` to `east` (m), walls along it; `open_west` / `open_east`
    /// leave unknown past that end (a frontier), otherwise the end is walled
    fn corridor(west: f64, east: f64, open_west: bool, open_east: bool) -> Grid {
        let meta = GridMeta { width: 140, height: 60, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, UNKNOWN);
        let (x0, x1) = ((west / 0.05) as u32, (east / 0.05) as u32);
        for x in x0..x1 {
            for y in 20..40 {
                g.set(Cell { x, y }, 0);
            }
            g.set(Cell { x, y: 19 }, 100);
            g.set(Cell { x, y: 40 }, 100);
        }
        for y in 19..41 {
            if !open_west {
                g.set(Cell { x: x0, y }, 100);
            }
            if !open_east {
                g.set(Cell { x: x1 - 1, y }, 100);
            }
        }
        g
    }

    /// driving east to a frontier that gets mapped on the way; the only frontier left is behind the robot
    fn switch_behind(switch_max_turn: f64) -> (Option<GoalRequest>, u64) {
        let p = ExplorerParams { switch_max_turn, look_around_turns: 0, ..params() };
        let mut e = ExplorerPolicy::new(p, 0.0);
        let g = corridor(1.0, 5.0, false, true);
        let goal = sent(&e.tick(0.0, input(&g, Pose2::new(2.0, 1.5, 0.0), None, 0.0))).expect("east goal");
        assert!(goal.x > 3.5, "first goal is the east end: {goal:?}");
        e.goal_accepted((goal.x, goal.y));
        // half way, heading east: the east end is mapped and walled; the corridor turns out to go on west
        let g = corridor(0.5, 6.0, true, false);
        let robot = Pose2::new(3.0, 1.5, 0.0);
        let mut next = None;
        for k in 1..5 {
            next = next.or(sent(&e.tick(k as f64, input(&g, robot, None, k as f64))));
        }
        (next, e.stats().switched)
    }

    /// driving north-east to a frontier that gets mapped on the way, with frontiers left only far behind (west)
    /// and far ahead (east, further on the same way)
    fn switch_far(switch_max_extra: f64, open_east: bool) -> (Option<GoalRequest>, u64) {
        let p = ExplorerParams { switch_max_extra, look_around_turns: 0, ..params() };
        let mut e = ExplorerPolicy::new(p, 0.0);
        let g = corridor(2.5, 5.0, false, true);
        let goal = sent(&e.tick(0.0, input(&g, Pose2::new(2.8, 1.5, 0.0), None, 0.0))).expect("east goal");
        assert!(goal.x > 4.0, "first goal is the east end: {goal:?}");
        e.goal_accepted((goal.x, goal.y));
        // the east end is mapped on the way; the corridor goes on far west, or far east
        let g = if open_east { corridor(2.5, 6.9, false, true) } else { corridor(0.1, 6.0, true, false) };
        // robot faces the far frontier's side so the heading limit (switch_max_turn) is not what decides
        let robot = Pose2::new(3.0, 1.5, if open_east { 0.0 } else { std::f64::consts::PI });
        let mut next = None;
        for k in 1..5 {
            next = next.or(sent(&e.tick(k as f64, input(&g, robot, None, k as f64))));
        }
        (next, e.stats().switched)
    }

    #[test]
    fn a_small_frontier_the_robot_waited_next_to_is_skipped() {
        // a 1 m wide corridor open to the east: a small frontier that stays open however long the robot stands by it
        let g = corridor(1.0, 5.0, false, true);
        let robot = Pose2::new(3.6, 1.5, 0.0);
        let run = |trail_skip_size: f64| {
            let mut e = ExplorerPolicy::new(ExplorerParams { trail_skip_size, look_around_turns: 0, ..params() }, 0.0);
            let goal = sent(&e.tick(0.0, input(&g, robot, None, 0.0))).expect("first goal");
            e.goal_accepted((goal.x, goal.y));
            // 12 s later the goal "succeeds" right there, and the frontier is still open
            let done = Some(((goal.x, goal.y), NavStatus::Succeeded));
            let mut next = sent(&e.tick(12.0, input(&g, robot, done, 12.0)));
            for k in 13..16 {
                next = next.or(sent(&e.tick(k as f64, input(&g, robot, None, k as f64))));
            }
            next
        };
        assert!(run(0.0).is_some(), "off: the same frontier again");
        assert!(run(1.5).is_none(), "on: skipped");
    }

    #[test]
    fn a_frontier_the_robot_passed_waits_until_nothing_else_is_left() {
        // the robot waits 12 s at the east end of a corridor open at both ends: the east frontier stays open
        let run = |g: &Grid, trail_defer: bool| {
            let p = ExplorerParams { trail_skip_size: 0.5, trail_defer, look_around_turns: 0, ..params() };
            let mut e = ExplorerPolicy::new(p, 0.0);
            let robot = Pose2::new(5.8, 1.5, 0.0);
            let goal = sent(&e.tick(0.0, input(g, robot, None, 0.0))).expect("first goal");
            assert!(goal.x > 5.0, "{goal:?}");
            e.goal_accepted((goal.x, goal.y));
            let done = Some(((goal.x, goal.y), NavStatus::Succeeded));
            let mut next = sent(&e.tick(12.0, input(g, robot, done, 12.0)));
            for k in 13..16 {
                next = next.or(sent(&e.tick(k as f64, input(g, robot, None, k as f64))));
            }
            next
        };
        let both = corridor(0.5, 6.5, true, true);
        assert!(run(&both, false).is_some_and(|n| n.x > 5.0), "off: the passed east end again");
        assert!(run(&both, true).is_some_and(|n| n.x < 2.0), "on: the west end first");
        // nothing else left: the passed frontier is still gone to, not lost
        let east = corridor(1.0, 6.5, false, true);
        assert!(run(&east, true).is_some_and(|n| n.x > 5.0), "on, alone: still visited");
    }

    #[test]
    fn a_goal_the_navigator_never_accepts_is_sent_again() {
        let g = corridor(1.0, 5.0, false, true);
        let robot = Pose2::new(3.6, 1.5, 0.0);
        let mut e = ExplorerPolicy::new(ExplorerParams { look_around_turns: 0, ..params() }, 0.0);
        let first = sent(&e.tick(0.0, input(&g, robot, None, 0.0))).expect("first goal");
        // no accept reply: nothing new while waiting, then a warning and the goal again
        let mut again = None;
        let mut warned = false;
        for k in 1..=80 {
            let t = k as f64 * 0.25;
            let acts = e.tick(t, input(&g, robot, None, t));
            warned |= acts.iter().any(|a| matches!(a, Action::Warn(w) if w.contains("not accepted")));
            if let Some(r) = sent(&acts) {
                again = Some((t, r));
                break;
            }
        }
        let (t, r) = again.expect("sent again");
        assert!(warned && t > ACCEPT_TIMEOUT && t <= ACCEPT_TIMEOUT + params().retry_delay + 0.5, "at {t}");
        assert!((r.x - first.x).abs() < 0.5 && (r.y - first.y).abs() < 0.5, "{r:?} vs {first:?}");
    }

    #[test]
    fn a_silent_robot_pauses_the_goal_instead_of_failing_it() {
        let g = corridor(1.0, 5.0, false, true);
        let robot = Pose2::new(3.6, 1.5, 0.0);
        let mut e = ExplorerPolicy::new(ExplorerParams { look_around_turns: 0, ..params() }, 0.0);
        let goal = sent(&e.tick(0.0, input(&g, robot, None, 0.0))).expect("first goal");
        e.goal_accepted((goal.x, goal.y));
        // 60 s without a pose: one warning, nothing cancelled
        let mut warns = 0;
        for k in 1..=240 {
            let t = k as f64 * 0.25;
            let mut i = input(&g, robot, None, t);
            i.robot = Err("robot silent".into());
            let acts = e.tick(t, i);
            warns += acts.iter().filter(|a| matches!(a, Action::Warn(_))).count();
            assert!(!acts.iter().any(|a| matches!(a, Action::Cancel(_))), "cancelled while silent at {t}");
        }
        assert_eq!(warns, 1);
        // back, not moved yet: the goal is not given up for "no progress" at once
        let acts = e.tick(60.25, input(&g, robot, None, 60.25));
        assert!(!acts.iter().any(|a| matches!(a, Action::Cancel(_))), "{acts:?}");
    }

    #[test]
    fn a_mid_drive_switch_does_not_jump_to_another_part_of_the_map() {
        // off: the robot is sent 3 m back the other way at once
        let (next, switched) = switch_far(-1.0, false);
        assert!(next.is_some_and(|n| n.x < 1.0) && switched == 1, "{next:?}");
        // 0.2 m: the far west frontier waits until the current goal is reached
        let (next, switched) = switch_far(0.2, false);
        assert!(next.is_none() && switched == 0, "jumped mid-drive: {next:?}");
        // the corridor going on east, the same way: still switched to without stopping
        let (next, switched) = switch_far(0.2, true);
        assert!(next.is_some_and(|n| n.x > 6.0) && switched == 1, "{next:?}");
    }

    #[test]
    fn a_mid_drive_switch_does_not_turn_the_robot_round() {
        // off (PI): the old switch sends the robot back west at once
        let (next, switched) = switch_behind(std::f64::consts::PI);
        let next = next.expect("switch with the limit off");
        assert!(next.x < 2.0 && switched == 1, "{next:?}");
        // 90 deg: nothing ahead, so the current goal is finished first (no switch, no new goal)
        let (next, switched) = switch_behind(std::f64::consts::FRAC_PI_2);
        assert!(next.is_none() && switched == 0, "turned round mid-drive: {next:?}");
    }

    /// 4 x 4 m known free square in a 6 x 6 m unknown map, walls on the left and bottom
    fn room() -> Grid {
        let meta = GridMeta { width: 120, height: 120, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, UNKNOWN);
        for y in 0..80 {
            for x in 0..80 {
                g.set(Cell { x, y }, 0);
            }
        }
        for i in 0..80 {
            g.set(Cell { x: 0, y: i }, 100);
            g.set(Cell { x: i, y: 0 }, 100);
        }
        g
    }

    fn approach_params() -> ExplorerParams {
        ExplorerParams { approach: Some(ApproachParams::default()), ..params() }
    }

    /// marker on the left wall at y = 2, facing east (into the room)
    const HINT: MarkerHint = MarkerHint { id: Some(7), x: 0.05, y: 2.0, facing: 0.0 };

    fn with_markers<'a>(mut i: TickInput<'a>, m: &'a [MarkerHint]) -> TickInput<'a> {
        i.markers = m;
        i
    }

    fn check_view(g: &GoalRequest, h: &MarkerHint) {
        assert_eq!(g.kind, GoalKind::Approach);
        assert!(!g.xy_only, "approach views keep their heading");
        let d = (g.x - h.x).hypot(g.y - h.y);
        assert!(d > 0.9 && d < 2.0, "{d}");
        let to_marker = (h.y - g.y).atan2(h.x - g.x);
        assert!((g.yaw - to_marker).sin().abs() < 1e-6 && (g.yaw - to_marker).cos() > 0.0, "faces the marker");
    }

    #[test]
    fn approach_replaces_a_frontier_goal_looks_from_three_angles_then_where_it_was_seen() {
        let g = room();
        let mut e = ExplorerPolicy::new(approach_params(), 0.0);
        let r = Pose2::new(2.5, 1.0, 0.0);
        let f = sent(&e.tick(0.0, input(&g, r, None, 0.0))).unwrap();
        assert_eq!(f.kind, GoalKind::Frontier);
        e.goal_accepted((f.x, f.y));
        let hints = [HINT];
        let mut views = Vec::new();
        let a = sent(&e.tick(1.0, with_markers(input(&g, r, None, 1.0), &hints))).expect("approach goal");
        check_view(&a, &HINT);
        assert!(a.preempts, "replaces the frontier goal without a cancel");
        views.push(a);
        // each success chains on to the next angle at once
        for k in 0..2 {
            let last = *views.last().unwrap();
            e.goal_accepted((last.x, last.y));
            let at = Pose2::new(last.x, last.y, last.yaw);
            let t = 2.0 + k as f64;
            let n = sent(&e.tick(t, with_markers(input(&g, at, Some(((last.x, last.y), NavStatus::Succeeded)), t), &hints)))
                .expect("next view");
            check_view(&n, &HINT);
            views.push(n);
        }
        // three different angles around the facing direction
        let mut angles: Vec<f64> = views.iter().map(|v| (v.y - HINT.y).atan2(v.x - HINT.x)).collect();
        angles.sort_by(f64::total_cmp);
        assert!(angles[0] < -0.4 && angles[1].abs() < 0.1 && angles[2] > 0.4, "{angles:?}");
        assert_eq!(e.stats().sent_approach, 3);
        // then back where it was first seen (the robot at r), a little aside, facing it
        let last = views[2];
        e.goal_accepted((last.x, last.y));
        let at = Pose2::new(last.x, last.y, last.yaw);
        let back = sent(&e.tick(4.0, with_markers(input(&g, at, Some(((last.x, last.y), NavStatus::Succeeded)), 4.0), &hints)))
            .expect("seen-from view");
        assert_eq!(back.kind, GoalKind::Approach);
        let d = (back.x - r.x).hypot(back.y - r.y);
        assert!(d <= 0.35 + 1e-9, "{back:?} {d}");
        let to_marker = (HINT.y - back.y).atan2(HINT.x - back.x);
        assert!((back.yaw - to_marker).sin().abs() < 1e-6 && (back.yaw - to_marker).cos() > 0.0, "faces the marker");
        assert_eq!(e.stats().sent_approach, 4);
        // all done and still not confirmed: kept for APPROACH_DWELL (the camera at the last view), then given up
        // and exploration goes on
        let last = back;
        e.goal_accepted((last.x, last.y));
        let held = e.tick(5.0, with_markers(input(&g, r, Some(((last.x, last.y), NavStatus::Succeeded)), 5.0), &hints));
        assert_eq!(e.stats().approach_given_up, 0, "not on arrival at the last view");
        assert!(sent(&held).is_none(), "and the robot stays there meanwhile");
        let t = 5.0 + APPROACH_DWELL;
        let next = sent(&e.tick(t, with_markers(input(&g, r, None, t), &hints)));
        assert_ne!(next.map(|n| n.kind), Some(GoalKind::Approach));
        assert_eq!(e.stats().approach_given_up, 1);
    }

    #[test]
    fn confirmation_cancels_the_approach_and_exploration_goes_on_at_once() {
        let g = room();
        let mut e = ExplorerPolicy::new(approach_params(), 0.0);
        let r = Pose2::new(2.5, 1.0, 0.0);
        let hints = [HINT];
        let a = sent(&e.tick(0.0, with_markers(input(&g, r, None, 0.0), &hints))).unwrap();
        assert_eq!(a.kind, GoalKind::Approach);
        e.goal_accepted((a.x, a.y));
        // the mapper confirmed it: the marker leaves the list
        let c = e.tick(1.0, input(&g, r, None, 1.0));
        assert!(c.contains(&Action::Cancel(CancelReason::MarkerConfirmed)), "{c:?}");
        // the cancel is not a failure: no retry delay, no blacklist
        let next = sent(&e.tick(2.0, input(&g, r, Some(((a.x, a.y), NavStatus::Canceled)), 2.0))).expect("next goal at once");
        assert_ne!(next.kind, GoalKind::Approach);
        assert_eq!(e.blacklist().count(), 0);
        assert_eq!(e.stats().approach_confirmed, 1);
    }

    #[test]
    fn the_camera_range_scales_with_the_preview_up_to_its_cap() {
        // 1.04 m at 250 px: 600 px reads 2.5 m, 900 px would read 3.74 m, capped at 2.5
        let s = CameraScale { range: 1.04, width: 250.0, standoff_ratio: 0.0, max_range: 2.5 };
        let mut e = ExplorerPolicy::new(params(), 0.0);
        assert!((e.set_camera(&s, 600.0, 0.0).0 - 2.496).abs() < 1e-9);
        assert!((e.set_camera(&s, 900.0, 0.0).0 - 2.5).abs() < 1e-9);
        let open = CameraScale { max_range: 0.0, ..s };
        assert!((e.set_camera(&open, 900.0, 0.0).0 - 3.744).abs() < 1e-9);
    }

    #[test]
    fn a_jumping_estimate_with_the_same_id_keeps_its_approach() {
        let g = room();
        let mut e = ExplorerPolicy::new(approach_params(), 0.0);
        let r = Pose2::new(2.5, 1.0, 0.0);
        let a = sent(&e.tick(0.0, with_markers(input(&g, r, None, 0.0), &[HINT]))).unwrap();
        e.goal_accepted((a.x, a.y));
        let moved = [MarkerHint { y: 3.0, ..HINT }];
        let acts = e.tick(1.0, with_markers(input(&g, r, None, 1.0), &moved));
        assert!(!acts.iter().any(|a| matches!(a, Action::Cancel(_))), "{acts:?}");
        // without ids (the ROS hints) a jump past match_radius reads as a confirmation
        let no_id = [MarkerHint { id: None, ..HINT }];
        let mut e = ExplorerPolicy::new(approach_params(), 0.0);
        let a = sent(&e.tick(0.0, with_markers(input(&g, r, None, 0.0), &no_id))).unwrap();
        e.goal_accepted((a.x, a.y));
        let moved = [MarkerHint { id: None, y: 3.0, ..HINT }];
        let acts = e.tick(1.0, with_markers(input(&g, r, None, 1.0), &moved));
        assert!(acts.contains(&Action::Cancel(CancelReason::MarkerConfirmed)));
    }

    #[test]
    fn a_decoy_cannot_trap_the_robot() {
        let g = room();
        let mut e = ExplorerPolicy::new(approach_params(), 0.0);
        let r = Pose2::new(2.5, 1.0, 0.0);
        // a pattern in mid-air that never confirms, and whose views keep failing
        let hints = [MarkerHint { id: Some(1023), x: 1.0, y: 3.0, facing: 0.0 }];
        let mut t = 0.0;
        for _ in 0..2 {
            let a = loop {
                t += 1.0;
                if let Some(a) = sent(&e.tick(t, with_markers(input(&g, r, None, t), &hints))) {
                    break a;
                }
                assert!(t < 30.0, "no approach goal");
            };
            assert_eq!(a.kind, GoalKind::Approach);
            e.goal_accepted((a.x, a.y));
            t += 1.0;
            e.tick(t, with_markers(input(&g, r, Some(((a.x, a.y), NavStatus::Aborted)), t), &hints));
        }
        assert_eq!(e.stats().approach_given_up, 1);
        // ignored from now on while it stays tentative
        for _ in 0..20 {
            t += 1.0;
            let a = e.tick(t, with_markers(input(&g, r, None, t), &hints));
            assert!(sent(&a).is_none_or(|g| g.kind != GoalKind::Approach), "{a:?}");
            if let Some(g) = sent(&a) {
                e.goal_accepted((g.x, g.y));
            }
        }
    }

    #[test]
    fn approach_times_out() {
        let g = room();
        // a goal timeout longer than the approach timeout
        // closing check off: this test is about the approach timeout
        let mut e = ExplorerPolicy::new(ExplorerParams { goal_timeout: 200.0, closing_timeout: 0.0, ..approach_params() }, 0.0);
        let r = Pose2::new(2.5, 1.0, 0.0);
        let hints = [HINT];
        let a = sent(&e.tick(0.0, with_markers(input(&g, r, None, 0.0), &hints))).unwrap();
        e.goal_accepted((a.x, a.y));
        // keeps turning (progress) but never gets there
        let mut cancelled = None;
        for k in 1..120 {
            let yaw = 0.4 * k as f64;
            let acts = e.tick(k as f64, with_markers(input(&g, Pose2::new(2.5, 1.0, yaw), None, k as f64), &hints));
            if acts.contains(&Action::Cancel(CancelReason::Timeout)) {
                cancelled = Some(k);
                break;
            }
        }
        let k = cancelled.expect("approach timeout");
        assert!((90..=92).contains(&k), "{k}");
        assert_eq!(e.stats().approach_given_up, 1);
    }

    #[test]
    fn a_stuck_approach_view_is_given_up_after_approach_view_timeout() {
        let g = room();
        let p = ExplorerParams { goal_timeout: 200.0, closing_timeout: 0.0, approach_view_timeout: 25.0, ..approach_params() };
        let mut e = ExplorerPolicy::new(p, 0.0);
        let hints = [HINT];
        let a = sent(&e.tick(0.0, with_markers(input(&g, Pose2::new(2.5, 1.0, 0.0), None, 0.0), &hints))).unwrap();
        e.goal_accepted((a.x, a.y));
        // turning (progress) but never getting there
        let mut cancelled = None;
        for k in 1..60 {
            let acts = e.tick(k as f64, with_markers(input(&g, Pose2::new(2.5, 1.0, 0.4 * k as f64), None, k as f64), &hints));
            if acts.contains(&Action::Cancel(CancelReason::Timeout)) {
                cancelled = Some(k);
                break;
            }
        }
        let k = cancelled.expect("view timeout");
        assert!((25..=27).contains(&k), "{k}");
    }

    #[test]
    fn viewpoints_skip_obstacles_and_hints_are_ignored_when_off() {
        let mut g = room();
        // a box where the head-on view at 1.3 m (and 1.04 m, 1.625 m) would stand
        for y in 36..44 {
            for x in 16..38 {
                g.set(Cell { x, y }, 100);
            }
        }
        let mut e = ExplorerPolicy::new(approach_params(), 0.0);
        let r = Pose2::new(2.5, 1.0, 0.0);
        let hints = [HINT];
        let a = sent(&e.tick(0.0, with_markers(input(&g, r, None, 0.0), &hints))).unwrap();
        check_view(&a, &HINT);
        assert!((a.y - HINT.y).abs() > 0.4, "not head-on through the box: ({:.2}, {:.2})", a.x, a.y);
        let mut off = ExplorerPolicy::new(ExplorerParams { approach: None, ..params() }, 0.0);
        let f = sent(&off.tick(0.0, with_markers(input(&g, r, None, 0.0), &hints))).unwrap();
        assert_ne!(f.kind, GoalKind::Approach);
    }

    /// 4 x 4 m known free room closed by occupied walls: no frontiers, only walls left to look at
    fn closed_room() -> Grid {
        let meta = GridMeta { width: 120, height: 120, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, UNKNOWN);
        for y in 9..=90 {
            for x in 9..=90 {
                let wall = x == 9 || x == 90 || y == 9 || y == 90;
                g.set(Cell { x, y }, if wall { 100 } else { 0 });
            }
        }
        g
    }

    #[test]
    fn patrol_sends_a_view_goal_on_a_complete_map_only_when_on() {
        let g = closed_room();
        let robot = Pose2::new(2.5, 2.5, 0.0);
        let cp = CoverageParams::default();
        let base = ExplorerParams { look_around_turns: 0, coverage: Some(cp), ..ExplorerParams::default() };
        // the camera has swept the room from a few spots: every wall seen, from several sides
        let sweep = |e: &mut ExplorerPolicy| {
            for (x, y) in [(1.0, 1.0), (1.0, 3.5), (3.5, 1.0), (3.5, 3.5), (2.5, 2.5)] {
                for i in 0..36 {
                    e.update_coverage(&g, (x, y, i as f64 * std::f64::consts::TAU / 36.0), 0.0);
                }
            }
        };
        let mut on = ExplorerPolicy::new(ExplorerParams { patrol: true, ..base.clone() }, 0.0);
        sweep(&mut on);
        let acts = on.tick(10.0, input(&g, robot, None, 10.0));
        let req = sent(&acts).expect("patrol goal on a complete map");
        assert_eq!(req.kind, GoalKind::View);
        assert!(acts.iter().any(|a| matches!(a, Action::Info(t) if t.contains("patrol"))), "{acts:?}");
        let mut off = ExplorerPolicy::new(ExplorerParams { patrol: false, ..base }, 0.0);
        sweep(&mut off);
        let acts = off.tick(10.0, input(&g, robot, None, 10.0));
        assert!(sent(&acts).is_none(), "patrol off keeps the wait: {acts:?}");
        assert!(acts.iter().any(|a| matches!(a, Action::Info(t) if t.contains("waiting for map updates"))));
    }
}

impl ExplorerParams {
    /// the explorer node's parameters (team7.yaml `explorer`, same keys and defaults), for the node and the sim
    pub fn from_params(p: &impl tb4_core::ParamGet) -> Self {
        use crate::{ApproachParams, CoverageParams, ExploreParams};
        ExplorerParams {
            goal_timeout: p.f64("goal_timeout", 60.0),
            timeout_per_m: p.f64("timeout_per_m", 0.0),
            approach_view_timeout: p.f64("approach_view_timeout", 0.0),
            progress_timeout: p.f64("progress_timeout", 15.0),
            closing_timeout: p.f64("closing_timeout", 30.0),
            closing_epsilon: p.f64("closing_epsilon", 0.25),
            progress_epsilon: p.f64("progress_epsilon", 0.1),
            retry_delay: p.f64("retry_delay", 5.0),
            blacklist_duration: p.f64("blacklist_duration", 45.0),
            blacklist_max_duration: p.f64("blacklist_max_duration", 300.0),
            abort_ban_radius: p.f64("abort_ban_radius", 2.0),
            abort_ban_duration: p.f64("abort_ban_duration", 120.0),
            abort_ban_max_radius: p.f64("abort_ban_max_radius", 6.0),
            abort_single_duration: p.f64("abort_single_duration", 60.0),
            view_min_distance: p.f64("view_min_distance", 0.5),
            view_min_cells: p.i64("view_min_cells", 12) as usize,
            ban_region_cost: p.i64("ban_region_cost", 0) as i8,
            ban_region_max_cells: p.i64("ban_region_max_cells", 40_000) as usize,
            turn_weight: p.f64("turn_weight", 0.5),
            costmap_timeout: 5.0,
            explore: ExploreParams {
                free_threshold: p.i64("free_threshold", 50) as i8,
                min_frontier_cells: p.i64("min_frontier_cells", 8) as usize,
                size_weight: p.f64("size_weight", 1.0),
                distance_weight: p.f64("distance_weight", 1.0),
                blacklist_radius: p.f64("blacklist_radius", 0.5),
                min_goal_distance: p.f64("min_goal_distance", 0.3),
                goal_standoff: p.f64("goal_standoff", 0.25),
                traversable_threshold: p.i64("traversable_threshold", 99) as i8,
                frontier_segment_length: p.f64("frontier_segment_length", 1.2),
                min_unknown_area: p.f64("min_unknown_area", 1.0),
                revisit_radius: p.f64("revisit_radius", 0.0),
                revisit_penalty: p.f64("revisit_penalty", 0.0),
                gain_weight: p.f64("gain_weight", 0.0),
                gain_radius: p.f64("gain_radius", 2.0),
                near_bonus: p.f64("near_bonus", 0.0),
                near_radius: p.f64("near_radius", 2.5),
                goal_max_unknown: p.f64("goal_max_unknown", 0.15),
                min_free_fraction: p.f64("min_free_fraction", 0.5),
                // m from obstacles a frontier goal and its way must keep (the planner's robot_radius); 0 = off
                clearance: p.f64("frontier_clearance", 0.0),
            },
            // after frontiers: go look at walls the camera has not seen, markers can be on any of them
            coverage: p.bool("camera_coverage", true).then(|| CoverageParams::from_params(p)),
            view_detour: p.f64("view_detour", 0.0),
            view_detour_min_cells: p.i64("view_detour_min_cells", 0) as usize,
            view_over_frontier_cells: p.i64("view_over_frontier_cells", 0) as usize,
            view_over_frontier_max: p.f64("view_over_frontier_max", 0.0),
            region_join: p.f64("region_join", 0.0),
            region_done: p.f64("region_done", 0.2),
            view_region_radius: p.f64("view_region_radius", 0.0),
            view_region_cells: p.i64("view_region_cells", 0) as usize,
            look_turns_per_spot: p.i64("look_turns_per_spot", LOOK_TURNS as i64).max(0) as usize,
            start_turns: p.i64("start_turns", 0).max(0) as u32,
            perimeter_weight: p.f64("perimeter_weight", 0.0),
            trail_skip_size: p.f64("trail_skip_size", 0.0),
            trail_defer: p.bool("trail_defer", false),
            look_turn_min: p.i64("look_turn_min", 0) as usize,
            look_turn_max_extra: p.f64("look_turn_max_extra", std::f64::consts::TAU),
            look_around_turns: p.i64("look_around_turns", 3).max(0) as u32,
            spin_grace: p.f64("spin_grace", 0.0),
            coverage_after: p.f64("coverage_after", 0.0),
            tour_frontier_size: p.f64("tour_frontier_size", 0.0),
            tour_with_floor: p.bool("tour_with_floor", false),
            tour_replan: p.f64("tour_replan", 0.0),
            tour_min_cells: p.i64("tour_min_cells", 0).max(0) as usize,
            tour_keep: p.f64("tour_keep", 0.0),
            tour_gain_radius: p.f64("tour_gain_radius", 0.0),
            tour_gain_cost: p.f64("tour_gain_cost", 2.0),
            tour_floor_weight: p.f64("tour_floor_weight", 0.0),
            preempt_distance: p.f64("preempt_distance", 0.5),
            switch_cooldown: p.f64("switch_cooldown", 20.0),
            // rad: a mid-drive switch only takes a goal this close to the heading; PI = off
            switch_max_turn: p.f64("switch_max_turn", std::f64::consts::PI),
            switch_max_extra: p.f64("switch_max_extra", -1.0),
            // approach on sight: views of unconfirmed markers from close by and from three angles
            approach_budget: p.f64("approach_budget", 0.0),
            idle_fallback: p.bool("idle_fallback", false),
            patrol: p.bool("patrol", false),
            patrol_cooldown: p.f64("patrol_cooldown", 60.0),
            lookahead: p.bool("lookahead", false),
            approach: p.bool("approach_markers", true).then(|| {
                let d = ApproachParams::default();
                ApproachParams {
                    standoff: p.f64("approach_standoff", d.standoff),
                    max_standoff: p.f64("approach_max_standoff", d.max_standoff),
                    spread: p.f64("approach_spread", d.spread),
                    timeout: p.f64("approach_timeout", d.timeout),
                    max_failures: p.i64("approach_max_failures", d.max_failures as i64).max(1) as u32,
                    blacklist_duration: p.f64("approach_blacklist_duration", d.blacklist_duration),
                    tight_clearance: p.f64("approach_tight_clearance", d.tight_clearance),
                    seen_max: p.f64("approach_seen_max", d.seen_max),
                    once: p.bool("approach_once", d.once),
                    ..d
                }
            }),
        }
    }
}

/// how the coverage camera follows the preview size: markers are read `range` m far at `width` px, a bigger
/// preview reads further; `standoff_ratio` > 0 puts views that share of the range from the wall
#[derive(Debug, Clone, Copy)]
pub struct CameraScale {
    pub range: f64,
    pub width: f64,
    pub standoff_ratio: f64,
    /// m, the scaled range never goes past this: 900 px scaled it to 3.74 m and the wedge marked walls seen that no
    /// clean frame came from (real runs 12-11: normal markers read cleanly to 2.5 m every run, past it only head-on).
    /// 0 = no cap
    pub max_range: f64,
}

impl CameraScale {
    pub fn from_params(p: &impl tb4_core::ParamGet) -> Self {
        Self {
            range: p.f64("camera_range", 2.5),
            width: p.f64("camera_range_width", 250.0),
            standoff_ratio: p.f64("view_standoff_ratio", 0.0),
            max_range: p.f64("camera_range_max", 0.0),
        }
    }
}

impl ExplorerPolicy {
    /// a camera_info: preview `width` px, focal length `fx` px. Sets the coverage range (and standoff) and the
    /// image half fov (near-wall rule); returns both
    pub fn set_camera(&mut self, s: &CameraScale, width: f64, fx: f64) -> (f64, f64) {
        let r = s.range * width / s.width;
        let r = if s.max_range > 0.0 { r.min(s.max_range) } else { r };
        self.set_camera_range(r, s.standoff_ratio);
        let half = if fx > 0.0 { (width / 2.0 / fx).atan() } else { 0.0 };
        self.set_image_half_fov(half);
        (r, half)
    }
}

impl ExplorerParams {
    /// as ExplorerPolicy::set_camera, on the params before the policy is made (the sim's fixed camera)
    pub fn fit_camera(mut self, s: &CameraScale, width: f64, fx: f64) -> Self {
        let mut pol = ExplorerPolicy::new(self.clone(), 0.0);
        pol.set_camera(s, width, fx);
        self.coverage = pol.params().coverage.clone();
        self
    }
}
