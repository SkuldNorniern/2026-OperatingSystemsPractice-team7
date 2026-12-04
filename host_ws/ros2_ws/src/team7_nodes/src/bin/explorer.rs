use std::cell::RefCell;
use std::rc::Rc;
use std::time::{Duration, Instant};

use futures::StreamExt;
use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;
use r2r::nav2_msgs::action::NavigateToPose;
use r2r::nav_msgs::msg::OccupancyGrid;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ActionClient, ActionClientGoal, GoalStatus, QosProfile, log_info, log_warn};
use team7_nodes::{Params, grid_from_msg, pose_msg, spawn_tf_listener, viz};
use tb4_core::{Grid, Pose2, Stamp, TfBuffer};
use tb4_explore::{
    Action, ApproachParams, CoverageParams, ExploreParams, ExplorerParams, ExplorerPolicy, Frontier, MarkerHint, NavStatus, TickInput,
    View,
};

type Nav = NavigateToPose::Action;

struct State {
    /// all decisions; this node only feeds it and carries out its actions
    policy: ExplorerPolicy,
    /// policy time base: seconds since start on the monotonic clock
    t0: Instant,
    grid: Option<Grid>,
    map: Option<Grid>,
    grid_received: f64,
    done: bool,
    /// accepted goal and its handle, for cancelling
    handle: Option<((f64, f64), ActionClientGoal<Nav>)>,
    result: Option<((f64, f64), NavStatus)>,
    viz_seq: u64,
    /// tentative markers from marker_mapper (/team7/marker_approach)
    markers: Vec<MarkerHint>,
    /// decide tick and coverage update run times, logged every 10 s
    timing: [Timing; 2],
    /// yaw and time of the last coverage update, for the turn rate (motion blur)
    cov_yaw: Option<(f64, Instant)>,
    timing_logged: Instant,
}

impl State {
    fn now(&self) -> f64 {
        self.t0.elapsed().as_secs_f64()
    }
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "explorer", "")?;
    let log = node.logger().to_owned();

    let p = Params(&node);
    let params = ExplorerParams {
        goal_timeout: p.f64("goal_timeout", 60.0),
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
            goal_max_unknown: p.f64("goal_max_unknown", 0.15),
            min_free_fraction: p.f64("min_free_fraction", 0.5),
            // m from obstacles a frontier goal and its way must keep (the planner's robot_radius); 0 = off
            clearance: p.f64("frontier_clearance", 0.0),
        },
        // after frontiers: go look at walls the camera has not seen, markers can be on any of them
        coverage: p.bool("camera_coverage", true).then(|| CoverageParams {
            half_fov: p.f64("camera_half_fov", 0.52),
            range: p.f64("camera_range", 2.5),
            standoff: p.f64("view_standoff", 1.6),
            view_min_standoff: p.f64("view_min_standoff", 0.6),
            max_cluster_cells: p.i64("view_max_cells", 32) as usize,
            max_incidence: p.f64("camera_max_incidence", 1.3),
            // near-wall rule: a marker must fit in the image (image half fov from camera_info); 0 = off
            marker_half_width: p.f64("camera_marker_half_width", 0.0),
            min_view_depth: p.f64("camera_min_depth", 0.0),
            exposure: p.f64("camera_exposure", 0.0),
            max_turn_rate: p.f64("camera_max_turn_rate", 0.0),
            ..CoverageParams::default()
        }),
        view_detour: p.f64("view_detour", 0.0),
        look_around_turns: p.i64("look_around_turns", 3).max(0) as u32,
        preempt_distance: p.f64("preempt_distance", 0.5),
        switch_cooldown: p.f64("switch_cooldown", 20.0),
        // rad: a mid-drive switch only takes a goal this close to the heading; PI = off
        switch_max_turn: p.f64("switch_max_turn", std::f64::consts::PI),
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
                ..d
            }
        }),
    };
    let approach_topic = p.string("approach_topic", "/team7/marker_approach");
    let map_frame = Rc::new(p.string("map_frame", "map"));
    let base_frame = Rc::new(p.string("base_frame", "base_link"));
    let map_topic = p.string("coverage_map_topic", "/map");
    // the camera reads markers `camera_range` far at `camera_range_width` px; a bigger preview reads further
    let (base_range, base_width) = (p.f64("camera_range", 2.5), p.f64("camera_range_width", 250.0));
    let standoff_ratio = p.f64("view_standoff_ratio", 0.0);
    let info_topic = p.string("camera_info_topic", "/oakd/rgb/preview/camera_info");
    let period = Duration::from_secs_f64(p.f64("period", 1.0));
    let costmap_topic = p.string("costmap_topic", "/global_costmap/costmap");
    let nav_action = p.string("nav_action", "/navigate_to_pose");
    let tf_topic = p.string("tf_topic", "/tf");
    let tf_static_topic = p.string("tf_static_topic", "/tf_static");

    let pool = LocalPool::new();
    let spawner = pool.spawner();
    let tf = Rc::new(RefCell::new(TfBuffer::new(10.0, 0.2)));
    spawn_tf_listener(&mut node, &spawner, tf.clone(), &tf_topic, &tf_static_topic)?;

    let state = Rc::new(RefCell::new(State {
        policy: ExplorerPolicy::new(params, 0.0),
        t0: Instant::now(),
        grid: None,
        map: None,
        grid_received: 0.0,
        done: false,
        handle: None,
        result: None,
        viz_seq: 0,
        markers: Vec::new(),
        timing: [Timing::default(); 2],
        timing_logged: Instant::now(),
        cov_yaw: None,
    }));

    // marker_mapper's tentative markers (MarkerArray, ns "tentative", id = aruco id, pose = fused
    // position, yaw = face normal toward the free side). A marker leaving the list was confirmed.
    // Subscribed even with approach off (cheap)
    let approach_sub = node.subscribe::<MarkerArray>(&approach_topic, QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(approach_sub.for_each(move |m| {
        st.borrow_mut().markers = m
            .markers
            .iter()
            .filter(|mk| mk.ns == "tentative")
            .map(|mk| {
                let (p, q) = (&mk.pose.position, &mk.pose.orientation);
                let facing = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                MarkerHint { id: Some(mk.id as i64), x: p.x, y: p.y, facing }
            })
            .collect();
        futures::future::ready(())
    }))?;

    let costmap = node.subscribe::<OccupancyGrid>(&costmap_topic, QosProfile::default().reliable().transient_local())?;
    let st = state.clone();
    spawner.spawn_local(costmap.for_each(move |m| {
        let mut s = st.borrow_mut();
        if let Some(grid) = grid_from_msg(&m) {
            s.grid = Some(grid);
            s.grid_received = s.now();
        }
        futures::future::ready(())
    }))?;

    let maps = node.subscribe::<OccupancyGrid>(&map_topic, QosProfile::default().reliable().transient_local())?;
    let st = state.clone();
    spawner.spawn_local(maps.for_each(move |m| {
        st.borrow_mut().map = grid_from_msg(&m);
        futures::future::ready(())
    }))?;

    let mission = node.subscribe::<r2r::std_msgs::msg::String>(
        "/team7/mission_state",
        QosProfile::default().reliable().transient_local(),
    )?;
    let st = state.clone();
    spawner.spawn_local(mission.for_each(move |m| {
        if m.data == "DONE" {
            st.borrow_mut().done = true;
        }
        futures::future::ready(())
    }))?;

    let client: ActionClient<Nav> = node.create_action_client::<Nav>(&nav_action)?;
    let available = r2r::Node::is_available(&client)?;
    let pubs = Pubs {
        frontiers: node.create_publisher::<MarkerArray>("/team7/frontiers", QosProfile::default())?,
        goal: node.create_publisher::<r2r::geometry_msgs::msg::PoseStamped>("/team7/goal", QosProfile::default())?,
    };
    let mut timer = node.create_wall_timer(period)?;

    let infos = node.subscribe::<r2r::sensor_msgs::msg::CameraInfo>(&info_topic, QosProfile::sensor_data())?;
    let (st, lg) = (state.clone(), log.clone());
    spawner.spawn_local(async move {
        let mut infos = infos;
        let mut last = 0u32;
        while let Some(i) = infos.next().await {
            if i.width > 0 && i.width != last {
                last = i.width;
                let r = base_range * f64::from(i.width) / base_width;
                st.borrow_mut().policy.set_camera_range(r, standoff_ratio);
                // image half fov from the focal length: the near-wall readability limit (coverage)
                let half = if i.k[0] > 0.0 { (f64::from(i.width) / 2.0 / i.k[0]).atan() } else { 0.0 };
                st.borrow_mut().policy.set_image_half_fov(half);
                let so = st.borrow().policy.params().coverage.as_ref().map_or(0.0, |c| c.standoff);
                log_info!(
                    &lg,
                    "camera {}x{}: coverage reads markers to {r:.2} m, views {so:.2} m from the wall, image half fov {:.1} deg",
                    i.width,
                    i.height,
                    half.to_degrees()
                );
            }
        }
    })?;

    // what the camera saw, 5 Hz; fog of war and banned areas as grids at 1 Hz
    let mut cov_timer = node.create_wall_timer(Duration::from_millis(200))?;
    let fog_pub = node.create_publisher::<OccupancyGrid>("/team7/camera_fog", QosProfile::default())?;
    let ban_pub = node.create_publisher::<OccupancyGrid>("/team7/banned_grid", QosProfile::default())?;
    let mut clock = r2r::Clock::create(r2r::ClockType::RosTime)?;
    let (st, tfc, mf, bf) = (state.clone(), tf.clone(), map_frame.clone(), base_frame.clone());
    spawner.spawn_local(async move {
        let mut n = 0u32;
        while cov_timer.tick().await.is_ok() {
            n += 1;
            if n % 5 == 0 {
                let s = st.borrow();
                if let Some(m) = s.map.as_ref() {
                    let now = clock.get_now().map(|t| r2r::Clock::to_builtin_time(&t)).unwrap_or_default();
                    let fog = Grid::new(m.meta, s.policy.coverage().fog(m, 65));
                    let _ = fog_pub.publish(&team7_nodes::grid_msg(&fog, &mf, &now));
                    let mut bg = banned_grid(m, &s.policy.banned());
                    for (x, y) in s.policy.banned_cells() {
                        if let Some(c) = bg.world_to_cell(x, y) {
                            bg.set(c, 100);
                        }
                    }
                    let _ = ban_pub.publish(&team7_nodes::grid_msg(&bg, &mf, &now));
                }
            }
            if st.borrow().policy.params().coverage.is_none() {
                return;
            }
            let Ok(t) = tfc.borrow().lookup(&mf, &bf, Stamp::LATEST) else { continue };
            let r = Pose2::from_isometry(&t);
            let mut s = st.borrow_mut();
            let s = &mut *s;
            if let Some(m) = s.map.as_ref() {
                let t = Instant::now();
                let rate = s.cov_yaw.map_or(0.0, |(y, at)| {
                    let dt = at.elapsed().as_secs_f64();
                    let d = (r.yaw - y + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
                    if dt > 1e-3 { d / dt } else { 0.0 }
                });
                s.cov_yaw = Some((r.yaw, t));
                s.policy.update_coverage(m, (r.x, r.y, r.yaw), rate);
                s.timing[1].add(t);
            }
        }
    })?;

    let sp = spawner.clone();
    spawner.spawn_local(async move {
        log_info!(&log, "waiting for {nav_action} ...");
        if available.await.is_err() {
            log_warn!(&log, "action server never became available");
            return;
        }
        log_info!(&log, "Nav2 is up, exploring");
        let io = Io { log: &log, map_frame: &map_frame, base_frame: &base_frame, client: &client, spawner: &sp, pubs: &pubs };
        loop {
            if timer.tick().await.is_err() {
                return;
            }
            let t = Instant::now();
            tick(&io, &state, &tf.borrow());
            let mut s = state.borrow_mut();
            s.timing[0].add(t);
            if s.timing_logged.elapsed() >= Duration::from_secs(10) {
                let [d, c] = s.timing;
                if d.n > 0 || c.n > 0 {
                    log_info!(&log, "timing: decide {}x mean {:.1} max {:.1} ms, coverage {}x mean {:.1} max {:.1} ms",
                        d.n, d.mean(), d.max_ms, c.n, c.mean(), c.max_ms);
                }
                s.timing = [Timing::default(); 2];
                s.timing_logged = Instant::now();
            }
        }
    })?;

    team7_nodes::run(node, pool, || false);
    Ok(())
}

/// run time of one stage over the last log period
#[derive(Default, Clone, Copy)]
struct Timing {
    n: u32,
    sum_ms: f64,
    max_ms: f64,
}

impl Timing {
    fn add(&mut self, since: Instant) {
        let ms = since.elapsed().as_secs_f64() * 1e3;
        self.n += 1;
        self.sum_ms += ms;
        self.max_ms = self.max_ms.max(ms);
    }

    fn mean(&self) -> f64 {
        if self.n == 0 { 0.0 } else { self.sum_ms / self.n as f64 }
    }
}

struct Pubs {
    frontiers: r2r::Publisher<MarkerArray>,
    goal: r2r::Publisher<r2r::geometry_msgs::msg::PoseStamped>,
}

struct Io<'a> {
    log: &'a str,
    map_frame: &'a str,
    base_frame: &'a str,
    client: &'a ActionClient<Nav>,
    spawner: &'a futures::executor::LocalSpawner,
    pubs: &'a Pubs,
}

/// one ExplorerPolicy tick: inputs from the subscriptions and tf in, actions out to the action client
fn tick(io: &Io, state: &Rc<RefCell<State>>, tf: &TfBuffer) {
    let log = io.log;
    let mut s = state.borrow_mut();
    let s = &mut *s;
    let now = s.now();
    let robot = tf
        .lookup(io.map_frame, io.base_frame, Stamp::LATEST)
        .map(|t| Pose2::from_isometry(&t))
        .map_err(|e| e.to_string());
    let input = TickInput {
        costmap: s.grid.as_ref(),
        costmap_stamp: s.grid_received,
        map: s.map.as_ref(),
        robot,
        result: s.result.take(),
        done: s.done,
        markers: &s.markers,
    };
    let actions = s.policy.tick(now, input);
    let (frontiers, views, seq) = s.policy.viz();
    // the orange dots are the wall cells the camera has not seen yet (the fog), so they follow the fog every tick
    // orange dots: a scatter on a 0.5 m lattice, only in the unseen free floor (fog not seen, map free), so they
    // spread through the unexplored part like frontier goals and stay off the walls and the fog edge
    let unseen: Vec<(f64, f64)> = match s.map.as_ref() {
        Some(m) => {
            let cov = s.policy.coverage();
            let (w, h) = (m.meta.width, m.meta.height);
            let step = ((0.5 / m.meta.resolution).round() as u32).max(1);
            let mut pts = Vec::new();
            for y in (0..h).step_by(step as usize) {
                for x in (0..w).step_by(step as usize) {
                    let c = tb4_core::grid::Cell { x, y };
                    if m.get(c) < 65 && cov.fog_at(m, c, 65) == 100 {
                        pts.push(m.cell_to_world(c));
                    }
                }
            }
            pts
        }
        None => Vec::new(),
    };
    s.viz_seq = seq;
    let chained = s.policy.next_goal();
    let _ = io.pubs.frontiers.publish(&frontier_markers(io.map_frame, frontiers, views, &unseen, chained));
    let mut send = None;
    for a in actions {
        match a {
            Action::Info(m) => log_info!(log, "{m}"),
            Action::Warn(m) => log_warn!(log, "{m}"),
            Action::Cancel(_) => {
                let active = s.policy.active().map(|a| a.goal);
                if let Some((_, h)) = s.handle.as_ref().filter(|(g, _)| Some(*g) == active) {
                    let _ = h.cancel();
                }
            }
            Action::SendGoal(r) => send = Some(r),
        }
    }
    let Some(r) = send else { return };

    let goal = (r.x, r.y);
    let mut msg = NavigateToPose::Goal::default();
    msg.pose.header.frame_id = io.map_frame.to_owned();
    msg.pose.pose = pose_msg(r.x, r.y, r.yaw);
    if r.xy_only {
        // the lidar sees all round: no stop to turn to a heading at a frontier
        msg.behavior_tree = "xy_only".to_owned();
    }
    let _ = io.pubs.goal.publish(&msg.pose);
    let request = match io.client.send_goal_request(msg) {
        Ok(r) => r,
        Err(e) => {
            log_warn!(log, "send_goal failed: {e}");
            s.policy.goal_send_failed(now);
            return;
        }
    };

    let st = state.clone();
    let log = log.to_owned();
    let _ = io.spawner.spawn_local(async move {
        match request.await {
            Ok((handle, result, _feedback)) => {
                if st.borrow().done {
                    let _ = handle.cancel();
                }
                {
                    let mut s = st.borrow_mut();
                    if s.policy.active().is_some_and(|a| a.goal == goal) {
                        s.policy.goal_accepted(goal);
                        s.handle = Some((goal, handle));
                    }
                }
                let status = match result.await {
                    Ok((GoalStatus::Succeeded, _)) => NavStatus::Succeeded,
                    Ok((GoalStatus::Canceled, _)) => NavStatus::Canceled,
                    _ => NavStatus::Aborted,
                };
                st.borrow_mut().result = Some((goal, status));
            }
            Err(e) => {
                log_warn!(&log, "goal rejected: {e}");
                st.borrow_mut().result = Some((goal, NavStatus::Aborted));
            }
        }
    });
}

/// banned areas on the map grid: 100 inside a navigator abort zone, 60 inside a failed spot, else 0
fn banned_grid(m: &Grid, areas: &[((f64, f64), f64, bool)]) -> Grid {
    let mut g = Grid::new(m.meta, vec![0; m.data.len()]);
    let res = m.meta.resolution;
    for ((cx, cy), r, zone) in areas {
        let v = if *zone { 100 } else { 60 };
        let k = (r / res).ceil() as i64;
        let Some(c) = m.world_to_cell(*cx, *cy) else { continue };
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
    g
}

fn frontier_markers(frame: &str, frontiers: &[Frontier], _views: &[View], unseen: &[(f64, f64)], chained: Option<(f64, f64)>) -> MarkerArray {
    // the lookahead goal (picked during the current goal, sent after it): a green sphere
    let mut next = viz::base(frame, "chained_goal", 0, viz::SPHERE);
    next.scale.x = 0.3;
    next.scale.y = 0.3;
    next.scale.z = 0.3;
    next.color = viz::color(0.0, 1.0, 0.0, 0.9);
    match chained {
        Some((x, y)) => next.pose.position = r2r::geometry_msgs::msg::Point { x, y, z: 0.15 },
        None => next.action = viz::DELETE,
    }
    let mut pts = viz::base(frame, "frontier_goals", 0, viz::POINTS);
    pts.scale.x = 0.12;
    pts.scale.y = 0.12;
    pts.color = viz::color(0.2, 0.6, 1.0, 0.9);
    pts.points = frontiers
        .iter()
        .map(|f| r2r::geometry_msgs::msg::Point { x: f.goal.0, y: f.goal.1, z: 0.05 })
        .collect();
    let mut cams = viz::base(frame, "camera_views", 0, viz::POINTS);
    cams.scale.x = 0.12;
    cams.scale.y = 0.12;
    cams.color = viz::color(1.0, 0.5, 0.0, 0.9);
    // the orange dots mark the wall each view looks at (v.target), not the standoff pose 1.2 m in front of it,
    // so they sit on the unseen fog; the goal sent to the navigator still uses the standoff pose (v.x, v.y)
    cams.points = unseen.iter().map(|&(x, y)| r2r::geometry_msgs::msg::Point { x, y, z: 0.05 }).collect();
    MarkerArray { markers: vec![viz::delete_all(frame), pts, cams, next] }
}
