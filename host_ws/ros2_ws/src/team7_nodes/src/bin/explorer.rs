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
use team7_nodes::{Params, grid_from_msg, pose_msg, spawn_tf_listener, topic, viz};
use tb4_core::{Grid, Pose2, Stamp, TfBuffer};
use tb4_explore::{
    CameraScale,
    Action, ExplorerParams, ExplorerPolicy, Frontier, MarkerHint, NavStatus, Place, TickInput,
    View,
};

type Nav = NavigateToPose::Action;

/// s without a new odom -> base transform before the robot counts as silent (odom comes at 20 Hz)
const ROBOT_SILENT_SECS: f64 = 2.0;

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
    /// the navigator's error_msg with an abort (why the plan failed)
    abort_cause: Option<String>,
    /// wakes the decision loop at once (a goal result): the next goal goes out without waiting for the timer
    wake: futures::channel::mpsc::UnboundedSender<()>,
    viz_seq: u64,
    /// tentative markers from marker_mapper (/team7/marker_approach)
    markers: Vec<MarkerHint>,
    /// decide tick and coverage update run times, logged every 10 s
    timing: [Timing; 2],
    /// yaw and time of the last coverage update, for the turn rate (motion blur)
    cov_yaw: Option<(f64, Instant)>,
    timing_logged: Instant,
    /// newest odom -> base stamp seen and when (node time) it last moved on: the robot is silent when it stops
    base_seen: Option<(Stamp, f64)>,
    silent_logged: bool,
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
    let params = ExplorerParams::from_params(&p);
    let approach_topic = p.string("approach_topic", topic::MARKER_APPROACH);
    let map_frame = Rc::new(p.string("map_frame", "map"));
    let base_frame = Rc::new(p.string("base_frame", "base_link"));
    let map_topic = p.string("coverage_map_topic", "/map");
    let camera_scale = CameraScale::from_params(&p);
    let info_topic = p.string("camera_info_topic", "/oakd/rgb/camera_info");
    // px over camera_info's fx when > 0, as aruco_detector's camera_fx
    let camera_fx = p.f64("camera_fx", 0.0);
    let period = Duration::from_secs_f64(p.f64("period", 1.0));
    let coverage_period = Duration::from_secs_f64(p.f64("coverage_period", 0.2));
    let overlay_period = Duration::from_secs_f64(p.f64("overlay_period", 1.0));
    let costmap_topic = p.string("costmap_topic", "/global_costmap/costmap");
    let nav_action = p.string("nav_action", "/navigate_to_pose");
    let tf_topic = p.string("tf_topic", "/tf");
    let tf_static_topic = p.string("tf_static_topic", "/tf_static");

    let pool = LocalPool::new();
    let spawner = pool.spawner();
    let tf = Rc::new(RefCell::new(TfBuffer::new(10.0, 0.2)));
    spawn_tf_listener(&mut node, &spawner, tf.clone(), &tf_topic, &tf_static_topic)?;

    let (wake, mut wake_rx) = futures::channel::mpsc::unbounded::<()>();
    let state = Rc::new(RefCell::new(State {
        wake,
        policy: ExplorerPolicy::new(params, 0.0),
        t0: Instant::now(),
        grid: None,
        map: None,
        grid_received: 0.0,
        abort_cause: None,
        done: false,
        handle: None,
        result: None,
        viz_seq: 0,
        markers: Vec::new(),
        timing: [Timing::default(); 2],
        timing_logged: Instant::now(),
        base_seen: None,
        silent_logged: false,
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

    // the navigator's bumper marks (glass, low obstacles): walls for frontiers and views
    let marks_sub = node.subscribe::<MarkerArray>(topic::BUMP_MARKS, QosProfile::default().reliable().transient_local())?;
    let st = state.clone();
    spawner.spawn_local(marks_sub.for_each(move |m| {
        let pts = m.markers.iter().filter(|mk| mk.ns == "bump_marks").flat_map(|mk| mk.points.iter().map(|p| (p.x, p.y))).collect();
        st.borrow_mut().policy.set_marks(pts);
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
        topic::MISSION_STATE,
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
                let (r, half) = st.borrow_mut().policy.set_camera(&camera_scale, f64::from(i.width), if camera_fx > 0.0 { camera_fx } else { i.k[0] });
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
    // camera coverage follows the camera pose at this rate (was a fixed 5 Hz); fog and banned grids every overlay_period
    let mut cov_timer = node.create_wall_timer(coverage_period)?;
    let fog_pub = node.create_publisher::<OccupancyGrid>("/team7/camera_fog", QosProfile::default())?;
    let ban_pub = node.create_publisher::<OccupancyGrid>(topic::BANNED_GRID, QosProfile::default())?;
    let mut clock = r2r::Clock::create(r2r::ClockType::RosTime)?;
    let (st, tfc, mf, bf) = (state.clone(), tf.clone(), map_frame.clone(), base_frame.clone());
    spawner.spawn_local(async move {
        let mut last_overlay = Instant::now();
        while cov_timer.tick().await.is_ok() {
            if last_overlay.elapsed() >= overlay_period {
                last_overlay = Instant::now();
                let s = st.borrow();
                if let Some(m) = s.map.as_ref() {
                    let now = clock.get_now().map(|t| r2r::Clock::to_builtin_time(&t)).unwrap_or_default();
                    let fog = Grid::new(m.meta, s.policy.coverage().fog(m, 65));
                    let _ = fog_pub.publish(&team7_nodes::grid_msg(&fog, &mf, &now));
                    let bg = s.policy.banned_grid(m);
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
            // the timer, or a goal result: whichever comes first
            {
                let t = timer.tick();
                futures::pin_mut!(t);
                match futures::future::select(t, wake_rx.next()).await {
                    futures::future::Either::Left((Err(_), _)) | futures::future::Either::Right((None, _)) => return,
                    _ => {}
                }
            }
            while wake_rx.try_recv().is_ok() {}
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
    // a silent robot (battery cut out, network gone: live 20261209_193536 at 11 %) leaves the last pose in tf, and
    // every goal then failed "no progress" for 140 s and banned its spot. Without a fresh base pose the policy only
    // waits: nothing is sent, cancelled or banned until the robot is back
    let newest = tf.newest(io.base_frame);
    if let Some(n) = newest
        && s.base_seen.is_none_or(|(b, _)| n > b)
    {
        s.base_seen = Some((n, now));
    }
    let silent = s.base_seen.map(|(_, at)| now - at).filter(|age| *age > ROBOT_SILENT_SECS);
    match (silent, s.silent_logged) {
        (Some(age), false) => {
            log_warn!(log, "robot silent: no new {} pose for {age:.1} s; exploration paused (battery or network?)", io.base_frame);
            s.silent_logged = true;
        }
        (None, true) => {
            log_info!(log, "robot pose is back: exploration resumed");
            s.silent_logged = false;
        }
        _ => {}
    }
    let robot = match silent {
        Some(age) => Err(format!("robot silent for {age:.1} s")),
        None => tf
            .lookup(io.map_frame, io.base_frame, Stamp::LATEST)
            .map(|t| Pose2::from_isometry(&t))
            .map_err(|e| e.to_string()),
    };
    // the floor the camera reads now, for team7_viz
    let area = match (&robot, s.map.as_ref()) {
        (Ok(r), Some(m)) => s.policy.camera_area(m, *r),
        _ => Vec::new(),
    };
    let cause = s.abort_cause.take();
    s.policy.set_abort_cause(cause);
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
    let unseen = s.map.as_ref().map_or_else(Vec::new, |m| s.policy.unseen_floor_dots(m, 0.5, 65));
    s.viz_seq = seq;
    let chained = s.policy.next_goal();
    let mut fm = frontier_markers(io.map_frame, frontiers, views, &unseen, chained);
    fm.markers.extend(place_markers(io.map_frame, s.policy.places()));
    fm.markers.push(camera_area_marker(io.map_frame, &area));
    let _ = io.pubs.frontiers.publish(&fm);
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
                let (status, cause) = match result.await {
                    Ok((GoalStatus::Succeeded, _)) => (NavStatus::Succeeded, None),
                    Ok((GoalStatus::Canceled, _)) => (NavStatus::Canceled, None),
                    Ok((_, r)) => (NavStatus::Aborted, Some(r.error_msg).filter(|m| !m.is_empty())),
                    Err(_) => (NavStatus::Aborted, None),
                };
                let mut s = st.borrow_mut();
                s.result = Some((goal, status));
                s.abort_cause = cause;
                let _ = s.wake.unbounded_send(());
            }
            Err(e) => {
                log_warn!(&log, "goal rejected: {e}");
                let mut s = st.borrow_mut();
                s.result = Some((goal, NavStatus::Aborted));
                let _ = s.wake.unbounded_send(());
            }
        }
    });
}

/// banned areas on the map grid: 100 inside a navigator abort zone, 60 inside a failed spot, else 0
/// outline of the floor the camera reads a marker on now (Coverage::reading_area)
fn camera_area_marker(frame: &str, area: &[(f64, f64)]) -> r2r::visualization_msgs::msg::Marker {
    let mut m = viz::base(frame, "camera_area", 0, viz::LINE_STRIP);
    m.scale.x = 0.03;
    m.color = viz::color(0.59, 0.92, 1.0, 0.8);
    if area.len() < 3 {
        m.action = viz::DELETE;
    }
    m.points = area.iter().map(|&(x, y)| r2r::geometry_msgs::msg::Point { x, y, z: 0.03 }).collect();
    m
}

/// quadtree places as square outlines: dim for the ones with work, yellow for the held one
fn place_markers(frame: &str, places: &[Place]) -> [r2r::visualization_msgs::msg::Marker; 2] {
    let mut all = viz::base(frame, "places", 0, viz::LINE_LIST);
    all.scale.x = 0.03;
    all.color = viz::color(0.4, 0.8, 1.0, 0.5);
    let mut held = viz::base(frame, "place_held", 0, viz::LINE_LIST);
    held.scale.x = 0.06;
    held.color = viz::color(1.0, 0.9, 0.1, 0.9);
    for pl in places {
        let (x0, y0, x1, y1) = (pl.min.0, pl.min.1, pl.min.0 + pl.side, pl.min.1 + pl.side);
        let c = [(x0, y0), (x1, y0), (x1, y1), (x0, y1)];
        let m = if pl.held { &mut held } else { &mut all };
        for k in 0..4 {
            let (a, b) = (c[k], c[(k + 1) % 4]);
            m.points.push(r2r::geometry_msgs::msg::Point { x: a.0, y: a.1, z: 0.02 });
            m.points.push(r2r::geometry_msgs::msg::Point { x: b.0, y: b.1, z: 0.02 });
        }
    }
    [all, held]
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
