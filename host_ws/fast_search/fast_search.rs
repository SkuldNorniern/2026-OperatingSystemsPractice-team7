//! fast_search: find the ArUco markers in a known room as fast as possible, from an unknown start pose.
//! All decisions are in tb4_search::Search; this node feeds it (TF pose, /map, marker hints, goal results,
//! mission state) and carries out its actions (NavigateToPose goals, cancels, localization in a thread).
//! Runs in place of the explorer: `run_demo.sh explorer:=fast_search` (or host_ws/scripts/run_fast_search.sh).

use std::cell::RefCell;
use std::collections::{HashMap, VecDeque};
use std::rc::Rc;
use std::sync::mpsc;
use std::time::{Duration, Instant};

use futures::StreamExt;
use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;
use r2r::nav_msgs::msg::OccupancyGrid;
use r2r::nav2_msgs::action::NavigateToPose;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{ActionClient, ActionClientGoal, GoalStatus, QosProfile, log_info, log_warn};
use tb4_core::{Grid, Pose2, Stamp, TfBuffer};
use tb4_search::{
    Action, Hint, LocalizeParams, Match, Phase, PlanParams, Rect, RoomModel, Se2, Search,
    SearchParams,
};
use team7_nodes::{Params, grid_from_msg, pose_msg, spawn_tf_listener, viz};

type Nav = NavigateToPose::Action;

struct State {
    search: Search,
    t0: Instant,
    map: Option<Grid>,
    hints: Vec<Hint>,
    done: bool,
    /// finished goals (id, succeeded), oldest first
    results: VecDeque<(u64, bool)>,
    handles: HashMap<u64, ActionClientGoal<Nav>>,
    /// localization running in a thread
    localizing: Option<mpsc::Receiver<Option<Match>>>,
    reference: Option<(Grid, Vec<bool>)>,
    last_yaw: Option<(f64, Instant)>,
    last_phase: Phase,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "fast_search", "")?;
    let log = node.logger().to_owned();

    let p = Params(&node);
    let map_frame = p.string("map_frame", "map");
    let base_frame = p.string("base_frame", "base_link");
    let map_topic = p.string("map_topic", "/map");
    let approach_topic = p.string("approach_topic", "/team7/marker_approach");
    let nav_action = p.string("nav_action", "/navigate_to_pose");
    let tf_topic = p.string("tf_topic", "/tf");
    let tf_static_topic = p.string("tf_static_topic", "/tf_static");
    let period = Duration::from_secs_f64(p.f64("period", 0.2));

    let d = PlanParams::default();
    let plan = PlanParams {
        camera_range: p.f64("camera_range", d.camera_range),
        half_fov: p.f64("half_fov_deg", d.half_fov.to_degrees()).to_radians(),
        fov_use: p.f64("fov_use", d.fov_use),
        max_incidence: p
            .f64("max_incidence_deg", d.max_incidence.to_degrees())
            .to_radians(),
        target_step: p.f64("target_step", d.target_step),
        lattice: p.f64("lattice", d.lattice),
        min_clearance: p.f64("min_clearance", d.min_clearance),
        drive_clearance: p.f64("drive_clearance", d.drive_clearance),
        min_gain: p.i64("min_gain", d.min_gain as i64).max(1) as usize,
        min_look_targets: p.i64("min_look_targets", d.min_look_targets as i64).max(1) as usize,
        coverage_goal: p.f64("coverage_goal", d.coverage_goal),
        speed: p.f64("speed", d.speed),
        turn_rate: p.f64("turn_rate", d.turn_rate),
        look_dwell: p.f64("look_dwell", d.look_dwell),
        occupied: p.i64("occupied_threshold", d.occupied as i64) as i8,
    };
    let dl = LocalizeParams::default();
    let localize = LocalizeParams {
        ambiguity_ratio: p.f64("ambiguity_ratio", dl.ambiguity_ratio),
        min_score: p.f64("min_match_score", dl.min_score),
        occupied: plan.occupied,
        ..dl
    };
    let ds = SearchParams::default();
    let params = SearchParams {
        plan,
        localize: localize.clone(),
        spin_steps: p.i64("spin_steps", ds.spin_steps as i64).max(1) as usize,
        relocate_dist: p.f64("relocate_dist", ds.relocate_dist),
        relocate_tries: p.i64("relocate_tries", ds.relocate_tries as i64).max(0) as usize,
        look_seen_skip: p.f64("look_seen_skip", ds.look_seen_skip),
        goal_timeout_base: p.f64("goal_timeout_base", ds.goal_timeout_base),
        goal_timeout_speed: p.f64("goal_timeout_speed", ds.goal_timeout_speed),
        approach: p.bool("approach", ds.approach),
        approach_standoff: p.f64("approach_standoff", ds.approach_standoff),
        approach_spread: p.f64("approach_spread", ds.approach_spread),
        approach_timeout: p.f64("approach_timeout", ds.approach_timeout),
        approach_dwell: p.f64("approach_dwell", ds.approach_dwell),
        max_seen_turn_rate: p.f64("max_seen_turn_rate", ds.max_seen_turn_rate),
        seen_cell: ds.seen_cell,
    };

    // the room: "drawing" (built-in model of the room drawing, editable by the room_* parameters), a saved
    // map.yaml from an earlier run (its frame is the room frame), or "none" (live map only)
    let reference_src = p.string("reference", "drawing");
    let res = p.f64("reference_resolution", 0.05);
    let reference = match reference_src.as_str() {
        "none" | "" => None,
        "drawing" => {
            let mut room = RoomModel::drawing();
            room.width = p.f64("room_width", room.width);
            room.height = p.f64("room_height", room.height);
            let obstacles = p.f64_list("room_obstacles");
            if !obstacles.is_empty() {
                room.obstacles = Rect::from_flat(&obstacles);
            }
            let keepout = p.f64_list("room_keepout");
            if !keepout.is_empty() {
                room.keepout = Rect::from_flat(&keepout);
            }
            room.keepout_is_solid = p.bool("keepout_is_solid", room.keepout_is_solid);
            let g = room.grid(res);
            let blocked = tb4_search::mask(&g, &room.keepout);
            log_info!(
                &log,
                "reference: room drawing {:.2} x {:.2} m, {} obstacles, {} keep-out areas",
                room.width,
                room.height,
                room.obstacles.len(),
                room.keepout.len()
            );
            Some((g, blocked))
        }
        path => match tb4_search::load_map_yaml(&team7_nodes::expand_home(path)) {
            Ok(g) => {
                let blocked =
                    tb4_search::mask(&g, &Rect::from_flat(&p.f64_list("reference_keepout")));
                log_info!(
                    &log,
                    "reference: saved map {path} ({}x{} cells)",
                    g.meta.width,
                    g.meta.height
                );
                Some((g, blocked))
            }
            Err(e) => {
                log_warn!(
                    &log,
                    "reference map not loaded ({e}); searching on the live map only"
                );
                None
            }
        },
    };

    let pool = LocalPool::new();
    let spawner = pool.spawner();
    team7_nodes::spawn_param_services(&mut node, &spawner)?;
    let tf = Rc::new(RefCell::new(TfBuffer::new(10.0, 0.2)));
    spawn_tf_listener(&mut node, &spawner, tf.clone(), &tf_topic, &tf_static_topic)?;

    let state = Rc::new(RefCell::new(State {
        search: Search::new(params, reference.clone()),
        t0: Instant::now(),
        map: None,
        hints: Vec::new(),
        done: false,
        results: VecDeque::new(),
        handles: HashMap::new(),
        localizing: None,
        reference,
        last_yaw: None,
        last_phase: Phase::Wait,
    }));

    let maps = node.subscribe::<OccupancyGrid>(
        &map_topic,
        QosProfile::default().reliable().transient_local(),
    )?;
    let st = state.clone();
    spawner.spawn_local(maps.for_each(move |m| {
        if let Some(g) = grid_from_msg(&m) {
            st.borrow_mut().map = Some(g);
        }
        futures::future::ready(())
    }))?;

    // marker_mapper's unconfirmed markers (ns "tentative", id = aruco id, yaw = face normal toward the free side)
    let approach_sub = node.subscribe::<MarkerArray>(&approach_topic, QosProfile::default())?;
    let st = state.clone();
    spawner.spawn_local(approach_sub.for_each(move |m| {
        st.borrow_mut().hints = m
            .markers
            .iter()
            .filter(|mk| mk.ns == "tentative")
            .map(|mk| {
                let (p, q) = (&mk.pose.position, &mk.pose.orientation);
                let facing =
                    (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                Hint {
                    id: mk.id as i64,
                    x: p.x,
                    y: p.y,
                    facing,
                }
            })
            .collect();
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
        views: node.create_publisher::<MarkerArray>("/team7/frontiers", QosProfile::default())?,
        room: node
            .create_publisher::<MarkerArray>("/team7/fast_search/room", QosProfile::default())?,
        goal: node.create_publisher::<r2r::geometry_msgs::msg::PoseStamped>(
            "/team7/goal",
            QosProfile::default(),
        )?,
        phase: node.create_publisher::<r2r::std_msgs::msg::String>(
            "/team7/fast_search/state",
            QosProfile::default(),
        )?,
    };
    let mut timer = node.create_wall_timer(period)?;

    let sp = spawner.clone();
    spawner.spawn_local(async move {
        log_info!(&log, "waiting for {nav_action} ...");
        if available.await.is_err() {
            log_warn!(&log, "action server never became available");
            return;
        }
        log_info!(&log, "navigation is up, starting the search");
        while timer.tick().await.is_ok() {
            tick(
                &log,
                &map_frame,
                &base_frame,
                &client,
                &sp,
                &pubs,
                &state,
                &tf.borrow(),
                &localize,
            );
        }
    })?;

    team7_nodes::run(node, pool, || false);
    Ok(())
}

struct Pubs {
    views: r2r::Publisher<MarkerArray>,
    room: r2r::Publisher<MarkerArray>,
    goal: r2r::Publisher<r2r::geometry_msgs::msg::PoseStamped>,
    phase: r2r::Publisher<r2r::std_msgs::msg::String>,
}

#[allow(clippy::too_many_arguments)]
fn tick(
    log: &str,
    map_frame: &str,
    base_frame: &str,
    client: &ActionClient<Nav>,
    spawner: &futures::executor::LocalSpawner,
    pubs: &Pubs,
    state: &Rc<RefCell<State>>,
    tf: &TfBuffer,
    localize: &LocalizeParams,
) {
    let mut s = state.borrow_mut();
    let s = &mut *s;
    let now = s.t0.elapsed().as_secs_f64();
    let robot = tf
        .lookup(map_frame, base_frame, Stamp::LATEST)
        .ok()
        .map(|t| {
            let r = Pose2::from_isometry(&t);
            (r.x, r.y, r.yaw)
        });

    // camera coverage (skipped while turning fast: those frames are blurred)
    if let Some(r) = robot {
        let rate = s.last_yaw.map_or(0.0, |(y, at)| {
            let dt = at.elapsed().as_secs_f64();
            if dt > 1e-3 {
                tb4_search::wrap(r.2 - y) / dt
            } else {
                0.0
            }
        });
        s.last_yaw = Some((r.2, Instant::now()));
        s.search.observe(r, rate, s.map.as_ref());
    }

    let mut actions = Vec::new();
    if let Some(rx) = &s.localizing
        && let Ok(m) = rx.try_recv()
    {
        s.localizing = None;
        if let Some(r) = robot {
            actions.extend(s.search.localized(now, m, r, s.map.as_ref()));
        }
    }
    let result = s.results.pop_front();
    actions.extend(
        s.search
            .tick(now, robot, s.map.as_ref(), result, &s.hints, s.done),
    );

    for a in actions {
        match a {
            Action::Info(m) => log_info!(log, "{m}"),
            Action::Warn(m) => log_warn!(log, "{m}"),
            Action::Cancel { id } => {
                if let Some(h) = s.handles.remove(&id) {
                    let _ = h.cancel();
                }
            }
            Action::Localize { points, robot } => {
                let (tx, rx) = mpsc::channel();
                let reference = s.reference.clone();
                let lp = localize.clone();
                log_info!(
                    log,
                    "localizing {} map points in the room ...",
                    points.len()
                );
                std::thread::spawn(move || {
                    let m = reference.and_then(|(g, blocked)| {
                        tb4_search::localize(&points, robot, &g, &blocked, &lp)
                    });
                    let _ = tx.send(m);
                });
                s.localizing = Some(rx);
            }
            Action::Send { id, x, y, yaw } => {
                send_goal(log, map_frame, client, spawner, pubs, state, id, x, y, yaw)
            }
        }
    }

    let phase = s.search.phase();
    if phase != s.last_phase {
        s.last_phase = phase;
        let _ = pubs.phase.publish(&r2r::std_msgs::msg::String {
            data: format!("{phase:?}"),
        });
    }
    let _ = pubs
        .views
        .publish(&view_markers(map_frame, &s.search.viewpoints_map()));
    if let (Some(tf), Some((g, _))) = (s.search.room_from_map(), s.reference.as_ref()) {
        let _ = pubs.room.publish(&room_markers(map_frame, g, tf));
    }
}

#[allow(clippy::too_many_arguments)]
fn send_goal(
    log: &str,
    map_frame: &str,
    client: &ActionClient<Nav>,
    spawner: &futures::executor::LocalSpawner,
    pubs: &Pubs,
    state: &Rc<RefCell<State>>,
    id: u64,
    x: f64,
    y: f64,
    yaw: f64,
) {
    let mut msg = NavigateToPose::Goal::default();
    msg.pose.header.frame_id = map_frame.to_owned();
    msg.pose.pose = pose_msg(x, y, yaw);
    let _ = pubs.goal.publish(&msg.pose);
    let request = match client.send_goal_request(msg) {
        Ok(r) => r,
        Err(e) => {
            log_warn!(log, "send_goal failed: {e}");
            // state is borrowed by the caller: report the failure on the next tick through a task
            let st = state.clone();
            let _ = spawner.spawn_local(async move {
                st.borrow_mut().results.push_back((id, false));
            });
            return;
        }
    };
    let st = state.clone();
    let log = log.to_owned();
    let _ = spawner.spawn_local(async move {
        match request.await {
            Ok((handle, result, _feedback)) => {
                {
                    let mut s = st.borrow_mut();
                    if s.done {
                        let _ = handle.cancel();
                    }
                    s.handles.insert(id, handle);
                }
                let ok = matches!(result.await, Ok((GoalStatus::Succeeded, _)));
                let mut s = st.borrow_mut();
                s.handles.remove(&id);
                s.results.push_back((id, ok));
            }
            Err(e) => {
                log_warn!(&log, "goal rejected: {e}");
                st.borrow_mut().results.push_back((id, false));
            }
        }
    });
}

/// remaining viewpoints as the viewer's orange camera views, the next one as the green chained goal
fn view_markers(frame: &str, vps: &[(f64, f64)]) -> MarkerArray {
    let mut cams = viz::base(frame, "camera_views", 0, viz::POINTS);
    cams.scale.x = 0.15;
    cams.scale.y = 0.15;
    cams.color = viz::color(1.0, 0.5, 0.0, 0.9);
    cams.points = vps
        .iter()
        .map(|&(x, y)| r2r::geometry_msgs::msg::Point { x, y, z: 0.05 })
        .collect();
    let mut next = viz::base(frame, "chained_goal", 0, viz::SPHERE);
    next.scale.x = 0.3;
    next.scale.y = 0.3;
    next.scale.z = 0.3;
    next.color = viz::color(0.0, 1.0, 0.0, 0.9);
    match vps.first() {
        Some(&(x, y)) => next.pose.position = r2r::geometry_msgs::msg::Point { x, y, z: 0.15 },
        None => next.action = viz::DELETE,
    }
    MarkerArray {
        markers: vec![cams, next],
    }
}

/// reference walls drawn in the map frame where localization put them (check the match in RViz)
fn room_markers(frame: &str, g: &Grid, room_from_map: Se2) -> MarkerArray {
    let map_from_room = room_from_map.inverse();
    let mut pts = viz::base(frame, "room_reference", 0, viz::POINTS);
    pts.scale.x = 0.06;
    pts.scale.y = 0.06;
    pts.color = viz::color(0.6, 0.2, 1.0, 0.8);
    let step = ((0.1 / g.meta.resolution).round() as usize).max(1);
    for cy in (0..g.meta.height as usize).step_by(step) {
        for cx in (0..g.meta.width as usize).step_by(step) {
            let c = tb4_core::Cell {
                x: cx as u32,
                y: cy as u32,
            };
            if g.get(c) < 65 {
                continue;
            }
            // wall surface only: a free neighbour within the step
            let free = [
                (step as i64, 0i64),
                (-(step as i64), 0),
                (0, step as i64),
                (0, -(step as i64)),
            ]
            .iter()
            .any(|(dx, dy)| {
                g.cell_checked(cx as i64 + dx, cy as i64 + dy)
                    .is_some_and(|n| (0..65).contains(&g.get(n)))
            });
            if free {
                let (x, y) = map_from_room.apply(g.cell_to_world(c));
                pts.points
                    .push(r2r::geometry_msgs::msg::Point { x, y, z: 0.02 });
            }
        }
    }
    MarkerArray { markers: vec![pts] }
}
