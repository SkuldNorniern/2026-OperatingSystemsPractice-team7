use std::cell::RefCell;
use std::rc::Rc;
use std::sync::{Arc, Mutex, mpsc};
use std::time::{Duration, Instant};

use futures::StreamExt;
use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;
use r2r::geometry_msgs::msg::{Point, TransformStamped};
use r2r::nav_msgs::msg::OccupancyGrid;
use r2r::sensor_msgs::msg::LaserScan;
use r2r::tf2_msgs::msg::TFMessage;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{QosProfile, log_info, log_warn};
use tb4_core::nalgebra::Point3;
use tb4_core::{Pose2, Stamp, TfBuffer};
use tb4_slam::smooth::PoseSmoother;
use tb4_slam::{Slam, SlamParams};
use team7_nodes::{Params, pose_msg, spawn_tf_listener, stamp, viz};

/// What the SLAM worker thread hands to the publishers. The worker owns the scan queue and updates the
/// Slam (13 ms mean, 127 ms on a loop closure, replay 20261203_192924); before, that ran on the same thread
/// as the 20 Hz map->odom publisher, which then stalled for the whole update.
#[derive(Default)]
struct Shared {
    map_to_odom: Pose2,
    map_dirty: bool,
    last_stamp: r2r::builtin_interfaces::msg::Time,
}

struct State {
    last_map: Instant,
    /// last published grid, sent again when nothing changed so consumers see map is alive
    grid: Option<OccupancyGrid>,
    /// latest scan stamp (s) and when it arrived: the replay clock for map->odom
    scan_clock: Option<(f64, Instant)>,
    tf_failures: u64,
    /// published map->odom, blended towards the estimate
    smoother: PoseSmoother,
    last_tick: Instant,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "slam", "")?;
    let log = node.logger().to_owned();
    let p = Params(&node);

    let d = SlamParams::default();
    let sp = SlamParams {
        resolution: p.f64("resolution", d.resolution),
        min_travel_dist: p.f64("min_travel_dist", d.min_travel_dist),
        min_travel_yaw: p.f64("min_travel_yaw", d.min_travel_yaw),
        max_range: p.f64("max_range", d.max_range),
        min_match_score: p.f64("min_match_score", d.min_match_score),
        loop_search_radius: p.f64("loop_search_radius", d.loop_search_radius),
        loop_prefer_oldest: p.bool("loop_prefer_oldest", d.loop_prefer_oldest),
        icp: p.bool("icp", d.icp),
        icp_max_flatness: p.f64("icp_max_flatness", d.icp_max_flatness),
        publish_occupied_on: p.f64("publish_occupied_on", d.publish_occupied_on as f64) as f32,
        publish_occupied_keep: p.f64("publish_occupied_keep", d.publish_occupied_keep as f64) as f32,
        loop_min_score: p.f64("loop_min_score", d.loop_min_score),
        loop_max_unexplained: p.f64("loop_max_unexplained", d.loop_max_unexplained),
        loop_unexplained_per_m: p.f64("loop_unexplained_per_m", d.loop_unexplained_per_m),
        loop_robust_phi: p.f64("loop_robust_phi", d.loop_robust_phi),
        prior_weight_ang: p.f64("prior_weight_ang", d.prior_weight_ang),
        prior_weight_lin: p.f64("prior_weight_lin", d.prior_weight_lin),
        ..d
    };
    let scan_topic = p.string("scan_topic", "/scan");
    let map_frame = p.string("map_frame", "map");
    let odom_frame = p.string("odom_frame", "odom");
    let base_frame = p.string("base_frame", "base_link");
    let map_period = Duration::from_secs_f64(p.f64("map_publish_period", 1.0));
    // off: stamp map->odom slightly ahead of the clock (current live behaviour)
    // on: stamp it with the latest scan time, so it lines up with the odometry
    let scan_stamp_tf = p.f64("map_odom_scan_stamp", 0.0) > 0.5;
    // Replays (use_sim_time): stamp map->odom on the bag's clock, as the latest scan stamp plus the time
    // since it came. The node's ROS clock gave wall time there (2026-12-04: map->odom 19 h after the bag's
    // odom->base, the viewer reset its TF about 6x a second and the robot flickered). Live: unchanged.
    let replay_clock = p.bool("use_sim_time", false);
    let tf_period = Duration::from_secs_f64(p.f64("transform_publish_period", 0.05));
    // odometry is looked up at scan stamp + this (s); negative when scan stamps run ahead of odom
    // published map->odom: correction time constant (s, 0 = off) and jump limits (m, rad)
    let smoother = PoseSmoother::new(
        p.f64("map_odom_smoothing", 0.3),
        p.f64("map_odom_jump_lin", 0.1),
        p.f64("map_odom_jump_ang", 0.03),
    );
    let scan_time_offset_ns = (p.f64("scan_time_offset", 0.0) * 1e9).round() as i64;
    log_info!(&log, "own slam on {scan_topic}, map every {:.1}s", map_period.as_secs_f64());

    let pool = LocalPool::new();
    let spawner = pool.spawner();
    team7_nodes::spawn_param_services(&mut node, &spawner)?;
    let tf = Rc::new(RefCell::new(TfBuffer::new(10.0, 0.1)));
    spawn_tf_listener(&mut node, &spawner, tf.clone(), "/tf", "/tf_static")?;

    let slam = Arc::new(Mutex::new(Slam::new(sp)));
    let shared = Arc::new(Mutex::new(Shared::default()));
    let state = Rc::new(RefCell::new(State {
        last_map: Instant::now(),
        grid: None,
        scan_clock: None,
        tf_failures: 0,
        smoother,
        last_tick: Instant::now(),
    }));

    let scans = node.subscribe::<LaserScan>(&scan_topic, QosProfile::sensor_data())?;
    // the worker: every scan in order (none dropped), so the result is the same as updating inline
    let (scan_tx, scan_rx) = mpsc::channel::<(Pose2, Vec<(f64, f64)>, r2r::builtin_interfaces::msg::Time)>();
    {
        let (slam, shared, log2) = (slam.clone(), shared.clone(), log.clone());
        std::thread::spawn(move || {
            for (odom, pts, stamp) in scan_rx {
                let mut sl = slam.lock().unwrap();
                let before = sl.stats().loop_closures;
                if sl.update(odom, &pts).is_none() {
                    continue;
                }
                {
                    let mut sh = shared.lock().unwrap();
                    sh.map_to_odom = sl.map_to_odom();
                    sh.map_dirty = true;
                    sh.last_stamp = stamp;
                }
                let stats = sl.stats();
                if stats.loop_closures > before {
                    let (lin, ang) = stats.last_loop_correction;
                    log_info!(&log2, "loop closure #{} ({} keyframes, moved {:.3} m {:.3} rad, {} map redraws)",
                        stats.loop_closures, stats.keyframes, lin, ang, stats.map_redraws);
                }
                if stats.scans_processed % 200 == 0 {
                    log_info!(&log2, "{} scans, mean {:.1} ms, max {:.1} ms, {} fallbacks, icp {}/{}, {} loops, {} map redraws",
                        stats.scans_processed, stats.mean_update_ms, stats.max_update_ms, stats.match_fallbacks,
                        stats.icp_used, stats.icp_used + stats.icp_rejected, stats.loop_closures, stats.map_redraws);
                }
            }
        });
    }
    let st = state.clone();
    let tfb = tf.clone();
    let (log2, of, bf) = (log.clone(), odom_frame.clone(), base_frame.clone());
    spawner.spawn_local(scans.for_each(move |m| {
        let t = stamp(&m.header.stamp);
        st.borrow_mut().scan_clock = Some((m.header.stamp.sec as f64 + m.header.stamp.nanosec as f64 * 1e-9, Instant::now()));
        let b = tfb.borrow();
        let t_odom = Stamp(t.0 + scan_time_offset_ns);
        let (odom, base_t_laser) = match (b.lookup(&of, &bf, t_odom), b.lookup(&bf, &m.header.frame_id, t)) {
            (Ok(o), Ok(l)) => (Pose2::from_isometry(&o), l),
            (Err(e), _) | (_, Err(e)) => {
                let mut s = st.borrow_mut();
                s.tf_failures += 1;
                if s.tf_failures % 50 == 1 {
                    log_warn!(&log2, "tf for scan: {e} ({} failures)", s.tf_failures);
                }
                return futures::future::ready(());
            }
        };
        drop(b);
        let pts: Vec<(f64, f64)> = m
            .ranges
            .iter()
            .enumerate()
            .filter(|(_, r)| r.is_finite() && **r >= m.range_min)
            .map(|(i, r)| {
                let a = m.angle_min as f64 + i as f64 * m.angle_increment as f64;
                let q = base_t_laser * Point3::new(*r as f64 * a.cos(), *r as f64 * a.sin(), 0.0);
                (q.x, q.y)
            })
            .collect();
        let _ = scan_tx.send((odom, pts, m.header.stamp.clone()));
        futures::future::ready(())
    }))?;

    let map_pub = node.create_publisher::<OccupancyGrid>("/map", QosProfile::default().keep_last(1).reliable().transient_local())?;
    let graph_pub = node.create_publisher::<MarkerArray>("/team7/slam/graph", QosProfile::default())?;
    let tf_pub = node.create_publisher::<TFMessage>("/tf", QosProfile::default().keep_last(100))?;
    let clock = node.get_ros_clock();
    let mut timer = node.create_wall_timer(tf_period)?;
    let st = state.clone();
    spawner.spawn_local(async move {
        loop {
            if timer.tick().await.is_err() {
                return;
            }
            let mut s = st.borrow_mut();
            let now = match s.scan_clock {
                Some((t, at)) if replay_clock => {
                    // capped: when the bag player falls behind wall time (a loaded machine), running on would
                    // stamp ahead of the bag's own tf, and the viewer takes the older stamps for a restart
                    let t = t + at.elapsed().as_secs_f64().min(0.25);
                    r2r::builtin_interfaces::msg::Time { sec: t.floor() as i32, nanosec: ((t - t.floor()) * 1e9) as u32 }
                }
                _ => clock.lock().unwrap().get_now().map(|d| r2r::Clock::to_builtin_time(&d)).unwrap_or_default(),
            };
            let dt = s.last_tick.elapsed().as_secs_f64();
            s.last_tick = Instant::now();
            let (target, last_stamp) = {
                let sh = shared.lock().unwrap();
                (sh.map_to_odom, sh.last_stamp.clone())
            };
            let m2o = s.smoother.step(target, dt);
            // stamped slightly ahead like slam_toolbox so lookups at scan time succeed
            let mut ahead = now.clone();
            ahead.nanosec += 100_000_000;
            if ahead.nanosec >= 1_000_000_000 {
                ahead.nanosec -= 1_000_000_000;
                ahead.sec += 1;
            }
            let mut t = TransformStamped::default();
            t.header.stamp = if scan_stamp_tf { last_stamp } else { ahead };
            t.header.frame_id = map_frame.clone();
            t.child_frame_id = odom_frame.clone();
            let pm = pose_msg(m2o.x, m2o.y, m2o.yaw);
            t.transform.translation.x = pm.position.x;
            t.transform.translation.y = pm.position.y;
            t.transform.rotation = pm.orientation;
            let _ = tf_pub.publish(&TFMessage { transforms: vec![t] });

            if s.last_map.elapsed() >= map_period {
                let dirty = shared.lock().unwrap().map_dirty;
                if dirty || s.grid.is_none() {
                    // never wait for the worker: when it is mid-update, try again next tick
                    let Ok(mut sl) = slam.try_lock() else { continue };
                    shared.lock().unwrap().map_dirty = false;
                    s.grid = Some(team7_nodes::grid_msg(&sl.published_map(), &map_frame, &now));
                    let _ = graph_pub.publish(&graph_markers(&sl, &map_frame));
                }
                s.last_map = Instant::now();
                if let Some(g) = s.grid.as_mut() {
                    g.header.stamp = now.clone();
                    let _ = map_pub.publish(g);
                }
            }
        }
    })?;

    team7_nodes::run(node, pool, || false);
    Ok(())
}

fn graph_markers(slam: &Slam, frame: &str) -> MarkerArray {
    let kf = slam.keyframes();
    let pt = |p: &Pose2| Point { x: p.x, y: p.y, z: 0.05 };
    let mut nodes = viz::base(frame, "slam_keyframes", 0, viz::POINTS);
    nodes.scale.x = 0.06;
    nodes.scale.y = 0.06;
    nodes.color = viz::color(0.9, 0.5, 0.1, 0.9);
    nodes.points = kf.iter().map(pt).collect();
    let mut chain = viz::base(frame, "slam_odom_edges", 0, LINE_STRIP);
    chain.scale.x = 0.015;
    chain.color = viz::color(0.9, 0.5, 0.1, 0.5);
    chain.points = nodes.points.clone();
    let mut loops = viz::base(frame, "slam_loop_edges", 0, LINE_LIST);
    loops.scale.x = 0.03;
    loops.color = viz::color(1.0, 0.1, 0.8, 0.9);
    loops.points = slam
        .loop_edges()
        .iter()
        .filter(|(a, b)| *a < kf.len() && *b < kf.len())
        .flat_map(|(a, b)| [pt(&kf[*a]), pt(&kf[*b])])
        .collect();
    MarkerArray { markers: vec![viz::delete_all(frame), nodes, chain, loops] }
}

const LINE_STRIP: i32 = 4;
const LINE_LIST: i32 = 5;
