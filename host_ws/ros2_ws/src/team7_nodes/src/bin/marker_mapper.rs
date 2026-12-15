use std::cell::RefCell;
use std::collections::VecDeque;
use std::io::Write;
use std::path::PathBuf;
use std::rc::Rc;
use std::time::{Duration, Instant};

use futures::StreamExt;
use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;
use r2r::QosProfile;
use r2r::aruco_opencv_msgs::msg::ArucoDetection;
use r2r::geometry_msgs::msg::{Point, PoseArray};
use r2r::nav2_msgs::msg::SpeedLimit;
use r2r::nav_msgs::msg::OccupancyGrid;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{log_info, log_warn};
use team7_nodes::{Params, SharedTf, grid_from_msg, spawn_tf_listener, stamp, topic, viz};
use tb4_core::nalgebra::Point3;
use tb4_core::{Grid, TfBuffer};
use tb4_markers::{LocateParams, Observation, Source, Target, TrackParams, Tracker};

/// the camera views that saw a marker: the last `VIEW_RING` observations
const VIEW_RING: usize = 300;
/// wedge length (m) and half the camera field of view (rad)
const VIEW_LEN: f64 = 1.5;
const VIEW_HALF_FOV: f64 = 0.52;

struct State {
    grid: Option<Grid>,
    /// per observation: a wedge in the map frame from the camera xy along the bearing, as LINE_LIST pairs
    views: VecDeque<[(f64, f64); 6]>,
    tracker: Tracker,
    locate: LocateParams,
    map_frame: String,
    ignore_ids: Vec<i64>,
    /// the task's marker ids: when not empty, every other id is dropped before it becomes a view
    target_ids: Vec<i64>,
    /// chair-barcode ids (ARUCO_ORIGINAL 0, 341, 682, 1023): never approached on sight, they only confirm
    /// from a wall with a learned size
    approach_ignore: Vec<i64>,
    /// barcode-like ids: counted and confirmed by the wall rules, but never approached on sight
    barcode_ids: Vec<i64>,
    /// views a tentative marker needs before the explorer approaches it (2 let decoys like 255 send the robot away for 300 s)
    approach_min_views: usize,
    /// m: a confirmed marker stays an approach hint until the camera has been this close to it (the task scores a
    /// marker only when the robot came within 1 m); 0 = confirmed markers are never approached
    visit_radius: f64,
    /// closest the camera came to each confirmed marker (m)
    closest: std::collections::BTreeMap<i64, f64>,
    /// camera xy of every decode per id: a pass close by before the confirm counts as a visit (723 in 135551 at 0.56 m)
    seen_at: std::collections::BTreeMap<i64, Vec<(f64, f64)>>,
    csv_path: PathBuf,
    last_csv: String,
    out_dir: PathBuf,
    tf_failures: u64,
    /// detections skipped because the camera turned faster than max_turn_rate
    turn_skips: u64,
    stats: [u64; 2],
    slow_until: Option<Instant>,
    /// slow for a new id seen only while turning too fast to keep its frames
    slow_turn_until: Option<Instant>,
    /// every detection in map frame, for replaying tracker offline (tb4_markers example replay)
    obs_log: Option<std::io::BufWriter<std::fs::File>>,
    /// per observation: what the tracker made of it (estimate source, scale, consistency, confirmation)
    track_log: Option<std::io::BufWriter<std::fs::File>>,
}

#[derive(Clone, Copy)]
struct Slow {
    enabled: bool,
    percent: f64,
    /// % for a new id seen only in frames dropped for turning: low enough to turn under max_turn_rate
    turn_percent: f64,
    hold: Duration,
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "marker_mapper", "")?;
    let log = node.logger().to_owned();

    let (state, detections_topic, map_topic, tf_topic, tf_static_topic, slow, time_offset, max_turn_rate, origin_shift) = {
        let p = Params(&node);
        let locate = LocateParams::from_params(&p);
        let track = TrackParams {
            min_views: p.i64("min_views", 5) as usize,
            min_wall_views: p.i64("min_wall_views", 3) as usize,
            min_wall_fraction: p.f64("min_wall_fraction", 0.25),
            min_triangulation_spread: p.f64("min_triangulation_spread", 0.2),
            strong_wall_views: p.i64("strong_wall_views", 0).max(0) as usize,
            free_space_clear: p.f64("free_space_clear", 0.0).max(0.0),
            max_triangulation_gap: p.f64("max_triangulation_gap", 0.3),
            // barcode-like ids of the marker dictionary (computed, not a list); a yaml list overrides it
            strict_ids: {
                let listed = p.i64_list("strict_ids");
                if listed.is_empty() {
                    tb4_aruco::Dictionary::by_name(&p.string("marker_dict", "ARUCO_ORIGINAL"))
                        .map(|d| d.barcode_ids(p.i64("barcode_max_flips", 1) as u32))
                        .unwrap_or_default()
                } else {
                    listed
                }
            },
            require_scale_all: p.bool("require_scale_all", true),
            max_spread: p.f64("max_spread", 0.08),
            max_consistency: p.f64("max_consistency", 3.0),
            max_history: p.i64("max_history", 200) as usize,
            scale_tolerance: p.f64("scale_tolerance", 0.25),
            scale_min_samples: p.i64("scale_min_samples", 3) as usize,
            min_view_move: p.f64("min_view_move", 0.05),
            min_view_turn: p.f64("min_view_turn", 0.05),
            bearing_sigma: p.f64("bearing_sigma", 0.012),
            wall_sigma: p.f64("wall_sigma", 0.03),
            pnp_sigma: p.f64("pnp_sigma", 0.08),
            edge_ratio_gate: p.f64("edge_ratio_gate", 1.5),
            edge_triangulation_gap: p.f64("edge_triangulation_gap", 0.15),
            scale_learn_gate: p.f64("scale_learn_gate", 0.0),
            pnp_only_spread: p.f64("pnp_only_spread", 0.0),
            pnp_only_max_consistency: p.f64("pnp_only_max_consistency", 14.0),
            glass_max_resid: p.f64("glass_max_resid", 0.0),
            pnp_agree_m: p.f64("pnp_agree_m", 0.0),
            follow_ratio: p.f64("follow_ratio", 0.0),
            ray_agree_m: p.f64("ray_agree_m", 0.0),
            ray_resid_m: p.f64("ray_resid_m", 0.0),
            tri_position: p.bool("tri_position", false),
            // m: judge an id on its largest group of views, not on every place it was read; 0 = all views
            cluster_radius: p.f64("cluster_radius", 0.0),
            // share of an id's views its largest group must hold; also lets barcode-like ids confirm. 0 = off
            min_cluster_share: p.f64("min_cluster_share", 0.0),
            // views a barcode-like id needs before the share check may confirm it
            strict_min_views: p.i64("strict_min_views", 0) as usize,
            // detection quality (aruco_detector): below this a detection is dropped; 0 = off
            min_view_quality: p.f64("min_view_quality", 0.0),
            // detections with no lidar surface yet kept per id and placed again as the map grows; 0 = off
            retry_unmapped: p.i64("retry_unmapped", 0).max(0) as usize,
            // decodes an id needs before it confirms: a flickering barcode read stays out; 0 = off
            min_detections: p.i64("min_detections", 0).max(0) as usize,
            // confidence (from view quality) needed to confirm; barcode-like ids judged on it. 0 = off
            min_confidence: p.f64("min_confidence", 0.0),
            // aligned depth from aruco_detector (depth_topic): a lidar hit must agree with it within this share,
            // and it teaches the marker's scale. 0 = depth ignored
            depth_agree: p.f64("depth_agree", 0.0),
            depth_sigma: p.f64("depth_sigma", 0.03),
        };
        let out_dir = team7_nodes::expand_home(&p.string("output_dir", "~/team7_run"));
        let state = State {
            grid: None,
            views: VecDeque::with_capacity(VIEW_RING),
            tracker: Tracker::new(track),
            locate,
            map_frame: p.string("map_frame", "map"),
            ignore_ids: p.i64_list("ignore_ids"),
            target_ids: parse_ids(&p.string("target_ids", "")),
            approach_ignore: p.i64_list("approach_ignore_ids"),
            approach_min_views: p.i64("approach_min_views", 5) as usize,
            visit_radius: p.f64("visit_radius", 0.0),
            closest: std::collections::BTreeMap::new(),
            seen_at: std::collections::BTreeMap::new(),
            barcode_ids: tb4_aruco::Dictionary::by_name(&p.string("marker_dict", "ARUCO_ORIGINAL"))
                .map(|d| d.barcode_ids(p.i64("barcode_max_flips", 1) as u32))
                .unwrap_or_default(),
            csv_path: out_dir.join(p.string("csv_name", "targets.csv")),
            last_csv: String::new(),
            out_dir: out_dir.clone(),
            tf_failures: 0,
            turn_skips: 0,
            stats: [0, 0],
            slow_until: None,
            slow_turn_until: None,
            obs_log: p.bool("observation_log", true).then(|| {
                let path = out_dir.join("observations.csv");
                std::fs::create_dir_all(&out_dir).ok()?;
                let mut f = std::io::BufWriter::new(std::fs::File::create(path).ok()?);
                writeln!(f, "stamp,id,cam_x,cam_y,cam_z,bear_x,bear_y,bear_z,pnp_range,quality,depth_range").ok()?;
                Some(f)
            }).flatten(),
            track_log: p.bool("tracker_log", true).then(|| {
                let path = out_dir.join("tracker_log.csv");
                std::fs::create_dir_all(&out_dir).ok()?;
                let mut f = std::io::BufWriter::new(std::fs::File::create(path).ok()?);
                writeln!(f, "stamp,id,est_x,est_y,source,pnp_range,views,ray_views,pnp_views,scaled_views,scale,consistency,sigma,confirmed").ok()?;
                Some(f)
            }).flatten(),
        };
        // slow down while an unconfirmed marker is in view: less motion blur, faster confirm
        let slow = Slow {
            enabled: p.bool("slow_on_tentative", true),
            percent: p.f64("slow_percent", 40.0),
            turn_percent: p.f64("slow_turn_percent", 0.0),
            hold: Duration::from_secs_f64(p.f64("slow_hold", 2.5)),
        };
        (
            Rc::new(RefCell::new(state)),
            p.string("detections_topic", topic::ARUCO_DETECTIONS),
            p.string("map_topic", "/map"),
            p.string("tf_topic", "/tf"),
            p.string("tf_static_topic", "/tf_static"),
            slow,
            (p.f64("image_time_offset", 0.0) * 1e9) as i64,
            // rad/s: frames taken while the camera turned faster are skipped. Live 2026-11-25: bearings to
            // id 42 were off by ~5 deg (0.18 m at 2 m) at 0.7 rad/s turns, so its views never agreed
            p.f64("max_turn_rate", 0.3),
            // known grid origin error of the slam backend (m, both axes)
            p.f64("map_origin_shift", 0.0),
        )
    };
    {
        // header right away: file exists even with 0 confirmed, old run's targets in same dir gone
        let mut s = state.borrow_mut();
        let csv = tb4_markers::to_csv(&[]);
        match team7_nodes::write_atomic(&s.csv_path, &csv) {
            Ok(()) => s.last_csv = csv,
            Err(e) => log_warn!(&log, "cannot write {}: {e}", s.csv_path.display()),
        }
        log_info!(&log, "writing confirmed targets to {}", s.csv_path.display());
        if !s.target_ids.is_empty() {
            log_info!(&log, "only marker ids {:?} count (target_ids)", s.target_ids);
        }
    }

    let pool = LocalPool::new();
    let spawner = pool.spawner();
    team7_nodes::spawn_param_services(&mut node, &spawner)?;
    let tf: SharedTf = Rc::new(RefCell::new(TfBuffer::new(10.0, 0.1)));
    spawn_tf_listener(&mut node, &spawner, tf.clone(), &tf_topic, &tf_static_topic)?;

    let map_sub = node.subscribe::<OccupancyGrid>(&map_topic, QosProfile::default().reliable().transient_local())?;
    let st = state.clone();
    spawner.spawn_local(map_sub.for_each(move |m| {
        st.borrow_mut().grid = grid_from_msg(&m).map(|mut g| {
            g.meta.origin_x += origin_shift;
            g.meta.origin_y += origin_shift;
            g
        });
        futures::future::ready(())
    }))?;

    // SLAM keyframe poses: views are anchored to the keyframe they were taken near and move with it after a
    // loop closure, so views from before and after the closure stay one group
    let kf_sub = node.subscribe::<PoseArray>(topic::KEYFRAMES, QosProfile::default().keep_last(1).reliable().transient_local())?;
    let st = state.clone();
    let log5 = log.clone();
    spawner.spawn_local(kf_sub.for_each(move |m| {
        let kfs: Vec<tb4_core::Pose2> = m
            .poses
            .iter()
            .map(|p| {
                let q = &p.orientation;
                let yaw = (2.0 * (q.w * q.z + q.x * q.y)).atan2(1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                tb4_core::Pose2 { x: p.position.x + origin_shift, y: p.position.y + origin_shift, yaw }
            })
            .collect();
        let moved = st.borrow_mut().tracker.set_keyframes(&kfs);
        if moved > 0 {
            log_info!(&log5, "loop closure moved {moved} marker views with their keyframes ({} keyframes)", kfs.len());
        }
        futures::future::ready(())
    }))?;

    let pub_targets = node.create_publisher::<MarkerArray>(topic::TARGETS, QosProfile::default())?;
    // Tentative markers for the explorer's approach on sight: /team7/marker_approach,
    // visualization_msgs/MarkerArray, ns "tentative", id = aruco id, pose = fused position in the map
    // frame with yaw = face normal toward the free side it was seen from (Tracker::facing).
    // Only markers with 2+ views that are not confirmed; one that leaves the list was confirmed.
    let pub_approach = node.create_publisher::<MarkerArray>(topic::MARKER_APPROACH, QosProfile::default())?;
    // every camera view that saw a marker, as wedges (ns seen_views); the whole ring goes out on each new observation
    let pub_views = node.create_publisher::<MarkerArray>("/team7/views_seen", QosProfile::default())?;
    let det_sub = node.subscribe::<ArucoDetection>(&detections_topic, QosProfile::sensor_data())?;
    let st = state.clone();
    let log2 = log.clone();
    spawner.spawn_local(det_sub.for_each(move |det| {
        let mut s = st.borrow_mut();
        if det.markers.is_empty() {
            return futures::future::ready(());
        }
        let t_img = tb4_core::Stamp(stamp(&det.header.stamp).0 + time_offset);
        let cam = match tf.borrow().lookup(&s.map_frame, &det.header.frame_id, t_img) {
            Ok(t) => t,
            Err(e) => {
                s.tf_failures += 1;
                if s.tf_failures % 50 == 1 {
                    log_warn!(&log2, "tf {} <- {}: {e} ({} failures)", s.map_frame, det.header.frame_id, s.tf_failures);
                }
                return futures::future::ready(());
            }
        };
        // how close the camera has come to each confirmed marker; the first time inside visit_radius is logged.
        // Before the turn filter: a visit needs no sharp frame, and 4 in 071551 was stood at 0.8 m while turning
        let origin = cam * Point3::origin();
        if s.visit_radius > 0.0 {
            for t in s.tracker.targets().iter().filter(|t| t.confirmed) {
                let before = s.seen_at.get(&t.id).map_or(f64::INFINITY, |v| v.iter().map(|c| (t.x - c.0).hypot(t.y - c.1)).fold(f64::INFINITY, f64::min));
                let d = (t.x - origin.x).hypot(t.y - origin.y).min(before);
                let was = s.closest.get(&t.id).copied().unwrap_or(f64::INFINITY);
                if d < was {
                    s.closest.insert(t.id, d);
                    if was > s.visit_radius && d <= s.visit_radius {
                        log_info!(&log2, "visited marker {} at {:.2} m", t.id, d);
                    }
                }
            }
        }
        // camera heading 0.15 s earlier: a fast turn smears the bearing by the image delay
        let fwd_yaw = |t: &tb4_core::nalgebra::Isometry3<f64>| {
            let f = t.rotation * tb4_core::nalgebra::Vector3::z();
            f.y.atan2(f.x)
        };
        if max_turn_rate > 0.0
            && let Ok(prev) = tf.borrow().lookup(&s.map_frame, &det.header.frame_id, tb4_core::Stamp(t_img.0 - 150_000_000))
        {
            let d = fwd_yaw(&cam) - fwd_yaw(&prev);
            let rate = d.sin().atan2(d.cos()).abs() / 0.15;
            if rate > max_turn_rate {
                s.turn_skips += 1;
                // 3 in 072831: 50 of its 51 frames came mid-turn, never a target, so never slowed for
                let new = det.markers.iter().any(|m| {
                    let id = m.marker_id as i64;
                    !s.ignore_ids.contains(&id)
                        && !s.barcode_ids.contains(&id)
                        && (s.target_ids.is_empty() || s.target_ids.contains(&id))
                        && !s.tracker.targets().iter().any(|t| t.id == id && t.confirmed)
                });
                if slow.enabled && slow.turn_percent > 0.0 && new {
                    s.slow_turn_until = Some(Instant::now() + slow.hold);
                }
                return futures::future::ready(());
            }
        }
        let before: Vec<i64> = s.tracker.confirmed().iter().map(|t| t.id).collect();
        let mut views_added = false;
        for m in &det.markers {
            let id = m.marker_id as i64;
            if s.ignore_ids.contains(&id) || !(s.target_ids.is_empty() || s.target_ids.contains(&id)) {
                continue;
            }
            let p = &m.pose.position;
            let t_cam = tb4_core::Vector3::new(p.x, p.y, p.z);
            let range = t_cam.norm();
            if range < 1e-6 {
                continue;
            }
            let b = cam.rotation * (t_cam / range);
            // aruco_detector puts 1 + detection quality in the otherwise unused orientation.x; 0 (other
            // detectors, older recordings) = unknown
            let qx = m.pose.orientation.x;
            let quality = if (1.0..=2.0).contains(&qx) { qx - 1.0 } else { f64::NAN };
            // aruco_detector puts the depth range along the bearing (m) in orientation.y when depth is on, else 0
            let qy = m.pose.orientation.y;
            let depth_range = if qy.is_finite() && qy > 0.0 { qy } else { 0.0 };
            let obs = Observation { quality, id, camera: (origin.x, origin.y, origin.z), bearing: (b.x, b.y, b.z), pnp_range: range, depth_range };
            let st = &mut *s;
            let at = st.seen_at.entry(id).or_default();
            if at.len() < 5000 {
                at.push((origin.x, origin.y));
            }
            if b.x.hypot(b.y) > 1e-6 {
                if st.views.len() == VIEW_RING {
                    st.views.pop_front();
                }
                st.views.push_back(view_wedge((origin.x, origin.y), b.y.atan2(b.x)));
                views_added = true;
            }
            if let Some(f) = st.obs_log.as_mut() {
                let _ = writeln!(f, "{:.3},{id},{:.4},{:.4},{:.4},{:.6},{:.6},{:.6},{:.4},{:.3},{:.4}", t_img.0 as f64 * 1e-9,
                    origin.x, origin.y, origin.z, b.x, b.y, b.z, range, obs.quality, obs.depth_range);
            }
            let est = st.tracker.observe(st.grid.as_ref(), &obs, &st.locate);
            if let Some(e) = est.as_ref() {
                st.stats[(e.source != Source::Raycast) as usize] += 1;
            }
            if let Some(f) = st.track_log.as_mut() {
                let [ray, pnp, scaled, _] = st.tracker.sources(id);
                let fused = tb4_markers::fuse(st.tracker.estimates(id));
                let t = st.tracker.target(id);
                let src = match est.as_ref().map(|e| e.source) {
                    Some(Source::Raycast) => "ray",
                    Some(Source::PnpRange) => "pnp",
                    Some(Source::ScaledPnp) => "scaled",
                    Some(Source::Depth) => "depth",
                    None => "none",
                };
                let _ = writeln!(f, "{:.3},{id},{:.3},{:.3},{src},{:.3},{},{ray},{pnp},{scaled},{},{:.2},{:.3},{}",
                    t_img.0 as f64 * 1e-9,
                    t.as_ref().map_or(0.0, |t| t.x), t.as_ref().map_or(0.0, |t| t.y),
                    range,
                    t.as_ref().map_or(0, |t| t.views),
                    st.tracker.scale(id).map_or("na".to_owned(), |v| format!("{v:.3}")),
                    fused.consistency, fused.sigma,
                    t.as_ref().is_some_and(|t| t.confirmed));
            }
        }
        let targets = s.tracker.targets();
        let seen_unconfirmed = det.markers.iter().any(|m| {
            targets.iter().any(|t| t.id == m.marker_id as i64 && !t.confirmed)
        });
        if slow.enabled && seen_unconfirmed {
            s.slow_until = Some(Instant::now() + slow.hold);
        }
        for t in targets.iter().filter(|t| t.confirmed && !before.contains(&t.id)) {
            let [r, n, k, d] = s.tracker.sources(t.id);
            log_info!(&log2, "CONFIRMED target id={} at ({:.2}, {:.2}) from {} views (ray {r} scaled {k} pnp {n} depth {d}, scale {:.2})",
                t.id, t.x, t.y, t.views, s.tracker.scale(t.id).unwrap_or(f64::NAN));
        }
        for t in targets.iter().filter(|t| !t.confirmed && before.contains(&t.id)) {
            log_warn!(&log2, "LOST target id={} at ({:.2}, {:.2}), {} views, sigma {:.3}", t.id, t.x, t.y, t.views, t.spread);
        }
        let confirmed: Vec<Target> = targets.iter().filter(|t| t.confirmed).cloned().collect();
        let csv = tb4_markers::to_csv(&confirmed);
        if csv != s.last_csv {
            match team7_nodes::write_atomic(&s.csv_path, &csv) {
                Ok(()) => s.last_csv = csv,
                Err(e) => log_warn!(&log2, "cannot write {}: {e}", s.csv_path.display()),
            }
        }
        if let Some(f) = s.obs_log.as_mut() {
            let _ = f.flush();
        }
        if let Some(f) = s.track_log.as_mut() {
            let _ = f.flush();
        }
        let visit_radius = s.visit_radius;
        // barcode-like ids (0, 1023, ...) only once confirmed: as candidates they filled the view with noise
        let shown: Vec<Target> = targets.iter().filter(|t| t.confirmed || !s.barcode_ids.contains(&t.id)).cloned().collect();
        let _ = pub_targets.publish(&markers(&s.map_frame, &shown, |id| s.tracker.pending(id), |id| {
            visit_radius <= 0.0 || s.closest.get(&id).is_some_and(|d| *d <= visit_radius)
        }));
        if views_added {
            let _ = pub_views.publish(&views_markers(&s.map_frame, &s.views));
        }
        // marker id = aruco id, so the explorer keys approaches by id: without ids a jumping
        // estimate looked like a confirmation and the same chair label was approached 3 times
        let approach = MarkerArray {
            markers: targets
                .iter()
                .filter(|t| {
                    let unvisited = s.visit_radius > 0.0 && s.closest.get(&t.id).is_none_or(|d| *d > s.visit_radius);
                    (!t.confirmed || unvisited)
                        // or one view held steady: 817 decoded 35 and 24 times from the start spot only (141829, 142123);
                        // false ids with one view had 2-16 decodes
                        && (t.views >= s.approach_min_views || s.seen_at.get(&t.id).is_some_and(|v| v.len() >= STEADY_DECODES))
                        && !tb4_markers::misread_of_confirmed(t, &targets, s.tracker.params.min_views)
                        && !s.approach_ignore.contains(&t.id)
                        && !s.barcode_ids.contains(&t.id)
                        // no approach to open floor: an unknown size put 42 3.5x too near (12-11 224112, 213520)
                        && !s.grid.as_ref().is_some_and(|g| {
                            tb4_markers::free_round(g, t.x, t.y, s.tracker.params.free_space_clear)
                        })
                })
                .filter_map(|t| {
                    let yaw = s.tracker.facing(t.id, s.grid.as_ref(), s.locate.occupied_threshold)?;
                    let mut m = team7_nodes::viz::base(&s.map_frame, "tentative", t.id as i32, team7_nodes::viz::SPHERE);
                    m.pose = team7_nodes::pose_msg(t.x, t.y, yaw);
                    Some(m)
                })
                .collect(),
        };
        let _ = pub_approach.publish(&approach);
        futures::future::ready(())
    }))?;

    // mission DONE: dump unconfirmed estimates too, so time-limit run still has a best guess
    let mission = node.subscribe::<r2r::std_msgs::msg::String>(
        topic::MISSION_STATE,
        QosProfile::default().keep_last(1).reliable().transient_local(),
    )?;
    let st = state.clone();
    let log4 = log.clone();
    let mut dumped = false;
    spawner.spawn_local(mission.for_each(move |m| {
        if m.data == "DONE" && !dumped {
            dumped = true;
            let s = st.borrow();
            let tentative: Vec<Target> = s.tracker.targets().into_iter().filter(|t| !t.confirmed && t.views >= 2).collect();
            for t in &tentative {
                log_warn!(&log4, "UNCONFIRMED target id={} at ({:.2}, {:.2}) from {} views, sigma {:.3}", t.id, t.x, t.y, t.views, t.spread);
            }
            let path = s.out_dir.join("targets_tentative.csv");
            if let Err(e) = team7_nodes::write_atomic(&path, &tb4_markers::to_csv(&tentative)) {
                log_warn!(&log4, "cannot write {}: {e}", path.display());
            }
        }
        futures::future::ready(())
    }))?;

    // nav2_msgs/SpeedLimit on /speed_limit: Nav2 controller and our navigator both follow it, 0 = no limit
    let pub_limit = node.create_publisher::<SpeedLimit>(topic::SPEED_LIMIT, QosProfile::default())?;
    let mut timer = node.create_wall_timer(Duration::from_millis(200))?;
    let st = state.clone();
    let log3 = log.clone();
    spawner.spawn_local(async move {
        let mut active = 0.0;
        let mut last_pub = Instant::now();
        while timer.tick().await.is_ok() {
            let now = Instant::now();
            let turn = st.borrow().slow_turn_until.is_some_and(|t| now < t);
            let tentative = st.borrow().slow_until.is_some_and(|t| now < t);
            let pct = if turn { slow.turn_percent } else if tentative { slow.percent } else { 0.0 };
            let want = pct > 0.0;
            if pct != active || (want && last_pub.elapsed() >= Duration::from_secs(1)) {
                if pct != active {
                    log_info!(&log3, "speed limit {}", if want { format!("{pct:.0}%") } else { "off".into() });
                }
                let msg = SpeedLimit { percentage: true, speed_limit: pct, ..Default::default() };
                let _ = pub_limit.publish(&msg);
                active = pct;
                last_pub = Instant::now();
            }
        }
    })?;

    team7_nodes::run(node, pool, || false);
    Ok(())
}

/// a camera view seen from above: apex at the camera, rim points at the bearing +/- half fov
/// "8,19,29" or "8 19 29" -> [8, 19, 29]; empty = no whitelist
fn parse_ids(s: &str) -> Vec<i64> {
    s.split(|c: char| c == ',' || c.is_whitespace()).filter_map(|t| t.trim().parse().ok()).collect()
}

fn view_wedge(cam: (f64, f64), yaw: f64) -> [(f64, f64); 6] {
    let at = |a: f64| (cam.0 + VIEW_LEN * (yaw + a).cos(), cam.1 + VIEW_LEN * (yaw + a).sin());
    let (l, r) = (at(VIEW_HALF_FOV), at(-VIEW_HALF_FOV));
    // apex -> left, apex -> right, left -> right (the rim chord)
    [cam, l, cam, r, l, r]
}

/// the whole ring as one update: DELETEALL first, so wedges that left the ring disappear
fn views_markers(frame: &str, ring: &VecDeque<[(f64, f64); 6]>) -> MarkerArray {
    let mut out = vec![viz::delete_all(frame)];
    for (i, wedge) in ring.iter().enumerate() {
        let mut m = viz::base(frame, "seen_views", i as i32, viz::LINE_LIST);
        m.scale.x = 0.03;
        m.color = viz::color(0.35, 0.85, 0.55, 0.45);
        m.points = wedge.iter().map(|&(x, y)| Point { x, y, z: 0.0 }).collect();
        out.push(m);
    }
    MarkerArray { markers: out }
}

/// candidate labels: "ID 3? 5v | wall 1/3, angle 4/11 deg" (rules still failing after the bar)
/// decodes that send the explorer to a marker seen from one spot only
const STEADY_DECODES: usize = 20;

fn markers(frame: &str, targets: &[Target], pending: impl Fn(i64) -> Vec<String>, visited: impl Fn(i64) -> bool) -> MarkerArray {
    let mut out = vec![viz::delete_all(frame)];
    for t in targets {
        // mission counts a target as done once it is also visited: a flat ring under the sphere
        if t.confirmed && visited(t.id) {
            let mut v = viz::base(frame, tb4_markers::NS_VISITED, t.id as i32, viz::CYLINDER);
            v.pose.position.x = t.x;
            v.pose.position.y = t.y;
            v.scale.x = 0.4;
            v.scale.y = 0.4;
            v.scale.z = 0.02;
            v.color = viz::color(0.2, 0.5, 1.0, 0.8);
            out.push(v);
        }
        // mission counts ids in the confirmed namespace
        let ns = t.ns();
        let c = if t.confirmed { viz::color(0.1, 0.9, 0.2, 0.9) } else { viz::color(1.0, 0.8, 0.0, 0.6) };
        let mut s = viz::base(frame, ns, t.id as i32, viz::SPHERE);
        s.pose.position.x = t.x;
        s.pose.position.y = t.y;
        s.pose.position.z = 0.15;
        s.scale.x = 0.2;
        s.scale.y = 0.2;
        s.scale.z = 0.2;
        s.color = c.clone();
        let mut txt = viz::base(frame, &format!("{ns}_label"), t.id as i32, viz::TEXT_VIEW_FACING);
        txt.pose.position.x = t.x;
        txt.pose.position.y = t.y;
        txt.pose.position.z = 0.45;
        txt.scale.z = 0.25;
        txt.color = viz::color(1.0, 1.0, 1.0, 1.0);
        txt.text = if t.confirmed {
            format!("ID {} ({:.2}, {:.2})", t.id, t.x, t.y)
        } else {
            let why = pending(t.id);
            if why.is_empty() {
                format!("ID {}? {}v", t.id, t.views)
            } else {
                format!("ID {}? {}v | {}", t.id, t.views, why.join(", "))
            }
        };
        out.push(s);
        out.push(txt);
    }
    MarkerArray { markers: out }
}
