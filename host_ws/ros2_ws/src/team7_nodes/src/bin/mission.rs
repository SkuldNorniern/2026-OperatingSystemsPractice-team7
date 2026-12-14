use std::cell::RefCell;
use std::path::{Path, PathBuf};
use std::process::{Child, Command, Stdio};
use std::rc::Rc;
use std::time::{Duration, Instant};

use futures::StreamExt;
use futures::executor::LocalPool;
use futures::task::LocalSpawnExt;
use r2r::action_msgs::srv::CancelGoal;
use r2r::visualization_msgs::msg::MarkerArray;
use r2r::{QosProfile, log_error, log_info, log_warn};
use tb4_markers::Found;
use team7_nodes::{Params, topic};

const LATCHED: QosProfile = QosProfile::default().keep_last(1).reliable().transient_local();

/// "Hz:ms Hz:ms" notes for the Create 3 speaker (0 Hz = rest): a rising C major arpeggio on a new confirmed target
const CONFIRM_CHIME: &str = "1047:110 1319:110 1568:110 2093:260";
/// two notes up when a target is visited
const VISIT_CHIME: &str = "784:120 1175:200";
/// the run is over: a finish fanfare, D major up to a held top D (D F# A D, rest, B C# D)
const DONE_CHIME: &str = "1175:100 1480:100 1760:100 2349:220 0:80 1976:110 2217:110 2349:520";
/// every target found: Korobeiniki, the 19th century Russian folk song (public domain), A minor, 8-bit style
const ALL_CHIME: &str = "1319:240 988:120 1047:120 1175:240 1047:120 988:120 880:215 0:25 880:120 1047:120 1319:240 1175:120 1047:120 988:360 1047:120 1175:240 1319:240 1047:240 880:215 0:25 880:240 0:240 0:120 1175:240 1397:120 1760:240 1568:120 1397:120 1319:360 1047:120 1319:240 1175:120 1047:120 988:215 0:25 988:120 1047:120 1175:240 1319:240 1047:240 880:215 0:25 880:240";

/// "Hz:ms Hz:ms" to notes, bad pairs skipped
fn chime(s: &str) -> Vec<(u16, u32)> {
    s.split_whitespace()
        .filter_map(|n| {
            let (hz, ms) = n.split_once(':')?;
            Some((hz.parse().ok()?, ms.parse().ok()?))
        })
        .collect()
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let ctx = r2r::Context::create()?;
    let mut node = r2r::Node::create(ctx, "mission", "")?;
    let log = node.logger().to_owned();

    let p = Params(&node);
    let expected = p.i64("expected_targets", 3) as usize;
    let time_limit = Duration::from_secs_f64(p.f64("time_limit", 590.0));
    // done only when every expected target is also visited (the robot came within 1 m: marker_mapper's visit_radius)
    let require_visit = p.bool("require_visit", false);
    // s after DONE and the map save, then the node exits (the launch stops the run on it); 0 = keep running
    let exit_after_done = p.f64("exit_after_done", 0.0);
    let finished: Rc<std::cell::Cell<Option<Instant>>> = Rc::default();
    let fin = finished.clone();
    let autosave_period = Duration::from_secs_f64(p.f64("autosave_period", 60.0));
    let out_dir = team7_nodes::expand_home(&p.string("output_dir", "~/team7_run"));
    let map_name = p.string("map_name", "map");
    let map_topic = p.string("map_topic", "/map");
    let nav_action = p.string("nav_action", "/navigate_to_pose");
    let origin_shift = p.f64("map_origin_shift", 0.0);
    // Create 3 speaker, notes only. Empty = quiet
    let audio_topic = p.string("audio_topic", "");
    let confirm_chime = chime(&p.string("confirm_chime", CONFIRM_CHIME));
    let visit_chime = chime(&p.string("visit_chime", VISIT_CHIME));
    let done_chime = chime(&p.string("done_chime", DONE_CHIME));
    let all_chime = chime(&p.string("all_chime", ALL_CHIME));
    std::fs::create_dir_all(&out_dir)?;

    let pub_state = node.create_publisher::<r2r::std_msgs::msg::String>(topic::MISSION_STATE, LATCHED)?;
    let pub_resume = node.create_publisher::<r2r::std_msgs::msg::Bool>("/explore/resume", QosProfile::default())?;
    let pub_audio = if audio_topic.is_empty() {
        None
    } else {
        Some(node.create_publisher::<r2r::irobot_create_msgs::msg::AudioNoteVector>(&audio_topic, QosProfile::default())?)
    };
    let play = move |notes: &[(u16, u32)]| {
        if let Some(pb) = &pub_audio {
            let notes = notes
                .iter()
                .map(|&(frequency, ms)| r2r::irobot_create_msgs::msg::AudioNote {
                    frequency,
                    max_runtime: r2r::builtin_interfaces::msg::Duration { sec: (ms / 1000) as i32, nanosec: ms % 1000 * 1_000_000 },
                })
                .collect();
            let _ = pb.publish(&r2r::irobot_create_msgs::msg::AudioNoteVector { notes, append: false, ..Default::default() });
        }
    };
    let cancel = node.create_client::<CancelGoal::Service>(
        &format!("{nav_action}/_action/cancel_goal"),
        QosProfile::services_default(),
    )?;

    let found: Rc<RefCell<Found>> = Rc::default();
    let targets = node.subscribe::<MarkerArray>(topic::TARGETS, QosProfile::default())?;
    let f = found.clone();
    let pool = LocalPool::new();
    let spawner = pool.spawner();
    team7_nodes::spawn_param_services(&mut node, &spawner)?;
    spawner.spawn_local(targets.for_each(move |m| {
        // whole message replaces the set, a LOST id stops counting
        f.borrow_mut().update(m.markers.iter().map(|mk| (mk.ns.as_str(), mk.id)));
        futures::future::ready(())
    }))?;

    let mut timer = node.create_wall_timer(Duration::from_millis(500))?;
    spawner.spawn_local(async move {
        let start = Instant::now();
        let mut last_save = start;
        let mut saver: Option<Child> = None;
        let _ = pub_state.publish(&r2r::std_msgs::msg::String { data: "RUNNING".into() });
        log_info!(&log, "mission started: {expected} targets, {:.0} s limit, output {}", time_limit.as_secs_f64(), out_dir.display());
        let mut last_count = 0;
        let mut last_visited = 0;
        loop {
            if timer.tick().await.is_err() {
                return;
            }
            let elapsed = start.elapsed();
            let n = found.borrow().len();
            if n > last_count {
                play(&confirm_chime);
            }
            if n != last_count {
                log_info!(&log, "{n}/{expected} targets confirmed at {:.1} s: {:?}", elapsed.as_secs_f64(), found.borrow().ids());
                last_count = n;
            }
            if let Some(c) = saver.as_mut()
                && let Ok(Some(_)) = c.try_wait()
            {
                saver = None;
            }
            let visited = found.borrow().visited();
            if visited > last_visited && n == last_count {
                play(&visit_chime);
            }
            if visited != last_visited {
                log_info!(&log, "{visited}/{expected} targets visited at {:.1} s", elapsed.as_secs_f64());
                last_visited = visited;
            }
            let all = n >= expected && (!require_visit || visited >= expected);
            if all || elapsed >= time_limit {
                let why = if all { "all targets found" } else { "time limit" };
                play(if all { &all_chime } else { &done_chime });
                log_info!(&log, "DONE ({why}) after {:.1} s with {n}/{expected} targets", elapsed.as_secs_f64());
                let _ = pub_state.publish(&r2r::std_msgs::msg::String { data: "DONE".into() });
                let _ = pub_resume.publish(&r2r::std_msgs::msg::Bool { data: false });
                // empty goal_info cancels all goals. no await, it hangs if nav2 is down
                if let Err(e) = cancel.request(&CancelGoal::Request::default()) {
                    log_warn!(&log, "cancel_goal request failed: {e}");
                }
                if let Some(mut c) = saver.take() {
                    let _ = c.wait();
                }
                match save_map(&out_dir, &map_name, &map_topic).and_then(|mut c| c.wait()) {
                    Ok(s) if s.success() => {
                        shift_origin(&out_dir.join(format!("{map_name}.yaml")), origin_shift, &log);
                        log_info!(&log, "map saved to {}", out_dir.join(&map_name).display())
                    }
                    Ok(s) => log_error!(&log, "map_saver_cli exited with {s}"),
                    Err(e) => log_error!(&log, "map_saver_cli failed to start: {e}"),
                }
                log_info!(&log, "targets: {}", out_dir.join("targets.csv").display());
                if exit_after_done > 0.0 {
                    log_info!(&log, "closing the run in {exit_after_done:.0} s");
                }
                fin.set(Some(Instant::now()));
                return;
            }
            if saver.is_none() && last_save.elapsed() >= autosave_period {
                last_save = Instant::now();
                match save_map(&out_dir, &format!("{map_name}_autosave"), &map_topic) {
                    Ok(c) => saver = Some(c),
                    Err(e) => log_warn!(&log, "autosave failed to start: {e}"),
                }
            }
        }
    })?;

    team7_nodes::run(node, pool, move || {
        exit_after_done > 0.0 && finished.get().is_some_and(|t| t.elapsed().as_secs_f64() >= exit_after_done)
    });
    Ok(())
}

/// fix slam backend's known grid origin error in saved yaml, same shift marker_mapper uses
fn shift_origin(yaml: &Path, shift: f64, log: &str) {
    if shift == 0.0 {
        return;
    }
    let Ok(text) = std::fs::read_to_string(yaml) else { return };
    let out: Vec<String> = text
        .lines()
        .map(|l| {
            let Some(rest) = l.strip_prefix("origin: [") else { return l.to_string() };
            let v: Vec<f64> = rest.trim_end_matches(']').split(',').filter_map(|x| x.trim().parse().ok()).collect();
            if v.len() < 3 {
                return l.to_string();
            }
            format!("origin: [{:.3}, {:.3}, {}]", v[0] + shift, v[1] + shift, v[2])
        })
        .collect();
    if let Err(e) = team7_nodes::write_atomic(yaml, &(out.join("\n") + "\n")) {
        log_warn!(log, "cannot shift origin in {}: {e}", yaml.display());
    }
}

fn save_map(dir: &Path, name: &str, map_topic: &str) -> std::io::Result<Child> {
    let path: PathBuf = dir.join(name);
    Command::new("ros2")
        .args(["run", "nav2_map_server", "map_saver_cli", "-f"])
        .arg(&path)
        .args(["-t", map_topic, "--ros-args", "-p", "save_map_timeout:=10.0"])
        .args(["-p", "map_subscribe_transient_local:=true", "--log-level", "warn"])
        .stdin(Stdio::null())
        .spawn()
}
