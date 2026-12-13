// rerun tracker on a recorded run: map + observations.csv written by marker_mapper
// cargo run --release -p tb4_markers --example replay -- <run dir> [map name] [origin shift]
use std::collections::BTreeMap;

use tb4_core::{Grid, GridMeta};
use tb4_markers::{LocateParams, Observation, Source, TrackParams, Tracker, fuse};

fn load_map(dir: &str, name: &str, shift: f64) -> Grid {
    let yaml = std::fs::read_to_string(format!("{dir}/{name}.yaml")).expect("map yaml");
    let field = |k: &str| yaml.lines().find_map(|l| l.trim().strip_prefix(k)).map(|v| v.trim().to_owned()).unwrap();
    let res: f64 = field("resolution:").parse().unwrap();
    let o: Vec<f64> = field("origin:").trim_matches(|c| c == '[' || c == ']').split(',').map(|v| v.trim().parse().unwrap()).collect();
    let pgm = std::fs::read(format!("{dir}/{name}.pgm")).expect("map pgm");
    let mut fields = Vec::new();
    let mut i = 0;
    while fields.len() < 4 {
        while pgm[i].is_ascii_whitespace() {
            i += 1;
        }
        if pgm[i] == b'#' {
            while pgm[i] != b'\n' {
                i += 1;
            }
            continue;
        }
        let s = i;
        while !pgm[i].is_ascii_whitespace() {
            i += 1;
        }
        fields.push(String::from_utf8_lossy(&pgm[s..i]).to_string());
    }
    let (w, h): (usize, usize) = (fields[1].parse().unwrap(), fields[2].parse().unwrap());
    let px = &pgm[i + 1..];
    // pgm rows go top down, grid rows bottom up. map_saver trinary: 0 occupied, 254 free, else unknown
    let mut data = vec![-1i8; w * h];
    for y in 0..h {
        for x in 0..w {
            data[(h - 1 - y) * w + x] = match px[y * w + x] {
                0..=50 => 100,
                250..=255 => 0,
                _ => -1,
            };
        }
    }
    Grid::new(GridMeta { width: w as u32, height: h as u32, resolution: res, origin_x: o[0] + shift, origin_y: o[1] + shift }, data)
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let dir = args.first().expect("run dir");
    let name = args.get(1).map_or("map", |s| s.as_str());
    let shift: f64 = args.get(2).map_or(0.0, |s| s.parse().unwrap());
    let grid = load_map(dir, name, shift);
    let csv = std::fs::read_to_string(format!("{dir}/observations.csv")).expect("observations.csv");
    let obs: Vec<Observation> = csv
        .lines()
        .skip(1)
        .filter_map(|l| {
            let v: Vec<f64> = l.split(',').map(|x| x.parse().ok()).collect::<Option<_>>()?;
            // 10th column: detection quality (newer recordings); older ones: unknown
            Some(Observation { quality: v.get(9).copied().unwrap_or(f64::NAN), id: v[1] as i64, camera: (v[2], v[3], v[4]), bearing: (v[5], v[6], v[7]), pnp_range: v[8], depth_range: v.get(10).copied().unwrap_or(0.0) })
        })
        .collect();
    // the lidar settings of the same yaml as TRACK (below), else the code defaults
    let mut lp = match std::env::var("TRACK").ok() {
        Some(t) => {
            let path = if t == "robot" { "host_ws/ros2_ws/src/team7_bringup/config/team7.yaml".to_owned() } else { t };
            let yaml = std::fs::read_to_string(&path).expect("TRACK yaml");
            LocateParams::from_params(&tb4_markers::MapperYaml(tb4_markers::mapper_section(&yaml)))
        }
        None => LocateParams::default(),
    };
    if let Some(v) = std::env::var("LP_range_ratio_gate").ok().and_then(|v| v.parse().ok()) {
        lp.range_ratio_gate = v;
    }
    if let Some(v) = std::env::var("LP_max_range").ok().and_then(|v| v.parse().ok()) {
        lp.max_range = v;
    }
    // DEBUG=n: raycast details of first n observations per id
    let dbg: usize = std::env::var("DEBUG").ok().and_then(|v| v.parse().ok()).unwrap_or(0);
    let mut shown: BTreeMap<i64, usize> = BTreeMap::new();
    for o in &obs {
        let n = shown.entry(o.id).or_default();
        if *n >= dbg {
            continue;
        }
        *n += 1;
        let (bx, by, _) = o.bearing;
        let h = bx.hypot(by);
        let (dx, dy) = (bx / h, by / h);
        let ang = dy.atan2(dx);
        let hit = grid.raycast(o.camera.0, o.camera.1, dx, dy, lp.max_range, lp.occupied_threshold);
        let flat = hit.as_ref().map(|h| tb4_markers::surface_around(&grid, (o.camera.0, o.camera.1), ang, h.range, &lp));
        let wall = hit.as_ref().and_then(|h| tb4_markers::wall_hit(&grid, (o.camera.0, o.camera.1), (dx, dy), h.range, &lp));
        println!("dbg id {} ang {:.1} pnp {:.2} hit {:?} flat {:?} wall {:?}", o.id, ang.to_degrees(), o.pnp_range * h,
            hit.map(|h| (h.range * 1000.0).round() / 1000.0), flat, wall);
    }
    // TRACK=robot: marker_mapper's section of the repo's team7.yaml; TRACK=<file>: of that yaml (a run's saved
    // config/team7.yaml); unset: TrackParams::default()
    let tp = match std::env::var("TRACK").ok() {
        Some(t) => {
            let path = if t == "robot" { "host_ws/ros2_ws/src/team7_bringup/config/team7.yaml".to_owned() } else { t };
            TrackParams::from_mapper_yaml(&std::fs::read_to_string(&path).expect("TRACK yaml"), |dict, flips| {
                tb4_aruco::Dictionary::by_name(dict).map(|d| d.barcode_ids(flips)).unwrap_or_default()
            })
        }
        None => TrackParams::default(),
    };
    // one-off overrides for testing: TP_<field>=value (floats; min_views/min_wall_views are usize)
    let mut tp = tp;
    let env = |k: &str| std::env::var(format!("TP_{k}")).ok();
    if let Some(v) = env("max_consistency").and_then(|v| v.parse().ok()) { tp.max_consistency = v; }
    if let Some(v) = env("scale_tolerance").and_then(|v| v.parse().ok()) { tp.scale_tolerance = v; }
    if let Some(v) = env("max_spread").and_then(|v| v.parse().ok()) { tp.max_spread = v; }
    if let Some(v) = env("min_wall_views").and_then(|v| v.parse().ok()) { tp.min_wall_views = v; }
    if let Some(v) = env("min_wall_fraction").and_then(|v| v.parse().ok()) { tp.min_wall_fraction = v; }
    if let Some(v) = env("min_views").and_then(|v| v.parse().ok()) { tp.min_views = v; }
    if let Some(v) = env("scale_min_samples").and_then(|v| v.parse().ok()) { tp.scale_min_samples = v; }
    if let Some(v) = env("require_scale_all").and_then(|v| v.parse::<i32>().ok()) { tp.require_scale_all = v != 0; }
    if let Some(v) = env("max_triangulation_gap").and_then(|v| v.parse().ok()) { tp.max_triangulation_gap = v; }
    if let Some(v) = env("min_triangulation_spread").and_then(|v| v.parse().ok()) { tp.min_triangulation_spread = v; }
    if let Some(v) = env("edge_triangulation_gap").and_then(|v| v.parse().ok()) { tp.edge_triangulation_gap = v; }
    if let Some(v) = env("edge_ratio_gate").and_then(|v| v.parse().ok()) { tp.edge_ratio_gate = v; }
    if let Some(v) = env("pnp_only_spread").and_then(|v| v.parse().ok()) { tp.pnp_only_spread = v; }
    if let Some(v) = env("pnp_only_max_consistency").and_then(|v| v.parse().ok()) { tp.pnp_only_max_consistency = v; }
    if let Some(v) = env("ray_agree_m").and_then(|v| v.parse().ok()) { tp.ray_agree_m = v; }
    if let Some(v) = env("pnp_agree_m").and_then(|v| v.parse().ok()) { tp.pnp_agree_m = v; }
    if let Some(v) = env("follow_ratio").and_then(|v| v.parse().ok()) { tp.follow_ratio = v; }
    if let Some(v) = env("min_view_quality").and_then(|v| v.parse().ok()) { tp.min_view_quality = v; }
    if let Some(v) = env("min_confidence").and_then(|v| v.parse().ok()) { tp.min_confidence = v; }
    if let Some(v) = env("glass_max_resid").and_then(|v| v.parse().ok()) { tp.glass_max_resid = v; }
    if let Some(v) = env("cluster_radius").and_then(|v| v.parse().ok()) { tp.cluster_radius = v; }
    if let Some(v) = env("min_cluster_share").and_then(|v| v.parse().ok()) { tp.min_cluster_share = v; }
    if let Some(v) = env("strict_min_views").and_then(|v| v.parse().ok()) { tp.strict_min_views = v; }
    if let Some(v) = env("ray_resid_m").and_then(|v| v.parse().ok()) { tp.ray_resid_m = v; }
    if let Some(v) = env("free_space_clear").and_then(|v| v.parse().ok()) { tp.free_space_clear = v; }
    if let Some(v) = env("tri_position").and_then(|v| v.parse::<i32>().ok()) { tp.tri_position = v != 0; }
    if let Some(v) = env("strict_ids").map(|v| v.split(',').filter_map(|x| x.parse().ok()).collect::<Vec<i64>>()) { tp.strict_ids = v; }
    if std::env::var("SHOWTP").is_ok() { eprintln!("strict {:?} scale_all {} gap {}", tp.strict_ids, tp.require_scale_all, tp.max_triangulation_gap); }
    let mut tr = Tracker::new(tp);
    let mut first_confirm: BTreeMap<i64, usize> = BTreeMap::new();
    let mut per_id: BTreeMap<i64, usize> = BTreeMap::new();
    // confirmed after the last observation of each id: a later drop prints "lost"
    let mut shown: BTreeMap<i64, bool> = BTreeMap::new();
    // [ray, pnp/scaled]: (views, in mapped free space, within 0.6 m of the camera)
    let mut placed = [(0usize, 0usize, 0usize); 2];
    for (k, o) in obs.iter().enumerate() {
        *per_id.entry(o.id).or_default() += 1;
        if let Some(e) = tr.observe(Some(&grid), o, &lp) {
            // placement check: a marker cannot sit in mapped free space, nor inside the robot
            let free = grid.world_to_cell(e.x, e.y).is_some_and(|c| (0..=25).contains(&grid.get(c)));
            let d = (e.x - o.camera.0).hypot(e.y - o.camera.1);
            let s = &mut placed[(e.source != Source::Raycast) as usize];
            s.0 += 1;
            s.1 += free as usize;
            s.2 += (d < 0.6) as usize;
            if std::env::var("PLACED").is_ok() && free {
                let h = o.bearing.0.hypot(o.bearing.1);
                let run = tb4_markers::free_run(&grid, (o.camera.0, o.camera.1), (o.bearing.0 / h, o.bearing.1 / h), 6.0);
                println!("free-space view id {} {:?} d {d:.2} pnp {:.2} free run {run:.2}", o.id, e.source, o.pnp_range * h);
            }
        }
        // FOLLOW=id: that id's follow ratio and confirmation after each of its observations
        if std::env::var("FOLLOW").ok().and_then(|v| v.parse::<i64>().ok()) == Some(o.id) {
            let est = tr.estimates(o.id);
            let fr = tb4_markers::follow_ratio(est);
            let c = tr.target(o.id).is_some_and(|t| t.confirmed);
            let last = est.last().map(|e| format!("({:.2}, {:.2}) {:?} range {:.2}", e.x, e.y, e.source, e.range)).unwrap_or_default();
            let tri = tb4_markers::triangulate_robust(est, 0.1).map(|t| {
                let resid: Vec<f64> = est.iter().map(|e| ((t.x - e.x) * e.dir.1 - (t.y - e.y) * e.dir.0).abs()).collect();
                format!("tri ({:.2}, {:.2}) spread {:.1} deg resid max {:.2}", t.x, t.y, t.spread.to_degrees(), resid.iter().fold(0.0f64, |a, &b| a.max(b)))
            });
            println!("follow obs {k} views {} ratio {} confirmed {c} last {last} {}", est.len(), fr.map_or("-".to_owned(), |r| format!("{r:.2}")), tri.unwrap_or_default());
        }
        let now_confirmed = tr.target(o.id).is_some_and(|t| t.confirmed);
        if first_confirm.contains_key(&o.id) && now_confirmed != *shown.get(&o.id).unwrap_or(&true) {
            println!("{} id {} at obs {k}", if now_confirmed { "back" } else { "lost" }, o.id);
        }
        shown.insert(o.id, now_confirmed);
        if let Some(t) = tr.target(o.id).filter(|t| t.confirmed) && !first_confirm.contains_key(&o.id) {
            println!("confirm id {} at obs {k}: ({:.2}, {:.2}) {} views, share {:.2} of {}", o.id, t.x, t.y, t.views, tr.cluster_share(o.id), tr.estimates(o.id).len());
            first_confirm.entry(o.id).or_insert(k);
        }
    }
    println!("{} observations, map {}x{} res {}", obs.len(), grid.meta.width, grid.meta.height, grid.meta.resolution);
    for (name, (n, free, near)) in ["ray", "pnp"].iter().zip(placed) {
        println!("placed {name}: {n} views, {free} in mapped free space, {near} within 0.6 m of the camera");
    }
    for t in tr.targets() {
        let [r, n, k, d] = tr.sources(t.id);
        let est = tr.estimates(t.id);
        let f = fuse(est);
        println!("id {:3}: ({:.3}, {:.3}) {} views of {} obs (ray {r} pnp {n} scaled {k} depth {d}) scale {:?} sigma {:.3} consistency {:.2} confirmed {} first at obs {:?}",
            t.id, t.x, t.y, t.views, per_id[&t.id], tr.scale(t.id).map(|s| (s * 1000.0).round() / 1000.0), f.sigma, f.consistency, t.confirmed, first_confirm.get(&t.id));
        if !t.confirmed {
            println!("         still failing: {}", tr.pending(t.id).join(", "));
        }
        if let Some(r) = tb4_markers::follow_ratio(est) {
            println!("         follow ratio {r:.2} (views' spread along the bearing / the cameras')");
        }
        if std::env::var("VIEWS").is_ok() {
            for e in est {
                println!("         view {:?} ({:.3}, {:.3}) dir ({:.3}, {:.3}) along {:.3} across {:.3}", e.source, e.x, e.y, e.dir.0, e.dir.1, e.sigma_along, e.sigma_across);
            }
        }
        // GT=id:x,y — views within 0.5 m of a known true position, and the target's error
        if let Some((gid, gx, gy)) = std::env::var("GT").ok().and_then(|g| {
            let (i, xy) = g.split_once(':')?;
            let (x, y) = xy.split_once(',')?;
            Some((i.parse::<i64>().ok()?, x.parse::<f64>().ok()?, y.parse::<f64>().ok()?))
        }) && gid == t.id
        {
            let near = est.iter().filter(|e| (e.x - gx).hypot(e.y - gy) <= 0.5).count();
            println!("         ground truth: {near} of {} views within 0.5 m, target error {:.2} m", est.len(), (t.x - gx).hypot(t.y - gy));
        }
        let ray: Vec<_> = est.iter().filter(|e| e.source == Source::Raycast).collect();
        if !ray.is_empty() {
            let sx = ray.iter().map(|e| e.x).sum::<f64>() / ray.len() as f64;
            let sy = ray.iter().map(|e| e.y).sum::<f64>() / ray.len() as f64;
            let sd = (ray.iter().map(|e| (e.x - sx).powi(2) + (e.y - sy).powi(2)).sum::<f64>() / ray.len() as f64).sqrt();
            println!("         raycast mean ({sx:.3}, {sy:.3}) rms spread {sd:.3}");
        }
    }
}
