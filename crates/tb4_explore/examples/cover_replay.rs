// camera coverage along recorded poses, then the views left: run dir, poses csv (x,y,yaw)
use tb4_core::{Cell, Grid, GridMeta};
use tb4_explore::{Coverage, CoverageParams};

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
    let a: Vec<String> = std::env::args().collect();
    let g = load_map(&a[1], "map_autosave", 0.0);
    let poses: Vec<(f64, f64, f64)> = std::fs::read_to_string(&a[2]).unwrap().lines().filter_map(|l| {
        let v: Vec<f64> = l.split(',').filter_map(|x| x.parse().ok()).collect();
        (v.len() == 3).then(|| (v[0], v[1], v[2]))
    }).collect();
    let f = |k: &str, d: f64| std::env::var(k).ok().and_then(|v| v.parse().ok()).unwrap_or(d);
    let p = CoverageParams {
        half_fov: 0.47, range: 2.5, standoff: 1.875, max_cluster_cells: 40, max_incidence: 1.05,
        marker_half_width: 0.05, min_view_depth: 0.25,
        plain_wall_length: f("PLAIN", 2.0), glance_range: 4.0, glance_incidence: 1.2, object_axis: f("AXIS", 0.15), object_min_cells: f("MINC", 40.0) as usize, bump_depth: f("BUMP", 0.15), bump_min_cells: f("BMIN", 15.0) as usize,
        ..Default::default()
    };
    let mut fresh = Coverage::new();
    fresh.update(&g, (poses[0].0, poses[0].1, poses[0].2), &CoverageParams { range: 0.01, ..p.clone() });
    let all = fresh.views(&g, (poses[0].0, poses[0].1), &p);
    for v in all.iter().filter(|v| v.object) {
        println!("all {:.2} {:.2} {:.2} {:.2}", v.x, v.y, v.target.0, v.target.1);
    }
    println!("before any look: {} views, {} object faces", all.len(), all.iter().filter(|v| v.object).count());
    let mut cov = Coverage::new();
    // between poses: straight line, yaw swept in small steps (keyframes miss the turns in place)
    for w in poses.windows(2) {
        let (a0, b0) = (w[0], w[1]);
        let dy = (b0.2 - a0.2).sin().atan2((b0.2 - a0.2).cos());
        let n = ((dy.abs() / 0.05).ceil() as usize).max((((b0.0 - a0.0).hypot(b0.1 - a0.1)) / 0.05).ceil() as usize).max(1);
        for i in 0..n {
            let t = i as f64 / n as f64;
            cov.update(&g, (a0.0 + t * (b0.0 - a0.0), a0.1 + t * (b0.1 - a0.1), a0.2 + t * dy), &p);
        }
    }
    let last = *poses.last().unwrap();
    // TIMES=1: what one explorer decision costs on this map
    if std::env::var("TIMES").is_ok() {
        let ms = |f: &mut dyn FnMut()| {
            let t = std::time::Instant::now();
            for _ in 0..5 {
                f();
            }
            t.elapsed().as_secs_f64() * 200.0
        };
        let at = (last.0, last.1);
        let fp = tb4_explore::ExploreParams::default();
        println!("ms: views {:.1}, floor_views {:.1}, find_frontiers {:.1}",
            ms(&mut || { cov.views(&g, at, &p); }),
            ms(&mut || { cov.floor_views(&g, at, &CoverageParams { floor_square: 1.5, floor_min_cells: 400, ..p.clone() }); }),
            ms(&mut || { tb4_explore::find_frontiers(&g, at, &fp); }));
    }
    let views = cov.views(&g, (last.0, last.1), &p);
    let obj: Vec<_> = views.iter().filter(|v| v.object).collect();
    println!("{} views, {} object faces", views.len(), obj.len());
    for v in obj {
        println!("left {:.2} {:.2} {:.2} {:.2}", v.x, v.y, v.target.0, v.target.1);
    }
    // plain wall views still open
    for v in views.iter().filter(|v| !v.object) {
        println!("wall {:.2} {:.2} {:.2} {:.2}", v.x, v.y, v.target.0, v.target.1);
    }
    // wall cells seen, for a picture: SEEN=file
    if let Ok(path) = std::env::var("SEEN") {
        let mut out = String::new();
        for i in 0..g.data.len() {
            let c = Cell { x: (i % g.meta.width as usize) as u32, y: (i / g.meta.width as usize) as u32 };
            if g.get(c) >= 65 && cov.is_seen(&g, c) {
                let (x, y) = g.cell_to_world(c);
                out += &format!("{x:.2} {y:.2}\n");
            }
        }
        std::fs::write(path, out).unwrap();
    }
}
