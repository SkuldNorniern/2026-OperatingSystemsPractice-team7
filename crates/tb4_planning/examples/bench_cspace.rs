//! Times the map-side stages on a saved map: distance field, CSpace and a long plan, at the map's own
//! resolution and at a finer one (each cell split in `SPLIT`x`SPLIT`, default 2).
//! usage: cargo run --release -p tb4_planning --example bench_cspace -- MAP.pgm RESOLUTION
use std::time::Instant;
use tb4_core::{DistanceField, Grid, GridMeta};
use tb4_planning::{CSpace, CSpaceParams, Planner, PlannerParams};

fn load(path: &str, res: f64) -> Grid {
    let b = std::fs::read(path).expect("read pgm");
    // P5 header: magic, width, height, maxval, each separated by whitespace
    let mut fields = Vec::new();
    let mut i = 0;
    while fields.len() < 4 {
        while b[i].is_ascii_whitespace() { i += 1; }
        if b[i] == b'#' { while b[i] != b'\n' { i += 1; } continue; }
        let s = i;
        while !b[i].is_ascii_whitespace() { i += 1; }
        fields.push(String::from_utf8_lossy(&b[s..i]).to_string());
    }
    let (w, h): (usize, usize) = (fields[1].parse().unwrap(), fields[2].parse().unwrap());
    let px = &b[i + 1..i + 1 + w * h];
    let mut data = vec![0i8; w * h];
    for y in 0..h {
        for x in 0..w {
            // pgm rows run top-down, the grid bottom-up
            let p = px[(h - 1 - y) * w + x];
            data[y * w + x] = match p { 0..=50 => 100, 251..=255 => 0, _ => -1 };
        }
    }
    Grid::new(GridMeta { width: w as u32, height: h as u32, resolution: res, origin_x: 0.0, origin_y: 0.0 }, data)
}

fn split(g: &Grid, k: usize) -> Grid {
    let (w, h) = (g.meta.width as usize, g.meta.height as usize);
    let mut data = vec![0i8; w * h * k * k];
    for y in 0..h * k {
        for x in 0..w * k {
            data[y * w * k + x] = g.data[(y / k) * w + x / k];
        }
    }
    Grid::new(GridMeta { width: (w * k) as u32, height: (h * k) as u32, resolution: g.meta.resolution / k as f64, ..g.meta }, data)
}

fn time<T>(n: usize, mut f: impl FnMut() -> T) -> (T, f64) {
    let mut out = f();
    let t = Instant::now();
    for _ in 0..n { out = f(); }
    (out, t.elapsed().as_secs_f64() * 1e3 / n as f64)
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let base = load(&a[1], a[2].parse().unwrap());
    let k: usize = std::env::var("SPLIT").ok().and_then(|v| v.parse().ok()).unwrap_or(2);
    let p = CSpaceParams { robot_radius: 0.1836, ..CSpaceParams::default() };
    for g in [base.clone(), split(&base, k)] {
        let cells = g.data.len();
        let (_, t_df) = time(10, || DistanceField::from_grid(&g, 65, false));
        let (_, t_df1) = time(10, || DistanceField::from_grid_threads(&g, 65, false, 1));
        println!("   distance field: {t_df1:.1} ms on 1 thread, {t_df:.1} ms on {}", tb4_core::dist::worker_count());
        let (cs, t_cs) = time(5, || CSpace::new(&g, &p));
        // a long plan: across the largest known-free component, between its two cells farthest apart along x+y
        let comp = cs.components(false);
        let mut count = std::collections::HashMap::new();
        for &c in comp.iter().filter(|&&c| c != 0) {
            *count.entry(c).or_insert(0usize) += 1;
        }
        let big = *count.iter().max_by_key(|e| e.1).unwrap().0;
        let w = g.meta.width as usize;
        let at = |i: usize| ((i % w) as f64 * g.meta.resolution + 0.5 * g.meta.resolution, (i / w) as f64 * g.meta.resolution + 0.5 * g.meta.resolution);
        let free: Vec<(f64, f64)> = (0..cells).filter(|&i| comp[i] == big && cs.dist.dist[i] > 0.35).map(at).collect();
        let s = *free.iter().min_by(|a, b| (a.0 + a.1).total_cmp(&(b.0 + b.1))).unwrap();
        let e = *free.iter().max_by(|a, b| (a.0 + a.1).total_cmp(&(b.0 + b.1))).unwrap();
        let mut planner = Planner::new();
        let (res, t_pl) = time(3, || planner.lazy_theta_star(&cs, s, e, &PlannerParams::default()));
        let len = res.as_ref().map(|r| tb4_planning::path_length(&r.points)).unwrap_or(f64::NAN);
        println!("{:.3} m cells, {}x{} = {cells}: distance field {t_df:.1} ms, cspace {t_cs:.1} ms, plan {:.1} m {t_pl:.1} ms",
                 g.meta.resolution, g.meta.width, g.meta.height, len);
    }
}
