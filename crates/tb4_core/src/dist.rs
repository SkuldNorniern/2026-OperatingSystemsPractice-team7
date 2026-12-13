use crate::grid::{Cell, Grid, GridMeta, UNKNOWN};

#[derive(Debug, Clone)]
pub struct DistanceField {
    pub meta: GridMeta,
    /// metres to nearest obstacle cell centre, per cell, row-major like Grid
    pub dist: Vec<f32>,
}

impl DistanceField {
    /// exact euclidean distance transform (Felzenszwalb-Huttenlocher), O(cells). Columns, then rows, are
    /// split over threads on grids of PARALLEL_CELLS or more (the column pass runs on a transposed copy, so
    /// each thread owns whole contiguous columns).
    /// `from_grid` through a small per-thread cache of the last few fields: callers that build the field of
    /// the same map several times per decision (frontiers, camera views, approach viewpoints) pay once per map
    /// update. A hit needs the same size, origin, threshold, unknown rule and identical cells.
    pub fn cached(g: &Grid, occupied_threshold: i8, unknown_is_obstacle: bool) -> std::rc::Rc<Self> {
        type Entry = (GridMeta, i8, bool, Vec<i8>, std::rc::Rc<DistanceField>);
        thread_local! {
            static CACHE: std::cell::RefCell<Vec<Entry>> = const { std::cell::RefCell::new(Vec::new()) };
        }
        const KEEP: usize = 4;
        CACHE.with_borrow_mut(|c| {
            if let Some(k) = c.iter().position(|(m, t, u, d, _)| {
                *m == g.meta && *t == occupied_threshold && *u == unknown_is_obstacle && *d == g.data
            }) {
                let e = c.remove(k);
                let df = e.4.clone();
                c.insert(0, e);
                return df;
            }
            let df = std::rc::Rc::new(Self::from_grid(g, occupied_threshold, unknown_is_obstacle));
            c.insert(0, (g.meta, occupied_threshold, unknown_is_obstacle, g.data.clone(), df.clone()));
            c.truncate(KEEP);
            df
        })
    }

    pub fn from_grid(g: &Grid, occupied_threshold: i8, unknown_is_obstacle: bool) -> Self {
        if g.data.len() >= GPU_CELLS
            && let Some(f) = GPU_TRANSFORM.get()
            && let Some(dist) = f(g, occupied_threshold, unknown_is_obstacle)
        {
            return Self { meta: g.meta, dist };
        }
        let threads = if g.data.len() >= PARALLEL_CELLS { worker_count() } else { 1 };
        Self::from_grid_threads(g, occupied_threshold, unknown_is_obstacle, threads)
    }

    /// from_grid on a given number of threads (1 = this thread only)
    pub fn from_grid_threads(g: &Grid, occupied_threshold: i8, unknown_is_obstacle: bool, threads: usize) -> Self {
        let (w, h) = (g.meta.width as usize, g.meta.height as usize);
        let res = g.meta.resolution;
        let threads = threads.max(1);
        if w == 0 || h == 0 {
            return Self { meta: g.meta, dist: Vec::new() };
        }
        let obstacle = |v: i8| v >= occupied_threshold || (unknown_is_obstacle && v == UNKNOWN);
        // column pass: each thread reads its own columns of the grid and writes them, transformed, as
        // contiguous lines of a column-major buffer
        let mut cols: Vec<f64> = vec![0.0; w * h];
        let per_col = w.div_ceil(threads).max(1);
        std::thread::scope(|sc| {
            for (i, chunk) in cols.chunks_mut(per_col * h).enumerate() {
                let mut work = move || {
                    let mut l = Lines::new(h);
                    for (j, line) in chunk.chunks_mut(h).enumerate() {
                        let x = i * per_col + j;
                        for (y, v) in line.iter_mut().enumerate() {
                            *v = if obstacle(g.data[y * w + x]) { 0.0 } else { INF };
                        }
                        l.run(line);
                    }
                };
                if threads > 1 { sc.spawn(work); } else { work(); }
            }
        });
        // row pass: each thread gathers its own rows from the column-major buffer
        let mut dist = vec![0.0f32; w * h];
        let per_row = h.div_ceil(threads).max(1);
        let cols = &cols;
        std::thread::scope(|sc| {
            for (i, out) in dist.chunks_mut(per_row * w).enumerate() {
                let mut work = move || {
                    let mut l = Lines::new(w);
                    let mut row = vec![0.0f64; w];
                    for (j, o) in out.chunks_mut(w).enumerate() {
                        let y = i * per_row + j;
                        for (x, r) in row.iter_mut().enumerate() {
                            *r = cols[x * h + y];
                        }
                        l.run(&mut row);
                        for (d, &s) in o.iter_mut().zip(row.iter()) {
                            *d = if s >= INF { f32::INFINITY } else { (s.sqrt() * res) as f32 };
                        }
                    }
                };
                if threads > 1 { sc.spawn(work); } else { work(); }
            }
        });
        Self { meta: g.meta, dist }
    }

    /// This field with extra obstacle points (world xy) added, without redoing the whole grid: the distance
    /// to a union of obstacles is the smaller of the two distances, so only a window round the points (their
    /// bounding box + `margin` m) gets a small transform of its own. Exact inside the window; outside it a
    /// cell only misses points that are more than `margin` away. Points off the grid are left out.
    pub fn with_points(&self, pts: &[(f64, f64)], margin: f64) -> Self {
        let mut out = self.clone();
        let m = self.meta;
        let (w, h) = (m.width as i64, m.height as i64);
        let cell = |x: f64, y: f64| (((x - m.origin_x) / m.resolution).floor() as i64, ((y - m.origin_y) / m.resolution).floor() as i64);
        let inside: Vec<(i64, i64)> = pts
            .iter()
            .map(|&(x, y)| cell(x, y))
            .filter(|&(cx, cy)| cx >= 0 && cy >= 0 && cx < w && cy < h)
            .collect();
        if inside.is_empty() {
            return out;
        }
        let pad = (margin / m.resolution).ceil() as i64;
        let x0 = (inside.iter().map(|c| c.0).min().unwrap() - pad).max(0);
        let y0 = (inside.iter().map(|c| c.1).min().unwrap() - pad).max(0);
        let x1 = (inside.iter().map(|c| c.0).max().unwrap() + pad).min(w - 1);
        let y1 = (inside.iter().map(|c| c.1).max().unwrap() + pad).min(h - 1);
        let (lw, lh) = ((x1 - x0 + 1) as usize, (y1 - y0 + 1) as usize);
        let local_meta = GridMeta {
            width: lw as u32,
            height: lh as u32,
            resolution: m.resolution,
            origin_x: m.origin_x + x0 as f64 * m.resolution,
            origin_y: m.origin_y + y0 as f64 * m.resolution,
        };
        let mut local = Grid::filled(local_meta, 0);
        for &(cx, cy) in &inside {
            local.data[(cy - y0) as usize * lw + (cx - x0) as usize] = 100;
        }
        let ld = DistanceField::from_grid(&local, 100, false);
        for ly in 0..lh {
            let row = (y0 as usize + ly) * w as usize + x0 as usize;
            for (d, &l) in out.dist[row..row + lw].iter_mut().zip(&ld.dist[ly * lw..(ly + 1) * lw]) {
                *d = d.min(l);
            }
        }
        out
    }

    pub fn get(&self, c: Cell) -> f32 {
        self.dist[c.y as usize * self.meta.width as usize + c.x as usize]
    }

    /// distance at world point, 0 outside the grid
    pub fn at(&self, x: f64, y: f64) -> f32 {
        let m = &self.meta;
        let cx = ((x - m.origin_x) / m.resolution).floor() as i64;
        let cy = ((y - m.origin_y) / m.resolution).floor() as i64;
        if cx < 0 || cy < 0 || cx >= m.width as i64 || cy >= m.height as i64 {
            return 0.0;
        }
        self.dist[cy as usize * m.width as usize + cx as usize]
    }
}

/// grids this big (cells) go to the GPU transform when one is set (`set_gpu_transform`); a small one costs
/// more to send than to do here
pub const GPU_CELLS: usize = 40_000;

/// the same transform on a GPU (tb4_gpu), row-major metres like `from_grid`; None = do it on the CPU
pub type GpuTransform = fn(&Grid, i8, bool) -> Option<Vec<f32>>;
static GPU_TRANSFORM: std::sync::OnceLock<GpuTransform> = std::sync::OnceLock::new();

/// `from_grid` sends big grids to `f` from now on (once per process; later calls are ignored)
pub fn set_gpu_transform(f: GpuTransform) {
    let _ = GPU_TRANSFORM.set(f);
}

const INF: f64 = 1e20;
/// grids this big (cells) split their transform over threads; below it a thread costs more than it saves
pub const PARALLEL_CELLS: usize = 40_000;

/// threads for grid work: the machine's cores, at most 8
pub fn worker_count() -> usize {
    std::thread::available_parallelism().map_or(1, |n| n.get()).clamp(1, 8)
}

/// scratch for 1-D transforms of lines up to n long
struct Lines {
    f: Vec<f64>,
    out: Vec<f64>,
    v: Vec<usize>,
    z: Vec<f64>,
}

impl Lines {
    fn new(n: usize) -> Self {
        Self { f: vec![0.0; n], out: vec![0.0; n], v: vec![0; n], z: vec![0.0; n + 1] }
    }

    /// squared distance transform of one line, in place
    fn run(&mut self, line: &mut [f64]) {
        let n = line.len();
        self.f[..n].copy_from_slice(line);
        edt_1d(&self.f[..n], &mut self.out[..n], &mut self.v, &mut self.z);
        line.copy_from_slice(&self.out[..n]);
    }
}

fn edt_1d(f: &[f64], d: &mut [f64], v: &mut [usize], z: &mut [f64]) {
    let n = f.len();
    if n == 0 {
        return;
    }
    let inf = f64::INFINITY;
    let mut k = 0usize;
    v[0] = 0;
    z[0] = -inf;
    z[1] = inf;
    for q in 1..n {
        if f[q] >= 1e20 && f[v[k]] >= 1e20 {
            continue;
        }
        loop {
            let p = v[k];
            let s = ((f[q] + (q * q) as f64) - (f[p] + (p * p) as f64)) / (2.0 * q as f64 - 2.0 * p as f64);
            if s <= z[k] && k > 0 {
                k -= 1;
                continue;
            }
            if s <= z[k] {
                v[0] = q;
                z[0] = -inf;
                z[1] = inf;
                break;
            }
            k += 1;
            v[k] = q;
            z[k] = s;
            z[k + 1] = inf;
            break;
        }
    }
    let mut k = 0usize;
    for (q, dq) in d.iter_mut().enumerate() {
        while z[k + 1] < q as f64 {
            k += 1;
        }
        let p = v[k];
        let dx = q as f64 - p as f64;
        *dq = if f[p] >= 1e20 { 1e20 } else { dx * dx + f[p] };
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_cache_returns_the_same_field_until_the_map_changes() {
        let mut g = grid(40, 30);
        g.data[5 * 40 + 7] = 100;
        let a = DistanceField::cached(&g, 65, false);
        assert!(std::rc::Rc::ptr_eq(&a, &DistanceField::cached(&g, 65, false)), "same map: a hit");
        assert!(!std::rc::Rc::ptr_eq(&a, &DistanceField::cached(&g, 65, true)), "other unknown rule: own entry");
        g.data[20 * 40 + 30] = 100;
        let b = DistanceField::cached(&g, 65, false);
        assert!(!std::rc::Rc::ptr_eq(&a, &b), "a changed cell rebuilds");
        let fresh = DistanceField::from_grid(&g, 65, false);
        assert_eq!(b.dist, fresh.dist);
    }

    fn grid(w: u32, h: u32) -> Grid {
        Grid::filled(GridMeta { width: w, height: h, resolution: 0.1, origin_x: 0.0, origin_y: 0.0 }, 0)
    }

    fn brute(g: &Grid, thr: i8) -> Vec<f32> {
        let (w, h) = (g.meta.width as i64, g.meta.height as i64);
        let obs: Vec<(i64, i64)> = (0..h)
            .flat_map(|y| (0..w).map(move |x| (x, y)))
            .filter(|&(x, y)| g.data[(y * w + x) as usize] >= thr)
            .collect();
        (0..h)
            .flat_map(|y| (0..w).map(move |x| (x, y)))
            .map(|(x, y)| {
                obs.iter()
                    .map(|&(ox, oy)| (((x - ox).pow(2) + (y - oy).pow(2)) as f64).sqrt() * 0.1)
                    .fold(f64::INFINITY, f64::min) as f32
            })
            .collect()
    }

    #[test]
    fn matches_brute_force() {
        let mut g = grid(23, 17);
        for (x, y) in [(3, 4), (10, 10), (22, 0), (0, 16), (11, 10), (15, 2)] {
            g.set(Cell { x, y }, 100);
        }
        let df = DistanceField::from_grid(&g, 65, false);
        let b = brute(&g, 65);
        for (a, e) in df.dist.iter().zip(&b) {
            assert!((a - e).abs() < 1e-4, "{a} vs {e}");
        }
    }

    #[test]
    fn unknown_and_empty() {
        let g = grid(5, 5);
        assert!(DistanceField::from_grid(&g, 65, false).dist.iter().all(|d| d.is_infinite()));
        let mut g = grid(5, 1);
        g.set(Cell { x: 0, y: 0 }, UNKNOWN);
        let df = DistanceField::from_grid(&g, 65, true);
        assert!((df.get(Cell { x: 4, y: 0 }) - 0.4).abs() < 1e-6);
        assert!(df.get(Cell { x: 0, y: 0 }) == 0.0);
        assert_eq!(df.at(-1.0, 0.0), 0.0);
    }

    #[test]
    fn threaded_transform_matches_brute_force() {
        // big enough for the threaded path, odd sizes so the line chunks do not divide evenly
        let mut g = grid(251, 203);
        const { assert!(251 * 203 >= PARALLEL_CELLS) };
        for i in 0..17u32 {
            g.set(Cell { x: (i * 37) % 251, y: (i * 53 + 11) % 203 }, 100);
        }
        let df = DistanceField::from_grid(&g, 65, false);
        for (a, e) in df.dist.iter().zip(&brute(&g, 65)) {
            assert!((a - e).abs() < 1e-4, "{a} vs {e}");
        }
    }

    #[test]
    fn added_points_match_a_full_rebuild_where_it_matters() {
        // walls in a 120 x 90 map, scan points in one corner
        let mut g = grid(120, 90);
        for x in 0..120 {
            g.set(Cell { x, y: 0 }, 100);
        }
        for y in 0..90 {
            g.set(Cell { x: 60, y }, 100);
        }
        let base = DistanceField::from_grid(&g, 65, false);
        let pts: Vec<(f64, f64)> = (0..25).map(|i| (2.0 + 0.07 * i as f64, 3.0 + 0.05 * (i % 7) as f64)).collect();
        let mut full = g.clone();
        for &(x, y) in &pts {
            let c = full.world_to_cell(x, y).unwrap();
            full.set(c, 100);
        }
        let want = DistanceField::from_grid(&full, 65, false);
        let margin = 1.0;
        let got = base.with_points(&pts, margin);
        for (i, (a, e)) in got.dist.iter().zip(&want.dist).enumerate() {
            // never closer than the truth, and exact wherever the truth is within the margin
            assert!(*a >= e - 1e-4, "cell {i}: {a} < {e}");
            if *e <= margin as f32 {
                assert!((a - e).abs() < 1e-4, "cell {i}: {a} vs {e}");
            }
        }
        // points off the grid change nothing
        assert_eq!(base.with_points(&[(-5.0, -5.0)], margin).dist, base.dist);
    }
}
