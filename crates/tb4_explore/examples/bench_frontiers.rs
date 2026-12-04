// cargo run --release -p tb4_explore --example bench_frontiers -- <map.bin> [robot_x robot_y]
// map.bin: u32 width, u32 height, f64 resolution, f64 origin x, f64 origin y (little endian), then i8 cells
// times find_frontiers with the live team7.yaml explorer parameters
use std::time::Instant;
use tb4_core::{Grid, GridMeta};
use tb4_explore::{ExploreParams, find_frontiers};

fn main() {
    let mut a = std::env::args().skip(1);
    let b = std::fs::read(a.next().expect("map.bin")).unwrap();
    let u = |o: usize| u32::from_le_bytes(b[o..o + 4].try_into().unwrap());
    let f = |o: usize| f64::from_le_bytes(b[o..o + 8].try_into().unwrap());
    let meta = GridMeta { width: u(0), height: u(4), resolution: f(8), origin_x: f(16), origin_y: f(24) };
    let g = Grid::new(meta, b[32..].iter().map(|&v| v as i8).collect());
    let p = ExploreParams {
        free_threshold: 50,
        traversable_threshold: 65,
        min_frontier_cells: 15,
        frontier_segment_length: 1.2,
        min_unknown_area: 1.0,
        goal_standoff: 0.3,
        goal_max_unknown: 0.15,
        min_free_fraction: 0.5,
        clearance: 0.1836,
        distance_weight: 1.5,
        min_goal_distance: 0.65,
        ..ExploreParams::default()
    };
    // robot: given, or the free cell nearest the map's free-space centroid
    let robot = match (a.next(), a.next()) {
        (Some(x), Some(y)) => (x.parse().unwrap(), y.parse().unwrap()),
        _ => {
            let free: Vec<_> = (0..g.data.len()).filter(|&i| (0..50).contains(&g.data[i])).collect();
            let w = meta.width as usize;
            let c = free[free.len() / 2];
            g.cell_to_world(tb4_core::Cell { x: (c % w) as u32, y: (c / w) as u32 })
        }
    };
    let mut n = 0;
    let mut times = Vec::new();
    for k in 0..30 {
        // a changed cell each round: the distance-field cache misses, as with a live map
        let mut g = g.clone();
        g.data[k] = if g.data[k] == 0 { 1 } else { 0 };
        let t = Instant::now();
        n = find_frontiers(&g, robot, &p).len();
        times.push(t.elapsed().as_secs_f64() * 1e3);
    }
    times.sort_by(f64::total_cmp);
    let t = Instant::now();
    let _ = tb4_core::DistanceField::from_grid(&g, 65, false);
    println!(
        "{}x{} at {:.3}: {n} frontiers from ({:.2}, {:.2}); find_frontiers median {:.2} ms, max {:.2}; distance field alone {:.2} ms",
        meta.width, meta.height, meta.resolution, robot.0, robot.1, times[15], times[29], t.elapsed().as_secs_f64() * 1e3
    );
}
