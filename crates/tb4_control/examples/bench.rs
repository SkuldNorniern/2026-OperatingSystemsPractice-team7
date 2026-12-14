use tb4_control::{Mppi, MppiParams, RobotState, simulate};
use tb4_core::{Cell, DistanceField, Grid, GridMeta, Pose2};

fn world() -> DistanceField {
    let meta = GridMeta { width: 160, height: 120, resolution: 0.05, origin_x: -1.0, origin_y: -3.0 };
    let mut g = Grid::filled(meta, 0);
    for cy in 0..120 {
        for cx in 0..160 {
            let wall = cx == 0 || cy == 0 || cx == 159 || cy == 119;
            let pillar = (48..56).contains(&cx) && (54..62).contains(&cy);
            if wall || pillar {
                g.set(Cell { x: cx, y: cy }, 100);
            }
        }
    }
    DistanceField::from_grid(&g, 65, false)
}

/// mean and max ms of `steps` closed-loop calls; the GPU name when the samples ran there
fn run(p: &MppiParams, df: &DistanceField, steps: usize, gap: std::time::Duration) -> (f64, f64, Option<String>) {
    let path = [(0.0, 0.0), (3.0, 0.0), (3.0, 2.0), (5.5, 2.0)];
    let mut m = Mppi::new(p.clone());
    m.set_path(&path, None);
    let mut s = RobotState { pose: Pose2::new(0.0, 0.0, 0.0), v: 0.0, w: 0.0 };
    for _ in 0..steps {
        let c = m.compute(&s, Some(df));
        if c.goal_reached {
            m.set_path(&path, None);
            s = RobotState::default();
            continue;
        }
        s = simulate(&s, c.control(), p.dt);
        std::thread::sleep(gap);
    }
    let t = m.timing();
    (t.mean_ms, t.max_ms, m.gpu_name())
}

/// `--gpu`: the samples on the GPU too (feature gpu), bigger sizes
fn main() {
    let df = world();
    let gpu = std::env::args().any(|a| a == "--gpu");
    // `--gap MS`: idle between calls as the navigator does (50 ms tick), a GPU clocks down in it
    let args: Vec<String> = std::env::args().collect();
    let gap = args.iter().position(|a| a == "--gap").and_then(|i| args.get(i + 1)).and_then(|v| v.parse::<f64>().ok());
    let gap = std::time::Duration::from_secs_f64(gap.unwrap_or(0.0) / 1e3);
    let steps = 300;
    println!("{steps} closed-loop calls per row");
    println!("{:>7} {:>7} {:>7} {:>9} {:>9}", "samples", "horizon", "on", "mean_ms", "max_ms");
    let sizes: &[(usize, usize)] =
        if gpu { &[(1000, 40), (2000, 80), (4000, 80), (8000, 120), (16000, 160)] } else { &[(500, 40), (1000, 40), (2000, 40)] };
    // `--size 8000x120`: that size only; `--no-cpu`: GPU rows only
    let one = args.iter().position(|a| a == "--size").and_then(|i| args.get(i + 1)).and_then(|v| {
        let (a, b) = v.split_once('x')?;
        Some((a.parse::<usize>().ok()?, b.parse::<usize>().ok()?))
    });
    let sizes: Vec<(usize, usize)> = one.map_or(sizes.to_vec(), |s| vec![s]);
    let no_cpu = args.iter().any(|a| a == "--no-cpu");
    for &(samples, horizon) in &sizes {
        for on_gpu in if gpu { vec![false, true] } else { vec![false] } {
            if no_cpu && !on_gpu {
                continue;
            }
            let p = MppiParams { samples, threads: 4, horizon, gpu: on_gpu, ..MppiParams::default() };
            let (mean, max, name) = run(&p, &df, steps, gap);
            let on = if name.is_some() { "gpu" } else { "cpu4" };
            println!("{samples:>7} {horizon:>7} {on:>7} {mean:>9.3} {max:>9.3}");
        }
    }
}
