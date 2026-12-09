// cargo run --release -p tb4_sim --example trace -- <world> <seed> <from_s> <to_s> [step_s] [--set k=v ...]
// what the robot does second by second: estimated pose, goal and distance, navigator state, command, path length
use tb4_sim::{Sim, SimConfig, worlds};

fn main() {
    let a: Vec<String> = std::env::args().skip(1).collect();
    let mut cfg = SimConfig::team7(worlds::by_name(&a[0]).expect("world"));
    cfg.seed = a[1].parse().unwrap();
    let (from, to): (f64, f64) = (a[2].parse().unwrap(), a[3].parse().unwrap());
    let step: f64 = a.get(4).and_then(|s| s.parse().ok()).unwrap_or(1.0);
    for kv in a.iter().skip_while(|s| *s != "--set").skip(1).filter(|s| *s != "--set") {
        cfg.set(kv).expect("set");
    }
    let mut sim = Sim::new(cfg);
    let mut t = from;
    sim.run_until(from);
    while t <= to {
        let s = sim.state();
        let e = s.estimate;
        let goal = s.goal.map_or("-".into(), |g| format!("({:.2},{:.2}) d {:.2}", g.0, g.1, (g.0 - e.x).hypot(g.1 - e.y)));
        let df = sim.navigator().obstacles();
        let clr = |x: f64, y: f64| df.map_or(f64::NAN, |d| d.at(x, y) as f64);
        let gclr = s.goal.map_or(f64::NAN, |g| clr(g.0, g.1));
        let path: f64 = s.path.windows(2).map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1)).sum();
        println!(
            "{:7.1}  est ({:6.2},{:6.2},{:5.2})  goal {goal:24}  nav {:13} cmd ({:5.2},{:5.2})  path {:4.2} m / {} pts  clear robot {:.2} goal {:.2}",
            s.t, e.x, e.y, e.yaw, sim.navigator().state.name(), s.cmd.0, s.cmd.1, path, s.path.len(), clr(e.x, e.y), gclr
        );
        t += step;
        sim.run_until(t);
    }
}
