//! Camera-coverage viewpoints and the order to visit them.

use std::collections::{BinaryHeap, HashMap, HashSet};

use tb4_core::{Cell, DistanceField, Grid};

use crate::wrap;

#[derive(Debug, Clone)]
pub struct PlanParams {
    /// the camera reads a marker up to this far (m); rust_base: 10 cm markers to about 2.5 m
    pub camera_range: f64,
    /// half the horizontal field of view (rad); OAK-D preview about 34.5 deg
    pub half_fov: f64,
    /// a look counts this share of the field of view (margin for heading error)
    pub fov_use: f64,
    /// largest angle between the view ray and the wall normal that still reads a marker (rad)
    pub max_incidence: f64,
    /// spacing of wall target cells (m)
    pub target_step: f64,
    /// spacing of candidate viewpoints (m)
    pub lattice: f64,
    /// a viewpoint keeps this clearance from walls (m)
    pub min_clearance: f64,
    /// the robot drives through cells with at least this clearance (m)
    pub drive_clearance: f64,
    /// a viewpoint must add at least this many new targets
    pub min_gain: usize,
    /// a look must see at least this many targets (smaller ones are dropped, their few cells left to driving by)
    pub min_look_targets: usize,
    /// stop adding viewpoints when this share of coverable targets is covered
    pub coverage_goal: f64,
    /// travel speed and turn rate for time estimates (m/s, rad/s), and the pause after each look (s)
    pub speed: f64,
    pub turn_rate: f64,
    pub look_dwell: f64,
    pub occupied: i8,
}

impl Default for PlanParams {
    fn default() -> Self {
        Self {
            camera_range: 2.3,
            half_fov: 34.5f64.to_radians(),
            fov_use: 0.8,
            max_incidence: 62f64.to_radians(),
            target_step: 0.1,
            lattice: 0.25,
            min_clearance: 0.45,
            drive_clearance: 0.25,
            min_gain: 8,
            min_look_targets: 4,
            coverage_goal: 0.96,
            speed: 0.25,
            turn_rate: 0.45,
            look_dwell: 0.8,
            occupied: 65,
        }
    }
}

/// a wall cell a marker could be on, with the wall normal pointing into the room
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Target {
    pub x: f64,
    pub y: f64,
    pub nx: f64,
    pub ny: f64,
}

#[derive(Debug, Clone)]
pub struct Look {
    pub yaw: f64,
    /// indices into Plan::targets this look is meant to see
    pub targets: Vec<usize>,
}

#[derive(Debug, Clone)]
pub struct Viewpoint {
    pub x: f64,
    pub y: f64,
    pub looks: Vec<Look>,
}

#[derive(Debug, Clone, Default)]
pub struct Plan {
    pub targets: Vec<Target>,
    /// in visiting order
    pub viewpoints: Vec<Viewpoint>,
    /// targets no reachable viewpoint sees
    pub uncoverable: usize,
    /// estimated time for the whole tour (s)
    pub est_secs: f64,
}

/// wall cells next to free floor, thinned to about one per `step`, with normals toward the free side.
/// `extra`: more wall cells (keep-out faces), `blocked` cells count as not free.
pub fn wall_targets(g: &Grid, blocked: &[bool], occupied: i8, step: f64) -> Vec<Target> {
    let (w, h) = (g.meta.width as i64, g.meta.height as i64);
    let free = |cx: i64, cy: i64| -> bool {
        g.cell_checked(cx, cy).is_some_and(|c| {
            let v = g.get(c);
            v >= 0 && v < occupied && !blocked.get(g.index(c)).copied().unwrap_or(false)
        })
    };
    let mut seen = HashSet::new();
    let mut out = Vec::new();
    for cy in 0..h {
        for cx in 0..w {
            let c = Cell {
                x: cx as u32,
                y: cy as u32,
            };
            if g.get(c) < occupied {
                continue;
            }
            if !(free(cx + 1, cy) || free(cx - 1, cy) || free(cx, cy + 1) || free(cx, cy - 1)) {
                continue;
            }
            let (mut nx, mut ny) = (0.0, 0.0);
            for dy in -2i64..=2 {
                for dx in -2i64..=2 {
                    if (dx, dy) != (0, 0) && free(cx + dx, cy + dy) {
                        let l = ((dx * dx + dy * dy) as f64).sqrt();
                        nx += dx as f64 / l;
                        ny += dy as f64 / l;
                    }
                }
            }
            let n = nx.hypot(ny);
            if n < 1e-6 {
                continue;
            }
            let (x, y) = g.cell_to_world(c);
            if seen.insert(((x / step).floor() as i64, (y / step).floor() as i64)) {
                out.push(Target {
                    x,
                    y,
                    nx: nx / n,
                    ny: ny / n,
                });
            }
        }
    }
    out
}

/// can a camera at (x, y) read a marker on target t (any heading)? range, incidence and line of sight on g
pub fn visible(g: &Grid, x: f64, y: f64, t: &Target, p: &PlanParams) -> bool {
    let (dx, dy) = (x - t.x, y - t.y);
    let d = dx.hypot(dy);
    if d > p.camera_range || d < 0.2 {
        return false;
    }
    // ray from target toward the camera against the normal
    if (dx * t.nx + dy * t.ny) / d < p.max_incidence.cos() {
        return false;
    }
    // line of sight: the first wall along the ray is the target's own cell (within a cell and a half)
    match g.raycast(x, y, -dx, -dy, d + g.meta.resolution, p.occupied) {
        Some(hit) => hit.range >= d - 1.5 * g.meta.resolution,
        None => true,
    }
}

/// is target t inside the field of view of a camera at (x, y) facing yaw?
pub fn in_fov(x: f64, y: f64, yaw: f64, t: &Target, half_fov: f64) -> bool {
    wrap((t.y - y).atan2(t.x - x) - yaw).abs() <= half_fov
}

/// target indices bucketed by 1 m squares, for range queries
pub struct Buckets(HashMap<(i64, i64), Vec<usize>>);

impl Buckets {
    pub fn new(targets: &[Target]) -> Self {
        let mut m: HashMap<(i64, i64), Vec<usize>> = HashMap::new();
        for (i, t) in targets.iter().enumerate() {
            m.entry((t.x.floor() as i64, t.y.floor() as i64))
                .or_default()
                .push(i);
        }
        Self(m)
    }

    pub fn near(&self, x: f64, y: f64, r: f64) -> impl Iterator<Item = usize> + '_ {
        let (x0, x1) = ((x - r).floor() as i64, (x + r).floor() as i64);
        let (y0, y1) = ((y - r).floor() as i64, (y + r).floor() as i64);
        (x0..=x1)
            .flat_map(move |bx| (y0..=y1).filter_map(move |by| self.0.get(&(bx, by))))
            .flatten()
            .copied()
    }
}

/// Wall targets the camera has seen, keyed in the map frame so they survive replanning and map growth.
#[derive(Debug, Clone, Default)]
pub struct Seen {
    cells: HashSet<(i64, i64)>,
    pub cell: f64,
}

impl Seen {
    pub fn new(cell: f64) -> Self {
        Self {
            cells: HashSet::new(),
            cell,
        }
    }

    pub fn key(&self, x: f64, y: f64) -> (i64, i64) {
        (
            (x / self.cell).floor() as i64,
            (y / self.cell).floor() as i64,
        )
    }

    pub fn mark(&mut self, x: f64, y: f64) -> bool {
        let k = self.key(x, y);
        self.cells.insert(k)
    }

    /// seen, or a neighbour seen (target thinning and map alignment differ by a cell)
    pub fn contains(&self, x: f64, y: f64) -> bool {
        let (kx, ky) = self.key(x, y);
        (-1..=1).any(|dy| (-1..=1).any(|dx| self.cells.contains(&(kx + dx, ky + dy))))
    }

    pub fn len(&self) -> usize {
        self.cells.len()
    }

    pub fn is_empty(&self) -> bool {
        self.cells.is_empty()
    }
}

/// path distances (m) from (x, y) over cells with clearance; f64::INFINITY where unreachable.
/// Cells within 0.6 m of the start are passable whatever their clearance, so a start near a wall can leave.
pub fn path_dist(
    g: &Grid,
    clear: &DistanceField,
    blocked: &[bool],
    start: (f64, f64),
    p: &PlanParams,
) -> Vec<f64> {
    let (w, h) = (g.meta.width as i64, g.meta.height as i64);
    let res = g.meta.resolution;
    let mut dist = vec![f64::INFINITY; (w * h) as usize];
    let Some(s) = g.world_to_cell(start.0, start.1) else {
        return dist;
    };
    let pass = |cx: i64, cy: i64| -> Option<usize> {
        let c = g.cell_checked(cx, cy)?;
        let i = g.index(c);
        let (x, y) = g.cell_to_world(c);
        let near_start = (x - start.0).hypot(y - start.1) < 0.6;
        let v = g.data[i];
        let ok = near_start && (0..p.occupied).contains(&v)
            || (clear.dist[i] as f64 >= p.drive_clearance
                && (0..p.occupied).contains(&v)
                && !blocked.get(i).copied().unwrap_or(false));
        ok.then_some(i)
    };
    #[derive(PartialEq)]
    struct E(f64, i64, i64);
    impl Eq for E {}
    impl PartialOrd for E {
        fn partial_cmp(&self, o: &Self) -> Option<std::cmp::Ordering> {
            Some(self.cmp(o))
        }
    }
    impl Ord for E {
        fn cmp(&self, o: &Self) -> std::cmp::Ordering {
            o.0.total_cmp(&self.0)
        }
    }
    let mut heap = BinaryHeap::new();
    dist[g.index(s)] = 0.0;
    heap.push(E(0.0, s.x as i64, s.y as i64));
    const D: [(i64, i64, f64); 8] = [
        (1, 0, 1.0),
        (-1, 0, 1.0),
        (0, 1, 1.0),
        (0, -1, 1.0),
        (1, 1, std::f64::consts::SQRT_2),
        (1, -1, std::f64::consts::SQRT_2),
        (-1, 1, std::f64::consts::SQRT_2),
        (-1, -1, std::f64::consts::SQRT_2),
    ];
    while let Some(E(d, cx, cy)) = heap.pop() {
        if d > dist[(cy * w + cx) as usize] {
            continue;
        }
        for (dx, dy, l) in D {
            if let Some(j) = pass(cx + dx, cy + dy) {
                let nd = d + l * res;
                if nd < dist[j] {
                    dist[j] = nd;
                    heap.push(E(nd, cx + dx, cy + dy));
                }
            }
        }
    }
    dist
}

/// headings that cover the bearings (rad) with windows of width `win`
fn cover_bearings(mut b: Vec<(f64, usize)>, win: f64) -> Vec<Look> {
    if b.is_empty() {
        return Vec::new();
    }
    b.sort_by(|x, y| x.0.total_cmp(&y.0));
    // cut the circle at the largest gap
    let n = b.len();
    let mut cut = 0;
    let mut gap = -1.0;
    for i in 0..n {
        let next = if i + 1 < n {
            b[i + 1].0
        } else {
            b[0].0 + std::f64::consts::TAU
        };
        if next - b[i].0 > gap {
            gap = next - b[i].0;
            cut = (i + 1) % n;
        }
    }
    let mut seq: Vec<(f64, usize)> = Vec::with_capacity(n);
    for k in 0..n {
        let (a, i) = b[(cut + k) % n];
        let base = seq.first().map_or(a, |f| f.0);
        let mut a = a;
        while a < base {
            a += std::f64::consts::TAU;
        }
        seq.push((a, i));
    }
    let mut looks = Vec::new();
    let mut k = 0;
    while k < seq.len() {
        let start = seq[k].0;
        let mut targets = Vec::new();
        let mut last = start;
        while k < seq.len() && seq[k].0 <= start + win {
            targets.push(seq[k].1);
            last = seq[k].0;
            k += 1;
        }
        looks.push(Look {
            yaw: wrap((start + last) / 2.0),
            targets,
        });
    }
    looks
}

fn look_secs(from_yaw: f64, looks: &[Look], p: &PlanParams) -> f64 {
    let mut yaw = from_yaw;
    let mut t = 0.0;
    for l in looks {
        t += wrap(l.yaw - yaw).abs() / p.turn_rate + p.look_dwell;
        yaw = l.yaw;
    }
    t
}

/// Viewpoints that see the targets not yet seen, in visiting order from the robot.
/// `g`: occupancy in the plan frame; `blocked`: keep-out cells; `robot`: (x, y, yaw) in the plan frame;
/// `skip(i)`: target i was already seen.
pub fn plan(
    g: &Grid,
    blocked: &[bool],
    targets: Vec<Target>,
    skip: &dyn Fn(usize) -> bool,
    robot: (f64, f64, f64),
    p: &PlanParams,
) -> Plan {
    let clear = DistanceField::from_grid(g, p.occupied, true);
    let from_robot = path_dist(g, &clear, blocked, (robot.0, robot.1), p);
    let buckets = Buckets::new(&targets);
    let todo: Vec<bool> = (0..targets.len()).map(|i| !skip(i)).collect();

    // candidates: reachable lattice cells with clearance, and the todo targets each sees
    let stride = ((p.lattice / g.meta.resolution).round() as u32).max(1);
    let mut cands: Vec<((f64, f64), Vec<usize>)> = Vec::new();
    for cy in (0..g.meta.height).step_by(stride as usize) {
        for cx in (0..g.meta.width).step_by(stride as usize) {
            let c = Cell { x: cx, y: cy };
            let i = g.index(c);
            if (clear.dist[i] as f64) < p.min_clearance
                || blocked.get(i).copied().unwrap_or(false)
                || !from_robot[i].is_finite()
            {
                continue;
            }
            let (x, y) = g.cell_to_world(c);
            let vis: Vec<usize> = buckets
                .near(x, y, p.camera_range)
                .filter(|&j| todo[j] && visible(g, x, y, &targets[j], p))
                .collect();
            if !vis.is_empty() {
                cands.push(((x, y), vis));
            }
        }
    }
    let coverable: HashSet<usize> = cands.iter().flat_map(|c| c.1.iter().copied()).collect();
    let uncoverable = todo.iter().filter(|t| **t).count() - coverable.len();

    // greedy set cover
    let mut covered = vec![false; targets.len()];
    let mut n_cov = 0usize;
    let mut chosen: Vec<((f64, f64), Vec<usize>)> = Vec::new();
    let goal = (p.coverage_goal * coverable.len() as f64).ceil() as usize;
    while n_cov < goal {
        let best = cands
            .iter()
            .enumerate()
            .map(|(k, c)| (k, c.1.iter().filter(|&&j| !covered[j]).count()))
            .max_by_key(|&(_, gain)| gain);
        let Some((k, gain)) = best else { break };
        if gain < p.min_gain {
            break;
        }
        let new: Vec<usize> = cands[k]
            .1
            .iter()
            .copied()
            .filter(|&j| !covered[j])
            .collect();
        for &j in &new {
            covered[j] = true;
        }
        n_cov += new.len();
        chosen.push((cands[k].0, new));
    }

    let win = 2.0 * p.half_fov * p.fov_use;
    let vps: Vec<Viewpoint> = chosen
        .into_iter()
        .map(|((x, y), ts)| {
            let b = ts
                .iter()
                .map(|&j| ((targets[j].y - y).atan2(targets[j].x - x), j))
                .collect();
            let mut looks = cover_bearings(b, win);
            if looks.len() > 1 {
                looks.retain(|l| l.targets.len() >= p.min_look_targets);
            }
            Viewpoint { x, y, looks }
        })
        .filter(|v| !v.looks.is_empty())
        .collect();
    let (viewpoints, est_secs) = order(g, &clear, blocked, vps, robot, &from_robot, p);
    Plan {
        targets,
        viewpoints,
        uncoverable,
        est_secs,
    }
}

/// Loop tour through the viewpoints (nearest neighbour then 2-opt on path distances), entered at the
/// viewpoint and in the direction that minimise the expected time to see a random target.
fn order(
    g: &Grid,
    clear: &DistanceField,
    blocked: &[bool],
    vps: Vec<Viewpoint>,
    robot: (f64, f64, f64),
    from_robot: &[f64],
    p: &PlanParams,
) -> (Vec<Viewpoint>, f64) {
    let n = vps.len();
    if n == 0 {
        return (vps, 0.0);
    }
    let idx = |x: f64, y: f64| g.world_to_cell(x, y).map(|c| g.index(c));
    let d0: Vec<f64> = vps
        .iter()
        .map(|v| idx(v.x, v.y).map_or(f64::INFINITY, |i| from_robot[i]))
        .collect();
    let mut dm = vec![vec![0.0; n]; n];
    for a in 0..n {
        let da = path_dist(g, clear, blocked, (vps[a].x, vps[a].y), p);
        for b in 0..n {
            dm[a][b] = idx(vps[b].x, vps[b].y).map_or(f64::INFINITY, |i| da[i]);
        }
    }
    // cycle: nearest neighbour from the viewpoint nearest the robot, then 2-opt
    let first = (0..n).min_by(|&a, &b| d0[a].total_cmp(&d0[b])).unwrap();
    let mut tour = vec![first];
    let mut used = vec![false; n];
    used[first] = true;
    while tour.len() < n {
        let last = *tour.last().unwrap();
        let next = (0..n)
            .filter(|&k| !used[k])
            .min_by(|&a, &b| dm[last][a].total_cmp(&dm[last][b]))
            .unwrap();
        used[next] = true;
        tour.push(next);
    }
    let mut improved = true;
    while improved && n > 3 {
        improved = false;
        for i in 0..n - 1 {
            for j in i + 2..n {
                let (a, b, c, d) = (tour[i], tour[i + 1], tour[j], tour[(j + 1) % n]);
                if a == d {
                    continue;
                }
                if dm[a][c] + dm[b][d] + 1e-9 < dm[a][b] + dm[c][d] {
                    tour[i + 1..=j].reverse();
                    improved = true;
                }
            }
        }
    }
    // every entry point and direction around the loop; open path (the loop is not closed at the end)
    let weight: Vec<f64> = vps
        .iter()
        .map(|v| v.looks.iter().map(|l| l.targets.len()).sum::<usize>() as f64)
        .collect();
    let total_w: f64 = weight.iter().sum::<f64>().max(1.0);
    let mut best: Option<(f64, f64, Vec<usize>)> = None;
    for s in 0..n {
        for dir in [1i64, -1] {
            let seq: Vec<usize> = (0..n as i64)
                .map(|k| tour[(s as i64 + dir * k).rem_euclid(n as i64) as usize])
                .collect();
            let mut t = d0[seq[0]] / p.speed;
            let mut yaw = robot.2;
            let mut latency = 0.0;
            for (k, &v) in seq.iter().enumerate() {
                if k > 0 {
                    t += dm[seq[k - 1]][v] / p.speed;
                }
                let lt = look_secs(yaw, &vps[v].looks, p);
                yaw = vps[v].looks.last().map_or(yaw, |l| l.yaw);
                latency += (t + lt / 2.0) * weight[v];
                t += lt;
            }
            let latency = latency / total_w;
            if t.is_finite() && best.as_ref().is_none_or(|b| latency < b.0) {
                best = Some((latency, t, seq));
            }
        }
    }
    let Some((_, total, seq)) = best else {
        return (Vec::new(), 0.0);
    };
    let mut slots: Vec<Option<Viewpoint>> = vps.into_iter().map(Some).collect();
    (
        seq.into_iter().filter_map(|k| slots[k].take()).collect(),
        total,
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::room::{RoomModel, mask};

    #[test]
    fn drawing_room_plan_covers_walls_in_budget() {
        let room = RoomModel::drawing();
        let g = room.grid(0.05);
        let blocked = mask(&g, &room.keepout);
        let p = PlanParams::default();
        let targets = wall_targets(&g, &blocked, p.occupied, p.target_step);
        assert!(targets.len() > 400, "{} targets", targets.len());
        let t0 = std::time::Instant::now();
        let plan = plan(&g, &blocked, targets, &|_| false, (17.0, 5.0, 0.0), &p);
        let secs = t0.elapsed().as_secs_f64();
        let looks: usize = plan.viewpoints.iter().map(|v| v.looks.len()).sum();
        eprintln!(
            "{} targets, {} viewpoints, {} looks, {} uncoverable, est {:.0} s, planned in {:.2} s",
            plan.targets.len(),
            plan.viewpoints.len(),
            looks,
            plan.uncoverable,
            plan.est_secs,
            secs
        );
        for v in &plan.viewpoints {
            eprintln!(
                "  vp ({:.2}, {:.2}) looks {:?}",
                v.x,
                v.y,
                v.looks
                    .iter()
                    .map(|l| (l.yaw.to_degrees().round(), l.targets.len()))
                    .collect::<Vec<_>>()
            );
        }
        assert!(plan.viewpoints.len() >= 6 && plan.viewpoints.len() <= 40);
        assert!(plan.est_secs < 360.0, "est {:.0} s", plan.est_secs);
        // nothing planned inside the keep-out
        for v in &plan.viewpoints {
            assert!(!room.keepout.iter().any(|r| r.contains(v.x, v.y)));
        }
    }

    #[test]
    fn seen_targets_are_skipped() {
        let room = RoomModel::drawing();
        let g = room.grid(0.05);
        let blocked = mask(&g, &room.keepout);
        let p = PlanParams::default();
        let targets = wall_targets(&g, &blocked, p.occupied, p.target_step);
        // left half already seen
        let tc = targets.clone();
        let plan = plan(
            &g,
            &blocked,
            targets,
            &|i| tc[i].x < 9.5,
            (17.0, 5.0, 0.0),
            &p,
        );
        for v in &plan.viewpoints {
            for l in &v.looks {
                for &j in &l.targets {
                    assert!(plan.targets[j].x >= 9.5);
                }
            }
        }
    }

    #[test]
    fn bearings_wrap_around() {
        let b = vec![(3.0, 0), (-3.0, 1), (0.0, 2)];
        let looks = cover_bearings(b, 0.6);
        assert_eq!(looks.len(), 2);
    }
}
