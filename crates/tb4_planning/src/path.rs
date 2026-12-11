use crate::cspace::CSpace;
use crate::walk::walk;

pub fn path_length(points: &[(f64, f64)]) -> f64 {
    points
        .windows(2)
        .map(|w| (w[1].0 - w[0].0).hypot(w[1].1 - w[0].1))
        .sum()
}

/// points spaced at most `step_m` apart, keeping the original vertices
pub fn densify(points: &[(f64, f64)], step_m: f64) -> Vec<(f64, f64)> {
    let Some(&first) = points.first() else {
        return Vec::new();
    };
    let mut out = vec![first];
    for w in points.windows(2) {
        let (a, b) = (w[0], w[1]);
        let d = (b.0 - a.0).hypot(b.1 - a.1);
        let n = if step_m > 0.0 {
            (d / step_m).ceil().max(1.0) as usize
        } else {
            1
        };
        for k in 1..=n {
            let t = k as f64 / n as f64;
            out.push((a.0 + (b.0 - a.0) * t, a.1 + (b.1 - a.1) * t));
        }
    }
    out
}

/// minimum obstacle distance over every grid cell the polyline passes through (0 if it leaves the map)
pub fn path_clearance_min(cs: &CSpace, points: &[(f64, f64)]) -> f64 {
    let mut min = f64::INFINITY;
    let mut visit = |x: i64, y: i64, _l: f64| {
        min = min.min(cell_dist(cs, x, y));
        true
    };
    if points.len() == 1 {
        let g = cs.to_grid(points[0].0, points[0].1);
        visit(g.0.floor() as i64, g.1.floor() as i64, 0.0);
    }
    for w in points.windows(2) {
        walk(
            cs.to_grid(w[0].0, w[0].1),
            cs.to_grid(w[1].0, w[1].1),
            &mut visit,
        );
    }
    min
}

/// true if no cell the segment passes through (including corner-touched cells) is lethal or outside the map
pub fn segment_free(cs: &CSpace, a: (f64, f64), b: (f64, f64)) -> bool {
    walk(cs.to_grid(a.0, a.1), cs.to_grid(b.0, b.1), |x, y, _| {
        x >= 0
            && y >= 0
            && x < cs.width() as i64
            && y < cs.height() as i64
            && cs.cost[y as usize * cs.width() + x as usize].is_finite()
    })
}

/// Chaikin-style corner cutting; a cut is kept only if the new chord stays out of lethal cells.
/// Endpoints are preserved. `max_cut` caps how far (m) a corner is cut back along each segment.
pub fn smooth(
    cs: &CSpace,
    points: &[(f64, f64)],
    iterations: usize,
    max_cut: f64,
) -> Vec<(f64, f64)> {
    let mut pts = points.to_vec();
    for _ in 0..iterations {
        if pts.len() < 3 {
            break;
        }
        let mut out = vec![pts[0]];
        for k in 1..pts.len() - 1 {
            let (a, b, c) = (pts[k - 1], pts[k], pts[k + 1]);
            let cut = |from: (f64, f64)| {
                let d = (from.0 - b.0).hypot(from.1 - b.1);
                let t = if d > 0.0 {
                    (0.25 * d).min(max_cut) / d
                } else {
                    0.0
                };
                (b.0 + (from.0 - b.0) * t, b.1 + (from.1 - b.1) * t)
            };
            let (p, q) = (cut(a), cut(c));
            if segment_free(cs, p, q) {
                out.push(p);
                out.push(q);
            } else {
                out.push(b);
            }
        }
        out.push(*pts.last().unwrap());
        out.dedup_by(|x, y| (x.0 - y.0).hypot(x.1 - y.1) < 1e-9);
        pts = out;
    }
    pts
}

fn cell_dist(cs: &CSpace, x: i64, y: i64) -> f64 {
    if x < 0 || y < 0 || x >= cs.width() as i64 || y >= cs.height() as i64 {
        return 0.0;
    }
    cs.dist.dist[y as usize * cs.width() + x as usize] as f64
}

/// how the next route was chosen (`choose_route`)
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RouteChoice {
    /// the new plan
    New,
    /// the current route, still free and not much longer
    Kept,
    /// the free part of the blocked current route: the new plan sets off the other way round and the blockage is
    /// still far, so drive on and decide nearer. Its end is no goal: reaching it means plan again
    Held,
}

/// settings for `choose_route`
#[derive(Debug, Clone, Copy)]
pub struct RouteRules {
    /// keep the free current route unless the new one is shorter than this fraction of it
    pub switch_ratio: f64,
    /// rad: a new plan that sets off further than this from the robot's heading does not replace a blocked route
    /// while the robot drives and the blockage is far; 0 = off
    pub hold_turn: f64,
    /// m of free route ahead needed to hold it
    pub hold_min_ahead: f64,
}

/// the route to drive: `planned` is the new plan, `current` the route driven so far, `robot` (x, y, yaw).
/// Field run 20261118_184838: among chair legs every replan picked another way round and the robot circled, so a free
/// route is kept. Real run 12-11 183056: chair legs showing up on the kept route blocked it, the new way went round
/// the other side, the robot spun at full rate from 0.3 m/s (4 times, 3 in 2 s at one cluster) and then turned back
pub fn choose_route(
    cs: &CSpace,
    current: &[(f64, f64)],
    planned: &[(f64, f64)],
    robot: (f64, f64, f64),
    moving: bool,
    r: &RouteRules,
) -> (Vec<(f64, f64)>, RouteChoice) {
    let at = (robot.0, robot.1);
    if let Some(rest) = remaining_free(cs, current, at) {
        return if path_length(planned) >= r.switch_ratio * path_length(&rest) {
            (current.to_vec(), RouteChoice::Kept)
        } else {
            (planned.to_vec(), RouteChoice::New)
        };
    }
    if r.hold_turn <= 0.0 || !moving || set_off_turn(planned, robot) <= r.hold_turn {
        return (planned.to_vec(), RouteChoice::New);
    }
    let free = free_prefix(cs, current, at);
    if free.len() >= 2 && path_length(&free) >= r.hold_min_ahead {
        (free, RouteChoice::Held)
    } else {
        (planned.to_vec(), RouteChoice::New)
    }
}

/// rad between the robot's heading and the way `path` leaves it, measured 0.5 m out (the start may wiggle)
fn set_off_turn(path: &[(f64, f64)], robot: (f64, f64, f64)) -> f64 {
    let Some(p) = path.iter().find(|p| (p.0 - robot.0).hypot(p.1 - robot.1) >= 0.5).or(path.last()) else { return 0.0 };
    let a = (p.1 - robot.1).atan2(p.0 - robot.0) - robot.2;
    a.sin().atan2(a.cos()).abs()
}

/// the robot, then `path` ahead of its nearest point up to the first blocked segment
fn free_prefix(cs: &CSpace, path: &[(f64, f64)], robot: (f64, f64)) -> Vec<(f64, f64)> {
    let d = |p: &(f64, f64)| (p.0 - robot.0).hypot(p.1 - robot.1);
    let Some(i) = (0..path.len()).min_by(|&a, &b| d(&path[a]).total_cmp(&d(&path[b]))) else { return Vec::new() };
    let mut out = vec![robot];
    for w in path[i..].windows(2) {
        if !segment_free(cs, w[0], w[1]) {
            break;
        }
        out.push(w[1]);
    }
    out
}

/// rest of `path` from the point nearest `robot`, starting at the robot, if every segment past that
/// point is still free (the first one may start inside inflation, as the planner snaps its start)
pub fn remaining_free(cs: &CSpace, path: &[(f64, f64)], robot: (f64, f64)) -> Option<Vec<(f64, f64)>> {
    let d = |p: &(f64, f64)| (p.0 - robot.0).hypot(p.1 - robot.1);
    let i = (0..path.len()).min_by(|&a, &b| d(&path[a]).total_cmp(&d(&path[b])))?;
    let ahead = &path[(i + 1).min(path.len() - 1)..];
    if ahead.windows(2).any(|w| !segment_free(cs, w[0], w[1])) {
        return None;
    }
    Some(std::iter::once(robot).chain(ahead.iter().copied()).collect())
}
