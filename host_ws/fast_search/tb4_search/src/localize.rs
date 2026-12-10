//! Global localization of the live SLAM map in a reference of the room (unknown start pose).
//!
//! The occupied cells of the live map, taken relative to the robot, are rotated through all headings and
//! placed with the robot on every free reference cell (coarse lattice). Each placement is scored by how
//! close its points fall to reference walls (a truncated quadratic on the reference distance field, so
//! clutter the reference does not have only lowers the score a little). The best placements are refined
//! by local search at finer steps. A second distinct placement scoring nearly as well makes the match
//! ambiguous (a symmetric room seen from its middle): the caller moves and tries again.

use tb4_core::{DistanceField, Grid};

use crate::Se2;

#[derive(Debug, Clone)]
pub struct LocalizeParams {
    /// lattice step of the robot position in the coarse search (m)
    pub coarse_step: f64,
    /// heading step of the coarse search (rad)
    pub coarse_angle: f64,
    /// score falls to zero this far from a wall in the coarse search (m)
    pub coarse_tau: f64,
    /// and in the refinement (m)
    pub fine_tau: f64,
    /// points used in the coarse search and the refinement
    pub coarse_points: usize,
    pub fine_points: usize,
    /// placements kept from the coarse search for refinement
    pub top_k: usize,
    /// the robot is placed only where the reference has at least this clearance (m)
    pub min_clearance: f64,
    /// a runner-up this far from the best (m, rad) is a different answer
    pub distinct_m: f64,
    pub distinct_rad: f64,
    /// ambiguous when the runner-up scores at least this share of the best
    pub ambiguity_ratio: f64,
    /// a best score below this is no match
    pub min_score: f64,
    /// occupied threshold of both maps
    pub occupied: i8,
}

impl Default for LocalizeParams {
    fn default() -> Self {
        Self {
            coarse_step: 0.2,
            coarse_angle: 2f64.to_radians(),
            coarse_tau: 0.35,
            fine_tau: 0.12,
            coarse_points: 400,
            fine_points: 1500,
            top_k: 24,
            min_clearance: 0.2,
            distinct_m: 1.0,
            distinct_rad: 20f64.to_radians(),
            ambiguity_ratio: 0.9,
            min_score: 0.45,
            occupied: 65,
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct Match {
    /// room <- map
    pub tf: Se2,
    /// share of map points on reference walls, 0..1 (fine scale)
    pub score: f64,
    /// best placement that is a different answer, with its score
    pub runner_up: Option<(Se2, f64)>,
    pub ambiguous: bool,
}

/// occupied cells of a map as points, at most one per `cell` x `cell` square
pub fn map_points(g: &Grid, occupied: i8, cell: f64) -> Vec<(f64, f64)> {
    let mut seen = std::collections::HashSet::new();
    let mut out = Vec::new();
    for (i, &v) in g.data.iter().enumerate() {
        if v < occupied {
            continue;
        }
        let w = g.meta.width as usize;
        let c = tb4_core::Cell {
            x: (i % w) as u32,
            y: (i / w) as u32,
        };
        let (x, y) = g.cell_to_world(c);
        if seen.insert(((x / cell).floor() as i64, (y / cell).floor() as i64)) {
            out.push((x, y));
        }
    }
    out
}

/// evenly spread subset of at most n points
fn subsample(pts: &[(f64, f64)], n: usize) -> Vec<(f64, f64)> {
    if pts.len() <= n {
        return pts.to_vec();
    }
    let step = pts.len() as f64 / n as f64;
    (0..n).map(|i| pts[(i as f64 * step) as usize]).collect()
}

struct Field<'a> {
    df: &'a DistanceField,
    inv_res: f64,
    ox: f64,
    oy: f64,
    w: i64,
    h: i64,
}

impl<'a> Field<'a> {
    fn new(df: &'a DistanceField) -> Self {
        let m = &df.meta;
        Self {
            df,
            inv_res: 1.0 / m.resolution,
            ox: m.origin_x,
            oy: m.origin_y,
            w: m.width as i64,
            h: m.height as i64,
        }
    }

    /// distance to the nearest reference wall; points off the reference count as far
    #[inline]
    fn d(&self, x: f64, y: f64) -> f64 {
        let cx = ((x - self.ox) * self.inv_res).floor() as i64;
        let cy = ((y - self.oy) * self.inv_res).floor() as i64;
        if cx < 0 || cy < 0 || cx >= self.w || cy >= self.h {
            return f64::INFINITY;
        }
        self.df.dist[(cy * self.w + cx) as usize] as f64
    }

    /// mean truncated-quadratic score of points `rel` (relative to the robot, already rotated) with the robot at r
    #[inline]
    fn score(&self, rel: &[(f64, f64)], rx: f64, ry: f64, tau: f64) -> f64 {
        let inv = 1.0 / (tau * tau);
        let mut s = 0.0;
        for &(x, y) in rel {
            let d = self.d(x + rx, y + ry);
            if d < tau {
                s += 1.0 - d * d * inv;
            }
        }
        s / rel.len().max(1) as f64
    }
}

fn rotate(pts: &[(f64, f64)], th: f64) -> Vec<(f64, f64)> {
    let (s, c) = th.sin_cos();
    pts.iter()
        .map(|&(x, y)| (c * x - s * y, s * x + c * y))
        .collect()
}

/// a placement: robot at (x, y) in the room, map rotated by th
#[derive(Debug, Clone, Copy)]
struct Cand {
    x: f64,
    y: f64,
    th: f64,
    s: f64,
}

fn distinct(a: &Cand, b: &Cand, p: &LocalizeParams) -> bool {
    (a.x - b.x).hypot(a.y - b.y) > p.distinct_m || crate::wrap(a.th - b.th).abs() > p.distinct_rad
}

/// `points`: occupied cells of the live map (map frame); `robot`: robot position in the map frame;
/// `reference`: the room (room frame); `blocked`: reference cells the robot cannot stand on (keep-out),
/// empty for none. None when there are too few points or nothing scores.
pub fn localize(
    points: &[(f64, f64)],
    robot: (f64, f64),
    reference: &Grid,
    blocked: &[bool],
    p: &LocalizeParams,
) -> Option<Match> {
    if points.len() < 20 {
        return None;
    }
    let df = DistanceField::from_grid(reference, p.occupied, false);
    let field = Field::new(&df);
    let rel: Vec<(f64, f64)> = points
        .iter()
        .map(|&(x, y)| (x - robot.0, y - robot.1))
        .collect();
    let coarse = subsample(&rel, p.coarse_points);
    let fine = subsample(&rel, p.fine_points);

    // robot positions: free reference cells with clearance, on the coarse lattice
    let m = reference.meta;
    let stride = ((p.coarse_step / m.resolution).round() as u32).max(1);
    let mut spots = Vec::new();
    for cy in (0..m.height).step_by(stride as usize) {
        for cx in (0..m.width).step_by(stride as usize) {
            let c = tb4_core::Cell { x: cx, y: cy };
            let i = reference.index(c);
            if reference.data[i] < 0
                || reference.data[i] >= p.occupied
                || df.dist[i] < p.min_clearance as f32
            {
                continue;
            }
            if blocked.get(i).copied().unwrap_or(false) {
                continue;
            }
            spots.push(reference.cell_to_world(c));
        }
    }
    if spots.is_empty() {
        return None;
    }

    // coarse: every heading, every spot; keep the top per heading, then the overall top k (non-max suppressed)
    let n_th = (std::f64::consts::TAU / p.coarse_angle).round().max(1.0) as usize;
    let mut cands: Vec<Cand> = Vec::new();
    for k in 0..n_th {
        let th = k as f64 * std::f64::consts::TAU / n_th as f64;
        let rot = rotate(&coarse, th);
        let mut best_here: Vec<Cand> = Vec::new();
        for &(x, y) in &spots {
            let s = field.score(&rot, x, y, p.coarse_tau);
            if best_here.len() < 4 || s > best_here[best_here.len() - 1].s {
                best_here.push(Cand { x, y, th, s });
                best_here.sort_by(|a, b| b.s.total_cmp(&a.s));
                best_here.truncate(4);
            }
        }
        cands.extend(best_here);
    }
    cands.sort_by(|a, b| b.s.total_cmp(&a.s));
    let mut top: Vec<Cand> = Vec::new();
    for c in cands {
        if top.iter().all(|t| {
            distinct(
                t,
                &c,
                &LocalizeParams {
                    distinct_m: 0.6,
                    distinct_rad: 8f64.to_radians(),
                    ..p.clone()
                },
            )
        }) {
            top.push(c);
            if top.len() >= p.top_k {
                break;
            }
        }
    }

    // refine each by local search, coarse to fine steps, on more points and a narrower score
    let mut refined: Vec<Cand> = top
        .iter()
        .map(|c| {
            let mut c = *c;
            c.s = field.score(&rotate(&fine, c.th), c.x, c.y, p.fine_tau);
            for (dm, da) in [
                (0.1, 1.0f64.to_radians()),
                (0.05, 0.5f64.to_radians()),
                (0.02, 0.2f64.to_radians()),
            ] {
                for _ in 0..40 {
                    let mut moved = false;
                    for (ddx, ddy, dth) in [
                        (dm, 0.0, 0.0),
                        (-dm, 0.0, 0.0),
                        (0.0, dm, 0.0),
                        (0.0, -dm, 0.0),
                        (0.0, 0.0, da),
                        (0.0, 0.0, -da),
                    ] {
                        let th = c.th + dth;
                        let s = field.score(&rotate(&fine, th), c.x + ddx, c.y + ddy, p.fine_tau);
                        if s > c.s + 1e-9 {
                            c = Cand {
                                x: c.x + ddx,
                                y: c.y + ddy,
                                th,
                                s,
                            };
                            moved = true;
                        }
                    }
                    if !moved {
                        break;
                    }
                }
            }
            c
        })
        .collect();
    refined.sort_by(|a, b| b.s.total_cmp(&a.s));
    let best = *refined.first()?;
    let runner = refined
        .iter()
        .skip(1)
        .find(|c| distinct(&best, c, p))
        .copied();
    let to_tf = |c: &Cand| {
        // room = R (map - robot) + r
        let (s, co) = c.th.sin_cos();
        Se2::new(
            c.x - (co * robot.0 - s * robot.1),
            c.y - (s * robot.0 + co * robot.1),
            crate::wrap(c.th),
        )
    };
    let ambiguous =
        best.s < p.min_score || runner.is_some_and(|r| r.s >= p.ambiguity_ratio * best.s);
    Some(Match {
        tf: to_tf(&best),
        score: best.s,
        runner_up: runner.map(|r| (to_tf(&r), r.s)),
        ambiguous,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::room::{RoomModel, mask};

    /// what a 360 degree lidar at `pose` (room frame) sees of `g`, expressed in a map frame `room_from_map`
    fn scan(g: &Grid, pose: (f64, f64), room_from_map: Se2) -> Vec<(f64, f64)> {
        let map_from_room = room_from_map.inverse();
        (0..720)
            .filter_map(|i| {
                let a = i as f64 * std::f64::consts::TAU / 720.0;
                g.raycast(pose.0, pose.1, a.cos(), a.sin(), 12.0, 65)
                    .map(|h| map_from_room.apply((h.x, h.y)))
            })
            .collect()
    }

    #[test]
    fn finds_start_pose_in_drawing_room() {
        let room = RoomModel::drawing();
        let g = room.grid(0.05);
        let blocked = mask(&g, &room.keepout);
        // robot started at (17.0, 6.0) heading 2.0 rad in the room; the map frame is its start pose
        for (start, yaw) in [((17.0, 6.0), 2.0), ((1.2, 3.0), -0.7), ((9.0, 0.6), 3.0)] {
            let room_from_map = Se2::new(start.0, start.1, yaw);
            let pts = scan(&g, start, room_from_map);
            let m = localize(&pts, (0.0, 0.0), &g, &blocked, &LocalizeParams::default())
                .expect("match");
            let err = (m.tf.x - start.0).hypot(m.tf.y - start.1);
            assert!(
                err < 0.15 && crate::wrap(m.tf.th - yaw).abs() < 0.05,
                "start {start:?}: got {:?} score {}",
                m.tf,
                m.score
            );
            assert!(m.score > 0.6, "score {}", m.score);
        }
    }
}
