//! Approach on sight: a marker the mapper holds but has not confirmed gets a few close views from
//! different angles, so its views spread enough to triangulate and confirm.

use tb4_core::grid::Grid;
use tb4_core::{DistanceField, Pose2};

/// a marker seen but not yet confirmed, in the map frame
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MarkerHint {
    /// marker id when known (the sim knows it, the ROS PoseArray does not carry it)
    pub id: Option<i64>,
    /// fused position (m)
    pub x: f64,
    pub y: f64,
    /// direction the marker faces: yaw of its face normal, pointing to the free side (rad)
    pub facing: f64,
}

#[derive(Debug, Clone)]
pub struct ApproachParams {
    /// distance from the marker to look at it (m); the spec scores an approach within 2 m
    pub standoff: f64,
    /// never stand further than this (m)
    pub max_standoff: f64,
    /// view angles: the facing direction and +- this (rad)
    pub spread: f64,
    /// s from the first approach goal to giving the marker up
    pub timeout: f64,
    /// failed viewpoints (aborted, no progress, timed out) before giving the marker up
    pub max_failures: u32,
    /// s a given-up marker is ignored (a decoy must not trap the robot)
    pub blacklist_duration: f64,
    /// hints this close are the same marker (m)
    pub match_radius: f64,
    /// viewpoint clearance from obstacles and unknown (m)
    pub min_clearance: f64,
    /// m: clearance a slot falls back to when no spot has `min_clearance`, about the robot's radius + 5 cm. In a 1 m
    /// alcove 0.3 m left one spot, straight in front: 25 views 5 deg apart, the tracker needs 11 (lab sim, id 16
    /// never confirmed); 0 = no fallback
    pub tight_clearance: f64,
    /// m: "back where it was seen" only from this near the marker (024254: 7 m drives for 920, 16). 0 = always
    pub seen_max: f64,
    /// one look per marker: the straight-on view only, then never again (041244: 920 approached 6 times)
    pub once: bool,
    pub occupied_threshold: i8,
}

impl Default for ApproachParams {
    fn default() -> Self {
        Self {
            standoff: 1.3,
            max_standoff: 1.9,
            spread: 30f64.to_radians(),
            timeout: 90.0,
            max_failures: 2,
            blacklist_duration: 300.0,
            match_radius: 0.5,
            min_clearance: 0.3,
            tight_clearance: 0.23,
            seen_max: 0.0,
            once: false,
            occupied_threshold: 65,
        }
    }
}

/// what the explorer remembers per marker
#[derive(Debug, Clone)]
pub(crate) struct Approach {
    /// unique per marker, so a goal finds its marker after the estimate moved
    pub serial: u64,
    pub pos: (f64, f64),
    pub facing: f64,
    pub id: Option<i64>,
    /// in the latest hint list (not confirmed)
    pub present: bool,
    /// time of the first approach goal
    pub started: Option<f64>,
    /// viewpoints done or failed, per slot: offsets (0, +spread, -spread), then SEEN_SLOT
    pub tried: [bool; 4],
    /// robot position when the marker first showed up: the camera saw it from there, whatever its range said
    pub seen_from: Option<(f64, f64)>,
    pub failures: u32,
    /// approach_once looked a second time after the marker moved
    pub relooked: bool,
    /// given up until this time
    pub ignore_until: f64,
}

impl Approach {
    pub fn label(&self) -> String {
        match self.id {
            Some(id) => format!("marker {id} at ({:.2}, {:.2})", self.pos.0, self.pos.1),
            None => format!("marker at ({:.2}, {:.2})", self.pos.0, self.pos.1),
        }
    }
}

/// a place to look at a marker from
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Viewpoint {
    pub x: f64,
    pub y: f64,
    /// heading facing the marker
    pub yaw: f64,
    /// which offset of the facing direction (0, +spread, -spread)
    pub slot: usize,
}

pub(crate) const OFFSETS: [f64; 3] = [0.0, 1.0, -1.0];
/// last slot: back where the marker was first seen, a little aside, once the others are done. A range off by 2x put
/// the views where the marker was not (real run 12-11 180922, marker 975: pnp 0.8-1.7 m in one second, one view
/// reached, nothing seen from it, given up after 4 s, never seen again)
pub(crate) const SEEN_SLOT: usize = 3;
/// m aside of the line of sight it was seen along: 15 deg more view angle at 1.3 m, the tracker needs 11.5
const SEEN_ASIDE: [f64; 3] = [0.35, -0.35, 0.0];
/// rad off the facing direction a side view falls back to when its slot has no spot, and the nearest ring (m)
const TIGHT_SIDE: [f64; 2] = [0.3, 0.25];
const TIGHT_MIN_RANGE: f64 = 0.6;

/// update the remembered markers from this tick's hints. A marker that left the hints was confirmed
/// by the mapper (or its estimate jumped): it is dropped unless it is being ignored.
pub(crate) fn sync(list: &mut Vec<Approach>, hints: &[MarkerHint], p: &ApproachParams, now: f64, serial: &mut u64, robot: (f64, f64)) {
    for a in list.iter_mut() {
        a.present = false;
    }
    for h in hints {
        // same id: same marker however far its estimate moved; without ids: the nearest one close by
        let near = list
            .iter_mut()
            .filter(|a| !a.present && (h.id.is_none() || a.id.is_none() || a.id == h.id))
            .map(|a| {
                let same_id = h.id.is_some() && a.id == h.id;
                (if same_id { 0.0 } else { (a.pos.0 - h.x).hypot(a.pos.1 - h.y) }, a)
            })
            .filter(|(d, _)| *d <= p.match_radius)
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, a)| a);
        match near {
            Some(a) => {
                a.pos = (h.x, h.y);
                a.facing = h.facing;
                a.id = a.id.or(h.id);
                a.present = true;
            }
            None => list.push(Approach {
                serial: {
                    *serial += 1;
                    *serial
                },
                pos: (h.x, h.y),
                facing: h.facing,
                id: h.id,
                present: true,
                started: None,
                tried: [false; 4],
                seen_from: Some(robot),
                failures: 0,
                relooked: false,
                ignore_until: f64::NEG_INFINITY,
            }),
        }
    }
    list.retain(|a| a.present || now < a.ignore_until);
}

/// a second look stands this much nearer
const RELOOK_NEAR: f64 = 0.75;

/// free, clear viewpoints of `a` for the slots not tried yet, at the standoff or a little nearer / further
pub(crate) fn viewpoints(a: &Approach, g: &Grid, clearance: &DistanceField, p: &ApproachParams) -> Vec<Viewpoint> {
    let mut out = Vec::new();
    let res = g.meta.resolution;
    for (slot, k) in OFFSETS.iter().enumerate() {
        if a.tried[slot] {
            continue;
        }
        // closest ring last: in a tight spot the side views only fit nearer the marker, where a smaller step aside
        // gives the same angle
        // the second look comes nearer: stood at 0.8 m plus the goal tolerance, 817 and 920 stayed past the 0.85 m
        // visit (150819). Only then: 0.6 m for every look stalled at walls (sim lab_plus 19 -> 53 s, 26 -> 20 visited)
        let standoff = if a.relooked { RELOOK_NEAR * p.standoff } else { p.standoff };
        let rings = [standoff, 0.8 * standoff, (1.25 * standoff).min(p.max_standoff), (0.6 * standoff).max(TIGHT_MIN_RANGE)];
        // the slot's own direction first, then a little either side: near walls and clutter the exact spot is
        // often blocked, and a slot with no spot was never tried (live 20261209_181052: marker 16 got one of its
        // three views, the approach sat until its timeout)
        // a side slot's nudges never come nearer the facing than TIGHT_SIDE[0]: nudged inward it took 0.22 rad first
        // (lab sim, alcove marker 16: views 9 deg apart against the 11 the tracker needs, all slots done, unconfirmed);
        // in tight space the closer ring keeps the angle instead
        let mut dirs: Vec<f64> = [0.0, 0.15, -0.15, 0.3, -0.3]
            .iter()
            .map(|d| k * p.spread + d)
            .filter(|o| *k == 0.0 || o.abs() >= TIGHT_SIDE[0] - 1e-9)
            .map(|o| a.facing + o)
            .collect();
        // then a side view just past what triangulation needs (min_triangulation_spread 0.2 rad): live 20261209_193536,
        // marker 16 in a corridor end had no spot at 13-47 deg and stayed at 4 deg of view spread, unconfirmed
        if *k != 0.0 {
            dirs.extend(TIGHT_SIDE.iter().map(|o| a.facing + k * o));
        }
        // the usual clearance first, then the tight one: a spot the robot just fits beats no side view
        let clearances = [p.min_clearance, p.tight_clearance];
        let mut tries = Vec::new();
        for &cl in clearances.iter().filter(|&&cl| cl > 0.0 && cl <= p.min_clearance) {
            for &d in &dirs {
                tries.extend(rings.iter().filter(|r| **r <= p.max_standoff).map(|&r| (d, r, cl)));
            }
        }
        'slot: for (dir, r, min_clear) in tries {
            let (x, y) = (a.pos.0 + r * dir.cos(), a.pos.1 + r * dir.sin());
            let Some(c) = g.world_to_cell(x, y) else { continue };
            if !(0..p.occupied_threshold).contains(&g.get(c)) || (clearance.get(c) as f64) < min_clear {
                continue;
            }
            // line of sight: nothing until just short of the marker (it may sit on a wall)
            let (dx, dy) = (a.pos.0 - x, a.pos.1 - y);
            let d = dx.hypot(dy);
            if g.raycast(x, y, dx, dy, d, p.occupied_threshold).is_some_and(|h| h.range < d - 3.0 * res) {
                continue;
            }
            out.push(Viewpoint { x, y, yaw: dy.atan2(dx), slot });
            break 'slot;
        }
    }
    let near = |s: &(f64, f64)| p.seen_max <= 0.0 || (s.0 - a.pos.0).hypot(s.1 - a.pos.1) <= p.seen_max;
    if let Some(seen) = a.seen_from.filter(|s| near(s) && !a.tried[SEEN_SLOT] && a.tried[..SEEN_SLOT].iter().all(|t| *t)) {
        // no line-of-sight test against the estimate: the estimate is what may be wrong, the camera saw it from here
        let (dx, dy) = (a.pos.0 - seen.0, a.pos.1 - seen.1);
        let d = dx.hypot(dy).max(1e-6);
        let (nx, ny) = (-dy / d, dx / d);
        let spot = [p.min_clearance, p.tight_clearance].into_iter().filter(|&cl| cl > 0.0).find_map(|cl| {
            SEEN_ASIDE.iter().map(|o| (seen.0 + o * nx, seen.1 + o * ny)).find(|&(x, y)| {
                g.world_to_cell(x, y)
                    .is_some_and(|c| (0..p.occupied_threshold).contains(&g.get(c)) && clearance.get(c) as f64 >= cl)
            })
        });
        if let Some((x, y)) = spot {
            out.push(Viewpoint { x, y, yaw: (a.pos.1 - y).atan2(a.pos.0 - x), slot: SEEN_SLOT });
        }
    }
    out
}

/// nearest viewpoint to the robot, with travel plus turn cost
pub(crate) fn nearest(vps: &[Viewpoint], robot: Pose2, turn_weight: f64) -> Option<Viewpoint> {
    let cost = |v: &Viewpoint| {
        let ang = (v.y - robot.y).atan2(v.x - robot.x) - robot.yaw;
        robot.distance_to(v.x, v.y) + turn_weight * ang.sin().atan2(ang.cos()).abs()
    };
    vps.iter().copied().min_by(|a, b| cost(a).total_cmp(&cost(b)))
}

#[cfg(test)]
mod tests {
    use super::*;
    use tb4_core::GridMeta;
    use tb4_core::grid::Cell;

    /// a corridor 1 m wide along x (walls at y = 0.5 and 1.5), closed at x = 3; 0.02 m cells
    fn corridor_end() -> Grid {
        let meta = GridMeta { width: 175, height: 100, resolution: 0.02, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 100);
        for x in 0..150 {
            for y in 25..75 {
                g.set(Cell { x, y }, 0);
            }
        }
        g
    }

    #[test]
    fn a_narrow_alcove_end_gets_side_views_at_the_tight_clearance() {
        // 0.8 m wide, 3 m deep, at the SLAM map's 0.04 m: no spot is 0.3 m from both walls and off the centre line
        let meta = GridMeta { width: 90, height: 60, resolution: 0.04, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 100);
        for x in 0..75 {
            for y in 20..40 {
                g.set(Cell { x, y }, 0);
            }
        }
        let clearance = DistanceField::from_grid(&g, 65, true);
        let a = Approach {
            serial: 0,
            pos: (2.99, 1.2),
            facing: std::f64::consts::PI,
            id: Some(16),
            present: true,
            started: None,
            tried: [false; 4],
            seen_from: None,
            failures: 0,
            relooked: false,
            ignore_until: 0.0,
        };
        let strict = ApproachParams { tight_clearance: 0.0, ..ApproachParams::default() };
        assert!(viewpoints(&a, &g, &clearance, &strict).len() < 3, "side views need the fallback");
        let vps = viewpoints(&a, &g, &clearance, &ApproachParams::default());
        assert_eq!(vps.len(), 3, "{vps:?}");
        // the two side views at least the tracker's 0.2 rad apart
        let bearing = |v: &Viewpoint| (v.y - a.pos.1).atan2(v.x - a.pos.0);
        let (b1, b2) = (bearing(&vps[1]), bearing(&vps[2]));
        assert!((b1 - b2).sin().atan2((b1 - b2).cos()).abs() >= 0.2, "{b1} {b2}");
        for v in &vps {
            assert!(clearance.get(g.world_to_cell(v.x, v.y).unwrap()) as f64 >= 0.23 - 1e-6);
        }
    }

    #[test]
    fn a_marker_at_a_corridor_end_still_gets_side_views() {
        let g = corridor_end();
        let clearance = DistanceField::from_grid(&g, 65, true);
        let p = ApproachParams::default();
        let a = Approach {
            serial: 0,
            pos: (2.99, 1.0),
            facing: std::f64::consts::PI,
            id: Some(16),
            present: true,
            started: None,
            tried: [false; 4],
            seen_from: None,
            failures: 0,
            relooked: false,
            ignore_until: 0.0,
        };
        let vps = viewpoints(&a, &g, &clearance, &p);
        assert_eq!(vps.len(), 3, "{vps:?}");
        let bearing = |v: &Viewpoint| (v.y - a.pos.1).atan2(v.x - a.pos.0);
        let straight = bearing(&vps[0]);
        for v in &vps[1..] {
            let d = (bearing(v) - straight).sin().atan2((bearing(v) - straight).cos()).abs();
            assert!(d >= TIGHT_SIDE[1] - 1e-9, "side view {v:?} only {d:.2} rad from the straight one");
            assert!((0.5 + 0.3..=1.5 - 0.3).contains(&v.y), "{v:?} too near a wall");
        }
    }

    #[test]
    fn once_the_views_are_done_it_goes_back_to_where_the_marker_was_seen() {
        // seen from (0.6, 1.0); the range put it at (2.0, 1.0). Until the three views are done there is no seen-from
        // view, then one 0.35 m aside of where it was seen, facing the estimate. Room 3.5 x 2 m
        let meta = GridMeta { width: 175, height: 100, resolution: 0.02, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 100);
        for x in 1..174 {
            for y in 1..99 {
                g.set(Cell { x, y }, 0);
            }
        }
        let clearance = DistanceField::from_grid(&g, 65, true);
        let p = ApproachParams::default();
        let mut a = Approach {
            serial: 0,
            pos: (2.0, 1.0),
            facing: std::f64::consts::PI,
            id: Some(975),
            present: true,
            started: None,
            tried: [false; 4],
            seen_from: Some((0.6, 1.0)),
            failures: 0,
            relooked: false,
            ignore_until: 0.0,
        };
        assert!(viewpoints(&a, &g, &clearance, &p).iter().all(|v| v.slot != SEEN_SLOT));
        a.tried[..SEEN_SLOT].fill(true);
        let vps = viewpoints(&a, &g, &clearance, &p);
        assert_eq!(vps.len(), 1, "{vps:?}");
        let v = vps[0];
        assert_eq!(v.slot, SEEN_SLOT);
        assert!((v.x - 0.6).abs() < 1e-9 && (v.y - 1.0).abs() > 0.3 - 1e-9 && (v.y - 1.0).abs() <= 0.35 + 1e-9, "{v:?}");
        assert!(clearance.get(g.world_to_cell(v.x, v.y).unwrap()) as f64 >= p.tight_clearance - 1e-6, "{v:?}");
        let want = (a.pos.1 - v.y).atan2(a.pos.0 - v.x);
        assert!((v.yaw - want).abs() < 1e-9);
        a.tried[SEEN_SLOT] = true;
        assert!(viewpoints(&a, &g, &clearance, &p).is_empty());
        // seen 1.4 m away: with seen_max 1.0 that spot is not tried
        a.tried[SEEN_SLOT] = false;
        let short = ApproachParams { seen_max: 1.0, ..p.clone() };
        assert!(viewpoints(&a, &g, &clearance, &short).is_empty());
        // 1 m corridor: no room aside, the spot it was seen from itself
        let g = corridor_end();
        let clearance = DistanceField::from_grid(&g, 65, true);
        a.tried[SEEN_SLOT] = false;
        let v = viewpoints(&a, &g, &clearance, &p);
        assert!(v.len() == 1 && (v[0].x - 0.6).abs() < 1e-9 && (v[0].y - 1.0).abs() < 1e-9, "{v:?}");
    }
}
