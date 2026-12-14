use std::collections::{BTreeMap, BTreeSet};
use std::fmt::Write as _;

use tb4_core::grid::Grid;

#[derive(Debug, Clone, Copy)]
pub struct Observation {
    /// detection quality 0..1 (tb4_aruco::quality: dark border, light inside, paper margin, square); 1 when unknown
    pub quality: f64,
    pub id: i64,
    pub camera: (f64, f64, f64),
    pub bearing: (f64, f64, f64),
    pub pnp_range: f64,
    /// range along the bearing from a depth image aligned to the camera, read on the marker face
    /// (tb4_aruco::marker_depth); 0 = none
    pub depth_range: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Source {
    Raycast,
    PnpRange,
    /// pnp range times this marker's learned ray/pnp scale
    ScaledPnp,
    /// range from the depth camera on the marker face (Observation::depth_range)
    Depth,
}

/// a ray/pnp ratio from a clean wall hit outside the ratio gate, and the camera position it was taken from
type WideScale = (f64, (f64, f64));

#[derive(Debug, Clone, Copy)]
pub struct Estimate {
    /// detection quality 0..1 (tb4_aruco::quality) of the frame this view came from; 1 when unknown
    pub quality: f64,
    pub x: f64,
    pub y: f64,
    pub source: Source,
    /// unit ray from camera, in map xy
    pub dir: (f64, f64),
    /// 1 sigma along ray and across it (m)
    pub sigma_along: f64,
    pub sigma_across: f64,
    /// SLAM keyframe the view was taken near: the view moves with it when a loop closure moves it
    pub anchor: Option<usize>,
    /// distance from the camera along `dir` (m): the camera sat at (x, y) - range * dir. 0 = unknown
    pub range: f64,
    /// ground range from the marker's apparent size (pnp), whatever source placed the view (m). 0 = unknown
    pub pnp: f64,
}

impl Estimate {
    /// round, equally trusted point
    pub fn point(x: f64, y: f64, source: Source) -> Self {
        Self { quality: 1.0, x, y, source, dir: (1.0, 0.0), sigma_along: 0.05, sigma_across: 0.05, anchor: None, range: 0.0, pnp: 0.0 }
    }
}

#[derive(Debug, Clone)]
pub struct LocateParams {
    pub max_range: f64,
    pub occupied_threshold: i8,
    pub range_ratio_gate: f64,
    pub allow_pnp_fallback: bool,
    pub max_abs_bearing_z: f64,
    /// wall cells within this radius of a ray hit get a line fit, 0 = off (m)
    pub wall_fit_radius: f64,
    /// hits and pnp ranges closer than this to the camera are ignored (m): nothing real sits inside
    /// the robot (bench run 183350 put every marker at the robot centre from a ray hitting its own cell)
    pub min_range: f64,
}

impl Default for LocateParams {
    fn default() -> Self {
        Self {
            max_range: 4.0,
            occupied_threshold: 65,
            range_ratio_gate: 3.0,
            allow_pnp_fallback: true,
            max_abs_bearing_z: 0.8,
            wall_fit_radius: 0.2,
            min_range: 0.3,
        }
    }
}

// raycast bearing through map, so marker size doesnt matter. pnp range is fallback
pub fn locate(grid: Option<&Grid>, o: &Observation, p: &LocateParams) -> Option<Estimate> {
    let (bx, by, bz) = o.bearing;
    if bz.abs() > p.max_abs_bearing_z {
        return None;
    }
    let horiz = bx.hypot(by);
    if horiz < 1e-6 {
        return None;
    }
    let (dx, dy) = (bx / horiz, by / horiz);
    let pnp_ground = o.pnp_range * horiz;

    if let Some(g) = grid {
        if let Some(hit) = g.raycast(o.camera.0, o.camera.1, dx, dy, p.max_range, p.occupied_threshold) {
            let ratio = if hit.range > 1e-6 { pnp_ground / hit.range } else { f64::INFINITY };
            if ratio.is_finite() && ratio <= p.range_ratio_gate && ratio >= 1.0 / p.range_ratio_gate {
                return Some(Estimate::point(hit.x, hit.y, Source::Raycast));
            }
        }
    }
    if p.allow_pnp_fallback && pnp_ground > 0.0 && pnp_ground <= p.max_range {
        return Some(Estimate::point(o.camera.0 + dx * pnp_ground, o.camera.1 + dy * pnp_ground, Source::PnpRange));
    }
    None
}

/// where ray meets wall line fitted through occupied cells around grid hit. raw hit sits on the
/// cell face toward the camera, so up to one cell short. returns range and cos of incidence
pub fn wall_hit(g: &Grid, origin: (f64, f64), dir: (f64, f64), hit_range: f64, p: &LocateParams) -> Option<(f64, f64)> {
    let res = g.meta.resolution;
    let r = p.wall_fit_radius;
    if r < res {
        return None;
    }
    // probe half a cell inside so the seed is the occupied cell itself
    let (hx, hy) = (origin.0 + dir.0 * (hit_range + 0.5 * res), origin.1 + dir.1 * (hit_range + 0.5 * res));
    let (cx, cy) = g.world_to_cell_signed(hx, hy);
    let n = (r / res).ceil() as i64;
    let occ = |x: i64, y: i64| g.cell_checked(x, y).is_some_and(|c| g.get(c) >= p.occupied_threshold);
    let mut cells = Vec::new();
    for y in cy - n..=cy + n {
        for x in cx - n..=cx + n {
            if !occ(x, y) {
                continue;
            }
            let (wx, wy) = g.cell_to_world(g.cell_checked(x, y).unwrap());
            if (wx - hx).hypot(wy - hy) <= r {
                cells.push((wx, wy));
            }
        }
    }
    // visible face: first occupied cell of a fan of rays from camera. works whether space in
    // front of wall is mapped free or still unknown, and never picks far face of thick wall
    let range = hit_range.max(0.3);
    let half = (r / range).atan();
    let step = 0.5 * res / range;
    let base = dir.1.atan2(dir.0);
    let mut front: Vec<(f64, f64)> = Vec::new();
    let mut a = -half;
    while a <= half {
        let (s, c) = (base + a).sin_cos();
        if let Some(h) = g.raycast(origin.0, origin.1, c, s, range + r, p.occupied_threshold) {
            if let Some(cell) = g.world_to_cell(h.x + c * 0.5 * res, h.y + s * 0.5 * res) {
                let w = g.cell_to_world(cell);
                if (w.0 - hx).hypot(w.1 - hy) <= r && !front.contains(&w) {
                    front.push(w);
                }
            }
        }
        a += step;
    }
    // 3 cells is a box face ~15 cm wide, still a line
    if front.len() < 3 {
        return None;
    }
    let k = front.len() as f64;
    let (mx, my) = (front.iter().map(|c| c.0).sum::<f64>() / k, front.iter().map(|c| c.1).sum::<f64>() / k);
    let (mut cxx, mut cyy, mut cxy) = (0.0, 0.0, 0.0);
    for (x, y) in &front {
        cxx += (x - mx).powi(2) / k;
        cyy += (y - my).powi(2) / k;
        cxy += (x - mx) * (y - my) / k;
    }
    let tr = cxx + cyy;
    let disc = ((cxx - cyy).powi(2) / 4.0 + cxy * cxy).sqrt();
    let (l1, l2) = (tr / 2.0 + disc, tr / 2.0 - disc);
    // corner or blob: no single line
    if l1 <= 0.0 || l2 / l1 > 0.15 {
        return None;
    }
    let ang = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
    // normal pointing back at camera
    let (mut nx, mut ny) = (-ang.sin(), ang.cos());
    if dir.0 * nx + dir.1 * ny > 0.0 {
        (nx, ny) = (-nx, -ny);
    }
    let cos_inc = -(dir.0 * nx + dir.1 * ny);
    if cos_inc < 0.2 {
        return None;
    }
    // offset from every occupied cell in the band just behind front line: lidar noise spreads one
    // surface over ~2 cells, front cells alone sit half a cell short
    let d0 = mx * nx + my * ny;
    let band: Vec<f64> = cells.iter().map(|c| c.0 * nx + c.1 * ny).filter(|d| (-1.5 * res..=0.5 * res).contains(&(d - d0))).collect();
    let d = band.iter().sum::<f64>() / band.len() as f64;
    let t = (d - (origin.0 * nx + origin.1 * ny)) / (dir.0 * nx + dir.1 * ny);
    // raw hit can be a stray speck a cell or two in front of the wall line
    ((t - hit_range).abs() <= 2.5 * res).then_some((t, cos_inc))
}

/// what the rays a little left and right of the bearing see
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Surface {
    /// both land on same surface as centre ray
    Flat,
    /// one side agrees, other runs past: centre is near end of a surface (box face, wall end)
    Edge,
    /// a side is nearer, or none agree: ray clips something in front of marker
    Clip,
}

/// rays a little left and right of bearing should land on same surface. a jump means the hit is
/// at an edge: marker on a small box face, or ray clipping something in front of the marker
pub fn surface_around(g: &Grid, origin: (f64, f64), ang: f64, range: f64, p: &LocateParams) -> Surface {
    let res = g.meta.resolution;
    // about one marker half width at this range, at least a couple of cells
    let half = (0.06f64).max(2.0 * res);
    let sides = |half: f64| {
        let da = (half / range.max(0.3)).atan();
        [-1.0, 1.0].map(|side: f64| {
            let a = ang + side * da;
            g.raycast(origin.0, origin.1, a.cos(), a.sin(), p.max_range, p.occupied_threshold).map(|h| h.range)
        })
    };
    let rs = sides(half);
    if let [Some(a), Some(b)] = rs {
        // on a plane the two side ranges straddle the centre one, steeper incidence = bigger spread
        let (mid, spread) = (0.5 * (a + b), (a - b).abs());
        if (mid - range).abs() <= 2.0 * res + 0.1 * spread && spread <= 4.0 * half + 2.0 * res {
            return Surface::Flat;
        }
    }
    let agrees = |r: Option<f64>| r.is_some_and(|r| (r - range).abs() <= 2.0 * res + 2.0 * half);
    let past = |r: Option<f64>| r.is_none_or(|r| r > range + 2.0 * res);
    if (agrees(rs[0]) && past(rs[1])) || (agrees(rs[1]) && past(rs[0])) {
        return Surface::Edge;
    }
    // narrow face (small box): falls off both ends at marker width but holds within a cell
    let inner = sides(res);
    let close = |r: Option<f64>| r.is_some_and(|r| (r - range).abs() <= 1.5 * res);
    if close(inner[0]) && close(inner[1]) && past(rs[0]) && past(rs[1]) {
        Surface::Edge
    } else {
        Surface::Clip
    }
}

/// how far a ray runs through mapped free cells (m), up to max: a marker sits on a surface, never in
/// space the lidar has seen through
pub fn free_run(g: &Grid, origin: (f64, f64), dir: (f64, f64), max: f64) -> f64 {
    let step = 0.5 * g.meta.resolution;
    let mut t = 0.0;
    while t < max {
        let free = g.world_to_cell(origin.0 + dir.0 * t, origin.1 + dir.1 * t).is_some_and(|c| (0..=25).contains(&g.get(c)));
        if !free {
            return t;
        }
        t += step;
    }
    max
}

pub fn flat_around(g: &Grid, origin: (f64, f64), ang: f64, range: f64, p: &LocateParams) -> bool {
    surface_around(g, origin, ang, range, p) == Surface::Flat
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Hit {
    Clean,
    Unfit,
    Edge,
}

/// a candidate this close to a confirmed target of another id is a misread of it or its box (m); 975 sat 0.6 m
/// off marker 1 on the same box (155851)
pub const MISREAD_RADIUS: f64 = 0.8;

/// `t` sits on a confirmed target of another id and has fewer than `min_views`: likely that marker misread.
/// 975 came from 3 views 0.1 m off confirmed 1 and cost an approach trip (live 150819)
pub fn misread_of_confirmed(t: &Target, all: &[Target], min_views: usize) -> bool {
    !t.confirmed
        && t.views < min_views
        && all.iter().any(|o| o.confirmed && o.id != t.id && (o.x - t.x).hypot(o.y - t.y) <= MISREAD_RADIUS)
}

/// every cell within `r` m of (x, y) mapped and free; false for r <= 0
pub fn free_round(g: &Grid, x: f64, y: f64, r: f64) -> bool {
    if r <= 0.0 {
        return false;
    }
    let (cx, cy) = g.world_to_cell_signed(x, y);
    let n = (r / g.meta.resolution).ceil() as i64;
    (-n..=n).all(|j| {
        (-n..=n).all(|i| {
            i * i + j * j > n * n || g.cell_checked(cx + i, cy + j).is_some_and(|c| (0..25).contains(&g.get(c)))
        })
    })
}

#[derive(Debug, Clone)]
pub struct TrackParams {
    pub min_views: usize,
    /// views whose camera ray hit a lidar surface (Source::Raycast) needed to confirm. Targets sit on
    /// faces that reach the floor, so a real marker always has one; a chair label or a pattern in
    /// mid-air only gets pnp views (field run 20261118_184838 confirmed a chair label from 1 ray, 4 pnp)
    pub min_wall_views: usize,
    /// and at least this share of all views must be lidar-backed. A real marker has its wall behind
    /// it in most views; a chair label only now and then (field 184838: 3 of 39 views, 8 %)
    pub min_wall_fraction: f64,
    /// the views' bearings must spread at least this much (rad) before a target is confirmed, and
    /// their line intersection (independent of range) must lie within `max_triangulation_gap` of
    /// the fused position. A label whose rays land on the wall behind it intersects in front of that
    /// wall and fails; views from one spot never confirm (replay 184838: chair label confirmed from
    /// 7 views at almost one bearing). 0 = off.
    pub min_triangulation_spread: f64,
    /// lidar first: with at least this many wall views in the judged group the bearing checks (angle, rays disagree)
    /// no longer veto, the map decides; the camera stays supporting. 817 of real run 12-11 195308: 36 wall views
    /// within 1 cm on the box face, all from driving straight at it, failed "rays disagree"; 0 = off
    pub strong_wall_views: usize,
    /// m: a scaled pnp spot with free floor this far round is no marker, a clean wall hit farther on
    /// wins, else the view is dropped (42 of 12-11 213520 seen in two sizes). 0 = off
    pub free_space_clear: f64,
    pub max_triangulation_gap: f64,
    /// ids that also need a learned physical size (ray/pnp scale from clean wall hits) to confirm.
    /// For ARUCO_ORIGINAL: 0, 341, 682, 1023, the codes whose rows are all equal, which barcode
    /// labels on chairs decode as. They never confirm, on any path: 1023 was confirmed from 7 views
    /// with no learned scale (field 184838), and again from a wall once its scale was learned.
    pub strict_ids: Vec<i64>,
    /// every id needs a consistent learned size to confirm (as strict_ids, plus the samples must
    /// agree within scale_tolerance). A sticker in mid-air seen from several angles has its rays
    /// land on different surfaces, so its ray/pnp ratio drifts; a printed marker's stays put.
    pub require_scale_all: bool,
    /// fused position 1 sigma must be below this (m)
    pub max_spread: f64,
    /// median mahalanobis distance of views must be below this, else views disagree
    pub max_consistency: f64,
    pub max_history: usize,
    /// raycast is trusted only if its ray/pnp ratio is within this fraction of the marker's median ratio
    pub scale_tolerance: f64,
    pub scale_min_samples: usize,
    /// a new view of an id only counts after the camera moved or turned this much (m, rad)
    pub min_view_move: f64,
    pub min_view_turn: f64,
    /// bearing error incl. map yaw error (rad), sets trust across the ray
    pub bearing_sigma: f64,
    /// wall position error from map (m), along ray it grows with 1/cos(incidence)
    pub wall_sigma: f64,
    /// pnp range error, fraction of range
    pub pnp_sigma: f64,
    /// edge hit before any scale is learned: ray/pnp must be within this factor
    pub edge_ratio_gate: f64,
    /// clean wall hits with ray/pnp outside range_ratio_gate but within this factor still teach a size, kept apart:
    /// used only once 3 of them from cameras 0.3 m apart agree within half of scale_tolerance. A marker printed 2x
    /// the configured size has ray/pnp 2.0 on every view; the 1.5 gate threw all of them away and its size was never
    /// learned (real run 12-11 173925, marker 723). 0 = off
    pub scale_learn_gate: f64,
    /// m, an edge hit this close to where earlier bearings cross is on the marker's face whatever
    /// the pnp range says, and teaches the scale (spec: marker sizes differ, boxes have only edges)
    pub edge_triangulation_gap: f64,
    /// camera-only confirmation, for a marker no lidar wall hit or learned size supports: views whose
    /// bearings spread at least this (rad) and cross within max_triangulation_gap confirm it. Not for
    /// strict ids (they need a learned size). 0 = off.
    pub pnp_only_spread: f64,
    /// consistency limit for camera-only confirmations (no wall views): their scatter is a little higher
    /// than wall-backed views (live marker 5: 12.5-13.4). Real marker 103 sits at 16.
    pub pnp_only_max_consistency: f64,
    /// m, glass case: the bearings of a wide spread of views cross at one point (median miss at most
    /// this) but the lidar hits lie behind it (marker on glass, rays pass through). Confirmed at the
    /// crossing; 0 = off. Live 2026-11-25: id 42, bearings crossed 1.1 m in front of the lidar hits
    pub glass_max_resid: f64,
    /// m, camera-only by size: views from different angles (bearing spread min_triangulation_spread) whose pnp
    /// points (camera + bearing x pnp range) meet within this confirm the marker there, without lidar support.
    /// 0 = off. Real markers of the 12-03 room stand on things the lidar does not see: pnp range right
    /// (true/pnp 1.06), map rays land on the wall behind and bearings alone crossed at the camera (200023)
    pub pnp_agree_m: f64,
    /// a marker whose view points move with the camera never confirms: along the mean bearing the points' spread is
    /// at least this share of the cameras' (and the cameras moved FOLLOW_MIN_TRAVEL m). A fixed marker stays put as
    /// the camera comes closer (ratio near 0); floor lane lines decoded as 1023 stay a fixed distance ahead of it
    /// (live 20261209_185031: 1023 "at" x 2.9-5.8 m along a corridor, confirmed). 0 = off
    pub follow_ratio: f64,
    /// for a confirmed marker: fuse only the views whose bearing passes within this distance (m) of the
    /// fused position (a real marker's rays all point at it; a view off the marker is left out). 0 = off.
    pub ray_agree_m: f64,
    /// robust ray intersection: bearing lines that miss the intersection by more than this (m) are dropped,
    /// one at a time (a reflection or a wrong bearing pulls the plain intersection away). 0 = plain intersection.
    pub ray_resid_m: f64,
    /// report the bearing intersection (where the rays cross) as the marker position instead of the weighted
    /// median of the views; off by default until the offline residual test says it is better
    pub tri_position: bool,
    /// m: an id is judged on its largest group of views within this distance of the group centre, not on all
    /// of them. One id can be read at several places: barcode-like ids decode from labels anywhere (run
    /// 20261203_202144: 1023 in 28 places, the real one 24 of 70 views), and id 7 was seen at two spots 0.5 m
    /// apart (run 200023: bearings 25 deg apart from one camera spot). Fusing them all failed every rule.
    /// 0 = all views.
    pub cluster_radius: f64,
    /// with cluster_radius: an id confirms only if its largest group holds at least this share of its views.
    /// A real marker is read mostly in one place, a false decode all over (2026-12-03 runs: the real 1023
    /// 24 of 70 views = 0.34; false 1023s 0.07-0.14; ids 7 and 8 0.78-1.0). It also lets strict ids confirm:
    /// with it 0 they never do. 0 = off
    pub min_cluster_share: f64,
    /// views a strict (barcode-like) id needs in its group before the share check may confirm it; below
    /// min_views it is min_views. A false 1023 read along a wall had 10 views at a 0.33 share before it
    /// spread out (run 195150); the real one had 15 at 0.42 (run 202144)
    pub strict_min_views: usize,
    /// detections whose quality (tb4_aruco::quality, 0..1) is known and below this never become views: no
    /// group, no size scale (false 1023s on the 2026-12-03 bags: 100 % below 0.2; real 1023, 7, 8: 94-100 %
    /// at or above 0.5). 0 = off
    pub min_view_quality: f64,
    /// detections whose ray found no lidar surface yet (map not drawn there, start of a run) are kept, this many per
    /// unconfirmed id, and placed again when the map grows (`retry`): live 211443 saw 920 from 0 s, its wall came
    /// into the map later and it waited to 407 s; with the final map it confirms at ~15 s. 0 = off
    pub retry_unmapped: usize,
    /// detections (every decode, views or not) an id needs before it confirms. A real marker decodes in bursts of
    /// ~10 a second: 28-199 at confirm in 27 live confirms on 12-14; a barcode read as 975 flickered, 7 (231504) and
    /// 12 in all (211443). 0 = off
    pub min_detections: usize,
    /// confirming needs `confidence` at least this once some views carry a quality; a barcode-like (strict) id
    /// is then judged on it instead of the cluster share rule. 0 = off
    pub min_confidence: f64,
    /// depth (Observation::depth_range): a lidar hit counts only within this share of the depth range (a ray through
    /// glass or past the marker's box hits something farther; one clipping a chair leg something nearer), and the
    /// depth range teaches the marker's scale as a clean wall hit does. 0 = depth ignored
    pub depth_agree: f64,
    /// depth range error, fraction of range (1 sigma along the ray)
    pub depth_sigma: f64,
}

impl Default for TrackParams {
    fn default() -> Self {
        Self {
            min_views: 5,
            min_wall_views: 3,
            min_wall_fraction: 0.25,
            min_triangulation_spread: 0.2,
            strong_wall_views: 0,
            free_space_clear: 0.0,
            max_triangulation_gap: 0.3,
            pnp_only_spread: 0.0,
            pnp_only_max_consistency: 14.0,
            glass_max_resid: 0.0,
            pnp_agree_m: 0.0,
            follow_ratio: 0.0,
            ray_agree_m: 0.0,
            ray_resid_m: 0.0,
            tri_position: false,
            cluster_radius: 0.0,
            min_cluster_share: 0.0,
            strict_min_views: 0,
            min_view_quality: 0.0,
            retry_unmapped: 0,
            min_detections: 0,
            min_confidence: 0.0,
            depth_agree: 0.0,
            depth_sigma: 0.03,
            strict_ids: Vec::new(),
            require_scale_all: false,
            max_spread: 0.08,
            max_consistency: 3.0,
            max_history: 200,
            scale_tolerance: 0.25,
            scale_min_samples: 3,
            min_view_move: 0.05,
            min_view_turn: 0.05,
            bearing_sigma: 0.012,
            wall_sigma: 0.03,
            pnp_sigma: 0.08,
            edge_ratio_gate: 1.5,
            edge_triangulation_gap: 0.15,
            scale_learn_gate: 0.0,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct Target {
    pub id: i64,
    pub x: f64,
    pub y: f64,
    pub views: usize,
    pub spread: f64,
    pub confirmed: bool,
    /// 0..1: how sure the tracker is this is a printed marker, from the detection quality of its views
    /// (`Tracker::confidence`); NaN when no view carried a quality
    pub confidence: f64,
}

/// RViz marker namespaces on /team7/targets
pub const NS_CONFIRMED: &str = "target_confirmed";
pub const NS_TENTATIVE: &str = "target_tentative";
/// a confirmed target the robot has been within marker_mapper's visit_radius of
pub const NS_VISITED: &str = "target_visited";

impl Target {
    pub fn ns(&self) -> &'static str {
        if self.confirmed { NS_CONFIRMED } else { NS_TENTATIVE }
    }
}

/// ids mission counts as found, from /team7/targets. marker_mapper sends every target on each
/// message, so the latest one replaces the set: an id whose confirmation was withdrawn (LOST)
/// drops out and the count stays equal to the rows in targets.csv
#[derive(Debug, Default)]
pub struct Found(BTreeSet<i32>, BTreeSet<i32>);

impl Found {
    /// (namespace, id) of every marker in one /team7/targets message
    pub fn update<'a>(&mut self, markers: impl IntoIterator<Item = (&'a str, i32)>) {
        let m: Vec<(&str, i32)> = markers.into_iter().collect();
        self.0 = m.iter().filter(|m| m.0 == NS_CONFIRMED).map(|m| m.1).collect();
        self.1 = m.iter().filter(|m| m.0 == NS_VISITED).map(|m| m.1).collect();
    }

    /// confirmed ids the robot has also been close to (marker_mapper's visit_radius)
    pub fn visited(&self) -> usize {
        self.0.intersection(&self.1).count()
    }

    pub fn ids(&self) -> &BTreeSet<i32> {
        &self.0
    }

    pub fn len(&self) -> usize {
        self.0.len()
    }

    pub fn is_empty(&self) -> bool {
        self.0.is_empty()
    }
}

#[derive(Debug, Default)]
pub struct Tracker {
    pub params: TrackParams,
    estimates: BTreeMap<i64, Vec<Estimate>>,
    /// per id: ray range / pnp range of raycasts that passed the coarse gate
    scales: BTreeMap<i64, Vec<f64>>,
    /// ratios from clean hits outside range_ratio_gate, with the camera position: see scale_learn_gate
    wide_scales: BTreeMap<i64, Vec<WideScale>>,
    /// per id: camera xy and bearing angle of the last view used
    last_view: BTreeMap<i64, (f64, f64, f64)>,
    sticky: std::collections::BTreeSet<i64>,
    /// per id: detections dropped for quality below min_view_quality
    low_quality: BTreeMap<i64, usize>,
    /// SLAM keyframe poses by index, as last given to `set_keyframes`
    keyframes: Vec<tb4_core::Pose2>,
    /// per id: detections with no lidar surface on their ray yet, see retry_unmapped
    pending: BTreeMap<i64, Vec<Observation>>,
    /// per id: detections seen, see min_detections
    detections: BTreeMap<i64, usize>,
}

impl Tracker {
    pub fn new(params: TrackParams) -> Self {
        Self { params, ..Default::default() }
    }

    /// marker size is unknown but fixed, so ray/pnp ratio is constant per id. learn it, then reject
    /// raycasts that hit something in front of the marker and use the scaled pnp range instead
    pub fn observe(&mut self, grid: Option<&Grid>, o: &Observation, p: &LocateParams) -> Option<Estimate> {
        let (bx, by, bz) = o.bearing;
        let horiz = bx.hypot(by);
        if bz.abs() > p.max_abs_bearing_z || horiz < 1e-6 || o.pnp_range <= 0.0 {
            return None;
        }
        let (dx, dy) = (bx / horiz, by / horiz);
        *self.detections.entry(o.id).or_default() += 1;
        if o.quality < self.params.min_view_quality {
            *self.low_quality.entry(o.id).or_default() += 1;
            return None;
        }
        // staring from one spot adds no information but lets one biased pose dominate the median
        let ang = dy.atan2(dx);
        if let Some(&(lx, ly, la)) = self.last_view.get(&o.id) {
            let turn = (ang - la).sin().atan2((ang - la).cos()).abs();
            if (o.camera.0 - lx).hypot(o.camera.1 - ly) < self.params.min_view_move && turn < self.params.min_view_turn {
                return None;
            }
        }
        self.last_view.insert(o.id, (o.camera.0, o.camera.1, ang));
        let (est, hit) = self.place(grid, o, p, (dx, dy), ang, horiz);
        let cap = self.params.retry_unmapped;
        if cap > 0 && !hit && est.as_ref().is_none_or(|e| e.source == Source::PnpRange) && !self.target(o.id).is_some_and(|t| t.confirmed) {
            let v = self.pending.entry(o.id).or_default();
            v.push(*o);
            if v.len() > cap {
                v.remove(0);
            }
        }
        est
    }

    /// kept detections (retry_unmapped) placed again on a grown map: one whose ray now meets a surface is used
    /// and dropped, the rest wait. Returns the views added
    pub fn retry(&mut self, grid: Option<&Grid>, p: &LocateParams) -> usize {
        let Some(g) = grid else { return 0 };
        let mut added = 0;
        for (id, obs) in std::mem::take(&mut self.pending) {
            if self.target(id).is_some_and(|t| t.confirmed) {
                continue;
            }
            let mut keep = Vec::new();
            for o in obs {
                let (bx, by, _) = o.bearing;
                let horiz = bx.hypot(by);
                let (dx, dy) = (bx / horiz, by / horiz);
                let (est, hit) = self.place(Some(g), &o, p, (dx, dy), dy.atan2(dx), horiz);
                if !hit {
                    keep.push(o);
                } else if est.is_some_and(|e| e.source != Source::PnpRange) {
                    added += 1;
                }
            }
            if !keep.is_empty() {
                self.pending.insert(id, keep);
            }
        }
        added
    }

    /// the lidar/scale part of `observe`: (estimate, whether the ray met a surface)
    fn place(&mut self, grid: Option<&Grid>, o: &Observation, p: &LocateParams, (dx, dy): (f64, f64), ang: f64, horiz: f64) -> (Option<Estimate>, bool) {
        let pnp = o.pnp_range * horiz;
        let anchor = self.nearest_keyframe(o.camera.0, o.camera.1);
        let tp = &self.params;
        let across = |r: f64| (r * tp.bearing_sigma).max(0.005);
        let at = |r: f64, source, along: f64| Estimate { quality: o.quality,
            x: o.camera.0 + dx * r,
            y: o.camera.1 + dy * r,
            source,
            dir: (dx, dy),
            sigma_along: along,
            sigma_across: across(r),
            anchor,
            range: r,
            pnp,
        };
        // (range, sigma along, kind)
        if pnp < p.min_range {
            return (None, false);
        }
        // the ray met a mapped surface at all (a clipped or gated hit too): such a view is not kept for retry
        let met = grid.and_then(|g| g.raycast(o.camera.0, o.camera.1, dx, dy, p.max_range, p.occupied_threshold)).is_some_and(|h| h.range >= p.min_range);
        let hit = grid.and_then(|g| {
            let h = g.raycast(o.camera.0, o.camera.1, dx, dy, p.max_range, p.occupied_threshold)?;
            if h.range < p.min_range {
                return None;
            }
            let surface = surface_around(g, (o.camera.0, o.camera.1), ang, h.range, p);
            let fit = wall_hit(g, (o.camera.0, o.camera.1), (dx, dy), h.range, p);
            // bearing error slides the hit along a slanted wall by tan(incidence)
            let along = |c: f64, r: f64| tp.wall_sigma / c + across(r) * (1.0 - c * c).sqrt() / c;
            match (surface, fit) {
                (Surface::Flat, Some((r, c))) => Some((r, along(c, r), Hit::Clean)),
                // no clean wall line: cell face, unknown incidence
                (Surface::Flat, None) => Some((h.range, 2.0 * (tp.wall_sigma + g.meta.resolution), Hit::Unfit)),
                // near end of a surface: fine if marker is on it, wrong if ray clips past an
                // obstacle in front. needs a straight face and pnp range that agrees (below)
                (Surface::Edge, Some((r, c))) => Some((r, along(c, r) + g.meta.resolution, Hit::Edge)),
                // box corner in view: no single line, cell face
                (Surface::Edge, None) => Some((h.range, 2.0 * (tp.wall_sigma + g.meta.resolution), Hit::Edge)),
                (Surface::Clip, _) => None,
            }
        });
        // the depth camera measured the marker face itself: the lidar ray must end there too, else it went through
        // glass, past the box the marker is on, or stopped at something in front
        // (no pnp ratio gate on depth: it measures the face, whatever size the marker is printed at)
        let depth = Some(o.depth_range * horiz).filter(|d| tp.depth_agree > 0.0 && *d >= p.min_range && *d <= p.max_range);
        let hit = hit.filter(|h| depth.is_none_or(|d| (h.0 - d).abs() <= tp.depth_agree * d));
        // a hit the depth agrees with is on the face: the pnp gate is for hits nothing else vouches for
        let raw_ratio = hit.map(|h| h.0 / pnp);
        let ratio = raw_ratio.filter(|r| depth.is_some() || (*r <= p.range_ratio_gate && *r >= 1.0 / p.range_ratio_gate));
        if ratio.is_none()
            && depth.is_none()
            && hit.is_some_and(|h| h.2 == Hit::Clean)
            && let Some(r) = raw_ratio.filter(|r| tp.scale_learn_gate > 0.0 && *r <= tp.scale_learn_gate && *r >= 1.0 / tp.scale_learn_gate)
        {
            let v = self.wide_scales.entry(o.id).or_default();
            v.push((r, (o.camera.0, o.camera.1)));
            if v.len() > self.params.max_history {
                v.remove(0);
            }
        }
        // edge hit where earlier bearings from other places cross: the marker is on this face, so a
        // marker of another size on a box can still learn its scale (else it never gets a wall view)
        let tri_agrees = hit.is_some_and(|h| {
            h.2 == Hit::Edge
                && self.estimates.get(&o.id).and_then(|v| triangulate(v)).is_some_and(|t| {
                    t.spread >= tp.min_triangulation_spread.max(0.1)
                        && (t.x - o.camera.0 - dx * h.0).hypot(t.y - o.camera.1 - dy * h.0) <= tp.edge_triangulation_gap
                })
        });
        // depth on the face, clean wall hits and triangulated edge hits teach the scale
        if let Some(r) = depth.map(|d| d / pnp).or(ratio.filter(|_| hit.is_some_and(|h| h.2 == Hit::Clean) || tri_agrees)) {
            let v = self.scales.entry(o.id).or_default();
            v.push(r);
            if v.len() > self.params.max_history {
                v.remove(0);
            }
        }
        let learned = self.scale(o.id);
        let tp = &self.params;
        // a size learned from the wide samples vouches for the hits that taught it
        let ratio = ratio.or(raw_ratio.filter(|q| depth.is_none() && learned.is_some_and(|k| (q / k - 1.0).abs() <= tp.scale_tolerance)));
        // edge hit: check against this marker's scale, else any marker's (same print size), else
        // marker size close to configured one
        let hit = hit.filter(|h| {
            h.2 != Hit::Edge
                || (tri_agrees && ratio.is_some())
                || ratio.is_some_and(|q| match learned.or_else(|| self.any_scale()) {
                    Some(k) => (q / k - 1.0).abs() <= tp.scale_tolerance,
                    None => (1.0 / tp.edge_ratio_gate..=tp.edge_ratio_gate).contains(&q),
                })
        });
        let ratio = ratio.filter(|_| hit.is_some());
        let est = match (hit, ratio, learned) {
            (Some((r, along, _)), Some(q), Some(k)) if (q / k - 1.0).abs() <= tp.scale_tolerance => Some(at(r, Source::Raycast, along)),
            (Some((r, along, _)), Some(_), None) => Some(at(r, Source::Raycast, along)),
            // no lidar surface at the marker (low box, glass): the depth camera's range, measured, not scaled
            _ if depth.is_some() => depth.map(|d| at(d, Source::Depth, (d * tp.depth_sigma).max(0.01))),
            // lidar first: no marker floats on open floor. A clean wall hit farther along wins, else the view is dropped
            (_, _, Some(k)) if grid.is_some_and(|g| free_round(g, o.camera.0 + dx * pnp * k, o.camera.1 + dy * pnp * k, tp.free_space_clear)) => {
                match hit {
                    Some((r, along, Hit::Clean)) if r > pnp * k => Some(at(r, Source::Raycast, along)),
                    _ => None,
                }
            }
            (_, _, Some(k)) => (pnp * k <= p.max_range).then(|| at(pnp * k, Source::ScaledPnp, pnp * k * tp.pnp_sigma)),
            // unknown marker size: range barely constrained, bearing still counts
            _ => (p.allow_pnp_fallback && pnp <= p.max_range).then(|| at(pnp, Source::PnpRange, pnp * 0.5)),
        };
        if let Some(e) = &est {
            self.add(o.id, e);
        }
        (est, met)
    }

    fn nearest_keyframe(&self, x: f64, y: f64) -> Option<usize> {
        (0..self.keyframes.len()).min_by(|&a, &b| {
            let d = |k: &tb4_core::Pose2| (k.x - x).hypot(k.y - y);
            d(&self.keyframes[a]).total_cmp(&d(&self.keyframes[b]))
        })
    }

    /// new SLAM keyframe poses (index = keyframe id, append-only). Every view anchored to a keyframe that
    /// moved (a loop closure re-optimized the graph) moves rigidly with it, so views from before and after
    /// a closure stay one group. Returns the views moved
    pub fn set_keyframes(&mut self, kfs: &[tb4_core::Pose2]) -> usize {
        let mut moved = 0;
        for v in self.estimates.values_mut() {
            for e in v.iter_mut() {
                let Some(k) = e.anchor else { continue };
                let (Some(a), Some(b)) = (self.keyframes.get(k), kfs.get(k)) else { continue };
                let dyaw = b.yaw - a.yaw;
                if (b.x - a.x).hypot(b.y - a.y) < 1e-4 && dyaw.abs() < 1e-5 {
                    continue;
                }
                let (s, c) = dyaw.sin_cos();
                let (px, py) = (e.x - a.x, e.y - a.y);
                e.x = b.x + c * px - s * py;
                e.y = b.y + s * px + c * py;
                e.dir = (c * e.dir.0 - s * e.dir.1, s * e.dir.0 + c * e.dir.1);
                moved += 1;
            }
        }
        // shorter list: SLAM restarted, the old indices mean nothing now
        if kfs.len() < self.keyframes.len() {
            for e in self.estimates.values_mut().flatten() {
                e.anchor = None;
            }
        }
        self.keyframes = kfs.to_vec();
        moved
    }

    /// views per source, in Source order: raycast, pnp, scaled pnp, depth
    pub fn sources(&self, id: i64) -> [usize; 4] {
        let mut n = [0; 4];
        for e in self.estimates.get(&id).into_iter().flatten() {
            n[e.source as usize] += 1;
        }
        n
    }

    /// views kept for one id, oldest first
    pub fn estimates(&self, id: i64) -> &[Estimate] {
        self.estimates.get(&id).map_or(&[], |v| v.as_slice())
    }

    /// median ray/pnp scale over all markers, they are printed same size
    pub fn any_scale(&self) -> Option<f64> {
        let all: Vec<f64> = self.scales.values().flatten().copied().collect();
        (all.len() >= self.params.scale_min_samples).then(|| median(all))
    }

    /// learned scale whose samples agree: median absolute deviation within scale_tolerance of the median
    pub fn scale_consistent(&self, id: i64) -> bool {
        let Some(v) = self.scale_samples(id) else { return false };
        let m = median(v.clone());
        let mad = median(v.iter().map(|s| (s - m).abs()).collect());
        m > 0.0 && mad <= self.params.scale_tolerance * m
    }

    /// learned ray/pnp scale of a marker, if enough samples
    pub fn scale(&self, id: i64) -> Option<f64> {
        self.scale_samples(id).map(median)
    }

    /// the gated samples once there are enough, else the wide ones once they agree (scale_learn_gate)
    fn scale_samples(&self, id: i64) -> Option<Vec<f64>> {
        let p = &self.params;
        if let Some(v) = self.scales.get(&id).filter(|v| v.len() >= p.scale_min_samples) {
            return Some(v.clone());
        }
        let w = self.wide_scales.get(&id).filter(|w| w.len() >= 3)?;
        let r: Vec<f64> = w.iter().map(|s| s.0).collect();
        let m = median(r.clone());
        let mad = median(r.iter().map(|s| (s - m).abs()).collect());
        let apart = w.iter().any(|a| w.iter().any(|b| (a.1.0 - b.1.0).hypot(a.1.1 - b.1.1) >= 0.3));
        (m > 0.0 && mad <= 0.5 * p.scale_tolerance * m && apart).then_some(r)
    }

    pub fn add(&mut self, id: i64, e: &Estimate) {
        let v = self.estimates.entry(id).or_default();
        v.push(*e);
        if v.len() > self.params.max_history {
            let excess = v.len() - self.params.max_history;
            v.drain(..excess);
        }
        // latched: once confirmed, a later view that breaks the rules does not turn it back into a candidate
        // (the mission has already counted it; run 153653 lost marker 103 this way)
        if self.target(id).is_some_and(|t| t.confirmed) {
            self.sticky.insert(id);
        }
    }

    /// share of id's views in the group it is judged on (1 without cluster_radius)
    pub fn cluster_share(&self, id: i64) -> f64 {
        let all = self.estimates.get(&id).map_or(0, |v| v.len());
        match self.judged(id) {
            Some(v) if all > 0 => v.len() as f64 / all as f64,
            _ => 0.0,
        }
    }

    /// detections of id dropped for low quality (min_view_quality)
    pub fn low_quality(&self, id: i64) -> usize {
        self.low_quality.get(&id).copied().unwrap_or(0)
    }

    /// 0..1: how sure we are that id's group is a printed marker, from its views' detection quality. Each view
    /// adds half its log likelihood ratio ln((0.05 + 0.95 q) / (0.05 + 0.95 (1 - q))) (+-3 at q = 1 / 0;
    /// halved since views of one object share light and angle); 50 % prior. NaN when no view has a quality
    pub fn confidence(&self, id: i64) -> f64 {
        let Some(v) = self.judged(id) else { return f64::NAN };
        let known: Vec<f64> = v.iter().map(|e| e.quality).filter(|q| q.is_finite()).collect();
        if known.is_empty() {
            return f64::NAN;
        }
        let l: f64 = known.iter().map(|q| 0.5 * ((0.05 + 0.95 * q) / (0.05 + 0.95 * (1.0 - q))).ln()).sum();
        1.0 / (1.0 + (-l).exp())
    }

    /// identity judged on confidence: min_confidence on and some view carried a quality
    fn by_confidence(&self, id: i64) -> bool {
        self.params.min_confidence > 0.0 && self.confidence(id).is_finite()
    }

    /// is id a marker at all (not where): by confidence when views carry a quality, else the share rule
    fn identity_ok(&self, id: i64) -> bool {
        if self.by_confidence(id) { self.confidence(id) >= self.params.min_confidence } else { self.share_ok(id) }
    }

    /// share check on: every id needs min_cluster_share, and strict ids may confirm (they never do without it)
    fn share_ok(&self, id: i64) -> bool {
        let p = &self.params;
        if p.cluster_radius > 0.0 && p.min_cluster_share > 0.0 {
            self.cluster_share(id) >= p.min_cluster_share
        } else {
            !p.strict_ids.contains(&id)
        }
    }

    fn min_views(&self, id: i64) -> usize {
        let p = &self.params;
        if p.strict_ids.contains(&id) && !self.by_confidence(id) { p.min_views.max(p.strict_min_views) } else { p.min_views }
    }

    /// strict ids are held to the camera-only and glass rules only when the share check guards them
    fn strict_blocked(&self, id: i64) -> bool {
        let p = &self.params;
        p.strict_ids.contains(&id) && !(p.cluster_radius > 0.0 && p.min_cluster_share > 0.0) && !self.by_confidence(id)
    }

    /// camera-only by the marker's own size (TrackParams::pnp_agree_m): the spot where the pnp points of views
    /// from different angles meet (median of the largest group), when enough views agree
    pub fn pnp_spot(&self, id: i64) -> Option<(f64, f64)> {
        let p = &self.params;
        if p.pnp_agree_m <= 0.0 || self.strict_blocked(id) {
            return None;
        }
        let pts: Vec<Estimate> = self
            .estimates
            .get(&id)?
            .iter()
            .filter(|e| e.pnp > 0.0 && e.range > 0.0)
            .map(|e| Estimate { x: e.x + e.dir.0 * (e.pnp - e.range), y: e.y + e.dir.1 * (e.pnp - e.range), ..*e })
            .collect();
        let group = dominant(&pts, p.pnp_agree_m);
        // most views on the spot, from enough angles that the camera's own position error cannot fake it
        let enough = group.len() >= self.min_views(id) && 2 * group.len() >= pts.len();
        let spread = triangulate(&group).map_or(0.0, |t| t.spread);
        (enough && spread >= p.min_triangulation_spread.max(0.2))
            .then(|| (median(group.iter().map(|e| e.x).collect()), median(group.iter().map(|e| e.y).collect())))
    }

    /// the views an id is judged on: its dominant group (see TrackParams::cluster_radius), or all of them
    fn judged(&self, id: i64) -> Option<std::borrow::Cow<'_, [Estimate]>> {
        let v = self.estimates.get(&id)?;
        // pnp views from before the size was learned still sit at the 0.1 m size: put them at the learned one. A
        // 21 cm print (817, real run 12-11 195308, size 2.06 learned) left 104 such views at half the range, moving
        // along with the camera, and the id never confirmed
        let rescaled: Option<Vec<Estimate>> = self.scale(id).filter(|k| (k - 1.0).abs() > 0.05).map(|k| {
            let p = &self.params;
            v.iter()
                .map(|e| {
                    if e.source != Source::PnpRange {
                        return *e;
                    }
                    let cam = (e.x - e.dir.0 * e.range, e.y - e.dir.1 * e.range);
                    let r = e.pnp * k;
                    Estimate {
                        x: cam.0 + e.dir.0 * r,
                        y: cam.1 + e.dir.1 * r,
                        source: Source::ScaledPnp,
                        sigma_along: r * p.pnp_sigma,
                        sigma_across: (r * p.bearing_sigma).max(0.005),
                        range: r,
                        ..*e
                    }
                })
                .collect()
        });
        let v: std::borrow::Cow<'_, [Estimate]> = match rescaled {
            Some(r) => std::borrow::Cow::Owned(r),
            None => std::borrow::Cow::Borrowed(v.as_slice()),
        };
        Some(if self.params.cluster_radius > 0.0 { std::borrow::Cow::Owned(dominant(&v, self.params.cluster_radius)) } else { v })
    }

    /// enough wall views that the map decides (strong_wall_views)
    fn wall_strong(&self, wall: usize) -> bool {
        self.params.strong_wall_views > 0 && wall >= self.params.strong_wall_views
    }

    pub fn target(&self, id: i64) -> Option<Target> {
        let v = self.judged(id)?;
        let v: &[Estimate] = &v;
        let f = fuse(v);
        // once confirmed, keep it unless views clearly fall apart (mission already counted it)
        let loose = if self.sticky.contains(&id) { 2.0 } else { 1.0 };
        let p = &self.params;
        let follows = p.follow_ratio > 0.0
            && follow_ratio(v).is_some_and(|r| r >= p.follow_ratio)
            && !bearings_fix_a_point(v, p.min_triangulation_spread);
        let wall = v.iter().filter(|e| e.source == Source::Raycast).count();
        let raw = if p.ray_resid_m > 0.0 { triangulate_robust(v, p.ray_resid_m) } else { triangulate(v) };
        let tri = raw.filter(|t| (t.x - f.x).hypot(t.y - f.y) <= loose * p.max_triangulation_gap);
        // glass case: bearings agree on a point the lidar views do not (they hit what is behind)
        let glass = raw.filter(|t| {
            p.glass_max_resid > 0.0
                && p.pnp_only_spread > 0.0
                && !self.strict_blocked(id)
                && t.spread >= p.pnp_only_spread
                && (t.x - f.x).hypot(t.y - f.y) > p.max_triangulation_gap
                && v.len() >= p.min_views
                && median(v.iter().map(|e| perp_dist(e, (t.x, t.y))).collect()) <= p.glass_max_resid
        });
        if let Some(t) = glass.filter(|_| !follows) {
            return Some(Target { id, x: t.x, y: t.y, views: v.len(), spread: p.glass_max_resid, confirmed: true, confidence: self.confidence(id) });
        }
        // lidar-backed: enough wall views, and every id that needs it has a consistent learned size
        let wall_ok = wall >= p.min_wall_views && wall as f64 >= p.min_wall_fraction * v.len() as f64
            && (!p.strict_ids.contains(&id) || self.scale(id).is_some())
            && (!p.require_scale_all || self.scale_consistent(id));
        // camera-only: no wall support, but the bearings of many views cross wide apart (strict ids only under
        // the cluster share check: the real 1023 of run 202144 stood on something the lidar does not see)
        let cam_ok = p.pnp_only_spread > 0.0 && !self.strict_blocked(id)
            && tri.is_some_and(|t| t.spread >= p.pnp_only_spread);
        // confirmed: refine the position from the views whose bearing points at the fused spot
        let shown = if let Some(t) = tri.filter(|_| p.tri_position) {
            Fused { x: t.x, y: t.y, sigma: f.sigma, consistency: f.consistency }
        } else if p.ray_agree_m > 0.0 && self.sticky.contains(&id) {
            let agree: Vec<Estimate> = v.iter().filter(|e| perp_dist(e, (f.x, f.y)) <= p.ray_agree_m).copied().collect();
            if agree.len() >= 2 { fuse(&agree) } else { f }
        } else {
            f
        };
        let by_rules = !follows
            && v.len() >= self.min_views(id)
            && (wall_ok || cam_ok)
            && (p.min_triangulation_spread <= 0.0
                || self.wall_strong(wall)
                || tri.is_some_and(|t| t.spread >= p.min_triangulation_spread))
            && f.sigma <= loose * p.max_spread
            && f.consistency <= loose * if wall_ok { p.max_consistency } else { p.pnp_only_max_consistency };
        // camera-only by size: placed where the pnp points meet, the map rays of such a marker hit what is behind it
        let by_size = if by_rules || follows { None } else { self.pnp_spot(id) };
        let (x, y) = by_size.unwrap_or((shown.x, shown.y));
        Some(Target {
            id,
            x,
            y,
            views: v.len(),
            spread: if by_size.is_some() { p.pnp_agree_m } else { shown.sigma },
            // barcode-like ids (strict) confirm only under the cluster share check: a wall-learned size alone
            // let decoy 1023 through, but a real 1023 exists too (run 202144). Latched like every confirmation
            // (a real 1023 among false decodes elsewhere ends near the share limit)
            // a latched confirmation still falls to `follows`: it could not be judged before the camera had moved
            // (live 20261209_185031: the floor-lane 1023 confirmed at observation 44, the ratio was 1.02 by the end)
            confirmed: !follows
                && (self.sticky.contains(&id)
                    || self.detections.get(&id).copied().unwrap_or(0) >= self.params.min_detections
                        && self.identity_ok(id)
                        && (by_rules || by_size.is_some())),
            confidence: self.confidence(id),
        })
    }

    /// Rules target `id` still fails, short and in rule order ("views 3/5", "wall 1/3", ...).
    /// Empty when confirmed or unknown. Shown with candidates so a real marker that never
    /// confirms can be told apart from a rejected decoy.
    pub fn pending(&self, id: i64) -> Vec<String> {
        let Some(v) = self.judged(id) else { return Vec::new() };
        let v: &[Estimate] = &v;
        if self.target(id).is_some_and(|t| t.confirmed) {
            return Vec::new();
        }
        let p = &self.params;
        let f = fuse(v);
        let n = v.len();
        let wall = v.iter().filter(|e| e.source == Source::Raycast).count();
        let need_wall = p.min_wall_views.max((p.min_wall_fraction * n as f64).ceil() as usize);
        let mut out = Vec::new();
        if n < self.min_views(id) {
            out.push(format!("views {n}/{}", self.min_views(id)));
        }
        if wall < need_wall {
            out.push(format!("wall {wall}/{need_wall}"));
        }
        if self.by_confidence(id) {
            if self.confidence(id) < p.min_confidence {
                out.push(format!("confidence {:.0}/{:.0} %", 100.0 * self.confidence(id), 100.0 * p.min_confidence));
            }
        } else if !self.share_ok(id) {
            out.push(if p.strict_ids.contains(&id) && (p.cluster_radius <= 0.0 || p.min_cluster_share <= 0.0) {
                "strict id".to_owned()
            } else {
                format!("cluster share {:.2}/{:.2}", self.cluster_share(id), p.min_cluster_share)
            });
        }
        if p.strict_ids.contains(&id) && self.scale(id).is_none() {
            out.push("size unknown".to_owned());
        } else if p.require_scale_all && !self.scale_consistent(id) {
            out.push(if self.scale(id).is_some() { "size mismatch" } else { "size unknown" }.to_owned());
        }
        if p.min_triangulation_spread > 0.0 && !self.wall_strong(wall) {
            match if p.ray_resid_m > 0.0 { triangulate_robust(v, p.ray_resid_m) } else { triangulate(v) } {
                Some(t) if t.spread < p.min_triangulation_spread => out.push(format!(
                    "angle {:.0}/{:.0} deg",
                    t.spread.to_degrees(),
                    p.min_triangulation_spread.to_degrees()
                )),
                Some(t) if (t.x - f.x).hypot(t.y - f.y) > p.max_triangulation_gap => out.push("rays disagree".to_owned()),
                None => out.push("one angle".to_owned()),
                _ => {}
            }
        }
        if f.sigma > p.max_spread {
            out.push(format!("spread {:.0} cm", f.sigma * 100.0));
        }
        if f.consistency > p.max_consistency {
            out.push("views disagree".to_owned());
        }
        out
    }

    pub fn targets(&self) -> Vec<Target> {
        self.estimates.keys().filter_map(|&id| self.target(id)).collect()
    }

    pub fn confirmed(&self) -> Vec<Target> {
        self.targets().into_iter().filter(|t| t.confirmed).collect()
    }

    /// Where to stand to look at target `id` from `standoff` m: in front of it, on the side its views
    /// came from, facing it. (x, y, yaw). None without views.
    pub fn approach(&self, id: i64, standoff: f64) -> Option<(f64, f64, f64)> {
        let v = self.estimates.get(&id).filter(|v| !v.is_empty())?;
        let t = self.target(id)?;
        let (sx, sy) = v.iter().fold((0.0, 0.0), |a, e| (a.0 + e.dir.0, a.1 + e.dir.1));
        let n = sx.hypot(sy);
        if n < 1e-9 {
            return None;
        }
        let (ux, uy) = (sx / n, sy / n);
        Some((t.x - standoff * ux, t.y - standoff * uy, uy.atan2(ux)))
    }

    /// Direction target `id` faces (yaw of its face normal, pointing to the side it was seen from).
    /// With a map: normal of the wall line through the occupied cells within 0.25 m of the fused
    /// position, if there is one and it is within 75 deg of the viewing side. Else (no wall, a
    /// corner, a label in mid-air): the reverse of the mean view direction. None without views.
    pub fn facing(&self, id: i64, grid: Option<&Grid>, occupied_threshold: i8) -> Option<f64> {
        let v = self.estimates.get(&id).filter(|v| !v.is_empty())?;
        let t = self.target(id)?;
        let (sx, sy) = v.iter().fold((0.0, 0.0), |a, e| (a.0 - e.dir.0, a.1 - e.dir.1));
        let n = sx.hypot(sy);
        if n < 1e-9 {
            return None;
        }
        let back = (sx / n, sy / n);
        let fallback = back.1.atan2(back.0);
        let Some(g) = grid else { return Some(fallback) };
        let r = 0.25;
        let res = g.meta.resolution;
        let (cx, cy) = g.world_to_cell_signed(t.x, t.y);
        let k = (r / res).ceil() as i64;
        let mut pts = Vec::new();
        for y in cy - k..=cy + k {
            for x in cx - k..=cx + k {
                if let Some(c) = g.cell_checked(x, y).filter(|c| g.get(*c) >= occupied_threshold) {
                    let w = g.cell_to_world(c);
                    if (w.0 - t.x).hypot(w.1 - t.y) <= r {
                        pts.push(w);
                    }
                }
            }
        }
        if pts.len() < 4 {
            return Some(fallback);
        }
        let m = pts.len() as f64;
        let (mx, my) = (pts.iter().map(|p| p.0).sum::<f64>() / m, pts.iter().map(|p| p.1).sum::<f64>() / m);
        let (mut cxx, mut cyy, mut cxy) = (0.0, 0.0, 0.0);
        for (x, y) in &pts {
            cxx += (x - mx).powi(2);
            cyy += (y - my).powi(2);
            cxy += (x - mx) * (y - my);
        }
        let disc = ((cxx - cyy).powi(2) / 4.0 + cxy * cxy).sqrt();
        let (l1, l2) = ((cxx + cyy) / 2.0 + disc, (cxx + cyy) / 2.0 - disc);
        if l1 <= 0.0 || l2 / l1 > 0.15 {
            // no line: a corner or a small box. The cells by free space right at the marker point to it, and their
            // sum is the face normal; falling back to the view direction aimed the approach 50 deg off a 0.4 m box's
            // face, a side view was past the decode angle and the views stayed 7 deg apart (lab sim, marker 5)
            return Some(face_normal(g, (t.x, t.y), occupied_threshold, back).unwrap_or(fallback));
        }
        let ang = 0.5 * (2.0 * cxy).atan2(cxx - cyy);
        let (mut nx, mut ny) = (-ang.sin(), ang.cos());
        if nx * back.0 + ny * back.1 < 0.0 {
            (nx, ny) = (-nx, -ny);
        }
        if nx * back.0 + ny * back.1 < 75f64.to_radians().cos() {
            return Some(fallback);
        }
        Some(ny.atan2(nx))
    }
}

/// Normal of the face at `p`: occupied cells within FACE_R that touch free space, summed over the directions to
/// their free 4-neighbours. None when they cancel out or point away from `back` (the side the views came from) by
/// more than 75 deg.
fn face_normal(g: &Grid, p: (f64, f64), occupied: i8, back: (f64, f64)) -> Option<f64> {
    const FACE_R: f64 = 0.15;
    let (cx, cy) = g.world_to_cell_signed(p.0, p.1);
    let k = (FACE_R / g.meta.resolution).ceil() as i64;
    let (mut sx, mut sy) = (0.0, 0.0);
    for y in cy - k..=cy + k {
        for x in cx - k..=cx + k {
            let Some(c) = g.cell_checked(x, y).filter(|c| g.get(*c) >= occupied) else { continue };
            let w = g.cell_to_world(c);
            if (w.0 - p.0).hypot(w.1 - p.1) > FACE_R {
                continue;
            }
            for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
                if g.cell_checked(x + dx, y + dy).is_some_and(|n| (0..occupied).contains(&g.get(n))) {
                    sx += dx as f64;
                    sy += dy as f64;
                }
            }
        }
    }
    let n = sx.hypot(sy);
    if n < 1.0 {
        return None;
    }
    let (nx, ny) = (sx / n, sy / n);
    (nx * back.0 + ny * back.1 >= 75f64.to_radians().cos()).then(|| ny.atan2(nx))
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Triangulated {
    pub x: f64,
    pub y: f64,
    /// widest angle between view bearings (rad)
    pub spread: f64,
}

/// Bearing-only position: least-squares intersection of the views' bearing lines (each passes
/// through its estimate along `dir`, so the range of the view does not matter). None if the lines
/// are (nearly) parallel.
/// distance (m) from point `p` to the line through a view's estimate along its bearing
pub fn perp_dist(e: &Estimate, p: (f64, f64)) -> f64 {
    ((p.0 - e.x) * e.dir.1 - (p.1 - e.y) * e.dir.0).abs()
}

/// plain intersection, then drop the worst bearing line while one misses by more than `max_resid` (m),
/// keeping at least 3 lines. Range errors slide points along their line, so they do not move the intersection.
pub fn triangulate_robust(v: &[Estimate], max_resid: f64) -> Option<Triangulated> {
    let mut keep: Vec<Estimate> = v.to_vec();
    loop {
        let t = triangulate(&keep)?;
        let (worst, resid) = keep
            .iter()
            .enumerate()
            .map(|(i, e)| (i, perp_dist(e, (t.x, t.y))))
            .max_by(|a, b| a.1.total_cmp(&b.1))?;
        if resid <= max_resid {
            // dropping many views could leave a consistent subset that hides a bad fit: keep at least two thirds
            return (keep.len() * 3 >= v.len() * 2).then_some(t);
        }
        if keep.len() <= 3 {
            return None;
        }
        keep.remove(worst);
    }
}

/// The largest group of views that lie within `r` m of their centre: seeded at the view with the most others
/// within `r`, re-centred once on that group. Views of the same id from other places are left out.
pub fn dominant(v: &[Estimate], r: f64) -> Vec<Estimate> {
    if v.len() < 2 {
        return v.to_vec();
    }
    let near = |c: (f64, f64)| v.iter().filter(move |e| (e.x - c.0).hypot(e.y - c.1) <= r);
    let seed = v.iter().max_by_key(|s| near((s.x, s.y)).count()).unwrap();
    let group: Vec<&Estimate> = near((seed.x, seed.y)).collect();
    let n = group.len() as f64;
    let c = (group.iter().map(|e| e.x).sum::<f64>() / n, group.iter().map(|e| e.y).sum::<f64>() / n);
    let out: Vec<Estimate> = near(c).copied().collect();
    if out.is_empty() { group.into_iter().copied().collect() } else { out }
}

pub fn triangulate(v: &[Estimate]) -> Option<Triangulated> {
    if v.len() < 2 {
        return None;
    }
    let (mut a11, mut a12, mut a22, mut b1, mut b2) = (0.0, 0.0, 0.0, 0.0, 0.0);
    for e in v {
        let (ux, uy) = e.dir;
        // projector onto the line normal: I - u u^T
        let (p11, p12, p22) = (1.0 - ux * ux, -ux * uy, 1.0 - uy * uy);
        a11 += p11;
        a12 += p12;
        a22 += p22;
        b1 += p11 * e.x + p12 * e.y;
        b2 += p12 * e.x + p22 * e.y;
    }
    let det = a11 * a22 - a12 * a12;
    if det.abs() < 1e-6 * (a11 + a22).powi(2) {
        return None;
    }
    let angles: Vec<f64> = v.iter().map(|e| e.dir.1.atan2(e.dir.0)).collect();
    let mut spread: f64 = 0.0;
    for (i, a) in angles.iter().enumerate() {
        for b in &angles[i + 1..] {
            // a line has no direction: bearings from opposite sides describe the same line, so take min(d, pi - d)
            let d = (a - b).sin().atan2((a - b).cos()).abs();
            spread = spread.max(d.min(std::f64::consts::PI - d));
        }
    }
    Some(Triangulated { x: (a22 * b1 - a12 * b2) / det, y: (a11 * b2 - a12 * b1) / det, spread })
}

/// robust weighted least squares over views, each a point with its own along/across ray sigma.
/// starts from coordinate median, huber reweighting drops bad views
#[derive(Debug, Clone, Copy)]
pub struct Fused {
    pub x: f64,
    pub y: f64,
    /// 1 sigma of fused position along its worst axis (m)
    pub sigma: f64,
    /// median mahalanobis distance of views to fused position, ~1 when views agree
    pub consistency: f64,
}

/// a view's ray may only be crossed with others when their cameras stood far enough apart, as a share
/// of the range: rays from one spot meet at the camera, not at the marker
pub const MIN_CROSS_BASELINE: f64 = 0.15;

/// camera spread of the views across their mean line of sight against their median range. Spread along it gives
/// no parallax: driving 1 m straight at a marker, rays 3 deg apart from bearing noise crossed at the robot and the
/// estimate jumped 1.2 m back onto its path (real run 12-11 191412: 920 from 3.6 to 2.3, 42 onto the path too; the
/// bounding-box diagonal, as before, counted that 1 m)
fn crossable(v: &[Estimate]) -> bool {
    let (sx, sy) = v.iter().fold((0.0, 0.0), |(x, y), e| (x + e.dir.0, y + e.dir.1));
    let n = sx.hypot(sy);
    if n < 1e-9 {
        return true; // views from opposite sides: a wide baseline whatever it measures
    }
    let (nx, ny) = (-sy / n, sx / n);
    let (lo, hi) = v.iter().map(|e| (e.x - e.dir.0 * e.range) * nx + (e.y - e.dir.1 * e.range) * ny).fold(
        (f64::INFINITY, f64::NEG_INFINITY),
        |(lo, hi), a| (lo.min(a), hi.max(a)),
    );
    hi - lo >= MIN_CROSS_BASELINE * median(v.iter().map(|e| e.range).collect())
}

pub fn fuse(v: &[Estimate]) -> Fused {
    // views from (about) one spot: their tight across sigmas met where the rays cross, at the camera,
    // and put the marker on the robot (replay 192924: id 175, two views 0.5 m out fused at the camera).
    // there they count as round points with their along sigma
    let round: Vec<Estimate>;
    let v = if v.len() < 2 || crossable(v) {
        v
    } else {
        round = v.iter().map(|e| Estimate { sigma_across: e.sigma_across.max(e.sigma_along), ..*e }).collect();
        &round
    };
    let med = (median(v.iter().map(|p| p.x).collect()), median(v.iter().map(|p| p.y).collect()));
    if v.len() < 2 {
        let s = v.first().map_or(f64::INFINITY, |e| e.sigma_along.max(e.sigma_across));
        return Fused { x: med.0, y: med.1, sigma: s, consistency: 0.0 };
    }
    // along info divided by `shared`
    let info = |e: &Estimate, shared: f64| {
        let (ux, uy) = e.dir;
        let (a, c) = (1.0 / (shared * e.sigma_along.max(1e-3).powi(2)), 1.0 / e.sigma_across.max(1e-3).powi(2));
        // a u u^T + c n n^T with n = (-uy, ux)
        (a * ux * ux + c * uy * uy, (a - c) * ux * uy, a * uy * uy + c * ux * ux)
    };
    const K: f64 = 2.0;
    let dist = |x: (f64, f64), e: &Estimate| {
        let (j11, j12, j22) = info(e, 1.0);
        let (ex, ey) = (x.0 - e.x, x.1 - e.y);
        (ex * (j11 * ex + j12 * ey) + ey * (j12 * ex + j22 * ey)).max(0.0).sqrt()
    };
    // pnp range is off by the unknown marker size, the same factor in every view. more pnp views
    // do not average that out, so for the spread all of them together count as one view along the
    // ray: pnp alone never gets tight, bearings from different places (or a wall hit) have to.
    // position still uses each view as before
    let pnp_views = v.iter().filter(|e| e.source == Source::PnpRange).count().max(1) as f64;
    // weighted least squares step, weight per view from its distance (None = all 1).
    // returns new position and its covariance
    let step = |x: Option<(f64, f64)>, hard: bool| {
        let (mut a11, mut a12, mut a22, mut b1, mut b2) = (0.0, 0.0, 0.0, 0.0, 0.0);
        let (mut s11, mut s12, mut s22) = (0.0, 0.0, 0.0);
        for e in v {
            let (j11, j12, j22) = info(e, 1.0);
            let w = match x.map(|x| dist(x, e)) {
                None => 1.0,
                Some(d) if d <= K => 1.0,
                Some(d) if hard && d > 3.0 * K => 0.0,
                Some(d) => K / d,
            };
            a11 += w * j11;
            a12 += w * j12;
            a22 += w * j22;
            b1 += w * (j11 * e.x + j12 * e.y);
            b2 += w * (j12 * e.x + j22 * e.y);
            let (k11, k12, k22) = info(e, if e.source == Source::PnpRange { pnp_views } else { 1.0 });
            s11 += w * k11;
            s12 += w * k12;
            s22 += w * k22;
        }
        let det = a11 * a22 - a12 * a12;
        let sdet = s11 * s22 - s12 * s12;
        let cov = if sdet.abs() >= 1e-12 { (s22 / sdet, -s12 / sdet, s11 / sdet) } else { (f64::INFINITY, 0.0, f64::INFINITY) };
        (det.abs() >= 1e-12).then(|| (((a22 * b1 - a12 * b2) / det, (a11 * b2 - a12 * b1) / det), cov))
    };
    // huber first, then drop views past 3K so far outliers stop pulling at all
    let solve = |mut x: (f64, f64)| {
        let mut cov = (f64::INFINITY, 0.0, f64::INFINITY);
        for it in 0..25 {
            let hard = it >= 15;
            let Some((nx, c)) = step(Some(x), hard) else { break };
            cov = c;
            let moved = (nx.0 - x.0).hypot(nx.1 - x.1);
            x = nx;
            if moved < 1e-5 && hard {
                break;
            }
        }
        // robust cost: huber, flat past 3K
        let cost: f64 = v
            .iter()
            .map(|e| match dist(x, e) {
                d if d <= K => 0.5 * d * d,
                d => K * (d.min(3.0 * K) - 0.5 * K),
            })
            .sum();
        (x, cov, cost)
    };
    // median start lets many weak views outvote few precise ones, plain weighted start the reverse.
    // try both, keep the better fit
    let mut best = solve(med);
    if let Some((x, _)) = step(None, false) {
        let other = solve(x);
        if other.2 < best.2 - 1e-9 {
            best = other;
        }
    }
    let (x, cov, _) = best;
    let tr = cov.0 + cov.2;
    let l = tr / 2.0 + ((cov.0 - cov.2).powi(2) / 4.0 + cov.1 * cov.1).sqrt();
    // same for agreement: a pnp view short or long along its ray is the marker size, not a view
    // that disagrees. across the ray it has to fit like any other
    let ds: Vec<f64> = v
        .iter()
        .map(|e| {
            let (j11, j12, j22) = info(e, if e.source == Source::PnpRange { pnp_views } else { 1.0 });
            let (ex, ey) = (x.0 - e.x, x.1 - e.y);
            (ex * (j11 * ex + j12 * ey) + ey * (j12 * ex + j22 * ey)).max(0.0).sqrt()
        })
        .collect();
    Fused { x: x.0, y: x.1, sigma: l.max(0.0).sqrt(), consistency: median(ds) }
}

fn median(mut v: Vec<f64>) -> f64 {
    if v.is_empty() {
        return f64::NAN;
    }
    v.sort_by(f64::total_cmp);
    let n = v.len();
    if n % 2 == 1 { v[n / 2] } else { 0.5 * (v[n / 2 - 1] + v[n / 2]) }
}

pub fn to_csv(targets: &[Target]) -> String {
    let mut s = String::from("id,x,y\n");
    for t in targets {
        let _ = writeln!(s, "{},{:.3},{:.3}", t.id, t.x, t.y);
    }
    s
}

/// marker_mapper's `key: value` lines (scalars and [lists]) from a yaml's marker_mapper section
/// marker_mapper's section of a team7.yaml as ROS parameters, so LocateParams::from_params reads the lidar settings
/// the robot ran with (the replay used the code defaults: a 3.0 range_ratio_gate while the robot ran 1.5)
pub struct MapperYaml(pub std::collections::BTreeMap<String, String>);

impl tb4_core::ParamGet for MapperYaml {
    fn get_f64(&self, name: &str) -> Option<f64> {
        self.0.get(name)?.parse().ok()
    }
    fn get_i64(&self, name: &str) -> Option<i64> {
        self.0.get(name)?.parse().ok()
    }
    fn get_bool(&self, name: &str) -> Option<bool> {
        self.0.get(name).map(|v| v == "true")
    }
}

pub fn mapper_section(yaml: &str) -> std::collections::BTreeMap<String, String> {
    let mut out = std::collections::BTreeMap::new();
    let mut inside = false;
    for l in yaml.lines() {
        if !l.starts_with(' ') && !l.trim().is_empty() && !l.starts_with('#') {
            inside = l.trim_end() == "marker_mapper:";
            continue;
        }
        let t = l.split('#').next().unwrap_or("").trim();
        if inside && let Some((k, v)) = t.split_once(':') && !v.trim().is_empty() {
            out.insert(k.trim().to_owned(), v.trim().to_owned());
        }
    }
    out
}

impl TrackParams {
    /// TrackParams as marker_mapper.rs builds them from team7.yaml (same keys, same defaults), so offline
    /// replays and the sim judge markers like the robot. `barcode_ids(dict, max_flips)`: the dictionary's
    /// barcode-like ids, the strict ids when the yaml lists none
    pub fn from_mapper_yaml(yaml: &str, barcode_ids: impl Fn(&str, u32) -> Vec<i64>) -> TrackParams {
        let m = mapper_section(yaml);
        let f = |k: &str, d: f64| m.get(k).and_then(|v| v.parse().ok()).unwrap_or(d);
        let b = |k: &str, d: bool| m.get(k).map_or(d, |v| v == "true");
        let listed: Vec<i64> = m
            .get("strict_ids")
            .map(|v| v.trim_matches(|c| c == '[' || c == ']').split(',').filter_map(|x| x.trim().parse().ok()).collect())
            .unwrap_or_default();
        let strict_ids = if listed.is_empty() {
            barcode_ids(m.get("marker_dict").map_or("ARUCO_ORIGINAL", |s| s.trim_matches('"')), f("barcode_max_flips", 1.0) as u32)
        } else {
            listed
        };
        TrackParams {
            min_views: f("min_views", 5.0) as usize,
            min_wall_views: f("min_wall_views", 3.0) as usize,
            min_wall_fraction: f("min_wall_fraction", 0.25),
            min_triangulation_spread: f("min_triangulation_spread", 0.2),
            max_triangulation_gap: f("max_triangulation_gap", 0.3),
            strict_ids,
            require_scale_all: b("require_scale_all", true),
            max_spread: f("max_spread", 0.08),
            max_consistency: f("max_consistency", 3.0),
            max_history: f("max_history", 200.0) as usize,
            scale_tolerance: f("scale_tolerance", 0.25),
            scale_min_samples: f("scale_min_samples", 3.0) as usize,
            min_view_move: f("min_view_move", 0.05),
            min_view_turn: f("min_view_turn", 0.05),
            bearing_sigma: f("bearing_sigma", 0.012),
            wall_sigma: f("wall_sigma", 0.03),
            pnp_sigma: f("pnp_sigma", 0.08),
            edge_ratio_gate: f("edge_ratio_gate", 1.5),
            edge_triangulation_gap: f("edge_triangulation_gap", 0.15),
            scale_learn_gate: f("scale_learn_gate", 0.0),
            strong_wall_views: f("strong_wall_views", 0.0) as usize,
            free_space_clear: f("free_space_clear", 0.0),
            pnp_only_spread: f("pnp_only_spread", 0.0),
            pnp_only_max_consistency: f("pnp_only_max_consistency", 14.0),
            glass_max_resid: f("glass_max_resid", 0.0),
            pnp_agree_m: f("pnp_agree_m", 0.0),
            follow_ratio: f("follow_ratio", 0.0),
            ray_agree_m: f("ray_agree_m", 0.0),
            ray_resid_m: f("ray_resid_m", 0.0),
            tri_position: b("tri_position", false),
            cluster_radius: f("cluster_radius", 0.0),
            min_cluster_share: f("min_cluster_share", 0.0),
            strict_min_views: f("strict_min_views", 0.0) as usize,
            min_view_quality: f("min_view_quality", 0.0),
            retry_unmapped: f("retry_unmapped", 0.0) as usize,
            min_detections: f("min_detections", 0.0) as usize,
            depth_agree: f("depth_agree", 0.0),
            depth_sigma: f("depth_sigma", 0.03),
            min_confidence: f("min_confidence", 0.0),
        }
    }
}


/// m the cameras must have moved along the bearing before follow_ratio judges
pub const FOLLOW_MIN_TRAVEL: f64 = 0.6;

/// along the views' mean bearing: spread (std) of the view points over that of the cameras they were seen from, when
/// the cameras moved at least FOLLOW_MIN_TRAVEL that way. Near 0: a fixed place; near 1: it moved with the camera
pub fn follow_ratio(v: &[Estimate]) -> Option<f64> {
    let views: Vec<&Estimate> = v.iter().filter(|e| e.range > 0.0).collect();
    if views.len() < 3 {
        return None;
    }
    let (sx, sy) = views.iter().fold((0.0, 0.0), |a, e| (a.0 + e.dir.0, a.1 + e.dir.1));
    let n = sx.hypot(sy);
    if n < 1e-9 {
        return None;
    }
    let u = (sx / n, sy / n);
    let along = |x: f64, y: f64| x * u.0 + y * u.1;
    let std = |xs: &[f64]| {
        let m = xs.iter().sum::<f64>() / xs.len() as f64;
        (xs.iter().map(|x| (x - m).powi(2)).sum::<f64>() / xs.len() as f64).sqrt()
    };
    let pts: Vec<f64> = views.iter().map(|e| along(e.x, e.y)).collect();
    let cams: Vec<f64> = views.iter().map(|e| along(e.x - e.range * e.dir.0, e.y - e.range * e.dir.1)).collect();
    let travel = std(&cams);
    (travel >= FOLLOW_MIN_TRAVEL / 2.0).then(|| std(&pts) / travel)
}

/// m: median miss of the bearing lines for `bearings_fix_a_point`
pub const FOLLOW_TRI_RESID: f64 = 0.15;

/// the views' bearings cross at one place, seen at least `min_spread` rad apart: a fixed marker, even when its ray
/// hits slide with the camera. It stood off the lidar's wall line (replay 071551: 993 2 m in front of the hits, which
/// followed the camera at ratio 1.0 and dropped it). A floor lane ghost's bearings run parallel, ahead of the camera
pub fn bearings_fix_a_point(v: &[Estimate], min_spread: f64) -> bool {
    min_spread > 0.0
        && triangulate(v).is_some_and(|t| {
            t.spread >= min_spread && median(v.iter().map(|e| perp_dist(e, (t.x, t.y))).collect()) <= FOLLOW_TRI_RESID
        })
}

impl LocateParams {
    /// the marker_mapper node's locate parameters (team7.yaml `marker_mapper`, same keys and defaults)
    pub fn from_params(p: &impl tb4_core::ParamGet) -> Self {
        LocateParams {
    max_range: p.f64("max_range", 4.0),
    occupied_threshold: p.i64("occupied_threshold", 65) as i8,
    range_ratio_gate: p.f64("range_ratio_gate", 3.0),
    allow_pnp_fallback: p.bool("allow_pnp_fallback", true),
    max_abs_bearing_z: p.f64("max_abs_bearing_z", 0.8),
    wall_fit_radius: p.f64("wall_fit_radius", 0.2),
    min_range: p.f64("min_range", 0.3),
}
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_few_views_on_a_confirmed_marker_are_a_misread() {
        let tg = |id, x, views, confirmed| Target { id, x, y: 0.0, views, spread: 0.0, confirmed, confidence: f64::NAN };
        let all = [tg(1, 6.83, 40, true), tg(975, 6.91, 3, false), tg(42, 7.8, 3, false)];
        assert!(misread_of_confirmed(&all[1], &all, 5));
        assert!(!misread_of_confirmed(&all[2], &all, 5));
        assert!(!misread_of_confirmed(&tg(975, 6.91, 5, false), &all, 5));
    }

    /// views from cameras driving along -x at y 0, each placing the point `range(cam_x)` ahead
    fn driving_views(range: impl Fn(f64) -> f64) -> Vec<Estimate> {
        (0..12)
            .map(|k| {
                let cx = 6.0 - 0.25 * k as f64;
                let r = range(cx);
                Estimate { x: cx - r, y: 0.01 * k as f64, source: Source::PnpRange, dir: (-1.0, 0.0), range: r, ..Estimate::point(0.0, 0.0, Source::PnpRange) }
            })
            .collect()
    }

    #[test]
    fn a_point_that_keeps_ahead_of_the_camera_follows_it_and_a_fixed_one_does_not() {
        // a marker at x = 1: the range shrinks as the camera comes closer
        let fixed = driving_views(|cx| cx - 1.0 + 0.05 * (cx * 7.0).sin());
        assert!(follow_ratio(&fixed).unwrap() < 0.2, "{:?}", follow_ratio(&fixed));
        // a floor lane dash read 0.7 m ahead wherever the camera is
        let lane = driving_views(|cx| 0.7 + 0.05 * (cx * 7.0).sin());
        assert!(follow_ratio(&lane).unwrap() > 0.8, "{:?}", follow_ratio(&lane));
        // the camera hardly moved: no verdict
        let still: Vec<Estimate> = driving_views(|_| 0.7).into_iter().take(2).collect();
        assert!(follow_ratio(&still).is_none());
    }

    #[test]
    fn a_marker_off_the_wall_line_does_not_follow_though_its_hits_do() {
        // marker at (2, 0), a wall 0.5 m beside its line of sight at y = 0.5: driving by at y = -0.5 the rays pass
        // the marker and graze the wall, the hits slide with the camera; the bearings (10-34 deg) cross at the marker
        let v: Vec<Estimate> = (0..10)
            .map(|k| {
                let c = (-1.0 + 0.25 * k as f64, -0.5);
                let (dx, dy) = (2.0 - c.0, 0.0 - c.1);
                let n = dx.hypot(dy);
                let dir = (dx / n, dy / n);
                let s = (0.5 - c.1) / dir.1;
                Estimate { x: c.0 + s * dir.0, y: c.1 + s * dir.1, dir, range: s, ..Estimate::point(0.0, 0.0, Source::Raycast) }
            })
            .collect();
        assert!(follow_ratio(&v).is_some_and(|r| r >= 0.5), "{:?}", follow_ratio(&v));
        assert!(bearings_fix_a_point(&v, 0.2));
        // the lane dash: parallel bearings fix nothing, it still follows
        let lane = driving_views(|cx| 0.7 + 0.05 * (cx * 7.0).sin());
        assert!(!bearings_fix_a_point(&lane, 0.2));
    }

    use tb4_core::grid::{Grid, GridMeta};

    fn wall_map() -> Grid {
        let meta = GridMeta { width: 140, height: 140, resolution: 0.05, origin_x: -3.0, origin_y: -3.0 };
        let mut g = Grid::filled(meta, 0);
        for cy in 0..140 {
            let c = g.world_to_cell(3.01, -3.0 + cy as f64 * 0.05 + 0.01).unwrap();
            g.set(c, 100);
        }
        g
    }

    fn obs(pnp_range: f64) -> Observation {
        Observation { quality: 1.0, id: 7, camera: (0.0, 0.0, 0.25), bearing: (1.0, 0.0, 0.0), pnp_range, depth_range: 0.0 }
    }

    #[test]
    fn an_id_decoded_only_a_few_times_waits_for_min_detections() {
        let g = wall_map();
        let p = LocateParams::default();
        // a decode of the marker at (3, 0) from (0, y)
        let at = |y: f64| {
            let n = 3f64.hypot(y);
            Observation { camera: (0.0, y, 0.25), bearing: (3.0 / n, -y / n, 0.0), ..obs(n) }
        };
        let run = |min_detections| {
            let mut t = Tracker::new(TrackParams { min_detections, ..TrackParams::default() });
            // 8 views from spots 0.3 m apart, one decode each
            for k in 0..8 {
                t.observe(Some(&g), &at(-1.2 + 0.3 * k as f64), &p);
            }
            let before = t.target(7).unwrap().confirmed;
            // the same marker decoded in a burst from the last spot: no new views, only detections
            for _ in 0..12 {
                t.observe(Some(&g), &at(0.9), &p);
            }
            (before, t.target(7).unwrap().confirmed)
        };
        assert_eq!(run(0), (true, true));
        assert_eq!(run(20), (false, true));
    }

    #[test]
    fn a_view_before_its_wall_was_mapped_counts_once_the_map_has_it() {
        let wall = wall_map();
        let empty = Grid::filled(wall.meta.clone(), 0);
        let p = LocateParams::default();
        let mut t = Tracker::new(TrackParams { retry_unmapped: 30, ..TrackParams::default() });
        // views from spots 0.3 m apart (min_view_move), the wall not in the map yet: nothing placed on it
        for k in 0..6 {
            let o = Observation { camera: (0.0, -0.5 + 0.3 * k as f64, 0.25), ..obs(3.0) };
            assert!(t.observe(Some(&empty), &o, &p).is_none_or(|e| e.source == Source::PnpRange));
        }
        assert_eq!(t.sources(7)[0], 0);
        // the wall comes into the map: the kept views go on it, once
        assert_eq!(t.retry(Some(&wall), &p), 6);
        assert_eq!(t.sources(7)[0], 6);
        assert_eq!(t.retry(Some(&wall), &p), 0);
        // off: nothing kept
        let mut off = Tracker::new(TrackParams::default());
        off.observe(Some(&empty), &obs(3.0), &p);
        assert_eq!(off.retry(Some(&wall), &p), 0);
    }

    #[test]
    fn raycast_ignores_marker_size() {
        let g = wall_map();
        let p = LocateParams::default();
        let e = locate(Some(&g), &obs(2.0), &p).unwrap();
        assert_eq!(e.source, Source::Raycast);
        assert!((e.x - 3.0).abs() < 1e-9 && e.y.abs() < 1e-9);
    }

    #[test]
    fn gate_rejects_inconsistent_hit() {
        let g = wall_map();
        let p = LocateParams { range_ratio_gate: 1.2, allow_pnp_fallback: false, ..Default::default() };
        assert!(locate(Some(&g), &obs(1.0), &p).is_none());
    }

    #[test]
    fn pnp_fallback_without_map() {
        let p = LocateParams::default();
        let o = Observation { quality: 1.0, bearing: (0.6, 0.0, 0.8 - 1e-9), ..obs(2.0) };
        let e = locate(None, &o, &p).unwrap();
        assert_eq!(e.source, Source::PnpRange);
        assert!((e.x - 1.2).abs() < 1e-6);
        let steep = Observation { quality: 1.0, bearing: (0.0, 0.0, 1.0), ..obs(2.0) };
        assert!(locate(None, &steep, &p).is_none());
    }

    #[test]
    fn tracker_confirms_consistent_views_and_rejects_outliers() {
        // all views share one bearing here: the spread rule has its own test
        let mut t = Tracker::new(TrackParams { min_views: 3, min_triangulation_spread: 0.0, ..Default::default() });
        let e = |x, y| Estimate::point(x, y, Source::Raycast);
        t.add(1, &e(1.0, 1.0));
        t.add(1, &e(1.02, 0.98));
        assert!(!t.target(1).unwrap().confirmed);
        t.add(1, &e(5.0, 5.0));
        t.add(1, &e(0.99, 1.01));
        let tg = t.target(1).unwrap();
        assert!(tg.confirmed, "{tg:?}");
        assert!((tg.x - 1.01).abs() < 0.02 && (tg.y - 1.005).abs() < 0.02);
        for i in 0..10 {
            t.add(2, &e(i as f64, 0.0));
        }
        assert!(!t.target(2).unwrap().confirmed);
        assert_eq!(t.confirmed().len(), 1);
        assert_eq!(to_csv(&t.confirmed()), "id,x,y\n1,1.003,0.997\n");
    }

    /// view of a marker at `m` from camera `c`, placed at `m + err` along the ray (wrong range)
    fn view_at(c: (f64, f64), m: (f64, f64), err: f64, source: Source) -> Estimate {
        let (dx, dy) = (m.0 - c.0, m.1 - c.1);
        let r = dx.hypot(dy);
        let u = (dx / r, dy / r);
        Estimate { quality: 1.0, x: m.0 + u.0 * err, y: m.1 + u.1 * err, source, dir: u, sigma_along: 0.05, sigma_across: 0.02, anchor: None, range: 0.0, pnp: 0.0 }
    }

    #[test]
    fn triangulation_finds_the_marker_from_bearings_alone() {
        let m = (3.0, 1.0);
        // ranges wrong by up to 0.8 m, bearings right
        let v: Vec<_> = [((0.0, 0.0), 0.5), ((0.0, 2.0), -0.8), ((1.0, -1.0), 0.3)]
            .iter()
            .map(|&(c, e)| view_at(c, m, e, Source::PnpRange))
            .collect();
        let t = triangulate(&v).unwrap();
        assert!((t.x - m.0).abs() < 1e-9 && (t.y - m.1).abs() < 1e-9, "{t:?}");
        assert!(t.spread > 0.8, "views from 3 sides");
        // all from one spot: no intersection
        let same: Vec<_> = (0..3).map(|k| view_at((0.0, 0.0), m, 0.1 * k as f64, Source::PnpRange)).collect();
        assert!(triangulate(&same).is_none());
    }

    #[test]
    fn ray_agreement_refines_a_confirmed_marker_and_drops_off_bearing_views() {
        let m = (3.0, 1.0);
        let spots = [((0.0, 0.0), 0.3), ((0.0, 2.0), -0.3), ((1.0, -1.0), 0.2), ((-0.5, 1.5), -0.1), ((0.5, -0.5), 0.1), ((-0.2, 0.8), 0.2)];
        let mut t = Tracker::new(TrackParams { pnp_only_spread: 0.35, ray_agree_m: 0.1, ..TrackParams::default() });
        for (c, e) in spots {
            t.add(7, &view_at(c, m, e, Source::PnpRange));
        }
        // a view whose bearing misses the marker by about 0.6 m (a reflection off another surface)
        t.add(7, &Estimate::point(3.0, 1.6, Source::PnpRange));
        let tg = t.target(7).unwrap();
        assert!(tg.confirmed);
        // the refined position uses only the bearings that pass through the marker, so it is closer to it
        let refined = (tg.x - m.0).hypot(tg.y - m.1);
        let mut plain = Tracker::new(TrackParams { pnp_only_spread: 0.35, ..TrackParams::default() });
        for (c, e) in spots {
            plain.add(7, &view_at(c, m, e, Source::PnpRange));
        }
        plain.add(7, &Estimate::point(3.0, 1.6, Source::PnpRange));
        let unrefined = (plain.target(7).unwrap().x - m.0).hypot(plain.target(7).unwrap().y - m.1);
        assert!(refined <= unrefined + 1e-9, "refined {refined:.3} vs unrefined {unrefined:.3}");
    }

    #[test]
    fn bearings_from_opposite_sides_have_no_spread() {
        let m = (3.0, 1.0);
        // two views on the same line from opposite sides (no point of intersection alone), plus one at 90 deg
        let v = [
            view_at((0.0, 0.0), m, 0.0, Source::PnpRange),
            view_at((6.0, 2.0), m, 0.0, Source::PnpRange),
            view_at((3.0, -3.0), m, 0.0, Source::PnpRange),
        ];
        let t = triangulate(&v).unwrap();
        // the opposite pair is one line, so the spread is set by the 90 deg view, not by the pair's pi
        assert!(t.spread <= std::f64::consts::FRAC_PI_2 + 0.01, "spread {:.3} rad", t.spread);
    }

    #[test]
    fn robust_intersection_refuses_to_hide_most_views() {
        let m = (3.0, 1.0);
        // five views agree, three are wrong: dropping the three leaves a subset that is too small
        let mut v: Vec<Estimate> = [((0.0, 0.0), 0.3), ((0.0, 2.0), -0.3), ((1.0, -1.0), 0.2), ((-0.5, 1.5), -0.1), ((0.5, -0.5), 0.1)]
            .iter()
            .map(|&(c, e)| view_at(c, m, e, Source::PnpRange))
            .collect();
        for k in 0..3 {
            v.push(Estimate::point(3.0 + 0.8 * k as f64, 3.9, Source::PnpRange));
        }
        assert!(triangulate_robust(&v, 0.1).is_none(), "keeping only 5 of 8 views must not count as a fit");
    }

    #[test]
    fn an_id_read_in_two_places_is_judged_on_the_larger_group() {
        // 8 views of the real marker at (2, 0), 4 decodes of the same id 3 m away (run 202144: 1023 in 28 places)
        let mut v: Vec<Estimate> = (0..8).map(|i| Estimate::point(2.0 + 0.02 * i as f64, 0.01 * i as f64, Source::Raycast)).collect();
        v.extend((0..4).map(|i| Estimate::point(5.0, 0.05 * i as f64, Source::PnpRange)));
        let d = dominant(&v, 0.5);
        assert_eq!(d.len(), 8);
        assert!(d.iter().all(|e| e.x < 3.0));
        // off: everything is judged together, and the far decodes pull the fused spot away
        let mut t = Tracker::new(TrackParams { min_views: 3, min_triangulation_spread: 0.0, ..Default::default() });
        for e in &v {
            t.add(1023, e);
        }
        let all = t.target(1023).unwrap();
        t.params.cluster_radius = 0.5;
        let one = t.target(1023).unwrap();
        // the rules count the group's views only (the fuser's reweighting alone does not drop them from the counts)
        assert_eq!((all.views, one.views), (12, 8));
        assert_eq!(t.pending(1023).iter().filter(|r| r.starts_with("wall")).count(), 0, "{:?}", t.pending(1023));
    }

    #[test]
    fn confirmation_latches_after_a_bad_view() {
        let m = (3.0, 1.0);
        let spots = [((0.0, 0.0), 0.3), ((0.0, 2.0), -0.3), ((1.0, -1.0), 0.2), ((-0.5, 1.5), -0.1), ((0.5, -0.5), 0.1)];
        let mut t = Tracker::new(TrackParams { pnp_only_spread: 0.35, ..TrackParams::default() });
        for (c, e) in spots {
            t.add(7, &view_at(c, m, e, Source::PnpRange));
        }
        assert!(t.target(7).unwrap().confirmed);
        // a bad view from one spot, far off: the rules now fail, but the confirmation stays
        t.add(7, &view_at((0.0, 0.0), (3.0, 4.0), 1.5, Source::PnpRange));
        assert!(t.target(7).unwrap().confirmed, "confirmed marker must not fall back to a candidate");
    }

    #[test]
    fn camera_only_confirms_from_wide_bearings_without_a_wall() {
        let m = (3.0, 1.0);
        // five camera spots spread around the marker, ranges wrong by up to 0.3 m, no lidar wall hit
        let spots = [((0.0, 0.0), 0.3), ((0.0, 2.0), -0.3), ((1.0, -1.0), 0.2), ((-0.5, 1.5), -0.1), ((0.5, -0.5), 0.1)];
        let views: Vec<_> = spots.iter().map(|&(c, e)| view_at(c, m, e, Source::PnpRange)).collect();
        let mut plain = Tracker::new(TrackParams::default());
        let mut cam = Tracker::new(TrackParams { pnp_only_spread: 0.35, ..TrackParams::default() });
        for e in &views {
            plain.add(7, e);
            cam.add(7, e);
        }
        assert!(!plain.target(7).unwrap().confirmed, "off by default: no wall views");
        assert!(cam.target(7).unwrap().confirmed, "wide bearings confirm when enabled");
        // the same views from one bearing: no triangulation, no confirmation
        let mut one = Tracker::new(TrackParams { pnp_only_spread: 0.35, ..TrackParams::default() });
        for k in 0..5 {
            one.add(7, &view_at((0.0, 0.0), m, 0.02 * k as f64, Source::PnpRange));
        }
        assert!(!one.target(7).unwrap().confirmed, "one bearing never confirms");
    }

    #[test]
    fn rays_landing_behind_the_pattern_fail_the_triangulation_check() {
        // a label at (2, 0); every "wall hit" lands on a wall 1 m behind it, along each ray
        let label: (f64, f64) = (2.0, 0.0);
        let mut t = Tracker::new(TrackParams { min_views: 3, min_wall_views: 3, max_spread: 1.0, max_consistency: 100.0, ..Default::default() });
        for c in [(0.0, -1.0), (0.0, -0.5), (0.0, 0.0), (0.0, 0.5), (0.0, 1.0)] {
            let r = (label.0 - c.0).hypot(label.1 - c.1);
            t.add(1, &view_at(c, label, 1.0 * r / 2.0, Source::Raycast));
        }
        assert!(!t.target(1).unwrap().confirmed, "{:?} vs {:?}", t.target(1), triangulate(t.estimates(1)));
        // the same views placed on the marker itself pass
        let mut t = Tracker::new(TrackParams { min_views: 3, min_wall_views: 3, min_triangulation_spread: 0.0, ..Default::default() });
        for c in [(0.0, -1.0), (0.0, -0.5), (0.0, 0.0), (0.0, 0.5), (0.0, 1.0)] {
            t.add(2, &view_at(c, label, 0.0, Source::Raycast));
        }
        assert!(t.target(2).unwrap().confirmed);
    }

    #[test]
    fn strict_ids_need_a_learned_marker_size() {
        let m = (2.4, -1.3);
        let views = |t: &mut Tracker, id: i64| {
            for k in 0..8 {
                t.add(id, &view_at((0.0, -1.0 + 0.3 * k as f64), m, 0.0, Source::Raycast));
            }
        };
        let mut t = Tracker::new(TrackParams { strict_ids: vec![1023], ..Default::default() });
        views(&mut t, 1023);
        views(&mut t, 7);
        assert!(!t.target(1023).unwrap().confirmed, "stripe id without a learned size");
        assert!(t.target(7).unwrap().confirmed, "same views, ordinary id");
    }

    #[test]
    fn a_strict_id_read_mostly_in_one_place_confirms_under_the_share_check() {
        // run 202144: a real 1023 on something the lidar does not see (camera-only views from many spots),
        // while 1023 also decodes off labels elsewhere
        let m = (2.0, -1.5);
        let alt = |k: usize| 0.02 * if k % 2 == 0 { 1.0 } else { -1.0 };
        let real = |t: &mut Tracker, n: usize| {
            for k in 0..n {
                let a = -0.6 + 1.2 * k as f64 / n as f64;
                t.add(1023, &view_at((m.0 - 1.5 * a.cos(), m.1 - 1.5 * a.sin()), m, alt(k), Source::PnpRange));
            }
        };
        let elsewhere = |t: &mut Tracker, places: usize| {
            for i in 0..places {
                let p = (8.0 + 1.5 * i as f64, 4.0 + (i % 3) as f64 * 2.0);
                for k in 0..4 {
                    t.add(1023, &view_at((p.0 - 1.0, p.1 - 0.3 * k as f64), p, 0.0, Source::PnpRange));
                }
            }
        };
        let p = TrackParams {
            strict_ids: vec![1023],
            pnp_only_spread: 0.35,
            cluster_radius: 0.5,
            min_cluster_share: 0.25,
            strict_min_views: 15,
            ..Default::default()
        };
        // 16 views at the marker, 12 decodes in 3 other places: share 0.57
        let mut t = Tracker::new(p.clone());
        elsewhere(&mut t, 3);
        real(&mut t, 16);
        assert!(t.cluster_share(1023) > 0.5);
        assert!(t.target(1023).unwrap().confirmed, "{:?}", t.pending(1023));
        // without the share check a strict id never confirms
        let mut off = Tracker::new(TrackParams { min_cluster_share: 0.0, ..p.clone() });
        elsewhere(&mut off, 3);
        real(&mut off, 16);
        assert!(!off.target(1023).unwrap().confirmed);
        assert!(off.pending(1023).contains(&"strict id".to_owned()), "{:?}", off.pending(1023));
        // decoded all over (16 of 76 views here): not a marker
        let mut spread = Tracker::new(p.clone());
        elsewhere(&mut spread, 15);
        real(&mut spread, 16);
        assert!(!spread.target(1023).unwrap().confirmed);
        assert!(spread.pending(1023).iter().any(|r| r.starts_with("cluster share")), "{:?}", spread.pending(1023));
        // too few views for a barcode-like id yet; an ordinary id confirms on the same views
        let mut few = Tracker::new(p.clone());
        real(&mut few, 10);
        assert!(!few.target(1023).unwrap().confirmed);
        assert!(few.pending(1023).contains(&"views 10/15".to_owned()), "{:?}", few.pending(1023));
        let mut ordinary = Tracker::new(p);
        for k in 0..10 {
            let a = -0.6 + 1.2 * k as f64 / 10.0;
            ordinary.add(7, &view_at((m.0 - 1.5 * a.cos(), m.1 - 1.5 * a.sin()), m, alt(k), Source::PnpRange));
        }
        assert!(ordinary.target(7).unwrap().confirmed, "{:?}", ordinary.pending(7));
    }

    #[test]
    fn a_camera_only_marker_confirms_where_its_pnp_ranges_meet() {
        // marker on a low box at (1.5, 0), 1.5 m in front of the wall at x = 3 that the lidar sees: every map ray
        // runs on to the wall, the pnp range (marker size) is right
        let g = wall_map();
        let lp = LocateParams { range_ratio_gate: 1.5, ..LocateParams::default() };
        let run = |pnp_agree_m: f64| {
            let mut t = Tracker::new(TrackParams { pnp_agree_m, ..TrackParams::default() });
            for k in 0..8 {
                let cam = (0.0, -1.2 + 0.3 * k as f64);
                let (dx, dy): (f64, f64) = (1.5 - cam.0, 0.0 - cam.1);
                let r = dx.hypot(dy);
                let o = Observation { quality: 1.0, id: 7, camera: (cam.0, cam.1, 0.25), bearing: (dx / r, dy / r, 0.0), pnp_range: r, depth_range: 0.0 };
                t.observe(Some(&g), &o, &lp);
            }
            t.target(7).unwrap()
        };
        let off = run(0.0);
        assert!(!off.confirmed, "{off:?}");
        let on = run(0.3);
        assert!(on.confirmed && (on.x - 1.5).hypot(on.y) < 0.1, "{on:?}");
    }

    /// views of a marker at (1.5, 0) in front of the lidar wall at x = 3 (`wall_map`), from x = 0 along y; the
    /// pnp range is `pnp_scale` x the true one (a marker printed at another size), the depth range the true one
    fn box_marker_views(t: &mut Tracker, g: &Grid, lp: &LocateParams, pnp_scale: f64, depth: bool) -> Vec<Estimate> {
        (0..8)
            .filter_map(|k| {
                let cam = (0.0, -1.2 + 0.3 * k as f64);
                let (dx, dy): (f64, f64) = (1.5 - cam.0, 0.0 - cam.1);
                let r = dx.hypot(dy);
                let o = Observation { quality: 1.0, id: 7, camera: (cam.0, cam.1, 0.25), bearing: (dx / r, dy / r, 0.0),
                    pnp_range: r * pnp_scale, depth_range: if depth { r } else { 0.0 } };
                t.observe(Some(g), &o, lp)
            })
            .collect()
    }

    #[test]
    fn depth_on_the_face_places_a_marker_the_lidar_looks_past() {
        // low box (or glass): every lidar ray runs on to the wall behind. The depth range drops that hit and places
        // the view on the face; without depth the hit is the only range there is
        let g = wall_map();
        let lp = LocateParams { range_ratio_gate: 1.5, ..LocateParams::default() };
        let mut with = Tracker::new(TrackParams { depth_agree: 0.15, ..TrackParams::default() });
        let v = box_marker_views(&mut with, &g, &lp, 1.0, true);
        assert_eq!(v.len(), 8);
        assert!(v.iter().all(|e| e.source == Source::Depth && (e.x - 1.5).hypot(e.y) < 0.02), "{v:?}");
        assert_eq!(with.sources(7), [0, 0, 0, 8]);
        // the depth taught the marker's size: views without depth later use the scaled pnp range
        assert!(with.scale(7).is_some_and(|k| (k - 1.0).abs() < 1e-6), "{:?}", with.scale(7));
        // depth off (depth_agree 0): the same views carry no depth range and the tracker works as before
        let mut off = Tracker::new(TrackParams::default());
        let v = box_marker_views(&mut off, &g, &lp, 1.0, true);
        assert!(v.iter().all(|e| e.source != Source::Depth), "{v:?}");
    }

    #[test]
    fn depth_learns_the_size_of_a_marker_printed_bigger() {
        // printed at twice the configured size: pnp says half the range, outside the 1.5 ratio gate of a lidar hit;
        // depth still measures the face and its ratio to pnp is the marker's scale (2)
        let g = wall_map();
        let lp = LocateParams { range_ratio_gate: 1.5, ..LocateParams::default() };
        let mut t = Tracker::new(TrackParams { depth_agree: 0.15, ..TrackParams::default() });
        let v = box_marker_views(&mut t, &g, &lp, 0.5, true);
        assert!(v.iter().all(|e| (e.x - 1.5).hypot(e.y) < 0.02), "{v:?}");
        assert!(t.scale(7).is_some_and(|k| (k - 2.0).abs() < 1e-6), "{:?}", t.scale(7));
    }

    #[test]
    fn a_marker_printed_bigger_learns_its_size_from_wall_hits_that_agree() {
        // marker on the wall at (3, 0), printed 2x: pnp says half the range on every view, so every hit is outside
        // the 1.5 gate. Off, it never gets a wall view; with scale_learn_gate the steady ratio is its size
        let g = wall_map();
        let run = |gate: f64| {
            let lp = LocateParams { range_ratio_gate: 1.5, ..LocateParams::default() };
            let mut t = Tracker::new(TrackParams { scale_learn_gate: gate, ..TrackParams::default() });
            let mut rays = 0;
            for k in 0..8 {
                let cam = (0.0, -1.2 + 0.3 * k as f64);
                let (dx, dy): (f64, f64) = (3.0 - cam.0, 0.0 - cam.1);
                let r = dx.hypot(dy);
                let o = Observation { quality: 1.0, id: 7, camera: (cam.0, cam.1, 0.25), bearing: (dx / r, dy / r, 0.0),
                    pnp_range: 0.5 * r, depth_range: 0.0 };
                if t.observe(Some(&g), &o, &lp).is_some_and(|e| e.source == Source::Raycast) {
                    rays += 1;
                }
            }
            (rays, t.scale(7))
        };
        assert_eq!(run(0.0), (0, None));
        let (rays, k) = run(3.0);
        assert!(rays >= 4 && k.is_some_and(|k| (k - 2.0).abs() < 0.05), "{rays} {k:?}");
    }

    #[test]
    fn a_lidar_hit_the_depth_agrees_with_stays_a_wall_view() {
        // marker on the wall itself at (3, 0): lidar and depth meet on the face, so the view still counts for
        // the lidar-backed confirmation
        let g = wall_map();
        let lp = LocateParams { range_ratio_gate: 1.5, ..LocateParams::default() };
        let mut t = Tracker::new(TrackParams { depth_agree: 0.15, ..TrackParams::default() });
        let mut rays = 0;
        for k in 0..8 {
            let cam = (0.0, -1.2 + 0.3 * k as f64);
            let (dx, dy): (f64, f64) = (3.0 - cam.0, 0.0 - cam.1);
            let r = dx.hypot(dy);
            let o = Observation { quality: 1.0, id: 7, camera: (cam.0, cam.1, 0.25), bearing: (dx / r, dy / r, 0.0),
                pnp_range: r, depth_range: r };
            if t.observe(Some(&g), &o, &lp).is_some_and(|e| e.source == Source::Raycast) {
                rays += 1;
            }
        }
        assert_eq!(rays, 8, "{:?}", t.sources(7));
    }

    #[test]
    fn views_from_a_drive_straight_at_the_marker_never_fuse_onto_the_path() {
        // marker at (3.7, 0); the camera drives from x 1.3 to 2.3 straight at it, pnp right to 5 %, bearings off by up to
        // 3 deg (real run 191412, 920: fused at 2.3, on the robot's path)
        let mut v = Vec::new();
        for k in 0..12 {
            let cx = 1.3 + k as f64 / 11.0;
            let off: f64 = [0.05, -0.04, 0.03, -0.05, 0.02, -0.03][k % 6];
            let (s, c) = off.sin_cos();
            let r = (3.7 - cx) * [1.05, 0.96, 1.02, 0.97][k % 4];
            v.push(Estimate { quality: 1.0, x: cx + r * c, y: r * s, source: Source::PnpRange, dir: (c, s), sigma_along: 0.5 * r,
                sigma_across: 0.012 * r, anchor: None, range: r, pnp: r, });
        }
        assert!(!crossable(&v));
        let f = fuse(&v);
        assert!((f.x - 3.7).abs() < 0.3 && f.y.abs() < 0.2, "{f:?}");
        // the same views with the cameras 1 m apart across the line of sight do cross
        let side: Vec<Estimate> = v.iter().enumerate().map(|(k, e)| {
            let cy = -0.5 + k as f64 / 11.0;
            let (dx, dy): (f64, f64) = (3.7 - 1.8, -cy);
            let r = dx.hypot(dy);
            Estimate { x: 1.8 + r * dx / r, y: cy + r * dy / r, dir: (dx / r, dy / r), range: r, pnp: r, ..*e }
        }).collect();
        assert!(crossable(&side));
    }

    #[test]
    fn views_from_one_spot_never_fuse_onto_the_camera() {
        // two pnp views 0.5 m out from one camera, bearings 9 degrees apart (replay 192924, id 175): the rays
        // cross at the camera, where the fused point used to land
        let view = |deg: f64| {
            let (s, c) = deg.to_radians().sin_cos();
            Estimate { quality: 1.0, x: 0.5 * c, y: 0.5 * s, source: Source::PnpRange, dir: (c, s), sigma_along: 0.25,
                sigma_across: 0.006, anchor: None, range: 0.5, pnp: 0.0 }
        };
        let f = fuse(&[view(-13.0), view(-4.0)]);
        assert!((f.x.hypot(f.y) - 0.5).abs() < 0.05, "fused at ({:.2}, {:.2})", f.x, f.y);
        // from two places 1 m apart the same rays do cross, at the marker
        let at = |cam: (f64, f64)| {
            let (dx, dy) = (2.0 - cam.0, 0.0 - cam.1);
            let r = dx.hypot(dy);
            Estimate { quality: 1.0, x: cam.0 + dx / r * 1.5, y: cam.1 + dy / r * 1.5, source: Source::PnpRange,
                dir: (dx / r, dy / r), sigma_along: 0.7, sigma_across: 0.01, anchor: None, range: 1.5, pnp: 0.0 }
        };
        let f = fuse(&[at((0.0, 0.5)), at((0.0, -0.5))]);
        assert!((f.x - 2.0).hypot(f.y) < 0.05, "crossed at ({:.2}, {:.2})", f.x, f.y);
    }

    #[test]
    fn views_follow_their_keyframe_when_a_loop_closure_moves_it() {
        let g = wall_map();
        let kf = |x: f64, y: f64, yaw: f64| tb4_core::Pose2 { x, y, yaw };
        let mut t = Tracker::new(TrackParams::default());
        t.set_keyframes(&[kf(-2.0, 0.0, 0.0), kf(0.0, 0.0, 0.0)]);
        let e = t.observe(Some(&g), &obs(3.0), &LocateParams::default()).unwrap();
        assert_eq!(e.anchor, Some(1));
        let before = t.estimates(7)[0];
        // the graph turns keyframe 1 by 0.1 rad and shifts it 0.2 m; keyframe 0 stays
        let moved = t.set_keyframes(&[kf(-2.0, 0.0, 0.0), kf(0.2, 0.0, 0.1), kf(1.0, 0.0, 0.0)]);
        assert_eq!(moved, 1);
        let after = t.estimates(7)[0];
        let (s, c) = 0.1f64.sin_cos();
        assert!((after.x - (0.2 + c * before.x)).abs() < 1e-9 && (after.y - s * before.x).abs() < 1e-9, "{after:?}");
        assert!((after.dir.1 - s).abs() < 1e-9);
        // unchanged poses move nothing; a shorter list (SLAM restarted) drops the anchors
        assert_eq!(t.set_keyframes(&[kf(-2.0, 0.0, 0.0), kf(0.2, 0.0, 0.1), kf(1.0, 0.0, 0.0)]), 0);
        t.set_keyframes(&[kf(5.0, 5.0, 0.0)]);
        assert_eq!(t.estimates(7)[0].anchor, None);
    }

    #[test]
    fn confidence_from_detection_quality_decides_a_barcode_id() {
        // a 1023 printed on a box (lidar does not see it: camera-only views) and 1023 decodes off wall slats
        let m = (2.0, -1.5);
        let p = TrackParams {
            strict_ids: vec![1023],
            pnp_only_spread: 0.35,
            cluster_radius: 0.5,
            min_cluster_share: 0.25,
            strict_min_views: 15,
            min_view_quality: 0.2,
            min_confidence: 0.9,
            ..Default::default()
        };
        let views = |t: &mut Tracker, n: usize, q: f64| {
            for k in 0..n {
                let a = -0.6 + 1.2 * k as f64 / n as f64;
                let mut e = view_at((m.0 - 1.5 * a.cos(), m.1 - 1.5 * a.sin()), m, 0.02 * if k % 2 == 0 { 1.0 } else { -1.0 }, Source::PnpRange);
                e.quality = q;
                t.add(1023, &e);
            }
        };
        // 8 good views: confident, confirms well before strict_min_views (the share rule is not used)
        let mut t = Tracker::new(p.clone());
        views(&mut t, 8, 0.95);
        assert!(t.confidence(1023) > 0.99, "{}", t.confidence(1023));
        assert!(t.target(1023).unwrap().confirmed, "{:?}", t.pending(1023));
        // same geometry, middling quality (0.5: no evidence either way): stays at 50 %, not confirmed
        let mut mid = Tracker::new(p.clone());
        views(&mut mid, 8, 0.5);
        assert!((mid.confidence(1023) - 0.5).abs() < 1e-9);
        assert!(!mid.target(1023).unwrap().confirmed);
        assert!(mid.pending(1023).iter().any(|r| r.starts_with("confidence")), "{:?}", mid.pending(1023));
        // a false 1023 (quality 0.05): observe drops it before it becomes a view
        let mut low = Tracker::new(p.clone());
        let o = Observation { quality: 0.05, id: 1023, camera: (0.0, 0.0, 0.25), bearing: (1.0, 0.0, 0.0), pnp_range: 1.5, depth_range: 0.0 };
        assert!(low.observe(None, &o, &LocateParams::default()).is_none());
        assert_eq!((low.low_quality(1023), low.estimates(1023).len()), (1, 0));
        // unknown quality (older detector): no evidence, the share rule decides as before
        let mut unknown = Tracker::new(p);
        views(&mut unknown, 16, f64::NAN);
        assert!(unknown.confidence(1023).is_nan());
        assert!(unknown.target(1023).unwrap().confirmed, "{:?}", unknown.pending(1023));
    }

    #[test]
    fn mapper_yaml_gives_the_node_params() {
        let yaml = "slam:
  ros__parameters:
    min_views: 9
marker_mapper:
  ros__parameters:
    min_views: 6   # c
    strict_ids: []
    cluster_radius: 0.5
    min_cluster_share: 0.25
    tri_position: true
explorer:
  ros__parameters:
    max_spread: 9.0
";
        let p = TrackParams::from_mapper_yaml(yaml, |d, f| if d == "ARUCO_ORIGINAL" && f == 1 { vec![0, 1023] } else { vec![] });
        assert_eq!((p.min_views, p.cluster_radius, p.min_cluster_share, p.tri_position), (6, 0.5, 0.25, true));
        assert_eq!(p.strict_ids, vec![0, 1023]);
        assert_eq!(p.max_spread, 0.08, "other sections ignored, node default kept");
    }

    #[test]
    fn strict_id_on_a_wall_never_confirms() {
        // a real id 0 printed on the wall at x = 3, seen while the robot drives past
        let g = wall_map();
        let mut t = Tracker::new(TrackParams { strict_ids: vec![0], ..Default::default() });
        let p = LocateParams::default();
        let m = (3.0, 0.45);
        for cy in [-1.0, -0.6, -0.2, 0.2, 0.6, 1.0, 1.4] {
            let (dx, dy): (f64, f64) = (m.0, m.1 - cy);
            let r = dx.hypot(dy);
            // marker is 2x the configured size: pnp says half the range, consistently
            t.observe(Some(&g), &Observation { quality: 1.0, id: 0, camera: (0.0, cy, 0.25), bearing: (dx / r, dy / r, 0.0), pnp_range: r * 0.5, depth_range: 0.0 }, &p);
        }
        assert!(t.scale(0).is_some(), "size learned from clean wall hits");
        let tg = t.target(0).unwrap();
        assert!(!tg.confirmed, "barcode-like id never confirms: {tg:?}");
    }

    #[test]
    fn views_from_one_spot_never_confirm() {
        let m = (2.4, -1.3);
        let mut t = Tracker::new(TrackParams::default());
        // 7 perfect wall-backed views, robot nearly still (bearings within a few degrees)
        for k in 0..7 {
            t.add(1, &view_at((0.0, 0.02 * k as f64), m, 0.0, Source::Raycast));
        }
        assert!(!t.target(1).unwrap().confirmed, "{:?}", triangulate(t.estimates(1)));
        // the robot drives on 1 m: bearings now spread, same marker confirms
        for k in 0..4 {
            t.add(1, &view_at((0.25 * k as f64, 0.6), m, 0.0, Source::Raycast));
        }
        assert!(t.target(1).unwrap().confirmed);
    }

    #[test]
    fn a_marker_on_glass_is_confirmed_where_the_bearings_cross() {
        // lidar hits 1.1 m behind the marker (rays through the glass), bearings from 70 deg apart cross at it
        let m = (3.0, 1.0);
        let p = TrackParams { pnp_only_spread: 0.35, glass_max_resid: 0.2, ..Default::default() };
        let mut t = Tracker::new(p.clone());
        for k in 0..12 {
            let c = (0.0, -1.5 + 0.35 * k as f64);
            t.add(9, &view_at(c, m, 1.1, Source::Raycast));
        }
        let tg = t.target(9).unwrap();
        assert!(tg.confirmed, "{tg:?}");
        assert!((tg.x - m.0).hypot(tg.y - m.1) < 0.1, "{tg:?}");
        // off by default; and never for a strict (barcode) id
        let mut off = Tracker::new(TrackParams { glass_max_resid: 0.0, ..p.clone() });
        let mut strict = Tracker::new(TrackParams { strict_ids: vec![9], ..p });
        for k in 0..12 {
            let c = (0.0, -1.5 + 0.35 * k as f64);
            off.add(9, &view_at(c, m, 1.1, Source::Raycast));
            strict.add(9, &view_at(c, m, 1.1, Source::Raycast));
        }
        assert!(!off.target(9).unwrap().confirmed || (off.target(9).unwrap().x - m.0).abs() > 0.5);
        assert!(!strict.target(9).unwrap().confirmed);
    }

    #[test]
    fn pending_names_the_rules_a_candidate_still_fails() {
        let m = (2.4, -1.3);
        let mut t = Tracker::new(TrackParams::default());
        assert!(t.pending(1).is_empty(), "unknown id");
        t.add(1, &Estimate::point(2.4, -1.3, Source::PnpRange));
        let p = t.pending(1);
        assert!(p.iter().any(|r| r.starts_with("views 1/")), "{p:?}");
        assert!(p.iter().any(|r| r.starts_with("wall 0/")), "{p:?}");
        // wall-backed views from one spot: only the angle is missing
        let mut t = Tracker::new(TrackParams::default());
        for k in 0..7 {
            t.add(1, &view_at((0.0, 0.02 * k as f64), m, 0.0, Source::Raycast));
        }
        let p = t.pending(1);
        assert!(p.iter().any(|r| r.starts_with("angle ")), "{p:?}");
        assert!(!p.iter().any(|r| r.starts_with("views") || r.starts_with("wall")), "{p:?}");
        for k in 0..4 {
            t.add(1, &view_at((0.25 * k as f64, 0.6), m, 0.0, Source::Raycast));
        }
        assert!(t.target(1).unwrap().confirmed);
        assert!(t.pending(1).is_empty());
    }

    #[test]
    fn approach_point_stands_in_front_on_the_viewing_side() {
        let mut t = Tracker::new(TrackParams::default());
        let m = (3.0, 1.0);
        for c in [(0.0, 0.5), (0.0, 1.5)] {
            t.add(7, &view_at(c, m, 0.0, Source::Raycast));
        }
        let (x, y, yaw) = t.approach(7, 1.3).unwrap();
        assert!(((x - m.0).hypot(y - m.1) - 1.3).abs() < 0.05);
        assert!(x < m.0, "on the side the robot looked from");
        assert!(yaw.abs() < 0.05, "facing +x toward the marker");
    }

    #[test]
    fn facing_is_the_wall_normal_not_the_view_direction() {
        let g = wall_map();
        let mut t = Tracker::new(TrackParams::default());
        // marker on the wall at x = 3, seen only from the lower left at about 30 deg off its normal
        let m = (3.0, 1.0);
        for c in [(0.4, -0.5), (0.5, -0.4), (0.3, -0.45)] {
            t.add(7, &view_at(c, m, 0.0, Source::Raycast));
        }
        let wall = t.facing(7, Some(&g), 65).unwrap();
        assert!((wall.cos() + 1.0).abs() < 0.02, "faces -x: {wall}");
        // without a map: back along the views
        let views = t.facing(7, None, 65).unwrap();
        assert!((views - (-1.5f64).atan2(-2.6)).abs() < 0.05, "{views}");
    }

    #[test]
    fn facing_of_a_marker_on_a_small_box_is_its_face_normal() {
        // a 0.4 m box on open floor, the marker on its south face, seen only from the south-east (about -37 deg)
        let meta = GridMeta { width: 140, height: 140, resolution: 0.05, origin_x: -3.0, origin_y: -3.0 };
        let mut g = Grid::filled(meta, 0);
        for cy in 0..8 {
            for cx in 0..8 {
                g.set(g.world_to_cell(0.01 + cx as f64 * 0.05, 0.01 + cy as f64 * 0.05).unwrap(), 100);
            }
        }
        let m = (0.2, 0.0);
        let mut t = Tracker::new(TrackParams::default());
        for c in [(1.0, -0.6), (1.1, -0.7), (0.9, -0.65)] {
            t.add(5, &view_at(c, m, 0.0, Source::Raycast));
        }
        let f = t.facing(5, Some(&g), 65).unwrap();
        assert!((f + std::f64::consts::FRAC_PI_2).abs() < 0.1, "faces -y (south): {f:.2}");
    }

    #[test]
    fn hits_inside_the_robot_are_ignored() {
        // occupied cell right in front of the camera (robot footprint / ghost), marker on a wall at 3 m
        let mut g = wall_map();
        let c = g.world_to_cell(0.15, 0.45).unwrap();
        g.set(c, 100);
        let mut t = Tracker::new(TrackParams::default());
        let p = LocateParams::default();
        let o = Observation { quality: 1.0, id: 3, camera: (0.0, 0.45, 0.25), bearing: (1.0, 0.0, 0.0), pnp_range: 3.0, depth_range: 0.0 };
        let e = t.observe(Some(&g), &o, &p).unwrap();
        assert!(e.x > 1.0, "not placed at the robot: {e:?}");
        // a pattern held 0.2 m from the camera gives nothing at all
        let near = Observation { quality: 1.0, id: 4, pnp_range: 0.2, ..o };
        assert!(t.observe(Some(&g), &near, &p).is_none());
    }

    #[test]
    fn confirmation_needs_wall_supported_views() {
        let mut t = Tracker::new(TrackParams { min_views: 3, min_wall_views: 3, min_triangulation_spread: 0.0, ..Default::default() });
        let pnp = |x, y| Estimate::point(x, y, Source::PnpRange);
        let ray = |x, y| Estimate::point(x, y, Source::Raycast);
        // a tight cluster of pnp-only views (pattern with nothing behind it in the scan): never a target
        for k in 0..8 {
            t.add(4, &pnp(2.0 + 0.002 * k as f64, 1.0));
        }
        assert!(!t.target(4).unwrap().confirmed);
        t.add(4, &ray(2.0, 1.0));
        t.add(4, &ray(2.01, 1.0));
        assert!(!t.target(4).unwrap().confirmed, "two wall views are not enough");
        t.add(4, &ray(2.0, 1.01));
        assert!(t.target(4).unwrap().confirmed, "3 of 11 views lidar-backed (27 %)");
        // same count, smaller share: 3 lidar-backed of 15 (20 %) is not enough
        let mut t = Tracker::new(TrackParams { min_views: 3, min_wall_views: 3, min_triangulation_spread: 0.0, ..Default::default() });
        for k in 0..12 {
            t.add(6, &pnp(2.0 + 0.002 * k as f64, 1.0));
        }
        for _ in 0..3 {
            t.add(6, &ray(2.0, 1.0));
        }
        assert!(!t.target(6).unwrap().confirmed, "20 % lidar-backed");
        // the chair label from field run 184838: 3 lidar-backed views out of 39
        let mut t = Tracker::new(TrackParams { min_triangulation_spread: 0.0, ..Default::default() });
        for k in 0..36 {
            t.add(5, &pnp(3.4 + 0.001 * (k % 5) as f64, -2.7));
        }
        for _ in 0..3 {
            t.add(5, &ray(3.4, -2.7));
        }
        assert!(!t.target(5).unwrap().confirmed);
    }

    #[test]
    fn learned_scale_rejects_hits_in_front_of_marker() {
        // wall with marker at x = 3, thin obstacle at x = 1.5 for y in [0.3, 0.6]
        let mut g = wall_map();
        for cy in 0..6 {
            let c = g.world_to_cell(1.51, 0.31 + cy as f64 * 0.05).unwrap();
            g.set(c, 100);
        }
        let mut t = Tracker::new(TrackParams::default());
        let p = LocateParams::default();
        // marker is 2x the configured size: pnp says half the true range
        let view = |cy: f64| {
            let (dx, dy): (f64, f64) = (3.0, 0.45 - cy);
            let r = dx.hypot(dy);
            Observation { quality: 1.0, id: 9, camera: (0.0, cy, 0.25), bearing: (dx / r, dy / r, 0.0), pnp_range: r * 0.5, depth_range: 0.0 }
        };
        for cy in [-1.0, -0.8, -0.6, -0.4, 1.2, 1.4] {
            assert_eq!(t.observe(Some(&g), &view(cy), &p).unwrap().source, Source::Raycast);
        }
        assert!((t.scale(9).unwrap() - 2.0).abs() < 0.05);
        // straight on, the ray hits the obstacle at 1.5 m: rejected, scaled pnp gives 3 m
        let e = t.observe(Some(&g), &view(0.45), &p).unwrap();
        assert_eq!(e.source, Source::ScaledPnp);
        assert!((e.x - 3.0).abs() < 0.05 && (e.y - 0.45).abs() < 0.05, "{e:?}");
        let tg = t.target(9).unwrap();
        assert!((tg.x - 3.0).abs() < 0.06 && (tg.y - 0.45).abs() < 0.06, "{tg:?}");
    }

    #[test]
    fn scaled_pnp_on_open_floor_takes_the_wall_or_is_dropped() {
        let g = wall_map();
        let p = LocateParams::default();
        let mut t = Tracker::new(TrackParams { free_space_clear: 0.3, ..TrackParams::default() });
        // a 10 cm print near the wall teaches scale 1
        let near = |cy: f64| {
            let (dx, dy): (f64, f64) = (0.8, 0.45 - cy);
            let r = dx.hypot(dy);
            Observation { quality: 1.0, id: 9, camera: (2.2, cy, 0.25), bearing: (dx / r, dy / r, 0.0), pnp_range: r, depth_range: 0.0 }
        };
        for cy in [0.0, 0.2, 0.6, 0.9] {
            t.observe(Some(&g), &near(cy), &p);
        }
        assert!((t.scale(9).unwrap() - 1.0).abs() < 0.05);
        // same id three times bigger from 3 m: scaled pnp says 1 m, open floor, the wall hit wins
        let far = Observation { quality: 1.0, id: 9, camera: (0.0, -1.0, 0.25), bearing: (1.0, 0.0, 0.0), pnp_range: 1.0, depth_range: 0.0 };
        let e = t.observe(Some(&g), &far, &p).unwrap();
        assert_eq!(e.source, Source::Raycast);
        assert!((e.x - 3.0).abs() < 0.06, "{e:?}");
        // the wall past max range: no hit, the view is dropped
        let lost = Observation { camera: (-2.5, -2.0, 0.25), ..far };
        assert!(t.observe(Some(&g), &lost, &LocateParams { max_range: 4.0, ..p }).is_none());
        // off: the old scaled pnp spot on the floor
        let mut old = Tracker::new(TrackParams::default());
        for cy in [0.0, 0.2, 0.6, 0.9] {
            old.observe(Some(&g), &near(cy), &p);
        }
        assert_eq!(old.observe(Some(&g), &far, &p).unwrap().source, Source::ScaledPnp);
    }

    #[test]
    fn staring_does_not_add_views() {
        let g = wall_map();
        let mut t = Tracker::new(TrackParams::default());
        let p = LocateParams::default();
        for _ in 0..50 {
            t.observe(Some(&g), &obs(3.0), &p);
        }
        assert_eq!(t.target(7).unwrap().views, 1);
        let moved = Observation { quality: 1.0, camera: (0.0, 0.1, 0.25), ..obs(3.0) };
        assert!(t.observe(Some(&g), &moved, &p).is_some());
        assert_eq!(t.target(7).unwrap().views, 2);
    }

    /// wall along y = 0.3 x + 1.0 drawn into grid like slam does: cell holding surface point is occupied
    fn slanted_wall() -> Grid {
        let meta = GridMeta { width: 160, height: 160, resolution: 0.05, origin_x: -4.0, origin_y: -4.0 };
        let mut g = Grid::filled(meta, 0);
        let mut x = -4.0;
        while x < 4.0 {
            if let Some(c) = g.world_to_cell(x, 0.3 * x + 1.0) {
                g.set(c, 100);
            }
            x += 0.005;
        }
        g
    }

    #[test]
    fn wall_fit_lands_on_surface_not_cell_face() {
        let g = slanted_wall();
        let p = LocateParams::default();
        let (mut raw, mut fit) = (0.0f64, 0.0f64);
        for k in 0..40 {
            let a = 1.2 + k as f64 * 0.02;
            let (dx, dy) = (a.cos(), a.sin());
            let o = (0.013 * k as f64, -0.5);
            // true range: ray meets y = 0.3x + 1
            let t = (1.0 + 0.3 * o.0 - o.1) / (dy - 0.3 * dx);
            let h = g.raycast(o.0, o.1, dx, dy, 5.0, 65).unwrap();
            let (r, cos_inc) = wall_hit(&g, o, (dx, dy), h.range, &p).expect("fit");
            assert!(cos_inc > 0.5);
            raw = raw.max((h.range - t).abs());
            fit = fit.max((r - t).abs());
        }
        assert!(fit < 0.02 && fit < raw * 0.6, "fit {fit} raw {raw}");
    }

    #[test]
    fn wall_fit_works_with_unknown_in_front() {
        // live slam map: cell right in front of a wall hit is never cleared
        let mut g = wall_map();
        for cy in 0..140 {
            g.set(g.world_to_cell(2.96, -3.0 + cy as f64 * 0.05 + 0.01).unwrap(), -1);
        }
        let p = LocateParams::default();
        let (dx, dy) = (3.0f64, 0.7f64);
        let n = dx.hypot(dy);
        let u = (dx / n, dy / n);
        let h = g.raycast(0.0, 0.0, u.0, u.1, 5.0, 65).unwrap();
        let (t, _) = wall_hit(&g, (0.0, 0.0), u, h.range, &p).expect("fit with unknown in front");
        assert!((t * u.0 - 3.025).abs() < 0.01, "{}", t * u.0);
    }

    #[test]
    fn wall_fit_uses_near_face_of_thick_wall() {
        // both faces of a 15 cm partition mapped, x = 3.0 and x = 3.15, inside never seen
        let mut g = wall_map();
        for cy in 0..140 {
            let y = -3.0 + cy as f64 * 0.05 + 0.01;
            g.set(g.world_to_cell(3.16, y).unwrap(), 100);
            g.set(g.world_to_cell(3.06, y).unwrap(), -1);
            g.set(g.world_to_cell(3.11, y).unwrap(), -1);
        }
        let p = LocateParams::default();
        let (dx, dy) = (3.0f64, 0.4f64);
        let n = dx.hypot(dy);
        let u = (dx / n, dy / n);
        let h = g.raycast(0.0, 0.0, u.0, u.1, 5.0, 65).unwrap();
        let (t, _) = wall_hit(&g, (0.0, 0.0), u, h.range, &p).unwrap();
        // cell holding x = 3.01 spans 3.00..3.05, its center is the surface estimate
        assert!((t * u.0 - 3.025).abs() < 0.01, "{}", t * u.0);
    }

    #[test]
    fn ray_clipping_obstacle_end_is_not_trusted() {
        // wall at x = 3, short obstacle at x = 1.5 for y in [0.3, 0.6)
        let mut g = wall_map();
        for cy in 0..6 {
            g.set(g.world_to_cell(1.51, 0.31 + cy as f64 * 0.05).unwrap(), 100);
        }
        let p = LocateParams::default();
        let at = |y: f64| {
            let a = y.atan2(1.5);
            let h = g.raycast(0.0, 0.0, a.cos(), a.sin(), 5.0, 65).unwrap();
            flat_around(&g, (0.0, 0.0), a, h.range, &p)
        };
        assert!(at(-0.5), "open wall");
        assert!(!at(0.58), "end of obstacle");
        assert!(!at(0.62), "just past obstacle end");
        let kind = |y: f64| {
            let a = y.atan2(1.5);
            let h = g.raycast(0.0, 0.0, a.cos(), a.sin(), 5.0, 65).unwrap();
            surface_around(&g, (0.0, 0.0), a, h.range, &p)
        };
        assert_eq!(kind(0.55), Surface::Edge, "near obstacle end, rest of face beside");
        assert_eq!(kind(0.64), Surface::Clip, "wall seen past obstacle end");
    }

    /// box face 15 cm wide at x = 1.8, wall at x = 3 behind. markers sit on face near its ends
    fn box_map() -> Grid {
        let mut g = wall_map();
        for cy in 0..3 {
            g.set(g.world_to_cell(1.81, 0.41 + cy as f64 * 0.05).unwrap(), 100);
            g.set(g.world_to_cell(1.86, 0.41 + cy as f64 * 0.05).unwrap(), 100);
        }
        g
    }

    fn view_of(y: f64, pnp_scale: f64, cam_y: f64) -> Observation {
        let (dx, dy) = (1.8f64, y - cam_y);
        let r = dx.hypot(dy);
        Observation { quality: 1.0, id: 3, camera: (0.0, cam_y, 0.25), bearing: (dx / r, dy / r, 0.0), pnp_range: r * pnp_scale, depth_range: 0.0 }
    }

    #[test]
    fn marker_on_small_box_face_uses_raycast() {
        let g = box_map();
        let p = LocateParams::default();
        let mut t = Tracker::new(TrackParams::default());
        // camera moves sideways, marker at y = 0.45 near low end of face, marker printed 20% bigger
        for k in 0..8 {
            let e = t.observe(Some(&g), &view_of(0.45, 0.8, -0.2 + 0.06 * k as f64), &p).unwrap();
            assert_eq!(e.source, Source::Raycast, "view {k}");
        }
        let tg = t.target(3).unwrap();
        assert!(tg.confirmed, "{tg:?}");
        assert!((tg.x - 1.825).abs() < 0.03 && (tg.y - 0.45).abs() < 0.03, "{tg:?}");
    }

    #[test]
    fn bigger_marker_on_a_box_face_confirms_once_bearings_cross() {
        // marker printed 2x marker_size on a box face: pnp says half the range, so the edge gate
        // alone drops every lidar hit and the scale is never learned. Driving sideways, the bearings
        // cross at the face, the hits count and the size is learned
        let g = box_map();
        let p = LocateParams::default();
        let mut t = Tracker::new(TrackParams { require_scale_all: true, ..Default::default() });
        for k in 0..20 {
            t.observe(Some(&g), &view_of(0.45, 0.5, -0.6 + 0.06 * k as f64), &p);
        }
        let tg = t.target(3).unwrap();
        assert!(tg.confirmed, "{tg:?} {:?}", t.pending(3));
        assert!((tg.x - 1.8).abs() < 0.05 && (tg.y - 0.45).abs() < 0.05, "{tg:?}");
        assert!(t.scale(3).is_some_and(|k| (k - 2.0).abs() < 0.2), "{:?}", t.scale(3));
    }

    #[test]
    fn edge_hit_with_wrong_pnp_range_is_dropped() {
        // ray ends at box edge but pnp says marker is 2x farther: wall behind, ray clips box
        let g = box_map();
        let p = LocateParams::default();
        let mut t = Tracker::new(TrackParams::default());
        for k in 0..8 {
            let e = t.observe(Some(&g), &view_of(0.42, 2.0, -0.2 + 0.06 * k as f64), &p);
            assert!(e.is_none_or(|e| e.source != Source::Raycast), "view {k}: {e:?}");
        }
    }

    #[test]
    fn few_precise_views_beat_more_weak_ones() {
        let ray = Estimate { quality: 1.0, x: 2.0, y: 0.0, source: Source::Raycast, dir: (1.0, 0.0), sigma_along: 0.04, sigma_across: 0.02, anchor: None, range: 0.0, pnp: 0.0 };
        let weak = |x: f64| Estimate { quality: 1.0, x, source: Source::PnpRange, sigma_along: 0.8, ..ray };
        let f = fuse(&[ray, weak(1.3), weak(1.4), ray, weak(1.2)]);
        assert!((f.x - 2.0).abs() < 0.03, "{f:?}");
    }

    #[test]
    fn wall_fit_skips_corner() {
        let mut g = wall_map();
        for cx in 0..140 {
            let c = g.world_to_cell(-3.0 + cx as f64 * 0.05 + 0.01, 1.01).unwrap();
            g.set(c, 100);
        }
        let p = LocateParams::default();
        let (dx, dy) = (3.0f64, 1.0f64);
        let n = dx.hypot(dy);
        let h = g.raycast(0.0, 0.0, dx / n, dy / n, 5.0, 65).unwrap();
        assert!(wall_hit(&g, (0.0, 0.0), (dx / n, dy / n), h.range, &p).is_none());
    }

    #[test]
    fn fusion_trusts_each_view_in_its_good_direction() {
        // truth (2, 0). view A looks along x: range poor, across fine. view B looks along y: same
        let a = Estimate { quality: 1.0, x: 2.3, y: 0.01, source: Source::PnpRange, dir: (1.0, 0.0), sigma_along: 0.3, sigma_across: 0.02, anchor: None, range: 0.0, pnp: 0.0 };
        let b = Estimate { quality: 1.0, x: 2.01, y: -0.3, source: Source::PnpRange, dir: (0.0, 1.0), sigma_along: 0.3, sigma_across: 0.02, anchor: None, range: 0.0, pnp: 0.0 };
        let Fused { x, y, sigma, .. } = fuse(&[a, b, a, b]);
        assert!(sigma < 0.03, "{sigma}");
        assert!((x - 2.0).abs() < 0.03 && y.abs() < 0.03, "{x} {y}");
    }

    #[test]
    fn weak_views_do_not_block_confirmation() {
        let mut t = Tracker::new(TrackParams::default());
        let good = |y: f64| {
            let r: f64 = 3.0f64.hypot(y);
            Estimate { quality: 1.0, x: 3.0, y: 0.0, source: Source::Raycast, dir: (3.0 / r, -y / r), sigma_along: 0.03, sigma_across: 0.03, anchor: None, range: 0.0, pnp: 0.0 }
        };
        // pnp with wrong marker size: 25% short, but straight along the ray
        let weak = |y: f64| {
            let r: f64 = 3.0f64.hypot(y);
            let u = (3.0 / r, -y / r);
            Estimate { quality: 1.0, x: 0.0 + u.0 * 0.75 * r, y: y + u.1 * 0.75 * r, source: Source::PnpRange, dir: u, sigma_along: 0.5 * r, sigma_across: 0.03, anchor: None, range: 0.0, pnp: 0.0 }
        };
        for y in [-0.6, -0.3, 0.0, 0.3, 0.6, 0.9] {
            t.add(1, &weak(y));
        }
        for y in [-0.5, 0.2, 0.7] {
            t.add(1, &good(y));
        }
        let tg = t.target(1).unwrap();
        assert!(tg.confirmed, "{tg:?}");
        assert!((tg.x - 3.0).abs() < 0.03 && tg.y.abs() < 0.03, "{tg:?}");
    }

    /// what mission gets from one /team7/targets message of marker_mapper
    fn publish(t: &Tracker, found: &mut Found) {
        found.update(t.targets().iter().map(|t| (t.ns(), t.id as i32)));
    }

    #[test]
    fn confirmation_latches_when_later_views_disagree() {
        let mut t = Tracker::new(TrackParams { min_views: 3, min_triangulation_spread: 0.0, ..Default::default() });
        let e = |x, y| Estimate::point(x, y, Source::Raycast);
        let mut found = Found::default();
        for id in [1, 2] {
            for d in [-0.01, 0.0, 0.01] {
                t.add(id, &e(id as f64 + d, 0.0));
            }
        }
        publish(&t, &mut found);
        assert_eq!(found.len(), 2);
        // later views of id 1 land all over the place: the confirmation stays (latched), so the marker is not
        // lost from targets.csv once it was found (run 153653: marker 103 was found, then turned into a candidate)
        for k in 0..10 {
            t.add(1, &e(1.0 + k as f64, 3.0));
        }
        assert!(t.target(1).unwrap().confirmed, "latched: disagreeing later views do not withdraw it");
        for d in [-0.01, 0.0, 0.01] {
            t.add(3, &e(3.0 + d, 0.0));
        }
        publish(&t, &mut found);
        assert_eq!(found.ids().iter().copied().collect::<Vec<_>>(), [1, 2, 3]);
        assert_eq!(found.len(), to_csv(&t.confirmed()).lines().count() - 1);
    }

    #[test]
    fn history_is_bounded() {
        let mut t = Tracker::new(TrackParams { max_history: 4, ..Default::default() });
        for i in 0..10 {
            t.add(3, &Estimate::point(i as f64, 0.0, Source::Raycast));
        }
        assert_eq!(t.target(3).unwrap().views, 4);
        assert!((t.target(3).unwrap().x - 7.5).abs() < 1e-9);
    }
}
