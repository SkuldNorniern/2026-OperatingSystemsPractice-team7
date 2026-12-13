use std::collections::VecDeque;

/// FxHash-style hasher for cell keys: the default SipHash cost most of `views` (a lookup per wall cell per tick)
#[derive(Default, Clone, Copy)]
pub struct CellHasher(u64);

impl std::hash::Hasher for CellHasher {
    fn finish(&self) -> u64 {
        self.0
    }
    fn write(&mut self, bytes: &[u8]) {
        for &b in bytes {
            self.write_u64(b as u64);
        }
    }
    fn write_u64(&mut self, v: u64) {
        self.0 = (self.0.rotate_left(5) ^ v).wrapping_mul(0x51_7c_c1_b7_27_22_0a_95);
    }
    fn write_i64(&mut self, v: i64) {
        self.write_u64(v as u64);
    }
}

type CellHash = std::hash::BuildHasherDefault<CellHasher>;
type CellSet = CellBits;

/// set of world cell keys as a bitmap that grows to fit: insert and contains are a bit operation, where a hash set
/// took most of the explorer's time (a camera update inserts ~25k floor cells, mostly already in)
#[derive(Debug, Default, Clone)]
struct CellBits {
    x0: i64,
    y0: i64,
    w: i64,
    h: i64,
    words: Vec<u64>,
    len: usize,
}

impl CellBits {
    /// cells added round the needed area when the bitmap grows, so a map growing cell by cell does not copy each time
    const MARGIN: i64 = 64;

    fn index(&self, (x, y): (i64, i64)) -> Option<usize> {
        let (dx, dy) = (x - self.x0, y - self.y0);
        (dx >= 0 && dy >= 0 && dx < self.w && dy < self.h).then(|| (dy * self.w + dx) as usize)
    }

    fn grow(&mut self, (x, y): (i64, i64)) {
        let (nx0, ny0, nx1, ny1) = if self.w == 0 {
            (x - Self::MARGIN, y - Self::MARGIN, x + Self::MARGIN, y + Self::MARGIN)
        } else {
            (
                self.x0.min(x - Self::MARGIN),
                self.y0.min(y - Self::MARGIN),
                (self.x0 + self.w).max(x + Self::MARGIN),
                (self.y0 + self.h).max(y + Self::MARGIN),
            )
        };
        let mut next = CellBits { x0: nx0, y0: ny0, w: nx1 - nx0, h: ny1 - ny0, words: Vec::new(), len: self.len };
        next.words = vec![0; ((next.w * next.h) as usize).div_ceil(64)];
        for i in 0..(self.w * self.h) as usize {
            if self.words[i / 64] >> (i % 64) & 1 == 1 {
                let (cx, cy) = (self.x0 + i as i64 % self.w, self.y0 + i as i64 / self.w);
                let j = next.index((cx, cy)).expect("inside the grown bitmap");
                next.words[j / 64] |= 1 << (j % 64);
            }
        }
        *self = next;
    }

    /// true when the cell was not in yet
    fn insert(&mut self, k: (i64, i64)) -> bool {
        let i = match self.index(k) {
            Some(i) => i,
            None => {
                self.grow(k);
                self.index(k).expect("grown to fit")
            }
        };
        let (word, bit) = (&mut self.words[i / 64], 1u64 << (i % 64));
        let new = *word & bit == 0;
        *word |= bit;
        self.len += new as usize;
        new
    }

    fn contains(&self, k: &(i64, i64)) -> bool {
        self.index(*k).is_some_and(|i| self.words[i / 64] >> (i % 64) & 1 == 1)
    }

    fn len(&self) -> usize {
        self.len
    }
}

use tb4_core::grid::{Cell, Grid, GridMeta, floor_i64};

#[derive(Debug, Clone)]
pub struct CoverageParams {
    pub half_fov: f64,
    pub range: f64,
    /// camera ahead of base along heading (m)
    pub cam_offset: f64,
    pub ray_step: f64,
    pub occupied_threshold: i8,
    pub min_cluster_cells: usize,
    /// long walls are split into pieces of at most this many cells, one view each
    pub max_cluster_cells: usize,
    /// distance from wall to stand when looking at it (m)
    pub standoff: f64,
    /// no camera view stands closer than this to the wall it looks at (m): nearer than the camera's
    /// reading distance the marker is out of view and too close to read
    pub view_min_standoff: f64,
    /// viewpoint must be at least this far from any obstacle (m)
    pub min_clearance: f64,
    /// m, floor views: the map's floor is cut into squares this big, and each with at least `floor_min_cells`
    /// free cells the camera has never swept (fog) gets a camera view, like an unseen wall. Markers on low
    /// boxes are not in the lidar map, so only the camera finds them (live 20261209_174713: the robot drove
    /// the room's edge only, the desk area in the middle was mapped from outside and never looked at). 0 = off
    pub floor_square: f64,
    pub floor_min_cells: usize,
    /// a wall cell only counts as seen if the camera met it at most this far off its normal (rad);
    /// a marker seen edge-on does not decode
    pub max_incidence: f64,
    /// reading distance off the normal is range * cos(incidence)^this: 1 = apparent width only, the live bags of
    /// 12-12 fit 1.25 (a kite, ~9 m head-on and ~4 m at 60 deg)
    pub incidence_power: f64,
    /// m, the camera's reading area is a rhombus: the cone widens to `rhombus_wide` ahead, then narrows straight to
    /// a tip at `rhombus_tip` (12-12 bags: far markers read only near the image centre). 0 = a plain cone to `range`
    pub rhombus_wide: f64,
    pub rhombus_tip: f64,
    /// rad, half the camera image's field of view (atan(width / 2 / fx)); with `marker_half_width` a wall cell
    /// only counts as seen when a marker centred on it fits inside the image: near a wall the edge of the
    /// cone is not readable. 0 = off. Calibrated 2026-12-03: 600 px preview, fx 482, 0.555 rad (31.8 deg);
    /// decodes in three live bags stayed inside this limit (26.6 deg at 0.25-0.5 m depth, 29.3 at 0.5-0.75)
    pub image_half_fov: f64,
    /// m, half the marker side (0.1 m markers: 0.05)
    pub marker_half_width: f64,
    /// m, wall closer than this along the camera axis is not readable (whole marker out of the image
    /// vertically, nearest decode 0.24 m); 0 = off
    pub min_view_depth: f64,
    /// s, the camera's exposure time for the motion-blur limit; 0 = off. Turning at w rad/s smears the image
    /// by w * exposure * fx pixels, a marker module (side / `marker_modules`) at depth d is fx * module / d
    /// pixels wide: a wall cell only counts as seen while the smear stays under `max_blur_modules` of a module,
    /// so the readable depth is max_blur_modules * module / (w * exposure)
    pub exposure: f64,
    /// rad/s: turning faster, no wall counts as seen; marker_mapper drops detections from frames taken while
    /// the camera turned faster than its max_turn_rate (team7.yaml 0.3), so set them equal. 0 = off
    pub max_turn_rate: f64,
    /// marker side in modules, border included (5x5 ArUco + border: 7)
    pub marker_modules: f64,
    pub max_blur_modules: f64,
    /// m: wall piece this long is plain wall, a glance does for it. shorter = pillar or box, face by face. 0 = off
    pub plain_wall_length: f64,
    /// m, a plain wall cell counts as seen within this range (scaled by cos incidence like `range`)
    pub glance_range: f64,
    /// rad off the wall's normal a glance still counts
    pub glance_incidence: f64,
    /// rad off the camera axis a pillar or box side still counts: it has to be turned to, a pass by does not. With it
    /// each box gets up to 4 views, one a side, instead of per-cell face pieces. 0 = off
    pub object_axis: f64,
    /// wall cells a box needs to get side views; fewer is lidar noise (people, chair legs)
    pub object_min_cells: usize,
    /// m: a part of a plain wall sticking out this far from the wall line round it is a pillar, and gets side views
    /// like a box (its face against the wall gets none). 0 = off
    pub bump_depth: f64,
    /// m: the wall line is fitted over the wall within this radius
    pub bump_window: f64,
    /// wall cells a pillar needs
    pub bump_min_cells: usize,
    #[cfg(test)]
    plain_range: bool,
}

impl CoverageParams {
    /// only for comparison in tests: count a hit as seen by plain range, ignoring incidence
    #[cfg(test)]
    fn with_plain_range(self) -> Self {
        Self { plain_range: true, ..self }
    }
}

impl Default for CoverageParams {
    fn default() -> Self {
        Self {
            half_fov: 0.52,
            range: 2.5,
            cam_offset: 0.1,
            ray_step: 0.02,
            occupied_threshold: 65,
            min_cluster_cells: 6,
            max_cluster_cells: 24,
            standoff: 1.2,
            view_min_standoff: 0.6,
            min_clearance: 0.35,
            floor_square: 0.0,
            floor_min_cells: 300,
            max_incidence: 1.05,
            incidence_power: 1.0,
            rhombus_wide: 0.0,
            rhombus_tip: 0.0,
            image_half_fov: 0.0,
            marker_half_width: 0.05,
            min_view_depth: 0.0,
            exposure: 0.0,
            max_turn_rate: 0.0,
            marker_modules: 7.0,
            max_blur_modules: 0.5,
            plain_wall_length: 0.0,
            glance_range: 4.0,
            glance_incidence: 1.2,
            object_axis: 0.0,
            object_min_cells: 12,
            bump_depth: 0.0,
            bump_window: 1.0,
            bump_min_cells: 15,
            #[cfg(test)]
            plain_range: false,
        }
    }
}

#[derive(Debug, Clone, PartialEq)]
pub struct View {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
    /// wall point this view looks at
    pub target: (f64, f64),
    /// unseen wall cells this view targets
    pub cells: usize,
    pub distance: f64,
    /// a floor view (`Coverage::floor_views`), not a wall
    pub floor: bool,
    /// a face of a pillar or box (a wall piece shorter than `plain_wall_length`): kept however few its cells
    pub object: bool,
}

/// world xy points
pub type Points = Vec<(f64, f64)>;

/// which occupied cells have been inside the camera view, kept in world coordinates so the map can grow
#[derive(Debug, Default, Clone)]
pub struct Coverage {
    seen: CellSet,
    /// per seen cell: bit k set when the camera has seen it from direction bin k (see `bin_of`)
    bins: std::collections::HashMap<(i64, i64), u8, CellHash>,
    /// floor cells inside the camera cone, up to the wall or the reading distance (fog cleared)
    floor: CellSet,
    /// unseen wall cells a reached view was aimed at that still do not count: no view targets them again
    retired: CellSet,
    /// wall cells the camera met within the glance limits (see `CoverageParams::plain_wall_length`)
    glanced: CellSet,
    /// per wall cell: from where the camera axis met it, 16 bins of the direction cell -> camera (`object_axis`)
    looks: std::collections::HashMap<(i64, i64), u16, CellHash>,
    res: f64,
    /// per seen cell: bit s set when a ray came within max_incidence of face s's normal (east, north, west, south)
    faces: std::collections::HashMap<(i64, i64), u8, CellHash>,
    /// map value from which a cell is a wall (CoverageParams::occupied_threshold of the last update)
    occupied: i8,
}

/// Pillars on plain walls: wall cells facing the room that stand `bump_depth` or more out of the wall line round
/// them, in touching groups of `bump_min_cells`. The wall line over `bump_window`: its direction from the cells, its
/// place at the 30th percentile of their offsets toward the room, so the bump itself does not pull it out
/// each with the wall's normal toward the room, as an angle
pub(crate) fn bumps(g: &Grid, plain: &[bool], p: &CoverageParams) -> Vec<(Vec<usize>, f64)> {
    if p.bump_depth <= 0.0 {
        return Vec::new();
    }
    let (w, h) = (g.meta.width as usize, g.meta.height as usize);
    let at = |x: i64, y: i64| (x >= 0 && y >= 0 && (x as usize) < w && (y as usize) < h).then(|| g.data[y as usize * w + x as usize]);
    let free = |x: i64, y: i64| at(x, y).is_some_and(|v| (0..p.occupied_threshold).contains(&v));
    // plain wall cells with free space next to them, and the way to it
    let mut edge: Vec<Option<(f64, f64)>> = vec![None; w * h];
    let mut edges = Vec::new();
    for i in (0..w * h).filter(|&i| plain[i]) {
        let (x, y) = ((i % w) as i64, (i / w) as i64);
        // a speckle in front of a fuzzy wall is no wall: 2+ wall cells round it
        let occ = |x: i64, y: i64| at(x, y).is_some_and(|v| v >= p.occupied_threshold);
        if (-1..=1).flat_map(|dy| (-1..=1).map(move |dx| (dx, dy))).filter(|&(dx, dy)| (dx, dy) != (0, 0) && occ(x + dx, y + dy)).count() < 2 {
            continue;
        }
        let (mut fx, mut fy, mut any) = (0.0, 0.0, false);
        for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
            if free(x + dx, y + dy) {
                fx += dx as f64;
                fy += dy as f64;
                any = true;
            }
        }
        if any {
            edge[i] = Some((fx, fy));
            edges.push(i);
        }
    }
    let r = (p.bump_window / g.meta.resolution).ceil() as i64;
    let mut depth = vec![0.0f64; w * h];
    let mut normal = vec![(0.0f64, 0.0f64); w * h];
    // edge cells in r-sized buckets: a 51x51 window scan per cell was the explorer's top cost
    let b = r.max(1) as usize;
    let (bw, bh) = (w / b + 1, h / b + 1);
    let mut buckets: Vec<Vec<u32>> = vec![Vec::new(); bw * bh];
    for &i in &edges {
        buckets[(i / w / b) * bw + (i % w) / b].push(i as u32);
    }
    let mut pts = Vec::new();
    let mut offs = Vec::new();
    for &i in &edges {
        let Some(own) = edge[i] else { continue };
        let (x, y) = ((i % w) as i64, (i / w) as i64);
        pts.clear();
        let (mut nx, mut ny) = own;
        let (cx, cy) = ((i % w) / b, (i / w) / b);
        for by in cy.saturating_sub(1)..=(cy + 1).min(bh - 1) {
            for bx in cx.saturating_sub(1)..=(cx + 1).min(bw - 1) {
                for &j in &buckets[by * bw + bx] {
                    let j = j as usize;
                    let (dx, dy) = ((j % w) as i64 - x, (j / w) as i64 - y);
                    if dx * dx + dy * dy > r * r {
                        continue;
                    }
                    let n = edge[j].unwrap_or_default();
                    pts.push((dx as f64, dy as f64));
                    nx += n.0;
                    ny += n.1;
                }
            }
        }
        if pts.len() < r as usize {
            continue;
        }
        let k = pts.len() as f64;
        let (mx, my) = (pts.iter().map(|q| q.0).sum::<f64>() / k, pts.iter().map(|q| q.1).sum::<f64>() / k);
        let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
        for q in &pts {
            sxx += (q.0 - mx).powi(2);
            syy += (q.1 - my).powi(2);
            sxy += (q.0 - mx) * (q.1 - my);
        }
        let t = 0.5 * (2.0 * sxy).atan2(sxx - syy);
        // normal toward the room
        let (mut ux, mut uy) = (-t.sin(), t.cos());
        if ux * nx + uy * ny < 0.0 {
            (ux, uy) = (-ux, -uy);
        }
        offs.clear();
        offs.extend(pts.iter().map(|q| q.0 * ux + q.1 * uy));
        let k = (offs.len() as f64 * 0.3) as usize;
        let base = *offs.select_nth_unstable_by(k, |a, b| a.total_cmp(b)).1;
        // this cell sits at offset 0
        depth[i] = -base * g.meta.resolution;
        normal[i] = (ux, uy);
    }
    // groups of the cells out bump_depth, then their sides down toward the wall (a third of that) within 0.4 m:
    // grown freely, a fuzzy wall carried a pillar's group a metre and more along it (051022)
    let strong = |i: usize| depth[i] >= p.bump_depth;
    let weak = |i: usize| depth[i] >= p.bump_depth / 3.0;
    let reach = (0.4 / g.meta.resolution).ceil() as i64;
    let mut done = vec![false; w * h];
    let mut groups = Vec::new();
    let mut q = VecDeque::new();
    for s in 0..w * h {
        if !strong(s) || done[s] {
            continue;
        }
        done[s] = true;
        q.push_back(s);
        let mut members = Vec::new();
        while let Some(i) = q.pop_front() {
            members.push(i);
            let (x, y) = ((i % w) as i64, (i / w) as i64);
            for dy in -2i64..=2 {
                for dx in -2i64..=2 {
                    let (a, b) = (x + dx, y + dy);
                    if a < 0 || b < 0 || a >= w as i64 || b >= h as i64 {
                        continue;
                    }
                    let j = b as usize * w + a as usize;
                    if strong(j) && !done[j] {
                        done[j] = true;
                        q.push_back(j);
                    }
                }
            }
        }
        let core = members.len();
        for k in 0..core {
            let (x, y) = ((members[k] % w) as i64, (members[k] / w) as i64);
            for dy in -reach..=reach {
                for dx in -reach..=reach {
                    let (a, b) = (x + dx, y + dy);
                    if dx * dx + dy * dy > reach * reach || a < 0 || b < 0 || a >= w as i64 || b >= h as i64 {
                        continue;
                    }
                    let j = b as usize * w + a as usize;
                    if weak(j) && !strong(j) && !done[j] {
                        done[j] = true;
                        members.push(j);
                    }
                }
            }
        }
        if members.len() >= p.bump_min_cells.max(1) {
            let (nx, ny) = members.iter().fold((0.0, 0.0), |a, &i| (a.0 + normal[i].0, a.1 + normal[i].1));
            groups.push((members, ny.atan2(nx)));
        }
    }
    groups
}

/// the four faces of a cell: step to the neighbour, outward normal angle
const FACES: [(i64, i64, f64); 4] =
    [(1, 0, 0.0), (0, 1, std::f64::consts::FRAC_PI_2), (-1, 0, std::f64::consts::PI), (0, -1, -std::f64::consts::FRAC_PI_2)];

/// A marker centred where a ray `off` rad from the camera axis meets the wall `range` m away fits in the
/// image: its depth along the axis is at least `min_view_depth`, and the marker's half width still fits
/// between its centre and the image edge (tan(off) <= tan(image_half_fov) - half_width / depth).
/// Far away this is the image edge; at 0.3 m it is 24.5 deg instead of 31.8 (600 px preview).
fn readable_in_image(range: f64, off: f64, p: &CoverageParams) -> bool {
    let depth = range * off.cos();
    if p.min_view_depth > 0.0 && depth < p.min_view_depth {
        return false;
    }
    if p.image_half_fov <= 0.0 {
        return true;
    }
    depth > 0.0 && off.tan().abs() <= p.image_half_fov.tan() - p.marker_half_width / depth
}

/// Direction bin of a camera seen from a wall cell. `a` is the ray heading (the direction the camera
/// looks, from camera to wall), so the direction from the cell to the camera is `a + PI`.
/// Bin k covers [k * 45, (k + 1) * 45) degrees, counted counter-clockwise from +x (east, +y north):
/// bin 0 = camera to the east of the cell, bin 2 = north, bin 4 = west, bin 6 = south.
/// Bin edges sit on multiples of 45 degrees, so a camera exactly due east straddles bins 7 and 0.
fn bin_of(a: f64) -> usize {
    let to_cam = (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU);
    ((to_cam / (std::f64::consts::PI / 4.0)) as usize) % 8
}

impl Coverage {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn seen_count(&self) -> usize {
        self.seen.len()
    }

    /// A view from `from` aimed at `target` was reached: the wall cells within `radius` that still count as unseen
    /// and face the view (their free side within 60 deg of the direction to it) are not targeted again. Their
    /// clusters re-split as coverage grew, so the next view aimed a few cm off at the same cells and passed the
    /// visited check (lab sim: 4-5 views within 0.7 m). Only that face: retiring round a pillar's corner dropped the
    /// next face, and the marker on it (lab sim, 723)
    pub fn retire_near(&mut self, g: &Grid, from: (f64, f64), target: (f64, f64), radius: f64, occupied: i8) {
        if self.res <= 0.0 {
            return;
        }
        let Some(c) = g.world_to_cell(target.0, target.1) else { return };
        let n = (radius / g.meta.resolution).ceil() as i64;
        for dy in -n..=n {
            for dx in -n..=n {
                if let Some(k) = g.cell_checked(c.x as i64 + dx, c.y as i64 + dy)
                    && g.get(k) >= occupied
                    && !self.is_seen(g, k)
                {
                    let (x, y) = g.cell_to_world(k);
                    let (mut fx, mut fy) = (0.0, 0.0);
                    for (ox, oy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
                        if g.cell_checked(k.x as i64 + ox, k.y as i64 + oy).is_some_and(|n| (0..occupied).contains(&g.get(n))) {
                            fx += ox as f64;
                            fy += oy as f64;
                        }
                    }
                    let (vx, vy) = (from.0 - x, from.1 - y);
                    let faces = fx * vx + fy * vy >= 0.5 * fx.hypot(fy) * vx.hypot(vy) && fx.hypot(fy) > 0.0;
                    if faces && (x - target.0).hypot(y - target.1) <= radius {
                        self.retired.insert(self.key(x, y));
                    }
                }
            }
        }
    }

    fn retired(&self, g: &Grid, c: Cell) -> bool {
        let (x, y) = g.cell_to_world(c);
        self.res > 0.0 && self.retired.contains(&self.key(x, y))
    }

    fn key_of(&self, g: &Grid, c: Cell) -> (i64, i64) {
        let (x, y) = g.cell_to_world(c);
        self.key(x, y)
    }

    /// per map cell: in a wall piece at least `plain_wall_length` long (None when off)
    fn plain_walls(&self, g: &Grid, p: &CoverageParams) -> Option<(Vec<bool>, Vec<Vec<usize>>)> {
        if p.plain_wall_length <= 0.0 || self.res <= 0.0 {
            return None;
        }
        let (w, h) = (g.meta.width as usize, g.meta.height as usize);
        let occ = |i: usize| g.get(Cell { x: (i % w) as u32, y: (i / w) as u32 }) >= p.occupied_threshold;
        let mut out = vec![false; w * h];
        let mut short = Vec::new();
        let mut done = vec![false; w * h];
        let mut q = VecDeque::new();
        for start in 0..w * h {
            if done[start] || !occ(start) {
                continue;
            }
            done[start] = true;
            q.push_back(start);
            let mut members = Vec::new();
            let (mut x0, mut y0, mut x1, mut y1) = (usize::MAX, usize::MAX, 0, 0);
            while let Some(i) = q.pop_front() {
                members.push(i);
                let (x, y) = (i % w, i / w);
                (x0, y0, x1, y1) = (x0.min(x), y0.min(y), x1.max(x), y1.max(y));
                // 2 cells: a box's outline has gaps
                for dy in -2i64..=2 {
                    for dx in -2i64..=2 {
                        let (nx, ny) = (x as i64 + dx, y as i64 + dy);
                        if nx < 0 || ny < 0 || nx >= w as i64 || ny >= h as i64 {
                            continue;
                        }
                        let j = ny as usize * w + nx as usize;
                        if !done[j] && occ(j) {
                            done[j] = true;
                            q.push_back(j);
                        }
                    }
                }
            }
            let long = ((x1 - x0) as f64).hypot((y1 - y0) as f64) * g.meta.resolution >= p.plain_wall_length;
            if long {
                for i in members {
                    out[i] = true;
                }
            } else if members.len() >= p.object_min_cells.max(1) {
                short.push(members);
            }
        }
        Some((out, short))
    }

    /// a box or pillar: its 4 sides along its own axes, a view for each side the camera axis never met from that side.
    /// A side with no clear spot (against a wall) gets none
    /// `axis`: a pillar's wall normal; a box gets the turn of its smallest bounding box
    fn side_views(&self, g: &Grid, clearance: &Clearance, piece: &[usize], axis: Option<f64>, robot: (f64, f64), p: &CoverageParams, out: &mut Vec<View>) {
        use std::f64::consts::{FRAC_PI_2, TAU};
        let w = g.meta.width as usize;
        let cells: Vec<Cell> = piece.iter().map(|&i| Cell { x: (i % w) as u32, y: (i / w) as u32 }).collect();
        let pts: Vec<(f64, f64)> = cells.iter().map(|&c| g.cell_to_world(c)).collect();
        let n = pts.len() as f64;
        let mid = (pts.iter().map(|q| q.0).sum::<f64>() / n, pts.iter().map(|q| q.1).sum::<f64>() / n);
        let uv = |q: (f64, f64), t: f64| {
            let (dx, dy) = (q.0 - mid.0, q.1 - mid.1);
            (dx * t.cos() + dy * t.sin(), -dx * t.sin() + dy * t.cos())
        };
        // its axes: the turn with the smallest bounding box
        let area = |t: f64| {
            let (mut u0, mut u1, mut v0, mut v1) = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
            for q in &pts {
                let (u, v) = uv(*q, t);
                (u0, u1, v0, v1) = (u0.min(u), u1.max(u), v0.min(v), v1.max(v));
            }
            (u1 - u0) * (v1 - v0)
        };
        // a pillar's own box: a T one came out 45 deg off, its front looks then counted for a side (051022)
        let theta = axis.unwrap_or_else(|| (0..18).map(|k| k as f64 * FRAC_PI_2 / 18.0).min_by(|a, b| area(*a).total_cmp(&area(*b))).unwrap_or(0.0));
        let masks: Vec<u16> = cells.iter().map(|&c| self.looks.get(&self.key_of(g, c)).copied().unwrap_or(0)).collect();
        // faces to look at: a box's 4 sides; a pillar's front, then each run of cells facing left or right. A T one
        // had two on its west, the cap's tip and the stem under it, and a look at the tip did for both (051022)
        let mut faces: Vec<(f64, Vec<usize>)> = Vec::new();
        for k in 0..4 {
            let dir = theta + k as f64 * FRAC_PI_2;
            if axis.is_none() || k == 0 {
                faces.push((dir, (0..pts.len()).collect()));
                continue;
            }
            if k == 2 {
                continue;
            }
            let free = |c: Cell, dx: i64, dy: i64| {
                g.cell_checked(c.x as i64 + dx, c.y as i64 + dy).is_some_and(|n| (0..p.occupied_threshold).contains(&g.get(n)))
            };
            let facing: Vec<usize> = (0..cells.len())
                .filter(|&i| {
                    [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)].iter().any(|&(dx, dy)| {
                        let c = (dy as f64).atan2(dx as f64) - dir;
                        c.cos() > std::f64::consts::FRAC_1_SQRT_2 && free(cells[i], dx, dy)
                    })
                })
                .collect();
            // runs: cells within 2 of each other
            let mut done = vec![false; facing.len()];
            for s0 in 0..facing.len() {
                if done[s0] {
                    continue;
                }
                done[s0] = true;
                let mut run = vec![facing[s0]];
                let mut q = 0;
                while q < run.len() {
                    let a = cells[run[q]];
                    for t in 0..facing.len() {
                        let b = cells[facing[t]];
                        if !done[t] && (a.x as i64 - b.x as i64).abs() <= 2 && (a.y as i64 - b.y as i64).abs() <= 2 {
                            done[t] = true;
                            run.push(facing[t]);
                        }
                    }
                    q += 1;
                }
                if run.len() >= 3 {
                    faces.push((dir, run));
                }
            }
        }
        for (dir, face) in faces {
            // only the face's own cells: a look at the front was no look at a side
            let far = face.iter().map(|&i| uv(pts[i], dir).0).fold(f64::MIN, f64::max);
            let near: Vec<usize> = if axis.is_some() && face.len() < pts.len() {
                face.clone()
            } else {
                face.iter().copied().filter(|&i| uv(pts[i], dir).0 >= far - 0.15).collect()
            };
            let looked = near.iter().map(|&i| masks[i]).any(|m| {
                (0..16).any(|b| m & (1 << b) != 0 && {
                    // 60 deg: a pillar's side can only be seen at an angle, the wall is in the way
                    let c = (b as f64 + 0.5) * TAU / 16.0 - dir;
                    c.sin().atan2(c.cos()).abs() <= std::f64::consts::FRAC_PI_3
                })
            });
            if looked {
                continue;
            }
            // the face's middle: a run's own middle cell, a whole side's furthest out near its axis
            let target = if axis.is_some() && face.len() < pts.len() {
                let n = face.len() as f64;
                let m = (face.iter().map(|&i| pts[i].0).sum::<f64>() / n, face.iter().map(|&i| pts[i].1).sum::<f64>() / n);
                face.iter().map(|&i| pts[i]).min_by(|a, b| (a.0 - m.0).hypot(a.1 - m.1).total_cmp(&(b.0 - m.0).hypot(b.1 - m.1)))
            } else {
                face.iter().map(|&i| pts[i]).max_by(|a, b| {
                    let s = |q: &(f64, f64)| {
                        let (u, v) = uv(*q, dir);
                        u - v.abs()
                    };
                    s(a).total_cmp(&s(b))
                })
            };
            let Some(target) = target else { continue };
            let rings = [p.standoff.min(1.5), 1.0, 2.0];
            if let Some(mut v) = viewpoint_facing(g, clearance, target, robot, piece.len(), p, &rings, Some(dir), false, None, 0.0) {
                v.object = true;
                out.push(v);
            }
        }
    }

    fn key(&self, x: f64, y: f64) -> (i64, i64) {
        (floor_i64(x / self.res), floor_i64(y / self.res))
    }

    pub fn is_seen(&self, g: &Grid, c: Cell) -> bool {
        if self.res <= 0.0 {
            return false;
        }
        let (x, y) = g.cell_to_world(c);
        let k = self.key(x, y);
        self.seen.contains(&k) && self.sides_seen(g, c, k)
    }

    /// every face of wall cell `c` was seen from its own side. A pillar's corner or a thin pillar's cell has two or
    /// more faces: seen from the west only, the north face of a 0.15 m pillar counted as seen
    fn sides_seen(&self, g: &Grid, c: Cell, k: (i64, i64)) -> bool {
        let mask = self.faces.get(&k).copied().unwrap_or(0);
        (0..4).all(|s| mask & (1 << s) != 0 || !is_face(g, c, s, self.occupied))
    }

    /// bit mask of direction bins this cell has been seen from (bit k = bin k, see `bin_of`)
    fn bin_mask(&self, g: &Grid, c: Cell) -> u8 {
        if self.res <= 0.0 {
            return 0;
        }
        let (x, y) = g.cell_to_world(c);
        self.bins.get(&self.key(x, y)).copied().unwrap_or(0)
    }

    /// number of distinct direction bins (0 to 8) this cell has been seen from
    pub fn bins_seen(&self, g: &Grid, c: Cell) -> u8 {
        self.bin_mask(g, c).count_ones() as u8
    }

    /// direction bins (0 to 7, 45 degrees each) this cell has not been seen from yet
    pub fn unseen_bins(&self, g: &Grid, c: Cell) -> Vec<usize> {
        let m = self.bin_mask(g, c);
        (0..8usize).filter(|&k| (m & (1u8 << k)) == 0).collect()
    }

    /// mark wall cells the camera sees from pose (x, y, yaw), standing still
    pub fn update(&mut self, g: &Grid, pose: (f64, f64, f64), p: &CoverageParams) {
        self.update_turning(g, pose, 0.0, p);
    }

    /// readable depth (m) while turning at `turn_rate` rad/s, see `CoverageParams::exposure`
    pub fn blur_depth(turn_rate: f64, p: &CoverageParams) -> f64 {
        let w = turn_rate.abs();
        if p.max_turn_rate > 0.0 && w > p.max_turn_rate {
            return 0.0;
        }
        if p.exposure <= 0.0 || w <= 0.0 || p.marker_half_width <= 0.0 {
            return f64::INFINITY;
        }
        p.max_blur_modules * (2.0 * p.marker_half_width / p.marker_modules) / (w * p.exposure)
    }

    /// `update` for a camera turning at `turn_rate` rad/s: the motion blur shortens how deep walls are read
    pub fn update_turning(&mut self, g: &Grid, pose: (f64, f64, f64), turn_rate: f64, p: &CoverageParams) {
        let blur_depth = Self::blur_depth(turn_rate, p);
        self.occupied = p.occupied_threshold;
        if self.res <= 0.0 || (self.res - g.meta.resolution).abs() > 1e-9 {
            self.res = g.meta.resolution;
        }
        let (cx, cy) = (pose.0 + p.cam_offset * pose.2.cos(), pose.1 + p.cam_offset * pose.2.sin());
        let n = ((2.0 * p.half_fov) / (0.5 * g.meta.resolution / p.range)).ceil().max(2.0) as usize;
        for i in 0..=n {
            let a = pose.2 - p.half_fov + 2.0 * p.half_fov * i as f64 / n as f64;
            let hit = g.raycast(cx, cy, a.cos(), a.sin(), p.range.max(if p.plain_wall_length > 0.0 { p.glance_range } else { 0.0 }), p.occupied_threshold);
            if p.plain_wall_length > 0.0 && blur_depth > 0.0
                && let Some(h) = hit.as_ref()
            {
                let (hx, hy) = (h.x + a.cos() * 1e-3, h.y + a.sin() * 1e-3);
                if incidence_cos(g, (hx, hy), a, p.occupied_threshold)
                    .is_some_and(|c| c >= p.glance_incidence.cos() && h.range <= p.glance_range * c)
                {
                    let k = self.key(hx, hy);
                    self.glanced.insert(k);
                }
            }
            let along = p.ray_reach(a - pose.2);
            let hit = hit.filter(|h| h.range <= along);
            // the camera does not see through unknown cells or a lidar hole in a wall: a wall the map does not
            // have yet, or has with gaps, cleared the fog behind it
            let lim = view_limit(g, (cx, cy), a, hit.as_ref().map_or(along, |h| h.range), p.occupied_threshold);
            let hit = hit.filter(|h| lim + LIMIT_SLACK_CELLS * g.meta.resolution >= h.range);
            // straight ahead: a box side counts from here (no incidence rule, a small box has no wall direction)
            if p.object_axis > 0.0
                && blur_depth > 0.0
                && let Some(h) = hit.as_ref()
                && (a - pose.2).sin().atan2((a - pose.2).cos()).abs() <= p.object_axis
                && h.range >= p.min_view_depth
            {
                let to_cam = (a + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU);
                let b = ((to_cam / (std::f64::consts::TAU / 16.0)) as usize) % 16;
                let k = self.key(h.x + a.cos() * 1e-3, h.y + a.sin() * 1e-3);
                *self.looks.entry(k).or_insert(0) |= 1u16 << b;
            }
            // a ray that meets a wall beyond max_incidence of its normal counts nothing, its floor neither: where a
            // wall runs along one side of the camera, the cone loses that side by the wall's own angle (from the map)
            #[cfg(test)]
            let plain = p.plain_range;
            #[cfg(not(test))]
            let plain = false;
            let grazing = !plain
                && hit.as_ref().is_some_and(|h| {
                    incidence_cos(g, (h.x + a.cos() * 1e-3, h.y + a.sin() * 1e-3), a, p.occupied_threshold)
                        .is_some_and(|c| c < p.max_incidence.cos())
                });
            if grazing {
                continue;
            }
            // the floor this ray crossed, to the wall or as far as a marker could be read
            let reach = hit.as_ref().map_or(along, |h| h.range.min(along)).min(lim);
            let step = 0.5 * g.meta.resolution;
            let (ca, sa) = (a.cos(), a.sin());
            let mut d = 0.0;
            let mut last = None;
            while d < reach {
                // half-cell steps: most land in the cell before
                let k = self.key(cx + d * ca, cy + d * sa);
                if last != Some(k) {
                    self.floor.insert(k);
                    last = Some(k);
                }
                d += step;
            }
            if let Some(hit) = hit {
                // step just inside the wall cell
                let (hx, hy) = (hit.x + a.cos() * 1e-3, hit.y + a.sin() * 1e-3);
                // A marker on the wall looks cos(incidence) narrower, like one range / cos further
                // away; `range` is how far a marker can be read head-on, so compare that.
                // no wall direction yet (a few cells of a box face in an early map): do not assume
                // head-on, a grazing pass would write the face off before the camera can read it
                let Some(cos_inc) = incidence_cos(g, (hx, hy), a, p.occupied_threshold) else {
                    continue;
                };
                #[cfg(test)]
                let cos_inc = if p.plain_range { 1.0 } else { cos_inc };
                if cos_inc < p.max_incidence.cos() || hit.range > p.reach(cos_inc) {
                    continue;
                }
                if !readable_in_image(hit.range, a - pose.2, p) || hit.range * (a - pose.2).cos() > blur_depth {
                    continue;
                }
                let k = self.key(hx, hy);
                self.seen.insert(k);
                *self.bins.entry(k).or_insert(0) |= 1u8 << bin_of(a);
                // the faces this ray looks at within max_incidence of their normal (the camera is on their side)
                let to_cam = a + std::f64::consts::PI;
                let looked = FACES.iter().enumerate().fold(0u8, |m, (s, &(_, _, n))| {
                    let off = (to_cam - n + std::f64::consts::PI).rem_euclid(std::f64::consts::TAU) - std::f64::consts::PI;
                    if off.abs() <= p.max_incidence { m | 1 << s } else { m }
                });
                *self.faces.entry(k).or_insert(0) |= looked;
            }
        }
    }

    /// outline of the floor the camera reads at `pose` (map frame): from the camera out to the reading range
    /// along each bearing, stopped where `update_turning` stops (a wall, a gap in it, an unmapped cell) and short
    /// of a wall seen too flat to read. For the
    /// viewers; an empty list when the camera is off the map
    pub fn reading_area(g: &Grid, pose: (f64, f64, f64), p: &CoverageParams) -> Vec<(f64, f64)> {
        let (cx, cy) = (pose.0 + p.cam_offset * pose.2.cos(), pose.1 + p.cam_offset * pose.2.sin());
        if g.world_to_cell(cx, cy).is_none() {
            return Vec::new();
        }
        const RAYS: usize = 48;
        let mut out = vec![(cx, cy)];
        for i in 0..=RAYS {
            let b = -p.half_fov + 2.0 * p.half_fov * i as f64 / RAYS as f64;
            let a = pose.2 + b;
            let mut d = view_limit(g, (cx, cy), a, p.ray_reach(b), p.occupied_threshold);
            // ends at a wall: only as far as a marker on it is read at this angle, a flat side wall far off is not
            let (hx, hy) = (cx + (d + 1e-3) * a.cos(), cy + (d + 1e-3) * a.sin());
            if g.world_to_cell(hx, hy).is_some_and(|c| g.get(c) >= p.occupied_threshold) {
                if let Some(cos_inc) = incidence_cos(g, (hx, hy), a, p.occupied_threshold) {
                    d = d.min(p.reach(cos_inc));
                }
            }
            out.push((cx + d * a.cos(), cy + d * a.sin()));
        }
        out.push((cx, cy));
        out
    }

    /// fog of war over `g` (same size and origin): -1 where the map is unknown, 0 where the camera has
    /// seen (floor in its cone up to the reading distance, walls by the incidence rule), 100 elsewhere
    pub fn fog(&self, g: &Grid, occupied_threshold: i8) -> Vec<i8> {
        let (w, h) = (g.meta.width, g.meta.height);
        let mut out = Vec::with_capacity((w * h) as usize);
        for y in 0..h {
            for x in 0..w {
                out.push(self.fog_at(g, Cell { x, y }, occupied_threshold));
            }
        }
        out
    }

    /// `fog` at one cell: for callers that only need a few cells (the node's lattice of unseen-floor dots
    /// computed the whole map's fog, 490k cells, every decision tick for ~3000 of them)
    pub fn fog_at(&self, g: &Grid, c: Cell, occupied_threshold: i8) -> i8 {
        let v = g.get(c);
        if v < 0 {
            return -1;
        }
        if self.res <= 0.0 {
            return 100;
        }
        let (px, py) = g.cell_to_world(c);
        let k = self.key(px, py);
        let seen = if v >= occupied_threshold { self.seen.contains(&k) && self.sides_seen(g, c, k) } else { self.floor.contains(&k) };
        if seen { 0 } else { 100 }
    }

    /// wall cells of `g` (occupied, next to free space), as (seen, not seen) by the camera, world xy
    pub fn wall_split(&self, g: &Grid, occupied_threshold: i8) -> (Points, Points) {
        let (w, h) = (g.meta.width as i64, g.meta.height as i64);
        let free = |c: Cell| (0..occupied_threshold).contains(&g.get(c));
        let (mut seen, mut unseen) = (Vec::new(), Vec::new());
        for y in 0..h {
            for x in 0..w {
                let c = Cell { x: x as u32, y: y as u32 };
                if g.get(c) < occupied_threshold {
                    continue;
                }
                let wall = [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)]
                    .iter()
                    .any(|(dx, dy)| g.cell_checked(x + dx, y + dy).is_some_and(free));
                if wall {
                    let pt = g.cell_to_world(c);
                    if self.is_seen(g, c) { seen.push(pt) } else { unseen.push(pt) }
                }
            }
        }
        (seen, unseen)
    }

    /// clusters of occupied cells that touch free space but were never seen, with a viewpoint for each
    pub fn views(&self, g: &Grid, robot: (f64, f64), p: &CoverageParams) -> Vec<View> {
        let (w, h) = (g.meta.width as usize, g.meta.height as usize);
        let free = |c: Cell| (0..p.occupied_threshold).contains(&g.get(c));
        let occ = |c: Cell| g.get(c) >= p.occupied_threshold;
        let mut want = vec![false; w * h];
        // the way each wanted cell's face points (normal toward the free side, in 8 bins of 45 deg): a cluster keeps
        // to one face. Clustered only by touch, a pillar's faces were one chunk round its corner, the view aimed at
        // the corner, saw each face at ~45 deg, and the face past the corner (lab sim, marker 723) was never aimed at
        let mut side = vec![0u8; w * h];
        let (plain, pieces) = match self.plain_walls(g, p) {
            Some((m, pc)) => (Some(m), pc),
            None => (None, Vec::new()),
        };
        let by_side = p.object_axis > 0.0;
        for y in 0..h {
            for x in 0..w {
                let c = Cell { x: x as u32, y: y as u32 };
                // boxes and pillars go by side below
                if !occ(c) || self.is_seen(g, c) || self.retired(g, c) || (by_side && plain.as_ref().is_some_and(|pl| !pl[g.index(c)])) {
                    continue;
                }
                if plain.as_ref().is_some_and(|pl| pl[g.index(c)]) && self.glanced.contains(&self.key_of(g, c)) {
                    continue;
                }
                let (mut fx, mut fy) = (0.0, 0.0);
                for (dx, dy) in [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)] {
                    if g.cell_checked(x as i64 + dx, y as i64 + dy).is_some_and(free) {
                        fx += dx as f64;
                        fy += dy as f64;
                        want[g.index(c)] = true;
                    }
                }
                if !want[g.index(c)] {
                    continue;
                }
                let normal = match wall_direction(g, g.cell_to_world(c), p.occupied_threshold) {
                    Some((wx, wy)) if (-wy * fx + wx * fy).abs() > 1e-9 => {
                        let k = if -wy * fx + wx * fy > 0.0 { 1.0 } else { -1.0 };
                        (-wy * k, wx * k)
                    }
                    _ => (fx, fy),
                };
                let bin = (normal.1.atan2(normal.0) / std::f64::consts::FRAC_PI_4).round() as i64;
                side[g.index(c)] = bin.rem_euclid(8) as u8;
            }
        }
        let clearance = Clearance::new(g, p);
        let mut seen = vec![false; w * h];
        let mut out = Vec::new();
        let mut q = VecDeque::new();
        for start in 0..w * h {
            if !want[start] || seen[start] {
                continue;
            }
            let mut members = Vec::new();
            seen[start] = true;
            q.push_back(start);
            while let Some(i) = q.pop_front() {
                members.push(i);
                let (x, y) = ((i % w) as i64, (i / w) as i64);
                for dy in -1..=1 {
                    for dx in -1..=1 {
                        if let Some(n) = g.cell_checked(x + dx, y + dy) {
                            let j = g.index(n);
                            if want[j] && !seen[j] && side[j] == side[i] {
                                seen[j] = true;
                                q.push_back(j);
                            }
                        }
                    }
                }
            }
            // a box face is short, its corners go to the next face: 3 cells do
            let min_cells = if plain.as_ref().is_some_and(|pl| !pl[members[0]]) { p.min_cluster_cells.min(3) } else { p.min_cluster_cells };
            if members.len() < min_cells {
                continue;
            }
            // bfs order keeps each chunk contiguous along the wall
            for chunk in members.chunks(p.max_cluster_cells.max(1)) {
                if chunk.len() < min_cells.min(members.len()) {
                    continue;
                }
                let pts: Vec<(f64, f64)> =
                    chunk.iter().map(|&i| g.cell_to_world(Cell { x: (i % w) as u32, y: (i / w) as u32 })).collect();
                let n = pts.len() as f64;
                let mid = (pts.iter().map(|p| p.0).sum::<f64>() / n, pts.iter().map(|p| p.1).sum::<f64>() / n);
                // aim at the chunk cell nearest its centroid, so the target is on the wall
                let c = *pts.iter().min_by(|a, b| d2(**a, mid).total_cmp(&d2(**b, mid))).unwrap();
                let rings = [p.standoff, p.standoff * 0.75, p.standoff * 1.4];
                if let Some(mut v) = viewpoint(g, &clearance, c, robot, chunk.len(), p, &rings, None, false) {
                    v.object = plain.as_ref().is_some_and(|pl| g.world_to_cell(c.0, c.1).is_some_and(|k| !pl[g.index(k)]));
                    out.push(v);
                }
            }
        }
        if by_side {
            for piece in &pieces {
                self.side_views(g, &clearance, piece, None, robot, p, &mut out);
            }
            if let Some(pl) = plain.as_ref() {
                for (bump, normal) in bumps(g, pl, p) {
                    self.side_views(g, &clearance, &bump, Some(normal), robot, p, &mut out);
                }
            }
        }
        out.sort_by(|a, b| (a.distance - 0.2 * a.cells as f64 * g.meta.resolution)
            .total_cmp(&(b.distance - 0.2 * b.cells as f64 * g.meta.resolution)));
        out
    }

    /// floor the camera never swept, per `floor_square` square with at least `floor_min_cells` such cells, with a
    /// viewpoint looking at the unseen cell nearest the square's unseen centroid. `cells` = unseen cells
    pub fn floor_views(&self, g: &Grid, robot: (f64, f64), p: &CoverageParams) -> Vec<View> {
        if p.floor_square <= 0.0 || self.res <= 0.0 {
            return Vec::new();
        }
        let step = ((p.floor_square / g.meta.resolution).round() as u32).max(2);
        let clearance = Clearance::new(g, p);
        let mut out = Vec::new();
        for by in (0..g.meta.height).step_by(step as usize) {
            for bx in (0..g.meta.width).step_by(step as usize) {
                let mut unseen = Vec::new();
                for y in by..(by + step).min(g.meta.height) {
                    for x in bx..(bx + step).min(g.meta.width) {
                        let c = Cell { x, y };
                        if (0..p.occupied_threshold).contains(&g.get(c)) && self.fog_at(g, c, p.occupied_threshold) == 100 {
                            unseen.push(g.cell_to_world(c));
                        }
                    }
                }
                if unseen.len() < p.floor_min_cells.max(1) {
                    continue;
                }
                let n = unseen.len() as f64;
                let mid = (unseen.iter().map(|p| p.0).sum::<f64>() / n, unseen.iter().map(|p| p.1).sum::<f64>() / n);
                let c = *unseen.iter().min_by(|a, b| d2(**a, mid).total_cmp(&d2(**b, mid))).unwrap();
                // floor is read anywhere in the cone up to the camera's range: stand well inside it
                let r = p.view_range();
                let rings = [0.5 * r, 0.35 * r, 0.7 * r];
                if let Some(v) = viewpoint(g, &clearance, c, robot, unseen.len(), p, &rings, None, true) {
                    out.push(v);
                }
            }
        }
        out
    }

    /// heading to turn to on the spot: what the camera would cover from `pose` by turning alone (line of sight, within
    /// its reading range), summed over a camera-wide window. Rays every 1.7 deg; on each an unseen wall hit scores
    /// LOOK_WALL and unswept floor 1 per 0.2 m, so a wall in reach is not drowned by open floor (markers are on walls).
    /// The best window outside the current view, with its score
    pub fn look_turn(&self, g: &Grid, pose: (f64, f64, f64), p: &CoverageParams) -> Option<(f64, usize)> {
        self.look_turn_toward(g, pose, None, p)
    }

    /// `look_turn`, only among headings that add at most `max_extra` rad of turning to a turn the robot makes to
    /// heading `toward` anyway (turn there, then on to `toward`, against turning straight to `toward`)
    pub fn look_turn_toward(
        &self,
        g: &Grid,
        pose: (f64, f64, f64),
        toward: Option<(f64, f64)>,
        p: &CoverageParams,
    ) -> Option<(f64, usize)> {
        if self.res <= 0.0 || p.half_fov <= 0.0 {
            return None;
        }
        const BINS: usize = 72;
        let bin = std::f64::consts::TAU / BINS as f64;
        let mut score = [0usize; BINS];
        let res = g.meta.resolution;
        for (i, s) in score.iter_mut().enumerate() {
            for sub in 0..3 {
                let a = (i as f64 + (sub as f64 + 0.5) / 3.0) * bin;
                let (dx, dy) = (a.cos(), a.sin());
                let hit = g.raycast(pose.0, pose.1, dx, dy, p.range, p.occupied_threshold);
                let reach = hit.as_ref().map_or(p.range, |h| h.range.min(p.range));
                let mut d = p.min_view_depth.max(0.3);
                while d < reach {
                    if let Some(c) = g.world_to_cell(pose.0 + dx * d, pose.1 + dy * d)
                        && self.fog_at(g, c, p.occupied_threshold) == 100
                    {
                        *s += 1;
                    }
                    d += LOOK_FLOOR_STEP;
                }
                // only a wall the camera could read from here: the seen rule's angle and range, or the turn
                // faced a wall it would see edge-on
                if let Some(h) = hit
                    && let Some(c) = g.world_to_cell(h.x + dx * 0.5 * res, h.y + dy * 0.5 * res)
                    && !self.is_seen(g, c)
                    && wall_direction(g, (h.x + dx * 1e-3, h.y + dy * 1e-3), p.occupied_threshold)
                        .map(|(wx, wy)| (dx * wy - dy * wx).abs())
                        .is_some_and(|cos_inc| cos_inc >= p.max_incidence.cos() && h.range <= p.reach(cos_inc))
                {
                    *s += LOOK_WALL;
                }
            }
        }
        let w = ((2.0 * p.half_fov / bin).round() as usize).clamp(1, BINS);
        let wrap = |a: f64| a.sin().atan2(a.cos());
        let extra = |yaw: f64| {
            toward.map_or(0.0, |(to, _)| wrap(yaw - pose.2).abs() + wrap(to - yaw).abs() - wrap(to - pose.2).abs())
        };
        let (mut best, mut best_at) = (0usize, 0usize);
        for start in 0..BINS {
            if toward.is_some_and(|(_, max)| extra((start as f64 + w as f64 / 2.0) * bin) > max) {
                continue;
            }
            let sum: usize = (0..w).map(|k| score[(start + k) % BINS]).sum();
            if sum > best {
                (best, best_at) = (sum, start);
            }
        }
        let yaw = (best_at as f64 + w as f64 / 2.0) * bin;
        let off = (yaw - pose.2).sin().atan2((yaw - pose.2).cos()).abs();
        (best > 0 && off > p.half_fov).then_some((yaw.sin().atan2(yaw.cos()), best))
    }

    /// post-mapping patrol for ArUco markers: a wall cell seen from fewer than `PATROL_COVERED_BINS`
    /// directions, viewed from one of its unseen bins at marker reading distance. Cells are ranked by
    /// fewest bins, then farthest from the unconfirmed marker hints `markers`, then farthest from `from`.
    /// `skip` drops cells on cooldown or in a ban zone.
    pub fn patrol_view(
        &self,
        g: &Grid,
        robot: (f64, f64),
        from: (f64, f64),
        markers: &[(f64, f64)],
        skip: &dyn Fn((f64, f64)) -> bool,
        p: &CoverageParams,
    ) -> Option<View> {
        let (w, h) = (g.meta.width as usize, g.meta.height as usize);
        let free = |c: Cell| (0..p.occupied_threshold).contains(&g.get(c));
        // (bins, distance to nearest marker hint, cell, world point)
        let mut cands: Vec<(u8, f64, Cell, (f64, f64))> = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let c = Cell { x: x as u32, y: y as u32 };
                if g.get(c) < p.occupied_threshold {
                    continue;
                }
                let touches_free = [(1i64, 0i64), (-1, 0), (0, 1), (0, -1)]
                    .iter()
                    .any(|(dx, dy)| g.cell_checked(x as i64 + dx, y as i64 + dy).is_some_and(free));
                if !touches_free {
                    continue;
                }
                let pt = g.cell_to_world(c);
                let bins = self.bins_seen(g, c);
                if bins >= PATROL_COVERED_BINS || skip(pt) {
                    continue;
                }
                let near = markers.iter().map(|m| d2(*m, pt)).fold(f64::INFINITY, f64::min).sqrt();
                cands.push((bins, near, c, pt));
            }
        }
        // fewest bins first; then the wall farthest from the unconfirmed hints; then farthest from `from`
        cands.sort_by(|a, b| {
            a.0.cmp(&b.0)
                .then(b.1.total_cmp(&a.1))
                .then(d2(b.3, from).total_cmp(&d2(a.3, from)))
        });
        let clearance = Clearance::new(g, p);
        for (_, _, c, pt) in cands.into_iter().take(PATROL_TRIES) {
            for k in self.unseen_bins(g, c) {
                let toward = (k as f64 + 0.5) * std::f64::consts::FRAC_PI_4;
                if let Some(v) = viewpoint(g, &clearance, pt, robot, 1, p, &patrol_rings(p), Some(toward), false) {
                    return Some(v);
                }
            }
        }
        None
    }
}

/// a wall cell with this many direction bins seen counts as covered for the marker patrol
pub const PATROL_COVERED_BINS: u8 = 3;
/// wall cells the patrol tries for a viewpoint before giving up for this tick
const PATROL_TRIES: usize = 50;

/// patrol viewpoint rings: marker reading distance (80 % and 90 % of `range`), never closer than the
/// view standoff; empty when the standoff already is past the reading distance
fn patrol_rings(p: &CoverageParams) -> Vec<f64> {
    [0.8, 0.9].iter().map(|f| f * p.view_range()).filter(|r| *r >= p.standoff).collect()
}

/// unit direction along the wall at `pt`: principal axis of the occupied cells within 2 cells.
/// None if too few cells to tell (a single post).
/// cos of the angle between a ray heading `a` and the normal of the wall it hits at `pt`. Along a wall the 5x5 fit of
/// `wall_direction` is clearly long and gives the surface; round a pillar or a corner it is round and its axis
/// arbitrary (a 0.15 m pillar's west face read as edge-on from the west), so the cell's faces give it there
fn incidence_cos(g: &Grid, pt: (f64, f64), a: f64, occupied: i8) -> Option<f64> {
    let (wx, wy, elongated) = wall_axis(g, pt, occupied)?;
    if elongated {
        return Some((a.cos() * wy - a.sin() * wx).abs());
    }
    let c = g.world_to_cell(pt.0, pt.1)?;
    (0..4)
        .filter(|&s| is_face(g, c, s, occupied))
        .map(|s| {
            let n = FACES[s].2;
            -(a.cos() * n.cos() + a.sin() * n.sin())
        })
        .filter(|&v| v > 0.0)
        .max_by(|x, y| x.total_cmp(y))
        .or(Some((a.cos() * wy - a.sin() * wx).abs()))
}

fn wall_direction(g: &Grid, pt: (f64, f64), occupied: i8) -> Option<(f64, f64)> {
    wall_axis(g, pt, occupied).map(|(x, y, _)| (x, y))
}

/// major axis of the occupied cells in the 5x5 window round `pt`, and whether it is clearly longer than wide
fn wall_axis(g: &Grid, pt: (f64, f64), occupied: i8) -> Option<(f64, f64, bool)> {
    let c = g.world_to_cell(pt.0, pt.1)?;
    let mut pts = Vec::with_capacity(25);
    for dy in -2..=2i64 {
        for dx in -2..=2i64 {
            if let Some(n) = g.cell_checked(c.x as i64 + dx, c.y as i64 + dy)
                && g.get(n) >= occupied
            {
                pts.push((dx as f64, dy as f64));
            }
        }
    }
    if pts.len() < 3 {
        return None;
    }
    let n = pts.len() as f64;
    let (mx, my) = (pts.iter().map(|p| p.0).sum::<f64>() / n, pts.iter().map(|p| p.1).sum::<f64>() / n);
    let (mut sxx, mut syy, mut sxy) = (0.0, 0.0, 0.0);
    for (x, y) in pts {
        sxx += (x - mx) * (x - mx);
        syy += (y - my) * (y - my);
        sxy += (x - mx) * (y - my);
    }
    // major axis angle of the 2x2 covariance, and its eigenvalues: a wall's band is long, a block round
    let th = 0.5 * (2.0 * sxy).atan2(sxx - syy);
    let (mean, diff) = ((sxx + syy) / 2.0, (((sxx - syy) / 2.0).powi(2) + sxy * sxy).sqrt());
    let (major, minor) = (mean + diff, mean - diff);
    Some((th.cos(), th.sin(), minor < 0.5 * major))
}

/// face `s` of FACES of cell `c` is a surface: the cell is a wall, free space lies past that face, and a neighbour
/// along the face shows the same face. One cell alone is a step of a diagonal wall in the grid, not a surface
/// cells: a free cell with walls this close on both sides of the ray is a hole in a wall, not a way through
/// (doors are 0.7 m and more)
const SQUEEZE_CELLS: i64 = 2;
/// cells: a corner squeezes the ray just before its wall, the hit still counts this close
const LIMIT_SLACK_CELLS: f64 = 3.0;

/// m along the ray from `from` at angle `a` the camera sees, up to `max`: it stops at an unknown or occupied cell
/// and where the ray squeezes through a gap of a few cells
fn view_limit(g: &Grid, from: (f64, f64), a: f64, max: f64, occupied: i8) -> f64 {
    let res = g.meta.resolution;
    let (dx, dy) = (a.cos(), a.sin());
    let wall = |x: f64, y: f64| g.world_to_cell(x, y).is_some_and(|c| g.get(c) >= occupied);
    let mut d = 0.0;
    while d < max {
        let (x, y) = (from.0 + d * dx, from.1 + d * dy);
        let Some(c) = g.world_to_cell(x, y) else { return d };
        let v = g.get(c);
        if v < 0 || v >= occupied {
            return d;
        }
        if d > SQUEEZE_CELLS as f64 * res {
            let side = |sgn: f64| {
                for k in 1..=SQUEEZE_CELLS {
                    if wall(x - sgn * k as f64 * res * dy, y + sgn * k as f64 * res * dx) {
                        return true;
                    }
                }
                false
            };
            if side(1.0) && side(-1.0) {
                return d;
            }
        }
        d += 0.5 * res;
    }
    max
}

fn is_face(g: &Grid, c: Cell, s: usize, occupied: i8) -> bool {
    let at = |x: i64, y: i64| g.cell_checked(x, y).map(|n| g.get(n));
    let (dx, dy, _) = FACES[s];
    let exposed = |x: i64, y: i64| {
        at(x, y).is_some_and(|v| v >= occupied) && at(x + dx, y + dy).is_some_and(|v| (0..occupied).contains(&v))
    };
    let (x, y) = (c.x as i64, c.y as i64);
    if !exposed(x, y) {
        return false;
    }
    // the exposed run along the face, both ways, up to FACE_MIN_CELLS
    let run = |sx: i64, sy: i64| (1..FACE_MIN_CELLS as i64).take_while(|&k| exposed(x + k * sx, y + k * sy)).count();
    1 + run(-dy, dx) + run(dy, -dx) >= FACE_MIN_CELLS
}

/// cells a face must run for to need its own view: a slab's 0.25 m end is 6 at 0.04 m, the riser of a step in a
/// SLAM wall 2-3. With 2 a wall's risers needed views from along the wall and stayed unseen in walls the camera had
/// covered, and the tour went back for them (lab sim)
const FACE_MIN_CELLS: usize = 4;

fn d2(a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)
}

/// free, clear point about `standoff` from target with line of sight to it, nearest to robot.
/// `toward` (rad) limits the points to within 45 degrees of that bearing from the target.
/// Is a cell at least `min_clearance` from every occupied or unknown cell? The answer a full-map distance
/// field gives (centre to centre, rounded to f32 the same way, cells outside the map never block), from the
/// disc of offsets closer than that, nearest first: `views` only asks it for a few hundred candidate cells,
/// where building the field cost 3.7 ms per decision.
struct Clearance<'a> {
    g: &'a Grid,
    thr: i8,
    offsets: Vec<(i64, i64)>,
}

impl<'a> Clearance<'a> {
    fn new(g: &'a Grid, p: &CoverageParams) -> Self {
        let res = g.meta.resolution;
        let r = (p.min_clearance / res).ceil() as i64 + 1;
        let mut offsets: Vec<(i64, i64)> = (-r..=r)
            .flat_map(|dy| (-r..=r).map(move |dx| (dx, dy)))
            .filter(|&(dx, dy)| ((((dx * dx + dy * dy) as f64).sqrt() * res) as f32 as f64) < p.min_clearance)
            .collect();
        offsets.sort_by_key(|&(dx, dy)| dx * dx + dy * dy);
        Self { g, thr: p.occupied_threshold, offsets }
    }

    fn is_clear(&self, c: Cell) -> bool {
        let (x, y) = (c.x as i64, c.y as i64);
        !self.offsets.iter().any(|&(dx, dy)| {
            self.g
                .cell_checked(x + dx, y + dy)
                .is_some_and(|n| {
                    let v = self.g.get(n);
                    v >= self.thr || v == tb4_core::grid::UNKNOWN
                })
        })
    }
}

#[allow(clippy::too_many_arguments)]
fn viewpoint(
    g: &Grid,
    clearance: &Clearance,
    target: (f64, f64),
    robot: (f64, f64),
    cells: usize,
    p: &CoverageParams,
    rings: &[f64],
    toward: Option<f64>,
    floor: bool,
) -> Option<View> {
    // a wall view must be able to count: the seen rule takes a wall cell only within max_incidence of its normal and
    // range * cos(incidence) away. The nearest spot with a clear line was often edge-on to a pillar's side face; the
    // view was "visited" and the face never seen (lab sim, marker on a pillar face). Spots facing the wall
    // (VIEW_FACING) first, then any the seen rule takes
    let along = if floor { None } else { wall_direction(g, target, p.occupied_threshold) };
    for min_cos in [VIEW_FACING.cos(), p.max_incidence.cos()] {
        if let Some(v) = viewpoint_facing(g, clearance, target, robot, cells, p, rings, toward, floor, along, min_cos) {
            return Some(v);
        }
        if along.is_none() {
            break;
        }
    }
    None
}

/// rad off a wall's normal a view is first looked for within
const VIEW_FACING: f64 = 0.8;

#[allow(clippy::too_many_arguments)]
fn viewpoint_facing(
    g: &Grid,
    clearance: &Clearance,
    target: (f64, f64),
    robot: (f64, f64),
    cells: usize,
    p: &CoverageParams,
    rings: &[f64],
    toward: Option<f64>,
    floor: bool,
    along: Option<(f64, f64)>,
    min_cos: f64,
) -> Option<View> {
    let meta: GridMeta = g.meta;
    let mut best: Option<View> = None;
    for &ring in rings {
        // never closer to the wall than the minimum view standoff, whatever the ring asks for
        let ring = ring.max(p.view_min_standoff);
        for k in 0..24 {
            let a = k as f64 * std::f64::consts::TAU / 24.0;
            if let Some(t) = toward && (a - t).sin().atan2((a - t).cos()).abs() > std::f64::consts::FRAC_PI_4 {
                continue;
            }
            let (x, y) = (target.0 + ring * a.cos(), target.1 + ring * a.sin());
            let Some(c) = g.world_to_cell(x, y) else { continue };
            if !(0..p.occupied_threshold).contains(&g.get(c)) || !clearance.is_clear(c) {
                continue;
            }
            let (dx, dy) = (target.0 - x, target.1 - y);
            let d = dx.hypot(dy);
            if let Some((wx, wy)) = along {
                let cos_inc = ((dx * wy - dy * wx) / d).abs();
                if cos_inc < min_cos || d > p.reach(cos_inc) {
                    continue;
                }
            }
            match g.raycast(x, y, dx, dy, d + meta.resolution * 2.0, p.occupied_threshold) {
                Some(hit) if hit.range >= d - 3.0 * meta.resolution => {}
                // a floor target is no wall: nothing may stand in the way up to it
                None if floor => {}
                _ => continue,
            }
            let dist = (x - robot.0).hypot(y - robot.1);
            if best.as_ref().is_none_or(|b| dist < b.distance) {
                best = Some(View { x, y, yaw: dy.atan2(dx), target, cells, distance: dist, floor, object: false });
            }
        }
        if best.is_some() {
            break;
        }
    }
    best
}

/// look_turn: score of an unseen wall hit on one ray, and the floor sample step (m)
const LOOK_WALL: usize = 6;
const LOOK_FLOOR_STEP: f64 = 0.2;

impl CoverageParams {
    /// m, how far a marker reads at this cos of the incidence
    pub fn reach(&self, cos_inc: f64) -> f64 {
        self.range * cos_inc.powf(self.incidence_power)
    }

    /// m, how far the camera reads along a ray `bearing` rad off its axis: the rhombus, or `range`
    pub fn ray_reach(&self, bearing: f64) -> f64 {
        if self.rhombus_tip <= self.rhombus_wide || self.rhombus_wide <= 0.0 {
            return self.range;
        }
        let w = self.rhombus_wide * self.half_fov.tan();
        let t = bearing.abs().tan();
        // along the axis where the ray leaves the far edge, (wide, w) to (tip, 0)
        let x = w * self.rhombus_tip / (w + t * (self.rhombus_tip - self.rhombus_wide));
        (x / bearing.cos()).min(self.range)
    }

    /// m, the distance view rings stand against: 0.75 of the rhombus tip, `range` without one
    pub fn view_range(&self) -> f64 {
        if self.rhombus_tip > 0.0 { (0.75 * self.rhombus_tip).min(self.range) } else { self.range }
    }

    /// the explorer node's camera coverage (team7.yaml `explorer`, camera_* and view_* keys, same defaults)
    pub fn from_params(p: &impl tb4_core::ParamGet) -> Self {
        CoverageParams {
            half_fov: p.f64("camera_half_fov", 0.52),
            range: p.f64("camera_range", 2.5),
            standoff: p.f64("view_standoff", 1.6),
            view_min_standoff: p.f64("view_min_standoff", 0.6),
            max_cluster_cells: p.i64("view_max_cells", 32) as usize,
            max_incidence: p.f64("camera_max_incidence", 1.05),
            incidence_power: p.f64("camera_incidence_power", 1.0),
            rhombus_wide: p.f64("camera_rhombus_wide", 0.0),
            rhombus_tip: p.f64("camera_rhombus_tip", 0.0),
            plain_wall_length: p.f64("plain_wall_length", 0.0),
            glance_range: p.f64("glance_range", 4.0),
            glance_incidence: p.f64("glance_incidence", 1.2),
            object_axis: p.f64("object_axis", 0.0),
            object_min_cells: p.i64("object_min_cells", 12) as usize,
            bump_depth: p.f64("bump_depth", 0.0),
            bump_window: p.f64("bump_window", 1.0),
            bump_min_cells: p.i64("bump_min_cells", 15) as usize,

            // near-wall rule: a marker must fit in the image (image half fov from camera_info); 0 = off
            marker_half_width: p.f64("camera_marker_half_width", 0.0),
            min_view_depth: p.f64("camera_min_depth", 0.0),
            exposure: p.f64("camera_exposure", 0.0),
            max_turn_rate: p.f64("camera_max_turn_rate", 0.0),
            floor_square: p.f64("floor_view_square", 0.0),
            floor_min_cells: p.i64("floor_view_min_cells", 300) as usize,
            ..CoverageParams::default()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cell_bits_match_a_hash_set() {
        let mut bits = CellBits::default();
        let mut set = std::collections::HashSet::new();
        // a walk that grows the bitmap in every direction, with repeats
        let mut k = (0i64, 0i64);
        for i in 0..5000i64 {
            k = (k.0 + (i * 7919 % 5) - 2, k.1 + (i * 104729 % 7) - 3);
            assert_eq!(bits.insert(k), set.insert(k), "insert {k:?}");
            assert!(bits.contains(&k));
        }
        assert_eq!(bits.len(), set.len());
        for x in -400..400 {
            for y in (-400..400).step_by(7) {
                assert_eq!(bits.contains(&(x, y)), set.contains(&(x, y)), "contains {x},{y}");
            }
        }
        assert!(!CellBits::default().contains(&(0, 0)));
    }

    #[test]
    fn a_pillar_seen_from_two_sides_keeps_its_other_faces_unseen() {
        let p = CoverageParams::default();
        // 0.2 and 0.32 m; a 3-cell (0.12 m) pillar is under FACE_MIN_CELLS, map noise, and counts as plain wall
        for side in [5u32, 8] {
            let mut g = room();
            let (x0, y0) = (60u32, 40u32);
            for x in x0..x0 + side {
                for y in y0..y0 + side {
                    g.set(Cell { x, y }, 100);
                }
            }
            let (cx, cy) = g.cell_to_world(Cell { x: x0 + side / 2, y: y0 + side / 2 });
            let mut c = Coverage::new();
            // from the west and from the south only, 1.2 m off, a few headings each
            for k in -2..=2 {
                let d = k as f64 * 0.15;
                c.update(&g, (cx - 1.2, cy + d * 0.5, d), &p);
                c.update(&g, (cx + d * 0.5, cy - 1.2, std::f64::consts::FRAC_PI_2 + d), &p);
            }
            let free = |x: u32, y: u32| g.get(Cell { x, y }) == 0;
            let (mut east, mut north, mut east_seen, mut north_seen) = (0, 0, 0, 0);
            for x in x0..x0 + side {
                for y in y0..y0 + side {
                    let cell = Cell { x, y };
                    let seen = c.fog_at(&g, cell, p.occupied_threshold) == 0;
                    if free(x + 1, y) {
                        east += 1;
                        east_seen += seen as usize;
                    }
                    if free(x, y + 1) {
                        north += 1;
                        north_seen += seen as usize;
                    }
                }
            }
            assert!(east > 0 && north > 0);
            assert_eq!((east_seen, north_seen), (0, 0), "pillar {side} cells: east {east_seen}/{east}, north {north_seen}/{north}");
            // and the faces it looked at count
            let west_seen = (y0..y0 + side).filter(|&y| c.fog_at(&g, Cell { x: x0, y }, p.occupied_threshold) == 0).count();
            assert!(west_seen as u32 >= side - 1, "pillar {side}: west face {west_seen}/{side}");
        }
    }

    #[test]
    fn a_step_in_a_wall_is_no_face_but_a_slab_end_is() {
        let p = CoverageParams::default();
        let mut g = room();
        // a south wall with a 2-cell step up at x = 60: wall rows y 10 (x < 60) and y 10..12 (x >= 60)
        for x in 20..100u32 {
            g.set(Cell { x, y: 10 }, 100);
            if x >= 60 {
                g.set(Cell { x, y: 11 }, 100);
                g.set(Cell { x, y: 12 }, 100);
            }
        }
        // the riser at x = 60 faces west (face 2) and is 2 cells tall
        assert!(!is_face(&g, Cell { x: 60, y: 11 }, 2, p.occupied_threshold));
        // the wall's top runs on: a face
        assert!(is_face(&g, Cell { x: 40, y: 10 }, 1, p.occupied_threshold));
        // a 6-cell slab end is
        let mut g = room();
        for x in 50..56u32 {
            for y in 30..50u32 {
                g.set(Cell { x, y }, 100);
            }
        }
        assert!(is_face(&g, Cell { x: 52, y: 30 }, 3, p.occupied_threshold));
    }

    /// 6 x 4 m room, walls 1 cell thick, all known
    fn room() -> Grid {
        let meta = GridMeta { width: 120, height: 80, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 0);
        for x in 0..120 {
            g.set(Cell { x, y: 0 }, 100);
            g.set(Cell { x, y: 79 }, 100);
        }
        for y in 0..80 {
            g.set(Cell { x: 0, y }, 100);
            g.set(Cell { x: 119, y }, 100);
        }
        g
    }

    #[test]
    fn unswept_floor_gets_views_until_the_camera_has_seen_it() {
        let g = room();
        let p = CoverageParams { floor_square: 1.5, floor_min_cells: 300, ..CoverageParams::default() };
        let mut c = Coverage::new();
        // looking at one wall only: most of the floor is still unswept
        c.update(&g, (1.0, 2.0, std::f64::consts::PI), &p);
        let before = c.floor_views(&g, (1.0, 2.0), &p);
        assert!(before.len() >= 4, "{} floor views", before.len());
        for v in &before {
            assert!(c.fog_at(&g, g.world_to_cell(v.target.0, v.target.1).unwrap(), p.occupied_threshold) == 100);
        }
        // a full turn at a few spots sweeps it
        for x in [1.0, 2.5, 4.0, 5.2] {
            for y in [1.0, 2.0, 3.0] {
                for k in 0..12 {
                    c.update(&g, (x, y, k as f64 * std::f64::consts::TAU / 12.0), &p);
                }
            }
        }
        assert!(c.floor_views(&g, (1.0, 2.0), &p).is_empty());
        // off by default
        assert!(c.floor_views(&g, (1.0, 2.0), &CoverageParams::default()).is_empty());
    }

    #[test]
    fn a_turn_on_the_spot_goes_toward_the_unseen_wall_in_reach() {
        let g = room();
        let p = CoverageParams { range: 1.2, ..CoverageParams::default() };
        let mut c = Coverage::new();
        // in the bottom right corner, looking west: the right and bottom walls 0.6 m away are unseen
        let pose = (5.3, 0.6, std::f64::consts::PI);
        c.update(&g, pose, &p);
        let (yaw, first) = c.look_turn(&g, pose, &p).expect("a look turn");
        let off = (yaw - pose.2).sin().atan2((yaw - pose.2).cos()).abs();
        assert!(off > p.half_fov, "turn of {off:.2} rad stays in the current view");
        // toward the corner: east to south
        assert!((-std::f64::consts::FRAC_PI_2 - 0.6..=0.6).contains(&yaw), "yaw {yaw:.2}");
        // looking there, what is left in reach scores less
        c.update(&g, (pose.0, pose.1, yaw), &p);
        assert!(c.look_turn(&g, (pose.0, pose.1, yaw), &p).is_none_or(|(_, s)| s < first));
        // a full turn leaves nothing to turn to
        for k in 0..24 {
            c.update(&g, (pose.0, pose.1, k as f64 * std::f64::consts::TAU / 24.0), &p);
        }
        assert!(c.look_turn(&g, pose, &p).is_none_or(|(_, s)| s < first / 10), "{:?}", c.look_turn(&g, pose, &p));
    }

    #[test]
    fn a_glance_on_the_way_only_turns_where_the_robot_turns_anyway() {
        use std::f64::consts::{FRAC_PI_2, PI};
        let g = room();
        let p = CoverageParams { range: 1.2, ..CoverageParams::default() };
        let mut c = Coverage::new();
        // bottom right corner, looking west: the unseen corner is east to south
        let pose = (5.3, 0.6, PI);
        c.update(&g, pose, &p);
        let wrap = |a: f64| a.sin().atan2(a.cos());
        // heading on west: the corner is a turn round, no glance
        assert!(c.look_turn_toward(&g, pose, Some((PI, 0.5)), &p).is_none());
        // heading on south: a turn the robot makes anyway passes the corner, so the glance is taken on the way
        let (yaw, _) = c.look_turn_toward(&g, pose, Some((-FRAC_PI_2, 0.5)), &p).expect("a glance");
        let extra = wrap(yaw - pose.2).abs() + wrap(-FRAC_PI_2 - yaw).abs() - wrap(-FRAC_PI_2 - pose.2).abs();
        assert!(extra <= 0.5 + 1e-9, "yaw {yaw:.2} adds {extra:.2} rad");
        // no limit: the plain look turn
        assert_eq!(c.look_turn_toward(&g, pose, None, &p), c.look_turn(&g, pose, &p));
    }

    #[test]
    fn a_wall_along_one_side_narrows_the_cone_on_that_side() {
        let g = room();
        let p = CoverageParams { range: 2.0, ..CoverageParams::default() };
        let mut c = Coverage::new();
        // driving east 0.3 m from the south wall: the rays to the right meet that wall almost sideways
        let pose = (1.0, 0.3, 0.0);
        c.update(&g, pose, &p);
        let fog = |x: f64, y: f64| c.fog_at(&g, g.world_to_cell(x, y).unwrap(), p.occupied_threshold);
        assert_eq!(fog(1.9, 0.3), 0, "floor straight ahead is seen");
        // the sliver by the wall on the right, inside the flat cone: its rays end on the wall at > 60 deg
        assert_eq!(fog(1.9, 0.08), 100, "floor along the grazed wall is not");
        assert!(!c.is_seen(&g, g.world_to_cell(1.9, 0.0).unwrap()), "nor the wall");
    }

    #[test]
    fn cells_retired_round_a_reached_view_are_not_targeted_again() {
        let g = room();
        let p = CoverageParams { range: 1.2, ..CoverageParams::default() };
        let mut c = Coverage::new();
        // any update sets the resolution; this one looks at a corner and leaves most walls unseen
        c.update(&g, (0.5, 0.5, 3.9), &p);
        let t = c.views(&g, (3.0, 2.0), &p)[0].target;
        let v0 = c.views(&g, (3.0, 2.0), &p)[0].clone();
        c.retire_near(&g, (v0.x, v0.y), t, 0.45, p.occupied_threshold);
        let again: Vec<_> = c.views(&g, (3.0, 2.0), &p).into_iter().filter(|v| d2(v.target, t) < 0.3 * 0.3).collect();
        assert!(again.is_empty(), "targeted again near ({:.2}, {:.2}): {:?}", t.0, t.1, again.iter().map(|v| v.target).collect::<Vec<_>>());
    }

    #[test]
    fn retiring_round_a_pillar_face_keeps_the_face_round_the_corner() {
        let mut g = room();
        for x in 40..48u32 {
            for y in 68..80u32 {
                g.set(Cell { x, y }, 100);
            }
        }
        let p = CoverageParams { range: 1.2, ..CoverageParams::default() };
        let mut c = Coverage::new();
        c.update(&g, (0.5, 0.5, 3.9), &p);
        let x_east = g.cell_to_world(Cell { x: 47, y: 72 }).0;
        let y_south = g.cell_to_world(Cell { x: 44, y: 68 }).1;
        let vs = c.views(&g, (1.5, 3.0), &p);
        // the south face's view, its target near the corner, then retire round it
        let south = vs.iter().filter(|v| (v.target.1 - y_south).abs() < 1e-6).max_by(|a, b| a.target.0.total_cmp(&b.target.0)).expect("south face view").clone();
        c.retire_near(&g, (south.x, south.y), south.target, 0.45, p.occupied_threshold);
        let east = c.views(&g, (1.5, 3.0), &p).into_iter().any(|v| (v.target.0 - x_east).abs() < 1e-6);
        assert!(east, "the east face still gets a view");
    }

    #[test]
    fn each_face_of_a_pillar_gets_its_own_view() {
        // the pillar of the test below, free on its south, west and east sides
        let mut g = room();
        for x in 40..48u32 {
            for y in 68..80u32 {
                g.set(Cell { x, y }, 100);
            }
        }
        let p = CoverageParams { range: 1.2, ..CoverageParams::default() };
        let vs = Coverage::new().views(&g, (1.5, 3.0), &p);
        let x_east = g.cell_to_world(Cell { x: 47, y: 72 }).0;
        // a view aimed at the east face (target on its column, below the corner), looking west at it
        let east = vs.iter().find(|v| (v.target.0 - x_east).abs() < 1e-6 && v.target.1 > g.cell_to_world(Cell { x: 47, y: 69 }).1);
        let v = east.unwrap_or_else(|| panic!("no view aimed at the east face: {:?}", vs.iter().map(|v| v.target).collect::<Vec<_>>()));
        let off = (v.yaw - std::f64::consts::PI).sin().atan2((v.yaw - std::f64::consts::PI).cos()).abs();
        assert!(off <= VIEW_FACING + 1e-9, "east face view yaw {:.2}", v.yaw);
    }

    #[test]
    fn a_view_of_a_pillar_side_face_looks_at_it_not_along_it() {
        // a 0.4 x 0.6 m pillar on the north wall of the room; target the middle of its east face
        let mut g = room();
        for x in 40..48u32 {
            for y in 68..80u32 {
                g.set(Cell { x, y }, 100);
            }
        }
        let p = CoverageParams { range: 1.2, ..CoverageParams::default() };
        let face = g.cell_to_world(Cell { x: 47, y: 72 });
        let clearance = Clearance::new(&g, &p);
        let rings = [p.standoff, p.standoff * 0.75, p.standoff * 1.4];
        // the robot comes along the north wall from the west, past the pillar's front
        let v = viewpoint(&g, &clearance, face, (1.5, 3.0), 10, &p, &rings, None, false).expect("a view");
        let (dx, dy) = (face.0 - v.x, face.1 - v.y);
        let off = dy.atan2(-dx).abs();
        assert!(off <= VIEW_FACING + 1e-9, "view at ({:.2}, {:.2}) is {off:.2} rad off the face normal", v.x, v.y);
        // and the camera there counts the face as seen
        let mut c = Coverage::new();
        c.update(&g, (v.x - p.cam_offset * v.yaw.cos(), v.y - p.cam_offset * v.yaw.sin(), v.yaw), &p);
        assert!(c.is_seen(&g, Cell { x: 47, y: 72 }), "face not seen from the view");
    }

    /// wall cells (x = 5.95 m, the right wall) seen from a camera `d` m in front of it, facing it, as y values
    fn seen_on_right_wall(d: f64, p: &CoverageParams) -> Vec<f64> {
        seen_on_right_wall_turning(d, 0.0, p)
    }

    fn seen_on_right_wall_turning(d: f64, turn_rate: f64, p: &CoverageParams) -> Vec<f64> {
        let g = room();
        let mut cov = Coverage::new();
        // camera at 5.95 - d (the base sits cam_offset behind it), looking +x at y = 2.0
        cov.update_turning(&g, (5.95 - d - p.cam_offset, 2.0, 0.0), turn_rate, p);
        let mut ys: Vec<f64> = (0..80u32)
            .filter(|&y| cov.is_seen(&g, Cell { x: 119, y }))
            .map(|y| g.cell_to_world(Cell { x: 119, y }).1)
            .collect();
        ys.sort_by(f64::total_cmp);
        ys
    }

    #[test]
    fn clearance_disc_agrees_with_the_distance_field() {
        let mut g = room();
        // scatter unknown and occupied cells
        let mut r = 12345u64;
        for _ in 0..400 {
            r = r.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
            let i = (r >> 33) as usize % g.data.len();
            g.data[i] = if r & 1 == 0 { 100 } else { tb4_core::grid::UNKNOWN };
        }
        for min_clearance in [0.0, 0.05, 0.2, 0.35, 0.5] {
            let p = CoverageParams { min_clearance, ..Default::default() };
            let df = tb4_core::DistanceField::from_grid(&g, p.occupied_threshold, true);
            let disc = Clearance::new(&g, &p);
            for y in 0..g.meta.height {
                for x in 0..g.meta.width {
                    let c = Cell { x, y };
                    assert_eq!(disc.is_clear(c), (df.get(c) as f64) >= min_clearance, "{c:?} at {min_clearance}");
                }
            }
        }
    }

    #[test]
    fn a_turn_faster_than_the_mapper_keeps_reads_nothing() {
        let p = CoverageParams { max_turn_rate: 0.3, marker_half_width: 0.05, ..Default::default() };
        assert_eq!(Coverage::blur_depth(0.31, &p), 0.0);
        assert_eq!(Coverage::blur_depth(-0.5, &p), 0.0);
        assert!(Coverage::blur_depth(0.29, &p).is_infinite());
    }

    #[test]
    fn a_fast_turn_only_counts_walls_near_enough_to_read_through_the_blur() {
        // 10 ms exposure, 0.1 m markers of 7 modules, half a module of smear: readable to
        // 0.5 * 0.0143 / (w * 0.01) m, 1.43 m at 0.5 rad/s, 0.55 m at 1.3 rad/s
        let p = CoverageParams { range: 2.5, exposure: 0.01, ..Default::default() };
        assert!((Coverage::blur_depth(1.3, &p) - 0.5 * 0.1 / 7.0 / 0.013).abs() < 1e-9);
        let still = seen_on_right_wall_turning(1.0, 0.0, &p);
        assert!(!still.is_empty());
        assert_eq!(seen_on_right_wall_turning(1.0, 0.5, &p), still, "slow turn: blur under half a module at 1 m");
        assert!(seen_on_right_wall_turning(1.0, -1.3, &p).is_empty(), "fast turn either way: 1 m is past 0.55 m");
        assert!(!seen_on_right_wall_turning(0.45, 1.3, &p).is_empty(), "fast turn, close wall: still readable");
        // exposure 0 (off): turning changes nothing
        let off = CoverageParams { exposure: 0.0, ..p };
        assert_eq!(seen_on_right_wall_turning(1.0, 1.3, &off), seen_on_right_wall_turning(1.0, 0.0, &off));
    }

    #[test]
    fn near_a_wall_only_what_a_marker_fits_in_the_image_counts() {
        // live yaml: 27 deg cone, 600 px preview (image half fov 31.8 deg), 0.1 m markers
        let flat = CoverageParams { half_fov: 0.47, range: 1.92, ..Default::default() };
        let calib = CoverageParams { image_half_fov: 0.555, min_view_depth: 0.25, ..flat.clone() };
        let span = |ys: &[f64]| ys.last().unwrap() - ys.first().unwrap();
        // 0.3 m from the wall: the flat cone claims +-27 deg, a marker only fits within +-24.5 deg
        let (a, b) = (seen_on_right_wall(0.3, &flat), seen_on_right_wall(0.3, &calib));
        assert!(!b.is_empty(), "the middle of the wall is readable at 0.3 m");
        assert!(span(&b) < span(&a) - 0.02, "flat {:.2} m, calibrated {:.2} m", span(&a), span(&b));
        assert!(span(&b) <= 2.0 * 0.3 * 24.6f64.to_radians().tan() + 0.06, "calibrated span {:.2} m", span(&b));
        // 1.5 m away the image edge is past the 27 deg cone: nothing changes
        assert_eq!(seen_on_right_wall(1.5, &flat), seen_on_right_wall(1.5, &calib));
        // closer than the least readable depth: nothing counts as seen
        assert!(seen_on_right_wall(0.2, &calib).is_empty());
        assert!(!seen_on_right_wall(0.2, &flat).is_empty());
    }

    #[test]
    fn readable_in_image_matches_the_calibration_table() {
        let p = CoverageParams { image_half_fov: 0.555, ..Default::default() };
        // limits from camera_info (fx 482, 600 px): 24.5 deg at 0.3 m depth, 27.6 at 0.5, 29.8 at 1.0
        for (depth, limit) in [(0.3f64, 24.5f64), (0.5, 27.6), (1.0, 29.8)] {
            let at = |deg: f64| readable_in_image(depth / deg.to_radians().cos(), deg.to_radians(), &p);
            assert!(at(limit - 0.5) && !at(limit + 0.5), "depth {depth}: limit {limit} deg");
        }
    }

    #[test]
    fn fog_clears_in_the_camera_cone_only() {
        let g = room();
        let mut cov = Coverage::new();
        let p = CoverageParams { range: 1.5, ..Default::default() };
        cov.update(&g, (3.0, 2.0, 0.0), &p);
        let fog = cov.fog(&g, 65);
        let at = |x: f64, y: f64| fog[g.index(g.world_to_cell(x, y).unwrap())];
        assert_eq!(at(3.8, 2.0), 0, "ahead, within range");
        assert_eq!(at(5.5, 2.0), 100, "ahead, past the reading distance");
        assert_eq!(at(2.0, 2.0), 100, "behind the camera");
    }

    #[test]
    fn wall_split_follows_what_the_camera_saw() {
        let g = room();
        let mut cov = Coverage::new();
        let (seen, unseen) = cov.wall_split(&g, 65);
        assert!(seen.is_empty() && unseen.len() > 300);
        cov.update(&g, (3.0, 2.0, 0.0), &CoverageParams { range: 4.0, ..Default::default() });
        let (seen, unseen2) = cov.wall_split(&g, 65);
        assert!(!seen.is_empty() && seen.iter().all(|p| p.0 > 5.5));
        assert_eq!(seen.len() + unseen2.len(), unseen.len());
    }

    #[test]
    fn camera_marks_wall_in_front_only() {
        let g = room();
        let mut cov = Coverage::new();
        let p = CoverageParams { range: 4.0, ..Default::default() };
        cov.update(&g, (3.0, 2.0, 0.0), &p);
        let east = g.world_to_cell(5.97, 2.0).unwrap();
        let west = g.world_to_cell(0.02, 2.0).unwrap();
        assert!(cov.is_seen(&g, east));
        assert!(!cov.is_seen(&g, west));
        assert!(cov.seen_count() > 20);
    }

    #[test]
    fn a_hit_without_a_wall_direction_is_not_seen() {
        // two lone cells of a box face in an early map: no direction, so no incidence check. Counting
        // them as head-on wrote a box face off before the camera could read its marker (sim, id 42)
        let meta = GridMeta { width: 120, height: 80, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 0);
        let (a, b) = (g.world_to_cell(4.0, 2.0).unwrap(), g.world_to_cell(4.0, 2.05).unwrap());
        g.set(a, 100);
        g.set(b, 100);
        let mut cov = Coverage::new();
        cov.update(&g, (3.0, 2.0, 0.0), &CoverageParams { range: 4.0, ..Default::default() });
        assert!(!cov.is_seen(&g, a) && !cov.is_seen(&g, b));
        // once the face is mapped, the same view counts
        for k in -6..=6 {
            g.set(g.world_to_cell(4.0, 2.0 + 0.05 * k as f64).unwrap(), 100);
            // behind the face: not seen by the lidar yet
            let c = g.world_to_cell(4.0, 2.0 + 0.05 * k as f64).unwrap();
            g.set(Cell { x: c.x + 1, y: c.y }, -1);
        }
        cov.update(&g, (3.0, 2.0, 0.0), &CoverageParams { range: 4.0, ..Default::default() });
        assert!(cov.is_seen(&g, a));
    }

    #[test]
    fn oblique_or_far_walls_are_not_seen() {
        let g = room();
        let p = CoverageParams { range: 1.5, ..Default::default() };
        // 1 m from the south wall, looking straight at it: seen
        let mut cov = Coverage::new();
        cov.update(&g, (3.0, 1.1, -std::f64::consts::FRAC_PI_2), &p);
        assert!(cov.is_seen(&g, g.world_to_cell(3.0, 0.02).unwrap()));
        // grazing view: wall point about 1.4 m away (inside range) but 70 deg off its normal, so a
        // marker there looks like one ~4 m away: not seen. Without the incidence rule it would be.
        let mut cov = Coverage::new();
        let pose = (3.0, 0.5, -0.349);
        cov.update(&g, pose, &p);
        let grazing = g.world_to_cell(4.3, 0.02).unwrap();
        assert!(!cov.is_seen(&g, grazing));
        let mut cov = Coverage::new();
        cov.update(&g, pose, &CoverageParams { range: 1.5, max_incidence: std::f64::consts::FRAC_PI_2, ..Default::default() }
            .with_plain_range());
        assert!(cov.is_seen(&g, grazing), "plain range check sees it");
        // head-on but 2.5 m away: a marker would be too small, not seen
        let mut cov = Coverage::new();
        cov.update(&g, (3.0, 2.6, -std::f64::consts::FRAC_PI_2), &p);
        assert!(!cov.is_seen(&g, g.world_to_cell(3.0, 0.02).unwrap()));
    }

    #[test]
    fn views_point_at_unseen_walls() {
        let g = room();
        let mut cov = Coverage::new();
        let p = CoverageParams { range: 4.0, ..Default::default() };
        let views = cov.views(&g, (3.0, 2.0), &p);
        assert!(!views.is_empty());
        for v in &views {
            let c = g.world_to_cell(v.x, v.y).unwrap();
            assert_eq!(g.get(c), 0);
        }
        // look at every wall from the middle (range long enough for the corners at an angle): nothing left
        let far = CoverageParams { range: 10.0, ..p.clone() };
        for k in 0..16 {
            cov.update(&g, (3.0, 2.0, k as f64 * std::f64::consts::TAU / 16.0), &far);
        }
        assert!(cov.views(&g, (3.0, 2.0), &p).is_empty(), "{:?}", cov.views(&g, (3.0, 2.0), &p));
    }

    #[test]
    fn a_glance_does_for_plain_walls_not_for_a_box() {
        // 6 x 4 m room with a 0.3 m box in it
        let mut g = room();
        for y in 38..44 {
            for x in 78..84 {
                g.set(Cell { x, y }, 100);
            }
        }
        let p = CoverageParams { range: 1.0, plain_wall_length: 2.0, glance_range: 4.0, ..Default::default() };
        let mut cov = Coverage::new();
        // spin in the west half: walls glanced, the box (2.5 m east) only from its west side
        for k in 0..16 {
            cov.update(&g, (1.6, 2.0, k as f64 * std::f64::consts::TAU / 16.0), &p);
        }
        let near_box = |v: &View| (v.target.0 - 4.05).abs() < 0.4 && (v.target.1 - 2.05).abs() < 0.4;
        let views = cov.views(&g, (1.6, 2.0), &p);
        assert!(views.iter().any(near_box), "{views:?}");
        assert!(views.iter().all(|v| near_box(v) || v.target.0 > 4.2), "{views:?}");
        assert!(views.iter().all(|v| v.object == near_box(v)), "{views:?}");
        // the same without the rule: the west walls want views too
        let strict = CoverageParams { plain_wall_length: 0.0, ..p };
        assert!(cov.views(&g, (1.6, 2.0), &strict).iter().any(|v| v.target.0 < 3.0));
    }

    #[test]
    fn a_box_face_counts_only_once_turned_to() {
        let mut g = room();
        for y in 38..44 {
            for x in 78..84 {
                g.set(Cell { x, y }, 100);
            }
        }
        let p = CoverageParams { range: 1.5, plain_wall_length: 2.0, object_axis: 0.15, ..Default::default() };
        let west = |v: &View| v.object && v.target.0 < 4.0 && (v.target.1 - 2.05).abs() < 0.3;
        let mut cov = Coverage::new();
        // box west face at the cone's edge, as when driving past
        cov.update(&g, (3.0, 2.05, 0.4), &p);
        assert!(cov.is_seen(&g, g.world_to_cell(3.9, 2.0).unwrap()));
        assert!(cov.views(&g, (3.0, 2.05), &p).iter().any(west), "{:?}", cov.views(&g, (3.0, 2.05), &p));
        // turned to it
        cov.update(&g, (3.0, 2.05, 0.0), &p);
        assert!(!cov.views(&g, (3.0, 2.05), &p).iter().any(west), "{:?}", cov.views(&g, (3.0, 2.05), &p));
    }

    #[test]
    fn a_pillar_on_the_wall_gets_its_three_open_sides() {
        // 0.35 m pillar sticking 0.35 m out of the south wall
        let mut g = room();
        for y in 1..8 {
            for x in 58..65 {
                g.set(Cell { x, y }, 100);
            }
        }
        let p = CoverageParams { range: 1.5, plain_wall_length: 2.0, object_axis: 0.15, bump_depth: 0.15, ..Default::default() };
        let mut cov = Coverage::new();
        cov.update(&g, (3.0, 3.0, std::f64::consts::FRAC_PI_2), &p);
        let at_pillar: Vec<View> =
            cov.views(&g, (3.0, 3.0), &p).into_iter().filter(|v| v.object && (v.target.0 - 3.05).abs() < 0.4 && v.target.1 < 0.5).collect();
        // the front, and each side (at an angle: square to it is too near the wall)
        assert_eq!(at_pillar.len(), 3, "{at_pillar:?}");
        assert!(at_pillar.iter().any(|v| v.target.1 > 0.33 && (v.yaw + std::f64::consts::FRAC_PI_2).abs() < 0.1), "{at_pillar:?}");
        assert!(at_pillar.iter().any(|v| v.target.0 < 2.95 && v.x < v.target.0), "{at_pillar:?}");
        assert!(at_pillar.iter().any(|v| v.target.0 > 3.2 && v.x > v.target.0), "{at_pillar:?}");
        // standing at each: the pillar is done
        for v in &at_pillar {
            cov.update(&g, (v.x, v.y, v.yaw), &p);
        }
        assert!(!cov.views(&g, (3.0, 3.0), &p).iter().any(|v| v.object), "{:?}", cov.views(&g, (3.0, 3.0), &p));
        // off: none
        let off = CoverageParams { bump_depth: 0.0, ..p };
        assert!(!cov.views(&g, (3.0, 3.0), &off).iter().any(|v| v.object));
    }

    #[test]
    fn views_keep_min_standoff_from_wall() {
        let g = room();
        let cov = Coverage::new();
        // a standoff below the minimum (and its 0.75x ring) must still stand back 0.6 m
        let p = CoverageParams { range: 4.0, standoff: 0.3, min_cluster_cells: 3, ..Default::default() };
        assert_eq!(p.view_min_standoff, 0.6);
        let views = cov.views(&g, (3.0, 2.0), &p);
        assert!(!views.is_empty());
        for v in &views {
            let d = (v.x - v.target.0).hypot(v.y - v.target.1);
            assert!(d >= p.view_min_standoff - 1e-6, "{v:?} stands {d:.3} m from its wall");
        }
    }

    #[test]
    fn view_faces_target() {
        let g = room();
        let cov = Coverage::new();
        let p = CoverageParams { range: 4.0, min_cluster_cells: 3, ..Default::default() };
        let v = cov.views(&g, (5.0, 2.0), &p).into_iter().next().unwrap();
        // looking along yaw from the view hits a wall about `standoff` away
        let hit = g.raycast(v.x, v.y, v.yaw.cos(), v.yaw.sin(), 3.0, 65).expect("view looks at a wall");
        assert!((hit.range - p.standoff).abs() < 0.5, "{v:?} {hit:?}");
        let ahead = (v.x + 1.2 * v.yaw.cos(), v.y + 1.2 * v.yaw.sin());
        let near_wall = ahead.0 > 5.7 || ahead.0 < 0.3 || ahead.1 > 3.7 || ahead.1 < 0.3;
        assert!(near_wall, "{v:?}");
    }

    #[test]
    fn bin_sign_convention() {
        use std::f64::consts::{FRAC_PI_2, PI};
        // ray heading west (PI): the camera is east of the cell -> bin 0
        assert_eq!(bin_of(PI), 0);
        assert_eq!(bin_of(PI + 0.1), 0);
        // ray heading south (-PI/2): the camera is north of the cell -> bin 2
        assert_eq!(bin_of(-FRAC_PI_2), 2);
        // ray heading east (0): the camera is west -> bin 4
        assert_eq!(bin_of(0.0), 4);
        // just below the 0-degree edge (direction to camera about -6 deg) is bin 7, not bin 0
        assert_eq!(bin_of(PI - 0.1), 7);
    }

    /// solid 11 x 11 cell block at cells 10..=20 in a 6 x 4 m free grid; cell (20, 20) is its NE corner
    fn corner_block() -> Grid {
        let meta = GridMeta { width: 120, height: 80, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 0);
        for y in 10..=20 {
            for x in 10..=20 {
                g.set(Cell { x, y }, 100);
            }
        }
        g
    }

    /// camera 1 m away from the NE corner, heading at it: `yaw` is the heading, the camera sits behind
    /// the corner on the line through it. Headings of 202.5 deg (camera east-north-east of the corner, so
    /// the ray direction from the wall is bin 0) and -67.5 deg (camera north-north-west, bin 2) sit in
    /// the middle of their bins, so the small fan used here stays in one bin.
    fn pose_towards_corner(g: &Grid, yaw: f64) -> (f64, f64, f64) {
        let t = g.cell_to_world(Cell { x: 20, y: 20 });
        (t.0 - yaw.cos(), t.1 - yaw.sin(), yaw)
    }

    #[test]
    fn wall_cell_records_the_bins_it_is_seen_from() {
        let g = corner_block();
        let corner = Cell { x: 20, y: 20 };
        // bins, not the angle rule: a corner cell's neighbours are a square, so its wall direction is arbitrary (east);
        // the 202.5 deg ray is 67.5 deg off that, past the default limit
        let p = CoverageParams { range: 4.0, half_fov: 0.02, cam_offset: 0.0, max_incidence: 1.3, ..Default::default() };
        let east = pose_towards_corner(&g, 202.5f64.to_radians());
        let north = pose_towards_corner(&g, -67.5f64.to_radians());

        let mut cov = Coverage::new();
        assert_eq!(cov.bins_seen(&g, corner), 0);
        cov.update(&g, east, &p);
        assert!(cov.is_seen(&g, corner), "the corner is seen from the east");
        assert_eq!(cov.bins_seen(&g, corner), 1);
        assert!(!cov.unseen_bins(&g, corner).contains(&0), "bit 0 (east) is set");

        cov.update(&g, north, &p);
        assert_eq!(cov.bins_seen(&g, corner), 2);
        assert_eq!(cov.unseen_bins(&g, corner), vec![1, 3, 4, 5, 6, 7], "bits 0 and 2 set");

        // the same side again adds no bin
        cov.update(&g, north, &p);
        cov.update(&g, east, &p);
        assert_eq!(cov.bins_seen(&g, corner), 2);
        assert_eq!(cov.unseen_bins(&g, corner), vec![1, 3, 4, 5, 6, 7]);
    }

    #[test]
    fn cells_never_seen_have_no_bins() {
        let g = corner_block();
        let p = CoverageParams { range: 4.0, half_fov: 0.02, cam_offset: 0.0, ..Default::default() };
        let mut cov = Coverage::new();
        cov.update(&g, pose_towards_corner(&g, 202.5f64.to_radians()), &p);
        cov.update(&g, pose_towards_corner(&g, -67.5f64.to_radians()), &p);
        // the far (south-west) corner of the block faces away from both cameras
        let back = Cell { x: 10, y: 10 };
        assert!(!cov.is_seen(&g, back));
        assert_eq!(cov.bins_seen(&g, back), 0);
        assert_eq!(cov.unseen_bins(&g, back), (0..8).collect::<Vec<_>>());
        // free space never has bins
        let free = Cell { x: 60, y: 40 };
        assert_eq!(cov.bins_seen(&g, free), 0);
        assert_eq!(cov.unseen_bins(&g, free).len(), 8);
        // and nothing is recorded before any update
        assert_eq!(Coverage::new().bins_seen(&g, Cell { x: 20, y: 20 }), 0);
    }

    #[test]
    fn the_kite_keeps_head_on_reach_and_trims_oblique() {
        let kite = CoverageParams { range: 8.0, incidence_power: 1.25, ..Default::default() };
        let plain = CoverageParams { range: 8.0, ..Default::default() };
        assert_eq!(kite.reach(1.0), 8.0);
        // 60 deg: 8 * 0.5^1.25 = 3.4 m, the bags read ~4 m there; plain cos says 4 m
        assert!((kite.reach(0.5) - 3.36).abs() < 0.01);
        assert!(kite.reach(0.5) < plain.reach(0.5));
        assert!(kite.reach(30f64.to_radians().cos()) > 6.0);
    }

    /// a wall x = 60..61 with a one-cell lidar hole at y = 40, camera west of it facing east
    fn holed_wall() -> Grid {
        let meta = GridMeta { width: 120, height: 80, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 0);
        for y in (0..80).filter(|&y| y != 40) {
            g.set(Cell { x: 60, y }, 100);
            g.set(Cell { x: 61, y }, 100);
        }
        g
    }

    #[test]
    fn the_camera_does_not_see_through_a_hole_in_a_wall() {
        let g = holed_wall();
        let p = CoverageParams { range: 4.0, half_fov: 0.3, cam_offset: 0.0, ..Default::default() };
        let mut cov = Coverage::new();
        let y = g.cell_to_world(Cell { x: 0, y: 40 }).1;
        cov.update(&g, (1.5, y, 0.0), &p);
        // behind the hole, on the ray through it
        assert_eq!(cov.fog_at(&g, Cell { x: 65, y: 40 }, p.occupied_threshold), 100);
        assert_eq!(cov.fog_at(&g, Cell { x: 75, y: 40 }, p.occupied_threshold), 100);
        // the wall's near face, beside the hole and further along, is seen; its far face is not
        assert_eq!(cov.fog_at(&g, Cell { x: 60, y: 43 }, p.occupied_threshold), 0);
        assert_eq!(cov.fog_at(&g, Cell { x: 60, y: 47 }, p.occupied_threshold), 0);
        assert_eq!(cov.fog_at(&g, Cell { x: 61, y: 47 }, p.occupied_threshold), 100);
    }

    #[test]
    fn the_camera_does_not_see_through_unmapped_cells() {
        let mut g = Grid::filled(GridMeta { width: 120, height: 80, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 }, 0);
        // a band the lidar has not mapped yet across the view
        for y in 0..80 {
            for x in 50..54 {
                g.set(Cell { x, y }, -1);
            }
        }
        let p = CoverageParams { range: 4.0, half_fov: 0.3, cam_offset: 0.0, ..Default::default() };
        let mut cov = Coverage::new();
        cov.update(&g, (1.5, 2.0, 0.0), &p);
        assert_eq!(cov.fog_at(&g, Cell { x: 45, y: 40 }, p.occupied_threshold), 0);
        // mapped later as floor: it was never in sight
        g.set(Cell { x: 65, y: 40 }, 0);
        assert_eq!(cov.fog_at(&g, Cell { x: 65, y: 40 }, p.occupied_threshold), 100);
    }

    #[test]
    fn the_reading_area_stops_at_the_wall_and_the_range() {
        let g = holed_wall();
        let p = CoverageParams { range: 4.0, half_fov: 0.3, cam_offset: 0.0, ..Default::default() };
        let y = g.cell_to_world(Cell { x: 0, y: 40 }).1;
        let area = Coverage::reading_area(&g, (1.5, y, 0.0), &p);
        assert_eq!(area.first(), area.last());
        // the wall (x 3.0 to 3.1) is 1.5 m ahead: every ray ends in its near cell, the one through the hole too
        assert!(area[1..area.len() - 1].iter().all(|&(x, _)| (2.95..=3.05).contains(&x)), "{area:?}");
        // turned away from the wall, rays run the full range
        let back = Coverage::reading_area(&g, (2.9, y, std::f64::consts::PI), &p);
        let far = back.iter().map(|&(x, y2)| (x - 2.9).hypot(y2 - y)).fold(0.0, f64::max);
        assert!(far > 2.8, "{far}");
    }

    #[test]
    fn the_reading_area_stops_short_of_a_flat_side_wall() {
        // a corridor 1 m wide along x: walls at y 0.5 and 1.5
        let meta = GridMeta { width: 400, height: 40, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 0);
        for x in 0..400 {
            g.set(Cell { x, y: 9 }, 100);
            g.set(Cell { x, y: 30 }, 100);
        }
        let p = CoverageParams { range: 8.8, half_fov: 0.47, incidence_power: 1.25, cam_offset: 0.0, ..Default::default() };
        let area = Coverage::reading_area(&g, (0.5, 1.0, 0.0), &p);
        let dist = |&(x, y): &(f64, f64)| (x - 0.5f64).hypot(y - 1.0);
        // down the middle: the full range
        assert!(area.iter().map(dist).fold(0.0, f64::max) > 8.0);
        // 0.1 rad off the axis the wall is 5 m away at 84 deg: read to 8.8 cos^1.25 = 0.5 m only
        let i = 1 + (48.0 * (0.47 + 0.1) / 0.94f64).round() as usize;
        assert!(dist(&area[i]) < 0.8, "{:?}", area[i]);
        // at the cone's edge the wall is 1.1 m away at 63 deg, within its 3.3 m
        assert!((dist(&area[49]) - 1.0).abs() < 0.15, "{:?}", area[49]);
    }

    #[test]
    fn the_rhombus_is_widest_mid_way_and_pointed_far() {
        let p = CoverageParams { range: 8.8, half_fov: 0.47, rhombus_wide: 4.6, rhombus_tip: 8.0, ..Default::default() };
        assert!((p.ray_reach(0.0) - 8.0).abs() < 1e-9);
        // the cone's edge ray meets the widest point
        assert!((p.ray_reach(0.47) * 0.47f64.cos() - 4.6).abs() < 1e-9);
        // half way out to the edge: between the two
        let mid = p.ray_reach(0.235) * 0.235f64.cos();
        assert!(mid > 4.6 && mid < 8.0, "{mid}");
        assert_eq!(CoverageParams { range: 6.0, ..Default::default() }.ray_reach(0.3), 6.0);
    }
}
