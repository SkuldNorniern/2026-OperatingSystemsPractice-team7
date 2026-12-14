use tb4_core::{Grid, GridMeta, Pose2, grid::UNKNOWN};

const GROW_PAD: i32 = 64;
/// half-width of the square the exported map always covers, metres around the map origin
const EXPORT_ANCHOR_M: f64 = 10.0;
/// returns this close to the sensor's max range (metres) are not occupied hits: the beam ran out of range
const MAX_RANGE_HIT_MARGIN: f64 = 0.1;

/// Growable dense log-odds grid indexed by global cell (floor(x / res)).
#[derive(Debug, Clone)]
pub struct LogOddsMap {
    res: f64,
    x0: i32,
    y0: i32,
    w: i32,
    h: i32,
    data: Vec<f32>,
    stamp: Vec<u32>,
    cur: u32,
    bbox: Option<[i32; 4]>,
    hit: f32,
    miss: f32,
    clamp: f32,
    /// hits past `near` m count less, down to `far_w` at the scan's max range; 0 = all full
    near: f64,
    far_w: f32,
    /// far hits add the full step, only the cap is lowered: a leg seen once from far still shows
    cap_only: bool,
}

impl LogOddsMap {
    pub fn new(res: f64, hit: f32, miss: f32, clamp: f32) -> Self {
        Self {
            res,
            x0: 0,
            y0: 0,
            w: 0,
            h: 0,
            data: Vec::new(),
            stamp: Vec::new(),
            cur: 0,
            bbox: None,
            hit,
            miss: -miss.abs(),
            clamp,
            near: 0.0,
            far_w: 1.0,
            cap_only: false,
        }
    }

    /// a far hit adds hit x w and lifts a cell to clamp x w at most: walls seen only from far stay weak,
    /// the misses of a nearer pass clear them, near hits are as before
    pub fn set_range_weight(&mut self, near: f64, far_w: f32, cap_only: bool) {
        (self.near, self.far_w, self.cap_only) = (near, far_w.clamp(0.0, 1.0), cap_only);
    }

    fn weight(&self, r: f64, max_r: f64) -> f32 {
        if self.near <= 0.0 || r <= self.near || max_r <= self.near {
            return 1.0;
        }
        let t = ((r - self.near) / (max_r - self.near)).min(1.0) as f32;
        1.0 - (1.0 - self.far_w) * t
    }

    #[inline]
    pub fn cell(&self, v: f64) -> i32 {
        (v / self.res).floor() as i32
    }

    pub fn bbox(&self) -> Option<[i32; 4]> {
        self.bbox
    }

    #[inline]
    fn idx(&self, cx: i32, cy: i32) -> Option<usize> {
        let (x, y) = (cx - self.x0, cy - self.y0);
        (x >= 0 && y >= 0 && x < self.w && y < self.h).then(|| (y * self.w + x) as usize)
    }

    #[inline]
    pub fn get(&self, cx: i32, cy: i32) -> f32 {
        self.idx(cx, cy).map_or(0.0, |i| self.data[i])
    }

    fn ensure(&mut self, b: [i32; 4]) {
        let (x1, y1) = (self.x0 + self.w - 1, self.y0 + self.h - 1);
        if self.w > 0 && b[0] >= self.x0 && b[1] >= self.y0 && b[2] <= x1 && b[3] <= y1 {
            return;
        }
        let n = if self.w == 0 {
            [b[0] - GROW_PAD, b[1] - GROW_PAD, b[2] + GROW_PAD, b[3] + GROW_PAD]
        } else {
            [
                if b[0] < self.x0 { b[0] - GROW_PAD } else { self.x0 },
                if b[1] < self.y0 { b[1] - GROW_PAD } else { self.y0 },
                if b[2] > x1 { b[2] + GROW_PAD } else { x1 },
                if b[3] > y1 { b[3] + GROW_PAD } else { y1 },
            ]
        };
        let (nw, nh) = (n[2] - n[0] + 1, n[3] - n[1] + 1);
        let mut data = vec![0.0f32; (nw * nh) as usize];
        let mut stamp = vec![0u32; (nw * nh) as usize];
        for y in 0..self.h {
            let src = (y * self.w) as usize;
            let dst = ((y + self.y0 - n[1]) * nw + (self.x0 - n[0])) as usize;
            let w = self.w as usize;
            data[dst..dst + w].copy_from_slice(&self.data[src..src + w]);
            stamp[dst..dst + w].copy_from_slice(&self.stamp[src..src + w]);
        }
        (self.x0, self.y0, self.w, self.h) = (n[0], n[1], nw, nh);
        self.data = data;
        self.stamp = stamp;
    }

    /// Points are in the sensor/base frame at `pose`. Returns at or beyond `max_r - MAX_RANGE_HIT_MARGIN`
    /// become free-only rays, truncated at `max_r`: a beam at the sensor limit is not an obstacle.
    pub fn insert_scan(&mut self, pose: Pose2, pts: &[(f32, f32)], min_r: f64, max_r: f64) {
        let (s, c) = pose.yaw.sin_cos();
        let (sx, sy) = (self.cell(pose.x), self.cell(pose.y));
        let mut b = [sx, sy, sx, sy];
        let mut rays = Vec::with_capacity(pts.len());
        for &(px, py) in pts {
            let (px, py) = (px as f64, py as f64);
            let r = px.hypot(py);
            if !r.is_finite() || r < min_r {
                continue;
            }
            let (k, hit) = if r >= max_r - MAX_RANGE_HIT_MARGIN {
                (if r > max_r { max_r / r } else { 1.0 }, false)
            } else {
                (1.0, true)
            };
            let wt = self.weight(r, max_r);
            let ex = pose.x + k * (c * px - s * py);
            let ey = pose.y + k * (s * px + c * py);
            let (cx, cy) = (self.cell(ex), self.cell(ey));
            b = [b[0].min(cx), b[1].min(cy), b[2].max(cx), b[3].max(cy)];
            rays.push((cx, cy, hit, wt));
        }
        self.ensure(b);
        self.grow_bbox(b);
        self.cur = self.cur.wrapping_add(1);
        if self.cur == 0 {
            self.stamp.fill(0);
            self.cur = 1;
        }
        let cur = self.cur;
        // each cell gets at most one update per scan, hits take precedence over misses
        for &(cx, cy, hit, wt) in &rays {
            if hit {
                let i = self.idx(cx, cy).expect("map covers scan");
                if self.stamp[i] != cur {
                    self.stamp[i] = cur;
                    let v = self.data[i];
                    let step = if self.cap_only { self.hit } else { self.hit * wt };
                    self.data[i] = (v + step).min(v.max(self.clamp * wt));
                }
            }
        }
        let w = self.w;
        let (x0, y0) = (self.x0, self.y0);
        for &(ex, ey, hit, _) in &rays {
            let (dx, dy) = ((ex - sx).abs(), -(ey - sy).abs());
            let (stx, sty) = ((ex - sx).signum(), (ey - sy).signum());
            let (mut x, mut y, mut err) = (sx, sy, dx + dy);
            loop {
                let end = x == ex && y == ey;
                // no misses next to a hit endpoint, else slightly misaligned rays erase thin walls
                let near_end = hit && (x - ex).abs() <= 1 && (y - ey).abs() <= 1;
                if !near_end {
                    let i = ((y - y0) * w + (x - x0)) as usize;
                    if self.stamp[i] != cur {
                        self.stamp[i] = cur;
                        self.data[i] = (self.data[i] + self.miss).max(-self.clamp);
                    }
                }
                if end {
                    break;
                }
                let e2 = 2 * err;
                if e2 >= dy {
                    err += dy;
                    x += stx;
                }
                if e2 <= dx {
                    err += dx;
                    y += sty;
                }
            }
        }
    }

    fn grow_bbox(&mut self, b: [i32; 4]) {
        self.bbox = Some(match self.bbox {
            None => b,
            Some(o) => [o[0].min(b[0]), o[1].min(b[1]), o[2].max(b[2]), o[3].max(b[3])],
        });
    }

    /// Adds another map's log-odds (same resolution), clamping the sum.
    pub fn merge_add(&mut self, o: &LogOddsMap) {
        let Some(b) = o.bbox else { return };
        self.ensure(b);
        self.grow_bbox(b);
        for y in b[1]..=b[3] {
            for x in b[0]..=b[2] {
                let v = o.get(x, y);
                if v != 0.0 {
                    let i = self.idx(x, y).expect("map covers merged bbox");
                    self.data[i] = (self.data[i] + v).clamp(-self.clamp, self.clamp);
                }
            }
        }
    }

    fn meta(&self, b: [i32; 4]) -> GridMeta {
        GridMeta {
            width: (b[2] - b[0] + 1) as u32,
            height: (b[3] - b[1] + 1) as u32,
            resolution: self.res,
            origin_x: b[0] as f64 * self.res,
            origin_y: b[1] as f64 * self.res,
        }
    }

    fn render(&self, b: [i32; 4], f: impl Fn(f32) -> i8) -> Grid {
        let mut data = Vec::with_capacity(((b[2] - b[0] + 1) * (b[3] - b[1] + 1)) as usize);
        for y in b[1]..=b[3] {
            for x in b[0]..=b[2] {
                data.push(f(self.get(x, y)));
            }
        }
        Grid::new(self.meta(b), data)
    }

    /// Binary grid (100 occupied, 0 otherwise) over inclusive cell bounds.
    pub fn window_grid(&self, b: [i32; 4], occ: f32) -> Grid {
        self.render(b, |v| if v > occ { 100 } else { 0 })
    }

    /// Like `to_grid`, with hysteresis on the occupied state: a cell turns occupied above `occ`,
    /// and a cell occupied in `prev` stays occupied while above `keep` (<= occ).
    pub fn to_grid_hysteresis(&self, occ: f32, keep: f32, free: f32, margin: i32, prev: Option<&Grid>) -> Grid {
        let mut g = self.to_grid(occ, free, margin);
        let Some(prev) = prev else { return g };
        let res = self.res;
        let cell0 = |m: &GridMeta| ((m.origin_x / res).round() as i32, (m.origin_y / res).round() as i32);
        let (gx, gy) = cell0(&g.meta);
        let (px, py) = cell0(&prev.meta);
        let (pw, ph) = (prev.meta.width as i32, prev.meta.height as i32);
        let gw = g.meta.width as i32;
        for (i, out) in g.data.iter_mut().enumerate() {
            if *out == 100 {
                continue;
            }
            let (cx, cy) = (gx + i as i32 % gw, gy + i as i32 / gw);
            let (x, y) = (cx - px, cy - py);
            if x < 0 || y < 0 || x >= pw || y >= ph || prev.data[(y * pw + x) as usize] != 100 {
                continue;
            }
            if self.get(cx, cy) > keep {
                *out = 100;
            }
        }
        g
    }

    pub fn to_grid(&self, occ: f32, free: f32, margin: i32) -> Grid {
        // the exported grid always covers EXPORT_ANCHOR_M around the map origin (start pose),
        // so its origin does not move each time the observed area grows inside that square
        let r = (EXPORT_ANCHOR_M / self.res).ceil() as i32;
        let base = match self.bbox {
            Some(o) => [o[0].min(-r), o[1].min(-r), o[2].max(r), o[3].max(r)],
            None => [-r, -r, r, r],
        };
        let b = [base[0] - margin, base[1] - margin, base[2] + margin, base[3] + margin];
        self.render(b, |v| {
            if v > occ {
                100
            } else if v < free {
                0
            } else {
                UNKNOWN
            }
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ray_marks_free_and_hit() {
        let mut m = LogOddsMap::new(0.05, 0.9, 0.4, 3.5);
        m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(1.0, 0.0), (0.0, -2.0)], 0.1, 5.0);
        assert!(m.get(m.cell(1.0), m.cell(0.0)) > 0.5);
        assert!(m.get(m.cell(0.5), m.cell(0.0)) < -0.3);
        assert!(m.get(m.cell(0.0), m.cell(-1.0)) < -0.3);
        // grows in the other direction and keeps old content
        m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(-6.0, 3.0)], 0.1, 10.0);
        assert!(m.get(m.cell(1.0), m.cell(0.0)) > 0.5);
        assert!(m.get(m.cell(-6.0), m.cell(3.0)) > 0.5);
        let g = m.to_grid(0.6, -0.3, 2);
        let c = g.world_to_cell(1.01, 0.01).unwrap();
        assert_eq!(g.get(c), 100);
        let c = g.world_to_cell(0.5, 0.01).unwrap();
        assert_eq!(g.get(c), 0);
    }

    #[test]
    fn far_hits_stay_weak_and_a_near_pass_clears_them() {
        let mut m = LogOddsMap::new(0.05, 0.85, 0.25, 3.5);
        m.set_range_weight(5.0, 0.3, false);
        let at = |m: &LogOddsMap, x: f64| m.get(m.cell(x), m.cell(0.0));
        // a wall at 9 m seen 20 times from the origin: weight 0.44, capped at 1.54
        for _ in 0..20 {
            m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(9.0, 0.0)], 0.1, 10.0);
        }
        let far = at(&m, 9.0);
        assert!((far - 1.54).abs() < 1e-3, "{far}");
        // the same scans at 2 m: full clamp
        for _ in 0..20 {
            m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(2.0, 0.0)], 0.1, 10.0);
        }
        assert!((at(&m, 2.0) - 3.5).abs() < 1e-6);
        // from 7.5 m, near: rays to 9.6 m pass the far cell, 5 passes clear it
        for _ in 0..5 {
            m.insert_scan(Pose2::new(7.5, 0.0, 0.0), &[(2.1, 0.0)], 0.1, 10.0);
        }
        assert!(at(&m, 9.0) < 0.6, "{}", at(&m, 9.0));
    }

    #[test]
    fn cap_only_marks_a_far_leg_at_once_but_keeps_it_weak() {
        let mut m = LogOddsMap::new(0.05, 0.85, 0.25, 3.5);
        m.set_range_weight(4.0, 0.3, true);
        m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(9.0, 0.0)], 0.1, 10.0);
        // one hit at 9 m: the full 0.85 step, over the 0.6 publish threshold
        assert!((m.get(m.cell(9.0), m.cell(0.0)) - 0.85).abs() < 1e-6);
        for _ in 0..20 {
            m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(9.0, 0.0)], 0.1, 10.0);
        }
        // capped at 3.5 x 0.417
        assert!((m.get(m.cell(9.0), m.cell(0.0)) - 3.5 * (1.0 - 0.7 * 5.0 / 6.0)).abs() < 1e-3);
    }

    #[test]
    fn hysteresis_keeps_published_walls_until_clearly_missed() {
        let mut m = LogOddsMap::new(0.05, 0.85, 0.25, 3.5);
        let wall = (1.0, 0.0);
        let at = |g: &Grid| g.get(g.world_to_cell(1.01, 0.01).unwrap());
        m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[wall], 0.1, 5.0);
        let g1 = m.to_grid_hysteresis(0.6, 0.3, -0.2, 2, None);
        assert_eq!(at(&g1), 100);
        // one ray through the wall cell: 0.6, no longer above the on threshold
        m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(2.0, 0.0)], 0.1, 5.0);
        assert_eq!(at(&m.to_grid(0.6, -0.2, 2)), UNKNOWN);
        let g2 = m.to_grid_hysteresis(0.6, 0.3, -0.2, 2, Some(&g1));
        assert_eq!(at(&g2), 100);
        // without a published history the same value is not occupied
        assert_eq!(at(&m.to_grid_hysteresis(0.6, 0.3, -0.2, 2, None)), UNKNOWN);
        // missed again until below keep: released, then free once below the free threshold
        for _ in 0..2 {
            m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(2.0, 0.0)], 0.1, 5.0);
        }
        assert_ne!(at(&m.to_grid_hysteresis(0.6, 0.3, -0.2, 2, Some(&g2))), 100);
    }

    #[test]
    fn max_range_is_free_only() {
        let mut m = LogOddsMap::new(0.05, 0.9, 0.4, 3.5);
        m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(12.0, 0.0)], 0.1, 5.0);
        assert!(m.get(m.cell(4.9), 0) < 0.0);
        assert_eq!(m.get(m.cell(5.5), 0), 0.0);
        assert!(m.get(m.cell(12.0), 0) == 0.0);
    }

    #[test]
    fn return_at_max_range_is_not_a_hit() {
        let mut m = LogOddsMap::new(0.05, 0.9, 0.4, 3.5);
        // a return exactly at the limit (and one inside the margin) must not mark an obstacle
        m.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(10.0, 0.0), (9.95, 0.0)], 0.1, 10.0);
        assert!(m.get(m.cell(10.0), 0) < 0.0);
        assert!(m.get(m.cell(9.95), 0) < 0.0);
        assert!(m.get(m.cell(9.5), 0) < 0.0);
        // a real return inside the range is still an occupied hit
        let mut h = LogOddsMap::new(0.05, 0.9, 0.4, 3.5);
        h.insert_scan(Pose2::new(0.0, 0.0, 0.0), &[(5.0, 0.0)], 0.1, 10.0);
        assert!(h.get(h.cell(5.0), 0) > 0.5);
    }
}
