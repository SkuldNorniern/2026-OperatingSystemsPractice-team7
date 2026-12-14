mod graph;
pub mod icp;
mod map;
mod matcher;
pub mod se2;
pub mod sim;
pub mod smooth;

use std::collections::HashSet;
use std::time::Instant;

use tb4_core::{Grid, GridMeta, Pose2};

use crate::graph::Edge;
use crate::icp::{IcpParams, PointMap, icp};
use crate::map::LogOddsMap;
use crate::matcher::{MatchField, SearchWindow, match_scan};
use crate::se2::{apply, between, compose, inverse, wrap};

#[derive(Debug, Clone)]
pub struct SlamParams {
    pub resolution: f64,
    pub min_travel_dist: f64,
    pub min_travel_yaw: f64,
    pub min_range: f64,
    /// hits beyond this become free-only rays truncated here
    pub max_range: f64,
    /// walls are drawn to this range, matching still uses max_range: far hits at a shallow angle drew
    /// a second east wall (live 20261214_191101). 0 = max_range
    pub draw_range: f64,
    /// hits past this m count less in the map, down to far_weight at max_range; 0 = off
    pub near_range: f64,
    pub far_weight: f64,
    /// far hits keep the full step, only their cap is lowered (thin legs seen from far still show)
    pub far_cap_only: bool,
    pub search_lin: f64,
    pub search_ang: f64,
    /// None: derived from the scan's max range and the map resolution
    pub search_ang_res: Option<f64>,
    /// score *= exp(-(w_lin * d^2 + w_ang * dyaw^2)) relative to the odometry prediction
    pub prior_weight_lin: f64,
    pub prior_weight_ang: f64,
    pub likelihood_sigma: f64,
    pub min_match_score: f64,
    pub log_odds_hit: f32,
    pub log_odds_miss: f32,
    pub log_odds_clamp: f32,
    pub occupied_threshold: f32,
    /// published map only (`published_map`): a cell turns occupied above `publish_occupied_on` and,
    /// once published occupied, stays so while above `publish_occupied_keep` (hysteresis against
    /// flicker at wall edges). Keep it > 0: cells a redraw no longer hits fall to <= 0 and clear.
    /// The scan matcher keeps using `occupied_threshold`.
    pub publish_occupied_on: f32,
    pub publish_occupied_keep: f32,
    pub free_threshold: f32,
    pub map_margin: i32,
    pub keyframe_dist: f64,
    pub keyframe_yaw: f64,
    pub seq_sigma_lin: f64,
    pub seq_sigma_ang: f64,
    pub loop_search_radius: f64,
    /// link loops to oldest keyframe in radius, not nearest: ties global yaw back to start
    pub loop_prefer_oldest: bool,
    /// keyframes between the current one and any loop candidate
    pub loop_min_gap: usize,
    pub loop_search_lin: f64,
    pub loop_search_ang: f64,
    pub loop_min_score: f64,
    /// two consecutive loop matches must imply the same correction within these bounds
    pub loop_consistency_lin: f64,
    pub loop_consistency_ang: f64,
    pub loop_cooldown: usize,
    pub loop_sigma_lin: f64,
    pub loop_sigma_ang: f64,
    pub loop_max_chi2: f64,
    /// dynamic covariance scaling on loop edges (graph::dcs_scale): a loop the rest of the graph contradicts
    /// fades out instead of bending the map, also one accepted earlier. Same units as loop_max_chi2. 0 = off
    pub loop_robust_phi: f64,
    /// m: a loop match may move the robot by its rotation correction x the path since the anchor plus this
    /// plus `loop_unexplained_per_m` x path; more is not odometry drift but an aliased match. 0 = off
    pub loop_max_unexplained: f64,
    pub loop_unexplained_per_m: f64,
    pub opt_iterations: usize,
    /// after a loop closure the map is redrawn only if a keyframe moved more than this (m) or
    /// turned more than redraw_min_turn (rad) from the pose it is drawn at
    pub redraw_min_shift: f64,
    pub redraw_min_turn: f64,
    /// redraw the map after a loop closure on a background thread: tracking goes on against the old map in
    /// the old frame meanwhile, and the corrected poses and new map take effect together when it is done
    pub background_redraw: bool,
    /// point-to-line icp after grid match, against raw keyframe points
    pub icp: bool,
    pub icp_voxel: f64,
    pub icp_normal_radius: f64,
    /// icp map points need a line-like neighbourhood: minor / major spread ratio at most this
    pub icp_max_flatness: f64,
    /// icp matches against the scans of at most this many keyframes nearest to the pose,
    /// so its point map does not grow with the run
    pub icp_max_keyframes: usize,
}

impl Default for SlamParams {
    fn default() -> Self {
        Self {
            resolution: 0.05,
            min_travel_dist: 0.1,
            min_travel_yaw: 0.1,
            min_range: 0.15,
            max_range: 8.0,
            draw_range: 0.0,
            near_range: 0.0,
            far_weight: 1.0,
            far_cap_only: false,
            search_lin: 0.3,
            search_ang: 0.35,
            search_ang_res: None,
            prior_weight_lin: 2.0,
            prior_weight_ang: 1.0,
            likelihood_sigma: 0.08,
            min_match_score: 0.35,
            log_odds_hit: 0.85,
            log_odds_miss: -0.25,
            log_odds_clamp: 3.5,
            occupied_threshold: 0.6,
            publish_occupied_on: 0.6,
            publish_occupied_keep: 0.3,
            free_threshold: -0.2,
            map_margin: 10,
            keyframe_dist: 0.3,
            keyframe_yaw: 0.35,
            seq_sigma_lin: 0.02,
            seq_sigma_ang: 0.01,
            loop_search_radius: 2.5,
            loop_prefer_oldest: false,
            loop_min_gap: 20,
            loop_search_lin: 0.8,
            loop_search_ang: 0.4,
            loop_min_score: 0.55,
            loop_consistency_lin: 0.15,
            loop_consistency_ang: 0.05,
            loop_cooldown: 5,
            loop_sigma_lin: 0.05,
            loop_sigma_ang: 0.02,
            loop_max_chi2: 30.0,
            loop_robust_phi: 0.0,
            loop_max_unexplained: 0.0,
            loop_unexplained_per_m: 0.02,
            opt_iterations: 15,
            redraw_min_shift: 0.05,
            redraw_min_turn: 0.015,
            background_redraw: true,
            icp: true,
            icp_voxel: 0.025,
            icp_normal_radius: 0.12,
            icp_max_flatness: 0.1,
            icp_max_keyframes: 10,
        }
    }
}

#[derive(Debug, Clone, Default)]
pub struct SlamStats {
    pub scans_processed: u64,
    pub scans_skipped: u64,
    pub match_fallbacks: u64,
    pub keyframes: usize,
    pub loop_closures: u64,
    pub loop_rejections: u64,
    /// loop matches dropped because odometry drift cannot explain them (`loop_max_unexplained`)
    pub loop_implausible: u64,
    pub last_score: f64,
    pub last_match_ms: f64,
    /// icp refinement incl. rebuilding its point map, 0 when skipped
    pub last_icp_ms: f64,
    /// loop candidate search on the latest keyframe, 0 when no new keyframe
    pub last_loop_search_ms: f64,
    pub last_update_ms: f64,
    pub mean_update_ms: f64,
    pub max_update_ms: f64,
    pub last_optimisation_ms: f64,
    /// how far the last accepted loop match moved the current keyframe from its estimate (m, rad)
    pub last_loop_correction: (f64, f64),
    pub last_rebuild_ms: f64,
    pub map_redraws: u64,
    pub icp_used: u64,
    pub icp_rejected: u64,
}

#[derive(Debug, Clone)]
struct StoredScan {
    rel: Pose2,
    points: Vec<(f32, f32)>,
}

#[derive(Debug, Clone)]
struct Keyframe {
    pose: Pose2,
    scans: Vec<StoredScan>,
    /// pose its scans are drawn at in the current map
    drawn: Pose2,
}

#[derive(Debug, Clone, Copy)]
struct LoopCand {
    kf: usize,
    anchor: usize,
    z: Pose2,
    est: Pose2,
    matched: Pose2,
}

pub struct Slam {
    p: SlamParams,
    map: LogOddsMap,
    kfs: Vec<Keyframe>,
    edges: Vec<Edge>,
    pose: Pose2,
    map_to_odom: Pose2,
    last_odom: Option<Pose2>,
    pending: Option<LoopCand>,
    last_loop_kf: Option<usize>,
    stats: SlamStats,
    update_ms_sum: f64,
    /// point map for icp, tagged with (keyframe count, loop count) it was built at
    points: Option<((Vec<usize>, u64), PointMap)>,
    /// last grid handed out by `published_map`, the hysteresis state
    published: Option<Grid>,
    redraw: Option<Redraw>,
}

/// a map being redrawn after a loop closure, for the optimized poses of the first `poses.len()` keyframes
struct Redraw {
    handle: std::thread::JoinHandle<LogOddsMap>,
    poses: Vec<Pose2>,
    /// scans the last of those keyframes had when the redraw started; later ones are added on top
    last_scans: usize,
    started: Instant,
}

fn ms(t: Instant) -> f64 {
    t.elapsed().as_secs_f64() * 1e3
}

fn downsample(pts: impl Iterator<Item = (f64, f64)>, res: f64, max_r: f64) -> Vec<(f64, f64)> {
    let mut seen = HashSet::new();
    pts.filter(|p| p.0.hypot(p.1) <= max_r)
        .filter(|p| seen.insert(((p.0 / res).floor() as i32, (p.1 / res).floor() as i32)))
        .collect()
}

impl Slam {
    pub fn new(params: SlamParams) -> Self {
        let mut map = LogOddsMap::new(
            params.resolution,
            params.log_odds_hit,
            params.log_odds_miss,
            params.log_odds_clamp,
        );
        map.set_range_weight(params.near_range, params.far_weight as f32, params.far_cap_only);
        Self {
            p: params,
            map,
            kfs: Vec::new(),
            edges: Vec::new(),
            pose: Pose2::default(),
            map_to_odom: Pose2::default(),
            last_odom: None,
            pending: None,
            last_loop_kf: None,
            stats: SlamStats::default(),
            update_ms_sum: 0.0,
            points: None,
            published: None,
            redraw: None,
        }
    }

    pub fn params(&self) -> &SlamParams {
        &self.p
    }

    pub fn pose(&self) -> Pose2 {
        self.pose
    }

    pub fn map_to_odom(&self) -> Pose2 {
        self.map_to_odom
    }

    pub fn stats(&self) -> &SlamStats {
        &self.stats
    }

    pub fn keyframes(&self) -> Vec<Pose2> {
        self.kfs.iter().map(|k| k.pose).collect()
    }

    pub fn loop_edges(&self) -> Vec<(usize, usize)> {
        self.edges.iter().filter(|e| e.is_loop).map(|e| (e.i, e.j)).collect()
    }

    /// Grid for publishing: like `occupancy`, with occupied-cell hysteresis against the previous call.
    pub fn published_map(&mut self) -> Grid {
        self.finish_redraw(false);
        let p = &self.p;
        let g = self.map.to_grid_hysteresis(
            p.publish_occupied_on,
            p.publish_occupied_keep.min(p.publish_occupied_on),
            p.free_threshold,
            p.map_margin,
            self.published.as_ref(),
        );
        self.published = Some(g.clone());
        g
    }

    pub fn occupancy(&self) -> Grid {
        self.map
            .to_grid(self.p.occupied_threshold, self.p.free_threshold, self.p.map_margin)
    }

    pub fn update(&mut self, odom: Pose2, points: &[(f64, f64)]) -> Option<Pose2> {
        let t0 = Instant::now();
        self.finish_redraw(false);
        self.stats.last_icp_ms = 0.0;
        self.stats.last_loop_search_ms = 0.0;
        let pose = match self.last_odom {
            None => odom,
            Some(last) => {
                let d = between(last, odom);
                if d.x.hypot(d.y) < self.p.min_travel_dist && d.yaw.abs() < self.p.min_travel_yaw {
                    self.stats.scans_skipped += 1;
                    return None;
                }
                let pred = compose(self.pose, d);
                self.match_front(pred, points)
            }
        };
        let pts: Vec<(f32, f32)> = points
            .iter()
            .filter(|p| p.0.is_finite() && p.1.is_finite() && p.0.hypot(p.1) >= self.p.min_range)
            .map(|&(x, y)| (x as f32, y as f32))
            .collect();
        self.pose = pose;
        self.last_odom = Some(odom);
        self.map.insert_scan(pose, &pts, self.p.min_range, self.p.draw_max());
        self.add_to_keyframes(pose, pts);
        self.map_to_odom = compose(self.pose, inverse(odom));

        let s = &mut self.stats;
        s.scans_processed += 1;
        s.keyframes = self.kfs.len();
        s.last_update_ms = ms(t0);
        s.max_update_ms = s.max_update_ms.max(s.last_update_ms);
        self.update_ms_sum += s.last_update_ms;
        s.mean_update_ms = self.update_ms_sum / s.scans_processed as f64;
        Some(self.pose)
    }

    fn match_front(&mut self, pred: Pose2, points: &[(f64, f64)]) -> Pose2 {
        let t = Instant::now();
        let p = &self.p;
        let q = downsample(
            points
                .iter()
                .copied()
                .filter(|q| q.0.is_finite() && q.1.is_finite() && q.0.hypot(q.1) >= p.min_range),
            p.resolution,
            p.max_range,
        );
        let result = self.map.bbox().and_then(|bb| {
            let reach = p.max_range + p.search_lin;
            let pad = (p.search_lin / p.resolution).ceil() as i32 + 2;
            let c = |v: f64| self.map.cell(v);
            let b = [
                c(pred.x - reach).max(bb[0] - pad),
                c(pred.y - reach).max(bb[1] - pad),
                c(pred.x + reach).min(bb[2] + pad),
                c(pred.y + reach).min(bb[3] + pad),
            ];
            if b[0] > b[2] || b[1] > b[3] {
                return None;
            }
            let field = MatchField::new(
                &self.map.window_grid(b, p.occupied_threshold),
                p.likelihood_sigma,
                p.search_lin,
            );
            let win = SearchWindow {
                lin: p.search_lin,
                ang: p.search_ang,
                ang_res: p.search_ang_res,
                w_lin: p.prior_weight_lin,
                w_ang: p.prior_weight_ang,
            };
            match_scan(&field, &q, pred, &win, p.min_match_score)
        });
        self.stats.last_match_ms = ms(t);
        match result {
            Some(m) => {
                self.stats.last_score = m.score;
                let t = Instant::now();
                let r = self.refine_icp(m.pose, &q);
                self.stats.last_icp_ms = ms(t);
                r
            }
            None => {
                self.stats.last_score = 0.0;
                self.stats.match_fallbacks += 1;
                pred
            }
        }
    }

    /// grid match is limited by cell size and lets yaw random walk, icp on raw points is sub-cell
    fn refine_icp(&mut self, pose: Pose2, q: &[(f64, f64)]) -> Pose2 {
        if !self.p.icp || self.kfs.is_empty() {
            return pose;
        }
        let r = self.p.max_range;
        let mut near: Vec<(f64, usize)> = self
            .kfs
            .iter()
            .enumerate()
            .map(|(i, k)| (k.pose.distance_to(pose.x, pose.y), i))
            .filter(|&(d, _)| d <= r)
            .collect();
        let max = self.p.icp_max_keyframes.max(1);
        if near.len() > max {
            near.select_nth_unstable_by(max - 1, |a, b| a.0.total_cmp(&b.0));
            near.truncate(max);
        }
        let mut ids: Vec<usize> = near.into_iter().map(|(_, i)| i).collect();
        ids.sort_unstable();
        let tag = (ids, self.stats.loop_closures);
        if self.points.as_ref().is_none_or(|(t, _)| *t != tag) {
            let kfs = &self.kfs;
            let pts = tag.0.iter().map(|&i| &kfs[i]).flat_map(|k: &Keyframe| {
                k.scans.iter().flat_map(move |s| {
                    let t = compose(k.pose, s.rel);
                    s.points.iter().map(move |&(x, y)| apply(t, (x as f64, y as f64)))
                })
            });
            let map = PointMap::new(pts, self.p.icp_voxel, self.p.icp_normal_radius, self.p.icp_max_flatness);
            self.points = Some((tag, map));
        }
        let map = &self.points.as_ref().unwrap().1;
        match icp(map, q, pose, &IcpParams::default()) {
            Some(r) if r.distance_to(pose.x, pose.y) < 2.0 * self.p.resolution && wrap(r.yaw - pose.yaw).abs() < 0.05 => {
                self.stats.icp_used += 1;
                r
            }
            _ => {
                self.stats.icp_rejected += 1;
                pose
            }
        }
    }

    fn add_to_keyframes(&mut self, pose: Pose2, points: Vec<(f32, f32)>) {
        if let Some(k) = self.kfs.last_mut() {
            let d = between(k.pose, pose);
            if d.x.hypot(d.y) < self.p.keyframe_dist && d.yaw.abs() < self.p.keyframe_yaw {
                k.scans.push(StoredScan { rel: d, points });
                return;
            }
            let n = self.kfs.len();
            let (sl, sa) = (self.p.seq_sigma_lin, self.p.seq_sigma_ang);
            self.edges.push(Edge {
                i: n - 1,
                j: n,
                z: d,
                info: [1.0 / (sl * sl), 1.0 / (sl * sl), 1.0 / (sa * sa)],
                is_loop: false,
            });
        }
        self.kfs.push(Keyframe {
            pose,
            scans: vec![StoredScan {
                rel: Pose2::default(),
                points,
            }],
            drawn: pose,
        });
        let t = Instant::now();
        self.try_loop_closure();
        self.stats.last_loop_search_ms = ms(t);
    }

    fn try_loop_closure(&mut self) {
        let p = &self.p;
        let c = self.kfs.len() - 1;
        if self.redraw.is_some() || c < p.loop_min_gap || self.last_loop_kf.is_some_and(|l| c < l + p.loop_cooldown) {
            return;
        }
        let cur = self.kfs[c].pose;
        let old = &self.kfs[..=c - p.loop_min_gap];
        let dist = |k: &Keyframe| k.pose.distance_to(cur.x, cur.y);
        let mut near = (0..old.len()).filter(|&j| dist(&old[j]) <= p.loop_search_radius);
        let found = if p.loop_prefer_oldest {
            near.next()
        } else {
            near.min_by(|&a, &b| dist(&old[a]).total_cmp(&dist(&old[b])))
        };
        let Some(anchor) = found else {
            self.pending = None;
            return;
        };

        let res = p.resolution;
        let reach = p.max_range + p.loop_search_lin;
        let pad = (p.loop_search_lin / res).ceil() as i32 + 2;
        let cell = |v: f64| (v / res).floor() as i32;
        let lim = [
            cell(cur.x - reach),
            cell(cur.y - reach),
            cell(cur.x + reach),
            cell(cur.y + reach),
        ];
        let mut hits = Vec::new();
        let mut bb = [i32::MAX, i32::MAX, i32::MIN, i32::MIN];
        // oldest anchor: match only its own scans so the edge really ties to it, not to drifted neighbours
        let local = |j: usize| !p.loop_prefer_oldest || (anchor..anchor + 4).contains(&j);
        for (_, k) in old.iter().enumerate().filter(|&(j, k)| local(j) && dist(k) <= 1.5 * p.loop_search_radius) {
            for s in &k.scans {
                let t = compose(k.pose, s.rel);
                for &(x, y) in &s.points {
                    let (x, y) = (x as f64, y as f64);
                    if x.hypot(y) > p.max_range {
                        continue;
                    }
                    let (wx, wy) = apply(t, (x, y));
                    let (cx, cy) = (cell(wx), cell(wy));
                    if cx < lim[0] || cy < lim[1] || cx > lim[2] || cy > lim[3] {
                        continue;
                    }
                    bb = [bb[0].min(cx), bb[1].min(cy), bb[2].max(cx), bb[3].max(cy)];
                    hits.push((cx, cy));
                }
            }
        }
        if hits.is_empty() {
            return;
        }
        let b = [bb[0] - pad, bb[1] - pad, bb[2] + pad, bb[3] + pad];
        let meta = GridMeta {
            width: (b[2] - b[0] + 1) as u32,
            height: (b[3] - b[1] + 1) as u32,
            resolution: res,
            origin_x: b[0] as f64 * res,
            origin_y: b[1] as f64 * res,
        };
        let mut grid = Grid::filled(meta, 0);
        for (cx, cy) in hits {
            let i = ((cy - b[1]) * meta.width as i32 + (cx - b[0])) as usize;
            grid.data[i] = 100;
        }
        let field = MatchField::new(&grid, p.likelihood_sigma, p.loop_search_lin);

        let mut q = Vec::new();
        for k in &self.kfs[c.saturating_sub(2)..=c] {
            let rel = between(cur, k.pose);
            for s in &k.scans {
                let t = compose(rel, s.rel);
                q.extend(s.points.iter().map(|&(x, y)| apply(t, (x as f64, y as f64))));
            }
        }
        let q = downsample(q.into_iter(), res, p.max_range);
        let win = SearchWindow {
            lin: p.loop_search_lin,
            ang: p.loop_search_ang,
            ang_res: p.search_ang_res,
            w_lin: 0.0,
            w_ang: 0.0,
        };
        let Some(m) = match_scan(&field, &q, cur, &win, p.loop_min_score) else {
            self.pending = None;
            return;
        };
        // drift check: odometry since the anchor must be able to explain the correction. A heading error carried
        // along the path explains up to |rotation| x path of it; the rest must stay under
        // loop_max_unexplained + loop_unexplained_per_m x path. Repeating geometry (chair legs, box rows) gave
        // sim loops of 0.5 m pure translation after 3 m of travel (1.3 rad/s, seeds 7, 9, 14: 0.46 m pose error
        // for 100-200 s); the real bags' largest matches have at most 0.20 m unexplained (0.91 m with 0.09 rad
        // over 8.5 m, 0.85 m with 0.29 rad over 2.8 m)
        if p.loop_max_unexplained > 0.0 {
            let path: f64 = self.kfs[anchor..=c].windows(2).map(|w| w[0].pose.distance_to(w[1].pose.x, w[1].pose.y)).sum();
            let lin = m.pose.distance_to(cur.x, cur.y);
            let rot = wrap(m.pose.yaw - cur.yaw).abs();
            if lin - rot * path > p.loop_max_unexplained + p.loop_unexplained_per_m * path {
                self.stats.loop_implausible += 1;
                self.pending = None;
                return;
            }
        }
        let cand = LoopCand {
            kf: c,
            anchor,
            z: between(self.kfs[anchor].pose, m.pose),
            est: cur,
            matched: m.pose,
        };
        let (cl, ca) = (p.loop_consistency_lin, p.loop_consistency_ang);
        let confirmed = self.pending.take().filter(|prev| {
            let pred = compose(compose(prev.matched, inverse(prev.est)), cur);
            c - prev.kf <= 3 && pred.distance_to(m.pose.x, m.pose.y) <= cl && wrap(pred.yaw - m.pose.yaw).abs() <= ca
        });
        match confirmed {
            Some(prev) => self.close_loop(&[prev, cand]),
            None => self.pending = Some(cand),
        }
    }

    fn close_loop(&mut self, cands: &[LoopCand]) {
        let t = Instant::now();
        let last = cands.last().expect("loop candidates");
        let corr = between(last.est, last.matched);
        let correction = (corr.x.hypot(corr.y), corr.yaw.abs());
        let n_before = self.edges.len();
        let (ll, la) = (self.p.loop_sigma_lin, self.p.loop_sigma_ang);
        for cd in cands {
            self.edges.push(Edge {
                i: cd.anchor,
                j: cd.kf,
                z: cd.z,
                info: [1.0 / (ll * ll), 1.0 / (ll * ll), 1.0 / (la * la)],
                is_loop: true,
            });
        }
        let mut poses: Vec<Pose2> = self.kfs.iter().map(|k| k.pose).collect();
        graph::optimize_robust(&mut poses, &self.edges, self.p.opt_iterations, self.p.loop_robust_phi);
        self.stats.last_optimisation_ms = ms(t);
        if self.edges[n_before..]
            .iter()
            .any(|e| graph::edge_chi2(&poses, e) > self.p.loop_max_chi2)
        {
            self.edges.truncate(n_before);
            self.stats.loop_rejections += 1;
            return;
        }
        // redraw only when some keyframe is now further than the tolerance from where the map has it:
        // redrawing for sub-cell moves shifts walls by a cell here and there on every loop
        let (mut moved, mut turned) = (0.0f64, 0.0f64);
        for (k, &np) in self.kfs.iter().zip(&poses) {
            moved = moved.max(k.drawn.distance_to(np.x, np.y));
            turned = turned.max(wrap(k.drawn.yaw - np.yaw).abs());
        }
        let redraw = moved > self.p.redraw_min_shift || turned > self.p.redraw_min_turn;
        self.stats.loop_closures += 1;
        self.stats.last_loop_correction = correction;
        self.last_loop_kf = Some(self.kfs.len() - 1);
        if redraw && self.p.background_redraw {
            let jobs: Vec<(Pose2, Vec<(f32, f32)>)> = self
                .kfs
                .iter()
                .zip(&poses)
                .flat_map(|(k, &np)| k.scans.iter().map(move |s| (compose(np, s.rel), s.points.clone())))
                .collect();
            let p = self.p.clone();
            let handle = std::thread::spawn(move || {
                let refs: Vec<(Pose2, &[(f32, f32)])> = jobs.iter().map(|(t, v)| (*t, v.as_slice())).collect();
                build_map(&p, &refs)
            });
            let last_scans = self.kfs.last().expect("keyframes exist").scans.len();
            self.redraw = Some(Redraw { handle, poses, last_scans, started: Instant::now() });
            return;
        }
        for (k, &np) in self.kfs.iter_mut().zip(&poses) {
            k.pose = np;
        }
        let last = self.kfs.last().expect("keyframes exist");
        self.pose = compose(last.pose, last.scans.last().expect("keyframe has a scan").rel);
        if redraw {
            let t = Instant::now();
            self.rebuild_map();
            for k in &mut self.kfs {
                k.drawn = k.pose;
            }
            self.stats.last_rebuild_ms = ms(t);
            self.stats.map_redraws += 1;
        }
    }

    /// Takes in a finished background redraw (`wait`: block until it is done): moves the keyframes to their
    /// optimized poses, those added since by the same correction, draws their scans into the new map and
    /// swaps it in. Returns true when it did.
    pub fn finish_redraw(&mut self, wait: bool) -> bool {
        if !self.redraw.as_ref().is_some_and(|r| wait || r.handle.is_finished()) {
            return false;
        }
        let r = self.redraw.take().expect("checked above");
        let mut map = r.handle.join().expect("redraw thread");
        let n = r.poses.len();
        let corr = compose(r.poses[n - 1], inverse(self.kfs[n - 1].pose));
        let (min_r, max_r) = (self.p.min_range, self.p.draw_max());
        for (i, k) in self.kfs.iter_mut().enumerate() {
            k.pose = if i < n { r.poses[i] } else { compose(corr, k.pose) };
            k.drawn = k.pose;
            let from = match i.cmp(&(n - 1)) {
                std::cmp::Ordering::Less => continue,
                std::cmp::Ordering::Equal => r.last_scans,
                std::cmp::Ordering::Greater => 0,
            };
            for s in &k.scans[from..] {
                map.insert_scan(compose(k.pose, s.rel), &s.points, min_r, max_r);
            }
        }
        self.map = map;
        self.pose = compose(corr, self.pose);
        if let Some(o) = self.last_odom {
            self.map_to_odom = compose(self.pose, inverse(o));
        }
        self.points = None;
        self.stats.last_rebuild_ms = ms(r.started);
        self.stats.map_redraws += 1;
        true
    }

    fn rebuild_map(&mut self) {
        let jobs: Vec<(Pose2, &[(f32, f32)])> = self
            .kfs
            .iter()
            .flat_map(|k| k.scans.iter().map(|s| (compose(k.pose, s.rel), s.points.as_slice())))
            .collect();
        self.map = build_map(&self.p, &jobs);
    }
}

/// the log-odds map of `jobs` (scan pose, points), the scans split over threads and the parts summed
fn build_map(p: &SlamParams, jobs: &[(Pose2, &[(f32, f32)])]) -> LogOddsMap {
    let threads = std::thread::available_parallelism().map_or(1, |n| n.get()).min(8);
    let chunk = jobs.len().div_ceil(threads).max(64);
    let empty = || {
        let mut m = LogOddsMap::new(p.resolution, p.log_odds_hit, p.log_odds_miss, p.log_odds_clamp);
        m.set_range_weight(p.near_range, p.far_weight as f32, p.far_cap_only);
        m
    };
    let parts: Vec<LogOddsMap> = std::thread::scope(|sc| {
        let handles: Vec<_> = jobs
            .chunks(chunk)
            .map(|part| {
                sc.spawn(move || {
                    let mut m = empty();
                    for (pose, pts) in part {
                        m.insert_scan(*pose, pts, p.min_range, p.draw_max());
                    }
                    m
                })
            })
            .collect();
        handles.into_iter().map(|h| h.join().expect("rebuild worker")).collect()
    });
    let mut map = empty();
    for part in &parts {
        map.merge_add(part);
    }
    map
}

impl SlamParams {
    /// the slam node's parameters (team7.yaml `slam`, same keys; defaults as SlamParams::default)
    /// the range walls are drawn to
    pub fn draw_max(&self) -> f64 {
        if self.draw_range > 0.0 { self.draw_range.min(self.max_range) } else { self.max_range }
    }

    pub fn from_params(p: &impl tb4_core::ParamGet) -> Self {
        let d = SlamParams::default();
        SlamParams {
            resolution: p.f64("resolution", d.resolution),
            min_travel_dist: p.f64("min_travel_dist", d.min_travel_dist),
            min_travel_yaw: p.f64("min_travel_yaw", d.min_travel_yaw),
            max_range: p.f64("max_range", d.max_range),
            draw_range: p.f64("draw_range", d.draw_range),
            near_range: p.f64("near_range", d.near_range),
            far_weight: p.f64("far_weight", d.far_weight),
            far_cap_only: p.bool("far_cap_only", d.far_cap_only),
            min_match_score: p.f64("min_match_score", d.min_match_score),
            loop_search_radius: p.f64("loop_search_radius", d.loop_search_radius),
            loop_prefer_oldest: p.bool("loop_prefer_oldest", d.loop_prefer_oldest),
            icp: p.bool("icp", d.icp),
            icp_max_flatness: p.f64("icp_max_flatness", d.icp_max_flatness),
            publish_occupied_on: p.f64("publish_occupied_on", d.publish_occupied_on as f64) as f32,
            publish_occupied_keep: p.f64("publish_occupied_keep", d.publish_occupied_keep as f64) as f32,
            loop_min_score: p.f64("loop_min_score", d.loop_min_score),
            loop_max_unexplained: p.f64("loop_max_unexplained", d.loop_max_unexplained),
            loop_unexplained_per_m: p.f64("loop_unexplained_per_m", d.loop_unexplained_per_m),
            loop_robust_phi: p.f64("loop_robust_phi", d.loop_robust_phi),
            prior_weight_ang: p.f64("prior_weight_ang", d.prior_weight_ang),
            prior_weight_lin: p.f64("prior_weight_lin", d.prior_weight_lin),
            ..d
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sim::{Lidar, OdomModel, Rng, World, drive};

    /// drives the room loop with mild odometry drift, calls `check` after every processed scan
    fn run_room(params: SlamParams, mut check: impl FnMut(&Slam)) -> Slam {
        let dt = 1.0 / 7.5;
        let wps = [(1.6, 0.0), (1.6, 1.8), (3.4, 1.8), (3.4, 0.2), (5.6, 0.6), (5.6, 3.6), (3.0, 3.7), (-0.2, 3.7), (-0.2, 0.8), (0.0, 0.0)];
        let world = World::room();
        let truth = drive(Pose2::default(), &wps, dt, 0.3, 0.8);
        let mut rng = Rng::new(3);
        let odom = OdomModel { trans_noise: 0.02, yaw_noise: 0.001, yaw_bias: 0.002, yaw_scale: 0.005 }.integrate(&truth, dt, &mut rng);
        let lidar = Lidar::default();
        let mut slam = Slam::new(params);
        for (t, o) in truth.iter().zip(&odom) {
            if slam.update(*o, &lidar.scan(&world, *t, &mut rng)).is_some() {
                check(&slam);
            }
        }
        slam
    }

    #[test]
    fn icp_point_map_is_bounded() {
        let p = SlamParams { icp_max_keyframes: 6, ..SlamParams::default() };
        let mut most = 0;
        let slam = run_room(p, |s| most = most.max(s.points.as_ref().map_or(0, |(tag, _)| tag.0.len())));
        assert!(slam.kfs.len() > 20, "{}", slam.kfs.len());
        assert_eq!(most, 6);
    }

    #[test]
    fn map_is_redrawn_only_for_large_corrections() {
        let mut always = run_room(SlamParams { redraw_min_shift: 0.0, redraw_min_turn: 0.0, ..SlamParams::default() }, |_| ());
        // the last redraw may still be running on its thread
        always.finish_redraw(true);
        let st = always.stats();
        assert!(st.loop_closures >= 2, "{st:?}");
        assert_eq!(st.map_redraws, st.loop_closures);
        let never = run_room(SlamParams { redraw_min_shift: 1e3, redraw_min_turn: 1e3, ..SlamParams::default() }, |_| ());
        assert!(never.stats().loop_closures >= 2);
        assert_eq!(never.stats().map_redraws, 0);
        // keyframes keep their optimised poses either way, only the drawing lags
        assert!(never.kfs.iter().any(|k| k.drawn.distance_to(k.pose.x, k.pose.y) > 1e-6 || k.drawn.yaw != k.pose.yaw));
    }
}
