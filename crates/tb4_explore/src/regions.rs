//! Unfinished work grouped into places. A quadtree over the work points (unseen wall views, frontiers): radius
//! queries join points within `join` m into regions, and a Barnes-Hut sum gives the pull of all the work at a
//! point, far groups taken whole by their centre of mass.

/// one piece of unfinished work: where, how much (cells), and how far by path from the robot (m)
#[derive(Debug, Clone, Copy)]
pub struct Work {
    pub at: (f64, f64),
    pub mass: f64,
    pub distance: f64,
}

#[derive(Debug, Clone)]
pub struct Region {
    /// centre of mass
    pub center: (f64, f64),
    pub mass: f64,
    /// indices into the work list
    pub members: Vec<usize>,
    /// path distance from the robot to its nearest member (m)
    pub distance: f64,
    /// the quadtree square (min corner, side) for `squares`, None for `regions`
    pub square: Option<((f64, f64), f64)>,
}

#[derive(Debug, Clone)]
struct Node {
    min: (f64, f64),
    size: f64,
    mass: f64,
    com: (f64, f64),
    kids: Option<[usize; 4]>,
    items: Vec<usize>,
}

/// points per leaf before it splits
const LEAF_ITEMS: usize = 4;
/// smallest square side (m): points closer than this stay in one leaf
const MIN_SIZE: f64 = 0.25;

#[derive(Debug, Clone)]
pub struct QuadTree {
    nodes: Vec<Node>,
    work: Vec<Work>,
}

impl QuadTree {
    pub fn new(work: &[Work]) -> Self {
        let mut t = QuadTree { nodes: Vec::new(), work: work.to_vec() };
        if work.is_empty() {
            return t;
        }
        let (mut lo, mut hi) = ((f64::INFINITY, f64::INFINITY), (f64::NEG_INFINITY, f64::NEG_INFINITY));
        for w in work {
            lo = (lo.0.min(w.at.0), lo.1.min(w.at.1));
            hi = (hi.0.max(w.at.0), hi.1.max(w.at.1));
        }
        let size = (hi.0 - lo.0).max(hi.1 - lo.1).max(MIN_SIZE) + 1e-6;
        t.build(lo, size, (0..work.len()).collect());
        t
    }

    fn build(&mut self, min: (f64, f64), size: f64, items: Vec<usize>) -> usize {
        let mass: f64 = items.iter().map(|&i| self.work[i].mass).sum();
        let com = if mass > 0.0 {
            let (sx, sy) = items.iter().fold((0.0, 0.0), |a, &i| (a.0 + self.work[i].at.0 * self.work[i].mass, a.1 + self.work[i].at.1 * self.work[i].mass));
            (sx / mass, sy / mass)
        } else {
            (min.0 + size / 2.0, min.1 + size / 2.0)
        };
        let id = self.nodes.len();
        self.nodes.push(Node { min, size, mass, com, kids: None, items: Vec::new() });
        if items.len() <= LEAF_ITEMS || size / 2.0 < MIN_SIZE {
            self.nodes[id].items = items;
            return id;
        }
        let half = size / 2.0;
        let mut parts: [Vec<usize>; 4] = Default::default();
        for i in items {
            let (x, y) = self.work[i].at;
            let q = usize::from(x >= min.0 + half) + 2 * usize::from(y >= min.1 + half);
            parts[q].push(i);
        }
        let mut kids = [0; 4];
        for (q, part) in parts.into_iter().enumerate() {
            let m = (min.0 + half * (q % 2) as f64, min.1 + half * (q / 2) as f64);
            kids[q] = self.build(m, half, part);
        }
        self.nodes[id].kids = Some(kids);
        id
    }

    /// indices of the points within r of p
    pub fn within(&self, p: (f64, f64), r: f64) -> Vec<usize> {
        let mut out = Vec::new();
        let mut stack = if self.nodes.is_empty() { vec![] } else { vec![0] };
        while let Some(n) = stack.pop() {
            let nd = &self.nodes[n];
            // nearest point of the square to p
            let cx = p.0.clamp(nd.min.0, nd.min.0 + nd.size);
            let cy = p.1.clamp(nd.min.1, nd.min.1 + nd.size);
            if (cx - p.0).hypot(cy - p.1) > r {
                continue;
            }
            match nd.kids {
                Some(k) => stack.extend(k),
                None => out.extend(nd.items.iter().copied().filter(|&i| dist(self.work[i].at, p) <= r)),
            }
        }
        out
    }

    /// Barnes-Hut sum of mass / (1 + d^2) over all points, a square taken whole when size / d < theta
    pub fn pull(&self, p: (f64, f64), theta: f64) -> f64 {
        let mut sum = 0.0;
        let mut stack = if self.nodes.is_empty() { vec![] } else { vec![0] };
        while let Some(n) = stack.pop() {
            let nd = &self.nodes[n];
            if nd.mass <= 0.0 {
                continue;
            }
            let d = dist(nd.com, p);
            match nd.kids {
                Some(k) if nd.size >= theta * d => stack.extend(k),
                Some(_) => sum += nd.mass / (1.0 + d * d),
                None => sum += nd.items.iter().map(|&i| self.work[i].mass / (1.0 + dist(self.work[i].at, p).powi(2))).sum::<f64>(),
            }
        }
        sum
    }

    /// the quadtree squares of side `side` or less that hold work, each one region: a chain of points along the
    /// walls grew into one region over the whole map (sim lab, 2 m chains: one place for 248 s)
    pub fn squares(&self, side: f64) -> Vec<Region> {
        let mut out = Vec::new();
        let mut stack = if self.nodes.is_empty() { vec![] } else { vec![0] };
        while let Some(n) = stack.pop() {
            let nd = &self.nodes[n];
            match nd.kids {
                Some(k) if nd.size > side => stack.extend(k),
                _ => {
                    let members = self.under(n);
                    if !members.is_empty() {
                        out.push(Region { square: Some((nd.min, nd.size)), ..self.region_of(members) });
                    }
                }
            }
        }
        out
    }

    /// the points under node n
    fn under(&self, n: usize) -> Vec<usize> {
        let mut out = Vec::new();
        let mut stack = vec![n];
        while let Some(m) = stack.pop() {
            match self.nodes[m].kids {
                Some(k) => stack.extend(k),
                None => out.extend(self.nodes[m].items.iter().copied()),
            }
        }
        out
    }

    fn region_of(&self, members: Vec<usize>) -> Region {
        let mass: f64 = members.iter().map(|&i| self.work[i].mass).sum();
        let (sx, sy) = members.iter().fold((0.0, 0.0), |a, &i| (a.0 + self.work[i].at.0 * self.work[i].mass, a.1 + self.work[i].at.1 * self.work[i].mass));
        let center = if mass > 0.0 { (sx / mass, sy / mass) } else { self.work[members[0]].at };
        let distance = members.iter().map(|&i| self.work[i].distance).fold(f64::INFINITY, f64::min);
        Region { center, mass, members, distance, square: None }
    }

    /// points chained within `join` m of each other, as regions
    pub fn regions(&self, join: f64) -> Vec<Region> {
        let n = self.work.len();
        let mut parent: Vec<usize> = (0..n).collect();
        fn root(p: &mut [usize], mut i: usize) -> usize {
            while p[i] != i {
                p[i] = p[p[i]];
                i = p[i];
            }
            i
        }
        for i in 0..n {
            for j in self.within(self.work[i].at, join) {
                let (a, b) = (root(&mut parent, i), root(&mut parent, j));
                if a != b {
                    parent[a.max(b)] = a.min(b);
                }
            }
        }
        let mut by_root: std::collections::BTreeMap<usize, Vec<usize>> = std::collections::BTreeMap::new();
        for i in 0..n {
            let r = root(&mut parent, i);
            by_root.entry(r).or_default().push(i);
        }
        by_root.into_values().map(|members| self.region_of(members)).collect()
    }
}

fn dist(a: (f64, f64), b: (f64, f64)) -> f64 {
    (a.0 - b.0).hypot(a.1 - b.1)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn w(x: f64, y: f64, mass: f64) -> Work {
        Work { at: (x, y), mass, distance: x.hypot(y) }
    }

    #[test]
    fn within_matches_brute_force() {
        let pts: Vec<Work> = (0..200).map(|i| w((i * 37 % 101) as f64 * 0.13, (i * 53 % 97) as f64 * 0.11, 1.0)).collect();
        let t = QuadTree::new(&pts);
        for &(p, r) in &[((3.0, 4.0), 1.5), ((0.0, 0.0), 0.5), ((12.0, 9.0), 4.0)] {
            let mut got = t.within(p, r);
            got.sort_unstable();
            let want: Vec<usize> = (0..pts.len()).filter(|&i| dist(pts[i].at, p) <= r).collect();
            assert_eq!(got, want);
        }
    }

    #[test]
    fn pull_is_close_to_the_exact_sum() {
        let pts: Vec<Work> = (0..300).map(|i| w((i * 37 % 101) as f64 * 0.2, (i * 53 % 97) as f64 * 0.2, 1.0 + (i % 5) as f64)).collect();
        let t = QuadTree::new(&pts);
        let p = (-5.0, 3.0);
        let exact: f64 = pts.iter().map(|q| q.mass / (1.0 + dist(q.at, p).powi(2))).sum();
        assert!((t.pull(p, 0.0) - exact).abs() < 1e-9);
        assert!((t.pull(p, 0.5) - exact).abs() / exact < 0.05);
    }

    #[test]
    fn two_groups_make_two_regions() {
        let mut pts: Vec<Work> = (0..10).map(|i| w(0.3 * i as f64, 0.0, 10.0)).collect();
        pts.extend((0..5).map(|i| w(10.0 + 0.3 * i as f64, 5.0, 4.0)));
        let mut rs = QuadTree::new(&pts).regions(1.0);
        rs.sort_by(|a, b| b.mass.total_cmp(&a.mass));
        assert_eq!(rs.len(), 2);
        assert_eq!(rs[0].members.len(), 10);
        assert!((rs[0].mass - 100.0).abs() < 1e-9 && (rs[1].mass - 20.0).abs() < 1e-9);
        assert!(dist(rs[1].center, (10.6, 5.0)) < 1e-9);
        assert!((rs[0].distance - 0.0).abs() < 1e-9);
    }

    #[test]
    fn a_long_wall_splits_into_squares() {
        // 20 m of wall, a point every 0.4 m: one chain, but squares of 4 m or less
        let pts: Vec<Work> = (0..50).map(|i| w(0.4 * i as f64, 0.0, 5.0)).collect();
        let t = QuadTree::new(&pts);
        assert_eq!(t.regions(1.0).len(), 1);
        let sq = t.squares(4.0);
        assert!(sq.len() >= 5, "{}", sq.len());
        assert_eq!(sq.iter().map(|r| r.members.len()).sum::<usize>(), 50);
        assert!((sq.iter().map(|r| r.mass).sum::<f64>() - 250.0).abs() < 1e-9);
        for r in &sq {
            let xs: Vec<f64> = r.members.iter().map(|&i| pts[i].at.0).collect();
            let span = xs.iter().cloned().fold(f64::NEG_INFINITY, f64::max) - xs.iter().cloned().fold(f64::INFINITY, f64::min);
            assert!(span <= 4.0 + 1e-6, "{span}");
        }
    }

    #[test]
    fn empty_and_single() {
        assert!(QuadTree::new(&[]).regions(1.0).is_empty());
        let t = QuadTree::new(&[w(1.0, 1.0, 3.0)]);
        assert_eq!(t.regions(1.0).len(), 1);
        assert!((t.pull((1.0, 1.0), 0.5) - 3.0).abs() < 1e-9);
    }
}
