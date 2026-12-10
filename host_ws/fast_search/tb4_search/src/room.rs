//! The room as walls and boxes, rasterized into an occupancy grid in the room frame.

use tb4_core::{Grid, GridMeta};

/// axis-aligned rectangle in the room frame (m)
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Rect {
    pub x0: f64,
    pub y0: f64,
    pub x1: f64,
    pub y1: f64,
}

impl Rect {
    pub const fn new(x0: f64, y0: f64, x1: f64, y1: f64) -> Self {
        Self { x0, y0, x1, y1 }
    }

    pub fn contains(&self, x: f64, y: f64) -> bool {
        x >= self.x0.min(self.x1)
            && x <= self.x0.max(self.x1)
            && y >= self.y0.min(self.y1)
            && y <= self.y0.max(self.y1)
    }

    /// rectangles from a flat list x0, y0, x1, y1, x0, ... (a ROS double array)
    pub fn from_flat(v: &[f64]) -> Vec<Rect> {
        v.chunks_exact(4)
            .map(|c| Rect::new(c[0], c[1], c[2], c[3]))
            .collect()
    }
}

/// Inner faces of the outer walls span [0, width] x [0, height]. `obstacles` stand inside the room and the
/// lidar sees them (pillars, columns, cabinets). `keepout` is floor the robot must not enter; with
/// `keepout_is_solid` the lidar sees it too and markers may be on its faces.
#[derive(Debug, Clone)]
pub struct RoomModel {
    pub width: f64,
    pub height: f64,
    pub obstacles: Vec<Rect>,
    pub keepout: Vec<Rect>,
    pub keepout_is_solid: bool,
}

/// wall band drawn around the interior (m)
const WALL: f64 = 0.3;

impl RoomModel {
    /// Read off the room drawing (19.82 x 11.35 m outside dimensions). Room frame: origin at the inner
    /// bottom-left corner, x along the long wall to the right, y up toward the wall with the pillars.
    /// Approximate (about +-0.2 m): good enough to localize and place viewpoints with clearance. A map saved
    /// on an earlier run (`reference_map`) replaces it when available.
    pub fn drawing() -> Self {
        Self {
            width: 19.0,
            height: 10.9,
            obstacles: vec![
                Rect::new(0.0, 10.45, 0.32, 10.9),    // top-left corner column
                Rect::new(7.47, 10.39, 8.0, 10.9),    // pillar on the top wall
                Rect::new(15.54, 10.39, 16.03, 10.9), // pillar on the top wall
                Rect::new(18.88, 3.7, 19.0, 10.45),   // cabinets along the upper right wall
            ],
            // hatched central area inside the lane loop
            keepout: vec![Rect::new(2.1, 1.25, 15.2, 9.0)],
            keepout_is_solid: false,
        }
    }

    pub fn meta(&self, res: f64) -> GridMeta {
        GridMeta {
            width: ((self.width + 2.0 * WALL) / res).ceil() as u32,
            height: ((self.height + 2.0 * WALL) / res).ceil() as u32,
            resolution: res,
            origin_x: -WALL,
            origin_y: -WALL,
        }
    }

    /// 100 for walls and obstacles (and a solid keep-out), 0 for free floor
    pub fn grid(&self, res: f64) -> Grid {
        let meta = self.meta(res);
        let mut g = Grid::filled(meta, 0);
        for cy in 0..meta.height {
            for cx in 0..meta.width {
                let c = tb4_core::Cell { x: cx, y: cy };
                let (x, y) = g.cell_to_world(c);
                let outside = x < 0.0 || y < 0.0 || x > self.width || y > self.height;
                let solid = self.obstacles.iter().any(|r| r.contains(x, y))
                    || (self.keepout_is_solid && self.keepout.iter().any(|r| r.contains(x, y)));
                if outside || solid {
                    g.set(c, 100);
                }
            }
        }
        g
    }
}

/// cells of `g` inside any of `rects` (keep-out mask, row-major like the grid)
pub fn mask(g: &Grid, rects: &[Rect]) -> Vec<bool> {
    let (w, h) = (g.meta.width, g.meta.height);
    let mut m = vec![false; w as usize * h as usize];
    if rects.is_empty() {
        return m;
    }
    for cy in 0..h {
        for cx in 0..w {
            let c = tb4_core::Cell { x: cx, y: cy };
            let (x, y) = g.cell_to_world(c);
            m[g.index(c)] = rects.iter().any(|r| r.contains(x, y));
        }
    }
    m
}

/// a map saved by nav2 map_saver / the mission node (map.yaml next to its .pgm), as a Grid:
/// 100 occupied, 0 free, -1 unknown
pub fn load_map_yaml(path: &std::path::Path) -> Result<Grid, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let field = |k: &str| -> Option<String> {
        text.lines().find_map(|l| {
            l.trim()
                .strip_prefix(k)
                .and_then(|r| r.trim_start().strip_prefix(':'))
                .map(|v| v.trim().to_owned())
        })
    };
    let image = field("image").ok_or("map yaml has no image")?;
    let image = image.trim_matches(|c| c == '"' || c == '\'');
    let res: f64 = field("resolution")
        .and_then(|v| v.parse().ok())
        .ok_or("map yaml has no resolution")?;
    let origin: Vec<f64> = field("origin")
        .ok_or("map yaml has no origin")?
        .trim_matches(|c| c == '[' || c == ']')
        .split(',')
        .filter_map(|v| v.trim().parse().ok())
        .collect();
    if origin.len() < 2 {
        return Err("bad origin".into());
    }
    let negate = field("negate").is_some_and(|v| v == "1");
    let occ: f64 = field("occupied_thresh")
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.65);
    let free: f64 = field("free_thresh")
        .and_then(|v| v.parse().ok())
        .unwrap_or(0.25);
    let img_path = path
        .parent()
        .unwrap_or(std::path::Path::new("."))
        .join(image);
    let bytes = std::fs::read(&img_path).map_err(|e| format!("{}: {e}", img_path.display()))?;
    let (w, h, maxv, data) = parse_pgm(&bytes)
        .ok_or_else(|| format!("{}: not a binary (P5) pgm", img_path.display()))?;
    let meta = GridMeta {
        width: w,
        height: h,
        resolution: res,
        origin_x: origin[0],
        origin_y: origin[1],
    };
    let mut g = Grid::filled(meta, -1);
    for row in 0..h {
        for col in 0..w {
            let raw = data[(row * w + col) as usize];
            let v = raw as f64 / maxv as f64;
            let p = if negate { v } else { 1.0 - v };
            // map_saver writes unknown as 205, which free_thresh 0.25 would read as free
            let cell = if maxv == 255 && raw == 205 {
                -1
            } else if p > occ {
                100
            } else if p < free {
                0
            } else {
                -1
            };
            // image rows run top to bottom, grid rows bottom to top
            g.set(
                tb4_core::Cell {
                    x: col,
                    y: h - 1 - row,
                },
                cell,
            );
        }
    }
    Ok(g)
}

fn parse_pgm(b: &[u8]) -> Option<(u32, u32, u32, Vec<u8>)> {
    let mut i = 0;
    let mut token = || -> Option<String> {
        loop {
            while i < b.len() && b[i].is_ascii_whitespace() {
                i += 1;
            }
            if i < b.len() && b[i] == b'#' {
                while i < b.len() && b[i] != b'\n' {
                    i += 1;
                }
                continue;
            }
            break;
        }
        let s = i;
        while i < b.len() && !b[i].is_ascii_whitespace() {
            i += 1;
        }
        (s < i).then(|| String::from_utf8_lossy(&b[s..i]).into_owned())
    };
    if token()? != "P5" {
        return None;
    }
    let w: u32 = token()?.parse().ok()?;
    let h: u32 = token()?.parse().ok()?;
    let maxv: u32 = token()?.parse().ok()?;
    if maxv == 0 || maxv > 255 {
        return None;
    }
    let start = i + 1;
    let n = (w * h) as usize;
    (b.len() >= start + n).then(|| (w, h, maxv, b[start..start + n].to_vec()))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn loads_saved_map() {
        let dir = std::env::temp_dir().join(format!("tb4_search_map_{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        // 3 x 2 image: top row occupied, free, unknown; bottom row free
        let mut pgm = b"P5\n# saved\n3 2\n255\n".to_vec();
        pgm.extend_from_slice(&[0, 254, 205, 254, 254, 254]);
        std::fs::write(dir.join("map.pgm"), pgm).unwrap();
        std::fs::write(
            dir.join("map.yaml"),
            "image: map.pgm\nmode: trinary\nresolution: 0.05\norigin: [-1.0, -2.0, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n",
        )
        .unwrap();
        let g = load_map_yaml(&dir.join("map.yaml")).unwrap();
        assert_eq!((g.meta.width, g.meta.height), (3, 2));
        assert_eq!(g.meta.origin_x, -1.0);
        assert_eq!(g.get(tb4_core::Cell { x: 0, y: 1 }), 100);
        assert_eq!(g.get(tb4_core::Cell { x: 1, y: 1 }), 0);
        assert_eq!(g.get(tb4_core::Cell { x: 2, y: 1 }), -1);
        assert_eq!(g.get(tb4_core::Cell { x: 0, y: 0 }), 0);
    }
}
