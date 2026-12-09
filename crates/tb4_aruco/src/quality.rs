//! How much a detection looks like a printed marker, 0..1. Some ids decode from almost anything: in
//! ARUCO_ORIGINAL, 1023 is a black frame around an all-white inside, so wood wall slats, a power outlet, a
//! floor line or a window frame read as 1023 with no bit errors (field runs 2026-12-03). A printed marker is
//! a dark border with a clear light inside, on white paper, and seen roughly square; those false reads miss
//! at least one of the three. Offline on the 2026-12-03 bags (OpenCV quads, same formula): real 1023
//! (on a box) 121 of 126 detections >= 0.5, false 1023s 0 of 107.

use crate::Marker;
use crate::geom::Homography;
use crate::image::GrayImage;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quality {
    /// light inside (75th percentile, so dark bits of other ids do not count) minus the border mean, / 255
    pub contrast: f64,
    /// the band just outside the border (the paper margin) minus the border mean, / 255
    pub margin: f64,
    /// longest / shortest side of the quad in the image
    pub aspect: f64,
    /// 0..1: ramp(contrast, 0.10, 0.25) * ramp(margin, 0.05, 0.25) * (1 - 0.7 ramp(aspect, 1.5, 3.5));
    /// squareness only lowers it, since a real marker seen at 60 deg is 2x long
    pub score: f64,
}

fn ramp(x: f64, a: f64, b: f64) -> f64 {
    ((x - a) / (b - a)).clamp(0.0, 1.0)
}

/// `modules`: printed marker side in modules, border included (5x5 bits + 1 border each side: 7)
pub fn quality(img: &GrayImage, m: &Marker, modules: f64) -> Quality {
    let q = m.corners_f64();
    let sides: Vec<f64> = (0..4).map(|k| (q[k][0] - q[(k + 1) % 4][0]).hypot(q[k][1] - q[(k + 1) % 4][1])).collect();
    let aspect = sides.iter().cloned().fold(0.0, f64::max) / sides.iter().cloned().fold(f64::INFINITY, f64::min).max(1e-6);
    let Some(h) = Homography::from_unit_square(&q) else {
        return Quality { contrast: 0.0, margin: 0.0, aspect, score: 0.0 };
    };
    let c = modules / 2.0;
    let (w, ht) = (img.width as f64, img.height as f64);
    let (mut inner, mut border, mut margin) = (Vec::new(), Vec::new(), Vec::new());
    // 0.25 module grid over the marker and one module and a half around it
    let n = ((modules + 3.0) * 4.0) as i32;
    for iy in 0..=n {
        for ix in 0..=n {
            let (mu, mv) = (-1.5 + ix as f64 * 0.25, -1.5 + iy as f64 * 0.25);
            let d = (mu - c).abs().max((mv - c).abs());
            let band = if d < c - 1.2 {
                &mut inner
            } else if (c - 0.9..c - 0.1).contains(&d) {
                &mut border
            } else if (c + 0.2..c + 1.2).contains(&d) {
                &mut margin
            } else {
                continue;
            };
            let [x, y] = h.map(mu / modules, mv / modules);
            if x >= 0.0 && y >= 0.0 && x <= w - 1.0 && y <= ht - 1.0 {
                band.push(img.sample(x, y));
            }
        }
    }
    let mean = |v: &[f64]| if v.is_empty() { f64::NAN } else { v.iter().sum::<f64>() / v.len() as f64 };
    let b = mean(&border);
    inner.sort_by(f64::total_cmp);
    let hi = inner.get(inner.len() * 3 / 4).copied().unwrap_or(f64::NAN);
    let contrast = (hi - b) / 255.0;
    // margin cut off by the image edge: unknown, count it as neutral (0.15) rather than as a failure
    let margin = if margin.len() * 2 < border.len() { 0.15 } else { (mean(&margin) - b) / 255.0 };
    let score = if contrast.is_nan() || margin.is_nan() {
        0.0
    } else {
        ramp(contrast, 0.10, 0.25) * ramp(margin, 0.05, 0.25) * (1.0 - 0.7 * ramp(aspect, 1.5, 3.5))
    };
    Quality { contrast, margin, aspect, score }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// a 7-module marker (dark border, light inside) of `side` px at (x0, y0) on a `bg` page, inside `inside`
    fn draw(bg: u8, paper: u8, inside: u8, side: usize, stretch: f64) -> (GrayImage, Marker) {
        let mut img = GrayImage::filled(160, 160, bg);
        let (x0, y0) = (40usize, 40usize);
        let m = side as f64 / 7.0;
        let wpx = (side as f64 * stretch) as usize;
        for y in 0..160 {
            for x in 0..160 {
                let (u, v) = ((x as f64 - x0 as f64) / (m * stretch), (y as f64 - y0 as f64) / m);
                let val = if (-1.0..8.0).contains(&u) && (-1.0..8.0).contains(&v) {
                    if (0.0..7.0).contains(&u) && (0.0..7.0).contains(&v) {
                        if (1.0..6.0).contains(&u) && (1.0..6.0).contains(&v) { inside } else { 20 }
                    } else {
                        paper
                    }
                } else {
                    bg
                };
                img.data[y * 160 + x] = val;
            }
        }
        let (x1, y1) = ((x0 + wpx) as f32 - 0.5, (y0 + side) as f32 - 0.5);
        let c = [[x0 as f32 - 0.5, y0 as f32 - 0.5], [x1, y0 as f32 - 0.5], [x1, y1], [x0 as f32 - 0.5, y1]];
        (img, Marker { id: 1023, corners: c, hamming: 0 })
    }

    #[test]
    fn a_printed_marker_scores_high() {
        let (img, m) = draw(120, 230, 230, 42, 1.0);
        let q = quality(&img, &m, 7.0);
        assert!(q.score > 0.9, "{q:?}");
    }

    #[test]
    fn a_frame_with_no_paper_margin_or_a_dull_inside_scores_low() {
        // dark frame straight on a dark wall: no white margin (outlet plate edge, wood slat gap)
        let (img, m) = draw(25, 25, 230, 42, 1.0);
        assert!(quality(&img, &m, 7.0).score < 0.1, "{:?}", quality(&img, &m, 7.0));
        // light margin but a dull inside barely brighter than the border (blurred light, window): contrast
        // 0.07, the false 1023s' median
        let (img, m) = draw(120, 230, 38, 42, 1.0);
        assert!(quality(&img, &m, 7.0).score < 0.1);
    }

    #[test]
    fn an_elongated_quad_scores_lower_but_not_zero() {
        let (img, m) = draw(120, 230, 230, 30, 3.0);
        let q = quality(&img, &m, 7.0);
        assert!(q.aspect > 2.8 && q.score < 0.5 && q.score > 0.2, "{q:?}");
    }
}
