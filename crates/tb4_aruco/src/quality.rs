//! How much a detection looks like a printed marker, 0..1. Some ids decode from almost anything: in
//! ARUCO_ORIGINAL, 1023 is a black frame around an all-white inside, so wood wall slats, a power outlet, a
//! floor line or a window frame read as 1023 with no bit errors (field runs 2026-12-03). A printed marker is
//! a dark border with a clear light inside, on white paper, and seen roughly square; those false reads miss
//! at least one of the three. Offline on the 2026-12-03 bags (OpenCV quads): real 1023 (on a box) 121 of 126
//! detections >= 0.5, false 1023s 0 of 107. The light level comes from the cells the decoded code says are
//! white, so a dark code still scores: on the 2026-11-18/25 bags real markers >= 0.2 in 5831 of 5842
//! detections (the printed id 0 619 of 624; with the inside's 75th percentile it was 6 of 624, all real 89 %),
//! false reads 2 of 231.

use crate::Marker;
use crate::dict::Dictionary;
use crate::geom::Homography;
use crate::image::GrayImage;

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Quality {
    /// light inside minus the border mean, / 255. The light inside is the median of the cells the decoded
    /// code says are white (their centres, away from blurred cell edges), so a mostly dark code such as
    /// ARUCO_ORIGINAL id 0 (one white column) is measured on its white cells, not on its dark ones
    pub contrast: f64,
    /// the band just outside the border (the paper margin) minus the border mean, / 255
    pub margin: f64,
    /// longest / shortest side of the quad in the image
    pub aspect: f64,
    /// 0..1: ramp(contrast, 0.10, 0.25) * ramp(margin, 0.05, 0.25) * (1 - ramp(aspect, 2.2, 3.0)).
    /// A real marker seen at 60 deg is 2x long and keeps its score; 3x long scores 0. In the 2026-11-18/25
    /// bags real markers were at most 2.04 long (5842 detections, p99 1.33) and a chair-back label read as
    /// id 0 3.2-3.75
    pub score: f64,
}

fn ramp(x: f64, a: f64, b: f64) -> f64 {
    ((x - a) / (b - a)).clamp(0.0, 1.0)
}

/// `dict`: the dictionary `m` was decoded with (its grid size and `m.id`'s white cells; one border module
/// each side)
pub fn quality(img: &GrayImage, m: &Marker, dict: &Dictionary) -> Quality {
    let bits = dict.bits;
    let modules = (bits + 2) as f64;
    let q = m.corners_f64();
    let sides: Vec<f64> = (0..4).map(|k| (q[k][0] - q[(k + 1) % 4][0]).hypot(q[k][1] - q[(k + 1) % 4][1])).collect();
    let aspect = sides.iter().cloned().fold(0.0, f64::max) / sides.iter().cloned().fold(f64::INFINITY, f64::min).max(1e-6);
    let Some(h) = Homography::from_unit_square(&q) else {
        return Quality { contrast: 0.0, margin: 0.0, aspect, score: 0.0 };
    };
    let known_id = (m.id as usize) < dict.len();
    let c = modules / 2.0;
    let (w, ht) = (img.width as f64, img.height as f64);
    let (mut white, mut border, mut margin) = (Vec::new(), Vec::new(), Vec::new());
    // 0.25 module grid over the marker and one module and a half around it
    let n = ((modules + 3.0) * 4.0) as i32;
    for iy in 0..=n {
        for ix in 0..=n {
            let (mu, mv) = (-1.5 + ix as f64 * 0.25, -1.5 + iy as f64 * 0.25);
            let d = (mu - c).abs().max((mv - c).abs());
            let band = if d < c - 1.0 {
                // a code cell: only its centre (within a quarter module), and only if the code says white
                let (col, row) = (mu.floor(), mv.floor());
                let centre = (mu - col - 0.5).abs() <= 0.25 && (mv - row - 0.5).abs() <= 0.25;
                let (col, row) = (col as usize - 1, row as usize - 1);
                if !centre || !known_id || col >= bits || row >= bits || !dict.is_white(m.id, row, col) {
                    continue;
                }
                &mut white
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
    white.sort_by(f64::total_cmp);
    let hi = white.get(white.len() / 2).copied().unwrap_or(f64::NAN);
    let contrast = (hi - b) / 255.0;
    // margin cut off by the image edge: unknown, count it as neutral (0.15) rather than as a failure
    let margin = if margin.len() * 2 < border.len() { 0.15 } else { (mean(&margin) - b) / 255.0 };
    let score = if contrast.is_nan() || margin.is_nan() {
        0.0
    } else {
        ramp(contrast, 0.10, 0.25) * ramp(margin, 0.05, 0.25) * (1.0 - ramp(aspect, 2.2, 3.0))
    };
    Quality { contrast, margin, aspect, score }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::synth::{gaussian_blur, render, square_corners};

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
        let q = quality(&img, &m, &Dictionary::aruco_original());
        assert!(q.score > 0.9, "{q:?}");
    }

    #[test]
    fn a_frame_with_no_paper_margin_or_a_dull_inside_scores_low() {
        // dark frame straight on a dark wall: no white margin (outlet plate edge, wood slat gap)
        let (img, m) = draw(25, 25, 230, 42, 1.0);
        assert!(quality(&img, &m, &Dictionary::aruco_original()).score < 0.1, "{:?}", quality(&img, &m, &Dictionary::aruco_original()));
        // light margin but a dull inside barely brighter than the border (blurred light, window): contrast
        // 0.07, the false 1023s' median
        let (img, m) = draw(120, 230, 38, 42, 1.0);
        assert!(quality(&img, &m, &Dictionary::aruco_original()).score < 0.1);
    }

    /// every id, printed cleanly and seen small (15 px, as the 250 px preview sees a 10 cm marker at 1.2 m),
    /// scores high: a mostly dark code is still a printed marker. The bench sheet's id 0 (one white column)
    /// scored below 0.2 in 618 of 624 frames when the light level was the inside's 75th percentile
    #[test]
    fn every_printed_id_scores_high_even_a_dark_one() {
        let dict = Dictionary::aruco_original();
        let low: Vec<(u32, f64)> = (0..dict.len() as u32)
            .filter_map(|id| {
                let q = square_corners(40.0, 40.0, 15.0, 0.1);
                let img = gaussian_blur(&render(80, 80, &dict, &[(id, q)], 4), 0.7);
                let m = Marker { id, corners: q.map(|c| [c[0] as f32, c[1] as f32]), hamming: 0 };
                let s = quality(&img, &m, &dict).score;
                (s < 0.5).then_some((id, s))
            })
            .collect();
        assert!(low.is_empty(), "{} ids below 0.5: {:?}", low.len(), &low[..low.len().min(10)]);
    }

    /// a marker seen at 60 deg (2x long) keeps its score; a quad 3x long scores 0. Real markers in the
    /// 2026-11-18/25 bags (5842 detections) were at most 2.04 long; the chair-back label read as id 0 was 3.2-3.75
    #[test]
    fn a_quad_three_times_longer_than_wide_scores_zero() {
        let dict = Dictionary::aruco_original();
        let (img, m) = draw(120, 230, 230, 30, 2.0);
        let q = quality(&img, &m, &dict);
        assert!(q.aspect > 1.9 && q.score > 0.9, "{q:?}");
        let (img, m) = draw(120, 230, 230, 30, 3.0);
        let q = quality(&img, &m, &dict);
        assert!(q.aspect > 2.9 && q.score < 0.05, "{q:?}");
    }
}
