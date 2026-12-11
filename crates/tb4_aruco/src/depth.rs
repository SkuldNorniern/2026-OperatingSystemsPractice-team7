//! Distance to a marker from a depth image aligned to the RGB camera, read inside the detected marker.
//!
//! Ported from mapping_algo_sj (host_ws/robot_runtime/depth_input.py, which took a 5x5 patch at the projected
//! marker centre). Here the whole marker face is sampled instead: its corner quad shrunk towards the centre, so
//! stereo edge fattening at the paper border and the wall behind it stay out, and the reading is dropped when
//! too few pixels are valid or they spread too far in depth (glass, the marker's own edge, a blurred frame).

use crate::Marker;

/// depth in metres per pixel, row major; 0 or non-finite = no depth there
#[derive(Clone, Debug, Default)]
pub struct DepthImage {
    pub width: usize,
    pub height: usize,
    pub metres: Vec<f32>,
}

impl DepthImage {
    /// a sensor_msgs/Image with encoding 16UC1 (millimetres, as the OAK-D publishes) or 32FC1 (metres)
    pub fn from_ros(encoding: &str, width: usize, height: usize, step: usize, big_endian: bool, data: &[u8]) -> Option<Self> {
        let (size, scale): (usize, f32) = match encoding {
            "16UC1" | "mono16" => (2, 0.001),
            "32FC1" => (4, 1.0),
            _ => return None,
        };
        if width == 0 || height == 0 || step < width * size || data.len() < step * (height - 1) + width * size {
            return None;
        }
        let mut metres = Vec::with_capacity(width * height);
        for row in 0..height {
            let line = &data[row * step..row * step + width * size];
            for px in line.chunks_exact(size) {
                let v = if size == 2 {
                    let b = [px[0], px[1]];
                    (if big_endian { u16::from_be_bytes(b) } else { u16::from_le_bytes(b) }) as f32 * scale
                } else {
                    let b = [px[0], px[1], px[2], px[3]];
                    if big_endian { f32::from_be_bytes(b) } else { f32::from_le_bytes(b) }
                };
                metres.push(v);
            }
        }
        Some(Self { width, height, metres })
    }
}

#[derive(Clone, Copy, Debug)]
pub struct DepthParams {
    /// share of the quad cut away towards its centre before sampling (0.2 = the inner 80 %)
    pub shrink: f64,
    /// valid depth pixels needed, share of the pixels inside the shrunk quad
    pub min_coverage: f64,
    /// interquartile range of the depths allowed (m): a flat marker face spreads little, even oblique
    /// (0.1 m marker at 60 deg: ~0.035 m across the inner 80 %)
    pub max_iqr: f64,
    /// readings nearer than this are dropped (m): the stereo minimum range (OAK-D 800p ~0.7 m, 400p ~0.35 m)
    pub min_depth: f64,
    pub max_depth: f64,
    /// pixels inside the shrunk quad needed at all
    pub min_pixels: usize,
}

impl Default for DepthParams {
    fn default() -> Self {
        Self { shrink: 0.2, min_coverage: 0.5, max_iqr: 0.05, min_depth: 0.35, max_depth: 6.0, min_pixels: 6 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct DepthReading {
    /// median depth along the optical axis (m)
    pub z: f64,
    /// interquartile range of the samples (m)
    pub iqr: f64,
    /// valid pixels used
    pub samples: usize,
    /// valid share of the pixels inside the shrunk quad
    pub coverage: f64,
}

/// Depth along the optical axis at `m`, detected in an image of `rgb_size` (w, h) pixels. The depth image must be
/// aligned to that camera; it may have another resolution with the same field of view (pixels scale by width
/// and height). None when the face has too few valid pixels or their depths disagree.
pub fn marker_depth(img: &DepthImage, m: &Marker, rgb_size: (usize, usize), p: &DepthParams) -> Option<DepthReading> {
    if img.width == 0 || img.height == 0 || rgb_size.0 == 0 || rgb_size.1 == 0 || img.metres.len() < img.width * img.height {
        return None;
    }
    let (sx, sy) = (img.width as f64 / rgb_size.0 as f64, img.height as f64 / rgb_size.1 as f64);
    // pixel centres at integers in both images: scale about the -0.5 pixel edge
    let quad = m.corners_f64().map(|c| [(c[0] + 0.5) * sx - 0.5, (c[1] + 0.5) * sy - 0.5]);
    let c = m.center();
    let c = [(c[0] as f64 + 0.5) * sx - 0.5, (c[1] as f64 + 0.5) * sy - 0.5];
    let keep = (1.0 - p.shrink).clamp(0.0, 1.0);
    let quad = quad.map(|q| [c[0] + keep * (q[0] - c[0]), c[1] + keep * (q[1] - c[1])]);

    let (x0, x1) = quad.iter().fold((f64::MAX, f64::MIN), |(a, b), q| (a.min(q[0]), b.max(q[0])));
    let (y0, y1) = quad.iter().fold((f64::MAX, f64::MIN), |(a, b), q| (a.min(q[1]), b.max(q[1])));
    let (x0, x1) = (x0.ceil().max(0.0) as usize, (x1.floor().min(img.width as f64 - 1.0)).max(-1.0) as i64);
    let (y0, y1) = (y0.ceil().max(0.0) as usize, (y1.floor().min(img.height as f64 - 1.0)).max(-1.0) as i64);
    if x1 < x0 as i64 || y1 < y0 as i64 {
        return None;
    }
    let mut inside = 0usize;
    let mut v: Vec<f32> = Vec::new();
    for y in y0..=y1 as usize {
        for x in x0..=x1 as usize {
            if !in_quad(&quad, x as f64, y as f64) {
                continue;
            }
            inside += 1;
            let d = img.metres[y * img.width + x];
            if d.is_finite() && d as f64 >= p.min_depth && d as f64 <= p.max_depth {
                v.push(d);
            }
        }
    }
    if inside < p.min_pixels || v.len() < p.min_pixels {
        return None;
    }
    let coverage = v.len() as f64 / inside as f64;
    if coverage < p.min_coverage {
        return None;
    }
    v.sort_by(f32::total_cmp);
    let q = |f: f64| v[((v.len() - 1) as f64 * f).round() as usize] as f64;
    let (z, iqr) = (q(0.5), q(0.75) - q(0.25));
    (iqr <= p.max_iqr).then_some(DepthReading { z, iqr, samples: v.len(), coverage })
}

/// point inside a convex quad given in either winding
fn in_quad(q: &[[f64; 2]; 4], x: f64, y: f64) -> bool {
    let mut sign = 0.0f64;
    for i in 0..4 {
        let (a, b) = (q[i], q[(i + 1) % 4]);
        let cross = (b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0]);
        if cross.abs() < 1e-12 {
            continue;
        }
        if sign == 0.0 {
            sign = cross.signum();
        } else if cross.signum() != sign {
            return false;
        }
    }
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    fn marker(x0: f32, y0: f32, side: f32) -> Marker {
        Marker { id: 1, corners: [[x0, y0], [x0 + side, y0], [x0 + side, y0 + side], [x0, y0 + side]], hamming: 0 }
    }

    fn image(w: usize, h: usize, f: impl Fn(usize, usize) -> f32) -> DepthImage {
        DepthImage { width: w, height: h, metres: (0..w * h).map(|i| f(i % w, i / w)).collect() }
    }

    #[test]
    fn a_flat_face_reads_its_depth() {
        let img = image(100, 80, |_, _| 1.5);
        let r = marker_depth(&img, &marker(40.0, 30.0, 20.0), (100, 80), &DepthParams::default()).unwrap();
        assert!((r.z - 1.5).abs() < 1e-6 && r.iqr < 1e-6 && r.coverage == 1.0);
    }

    #[test]
    fn the_wall_round_the_marker_and_the_fattened_border_are_left_out() {
        // marker face at 1.2 m, a 2 px border band and everything round it at 3.0 m (wall behind a box marker)
        let img = image(100, 80, |x, y| if (42..58).contains(&x) && (32..48).contains(&y) { 1.2 } else { 3.0 });
        let r = marker_depth(&img, &marker(40.0, 30.0, 20.0), (100, 80), &DepthParams::default()).unwrap();
        assert!((r.z - 1.2).abs() < 1e-6, "{r:?}");
    }

    #[test]
    fn too_few_valid_pixels_give_no_reading() {
        let img = image(100, 80, |x, _| if x % 3 == 0 { 1.5 } else { 0.0 });
        assert!(marker_depth(&img, &marker(40.0, 30.0, 20.0), (100, 80), &DepthParams::default()).is_none());
    }

    #[test]
    fn depths_that_disagree_give_no_reading() {
        // half the face at 1.0 m, half at 2.0 m: glass with the room behind, or the marker's edge
        let img = image(100, 80, |x, _| if x < 50 { 1.0 } else { 2.0 });
        assert!(marker_depth(&img, &marker(40.0, 30.0, 20.0), (100, 80), &DepthParams::default()).is_none());
    }

    #[test]
    fn nearer_than_the_stereo_minimum_is_not_trusted() {
        let img = image(100, 80, |_, _| 0.2);
        assert!(marker_depth(&img, &marker(40.0, 30.0, 20.0), (100, 80), &DepthParams::default()).is_none());
    }

    #[test]
    fn a_depth_image_at_half_resolution_maps_by_scale() {
        // RGB 200x160, depth 100x80; the face covers RGB 80..120 x 60..100 = depth 40..60 x 30..50
        let img = image(100, 80, |x, y| if (40..60).contains(&x) && (30..50).contains(&y) { 0.9 } else { 4.0 });
        let r = marker_depth(&img, &marker(80.0, 60.0, 40.0), (200, 160), &DepthParams::default()).unwrap();
        assert!((r.z - 0.9).abs() < 1e-6, "{r:?}");
    }

    #[test]
    fn a_marker_off_the_depth_image_gives_no_reading() {
        let img = image(100, 80, |_, _| 1.0);
        assert!(marker_depth(&img, &marker(120.0, 30.0, 20.0), (100, 80), &DepthParams::default()).is_none());
    }

    #[test]
    fn ros_16uc1_is_millimetres() {
        let data: Vec<u8> = [1500u16, 0, 700, 65535].iter().flat_map(|v| v.to_le_bytes()).collect();
        let img = DepthImage::from_ros("16UC1", 2, 2, 4, false, &data).unwrap();
        for (got, want) in img.metres.iter().zip([1.5, 0.0, 0.7, 65.535]) {
            assert!((got - want).abs() < 1e-5, "{:?}", img.metres);
        }
        assert!(DepthImage::from_ros("rgb8", 2, 2, 6, false, &data).is_none());
        assert!(DepthImage::from_ros("16UC1", 2, 3, 4, false, &data).is_none());
    }
}
