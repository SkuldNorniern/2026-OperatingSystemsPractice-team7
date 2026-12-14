use crate::Marker;
use crate::geom::{Homography, diag_intersection};

// Pinhole + distortion as in sensor_msgs/CameraInfo: plumb_bob (k1, k2, p1, p2, k3) or
// rational_polynomial (k1, k2, p1, p2, k3, k4, k5, k6), OAK-D reports the second.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct CameraModel {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    pub dist: [f64; 8],
}

impl CameraModel {
    pub fn new(fx: f64, fy: f64, cx: f64, cy: f64) -> Self {
        Self {
            fx,
            fy,
            cx,
            cy,
            dist: [0.0; 8],
        }
    }

    // Up to eight coefficients of `d` are used, missing ones are zero.
    pub fn from_k_d(k: &[f64; 9], d: &[f64]) -> Self {
        let mut dist = [0.0; 8];
        for (o, v) in dist.iter_mut().zip(d) {
            *o = *v;
        }
        Self {
            fx: k[0],
            fy: k[4],
            cx: k[2],
            cy: k[5],
            dist,
        }
    }

    fn radial(&self, r2: f64) -> f64 {
        let [k1, k2, _, _, k3, k4, k5, k6] = self.dist;
        (1.0 + r2 * (k1 + r2 * (k2 + r2 * k3))) / (1.0 + r2 * (k4 + r2 * (k5 + r2 * k6)))
    }

    pub fn distort_normalized(&self, x: f64, y: f64) -> (f64, f64) {
        let [_, _, p1, p2, ..] = self.dist;
        let r2 = x * x + y * y;
        let rad = self.radial(r2);
        (
            x * rad + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x),
            y * rad + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y,
        )
    }

    // Newton with numeric jacobian, starts from the distorted point.
    pub fn undistort_normalized(&self, xd: f64, yd: f64) -> (f64, f64) {
        if self.dist.iter().all(|&v| v == 0.0) {
            return (xd, yd);
        }
        let (mut x, mut y) = (xd, yd);
        let h = 1e-7;
        for _ in 0..30 {
            let (fx, fy) = self.distort_normalized(x, y);
            let (ex, ey) = (fx - xd, fy - yd);
            if ex.abs() < 1e-14 && ey.abs() < 1e-14 {
                break;
            }
            let (ax, ay) = self.distort_normalized(x + h, y);
            let (bx, by) = self.distort_normalized(x, y + h);
            let (a, c) = ((ax - fx) / h, (ay - fy) / h);
            let (b, d) = ((bx - fx) / h, (by - fy) / h);
            let det = a * d - b * c;
            if det.abs() < 1e-12 {
                break;
            }
            x -= (d * ex - b * ey) / det;
            y -= (a * ey - c * ex) / det;
        }
        (x, y)
    }

    pub fn pixel_to_normalized(&self, u: f64, v: f64) -> (f64, f64) {
        self.undistort_normalized((u - self.cx) / self.fx, (v - self.cy) / self.fy)
    }

    pub fn normalized_to_pixel(&self, x: f64, y: f64) -> (f64, f64) {
        (self.fx * x + self.cx, self.fy * y + self.cy)
    }

    pub fn undistort_pixel(&self, u: f64, v: f64) -> (f64, f64) {
        let (x, y) = self.pixel_to_normalized(u, v);
        self.normalized_to_pixel(x, y)
    }

    pub fn distort_pixel(&self, u: f64, v: f64) -> (f64, f64) {
        let (x, y) = self.distort_normalized((u - self.cx) / self.fx, (v - self.cy) / self.fy);
        self.normalized_to_pixel(x, y)
    }

    // Unit ray in the optical frame (x right, y down, z forward).
    pub fn pixel_to_ray(&self, u: f64, v: f64) -> [f64; 3] {
        let (x, y) = self.pixel_to_normalized(u, v);
        normalize([x, y, 1.0])
    }
}

fn normalize(v: [f64; 3]) -> [f64; 3] {
    let n = (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt();
    [v[0] / n, v[1] / n, v[2] / n]
}

fn undistorted_corners(marker: &Marker, cam: &CameraModel) -> [[f64; 2]; 4] {
    marker.corners.map(|c| {
        let (x, y) = cam.pixel_to_normalized(c[0] as f64, c[1] as f64);
        [x, y]
    })
}

/// which way a marker faces, from the plane homography of its corners (as OpenCV's planar pose: the plane's
/// normal is r1 x r2)
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct MarkerFacing {
    /// unit normal of the marker's face, pointing toward the camera (optical frame: x right, y down, z forward)
    pub normal: [f64; 3],
    /// angle between the face normal and the line of sight to the marker centre (rad): 0 = seen square on
    pub incidence: f64,
    /// pixel where the normal, one marker side long from the centre, lands in the image (a pose axis to draw)
    pub axis_tip: [f64; 2],
}

/// facing of a marker of side `side_m`; None if the corners are degenerate
pub fn marker_facing(marker: &Marker, cam: &CameraModel, side_m: f64) -> Option<MarkerFacing> {
    let q = undistorted_corners(marker, cam);
    let m = Homography::from_unit_square(&q)?.0;
    let (c0, c1) = ([m[0], m[3], m[6]], [m[1], m[4], m[7]]);
    let (n1, n2) = (norm(c0), norm(c1));
    if n1 < 1e-12 || n2 < 1e-12 {
        return None;
    }
    let n = normalize(cross(c0.map(|v| v / n1), c1.map(|v| v / n2)));
    let centre = [0.5 * (m[0] + m[1]) + m[2], 0.5 * (m[3] + m[4]) + m[5], 0.5 * (m[6] + m[7]) + m[8]];
    let scale = 2.0 * side_m / (n1 + n2);
    let c3 = centre.map(|v| v * scale);
    let sight = normalize(c3);
    let d = n[0] * sight[0] + n[1] * sight[1] + n[2] * sight[2];
    // toward the camera: against the line of sight
    let normal = if d > 0.0 { n.map(|v| -v) } else { n };
    let incidence = d.abs().min(1.0).acos();
    let tip = [c3[0] + normal[0] * side_m, c3[1] + normal[1] * side_m, c3[2] + normal[2] * side_m];
    let axis_tip = if tip[2] > 1e-6 {
        let (u, v) = cam.normalized_to_pixel(tip[0] / tip[2], tip[1] / tip[2]);
        let (u, v) = cam.distort_pixel(u, v);
        [u, v]
    } else {
        let c = marker.center();
        [c[0] as f64, c[1] as f64]
    };
    Some(MarkerFacing { normal, incidence, axis_tip })
}

fn norm(v: [f64; 3]) -> f64 {
    (v[0] * v[0] + v[1] * v[1] + v[2] * v[2]).sqrt()
}

fn cross(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}

pub fn marker_bearing(marker: &Marker, cam: &CameraModel) -> [f64; 3] {
    let c = diag_intersection(&undistorted_corners(marker, cam));
    normalize([c[0], c[1], 1.0])
}

// Distance from the camera centre to the marker centre, from the plane homography; NaN if degenerate.
// Never below the range from the longest side: on a small quad corner noise reads as tilt and the homography
// comes out short (817 at 10.9 m, 15 px, read 1.9 m in 231504); a tilt only shortens sides, so far the side holds
pub fn estimate_range(marker: &Marker, cam: &CameraModel, side_m: f64) -> f64 {
    let q = undistorted_corners(marker, cam);
    let Some(h) = Homography::from_unit_square(&q) else {
        return f64::NAN;
    };
    let side = (0..4).map(|i| (q[i][0] - q[(i + 1) % 4][0]).hypot(q[i][1] - q[(i + 1) % 4][1])).fold(0.0, f64::max);
    let c = diag_intersection(&q);
    let by_side = if side > 0.0 { side_m / side * (1.0 + c[0] * c[0] + c[1] * c[1]).sqrt() } else { 0.0 };
    let m = &h.0;
    let n1 = (m[0] * m[0] + m[3] * m[3] + m[6] * m[6]).sqrt();
    let n2 = (m[1] * m[1] + m[4] * m[4] + m[7] * m[7]).sqrt();
    let scale = 2.0 * side_m / (n1 + n2);
    let cx = 0.5 * (m[0] + m[1]) + m[2];
    let cy = 0.5 * (m[3] + m[4]) + m[5];
    let cz = 0.5 * (m[6] + m[7]) + m[8];
    (scale * (cx * cx + cy * cy + cz * cz).sqrt()).max(by_side)
}
