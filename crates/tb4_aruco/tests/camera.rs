use tb4_aruco::{CameraModel, Marker, estimate_range, marker_bearing, marker_facing};

fn cam() -> CameraModel {
    let k = [200.0, 0.0, 124.5, 0.0, 201.0, 125.5, 0.0, 0.0, 1.0];
    CameraModel::from_k_d(&k, &[-0.12, 0.05, 0.001, -0.002, -0.01])
}

fn close(a: [f64; 3], b: [f64; 3], tol: f64) -> bool {
    a.iter().zip(&b).all(|(x, y)| (x - y).abs() < tol)
}

#[test]
fn principal_point_ray() {
    let c = cam();
    assert!(close(c.pixel_to_ray(c.cx, c.cy), [0.0, 0.0, 1.0], 1e-12));
    let r = c.pixel_to_ray(240.0, 10.0);
    assert!((r[0] * r[0] + r[1] * r[1] + r[2] * r[2] - 1.0).abs() < 1e-12);
    assert!(r[0] > 0.0 && r[1] < 0.0 && r[2] > 0.0);
}

#[test]
fn undistort_round_trip() {
    let c = cam();
    for &(u, v) in &[
        (0.0, 0.0),
        (249.0, 249.0),
        (30.0, 200.0),
        (124.5, 10.0),
        (180.0, 140.0),
    ] {
        let (du, dv) = c.distort_pixel(u, v);
        let (uu, uv) = c.undistort_pixel(du, dv);
        assert!(
            (uu - u).abs() < 1e-6 && (uv - v).abs() < 1e-6,
            "{u},{v} -> {du},{dv} -> {uu},{uv}"
        );
    }
    let plain = CameraModel::from_k_d(&[100.0, 0.0, 50.0, 0.0, 100.0, 50.0, 0.0, 0.0, 1.0], &[]);
    assert_eq!(plain.undistort_pixel(12.0, 34.0), (12.0, 34.0));
}

fn project(c: &CameraModel, p: [f64; 3]) -> [f32; 2] {
    let (u, v) = c.normalized_to_pixel(p[0] / p[2], p[1] / p[2]);
    let (u, v) = c.distort_pixel(u, v);
    [u as f32, v as f32]
}

#[test]
fn bearing_and_range() {
    let c = cam();
    let side = 0.1;
    let centre = [0.3, -0.1, 1.5];
    // Marker tilted 40 degrees about the camera y axis.
    let (s, co) = 40f64.to_radians().sin_cos();
    let local = [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]];
    let corners = local.map(|[x, y]| {
        let (px, py) = (x * side, y * side);
        project(
            &c,
            [centre[0] + co * px, centre[1] + py, centre[2] - s * px],
        )
    });
    let m = Marker {
        id: 1,
        corners,
        hamming: 0,
    };
    let n = (centre[0] * centre[0] + centre[1] * centre[1] + centre[2] * centre[2]).sqrt();
    let truth = centre.map(|v| v / n);
    assert!(close(marker_bearing(&m, &c), truth, 1e-5));
    let r = estimate_range(&m, &c, side);
    assert!((r - n).abs() / n < 0.01, "range {r} vs {n}");
}

#[test]
fn a_far_small_marker_with_noisy_corners_keeps_its_range() {
    // 0.141 m at 10 m, square on, through fx 1505: ~21 px. Half a pixel off on two corners reads as a strong tilt
    let c = CameraModel::new(1505.0, 1505.0, 528.0, 528.0);
    let (side, z) = (0.141, 10.0);
    let local = [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]];
    let mut corners = local.map(|[x, y]| project(&c, [0.2 + x * side, y * side, z]));
    corners[1][0] += 0.5;
    corners[2][1] += 0.5;
    let m = Marker { id: 1, corners, hamming: 0 };
    let n = (0.2f64 * 0.2 + z * z).sqrt();
    let r = estimate_range(&m, &c, side);
    assert!((r - n).abs() / n < 0.1, "range {r} vs {n}");
}

#[test]
fn facing_of_a_turned_marker() {
    let c = cam();
    let side = 0.1;
    let centre = [0.3f64, -0.1, 1.5];
    for deg in [0.0f64, 20.0, 40.0, 60.0] {
        let (s, co) = deg.to_radians().sin_cos();
        let local = [[-0.5, -0.5], [0.5, -0.5], [0.5, 0.5], [-0.5, 0.5]];
        let corners = local.map(|[x, y]| {
            let (px, py) = (x * side, y * side);
            project(&c, [centre[0] + co * px, centre[1] + py, centre[2] - s * px])
        });
        let m = Marker { id: 1, corners, hamming: 0 };
        // face normal (x axis cross y axis), toward the camera
        let n = [-s, 0.0, -co];
        let r = (centre[0] * centre[0] + centre[1] * centre[1] + centre[2] * centre[2]).sqrt();
        let truth = (-(n[0] * centre[0] + n[1] * centre[1] + n[2] * centre[2]) / r).acos();
        let f = marker_facing(&m, &c, side).expect("facing");
        assert!((f.incidence - truth).abs() < 1.5f64.to_radians(), "{deg} deg: {:.1} vs {:.1}", f.incidence.to_degrees(), truth.to_degrees());
        assert!(close(f.normal, n, 0.03), "{deg} deg: normal {:?} vs {n:?}", f.normal);
        // the axis tip is off the centre, on the side the face turns to
        let ctr = m.center();
        let dx = f.axis_tip[0] - ctr[0] as f64;
        assert!(deg == 0.0 || dx < 0.0, "{deg} deg: tip dx {dx}");
    }
}

#[test]
fn rational_polynomial_matches_opencv() {
    // OAK-D preview calibration from robot, reference from cv2.undistortPointsIter
    let k = [200.91844177246094, 0.0, 125.88036346435547, 0.0, 200.91844177246094, 130.87738037109375, 0.0, 0.0, 1.0];
    let d = [10.011795043945312, -113.46351623535156, 0.0011380314826965332, 0.0016207790467888117,
        413.29193115234375, 9.795670509338379, -111.80685424804688, 407.29949951171875];
    let c = CameraModel::from_k_d(&k, &d);
    let cases = [
        ((5.0, 5.0), (-0.5958915294708383, -0.6201228811730578)),
        ((245.0, 10.0), (0.5826753265679405, -0.5931676971566608)),
        ((125.0, 130.0), (-0.004381827261918856, -0.00436696126628723)),
        ((200.0, 220.0), (0.36185042963192443, 0.4353498922848065)),
        ((30.0, 240.0), (-0.4709585203410371, 0.5345123635221937)),
    ];
    for ((u, v), (x, y)) in cases {
        let (ux, uy) = c.pixel_to_normalized(u, v);
        assert!((ux - x).abs() < 1e-9 && (uy - y).abs() < 1e-9, "{u},{v}: {ux},{uy} vs {x},{y}");
    }
}
