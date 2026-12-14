//! Camera detections of markers and decoys as the marker_mapper node sees them: `tb4_markers::Observation`
//! from the robot's SLAM pose (not the truth), with bearing and PnP range noise. The tracker settings are
//! the `marker_mapper` section of team7.yaml.

use tb4_control::Rng;
use tb4_core::Pose2;
use tb4_markers::{LocateParams, Observation, TrackParams};

use crate::sensors::{CameraParams, MarkerView, view_marker_px};
use crate::world::{Marker, World};

#[derive(Debug, Clone)]
pub struct VisionParams {
    /// feed detections to a real tb4_markers::Tracker
    pub enabled: bool,
    /// 1 sigma of the horizontal and vertical bearing (rad)
    pub bearing_sigma: f64,
    /// 1 sigma of the PnP range, fraction of the range
    pub pnp_sigma: f64,
    /// marker side the detector assumes for PnP (aruco.yaml marker_size, m): a real marker of another
    /// size gets its range scaled by assumed / real
    pub assumed_size: f64,
    /// detection probability at or above `CameraParams::min_side_px`: 0.8, live bags of 12-12 decoded 70-85 % of
    /// frames while the marker was in sight (another decode within 0.5 s) up to 7 m
    pub p_detect: f64,
    /// detection probability at `CameraParams::detect_min_side_px`, rising linearly to `p_detect`
    pub p_detect_small: f64,
    /// rad/s: frames taken while the robot turned faster are dropped, like marker_mapper's max_turn_rate
    /// (team7.yaml 0.3); 0 = off
    pub max_turn_rate: f64,
    /// detection quality (tb4_aruco::quality) of printed markers and of decoy labels: mean and 1 sigma,
    /// clamped to 0..1. 2026-12-03 bags with our detector: real ids 94-100 % >= 0.5 (median 1.0), false 1023s
    /// 100 % < 0.2 (median 0)
    pub marker_quality: (f64, f64),
    pub decoy_quality: (f64, f64),
}

impl Default for VisionParams {
    fn default() -> Self {
        Self { enabled: true, bearing_sigma: 1f64.to_radians(), pnp_sigma: 0.06, assumed_size: 0.10, p_detect: 0.8, p_detect_small: 0.2, max_turn_rate: 0.3, marker_quality: (0.9, 0.15), decoy_quality: (0.05, 0.1) }
    }
}

/// marker_mapper locate parameters from team7.yaml, as the node reads them
pub fn team7_locate_params() -> LocateParams {
    LocateParams::from_params(&crate::team7_section("marker_mapper"))
}

/// marker_mapper tracker parameters, read from team7.yaml itself (as the node builds them) so the sim never
/// drifts from the robot's config
pub fn team7_track_params() -> TrackParams {
    TrackParams::from_mapper_yaml(crate::TEAM7_YAML, |dict, flips| {
        tb4_aruco::Dictionary::by_name(dict).map(|d| d.barcode_ids(flips)).unwrap_or_default()
    })
}

/// approach poses sit this far in front of a tentative marker (team7.yaml approach_standoff)
pub const APPROACH_STANDOFF: f64 = 1.3;

/// Detection of `mk` by the camera on the robot at `truth` (world frame), turned into the observation
/// the mapper would build from the map -> camera transform of the pose estimate `est` (map frame).
/// None if not in view, too small, or missed this frame.
#[allow(clippy::too_many_arguments)]
pub fn detect(
    world: &World,
    truth: Pose2,
    est: Pose2,
    mk: &Marker,
    cam: &CameraParams,
    vp: &VisionParams,
    turn_rate: f64,
    rng: &mut Rng,
) -> Option<(MarkerView, Observation)> {
    let v = view_marker_px(world, truth, mk, cam, cam.detect_min_side_px).ok()?;
    // motion blur while turning: the smear must stay under a fraction of one module (7 per side)
    if cam.exposure > 0.0 && turn_rate.abs() * cam.exposure * cam.fx > cam.max_blur_modules * v.side_px / 7.0 {
        return None;
    }
    let p = if v.side_px >= cam.min_side_px {
        vp.p_detect
    } else {
        let f = ((v.side_px - cam.detect_min_side_px) / (cam.min_side_px - cam.detect_min_side_px)).clamp(0.0, 1.0);
        vp.p_detect_small + f * (vp.p_detect - vp.p_detect_small)
    };
    if rng.uniform() >= p {
        return None;
    }
    // horizontal range from the camera, height difference to the marker centre
    let dz = mk.z - cam.height;
    let elevation = dz.atan2(v.range) + vp.bearing_sigma * rng.normal();
    let azimuth = est.yaw + v.bearing + vp.bearing_sigma * rng.normal();
    let (ce, se) = (elevation.cos(), elevation.sin());
    let bearing = (ce * azimuth.cos(), ce * azimuth.sin(), se);
    let range3 = v.range.hypot(dz);
    let pnp_range = range3 * vp.assumed_size / mk.size * (1.0 + vp.pnp_sigma * rng.normal());
    let camera = (est.x + cam.offset_x * est.yaw.cos(), est.y + cam.offset_x * est.yaw.sin(), cam.height);
    Some((v, Observation { quality: 1.0, id: mk.id as i64, camera, bearing, pnp_range: pnp_range.max(1e-3), depth_range: 0.0 }))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn observation_points_at_the_marker_from_the_estimate() {
        let mut w = World::new("t", [0.0, 0.0, 6.0, 4.0], Pose2::new(1.0, 2.0, 0.0));
        w.rect(0.0, 0.0, 6.0, 4.0);
        w.marker(7, (6.0, 2.0), 0.25, (-1.0, 0.0), 0.2);
        // the 600 px preview this test was written for
        let cam = CameraParams { fx: 482.0, ..CameraParams::default() };
        let vp = VisionParams { bearing_sigma: 0.0, pnp_sigma: 0.0, p_detect: 1.0, ..Default::default() };
        let truth = Pose2::new(4.0, 2.0, 0.0);
        // estimate 0.5 m off in y and turned by 0.1 rad: the observation carries the estimate's error
        let est = Pose2::new(4.0, 2.5, 0.1);
        let (v, o) = detect(&w, truth, est, &w.markers[0], &cam, &vp, 0.0, &mut Rng::new(1)).unwrap();
        assert!((v.range - 1.9).abs() < 1e-9);
        assert!((o.camera.0 - (4.0 + 0.1 * 0.1f64.cos())).abs() < 1e-9 && (o.camera.1 - (2.5 + 0.1 * 0.1f64.sin())).abs() < 1e-9);
        assert!((o.bearing.1.atan2(o.bearing.0) - 0.1).abs() < 1e-9 && o.bearing.2.abs() < 1e-9);
        // 20 cm marker, detector assumes 10 cm: PnP says half the distance
        assert!((o.pnp_range - 0.95).abs() < 1e-9);
        // 0.2 m at 5.7 m is 16.9 px, between the 13 px detector floor and the 19 px read size: found sometimes
        let far = Pose2::new(0.2, 2.0, 0.0);
        let vp = VisionParams { bearing_sigma: 0.0, pnp_sigma: 0.0, ..Default::default() };
        let mut rng = Rng::new(3);
        let n = (0..1000).filter(|_| detect(&w, far, far, &w.markers[0], &cam, &vp, 0.0, &mut rng).is_some()).count();
        assert!((300..800).contains(&n), "{n}");
    }

    #[test]
    fn studio_decoys_are_detectable_from_in_front() {
        let w = crate::worlds::studio();
        let cam = CameraParams::default();
        let vp = VisionParams { p_detect: 1.0, ..Default::default() };
        for d in &w.decoys {
            // 1.2 m: a 0.6 m high label 0.7 m off is 30 deg up, outside the 38.7 deg view
            let at = (d.pos.0 + 1.2 * d.normal.0, d.pos.1 + 1.2 * d.normal.1);
            let robot = Pose2::new(at.0, at.1, (-d.normal.1).atan2(-d.normal.0));
            let r = view_marker_px(&w, robot, d, &cam, cam.detect_min_side_px);
            assert!(r.is_ok(), "decoy {}: {r:?}", d.id);
            assert!(detect(&w, robot, robot, d, &cam, &vp, 0.0, &mut Rng::new(1)).is_some());
        }
    }
}
