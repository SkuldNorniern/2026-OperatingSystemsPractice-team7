// cargo run --release -p tb4_sim --example probe_marker -- <id> <x> <y> [yaw_deg]
// can the sim camera read marker <id> of the studio from robot pose (x, y, yaw)? Without yaw: facing the marker
use tb4_core::Pose2;
use tb4_sim::sensors::{CameraParams, view_marker};

fn main() {
    let a: Vec<f64> = std::env::args().skip(1).map(|s| s.parse().unwrap()).collect();
    let w = tb4_sim::worlds::by_name("studio").unwrap();
    let m = w.markers.iter().find(|m| m.id == a[0] as u32).expect("marker id");
    let yaw = a.get(3).map(|d| d.to_radians()).unwrap_or_else(|| (m.pos.1 - a[2]).atan2(m.pos.0 - a[1]));
    let r = view_marker(&w, Pose2::new(a[1], a[2], yaw), m, &CameraParams::default());
    println!("marker {} at {:?} from ({}, {}) yaw {:.1} deg: {:?}", m.id, m.pos, a[1], a[2], yaw.to_degrees(), r);
}
