//! Built-in worlds. World frame: metres, x east, y north, origin at the room's south-west corner.

use tb4_core::Pose2;

use crate::world::World;

pub const NAMES: [&str; 5] = ["studio", "studio_glass", "small", "lab", "lab_plus"];

pub fn by_name(name: &str) -> Option<World> {
    match name {
        "studio" => Some(studio()),
        "studio_glass" => Some(studio_glass()),
        "small" => Some(small()),
        "lab" => Some(lab()),
        "lab_plus" => Some(lab_plus()),
        _ => None,
    }
}

/// 10 x 7 m studio laid out like the sketch on page 5 of OSP_final_project.pdf (sketch 774 x 322 pt scaled
/// to 10 x 7 m): two rows of two tall boxes in the middle, targets in the upper-left and upper-right corners
/// and one low on the east face of the lower-right box, robot in the lower left. Added (not in the sketch):
/// a cluster of four chairs (legs only), a desk (legs only) and three decoy labels (`--set decoys=0` drops them).
pub fn studio() -> World {
    let mut w = studio_base("studio");
    w.wall((0.0, 0.0), (10.0, 0.0));
    w
}

/// studio with a 3 m glass section in the south wall and a corridor wall 2 m behind it that the lidar sees
pub fn studio_glass() -> World {
    let mut w = studio_base("studio_glass");
    w.bounds = [-0.5, -2.5, 10.5, 7.5];
    w.wall((0.0, 0.0), (6.5, 0.0)).glass((6.5, 0.0), (9.5, 0.0)).wall((9.5, 0.0), (10.0, 0.0));
    w.wall((6.0, -2.0), (10.0, -2.0)).wall((6.0, -2.0), (6.0, 0.0)).wall((10.0, -2.0), (10.0, 0.0));
    w
}

/// room walls except the south one, boxes, furniture, markers
fn studio_base(name: &str) -> World {
    let mut w = World::new(name, [-0.5, -0.5, 10.5, 7.5], Pose2::new(2.0, 2.0, 0.0));
    w.wall((10.0, 0.0), (10.0, 7.0)).wall((10.0, 7.0), (0.0, 7.0)).wall((0.0, 7.0), (0.0, 0.0));
    // boxes 0.55 x 1.8 m, faces reach the floor; upper row 0.5 m from the north wall
    for (x, y) in [(3.5, 4.7), (4.9, 4.7), (3.8, 0.8), (5.35, 0.8)] {
        w.rect(x, y, x + 0.55, y + 1.8);
    }
    // four chairs side by side, 0.42 m between leg centres, 3 cm legs
    for (x, y) in [(7.8, 2.4), (8.5, 2.4), (7.8, 3.1), (8.5, 3.1)] {
        w.legs(x, y, 0.42, 0.42, 0.015);
    }
    // desk, 1.4 x 0.7 m top, 5 cm legs; the robot fits underneath
    w.legs(1.6, 4.0, 1.3, 0.6, 0.025);
    // targets: west wall upper left, east wall upper right, low on the east face of the lower-right box
    w.marker(7, (0.0, 5.6), 0.35, (1.0, 0.0), 0.15);
    w.marker(23, (10.0, 5.7), 0.35, (-1.0, 0.0), 0.12);
    w.marker(42, (5.9, 1.2), 0.10, (1.0, 0.0), 0.10);
    // decoys, with ids the field detector returned for chair barcode labels: a label on the back of a
    // chair pushed against the north wall (the wall is 0.66 m behind it, like field run 184838), one
    // on a chair of the cluster, and a sticker on the desk's east apron. Nothing at lidar height
    // behind any of them; the camera ray runs on past the legs
    w.legs(6.0, 6.55, 0.42, 0.42, 0.015);
    w.decoy(1023, (6.0, 6.34), 0.45, (0.0, -1.0), 0.05);
    w.decoy(0, (7.59, 3.1), 0.45, (-1.0, 0.0), 0.04);
    w.decoy(703, (2.25, 4.0), 0.6, (1.0, 0.0), 0.06);
    w
}

/// 4 x 3 m room, one box, one chair, one marker: for tests
pub fn small() -> World {
    let mut w = World::new("small", [-0.5, -0.5, 4.5, 3.5], Pose2::new(0.6, 0.6, 0.0));
    w.rect(0.0, 0.0, 4.0, 3.0);
    w.rect(2.2, 1.2, 2.8, 1.6);
    w.legs(1.0, 2.3, 0.42, 0.42, 0.015);
    w.marker(5, (4.0, 2.2), 0.3, (-1.0, 0.0), 0.12);
    w
}

/// 19 x 10.5 m lab after the real room of the 2026-12-09 runs (map 181052): pillars along the long walls, six
/// blocks of back-to-back desks with chairs and 0.7 m aisles between them, a glass stretch of the west wall with a
/// corridor behind, and a 1 m wide dead-end alcove off the east wall. Targets where the live runs struggled: the end
/// of the alcove (193536, id 16), the side face of a pillar (only readable from along the wall) and low on a small
/// box inside an aisle. Decoys: chair labels
pub fn lab() -> World {
    let mut w = World::new("lab", [-2.5, -0.5, 22.0, 11.0], Pose2::new(1.5, 1.5, 0.0));
    // outline: south, east with the alcove opening (y 4.5-5.5), north, west with glass (y 3-6)
    w.wall((0.0, 0.0), (19.0, 0.0)).wall((19.0, 0.0), (19.0, 4.5)).wall((19.0, 5.5), (19.0, 10.5));
    w.wall((19.0, 10.5), (0.0, 10.5)).wall((0.0, 10.5), (0.0, 6.0)).glass((0.0, 6.0), (0.0, 3.0)).wall((0.0, 3.0), (0.0, 0.0));
    // corridor 2 m behind the glass
    w.wall((0.0, 3.0), (-2.0, 3.0)).wall((-2.0, 3.0), (-2.0, 6.0)).wall((-2.0, 6.0), (0.0, 6.0));
    // dead-end alcove, 1 m wide, 2.5 m deep
    w.wall((19.0, 4.5), (21.5, 4.5)).wall((19.0, 5.5), (21.5, 5.5)).wall((21.5, 4.5), (21.5, 5.5));
    // pillars on the long walls: 0.4 m on the south, 0.4 x 0.6 m on the north
    for x in [6.0, 12.0] {
        w.rect(x, 0.0, x + 0.4, 0.4);
    }
    for x in [5.0, 9.5, 14.0] {
        w.rect(x, 9.9, x + 0.4, 10.5);
    }
    // desk blocks: two desks side by side, two rows back to back, chairs on both long sides
    for bx in [5.0, 9.0, 13.0] {
        for by in [3.0, 7.0] {
            for dx in [0.0, 1.5] {
                w.legs(bx + dx, by, 1.3, 0.6, 0.025);
                w.legs(bx + dx, by + 0.75, 1.3, 0.6, 0.025);
                w.legs(bx + dx, by - 0.75, 0.42, 0.42, 0.015);
                w.legs(bx + dx, by + 1.5, 0.42, 0.42, 0.015);
            }
        }
    }
    // a small box in the aisle between the first two blocks
    w.rect(7.55, 2.3, 7.95, 2.7);
    w.marker(16, (21.5, 5.0), 0.3, (-1.0, 0.0), 0.10);
    w.marker(723, (9.9, 10.1), 0.3, (1.0, 0.0), 0.10);
    w.marker(5, (7.75, 2.3), 0.1, (0.0, -1.0), 0.10);
    w.decoy(1023, (9.0, 2.25), 0.45, (0.0, -1.0), 0.05);
    w.decoy(0, (14.5, 8.5), 0.45, (0.0, 1.0), 0.04);
    w.decoy(703, (5.0, 7.0), 0.6, (0.0, -1.0), 0.06);
    w
}

/// `lab` plus the places a wall-following sweep misses, among its desks: a marker on every face of two free-standing
/// pillars (0.4 m square in the west aisle, 0.8 x 0.25 m slab east of the desks), both side faces of the south wall
/// pillars, the other side of the north pillar already holding 723, one 0.3 m from each room corner, one on a box
/// in a tight chair cluster, one on the wall at the back of a 0.7 m gap behind a cabinet
pub fn lab_plus() -> World {
    let mut w = lab();
    w.name = "lab_plus".into();
    // square pillar in the open west part: all four faces
    w.rect(2.6, 7.6, 3.0, 8.0);
    w.marker(101, (2.8, 7.6), 0.3, (0.0, -1.0), 0.10);
    w.marker(102, (3.0, 7.8), 0.3, (1.0, 0.0), 0.10);
    w.marker(103, (2.8, 8.0), 0.3, (0.0, 1.0), 0.10);
    w.marker(104, (2.6, 7.8), 0.3, (-1.0, 0.0), 0.10);
    // thin slab east of the desks, long side north-south: both broad faces and both narrow ends
    w.rect(17.0, 2.0, 17.25, 2.8);
    w.marker(105, (17.0, 2.4), 0.3, (-1.0, 0.0), 0.10);
    w.marker(106, (17.25, 2.4), 0.3, (1.0, 0.0), 0.10);
    w.marker(107, (17.125, 2.8), 0.3, (0.0, 1.0), 0.10);
    w.marker(108, (17.125, 2.0), 0.3, (0.0, -1.0), 0.10);
    // both side faces of a south wall pillar, the west face of the north one with 723 on its east
    w.marker(109, (12.0, 0.2), 0.3, (-1.0, 0.0), 0.10);
    w.marker(110, (12.4, 0.2), 0.3, (1.0, 0.0), 0.10);
    w.marker(115, (9.5, 10.2), 0.3, (-1.0, 0.0), 0.10);
    // room corners, 0.3 m along one wall from each
    w.marker(111, (0.3, 0.0), 0.3, (0.0, 1.0), 0.10);
    w.marker(112, (19.0, 0.3), 0.3, (-1.0, 0.0), 0.10);
    w.marker(113, (18.7, 10.5), 0.3, (0.0, -1.0), 0.10);
    w.marker(114, (0.0, 10.2), 0.3, (1.0, 0.0), 0.10);
    // box in a chair cluster between the east desks (0.9 m off) and the east wall (0.5 m), its south face open
    w.rect(17.3, 6.6, 17.7, 7.0);
    for (x, y) in [(16.7, 6.6), (17.3, 7.4), (18.1, 6.6), (16.7, 7.4), (18.1, 7.4)] {
        w.legs(x, y, 0.42, 0.42, 0.015);
    }
    w.marker(121, (17.5, 6.6), 0.15, (0.0, -1.0), 0.10);
    // cabinet 0.7 m off the north wall in the north-east, marker on the wall behind it
    w.rect(16.0, 9.4, 17.6, 9.8);
    w.marker(123, (16.8, 10.5), 0.3, (0.0, -1.0), 0.10);
    w
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn worlds_start_free_and_markers_sit_on_faces() {
        for name in NAMES {
            let w = by_name(name).unwrap();
            assert!(w.disc_free((w.start.x, w.start.y), 0.3), "{name}");
            for m in &w.markers {
                let n = w.nearest(m.pos).unwrap();
                assert!(n.dist < 1e-9, "{name} marker {}", m.id);
                // the room side of the face is free
                assert!(w.disc_free((m.pos.0 + 0.3 * m.normal.0, m.pos.1 + 0.3 * m.normal.1), 0.2), "{name} {}", m.id);
            }
        }
        assert_eq!(studio().markers.len(), 3);
        assert_eq!(lab().markers.len(), 3);
        // decoys hang in free space: no solid face within 10 cm
        for d in &studio().decoys {
            assert!(studio().nearest(d.pos).unwrap().dist > 0.1, "decoy {}", d.id);
        }
        assert!(studio_glass().segments.iter().any(|s| s.kind == crate::world::SegmentKind::Glass));
    }
}
