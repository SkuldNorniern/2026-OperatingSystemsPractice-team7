//! The local cost viewers show round the robot (team7_viz from the navigator, the sim viewer directly)

use tb4_core::{DistanceField, Grid, GridMeta};

/// m from an obstacle the shown cost falls to 0
pub const LOCAL_COST_RANGE_M: f64 = 1.0;

/// cost 0-100 (100 touching an obstacle) in a circle of `radius` m round (cx, cy), from the field MPPI scores
/// against; -1 outside the circle and the field
pub fn local_cost(df: &DistanceField, cx: f64, cy: f64, radius: f64) -> Grid {
    let res = df.meta.resolution;
    let n = (2.0 * radius / res).round() as u32;
    let (ox, oy) = (cx - radius, cy - radius);
    let m = &df.meta;
    let mut data = Vec::with_capacity((n * n) as usize);
    for j in 0..n {
        for i in 0..n {
            let x = ox + (f64::from(i) + 0.5) * res;
            let y = oy + (f64::from(j) + 0.5) * res;
            let inside = x >= m.origin_x
                && y >= m.origin_y
                && x < m.origin_x + f64::from(m.width) * res
                && y < m.origin_y + f64::from(m.height) * res;
            let (dx, dy) = (x - cx, y - cy);
            let v = if !inside || dx * dx + dy * dy > radius * radius {
                -1
            } else {
                (100.0 * (1.0 - f64::from(df.at(x, y)) / LOCAL_COST_RANGE_M)).clamp(0.0, 100.0).round() as i8
            };
            data.push(v);
        }
    }
    Grid { meta: GridMeta { width: n, height: n, resolution: res, origin_x: ox, origin_y: oy }, data }
}

#[cfg(test)]
mod tests {
    use tb4_core::Cell;

    use super::*;

    #[test]
    fn a_circle_of_cost_that_rises_at_the_wall() {
        let meta = GridMeta { width: 100, height: 100, resolution: 0.05, origin_x: 0.0, origin_y: 0.0 };
        let mut g = Grid::filled(meta, 0);
        for y in 0..100 {
            g.set(Cell { x: 60, y }, 100);
        }
        let df = DistanceField::from_grid(&g, 65, false);
        let c = local_cost(&df, 2.5, 2.5, 1.0);
        assert_eq!((c.meta.width, c.meta.height), (40, 40));
        let at = |x: f64, y: f64| c.get(c.world_to_cell(x, y).unwrap());
        // corner of the square: outside the circle
        assert_eq!(at(1.52, 1.52), -1);
        // at the wall (x 3.0) high, at the robot 0.5 m off it lower, never below 0
        assert!(at(2.97, 2.5) > 90);
        assert!((0..60).contains(&at(2.5, 2.5)));
    }
}
